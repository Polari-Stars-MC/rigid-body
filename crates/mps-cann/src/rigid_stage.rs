//! The rigid-body contact relaxation on an Ascend NPU.
//!
//! One Jacobi sweep is two kernels: `solve_points` computes one impulse delta per
//! contact point from the frozen velocity snapshot and clamps the accumulated
//! impulse at zero (a contact can push a pair apart but never pull it together, so
//! the sweep cannot inject energy), then `scatter_bodies` reduces every point's
//! delta onto its bodies in CSR order. That order is fixed by the host packing,
//! which is what makes the float sum - and therefore the result - deterministic.
//!
//! Velocities stay on the device between iterations and one read-back happens at
//! the end, so an eight-iteration relaxation is still one copy each way.

use std::sync::Arc;

use mps_gpu_abi as abi;

use crate::acl::{self, Args, Buffer, Kernel};
use crate::binary;
use crate::device::{Runtime, Status};

/// `vec4` rows per body.
const BODY_ROWS: usize = abi::RIGID_BODY_ROWS as usize;
/// Reals per `vec4` row.
const ROW_REALS: usize = 4;
/// Reals per body on the device.
const BODY_REALS: usize = BODY_ROWS * ROW_REALS;

/// The rigid device: two kernels plus the buffers a relaxation needs.
pub struct RigidDevice {
    /// The device every buffer of this stage was allocated on.
    runtime: Arc<Runtime>,
    solve_points: Kernel,
    scatter_bodies: Kernel,
    body_data: Buffer,
    point_geo: Buffer,
    point_ids: Buffer,
    point_impulse: Buffer,
    csr_offsets: Buffer,
    csr_entries: Buffer,
    /// Host scratch for the read-back of the body rows.
    readback: Vec<f32>,
}

impl RigidDevice {
    /// Build the stage on a device that was already probed.
    pub fn with_runtime(runtime: Arc<Runtime>) -> Result<Self, Status> {
        let context = Arc::clone(runtime.context());
        let solve_points = binary::load_kernel(&context, binary::RIGID_SOLVE_POINTS)?;
        let scatter_bodies = binary::load_kernel(&context, binary::RIGID_SCATTER_BODIES)?;
        Ok(Self {
            runtime,
            solve_points,
            scatter_bodies,
            body_data: Buffer::new(&context),
            point_geo: Buffer::new(&context),
            point_ids: Buffer::new(&context),
            point_impulse: Buffer::new(&context),
            csr_offsets: Buffer::new(&context),
            csr_entries: Buffer::new(&context),
            readback: Vec::new(),
        })
    }

    /// Run `iterations` Jacobi sweeps and write the relaxed velocities into `out`.
    ///
    /// # Safety
    ///
    /// The step's pointers and the output pointers must be valid for the call.
    pub unsafe fn step(
        &mut self,
        step: &abi::MpsRigidStepV1,
        out: &abi::MpsRigidOutV1,
    ) -> Result<(), Status> {
        let bodies = step.body_count as usize;
        let points = step.point_count as usize;
        if points == 0 || bodies == 0 || step.iterations == 0 {
            // Nothing to relax: copy the input velocities through, so the caller
            // always reads a defined result (the soft stage's rule).
            if bodies > 0
                && !step.body_rows.is_null()
                && !out.linear.is_null()
                && !out.angular.is_null()
            {
                let src = unsafe { acl::floats(step.body_rows, bodies * BODY_REALS) };
                let linear = unsafe { acl::floats_mut(out.linear, bodies * ROW_REALS) };
                let angular = unsafe { acl::floats_mut(out.angular, bodies * ROW_REALS) };
                for body in 0..bodies {
                    let base = body * BODY_REALS;
                    linear[body * ROW_REALS..body * ROW_REALS + 3]
                        .copy_from_slice(&src[base..base + 3]);
                    linear[body * ROW_REALS + 3] = 0.0;
                    // The angular velocity sits in the second `vec4` row.
                    angular[body * ROW_REALS..body * ROW_REALS + 3]
                        .copy_from_slice(&src[base + ROW_REALS..base + ROW_REALS + 3]);
                    angular[body * ROW_REALS + 3] = 0.0;
                }
            }
            return Ok(());
        }
        if step.body_rows.is_null()
            || step.point_geo.is_null()
            || step.point_ids.is_null()
            || step.csr_offsets.is_null()
            || step.csr_entries.is_null()
            || out.linear.is_null()
            || out.angular.is_null()
        {
            return Err((
                abi::STATUS_INVALID_ARGUMENT,
                "a required buffer is null".into(),
            ));
        }

        let body_rows = unsafe { acl::floats(step.body_rows, bodies * BODY_REALS) };
        let point_geo = unsafe { acl::floats(step.point_geo, points * 16) };
        let point_ids = unsafe { acl::words(step.point_ids, points * 2) };
        let csr_offsets = unsafe { acl::words(step.csr_offsets, bodies + 1) };
        let csr_entries = unsafe { acl::words(step.csr_entries, step.entry_count as usize * 2) };

        // ── Grow, then upload ────────────────────────────────────────────────
        let body_bytes = (bodies * BODY_REALS * 4) as u64;
        self.body_data.ensure(body_bytes)?;
        self.point_geo.ensure((points * 16 * 4) as u64)?;
        self.point_ids.ensure((points * 2 * 4) as u64)?;
        self.point_impulse.ensure((points * ROW_REALS * 4) as u64)?;
        self.csr_offsets.ensure(((bodies + 1) * 4) as u64)?;
        self.csr_entries.ensure((csr_entries.len() * 4) as u64)?;

        self.body_data.upload(acl::float_bytes(body_rows))?;
        self.point_geo.upload(acl::float_bytes(point_geo))?;
        self.point_ids.upload(acl::word_bytes(point_ids))?;
        self.csr_offsets.upload(acl::word_bytes(csr_offsets))?;
        self.csr_entries.upload(acl::word_bytes(csr_entries))?;
        // The accumulation starts from zero on every call: a relaxation run is a
        // fresh problem, not an increment on the previous one.
        self.point_impulse.zero((points * ROW_REALS * 4) as u64)?;

        // ── `iterations` sweeps, both kernels per sweep ──────────────────────
        //
        // The argument order is the declaration order in `kernels/rigid.c`.
        for _ in 0..step.iterations {
            let mut solve_args = Args::default();
            solve_args
                .words(step.point_count)
                .reals(step.omega)
                .address(self.body_data.ptr())
                .address(self.point_geo.ptr())
                .address(self.point_ids.ptr())
                .address(self.point_impulse.ptr());
            self.solve_points
                .launch(acl::blocks(step.point_count), &solve_args)?;

            let mut scatter_args = Args::default();
            scatter_args
                .words(step.body_count)
                .address(self.body_data.ptr())
                .address(self.point_geo.ptr())
                .address(self.point_impulse.ptr())
                .address(self.csr_offsets.ptr())
                .address(self.csr_entries.ptr());
            self.scatter_bodies
                .launch(acl::blocks(step.body_count), &scatter_args)?;
        }

        // ── Read the relaxed rows back and split the velocities out ───────────
        let context = self.runtime.context();
        context.synchronize()?;
        self.readback.clear();
        self.readback.resize(bodies * BODY_REALS, 0.0);
        context.download(
            acl::float_bytes_mut(&mut self.readback),
            self.body_data.ptr(),
        )?;

        let linear = unsafe { acl::floats_mut(out.linear, bodies * ROW_REALS) };
        let angular = unsafe { acl::floats_mut(out.angular, bodies * ROW_REALS) };
        for body in 0..bodies {
            let base = body * BODY_REALS;
            linear[body * ROW_REALS..body * ROW_REALS + 3]
                .copy_from_slice(&self.readback[base..base + 3]);
            linear[body * ROW_REALS + 3] = 0.0;
            // The angular velocity sits in the second `vec4` row.
            angular[body * ROW_REALS..body * ROW_REALS + 3]
                .copy_from_slice(&self.readback[base + ROW_REALS..base + ROW_REALS + 3]);
            angular[body * ROW_REALS + 3] = 0.0;
        }
        Ok(())
    }
}
