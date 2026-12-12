//! The rigid-body contact relaxation on an OpenCL device.
//!
//! One Jacobi sweep is two kernels: `solve_points` computes one impulse delta per
//! contact point from the frozen velocity snapshot and clamps the accumulated
//! impulse at zero (a contact can push a pair apart but never pull it together,
//! so the sweep cannot inject energy), then `scatter_bodies` reduces every
//! point's delta onto its bodies in CSR order. That order is fixed by the host
//! packing, which is what makes the float sum - and therefore the result -
//! deterministic.
//!
//! Velocities stay on the device between iterations, because the commands of one
//! in-order queue run in the order they were enqueued, and one read-back happens
//! at the end, so an eight-iteration relaxation is still one copy each way.

use std::ffi::c_void;
use std::sync::Arc;

use mps_gpu_abi as abi;

use crate::device::{Runtime, Status};
use crate::driver::{self, Buffer, Kernel, Program};
use crate::kernels;

/// `vec4` rows per body.
const BODY_ROWS: usize = abi::RIGID_BODY_ROWS as usize;
/// Reals per `vec4` row.
const ROW_REALS: usize = 4;
/// Reals per body on the device.
const BODY_REALS: usize = BODY_ROWS * ROW_REALS;

/// The rigid device: two kernels plus the buffers a relaxation needs.
pub struct RigidDevice {
    /// The device, its context and the loader the program was built through.
    runtime: Arc<Runtime>,
    /// Held only to keep the program, and so the kernels, alive.
    _program: Program,
    solve_points: Kernel,
    scatter_bodies: Kernel,
    body_data: Buffer,
    point_geo: Buffer,
    point_ids: Buffer,
    point_impulse: Buffer,
    csr_offsets: Buffer,
    csr_entries: Buffer,
    /// Host scratch for the per-call zero fill of `point_impulse`.
    zeros: Vec<f32>,
    /// Host scratch for the read-back of the body rows.
    readback: Vec<f32>,
}

impl RigidDevice {
    /// Build both kernels on the device the probe opened.
    ///
    /// The policy is applied again here rather than only at the probe, so a stage
    /// built lazily can never run on a device the policy switched off, and a
    /// device that does not compute in `f32` is refused where the kernels are.
    pub fn create(policy: &abi::MpsGpuPolicyV1, runtime: Arc<Runtime>) -> Result<Self, Status> {
        if policy.mode == abi::MODE_OFF {
            return Err((abi::STATUS_DISABLED, "the policy forbids the device".into()));
        }
        if runtime.info().precision != 0 {
            return Err((
                abi::STATUS_PRECISION_MISMATCH,
                "the device does not compute in f32".into(),
            ));
        }
        let program = runtime.build(&kernels::rigid_source(), kernels::RIGID_NAME)?;
        let solve_points = program.kernel(kernels::RIGID_SOLVE_POINTS)?;
        let scatter_bodies = program.kernel(kernels::RIGID_SCATTER_BODIES)?;
        let device = Arc::clone(runtime.device());
        Ok(Self {
            runtime,
            _program: program,
            solve_points,
            scatter_bodies,
            body_data: Buffer::new(&device),
            point_geo: Buffer::new(&device),
            point_ids: Buffer::new(&device),
            point_impulse: Buffer::new(&device),
            csr_offsets: Buffer::new(&device),
            csr_entries: Buffer::new(&device),
            zeros: Vec::new(),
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
                let src = unsafe { driver::floats(step.body_rows, bodies * BODY_REALS) };
                let linear = unsafe { driver::floats_mut(out.linear, bodies * ROW_REALS) };
                let angular = unsafe { driver::floats_mut(out.angular, bodies * ROW_REALS) };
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

        let body_rows = unsafe { driver::floats(step.body_rows, bodies * BODY_REALS) };
        let point_geo = unsafe { driver::floats(step.point_geo, points * 16) };
        let point_ids = unsafe { driver::words(step.point_ids, points * 2) };
        let csr_offsets = unsafe { driver::words(step.csr_offsets, bodies + 1) };
        let csr_entries = unsafe { driver::words(step.csr_entries, step.entry_count as usize * 2) };

        // ── Grow, then upload ────────────────────────────────────────────────
        let body_bytes = (bodies * BODY_REALS * 4) as u64;
        self.body_data.ensure(body_bytes)?;
        self.point_geo.ensure((points * 16 * 4) as u64)?;
        self.point_ids.ensure((points * 2 * 4) as u64)?;
        self.point_impulse.ensure((points * ROW_REALS * 4) as u64)?;
        self.csr_offsets.ensure(((bodies + 1) * 4) as u64)?;
        self.csr_entries.ensure((csr_entries.len() * 4) as u64)?;

        self.body_data.upload(driver::float_bytes(body_rows))?;
        self.point_geo.upload(driver::float_bytes(point_geo))?;
        self.point_ids.upload(driver::word_bytes(point_ids))?;
        self.csr_offsets.upload(driver::word_bytes(csr_offsets))?;
        self.csr_entries.upload(driver::word_bytes(csr_entries))?;
        // The accumulation starts from zero on every call: a relaxation run is a
        // fresh problem, not an increment on the previous one.
        self.zeros.clear();
        self.zeros.resize(points * ROW_REALS, 0.0);
        self.point_impulse
            .upload(driver::float_bytes(&self.zeros))?;

        // ── `iterations` sweeps, both kernels per sweep ──────────────────────
        for _ in 0..step.iterations {
            self.solve_points.arg(0, &step.point_count)?;
            self.solve_points.arg(1, &step.omega)?;
            self.solve_points.memory(2, self.body_data.raw())?;
            self.solve_points.memory(3, self.point_geo.raw())?;
            self.solve_points.memory(4, self.point_ids.raw())?;
            self.solve_points.memory(5, self.point_impulse.raw())?;
            self.solve_points.launch(step.point_count)?;

            self.scatter_bodies.arg(0, &step.body_count)?;
            self.scatter_bodies.memory(1, self.body_data.raw())?;
            self.scatter_bodies.memory(2, self.point_geo.raw())?;
            self.scatter_bodies.memory(3, self.point_impulse.raw())?;
            self.scatter_bodies.memory(4, self.csr_offsets.raw())?;
            self.scatter_bodies.memory(5, self.csr_entries.raw())?;
            self.scatter_bodies.launch(step.body_count)?;
        }

        // ── Read the relaxed rows back and split the velocities out ───────────
        self.runtime.device().finish()?;
        self.readback.clear();
        self.readback.resize(bodies * BODY_REALS, 0.0);
        let readback_bytes = core::mem::size_of_val(self.readback.as_slice());
        unsafe {
            self.body_data.download_into(
                driver::float_bytes_mut(&mut self.readback)
                    .as_mut_ptr()
                    .cast::<c_void>(),
                readback_bytes,
            )?;
        }

        let linear = unsafe { driver::floats_mut(out.linear, bodies * ROW_REALS) };
        let angular = unsafe { driver::floats_mut(out.angular, bodies * ROW_REALS) };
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
