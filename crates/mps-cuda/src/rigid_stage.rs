//! The rigid-body contact relaxation on a CUDA device.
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

use std::ffi::c_void;
use std::sync::Arc;

use mps_gpu_abi as abi;

use crate::device::{Runtime, Status};
use crate::driver::{self, Buffer, Kernel, Module};
use crate::kernels;

/// `vec4` rows per body.
const BODY_ROWS: usize = abi::RIGID_BODY_ROWS as usize;
/// Reals per `vec4` row.
const ROW_REALS: usize = 4;
/// Reals per body on the device.
const BODY_REALS: usize = BODY_ROWS * ROW_REALS;

/// The rigid device: two kernels plus the buffers a relaxation needs.
pub struct RigidDevice {
    /// The device this stage runs on. The probe opens it once and publishes it in
    /// the process-wide slot, so the three stages hold the same `Arc` and the
    /// relaxation never opens a device of its own.
    runtime: Arc<Runtime>,
    /// Held only to keep the module - and so the kernel functions - alive.
    _module: Module,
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
    /// Build the stage on the device the probe opened, and build both kernels.
    ///
    /// The probe calls this while it still holds the handle, so the NVRTC compile
    /// happens there and not inside the first step. The runtime is the one
    /// [`driver::shared_runtime`] answers: the probe published it a moment
    /// earlier, so this reuses that device rather than loading the driver and
    /// opening a second one.
    pub fn create(policy: &abi::MpsGpuPolicyV1) -> Result<Self, Status> {
        let runtime = driver::shared_runtime(policy)?;
        let module = runtime.build(&kernels::rigid_source(), kernels::RIGID_NAME)?;
        let solve_points = module.kernel(kernels::RIGID_SOLVE_POINTS)?;
        let scatter_bodies = module.kernel(kernels::RIGID_SCATTER_BODIES)?;
        let context = Arc::clone(runtime.context());
        Ok(Self {
            runtime,
            _module: module,
            solve_points,
            scatter_bodies,
            body_data: Buffer::new(&context),
            point_geo: Buffer::new(&context),
            point_ids: Buffer::new(&context),
            point_impulse: Buffer::new(&context),
            csr_offsets: Buffer::new(&context),
            csr_entries: Buffer::new(&context),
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
        let mut a_point_count = step.point_count;
        let mut a_omega = step.omega;
        let mut a_body_count = step.body_count;
        let mut a_body_data = self.body_data.ptr();
        let mut a_point_geo = self.point_geo.ptr();
        let mut a_point_ids = self.point_ids.ptr();
        let mut a_point_impulse = self.point_impulse.ptr();
        let mut a_csr_offsets = self.csr_offsets.ptr();
        let mut a_csr_entries = self.csr_entries.ptr();

        for _ in 0..step.iterations {
            let mut solve_args: [*mut c_void; 6] = [
                driver::arg_ptr(&mut a_point_count),
                driver::arg_ptr(&mut a_omega),
                driver::arg_ptr(&mut a_body_data),
                driver::arg_ptr(&mut a_point_geo),
                driver::arg_ptr(&mut a_point_ids),
                driver::arg_ptr(&mut a_point_impulse),
            ];
            self.solve_points
                .launch(step.point_count, &mut solve_args)?;

            let mut scatter_args: [*mut c_void; 6] = [
                driver::arg_ptr(&mut a_body_count),
                driver::arg_ptr(&mut a_body_data),
                driver::arg_ptr(&mut a_point_geo),
                driver::arg_ptr(&mut a_point_impulse),
                driver::arg_ptr(&mut a_csr_offsets),
                driver::arg_ptr(&mut a_csr_entries),
            ];
            self.scatter_bodies
                .launch(step.body_count, &mut scatter_args)?;
        }

        // ── Read the relaxed rows back and split the velocities out ───────────
        let context = self.runtime.context();
        context.synchronize()?;
        self.readback.clear();
        self.readback.resize(bodies * BODY_REALS, 0.0);
        context.download(
            driver::float_bytes_mut(&mut self.readback),
            self.body_data.ptr(),
        )?;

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
