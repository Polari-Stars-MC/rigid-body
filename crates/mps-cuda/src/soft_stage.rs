//! The soft-body strain limiter on a CUDA device.
//!
//! The pass structure mirrors the CPU reference and the wgpu backend exactly: one
//! kernel measures every edge from a frozen position snapshot (Jacobi, so the
//! sweep order does not matter), the next reduces each particle's incident edges
//! in incidence order and moves it.
//!
//! Positions stay on the device between iterations - the two kernels are launched
//! alternately `iterations` times, and a kernel launch is a barrier for the one
//! before it - so a limiter with three iterations is still one upload and one
//! download.
//!
//! The host owns everything around it: it decides whether the limit applies,
//! packs the arrays, and scatters the projected positions back into the bodies.

use std::ffi::c_void;
use std::sync::Arc;

use mps_gpu_abi as abi;

use crate::device::{Runtime, Status};
use crate::driver::{self, Buffer, Kernel, Module};
use crate::kernels;

/// Reals per particle on the device (`vec4`, the fourth lane unused).
const POSITION_REALS: usize = abi::SOFT_POSITION_REALS as usize;

/// The soft device: two kernels plus the buffers a projection needs.
pub struct SoftDevice {
    /// The device this stage runs on. The probe opens it once and publishes it in
    /// the process-wide slot, so the three stages hold the same `Arc` and the
    /// limiter never opens a device of its own.
    runtime: Arc<Runtime>,
    /// Held only to keep the module - and so the kernel functions - alive.
    _module: Module,
    measure_edges: Kernel,
    project_particles: Kernel,
    positions: Buffer,
    inv_mass: Buffer,
    edge_ends: Buffer,
    edge_rest: Buffer,
    incidence_starts: Buffer,
    incidence_entries: Buffer,
    edge_dir: Buffer,
    edge_excess: Buffer,
}

impl SoftDevice {
    /// Build the stage on the device the probe opened, and build both kernels.
    ///
    /// The probe calls this while it still holds the handle, so the NVRTC compile
    /// happens there and not inside the first step. The runtime is the one
    /// [`driver::shared_runtime`] answers: the probe published it a moment
    /// earlier, so this reuses that device rather than loading the driver and
    /// opening a second one.
    pub fn create(policy: &abi::MpsGpuPolicyV1) -> Result<Self, Status> {
        let runtime = driver::shared_runtime(policy)?;
        // The kernels compute in `f32`; a device that reports anything else
        // cannot run them.
        if runtime.info().precision != 0 {
            return Err((
                abi::STATUS_PRECISION_MISMATCH,
                "the device does not compute in f32".into(),
            ));
        }
        let module = runtime.build(&kernels::soft_source(), kernels::SOFT_NAME)?;
        let measure_edges = module.kernel(kernels::SOFT_MEASURE_EDGES)?;
        let project_particles = module.kernel(kernels::SOFT_PROJECT_PARTICLES)?;
        let context = Arc::clone(runtime.context());
        Ok(Self {
            runtime,
            _module: module,
            measure_edges,
            project_particles,
            positions: Buffer::new(&context),
            inv_mass: Buffer::new(&context),
            edge_ends: Buffer::new(&context),
            edge_rest: Buffer::new(&context),
            incidence_starts: Buffer::new(&context),
            incidence_entries: Buffer::new(&context),
            edge_dir: Buffer::new(&context),
            edge_excess: Buffer::new(&context),
        })
    }

    /// Run `iterations` Jacobi strain-limit sweeps and write the projected
    /// positions into `out`.
    ///
    /// # Safety
    ///
    /// The step's pointers and the output pointer must be valid for the call.
    pub unsafe fn step(
        &mut self,
        step: &abi::MpsSoftStepV1,
        out: &abi::MpsSoftOutV1,
    ) -> Result<(), Status> {
        let particles = step.particle_count as usize;
        let edges = step.edge_count as usize;
        if particles == 0 || edges == 0 || step.iterations == 0 {
            // Nothing to project: copy the input positions through, so the caller
            // always reads a defined result.
            if !out.positions.is_null() && !step.positions.is_null() && particles > 0 {
                let src = unsafe { driver::floats(step.positions, particles * POSITION_REALS) };
                let dst = unsafe { driver::floats_mut(out.positions, particles * POSITION_REALS) };
                dst.copy_from_slice(src);
            }
            return Ok(());
        }
        if step.positions.is_null()
            || step.inv_mass.is_null()
            || step.edge_ends.is_null()
            || step.edge_rest.is_null()
            || step.incidence_starts.is_null()
            || step.incidence_entries.is_null()
            || out.positions.is_null()
        {
            return Err((
                abi::STATUS_INVALID_ARGUMENT,
                "a required buffer is null".into(),
            ));
        }

        let positions = unsafe { driver::floats(step.positions, particles * POSITION_REALS) };
        let inv_mass = unsafe { driver::floats(step.inv_mass, particles) };
        let edge_ends = unsafe { driver::words(step.edge_ends, edges * 2) };
        let edge_rest = unsafe { driver::floats(step.edge_rest, edges) };
        let incidence_starts = unsafe { driver::words(step.incidence_starts, particles + 1) };
        let incidence_entries =
            unsafe { driver::words(step.incidence_entries, step.incidence_count as usize) };

        // ── Grow, then upload ────────────────────────────────────────────────
        let position_bytes = (particles * POSITION_REALS * 4) as u64;
        self.positions.ensure(position_bytes)?;
        self.inv_mass.ensure((particles * 4) as u64)?;
        self.edge_ends.ensure((edges * 8) as u64)?;
        self.edge_rest.ensure((edges * 4) as u64)?;
        self.incidence_starts.ensure(((particles + 1) * 4) as u64)?;
        self.incidence_entries
            .ensure((incidence_entries.len() * 4) as u64)?;
        // `edge_dir` is one `vec4` per edge, so sixteen bytes, not eight.
        self.edge_dir.ensure((edges * 16) as u64)?;
        self.edge_excess.ensure((edges * 4) as u64)?;

        self.positions.upload(driver::float_bytes(positions))?;
        self.inv_mass.upload(driver::float_bytes(inv_mass))?;
        self.edge_ends.upload(driver::word_bytes(edge_ends))?;
        self.edge_rest.upload(driver::float_bytes(edge_rest))?;
        self.incidence_starts
            .upload(driver::word_bytes(incidence_starts))?;
        self.incidence_entries
            .upload(driver::word_bytes(incidence_entries))?;

        // ── `iterations` sweeps, both kernels per sweep ──────────────────────
        let mut a_edge_count = step.edge_count;
        let mut a_limit = step.limit;
        let mut a_positions = self.positions.ptr();
        let mut a_inv_mass = self.inv_mass.ptr();
        let mut a_edge_ends = self.edge_ends.ptr();
        let mut a_edge_rest = self.edge_rest.ptr();
        let mut a_edge_dir = self.edge_dir.ptr();
        let mut a_edge_excess = self.edge_excess.ptr();
        let mut a_particle_count = step.particle_count;
        let mut a_omega = step.omega;
        let mut a_starts = self.incidence_starts.ptr();
        let mut a_entries = self.incidence_entries.ptr();

        for _ in 0..step.iterations {
            let mut measure_args: [*mut c_void; 7] = [
                driver::arg_ptr(&mut a_edge_count),
                driver::arg_ptr(&mut a_limit),
                driver::arg_ptr(&mut a_positions),
                driver::arg_ptr(&mut a_edge_ends),
                driver::arg_ptr(&mut a_edge_rest),
                driver::arg_ptr(&mut a_edge_dir),
                driver::arg_ptr(&mut a_edge_excess),
            ];
            self.measure_edges
                .launch(step.edge_count, &mut measure_args)?;

            let mut project_args: [*mut c_void; 9] = [
                driver::arg_ptr(&mut a_particle_count),
                driver::arg_ptr(&mut a_omega),
                driver::arg_ptr(&mut a_positions),
                driver::arg_ptr(&mut a_inv_mass),
                driver::arg_ptr(&mut a_edge_ends),
                driver::arg_ptr(&mut a_starts),
                driver::arg_ptr(&mut a_entries),
                driver::arg_ptr(&mut a_edge_dir),
                driver::arg_ptr(&mut a_edge_excess),
            ];
            self.project_particles
                .launch(step.particle_count, &mut project_args)?;
        }

        // ── Read the projected positions back ────────────────────────────────
        let context = self.runtime.context();
        context.synchronize()?;
        let dst = unsafe { driver::bytes_mut(out.positions.cast::<u8>(), position_bytes as usize) };
        context.download(dst, self.positions.ptr())?;
        Ok(())
    }
}
