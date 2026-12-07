//! The soft-body strain limiter on an OpenCL device.
//!
//! The pass structure mirrors the CPU reference and the wgpu backend exactly: one
//! kernel measures every edge from a frozen position snapshot (Jacobi, so the
//! sweep order does not matter), the next reduces each particle's incident edges
//! in incidence order and moves it.
//!
//! Positions stay on the device between iterations - the two kernels are
//! enqueued alternately `iterations` times on one in-order queue, and OpenCL
//! orders the commands of a queue, so each pass sees the previous one's writes -
//! which means a limiter with three iterations is still one upload and one
//! download.
//!
//! The host owns everything around it: it decides whether the limit applies,
//! packs the arrays, and scatters the projected positions back into the bodies.

use std::ffi::c_void;
use std::sync::Arc;

use mps_gpu_abi as abi;

use crate::device::{Runtime, Status};
use crate::driver::{self, Buffer, Kernel, Program};
use crate::kernels;

/// Reals per particle on the device (`vec4`, the fourth lane unused).
const POSITION_REALS: usize = abi::SOFT_POSITION_REALS as usize;

/// The soft device: two kernels plus the buffers a projection needs.
pub struct SoftDevice {
    /// The device, its context and the loader the program was built through.
    runtime: Arc<Runtime>,
    /// Held only to keep the program, and so the kernels, alive.
    _program: Program,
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
        let program = runtime.build(&kernels::soft_source(), kernels::SOFT_NAME)?;
        let measure_edges = program.kernel(kernels::SOFT_MEASURE_EDGES)?;
        let project_particles = program.kernel(kernels::SOFT_PROJECT_PARTICLES)?;
        let device = Arc::clone(runtime.device());
        Ok(Self {
            runtime,
            _program: program,
            measure_edges,
            project_particles,
            positions: Buffer::new(&device),
            inv_mass: Buffer::new(&device),
            edge_ends: Buffer::new(&device),
            edge_rest: Buffer::new(&device),
            incidence_starts: Buffer::new(&device),
            incidence_entries: Buffer::new(&device),
            edge_dir: Buffer::new(&device),
            edge_excess: Buffer::new(&device),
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
        for _ in 0..step.iterations {
            self.measure_edges.arg(0, &step.edge_count)?;
            self.measure_edges.arg(1, &step.limit)?;
            self.measure_edges.memory(2, self.positions.raw())?;
            self.measure_edges.memory(3, self.edge_ends.raw())?;
            self.measure_edges.memory(4, self.edge_rest.raw())?;
            self.measure_edges.memory(5, self.edge_dir.raw())?;
            self.measure_edges.memory(6, self.edge_excess.raw())?;
            self.measure_edges.launch(step.edge_count)?;

            self.project_particles.arg(0, &step.particle_count)?;
            self.project_particles.arg(1, &step.omega)?;
            self.project_particles.memory(2, self.positions.raw())?;
            self.project_particles.memory(3, self.inv_mass.raw())?;
            self.project_particles.memory(4, self.edge_ends.raw())?;
            self.project_particles
                .memory(5, self.incidence_starts.raw())?;
            self.project_particles
                .memory(6, self.incidence_entries.raw())?;
            self.project_particles.memory(7, self.edge_dir.raw())?;
            self.project_particles.memory(8, self.edge_excess.raw())?;
            self.project_particles.launch(step.particle_count)?;
        }

        // ── Read the projected positions back ────────────────────────────────
        self.runtime.device().finish()?;
        unsafe {
            self.positions
                .download_into(out.positions.cast::<c_void>(), position_bytes as usize)?;
        }
        Ok(())
    }
}
