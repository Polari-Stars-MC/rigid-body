//! The soft-body strain limiter on an Ascend NPU.
//!
//! The pass structure mirrors the CPU reference and the wgpu backend exactly: one
//! kernel measures every edge from a frozen position snapshot (Jacobi, so the
//! sweep order does not matter), the next reduces each particle's incident edges
//! in incidence order and moves it.
//!
//! Positions stay on the device between iterations - the two kernels are launched
//! alternately `iterations` times, and a kernel launch is a barrier for the one
//! before it on one stream - so a limiter with three iterations is still one
//! upload and one download.
//!
//! The host owns everything around it: it decides whether the limit applies, packs
//! the arrays, and scatters the projected positions back into the bodies.

use std::sync::Arc;

use mps_gpu_abi as abi;

use crate::acl::{self, Args, Buffer, Kernel};
use crate::binary;
use crate::device::{Runtime, Status};

/// Reals per particle on the device (`vec4`, the fourth lane unused).
const POSITION_REALS: usize = abi::SOFT_POSITION_REALS as usize;

/// The soft device: two kernels plus the buffers a projection needs.
pub struct SoftDevice {
    /// The device every buffer of this stage was allocated on.
    runtime: Arc<Runtime>,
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
    /// Build the stage on a device that was already probed.
    pub fn with_runtime(runtime: Arc<Runtime>) -> Result<Self, Status> {
        let context = Arc::clone(runtime.context());
        let measure_edges = binary::load_kernel(&context, binary::SOFT_MEASURE_EDGES)?;
        let project_particles = binary::load_kernel(&context, binary::SOFT_PROJECT_PARTICLES)?;
        Ok(Self {
            runtime,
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
                let src = unsafe { acl::floats(step.positions, particles * POSITION_REALS) };
                let dst = unsafe { acl::floats_mut(out.positions, particles * POSITION_REALS) };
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

        let positions = unsafe { acl::floats(step.positions, particles * POSITION_REALS) };
        let inv_mass = unsafe { acl::floats(step.inv_mass, particles) };
        let edge_ends = unsafe { acl::words(step.edge_ends, edges * 2) };
        let edge_rest = unsafe { acl::floats(step.edge_rest, edges) };
        let incidence_starts = unsafe { acl::words(step.incidence_starts, particles + 1) };
        let incidence_entries =
            unsafe { acl::words(step.incidence_entries, step.incidence_count as usize) };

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

        self.positions.upload(acl::float_bytes(positions))?;
        self.inv_mass.upload(acl::float_bytes(inv_mass))?;
        self.edge_ends.upload(acl::word_bytes(edge_ends))?;
        self.edge_rest.upload(acl::float_bytes(edge_rest))?;
        self.incidence_starts
            .upload(acl::word_bytes(incidence_starts))?;
        self.incidence_entries
            .upload(acl::word_bytes(incidence_entries))?;

        // ── `iterations` sweeps, both kernels per sweep ──────────────────────
        //
        // The argument order is the declaration order in `kernels/soft.c`.
        for _ in 0..step.iterations {
            let mut measure_args = Args::default();
            measure_args
                .words(step.edge_count)
                .reals(step.limit)
                .address(self.positions.ptr())
                .address(self.edge_ends.ptr())
                .address(self.edge_rest.ptr())
                .address(self.edge_dir.ptr())
                .address(self.edge_excess.ptr());
            self.measure_edges
                .launch(acl::blocks(step.edge_count), &measure_args)?;

            let mut project_args = Args::default();
            project_args
                .words(step.particle_count)
                .reals(step.omega)
                .address(self.positions.ptr())
                .address(self.inv_mass.ptr())
                .address(self.edge_ends.ptr())
                .address(self.incidence_starts.ptr())
                .address(self.incidence_entries.ptr())
                .address(self.edge_dir.ptr())
                .address(self.edge_excess.ptr());
            self.project_particles
                .launch(acl::blocks(step.particle_count), &project_args)?;
        }

        // ── Read the projected positions back ────────────────────────────────
        let context = self.runtime.context();
        context.synchronize()?;
        let dst = unsafe { acl::bytes_mut(out.positions.cast::<u8>(), position_bytes as usize) };
        context.download(dst, self.positions.ptr())?;
        Ok(())
    }
}
