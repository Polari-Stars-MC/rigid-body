//! The soft-body strain limiter on an Ascend NPU.
//!
//! The pass structure mirrors the CPU reference and the Vulkan backend exactly:
//! one kernel measures every edge from a frozen position snapshot (Jacobi, so
//! the sweep order does not matter), the next reduces each particle's incident
//! edges in incidence order and moves it.
//!
//! Positions stay on the device between iterations - the two kernels are
//! launched alternately `iterations` times, and a kernel launch is a barrier for
//! the one before it on one stream - so a limiter with three iterations is still
//! one upload and one download.
//!
//! The host owns everything around it: it decides whether the limit applies,
//! packs the arrays, and scatters the projected positions back into the bodies.
//!
//! # Precision
//!
//! The stage receives `f64` arrays and `f64` scalars, and the device computes in
//! `f32` only, so every real crosses as three limb planes
//! ([`mps_emu64::split`] / [`mps_emu64::combine`]) and the kernels carry a
//! three-limb `tf64`. Positions, inverse masses and rest lengths cross as `f64`
//! planes; the two scratch arrays (`edge_dir`, `edge_excess`) do too, because the
//! measure pass writes them as limbs and the project pass reads them back.
//! `edge_ends`, `incidence_starts` and `incidence_entries` are integers and cross
//! unchanged.

use std::sync::Arc;

use mps_gpu_abi as abi;

use crate::acl::{self, Args, Buffer, Kernel, LimbBuffer};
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
    positions: LimbBuffer,
    inv_mass: LimbBuffer,
    edge_ends: Buffer,
    edge_rest: LimbBuffer,
    incidence_starts: Buffer,
    incidence_entries: Buffer,
    edge_dir: LimbBuffer,
    edge_excess: LimbBuffer,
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
            positions: LimbBuffer::new(&context),
            inv_mass: LimbBuffer::new(&context),
            edge_ends: Buffer::new(&context),
            edge_rest: LimbBuffer::new(&context),
            incidence_starts: Buffer::new(&context),
            incidence_entries: Buffer::new(&context),
            edge_dir: LimbBuffer::new(&context),
            edge_excess: LimbBuffer::new(&context),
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
        step: &abi::MpsSoftStepV2,
        out: &abi::MpsSoftOutV2,
    ) -> Result<(), Status> {
        let particles = step.particle_count as usize;
        let edges = step.edge_count as usize;
        if particles == 0 {
            return Ok(());
        }
        if edges == 0 || step.iterations == 0 {
            // Nothing to project: copy the input positions through, so the caller
            // always reads a defined result.
            if !out.positions.is_null() && !step.positions.is_null() {
                let src = unsafe { acl::reals(step.positions, particles * POSITION_REALS) };
                let dst = unsafe { acl::reals_mut(out.positions, particles * POSITION_REALS) };
                dst.copy_from_slice(src);
            }
            return Ok(());
        }
        if step.positions.is_null()
            || step.inv_mass.is_null()
            || step.edge_ends.is_null()
            || step.edge_rest.is_null()
            || step.incidence_starts.is_null()
            || (step.incidence_count > 0 && step.incidence_entries.is_null())
            || out.positions.is_null()
        {
            return Err((
                abi::STATUS_INVALID_ARGUMENT,
                "a required buffer is null".into(),
            ));
        }

        let incidence = step.incidence_count as usize;
        let positions = unsafe { acl::reals(step.positions, particles * POSITION_REALS) };
        let inv_mass = unsafe { acl::reals(step.inv_mass, particles) };
        let edge_ends = unsafe { acl::words(step.edge_ends, edges * 2) };
        let edge_rest = unsafe { acl::reals(step.edge_rest, edges) };
        let incidence_starts = unsafe { acl::words(step.incidence_starts, particles + 1) };
        let incidence_entries = unsafe { acl::words(step.incidence_entries, incidence) };

        // ── Grow, then upload the three limb planes of every real array ──────
        self.positions.ensure(particles * POSITION_REALS)?;
        self.inv_mass.ensure(particles)?;
        self.edge_ends.ensure((edges * 8) as u64)?;
        self.edge_rest.ensure(edges)?;
        self.incidence_starts.ensure(((particles + 1) * 4) as u64)?;
        self.incidence_entries.ensure((incidence * 4) as u64)?;
        // `edge_dir` is one `vec4` per edge, so it holds four positions' worth of
        // limbs per edge.
        self.edge_dir.ensure(edges * POSITION_REALS)?;
        self.edge_excess.ensure(edges)?;

        self.positions.upload(positions)?;
        self.inv_mass.upload(inv_mass)?;
        self.edge_ends.upload(acl::word_bytes(edge_ends))?;
        self.edge_rest.upload(edge_rest)?;
        self.incidence_starts
            .upload(acl::word_bytes(incidence_starts))?;
        // A zero-entry incidence list has nothing to upload; the project pass
        // reads it only through the (empty) per-particle ranges.
        if !incidence_entries.is_empty() {
            self.incidence_entries
                .upload(acl::word_bytes(incidence_entries))?;
        }

        // ── `iterations` sweeps, both kernels per sweep ──────────────────────
        //
        // The argument order is the declaration order in `kernels/soft.c`.
        for _ in 0..step.iterations {
            let [pos_hi, pos_mid, pos_lo] = self.positions.ptrs();
            let [rest_hi, rest_mid, rest_lo] = self.edge_rest.ptrs();
            let [dir_hi, dir_mid, dir_lo] = self.edge_dir.ptrs();
            let [excess_hi, excess_mid, excess_lo] = self.edge_excess.ptrs();
            let mut measure_args = Args::default();
            measure_args
                .words(step.edge_count)
                .real(step.limit)
                .address(pos_hi)
                .address(pos_mid)
                .address(pos_lo)
                .address(self.edge_ends.ptr())
                .address(rest_hi)
                .address(rest_mid)
                .address(rest_lo)
                .address(dir_hi)
                .address(dir_mid)
                .address(dir_lo)
                .address(excess_hi)
                .address(excess_mid)
                .address(excess_lo);
            self.measure_edges
                .launch(acl::blocks(step.edge_count), &measure_args)?;

            let [mass_hi, mass_mid, mass_lo] = self.inv_mass.ptrs();
            let mut project_args = Args::default();
            project_args
                .words(step.particle_count)
                .real(step.omega)
                .address(pos_hi)
                .address(pos_mid)
                .address(pos_lo)
                .address(mass_hi)
                .address(mass_mid)
                .address(mass_lo)
                .address(self.edge_ends.ptr())
                .address(self.incidence_starts.ptr())
                .address(self.incidence_entries.ptr())
                .address(dir_hi)
                .address(dir_mid)
                .address(dir_lo)
                .address(excess_hi)
                .address(excess_mid)
                .address(excess_lo);
            self.project_particles
                .launch(acl::blocks(step.particle_count), &project_args)?;
        }

        // ── Read the projected positions back ────────────────────────────────
        let context = self.runtime.context();
        context.synchronize()?;
        let dst = unsafe { acl::reals_mut(out.positions, particles * POSITION_REALS) };
        self.positions.download_into(dst)?;
        Ok(())
    }
}
