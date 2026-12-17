//! The soft-body strain limiter on the Vulkan device.
//!
//! The pass structure mirrors the CPU reference in `mps-core` exactly: one
//! dispatch measures every edge from a frozen position snapshot (Jacobi, so the
//! sweep order does not matter), the next reduces each particle's incident edges
//! in incidence order and moves it. Positions stay in device memory between
//! iterations and one read-back happens at the end, so a limiter with three
//! iterations still uploads once and downloads once.
//!
//! The host owns everything around it: it decides whether the limit applies,
//! packs the incidence CSR and the edge arrays, and scatters the projected
//! positions back into the bodies. This stage only runs the sweeps in `f64`.
//!
//! # Buffers
//!
//! `edge_dir` and `edge_excess` are internal scratch: the measure pass writes
//! them and the project pass reads them, so the ABI never sees them. They grow
//! with the edge count on every step.

use ash::vk;
use mps_gpu_abi as abi;

use crate::device::{self, Binding, Buffer, Context, Pipeline, Shader, Status};
use crate::kernels;

/// Bytes of one `f64`.
const REAL: u64 = core::mem::size_of::<f64>() as u64;

/// Reals per particle in `positions`: `x, y, z` plus an unused lane (`vec4`).
const POSITION_REALS: u64 = abi::SOFT_POSITION_REALS as u64;

/// Bytes of the uniform parameter block.
///
/// The WGSL struct is 24 bytes (`u32, u32, f64, f64`); the block is padded to 32
/// so the `std140` size a uniform buffer is read with is covered as well.
const PARAMS_BYTES: u64 = 32;

/// The uniform block the two entry points read.
///
/// The field order is the WGSL `Params` order. The explicit `pad` words keep the
/// block free of implicit padding, which is what lets `bytemuck` cast it.
#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Params {
    edge_count: u32,
    particle_count: u32,
    omega: f64,
    limit: f64,
    pad: [u32; 2],
}

/// The two pipelines, their layout and the buffers one projection needs.
///
/// The pipelines are declared before the binding and the buffers so the
/// destructor order is the creation order's reverse: a pipeline outlives its
/// layout only by being destroyed first.
pub struct SoftStage {
    measure: Pipeline,
    project: Pipeline,
    binding: Binding,
    params: Buffer,
    positions: Buffer,
    inv_mass: Buffer,
    edge_ends: Buffer,
    edge_rest: Buffer,
    incidence_starts: Buffer,
    incidence_entries: Buffer,
    edge_dir: Buffer,
    edge_excess: Buffer,
}

impl SoftStage {
    /// Build the two pipelines and the buffers a projection needs.
    ///
    /// The stage is built on first use, not by the probe: a session that never
    /// applies the strain limit never compiles these shaders.
    pub fn create(context: &Context) -> Result<Self, Status> {
        let binding = Binding::new(
            context,
            &[
                vk::DescriptorType::UNIFORM_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
            ],
        )?;

        let shader = Shader::new(context, kernels::SOFT)?;
        let measure = Pipeline::new(context, &binding, shader.raw(), c"measure_edges")?;
        let project = Pipeline::new(context, &binding, shader.raw(), c"project_particles")?;

        Ok(Self {
            measure,
            project,
            binding,
            params: Buffer::new(context, device::UNIFORM, PARAMS_BYTES)?,
            positions: Buffer::new(context, device::STORAGE, POSITION_REALS * REAL)?,
            inv_mass: Buffer::new(context, device::STORAGE, REAL)?,
            edge_ends: Buffer::new(context, device::STORAGE, 8)?,
            edge_rest: Buffer::new(context, device::STORAGE, REAL)?,
            incidence_starts: Buffer::new(context, device::STORAGE, 4)?,
            incidence_entries: Buffer::new(context, device::STORAGE, 4)?,
            edge_dir: Buffer::new(context, device::STORAGE, POSITION_REALS * REAL)?,
            edge_excess: Buffer::new(context, device::STORAGE, REAL)?,
        })
    }

    /// Run `iterations` Jacobi sweeps and write the projected positions into
    /// `out`.
    ///
    /// # Safety
    ///
    /// Every pointer in `step` and `out` must be valid for the ranges the struct
    /// documents, and those ranges must stay alive and distinct for the call.
    pub unsafe fn step(
        &mut self,
        context: &mut Context,
        step: &abi::MpsSoftStepV2,
        out: &abi::MpsSoftOutV2,
    ) -> Result<(), Status> {
        let particles = step.particle_count as usize;
        if particles == 0 {
            return Ok(());
        }
        if step.edge_count == 0 || step.iterations == 0 {
            // Nothing to project: copy the input through, so the caller always
            // reads a defined result. Null pointers are tolerated here because a
            // zero-work step has no required buffer.
            if !step.positions.is_null() && !out.positions.is_null() {
                // SAFETY: both ranges hold `particles * 4` reals and are distinct
                // by the ABI's precondition.
                let source = unsafe { device::reals(step.positions, particles * 4) };
                // SAFETY: as above, and the destination is writable.
                let destination = unsafe { device::reals_mut(out.positions, particles * 4) };
                destination.copy_from_slice(source);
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
                "a required soft-body buffer is null".into(),
            ));
        }

        let edges = step.edge_count as usize;
        let incidence = step.incidence_count as usize;
        // SAFETY: the null checks above and the documented lengths make every
        // range readable for the whole call.
        let positions = unsafe { device::reals(step.positions, particles * 4) };
        // SAFETY: the ABI documents `particle_count` reals.
        let inv_mass = unsafe { device::reals(step.inv_mass, particles) };
        // SAFETY: the ABI documents `edge_count * 2` words.
        let edge_ends = unsafe { device::words(step.edge_ends, edges * 2) };
        // SAFETY: the ABI documents `edge_count` reals.
        let edge_rest = unsafe { device::reals(step.edge_rest, edges) };
        // SAFETY: the ABI documents `particle_count + 1` words.
        let incidence_starts = unsafe { device::words(step.incidence_starts, particles + 1) };
        // SAFETY: `incidence_entries` holds `incidence_count` words, or nothing
        // when the count is zero (the null case was allowed above).
        let incidence_entries = unsafe { device::words(step.incidence_entries, incidence) };

        // ── Grow, then upload ────────────────────────────────────────────────
        self.positions
            .ensure(context, particles as u64 * POSITION_REALS * REAL)?;
        self.inv_mass.ensure(context, particles as u64 * REAL)?;
        self.edge_ends.ensure(context, edges as u64 * 8)?;
        self.edge_rest.ensure(context, edges as u64 * REAL)?;
        self.incidence_starts
            .ensure(context, (particles + 1) as u64 * 4)?;
        self.incidence_entries
            .ensure(context, incidence as u64 * 4)?;
        self.edge_dir
            .ensure(context, edges as u64 * POSITION_REALS * REAL)?;
        self.edge_excess.ensure(context, edges as u64 * REAL)?;

        self.positions.write_reals(positions)?;
        self.inv_mass.write_reals(inv_mass)?;
        self.edge_ends.write_words(edge_ends)?;
        self.edge_rest.write_reals(edge_rest)?;
        self.incidence_starts.write_words(incidence_starts)?;
        // A zero-entry incidence list has nothing to upload; the project pass
        // reads it only through the (empty) per-particle ranges.
        if !incidence_entries.is_empty() {
            self.incidence_entries.write_words(incidence_entries)?;
        }

        let params = Params {
            edge_count: step.edge_count,
            particle_count: step.particle_count,
            omega: step.omega,
            limit: step.limit,
            pad: [0; 2],
        };
        self.params.write_bytes(bytemuck::bytes_of(&params))?;

        // ── Descriptors ─────────────────────────────────────────────────────
        // Rewritten every step: a buffer handle is not stable across growth, and
        // both entry points read the same set.
        context.bind(
            self.binding.set(),
            0,
            vk::DescriptorType::UNIFORM_BUFFER,
            &self.params,
        );
        context.bind(
            self.binding.set(),
            1,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.positions,
        );
        context.bind(
            self.binding.set(),
            2,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.inv_mass,
        );
        context.bind(
            self.binding.set(),
            3,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.edge_ends,
        );
        context.bind(
            self.binding.set(),
            4,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.edge_rest,
        );
        context.bind(
            self.binding.set(),
            5,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.incidence_starts,
        );
        context.bind(
            self.binding.set(),
            6,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.incidence_entries,
        );
        context.bind(
            self.binding.set(),
            7,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.edge_dir,
        );
        context.bind(
            self.binding.set(),
            8,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.edge_excess,
        );

        // ── Record and run ──────────────────────────────────────────────────
        let functions = context.functions();
        let edge_groups = step.edge_count.div_ceil(abi::WORKGROUP_SIZE);
        let particle_groups = step.particle_count.div_ceil(abi::WORKGROUP_SIZE);
        let iterations = step.iterations;
        context.run(|command_buffer| {
            for _ in 0..iterations {
                // SAFETY: every pipeline, set and buffer bound below is live for
                // the whole call, and the command buffer is recording on this
                // device.
                unsafe {
                    functions.cmd_bind_pipeline(
                        command_buffer,
                        vk::PipelineBindPoint::COMPUTE,
                        self.measure.raw(),
                    );
                    functions.cmd_bind_descriptor_sets(
                        command_buffer,
                        vk::PipelineBindPoint::COMPUTE,
                        self.binding.layout(),
                        0,
                        &[self.binding.set()],
                        &[],
                    );
                    functions.cmd_dispatch(command_buffer, edge_groups, 1, 1);
                }
                // Measure wrote the direction and excess tables; project reads
                // them.
                device::read_after_write(&functions, command_buffer, self.edge_dir.raw());
                device::read_after_write(&functions, command_buffer, self.edge_excess.raw());

                // SAFETY: as above.
                unsafe {
                    functions.cmd_bind_pipeline(
                        command_buffer,
                        vk::PipelineBindPoint::COMPUTE,
                        self.project.raw(),
                    );
                    functions.cmd_bind_descriptor_sets(
                        command_buffer,
                        vk::PipelineBindPoint::COMPUTE,
                        self.binding.layout(),
                        0,
                        &[self.binding.set()],
                        &[],
                    );
                    functions.cmd_dispatch(command_buffer, particle_groups, 1, 1);
                }
                // Project wrote the positions the next iteration measures from.
                device::read_after_write(&functions, command_buffer, self.positions.raw());
            }
            Ok(())
        })?;

        // The fence the step waited on is what makes this read observe the
        // dispatched writes.
        self.positions
            .read_reals(unsafe { device::reals_mut(out.positions, particles * 4) })?;
        Ok(())
    }
}
