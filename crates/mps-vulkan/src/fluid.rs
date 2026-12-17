//! The fluid pair stage on the Vulkan device.
//!
//! This is the device half of the SPH pipeline. The host builds the grid,
//! reorders the cloud into cell-slot order, plans the bucket reservation and
//! runs the integration epilogue; the device runs the three passes that cost the
//! time - `gather`, `density` and `force` - over the already packed `f64` arrays
//! the ABI hands over.
//!
//! # Why the split is where it is
//!
//! Everything the passes need is a flat array plus an index table, which is what
//! a storage buffer is good at. The bookkeeping that wants random access and
//! allocation (hashing particles into cells, prefix sums, the epilogue) stays on
//! the host, where it is a few microseconds and stays deterministic. The CPU
//! reference and this stage therefore compute the same thing, in the same order,
//! in the same precision; only the engine differs.
//!
//! # Determinism
//!
//! Three properties of the input the host provides make the device result
//! reproducible:
//!
//! * no atomics - each particle owns the slot range `offsets[i]..offsets[i+1]`
//!   the host's prefix sum reserved, so every lane knows its write target;
//! * a canonical order - the gather sorts its bucket ascending by neighbour
//!   slot, exactly like the CPU list;
//! * one particle per invocation, so a neighbour never has two concurrent
//!   writers.
//!
//! Bit-exactness with the CPU path is still not claimed: a driver may contract
//! `a * b + c` into an FMA. The parity tests compare within a relative tolerance.
//!
//! # Buffers
//!
//! `neighbors` and `bucket_len` are internal: the ABI does not pass them, so this
//! stage owns them and grows them from `bucket_total` and `count` on every step.

use ash::vk;
use mps_gpu_abi as abi;

use crate::device::{self, Binding, Buffer, Context, Pipeline, Shader, Status};
use crate::kernels;

/// Bytes of one `f64`.
const REAL: u64 = core::mem::size_of::<f64>() as u64;

/// Bytes of one `vec4<f64>`.
const VEC4: u64 = REAL * 4;

/// Bytes of the uniform parameter block.
const PARAMS_BYTES: u64 = core::mem::size_of::<abi::MpsKernelParamsV2>() as u64;

/// The three passes, their layouts, the buffers a step needs and the resulting
/// read-back.
///
/// The pipelines and the bindings are declared before the buffers so that the
/// destructor order is the creation order's reverse: the buffers a pipeline
/// reads are gone after the pipeline that reads them, and a pipeline layout is
/// destroyed after the pipelines built from it.
pub struct FluidStage {
    gather: Pipeline,
    density: Pipeline,
    force: Pipeline,
    gather_set: Binding,
    density_set: Binding,
    force_set: Binding,
    params: Buffer,
    pos_mass: Buffer,
    vel: Buffer,
    rho_pres: Buffer,
    cells: Buffer,
    offsets: Buffer,
    neighbors: Buffer,
    bucket_len: Buffer,
    out: Buffer,
    cell_starts: Buffer,
}

impl FluidStage {
    /// Build the three pipelines and the buffers a step needs.
    ///
    /// The pipelines are built eagerly: the probe is where a driver or shader
    /// problem should surface, not the first simulation frame.
    pub fn create(context: &Context) -> Result<Self, Status> {
        let gather_set = Binding::new(
            context,
            &[
                vk::DescriptorType::UNIFORM_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
            ],
        )?;
        let density_set = Binding::new(
            context,
            &[
                vk::DescriptorType::UNIFORM_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
                vk::DescriptorType::STORAGE_BUFFER,
            ],
        )?;
        let force_set = Binding::new(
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
            ],
        )?;

        let gather = build(context, &gather_set, kernels::FLUID_GATHER)?;
        let density = build(context, &density_set, kernels::FLUID_DENSITY)?;
        let force = build(context, &force_set, kernels::FLUID_FORCE)?;

        Ok(Self {
            gather,
            density,
            force,
            gather_set,
            density_set,
            force_set,
            params: Buffer::new(context, device::UNIFORM, PARAMS_BYTES)?,
            pos_mass: Buffer::new(context, device::STORAGE, VEC4)?,
            vel: Buffer::new(context, device::STORAGE, VEC4)?,
            rho_pres: Buffer::new(context, device::STORAGE, VEC4)?,
            cells: Buffer::new(context, device::STORAGE, 4)?,
            offsets: Buffer::new(context, device::STORAGE, 4)?,
            neighbors: Buffer::new(context, device::STORAGE, 4)?,
            bucket_len: Buffer::new(context, device::STORAGE, 4)?,
            out: Buffer::new(context, device::STORAGE, VEC4)?,
            cell_starts: Buffer::new(context, device::STORAGE, 4)?,
        })
    }

    /// Run the gather, density and force passes over the caller's ordered cloud.
    ///
    /// # Safety
    ///
    /// Every pointer in `step` and `out` must be valid for the ranges the struct
    /// documents, and those ranges must stay alive and distinct for the call.
    pub unsafe fn step(
        &mut self,
        context: &mut Context,
        step: &abi::MpsFluidStepV2,
        out: &abi::MpsFluidOutV2,
    ) -> Result<(), Status> {
        let count = step.count as usize;
        if count == 0 {
            // An empty step is a successful no-op, the same answer the previous
            // backend gave: there is no output to write and nothing to dispatch.
            return Ok(());
        }
        if step.cells_stride != abi::CELLS_STRIDE {
            return Err((
                abi::STATUS_INVALID_ARGUMENT,
                format!(
                    "cells_stride is {} but the kernels take {}",
                    step.cells_stride,
                    abi::CELLS_STRIDE
                ),
            ));
        }
        if step.pos_mass.is_null()
            || step.vel.is_null()
            || step.cells.is_null()
            || step.offsets.is_null()
            || step.cell_starts.is_null()
            || out.rho_pres.is_null()
            || out.acc.is_null()
        {
            return Err((
                abi::STATUS_INVALID_ARGUMENT,
                "a required fluid buffer is null".into(),
            ));
        }

        let cell_count = step.cell_count as usize;
        // SAFETY: the null checks above and the documented lengths make every
        // range readable for the whole call.
        let pos_mass = unsafe { device::reals(step.pos_mass, count * 4) };
        // SAFETY: as above.
        let vel = unsafe { device::reals(step.vel, count * 4) };
        // SAFETY: `cells` holds `count * cells_stride` words, and the stride was
        // just checked against the kernel's 28.
        let cells = unsafe { device::words(step.cells, count * abi::CELLS_STRIDE as usize) };
        // SAFETY: the ABI documents `count + 1` words.
        let offsets = unsafe { device::words(step.offsets, count + 1) };
        // SAFETY: the ABI documents `cell_count + 1` words.
        let cell_starts = unsafe { device::words(step.cell_starts, cell_count + 1) };
        // A reservation of zero slots is illegal to allocate and legal to
        // describe, so the internal buffer is at least one word.
        let bucket_total = (step.bucket_total as usize).max(1);

        // ── Grow, then upload ────────────────────────────────────────────────
        self.pos_mass.ensure(context, count as u64 * VEC4)?;
        self.vel.ensure(context, count as u64 * VEC4)?;
        self.rho_pres.ensure(context, count as u64 * VEC4)?;
        self.cells.ensure(context, cells.len() as u64 * 4)?;
        self.offsets.ensure(context, (count + 1) as u64 * 4)?;
        self.cell_starts
            .ensure(context, (cell_count + 1) as u64 * 4)?;
        self.neighbors.ensure(context, bucket_total as u64 * 4)?;
        self.bucket_len.ensure(context, count as u64 * 4)?;
        self.out
            .ensure(context, count as u64 * abi::FLUID_OUT_REALS as u64 * REAL)?;

        self.pos_mass.write_reals(pos_mass)?;
        self.vel.write_reals(vel)?;
        self.cells.write_words(cells)?;
        self.offsets.write_words(offsets)?;
        self.cell_starts.write_words(cell_starts)?;
        // A stale length would make the read passes walk another step's bucket,
        // so the table is cleared every step; the gather overwrites what it uses.
        self.bucket_len.fill_zero();

        let mut params = step.params;
        params.count = step.count;
        self.params.write_bytes(bytemuck::bytes_of(&params))?;

        // ── Descriptors ─────────────────────────────────────────────────────
        // Rewritten every step: a buffer handle is not stable across growth, and
        // one update per binding is cheaper than tracking which set is stale.
        context.bind(
            self.gather_set.set(),
            0,
            vk::DescriptorType::UNIFORM_BUFFER,
            &self.params,
        );
        context.bind(
            self.gather_set.set(),
            1,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.pos_mass,
        );
        context.bind(
            self.gather_set.set(),
            2,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.cells,
        );
        context.bind(
            self.gather_set.set(),
            3,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.offsets,
        );
        context.bind(
            self.gather_set.set(),
            4,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.neighbors,
        );
        context.bind(
            self.gather_set.set(),
            5,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.cell_starts,
        );
        context.bind(
            self.gather_set.set(),
            6,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.bucket_len,
        );

        context.bind(
            self.density_set.set(),
            0,
            vk::DescriptorType::UNIFORM_BUFFER,
            &self.params,
        );
        context.bind(
            self.density_set.set(),
            1,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.pos_mass,
        );
        context.bind(
            self.density_set.set(),
            2,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.offsets,
        );
        context.bind(
            self.density_set.set(),
            3,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.neighbors,
        );
        context.bind(
            self.density_set.set(),
            4,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.rho_pres,
        );
        context.bind(
            self.density_set.set(),
            5,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.bucket_len,
        );

        context.bind(
            self.force_set.set(),
            0,
            vk::DescriptorType::UNIFORM_BUFFER,
            &self.params,
        );
        context.bind(
            self.force_set.set(),
            1,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.pos_mass,
        );
        context.bind(
            self.force_set.set(),
            2,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.vel,
        );
        context.bind(
            self.force_set.set(),
            3,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.rho_pres,
        );
        context.bind(
            self.force_set.set(),
            4,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.offsets,
        );
        context.bind(
            self.force_set.set(),
            5,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.neighbors,
        );
        context.bind(
            self.force_set.set(),
            6,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.bucket_len,
        );
        context.bind(
            self.force_set.set(),
            7,
            vk::DescriptorType::STORAGE_BUFFER,
            &self.out,
        );

        // ── Record and run ──────────────────────────────────────────────────
        let functions = context.functions();
        let groups = step.count.div_ceil(abi::WORKGROUP_SIZE);
        context.run(|command_buffer| {
            // SAFETY: every pipeline, set and buffer bound below is live for the
            // whole call, and the command buffer is recording on this device.
            unsafe {
                functions.cmd_bind_pipeline(
                    command_buffer,
                    vk::PipelineBindPoint::COMPUTE,
                    self.gather.raw(),
                );
                functions.cmd_bind_descriptor_sets(
                    command_buffer,
                    vk::PipelineBindPoint::COMPUTE,
                    self.gather_set.layout(),
                    0,
                    &[self.gather_set.set()],
                    &[],
                );
                functions.cmd_dispatch(command_buffer, groups, 1, 1);
            }
            // The gather wrote both tables; density and force read them.
            device::read_after_write(&functions, command_buffer, self.neighbors.raw());
            device::read_after_write(&functions, command_buffer, self.bucket_len.raw());

            // SAFETY: as above.
            unsafe {
                functions.cmd_bind_pipeline(
                    command_buffer,
                    vk::PipelineBindPoint::COMPUTE,
                    self.density.raw(),
                );
                functions.cmd_bind_descriptor_sets(
                    command_buffer,
                    vk::PipelineBindPoint::COMPUTE,
                    self.density_set.layout(),
                    0,
                    &[self.density_set.set()],
                    &[],
                );
                functions.cmd_dispatch(command_buffer, groups, 1, 1);
            }
            // Density wrote rho/pressure; force reads it.
            device::read_after_write(&functions, command_buffer, self.rho_pres.raw());

            // SAFETY: as above.
            unsafe {
                functions.cmd_bind_pipeline(
                    command_buffer,
                    vk::PipelineBindPoint::COMPUTE,
                    self.force.raw(),
                );
                functions.cmd_bind_descriptor_sets(
                    command_buffer,
                    vk::PipelineBindPoint::COMPUTE,
                    self.force_set.layout(),
                    0,
                    &[self.force_set.set()],
                    &[],
                );
                functions.cmd_dispatch(command_buffer, groups, 1, 1);
            }
            Ok(())
        })?;

        // The fence the step waited on is what makes these reads observe the
        // dispatched writes.
        self.rho_pres
            .read_reals(unsafe { device::reals_mut(out.rho_pres, count * 4) })?;
        self.out.read_reals(unsafe {
            device::reals_mut(out.acc, count * abi::FLUID_OUT_REALS as usize)
        })?;
        Ok(())
    }
}

/// Compile one fluid kernel and build its pipeline.
fn build(context: &Context, binding: &Binding, source: &str) -> Result<Pipeline, Status> {
    let shader = Shader::new(context, source)?;
    Pipeline::new(context, binding, shader.raw(), c"main")
}
