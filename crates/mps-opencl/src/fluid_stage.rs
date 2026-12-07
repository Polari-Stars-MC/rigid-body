//! The fluid pair stage on an OpenCL device.
//!
//! This is the `gpu` half of the SPH pipeline: the host builds the grid,
//! reorders the cloud into cell-slot order, plans the bucket reservation and runs
//! the integration epilogue; the device runs the three passes that cost the time
//! - `gather`, `density` and `force` - over the SoA buffers the host hands over.
//!
//! # Determinism
//!
//! The three properties that make the wgpu result reproducible hold here for the
//! same reasons:
//!
//! * no atomics - each particle owns the slot range `offsets[i]..offsets[i+1]`
//!   reserved by the host prefix sum, so every work-item knows its write target;
//! * a canonical order - the gather sorts its bucket ascending by neighbour slot,
//!   exactly like the CPU list, so every accumulation happens in the same order;
//! * one particle per work-item, so a neighbour never has two concurrent writers.
//!
//! Bit-exactness with the CPU path is not claimed: a driver may contract
//! `a * b + c` into an FMA. The parity tests compare the backends within a
//! relative tolerance of 1e-4.
//!
//! # Buffers
//!
//! Every device buffer lives as long as the stage and only ever grows
//! ([`Buffer::ensure`]), so a steady-state pipeline performs no allocation at
//! all: one blocking upload of the host arrays, three kernels, one `clFinish`,
//! two downloads written straight into the caller's buffers.

use std::ffi::c_void;
use std::sync::Arc;

use mps_gpu_abi as abi;

use crate::device::{Runtime, Status};
use crate::driver::{self, Buffer, Kernel, Program};
use crate::kernels;

/// The fluid device: three kernels plus the buffers a step needs.
pub struct FluidDevice {
    /// The device, its context and the loader the program was built through.
    runtime: Arc<Runtime>,
    /// Held only to keep the program, and so the kernels, alive.
    _program: Program,
    gather: Kernel,
    density: Kernel,
    force: Kernel,
    pos_mass: Buffer,
    vel: Buffer,
    rho_pres: Buffer,
    cells: Buffer,
    offsets: Buffer,
    neighbors: Buffer,
    bucket_len: Buffer,
    acc: Buffer,
    cell_starts: Buffer,
    /// Host scratch for the per-step bucket-length zero fill.
    zeros: Vec<u32>,
}

impl FluidDevice {
    /// Build the stage on a device that was already probed.
    ///
    /// The probe is the expensive half (loader, platform, device, context), and
    /// the handle builds this stage eagerly so it can describe the device without
    /// opening a second one.
    pub fn with_runtime(runtime: Arc<Runtime>) -> Result<Self, Status> {
        let program = runtime.build(&kernels::fluid_source(), kernels::FLUID_NAME)?;
        let gather = program.kernel(kernels::FLUID_GATHER)?;
        let density = program.kernel(kernels::FLUID_DENSITY)?;
        let force = program.kernel(kernels::FLUID_FORCE)?;
        let device = Arc::clone(runtime.device());
        Ok(Self {
            runtime,
            _program: program,
            gather,
            density,
            force,
            pos_mass: Buffer::new(&device),
            vel: Buffer::new(&device),
            rho_pres: Buffer::new(&device),
            cells: Buffer::new(&device),
            offsets: Buffer::new(&device),
            neighbors: Buffer::new(&device),
            bucket_len: Buffer::new(&device),
            acc: Buffer::new(&device),
            cell_starts: Buffer::new(&device),
            zeros: Vec::new(),
        })
    }

    /// Run the pair stage over the host's already ordered cloud.
    ///
    /// # Safety
    ///
    /// `step` and `out` must be pointer-valid with the buffers they describe, and
    /// every range must stay alive and distinct for the whole call.
    pub unsafe fn step(
        &mut self,
        step: &abi::MpsFluidStepV1,
        out: &abi::MpsFluidOutV1,
    ) -> Result<(), Status> {
        let n = step.count as usize;
        if n == 0 {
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
                "a required buffer is null".into(),
            ));
        }

        let pos_mass = unsafe { driver::floats(step.pos_mass, n * 4) };
        let vel = unsafe { driver::floats(step.vel, n * 4) };
        let cells = unsafe { driver::words(step.cells, n * abi::CELLS_STRIDE as usize) };
        let offsets = unsafe { driver::words(step.offsets, n + 1) };
        let cell_count = step.cell_count as usize;
        let cell_starts = unsafe { driver::words(step.cell_starts, cell_count + 1) };
        let bucket_total = step.bucket_total.max(1) as usize;

        // ── Grow, then upload ────────────────────────────────────────────────
        self.pos_mass.ensure((n * 16) as u64)?;
        self.vel.ensure((n * 16) as u64)?;
        self.rho_pres.ensure((n * 16) as u64)?;
        self.cells.ensure((cells.len() * 4) as u64)?;
        self.offsets.ensure(((n + 1) * 4) as u64)?;
        self.neighbors.ensure((bucket_total * 4) as u64)?;
        self.bucket_len.ensure((n * 4) as u64)?;
        self.acc
            .ensure((n * abi::FLUID_OUT_REALS as usize * 4) as u64)?;
        self.cell_starts.ensure(((cell_count + 1) * 4) as u64)?;

        self.pos_mass.upload(driver::float_bytes(pos_mass))?;
        self.vel.upload(driver::float_bytes(vel))?;
        self.cells.upload(driver::word_bytes(cells))?;
        self.offsets.upload(driver::word_bytes(offsets))?;
        self.cell_starts.upload(driver::word_bytes(cell_starts))?;
        // A stale length would make the read passes walk another step's bucket,
        // so the array is cleared every step; the gather overwrites what it uses.
        self.zeros.clear();
        self.zeros.resize(n, 0);
        self.bucket_len.upload(driver::word_bytes(&self.zeros))?;

        // ── Three kernels ────────────────────────────────────────────────────
        let mut params = step.params;
        params.count = step.count;

        self.gather.arg(0, &params)?;
        self.gather.memory(1, self.pos_mass.raw())?;
        self.gather.memory(2, self.cells.raw())?;
        self.gather.memory(3, self.offsets.raw())?;
        self.gather.memory(4, self.neighbors.raw())?;
        self.gather.memory(5, self.cell_starts.raw())?;
        self.gather.memory(6, self.bucket_len.raw())?;
        self.gather.launch(step.count)?;

        self.density.arg(0, &params)?;
        self.density.memory(1, self.pos_mass.raw())?;
        self.density.memory(2, self.offsets.raw())?;
        self.density.memory(3, self.neighbors.raw())?;
        self.density.memory(4, self.rho_pres.raw())?;
        self.density.memory(5, self.bucket_len.raw())?;
        self.density.launch(step.count)?;

        self.force.arg(0, &params)?;
        self.force.memory(1, self.pos_mass.raw())?;
        self.force.memory(2, self.vel.raw())?;
        self.force.memory(3, self.rho_pres.raw())?;
        self.force.memory(4, self.offsets.raw())?;
        self.force.memory(5, self.neighbors.raw())?;
        self.force.memory(6, self.bucket_len.raw())?;
        self.force.memory(7, self.acc.raw())?;
        self.force.launch(step.count)?;

        // ── Read back rho/pressure and the pair accumulators ─────────────────
        // One `clFinish` covers both blocking reads that follow, and a blocking
        // read is what makes the caller's buffer complete when the step returns.
        self.runtime.device().finish()?;
        let rho_bytes = n * abi::FLUID_RHO_REALS as usize * 4;
        let acc_bytes = n * abi::FLUID_OUT_REALS as usize * 4;
        unsafe {
            self.rho_pres
                .download_into(out.rho_pres.cast::<c_void>(), rho_bytes)?
        };
        unsafe {
            self.acc
                .download_into(out.acc.cast::<c_void>(), acc_bytes)?
        };
        Ok(())
    }
}
