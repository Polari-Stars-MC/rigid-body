//! The fluid pair stage on a CUDA device.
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
//!   reserved by the host prefix sum, so every thread knows its write target;
//! * a canonical order - the gather sorts its bucket ascending by neighbour slot,
//!   exactly like the CPU list, so every accumulation happens in the same order;
//! * one particle per thread, so a neighbour never has two concurrent writers.
//!
//! Bit-exactness with the CPU path is not claimed: a compiler may contract
//! `a * b + c` into an FMA. The parity tests compare the backends within a
//! relative tolerance.
//!
//! # Buffers
//!
//! Every device buffer lives as long as the stage and only ever grows
//! ([`Buffer::ensure`]), so a steady-state pipeline performs no allocation at
//! all: one upload of the host arrays, three kernels, one synchronisation, two
//! downloads.

use std::ffi::c_void;
use std::sync::Arc;

use mps_gpu_abi as abi;

use crate::device::{Runtime, Status};
use crate::driver::{self, Buffer, Kernel, Module};
use crate::kernels;

/// The fluid device: three kernels plus the buffers a step needs.
pub struct FluidDevice {
    /// The device, its context and the compiler the module was built with.
    runtime: Arc<Runtime>,
    /// Held only to keep the module - and so the kernel functions - alive.
    _module: Module,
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
    /// Build the stage on the device the probe opened and published.
    ///
    /// The probe is the expensive half (driver load, device creation, NVRTC), and
    /// it hands over the `Arc` it published in the process-wide slot
    /// ([`crate::driver`]), so this stage and the soft and rigid stages share one
    /// device instead of opening one each.
    pub fn with_runtime(runtime: Arc<Runtime>) -> Result<Self, Status> {
        let module = runtime.build(&kernels::fluid_source(), kernels::FLUID_NAME)?;
        let gather = module.kernel(kernels::FLUID_GATHER)?;
        let density = module.kernel(kernels::FLUID_DENSITY)?;
        let force = module.kernel(kernels::FLUID_FORCE)?;
        let context = Arc::clone(runtime.context());
        Ok(Self {
            runtime,
            _module: module,
            gather,
            density,
            force,
            pos_mass: Buffer::new(&context),
            vel: Buffer::new(&context),
            rho_pres: Buffer::new(&context),
            cells: Buffer::new(&context),
            offsets: Buffer::new(&context),
            neighbors: Buffer::new(&context),
            bucket_len: Buffer::new(&context),
            acc: Buffer::new(&context),
            cell_starts: Buffer::new(&context),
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

        let mut a_params = params;
        let mut a_pos_mass = self.pos_mass.ptr();
        let mut a_cells = self.cells.ptr();
        let mut a_offsets = self.offsets.ptr();
        let mut a_neighbors = self.neighbors.ptr();
        let mut a_cell_starts = self.cell_starts.ptr();
        let mut a_bucket_len = self.bucket_len.ptr();
        let mut gather_args: [*mut c_void; 7] = [
            driver::arg_ptr(&mut a_params),
            driver::arg_ptr(&mut a_pos_mass),
            driver::arg_ptr(&mut a_cells),
            driver::arg_ptr(&mut a_offsets),
            driver::arg_ptr(&mut a_neighbors),
            driver::arg_ptr(&mut a_cell_starts),
            driver::arg_ptr(&mut a_bucket_len),
        ];
        self.gather.launch(step.count, &mut gather_args)?;

        let mut a_rho_pres = self.rho_pres.ptr();
        let mut density_args: [*mut c_void; 6] = [
            driver::arg_ptr(&mut a_params),
            driver::arg_ptr(&mut a_pos_mass),
            driver::arg_ptr(&mut a_offsets),
            driver::arg_ptr(&mut a_neighbors),
            driver::arg_ptr(&mut a_rho_pres),
            driver::arg_ptr(&mut a_bucket_len),
        ];
        self.density.launch(step.count, &mut density_args)?;

        let mut a_vel = self.vel.ptr();
        let mut a_acc = self.acc.ptr();
        let mut force_args: [*mut c_void; 8] = [
            driver::arg_ptr(&mut a_params),
            driver::arg_ptr(&mut a_pos_mass),
            driver::arg_ptr(&mut a_vel),
            driver::arg_ptr(&mut a_rho_pres),
            driver::arg_ptr(&mut a_offsets),
            driver::arg_ptr(&mut a_neighbors),
            driver::arg_ptr(&mut a_bucket_len),
            driver::arg_ptr(&mut a_acc),
        ];
        self.force.launch(step.count, &mut force_args)?;

        // ── Read back rho/pressure and the pair accumulators ─────────────────
        let context = self.runtime.context();
        context.synchronize()?;
        let rho_bytes = n * abi::FLUID_RHO_REALS as usize * 4;
        let acc_bytes = n * abi::FLUID_OUT_REALS as usize * 4;
        let rho_dst = unsafe { driver::bytes_mut(out.rho_pres.cast::<u8>(), rho_bytes) };
        context.download(rho_dst, self.rho_pres.ptr())?;
        let acc_dst = unsafe { driver::bytes_mut(out.acc.cast::<u8>(), acc_bytes) };
        context.download(acc_dst, self.acc.ptr())?;
        Ok(())
    }
}
