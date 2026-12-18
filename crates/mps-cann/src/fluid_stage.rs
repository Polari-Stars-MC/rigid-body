//! The fluid pair stage on an Ascend NPU.
//!
//! This is the `gpu` half of the SPH pipeline: the host builds the grid, reorders
//! the cloud into cell-slot order, plans the bucket reservation and runs the
//! integration epilogue; the device runs the three passes that cost the time -
//! `gather`, `density` and `force` - over the SoA buffers the host hands over.
//!
//! # Precision
//!
//! Version 2 of the contract hands this stage `f64` arrays and an `f64`
//! parameter block, and an Ascend NPU has neither: the kernels are `f32`
//! throughout. Every `f64` is therefore split into three `f32` limbs
//! ([`mps_emu64::split`]) before the upload and joined back
//! ([`mps_emu64::combine`]) after the read-back, and the kernels carry a
//! three-limb `tf64` through the same operations the Rust reference performs.
//! Each array crosses as three equally long `f32` planes, so a kernel takes three
//! addresses where the ABI describes one pointer. The index tables (`cells`,
//! `offsets`, `cell_starts`) and the stage's own `neighbors`/`bucket_len` are
//! integers and cross unchanged.
//!
//! # Determinism
//!
//! The three properties that make the reference result reproducible hold here for
//! the same reasons:
//!
//! * no atomics - each particle owns the slot range `offsets[i]..offsets[i+1]`
//!   reserved by the host prefix sum, so every lane knows its write target;
//! * a canonical order - the gather sorts its bucket ascending by neighbour slot,
//!   exactly like the CPU list, so every accumulation happens in the same order;
//! * one particle per lane, so a neighbour never has two concurrent writers. The
//!   Ascend launch spreads the item range over the AI cores and every kernel
//!   strides by `GetBlockNum()`, which keeps that property however many cores the
//!   runtime grants.
//!
//! Bit-exactness with the CPU path is not claimed: the limb arithmetic is exact
//! only up to the reference's own renormalisation, and the C transliteration has
//! to be reviewed against [`mps_emu64`] on a machine with the CANN toolchain.
//! The parity tests compare the backends within a relative tolerance.
//!
//! # Buffers
//!
//! Every device buffer lives as long as the stage and only ever grows
//! ([`LimbBuffer::ensure`], [`Buffer::ensure`]), so a steady-state pipeline
//! performs no allocation at all: one upload of the host arrays, three kernels,
//! one synchronisation, two read-backs.

use std::sync::Arc;

use mps_gpu_abi as abi;

use crate::acl::{self, Args, Buffer, Kernel, LimbBuffer};
use crate::binary;
use crate::device::{Runtime, Status};

/// The fluid device: three kernels plus the buffers a step needs.
pub struct FluidDevice {
    /// The device every buffer of this stage was allocated on.
    runtime: Arc<Runtime>,
    gather: Kernel,
    density: Kernel,
    force: Kernel,
    pos_mass: LimbBuffer,
    vel: LimbBuffer,
    rho_pres: LimbBuffer,
    acc: LimbBuffer,
    cells: Buffer,
    offsets: Buffer,
    neighbors: Buffer,
    bucket_len: Buffer,
    cell_starts: Buffer,
}

impl FluidDevice {
    /// Build the stage on a device that was already probed.
    ///
    /// The probe is the expensive half (library load, device, context, kernel
    /// binaries), and the handle builds this stage eagerly so it can describe the
    /// device without opening a second one.
    pub fn with_runtime(runtime: Arc<Runtime>) -> Result<Self, Status> {
        let context = Arc::clone(runtime.context());
        let gather = binary::load_kernel(&context, binary::FLUID_GATHER)?;
        let density = binary::load_kernel(&context, binary::FLUID_DENSITY)?;
        let force = binary::load_kernel(&context, binary::FLUID_FORCE)?;
        Ok(Self {
            runtime,
            gather,
            density,
            force,
            pos_mass: LimbBuffer::new(&context),
            vel: LimbBuffer::new(&context),
            rho_pres: LimbBuffer::new(&context),
            acc: LimbBuffer::new(&context),
            cells: Buffer::new(&context),
            offsets: Buffer::new(&context),
            neighbors: Buffer::new(&context),
            bucket_len: Buffer::new(&context),
            cell_starts: Buffer::new(&context),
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
        step: &abi::MpsFluidStepV2,
        out: &abi::MpsFluidOutV2,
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

        let params = step.params;
        let pos_mass = unsafe { acl::reals(step.pos_mass, n * 4) };
        let vel = unsafe { acl::reals(step.vel, n * 4) };
        let cells = unsafe { acl::words(step.cells, n * abi::CELLS_STRIDE as usize) };
        let offsets = unsafe { acl::words(step.offsets, n + 1) };
        let cell_count = step.cell_count as usize;
        let cell_starts = unsafe { acl::words(step.cell_starts, cell_count + 1) };
        let bucket_total = step.bucket_total.max(1) as usize;

        // ── Grow, then upload the three limb planes of every real array ──────
        self.pos_mass.ensure(n * 4)?;
        self.vel.ensure(n * 4)?;
        self.rho_pres.ensure(n * abi::FLUID_RHO_REALS as usize)?;
        self.acc.ensure(n * abi::FLUID_OUT_REALS as usize)?;
        self.cells.ensure((cells.len() * 4) as u64)?;
        self.offsets.ensure(((n + 1) * 4) as u64)?;
        self.neighbors.ensure((bucket_total * 4) as u64)?;
        self.bucket_len.ensure((n * 4) as u64)?;
        self.cell_starts.ensure(((cell_count + 1) * 4) as u64)?;

        self.pos_mass.upload(pos_mass)?;
        self.vel.upload(vel)?;
        self.cells.upload(acl::word_bytes(cells))?;
        self.offsets.upload(acl::word_bytes(offsets))?;
        self.cell_starts.upload(acl::word_bytes(cell_starts))?;
        // A stale length would make the read passes walk another step's bucket,
        // so the array is cleared every step; the gather overwrites what it uses.
        self.bucket_len.zero((n * 4) as u64)?;

        // ── Three kernels ────────────────────────────────────────────────────
        //
        // The argument order is the declaration order in `kernels/fluid.c`:
        // scalars first, then the three limb planes of every real array and the
        // addresses of the index tables.
        let [pos_hi, pos_mid, pos_lo] = self.pos_mass.ptrs();
        let mut gather_args = Args::default();
        gather_args
            .words(step.count)
            .real(params.h2)
            .address(pos_hi)
            .address(pos_mid)
            .address(pos_lo)
            .address(self.cells.ptr())
            .address(self.offsets.ptr())
            .address(self.neighbors.ptr())
            .address(self.cell_starts.ptr())
            .address(self.bucket_len.ptr());
        self.gather.launch(acl::blocks(step.count), &gather_args)?;

        let [rho_hi, rho_mid, rho_lo] = self.rho_pres.ptrs();
        let mut density_args = Args::default();
        density_args
            .words(step.count)
            .real(params.h2)
            .real(params.poly6_k)
            .real(params.gas_constant)
            .real(params.rest_density)
            .address(pos_hi)
            .address(pos_mid)
            .address(pos_lo)
            .address(self.offsets.ptr())
            .address(self.neighbors.ptr())
            .address(rho_hi)
            .address(rho_mid)
            .address(rho_lo)
            .address(self.bucket_len.ptr());
        self.density
            .launch(acl::blocks(step.count), &density_args)?;

        let [vel_hi, vel_mid, vel_lo] = self.vel.ptrs();
        let [acc_hi, acc_mid, acc_lo] = self.acc.ptrs();
        let mut force_args = Args::default();
        force_args
            .words(step.count)
            .real(params.h)
            .real(params.h2)
            .real(params.spiky_k)
            .real(params.visc_k)
            .real(params.coincident_epsilon)
            .address(pos_hi)
            .address(pos_mid)
            .address(pos_lo)
            .address(vel_hi)
            .address(vel_mid)
            .address(vel_lo)
            .address(rho_hi)
            .address(rho_mid)
            .address(rho_lo)
            .address(self.offsets.ptr())
            .address(self.neighbors.ptr())
            .address(self.bucket_len.ptr())
            .address(acc_hi)
            .address(acc_mid)
            .address(acc_lo);
        self.force.launch(acl::blocks(step.count), &force_args)?;

        // ── Read back rho/pressure and the pair accumulators ─────────────────
        let context = self.runtime.context();
        context.synchronize()?;
        let rho_dst = unsafe { acl::reals_mut(out.rho_pres, n * abi::FLUID_RHO_REALS as usize) };
        self.rho_pres.download_into(rho_dst)?;
        let acc_dst = unsafe { acl::reals_mut(out.acc, n * abi::FLUID_OUT_REALS as usize) };
        self.acc.download_into(acc_dst)?;
        Ok(())
    }
}
