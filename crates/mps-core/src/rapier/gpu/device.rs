//! The host's [`GpuDevice`]: one device handle plus the library that owns it.
//!
//! # What this layer does, and what it deliberately does not
//!
//! The device only ever sees flat `f64`/`u32` arrays: the accumulation order and
//! every statistic stay in the fork, where they are testable without a driver.
//! This module therefore only *reinterprets* the fork's step structs as the
//! ABI's, calls the library, and translates a failing status back into a
//! [`GpuUnavailable`] carrying the library's own message. Nothing is narrowed on
//! the way in or out: the contract is `f64` end to end.
//!
//! # Ownership of the handle
//!
//! `mps_gpu_probe_v1` hands out a handle that carries one reference. The seam
//! lends the resulting `dyn GpuDevice` to exactly one pipeline, which keeps it for
//! as long as that pipeline runs on the device, so this type owns that single
//! reference and [`Drop`] releases it once. The library's `retain` entry point
//! exists because the dispatcher itself shares one device between the pipelines it
//! serves; the host has nothing to share, so it never retains.
//!
//! # Thread safety
//!
//! The trait requires `Send + Sync`, and neither is true of a raw handle by
//! itself. It is safe here for the reason it is safe in the dispatcher
//! (`crates/mps-gpu/src/lib.rs`): the host serialises every call behind its own
//! `Mutex` (each pipeline owns one `Arc<Mutex<Box<dyn GpuDevice>>>` and takes the
//! lock for a whole step), the library keeps its own reference count and its own
//! internal state, and the only shared field this type holds besides the handle is
//! an immutable [`GpuInfo`]. A `&self` method therefore never touches device state
//! concurrently with a `&mut self` one.

use mps_gpu_abi as abi;
use rapier3d::dynamics::gpu_host::{FluidOutput, FluidStep, GpuDevice, SoftOutput, SoftStep};
use rapier3d::prelude::particle_pipeline::{
    DeviceClass, GpuBackend, GpuInfo, GpuPrecision, GpuUnavailable, vendor_name,
};

use crate::rapier::gpu::loader::{self, Library};

/// A device owned by the host.
pub(crate) struct HostDevice {
    /// The library that produced the handle and owns every function below. Held
    /// as an `Arc` because it is process-wide and outlives this device.
    library: std::sync::Arc<Library>,
    /// The opaque handle. Only the library that produced it may touch it.
    handle: abi::DeviceHandle,
    /// The identity, built once at probe time so `info()` can borrow it.
    info: GpuInfo,
}

// See the module documentation: the host serialises calls, the library owns all
// device state, and the handle is never dereferenced here.
unsafe impl Send for HostDevice {}
unsafe impl Sync for HostDevice {}

impl HostDevice {
    /// Take ownership of a freshly probed handle.
    ///
    /// The `dyn GpuDevice` this becomes owns the handle's single reference, which
    /// is why nothing retains it and [`Drop`] releases it exactly once.
    pub(crate) fn new(
        library: std::sync::Arc<Library>,
        handle: abi::DeviceHandle,
        described: &abi::MpsGpuInfoV1,
    ) -> Self {
        Self {
            info: describe(described),
            library,
            handle,
        }
    }

    /// Translate a failing status, reading the library's message for it.
    fn check(&self, status: i32) -> Result<(), GpuUnavailable> {
        if status == abi::STATUS_OK {
            return Ok(());
        }
        let message = self.library.last_message(self.handle);
        Err(loader::unavailable(status, message))
    }
}

impl GpuDevice for HostDevice {
    fn info(&self) -> &GpuInfo {
        &self.info
    }

    fn fluid_step(
        &mut self,
        step: &FluidStep<'_>,
        out: &mut FluidOutput<'_>,
    ) -> Result<(), GpuUnavailable> {
        // The uniform block is copied field by field: its device layout is the
        // shaders' layout, so a cast between the two structs would make a change
        // on one side silent on the other.
        let params = abi::MpsKernelParamsV2 {
            h: step.params.h,
            h2: step.params.h2,
            poly6_k: step.params.poly6_k,
            spiky_k: step.params.spiky_k,
            visc_k: step.params.visc_k,
            gas_constant: step.params.gas_constant,
            rest_density: step.params.rest_density,
            count: step.params.count,
            pad0: 0,
            coincident_epsilon: step.params.coincident_epsilon,
            pad1: 0,
            pad2: 0,
        };
        let packed = abi::MpsFluidStepV2 {
            count: step.count,
            cells_stride: abi::CELLS_STRIDE,
            bucket_total: step.bucket_total,
            cell_count: step.cell_count,
            // Raw pointers into the caller's slices: the host guarantees they
            // stay valid for the whole call, which is the ABI's precondition.
            pos_mass: step.pos_mass.as_ptr(),
            vel: step.vel.as_ptr(),
            cells: step.cells.as_ptr(),
            offsets: step.offsets.as_ptr(),
            cell_starts: step.cell_starts.as_ptr(),
            params,
        };
        let mut packed_out = abi::MpsFluidOutV2 {
            rho_pres: out.rho_pres.as_mut_ptr(),
            acc: out.acc.as_mut_ptr(),
        };
        let status = unsafe { (self.library.fluid_step)(self.handle, &packed, &mut packed_out) };
        self.check(status)
    }

    fn soft_step(
        &mut self,
        step: &SoftStep<'_>,
        out: &mut SoftOutput<'_>,
    ) -> Result<(), GpuUnavailable> {
        let packed = abi::MpsSoftStepV2 {
            particle_count: step.particle_count,
            edge_count: step.edge_count,
            incidence_count: step.incidence_count,
            iterations: step.iterations,
            omega: step.omega,
            limit: step.limit,
            positions: step.positions.as_ptr(),
            inv_mass: step.inv_mass.as_ptr(),
            edge_ends: step.edge_ends.as_ptr(),
            edge_rest: step.edge_rest.as_ptr(),
            incidence_starts: step.incidence_starts.as_ptr(),
            incidence_entries: step.incidence_entries.as_ptr(),
        };
        let mut packed_out = abi::MpsSoftOutV2 {
            positions: out.positions.as_mut_ptr(),
        };
        let status = unsafe { (self.library.soft_step)(self.handle, &packed, &mut packed_out) };
        self.check(status)
    }
}

impl Drop for HostDevice {
    fn drop(&mut self) {
        if self.handle.is_null() {
            return;
        }
        // One reference, one release: the handle was built for this host by
        // `probe` and nothing else holds it. Dropping the `Arc<Library>` in the
        // same step cannot unmap anything, because the loader keeps every opened
        // library mapped for the process.
        unsafe { (self.library.release)(self.handle) };
    }
}

/// Build the fork's device identity from the ABI's description.
///
/// The vendor is derived from the PCI id rather than read out of
/// `MpsGpuInfoV1::vendor_name`, because the fork's field is a `&'static str`: an
/// owned string cannot be stored there, and the id-to-name table is the fork's own,
/// so the name matches whatever the rest of the report says about the same vendor.
fn describe(info: &abi::MpsGpuInfoV1) -> GpuInfo {
    GpuInfo {
        name: abi::read_text(&info.name).to_string(),
        backend: backend_of(info.backend),
        class: class_of(info.class),
        vendor: info.vendor,
        vendor_name: vendor_name(info.vendor),
        driver: abi::read_text(&info.driver).to_string(),
        precision: precision_of(info.precision),
        // A library that has nothing to say still has to describe the kernels it
        // built, so the contract's own workgroup size is the fallback.
        workgroup_size: if info.workgroup_size == 0 {
            abi::WORKGROUP_SIZE
        } else {
            info.workgroup_size
        },
    }
}

/// The graphics API behind one ABI `GpuBackend` discriminant.
///
/// The contract still publishes the seven API codes the host header names, so the
/// mapping stays total: Vulkan (the only one a version-2 backend reports), D3D12,
/// Metal, OpenGL, CUDA, CANN and OpenCL all have a fork variant. The extra codes
/// are published values, not live backends, so a report that receives one from a
/// stale library still prints a name instead of a guess.
///
/// `pub` because the mirror test pins the whole mapping without a device: an
/// API code that came back as "Vulkan" would name the wrong stack to a user, and
/// the two accelerator codes are exactly the ones a report used to get wrong.
pub fn backend_of(backend: u32) -> GpuBackend {
    match backend {
        abi::API_VULKAN => GpuBackend::Vulkan,
        abi::API_DX12 => GpuBackend::Dx12,
        abi::API_METAL => GpuBackend::Metal,
        abi::API_GL => GpuBackend::Gl,
        abi::API_CUDA => GpuBackend::Cuda,
        abi::API_CANN => GpuBackend::Cann,
        abi::API_OPENCL => GpuBackend::OpenCl,
        // A library that passed the version check cannot produce this.
        _ => GpuBackend::Vulkan,
    }
}

/// The adapter class behind one ABI `DeviceClass` discriminant.
///
/// The ABI publishes one code per fork variant, so this is a one-for-one
/// mapping. `pub` because the mirror pins the whole table without a device: a
/// code that came back as "integrated gpu" for a CPU device, or as "discrete"
/// for one the API did not classify, would misdescribe the machine in every
/// report.
pub fn class_of(class: u32) -> DeviceClass {
    match class {
        abi::DEVICE_CLASS_DISCRETE => DeviceClass::Discrete,
        abi::DEVICE_CLASS_INTEGRATED => DeviceClass::Integrated,
        abi::DEVICE_CLASS_VIRTUAL => DeviceClass::Virtual,
        abi::DEVICE_CLASS_SOFTWARE => DeviceClass::Software,
        abi::DEVICE_CLASS_UNKNOWN => DeviceClass::Unknown,
        // Every other code - including one a newer library may invent - means
        // "this build cannot say what kind of adapter it is", which is what
        // `Unknown` is for. Naming a specific class instead would be a guess.
        _ => DeviceClass::Unknown,
    }
}

/// The precision behind one ABI `GpuPrecision` discriminant.
fn precision_of(precision: u32) -> GpuPrecision {
    match precision {
        abi::PRECISION_F64 => GpuPrecision::F64,
        // Version 2 has no `f32` path, so an undefined code cannot mean one. The
        // honest default is the precision the contract requires.
        _ => GpuPrecision::F64,
    }
}
