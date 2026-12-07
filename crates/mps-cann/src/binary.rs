//! Where the seven kernel binaries come from.
//!
//! # Why the binary is the unit and not the source
//!
//! Ascend has no run-time compiler: a kernel is compiled ahead of time by the
//! CANN toolchain (`ccec`, or `bisheng` for Ascend C) into an object or binary
//! that AscendCL loads at run time. `mps-wgpu` compiles WGSL at run time and
//! `mps-cuda` compiles CUDA C with NVRTC, but there is no equivalent here, so the
//! kernels are looked for in two places and nowhere else:
//!
//! 1. the directory `MPS_CANN_KERNEL` names, one `<entry point>.o` or
//!    `<entry point>.bin` per kernel - the deployment case, where the toolchain
//!    ran on a build host and only the images were shipped;
//! 2. the images `build.rs` compiled and embedded, when the CANN toolchain was
//!    present on the machine that built this library.
//!
//! # Never pretend
//!
//! When neither exists the answer is `STATUS_BACKEND_UNAVAILABLE` with
//! [`MISSING_KERNEL`], the one text that says how to fix it. Nothing here
//! synthesises a kernel, degrades to a host implementation, or reports success: a
//! backend that cannot launch anything must look absent to the host so the
//! dispatcher can pick another one.

use std::borrow::Cow;
use std::path::PathBuf;
use std::sync::Arc;

use crate::acl::{Context, Kernel, Module};
use crate::device::{Status, unavailable};

/// The fluid pair stage's first pass.
pub const FLUID_GATHER: &str = "mps_fluid_gather";
/// The fluid pair stage's second pass.
pub const FLUID_DENSITY: &str = "mps_fluid_density";
/// The fluid pair stage's third pass.
pub const FLUID_FORCE: &str = "mps_fluid_force";
/// The soft stage's first pass.
pub const SOFT_MEASURE_EDGES: &str = "mps_soft_measure_edges";
/// The soft stage's second pass.
pub const SOFT_PROJECT_PARTICLES: &str = "mps_soft_project_particles";
/// The rigid stage's first pass.
pub const RIGID_SOLVE_POINTS: &str = "mps_rigid_solve_points";
/// The rigid stage's second pass.
pub const RIGID_SCATTER_BODIES: &str = "mps_rigid_scatter_bodies";

/// Every entry point this backend needs, in stage order.
pub const KERNELS: [&str; 7] = [
    FLUID_GATHER,
    FLUID_DENSITY,
    FLUID_FORCE,
    SOFT_MEASURE_EDGES,
    SOFT_PROJECT_PARTICLES,
    RIGID_SOLVE_POINTS,
    RIGID_SCATTER_BODIES,
];

/// The suffixes a precompiled kernel binary may use: an object as the toolchain
/// emits it, or a linked binary.
const SUFFIXES: [&str; 2] = [".o", ".bin"];

/// The environment variable that names a directory of precompiled kernels.
const KERNEL_DIRECTORY: &str = "MPS_CANN_KERNEL";

/// The answer when no kernel binary exists anywhere.
///
/// It is a fixed sentence, not a formatted one, because it is the whole remedy:
/// either ship the images or build where the toolchain is.
pub const MISSING_KERNEL: &str =
    "no CANN kernel binary: set MPS_CANN_KERNEL or build with the CANN toolkit";

/// One kernel binary, wherever it came from.
pub struct KernelBinary {
    /// The entry point the binary provides.
    pub kernel: &'static str,
    /// The image AscendCL loads.
    pub bytes: Cow<'static, [u8]>,
    /// The file the image came from, which `aclrtBinaryLoad` needs when the
    /// runtime has no in-memory loader.
    pub path: Option<PathBuf>,
}

/// Where a kernel binary was found.
enum Found {
    /// A precompiled image in the directory `MPS_CANN_KERNEL` names.
    File(PathBuf),
    /// An image `build.rs` compiled and embedded.
    BuiltIn(&'static [u8]),
}

/// Whether every entry point has a binary somewhere.
///
/// Only the location is checked, not the contents: the probe runs on every start
/// and reading seven objects to prove they exist would be wasted work, while a
/// load that fails is reported by [`load`] with the file and the reason.
pub fn check_available() -> Result<(), Status> {
    if KERNELS.iter().all(|kernel| locate(kernel).is_some()) {
        Ok(())
    } else {
        Err(unavailable(MISSING_KERNEL.to_string()))
    }
}

/// Read one kernel binary.
///
/// A directory that is set but incomplete falls through to the built-in images;
/// when neither has the entry point the answer is [`MISSING_KERNEL`].
pub fn load(kernel: &'static str) -> Result<KernelBinary, Status> {
    match locate(kernel) {
        Some(Found::BuiltIn(bytes)) => Ok(KernelBinary {
            kernel,
            bytes: Cow::Borrowed(bytes),
            path: None,
        }),
        Some(Found::File(path)) => {
            let bytes = std::fs::read(&path).map_err(|error| {
                unavailable(format!(
                    "the CANN kernel binary `{kernel}` could not be read from {}: {error}",
                    path.display()
                ))
            })?;
            Ok(KernelBinary {
                kernel,
                bytes: Cow::Owned(bytes),
                path: Some(path),
            })
        }
        None => Err(unavailable(MISSING_KERNEL.to_string())),
    }
}

/// Load one kernel binary and resolve its entry point.
pub fn load_kernel(context: &Arc<Context>, kernel: &'static str) -> Result<Kernel, Status> {
    let binary = load(kernel)?;
    let module = Module::load(context, &binary)?;
    module.kernel(kernel)
}

/// Find a kernel binary, most specific source first.
fn locate(kernel: &str) -> Option<Found> {
    if let Some(directory) = std::env::var_os(KERNEL_DIRECTORY) {
        let directory = PathBuf::from(directory);
        for suffix in SUFFIXES {
            let candidate = directory.join(format!("{kernel}{suffix}"));
            if candidate.is_file() {
                return Some(Found::File(candidate));
            }
        }
    }
    built_in(kernel).map(Found::BuiltIn)
}

/// The images `build.rs` compiled, when the CANN toolchain was present.
///
/// The generated file is an array literal of `(entry point, bytes)` pairs, which
/// keeps the mapping from the seven names to the compiled objects in the one
/// place that knows what it compiled.
#[cfg(not(no_cann_toolkit))]
fn built_in(kernel: &str) -> Option<&'static [u8]> {
    static TABLE: [(&str, &[u8]); KERNELS.len()] =
        include!(concat!(env!("OUT_DIR"), "/built_in.rs"));
    TABLE
        .iter()
        .find(|(entry, _)| *entry == kernel)
        .map(|(_, bytes)| *bytes)
}

/// Without a toolchain at build time nothing was compiled.
#[cfg(no_cann_toolkit)]
fn built_in(_kernel: &str) -> Option<&'static [u8]> {
    None
}
