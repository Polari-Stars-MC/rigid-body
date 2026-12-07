//! Build-time kernel compilation for the Ascend backend.
//!
//! # What this does, and what it does when it cannot
//!
//! Ascend has no run-time compiler, so the kernels have to be built ahead of
//! time. This script looks for the CANN compiler - `ccec`, or `bisheng` for
//! Ascend C - on `PATH` and under `$ASCEND_HOME_PATH`/`$ASCEND_TOOLKIT_HOME`,
//! and when it finds one it compiles `kernels/*.c` for the target SoC and writes
//! a table of `include_bytes!` entries that the crate embeds.
//!
//! When it finds none, it compiles nothing, sets `cfg(no_cann_toolkit)` and says
//! so in a warning. The crate still builds and still loads: the probe then answers
//! `STATUS_BACKEND_UNAVAILABLE`, and a deployment can point `MPS_CANN_KERNEL` at
//! images compiled elsewhere. Nothing here is a hard error on a machine without
//! the toolkit, because that machine is the one this backend must not break.
//!
//! # Why three objects and seven entry points
//!
//! A stage's `.c` file declares its passes next to each other, so one compilation
//! per stage covers every name it provides. The table maps each of the seven entry
//! points onto the object of its stage, which means the fluid stage loads the same
//! image three times - once per pass - because `aclrtBinaryGetFunction` is a
//! per-load lookup. That costs a few kilobytes of device memory and keeps the
//! `MPS_CANN_KERNEL` contract simple: one file per entry point, or one file per
//! stage copied under each of its names.

use std::path::{Path, PathBuf};
use std::process::Command;

/// One row per entry point: the name AscendCL looks up, and the file providing it.
const KERNELS: [(&str, &str); 7] = [
    ("mps_fluid_gather", "fluid.c"),
    ("mps_fluid_density", "fluid.c"),
    ("mps_fluid_force", "fluid.c"),
    ("mps_soft_measure_edges", "soft.c"),
    ("mps_soft_project_particles", "soft.c"),
    ("mps_rigid_solve_points", "rigid.c"),
    ("mps_rigid_scatter_bodies", "rigid.c"),
];

/// The architecture the kernels are compiled for when the environment says
/// nothing: `dav-c220` is the vector core of the Ascend 910B/310P family, the
/// parts CANN deployments actually run on.
const DEFAULT_SOC_ARCH: &str = "dav-c220";

/// The compiler names to look for, in preference order.
const COMPILERS: [&str; 2] = ["ccec", "bisheng"];

fn main() {
    println!("cargo:rerun-if-changed=kernels");
    for variable in [
        "MPS_CANN_KERNEL",
        "MPS_CANN_CC",
        "MPS_CANN_SOC_ARCH",
        "ASCEND_HOME_PATH",
        "ASCEND_TOOLKIT_HOME",
    ] {
        println!("cargo:rerun-if-env-changed={variable}");
    }

    let Some(compiler) = find_compiler() else {
        println!("cargo:rustc-cfg=no_cann_toolkit");
        println!(
            "cargo:warning=mps-cann: no CANN toolchain ({}) found on PATH or under \
             ASCEND_HOME_PATH/ASCEND_TOOLKIT_HOME, so no kernel binary is embedded. The library \
             still builds and probes as STATUS_BACKEND_UNAVAILABLE; set MPS_CANN_KERNEL to a \
             directory of precompiled kernels to run on a real device.",
            COMPILERS.join("/")
        );
        return;
    };

    let out_dir = PathBuf::from(env("OUT_DIR"));
    let object_dir = out_dir.join("kernels");
    create_dir(&object_dir);

    let mut compiled: Vec<(&str, PathBuf)> = Vec::new();
    for (_, source) in KERNELS {
        if compiled.iter().any(|(built, _)| *built == source) {
            continue;
        }
        let object = object_dir.join(format!("{}.o", source.replace('.', "_")));
        compile(
            &compiler,
            Path::new("kernels").join(source).as_path(),
            &object,
        );
        compiled.push((source, object));
    }

    let mut table = String::from("[\n");
    for (kernel, source) in KERNELS {
        let (_, object) = compiled
            .iter()
            .find(|(built, _)| *built == source)
            .expect("every entry point has a compiled source");
        table.push_str(&format!(
            "    (\"{kernel}\", include_bytes!({object:?})),\n"
        ));
    }
    table.push_str("]\n");
    write(&out_dir.join("built_in.rs"), &table);
}

/// Compile one translation unit into an object for the target SoC.
///
/// A compiler that is present but refuses the source is a hard build error with
/// its own diagnostics attached: the toolkit was found, so silence would leave a
/// library that claims to embed kernels it does not have.
fn compile(compiler: &Path, source: &Path, object: &Path) {
    let mut command = Command::new(compiler);
    command
        .arg("-c")
        .arg("-O2")
        .arg(format!("--cce-aicore-arch={}", soc_arch()))
        // The sources use the Ascend C++ dialect (`__global__`, `__aicore__`,
        // `GM_ADDR`), which the driver only accepts for `.c` input under `-xcce`.
        .arg("-xcce")
        .arg("-o")
        .arg(object)
        .arg(source);
    for include in include_dirs() {
        command.arg("-I").arg(include);
    }
    let output = match command.output() {
        Ok(output) => output,
        Err(error) => panic!(
            "mps-cann: could not run {} to compile {}: {error}",
            compiler.display(),
            source.display()
        ),
    };
    if !output.status.success() {
        panic!(
            "mps-cann: {} failed to compile {}:\n{}",
            compiler.display(),
            source.display(),
            String::from_utf8_lossy(&output.stderr)
        );
    }
}

/// The compiler to use, if this machine has one.
fn find_compiler() -> Option<PathBuf> {
    if let Ok(explicit) = std::env::var("MPS_CANN_CC") {
        let explicit = PathBuf::from(explicit);
        if explicit.is_file() {
            return Some(explicit);
        }
    }
    for name in COMPILERS {
        if let Some(found) = on_path(name) {
            return Some(found);
        }
    }
    // A toolkit that is installed but not on `PATH` still has its compiler next
    // to its runtime, which is where a build script is allowed to look.
    for variable in ["ASCEND_HOME_PATH", "ASCEND_TOOLKIT_HOME"] {
        let Ok(root) = std::env::var(variable) else {
            continue;
        };
        for name in COMPILERS {
            for relative in ["bin", "compiler/ccec_compiler/bin"] {
                let candidate = PathBuf::from(&root).join(relative).join(name);
                if candidate.is_file() {
                    return Some(candidate);
                }
            }
        }
    }
    None
}

/// Find an executable by name on `PATH`.
fn on_path(name: &str) -> Option<PathBuf> {
    let path = std::env::var_os("PATH")?;
    for directory in std::env::split_paths(&path) {
        let candidate = directory.join(name);
        if candidate.is_file() {
            return Some(candidate);
        }
    }
    None
}

/// The include directories a kernel needs, when the toolkit says where they are.
fn include_dirs() -> Vec<PathBuf> {
    let mut directories = Vec::new();
    for variable in ["ASCEND_HOME_PATH", "ASCEND_TOOLKIT_HOME"] {
        let Ok(root) = std::env::var(variable) else {
            continue;
        };
        for relative in ["include", "runtime/include", "compiler/tikcpp/tikcfw"] {
            let candidate = PathBuf::from(&root).join(relative);
            if candidate.is_dir() {
                directories.push(candidate);
            }
        }
    }
    directories
}

/// The SoC architecture the kernels are compiled for.
fn soc_arch() -> String {
    std::env::var("MPS_CANN_SOC_ARCH").unwrap_or_else(|_| DEFAULT_SOC_ARCH.to_string())
}

/// Read a variable cargo always sets for a build script.
fn env(name: &str) -> String {
    std::env::var(name).unwrap_or_else(|_| panic!("mps-cann: {name} is not set"))
}

/// Create a build directory in `OUT_DIR`.
fn create_dir(directory: &Path) {
    if let Err(error) = std::fs::create_dir_all(directory) {
        panic!(
            "mps-cann: could not create {}: {error}",
            directory.display()
        );
    }
}

/// Write the generated table into `OUT_DIR`.
fn write(path: &Path, contents: &str) {
    if let Err(error) = std::fs::write(path, contents) {
        panic!("mps-cann: could not write {}: {error}", path.display());
    }
}
