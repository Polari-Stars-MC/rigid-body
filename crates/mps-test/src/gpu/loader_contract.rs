//! What the loader does when there is no GPU library to load, and what a caller
//! sees afterwards.
//!
//! These tests deliberately do not assume that this machine has no library: a
//! developer machine may well have one next to the test binary. Every assertion
//! is therefore "either a device was found, or the report says exactly why not" -
//! which is the contract the whole extraction is built on. The one thing that is
//! never allowed is the retired code `2` ("no gpu feature"), because the reason a
//! step stays on the CPU has to be the truth about this machine.
//!
//! The contract the loader enforces is version 2: eleven device symbols, the
//! `f64` stage entries, and no rigid contact stage. Version 2 has no `f32` path,
//! so reason `5` (`PRECISION_MISMATCH`) means "no adapter here can execute the
//! 64-bit kernels", not "the host did not opt into a lossy device".

use mps_core::rapier::ffi::{Bool, Vec3, WorldHandle};
use mps_core::rapier::fluid_sph::{fluid_add_particle, fluid_create, fluid_step};
use mps_core::rapier::gpu;
use mps_core::rapier::particle_pipeline::{
    FluidBackendReport, MPS_FLUID_GPU_MODE_AUTO, MPS_FLUID_GPU_OK,
    MPS_FLUID_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE, MPS_FLUID_GPU_UNAVAILABLE_DISABLED,
    MPS_FLUID_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED, MPS_FLUID_GPU_UNAVAILABLE_LIBRARY_MISSING,
    MPS_FLUID_GPU_UNAVAILABLE_NO_ADAPTER, MPS_FLUID_GPU_UNAVAILABLE_PRECISION_MISMATCH,
    fluid_get_backend, fluid_set_gpu_mode,
};
use mps_core::rapier::world::{world_create, world_destroy};
use mps_gpu_abi as abi;

use super::code_only;

/// The host loader, read as text: what it refuses has to be the version-2
/// contract, and the refusal happens before any library function is called.
const LOADER_SOURCE: &str = include_str!("../../../mps-core/src/rapier/gpu/loader.rs");

/// The loader resolves the version-2 eleven-symbol contract as a unit.
///
/// It checks `ABI_VERSION` first and then every name in `DEVICE_SYMBOLS`, so a
/// v1 library - or a v2 one missing a single name - is refused as a whole
/// instead of failing on whichever stage changed, in the middle of a step. The
/// two stage names carry the `_v2` suffix and the rigid entry is gone.
#[test]
fn the_loader_enforces_the_version_two_eleven_symbol_contract() {
    assert_eq!(abi::ABI_VERSION, 2);
    assert_eq!(abi::DEVICE_SYMBOLS.len(), 11);
    assert!(abi::DEVICE_SYMBOLS.contains(&abi::SYM_FLUID_STEP));
    assert!(abi::DEVICE_SYMBOLS.contains(&abi::SYM_SOFT_STEP));
    assert_eq!(abi::SYM_FLUID_STEP, "mps_gpu_fluid_step_v2");
    assert_eq!(abi::SYM_SOFT_STEP, "mps_gpu_soft_step_v2");
    assert!(
        !abi::DEVICE_SYMBOLS
            .iter()
            .any(|name| name.contains("rigid")),
        "version 2 has no rigid stage symbol for the loader to require"
    );

    let source = code_only(LOADER_SOURCE);
    assert!(
        source.contains("for name in abi::DEVICE_SYMBOLS"),
        "the loader must resolve every published name, not a hand-written subset"
    );
    assert!(
        source.contains("version != abi::ABI_VERSION"),
        "the loader must refuse a library whose ABI version differs"
    );
    assert!(
        source.contains("abi::SYM_FLUID_STEP") && source.contains("abi::SYM_SOFT_STEP"),
        "the loader no longer resolves the two version-2 stage entries"
    );
    assert!(
        !source.contains("SYM_RIGID_STEP"),
        "the loader still resolves the removed rigid stage symbol"
    );
    // The pinned-library variable is part of the observable search contract; its
    // behaviour is unchanged by version 2.
    assert!(
        source.contains("pub const ENV_LIB: &str = \"MPS_GPU_LIB\";"),
        "the pinned-library environment variable changed"
    );
}

/// A gravity-free world, so nothing in the test depends on the force laws.
fn new_world() -> *mut WorldHandle {
    let world: *mut WorldHandle = world_create(Vec3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    });
    assert!(!world.is_null(), "world_create returned null");
    world
}

/// A cloud big enough to pass the default 512-particle threshold, so the GPU
/// policy actually probes for a device.
fn new_fluid(world: *mut WorldHandle) -> u32 {
    let id = fluid_create(world, 0.0, 0.0, 0.0, 1.0, 0.0, 1000.0, 0.0, 0.0);
    assert_ne!(id, u32::MAX, "fluid_create failed");
    let mut index = 0;
    for x in 0..8 {
        for y in 0..8 {
            for z in 0..8 {
                let position = [f64::from(x) * 0.5, f64::from(y) * 0.5, f64::from(z) * 0.5];
                assert_ne!(
                    fluid_add_particle(
                        world,
                        id,
                        position[0],
                        position[1],
                        position[2],
                        0.0,
                        0.0,
                        0.0,
                        1.0
                    ),
                    u32::MAX,
                    "fluid_add_particle failed at {index}"
                );
                index += 1;
            }
        }
    }
    id
}

/// A loaded library is not a device, and the two answers are separate calls.
///
/// The old version of this test compared `available()` with
/// `backend_name().is_some()`, which is true by construction: both read the same
/// loader state. The real contract has three parts - a device requires a
/// library, the reverse does not hold, and the backend a *device* came from is
/// only named once a probe succeeded - and each is asserted here.
#[test]
fn a_loaded_library_is_not_a_device() {
    let available = gpu::available();
    let ready = gpu::loader::device_ready();
    let device_backend = gpu::loader::device_backend_name();

    // A device cannot exist without a library: the loader is the only way one is
    // created, so a ready device implies a loaded library.
    if ready {
        assert!(
            available,
            "a device exists while no gpu library is loaded, which the loader cannot produce"
        );
    }

    // A library's own name is a statement about the file, and it is readable
    // before any device exists; it is not evidence of one.
    assert_eq!(
        available,
        gpu::backend_name().is_some(),
        "a loaded library must be able to name itself, and an absent one must not"
    );
    if let Some(name) = gpu::backend_name() {
        assert!(!name.is_empty(), "a backend name is never empty");
    }

    // A backend name in the device record is only written by a successful probe,
    // so it can never appear without one.
    match device_backend {
        Some(name) => {
            assert!(
                ready,
                "the device record names {name} while the last probe is recorded as failed"
            );
            assert!(!name.is_empty(), "a backend name is never empty");
        }
        // No successful probe so far. Either nothing is loaded, or a loaded
        // library refused a device, or the backend declines to name itself.
        None => {
            if ready {
                // The library answered OK but had no display name: valid, and
                // the reason `device_ready` is a separate question.
                assert!(available);
            }
        }
    }
}

/// Registering a path that does not exist is an error, not a panic and not a
/// silent success - and it leaves whatever was loaded before in place.
#[test]
fn registering_a_missing_path_fails_and_keeps_the_current_library() {
    let before = gpu::available();
    let error = gpu::register_library(std::path::Path::new(
        "this-directory-does-not-hold-a-gpu-library/gpu-backend.dll",
    ));
    assert!(error.is_err(), "a missing file must be refused");
    let message = error.unwrap_err();
    assert!(!message.is_empty(), "the refusal carries a reason");
    assert_eq!(
        gpu::available(),
        before,
        "a failed registration must not disturb a working library"
    );
}

/// Bytes that are not a library are refused with a reason instead of loading
/// something arbitrary.
#[test]
fn registering_garbage_bytes_fails_cleanly() {
    let before = gpu::available();
    let result = gpu::register_library_bytes(b"not a shared library, not even close", "garbage");
    assert!(result.is_err(), "garbage bytes must be refused");
    assert_eq!(gpu::available(), before);
}

// ── The temporary image policy ────────────────────────────────────────────────
//
// A backend can only be mapped from a file, so the registration by bytes writes
// one, and that file stays for the life of the process. The name is the content
// hash, which is what keeps a host that registers the same image on every start
// from leaving one full copy of the backend in the temporary directory per call.
//
// These tests use bytes that are deliberately not a library: the load itself then
// fails either way, and the file the bytes are written to - the part under test -
// is still written, because the write happens before the loader is asked.

/// Make the process temporary directory writable, and say whether it is.
///
/// A sandboxed test process can be denied write access to the system temporary
/// directory even though the file reads there work. The images are then put in a
/// scratch directory under the workspace `target/` instead; both halves of the
/// test go through [`std::env::temp_dir`], so redirecting it keeps them agreeing
/// with the loader.
fn ensure_writable_temp() {
    let probe = std::env::temp_dir().join("mps-gpu-write-probe");
    if std::fs::write(&probe, b"x").is_ok() {
        return;
    }
    let scratch = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("..")
        .join("target")
        .join("gpu-images");
    std::fs::create_dir_all(&scratch).expect("scratch directory for the images");
    // SAFETY: no other test reads the environment concurrently in a way that
    // matters; a reader either sees the system value or this one.
    unsafe {
        std::env::set_var("TEMP", &scratch);
        std::env::set_var("TMP", &scratch);
    }
    assert!(
        std::fs::write(std::env::temp_dir().join("mps-gpu-write-probe"), b"x").is_ok(),
        "neither the system temporary directory nor {} is writable",
        scratch.display()
    );
}

/// Two registrations of identical bytes land on **one** file; two different
/// images land on two.
#[test]
fn identical_images_share_one_temporary_file() {
    ensure_writable_temp();
    let image = b"content addressed image bytes, deliberately not a library";
    let other_image = b"a different image";
    let first = gpu::image_path(image, "fixture");
    let other = gpu::image_path(other_image, "fixture");
    // Neither image can load, so nothing maps them and both may be cleared to
    // give the test a known state (the files themselves stay after the run).
    let _ = std::fs::remove_file(&first);
    let _ = std::fs::remove_file(&other);

    // The address is the content: the same bytes cannot produce a second name.
    assert_eq!(
        first,
        gpu::image_path(image, "fixture"),
        "the name is derived from the bytes, not from a counter"
    );
    assert_ne!(first, other, "two images must not share a name");
    assert_eq!(
        first.parent(),
        Some(std::env::temp_dir().as_path()),
        "the images live in the temporary directory"
    );

    let _ = gpu::register_library_bytes(image, "fixture");
    assert!(first.is_file(), "{} was not written", first.display());
    assert_eq!(std::fs::read(&first).unwrap(), image.to_vec());

    // A file that already has the image's length is left alone: rewriting it
    // would truncate an image the loader may already have mapped, which Windows
    // refuses. A sentinel of the right length therefore survives a repeat.
    std::fs::write(&first, vec![0xAAu8; image.len()]).unwrap();
    let _ = gpu::register_library_bytes(image, "fixture");
    assert_eq!(
        std::fs::read(&first).unwrap(),
        vec![0xAAu8; image.len()],
        "the existing file was rewritten instead of reused"
    );

    // The other image gets its own file, with its own bytes.
    let _ = gpu::register_library_bytes(other_image, "fixture");
    assert!(other.is_file(), "{} was not written", other.display());
    assert_eq!(std::fs::read(&other).unwrap(), other_image.to_vec());
}

/// The path a library really came from is reported, so a host can find the
/// temporary images instead of guessing the directory's layout.
#[test]
fn the_loaded_path_is_reported_with_the_library() {
    assert_eq!(
        gpu::available(),
        gpu::library_path().is_some(),
        "a loaded library must report its file, an absent one must not"
    );
    if let Some(path) = gpu::library_path() {
        assert!(path.is_file(), "{} is not a file", path.display());
    }
}

/// The end of the chain: a world that asks for the GPU either gets one, or gets a
/// truthful reason. Code `2` - "no gpu feature" - must never come back, because
/// the feature no longer exists and the library's absence is code `10`.
#[test]
fn a_gpu_request_never_reports_the_retired_feature_code() {
    let world = new_world();
    let id = new_fluid(world);
    assert_eq!(
        fluid_set_gpu_mode(world, id, MPS_FLUID_GPU_MODE_AUTO),
        Bool::TRUE
    );
    assert_eq!(fluid_step(world, id, 1.0 / 60.0), Bool::TRUE);

    let mut report = FluidBackendReport::default();
    assert_eq!(fluid_get_backend(world, id, &mut report), Bool::TRUE);
    assert_ne!(
        report.cpu_reason, MPS_FLUID_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED,
        "the retired feature code must never be produced again"
    );

    if report.gpu == Bool::TRUE {
        // A library was found and a device accepted the step. The published
        // contract says `reason` is `MPS_FLUID_GPU_OK` exactly in that case: it
        // names why the *fallback* happened, so a step that used the device has
        // no fallback to name.
        assert_eq!(report.cpu_reason, MPS_FLUID_GPU_OK);
    } else {
        // No device: the reason has to name a real condition on this machine.
        // The precision code belongs in the list because version 2 requires an
        // adapter that can execute the `f64` kernels; a probe that reports `5`
        // is answering truthfully, not failing.
        assert!(
            matches!(
                report.cpu_reason,
                x if x == MPS_FLUID_GPU_UNAVAILABLE_LIBRARY_MISSING
                    || x == MPS_FLUID_GPU_UNAVAILABLE_NO_ADAPTER
                    || x == MPS_FLUID_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE
                    || x == MPS_FLUID_GPU_UNAVAILABLE_PRECISION_MISMATCH
                    || x == MPS_FLUID_GPU_UNAVAILABLE_DISABLED
            ),
            "unexpected reason {} for a cpu step",
            report.cpu_reason
        );
        assert_eq!(report.has_device, Bool::FALSE);
        if gpu::loader::device_ready() {
            // A device exists, so a CPU step cannot claim "there is no device".
            // What is left is the f64 precision refusal of a narrower adapter
            // policy, or a latch another test closed.
            assert!(
                report.cpu_reason == MPS_FLUID_GPU_UNAVAILABLE_PRECISION_MISMATCH
                    || report.cpu_reason == MPS_FLUID_GPU_UNAVAILABLE_DISABLED,
                "a device is ready but the step stayed on the cpu with reason {}",
                report.cpu_reason
            );
        }
    }
    world_destroy(world);
}
