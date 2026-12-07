//! What the loader does when there is no GPU library to load, and what a caller
//! sees afterwards.
//!
//! These tests deliberately do not assume that this machine has no library: a
//! developer machine may well have one next to the test binary. Every assertion
//! is therefore "either a device was found, or the report says exactly why not" -
//! which is the contract the whole extraction is built on. The one thing that is
//! never allowed is the retired code `2` ("no gpu feature"), because the reason a
//! step stays on the CPU has to be the truth about this machine.

use mps_core::rapier::ffi::{Bool, Vec3, WorldHandle};
use mps_core::rapier::fluid_sph::{fluid_add_particle, fluid_create, fluid_step};
use mps_core::rapier::gpu;
use mps_core::rapier::particle_pipeline::{
    FluidBackendReport, MPS_FLUID_GPU_MODE_AUTO, MPS_FLUID_GPU_OK,
    MPS_FLUID_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE, MPS_FLUID_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED,
    MPS_FLUID_GPU_UNAVAILABLE_LIBRARY_MISSING, MPS_FLUID_GPU_UNAVAILABLE_NO_ADAPTER,
    fluid_get_backend, fluid_set_gpu_mode,
};
use mps_core::rapier::world::{world_create, world_destroy};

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

/// The module answers without panicking whatever the machine has, and its two
/// answers agree with each other.
#[test]
fn availability_reports_the_same_thing_as_the_backend_name() {
    let available = gpu::available();
    let name = gpu::backend_name();
    assert_eq!(
        available,
        name.is_some(),
        "a loaded library must be able to name itself, and an absent one must not"
    );
    if let Some(name) = name {
        assert!(!name.is_empty(), "a backend name is never empty");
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
        // A library was found and a device accepted the step: nothing else to
        // check here, the backend report owns the identity.
        assert_ne!(report.cpu_reason, MPS_FLUID_GPU_OK);
    } else {
        // No device: the reason has to name a real condition on this machine.
        assert!(
            matches!(
                report.cpu_reason,
                x if x == MPS_FLUID_GPU_UNAVAILABLE_LIBRARY_MISSING
                    || x == MPS_FLUID_GPU_UNAVAILABLE_NO_ADAPTER
                    || x == MPS_FLUID_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE
            ),
            "unexpected reason {} for a cpu step",
            report.cpu_reason
        );
        assert_eq!(report.has_device, Bool::FALSE);
    }
    world_destroy(world);
}
