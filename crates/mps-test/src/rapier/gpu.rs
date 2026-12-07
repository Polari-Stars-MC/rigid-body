//! Mirror of `mps-core/src/rapier/gpu`.
//!
//! The module itself is thin - a public face over `loader` and `device` - so this
//! mirror only checks the parts a caller can observe without a device: the
//! install flag is stable, a failed registration is reported rather than
//! swallowed, and the report never claims a library it does not have.
//!
//! The device-bearing behaviour (a real `dlopen`, a version mismatch, a missing
//! symbol) needs a fixture backend library; it is recorded in `devlog/POA.md` as
//! the follow-up that needs one.

use mps_core::rapier::gpu;

/// Installation is once per process and idempotent: the second call reports that
/// it changed nothing, which is what keeps a device factory from being swapped
/// under a running simulation.
#[test]
fn installing_the_device_factory_is_idempotent() {
    let first = gpu::install_host();
    let second = gpu::install_host();
    assert!(
        first || !second,
        "the seam accepts one factory: a later call must not report success"
    );
    // Whatever the first call answered, the seam is installed afterwards.
    gpu::ensure_installed();
    assert!(
        !gpu::install_host(),
        "a second install must report that it changed nothing"
    );
}

/// A world creation installs the factory, so a deployment that only ever calls
/// `world_create` still resolves the library instead of reporting a missing one.
#[test]
fn a_path_that_is_not_a_library_is_refused_with_a_reason() {
    let result = gpu::register_library(std::path::Path::new("no-such-directory/backend.dll"));
    let error = result.expect_err("a missing file must not register");
    assert!(!error.is_empty(), "the refusal carries a message");
}

/// The backend name is only ever reported when a library is really loaded: the
/// two answers have to agree, or a report would name a device that is not there.
#[test]
fn the_backend_name_is_only_present_when_a_library_is_available() {
    assert_eq!(gpu::available(), gpu::backend_name().is_some());
}
