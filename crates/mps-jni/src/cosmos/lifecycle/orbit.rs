//! `cosmos` / `lifecycle` / `orbit`: 1 JNI entry.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::cosmos::support::*;
use crate::prelude::*;

// Create a `CosmosWorld`.
//
// Parameters:
// - `dt`: integration step (seconds), valid range `0 < dt <= 10` (`MAX_STEP_DT` in `mps_cosmos::world`); a larger
//   dt is rejected by `cosmosWorldStep` with `-4`;
// - `solver_iterations`, `ccd_substeps`: rapier solver parameters;
// - `orbit_integration`: 0 = `RapierForce` (default), 1 = `Verlet`,
//   2 = `Yoshida4`, 3 = `Yoshida4Kahan`, 4 = `ForestRuth8`, 5 = `ForestRuth8Kahan`;
// - `verlet_substeps`: internal substep count of the Verlet path (>=1, only effective in `Verlet` mode);
// - `n_body_softening_sq`: n-body mutual-gravity softening term squared (m^2), 0 means no softening.
jni_space!(long cosmosWorldCreate(double dt, int solver_iterations, int ccd_substeps, int orbit_integration, int verlet_substeps, double n_body_softening_sq) {
    // Keep the JNI tag contract identical to `cosmos_world_create`: negative or
    // unknown values are invalid, rather than silently selecting RapierForce.
    // Match the signed JNI value directly because `u32_from_jint` intentionally
    // maps negative enum-like values to zero for legacy tag consumers.
    let orbit_integration = match orbit_integration {
        0 => OrbitIntegration::RapierForce,
        1 => OrbitIntegration::Verlet,
        2 => OrbitIntegration::Yoshida4,
        3 => OrbitIntegration::Yoshida4Kahan,
        4 => OrbitIntegration::ForestRuth8,
        5 => OrbitIntegration::ForestRuth8Kahan,
        _ => {
            er::set_error(er::ERR_INVALID_ARGUMENT, "orbit_integration must be 0..=5");
            return -1;
        }
    };
    let cfg = CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt,
        solver_iterations: checked_u32_from_jint(solver_iterations),
        ccd_substeps: checked_u32_from_jint(ccd_substeps),
        n_body_softening_sq,
        central_body: None,
        orbit_integration,
        verlet_substeps: checked_u32_from_jint(verlet_substeps).max(1),
        ..CosmosWorldConfig::default()
    };
    let real = Box::into_raw(Box::new(CosmosWorld::new(cfg)));
    // SAFETY: `real` is the unique result of `Box::into_raw` above. No other
    // owner or reference exists, and on success registration transfers its
    // ownership to the world registry behind a fresh handle shell.
    let handle = unsafe { mps_cosmos::ffi::cosmos_register_world(real) };
    if handle.is_null() {
        // Registration failed and left ownership of the real world with this
        // call, so release it before reporting failure.
        // SAFETY: `real` came from `Box::into_raw` above and was not registered.
        unsafe { drop(Box::from_raw(real)) };
    }
    ptr_or_fail(handle)
});
