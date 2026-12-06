//! `cosmos` / `query` / `world`: 1 JNI entry.
//!
//! Purpose: spatial and numeric questions: casts, intersections, projections, evaluations.
//! Domain: the MPS module the entries drive.
//!
//! `cosmosHillRadiusFor` is the derived quantity a host asks *before* it decides
//! whether a satellite orbit is stable: the Hill sphere of `body` around the
//! world's central body, given the orbit it would fly. The central body's mass
//! comes from the source registered by `cosmosWorldSetCentralBody`, the
//! satellite mass from the rigid body itself, and the caller supplies the
//! semi-major axis and eccentricity. `NaN` means no central body, an invalid
//! handle or an illegal parameter — never a plausible-looking radius.

use crate::cosmos::support::*;
use crate::prelude::*;

jni_space!(double cosmosHillRadiusFor(long world, long body, double semi_major_axis, double eccentricity) {
    mps_cosmos::ffi::cosmos_hill_radius_for(
        world as isize as *const CosmosWorld,
        body as u64,
        semi_major_axis,
        eccentricity,
    )
});
