//! `cosmos` / `query` / `world`: 4 JNI entries.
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

use mps_cosmos::ffi::{CosmosBeltParticle, CosmosBeltSpec};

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

// ── Belts: a rock population derived on demand, never stored per body ──
// A belt is an orbit family plus a seed: `index` always yields the same body, so
// a host draws a hundred thousand asteroids from one 112-byte description
// instead of inserting a hundred thousand rigid bodies.
jni_space!(int cosmosBeltValidate(long spec) {
    mps_cosmos::ffi::cosmos_belt_validate(spec as *const CosmosBeltSpec) as jint
});

jni_space!(int cosmosBeltParticle(long spec, long index, long out_particle) {
    mps_cosmos::ffi::cosmos_belt_particle(
        spec as *const CosmosBeltSpec,
        index as u64,
        pm::<CosmosBeltParticle>(out_particle),
    ) as jint
});

jni_space!(int cosmosBeltParticlesNear(long spec, int frame, double x, double y, double z, double radius_m, int budget, long out_particles, int capacity, long out_written) {
    mps_cosmos::ffi::cosmos_belt_particles_near(
        spec as *const CosmosBeltSpec,
        frame as u32,
        x,
        y,
        z,
        radius_m,
        checked_u32_from_jint(budget),
        pm::<CosmosBeltParticle>(out_particles),
        checked_u32_from_jint(capacity),
        pm::<u32>(out_written),
    ) as jint
});
