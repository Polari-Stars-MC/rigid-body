//! `cosmos` / `query` / `world`: 9 JNI entries.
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
//!
//! `cosmosMeanMotion` / `cosmosMeanMotionRatio` / `cosmosEccentricityVector` /
//! `cosmosKozaiPeriod` are the JNI exits of the read-only orbit diagnostics
//! (`orbit_diagnostics`): pure functions of the numbers the host already has,
//! touching no world. Each takes an `out` address (a null one means "status
//! only") and returns `0` (`ERR_OK`) or an `ERR_*` code, so an illegal input is
//! a code rather than the internal `0` sentinel. `cosmosRocheLimitFor` is the
//! world-bound sibling of `cosmosHillRadiusFor`: the Roche-limit report of a
//! body against the world's central body (the tidal break-up distance), with
//! the satellite's density supplied by the caller.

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

// Mean motion n = sqrt(GM / a^3) (rad/s). Pure function of (gm, semi_major_axis);
// no world involved. `out_mean_motion` points at one f64 (null = status only).
// Returns 0 (ERR_OK) or ERR_INVALID_ARGUMENT for a non-positive / non-finite input.
jni_space!(int cosmosMeanMotion(double gm, double semi_major_axis, long out_mean_motion) {
    mps_cosmos::ffi::cosmos_mean_motion(
        gm,
        semi_major_axis,
        pm::<f64>(out_mean_motion),
    ) as jint
});

// Ratio n1/n2 of two mean motions (the mean-motion resonance ratio). Returns 0
// (ERR_OK) with the ratio in `out_ratio`, or ERR_INVALID_ARGUMENT when any of
// the four inputs is not finite and positive.
jni_space!(int cosmosMeanMotionRatio(double gm1, double semi_major_axis1, double gm2, double semi_major_axis2, long out_ratio) {
    mps_cosmos::ffi::cosmos_mean_motion_ratio(
        gm1,
        semi_major_axis1,
        gm2,
        semi_major_axis2,
        pm::<f64>(out_ratio),
    ) as jint
});

// Laplace-Runge-Lenz (eccentricity) vector of one state, written as a Vec3 to
// `out_vector` (3 f64; null = status only). Returns 0 (ERR_OK),
// ERR_INVALID_ARGUMENT for non-finite components or a non-positive gm. A radial
// state (no angular momentum) answers the zero vector with ERR_OK — the
// diagnostic's own answer, not an error.
jni_space!(int cosmosEccentricityVector(double position_x, double position_y, double position_z, double velocity_x, double velocity_y, double velocity_z, double gm, long out_vector) {
    mps_cosmos::ffi::cosmos_eccentricity_vector(
        position_x,
        position_y,
        position_z,
        velocity_x,
        velocity_y,
        velocity_z,
        gm,
        pm::<mps_formula::ffi::Vec3>(out_vector),
    ) as jint
});

// Kozai-Lidov period (s) of an inner binary perturbed by a third body, written
// to `out_period` (null = status only). Returns 0 (ERR_OK) or
// ERR_INVALID_ARGUMENT (a non-positive axis/mass, or an outer eccentricity
// outside [0, 1)).
jni_space!(int cosmosKozaiPeriod(double inner_semi_major_axis, double outer_semi_major_axis, double outer_eccentricity, double primary_mass, double tertiary_mass, long out_period) {
    mps_cosmos::ffi::cosmos_kozai_period(
        inner_semi_major_axis,
        outer_semi_major_axis,
        outer_eccentricity,
        primary_mass,
        tertiary_mass,
        pm::<f64>(out_period),
    ) as jint
});

// Roche-limit report of `body` against the world's central body (the tidal
// break-up distance), written as a RocheLimitReport (2 f64 + 2 Bool) to
// `out_report` (null = status only). Returns 0 (ERR_OK),
// ERR_INVALID_ARGUMENT (a stale world handle, a non-positive density, or no
// usable central body), ERR_NOT_FOUND for an unknown body handle and
// ERR_NULL_POINTER for a null world.
jni_space!(int cosmosRocheLimitFor(long world, long body, double secondary_density, long out_report) {
    mps_cosmos::ffi::cosmos_roche_limit_for(
        world as isize as *const CosmosWorld,
        body as u64,
        secondary_density,
        pm::<mps_formula::ffi::RocheLimitReport>(out_report),
    ) as jint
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

// A near-field sample draws `budget` candidates and writes at most `capacity`
// entries. Both are bounds next to a bare pointer, and `0` is a meaningful value
// for each ("sample nothing" / "write nothing"), so a negative one is refused
// here instead of collapsing to the no-op: the caller gets `-1` with
// `ERR_INVALID_ARGUMENT` in the error slot and no slot is written.
jni_space!(int cosmosBeltParticlesNear(long spec, int frame, double x, double y, double z, double radius_m, int budget, long out_particles, int capacity, long out_written) {
    let (Some(budget), Some(capacity)) = (count_from_jint(budget), count_from_jint(capacity)) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_belt_particles_near(
        spec as *const CosmosBeltSpec,
        frame as u32,
        x,
        y,
        z,
        radius_m,
        budget,
        pm::<CosmosBeltParticle>(out_particles),
        capacity,
        pm::<u32>(out_written),
    ) as jint
});
