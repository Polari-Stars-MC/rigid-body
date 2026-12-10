//! `anvilkit` / `query` / `anvilkit`: 3 JNI entries.
//!
//! Purpose: spatial and numeric questions: casts, intersections, projections, evaluations.
//! Domain: the material formulas that ship with the anvilkit bridge. They take no
//! world, so they stay next to the bridge that owns their C symbols.

#[cfg(feature = "anvilkit-bridge")]
use crate::prelude::*;

#[cfg(feature = "anvilkit-bridge")]
jni!(boolean materialStressStrainLinear(long material, double strain, double delta_temperature, long out_report) {
    match read_arg(p::<MaterialProperties>(material)) {
        Some(value) => ak::material_stress_strain_linear(value, strain, delta_temperature, pm::<StressStrainReport>(out_report)).0 as jbyte,
        None => 0,
    }
});

#[cfg(feature = "anvilkit-bridge")]
jni!(double materialElasticCollisionRelativeSpeed(double relative_normal_speed, double restitution) {
    ak::material_elastic_collision_relative_speed(relative_normal_speed, restitution)
});

#[cfg(feature = "anvilkit-bridge")]
jni!(boolean materialHertzContactForce(long material1, long material2, double radius1, double radius2, double penetration, double penetration_rate, double damping, long out_report) {
    match (read_arg(p::<MaterialProperties>(material1)), read_arg(p::<MaterialProperties>(material2))) {
        (Some(first), Some(second)) => ak::material_hertz_contact_force(first, second, radius1, radius2, penetration, penetration_rate, damping, pm::<HertzContactReport>(out_report)).0 as jbyte,
        _ => 0,
    }
});
