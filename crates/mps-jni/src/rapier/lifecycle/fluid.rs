//! `rapier` / `lifecycle` / `fluid`: 6 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.
//!
//! The SPH fluid world is a *dense id* entity (`0..` with `u32::MAX` as the
//! failure sentinel), so every id here goes through [`id_or_fail`] instead of
//! [`handle_or_fail`]: the first fluid of a world is id 0, which a handle-style
//! contract would have reported as a failure.
//!
//! The force-field registrations return a `u64` field id whose C sentinel is
//! `u64::MAX`; the Java surface reports `-1` for it.

use crate::prelude::*;

/// `u64::MAX` is the C sentinel for "no field was registered"; Java sees `-1`.
fn field_or_fail(value: u64) -> jlong {
    if value == u64::MAX {
        -1
    } else {
        value as jlong
    }
}

jni!(int fluidCreate(long world, double gravity_x, double gravity_y, double gravity_z, double smoothing_radius, double gas_constant, double rest_density, double viscosity, double surface_tension) {
    id_or_fail(fs::fluid_create(
        wm(world),
        gravity_x,
        gravity_y,
        gravity_z,
        smoothing_radius,
        gas_constant,
        rest_density,
        viscosity,
        surface_tension,
    )) as jint
});

jni!(int fluidAddParticle(long world, int id, double x, double y, double z, double vx, double vy, double vz, double mass) {
    id_or_fail(fs::fluid_add_particle(
        wm(world),
        id_from_jint(id),
        x,
        y,
        z,
        vx,
        vy,
        vz,
        mass,
    )) as jint
});

// ── Force fields: one registration, applied to every particle of the pool ──
// `persistent = 1` re-applies the field every step until it is removed;
// `persistent = 0` applies it once and drops it at the end of that step.
jni!(long fluidForceFieldAddUniform(long world, int id, double ax, double ay, double az, int persistent) {
    field_or_fail(pp::fluid_force_field_add_uniform(
        wm(world),
        id_from_jint(id),
        v3(ax, ay, az),
        jb(persistent),
    ))
});

jni!(long fluidForceFieldAddWind(long world, int id, double vx, double vy, double vz, double rate, int persistent) {
    field_or_fail(pp::fluid_force_field_add_wind(
        wm(world),
        id_from_jint(id),
        v3(vx, vy, vz),
        rate,
        jb(persistent),
    ))
});

jni!(long fluidForceFieldAddPointGravity(long world, int id, double cx, double cy, double cz, double strength, double softening, int persistent) {
    field_or_fail(pp::fluid_force_field_add_point_gravity(
        wm(world),
        id_from_jint(id),
        v3(cx, cy, cz),
        strength,
        softening,
        jb(persistent),
    ))
});

jni!(long fluidForceFieldAddVortex(long world, int id, double cx, double cy, double cz, double ax, double ay, double az, double strength, int persistent) {
    field_or_fail(pp::fluid_force_field_add_vortex(
        wm(world),
        id_from_jint(id),
        v3(cx, cy, cz),
        v3(ax, ay, az),
        strength,
        jb(persistent),
    ))
});
