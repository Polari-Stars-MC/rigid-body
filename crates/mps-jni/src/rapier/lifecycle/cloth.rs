//! `rapier` / `lifecycle` / `cloth`: 1 JNI entry.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// Cloth body (cloth.rs): rectangular grid + three spring families (structural/shear/bend); one call builds the whole cloth.
// Later operations such as wind / tearing / particle read-back reuse the softBody* bindings above (returning the same SoftBodyId).
jni!(long softClothCreate(long world, int cols, int rows, double spacing, double origin_x, double origin_y, double origin_z, double ux, double uy, double uz, double vx, double vy, double vz, double particle_mass, double stiffness, double damping, double shear_ratio, double bend_ratio, int pin_mode) {
    handle_or_fail(cl::soft_cloth_create(
        wm(world),
        cl::ClothDesc {
            cols: checked_u32_from_jint(cols),
            rows: checked_u32_from_jint(rows),
            spacing,
            origin: v3(origin_x, origin_y, origin_z),
            u_axis: v3(ux, uy, uz),
            v_axis: v3(vx, vy, vz),
            particle_mass,
            stiffness,
            damping,
            shear_ratio,
            bend_ratio,
            pin_mode: pin_mode as u32,
        },
    ) as u64)
});
