//! `rapier` / `query` / `tyndall`: 8 JNI entries.
//!
//! Purpose: spatial and numeric questions: casts, intersections, projections, evaluations.
//! Domain: the MPS module the entries drive.
//!
//! The Tyndall/scattering family answers "how much light scatters along this
//! line of sight through that particle cloud". They all read the particles
//! **straight out of the world** (`source` 0 = fluid, 1 = granular body, plus
//! the source id), so the order matters: `fluidStep` / `worldStep` first, then
//! scatter, or the integration sees last frame's cloud.
//!
//! `tyndallSourceAbiVersion` lives in the `abi` / `diagnostics` leaf, next to
//! the other version probes.

use crate::prelude::*;

jni!(int tyndallCollectParticles(long world, int source, int id, long out, int capacity) {
    ts::tyndall_collect_particles(
        wcp(world),
        source as u32,
        id_from_jint(id),
        pm::<Vec3>(out),
        checked_u32_from_jint(capacity),
    ) as jint
});

jni!(boolean tyndallDensityFromWorld(long world, int source, int id, double qx, double qy, double qz, double smoothing_radius, long out_density) {
    ts::tyndall_density_from_world(
        wcp(world),
        source as u32,
        id_from_jint(id),
        v3(qx, qy, qz),
        smoothing_radius,
        pm::<f64>(out_density),
    )
    .0 as jbyte
});

jni!(boolean tyndallBoundsFromWorld(long world, int source, int id, long out_min, long out_max) {
    ts::tyndall_bounds_from_world(
        wcp(world),
        source as u32,
        id_from_jint(id),
        pm::<Vec3>(out_min),
        pm::<Vec3>(out_max),
    )
    .0 as jbyte
});

jni!(boolean tyndallInscatterFromWorld(long world, int source, int id, double ox, double oy, double oz, double dx, double dy, double dz, double length, double smoothing_radius, double sigma_sca, double sigma_ext, double phase, double light_intensity, int steps, long out) {
    ts::tyndall_inscatter_from_world(
        wcp(world),
        source as u32,
        id_from_jint(id),
        v3(ox, oy, oz),
        v3(dx, dy, dz),
        length,
        smoothing_radius,
        sigma_sca,
        sigma_ext,
        phase,
        light_intensity,
        checked_u32_from_jint(steps),
        pm::<f64>(out),
    )
    .0 as jbyte
});

jni!(boolean tyndallInscatterFromWorldAccelerated(long world, int source, int id, double ox, double oy, double oz, double dx, double dy, double dz, double length, double smoothing_radius, double sigma_sca, double sigma_ext, double phase, double light_intensity, int steps, long out) {
    ts::tyndall_inscatter_from_world_accelerated(
        wcp(world),
        source as u32,
        id_from_jint(id),
        v3(ox, oy, oz),
        v3(dx, dy, dz),
        length,
        smoothing_radius,
        sigma_sca,
        sigma_ext,
        phase,
        light_intensity,
        checked_u32_from_jint(steps),
        pm::<f64>(out),
    )
    .0 as jbyte
});

jni!(boolean tyndallSpectralFromWorld(long world, int source, int id, double ox, double oy, double oz, double dx, double dy, double dz, double length, double smoothing_radius, double sigma_sca_r, double sigma_sca_g, double sigma_sca_b, double sigma_ext_r, double sigma_ext_g, double sigma_ext_b, double phase, double light_r, double light_g, double light_b, int steps, long out_r, long out_g, long out_b) {
    ts::tyndall_spectral_from_world(
        wcp(world),
        source as u32,
        id_from_jint(id),
        v3(ox, oy, oz),
        v3(dx, dy, dz),
        length,
        smoothing_radius,
        sigma_sca_r,
        sigma_sca_g,
        sigma_sca_b,
        sigma_ext_r,
        sigma_ext_g,
        sigma_ext_b,
        phase,
        light_r,
        light_g,
        light_b,
        checked_u32_from_jint(steps),
        pm::<f64>(out_r),
        pm::<f64>(out_g),
        pm::<f64>(out_b),
    )
    .0 as jbyte
});

jni!(boolean tyndallSpectralFullFromWorld(long world, int source, int id, double ox, double oy, double oz, double dx, double dy, double dz, double length, double smoothing_radius, double sigma_sca_r, double sigma_sca_g, double sigma_sca_b, double sigma_ext_r, double sigma_ext_g, double sigma_ext_b, double phase, double light_r, double light_g, double light_b, int steps, int orders, double geometric_factor, long out_r, long out_g, long out_b) {
    ts::tyndall_spectral_full_from_world(
        wcp(world),
        source as u32,
        id_from_jint(id),
        v3(ox, oy, oz),
        v3(dx, dy, dz),
        length,
        smoothing_radius,
        sigma_sca_r,
        sigma_sca_g,
        sigma_sca_b,
        sigma_ext_r,
        sigma_ext_g,
        sigma_ext_b,
        phase,
        light_r,
        light_g,
        light_b,
        checked_u32_from_jint(steps),
        checked_u32_from_jint(orders),
        geometric_factor,
        pm::<f64>(out_r),
        pm::<f64>(out_g),
        pm::<f64>(out_b),
    )
    .0 as jbyte
});

jni!(boolean tyndallRgbFromWorld(long world, int source, int id, double diameter, double refractive_index_real, double refractive_index_imag, double ox, double oy, double oz, double dx, double dy, double dz, double length, double smoothing_radius, double phase, double light_intensity, int steps, int samples, long out_r, long out_g, long out_b) {
    ts::tyndall_rgb_from_world(
        wcp(world),
        source as u32,
        id_from_jint(id),
        diameter,
        refractive_index_real,
        refractive_index_imag,
        v3(ox, oy, oz),
        v3(dx, dy, dz),
        length,
        smoothing_radius,
        phase,
        light_intensity,
        checked_u32_from_jint(steps),
        checked_u32_from_jint(samples),
        pm::<f64>(out_r),
        pm::<f64>(out_g),
        pm::<f64>(out_b),
    )
    .0 as jbyte
});
