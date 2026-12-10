//! `rapier` / `query` / `tyndall`: 29 JNI entries.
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

// Pure calculators. They never touch a world: the host asks how a uniform
// medium scatters, then decides how to draw it.

jni!(boolean tyndallSizeParameter(double diameter, double wavelength, long out) {
    em::tyndall_size_parameter(diameter, wavelength, pm::<f64>(out)).0 as jbyte
});

jni!(boolean tyndallRayleighPhase(double cos_theta, long out) {
    em::tyndall_rayleigh_phase(cos_theta, pm::<f64>(out)).0 as jbyte
});

jni!(boolean tyndallHenyeyGreensteinPhase(double cos_theta, double g, long out) {
    em::tyndall_henyey_greenstein_phase(cos_theta, g, pm::<f64>(out)).0 as jbyte
});

jni!(boolean tyndallMieScatteringEfficiency(double size_param, double refractive_index, long out) {
    em::tyndall_mie_scattering_efficiency(size_param, refractive_index, pm::<f64>(out)).0 as jbyte
});

jni!(boolean tyndallBeerLambertTransmittance(double sigma_ext, double number_density, double path_length, long out) {
    em::tyndall_beer_lambert_transmittance(sigma_ext, number_density, path_length, pm::<f64>(out)).0 as jbyte
});

jni!(boolean tyndallOpticalThickness(double sigma_ext, double number_density, double path_length, long out) {
    em::tyndall_optical_thickness(sigma_ext, number_density, path_length, pm::<f64>(out)).0 as jbyte
});

jni!(boolean tyndallSingleScatteringAlbedo(double sigma_sca, double sigma_ext, long out) {
    em::tyndall_single_scattering_albedo(sigma_sca, sigma_ext, pm::<f64>(out)).0 as jbyte
});

jni!(boolean tyndallInscatterAlongRay(double sigma_sca, double sigma_ext, double number_density, double phase, double light_intensity, double ray_length, int steps, long out) {
    em::tyndall_inscatter_along_ray(sigma_sca, sigma_ext, number_density, phase, light_intensity, ray_length, checked_u32_from_jint(steps), pm::<f64>(out)).0 as jbyte
});

jni!(boolean tyndallVisibilityScore(double sigma_sca, double sigma_ext, double number_density, double path_length, double g, long out) {
    em::tyndall_visibility_score(sigma_sca, sigma_ext, number_density, path_length, g, pm::<f64>(out)).0 as jbyte
});

jni!(boolean tyndallWavelengthToRgb(double wavelength, long out_r, long out_g, long out_b) {
    em::tyndall_wavelength_to_rgb(wavelength, pm::<f64>(out_r), pm::<f64>(out_g), pm::<f64>(out_b)).0 as jbyte
});

jni!(boolean tyndallSpectralOpticsFromMonochrome(double sigma_sca, double sigma_ext, double mass, double wavelength_ref, double exponent, long out_sigma_sca, long out_sigma_ext) {
    em::tyndall_spectral_optics_from_monochrome(sigma_sca, sigma_ext, mass, wavelength_ref, exponent, pm::<f64>(out_sigma_sca), pm::<f64>(out_sigma_ext)).0 as jbyte
});

jni!(boolean tyndallInscatterSpectral(double sigma_sca_r, double sigma_sca_g, double sigma_sca_b, double sigma_ext_r, double sigma_ext_g, double sigma_ext_b, double mass, double number_density, double phase, double light_r, double light_g, double light_b, double ray_length, int steps, long out_r, long out_g, long out_b) {
    em::tyndall_inscatter_spectral(sigma_sca_r, sigma_sca_g, sigma_sca_b, sigma_ext_r, sigma_ext_g, sigma_ext_b, mass, number_density, phase, light_r, light_g, light_b, ray_length, checked_u32_from_jint(steps), pm::<f64>(out_r), pm::<f64>(out_g), pm::<f64>(out_b)).0 as jbyte
});

jni!(boolean tyndallSpectralTransmittance(double sigma_ext_r, double sigma_ext_g, double sigma_ext_b, double sigma_sca_r, double sigma_sca_g, double sigma_sca_b, double mass, double number_density, double path_length, long out_r, long out_g, long out_b) {
    em::tyndall_spectral_transmittance(sigma_ext_r, sigma_ext_g, sigma_ext_b, sigma_sca_r, sigma_sca_g, sigma_sca_b, mass, number_density, path_length, pm::<f64>(out_r), pm::<f64>(out_g), pm::<f64>(out_b)).0 as jbyte
});

jni!(boolean tyndallInscatterMultiple(double sigma_sca, double sigma_ext, double number_density, double phase, double light_intensity, double ray_length, int steps, int orders, double geometric_factor, long out) {
    em::tyndall_inscatter_multiple(sigma_sca, sigma_ext, number_density, phase, light_intensity, ray_length, checked_u32_from_jint(steps), checked_u32_from_jint(orders), geometric_factor, pm::<f64>(out)).0 as jbyte
});

jni!(int tyndallMaxScatterOrders() {
    em::tyndall_max_scatter_orders() as jint
});

jni!(boolean tyndallMieScatteringEfficiencyExact(double size_param, double refractive_index, long out) {
    em::tyndall_mie_scattering_efficiency_exact(size_param, refractive_index, pm::<f64>(out)).0 as jbyte
});

jni!(boolean tyndallMieExtinctionEfficiencyExact(double size_param, double refractive_index, long out) {
    em::tyndall_mie_extinction_efficiency_exact(size_param, refractive_index, pm::<f64>(out)).0 as jbyte
});

jni!(boolean tyndallMieScatteringEfficiencyBest(double size_param, double refractive_index, long out) {
    em::tyndall_mie_scattering_efficiency_best(size_param, refractive_index, pm::<f64>(out)).0 as jbyte
});

jni!(boolean tyndallMieEfficienciesComplex(double size_param, double refractive_index_real, double refractive_index_imag, long out_ext, long out_sca, long out_abs) {
    em::tyndall_mie_efficiencies_complex(size_param, refractive_index_real, refractive_index_imag, pm::<f64>(out_ext), pm::<f64>(out_sca), pm::<f64>(out_abs)).0 as jbyte
});

jni!(boolean tyndallSingleScatteringAlbedoComplex(double size_param, double refractive_index_real, double refractive_index_imag, long out) {
    em::tyndall_single_scattering_albedo_complex(size_param, refractive_index_real, refractive_index_imag, pm::<f64>(out)).0 as jbyte
});

jni!(boolean tyndallSpectralOpticsFromMie(double diameter, double refractive_index_real, double refractive_index_imag, double density, long out_sca_r, long out_sca_g, long out_sca_b, long out_ext_r, long out_ext_g, long out_ext_b) {
    em::tyndall_spectral_optics_from_mie(diameter, refractive_index_real, refractive_index_imag, density, pm::<f64>(out_sca_r), pm::<f64>(out_sca_g), pm::<f64>(out_sca_b), pm::<f64>(out_ext_r), pm::<f64>(out_ext_g), pm::<f64>(out_ext_b)).0 as jbyte
});

jni!(boolean tyndallCieColorMatching(double wavelength_nm, long out_x, long out_y, long out_z) {
    em::tyndall_cie_color_matching(wavelength_nm, pm::<f64>(out_x), pm::<f64>(out_y), pm::<f64>(out_z)).0 as jbyte
});

jni!(boolean tyndallInscatterRgbUniform(double diameter, double refractive_index_real, double refractive_index_imag, double number_density, double phase, double light_intensity, double ray_length, int steps, int samples, long out_r, long out_g, long out_b) {
    em::tyndall_inscatter_rgb_uniform(diameter, refractive_index_real, refractive_index_imag, number_density, phase, light_intensity, ray_length, checked_u32_from_jint(steps), checked_u32_from_jint(samples), pm::<f64>(out_r), pm::<f64>(out_g), pm::<f64>(out_b)).0 as jbyte
});

// Characteristic impedance Z = density * sound_speed. `acoustics_acoustic_impedance`
// already returns Bool::FALSE (writes nothing) when density or sound speed is
// non-positive or non-finite, so a vacuum (density <= 0) is "no sound" for the
// caller: the boolean is 0 and `out` is left untouched.
jni!(boolean acousticPropagationFactor(double density, double sound_speed, long out) {
    mps_core::rapier::acoustics_ffi::acoustics_acoustic_impedance(density, sound_speed, pm::<f64>(out)).0 as jbyte
});
