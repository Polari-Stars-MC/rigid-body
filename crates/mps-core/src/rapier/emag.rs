//! Electromagnetism C ABI — thin `#[unsafe(no_mangle)]` wrappers around the
//! pure `mps_formula::electromagnetism` scalar helpers (Poynting, wave
//! propagation, antennas, impedance matching, coax, scattering, Faraday).
//!
//! Scalar results reuse [`crate::rapier::ffi::ffi_scalar`] (null `out` →
//! `Bool::FALSE`, `None` result → `Bool::FALSE`, otherwise writes and returns
//! `Bool::TRUE`). `transmission_line_input_impedance` writes two `f64`
//! outputs (real, imag).
//!
//! No `WorldHandle` / Rapier state is touched — these are pure calculators.
//! The Vec3-returning helpers (Biot–Savart, Poynting vector) and the existing
//! `em_*` FFI already live in `mps_formula::electromagnetism` and are not
//! re-wrapped here.
//!
//! Rust module name is `emag`; the exported C symbols are prefixed
//! `electromagnetism_`.
//!
//! NOTE: functions are written out explicitly (no macro) because cbindgen does
//! not expand declarative macros, so macro-generated `pub extern "C" fn`
//! items are silently omitted from `rigid_body.h`.

use crate::rapier::error::{
    ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, clear_error, ffi_guard, set_error,
};
use crate::rapier::ffi::{Bool, ffi_scalar};
use mps_formula::electromagnetism::*;

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_poynting_magnitude_plane_wave(
    e_field_magnitude: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || poynting_magnitude_plane_wave(e_field_magnitude))
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_phase_velocity(refractive_index: f64, out: *mut f64) -> Bool {
    ffi_scalar(out, || phase_velocity(refractive_index))
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_wavelength_in_medium(
    frequency: f64,
    refractive_index: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || wavelength_in_medium(frequency, refractive_index))
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_intrinsic_impedance(
    permeability: f64,
    permittivity: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || intrinsic_impedance(permeability, permittivity))
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_skin_depth(
    frequency: f64,
    permeability: f64,
    conductivity: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || skin_depth(frequency, permeability, conductivity))
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_vacuum_wavelength(frequency: f64, out: *mut f64) -> Bool {
    ffi_scalar(out, || vacuum_wavelength(frequency))
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_wave_frequency(wavelength: f64, out: *mut f64) -> Bool {
    ffi_scalar(out, || wave_frequency(wavelength))
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_dipole_radiation_resistance(
    dipole_length: f64,
    wavelength: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || {
        dipole_radiation_resistance(dipole_length, wavelength)
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_half_wave_dipole_directivity(out: *mut f64) -> Bool {
    ffi_scalar(out, || Some(half_wave_dipole_directivity()))
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_effective_aperture(
    gain_linear: f64,
    wavelength: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || effective_aperture(gain_linear, wavelength))
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_far_field_distance(
    antenna_size: f64,
    wavelength: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || far_field_distance(antenna_size, wavelength))
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_friis_power_received(
    transmit_power: f64,
    tx_gain: f64,
    rx_gain: f64,
    wavelength: f64,
    range: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || {
        friis_power_received(transmit_power, tx_gain, rx_gain, wavelength, range)
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_reflection_coefficient(
    load_impedance: f64,
    characteristic_impedance: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || {
        reflection_coefficient(load_impedance, characteristic_impedance)
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_vswr(reflection_coeff: f64, out: *mut f64) -> Bool {
    ffi_scalar(out, || vswr(reflection_coeff))
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_return_loss(reflection_coeff: f64, out: *mut f64) -> Bool {
    ffi_scalar(out, || return_loss(reflection_coeff))
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_quarter_wave_transformer(
    z0: f64,
    z_load: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || quarter_wave_transformer(z0, z_load))
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_coaxial_impedance(
    inner_diameter: f64,
    outer_diameter: f64,
    relative_permittivity: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || {
        coaxial_impedance(inner_diameter, outer_diameter, relative_permittivity)
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_coaxial_cutoff_frequency(
    inner_diameter: f64,
    outer_diameter: f64,
    relative_permittivity: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || {
        coaxial_cutoff_frequency(inner_diameter, outer_diameter, relative_permittivity)
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_rayleigh_scattering_cross_section(
    refractive_index: f64,
    diameter: f64,
    wavelength: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || {
        rayleigh_scattering_cross_section(refractive_index, diameter, wavelength)
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_faraday_rotation(
    verdet_constant: f64,
    magnetic_field: f64,
    path_length: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || {
        faraday_rotation(verdet_constant, magnetic_field, path_length)
    })
}

/// Transmission-line input impedance (lossless). Writes (real, imag) into
/// `out_real` / `out_imag`. Returns `Bool::FALSE` on invalid input or a null output.
#[unsafe(no_mangle)]
pub extern "C" fn electromagnetism_transmission_line_input_impedance(
    z0: f64,
    z_load_real: f64,
    z_load_imag: f64,
    phase_constant: f64,
    length: f64,
    out_real: *mut f64,
    out_imag: *mut f64,
) -> Bool {
    let a = ffi_scalar(out_real, || -> Option<f64> {
        transmission_line_input_impedance(z0, z_load_real, z_load_imag, phase_constant, length)
            .map(|(re, _)| re)
    });
    let b = ffi_scalar(out_imag, || -> Option<f64> {
        transmission_line_input_impedance(z0, z_load_real, z_load_imag, phase_constant, length)
            .map(|(_, im)| im)
    });
    if a == Bool::TRUE && b == Bool::TRUE {
        Bool::TRUE
    } else {
        Bool::FALSE
    }
}

// ── Tyndall effect / volumetric scattering ──────────────────────────────────
//
// Pure calculators; WorldHandle is never touched. The formulas live in
// `mps_formula::tyndall`, and this file only wraps them as a C ABI (same style as
// the em_* entries above).
//
// These entry points serve the Minecraft-side light-shaft rendering: the host gets
// the scattering coefficients, phase-function values and accumulated radiance along
// the line of sight, and decides by itself how to draw it. The physics layer does not
// care about rendering.

#[unsafe(no_mangle)]
pub extern "C" fn tyndall_size_parameter(diameter: f64, wavelength: f64, out: *mut f64) -> Bool {
    ffi_scalar(out, || {
        mps_formula::tyndall::size_parameter(diameter, wavelength)
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn tyndall_rayleigh_phase(cos_theta: f64, out: *mut f64) -> Bool {
    ffi_scalar(out, || mps_formula::tyndall::rayleigh_phase(cos_theta))
}

#[unsafe(no_mangle)]
pub extern "C" fn tyndall_henyey_greenstein_phase(cos_theta: f64, g: f64, out: *mut f64) -> Bool {
    ffi_scalar(out, || {
        mps_formula::tyndall::henyey_greenstein_phase(cos_theta, g)
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn tyndall_mie_scattering_efficiency(
    size_param: f64,
    refractive_index: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || {
        mps_formula::tyndall::mie_scattering_efficiency(size_param, refractive_index)
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn tyndall_beer_lambert_transmittance(
    sigma_ext: f64,
    number_density: f64,
    path_length: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || {
        mps_formula::tyndall::beer_lambert_transmittance(sigma_ext, number_density, path_length)
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn tyndall_optical_thickness(
    sigma_ext: f64,
    number_density: f64,
    path_length: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || {
        mps_formula::tyndall::optical_thickness(sigma_ext, number_density, path_length)
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn tyndall_single_scattering_albedo(
    sigma_sca: f64,
    sigma_ext: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || {
        mps_formula::tyndall::single_scattering_albedo(sigma_sca, sigma_ext)
    })
}

/// Accumulated single-scattering radiance along a line of sight; see `mps_formula::tyndall::inscatter_along_ray`.
#[unsafe(no_mangle)]
pub extern "C" fn tyndall_inscatter_along_ray(
    sigma_sca: f64,
    sigma_ext: f64,
    number_density: f64,
    phase: f64,
    light_intensity: f64,
    ray_length: f64,
    steps: u32,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || {
        mps_formula::tyndall::inscatter_along_ray(
            sigma_sca,
            sigma_ext,
            number_density,
            phase,
            light_intensity,
            ray_length,
            steps,
        )
    })
}

/// Tyndall visibility score (`0..=1`); the render layer can use it directly to modulate light-shaft brightness.
#[unsafe(no_mangle)]
pub extern "C" fn tyndall_visibility_score(
    sigma_sca: f64,
    sigma_ext: f64,
    number_density: f64,
    path_length: f64,
    g: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || {
        mps_formula::tyndall::tyndall_visibility(
            sigma_sca,
            sigma_ext,
            number_density,
            path_length,
            g,
        )
    })
}

// ── Spectral Tyndall ────────────────────────────────────────────────────────
//
// The scalar version can only make a light shaft "dimmer", whereas the per-channel
// version can make it "warmer" — after passing through thick smoke the blue light is
// scattered away first, so the shaft turns red, for the same reason a sunset does.
//
// It writes the three `f64`s `out_r` / `out_g` / `out_b`, and writes them only when
// all three succeed, to avoid a half-updated state.

#[unsafe(no_mangle)]
pub extern "C" fn tyndall_wavelength_to_rgb(
    wavelength: f64,
    out_r: *mut f64,
    out_g: *mut f64,
    out_b: *mut f64,
) -> Bool {
    if out_r.is_null() || out_g.is_null() || out_b.is_null() {
        set_error(ERR_NULL_POINTER, "tyndall_wavelength_to_rgb: out is null");
        return Bool::FALSE;
    }
    ffi_guard(
        Bool::FALSE,
        || match mps_formula::tyndall_spectral::wavelength_to_rgb(wavelength) {
            Some((r, g, b)) => {
                unsafe {
                    *out_r = r;
                    *out_g = g;
                    *out_b = b;
                }
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_wavelength_to_rgb: non-finite wavelength",
                );
                Bool::FALSE
            }
        },
    )
}

/// Build three-channel optical parameters from single-wavelength parameters (Mie scaling `σ ∝ λ^(-n)`).
///
/// `exponent` in `1.0~1.5` gives a Tyndall light shaft; `4.0` is the Rayleigh limit (strongly blue-shifted).
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn tyndall_spectral_optics_from_monochrome(
    sigma_sca: f64,
    sigma_ext: f64,
    mass: f64,
    wavelength_ref: f64,
    exponent: f64,
    out_sigma_sca: *mut f64,
    out_sigma_ext: *mut f64,
) -> Bool {
    if out_sigma_sca.is_null() || out_sigma_ext.is_null() {
        set_error(
            ERR_NULL_POINTER,
            "tyndall_spectral_optics_from_monochrome: out is null",
        );
        return Bool::FALSE;
    }
    ffi_guard(Bool::FALSE, || {
        match mps_formula::tyndall_spectral::SpectralOptics::from_monochrome(
            sigma_sca,
            sigma_ext,
            mass,
            wavelength_ref,
            exponent,
        ) {
            Some(o) => {
                // Write the 6 values in RGB order: sca_r, sca_g, sca_b, ext_r, ext_g, ext_b.
                unsafe {
                    *out_sigma_sca = o.sigma_sca_r;
                    *out_sigma_ext = o.sigma_ext_r;
                    *out_sigma_sca.add(1) = o.sigma_sca_g;
                    *out_sigma_ext.add(1) = o.sigma_ext_g;
                    *out_sigma_sca.add(2) = o.sigma_sca_b;
                    *out_sigma_ext.add(2) = o.sigma_ext_b;
                }
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_spectral_optics_from_monochrome: invalid arguments",
                );
                Bool::FALSE
            }
        }
    })
}

/// Per-channel scattered radiance of a uniform medium.
///
/// The six `sigma_*` are the R/G/B scattering and extinction cross-sections; `light_*` is the three-channel incident intensity.
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn tyndall_inscatter_spectral(
    sigma_sca_r: f64,
    sigma_sca_g: f64,
    sigma_sca_b: f64,
    sigma_ext_r: f64,
    sigma_ext_g: f64,
    sigma_ext_b: f64,
    mass: f64,
    number_density: f64,
    phase: f64,
    light_r: f64,
    light_g: f64,
    light_b: f64,
    ray_length: f64,
    steps: u32,
    out_r: *mut f64,
    out_g: *mut f64,
    out_b: *mut f64,
) -> Bool {
    if out_r.is_null() || out_g.is_null() || out_b.is_null() {
        set_error(ERR_NULL_POINTER, "tyndall_inscatter_spectral: out is null");
        return Bool::FALSE;
    }
    ffi_guard(Bool::FALSE, || {
        let optics = mps_formula::tyndall_spectral::SpectralOptics {
            sigma_sca_r,
            sigma_sca_g,
            sigma_sca_b,
            sigma_ext_r,
            sigma_ext_g,
            sigma_ext_b,
            mass,
        };
        let light = mps_formula::tyndall_spectral::SpectralLuminance {
            r: light_r,
            g: light_g,
            b: light_b,
        };
        match mps_formula::tyndall_spectral::inscatter_spectral(
            optics,
            number_density,
            phase,
            light,
            ray_length,
            steps,
        ) {
            Some(v) => {
                unsafe {
                    *out_r = v.r;
                    *out_g = v.g;
                    *out_b = v.b;
                }
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_inscatter_spectral: invalid arguments",
                );
                Bool::FALSE
            }
        }
    })
}

/// Per-channel transmittance.
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn tyndall_spectral_transmittance(
    sigma_ext_r: f64,
    sigma_ext_g: f64,
    sigma_ext_b: f64,
    sigma_sca_r: f64,
    sigma_sca_g: f64,
    sigma_sca_b: f64,
    mass: f64,
    number_density: f64,
    path_length: f64,
    out_r: *mut f64,
    out_g: *mut f64,
    out_b: *mut f64,
) -> Bool {
    if out_r.is_null() || out_g.is_null() || out_b.is_null() {
        set_error(
            ERR_NULL_POINTER,
            "tyndall_spectral_transmittance: out is null",
        );
        return Bool::FALSE;
    }
    ffi_guard(Bool::FALSE, || {
        let optics = mps_formula::tyndall_spectral::SpectralOptics {
            sigma_sca_r,
            sigma_sca_g,
            sigma_sca_b,
            sigma_ext_r,
            sigma_ext_g,
            sigma_ext_b,
            mass,
        };
        match mps_formula::tyndall_spectral::spectral_transmittance(
            optics,
            number_density,
            path_length,
        ) {
            Some(v) => {
                unsafe {
                    *out_r = v.r;
                    *out_g = v.g;
                    *out_b = v.b;
                }
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_spectral_transmittance: invalid arguments",
                );
                Bool::FALSE
            }
        }
    })
}
/// Accumulated radiance along a line of sight with multiple scattering.
///
/// With `orders = 1` it is bit-identical to `tyndall_inscatter_along_ray`; with `orders > 1` the higher-order scattering is summed as a geometric series, correcting the underestimate of thick media.
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn tyndall_inscatter_multiple(
    sigma_sca: f64,
    sigma_ext: f64,
    number_density: f64,
    phase: f64,
    light_intensity: f64,
    ray_length: f64,
    steps: u32,
    orders: u32,
    geometric_factor: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || {
        mps_formula::tyndall::inscatter_along_ray_multiple(
            sigma_sca,
            sigma_ext,
            number_density,
            phase,
            light_intensity,
            ray_length,
            steps,
            orders,
            geometric_factor,
        )
    })
}

/// Upper bound on the multiple-scattering order (for C-side probing).
#[unsafe(no_mangle)]
pub extern "C" fn tyndall_max_scatter_orders() -> u32 {
    ffi_guard(0, || mps_formula::tyndall::MAX_SCATTER_ORDERS)
}
/// **Exact solution** for the Mie scattering efficiency (Riccati–Bessel series).
///
/// More accurate than `tyndall_mie_scattering_efficiency` (a three-branch asymptotic form), at the cost of `O(n_max)` complex operations. Verified for `x > 1`; in the Rayleigh limit `x < 0.3` it deviates by roughly a factor 1.52, so use `tyndall_mie_scattering_efficiency_best` when quantitative accuracy matters.
#[unsafe(no_mangle)]
pub extern "C" fn tyndall_mie_scattering_efficiency_exact(
    size_param: f64,
    refractive_index: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || {
        mps_formula::tyndall::mie_scattering_efficiency_exact(size_param, refractive_index)
    })
}

/// Exact solution for the Mie extinction efficiency (satisfies the optical theorem `Q_ext == Q_sca` when there is no absorption).
#[unsafe(no_mangle)]
pub extern "C" fn tyndall_mie_extinction_efficiency_exact(
    size_param: f64,
    refractive_index: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || {
        mps_formula::tyndall::mie_extinction_efficiency_exact(size_param, refractive_index)
    })
}

/// Pick the Mie algorithm from the size parameter automatically (`x < 0.3` uses the asymptotic form, otherwise the exact solution).
///
/// **This is the recommended entry point**: it sidesteps the exact solution's deviation in the Rayleigh limit and spares the host from deciding which one to use.
#[unsafe(no_mangle)]
pub extern "C" fn tyndall_mie_scattering_efficiency_best(
    size_param: f64,
    refractive_index: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || {
        mps_formula::tyndall::mie_scattering_efficiency_best(size_param, refractive_index)
    })
}
/// The Mie efficiency triple `(Q_ext, Q_sca, Q_abs)` for a complex refractive index.
///
/// `refractive_index_imag` is the absorption coefficient `κ`: 0 = transparent particle, >0 = absorbing particle.
/// All three outputs are written only when **every one succeeds**.
#[unsafe(no_mangle)]
pub extern "C" fn tyndall_mie_efficiencies_complex(
    size_param: f64,
    refractive_index_real: f64,
    refractive_index_imag: f64,
    out_ext: *mut f64,
    out_sca: *mut f64,
    out_abs: *mut f64,
) -> Bool {
    if out_ext.is_null() || out_sca.is_null() || out_abs.is_null() {
        set_error(
            ERR_NULL_POINTER,
            "tyndall_mie_efficiencies_complex: out is null",
        );
        return Bool::FALSE;
    }
    ffi_guard(
        Bool::FALSE,
        || match mps_formula::tyndall::mie_efficiencies_complex(
            size_param,
            refractive_index_real,
            refractive_index_imag,
        ) {
            Some((q_ext, q_sca, q_abs)) => {
                unsafe {
                    *out_ext = q_ext;
                    *out_sca = q_sca;
                    *out_abs = q_abs;
                }
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_mie_efficiencies_complex: invalid arguments",
                );
                Bool::FALSE
            }
        },
    )
}

/// Single-scattering albedo for a complex refractive index, `ω = Q_sca / Q_ext`.
///
/// The exact counterpart of `ω` in the Mie formulas:
/// `1` = pure scattering, `→ 0` = strong absorption.
#[unsafe(no_mangle)]
pub extern "C" fn tyndall_single_scattering_albedo_complex(
    size_param: f64,
    refractive_index_real: f64,
    refractive_index_imag: f64,
    out: *mut f64,
) -> Bool {
    ffi_scalar(out, || {
        mps_formula::tyndall::single_scattering_albedo_complex(
            size_param,
            refractive_index_real,
            refractive_index_imag,
        )
    })
}
/// Compute three-channel spectral optical parameters from exact Mie scattering.
///
/// The inputs are **material parameters** (diameter, complex refractive index, density) and the outputs are six cross-sections.
/// The difference from `tyndall_spectral_optics_from_monochrome`: there the wavelength exponent has to be tuned by hand, whereas here the Mie equation is solved per channel, which automatically includes the oscillatory structure of the Mie regime.
///
/// The six `out_*` pointers are written only when **every one succeeds**.
///
/// # Safety
/// All six output pointers must be writable.
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn tyndall_spectral_optics_from_mie(
    diameter: f64,
    refractive_index_real: f64,
    refractive_index_imag: f64,
    density: f64,
    out_sca_r: *mut f64,
    out_sca_g: *mut f64,
    out_sca_b: *mut f64,
    out_ext_r: *mut f64,
    out_ext_g: *mut f64,
    out_ext_b: *mut f64,
) -> Bool {
    if out_sca_r.is_null()
        || out_sca_g.is_null()
        || out_sca_b.is_null()
        || out_ext_r.is_null()
        || out_ext_g.is_null()
        || out_ext_b.is_null()
    {
        set_error(
            ERR_NULL_POINTER,
            "tyndall_spectral_optics_from_mie: out is null",
        );
        return Bool::FALSE;
    }
    ffi_guard(
        Bool::FALSE,
        || match mps_formula::tyndall_spectral::SpectralOptics::from_mie(
            diameter,
            refractive_index_real,
            refractive_index_imag,
            density,
        ) {
            Some(o) => {
                unsafe {
                    *out_sca_r = o.sigma_sca_r;
                    *out_sca_g = o.sigma_sca_g;
                    *out_sca_b = o.sigma_sca_b;
                    *out_ext_r = o.sigma_ext_r;
                    *out_ext_g = o.sigma_ext_g;
                    *out_ext_b = o.sigma_ext_b;
                }
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_spectral_optics_from_mie: invalid arguments (diameter > 0, \
                     n > 0, kappa >= 0, density > 0)",
                );
                Bool::FALSE
            }
        },
    )
}
/// CIE 1931 colour-matching functions `(x̄, ȳ, z̄)`.
///
/// Uses the Wyman–Sloan–Shirley analytic fit, with an error of about 1% of the peak. `ȳ` is also the photometric function `V(λ)`.
/// All three outputs are written only when **every one succeeds**.
///
/// # Safety
/// All three output pointers must be writable.
#[unsafe(no_mangle)]
pub extern "C" fn tyndall_cie_color_matching(
    wavelength_nm: f64,
    out_x: *mut f64,
    out_y: *mut f64,
    out_z: *mut f64,
) -> Bool {
    if out_x.is_null() || out_y.is_null() || out_z.is_null() {
        set_error(ERR_NULL_POINTER, "tyndall_cie_color_matching: out is null");
        return Bool::FALSE;
    }
    ffi_guard(
        Bool::FALSE,
        || match mps_formula::tyndall_spectral::cie_color_matching(wavelength_nm) {
            Some((x, y, z)) => {
                unsafe {
                    *out_x = x;
                    *out_y = y;
                    *out_z = z;
                }
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_cie_color_matching: non-finite wavelength",
                );
                Bool::FALSE
            }
        },
    )
}

/// **Continuous-spectrum scattering in a uniform medium → linear sRGB**.
///
/// This is the physical upgrade of the three-discrete-wavelength version: it solves the Mie equation per wavelength and then integrates trapezoidally with the CIE 1931 matching functions, so the oscillatory structure of the Mie regime is integrated properly.
///
/// The output is **linear** sRGB; the display side still has to apply gamma encoding (approximately `v^(1/2.2)`).
///
/// # Parameters
/// * `diameter` particle diameter (m)
/// * `refractive_index_real` / `refractive_index_imag` complex refractive index (`κ = 0` is transparent)
/// * `number_density` number density (per m³)
/// * `phase` phase-function value (a forward-scattering Henyey–Greenstein value of 0.7~0.9 for Tyndall)
/// * `light_intensity` incident light intensity
/// * `ray_length` line-of-sight length (m)
/// * `steps` number of sample segments in the single-scattering integral
/// * `samples` number of spectral sample points (15~31 recommended)
///
/// # Safety
/// `out_r` / `out_g` / `out_b` must be writable.
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn tyndall_inscatter_rgb_uniform(
    diameter: f64,
    refractive_index_real: f64,
    refractive_index_imag: f64,
    number_density: f64,
    phase: f64,
    light_intensity: f64,
    ray_length: f64,
    steps: u32,
    samples: u32,
    out_r: *mut f64,
    out_g: *mut f64,
    out_b: *mut f64,
) -> Bool {
    if out_r.is_null() || out_g.is_null() || out_b.is_null() {
        set_error(
            ERR_NULL_POINTER,
            "tyndall_inscatter_rgb_uniform: out is null",
        );
        return Bool::FALSE;
    }
    ffi_guard(
        Bool::FALSE,
        || match mps_formula::tyndall_spectral::inscatter_rgb_uniform(
            diameter,
            refractive_index_real,
            refractive_index_imag,
            number_density,
            phase,
            light_intensity,
            ray_length,
            steps,
            samples,
        ) {
            Some(v) => {
                unsafe {
                    *out_r = v.r;
                    *out_g = v.g;
                    *out_b = v.b;
                }
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "tyndall_inscatter_rgb_uniform: invalid arguments",
                );
                Bool::FALSE
            }
        },
    )
}
