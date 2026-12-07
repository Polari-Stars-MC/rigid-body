//! `spaceflight::perturbation` submodule — orbital perturbations (J2, atmospheric drag, solar radiation pressure, gravity gradient torque, Sagnac, atomic oxygen)
//!
//! Split out of the original 2610-line `spaceflight.rs`. See [`super`]
//! for the shared helpers (`finite`, `write_out`, `invalid_nan`, `cross`, `clamp_unit`)
//! and numeric constants (`EPS`, `SIGMA`, `SPEED_OF_LIGHT`, `PI/TAU`).
//! Every `extern "C" fn space_*` in this file retains its
//! `#[unsafe(no_mangle)]` name, signature, and behaviour — the crate-level
//! `pub use` in `super::mod` keeps ABI paths stable.

use crate::rapier::ffi::types::world_mut;

use super::*;

/// # Safety
/// `world` must be a valid pointer to a `WorldHandle` created by this library.
/// `out_acceleration` must be null or point to a valid, writable `Vec3`.
#[unsafe(no_mangle)]
pub extern "C" fn space_apply_atmospheric_drag_to_body(
    world: *mut WorldHandle,
    body_handle: RigidBodyHandleRaw,
    atmosphere_velocity: Vec3,
    density: f64,
    drag_coefficient: f64,
    area: f64,
    mass: f64,
    wake_up: Bool,
    out_acceleration: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !mass.is_finite() || mass <= 0.0 {
            set_error(ERR_INVALID_ARGUMENT, "invalid atmospheric drag body mass");
            return Bool::FALSE;
        }
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = world
            .inner
            .bodies
            .get_mut(unpack_rigid_body_handle(body_handle))
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        let velocity = vec3_from_rapier(body.linvel());
        let mut acceleration = Vec3::default();
        if space_atmospheric_drag_acceleration(
            velocity,
            atmosphere_velocity,
            density,
            drag_coefficient,
            area,
            mass,
            &mut acceleration,
        ) == Bool::FALSE
        {
            return Bool::FALSE;
        }
        body.add_force(vec3_to_rapier(acceleration) * mass, wake_up.0 != 0);
        write_optional_out(out_acceleration, acceleration);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
/// `world` must be a valid pointer to a `WorldHandle` created by this library.
/// `out_acceleration` must be null or point to a valid, writable `Vec3`.
#[unsafe(no_mangle)]
pub extern "C" fn space_apply_atmospheric_drag_to_body_flag(
    world: *mut WorldHandle,
    body_handle: RigidBodyHandleRaw,
    atmosphere_velocity: Vec3,
    density: f64,
    drag_coefficient: f64,
    area: f64,
    mass: f64,
    wake_up: Bool,
    out_acceleration: *mut Vec3,
) -> u8 {
    ffi_guard(0, || {
        space_apply_atmospheric_drag_to_body(
            world,
            body_handle,
            atmosphere_velocity,
            density,
            drag_coefficient,
            area,
            mass,
            wake_up,
            out_acceleration,
        )
        .0
    })
}

/// # Safety
/// `world` must be a valid pointer to a `WorldHandle` created by this library.
/// `out_torque` must be null or point to a valid, writable `Vec3`.
#[unsafe(no_mangle)]
pub extern "C" fn space_apply_gravity_gradient_torque_to_body(
    world: *mut WorldHandle,
    body_handle: RigidBodyHandleRaw,
    inertia_diag: Vec3,
    mu: f64,
    wake_up: Bool,
    out_torque: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = world
            .inner
            .bodies
            .get_mut(unpack_rigid_body_handle(body_handle))
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        let position = vec3_from_rapier(body.translation());
        let mut torque = Vec3::default();
        if space_gravity_gradient_torque(position, inertia_diag, mu, &mut torque) == Bool::FALSE {
            return Bool::FALSE;
        }
        body.add_torque(vec3_to_rapier(torque), wake_up.0 != 0);
        write_optional_out(out_torque, torque);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
/// `world` must be a valid pointer to a `WorldHandle` created by this library.
/// `out_torque` must be null or point to a valid, writable `Vec3`.
#[unsafe(no_mangle)]
pub extern "C" fn space_apply_gravity_gradient_torque_to_body_flag(
    world: *mut WorldHandle,
    body_handle: RigidBodyHandleRaw,
    inertia_diag: Vec3,
    mu: f64,
    wake_up: Bool,
    out_torque: *mut Vec3,
) -> u8 {
    ffi_guard(0, || {
        space_apply_gravity_gradient_torque_to_body(
            world,
            body_handle,
            inertia_diag,
            mu,
            wake_up,
            out_torque,
        )
        .0
    })
}

/// # Safety
/// `world` must be a valid pointer to a `WorldHandle` created by this library.
/// `out_acceleration` must be null or point to a valid, writable `Vec3`.
#[unsafe(no_mangle)]
pub extern "C" fn space_apply_j2_force_to_body(
    world: *mut WorldHandle,
    body_handle: RigidBodyHandleRaw,
    mu: f64,
    equatorial_radius: f64,
    j2: f64,
    mass: f64,
    wake_up: Bool,
    out_acceleration: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !mass.is_finite() || mass <= 0.0 {
            set_error(ERR_INVALID_ARGUMENT, "invalid J2 body mass");
            return Bool::FALSE;
        }
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = world
            .inner
            .bodies
            .get_mut(unpack_rigid_body_handle(body_handle))
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        let position = vec3_from_rapier(body.translation());
        let mut acceleration = Vec3::default();
        if space_j2_acceleration(position, mu, equatorial_radius, j2, &mut acceleration)
            == Bool::FALSE
        {
            return Bool::FALSE;
        }
        body.add_force(vec3_to_rapier(acceleration) * mass, wake_up.0 != 0);
        write_optional_out(out_acceleration, acceleration);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
/// `world` must be a valid pointer to a `WorldHandle` created by this library.
/// `out_acceleration` must be null or point to a valid, writable `Vec3`.
#[unsafe(no_mangle)]
pub extern "C" fn space_apply_j2_force_to_body_flag(
    world: *mut WorldHandle,
    body_handle: RigidBodyHandleRaw,
    mu: f64,
    equatorial_radius: f64,
    j2: f64,
    mass: f64,
    wake_up: Bool,
    out_acceleration: *mut Vec3,
) -> u8 {
    ffi_guard(0, || {
        space_apply_j2_force_to_body(
            world,
            body_handle,
            mu,
            equatorial_radius,
            j2,
            mass,
            wake_up,
            out_acceleration,
        )
        .0
    })
}

/// # Safety
/// `world` must be a valid pointer to a `WorldHandle` created by this library.
/// `out_acceleration` must be null or point to a valid, writable `Vec3`.
#[unsafe(no_mangle)]
pub extern "C" fn space_apply_solar_radiation_pressure_to_body(
    world: *mut WorldHandle,
    body_handle: RigidBodyHandleRaw,
    sun_direction: Vec3,
    solar_flux: f64,
    reflectivity: f64,
    area: f64,
    mass: f64,
    wake_up: Bool,
    out_acceleration: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !mass.is_finite() || mass <= 0.0 {
            set_error(ERR_INVALID_ARGUMENT, "invalid solar radiation body mass");
            return Bool::FALSE;
        }
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = world
            .inner
            .bodies
            .get_mut(unpack_rigid_body_handle(body_handle))
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        let mut acceleration = Vec3::default();
        if space_solar_radiation_pressure_acceleration(
            sun_direction,
            solar_flux,
            reflectivity,
            area,
            mass,
            &mut acceleration,
        ) == Bool::FALSE
        {
            return Bool::FALSE;
        }
        body.add_force(vec3_to_rapier(acceleration) * mass, wake_up.0 != 0);
        write_optional_out(out_acceleration, acceleration);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
/// `world` must be a valid pointer to a `WorldHandle` created by this library.
/// `out_acceleration` must be null or point to a valid, writable `Vec3`.
#[unsafe(no_mangle)]
pub extern "C" fn space_apply_solar_radiation_pressure_to_body_flag(
    world: *mut WorldHandle,
    body_handle: RigidBodyHandleRaw,
    sun_direction: Vec3,
    solar_flux: f64,
    reflectivity: f64,
    area: f64,
    mass: f64,
    wake_up: Bool,
    out_acceleration: *mut Vec3,
) -> u8 {
    ffi_guard(0, || {
        space_apply_solar_radiation_pressure_to_body(
            world,
            body_handle,
            sun_direction,
            solar_flux,
            reflectivity,
            area,
            mass,
            wake_up,
            out_acceleration,
        )
        .0
    })
}

/// Computes atmospheric density using the exponential scale-height model.
///
/// # Safety
/// This function takes no pointers and transfers no ownership; it is safe to call with
/// any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn space_atmospheric_density_scale_height(
    reference_density: f64,
    altitude: f64,
    reference_altitude: f64,
    scale_height: f64,
) -> f64 {
    ffi_guard(0.0, || {
        if !finite(&[
            reference_density,
            altitude,
            reference_altitude,
            scale_height,
        ]) || reference_density < 0.0
            || scale_height <= 0.0
        {
            return invalid_nan("invalid atmospheric density scale-height parameters");
        }
        clear_error();
        match mps_formula::spaceflight::perturbation::atmospheric_density_scale_height(
            reference_density,
            altitude,
            reference_altitude,
            scale_height,
        ) {
            Some(value) => value,
            None => invalid_nan("invalid atmospheric density scale-height parameters"),
        }
    })
}

/// # Safety
/// `out_acceleration` must be null or point to a valid, writable `Vec3`.
#[unsafe(no_mangle)]
pub extern "C" fn space_atmospheric_drag_acceleration(
    velocity: Vec3,
    atmosphere_velocity: Vec3,
    density: f64,
    drag_coefficient: f64,
    area: f64,
    mass: f64,
    out_acceleration: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(velocity)
            || !vec3_finite(atmosphere_velocity)
            || !finite(&[density, drag_coefficient, area, mass])
            || density < 0.0
            || drag_coefficient < 0.0
            || area < 0.0
            || mass <= 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid atmospheric drag parameters");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::perturbation::atmospheric_drag_acceleration(
            velocity,
            atmosphere_velocity,
            density,
            drag_coefficient,
            area,
            mass,
        ) {
            Some(value) => write_out(out_acceleration, value),
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid atmospheric drag parameters");
                Bool::FALSE
            }
        }
    })
}

/// # Safety
/// `out_erosion` must be null or point to a valid, writable `AtomicOxygenErosion`.
#[unsafe(no_mangle)]
pub extern "C" fn space_atomic_oxygen_erosion(
    fluence: f64,
    erosion_yield: f64,
    area: f64,
    density: f64,
    out_erosion: *mut AtomicOxygenErosion,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !finite(&[fluence, erosion_yield, area, density])
            || fluence < 0.0
            || erosion_yield < 0.0
            || area < 0.0
            || density < 0.0
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "invalid atomic oxygen erosion parameters",
            );
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::debris::atomic_oxygen_erosion(
            fluence,
            erosion_yield,
            area,
            density,
        ) {
            Some(value) => write_out(out_erosion, value),
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "invalid atomic oxygen erosion parameters",
                );
                Bool::FALSE
            }
        }
    })
}

/// # Safety
/// `out_torque` must be null or point to a valid, writable `Vec3`.
#[unsafe(no_mangle)]
pub extern "C" fn space_gravity_gradient_torque(
    position: Vec3,
    inertia_diag: Vec3,
    mu: f64,
    out_torque: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(position) || !vec3_finite(inertia_diag) || !mu.is_finite() || mu <= 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "invalid gravity-gradient torque parameters",
            );
            return Bool::FALSE;
        }
        let r = vec3_to_rapier(position);
        if r.length() <= EPS {
            set_error(ERR_INVALID_ARGUMENT, "gravity-gradient position is zero");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::rotation::gravity_gradient_torque(
            position,
            inertia_diag,
            mu,
        ) {
            Some(value) => write_out(out_torque, value),
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "invalid gravity-gradient torque parameters",
                );
                Bool::FALSE
            }
        }
    })
}

/// # Safety
/// `out_acceleration` must be null or point to a valid, writable `Vec3`.
#[unsafe(no_mangle)]
pub extern "C" fn space_j2_acceleration(
    position: Vec3,
    mu: f64,
    equatorial_radius: f64,
    j2: f64,
    out_acceleration: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(position)
            || !finite(&[mu, equatorial_radius, j2])
            || mu <= 0.0
            || equatorial_radius <= 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid J2 parameters");
            return Bool::FALSE;
        }
        if vec3_to_rapier(position).length() <= EPS {
            set_error(ERR_INVALID_ARGUMENT, "position magnitude is zero");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::perturbation::j2_acceleration(
            position,
            mu,
            equatorial_radius,
            j2,
        ) {
            Some(value) => write_out(out_acceleration, value),
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid J2 parameters");
                Bool::FALSE
            }
        }
    })
}

/// Computes the Sagnac phase rate of a ring interferometer.
///
/// # Safety
/// This function takes no pointers and transfers no ownership; it is safe to call with
/// any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn space_sagnac_phase_rate(area: f64, angular_rate: f64, wavelength: f64) -> f64 {
    ffi_guard(0.0, || {
        if !finite(&[area, angular_rate, wavelength]) || wavelength <= 0.0 {
            return invalid_nan("invalid Sagnac parameters");
        }
        clear_error();
        match mps_formula::spaceflight::perturbation::sagnac_phase_rate(
            area,
            angular_rate,
            wavelength,
        ) {
            Some(value) => value,
            None => invalid_nan("invalid Sagnac parameters"),
        }
    })
}

/// # Safety
/// `out_acceleration` must be null or point to a valid, writable `Vec3`.
#[unsafe(no_mangle)]
pub extern "C" fn space_solar_radiation_pressure_acceleration(
    sun_direction: Vec3,
    solar_flux: f64,
    reflectivity: f64,
    area: f64,
    mass: f64,
    out_acceleration: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(sun_direction)
            || !finite(&[solar_flux, reflectivity, area, mass])
            || solar_flux < 0.0
            || reflectivity < 0.0
            || area < 0.0
            || mass <= 0.0
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "invalid solar radiation pressure parameters",
            );
            return Bool::FALSE;
        }
        if vec3_to_rapier(sun_direction).try_normalize().is_none() {
            set_error(ERR_INVALID_ARGUMENT, "sun direction is zero");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::perturbation::solar_radiation_pressure_acceleration(
            sun_direction,
            solar_flux,
            reflectivity,
            area,
            mass,
        ) {
            Some(value) => write_out(out_acceleration, value),
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "invalid solar radiation pressure parameters",
                );
                Bool::FALSE
            }
        }
    })
}

/// Computes the solar-activity (F10.7) correction of an atmospheric density.
///
/// Model: `density = base_density * exp(alpha * (f107 - f107_ref))`, i.e.
/// [`mps_formula::spaceflight::perturbation::solar_activity_density_correction`].
/// `alpha` is the density sensitivity in `1/sfu`; the documented default is
/// `mps_formula::spaceflight::perturbation::SOLAR_ACTIVITY_ALPHA_PER_SFU`
/// (`0.018`, a crude single-alpha proxy calibrated at 400 km). `alpha == 0.0` is
/// legal and returns `base_density` exactly, so a caller can switch the
/// modulation off without changing the value.
///
/// Non-finite arguments, or a negative `base_density`, return `Bool::FALSE`,
/// leave `out` untouched and set the error slot to `ERR_INVALID_ARGUMENT`.
///
/// # Safety
/// `out` must be null or point to a valid, writable `f64`. A null `out` is
/// rejected with `Bool::FALSE` and `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn space_solar_activity_density_correction(
    base_density: f64,
    f107: f64,
    f107_ref: f64,
    alpha: f64,
    out: *mut f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "out is null");
            return Bool::FALSE;
        };
        if !finite(&[base_density, f107, f107_ref, alpha]) || base_density < 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "invalid solar-activity density correction parameters",
            );
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::perturbation::solar_activity_density_correction(
            base_density,
            f107,
            f107_ref,
            alpha,
        ) {
            Some(density) => {
                *out = density;
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "invalid solar-activity density correction parameters",
                );
                Bool::FALSE
            }
        }
    })
}

/// Computes the density of the US Standard Atmosphere 1976.
///
/// `altitude_m` is a **geometric** altitude above mean sea level, in metres; the
/// result is the density in kg/m^3. The model is the analytic layer chain up to
/// 84 852 m geopotential (86 km geometric), the standard's tabulated densities
/// log-linearly interpolated from 86 km to 1000 km, and a documented
/// extrapolation above that. Altitudes below `-5 000 m` and non-finite altitudes
/// are rejected: they return `Bool::FALSE`, leave `out` untouched and set the
/// error slot to `ERR_INVALID_ARGUMENT`.
///
/// This is the terrestrial model. Non-terrestrial bodies keep the exponential
/// `space_atmospheric_density_scale_height`, which is unchanged.
///
/// # Safety
/// `out` must be null or point to a valid, writable `f64`. A null `out` is
/// rejected with `Bool::FALSE` and `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn space_standard_atmosphere_density(altitude_m: f64, out: *mut f64) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "out is null");
            return Bool::FALSE;
        };
        match mps_formula::spaceflight::perturbation::standard_atmosphere_density(altitude_m) {
            Some(density) => {
                *out = density;
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "altitude outside the standard-atmosphere domain (non-finite or below -5000 m)",
                );
                Bool::FALSE
            }
        }
    })
}
