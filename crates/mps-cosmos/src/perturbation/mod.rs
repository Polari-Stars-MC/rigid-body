//! Environmental perturbation forces - the forces the space environment (atmospheric drag, solar radiation pressure, ...) exerts on a spacecraft.
//!
//! Reuses the pure computation functions of `mps_formula::spaceflight` to translate position / velocity / gravitating-body parameters
//! into the matching perturbation forces (acceleration × mass, in N). The tidal term
//! instead returns a **spin torque** (N·m), not a translational force.
//!
//! # One atmospheric density entry point
//!
//! Drag is evaluated on two independent paths - `OrbitIntegration::RapierForce`
//! (`world::inject_forces_from_collected_tasks`, forces injected into rapier) and the
//! explicit integrators (`integrator::add_perturbation_segment`, the perturbation term of
//! `total_acceleration`). **Both call [`atmosphere_density_at_model_with`]; change one call
//! site and the other must change with it**, otherwise the engine runs two different airs and
//! a trajectory silently depends on which integrator it happened to use.
//!
//! [`atmosphere_density_at_model_with`] is the model selector: the central body selects the
//! profile - the US Standard Atmosphere 1976 for Earth, one of the three engineering planet
//! models (Mars, Titan, Jupiter, see
//! [`mps_formula::spaceflight::AtmosphereModel`]) for a body named after one of them, the
//! single exponential for everything else - and, only when the caller passes a
//! [`SpaceWeather`], the optional F10.7 solar-activity modulation on top. Both engine paths
//! pass the world's `space_weather` slot, which is `None` unless the host enabled it, so the
//! default density is bit-for-bit the one the engine produced before space weather existed.
//! [`atmosphere_density_at_model`] stays public and unchanged as that same selector with
//! `weather = None`. [`atmosphere_density_at`] stays public and unchanged as the exponential
//! (the non-terrestrial fallback).
//!
//! # The planet selector: inferred from the central body, overridable per world
//!
//! A scene already names its planet by setting the world's `central_body`, and the drag paths
//! already hand that body to the density selector, so a world whose central body is Mars flies
//! the Mars profile with no API change at all (and no C ABI change, so a Java host gets the
//! planet it set). A world can also **override** the inference, for a scene whose central body
//! is not named after the planet it flies (a renamed row, a fictional world): the world's
//! `atmosphere_model` slot travels to both paths through `AccelContext`, and
//! [`atmosphere_density_at_model_planet_with`] is the same selector with the planet forced
//! explicitly. Unset, the slot is `None` and the name dispatch runs, so nothing changes for a
//! world that never touches it. Earth keeps the exact US76 expression it had: the shipped Earth
//! row's `surface_density` is the model's datum density, so the scaling factor is exactly `1.0`
//! and the result is bit-for-bit the old one.

use mps_formula::celestial_data::{CelestialBody, G, SOLAR_PRESSURE_AT_1AU};
use mps_formula::ffi::Vec3;
use mps_formula::galactic_dynamics as gd;
use mps_formula::heliophysics as hph;
use mps_formula::spaceflight;
use rapier3d::prelude::Vector;

/// Compute the force produced by atmospheric drag (in N); returns a world-frame vector.
///
/// - `body_velocity`: the spacecraft's velocity relative to the inertial frame (m/s)
/// - `atmosphere_velocity`: the atmosphere's velocity in the inertial frame (usually the equatorial rotation component; 0 means a still atmosphere)
/// - `density`: the local atmospheric density (kg/m³), usually
///   [`atmosphere_density_at_model_with`] for the central body, this altitude and the
///   world's `space_weather` setting
/// - `drag_coefficient`: the drag coefficient Cd (2.2 typically)
/// - `area`: the frontal cross-sectional area (m²)
/// - `mass`: the spacecraft's mass (kg)
///
/// Returns `None` when the input is invalid (non-positive density, area or mass, etc.).
pub fn atmospheric_drag_force(
    body_velocity: Vector,
    atmosphere_velocity: Vector,
    density: f64,
    drag_coefficient: f64,
    area: f64,
    mass: f64,
) -> Option<Vector> {
    // Early exit: non-positive density/area/mass returns at once, avoiding an FFI call and a Vec3 boxing.
    if density <= 0.0 || area <= 0.0 || mass <= 0.0 {
        return None;
    }
    let accel = spaceflight::atmospheric_drag_acceleration(
        to_ffi(body_velocity),
        to_ffi(atmosphere_velocity),
        density,
        drag_coefficient,
        area,
        mass,
    )?;
    Some(scale(accel, mass))
}

/// Atmospheric density sampled at a given height from a body's **exponential**
/// atmosphere model (kg/m³).
///
/// Uses the body's `surface_density` (the density at the reference height) and `scale_height` and calls
/// [`spaceflight::atmospheric_density_scale_height`], i.e. `rho(h) = surface_density*exp(-h/scale_height)`.
/// If the body has no atmosphere (`surface_density==0` or `scale_height==0`) it returns 0.
///
/// This is kept **unchanged** as the documented single-exponential model: it is
/// the model [`atmosphere_density_at_model`] falls back to for every body that
/// has no standard table, and it is what the atmosphere tests pin directly.
#[inline]
pub fn atmosphere_density_at(body: &CelestialBody, altitude_above_surface: f64) -> f64 {
    if body.surface_density <= 0.0 || body.scale_height <= 0.0 {
        return 0.0;
    }
    spaceflight::atmospheric_density_scale_height(
        body.surface_density,
        altitude_above_surface,
        0.0, // the reference height is the surface
        body.scale_height,
    )
    .unwrap_or(0.0)
}

// The planet selector's type lives in the formula layer (`AtmosphereModel`) and is
// *not* re-exported from here on purpose: a `pub use` of it makes cbindgen emit an
// opaque `typedef struct AtmosphereModel AtmosphereModel;` (with the Rust doc
// comment, rustdoc links and all) into the published `cosmos.h`, and the header
// must not grow a type no C caller can use. Callers write
// `mps_formula::spaceflight::AtmosphereModel` - the selector's own signatures spell
// the full path for the same reason.
use mps_formula::spaceflight::AtmosphereModel;

/// Solar-activity state that modulates an atmospheric density (F10.7 proxy).
///
/// The density a satellite actually flies through on a given day is up to an
/// order of magnitude above (active Sun) or below (quiet Sun) the mean profile,
/// which is exactly the spread a mean model like the US Standard Atmosphere 1976
/// cannot carry. This is the optional, **off by default** switch that feeds that
/// dependence into the drag path:
///
/// * `f107` - today's F10.7 solar flux (sfu);
/// * `f107_ref` - the reference flux the underlying mean profile is tabulated at
///   (70 sfu, the quiet-Sun value, is
///   [`mps_formula::spaceflight::perturbation::SOLAR_ACTIVITY_QUIET_F107`]);
/// * `alpha` - the density sensitivity in `1/sfu`. The documented default is
///   [`mps_formula::spaceflight::perturbation::SOLAR_ACTIVITY_ALPHA_PER_SFU`],
///   a crude single-alpha proxy calibrated at 400 km. `0.0` is legal and means
///   "no modulation" (the factor is exactly `1.0`).
///
/// The correction itself is
/// [`spaceflight::solar_activity_density_correction`]:
/// `rho = rho_base * exp(alpha * (f107 - f107_ref))`. It is a *uniform* factor
/// over altitude, while the real (Jacchia/DTM) response grows with altitude; a
/// caller that wants that can pass an altitude-weighted `alpha`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpaceWeather {
    /// The current F10.7 solar flux (sfu).
    pub f107: f64,
    /// The flux the underlying mean density model is tabulated at (sfu).
    pub f107_ref: f64,
    /// The density sensitivity (1/sfu); `0.0` disables the modulation.
    pub alpha: f64,
}

impl SpaceWeather {
    /// The quiet-Sun, "no variation modelled today" setting: `f107 == f107_ref`
    /// at the quiet-Sun flux, with the documented default alpha. Its correction
    /// factor is exactly `1.0`, so it can be used as the neutral value of a scene
    /// that wants the shape of the struct without any modulation.
    pub const fn default_reference() -> Self {
        Self {
            f107: mps_formula::spaceflight::perturbation::SOLAR_ACTIVITY_QUIET_F107,
            f107_ref: mps_formula::spaceflight::perturbation::SOLAR_ACTIVITY_QUIET_F107,
            alpha: mps_formula::spaceflight::perturbation::SOLAR_ACTIVITY_ALPHA_PER_SFU,
        }
    }
}

/// Atmospheric density sampled at a given height from the body's **best
/// available** atmosphere model (kg/m³).
///
/// * Earth (`body.name == "Earth"`) -> the US Standard Atmosphere 1976 profile
///   from [`spaceflight::standard_atmosphere_density`], scaled by
///   `body.surface_density / 1.225`. The scaling keeps the model anchored to the
///   body's own sea-level row: it is exactly `1.0` for the shipped Earth data
///   (`surface_density = EARTH_SURFACE_DENSITY = 1.225`), and it lets a scene
///   that deliberately fattened or thinned the Earth row keep that intent.
///   `altitude_above_surface` is the geometric altitude the standard expects
///   (the engine's datum is `|r| - equatorial_radius`). Above the standard's
///   ceiling, or below its -5 km floor, the model has no answer and this returns
///   `0.0`.
/// * A body named `Mars`, `Titan` or `Jupiter` -> that planet's **engineering**
///   profile ([`AtmosphereModel`], one of the three `AtmosphereModel` variants
///   `mps-formula` documents; none of them is a published standard), scaled the
///   same way, `body.surface_density / model.datum_density`. The shipped Mars row
///   carries the model's own datum density, so its scale factor is exactly `1.0`
///   and the model governs (it used to carry `0.020 kg/m^3`, 29 % above the datum,
///   which is 29 % of extra drag on every Mars result); the Jupiter row declares no
///   atmosphere at all (the 1-bar level is not a surface), so it is used unscaled
///   instead of being silently zeroed.
/// * A body that declares no atmosphere (`surface_density <= 0` or
///   `scale_height <= 0`) and names none of the four planets -> `0.0`.
/// * Every other body -> the exponential [`atmosphere_density_at`] (Venus, and
///   any body a scene invents keep exactly the model they had).
///
/// The exponential function itself is untouched: callers that want the old
/// single-exponential answer can still call [`atmosphere_density_at`].
///
/// This is [`atmosphere_density_at_model_with`] with no solar-activity
/// modulation (`weather = None`), which is bit-for-bit the same density the
/// engine produced before space weather existed. Changing the planet does not
/// touch that: an unset world with an Earth central body is bit-identical to
/// before, and a world's central body is the planet selector.
#[inline]
pub fn atmosphere_density_at_model(body: &CelestialBody, altitude_above_surface: f64) -> f64 {
    atmosphere_density_at_model_with(body, altitude_above_surface, None)
}

/// [`atmosphere_density_at_model`] with the optional solar-activity (F10.7)
/// modulation of [`SpaceWeather`].
///
/// The mean model is selected first, exactly as
/// [`atmosphere_density_at_model`] does; then, **only when `weather` is `Some`**,
/// the density is multiplied by `exp(alpha * (f107 - f107_ref))` through
/// [`spaceflight::solar_activity_density_correction`].
///
/// `None` returns the mean model's value **exactly** (no multiplication at all),
/// so the default drag path is unchanged; `Some` with `alpha == 0.0` multiplies
/// by exactly `1.0` and is unchanged too. A body/model with no atmosphere stays
/// at `0.0` (a vacuum cannot be made denser by the Sun), and a non-finite or
/// otherwise rejected correction falls back to the mean value rather than
/// poisoning the trajectory with a NaN.
#[inline]
pub fn atmosphere_density_at_model_with(
    body: &CelestialBody,
    altitude_above_surface: f64,
    weather: Option<SpaceWeather>,
) -> f64 {
    atmosphere_density_at_model_planet_with(body, altitude_above_surface, None, weather)
}

/// [`atmosphere_density_at_model_with`] with the planet forced explicitly.
///
/// `planet = None` resolves the profile from the central body's name exactly as
/// [`atmosphere_density_at_model_with`] does (Earth -> US76, Mars/Titan/Jupiter ->
/// their engineering profiles, anything else -> the exponential);
/// `planet = Some(model)` uses that model regardless of the body's name, which is
/// what a scene whose central body is not named after its planet needs.
///
/// The body row still owns the *anchor*: when it declares a density
/// (`surface_density > 0`) the profile is scaled by
/// `surface_density / model.datum_density_kg_m3()` - exactly the scaling Earth
/// has always had, `1.0` for the shipped Earth row - and when it declares none the
/// model is used unscaled rather than being zeroed.
#[inline]
pub fn atmosphere_density_at_model_planet(
    body: &CelestialBody,
    altitude_above_surface: f64,
    planet: Option<AtmosphereModel>,
) -> f64 {
    atmosphere_density_at_model_planet_with(body, altitude_above_surface, planet, None)
}

/// [`atmosphere_density_at_model_planet`] with the optional solar-activity (F10.7)
/// modulation of [`SpaceWeather`] on top.
///
/// This is the function both drag paths call, with the world's `atmosphere_model`
/// slot as `planet`: `None` infers the planet from the central body, `Some` is the
/// host's world-level override (`CosmosWorld::set_atmosphere_model`).
pub fn atmosphere_density_at_model_planet_with(
    body: &CelestialBody,
    altitude_above_surface: f64,
    planet: Option<AtmosphereModel>,
    weather: Option<SpaceWeather>,
) -> f64 {
    let base_density = match planet.or_else(|| AtmosphereModel::from_body_name(body.name)) {
        Some(model) => {
            let scale = if body.surface_density > 0.0 {
                body.surface_density / model.datum_density_kg_m3()
            } else {
                1.0
            };
            match model.density(altitude_above_surface) {
                Some(density) => density * scale,
                None => 0.0,
            }
        }
        None => {
            if body.surface_density <= 0.0 || body.scale_height <= 0.0 {
                0.0
            } else {
                atmosphere_density_at(body, altitude_above_surface)
            }
        }
    };
    let Some(weather) = weather else {
        return base_density;
    };
    if base_density <= 0.0 {
        return base_density;
    }
    match spaceflight::solar_activity_density_correction(
        base_density,
        weather.f107,
        weather.f107_ref,
        weather.alpha,
    ) {
        Some(density) if density.is_finite() => density,
        _ => base_density,
    }
}

/// The force produced by solar radiation pressure (N).
///
/// Model: `F = -Cr · P · A · ŝ`, where `P` is the solar radiation pressure at 1 AU from the Sun
/// (the constant `SOLAR_PRESSURE_AT_1AU`), decaying with the inverse square of the distance;
/// `ŝ` is the unit vector pointing from the spacecraft to the Sun.
///
/// - `sun_to_body`: the position vector from the Sun to the spacecraft (used for the 1/AU² decay)
/// - `sun_direction`: the unit vector pointing from the spacecraft to the Sun
/// - `area`: the illuminated cross-sectional area (m²)
/// - `reflectivity`: the radiation-pressure coefficient Cr (absorption = 1, specular reflection = 2, typically 1.3)
/// - `au`: 1 AU in metres ([`mps_formula::celestial_data::AU`])
pub fn solar_pressure_force(
    sun_to_body: Vector,
    sun_direction: Vector,
    area: f64,
    reflectivity: f64,
    au: f64,
) -> Vector {
    // Early exit: a meaningless area/reflectivity returns zero at once, avoiding the two sqrts of normalize + length.
    if area <= 0.0 || reflectivity <= 0.0 || au <= 0.0 {
        return Vector::ZERO;
    }
    let dir_len = sun_direction.length();
    if dir_len <= 1e-12 {
        return Vector::ZERO;
    }
    // sun_direction is already `-sun_to_body/r` upstream; normalising again here tolerates
    // non-unit input, and using length_squared saves one sqrt compared with calling .length() again.
    let dir = sun_direction / dir_len;
    let r2 = sun_to_body.length_squared();
    if r2 < 1.0 {
        return Vector::ZERO;
    }
    // Inverse-square decay: the actual pressure is P · (1AU / r)²; using r2 saves one sqrt.
    let pressure = SOLAR_PRESSURE_AT_1AU * (au * au) / r2;
    -dir * (pressure * area * reflectivity)
}

/// The force produced by the dynamic pressure of the solar-wind plasma (N), pushing the spacecraft along the wind direction.
///
/// Model: `F = P_sw · A_eff · d̂`, where `P_sw = ρ · v_rel²` is the dynamic pressure the solar wind (proton number
/// density × m_p × bulk velocity²) exerts on the object, computed by
/// [`heliophysics::solar_wind_dynamic_pressure`] (which returns nPa; this function converts to
/// Pa and multiplies by the effective area to get N). `d̂` is taken from the Sun towards the spacecraft - i.e. the world direction
/// in which the wind radiates outwards from the Sun, sharing one geometric convention with `solar_pressure_force`.
///
/// The component of the object's own velocity along the wind direction is subtracted to give the relative pressure; an object moving
/// with the wind (v_rel ≤ 0) feels no force.
///
/// Wired to [`heliophysics::solar_wind_dynamic_pressure`] from `mps-formula`.
///
/// Inputs:
/// - `sun_to_body`        - the position vector from the Sun to the object (sets the wind direction and the distance)
/// - `body_velocity`      - the object's velocity in the inertial frame (m/s)
/// - `proton_density`     - the solar-wind proton number density (n / m³)
/// - `solar_wind_speed`   - the solar-wind bulk velocity (m/s, world frame)
/// - `effective_area`     - the effective frontal area (m²)
pub fn solar_wind_pressure_force(
    sun_to_body: Vector,
    body_velocity: Vector,
    proton_density: f64,
    solar_wind_speed: f64,
    effective_area: f64,
) -> Option<Vector> {
    // Early exit: meaningless parameters return zero at once.
    if proton_density <= 0.0 || solar_wind_speed <= 0.0 || effective_area <= 0.0 {
        return None;
    }
    let r2 = sun_to_body.length_squared();
    if r2 < 1.0 || !r2.is_finite() {
        return None;
    }
    let r = r2.sqrt();
    let dir = sun_to_body / r; // unit vector Sun -> object (the direction the wind radiates from the Sun)

    // Relative velocity along the wind direction: v_rel = v_sw - v_body·d̂. An object moving with the wind gives a pressure of 0.
    let v_rel = solar_wind_speed - body_velocity.dot(dir);
    if v_rel <= 0.0 || !v_rel.is_finite() {
        return None;
    }
    // The formula wants km/s.
    let v_rel_kms = v_rel * 1.0e-3;
    // nPa → Pa.
    let pressure_pa = hph::solar_wind_dynamic_pressure(proton_density, v_rel_kms)? * 1.0e-9;
    Some(dir * (pressure_pa * effective_area))
}

/// Eclipse (shadow-cone) attenuation factor, applied to radiation pressure and the solar wind. Pure geometry, stateless, independent of `WorldHandle`.
///
/// Double-cone model (both the Sun and the occluder are discs of finite radius):
/// - umbra: the occluder hides the Sun completely -> factor 0 (radiation pressure and solar wind are 0).
/// - penumbra: partial occultation -> the factor transitions linearly within [0,1] over the transverse distance.
/// - no occultation -> factor 1 (identical to the previous output, honouring the "original method unchanged" iron rule).
///
/// Geometry: the light source is at `sun_pos`, the occluder's centre is at the origin with radius `occ_radius` (= the `central_body`'s
/// `equatorial_radius`), and the illuminated body is at `pos`. Projecting onto the "Sun -> occluder" axis gives the illuminated body's
/// axial distance `x` (positive behind the occluder) and its transverse distance `d_perp`; the Sun's radius `sun_radius`
/// (= `SUN_EQ_RADIUS`) gives the double cone:
/// `r_umbra(x) = occ_radius + (occ_radius - sun_radius) * x / D` for the umbra (`D` = the Sun-to-occluder distance) and
/// `r_pen(x)   = occ_radius + (occ_radius + sun_radius) * x / D` for the penumbra.
/// When `d_perp ≤ r_umbra` -> 0; when `d_perp ≤ r_pen` -> `(d_perp - r_umbra) / (r_pen - r_umbra)`
/// clamped to [0,1]; otherwise 1. Any degenerate case (zero radius / zero distance / NaN) returns 1.
///
/// The caller should gate this on `cfg.enable_eclipse` and only call it when enabled (enabling it changes the default path,
/// so it has to be an explicit opt-in, and a lock-down proof is needed that only eclipse scenes change).
pub fn eclipse_attenuation(pos: Vector, sun_pos: Vector, occ_radius: f64, sun_radius: f64) -> f64 {
    if occ_radius <= 0.0 || sun_radius <= 0.0 || !occ_radius.is_finite() || !sun_radius.is_finite()
    {
        return 1.0;
    }
    let d_sun = sun_pos.length();
    if d_sun < 1e-9 {
        return 1.0;
    }
    let d_body = pos.length();
    if d_body < 1e-9 {
        return 1.0;
    }
    // Axis direction: Sun -> occluder (the occluder is at the origin) -> a = -sun_pos / |sun_pos|.
    let a = -sun_pos / d_sun;
    // Axial projection s of the illuminated body relative to the Sun (s=0 at the Sun, s=D at the occluder).
    let s = (pos - sun_pos).dot(a);
    let x = s - d_sun; // positive behind the occluder
    if x <= 0.0 {
        return 1.0; // between the Sun and the occluder / in front of it -> no shadow
    }
    // Transverse distance: the distance from the illuminated body to the axis.
    let axis_point = sun_pos + a * s;
    let d_perp = (pos - axis_point).length();
    if !d_perp.is_finite() {
        return 1.0;
    }
    let r_umbra = occ_radius + (occ_radius - sun_radius) * x / d_sun;
    if d_perp <= r_umbra {
        return 0.0; // umbra
    }
    let r_pen = occ_radius + (occ_radius + sun_radius) * x / d_sun;
    if d_perp <= r_pen {
        // Penumbra: a linear transition from 0 (inner edge, fully covered) to 1 (outer edge, first contact).
        let denom = r_pen - r_umbra;
        if denom <= 0.0 {
            return 1.0;
        }
        let f = (d_perp - r_umbra) / denom;
        f.clamp(0.0, 1.0)
    } else {
        1.0
    }
}

/// Axial equilibrium-tide spin torque (N·m) for a circular test-body orbit.
/// With `a = |r|`, `μ = primary_gm = G M` (m³/s²), `n = sqrt(μ/a³)` and
/// `u = (r × v)/|r × v|`, the signed spin rate is `ω = body_spin · u` (rad/s).
/// The returned torque is `Γ u`, where
/// `Γ = (3/2) (k2/Q) (μ²/(G a)) (R/a)⁵ sign(n − ω)` and
/// `R = body_radius` (m). Equivalently, the dimensional factor is
/// `G M² R⁵/a⁶`.
///
/// This is the circular-orbit constant-phase-lag torque (Murray & Dermott,
/// *Solar System Dynamics*, eq. 4.159), with the API's dimensionless quality
/// factor `Q`. The factor `3/2` follows by differentiating the induced
/// quadrupole potential `−k2 G M² R⁵/a⁶ P₂(cos δ)` with respect to the angle to
/// the bulge, where `P₂(x) = (3x² − 1)/2` and `Q⁻¹ ≈ 2|δ|` for a small phase
/// lag. The sign is taken from `n − ω`; the magnitude is constant away from
/// synchronism. This is not the distinct constant-time-lag model, whose torque
/// varies continuously with `n − ω` and needs a time-lag parameter.
///
/// # Circular-orbit reaction (accounting only)
///
/// For `r` from primary to satellite, the required tangential force on the
/// satellite is `F = −Γ (u × r)/a²`, with `−F` on the primary. The pair gives
/// `dL_orbit/dt = r × F = −Γ u`, balancing the satellite spin, **not** an
/// opposite spin torque on the primary. Since `v = n (u × r)`, the orbital
/// power is `−nΓ`; adding spin power `ωΓ` gives `dE_mech/dt = (ω − n)Γ ≤ 0`.
/// The loss is heat. Spin power alone can be positive.
///
/// `CosmosWorld` only applies the satellite spin impulse in the opt-in
/// `RapierForce` path. It does not apply this force pair, evolve the static
/// central body, track heat or model orbital circularization. The CPL torque
/// switches sign at synchronism, so a finite step can cross and oscillate
/// around it. Saves with tides enabled replay differently: earlier results
/// used `GM` as if it were mass and multiplied by a rate, so the old torque had
/// incorrect units and magnitude. The stored dimensionless `Q` keeps its
/// quality-factor meaning under this correction.
/// Overlap, a degenerate orbit or nonpositive `μ`, `R`, `k2` or `Q` returns zero.
pub fn tidal_torque(
    position: Vector,
    velocity: Vector,
    body_spin: Vector,
    primary_gm: f64,
    primary_radius: f64,
    body_radius: f64,
    k2: f64,
    q: f64,
) -> Vector {
    let a = position.length();
    if a <= 1e-9
        || primary_radius < 0.0
        || !primary_radius.is_finite()
        || [primary_gm, body_radius, k2, q]
            .iter()
            .any(|&x| x <= 0.0 || !x.is_finite())
    {
        return Vector::ZERO;
    }
    // Must leave the surface of both bodies to avoid a singularity inside it.
    if a <= primary_radius + body_radius {
        return Vector::ZERO;
    }
    let h_vec = position.cross(velocity);
    let h_mag = (h_vec.x * h_vec.x + h_vec.y * h_vec.y + h_vec.z * h_vec.z).sqrt();
    if h_mag < 1e-20 || !h_mag.is_finite() {
        return Vector::ZERO; // degenerate (radial) orbit, the normal is undefined
    }
    let u_hat = h_vec / h_mag; // orbital normal
    let n = (primary_gm / a.powi(3)).sqrt(); // mean motion
    let omega_par = body_spin.dot(u_hat); // spin component along the normal
    if n <= 0.0 || !n.is_finite() || !omega_par.is_finite() {
        return Vector::ZERO;
    }
    // μ²/G = G M², giving torque units after multiplication by dimensionless (R/a)^5.
    let scale = (primary_gm / G) * (primary_gm / a) * (body_radius / a).powi(5);
    let rate_difference = n - omega_par;
    let direction = if rate_difference.abs() <= 8.0 * f64::EPSILON * n {
        0.0
    } else {
        rate_difference.signum()
    };
    let tau_mag = 1.5 * (k2 / q) * scale * direction;
    u_hat * tau_mag
}

/// The force produced by Chandrasekhar dynamical friction (N). When a satellite crosses a diffuse background medium (such as a dark-matter
/// halo or the interstellar medium in a galactic disc), the gravitational wake of the medium's particles applies a braking force to the satellite:
/// `F = -m_sat · a_df · v̂`, where
/// `a_df = 4π G² M ρ ln Λ / v²` is given by
/// [`galactic_dynamics::chandrasekhar_dynamical_friction`].
///
/// Equivalent to mps-core's `DynamicalFrictionForceLaw`, but cosmos reuses
/// the mps-formula pure functions itself (without touching mps-core's C ABI / force-law registry).
///
/// Inputs:
/// - `body_mass`          - the satellite's mass (kg); a_df is **independent of its own mass**,
///   so the force is m·a_df and the mass enters the force coefficient
/// - `background_density` - the background medium density ρ (kg/m³)
/// - `velocity`           - the satellite's velocity relative to the background medium (m/s)
/// - `coulomb_log`        - the Coulomb logarithm ln Λ (typically 2-10)
pub fn dynamical_friction_force(
    body_mass: f64,
    background_density: f64,
    velocity: Vector,
    coulomb_log: f64,
) -> Option<Vector> {
    if body_mass <= 0.0 || background_density <= 0.0 || coulomb_log <= 0.0 {
        return None;
    }
    let speed = velocity.length();
    if speed <= 0.0 || !speed.is_finite() {
        // With zero velocity or a degenerate case friction is undefined (the 1/v² formula diverges), so return None.
        return None;
    }
    let a_mag =
        gd::chandrasekhar_dynamical_friction(body_mass, background_density, speed, coulomb_log)?;
    // Applied opposite to the velocity direction.
    Some(velocity / speed * (-a_mag) * body_mass)
}

#[inline]
fn to_ffi(v: Vector) -> Vec3 {
    Vec3 {
        x: v.x,
        y: v.y,
        z: v.z,
    }
}

#[inline]
fn scale(v: Vec3, s: f64) -> Vector {
    Vector::new(v.x * s, v.y * s, v.z * s)
}
