//! `mps_cosmos::perturbation` tests -- migrated from `crates/mps-cosmos/src/perturbation.rs`.
//!
//! Four atmosphere models live here and must not be confused: Earth flies the US
//! Standard Atmosphere 1976, a body named Mars, Titan or Jupiter flies that
//! planet's engineering profile (`mps_formula::spaceflight::AtmosphereModel`), and
//! every other body keeps the single exponential (`atmosphere_density_at`). The
//! central body is the planet selector - no world setting and no new C ABI are
//! involved - and an unset (Earth) world is bit-for-bit the density it produced
//! before the planet models existed, which
//! `unset_world_reproduces_the_previous_density_bit_for_bit` pins. Both perturbation
//! paths the engine has - the parameter-free explicit integrators and the
//! `RapierForce` force injection - must share the *same* density entry point
//! (`atmosphere_density_at_model_with`, which is `atmosphere_density_at_model`
//! plus the optional solar-activity modulation); changing one call site requires
//! changing the other, which is what
//! `both_integration_paths_see_the_same_drag_density` enforces.

#[cfg(test)]
use mps_cosmos::perturbation::{
    SpaceWeather, atmosphere_density_at, atmosphere_density_at_model,
    atmosphere_density_at_model_planet, atmosphere_density_at_model_with, atmospheric_drag_force,
    eclipse_attenuation, solar_pressure_force, tidal_torque,
};
#[cfg(test)]
use mps_formula::celestial_data::{
    AU, CelestialBody, CelestialBodyId, SUN_EQ_RADIUS, get_celestial_body,
};
#[cfg(test)]
use mps_formula::spaceflight::AtmosphereModel;
#[cfg(test)]
use mps_formula::spaceflight::perturbation::{
    SOLAR_ACTIVITY_ALPHA_PER_SFU, SOLAR_ACTIVITY_QUIET_F107,
};
#[cfg(test)]
use rapier3d::prelude::Vector;

#[test]
fn drag_opposes_velocity_and_scales_with_speed_squared() {
    let v = Vector::new(7800.0, 0.0, 0.0); // typical low-orbit speed
    let f1 = atmospheric_drag_force(v, Vector::ZERO, 1e-12, 2.2, 10.0, 1000.0)
        .expect("valid drag input");
    // The drag direction should oppose the velocity
    assert!(f1.x < 0.0);
    // double the velocity -> four times the drag
    let f2 = atmospheric_drag_force(2.0 * v, Vector::ZERO, 1e-12, 2.2, 10.0, 1000.0)
        .expect("valid drag input");
    assert!((f2.x / f1.x - 4.0).abs() < 1e-9);
}

#[test]
fn earth_atmosphere_density_decays_with_altitude() {
    let earth = get_celestial_body(CelestialBodyId::Earth);
    let rho0 = atmosphere_density_at(earth, 0.0);
    let rho1 = atmosphere_density_at(earth, earth.scale_height);
    assert!(rho0 > 0.0);
    assert!((rho0 / rho1 - std::f64::consts::E).abs() < 1e-9); // one scale height up -> 1/e
}

/// The model-selecting wrapper: Earth flies the US Standard Atmosphere 1976,
/// every other body keeps the single exponential.
///
/// The point of the split is that the exponential is only a good model where the
/// temperature profile happens to be flat; for Earth it is 3x too thick at 50 km
/// and 17x too thick at 100 km, which is exactly the band a launch vehicle and a
/// re-entering probe fly through. So Earth must go through the standard profile
/// (unscaled, because the Earth row's `surface_density` is the US76 sea-level
/// value), a body without an atmosphere must report zero from either path, and a
/// body that only has a `surface_density`/`scale_height` pair must keep the
/// exponential bit for bit - no silent standard-atmosphere substitution for Mars
/// or Titan, whose own tables are a separate POA item.
#[test]
fn earth_uses_the_standard_atmosphere_and_other_bodies_keep_the_exponential() {
    use mps_formula::spaceflight::perturbation::standard_atmosphere_density;

    let earth = get_celestial_body(CelestialBodyId::Earth);

    // Earth: the standard profile, scaled by surface_density/1.225 (exactly 1.0
    // for the shipped row, so the two must agree to the last bit of the f64).
    for km in [0.0_f64, 11.0, 50.0, 100.0, 200.0] {
        let altitude = km * 1_000.0;
        let engine = atmosphere_density_at_model(earth, altitude);
        let standard = standard_atmosphere_density(altitude).expect("a valid altitude");
        println!(
            "[model] Earth @ {km:>5.0} km: engine {engine:.9e} kg/m3, US76 {standard:.9e} kg/m3, \
             exponential {:.9e} kg/m3",
            atmosphere_density_at(earth, altitude)
        );
        assert!(
            (engine - standard).abs() <= standard.abs() * 1.0e-15,
            "Earth at {km} km must use the US76 profile: {engine:e} vs {standard:e} kg/m3"
        );
    }
    // The two models really do differ where it matters (guards against the
    // selector silently returning the exponential).
    let exponential_at_100 = atmosphere_density_at(earth, 100_000.0);
    let standard_at_100 = atmosphere_density_at_model(earth, 100_000.0);
    assert!(
        exponential_at_100 > 5.0 * standard_at_100,
        "the exponential must stay far thicker than US76 at 100 km ({exponential_at_100:e} vs \
         {standard_at_100:e} kg/m3), otherwise this test proves nothing"
    );

    // No atmosphere -> zero from both paths, not a fake density.
    let moon = get_celestial_body(CelestialBodyId::Moon);
    assert_eq!(atmosphere_density_at(moon, 0.0), 0.0);
    assert_eq!(atmosphere_density_at_model(moon, 0.0), 0.0);
    assert_eq!(atmosphere_density_at_model(moon, 100_000.0), 0.0);

    // Any other body with an atmosphere keeps the exponential, exactly.
    // A stand-in row for a body whose own standard table does not exist yet.
    let mut other = get_celestial_body(CelestialBodyId::Moon).clone();
    other.name = "Testia";
    other.surface_density = 2.0;
    other.scale_height = 6_000.0;
    for km in [0.0_f64, 10.0, 50.0, 200.0] {
        let altitude = km * 1_000.0;
        let expected = 2.0 * (-altitude / 6_000.0).exp();
        let got = atmosphere_density_at_model(&other, altitude);
        println!(
            "[model] Testia @ {km:>5.0} km: {got:.9e} kg/m3 (2*exp(-h/6000) = {expected:.9e})"
        );
        assert_eq!(
            got, expected,
            "a non-terrestrial body must keep the exponential at {km} km"
        );
        assert_eq!(
            got,
            atmosphere_density_at(&other, altitude),
            "the fallback must be the exponential function itself at {km} km"
        );
    }
}

/// **Solar activity is off by default and scales the drag when it is set.**
///
/// `mps_formula::spaceflight::perturbation::solar_activity_density_correction`
/// (`rho = base * exp(alpha*(f107 - f107_ref))`) existed with nothing feeding it
/// into the drag path, so a 200 sfu day and a quiet 70 sfu day produced identical
/// decay. This is the wiring test, in three parts:
///
/// (a) **off is a no-op, bit for bit**: `atmosphere_density_at_model_with(body, h,
///     None)` is exactly `atmosphere_density_at_model(body, h)` (same bits, not a
///     tolerance) at 20 altitudes from 0 to 500 km. That is what keeps every
///     existing trajectory - the launch test above all - on its old numbers;
/// (b) **on scales the way the formula says**: at 400 km the density factor is
///     `exp(alpha*130)` to 1e-12 with the documented default alpha, the drag force
///     (linear in density) moves by the same factor, and the factor is in the
///     5..20 band; at 200 km the same single alpha applies the same factor,
///     because one scalar cannot be altitude-dependent - which is why the same
///     machinery given an altitude-weighted alpha (the caller-side taper the
///     constant's documentation points at) must show **much less** movement at
///     200 km than at 400 km, the actual physical point.
#[test]
fn space_weather_is_off_by_default_and_scales_drag_when_set() {
    let earth = get_celestial_body(CelestialBodyId::Earth);

    // ── (a) Off is a no-op, bit for bit. ────────────────────────────────────
    let mut sampled = 0;
    for step in 0..20 {
        let altitude = 500_000.0 * step as f64 / 19.0;
        let modulated = atmosphere_density_at_model_with(earth, altitude, None);
        let plain = atmosphere_density_at_model(earth, altitude);
        assert_eq!(
            modulated.to_bits(),
            plain.to_bits(),
            "with no space weather set the density at {altitude} m must be bit-identical \
             ({modulated:e} vs {plain:e} kg/m3)"
        );
        assert!(
            plain.is_finite() && plain >= 0.0,
            "the sampled mean density at {altitude} m must be a real density, got {plain:e}"
        );
        sampled += 1;
    }
    println!("[space-weather] off: {sampled} altitudes 0..=500 km bit-identical to the mean model");

    // ── (b) On scales the density (and therefore the drag) by the formula. ──
    let active_sun = SpaceWeather {
        f107: 200.0,
        f107_ref: SOLAR_ACTIVITY_QUIET_F107,
        alpha: SOLAR_ACTIVITY_ALPHA_PER_SFU,
    };
    let expected_factor = (SOLAR_ACTIVITY_ALPHA_PER_SFU * 130.0).exp();

    let rho_400 = atmosphere_density_at_model(earth, 400_000.0);
    let rho_400_active = atmosphere_density_at_model_with(earth, 400_000.0, Some(active_sun));
    let factor_400 = rho_400_active / rho_400;
    assert!(
        (factor_400 - expected_factor).abs() <= 1.0e-12 * expected_factor,
        "the 400 km factor must be exp(alpha*130) = {expected_factor:.15}, got {factor_400:.15}"
    );
    assert!(
        (5.0..20.0).contains(&factor_400),
        "a quiet -> active Sun must be a ~10x density change at 400 km, got {factor_400:.6}x"
    );

    // Drag is linear in the density, so the same factor reaches the force (and
    // hence the decay): this is the "identical decay on a quiet and an active day"
    // the wiring removes.
    let velocity = Vector::new(0.0, 7_800.0, 0.0);
    let drag_force = |density: f64| {
        atmospheric_drag_force(velocity, Vector::ZERO, density, 2.2, 10.0, 1_000.0)
            .expect("valid drag input")
    };
    let drag_400 = drag_force(rho_400);
    let drag_400_active = drag_force(rho_400_active);
    let drag_factor = drag_400_active.length() / drag_400.length();
    assert!(
        (drag_factor - expected_factor).abs() <= 1.0e-12 * expected_factor,
        "the drag force must scale with the density: {drag_factor:.15} vs {expected_factor:.15}"
    );

    let rho_200 = atmosphere_density_at_model(earth, 200_000.0);
    let rho_200_active = atmosphere_density_at_model_with(earth, 200_000.0, Some(active_sun));
    let factor_200 = rho_200_active / rho_200;
    assert!(
        (factor_200 - factor_400).abs() <= 1.0e-12 * factor_400,
        "a single alpha is altitude-uniform by construction: 200 km {factor_200:.15} vs 400 km \
         {factor_400:.15}"
    );

    // The physical point: the real response grows with altitude, so an
    // altitude-weighted alpha (alpha*h/400 km - the caller-side taper the constant
    // documents) must move the 200 km density far less than the 400 km one.
    let tapered = |altitude: f64| SpaceWeather {
        alpha: SOLAR_ACTIVITY_ALPHA_PER_SFU * altitude / 400_000.0,
        ..active_sun
    };
    let factor_400_tapered =
        atmosphere_density_at_model_with(earth, 400_000.0, Some(tapered(400_000.0))) / rho_400;
    let factor_200_tapered =
        atmosphere_density_at_model_with(earth, 200_000.0, Some(tapered(200_000.0))) / rho_200;
    assert!(
        (factor_400_tapered - expected_factor).abs() <= 1.0e-12 * expected_factor,
        "the taper must be calibrated at 400 km (factor {factor_400_tapered:.15} vs \
         {expected_factor:.15})"
    );
    assert!(
        factor_200_tapered < 0.5 * factor_400_tapered,
        "at 200 km the density must move much less than at 400 km: tapered 200 km \
         {factor_200_tapered:.6}x vs 400 km {factor_400_tapered:.6}x"
    );

    println!(
        "[space-weather] 70 -> 200 sfu: 400 km density x{factor_400:.6} \
         ({rho_400:.6e} -> {rho_400_active:.6e} kg/m3), drag force x{drag_factor:.6} \
         ({:.6e} -> {:.6e} N); 200 km x{factor_200:.6} uniform, x{factor_200_tapered:.6} with the \
         altitude-weighted alpha (vs x{factor_400_tapered:.6} at 400 km)",
        drag_400.length(),
        drag_400_active.length()
    );

    // `alpha == 0.0` is legal and is exactly "no modulation", so a scene can keep
    // the wiring in place and still fly the mean profile.
    let neutral = SpaceWeather {
        f107: 250.0,
        f107_ref: SOLAR_ACTIVITY_QUIET_F107,
        alpha: 0.0,
    };
    assert_eq!(
        atmosphere_density_at_model_with(earth, 400_000.0, Some(neutral)).to_bits(),
        rho_400.to_bits(),
        "alpha == 0 must be a bit-identical no-op"
    );
}

/// **One density entry point for both perturbation paths.**
///
/// `mps-cosmos` computes drag on two independent paths, and they have to see the
/// same atmosphere or the engine silently has two different airs:
///
/// * `OrbitIntegration::RapierForce` -> `world.rs::inject_forces_from_collected_tasks`
///   (forces injected into rapier, which advances);
/// * the explicit integrators (Verlet / Yoshida4 / high-order) ->
///   `integrator.rs::add_perturbation_segment`, the perturbation term of
///   `total_acceleration`.
///
/// **Both must call `perturbation::atmosphere_density_at_model_with`** (the model
/// selector plus the optional solar-activity modulation; with `space_weather` at
/// its default `None` this is `atmosphere_density_at_model` exactly). Change one
/// and the other together: during the standard-atmosphere upgrade the two paths
/// did drift for one step of the work - the force-injection path flew US76 while
/// the explicit path (the one the launch test actually uses) still flew the old
/// exponential - and the symptom was *silent*: every ascent number stayed
/// identical, only the reported drag loss moved. `cosmos::world::
/// rapier_force_parallel_inject_matches_analytic_reference` catches that
/// divergence (it compares the injected step against `total_acceleration`), and
/// this test pins the density each path feeds that comparison.
///
/// Four layers, strongest first:
/// 1. **explicit path, runtime**: the drag term of `total_acceleration` (with
///    perturbation minus without) must reproduce `atmospheric_drag_force`
///    evaluated at `atmosphere_density_at_model_with`, and must *not* reproduce
///    the exponential value - so the integrator really uses the model selector's
///    density rather than a copy of the old formula;
/// 2. **RapierForce path, runtime**: the velocity delta of one `world.step` with
///    drag enabled, minus the same step with drag disabled, is the same drag
///    acceleration - so the injection path agrees;
/// 3. **both of the above twice, with space weather off *and* on** (an active 200
///    sfu day against the quiet 70 sfu reference): the new `space_weather` slot
///    has to reach both paths or it has to reach neither, and a field only one of
///    them read would show up here as a factor-10 disagreement;
/// 4. **source guard**: both call sites literally read
///    `atmosphere_density_at_model`, so a later edit cannot bypass the single
///    entry point behind the runtime checks' back.
#[test]
fn both_integration_paths_see_the_same_drag_density() {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::integrator::{AccelContext, total_acceleration};
    use mps_cosmos::offset::Position;
    use mps_cosmos::world::{
        CosmosWorld, CosmosWorldConfig, OrbitIntegration, PerturbationConfig,
        RelativisticCorrection,
    };
    use rapier3d::prelude::{RigidBodyHandle, Rotation};

    let earth = get_celestial_body(CelestialBodyId::Earth);
    const ALTITUDE: f64 = 50_000.0;
    const MASS: f64 = 1_000.0;
    const CD: f64 = 2.2;
    const AREA: f64 = 10.0;
    const DT: f64 = 1.0;
    let position = Vector::new(earth.equatorial_radius + ALTITUDE, 0.0, 0.0);
    // Slow (100 m/s) so rapier's 400 m/s velocity clamp never fires on the
    // injection path; the atmosphere rotates east at ~468 m/s, so the relative
    // speed - and therefore the drag - is not degenerate.
    let velocity = Vector::new(0.0, 100.0, 0.0);

    // The two candidate densities at this altitude. They are a factor of ~3.3
    // apart, so no tolerance below can confuse one for the other.
    let rho_model = atmosphere_density_at_model(earth, ALTITUDE);
    let rho_exponential = atmosphere_density_at(earth, ALTITUDE);
    assert!(
        rho_model > 0.0 && rho_model < 0.5 * rho_exponential,
        "the two models must be distinguishable at {ALTITUDE} m: {rho_model:e} vs \
         {rho_exponential:e} kg/m3"
    );
    let atmosphere_velocity = Vector::new(0.0, 0.0, earth.rotation_rate).cross(position);
    let drag_acceleration = |density: f64| {
        atmospheric_drag_force(velocity, atmosphere_velocity, density, CD, AREA, MASS)
            .expect("valid drag parameters")
            / MASS
    };
    let expected_model = drag_acceleration(rho_model);
    let expected_exponential = drag_acceleration(rho_exponential);
    assert!(
        expected_model.length() > 0.1
            && expected_exponential.length() > 3.0 * expected_model.length(),
        "the drag accelerations must be distinguishable: {:e} vs {:e} m/s2",
        expected_model.length(),
        expected_exponential.length()
    );

    let perturbation = PerturbationConfig {
        enable_drag: true,
        drag_coefficient: CD,
        area: AREA,
        ..PerturbationConfig::default()
    };

    // The two settings both paths are compared under: the mean (US76) density the
    // engine has always flown, and an active-Sun 200 sfu day measured against the
    // quiet 70 sfu reference. The comparison runs **with the solar-activity
    // modulation off and on**, so the new `space_weather` slot cannot be read by
    // one path and ignored by the other - that drift would silently split the
    // engine's one air, which is exactly what this test exists to prevent.
    let active_sun = SpaceWeather {
        f107: 200.0,
        f107_ref: SOLAR_ACTIVITY_QUIET_F107,
        alpha: SOLAR_ACTIVITY_ALPHA_PER_SFU,
    };

    // The explicit-integration path's environment. Only `space_weather` differs
    // between the two iterations.
    let no_celestials: Vec<mps_cosmos::gravity::CelestialSource> = Vec::new();
    let no_n_body: Vec<mps_cosmos::gravity::NBodySource> = Vec::new();
    let no_positions: Vec<Vector> = Vec::new();
    let no_rotations: Vec<Rotation> = Vec::new();
    let no_pos_gm: Vec<(Vector, f64)> = Vec::new();
    // The handle is only read by the n-body self-skip, which this ctx has none of;
    // a real handle from a world keeps the call site honest anyway.
    let probe = Position::from_vector(position);
    let handle = RigidBodyHandle::from_raw_parts(0, 0);

    for weather in [None, Some(active_sun)] {
        let label = if weather.is_some() { "on" } else { "off" };
        let ctx = AccelContext {
            celestials: &no_celestials,
            n_body_sources: &no_n_body,
            source_positions: &no_positions,
            source_rotations: &no_rotations,
            source_pos_gm: &no_pos_gm,
            softening_sq: 0.0,
            central_body: Some(earth),
            sun_position: Vector::ZERO,
            relativistic: RelativisticCorrection::None,
            has_irregular_sources: false,
            nb_parallel: false,
            ff_simd: mps_cosmos::integrator::ff_simd_enabled(),
            frame_origin: mps_cosmos::offset::Offset::ZERO,
            frame_angular_velocity: Vector::ZERO,
            celestial_positions: None,
            frame_positions: None,
            space_weather: weather,
            atmosphere_model: None,
        };
        // The density both paths must see under this setting.
        let rho = atmosphere_density_at_model_with(earth, ALTITUDE, weather);
        let expected = drag_acceleration(rho);

        // ── 1. The explicit-integration path: total_acceleration's drag term. ──
        let with_drag =
            total_acceleration(probe, velocity, MASS, handle, &ctx, Some(&perturbation));
        let without_drag = total_acceleration(probe, velocity, MASS, handle, &ctx, None);
        let explicit_drag = with_drag - without_drag;
        let explicit_error = (explicit_drag - expected).length() / expected.length();
        println!(
            "[paths] space weather {label}: explicit integrator drag = {:.9e} m/s2 (density \
             {rho:.9e} kg/m3)",
            explicit_drag.length()
        );
        assert!(
            explicit_error < 1.0e-9,
            "the explicit integrator's drag {explicit_drag:?} must be the {label}-weather drag \
             {expected:?} (relative error {explicit_error:e})"
        );

        // ── 2. The RapierForce injection path: one step, drag on minus drag off. ──
        let step_velocity = |enable_drag: bool| {
            let mut world = CosmosWorld::new(CosmosWorldConfig {
                gravity: Vector::ZERO,
                dt: DT,
                central_body: Some(earth),
                orbit_integration: OrbitIntegration::RapierForce,
                ..CosmosWorldConfig::default()
            });
            if let Some(weather) = weather {
                assert!(
                    world.set_space_weather(weather.f107, weather.f107_ref, weather.alpha),
                    "the world must accept a finite space-weather setting"
                );
            }
            let body = world.insert_body(
                satellite_builder(MASS, position, velocity, 1.0)
                    .linear_damping(0.0)
                    .angular_damping(0.0),
            );
            world.set_perturbation(
                body,
                PerturbationConfig {
                    enable_drag,
                    ..perturbation
                },
            );
            world.step(DT);
            world.body_linvel(body).expect("live body")
        };
        let injected_drag = (step_velocity(true) - step_velocity(false)) / DT;
        let injection_error = (injected_drag - expected).length() / expected.length();
        println!(
            "[paths] space weather {label}: RapierForce inject drag = {:.9e} m/s2 (density \
             {rho:.9e} kg/m3)",
            injected_drag.length()
        );
        assert!(
            injection_error < 1.0e-6,
            "the injection path's drag {injected_drag:?} must be the {label}-weather drag \
             {expected:?} (relative error {injection_error:e})"
        );
        assert!(
            (explicit_drag - injected_drag).length() <= 1.0e-6 * expected.length().max(1.0e-30),
            "the two paths must see the same density with space weather {label}: explicit \
             {explicit_drag:?} vs injected {injected_drag:?}"
        );
        if weather.is_some() {
            // Sanity: the setting really did reach the drag (a silently ignored field
            // would still pass the agreement checks above, both paths flying the mean).
            assert!(
                rho > 5.0 * rho_model,
                "an active-Sun setting must thicken the 50 km density, got {rho:e} vs {rho_model:e}"
            );
        } else {
            assert_eq!(
                rho.to_bits(),
                rho_model.to_bits(),
                "with no space weather the density must be the mean one, bit for bit"
            );
        }
    }

    // ── 3. Source guard: the single density entry point, in both call sites. ──
    let src = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("mps-cosmos")
        .join("src");
    for file in ["world.rs", "integrator.rs"] {
        let body = std::fs::read_to_string(src.join(file))
            .unwrap_or_else(|e| panic!("{} must be readable: {e}", src.join(file).display()));
        assert!(
            body.contains("crate::perturbation::atmosphere_density_at_model"),
            "{file} must obtain its drag density from atmosphere_density_at_model(_with) (the \
             single entry point every perturbation path shares)"
        );
        assert!(
            !body.contains("crate::perturbation::atmosphere_density_at("),
            "{file} must not call the raw exponential density wrapper directly: Earth's \
             atmosphere is the US76 model"
        );
    }
    println!(
        "[paths] world.rs and integrator.rs both read atmosphere_density_at_model_with, with the \
         modulation off and on"
    );
}

/// **The world-level planet override reaches both drag paths, and "no override"
/// stays bit-identical to the inference.**
///
/// A scene whose central body is not named after the planet it flies (a renamed
/// row, a fictional world, a probe dropped into another planet's air) had no way to
/// choose a profile: the selector only looked at `central_body.name`. The world now
/// carries an override, and this test drives the same two paths
/// `both_integration_paths_see_the_same_drag_density` drives:
///
/// 1. the explicit integrator (`OrbitIntegration::Verlet`, i.e. the in-engine
///    `AccelContext` the world builds, not a hand-built one);
/// 2. the `RapierForce` injection.
///
/// The central body is **Earth** and the override is **Mars**, so the inferred and
/// overridden densities differ by an order of magnitude and neither tolerance below
/// can confuse them. The last part pins the default: `None` (never set, or set back
/// explicitly) reproduces the inferred density bit for bit, so a world that never
/// touches the setting is the world it always was.
#[test]
fn world_atmosphere_override_reaches_both_paths_and_unset_is_bit_identical() {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration, PerturbationConfig};

    const ALTITUDE: f64 = 50_000.0;
    const MASS: f64 = 1_000.0;
    const CD: f64 = 2.2;
    const AREA: f64 = 10.0;
    const DT: f64 = 1.0;
    /// The injection path evaluates the drag once, at the initial velocity, so its
    /// measurement is exact at any step length; the explicit path integrates across
    /// the step, so it is measured over a shorter one (see its tolerance).
    const DT_EXPLICIT: f64 = 2.0e-3;

    let earth = get_celestial_body(CelestialBodyId::Earth);
    let position = Vector::new(earth.equatorial_radius + ALTITUDE, 0.0, 0.0);
    let velocity = Vector::new(0.0, 100.0, 0.0);
    let atmosphere_velocity = Vector::new(0.0, 0.0, earth.rotation_rate).cross(position);

    // The two densities at stake: what the *name* selects (Earth, US76) and what the
    // override selects (Mars, row-scaled). They must be far apart for the checks
    // below to mean anything.
    let rho_inferred = atmosphere_density_at_model_with(earth, ALTITUDE, None);
    let rho_override =
        atmosphere_density_at_model_planet(earth, ALTITUDE, Some(AtmosphereModel::Mars));
    assert!(
        rho_inferred > 0.0 && rho_override > 5.0 * rho_inferred,
        "the override must be distinguishable from the inferred US76 density: {rho_override:e} \
         vs {rho_inferred:e} kg/m3"
    );
    let drag_acceleration = |density: f64| {
        atmospheric_drag_force(velocity, atmosphere_velocity, density, CD, AREA, MASS)
            .expect("valid drag parameters")
            / MASS
    };
    let expected_override = drag_acceleration(rho_override);
    let expected_inferred = drag_acceleration(rho_inferred);

    let perturbation = PerturbationConfig {
        enable_drag: true,
        drag_coefficient: CD,
        area: AREA,
        ..PerturbationConfig::default()
    };

    // One step of a world `mode`, drag on minus drag off, with `model` as the
    // override (`None` = infer).
    let drag_acceleration_through =
        |mode: OrbitIntegration, model: Option<AtmosphereModel>, enable_drag: bool, dt: f64| {
            let mut world = CosmosWorld::new(CosmosWorldConfig {
                gravity: Vector::ZERO,
                dt,
                central_body: Some(earth),
                orbit_integration: mode,
                ..CosmosWorldConfig::default()
            });
            world.set_atmosphere_model(model);
            let body = world.insert_body(
                satellite_builder(MASS, position, velocity, 1.0)
                    .linear_damping(0.0)
                    .angular_damping(0.0),
            );
            world.set_perturbation(
                body,
                PerturbationConfig {
                    enable_drag,
                    ..perturbation
                },
            );
            world.step(dt);
            world.body_linvel(body).expect("live body")
        };

    // ── 1. The explicit integrator path. ──
    let explicit_override = (drag_acceleration_through(
        OrbitIntegration::Verlet,
        Some(AtmosphereModel::Mars),
        true,
        DT_EXPLICIT,
    ) - drag_acceleration_through(
        OrbitIntegration::Verlet,
        Some(AtmosphereModel::Mars),
        false,
        DT_EXPLICIT,
    )) / DT_EXPLICIT;
    let explicit_error =
        (explicit_override - expected_override).length() / expected_override.length();
    println!(
        "[override] explicit integrator drag = {:.9e} m/s2 (density {rho_override:.9e} kg/m3, \
         relative error {explicit_error:e})",
        explicit_override.length()
    );
    // The explicit path integrates the drag across the step, so this is a
    // discretisation-level statement (measured ~1e-3 at this step length), not a bit
    // comparison; the two candidate densities are an order of magnitude apart.
    assert!(
        explicit_error < 1.0e-2,
        "the explicit integrator must fly the overridden Mars profile: {} vs the expected {} \
         m/s2 (relative error {explicit_error:e})",
        explicit_override.length(),
        expected_override.length()
    );

    // ── 2. The RapierForce injection path. ──
    let injected_override = (drag_acceleration_through(
        OrbitIntegration::RapierForce,
        Some(AtmosphereModel::Mars),
        true,
        DT,
    ) - drag_acceleration_through(
        OrbitIntegration::RapierForce,
        Some(AtmosphereModel::Mars),
        false,
        DT,
    )) / DT;
    let injection_error =
        (injected_override - expected_override).length() / expected_override.length();
    println!(
        "[override] RapierForce inject drag = {:.9e} m/s2 (relative error {injection_error:e})",
        injected_override.length()
    );
    assert!(
        injection_error < 1.0e-6,
        "the injection path must fly the overridden Mars profile: {} vs the expected {} m/s2 \
         (relative error {injection_error:e})",
        injected_override.length(),
        expected_override.length()
    );
    assert!(
        (explicit_override - injected_override).length() <= 1.0e-2 * expected_override.length(),
        "both paths must use the override: explicit {explicit_override:?} vs injected \
         {injected_override:?}"
    );

    // ── 3. No override is the inference, bit for bit. `None` written explicitly
    // through the setter must be the untouched world, and both must be the
    // inferred (US76) drag - never the Mars profile. ──
    let untouched = drag_acceleration_through(OrbitIntegration::RapierForce, None, true, DT);
    let cleared = {
        let mut world = CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: DT,
            central_body: Some(earth),
            orbit_integration: OrbitIntegration::RapierForce,
            ..CosmosWorldConfig::default()
        });
        world.set_atmosphere_model(Some(AtmosphereModel::Mars));
        world.clear_atmosphere_model();
        let body = world.insert_body(
            satellite_builder(MASS, position, velocity, 1.0)
                .linear_damping(0.0)
                .angular_damping(0.0),
        );
        world.set_perturbation(body, perturbation);
        world.step(DT);
        world.body_linvel(body).expect("live body")
    };
    let untouched_bits = (
        untouched.x.to_bits(),
        untouched.y.to_bits(),
        untouched.z.to_bits(),
    );
    assert_eq!(
        (
            cleared.x.to_bits(),
            cleared.y.to_bits(),
            cleared.z.to_bits()
        ),
        untouched_bits,
        "a cleared override must be the untouched world, bit for bit: {cleared:?} vs {untouched:?}"
    );
    let untouched_drag = (untouched
        - drag_acceleration_through(OrbitIntegration::RapierForce, None, false, DT))
        / DT;
    assert!(
        (untouched_drag - expected_inferred).length() <= 1.0e-6 * expected_inferred.length(),
        "without an override the engine must keep the inferred US76 density: {} vs {} m/s2",
        untouched_drag.length(),
        expected_inferred.length()
    );
    println!(
        "[override] unset world drag = {:.9e} m/s2 (inferred density {rho_inferred:.9e} kg/m3)",
        untouched_drag.length()
    );
}

#[test]
fn solar_pressure_falls_off_inverse_square_at_au() {
    let sun_dir = Vector::new(-1.0, 0.0, 0.0); // pointing at the sun
    let f_at_au = solar_pressure_force(Vector::new(AU, 0.0, 0.0), sun_dir, 1.0, 1.0, AU);
    let f_at_2au = solar_pressure_force(Vector::new(2.0 * AU, 0.0, 0.0), sun_dir, 1.0, 1.0, AU);
    assert!((f_at_au.length() / f_at_2au.length() - 4.0).abs() < 1e-9);
    // The direction points along +x (away from the sun is the positive SRP direction, -sun_dir = +x)
    assert!(f_at_au.x > 0.0);
}

/// Eclipse attenuation pure function: the occluder is at the origin and the sun on the +x axis. A lit body on the axis behind the occluder -> umbra factor 0.
#[test]
fn eclipse_umbra_factor_is_zero() {
    let occ_r = 6.371e6; // Earth radius
    let sun_r = SUN_EQ_RADIUS; // ~6.957e8
    let d_sun = 1.496e11; // 1 AU
    let sun_pos = Vector::new(d_sun, 0.0, 0.0);
    // The lit body is on the axis 1e8 m directly behind the occluder (origin): axial x>0 and lateral d_perp ~ 0 -> umbra.
    let pos = Vector::new(-1.0e8, 0.0, 0.0);
    let att = eclipse_attenuation(pos, sun_pos, occ_r, sun_r);
    assert!((att - 0.0).abs() < 1e-12, "umbra att={att}");
}

/// Inside the penumbra: the lateral offset lies between the umbra edge and the penumbra edge -> factor in (0,1).
#[test]
fn eclipse_penumbra_factor_between_zero_and_one() {
    let occ_r = 6.371e6;
    let sun_r = SUN_EQ_RADIUS;
    let d_sun = 1.496e11;
    let sun_pos = Vector::new(d_sun, 0.0, 0.0);
    let x = 1.0e9; // 1e9 m behind the occluder (still near the axis, far short of the umbra tip at ~1.4e9)
    let r_umbra = occ_r + (occ_r - sun_r) * x / d_sun;
    let r_pen = occ_r + (occ_r + sun_r) * x / d_sun;
    let d_perp = 0.5 * (r_umbra + r_pen); // the middle of the penumbra
    let pos = Vector::new(-x, d_perp, 0.0);
    let att = eclipse_attenuation(pos, sun_pos, occ_r, sun_r);
    assert!(att > 0.0 && att < 1.0, "penumbra att={att} (want 0<att<1)");
    // Lateral offset out to the penumbra edge (just at first contact) -> the factor approaches 1.
    let pos_out = Vector::new(-x, r_pen * 1.001, 0.0);
    let att_out = eclipse_attenuation(pos_out, sun_pos, occ_r, sun_r);
    assert!(
        (att_out - 1.0).abs() < 1e-9,
        "outside penumbra att={att_out}"
    );
}

/// No occlusion / defaults: the lit body is on the same side as the sun (x<=0) -> factor 1; a zero-radius occluder -> factor 1.
#[test]
fn eclipse_no_occlusion_factor_is_one() {
    let sun_pos = Vector::new(1.496e11, 0.0, 0.0);
    // The lit body is between the sun and the occluder (axial x<=0) -> no shadow.
    let pos_between = Vector::new(0.5e11, 1.0e7, 0.0);
    assert!(
        (eclipse_attenuation(pos_between, sun_pos, 6.371e6, SUN_EQ_RADIUS) - 1.0).abs() < 1e-12
    );
    // Zero-radius occluder -> degenerate return of 1.
    let pos_behind = Vector::new(-1.0e8, 0.0, 0.0);
    assert!((eclipse_attenuation(pos_behind, sun_pos, 0.0, SUN_EQ_RADIUS) - 1.0).abs() < 1e-12);
}

/// Check the absolute torque and the *required* circular-orbit reaction. The
/// latter is an analytic balance, not a claim that the world advances the orbit.
#[test]
fn tidal_torque_drives_spin_toward_synchronous() {
    use mps_formula::celestial_data::G;

    let earth = get_celestial_body(CelestialBodyId::Earth);
    let gm = earth.gm;
    let a = 7.0e6_f64; // low-Earth circular orbit radius
    // Circular orbit: position +x, velocity +y (counter-clockwise, normal +z).
    let pos = Vector::new(a, 0.0, 0.0);
    let v = (gm / a).sqrt();
    let vel = Vector::new(0.0, v, 0.0);
    let n = (gm / a.powi(3)).sqrt();
    let k2 = 0.299_f64;
    let q = 12.0_f64;
    let r_sat = 1.0e3_f64; // 1 km satellite

    // Independent constant-phase-lag quadrupole form; Q remains dimensionless.
    let mass = gm / G;
    let torque_scale = 1.5 * (k2 / q) * G * mass.powi(2) * (r_sat / a).powi(5) / a;
    for ratio in [-1.0, 0.0, 0.5, 1.0, 2.0] {
        let omega = ratio * n;
        let spin = Vector::new(0.3 * n, 0.0, omega); // transverse spin does no work
        let tau = tidal_torque(pos, vel, spin, gm, earth.equatorial_radius, r_sat, k2, q);
        let rate_difference = n - omega;
        let direction = if rate_difference.abs() <= 8.0 * f64::EPSILON * n {
            0.0
        } else {
            rate_difference.signum()
        };
        let gamma = torque_scale * direction;
        assert_eq!((tau.x, tau.y), (0.0, 0.0));
        assert!(
            (tau.z - gamma).abs() <= 1e-14 * torque_scale,
            "ω/n={ratio}: {tau:?}"
        );

        // Equal and opposite tangential forces act at the two mass centres.
        // Their total moment and power depend only on relative position and velocity.
        let force = Vector::new(0.0, -gamma / a, 0.0);
        let orbital_torque = pos.cross(force);
        assert!((tau + orbital_torque).length() <= 1e-14 * torque_scale);
        let spin_power = spin.dot(tau);
        let orbital_power = vel.dot(force);
        let heat = (n - omega) * gamma;
        assert!((spin_power + orbital_power + heat).abs() <= 1e-14 * torque_scale * n);
        if ratio == 1.0 {
            assert_eq!(tau, Vector::ZERO);
        } else {
            assert!(spin_power + orbital_power < 0.0);
        }
    }

    // Strength scaling: R^5; double the radius -> 32x the torque.
    let spin_slow = Vector::new(0.0, 0.0, 0.5 * n);
    let tau_r1 = tidal_torque(
        pos,
        vel,
        spin_slow,
        gm,
        earth.equatorial_radius,
        r_sat,
        k2,
        q,
    );
    let tau_r2 = tidal_torque(
        pos,
        vel,
        spin_slow,
        gm,
        earth.equatorial_radius,
        2.0 * r_sat,
        k2,
        q,
    );
    assert!(
        (tau_r2.z / tau_r1.z - 32.0).abs() < 1e-9,
        "R^5 scaling, got {}",
        tau_r2.z / tau_r1.z
    );

    // Invalid input -> zero.
    for invalid_gm in [-gm, 0.0, f64::NAN] {
        assert_eq!(
            tidal_torque(
                pos,
                vel,
                spin_slow,
                invalid_gm,
                earth.equatorial_radius,
                r_sat,
                k2,
                q
            ),
            Vector::ZERO
        );
    }
    assert_eq!(
        tidal_torque(pos, vel, spin_slow, gm, earth.equatorial_radius, 0.0, k2, q),
        Vector::ZERO
    );
    assert_eq!(
        tidal_torque(
            pos,
            vel,
            spin_slow,
            gm,
            earth.equatorial_radius,
            r_sat,
            k2,
            0.0
        ),
        Vector::ZERO
    );
}

/// **The planet selector in the engine: a Mars scene flies the Mars profile.**
///
/// A scene names its planet by setting the world's `central_body`, and both drag
/// paths hand that body to the density selector, so no world setting and no new
/// C ABI are involved: `atmosphere_density_at_model(mars, h)` is the Mars
/// engineering profile, row-scaled by `surface_density / model.datum_density`
/// exactly as Earth's is row-scaled by `1.225 / 1.225`.
///
/// The check is the ratio the two models predict. The test body sits **on the
/// spin axis** and the engine's atmosphere velocity is `omega x r` with
/// `omega = (0, 0, rotation_rate)`, so on the axis `omega x r` is exactly zero for
/// every planet; the relative speed is then the body's own 100 m/s, identical in
/// both worlds, and since drag is `-0.5*rho*|v_rel|*v_rel*Cd*A/m` the ratio of the
/// two drag accelerations is exactly the ratio of the two densities.
///
/// It also pins that the engine's Mars density is the model times the row's scale
/// factor to the last bit - and, because the shipped row now carries the model's
/// own datum, that the row contributes exactly nothing to the number.
#[test]
fn mars_scene_drag_is_the_ratio_the_two_models_predict() {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration, PerturbationConfig};

    const MASS: f64 = 1_000.0;
    const CD: f64 = 2.2;
    const AREA: f64 = 10.0;
    const DT: f64 = 1.0;
    const ALTITUDE: f64 = 60_000.0;
    const SPEED: f64 = 100.0;

    fn rel(got: f64, want: f64) -> f64 {
        (got - want).abs() / want.abs().max(1.0e-30)
    }

    let earth = get_celestial_body(CelestialBodyId::Earth);
    let mars = get_celestial_body(CelestialBodyId::Mars);

    // One step with drag minus one step without, over dt: the drag acceleration
    // the world's environment produces at that altitude.
    let drag_acceleration = |central: &'static CelestialBody| {
        let position = Vector::new(0.0, 0.0, central.equatorial_radius + ALTITUDE);
        let velocity = Vector::new(0.0, SPEED, 0.0);
        let step_velocity = |enable_drag: bool| {
            let mut world = CosmosWorld::new(CosmosWorldConfig {
                gravity: Vector::ZERO,
                dt: DT,
                central_body: Some(central),
                orbit_integration: OrbitIntegration::RapierForce,
                ..CosmosWorldConfig::default()
            });
            let body = world.insert_body(
                satellite_builder(MASS, position, velocity, 1.0)
                    .linear_damping(0.0)
                    .angular_damping(0.0),
            );
            world.set_perturbation(
                body,
                PerturbationConfig {
                    enable_drag,
                    drag_coefficient: CD,
                    area: AREA,
                    ..PerturbationConfig::default()
                },
            );
            world.step(DT);
            world.body_linvel(body).expect("live body")
        };
        (step_velocity(true) - step_velocity(false)) / DT
    };

    let earth_drag = drag_acceleration(earth);
    let mars_drag = drag_acceleration(mars);
    assert!(
        earth_drag.length() > 1.0e-4 && mars_drag.length() > 1.0e-6,
        "both drags must be measurable: Earth {:e}, Mars {:e} m/s2",
        earth_drag.length(),
        mars_drag.length()
    );

    let rho_earth = atmosphere_density_at_model(earth, ALTITUDE);
    let rho_mars = atmosphere_density_at_model(mars, ALTITUDE);
    assert!(
        rho_earth > 0.0 && rho_mars > 0.0,
        "both models must have a density at {ALTITUDE} m: {rho_earth:e} / {rho_mars:e} kg/m3"
    );

    // The engine's Mars density is the Mars model times the row's own scale
    // factor, bit for bit - the same rule Earth has always used. The shipped row
    // now carries the model's datum, so the factor is exactly 1.0 and the model
    // alone governs.
    let mars_model = AtmosphereModel::Mars
        .density(ALTITUDE)
        .expect("a Mars altitude inside the model");
    let mars_scale = mars.surface_density / AtmosphereModel::Mars.datum_density_kg_m3();
    assert_eq!(
        mars_scale,
        1.0,
        "the shipped Mars row must scale by exactly 1.0, got {mars_scale:.17} (row {:.9} vs datum \
         {:.9})",
        mars.surface_density,
        AtmosphereModel::Mars.datum_density_kg_m3()
    );
    assert_eq!(
        rho_mars.to_bits(),
        mars_model.to_bits(),
        "the engine's Mars density {rho_mars:e} must be the Mars model {mars_model:e}, bit for bit"
    );

    // The row's own exponential uses the model's numbers too (datum density, the
    // fit's isothermal scale height), so it is the same atmosphere up to the
    // rounding of a different arithmetic path - no longer a separate, 29 %-thicker
    // atmosphere that the model path could be confused with.
    let mars_exponential = atmosphere_density_at(mars, ALTITUDE);
    assert!(
        rel(mars_exponential, mars_model) < 1.0e-12,
        "the row's exponential {mars_exponential:e} must be the model's profile {mars_model:e} at \
         {ALTITUDE} m (relative difference {})",
        rel(mars_exponential, mars_model)
    );

    // The ratio the two models predict, and the ratio the engine produces.
    let predicted = rho_mars / rho_earth;
    let measured = mars_drag.length() / earth_drag.length();
    assert!(
        predicted < 0.5,
        "the two planets must be a factor-of-two-apart test, got ratio {predicted:.6}"
    );
    assert!(
        rel(measured, predicted) < 1.0e-6,
        "the Mars drag {:.9e} m/s2 and the Earth drag {:.9e} m/s2 must be in the ratio the two \
         models predict ({measured:.9} measured vs {predicted:.9} predicted)",
        mars_drag.length(),
        earth_drag.length()
    );

    println!(
        "[planets] {:.0} km: rho Mars {rho_mars:.9e} / Earth {rho_earth:.9e} kg/m3 (ratio \
         {predicted:.6}); drag Mars {:.9e} / Earth {:.9e} m/s2 (ratio {measured:.6})",
        ALTITUDE / 1_000.0,
        mars_drag.length(),
        earth_drag.length()
    );
    println!(
        "[planets] Mars row surface_density {:.9} kg/m3 vs the model's datum {:.9} kg/m3 -> scale \
         {mars_scale:.6} (the row now carries the model's own datum, so the model governs)",
        mars.surface_density,
        AtmosphereModel::Mars.datum_density_kg_m3()
    );
}

/// **A Mars drag is the model's own value, and Earth is unchanged bit for bit.**
///
/// The shipped Mars row used to carry `surface_density = 0.020 kg/m^3`, 29 % above
/// the model's own datum (`636 Pa / (191.18 J/(kg*K) * 214 K) = 0.01555 kg/m^3`),
/// and the row scaling `surface_density / datum` carried that into every Mars drag
/// number. The row now carries the model's datum (and the fit's own isothermal
/// scale height), so the scale is exactly `1.0` and the model governs.
///
/// The pin: at a stated altitude the engine's Mars density *and* its drag
/// acceleration are the model's own, to `ROW_DENSITY_TOLERANCE` relative - the old
/// row would have been 28.6 % away, twelve orders of magnitude above it. Earth's
/// row is untouched, so its density and drag stay bit-identical to the US76
/// expression the engine has always used.
#[test]
fn mars_drag_is_the_model_value_and_earth_is_unchanged_bit_for_bit() {
    /// Relative tolerance on "the row contributes nothing": the two sides are the
    /// same float, so this is rounding headroom, not a modelling margin.
    const ROW_DENSITY_TOLERANCE: f64 = 1.0e-12;
    /// A stated altitude inside the Mars model's valid range.
    const ALTITUDE: f64 = 40_000.0;

    fn rel(got: f64, want: f64) -> f64 {
        (got - want).abs() / want.abs().max(1.0e-30)
    }

    let mars = get_celestial_body(CelestialBodyId::Mars);
    let earth = get_celestial_body(CelestialBodyId::Earth);

    // The row's two exponential numbers are the model's own.
    let mars_model = AtmosphereModel::Mars
        .density(ALTITUDE)
        .expect("a valid Mars altitude");
    assert!(
        rel(
            mars.surface_density,
            AtmosphereModel::Mars.datum_density_kg_m3()
        ) < ROW_DENSITY_TOLERANCE,
        "the Mars row density {} must be the model's datum {}",
        mars.surface_density,
        AtmosphereModel::Mars.datum_density_kg_m3()
    );
    let mars_profile = AtmosphereModel::Mars
        .profile()
        .expect("the Mars model has a profile");
    let model_scale_height = mars_profile.specific_gas_constant
        * mars_profile.layers[0].base_temperature_k
        / mars_profile.gravity_m_s2;
    assert!(
        rel(mars.scale_height, model_scale_height) < ROW_DENSITY_TOLERANCE,
        "the Mars row scale height {} must stay consistent with the model's own {} m",
        mars.scale_height,
        model_scale_height
    );

    // The engine's Mars density and drag are the model's, to the stated tolerance.
    let position = Vector::new(mars.equatorial_radius + ALTITUDE, 0.0, 0.0);
    let velocity = Vector::new(0.0, 100.0, 0.0);
    let atmosphere_velocity = Vector::new(0.0, 0.0, mars.rotation_rate).cross(position);
    let rho_engine = atmosphere_density_at_model(mars, ALTITUDE);
    assert!(
        rel(rho_engine, mars_model) < ROW_DENSITY_TOLERANCE,
        "the engine's Mars density {rho_engine:e} must be the model's {mars_model:e} kg/m3 \
         (relative difference {})",
        rel(rho_engine, mars_model)
    );
    let drag = |density: f64| {
        atmospheric_drag_force(velocity, atmosphere_velocity, density, 2.2, 10.0, 1_000.0)
            .expect("valid drag parameters")
    };
    let drag_engine = drag(rho_engine);
    let drag_model = drag(mars_model);
    assert!(
        (drag_engine - drag_model).length() / drag_model.length() < ROW_DENSITY_TOLERANCE,
        "the Mars drag {drag_engine:?} N must be the model's own {drag_model:?} N"
    );

    // Earth: untouched row, so the density and the drag are bit-identical to US76.
    let rho_earth = atmosphere_density_at_model(earth, ALTITUDE);
    let us76 = mps_formula::spaceflight::perturbation::standard_atmosphere_density(ALTITUDE)
        .expect("a valid Earth altitude");
    assert_eq!(
        rho_earth.to_bits(),
        us76.to_bits(),
        "the Earth density {rho_earth:e} must stay bit-identical to US76 {us76:e} kg/m3"
    );
    assert_eq!(
        drag(rho_earth).x.to_bits(),
        drag(us76).x.to_bits(),
        "the Earth drag must stay bit-identical to the US76 drag"
    );
    println!(
        "[mars-row] {ALTITUDE:.0} m: engine {rho_engine:.9e} vs model {mars_model:e} kg/m3 \
         (relative {}); Earth {rho_earth:.9e} kg/m3 bit-identical to US76",
        rel(rho_engine, mars_model)
    );
}

/// **A world that never selects a planet is bit-for-bit yesterday's world.**///
/// The planet models changed exactly one expression: the density the drag path
/// reads. Everything below it (the drag formula, the force injection, the
/// integrators) is untouched, so proving the density is bit-identical proves the
/// world's numbers are - and this test proves it against the **old expression**,
/// written out here as `US76(h) * (surface_density / 1.225)`, over 2001 altitudes
/// from -5 km to 2000 km, comparing `f64::to_bits`.
///
/// It also pins the two identities the engine relies on:
/// * "no planet chosen" (`None`) and "the Earth model chosen" (`Some(Earth)`) are
///   the same function, bit for bit - which is what "the selector defaults to
///   Earth" means for an unset world;
/// * the weather-off form both paths call
///   ([`atmosphere_density_at_model_with`] with `None`) is the same function too,
///   so the solar-activity slot cannot move the default numbers.
#[test]
fn unset_world_reproduces_the_previous_density_bit_for_bit() {
    let earth = get_celestial_body(CelestialBodyId::Earth);

    // The exact expression the selector used before the planet models existed.
    let previous = |altitude: f64| {
        mps_formula::spaceflight::standard_atmosphere_density(altitude)
            .map(|density| density * (earth.surface_density / 1.225))
    };

    let mut compared = 0_u32;
    for step in 0..=2_000 {
        let altitude = -5_000.0 + 2_005_000.0 * step as f64 / 2_000.0;
        let now = atmosphere_density_at_model(earth, altitude);
        match previous(altitude) {
            Some(want) => {
                assert_eq!(
                    now.to_bits(),
                    want.to_bits(),
                    "an unset world must reproduce the old density bit for bit at {altitude} m \
                     ({now:e} vs {want:e} kg/m3)"
                );
                compared += 1;
            }
            None => assert_eq!(
                now, 0.0,
                "below the standard's floor the old path returned 0.0, got {now:e} at {altitude} m"
            ),
        }
        for planet in [None, Some(AtmosphereModel::Earth)] {
            assert_eq!(
                atmosphere_density_at_model_planet(earth, altitude, planet).to_bits(),
                now.to_bits(),
                "None and Some(Earth) must be the same density at {altitude} m"
            );
        }
        assert_eq!(
            atmosphere_density_at_model_with(earth, altitude, None).to_bits(),
            now.to_bits(),
            "the weather-off entry both engine paths call must be the same density at {altitude} m"
        );
    }
    assert!(
        compared > 2_000,
        "the sweep must actually compare inside the standard's range, got {compared}"
    );

    // The planet table did not grow a fifth body: anything else keeps the
    // exponential, which is pinned by
    // `earth_uses_the_standard_atmosphere_and_other_bodies_keep_the_exponential`.
    for none in ["Venus", "Testia", "", "earth"] {
        assert_eq!(
            AtmosphereModel::from_body_name(none),
            None,
            "{none:?} must not select a planet"
        );
    }

    println!(
        "[planets] unset world: {compared} altitudes -5..2000 km bit-identical to US76 * \
         (surface_density / 1.225); None == Some(Earth) == weather-off at every sample"
    );
}
