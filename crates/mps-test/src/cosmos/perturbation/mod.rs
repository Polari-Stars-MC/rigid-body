//! `mps_cosmos::perturbation` tests -- migrated from `crates/mps-cosmos/src/perturbation.rs`.
//!
//! Two atmosphere models live here and must not be confused: Earth flies the US
//! Standard Atmosphere 1976 (`atmosphere_density_at_model`), every other body
//! keeps the single exponential (`atmosphere_density_at`). Both perturbation
//! paths the engine has - the parameter-free explicit integrators and the
//! `RapierForce` force injection - must share the *same* density entry point;
//! changing one call site requires changing the other, which is what
//! `both_integration_paths_see_the_same_drag_density` enforces.

#[cfg(test)]
use mps_cosmos::perturbation::{
    atmosphere_density_at, atmosphere_density_at_model, atmospheric_drag_force,
    eclipse_attenuation, solar_pressure_force, tidal_torque,
};
#[cfg(test)]
use mps_formula::celestial_data::{AU, CelestialBodyId, SUN_EQ_RADIUS, get_celestial_body};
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
/// **Both must call `perturbation::atmosphere_density_at_model`.** Change one and
/// the other together: during the standard-atmosphere upgrade the two paths did
/// drift for one step of the work - the force-injection path flew US76 while the
/// explicit path (the one the launch test actually uses) still flew the old
/// exponential - and the symptom was *silent*: every ascent number stayed
/// identical, only the reported drag loss moved. `cosmos::world::
/// rapier_force_parallel_inject_matches_analytic_reference` catches that
/// divergence (it compares the injected step against `total_acceleration`), and
/// this test pins the density each path feeds that comparison.
///
/// Three layers, strongest first:
/// 1. **explicit path, runtime**: the drag term of `total_acceleration` (with
///    perturbation minus without) must reproduce `atmospheric_drag_force`
///    evaluated at `atmosphere_density_at_model`, and must *not* reproduce the
///    exponential value - so the integrator really uses the model selector's
///    density rather than a copy of the old formula;
/// 2. **RapierForce path, runtime**: the velocity delta of one `world.step` with
///    drag enabled, minus the same step with drag disabled, is the same drag
///    acceleration - so the injection path agrees;
/// 3. **source guard**: both call sites literally read
///    `atmosphere_density_at_model(`, so a later edit cannot bypass the single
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

    // ── 1. The explicit-integration path: total_acceleration's drag term. ──
    let no_celestials: Vec<mps_cosmos::gravity::CelestialSource> = Vec::new();
    let no_n_body: Vec<mps_cosmos::gravity::NBodySource> = Vec::new();
    let no_positions: Vec<Vector> = Vec::new();
    let no_rotations: Vec<Rotation> = Vec::new();
    let no_pos_gm: Vec<(Vector, f64)> = Vec::new();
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
    };
    // The handle is only read by the n-body self-skip, which this ctx has none of;
    // a real handle from a world keeps the call site honest anyway.
    let probe = Position::from_vector(position);
    let with_drag = total_acceleration(
        probe,
        velocity,
        MASS,
        RigidBodyHandle::from_raw_parts(0, 0),
        &ctx,
        Some(&perturbation),
    );
    let without_drag = total_acceleration(
        probe,
        velocity,
        MASS,
        RigidBodyHandle::from_raw_parts(0, 0),
        &ctx,
        None,
    );
    let explicit_drag = with_drag - without_drag;
    let explicit_error = (explicit_drag - expected_model).length() / expected_model.length();
    println!(
        "[paths] explicit integrator drag = {:.9e} m/s2 (US76 {:.9e}, exponential {:.9e})",
        explicit_drag.length(),
        expected_model.length(),
        expected_exponential.length()
    );
    assert!(
        explicit_error < 1.0e-9,
        "the explicit integrator's drag {explicit_drag:?} must be the US76 one {expected_model:?} \
         (relative error {explicit_error:e})"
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
    let injection_error = (injected_drag - expected_model).length() / expected_model.length();
    println!(
        "[paths] RapierForce inject drag = {:.9e} m/s2 (US76 {:.9e}, exponential {:.9e})",
        injected_drag.length(),
        expected_model.length(),
        expected_exponential.length()
    );
    assert!(
        injection_error < 1.0e-6,
        "the injection path's drag {injected_drag:?} must be the US76 one {expected_model:?} \
         (relative error {injection_error:e})"
    );
    assert!(
        (explicit_drag - injected_drag).length() <= 1.0e-6 * expected_model.length().max(1.0e-30),
        "the two paths must see the same density: explicit {explicit_drag:?} vs injected \
         {injected_drag:?}"
    );

    // ── 3. Source guard: the single density entry point, in both call sites. ──
    let src = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("mps-cosmos")
        .join("src");
    for file in ["world.rs", "integrator.rs"] {
        let body = std::fs::read_to_string(src.join(file))
            .unwrap_or_else(|e| panic!("{} must be readable: {e}", src.join(file).display()));
        assert!(
            body.contains("crate::perturbation::atmosphere_density_at_model("),
            "{file} must obtain its drag density from atmosphere_density_at_model (the single \
             entry point every perturbation path shares)"
        );
        assert!(
            !body.contains("crate::perturbation::atmosphere_density_at("),
            "{file} must not call the raw exponential density wrapper directly: Earth's \
             atmosphere is the US76 model"
        );
    }
    println!("[paths] world.rs and integrator.rs both read atmosphere_density_at_model");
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

/// Hut (1981) equilibrium-tide torque formula check: the direction is along the orbital normal and the sign (n - omega_parallel) drives spin synchronisation.
#[test]
fn tidal_torque_drives_spin_toward_synchronous() {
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

    // Subsynchronous: the spin along +z is only half of n -> the torque should be along +z (accelerating toward synchronisation).
    let spin_slow = Vector::new(0.0, 0.0, 0.5 * n);
    let tau_slow = tidal_torque(
        pos,
        vel,
        spin_slow,
        gm,
        earth.equatorial_radius,
        r_sat,
        k2,
        q,
    );
    assert!(
        tau_slow.z > 0.0,
        "sub-synchronous torque must speed up spin, got {:?}",
        tau_slow
    );
    assert!(
        tau_slow.x.abs() < 1e-12 && tau_slow.y.abs() < 1e-12,
        "torque axial only"
    );

    // Supersynchronous: spin = 2n -> the torque should be along -z (decelerating).
    let spin_fast = Vector::new(0.0, 0.0, 2.0 * n);
    let tau_fast = tidal_torque(
        pos,
        vel,
        spin_fast,
        gm,
        earth.equatorial_radius,
        r_sat,
        k2,
        q,
    );
    assert!(
        tau_fast.z < 0.0,
        "super-synchronous torque must slow spin, got {:?}",
        tau_fast
    );

    // Synchronous: spin = n -> the torque is zero (equilibrium-tide locking).
    let spin_sync = Vector::new(0.0, 0.0, n);
    let tau_sync = tidal_torque(
        pos,
        vel,
        spin_sync,
        gm,
        earth.equatorial_radius,
        r_sat,
        k2,
        q,
    );
    let tau_sync_mag =
        (tau_sync.x * tau_sync.x + tau_sync.y * tau_sync.y + tau_sync.z * tau_sync.z).sqrt();
    assert!(
        tau_sync_mag < 1e-12,
        "synchronous → zero torque, got {:?}",
        tau_sync
    );

    // Strength scaling: R^5; double the radius -> 32x the torque.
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
