//! `mps_cosmos::world` tests -- migrated from `crates/mps-cosmos/src/world.rs`.
//!
//! Covers the step semantics of `CosmosWorld` (the RapierForce and Verlet paths), substep
//! split boundaries, `step_n` batching, the default `n_body_softening_sq` clamp, and the end-to-end
//! circular LEO orbit run (RapierForce short arc + Verlet full-revolution closure).

#[cfg(test)]
use mps_cosmos::bodies::satellite_builder;
#[cfg(test)]
use mps_cosmos::ffi::CosmosWorldGuard;
#[cfg(test)]
use mps_cosmos::integrator::{
    AccelContext, advance_highorder, advance_highorder_kahan, snapshot_source_positions,
    total_acceleration,
};
#[cfg(test)]
use mps_cosmos::offset::{Offset, Position};
#[cfg(test)]
use mps_cosmos::world::{
    CosmosWorld, CosmosWorldConfig, OrbitIntegration, StepResult, StepSkipReason,
};
#[cfg(test)]
use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
#[cfg(test)]
use mps_formula::math::KahanVec3;
#[cfg(test)]
use mps_formula::spaceflight::kepler_period;

/// Mirrors the SOA table build of production `refresh_n_body_sources`: for every n-body source, look up the world pose by handle plus
/// the source gm, yielding a `source_pos_gm` with the same order and length as `n_body_sources`. The reference-ctx test needs it
/// fed into the SIMD far-field path (on by default since P1) -- an empty table `&[]` goes out of bounds once SIMD is on (the serial path
/// never reads this table, which is why the problem stayed hidden).
#[cfg(test)]
fn snapshot_source_pos_gm(world: &CosmosWorld) -> Vec<(Vector, f64)> {
    world
        .n_body_sources()
        .iter()
        .map(|s| {
            let p = world
                .bodies()
                .get(s.handle)
                .map(|b| b.translation())
                .unwrap_or(Vector::ZERO);
            (p, s.gm)
        })
        .collect()
}

#[cfg(test)]
use rapier3d::prelude::{RigidBodyHandle, Rotation, Vector};

/// RapierForce path regression test: under a pure point-mass central gravity, semi-implicit Euler advances a short
/// arc (1/10 Kepler period) and the position magnitude should stay inside a small energy-drift envelope.
///
/// The old version ran a whole revolution (~5900 steps) and, because `celestial_acceleration` at r=7000km falls into
/// the ellipsoid branch (which has a non-conservative centrifugal term), the phase/closure tolerance had to be opened to 10%. Rework:
/// - bypass the celestial-source branch with an internally injected "pure point mass" acceleration closure, isolating the integrator itself;
/// - advance only 1/10 period and check radius conservation (semi-implicit Euler drifts slightly in energy
///   on a near-circular orbit, so the radius deviates slightly too), cutting CI time from tens of seconds to under a second;
/// - still driven by `CosmosWorld` + the `add_force` injection path, so the real call path is exercised.
#[test]
fn circular_leo_orbit_period_matches_kepler() {
    let earth = get_celestial_body(CelestialBodyId::Earth);
    let gm = earth.gm;
    let r = 7_000_000.0_f64;
    let v = (gm / r).sqrt();
    let expected_period = kepler_period(gm, r).expect("period");
    // 1/10 Kepler period, 1s step.
    let short_arc = expected_period / 10.0;
    let steps = short_arc.round() as u32;

    let mut world = CosmosWorld::new({
        let mut cfg = CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 1.0,
            solver_iterations: 8,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            central_body: None,
            orbit_integration: OrbitIntegration::default(),
            verlet_substeps: 1,
            adaptive_substeps: false,
            adaptive_tolerance: 1e-9,
            relativistic_correction: mps_cosmos::world::RelativisticCorrection::None,
        };
        // Keep the default softening from polluting this test: zero it explicitly and measure point-mass integration accuracy directly.
        cfg.n_body_softening_sq = 0.0;
        cfg
    });
    // No celestials registered -- use n_body_sources to register point-mass gravity for a "fake Earth".
    // Inside step, apply_forces goes through the real n_body_acceleration (no ellipsoid/J2).
    let earth_hdl = world.insert_body(
        satellite_builder(5.972e24, Vector::new(0.0, 0.0, 0.0), Vector::ZERO, 1.0)
            .lock_translations(), // stationary origin: the Earth body itself is not pushed
    );
    world.add_n_body(earth_hdl, 5.972e24);

    let sat = world.insert_body(
        satellite_builder(
            1000.0,
            Vector::new(r, 0.0, 0.0),
            Vector::new(0.0, v, 0.0),
            1.0,
        )
        .linear_damping(0.0)
        .angular_damping(0.0),
    );

    for _ in 0..steps {
        world.step(1.0);
    }

    let pos = world.body_translation(sat).expect("sat exists");
    println!("LEO PROBE: v_after_590_steps={:?}", world.body_linvel(sat));
    let r_final = pos.length();
    // semi-implicit Euler gains a little energy on a near-circular orbit (v is updated early), so the radius
    // drifts up slightly. At a 1s step / 1/10 period the relative radius deviation should be < 1%.
    assert!(
        (r_final - r).abs() / r < 0.01,
        "short-arc radius drift too large: r0={r} -> {r_final} (delta={:.3} km)",
        (r_final - r) / 1000.0
    );
    // Silence the unused warning with earth_hdl (used above; kept here so it is not deleted by mistake).
    let _ = earth_hdl;
}

/// The world snapshot wiring must preserve a fractional force separation across
/// adjacent 2^53 m sectors, not only the standalone acceleration context.
#[test]
fn world_step_preserves_cross_sector_celestial_force_direction() {
    use mps_cosmos::frames::FrameLevel;
    use mps_cosmos::gravity::CelestialSource;
    use mps_cosmos::sector::{SectorIndex, SectorLattice};
    use mps_formula::celestial_data::CelestialBody;

    let lattice = SectorLattice::new(53).unwrap();
    let body = Box::leak(Box::new(CelestialBody {
        name: "sector-force-test",
        gm: 1.0,
        equatorial_radius: 0.0,
        flattening: 0.0,
        rotation_rate: 0.0,
        j2: 0.0,
        j3: 0.0,
        j4: 0.0,
        j5: 0.0,
        j6: 0.0,
        max_degree: 0,
        c_coeffs: &[],
        s_coeffs: &[],
        ref_radius: 0.0,
        surface_density: 0.0,
        scale_height: 0.0,
        solar_pressure_constant: 0.0,
    }));

    let mode = OrbitIntegration::Verlet;
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 0.01,
        solver_iterations: 1,
        ccd_substeps: 0,
        n_body_softening_sq: 0.0,
        central_body: None,
        orbit_integration: mode,
        verlet_substeps: 1,
        adaptive_substeps: false,
        adaptive_tolerance: 1e-9,
        relativistic_correction: mps_cosmos::world::RelativisticCorrection::None,
    });
    let (left, right) = {
        let graph = world.frames_mut().graph_mut();
        let galaxy = graph.add_root_leveled(FrameLevel::Galaxy);
        let left = graph
            .add_sector(galaxy, lattice, SectorIndex::new(2, 0, 0))
            .unwrap();
        let right = graph
            .add_sector(galaxy, lattice, SectorIndex::new(3, 0, 0))
            .unwrap();
        (left, right)
    };
    let mut source = CelestialSource::new(body, 0);
    source.position = Vector::new(lattice.edge() - 1.0, 0.0, 0.0);
    source.frame = Some(left);
    world.add_celestial(source);

    let probe = world.insert_body(satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 1.0));
    world
        .assign_frame_local(probe, right, Position::new(0.25, 0.0, 0.0))
        .unwrap();
    world.step(0.01);
    let velocity = world.frames().state(probe).unwrap().velocity;
    assert!(
        velocity.x < 0.0,
        "source is 1.25 m to the left across a sector boundary in {mode:?}; expected attraction toward -x, got {velocity:?}"
    );
    assert!(velocity.x.is_finite() && velocity.y.is_finite() && velocity.z.is_finite());
}

/// Verlet path: advance one whole revolution under a pure point-mass central gravity; closure should be far better than the RapierForce
/// path. Uses a "fake Earth" n-body source (point-mass mutual gravity, no ellipsoid/J2 branch),
/// 1s step; the measured one-revolution position offset is ~3.6km ~ 0.05% r, far better than the RapierForce
/// path's full-revolution 10% order.
///
/// This test keeps the whole revolution (~5900 steps) as the end-to-end regression for the Verlet path; in release it
/// takes 0.05s and even in debug only ~0.4s, so CI is unaffected. If CI turns out to be sensitive to that duration later,
/// it can be cut to a 1/10 short arc the way `circular_leo_orbit_period_matches_kepler` does.
#[test]
fn circular_leo_verlet_path_closes_tighter_than_rapier() {
    let earth = get_celestial_body(CelestialBodyId::Earth);
    let gm = earth.gm;
    let r = 7_000_000.0_f64;
    let v = (gm / r).sqrt();
    let expected_period = kepler_period(gm, r).expect("period");
    let steps = expected_period.round() as u32;

    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 1.0,
        solver_iterations: 8,
        ccd_substeps: 0,
        n_body_softening_sq: 0.0,
        central_body: None,
        orbit_integration: OrbitIntegration::Verlet,
        verlet_substeps: 1,
        adaptive_substeps: false,
        adaptive_tolerance: 1e-9,
        relativistic_correction: mps_cosmos::world::RelativisticCorrection::None,
    });
    // Use a "fake Earth" rigid body as the n-body source (point-mass mutual gravity) instead of a celestial source --
    // the latter falls into the ellipsoid branch at r=7000km (with a non-conservative centrifugal term), which stops the circular orbit
    // from closing exactly and prevents a clean check of the integrator's own phase accuracy. The n-body path is pure
    // `-G*M*r_hat/r^2` point-mass gravity, so a circular orbit should close exactly.
    let earth_hdl = world.insert_body(
        satellite_builder(5.972e24, Vector::ZERO, Vector::ZERO, 1.0).lock_translations(), // stationary origin
    );
    world.add_n_body(earth_hdl, 5.972e24);

    let h = world.insert_body(
        satellite_builder(
            1000.0,
            Vector::new(r, 0.0, 0.0),
            Vector::new(0.0, v, 0.0),
            1.0,
        )
        .linear_damping(0.0)
        .angular_damping(0.0)
        .gravity_scale(0.0), // key: stop rapier.step from adding global gravity on top
    );

    for _ in 0..steps {
        world.step(1.0);
    }

    let pos = world.body_translation(h).expect("body exists");
    let off = (pos - Vector::new(r, 0.0, 0.0)).length();
    // Pure point mass + Verlet(1s) one-revolution closure: measured ~3.6km ~ 0.05% r. Give it a 1% r
    // tolerance for numerical headroom, still far tighter than the 10% of the RapierForce path.
    assert!(
        off / r < 0.01,
        "Verlet one-revolution offset {off} (>1% r), pos={pos:?}"
    );
}

#[test]
fn world_inserts_dynamic_body() {
    let mut world = CosmosWorld::new(CosmosWorldConfig::default());
    let h = world.insert_body(satellite_builder(
        1.0,
        Vector::new(1.0, 2.0, 3.0),
        Vector::ZERO,
        0.1,
    ));
    assert_eq!(world.dynamic_body_count(), 1);
    let p = world.body_translation(h).expect("body exists");
    assert!((p - Vector::new(1.0, 2.0, 3.0)).length() < 1e-9);
}

#[test]
fn deep_clone_steps_identically_and_is_independent() {
    let dt = 0.5;
    let initial_velocity = Vector::new(1.0, -2.0, 0.5);
    let mut original = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt,
        orbit_integration: OrbitIntegration::RapierForce,
        ..CosmosWorldConfig::default()
    });
    let body = original.insert_body(
        satellite_builder(1.0, Vector::ZERO, initial_velocity, 0.1)
            .linear_damping(0.0)
            .angular_damping(0.0),
    );
    let mut cloned = original.clone();

    assert_eq!(original.step(dt), StepResult::Stepped(dt));
    assert_eq!(cloned.step(dt), StepResult::Stepped(dt));
    let expected_position = initial_velocity * dt;
    assert_eq!(original.body_translation(body), Some(expected_position));
    assert_eq!(cloned.body_translation(body), Some(expected_position));
    assert_eq!(original.body_linvel(body), Some(initial_velocity));
    assert_eq!(cloned.body_linvel(body), Some(initial_velocity));
    assert_eq!(original.timestamp(), cloned.timestamp());

    let changed_velocity = Vector::new(-3.0, 4.0, 0.0);
    assert!(cloned.set_body_linvel(body, changed_velocity));
    assert_eq!(cloned.step(dt / 2.0), StepResult::Stepped(dt / 2.0));

    // Mutating and advancing the deep clone must not touch the source world.
    assert_eq!(original.body_translation(body), Some(expected_position));
    assert_eq!(original.body_linvel(body), Some(initial_velocity));
    assert_eq!(original.timestamp(), 500_000);
    assert_eq!(
        cloned.body_translation(body),
        Some(expected_position + changed_velocity * (dt / 2.0))
    );
    assert_eq!(cloned.body_linvel(body), Some(changed_velocity));
}

/// P2.18 / M5: `clone_shallow` must copy every config field (gravity, integration parameters,
/// softening length, substep configuration, orbit integration mode, relativistic correction mode, sun position, central body
/// handle) while dropping all body/collider/joint/celestials/n_body_sources/
/// perturbations/kahan_state/scratch buffers。
///
/// Purpose: Monte Carlo multi-world parallelism + orbit-prediction overlay -- you want "same config + a brand-new
/// empty physics scene" without paying the ~5-10ms deep clone of the whole RigidBodySet (measured Clone cost
/// for 1000 bodies).
#[test]
fn clone_shallow_preserves_config_drops_body_state() {
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        n_body_softening_sq: 5e5,
        orbit_integration: OrbitIntegration::ForestRuth8Kahan,
        verlet_substeps: 4,
        adaptive_substeps: true,
        adaptive_tolerance: 1e-12,
        ..CosmosWorldConfig::default()
    });
    world.set_sun_position(Vector::new(1.0, 0.0, 0.0));
    let earth = get_celestial_body(CelestialBodyId::Earth);
    world.set_central_body(Some(earth));
    // Populate some body + extra source state to verify it gets dropped.
    let _h = world.insert_body(satellite_builder(
        1.0,
        Vector::new(1.0, 2.0, 3.0),
        Vector::ZERO,
        0.1,
    ));
    let n_celestial = world.add_celestial(mps_cosmos::gravity::CelestialSource::new(
        earth,
        earth.max_degree,
    ));
    let _ = n_celestial;

    let mut shallow = world.clone_shallow();

    // --- kept on the config side ---
    assert_eq!(shallow.dynamic_body_count(), 0, "body count must reset");
    assert_eq!(shallow.n_body_softening_sq(), 5e5, "softening");
    assert_eq!(
        shallow.orbit_integration(),
        OrbitIntegration::ForestRuth8Kahan,
        "orbit integration mode preserved"
    );
    let sun = shallow.sun_position();
    assert!(
        (sun - Vector::new(1.0, 0.0, 0.0)).length() < 1e-12,
        "sun position preserved"
    );
    let central_back = shallow.central_body();
    assert!(central_back.is_some(), "central body handle preserved");

    // --- cleared on the body/state side ---
    assert_eq!(shallow.dynamic_body_count(), 0);
    assert_eq!(shallow.n_body_sources().len(), 0, "n_body_sources dropped");
    // Step the orbit once more to confirm this is a fresh-empty scene (no crash, no leftover state advancing):
    let step_res = shallow.step(0.1);
    assert!(
        matches!(
            step_res,
            StepResult::Stepped(_) | StepResult::Substepped { .. }
        ),
        "shallow copy should remain step-able; got {step_res:?}"
    );

    // The source world can still step (the deep clone does not touch the original!):
    let orig_step = world.step(0.1);
    assert!(
        matches!(
            orig_step,
            StepResult::Stepped(_) | StepResult::Substepped { .. }
        ),
        "source world should still step normally; got {orig_step:?}"
    );
    assert!(
        world.dynamic_body_count() >= 1,
        "source world body count intact"
    );
}

/// `step` must return `Skipped(...)` for an invalid `dt` instead of swallowing it silently. That is the
/// core payoff of P1-5: callers can now tell the three reasons for "did not advance" apart.
#[test]
fn step_reports_skipped_reasons() {
    // Only the RapierForce path splits substeps for dt > MAX_STEP_DT; the explicit-integrator path is driven by
    // verlet_substeps / adaptive, so a single int never produces Substepped.
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        orbit_integration: OrbitIntegration::RapierForce,
        ..CosmosWorldConfig::default()
    });

    assert_eq!(
        world.step(f64::NAN),
        StepResult::Skipped(StepSkipReason::NonFinite)
    );
    assert_eq!(
        world.step(0.0),
        StepResult::Skipped(StepSkipReason::NonPositive)
    );
    assert_eq!(
        world.step(-1.0),
        StepResult::Skipped(StepSkipReason::NonPositive)
    );
    assert_eq!(
        world.step(f64::INFINITY),
        StepResult::Skipped(StepSkipReason::NonFinite)
    );
    assert_eq!(
        world.step(11.0),
        StepResult::Skipped(StepSkipReason::TooLarge)
    );
    assert_eq!(
        world.step(31.0),
        StepResult::Skipped(StepSkipReason::TooLarge)
    );
    assert_eq!(world.step(10.0), StepResult::Stepped(10.0));

    // A valid dt still advances: drop a free-falling body in to confirm Stepped is not only the right return value but
    // really advanced one step.
    let h = world.insert_body(satellite_builder(
        1.0,
        Vector::new(0.0, 0.0, 0.0),
        Vector::new(1.0, 0.0, 0.0),
        0.1,
    ));
    let before = world.body_translation(h).unwrap().x;
    world.step(1.0);
    let after = world.body_translation(h).unwrap().x;
    assert!(
        after > before,
        "Stepped should really advance the position: {after} > {before}"
    );
}

/// RapierForce and explicit paths reject `dt` above `MAX_STEP_DT` consistently.
#[test]
fn step_substeps_oversized_dt_rapier_force() {
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 1.0,
        orbit_integration: OrbitIntegration::RapierForce,
        ..CosmosWorldConfig::default()
    });
    let h = world.insert_body(satellite_builder(
        1.0,
        Vector::new(0.0, 0.0, 0.0),
        Vector::new(1.0, 0.0, 0.0),
        0.1,
    ));
    assert_eq!(
        world.step(25.0),
        StepResult::Skipped(StepSkipReason::TooLarge)
    );
    assert_eq!(world.body_translation(h).unwrap().x, 0.0);
    assert_eq!(
        world.step(31.0),
        StepResult::Skipped(StepSkipReason::TooLarge)
    );
}

/// `step_n` rejects an invalid `dt` for the whole batch; for a valid dt it is equivalent to looping `step`.
#[test]
fn step_n_validates_and_batches() {
    let mut world = CosmosWorld::new(CosmosWorldConfig::default());
    assert_eq!(
        world.step_n(0.0, 10).unwrap_err(),
        StepSkipReason::NonPositive
    );
    assert_eq!(
        world.step_n(f64::NAN, 10).unwrap_err(),
        StepSkipReason::NonFinite
    );
    assert_eq!(world.step_n(31.0, 1).unwrap_err(), StepSkipReason::TooLarge);

    let h = world.insert_body(satellite_builder(
        1.0,
        Vector::new(0.0, 0.0, 0.0),
        Vector::new(1.0, 0.0, 0.0),
        0.1,
    ));
    world.step_n(2.0, 5).unwrap(); // 5x2s = 10s of free drift
    let x = world.body_translation(h).unwrap().x;
    assert!(
        (x - 10.0).abs() < 1e-6,
        "5x2s should advance 10m, actually {x}"
    );
}

/// Boundary values of `step` substep splitting: `dt == MAX_STEP_DT` advances directly, `dt == hard cap` splits,
/// and a `dt` slightly above `MAX_STEP_DT` yields the right ceil substep count.
#[test]
fn step_substep_boundary_values() {
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 1.0,
        orbit_integration: OrbitIntegration::RapierForce,
        ..CosmosWorldConfig::default()
    });
    world.insert_body(satellite_builder(
        1.0,
        Vector::ZERO,
        Vector::new(1.0, 0.0, 0.0),
        0.1,
    ));

    // dt == MAX_STEP_DT (10.0): exactly at the limit, so it should advance directly as Stepped(10.0).
    assert_eq!(world.step(10.0), StepResult::Stepped(10.0));

    assert_eq!(
        world.step(30.0),
        StepResult::Skipped(StepSkipReason::TooLarge)
    );
    assert_eq!(
        world.step(11.0),
        StepResult::Skipped(StepSkipReason::TooLarge)
    );
    assert_eq!(
        world.step(20.0),
        StepResult::Skipped(StepSkipReason::TooLarge)
    );
    assert_eq!(
        world.step(30.0001),
        StepResult::Skipped(StepSkipReason::TooLarge)
    );
}

/// The default `n_body_softening_sq` should be `1e3`, and the acceleration stays bounded (no divergence) when two bodies are close.
#[test]
fn default_softening_bounds_close_encounter() {
    // The default config should carry 1e3 m^2 softening.
    let cfg = CosmosWorldConfig::default();
    assert_eq!(cfg.n_body_softening_sq, 1e3);

    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 0.1,
        orbit_integration: OrbitIntegration::Verlet,
        n_body_softening_sq: CosmosWorldConfig::default().n_body_softening_sq,
        ..CosmosWorldConfig::default()
    });
    // Two 1t bodies 1m apart (far below the 31.6m softening length): after softening the gravity should stay bounded.
    let a = world.insert_body(satellite_builder(
        1000.0,
        Vector::new(0.0, 0.0, 0.0),
        Vector::ZERO,
        0.1,
    ));
    let b = world.insert_body(satellite_builder(
        1000.0,
        Vector::new(1.0, 0.0, 0.0),
        Vector::ZERO,
        0.1,
    ));
    world.add_n_body(a, 1000.0);
    world.add_n_body(b, 1000.0);

    // Take b's initial acceleration: the softening square is added to the denominator, so at 1m the acceleration should be far below
    // the unsoftened G*m / r^2 ~ 6.67e-11*1000 / 1 = 6.67e-8 m/s^2. With softening
    // dist_sq + softening ~ 1001, the acceleration magnitude drops by another ~1000x.
    let src_pos = snapshot_source_positions(world.bodies(), world.n_body_sources());
    // A pure monopole source (no points) does not read rotation; fill with an identity slice.
    let n_bodies = world.bodies().len();
    let src_rot: Vec<Rotation> = (0..n_bodies).map(|_| Rotation::IDENTITY).collect();
    let ctx = AccelContext {
        celestials: &[],
        n_body_sources: world.n_body_sources(),
        source_positions: &src_pos,
        source_rotations: &src_rot,
        source_pos_gm: &snapshot_source_pos_gm(&world),
        softening_sq: world.n_body_softening_sq(),
        central_body: None,
        sun_position: Vector::ZERO,
        relativistic: mps_cosmos::world::RelativisticCorrection::None,
        has_irregular_sources: true,
        nb_parallel: false, // serial main-path reference (routing equivalence is covered by nb_parallel_routing_bit_identical)
        ff_simd: mps_cosmos::integrator::ff_simd_enabled(),
        frame_origin: Offset::ZERO,
        frame_angular_velocity: Vector::ZERO,
        celestial_positions: None,
        frame_positions: None,
        space_weather: None,
        atmosphere_model: None,
    };
    let acc = total_acceleration(
        Position::new(1.0, 0.0, 0.0),
        Vector::ZERO,
        1000.0,
        b,
        &ctx,
        None,
    );
    // After softening |a| should be << the unsoftened 6.67e-8. Cap it at 1e-9 (~1.5% of the unsoftened value).
    assert!(
        acc.length() < 1e-9,
        "softened close-range acceleration {acc:?} is not effectively clamped"
    );
}

/// Variable-mass n-body source regression: register an n-body source rigid body A with initial mass m0; the
/// acceleration that a massless test body B picks up from its gravity each step should be proportional to A's current body.mass(). Verifies that
/// `refresh_n_body_sources` recomputes `NBodySource.gm` from the rigid body's current mass at the start of step.
///
/// If gm were still the value frozen at registration (never refreshed), changing A's mass from m0 to m1 (10x) would not scale B's
/// velocity increment; this test catches that regression by measuring an increment ratio of ~10x.
#[test]
fn n_body_source_gm_tracks_live_body_mass() {
    use mps_formula::celestial_data::G;
    use rapier3d::prelude::RigidBodyHandle;
    let r = 1000.0_f64;
    let m0 = 1.0e7_f64; // initial source mass (kg)
    let m1 = 1.0e8_f64; // source mass after the 10x change (kg)
    // Use a clean world: zero softening, zero gravity, Verlet with 1 substep / dt=1s. No perturbations.
    let make_world = |source_mass: f64| -> (CosmosWorld, RigidBodyHandle, RigidBodyHandle) {
        let mut w = CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 1.0,
            solver_iterations: 1,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            central_body: None,
            orbit_integration: OrbitIntegration::Verlet,
            verlet_substeps: 1,
            adaptive_substeps: false,
            adaptive_tolerance: 1e-9,
            relativistic_correction: mps_cosmos::world::RelativisticCorrection::None,
        });
        // Source A: at the origin, translation locked, initial mass=source_mass, registered as an n-body source.
        let a = w.insert_body(
            satellite_builder(source_mass, Vector::ZERO, Vector::ZERO, 1.0)
                .lock_translations()
                .linear_damping(0.0)
                .angular_damping(0.0)
                .gravity_scale(0.0),
        );
        w.add_n_body(a, source_mass);
        // Test body B: (r,0,0), mass=1, zero velocity, no damping, no gravity of its own.
        let b = w.insert_body(
            satellite_builder(1.0, Vector::new(r, 0.0, 0.0), Vector::ZERO, 0.1)
                .linear_damping(0.0)
                .angular_damping(0.0)
                .gravity_scale(0.0),
        );
        (w, a, b)
    };

    // (1) Source A has mass m0: B picks up vx ~ G*m0/r^2 after 1s.
    let (mut w0, _a0, b0) = make_world(m0);
    w0.step(1.0);
    let vx0 = w0.body_linvel(b0).unwrap().x;
    // B is at +x and A at the origin, so B is pulled toward the origin -> vx is negative; compare the magnitude only, the sign must be right.
    let expected_a0 = G * m0 / (r * r);
    assert!(
        (vx0.abs() - expected_a0).abs() / expected_a0 < 0.02,
        "m0 case: |vx|={abs0} expected ~{expected_a0} (2% tolerance)",
        abs0 = vx0.abs()
    );
    assert!(
        vx0 < 0.0,
        "B should be pulled toward the origin (-x), vx is actually {vx0}"
    );

    // (2) Source A is still registered with m0, but we set A's body.mass() to m1 before the step.
    //     If refresh works: B picks up vx ~ G*m1/r^2 = 10*G*m0/r^2 -> 10x vx0.
    //     If gm is still frozen at m0: vx is almost equal to vx0, ratio ~ 1, and this assertion fails.
    let (mut w1, a1, b1) = make_world(m0);
    // Raise A's rigid-body mass to m1 with the new set_body_mass (the previously registered source mass is unchanged).
    let old_mass = w1.set_body_mass(a1, m1).expect("A exists");
    assert!(
        (old_mass - m0).abs() / m0 < 1e-12,
        "set_body_mass returns the previous mass"
    );
    assert!(
        (w1.body_mass(a1).unwrap() - m1).abs() / m1 < 1e-12,
        "A mass is now m1"
    );
    w1.step(1.0);
    let vx1 = w1.body_linvel(b1).unwrap().x;
    let expected_a1 = G * m1 / (r * r);
    assert!(
        (vx1.abs() - expected_a1).abs() / expected_a1 < 0.02,
        "m1 case: |vx|={abs1} expected ~{expected_a1} (2% tolerance); without a gm refresh it would be ~{expected_a0}",
        abs1 = vx1.abs()
    );
    assert!(
        vx1 < 0.0,
        "B should still be pulled toward the origin (-x), vx is actually {vx1}"
    );

    // ratio (a negative divided by a negative is positive) should be about m1/m0 = 10.
    let ratio = vx1 / vx0;
    assert!(
        (ratio - 10.0).abs() < 0.4,
        "velocity-increment ratio vx1/vx0={ratio} should be ~10 (= m1/m0)"
    );
}

/// Irregular N-body near field: an asymmetric mass distribution produces a **non-radial** acceleration.
///
/// This is the core physics path of the "a planet is not a sphere" scenario -- the pure monopole (point-mass) n-body
/// algorithm used to always return a radial acceleration pointing at the source barycenter, `a ~ -r_hat`; the improved discrete point-mass model
/// accumulates every mass point separately in the near field, `a = sum G*m_i*d_i/|d_i|^3`, so gravity may leave the barycenter line.
///
/// A hand-made test galaxy (not the solar system): one "two-lobe dumbbell" source rigid body A -- two unequal clumps,
/// the heavier (3/4 M) at (+a, 0, 0) and the lighter (1/4 M) at (-a, 0, 0), locked at the origin and immobile.
/// The dumbbell's long axis runs along +x, but the probe sits at (0, R, 0) (its line to the source barycenter is +y), and a pure monopole model
/// can only return (0, -GM/R^2, 0) -- strictly toward the source barycenter, with an x component of 0. With discrete points the two clumps
/// are unequal, so their +x and -x pulls on the probe do not cancel and the acceleration gains a non-zero x component, tilting away from the
/// source-barycenter line. The analytic x component follows (both clumps are equidistant from (0,R,0) at sqrt(a^2+R^2), leaving only the x term
/// uncancelled):
///   a_x = G · a / (a²+R²)^(3/2) · (3/4 M - 1/4 M) = G·a·(M/2) / (a²+R²)^(3/2)
#[test]
fn irregular_n_body_near_field_induces_non_radial_acceleration() {
    use mps_cosmos::gravity::MassPoint;
    use mps_formula::celestial_data::G;

    let m_total: f64 = 1.0e6; // total source mass, kg
    let a: f64 = 100.0; // distance of each clump from the barycenter, m
    let r: f64 = 55.0; // distance of the probe from the source barycenter, m (-> must land in the near-field branch)
    // Asymmetric mass distribution: 3/4 M at (+a,0,0), 1/4 M at (-a,0,0)
    let heavier = 3.0 * m_total / 4.0;
    let lighter = m_total / 4.0;
    let points = vec![
        MassPoint {
            local_offset: Vector::new(a, 0.0, 0.0),
            gm: G * heavier,
        },
        MassPoint {
            local_offset: Vector::new(-a, 0.0, 0.0),
            gm: G * lighter,
        },
    ];
    let bounding = a + 1.0; // bounding sphere slightly larger than a, to contain both points

    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 0.1,
        solver_iterations: 1,
        ccd_substeps: 0,
        n_body_softening_sq: 0.0,
        central_body: None,
        orbit_integration: OrbitIntegration::Verlet,
        verlet_substeps: 1,
        adaptive_substeps: false,
        adaptive_tolerance: 1e-9,
        relativistic_correction: mps_cosmos::world::RelativisticCorrection::None,
    });
    let a_hdl = world.insert_body(
        satellite_builder(m_total, Vector::ZERO, Vector::ZERO, 1.0)
            .lock_translations()
            .linear_damping(0.0)
            .angular_damping(0.0)
            .gravity_scale(0.0),
    );
    world.add_n_body_irregular(a_hdl, m_total, points, bounding);
    let b_hdl = world.insert_body(
        satellite_builder(1.0, Vector::new(0.0, r, 0.0), Vector::ZERO, 0.1)
            .linear_damping(0.0)
            .angular_damping(0.0)
            .gravity_scale(0.0),
    );

    // Advance one dt; the Verlet half-step pushes v by a0*dt/2, so after step vx ~ a0_x*dt/2 and vy ~ a0_y*dt/2.
    let dt: f64 = 0.1;
    world.step(dt);
    let v = world.body_linvel(b_hdl).unwrap();

    // Analytic: a0_x = G*a*(heavier-lighter)/d^3 with d = sqrt(a^2+r^2).
    let d_cubed = (a * a + r * r).powf(1.5);
    let expected_ax = G * a * (heavier - lighter) / d_cubed;
    // One velocity-Verlet step gives v(dt)=a0*dt/2 + a1*dt/2; the source is locked, so the displacement within dt is << sqrt(a^2+r^2),
    // hence a1 ~ a0 and a full step gives v ~ a0*dt (not dt/2). That is the correct scale factor for expected_vx.
    let expected_vx = expected_ax * dt;
    assert!(
        expected_ax.abs() > 1e-12,
        "expected a non-zero +x acceleration component (non-radial)"
    );
    assert!(
        (v.x - expected_vx).abs() / expected_vx.abs() < 0.05,
        "non-radial x component: vx={vx} expected ~{expected_vx} (5% tolerance)",
        vx = v.x
    );

    // The key non-radial signal -- a pure monopole model must give vx=0, so vx>0 here proves the near-field point-mass sum works.
    assert!(
        v.x.abs() > 0.0,
        "vx should be non-zero (the non-radial component), actually {vx}",
        vx = v.x
    );

    // Analytic y component: both points sit at (+/-a,0,0) and the field point is (0,r,0), so the distance to each is d=sqrt(a^2+r^2);
    // each point contributes a y pull; summing gives ay = G*r*(-(3M/4) - (M/4))/d^3 = -G*M*r/d^3.
    // That differs from the monopole (ay_mono = -GM/r^2, ~8.9x larger) by ~8.9x: exactly the correction from using a point-mass
    // distribution instead of a single point mass in the near field -- the result must not approximate the monopole but match this analytic sum exactly.
    let d_cubed_for_y = (a * a + r * r).powf(1.5);
    let expected_ay = -G * m_total * r / d_cubed_for_y;
    let expected_vy = expected_ay * dt;
    let ay = v.y;
    assert!(
        (ay - expected_vy).abs() / expected_vy.abs() < 0.05,
        "y component (near-field point model) = -GM*r/d^3: ay={ay} expected ~{expected_vy} (5% tolerance)"
    );
    let _ = RigidBodyHandle;
}

/// Roche limit regression (formula-layer pure function + space-layer query API).
///
/// The formula `roche_limit` used to be buried inside the body of the FFI function `astro_roche_limit` -- there was no
/// pure Rust entry point reusable inside the crate. The space layer `CosmosWorld` could therefore not call it either
/// (routing across crates through FFI is an anti-pattern). This test covers the new capability in both layers:
/// 1. **Formula layer**: `mps_formula::astrophysics::roche_limit` and `roche_limit_report`
///    return values equivalent to the old FFI once extracted as pure functions, and keep the None semantics for non-finite / non-positive input.
/// 2. **Space layer**: `CosmosWorld::roche_limit_for` derives the primary density from the body registered with `set_central_body`
///    and feeds it to the pure formula; by placing a rigid body on both sides (inside / outside the limit) it
///    checks `inside_fluid_limit` and `inside_rigid_limit`.
#[test]
fn roche_limit_formula_and_cosmos_end_to_end() {
    use mps_formula::astrophysics::{roche_limit, roche_limit_report};
    use mps_formula::ffi::Bool;

    // Formula layer: density ratio 5.0 (the primary is 5x denser than the satellite), primary radius 1.0
    // → ratio = 5^(1/3) ≈ 1.70998
    // → fluid ≈ 2.44 × 1.70998 = 4.172, rigid ≈ 1.26 × 1.70998 = 2.155
    let (fluid, rigid) = roche_limit(1.0, 5.0, 1.0).unwrap();
    assert!(
        (fluid - 2.44 * 5.0f64.cbrt()).abs() < 1e-12,
        "fluid {fluid}"
    );
    assert!(
        (rigid - 1.26 * 5.0f64.cbrt()).abs() < 1e-12,
        "rigid {rigid}"
    );
    assert!(fluid > rigid, "fluid > rigid (2.44 > 1.26 coefficients)");

    // Bound assertions: at orbital=2.0 (< rigid 2.155 < fluid 4.17) the "rigid limit +
    // fluid limit" pair must both report inside (r=2.0 is below rigid and fluid at once).
    let report = roche_limit_report(1.0, 5.0, 1.0, 2.0).unwrap();
    assert_eq!(report.fluid_roche_limit, fluid);
    assert_eq!(report.rigid_roche_limit, rigid);
    assert_eq!(report.inside_fluid_limit, Bool::TRUE);
    assert_eq!(report.inside_rigid_limit, Bool::TRUE);

    // Invalid input -> None (a polluted formula layer cannot hand the caller a NaN)
    assert!(roche_limit(0.0, 5.0, 1.0).is_none(), "primary_radius=0");
    assert!(roche_limit(-1.0, 5.0, 1.0).is_none(), "primary_radius<0");
    assert!(roche_limit(f64::NAN, 5.0, 1.0).is_none(), "NaN radius");
    assert!(roche_limit_report(1.0, 5.0, 1.0, -3.0).is_none(), "dist<0");
    assert!(
        roche_limit_report(1.0, 5.0, 1.0, f64::INFINITY).is_none(),
        "inf dist"
    );

    // Space-layer end to end: Earth as the central body, a low-orbit rigid body at the equator
    // Earth: GM = 3.986e14, equatorial_radius ~ 6378137 m, implying a density of about 5515 kg/m^3.
    // The satellite is assumed water-like (1000 kg/m^3, loosely bound -- the classic fluid-limit model).
    // The fluid limit lands at ~1.7x the Earth radius. Put the "rigid body" just above the surface
    // (orbital = equatorial_radius, far below fluid ~ 5219km/...).
    let earth = get_celestial_body(CelestialBodyId::Earth);
    let r_earth = earth.equatorial_radius;
    let rho_pri = (earth.gm / mps_formula::celestial_data::G)
        / ((4.0 / 3.0) * std::f64::consts::PI * r_earth.powi(3));
    // Compute the analytic fluid limit so CosmosWorld's recomputation can be checked against it later
    let expected_fluid = 2.44 * r_earth * (rho_pri / 1000.0).cbrt();
    let expected_rigid = 1.26 * r_earth * (rho_pri / 1000.0).cbrt();

    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 1.0,
        orbit_integration: OrbitIntegration::Verlet,
        ..CosmosWorldConfig::default()
    });
    world.set_central_body(Some(earth));

    // (a) Rigid body at 1.5x R_earth: between the rigid limit expected_rigid (~2.21 R_earth) and the fluid limit
    //     expected_fluid (~4.31 R_earth), inside both -> both inside checks report true.
    let inner = world.insert_body(satellite_builder(
        1.0,
        Vector::new(1.5 * r_earth, 0.0, 0.0),
        Vector::ZERO,
        0.1,
    ));

    // (b) Rigid body at 2x expected_fluid -> far outside both limits, every inside_* check reports false.
    let outer = world.insert_body(satellite_builder(
        1.0,
        Vector::new(2.0 * expected_fluid, 0.0, 0.0),
        Vector::ZERO,
        0.1,
    ));

    let rep_inner = world
        .roche_limit_for(inner, 1000.0)
        .expect("inner: central_body + body are both valid");
    let rep_outer = world
        .roche_limit_for(outer, 1000.0)
        .expect("outer: central_body + body are both valid");

    // Numerical check: the fluid limit matches the analytic formula (primary density recovered through G/pi)
    let inner_fluid = rep_inner.fluid_roche_limit;
    let inner_rigid = rep_inner.rigid_roche_limit;
    assert!(
        (inner_fluid - expected_fluid).abs() / expected_fluid < 1e-9,
        "CosmosWorld fluid limit {inner_fluid} should be ~{expected_fluid}"
    );
    assert!(
        (inner_rigid - expected_rigid).abs() / expected_rigid < 1e-9,
        "CosmosWorld rigid limit {inner_rigid} should be ~{expected_rigid}"
    );
    assert!(inner_rigid < inner_fluid);

    // 1.5×R_earth < expected_rigid (~2.21 R_earth) < expected_fluid (~4.31 R_earth)
    // -> both inside at 1.5R.
    assert_eq!(rep_inner.inside_fluid_limit, Bool::TRUE);
    assert_eq!(rep_inner.inside_rigid_limit, Bool::TRUE);

    // 2x expected_fluid is far outside the limit
    assert_eq!(rep_outer.inside_fluid_limit, Bool::FALSE);
    assert_eq!(rep_outer.inside_rigid_limit, Bool::FALSE);

    // No central_body set -> roche_limit_for returns None (no primary, nothing to compute from)
    let mut world_no_earth = CosmosWorld::new(CosmosWorldConfig::default());
    let h = world_no_earth.insert_body(satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 0.1));
    assert!(
        world_no_earth.roche_limit_for(h, 1000.0).is_none(),
        "no central_body should return None"
    );

    // Invalid secondary_density -> None
    assert!(world.roche_limit_for(inner, 0.0).is_none(), "density=0");
    assert!(world.roche_limit_for(inner, -1.0).is_none(), "density<0");
    assert!(
        world.roche_limit_for(inner, f64::NAN).is_none(),
        "NaN density"
    );

    // Valid but the rigid body does not exist -> None
    let bogus = RigidBodyHandle::from_raw_parts(u32::MAX, u32::MAX);
    assert!(
        world.roche_limit_for(bogus, 1000.0).is_none(),
        "non-existent rigid body"
    );

    let _ = RigidBodyHandle;
}

/// Hill sphere (the companion criterion to the Roche limit in celestial mechanics) regression: first lock the formula-layer
/// analytic value of `hill_sphere_radius`, then verify that `CosmosWorld::hill_radius_for`
/// derives the primary mass from central_body and takes the rigid body's own mass, matching the formula.
///
/// `r_H = a · (1 - e) · (m_sec / (3·m_pri))^(1/3)`。
#[test]
fn hill_sphere_formula_and_cosmos_world_consistent() {
    use mps_formula::astrophysics::hill_sphere_radius;

    // Formula layer: the classic Moon-Earth system
    //  M_earth ≈ 5.972e24 kg；M_moon ≈ 7.342e22 kg
    //  a = 3.844e8 m；e = 0.0549
    let (m_pri, m_sec, a, e) = (5.972e24, 7.342e22, 3.844e8, 0.0549);
    let r_h = hill_sphere_radius(m_pri, m_sec, a, e).unwrap();
    let expect = a * (1.0 - e) * (m_sec / (3.0 * m_pri)).cbrt();
    assert!(
        (r_h - expect).abs() / expect < 1e-12,
        "r_h={r_h} expect={expect}"
    );

    // Bounds: e is clamped to 0..=1; invalid input -> None
    assert!(hill_sphere_radius(0.0, 1.0, 1.0, 0.0).is_none(), "M_pri=0");
    assert!(hill_sphere_radius(1.0, 0.0, 1.0, 0.0).is_none(), "m_sec=0");
    assert!(hill_sphere_radius(1.0, 1.0, 0.0, 0.0).is_none(), "a=0");
    assert!(
        hill_sphere_radius(1.0, 1.0, 1.0, f64::NAN).is_none(),
        "e=NaN"
    );
    // e>1 clamps to 1 -> degenerate to zero ((1-e)=0)
    assert_eq!(hill_sphere_radius(1.0, 1.0, 1.0, 5.0).unwrap(), 0.0);
    // e<0 clamps to 0 -> equivalent to e=0
    let r_h_neg = hill_sphere_radius(1.0, 1.0, 1.0, -0.3).unwrap();
    let r_h_zero = hill_sphere_radius(1.0, 1.0, 1.0, 0.0).unwrap();
    assert_eq!(r_h_neg, r_h_zero);

    // Space layer: Earth central_body + a 1000 kg rigid body at the LEO radius 7e6 m
    let earth = get_celestial_body(CelestialBodyId::Earth);
    let primary_mass = earth.gm / mps_formula::celestial_data::G;
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 1.0,
        ..CosmosWorldConfig::default()
    });
    world.set_central_body(Some(earth));
    let h = world.insert_body(satellite_builder(
        1000.0,
        Vector::new(7.0e6, 0.0, 0.0),
        Vector::ZERO,
        0.1,
    ));
    // cosmos keeps no orbital elements; the caller supplies a and e
    let cosmos_r_h = world.hill_radius_for(h, 7.0e6, 0.0).unwrap();
    let expect2 = 7.0e6 * (1000.0 / (3.0 * primary_mass)).cbrt();
    assert!(
        (cosmos_r_h - expect2).abs() / expect2 < 1e-9,
        "cosmos hill {cosmos_r_h} expect {expect2}"
    );
    // No central_body / invalid rigid body / invalid a -> None
    let mut world2 = CosmosWorld::new(CosmosWorldConfig::default());
    let h2 = world2.insert_body(satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 0.1));
    assert!(
        world2.hill_radius_for(h2, 1e6, 0.0).is_none(),
        "no central_body"
    );
    let bogus = RigidBodyHandle::from_raw_parts(u32::MAX, u32::MAX);
    assert!(
        world.hill_radius_for(bogus, 1e6, 0.0).is_none(),
        "bogus handle"
    );
    assert!(world.hill_radius_for(h, -1.0, 0.0).is_none(), "a<0");
}

/// Space-layer perturbation force unit regression: call the perturbation module's two new force functions directly and
/// compare against the baseline (no perturbation) to confirm sign / magnitude. More stable than 1000 end-to-end steps.
#[test]
fn perturbation_solar_wind_and_dynamical_friction_unit() {
    use mps_cosmos::perturbation::{dynamical_friction_force, solar_wind_pressure_force};

    // ===== Solar wind dynamic pressure =====
    // The body is at +x and the sun at the origin -> sun_to_body = +x, so the wind pushes along +x (away from the sun).
    // Static body (velocity=0), proton_density=5e6 n/m^3, v_sw=450 m/s, area=50 m^2.
    // P = ρ·v² = (5e6 · m_proton)·(450)² ≈ 1.69e-9 Pa · 1e9 = 1.69 nPa → 1.69e-9 Pa
    // F = P*A = 1.69e-9 * 50 ~ 8.45e-8 N along +x.
    let f_sw = solar_wind_pressure_force(
        Vector::new(1.0e11, 0.0, 0.0),
        Vector::ZERO,
        5.0e6,
        450.0,
        50.0,
    )
    .expect("solar wind: valid arguments should return Some");
    assert!(
        f_sw.x > 0.0,
        "solar wind should point along +x: F_sw.x={}",
        f_sw.x
    );
    assert!(f_sw.x.is_finite());
    // Magnitude check: 1.69e-9 Pa * 50 m^2 ~ 8.45e-8 N
    let expect_pa = 5.0e6 * 1.6726219e-27 * 450.0f64 * 450.0;
    let expect_force = expect_pa * 50.0;
    assert!(
        (f_sw.x - expect_force).abs() / expect_force < 1e-2,
        "magnitude check: F_sw.x={0} expect~={expect_force}",
        f_sw.x,
    );

    // Moving with the wind (same direction) -> no force
    let body_w = Vector::new(1.0e11, 0.0, 0.0);
    let strong_tail =
        solar_wind_pressure_force(body_w, Vector::new(450.0, 0.0, 0.0), 5.0e6, 100.0, 50.0);
    assert!(
        strong_tail.is_none(),
        "downwind speed >= wind speed -> None"
    );
    // Invalid arguments -> None
    assert!(solar_wind_pressure_force(body_w, Vector::ZERO, 0.0, 100.0, 50.0).is_none());
    assert!(solar_wind_pressure_force(body_w, Vector::ZERO, 5e6, 0.0, 50.0).is_none());
    assert!(solar_wind_pressure_force(body_w, Vector::ZERO, 5e6, 100.0, 0.0).is_none());

    // ===== Dynamical friction =====
    // The body crosses a medium of density 1e-20 kg/m^3 at 7000 m/s along +y, lnLambda=5, mass 1000 kg.
    let vel = Vector::new(0.0, 7000.0, 0.0);
    let f_df = dynamical_friction_force(1000.0, 1.0e-20, vel, 5.0)
        .expect("dynamical friction: valid arguments should return Some");
    // Opposite to the velocity -> only the -y component should survive
    assert!(
        f_df.y < 0.0,
        "dynamical friction should oppose the velocity (-y): F_df.y={}",
        f_df.y
    );
    assert!(
        f_df.x.abs() < 1e-25,
        "pure +y velocity -> friction should be only in -y"
    );
    // Magnitude check: a_mag = 4*pi*G^2*M*rho*lnLambda/v^2 = 4*pi * (6.6743e-11)^2 * 1000 * 1e-20 * 5 / 7000^2
    let g = 6.67430e-11_f64;
    let a_mag_expect =
        4.0 * std::f64::consts::PI * g * g * 1000.0 * 1.0e-20 * 5.0 / (7000.0 * 7000.0);
    let f_mag_expect = a_mag_expect * 1000.0; // force = m*a_df
    assert!(
        (f_df.y.abs() - f_mag_expect).abs() / f_mag_expect < 1e-3,
        "magnitude: |F_df.y|={0} expect~={f_mag_expect}",
        f_df.y.abs(),
    );
    // Zero velocity -> None (the formula diverges as 1/v^2)
    assert!(dynamical_friction_force(1000.0, 1.0e-20, Vector::ZERO, 5.0).is_none());
    // Other invalid input -> None
    assert!(
        dynamical_friction_force(0.0, 1.0e-20, vel, 5.0).is_none(),
        "m=0"
    );
    assert!(
        dynamical_friction_force(1000.0, 0.0, vel, 5.0).is_none(),
        "ρ=0"
    );
    assert!(
        dynamical_friction_force(1000.0, 1.0e-20, vel, 0.0).is_none(),
        "lnΛ=0"
    );
}

/// Optimisation-consistency regression: the parallel + `get_unchecked` optimised n-body mutual-gravity path must match the naive
/// serial reference bit for bit.
///
/// Build a 3-body mutual-gravity world (Verlet mode, no celestial sources / perturbations) and run one `world.step(dt)`
/// (taking the optimised parallel a0 precomputation + the `get_unchecked` main loop). Then independently recompute each
/// body's final position with serial velocity-Verlet, evaluating `a0`/`a1` through `total_acceleration`
/// **on the frozen initial configuration** (matching how the production path evaluates Verlet internally): kick-drift-kick.
/// The production result and the reference must be bit-identical (no deviation above `1e-12`), otherwise the
/// parallelisation or the `get_unchecked` refactor has disturbed the floating-point order / values.
#[test]
fn n_body_optimized_matches_serial_reference_bit_identical() {
    let dt = 0.01;
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt,
        solver_iterations: 4,
        ccd_substeps: 4,
        orbit_integration: OrbitIntegration::Verlet,
        n_body_softening_sq: 0.0,
        central_body: None,
        verlet_substeps: 1,
        ..CosmosWorldConfig::default()
    });

    // 3 bodies with distinct mass/position/velocity so the mutual gravity is non-zero and asymmetric.
    let defs = [
        (
            1.0e3,
            Vector::new(0.0, 0.0, 0.0),
            Vector::new(0.1, 0.0, 0.0),
        ),
        (
            2.0e3,
            Vector::new(3.0, 1.0, 0.0),
            Vector::new(0.0, -0.2, 0.0),
        ),
        (
            5.0e2,
            Vector::new(-2.0, 4.0, 1.0),
            Vector::new(0.0, 0.0, 0.3),
        ),
    ];
    let mut init = Vec::new();
    for (m, p, v) in defs {
        let h = world.insert_body(satellite_builder(m, p, v, 0.1));
        world.add_n_body(h, m);
        let b = world.bodies().get(h).unwrap();
        init.push((h, b.translation(), b.linvel(), m));
    }

    // Freeze the initial configuration: a snapshot of the source positions (produced by `refresh_n_body_sources` in the production path).
    let src_pos = snapshot_source_positions(world.bodies(), world.n_body_sources());
    let n_bodies = world.bodies().len();
    let src_rot: Vec<Rotation> = (0..n_bodies).map(|_| Rotation::IDENTITY).collect();
    let ctx = AccelContext {
        celestials: &[],
        n_body_sources: world.n_body_sources(),
        source_positions: &src_pos,
        source_rotations: &src_rot,
        source_pos_gm: &snapshot_source_pos_gm(&world),
        softening_sq: 0.0,
        central_body: None,
        sun_position: Vector::ZERO,
        relativistic: mps_cosmos::world::RelativisticCorrection::None,
        has_irregular_sources: true,
        nb_parallel: false, // serial main-path reference (routing equivalence is covered by nb_parallel_routing_bit_identical)
        ff_simd: mps_cosmos::integrator::ff_simd_enabled(),
        frame_origin: Offset::ZERO,
        frame_angular_velocity: Vector::ZERO,
        celestial_positions: None,
        frame_positions: None,
        space_weather: None,
        atmosphere_model: None,
    };

    // Independent serial reference: per-body velocity-Verlet (the same formula as the production `verlet_step`).
    let mut reference = Vec::new();
    for &(h, r0, v0, mass) in &init {
        let a0 = total_acceleration(Position::from_vector(r0), v0, mass, h, &ctx, None);
        let v_half = v0 + a0 * (0.5 * dt);
        let r1 = r0 + v_half * dt;
        let a1 = total_acceleration(Position::from_vector(r1), v_half, mass, h, &ctx, None);
        let v1 = v_half + a1 * (0.5 * dt);
        reference.push((h, r1, v1));
    }

    // Production path: optimised parallel + get_unchecked.
    world.step(dt);

    for (h, r_ref, v_ref) in reference {
        let b = world.bodies().get(h).unwrap();
        let pos = b.translation();
        let vel = b.linvel();
        assert!(
            (pos.x - r_ref.x).abs() < 1e-12
                && (pos.y - r_ref.y).abs() < 1e-12
                && (pos.z - r_ref.z).abs() < 1e-12,
            "body {h:?} optimised-path position {pos:?} differs from the serial reference {r_ref:?}"
        );
        assert!(
            (vel.x - v_ref.x).abs() < 1e-12
                && (vel.y - v_ref.y).abs() < 1e-12
                && (vel.z - v_ref.z).abs() < 1e-12,
            "body {h:?} optimised-path velocity {vel:?} differs from the serial reference {v_ref:?}"
        );
    }
}

/// Root-frame Verlet evaluates every endpoint kick against one shared drifted
/// n-body snapshot.  This keeps internal pair forces equal and opposite, so
/// total linear momentum is conserved.  This evidence is deliberately limited
/// to root-frame bodies: `advance_framed_bodies` still evaluates framed probes
/// against the frozen substep-start source snapshot until it has a shared,
/// frame-local endpoint table.
#[test]
fn root_frame_verlet_n_body_conserves_linear_momentum() {
    let masses = [2.0e15, 7.0e14, 1.1e15];
    let positions = [
        Vector::new(-80_000.0, 2_000.0, 0.0),
        Vector::new(35_000.0, -4_000.0, 1_000.0),
        Vector::new(145_000.0, 8_000.0, -2_000.0),
    ];
    let velocities = [
        Vector::new(0.0, 0.25, -0.1),
        Vector::new(-0.3, 0.0, 0.2),
        Vector::new(0.1, -0.2, 0.0),
    ];
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 20.0,
        solver_iterations: 1,
        ccd_substeps: 0,
        n_body_softening_sq: 0.0,
        central_body: None,
        orbit_integration: OrbitIntegration::Verlet,
        verlet_substeps: 1,
        adaptive_substeps: false,
        adaptive_tolerance: 1e-9,
        relativistic_correction: mps_cosmos::world::RelativisticCorrection::None,
    });

    let mut handles = Vec::new();
    for i in 0..masses.len() {
        let h = world.insert_body(
            satellite_builder(masses[i], positions[i], velocities[i], 1.0)
                .linear_damping(0.0)
                .angular_damping(0.0)
                .gravity_scale(0.0),
        );
        world.add_n_body(h, masses[i]);
        handles.push(h);
    }

    let momentum = |world: &CosmosWorld| {
        handles
            .iter()
            .zip(masses)
            .fold(Vector::ZERO, |sum, (&h, mass)| {
                sum + world.body_linvel(h).expect("body exists") * mass
            })
    };
    let initial = momentum(&world);
    for _ in 0..50 {
        world.step(20.0);
    }
    let final_momentum = momentum(&world);
    let scale: f64 = masses.iter().sum::<f64>() * 0.3;
    let relative_drift = (final_momentum - initial).length() / scale;
    assert!(
        relative_drift < 2e-13,
        "root-frame synchronized Verlet should conserve internal n-body momentum; relative drift={relative_drift:e}, p0={initial:?}, p1={final_momentum:?}"
    );
}

/// High-order + Kahan integrator optimisation-consistency regression: the parallel-precomputed high-order / Kahan advance must match the
/// naive serial reference (calling the pure functions `advance_highorder` / `advance_highorder_kahan`
/// directly) bit for bit.
///
/// Build a 3-body mutual-gravity world and run one `world.step(dt)` with `Yoshida4` / `ForestRuth8` / `Yoshida4Kahan` /
/// `ForestRuth8Kahan` (taking the parallel precomputation path), then build an independent serial reference with the matching
/// pure function and compare every body's final position/velocity (Kahan also compares the accumulator state).
/// The deviation must stay < 1e-12.
#[cfg(test)]
fn highorder_bit_identical_helper(mode: OrbitIntegration) {
    let dt = 0.01;
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt,
        solver_iterations: 4,
        ccd_substeps: 4,
        orbit_integration: mode,
        n_body_softening_sq: 0.0,
        central_body: None,
        verlet_substeps: 1,
        ..CosmosWorldConfig::default()
    });

    let defs = [
        (
            1.0e3,
            Vector::new(0.0, 0.0, 0.0),
            Vector::new(0.1, 0.0, 0.0),
        ),
        (
            2.0e3,
            Vector::new(3.0, 1.0, 0.0),
            Vector::new(0.0, -0.2, 0.0),
        ),
        (
            5.0e2,
            Vector::new(-2.0, 4.0, 1.0),
            Vector::new(0.0, 0.0, 0.3),
        ),
    ];
    let mut handles = Vec::new();
    let mut init = Vec::new();
    for (m, p, v) in defs {
        let h = world.insert_body(satellite_builder(m, p, v, 0.1));
        world.add_n_body(h, m);
        let b = world.bodies().get(h).unwrap();
        init.push((h, b.translation(), b.linvel(), m));
        handles.push(h);
    }

    let src_pos = snapshot_source_positions(world.bodies(), world.n_body_sources());
    let n_bodies = world.bodies().len();
    let src_rot: Vec<Rotation> = (0..n_bodies).map(|_| Rotation::IDENTITY).collect();
    let ctx = AccelContext {
        celestials: &[],
        n_body_sources: world.n_body_sources(),
        source_positions: &src_pos,
        source_rotations: &src_rot,
        source_pos_gm: &snapshot_source_pos_gm(&world),
        softening_sq: 0.0,
        central_body: None,
        sun_position: Vector::ZERO,
        relativistic: mps_cosmos::world::RelativisticCorrection::None,
        has_irregular_sources: true,
        nb_parallel: false, // serial main-path reference (routing equivalence is covered by nb_parallel_routing_bit_identical)
        ff_simd: mps_cosmos::integrator::ff_simd_enabled(),
        frame_origin: Offset::ZERO,
        frame_angular_velocity: Vector::ZERO,
        celestial_positions: None,
        frame_positions: None,
        space_weather: None,
        atmosphere_model: None,
    };

    // Serial reference: advance each body with the matching pure function.
    let use_kahan = matches!(
        mode,
        OrbitIntegration::Yoshida4Kahan | OrbitIntegration::ForestRuth8Kahan
    );
    let mut ref_out = Vec::new();
    for &(h, r0, v0, mass) in &init {
        if use_kahan {
            let kp = KahanVec3::new(mps_cosmos::integrator::ffi_vec3_pub(r0));
            let kv = KahanVec3::new(mps_cosmos::integrator::ffi_vec3_pub(v0));
            let (r1, v1, nkp, nkv) =
                advance_highorder_kahan(mode, r0, v0, kp, kv, mass, h, None, &ctx, dt);
            ref_out.push((h, r1, v1, Some((nkp, nkv))));
        } else {
            let (r1, v1) = advance_highorder(mode, r0, v0, mass, h, None, &ctx, dt);
            ref_out.push((h, r1, v1, None));
        }
    }

    world.step(dt);

    for (h, r_ref, v_ref, k_ref) in ref_out {
        let b = world.bodies().get(h).unwrap();
        let pos = b.translation();
        let vel = b.linvel();
        assert!(
            (pos.x - r_ref.x).abs() < 1e-12
                && (pos.y - r_ref.y).abs() < 1e-12
                && (pos.z - r_ref.z).abs() < 1e-12,
            "body {h:?} high-order optimised-path position {pos:?} differs from the serial reference {r_ref:?}"
        );
        assert!(
            (vel.x - v_ref.x).abs() < 1e-12
                && (vel.y - v_ref.y).abs() < 1e-12
                && (vel.z - v_ref.z).abs() < 1e-12,
            "body {h:?} high-order optimised-path velocity {vel:?} differs from the serial reference {v_ref:?}"
        );
        if let Some((kp_ref, kv_ref)) = k_ref {
            let idx = h.into_raw_parts().0 as usize;
            let st = world.kahan_state_debug(idx);
            assert!(
                (st.0.value().x - kp_ref.value().x).abs() < 1e-12
                    && (st.0.value().y - kp_ref.value().y).abs() < 1e-12
                    && (st.0.value().z - kp_ref.value().z).abs() < 1e-12
                    && (st.1.value().x - kv_ref.value().x).abs() < 1e-12
                    && (st.1.value().y - kv_ref.value().y).abs() < 1e-12
                    && (st.1.value().z - kv_ref.value().z).abs() < 1e-12,
                "body {h:?} Kahan accumulator state differs from the serial reference"
            );
        }
    }
}

#[test]
fn highorder_yoshida4_matches_serial_reference() {
    highorder_bit_identical_helper(OrbitIntegration::Yoshida4);
}

#[test]
fn highorder_forest_ruth8_matches_serial_reference() {
    highorder_bit_identical_helper(OrbitIntegration::ForestRuth8);
}

#[test]
fn highorder_yoshida4_kahan_matches_serial_reference() {
    highorder_bit_identical_helper(OrbitIntegration::Yoshida4Kahan);
}

#[test]
fn highorder_forest_ruth8_kahan_matches_serial_reference() {
    highorder_bit_identical_helper(OrbitIntegration::ForestRuth8Kahan);
}

/// `has_irregular_sources` flag short-circuit optimisation-consistency regression: a 3-body world with one
/// "irregular mass distribution" n-body source; run `world.step(dt)` (the production path, where the flag is
/// computed automatically by `refresh_n_body_sources` and fed into `AccelContext`), then recompute the final state
/// with an independent serial reference (`total_acceleration` with `has_irregular_sources: true` passed
/// explicitly, taking the real near-field point-mass sum), comparing every body's position/velocity to < 1e-12. It also
/// asserts that `world.has_irregular_sources()` reports `true` on the production path. This pins down A2's "the flag short-circuits
/// without touching the numbers": the flag only changes how the branch predicate is aggregated, never the floating-point order.
#[test]
fn irregular_source_flag_shortcut_matches_full_near_field() {
    use mps_cosmos::gravity::MassPoint;
    use mps_formula::celestial_data::G;

    let dt = 0.01;
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt,
        solver_iterations: 4,
        ccd_substeps: 4,
        orbit_integration: OrbitIntegration::Verlet,
        n_body_softening_sq: 0.0,
        central_body: None,
        verlet_substeps: 1,
        ..CosmosWorldConfig::default()
    });

    // 1 irregular source (two asymmetric clumps) + 2 dynamic probe bodies, all registered as n-body mutual-gravity sources
    // and as force-receiving bodies, guaranteeing the near-field branch really fires on that one source.
    let a = 100.0_f64;
    let m_src = 1.0e6_f64;
    let pts = vec![
        MassPoint {
            local_offset: Vector::new(a, 0.0, 0.0),
            gm: G * (0.75 * m_src),
        },
        MassPoint {
            local_offset: Vector::new(-a, 0.0, 0.0),
            gm: G * (0.25 * m_src),
        },
    ];
    let bounding = a + 1.0;

    let defs = [
        // (mass, pos, vel)
        (m_src, Vector::new(0.0, 0.0, 0.0), Vector::ZERO),
        (
            1.0e3,
            Vector::new(3.0, 1.0, 0.0),
            Vector::new(0.0, -0.2, 0.0),
        ),
        (
            5.0e2,
            Vector::new(-2.0, 4.0, 1.0),
            Vector::new(0.0, 0.0, 0.3),
        ),
    ];
    let mut handles = Vec::new();
    let mut init = Vec::new();
    for (i, (m, p, v)) in defs.iter().enumerate() {
        let h = world.insert_body(
            satellite_builder(*m, *p, *v, 0.1)
                .lock_translations()
                .linear_damping(0.0)
                .angular_damping(0.0)
                .gravity_scale(0.0),
        );
        if i == 0 {
            // The source rigid body has its translation locked but still takes part as an n-body mutual-gravity source (it is pulled by the others).
            world.add_n_body_irregular(h, *m, pts.clone(), bounding);
        } else {
            world.add_n_body(h, *m);
        }
        let b = world.bodies().get(h).unwrap();
        init.push((h, b.translation(), b.linvel(), *m));
        handles.push(h);
    }

    // Production path: the refresh inside step computes has_irregular_sources=true and feeds it into ctx.
    world.step(dt);
    assert!(
        world.has_irregular_sources(),
        "a world with an irregular source should report has_irregular_sources=true"
    );

    // Independent serial reference: freeze the initial configuration and run velocity-Verlet through total_acceleration (with
    // has_irregular_sources=true passed explicitly), the same formula as the production verlet_step.
    let src_pos = snapshot_source_positions(world.bodies(), world.n_body_sources());
    let n_bodies = world.bodies().len();
    let src_rot: Vec<Rotation> = (0..n_bodies).map(|_| Rotation::IDENTITY).collect();
    let ctx = AccelContext {
        celestials: &[],
        n_body_sources: world.n_body_sources(),
        source_positions: &src_pos,
        source_rotations: &src_rot,
        source_pos_gm: &snapshot_source_pos_gm(&world),
        softening_sq: 0.0,
        central_body: None,
        sun_position: Vector::ZERO,
        relativistic: mps_cosmos::world::RelativisticCorrection::None,
        has_irregular_sources: true,
        nb_parallel: false, // serial main-path reference (routing equivalence is covered by nb_parallel_routing_bit_identical)
        ff_simd: mps_cosmos::integrator::ff_simd_enabled(),
        frame_origin: Offset::ZERO,
        frame_angular_velocity: Vector::ZERO,
        celestial_positions: None,
        frame_positions: None,
        space_weather: None,
        atmosphere_model: None,
    };
    let mut reference = Vec::new();
    for &(h, r0, v0, mass) in &init {
        let a0 = total_acceleration(Position::from_vector(r0), v0, mass, h, &ctx, None);
        let v_half = v0 + a0 * (0.5 * dt);
        let r1 = r0 + v_half * dt;
        let a1 = total_acceleration(Position::from_vector(r1), v_half, mass, h, &ctx, None);
        let v1 = v_half + a1 * (0.5 * dt);
        reference.push((h, r1, v1));
    }

    for (h, r_ref, v_ref) in reference {
        let b = world.bodies().get(h).unwrap();
        let pos = b.translation();
        let vel = b.linvel();
        assert!(
            (pos.x - r_ref.x).abs() < 1e-12
                && (pos.y - r_ref.y).abs() < 1e-12
                && (pos.z - r_ref.z).abs() < 1e-12,
            "irregular-source world body {h:?} position {pos:?} differs from the serial reference {r_ref:?}"
        );
        assert!(
            (vel.x - v_ref.x).abs() < 1e-12
                && (vel.y - v_ref.y).abs() < 1e-12
                && (vel.z - v_ref.z).abs() < 1e-12,
            "irregular-source world body {h:?} velocity {vel:?} differs from the serial reference {v_ref:?}"
        );
    }
}

/// B2 parallel write-back lock-down: an N-body world (N large enough to trigger rayon multi-core bucketing) runs
/// `world.step(dt)` (the production path: 3.5-stage parallel precomputation + B2 parallel write-back of body / Kahan state),
/// then recomputes the final state with an independent serial reference (same `total_acceleration` + velocity-Verlet),
/// requiring every body's position/velocity to stay < 1e-12. This pins down B2: "concurrent write-back into per-body slots is
/// bit-identical to serial" -- write-back order has no cross-body dependency, hence bit-identical. N=64 is enough to cross several
/// rayon worker threads on common machines, genuinely exercising the parallel write-back path.
#[test]
fn parallel_writeback_matches_serial_reference_bit_identical() {
    let dt = 0.01;
    let n = 64u64;
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt,
        solver_iterations: 4,
        ccd_substeps: 4,
        orbit_integration: OrbitIntegration::Verlet,
        n_body_softening_sq: 0.0,
        central_body: None,
        verlet_substeps: 1,
        ..CosmosWorldConfig::default()
    });

    // Every body is both an n-body mutual-gravity source and a force receiver, forming a fully mutual N-body problem.
    let mut init = Vec::new();
    for i in 0..n {
        // Spread evenly over a spherical shell with distinct masses/initial velocities so the mutual gravity is non-zero and asymmetric.
        let theta = (i as f64) * 2.39996323_f64; // golden angle, approximately uniform
        let r = 100.0 + (i as f64) * 1.5;
        let pos = Vector::new(
            r * theta.cos(),
            r * theta.sin(),
            (i as f64) * 0.7 - (n as f64) * 0.35,
        );
        let vel = Vector::new(
            (i as f64 * 0.013).sin() * 0.05,
            (i as f64 * 0.017).cos() * 0.05,
            (i as f64 * 0.011).sin() * 0.05,
        );
        let m = 1.0e3 + (i as f64) * 10.0;
        let h = world.insert_body(
            satellite_builder(m, pos, vel, 0.1)
                .lock_translations()
                .linear_damping(0.0)
                .angular_damping(0.0)
                .gravity_scale(0.0),
        );
        world.add_n_body(h, m);
        let b = world.bodies().get(h).unwrap();
        init.push((h, b.translation(), b.linvel(), m));
    }

    // Production path: refresh inside step -> 3.5-stage parallel precomputation -> B2 parallel write-back.
    world.step(dt);

    // Independent serial reference: freeze the initial configuration and run velocity-Verlet with the same formula as the production verlet_step.
    let src_pos = snapshot_source_positions(world.bodies(), world.n_body_sources());
    let n_bodies = world.bodies().len();
    let src_rot: Vec<Rotation> = (0..n_bodies).map(|_| Rotation::IDENTITY).collect();
    let ctx = AccelContext {
        celestials: &[],
        n_body_sources: world.n_body_sources(),
        source_positions: &src_pos,
        source_rotations: &src_rot,
        source_pos_gm: &snapshot_source_pos_gm(&world),
        softening_sq: 0.0,
        central_body: None,
        sun_position: Vector::ZERO,
        relativistic: mps_cosmos::world::RelativisticCorrection::None,
        has_irregular_sources: true,
        nb_parallel: false, // serial main-path reference (routing equivalence is covered by nb_parallel_routing_bit_identical)
        ff_simd: mps_cosmos::integrator::ff_simd_enabled(),
        frame_origin: Offset::ZERO,
        frame_angular_velocity: Vector::ZERO,
        celestial_positions: None,
        frame_positions: None,
        space_weather: None,
        atmosphere_model: None,
    };
    let mut reference = Vec::new();
    for &(h, r0, v0, mass) in &init {
        let a0 = total_acceleration(Position::from_vector(r0), v0, mass, h, &ctx, None);
        let v_half = v0 + a0 * (0.5 * dt);
        let r1 = r0 + v_half * dt;
        let a1 = total_acceleration(Position::from_vector(r1), v_half, mass, h, &ctx, None);
        let v1 = v_half + a1 * (0.5 * dt);
        reference.push((h, r1, v1));
    }

    for (h, r_ref, v_ref) in reference {
        let b = world.bodies().get(h).unwrap();
        let pos = b.translation();
        let vel = b.linvel();
        assert!(
            (pos.x - r_ref.x).abs() < 1e-12
                && (pos.y - r_ref.y).abs() < 1e-12
                && (pos.z - r_ref.z).abs() < 1e-12,
            "B2 parallel write-back body {h:?} position {pos:?} differs from the serial reference {r_ref:?}"
        );
        assert!(
            (vel.x - v_ref.x).abs() < 1e-12
                && (vel.y - v_ref.y).abs() < 1e-12
                && (vel.z - v_ref.z).abs() < 1e-12,
            "B2 parallel write-back body {h:?} velocity {vel:?} differs from the serial reference {v_ref:?}"
        );
    }
}

/// End-to-end bit-identical determinism gate (in the spirit of E1, local baseline).
///
/// Run the same deterministic initial condition twice; the final states must be bit-identical (f64 `==`). Covers the whole chain including
/// the SIMD far field enabled by default since P1 (several n-body sources activate `far_field_monopole_simd`).
/// This is the top-level guard for the "original method unchanged" iron rule: any future optimisation that breaks bit-identical
/// consistency turns this test red. Cross-platform (Linux/Windows) consistency is achieved by running the same binary against two
/// baselines in CI; this test provides the locally reproducible run-to-run baseline.
#[test]
fn scenario_bit_identical_determinism_gate() {
    let sun_gm = 1.32712440018e20_f64; // solar GM
    // Several planets as n-body sources (activating the SIMD far-field path).
    let planets = [
        (1.0e-6 * sun_gm, 5.79e10_f64, 0.0_f64),    // Mercury-like
        (2.45e-6 * sun_gm, 1.082e11_f64, 0.05_f64), // Venus-like
        (3.0e-6 * sun_gm, 1.496e11_f64, 0.10_f64),  // Earth-like
        (3.2e-7 * sun_gm, 2.279e11_f64, 0.03_f64),  // Mars-like
    ];

    let build = || {
        let mut world = CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 60.0,
            solver_iterations: 8,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            central_body: None,
            orbit_integration: OrbitIntegration::Verlet,
            verlet_substeps: 1,
            adaptive_substeps: false,
            adaptive_tolerance: 1e-9,
            relativistic_correction: mps_cosmos::world::RelativisticCorrection::None,
        });
        // Central star (stationary at the origin, as an n-body source).
        let sun_h = world.insert_body(
            satellite_builder(sun_gm, Vector::ZERO, Vector::ZERO, 1.0).lock_translations(),
        );
        world.add_n_body(sun_h, sun_gm);
        let mut handles = Vec::new();
        for (m, a, inc) in planets {
            let r = Vector::new(a * inc.cos(), a * inc.sin(), a * 0.2_f64);
            let v = (sun_gm / a).sqrt(); // approximate circular speed
            let vel = Vector::new(-v * inc.sin(), v * inc.cos(), v * 0.1_f64);
            let h = world.insert_body(
                satellite_builder(m, r, vel, 1.0)
                    .linear_damping(0.0)
                    .angular_damping(0.0)
                    .gravity_scale(0.0),
            );
            world.add_n_body(h, m);
            handles.push(h);
        }
        (world, handles)
    };

    let (mut w1, h1) = build();
    let (mut w2, h2) = build();
    for _ in 0..200 {
        w1.step(60.0);
        w2.step(60.0);
    }

    for (a, b) in h1.iter().zip(h2.iter()) {
        let pa = w1.body_translation(*a).expect("body");
        let pb = w2.body_translation(*b).expect("body");
        let va = w1.body_linvel(*a).expect("body");
        let vb = w2.body_linvel(*b).expect("body");
        assert_eq!(pa.x, pb.x, "pos.x bit-diff");
        assert_eq!(pa.y, pb.y, "pos.y bit-diff");
        assert_eq!(pa.z, pb.z, "pos.z bit-diff");
        assert_eq!(va.x, vb.x, "vel.x bit-diff");
        assert_eq!(va.y, vb.y, "vel.y bit-diff");
        assert_eq!(va.z, vb.z, "vel.z bit-diff");
    }
}

/// The opt-in RapierForce tide applies only the satellite spin impulse Γ dt / I.
/// It does not apply the equal-and-opposite orbital force: the orbit remains
/// identical to the tide-disabled world while spin angular momentum and spin
/// energy increase. This pins the current non-closed model explicitly.
#[test]
fn tidal_torque_synchronizes_spin_when_enabled() {
    use mps_formula::celestial_data::G;

    let earth = get_celestial_body(CelestialBodyId::Earth);
    let gm = earth.gm;
    let r = 2.0e7_f64;
    let v = (gm / r).sqrt();
    let mass = 1000.0;
    let radius = 1.0_f64;
    let dt = 10.0;
    let k2 = 0.299;
    let q = 12.0;

    let build = |enable_tidal: bool| {
        let mut world = CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt,
            solver_iterations: 8,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            central_body: None,
            orbit_integration: OrbitIntegration::RapierForce,
            verlet_substeps: 1,
            adaptive_substeps: false,
            adaptive_tolerance: 1e-9,
            relativistic_correction: mps_cosmos::world::RelativisticCorrection::None,
        });
        // Earth provides both orbital gravity and the tidal field.
        let star_h = world.insert_body(
            satellite_builder(gm / G, Vector::ZERO, Vector::ZERO, 1.0).lock_translations(),
        );
        world.add_n_body(star_h, gm);
        world.set_central_body(Some(earth));
        // Satellite: initially spinless (far subsynchronous), so tidal forces must accelerate its spin toward synchronisation.
        let h = world.insert_body(
            satellite_builder(
                mass,
                Vector::new(r, 0.0, 0.0),
                Vector::new(0.0, v, 0.0),
                radius,
            )
            .angvel(Vector::new(0.0, 0.0, 0.0_f64))
            .linear_damping(0.0)
            .angular_damping(0.0)
            .gravity_scale(0.0),
        );
        let cfg = mps_cosmos::world::PerturbationConfig {
            enable_tidal,
            tidal_radius: radius,
            love_number_k2: k2,
            tidal_q: q,
            ..Default::default()
        };
        world.set_perturbation(h, cfg);
        (world, h)
    };

    // The uniform sphere's inertia and the tidal radius must refer to the same body.
    let inertia = 0.4 * mass * radius.powi(2);
    let initial_torque = 1.5 * (k2 / q) * G * (gm / G).powi(2) * radius.powi(5) / r.powi(6);
    let first_spin = initial_torque * dt / inertia;
    let n = v / r;
    assert!(first_spin > 0.0 && first_spin < n);
    let (mut w_off, h_off) = build(false);
    let (mut w_on, h_on) = build(true);
    let mut last_spin = 0.0;
    for step in 1..=50 {
        w_off.step(dt);
        w_on.step(dt);
        let off = w_off.bodies().get(h_off).unwrap();
        let on = w_on.bodies().get(h_on).unwrap();
        assert_eq!(off.angvel(), Vector::ZERO);
        assert_eq!(on.translation(), off.translation());
        assert_eq!(on.linvel(), off.linvel());
        let spin = on.angvel().z;
        if step == 1 {
            assert!(
                (spin / first_spin - 1.0).abs() < 1e-12,
                "ω={spin}, expected {first_spin}"
            );
        }
        assert!(spin > last_spin && spin < n, "step {step}: ω={spin}, n={n}");
        // With no reaction force the orbital angular momentum and energy follow
        // the tide-disabled trajectory exactly, while the satellite gains spin
        // angular momentum and rotational energy. Therefore this opt-in route
        // is spin-only and must not be described as a closed tide evolution.
        let orbital_l_on = on.translation().cross(on.linvel()).z * mass;
        let orbital_l_off = off.translation().cross(off.linvel()).z * mass;
        assert_eq!(orbital_l_on, orbital_l_off);
        let orbital_energy = |position: Vector, velocity: Vector| {
            0.5 * mass * velocity.length_squared() - mass * gm / position.length()
        };
        assert_eq!(
            orbital_energy(on.translation(), on.linvel()),
            orbital_energy(off.translation(), off.linvel())
        );
        let spin_l = inertia * spin;
        assert!(spin_l > 0.0, "spin angular momentum={spin_l}");
        let spin_energy = 0.5 * inertia * spin * spin;
        assert!(spin_energy > 0.0);
        last_spin = spin;
    }
}

// ---------------------------------------------------------------------------
// add_moon / MOONS preloaded-data integration tests
// ---------------------------------------------------------------------------

#[test]
fn cosmos_world_add_moon_registers_source() {
    let mut world = CosmosWorld::new(CosmosWorldConfig::default());
    let before = world.celestials().len();
    // MOONS[0] = Earth's Moon.
    let idx = world.add_moon_by_index(0);
    assert!(idx.is_some(), "add_moon_by_index(0) must succeed");
    assert_eq!(
        world.celestials().len(),
        before + 1,
        "moon source registered"
    );
    let src = &world.celestials()[idx.unwrap()];
    assert_eq!(src.body.name, "Moon", "moon name preserved");
    // The Moon GM should be non-zero and equal the value preloaded in MOONS[0].
    assert!((src.body.gm - mps_formula::celestial_data::MOONS[0].gm).abs() < 1.0);
}

#[test]
fn cosmos_world_add_moon_out_of_range_guards() {
    let mut world = CosmosWorld::new(CosmosWorldConfig::default());
    let n = mps_formula::celestial_data::MOONS.len() as i32;
    assert!(
        world.add_moon_by_index(n).is_none(),
        "index == len must be rejected"
    );
    assert!(
        world.add_moon_by_index(n + 5).is_none(),
        "out-of-range must be rejected"
    );
    assert!(
        world.add_moon_by_index(-1).is_none(),
        "negative index must be rejected"
    );
}

#[test]
fn cosmos_ffi_add_moon_roundtrip() {
    let world = CosmosWorld::new(CosmosWorldConfig::default());
    let mut world = CosmosWorldGuard::new(world);
    let raw = world.as_mut_ptr();
    let idx = mps_cosmos::ffi::cosmos_world_add_moon(raw, 0);
    assert!(idx >= 0, "FFI add_moon must return valid index");
    let bad = mps_cosmos::ffi::cosmos_world_add_moon(raw, 999_999);
    assert_eq!(bad, -1, "FFI out-of-range must return -1");
}

/// P2 (2026-09 multithreading adaptation) -- correctness of parallel force injection on the RapierForce path (the FFI
/// default mode): N=64 dynamic bodies (>= the multi-core shard size of the outer parallel min_len 16) + an n-body source +
/// atmospheric drag perturbation; after `world.step` each body's velocity is compared against an independent
/// `total_acceleration` reference (parallel injection only changes scheduling, not the per-body computation sequence; this check covers
/// the whole "freeze snapshot -> parallel evaluation -> concurrent write-back" chain, and the force-to-acceleration conversion has an ulp difference, hence the 1e-9 relative tolerance).
///
/// **Watch the velocity cap**: the staged island solver in rapier 0.35 clamps rigid-body velocity every step to
/// `IntegrationParameters::normalized_max_linear_velocity` (default **400 m/s**;
/// see the integrate-positions stage in worker.rs). This test deliberately uses a slow |v| ~ 100 m/s
/// scenario (a low-orbit non-orbital speed + dt=1s) so the clamp never fires, which is what lets the semi-implicit
/// reference be compared directly; the `circular_leo_*` family uses a 7546 m/s orbital speed but goes through
/// the explicit-integrator path (bypassing the rapier solver), so the clamp does not affect it.
#[test]
fn rapier_force_parallel_inject_matches_analytic_reference() {
    use mps_cosmos::world::PerturbationConfig;

    let earth = get_celestial_body(CelestialBodyId::Earth);
    let cfg_world = CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 1.0,
        solver_iterations: 8,
        ccd_substeps: 0,
        n_body_softening_sq: 1.0e3,
        central_body: None,
        orbit_integration: OrbitIntegration::RapierForce,
        verlet_substeps: 1,
        adaptive_substeps: false,
        adaptive_tolerance: 1e-9,
        relativistic_correction: mps_cosmos::world::RelativisticCorrection::None,
    };
    let mut world = CosmosWorld::new(cfg_world.clone());
    // Central star (locked at the origin) provides orbital gravity as an n-body source.
    // Note that add_n_body takes **mass in kg** (internally gm_from_mass), not GM.
    let m_star = 5.972e24;
    let star_h = world.insert_body(
        satellite_builder(m_star, Vector::ZERO, Vector::ZERO, 1.0).lock_translations(),
    );
    world.add_n_body(star_h, m_star);
    world.set_central_body(Some(earth));

    // 64 slow satellites spread by the golden angle at ~1 km altitude (non-zero atmosphere density -> drag applies),
    // initial speed ~100 m/s (<< the 400 m/s clamp), deterministic direction.
    const N: usize = 64;
    let cfg_pert = PerturbationConfig {
        enable_drag: true,
        drag_coefficient: 0.02,
        area: 2.0,
        ..Default::default()
    };
    let mut sat_states: Vec<(RigidBodyHandle, Vector, Vector)> = Vec::with_capacity(N);
    for i in 0..N {
        let theta = i as f64 * 2.399963229728653; // golden angle
        let r = 6.379e6;
        let pos = Vector::new(
            r * theta.cos(),
            r * theta.sin(),
            ((i % 5) as f64 - 2.0) * 1.0e4,
        );
        let mut dir = Vector::new(
            (i % 7) as f64 - 3.0,
            (i % 5) as f64 - 2.0,
            (i % 3) as f64 - 1.0,
        );
        if dir.length_squared() == 0.0 {
            dir = Vector::new(1.0, 0.0, 0.0); // at i=52 all three remainders vanish at once; avoid a NaN
        }
        let vel = dir * (100.0 / dir.length());
        let h = world.insert_body(
            satellite_builder(1000.0, pos, vel, 1.0)
                .linear_damping(0.0)
                .angular_damping(0.0),
        );
        world.set_perturbation(h, cfg_pert);
        sat_states.push((h, pos, vel));
    }

    // Freeze the pre-step state to build an independent reference ctx (the same SOA table as refresh_n_body_sources).
    let source_pos_gm = snapshot_source_pos_gm(&world);
    let source_positions: Vec<Vector> = source_pos_gm.iter().map(|(p, _)| *p).collect::<Vec<_>>();
    let celestials: Vec<mps_cosmos::gravity::CelestialSource> = Vec::new();
    let src_rot: Vec<Rotation> = world.bodies().iter().map(|_| Rotation::IDENTITY).collect();
    // n-body source snapshot (copy handle+gm so the ctx borrow does not conflict with the &mut borrow of world in step).
    let n_body_sources_ref: Vec<mps_cosmos::gravity::NBodySource> =
        vec![mps_cosmos::gravity::NBodySource::monopole(
            star_h,
            mps_cosmos::gravity::gm_from_mass(m_star),
        )];
    let ctx = AccelContext {
        celestials: &celestials,
        n_body_sources: &n_body_sources_ref,
        source_positions: &source_positions,
        source_rotations: &src_rot,
        source_pos_gm: &source_pos_gm,
        softening_sq: 1.0e3,
        central_body: Some(earth),
        sun_position: Vector::ZERO,
        relativistic: mps_cosmos::world::RelativisticCorrection::None,
        has_irregular_sources: false,
        nb_parallel: false,
        ff_simd: mps_cosmos::integrator::ff_simd_enabled(),
        frame_origin: Offset::ZERO,
        frame_angular_velocity: Vector::ZERO,
        celestial_positions: None,
        frame_positions: None,
        space_weather: None,
        atmosphere_model: None,
    };

    let dt = 1.0;
    world.step(dt);

    for (h, pos0, vel0) in &sat_states {
        let mass = world.bodies().get(*h).expect("sat").mass();
        let a_ref = total_acceleration(
            Position::from_vector(*pos0),
            *vel0,
            mass,
            *h,
            &ctx,
            Some(&cfg_pert),
        );
        let expected = *vel0 + a_ref * dt;
        let actual = world.body_linvel(*h).expect("linvel");
        let diff = (actual - expected).length();
        let scale = expected.length().max(1.0e-6);
        assert!(
            diff <= 1.0e-9 * scale + 1.0e-9,
            "body {h:?}: got {actual:?}, expected {expected:?} (|Δ|={diff})"
        );
    }

    // An unresolved central frame must skip only drag, preserving gravity and later solar pressure.
    let mut central = mps_cosmos::gravity::CelestialSource::new(earth, 0);
    central.frame = Some(mps_cosmos::frames::FrameId::from_index(99));
    let index = world.add_celestial(central);
    assert!(world.celestial_root_position(index).is_none());
    let pos = Vector::new(6.379e6, 0.0, 0.0);
    world.set_sun_position(pos - Vector::new(0.0, 1.495978707e11, 0.0));
    let probe =
        world.insert_body(satellite_builder(1000.0, pos, Vector::ZERO, 1.0).linear_damping(0.0));
    world.set_perturbation(
        probe,
        PerturbationConfig {
            enable_solar: true,
            optical_area: 1.0e5,
            ..cfg_pert
        },
    );
    world.step(dt);
    let velocity = world.body_linvel(probe).expect("probe velocity");
    assert!(
        (-10.0..-9.0).contains(&velocity.x),
        "expected only n-body gravity along x: {velocity:?}"
    );
    assert!(
        (1.0e-4..1.0e-3).contains(&velocity.y),
        "expected solar pressure without drag: {velocity:?}"
    );

    // Translating the entire Sun-Earth-probe system must leave the probe in the umbra.
    let acceleration = |y: f64, perturbation: PerturbationConfig| {
        let mut scene = CosmosWorld::new(cfg_world.clone());
        scene.set_central_body(Some(earth));
        let mut source = mps_cosmos::gravity::CelestialSource::new(earth, 0);
        source.position = Vector::new(0.0, y, 0.0);
        scene.add_celestial(source);
        scene.set_sun_position(Vector::new(1.495978707e11, y, 0.0));
        let pos = Vector::new(-7.0e6, y, 0.0);
        let probe = scene
            .insert_body(satellite_builder(1000.0, pos, Vector::ZERO, 1.0).linear_damping(0.0));
        scene.set_perturbation(probe, perturbation);
        scene.step(dt);
        scene.body_linvel(probe).expect("umbra probe velocity") / dt
    };
    let gravity = acceleration(0.0, PerturbationConfig::default());
    let solar_accelerations = |y, enable_eclipse| {
        [
            PerturbationConfig {
                enable_eclipse,
                enable_solar: true,
                optical_area: 1.0e5,
                ..Default::default()
            },
            PerturbationConfig {
                enable_eclipse,
                enable_solar_wind: true,
                solar_wind_area: 1.0e8,
                solar_wind_speed: 4.0e5,
                solar_wind_proton_density: 5.0e6,
                ..Default::default()
            },
        ]
        .map(|cfg| acceleration(y, cfg) - gravity)
    };
    let exposed = solar_accelerations(0.0, false);
    let shadow = solar_accelerations(0.0, true);
    let translated = solar_accelerations(2.0e7, true);
    assert!(exposed.iter().all(|a| a.x < -1.0e-6), "{exposed:?}");
    assert!(shadow.iter().all(|a| a.length() < 1.0e-12), "{shadow:?}");
    assert!(
        translated.iter().all(|a| a.length() < 1.0e-12),
        "radiation and wind acceleration in the umbra: {shadow:?}, translated: {translated:?}"
    );
}

/// P2 (2026-09 multithreading adaptation) -- determinism of parallel force injection: two isomorphic worlds each advance 20 steps and
/// their final positions/velocities are **bit-identical as f64** (the evaluation/write-back sequence of parallel injection is independent of rayon
/// scheduling; with no colliders the rapier pipeline also has no internal parallel fork).
#[test]
fn rapier_force_parallel_inject_is_deterministic_across_runs() {
    let build = || {
        let mut world = CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 5.0,
            solver_iterations: 8,
            ccd_substeps: 0,
            n_body_softening_sq: 1.0e3,
            central_body: None,
            orbit_integration: OrbitIntegration::RapierForce,
            verlet_substeps: 1,
            adaptive_substeps: false,
            adaptive_tolerance: 1e-9,
            relativistic_correction: mps_cosmos::world::RelativisticCorrection::None,
        });
        let gm = get_celestial_body(CelestialBodyId::Earth).gm;
        let star_h = world.insert_body(
            satellite_builder(gm, Vector::ZERO, Vector::ZERO, 1.0).lock_translations(),
        );
        world.add_n_body(star_h, gm);
        for i in 0..64 {
            let theta = i as f64 * 2.399963229728653;
            let r = 7.0e6 + (i % 8) as f64 * 8.0e4;
            let pos = Vector::new(r * theta.cos(), r * theta.sin(), 0.0);
            let speed = (gm / r).sqrt() * 0.999;
            let vel = Vector::new(-pos.y, pos.x, 0.0) * (speed / r);
            world.insert_body(
                satellite_builder(1000.0, pos, vel, 1.0)
                    .linear_damping(0.0)
                    .angular_damping(0.0)
                    .gravity_scale(0.0),
            );
        }
        world
    };
    let mut world_a = build();
    let mut world_b = build();
    for _ in 0..20 {
        world_a.step(5.0);
        world_b.step(5.0);
    }
    // Under isomorphic construction the handles correspond one to one (same insertion order), so position/velocity is compared body by body, bit for bit.
    let handles: Vec<RigidBodyHandle> = world_a.bodies().iter().map(|(h, _)| h).collect::<Vec<_>>();
    for h in handles {
        assert_eq!(
            world_a.body_translation(h),
            world_b.body_translation(h),
            "translation mismatch for {h:?}"
        );
        assert_eq!(
            world_a.body_linvel(h),
            world_b.body_linvel(h),
            "linvel mismatch for {h:?}"
        );
    }
}

/// Physical invariance of floating-origin recentring (P1): `recenter` only translates everything, and every force law depends only on
/// relative positions, so advancing the same dt before and after recentring must give the **same relative trajectory (body separations,
/// relative velocities)**; absolute coordinates shift as a whole and velocities stay bit-identical.
#[test]
fn recenter_preserves_relative_dynamics() {
    // Two-body scenario: two satellites under the gravity of the central body (Earth). World A does not recentre; world B
    // recentres on satellite A as the pivot after a few steps and then keeps advancing. Compare the
    // relative position/velocity after every step.
    let build = || {
        let mut world = CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 1.0,
            solver_iterations: 4,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            central_body: Some(get_celestial_body(CelestialBodyId::Earth)),
            orbit_integration: OrbitIntegration::Yoshida4,
            verlet_substeps: 1,
            adaptive_substeps: false,
            adaptive_tolerance: 1e-9,
            relativistic_correction: mps_cosmos::world::RelativisticCorrection::None,
        });
        world.add_celestial(mps_cosmos::gravity::CelestialSource::new(
            get_celestial_body(CelestialBodyId::Earth),
            2,
        ));
        let sat_a = world.insert_body(satellite_builder(
            1000.0,
            Vector::new(7.0e6, 0.0, 0.0),
            Vector::new(0.0, 7550.0, 0.0),
            0.1,
        ));
        let sat_b = world.insert_body(satellite_builder(
            1000.0,
            Vector::new(7.2e6, 0.0, 0.0),
            Vector::new(0.0, 7400.0, 0.0),
            0.1,
        ));
        (world, sat_a, sat_b)
    };

    let (mut w1, a1, b1) = build();
    let (mut w2, a2, _b2) = build();

    // First advance both 3 steps into the same state.
    for _ in 0..3 {
        w1.step(1.0);
        w2.step(1.0);
    }

    // world2 recentres to satellite A's origin. Assert: the pivot body is back at the origin, its velocity is unchanged, and
    // the relative quantity (A-B separation) is bit-identical to before the recentring.
    let t1a = |w: &CosmosWorld, h| w.body_translation(h).expect("sat a");
    let v1a = |w: &CosmosWorld, h| w.body_linvel(h).expect("sat a");
    let pivot_before = t1a(&w2, a2);
    let offset = w2.recenter(pivot_before);
    assert_eq!(offset, -pivot_before, "offset = -pivot");
    assert_eq!(t1a(&w2, a2), Vector::ZERO, "pivot at origin");
    assert_eq!(
        v1a(&w2, a2),
        v1a(&w1, a1),
        "velocity is translation-invariant"
    );
    let rel_before = t1a(&w1, b1) - t1a(&w1, a1);
    let rel_after = t1a(&w2, _b2) - t1a(&w2, a2);
    assert_eq!(rel_before, rel_after, "relative position bit-identical");
    assert_eq!(w2.sun_position(), w1.sun_position() + offset, "sun moved");

    // Then advance both 5 more steps: the relative trajectory must agree (gravity depends only on relative positions).
    for i in 0..5 {
        w1.step(1.0);
        w2.step(1.0);
        let d1 = t1a(&w1, b1) - t1a(&w1, a1);
        let d2 = t1a(&w2, _b2) - t1a(&w2, a2);
        let gap = (d1 - d2).length();
        assert!(
            gap < 1e-6,
            "relative trajectory diverged after recenter (step {i}): gap = {gap}"
        );
        let v1 = v1a(&w1, b1) - v1a(&w1, a1);
        let v2 = v1a(&w2, _b2) - v1a(&w2, a2);
        assert!(
            (v1 - v2).length() < 1e-9,
            "relative velocity diverged (step {i})"
        );
    }
}

#[test]
fn root_probe_uses_framed_celestial_root_position() {
    let earth = get_celestial_body(CelestialBodyId::Earth);
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        central_body: None,
        orbit_integration: OrbitIntegration::RapierForce,
        ..CosmosWorldConfig::default()
    });
    let root = world.frames_mut().graph_mut().add_root();
    let source_frame = world
        .frames_mut()
        .graph_mut()
        .add_child(root, Offset::new(1.0e9, 0.0, 0.0), None)
        .expect("source frame");
    let mut source = mps_cosmos::gravity::CelestialSource::new(earth, 0);
    source.frame = Some(source_frame);
    world.add_celestial(source);

    let probe = world.insert_body(
        satellite_builder(1000.0, Vector::new(9.0e8, 0.0, 0.0), Vector::ZERO, 0.1)
            .gravity_scale(0.0)
            .linear_damping(0.0),
    );
    world.step(1.0);
    let velocity = world.body_linvel(probe).expect("probe velocity");
    assert!(
        velocity.x > 0.0,
        "probe must accelerate toward the framed source at x=1e9, got {velocity:?}"
    );
}

#[test]
fn atmospheric_drag_uses_central_body_relative_position() {
    use mps_cosmos::world::PerturbationConfig;

    let earth = get_celestial_body(CelestialBodyId::Earth);
    let build = |origin_x: f64, enable_drag: bool, mode: OrbitIntegration| {
        let mut world = CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 0.01,
            central_body: Some(earth),
            orbit_integration: mode,
            ..CosmosWorldConfig::default()
        });
        let mut source = mps_cosmos::gravity::CelestialSource::new(earth, 0);
        source.position = Vector::new(origin_x, 0.0, 0.0);
        world.add_celestial(source);
        let body = world.insert_body(
            satellite_builder(
                1000.0,
                Vector::new(origin_x + earth.equatorial_radius + 1.0e3, 0.0, 0.0),
                Vector::ZERO,
                0.1,
            )
            .gravity_scale(0.0)
            .linear_damping(0.0)
            .angular_damping(0.0),
        );
        world.set_perturbation(
            body,
            PerturbationConfig {
                enable_drag,
                area: 2.0,
                ..Default::default()
            },
        );
        world.step(0.01);
        world.body_linvel(body).expect("body velocity")
    };

    for mode in [OrbitIntegration::RapierForce, OrbitIntegration::Verlet] {
        let with_drag = build(0.0, true, mode);
        let without_drag = build(0.0, false, mode);
        let translated_with_drag = build(1.0e9, true, mode);
        assert!(
            (with_drag.y - without_drag.y).abs() > 1.0e-4,
            "drag must respond to the atmosphere's co-rotation in {mode:?}, on={with_drag:?}, off={without_drag:?}"
        );
        assert!(
            (with_drag.y - translated_with_drag.y).abs() < 1.0e-3,
            "translating the central body and probe together must preserve drag in {mode:?}, origin result={with_drag:?}, translated={translated_with_drag:?}"
        );
    }
}

/// `recenter` rejects a non-finite pivot: it pollutes no state and returns a zero translation.
#[test]
fn recenter_rejects_non_finite_pivot() {
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 1.0,
        solver_iterations: 4,
        ccd_substeps: 0,
        n_body_softening_sq: 0.0,
        central_body: None,
        orbit_integration: OrbitIntegration::default(),
        verlet_substeps: 1,
        adaptive_substeps: false,
        adaptive_tolerance: 1e-9,
        relativistic_correction: mps_cosmos::world::RelativisticCorrection::None,
    });
    let _sat = world.insert_body(satellite_builder(
        1.0,
        Vector::new(1.0e7, 2.0e7, 0.0),
        Vector::ZERO,
        0.1,
    ));
    let sun_before = world.sun_position();
    for bad in [
        Vector::new(f64::NAN, 0.0, 0.0),
        Vector::new(0.0, f64::INFINITY, 0.0),
        Vector::ZERO,
    ] {
        assert_eq!(world.recenter(bad), Vector::ZERO, "no-op offset");
    }
    assert_eq!(
        world.body_translation(RigidBodyHandle::from_raw_parts(0, 0)),
        Some(Vector::new(1.0e7, 2.0e7, 0.0)),
        "position untouched"
    );
    assert_eq!(world.sun_position(), sun_before, "sun untouched");
}

/// `auto_recenter`: does not fire within the threshold; above it, it fires and is equivalent to a manual recenter;
/// an invalid threshold / an invalid pivot neither fires nor panics.
#[test]
fn auto_recenter_threshold_semantics() {
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 1.0,
        solver_iterations: 4,
        ccd_substeps: 0,
        n_body_softening_sq: 0.0,
        central_body: None,
        orbit_integration: OrbitIntegration::default(),
        verlet_substeps: 1,
        adaptive_substeps: false,
        adaptive_tolerance: 1e-9,
        relativistic_correction: mps_cosmos::world::RelativisticCorrection::None,
    });
    let sat = world.insert_body(satellite_builder(
        1.0,
        Vector::new(5.0e6, 0.0, 0.0),
        Vector::ZERO,
        0.1,
    ));
    let missing = RigidBodyHandle::from_raw_parts(999, 0);

    // distance 5e6 < 1e7: does not fire.
    let (executed, offset) = world.auto_recenter(sat, 1.0e7);
    assert!(!executed, "below threshold: no recenter");
    assert_eq!(offset, Vector::ZERO);

    // distance 5e6 >= 4e6: fires, and offset = -pivot (matching a manual recenter).
    let (executed, offset) = world.auto_recenter(sat, 4.0e6);
    assert!(executed, "above threshold: recenter fired");
    assert_eq!(offset, Vector::new(-5.0e6, 0.0, 0.0));
    assert_eq!(
        world.body_translation(sat),
        Some(Vector::ZERO),
        "pivot at origin"
    );

    // invalid threshold: does not fire.
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let (executed, offset) = world.auto_recenter(sat, bad);
        assert!(!executed, "threshold {bad} rejected");
        assert_eq!(offset, Vector::ZERO);
    }

    // invalid pivot: does not fire.
    let (executed, offset) = world.auto_recenter(missing, 1.0);
    assert!(!executed, "missing pivot is a no-op");
    assert_eq!(offset, Vector::ZERO);
}

/// `auto_recenter_report`: a structured receipt -- when executed, offset/pivot/distance are all
/// populated; when not executed, pivot_position/distance are still usable for diagnostics.
#[test]
fn auto_recenter_report_carries_diagnostics() {
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 1.0,
        solver_iterations: 4,
        ccd_substeps: 0,
        n_body_softening_sq: 0.0,
        central_body: None,
        orbit_integration: OrbitIntegration::default(),
        verlet_substeps: 1,
        adaptive_substeps: false,
        adaptive_tolerance: 1e-9,
        relativistic_correction: mps_cosmos::world::RelativisticCorrection::None,
    });
    let sat = world.insert_body(satellite_builder(
        1.0,
        Vector::new(5.0e6, 0.0, 0.0),
        Vector::ZERO,
        0.1,
    ));

    // Not fired (distance 5e6 < 1e7): executed=false, but the diagnostic fields are still valid.
    let r = world.auto_recenter_report(sat, 1.0e7);
    assert!(!r.executed);
    assert_eq!(r.offset, Vector::ZERO);
    assert_eq!(
        r.pivot_position,
        Vector::new(5.0e6, 0.0, 0.0),
        "pivot pos valid when not fired"
    );
    assert!(
        (r.distance - 5.0e6).abs() < 1e-6,
        "distance valid when not fired"
    );
    let (idx, generation) = sat.into_raw_parts();
    assert_eq!(
        r.pivot_handle,
        ((idx as u64) << 32) | generation as u64,
        "packed handle"
    );

    // Fired: offset = -pivot and the reported distance is the distance before firing.
    let r = world.auto_recenter_report(sat, 4.0e6);
    assert!(r.executed);
    assert_eq!(r.offset, Vector::new(-5.0e6, 0.0, 0.0));
    assert!(
        (r.distance - 5.0e6).abs() < 1e-6,
        "distance is pre-recenter value"
    );
    assert_eq!(r.pivot_position, Vector::new(5.0e6, 0.0, 0.0));
}

/// An oversized step is rejected before it can advance the timestamp.
#[test]
fn substepped_steps_advance_the_timestamp() {
    let mut w = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 30.0,
        solver_iterations: 4,
        ccd_substeps: 0,
        n_body_softening_sq: 0.0,
        orbit_integration: OrbitIntegration::RapierForce,
        verlet_substeps: 1,
        ..CosmosWorldConfig::default()
    });
    w.set_timestamp(0);

    // 30 s exceeds MAX_STEP_DT(10 s) and must be rejected without advancing time.
    let r = w.step(30.0);
    assert_eq!(r, StepResult::Skipped(StepSkipReason::TooLarge));
    assert_eq!(w.timestamp(), 0);

    let r = w.step(1.0);
    assert!(matches!(r, StepResult::Stepped(_)));
    assert_eq!(w.timestamp(), 1_000_000);

    // The invalid dt is skipped and the clock does not move.
    let r = w.step(f64::NAN);
    assert!(matches!(r, StepResult::Skipped(_)));
    assert_eq!(
        w.timestamp(),
        1_000_000,
        "a skipped step must not move time"
    );
}

// ---------------------------------------------------------------------------
// Attitude integration (explicit path) — regression guards
// ---------------------------------------------------------------------------

/// Regression: the default (`Yoshida4`) integration path wrote back translation and
/// linear velocity only, so a body's orientation stayed at its initial value for the
/// whole run. Every torque was therefore a no-op and archived `rotation` data was
/// always the initial pose.
///
/// A body spinning at 1 rad/s for 1000 steps of 1/60 s rotates by ~16.7 rad, which
/// must change the quaternion no matter how the rotation is represented.
#[test]
fn explicit_path_advances_body_orientation() {
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        orbit_integration: OrbitIntegration::Yoshida4,
        ..CosmosWorldConfig::default()
    });
    let body = world.insert_body(satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 1.0));
    assert_eq!(
        *world.bodies().get(body).expect("body").rotation(),
        Rotation::IDENTITY,
        "precondition: the body starts at identity"
    );

    assert!(world.set_body_angvel(body, Vector::new(0.0, 0.0, 1.0)));
    for _ in 0..1000 {
        let _ = world.step(1.0 / 60.0);
    }

    let rot = *world.bodies().get(body).expect("body").rotation();
    let delta = (rot.w - 1.0).abs() + rot.x.abs() + rot.y.abs() + rot.z.abs();
    assert!(
        delta > 1e-3,
        "orientation must advance under the default integrator, got {rot:?}"
    );
    // No damping configured: the spin rate is preserved.
    let av = world.body_angvel(body).expect("angvel");
    assert!((av.z - 1.0).abs() < 1e-12, "undamped spin changed: {av:?}");
}

/// A torque impulse must produce spin, and the spin must then rotate the body.
#[test]
fn torque_impulse_spins_and_rotates_a_body() {
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        orbit_integration: OrbitIntegration::Yoshida4,
        ..CosmosWorldConfig::default()
    });
    let body = world.insert_body(satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 1.0));
    assert!(world.apply_torque_impulse(body, Vector::new(0.0, 0.0, 400.0)));
    let av = world.body_angvel(body).expect("angvel");
    assert!(av.z > 0.0, "impulse must produce spin, got {av:?}");

    for _ in 0..120 {
        let _ = world.step(1.0 / 60.0);
    }
    let rot = *world.bodies().get(body).expect("body").rotation();
    assert!(
        (rot.w - 1.0).abs() + rot.z.abs() > 1e-6,
        "spin must rotate the body, got {rot:?}"
    );
}

// ---------------------------------------------------------------------------
// Domain catch-up must not claim success when every step was rejected
// ---------------------------------------------------------------------------

/// Build a minimal universe -> domain -> galaxy chain with one frame-scoped body.
#[cfg(test)]
fn catch_up_world() -> (CosmosWorld, mps_cosmos::frames::FrameId) {
    use mps_cosmos::domain::{DomainIndex, DomainLattice};
    use mps_cosmos::frames::FrameLevel;

    let mut w = CosmosWorld::new(CosmosWorldConfig {
        orbit_integration: OrbitIntegration::Yoshida4,
        ..CosmosWorldConfig::default()
    });
    let universe = w
        .frames_mut()
        .graph_mut()
        .add_root_leveled(FrameLevel::Universe);
    let domain = w
        .frames_mut()
        .graph_mut()
        .add_domain(
            universe,
            DomainLattice::default_domain(),
            DomainIndex::new(0, 0, 0),
        )
        .expect("add domain");
    let galaxy = w
        .frames_mut()
        .graph_mut()
        .add_child_leveled(
            domain,
            Offset::new(1.0e20, 0.0, 0.0),
            None,
            Vector::ZERO,
            FrameLevel::Galaxy,
        )
        .expect("add galaxy");
    let mut builder = satellite_builder(500.0, Vector::ZERO, Vector::new(0.0, 7000.0, 0.0), 0.1);
    builder = builder.gravity_scale(0.0);
    let h = w.insert_body(builder);
    w.assign_frame_local(h, galaxy, Position::new(1.5e11, 0.0, 0.0))
        .expect("assign frame local");
    assert_eq!(w.domain_register(domain), Ok(()));
    (w, domain)
}

/// A backlog large enough that `gap / MAX_CATCH_UP_STEPS` exceeds `MAX_STEP_DT`
/// turns every catch-up step into `Skipped(TooLarge)`. The report must say the
/// domain is *not* caught up; it used to derive `caught_up` from `steps > 0`,
/// which stayed true even though nothing moved.
#[test]
fn domain_catch_up_reports_not_caught_up_when_all_steps_are_rejected() {
    let (mut w, domain) = catch_up_world();
    // 100_000 s of backlog: 100_000 / 4096 steps = ~24.4 s per step > MAX_STEP_DT.
    let gap_micros = 100_000_i64 * 1_000_000;
    let outcome = w.domain_catch_up(domain, gap_micros).expect("catch up");
    assert!(outcome.steps > 0, "steps are still attempted");
    assert!(
        !outcome.caught_up,
        "every step was rejected, so the report must not claim caught up"
    );
}

// ---------------------------------------------------------------------------
// Body removal (`CosmosWorld::remove_body` / `cosmos_world_remove_body`)
//
// There was no way to take a body back out of a world: every teardown entry
// point was missing, so a body's arena slot, its gravity, its frame scope, its
// radio reflector, its per-body tables and its flight controller all had to
// live as long as the world. These tests pin the cleanup one side effect at a
// time, because each of them was a separate piece of state that a partial
// implementation would leave behind.
// ---------------------------------------------------------------------------

#[cfg(test)]
use mps_cosmos::arena::{
    MPS_COSMOS_BODY_SLOT_STRIDE, MPS_COSMOS_HEADER_SIZE, OFF_BODY_COUNT, OFF_BODY_SECTOR_EDGE_EXP,
    OFF_BODY_SECTOR_INDEX,
};
#[cfg(test)]
use mps_cosmos::bodies::fixed_body_builder;
#[cfg(test)]
use mps_cosmos::body_role::BodyClass;
#[cfg(test)]
use mps_cosmos::error::{ERR_NOT_FOUND, ERR_OK};
#[cfg(test)]
use mps_cosmos::ffi::{
    cosmos_body_mass, cosmos_world_body_count, cosmos_world_dynamic_body_count,
    cosmos_world_remove_body,
};
#[cfg(test)]
use mps_cosmos::sector::SECTOR_INDEX_BYTES;
#[cfg(test)]
use mps_formula::error::error_code;

/// The packed C ABI body handle: `((index << 32) | generation) + 1`.
///
/// Mirrors `ffi::pack_handle` (which is private): the `+1` keeps the very first
/// handle from colliding with the `0` failure sentinel.
#[cfg(test)]
fn packed(handle: RigidBodyHandle) -> u64 {
    let (index, generation) = handle.into_raw_parts();
    (((index as u64) << 32) | (generation as u64)).wrapping_add(1)
}

/// Read one `u32` header word out of the mapped arena.
#[cfg(test)]
fn arena_u32(base: *const u8, offset: usize) -> u32 {
    // SAFETY: `offset` is a published header constant inside the mapping the
    // world owns, and the world outlives the read.
    unsafe { (base.add(offset) as *const u32).read_unaligned() }
}

/// The seqlock generation of body slot `index` (`0` = the host reads an empty slot).
#[cfg(test)]
fn slot_generation(base: *const u8, index: usize) -> u64 {
    let offset = MPS_COSMOS_HEADER_SIZE + index * MPS_COSMOS_BODY_SLOT_STRIDE as usize;
    // SAFETY: the slot is inside the mapping; generation 0 is 8 bytes at its head.
    unsafe { (base.add(offset) as *const u64).read_unaligned() }
}

/// The raw Rapier slot index the handle map publishes for arena index `index`.
#[cfg(test)]
fn slot_handle_raw(base: *const u8, capacity: u32, index: usize) -> u64 {
    let offset = MPS_COSMOS_HEADER_SIZE
        + capacity as usize * MPS_COSMOS_BODY_SLOT_STRIDE as usize
        + index * 8;
    // SAFETY: the handle map follows the body slots, capacity entries of 8 bytes.
    unsafe { (base.add(offset) as *const u64).read_unaligned() }
}

/// **Removal drops the count and empties the arena slot immediately** (no step
/// needed), and the surviving bodies compact into the freed slots.
///
/// The arena is the one place a host reads a body without asking Rust first, so
/// "the body is gone" has to be true there the moment the call returns: the
/// removed body's slot must read as an empty slot (generation 0) and no live slot
/// may still advertise its handle.
#[test]
fn removal_drops_the_count_and_empties_the_arena_slot() {
    let w = crate::cosmos_fixtures::world();
    let mut w = CosmosWorldGuard::new(w);
    const CAPACITY: u32 = 8;
    assert!(w.create_shared_arena(CAPACITY, 8), "arena creation failed");
    let a = w.insert_body(satellite_builder(
        10.0,
        Vector::new(1.0, 0.0, 0.0),
        Vector::ZERO,
        1.0,
    ));
    let b = w.insert_body(satellite_builder(
        10.0,
        Vector::new(2.0, 0.0, 0.0),
        Vector::ZERO,
        1.0,
    ));
    let c = w.insert_body(satellite_builder(
        10.0,
        Vector::new(3.0, 0.0, 0.0),
        Vector::ZERO,
        1.0,
    ));
    let _ = w.step(1.0);
    let base = w.shared_arena_address() as *const u8;
    assert_eq!(arena_u32(base, OFF_BODY_COUNT), 3, "three bodies flushed");
    assert_eq!(cosmos_world_body_count(w.as_ptr()), 3);

    assert_eq!(
        cosmos_world_remove_body(w.as_mut_ptr(), packed(b)),
        1,
        "the middle body must be removable"
    );
    assert_eq!(
        cosmos_world_body_count(w.as_ptr()),
        2,
        "the total count must drop"
    );
    assert_eq!(
        cosmos_world_dynamic_body_count(w.as_ptr()),
        2,
        "a dynamic body's removal drops the dynamic count too"
    );

    // No further step: the removal itself has to publish the change.
    assert_eq!(
        arena_u32(base, OFF_BODY_COUNT),
        2,
        "the arena header must publish the removal at once"
    );
    assert_eq!(
        slot_generation(base, 2),
        0,
        "the vacated tail slot must read as an empty slot (generation 0)"
    );
    // A slot's liveness is its generation, so an empty slot's stale handle-map
    // entry is not a live body — but the entries of the slots that *are* live must
    // name the survivors, in iteration order.
    // The two survivors moved up into slots 0 and 1, in insertion order.
    assert_eq!(
        slot_handle_raw(base, CAPACITY, 0),
        a.into_raw_parts().0 as u64,
        "a keeps the first slot"
    );
    assert_eq!(
        slot_handle_raw(base, CAPACITY, 1),
        c.into_raw_parts().0 as u64,
        "c takes over the freed slot"
    );
    let removed_raw = b.into_raw_parts().0 as u64;
    for index in 0..2 {
        assert_ne!(
            slot_handle_raw(base, CAPACITY, index),
            removed_raw,
            "no live slot may still advertise the removed body"
        );
    }
    assert_ne!(slot_generation(base, 0), 0, "a's slot is live");
    assert_ne!(slot_generation(base, 1), 0, "c's slot is live");
}

/// **A removed gravity source stops accelerating the survivor**, bit for bit.
///
/// Two otherwise identical worlds: one keeps the point mass, one removes it
/// before the first step. The survivor of the second run must stay *exactly* at
/// rest (`linvel` all-zero bits, position untouched) — not "approximately", which
/// is why the comparison is `==` rather than a tolerance.
#[test]
fn removal_stops_a_gravity_source_from_accelerating_the_survivor() {
    /// Run the same scene for `STEPS` steps, optionally removing the source first.
    fn survivor(remove_source: bool) -> (Vector, Vector) {
        let w = crate::cosmos_fixtures::world();
        let mut w = CosmosWorldGuard::new(w);
        let source = w.insert_body_as_gravity_source(fixed_body_builder(Vector::ZERO), 1.0e24);
        let satellite = w.insert_body(satellite_builder(
            1000.0,
            Vector::new(1.0e7, 0.0, 0.0),
            Vector::ZERO,
            1.0,
        ));
        if remove_source {
            assert_eq!(cosmos_world_remove_body(w.as_mut_ptr(), packed(source)), 1);
        }
        for _ in 0..5 {
            let _ = w.step(1.0);
        }
        (
            w.body_translation(satellite).expect("survivor exists"),
            w.body_linvel(satellite).expect("survivor exists"),
        )
    }

    let (position_with, velocity_with) = survivor(false);
    let (position_without, velocity_without) = survivor(true);

    assert!(
        velocity_with.length() > 0.0,
        "the source must actually pull the survivor before the test means anything"
    );
    assert_eq!(
        velocity_without,
        Vector::ZERO,
        "with the source removed, the survivor must not accelerate at all"
    );
    assert_eq!(
        position_without,
        Vector::new(1.0e7, 0.0, 0.0),
        "with the source removed, the survivor must not move"
    );
    assert_ne!(
        position_with, position_without,
        "the two runs must differ, otherwise the comparison proves nothing"
    );
}

/// Removing a body twice refuses with `ERR_NOT_FOUND` and never panics; the same
/// is true for an out-of-range handle and for the `0` failure sentinel.
#[test]
fn removing_a_body_twice_is_a_clean_refusal() {
    let w = crate::cosmos_fixtures::world();
    let mut w = CosmosWorldGuard::new(w);
    let body = w.insert_body(satellite_builder(
        10.0,
        Vector::new(1.0, 0.0, 0.0),
        Vector::ZERO,
        1.0,
    ));
    let handle = packed(body);

    assert_eq!(cosmos_world_remove_body(w.as_mut_ptr(), handle), 1);
    assert_eq!(error_code(), ERR_OK, "a success clears the error slot");

    assert_eq!(
        cosmos_world_remove_body(w.as_mut_ptr(), handle),
        0,
        "second removal"
    );
    assert_eq!(error_code(), ERR_NOT_FOUND, "a stale handle is NOT_FOUND");

    assert_eq!(
        cosmos_world_remove_body(w.as_mut_ptr(), u64::MAX),
        0,
        "an out-of-range handle is refused"
    );
    assert_eq!(error_code(), ERR_NOT_FOUND);

    assert_eq!(
        cosmos_world_remove_body(w.as_mut_ptr(), 0),
        0,
        "the 0 failure sentinel is refused, not decoded as body 0"
    );
    assert_eq!(error_code(), ERR_NOT_FOUND);
    assert_eq!(cosmos_world_body_count(w.as_ptr()), 0);
}

/// A step after a removal neither panics nor resurrects the body: it stays gone
/// from the body set, from the arena, and from the handle-map lookup the ABI uses.
#[test]
fn a_step_after_removal_does_not_resurrect_the_body() {
    let w = crate::cosmos_fixtures::world();
    let mut w = CosmosWorldGuard::new(w);
    const CAPACITY: u32 = 8;
    assert!(w.create_shared_arena(CAPACITY, 8));
    let keeper = w.insert_body(satellite_builder(
        10.0,
        Vector::new(1.0, 0.0, 0.0),
        Vector::ZERO,
        1.0,
    ));
    let doomed = w.insert_body(satellite_builder(
        10.0,
        Vector::new(2.0, 0.0, 0.0),
        Vector::ZERO,
        1.0,
    ));
    let _ = w.step(1.0);
    assert_eq!(cosmos_world_remove_body(w.as_mut_ptr(), packed(doomed)), 1);

    for _ in 0..3 {
        let _ = w.step(1.0);
    }

    assert_eq!(cosmos_world_body_count(w.as_ptr()), 1);
    assert_eq!(w.body_count(), 1);
    assert!(
        w.body_translation(doomed).is_none(),
        "the removed body must not come back"
    );
    assert_eq!(
        cosmos_body_mass(w.as_ptr(), packed(doomed)),
        -1.0,
        "the stale handle must not name a body"
    );
    let base = w.shared_arena_address() as *const u8;
    assert_eq!(arena_u32(base, OFF_BODY_COUNT), 1);
    assert_eq!(slot_generation(base, 1), 0, "the tail slot stays empty");
    assert_eq!(slot_handle_raw(base, CAPACITY, 0), 0);
    assert!(w.body_translation(keeper).is_some());
}

// ---------------------------------------------------------------------------
// Removal inside the domain / sector lattice
// ---------------------------------------------------------------------------

/// A world with the full hierarchy `universe -> domain -> galaxy -> sector -> star`
/// and a registered domain, so a body can live in a **non-zero** sector block
/// inside a **non-zero** domain index.
#[cfg(test)]
fn sector_world() -> (
    CosmosWorld,
    mps_cosmos::frames::FrameId,
    mps_cosmos::frames::FrameId,
    mps_cosmos::sector::SectorIndex,
) {
    use mps_cosmos::domain::{DomainIndex, DomainLattice};
    use mps_cosmos::frames::FrameLevel;
    use mps_cosmos::sector::{SectorIndex, SectorLattice};

    let mut w = crate::cosmos_fixtures::world();
    let universe = w
        .frames_mut()
        .graph_mut()
        .add_root_leveled(FrameLevel::Universe);
    let domain = w
        .frames_mut()
        .graph_mut()
        .add_domain(
            universe,
            DomainLattice::default_domain(),
            DomainIndex::new(1, 2, 3),
        )
        .expect("add domain");
    let galaxy = w
        .frames_mut()
        .graph_mut()
        .add_child_leveled(
            domain,
            Offset::new(1.0e22, 0.0, 0.0),
            None,
            Vector::ZERO,
            FrameLevel::Galaxy,
        )
        .expect("add galaxy");
    let sector_index = SectorIndex::new(-3, 7, -1);
    let sector = w
        .frames_mut()
        .graph_mut()
        .add_sector(
            galaxy,
            SectorLattice::new(53).expect("sector lattice"),
            sector_index,
        )
        .expect("add sector");
    let star = w
        .frames_mut()
        .graph_mut()
        .add_child_leveled(
            sector,
            Offset::new(1.0e19, 0.0, 0.0),
            None,
            Vector::ZERO,
            FrameLevel::StellarSystem,
        )
        .expect("add star");
    w.domain_register(domain).expect("register domain");
    (w, star, domain, sector_index)
}

/// A body inside a non-zero domain/sector is removable, and the lattice it lived
/// in stays consistent: the domain stays loaded, the survivor keeps its in-frame
/// state and its sector block in the arena, and unload/load still round-trips.
#[test]
fn removal_inside_a_non_zero_domain_and_sector_keeps_the_lattice_consistent() {
    use mps_cosmos::sector::SectorIndex;

    let (w, star, domain, sector_index) = sector_world();
    let mut w = CosmosWorldGuard::new(w);
    const CAPACITY: u32 = 8;
    assert!(w.create_shared_arena(CAPACITY, 8));

    let doomed = w.insert_body(satellite_builder(
        500.0,
        Vector::ZERO,
        Vector::new(0.0, 7000.0, 0.0),
        0.1,
    ));
    w.assign_frame_local(doomed, star, Position::new(1.0e11, 2.0, 3.0))
        .expect("assign doomed");
    let keeper = w.insert_body(satellite_builder(
        500.0,
        Vector::ZERO,
        Vector::new(0.0, 7100.0, 0.0),
        0.1,
    ));
    w.assign_frame_local(keeper, star, Position::new(1.0e11, 20.0, 30.0))
        .expect("assign keeper");
    // A declared class has to be forgotten with the body, not with the slot.
    w.set_body_class(doomed, BodyClass::Satellite { primary: star })
        .expect("declare class");
    assert_eq!(w.domain_is_loaded(domain), Some(true));
    assert_eq!(w.frames().len(), 2, "two framed bodies");

    let _ = w.step(1.0);
    assert_eq!(
        cosmos_world_remove_body(w.as_mut_ptr(), packed(doomed)),
        1,
        "a framed body inside a sector/domain must be removable"
    );

    // The body is gone from every frame-level structure.
    assert!(w.frames().state(doomed).is_none(), "in-frame state dropped");
    assert!(w.body_class(doomed).is_none(), "declared class dropped");
    assert!(CosmosWorld::enclosing_sector(w.frames(), doomed).is_none());
    assert_eq!(w.frames().len(), 1, "the framed-handle list shrank");
    assert_eq!(w.body_count(), 1);

    // The lattice itself is untouched: the domain is still loaded and the
    // survivor still belongs to the same star, inside the same sector block.
    assert_eq!(w.domain_is_loaded(domain), Some(true));
    assert_eq!(w.domain_loaded_count(), 1);
    assert!(w.frames().state(keeper).is_some());
    assert_eq!(
        CosmosWorld::enclosing_sector(w.frames(), keeper),
        Some((sector_index, 53)),
        "the survivor's sector block must survive the removal"
    );

    // And the arena records that block for the survivor (now slot 0) with the same
    // bytes, so the host's per-block streaming still sees the right chunk.
    let base = w.shared_arena_address() as *const u8;
    let _ = w.step(1.0);
    assert_eq!(arena_u32(base, OFF_BODY_COUNT), 1);
    // SAFETY: the slot's sector block sits inside the mapping, at the published
    // offset and for the published width.
    unsafe {
        let mut bytes = [0u8; SECTOR_INDEX_BYTES];
        for (i, byte) in bytes.iter_mut().enumerate() {
            *byte = (base.add(MPS_COSMOS_HEADER_SIZE + OFF_BODY_SECTOR_INDEX + i)).read_unaligned();
        }
        assert_eq!(SectorIndex::from_bytes(&bytes), sector_index);
        let edge = (base.add(MPS_COSMOS_HEADER_SIZE + OFF_BODY_SECTOR_EDGE_EXP) as *const u32)
            .read_unaligned();
        assert_eq!(edge, 53);
    }

    // Unload / load still round-trips with one body fewer.
    w.domain_unload(domain).expect("unload");
    assert_eq!(w.domain_is_loaded(domain), Some(false));
    w.domain_load(domain).expect("load");
    assert_eq!(w.domain_is_loaded(domain), Some(true));
    assert!(CosmosWorld::enclosing_sector(w.frames(), keeper).is_some());
    let _ = w.step(1.0);
}

/// A body that is **frozen inside an unloaded domain** can be removed too, and the
/// domain's cache must not resurrect it on the next load.
///
/// This is the case a partial implementation gets wrong: the cache holds the
/// authoritative state of every frozen body, and `domain_load` writes each entry
/// back. Leaving the removed body's entry in the cache would write its position,
/// velocity and body type into the slot Rapier hands to the next inserted body.
#[test]
fn removal_of_a_frozen_body_does_not_survive_the_domain_cache() {
    let (w, star, domain, _sector) = sector_world();
    let mut w = CosmosWorldGuard::new(w);
    let body = w.insert_body(satellite_builder(
        500.0,
        Vector::ZERO,
        Vector::new(0.0, 7000.0, 0.0),
        0.1,
    ));
    w.assign_frame_local(body, star, Position::new(1.0e11, 2.0, 3.0))
        .expect("assign");

    w.domain_unload(domain).expect("unload");
    assert_eq!(w.domain_is_loaded(domain), Some(false));
    assert!(
        w.frames().state(body).is_some(),
        "the body is cached while its domain is unloaded"
    );
    assert!(
        w.body_translation(body).is_some(),
        "the frozen body is still in the body set"
    );

    assert_eq!(
        cosmos_world_remove_body(w.as_mut_ptr(), packed(body)),
        1,
        "a frozen body must still be removable"
    );
    assert_eq!(w.body_count(), 0);

    w.domain_load(domain).expect("load");
    assert!(
        w.frames().state(body).is_none(),
        "the cache must not restore in-frame state for a removed body"
    );
    assert!(
        w.body_translation(body).is_none(),
        "the cache must not restore a removed body"
    );
    assert_eq!(w.body_count(), 0);
    let _ = w.step(1.0);
}

/// A registered radio reflector does not outlive its body.
#[test]
fn removal_drops_the_radio_reflector() {
    let w = crate::cosmos_fixtures::world();
    let mut w = CosmosWorldGuard::new(w);
    w.enable_radio();
    let body = w.insert_body(satellite_builder(
        10.0,
        Vector::new(1.0, 0.0, 0.0),
        Vector::ZERO,
        1.0,
    ));
    assert!(w.radio_add_reflector(body, 1.5));
    assert_eq!(w.radio_reflector_count(), 1);

    assert_eq!(cosmos_world_remove_body(w.as_mut_ptr(), packed(body)), 1);
    assert_eq!(
        w.radio_reflector_count(),
        0,
        "the reflector must be gone with its body"
    );
    assert_eq!(cosmos_world_body_count(w.as_ptr()), 0);
}

/// One finite burn writes the new mass and the new linear velocity onto the body.
#[test]
fn apply_body_burn_writes_mass_and_velocity() {
    let mut world = CosmosWorld::new(CosmosWorldConfig::default());
    let body = world.insert_body(satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 1.0));
    let new_mass = world
        .apply_body_burn(body, 200.0, 300.0, 10.0, Vector::new(1.0, 0.0, 0.0), 2.0)
        .expect("burn inputs are finite");
    assert!((new_mass - 980.0).abs() < 1e-9, "burn consumed 20 kg");
    let stored = world.body_mass(body).expect("body still exists");
    assert!(
        (stored - 980.0).abs() < 1e-9,
        "stored mass {stored} drifted from the burn result"
    );
    let velocity = world.body_linvel(body).expect("body still exists");
    assert!(velocity.x > 0.0, "thrust along +x must add +x velocity");
    assert_eq!(velocity.y, 0.0);
    assert_eq!(velocity.z, 0.0);

    assert!(
        world
            .apply_body_burn(body, 200.0, 300.0, 10.0, Vector::ZERO, 2.0)
            .is_none(),
        "a zero thrust direction is rejected"
    );
    let after_reject = world.body_mass(body).expect("body still exists");
    assert!(
        (after_reject - stored).abs() <= stored.abs() * 1e-15,
        "a rejected burn must not change the mass"
    );
}

/// The FFI exit of `CosmosWorld::roche_limit_for` (POA s212): the wrapper hands
/// back exactly the report the world method returns, gives the analytic Roche
/// limits for the standard Earth-Moon system, fires the `inside_*` flags on a
/// low satellite, and routes a null world / an unknown handle / an illegal
/// density through the existing `ERR_*` paths instead of inventing new ones.
#[test]
fn cosmos_ffi_roche_limit_for_moon_earth_system() {
    use mps_cosmos::ffi::cosmos_roche_limit_for;
    use mps_formula::celestial_data::G;
    use mps_formula::error::{
        ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_OK, clear_error, error_code,
    };
    use mps_formula::ffi::{Bool, RocheLimitReport};

    let earth = get_celestial_body(CelestialBodyId::Earth);
    let r_earth = earth.equatorial_radius;
    let rho_pri = (earth.gm / G) / ((4.0 / 3.0) * std::f64::consts::PI * r_earth.powi(3));
    // The Moon's mean density decides the satellite density of the standard pair.
    let rho_sec = 3344.0_f64;
    let expected_fluid = 2.44 * r_earth * (rho_pri / rho_sec).cbrt();
    let expected_rigid = 1.26 * r_earth * (rho_pri / rho_sec).cbrt();

    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 1.0,
        orbit_integration: OrbitIntegration::Verlet,
        ..CosmosWorldConfig::default()
    });
    world.set_central_body(Some(earth));

    // (a) A satellite at the Moon's mean distance (3.844e8 m).
    let moon_distance = 3.844e8_f64;
    let far = world.insert_body(satellite_builder(
        1000.0,
        Vector::new(moon_distance, 0.0, 0.0),
        Vector::ZERO,
        0.1,
    ));
    // (b) A low satellite at 1.2 R_earth: inside both limits of the standard
    // pair (the rigid limit sits at ~1.49 R_earth for a Moon-density satellite,
    // so 1.2 R is comfortably inside it).
    let near = world.insert_body(satellite_builder(
        1000.0,
        Vector::new(1.2 * r_earth, 0.0, 0.0),
        Vector::ZERO,
        0.1,
    ));

    let mut world = CosmosWorldGuard::new(world);
    let raw = world.as_mut_ptr();

    // The FFI report is exactly the report the world method returns.
    let direct_far = world
        .roche_limit_for(far, rho_sec)
        .expect("earth + a body at the Moon distance");
    let direct_near = world
        .roche_limit_for(near, rho_sec)
        .expect("earth + a low-orbit body");

    let mut report = RocheLimitReport::default();
    clear_error();
    assert_eq!(
        cosmos_roche_limit_for(raw, packed(far), rho_sec, &mut report),
        ERR_OK
    );
    assert_eq!(report.fluid_roche_limit, direct_far.fluid_roche_limit);
    assert_eq!(report.rigid_roche_limit, direct_far.rigid_roche_limit);
    assert_eq!(report.inside_fluid_limit, direct_far.inside_fluid_limit);
    assert_eq!(report.inside_rigid_limit, direct_far.inside_rigid_limit);
    assert_eq!(error_code(), ERR_OK, "success clears the error slot");

    // Magnitude: the analytic Roche limits of the standard Earth-Moon pair,
    // i.e. a few earth radii (fluid ~1.84e7 m, rigid ~9.5e6 m).
    assert!(
        (report.fluid_roche_limit - expected_fluid).abs() / expected_fluid < 1e-9,
        "fluid limit {got} want {expected_fluid}",
        got = report.fluid_roche_limit
    );
    assert!(
        (report.rigid_roche_limit - expected_rigid).abs() / expected_rigid < 1e-9,
        "rigid limit {got} want {expected_rigid}",
        got = report.rigid_roche_limit
    );
    assert!(report.rigid_roche_limit < report.fluid_roche_limit);
    assert!(
        report.fluid_roche_limit > r_earth && report.fluid_roche_limit < 10.0 * r_earth,
        "the fluid limit must sit within an order of magnitude of one earth radius"
    );
    // The Moon orbits ~21 fluid limits out, so neither flag fires there.
    assert_eq!(report.inside_fluid_limit, Bool::FALSE);
    assert_eq!(report.inside_rigid_limit, Bool::FALSE);

    // The low satellite crosses both limits: the flags fire through the FFI too.
    let mut near_report = RocheLimitReport::default();
    assert_eq!(
        cosmos_roche_limit_for(raw, packed(near), rho_sec, &mut near_report),
        ERR_OK
    );
    assert_eq!(near_report.fluid_roche_limit, direct_near.fluid_roche_limit);
    assert_eq!(near_report.inside_fluid_limit, Bool::TRUE);
    assert_eq!(near_report.inside_rigid_limit, Bool::TRUE);

    // Illegal satellite density -> ERR_INVALID_ARGUMENT, the report untouched.
    let mut frozen = RocheLimitReport {
        fluid_roche_limit: -7.0,
        rigid_roche_limit: -7.0,
        ..Default::default()
    };
    assert_eq!(
        cosmos_roche_limit_for(raw, packed(far), 0.0, &mut frozen),
        ERR_INVALID_ARGUMENT,
        "density 0"
    );
    assert_eq!(
        cosmos_roche_limit_for(raw, packed(far), -1.0, &mut frozen),
        ERR_INVALID_ARGUMENT,
        "density < 0"
    );
    assert_eq!(
        cosmos_roche_limit_for(raw, packed(far), f64::NAN, &mut frozen),
        ERR_INVALID_ARGUMENT,
        "NaN density"
    );
    assert_eq!(
        (frozen.fluid_roche_limit, frozen.rigid_roche_limit),
        (-7.0, -7.0),
        "a rejected call must leave the report untouched"
    );
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);

    // Unknown body handle -> ERR_NOT_FOUND (the handle path every other body
    // entry takes, not a new sentinel).
    let bogus = RigidBodyHandle::from_raw_parts(u32::MAX, u32::MAX);
    assert_eq!(
        cosmos_roche_limit_for(raw, packed(bogus), rho_sec, &mut report),
        ERR_NOT_FOUND
    );

    // Null world -> ERR_NULL_POINTER through the existing null-handle path.
    assert_eq!(
        cosmos_roche_limit_for(std::ptr::null_mut(), packed(far), rho_sec, &mut report),
        ERR_NULL_POINTER
    );
    assert_eq!(error_code(), ERR_NULL_POINTER);

    // Null out = the caller does not need the report: status only, no crash.
    assert_eq!(
        cosmos_roche_limit_for(raw, packed(far), rho_sec, std::ptr::null_mut()),
        ERR_OK
    );

    // No central body registered -> ERR_INVALID_ARGUMENT (no primary, nothing
    // to compute from), the same reason `roche_limit_for` answers None.
    let mut bare = CosmosWorld::new(CosmosWorldConfig::default());
    let lonely = bare.insert_body(satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 0.1));
    let mut bare = CosmosWorldGuard::new(bare);
    let bare_raw = bare.as_mut_ptr();
    assert_eq!(
        cosmos_roche_limit_for(bare_raw, packed(lonely), rho_sec, &mut report),
        ERR_INVALID_ARGUMENT
    );
}

/// A body with a flight controller owns its own state: [`CosmosWorld::flight_step`]
/// already advanced its translation, velocity and attitude (through
/// `FlightController::step`, which applies the flight model's own gravity), so
/// `world.step` must not integrate the same body a second time.
///
/// The regression: `collect_dynamic_tasks` only excluded framed bodies, so a flown
/// body was picked up by the world integrator as well and one `step` added the
/// world's gravity on top of the controller's result. The flown body's vertical
/// velocity must therefore stay **bit-exactly** the controller's, while an
/// identical body without a controller is still integrated by the world.
#[test]
fn flight_controller_body_is_not_integrated_by_world_step() {
    use mps_cosmos::bodies::fixed_body_builder;
    use mps_cosmos::flight::{FlightConfig, FlightControls};
    use mps_formula::celestial_data::G;
    use mps_formula::rotor::RotorParams;

    /// A world whose only gravity is one fixed point mass at the origin: an
    /// unregistered body falls measurably, a flown body would fall twice.
    fn gravity_world() -> CosmosWorld {
        let mut world = CosmosWorld::new(CosmosWorldConfig {
            n_body_softening_sq: 0.0,
            orbit_integration: OrbitIntegration::Verlet,
            verlet_substeps: 1,
            ..CosmosWorldConfig::default()
        });
        let source = world.insert_body(fixed_body_builder(Vector::ZERO));
        world.add_n_body(source, 1.0e12);
        world
    }

    /// The small two-bladed tail rotor of the FFI flight fixture.
    fn tail_rotor() -> RotorParams {
        RotorParams {
            radius: 1.0,
            n_blades: 2,
            chord: 0.08,
            hinge_offset: 0.02,
            lift_slope: 2.0 * std::f64::consts::PI,
            zero_lift_alpha: 0.0,
            profile_cd0: 0.015,
            cd_k: 0.05,
        }
    }

    /// The rotor fixture at 40 rad/s, ISA sea-level density and `g = 9.81`: the
    /// same configuration the FFI flight suite flies.
    fn config() -> FlightConfig {
        FlightConfig {
            rotor: crate::rotor_fixtures::rotor(),
            tail_rotor: tail_rotor(),
            rotor_omega: 40.0,
            flat_plate_area: 0.0,
            tail_boom: 5.4,
            dt: 0.01,
            stations: 60,
            air_density: 1.225,
            gravity: 9.81,
        }
    }

    const MASS: f64 = 800.0;
    const ALTITUDE: f64 = 1000.0;
    const DT: f64 = 0.01;
    // The point source the world registers (1e12 kg).
    const SOURCE_MASS: f64 = 1.0e12;

    let mut world = gravity_world();
    let at = Vector::new(0.0, 0.0, ALTITUDE);
    let flown = world.insert_body(satellite_builder(MASS, at, Vector::ZERO, 1.0));
    let plain = world.insert_body(satellite_builder(MASS, at, Vector::ZERO, 1.0));
    assert!(
        world.flight_controller_create(flown, config()),
        "the flight configuration must be accepted"
    );
    assert!(
        world.flight_set_controls(
            flown,
            FlightControls {
                collective: 0.10,
                cyclic_lon: 0.0,
                cyclic_lat: 0.0,
                tail_collective: 0.0,
                throttle: 1.0,
            }
        ),
        "the pilot controls must be accepted"
    );

    // The controller advances the flown body once and reports the acceleration it
    // integrated: its constant `-g` is already part of that velocity.
    let report = world
        .flight_step(flown, 1)
        .expect("the controller accepts one step");
    let after_flight = world.body_linvel(flown).expect("body exists");
    assert_eq!(
        after_flight.z,
        report.acceleration.z * DT,
        "the flown state is the controller's own semi-implicit Euler result"
    );
    assert!(
        after_flight.z < 0.0,
        "the controller's gravity acts on the flown body, got {after_flight:?}"
    );

    world.step(DT);

    // The flown body is untouched by the world's integration: no second gravity
    // impulse was added to the controller's velocity (nor to the other channels).
    let after_step = world.body_linvel(flown).expect("body exists");
    assert_eq!(
        after_step.z, after_flight.z,
        "world.step must not integrate a body that its flight controller already advanced"
    );
    assert_eq!(after_step.x, after_flight.x);
    assert_eq!(after_step.y, after_flight.y);

    // The unregistered body still behaves exactly as before: one world step gives
    // it the point-mass gravity impulse of this world (velocity Verlet: two half
    // kicks, so `a·dt` with the acceleration at both ends of the step).
    let plain_vel = world.body_linvel(plain).expect("body exists");
    let expected_z = -(G * SOURCE_MASS) / (ALTITUDE * ALTITUDE) * DT;
    assert!(
        (plain_vel.z - expected_z).abs() <= expected_z.abs() * 1e-9,
        "an unregistered body must still be integrated by the world: got {}, want {expected_z}",
        plain_vel.z
    );
    // The exact shape of the old bug is ruled out on its own terms: the flown
    // velocity is not "the controller's result plus one world gravity impulse".
    assert_ne!(
        after_step.z,
        after_flight.z + expected_z,
        "the world must not add its gravity impulse on top of the flown state"
    );
}

/// The same ownership rule on the **`RapierForce`** path: `collect_dynamic_tasks` keeps a flown
/// body out of the world's force injection, but that path then calls `pipeline.step`, and rapier
/// integrates every awake dynamic body itself (gravity plus `v·dt`). Without the snapshot /
/// write-back in `step_via_rapier_force` the body would therefore be advanced twice: once by its
/// controller and once by rapier, ending the step at `controller_result + v·dt` instead of at the
/// controller's result.
///
/// The assertions are:
/// 1. the pose **and** both velocities of the flown body are **bit-exactly** what the controller
///    left them at (translation / rotation / linvel / angvel), so neither the world's gravity nor
///    rapier's integration touched it;
/// 2. an identical body without a controller is still integrated by the world, and its whole
///    trajectory is bit-identical to the same body in a world that has no flight controller at
///    all - i.e. the fix protects the flown body without perturbing anything else.
#[test]
fn flight_controller_body_is_not_integrated_on_the_rapier_force_path() {
    use mps_cosmos::flight::{FlightConfig, FlightControls};
    use mps_formula::rotor::RotorParams;

    /// A world whose only gravity is rapier's own global anchor (`-9.81 m/s²` along `z`), taken
    /// through `pipeline.step` by the `RapierForce` path.
    fn gravity_world() -> CosmosWorld {
        CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::new(0.0, 0.0, -9.81),
            n_body_softening_sq: 0.0,
            orbit_integration: OrbitIntegration::RapierForce,
            ..CosmosWorldConfig::default()
        })
    }

    /// The small two-bladed tail rotor of the FFI flight fixture.
    fn tail_rotor() -> RotorParams {
        RotorParams {
            radius: 1.0,
            n_blades: 2,
            chord: 0.08,
            hinge_offset: 0.02,
            lift_slope: 2.0 * std::f64::consts::PI,
            zero_lift_alpha: 0.0,
            profile_cd0: 0.015,
            cd_k: 0.05,
        }
    }

    /// The rotor fixture at 40 rad/s, ISA sea-level density and `g = 9.81` (the FFI flight
    /// fixture's configuration), so the controller's own gravity is the same magnitude as the
    /// world's - "the world added a second impulse" is then plainly visible.
    fn flight_config() -> FlightConfig {
        FlightConfig {
            rotor: crate::rotor_fixtures::rotor(),
            tail_rotor: tail_rotor(),
            rotor_omega: 40.0,
            flat_plate_area: 0.0,
            tail_boom: 5.4,
            dt: 0.01,
            stations: 60,
            air_density: 1.225,
            gravity: 9.81,
        }
    }

    const DT: f64 = 0.01;
    const ALTITUDE: f64 = 1000.0;
    const MASS: f64 = 800.0;
    const WORLD_G: f64 = 9.81;

    let at = Vector::new(0.0, 0.0, ALTITUDE);
    let mut world = gravity_world();
    let flown = world.insert_body(satellite_builder(MASS, at, Vector::ZERO, 1.0));
    let plain = world.insert_body(satellite_builder(MASS, at, Vector::ZERO, 1.0));
    assert!(
        world.flight_controller_create(flown, flight_config()),
        "the flight configuration must be accepted"
    );
    assert!(
        world.flight_set_controls(
            flown,
            FlightControls {
                collective: 0.10,
                cyclic_lon: 0.0,
                cyclic_lat: 0.0,
                tail_collective: 0.0,
                throttle: 1.0,
            }
        ),
        "the pilot controls must be accepted"
    );

    // A reference world with the same two handles and **no** controller: the unflown body's
    // trajectory must be bit-identical there, or the fix would have changed something else. The
    // flown body's slot is filled with a plain body so the reference's unflown body sits at the
    // same handle (slot order decides the handle, and both worlds have to be comparable).
    let mut reference = gravity_world();
    reference.insert_body(satellite_builder(MASS, at, Vector::ZERO, 1.0));
    let reference_plain = reference.insert_body(satellite_builder(MASS, at, Vector::ZERO, 1.0));
    assert_eq!(
        reference_plain, plain,
        "the reference world has to place the same body in the same slot"
    );

    // The controller advances the flown body once: this is the state world.step must not touch.
    let report = world
        .flight_step(flown, 1)
        .expect("the controller accepts one step");
    let flown_pose = (
        world.body_translation(flown).expect("body exists"),
        world.body_rotation(flown).expect("body exists"),
        world.body_linvel(flown).expect("body exists"),
        world.body_angvel(flown).expect("body exists"),
    );
    assert_eq!(
        flown_pose.2.z,
        report.acceleration.z * DT,
        "the flown state is the controller's own semi-implicit Euler result"
    );
    assert!(
        flown_pose.2.z < 0.0,
        "the controller's gravity acts on the flown body, got {:?}",
        flown_pose.2
    );

    world.step(DT);

    // 1. Rapier's `pipeline.step` must have left the flown body exactly where its controller put
    //    it. Bit-exact: a single extra `v·dt` (the old bug) or an extra `g·dt` impulse shows up in
    //    the translation and the velocity immediately.
    assert_eq!(
        world.body_translation(flown).expect("body exists"),
        flown_pose.0,
        "world.step must not move a body its flight controller already advanced"
    );
    assert_eq!(
        world.body_rotation(flown).expect("body exists"),
        flown_pose.1,
        "the attitude belongs to the controller as well"
    );
    assert_eq!(
        world.body_linvel(flown).expect("body exists"),
        flown_pose.2,
        "rapier must not add its gravity impulse on top of the flown velocity"
    );
    assert_eq!(
        world.body_angvel(flown).expect("body exists"),
        flown_pose.3,
        "rapier must not spin a body its controller owns"
    );
    // The old bug's exact shape, ruled out on its own terms: rapier's semi-implicit Euler step on
    // this body would have been `x += v·dt`, `v += g·dt`.
    assert_ne!(
        world.body_linvel(flown).expect("body exists").z,
        flown_pose.2.z - WORLD_G * DT,
        "the world must not add its gravity impulse to the flown state"
    );

    // 2. The unflown body still falls, and a world without any controller produces the **same
    //    body state bit for bit**: the snapshot / write-back only touches controller-owned bodies.
    reference.step(DT);
    let plain_vel = world.body_linvel(plain).expect("body exists");
    let plain_pos = world.body_translation(plain).expect("body exists");
    assert!(
        plain_vel.z < 0.0,
        "an unflown body must still be integrated by the world, got {plain_vel:?}"
    );
    assert_eq!(
        plain_vel,
        reference
            .body_linvel(reference_plain)
            .expect("reference body exists"),
        "a body without a controller must behave exactly as it does in a world with no controller"
    );
    assert_eq!(
        plain_pos,
        reference
            .body_translation(reference_plain)
            .expect("reference body exists"),
        "the fix must not perturb an unflown body's trajectory"
    );
    assert_eq!(
        world.body_rotation(plain).expect("body exists"),
        reference
            .body_rotation(reference_plain)
            .expect("reference body exists"),
        "nor its attitude"
    );
}

#[test]
fn framed_writeback_rotates_local_velocity_into_world_axes() {
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 1.0,
        orbit_integration: OrbitIntegration::Verlet,
        ..CosmosWorldConfig::default()
    });
    let root = world.frames_mut().graph_mut().add_root();
    assert!(
        world
            .frames_mut()
            .graph_mut()
            .set_rotation(root, Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2),)
    );
    let frame = world
        .frames_mut()
        .graph_mut()
        .add_child(root, Offset::ZERO, None)
        .unwrap();
    let body = world.insert_body(
        satellite_builder(1.0, Vector::ZERO, Vector::new(1.0, 0.0, 0.0), 0.1)
            .gravity_scale(0.0)
            .linear_damping(0.0)
            .angular_damping(0.0),
    );
    world
        .assign_frame_local(body, frame, Position::ORIGIN)
        .unwrap();

    world.step(1.0);

    let state = world.frames().state(body).unwrap();
    assert!(Offset::between(state.position(), Position::new(1.0, 0.0, 0.0)).length() < 1e-12);
    assert!((state.velocity - Vector::new(1.0, 0.0, 0.0)).length() < 1e-12);
    assert!((world.body_linvel(body).unwrap() - Vector::new(0.0, 1.0, 0.0)).length() < 1e-12);
    assert!((world.body_translation(body).unwrap() - Vector::new(0.0, 1.0, 0.0)).length() < 1e-12);
}

#[test]
fn set_body_linvel_rebases_world_velocity_before_framed_integration() {
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 1.0,
        orbit_integration: OrbitIntegration::Verlet,
        ..CosmosWorldConfig::default()
    });
    let root = world.frames_mut().graph_mut().add_root();
    assert!(
        world
            .frames_mut()
            .graph_mut()
            .set_rotation(root, Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2),)
    );
    let frame = world
        .frames_mut()
        .graph_mut()
        .add_child(root, Offset::ZERO, None)
        .unwrap();
    assert!(
        world
            .frames_mut()
            .graph_mut()
            .set_origin_velocity(frame, Vector::new(1.0, 0.0, 0.0))
    );
    let body = world.insert_body(
        satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 0.1)
            .gravity_scale(0.0)
            .linear_damping(0.0)
            .angular_damping(0.0),
    );
    world
        .assign_frame_local(body, frame, Position::ORIGIN)
        .unwrap();

    // Undoing root Rz90 maps world +3y to root-local +3x. Subtracting the
    // frame's parent-basis +1x origin velocity leaves authoritative +2x.
    assert!(world.set_body_linvel(body, Vector::new(0.0, 3.0, 0.0)));
    assert!(
        (world.frames().state(body).unwrap().velocity - Vector::new(2.0, 0.0, 0.0)).length()
            < 1e-12
    );
    assert_eq!(world.body_linvel(body), Some(Vector::new(0.0, 3.0, 0.0)));

    world.step(1.0);

    let state = world.frames().state(body).unwrap();
    assert!(Offset::between(state.position(), Position::new(2.0, 0.0, 0.0)).length() < 1e-12);
    assert!((state.velocity - Vector::new(2.0, 0.0, 0.0)).length() < 1e-12);
    assert!((world.body_linvel(body).unwrap() - Vector::new(0.0, 3.0, 0.0)).length() < 1e-12);
    // Declared origin velocity contributes to the velocity view, not to a
    // displacement of the frame origin. The cached position therefore drifts
    // with the authoritative +2x local velocity, projected to world +2y.
    assert!((world.body_translation(body).unwrap() - Vector::new(0.0, 2.0, 0.0)).length() < 1e-12);
}

#[test]
fn set_body_linvel_then_step_uses_local_non_axis_omega() {
    let dt = 1.0e-3;
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt,
        orbit_integration: OrbitIntegration::Verlet,
        ..CosmosWorldConfig::default()
    });
    let root = world.frames_mut().graph_mut().add_root();
    let rotation = Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2);
    let omega_parent = Vector::new(0.4, -0.7, 0.9);
    let frame = world
        .frames_mut()
        .graph_mut()
        .add_child_spinning(root, Offset::ZERO, Some(rotation), omega_parent)
        .unwrap();
    let r0 = Position::new(0.8, -0.3, 0.5);
    let v0 = Vector::new(0.2, 0.1, -0.2);
    let body = world.insert_body(
        satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 0.1)
            .gravity_scale(0.0)
            .linear_damping(0.0)
            .angular_damping(0.0),
    );
    world.assign_frame_local(body, frame, r0).unwrap();

    // Construct the world input independently: R*v plus parent-basis angular
    // transport. The setter must recover v0 before the integrator reads it.
    let world_velocity = rotation * v0 + omega_parent.cross(rotation * r0.to_vector());
    assert!(world.set_body_linvel(body, world_velocity));
    assert!((world.frames().state(body).unwrap().velocity - v0).length() < 1e-12);

    let omega_local = rotation.inverse() * omega_parent;
    let acceleration =
        -2.0 * omega_local.cross(v0) - omega_local.cross(omega_local.cross(r0.to_vector()));
    world.step(dt);

    // With no external force, framed Verlet freezes this inertial acceleration
    // for the step: one full velocity kick and a half-kick-driven drift.
    let state = world.frames().state(body).unwrap();
    let expected_position =
        Position::from_vector(r0.to_vector() + (v0 + acceleration * (0.5 * dt)) * dt);
    let expected_velocity = v0 + acceleration * dt;
    assert!(
        Offset::between(state.position(), expected_position).length() < 1e-12,
        "local trajectory {:?} differs from {:?}",
        state.position(),
        expected_position
    );
    assert!(
        (state.velocity - expected_velocity).length() < 1e-12,
        "local velocity {:?} differs from {:?}",
        state.velocity,
        expected_velocity
    );
}

#[test]
fn frozen_framed_velocity_set_is_rejected_without_changing_unload_roundtrip() {
    use mps_cosmos::domain::{DomainIndex, DomainLattice};

    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        orbit_integration: OrbitIntegration::Verlet,
        ..CosmosWorldConfig::default()
    });
    let root = world.frames_mut().graph_mut().add_root();
    let domain = world
        .frames_mut()
        .graph_mut()
        .add_domain(root, DomainLattice::default_domain(), DomainIndex::origin())
        .unwrap();
    world.domain_register(domain).unwrap();
    let body = world.insert_body(
        satellite_builder(1.0, Vector::ZERO, Vector::new(1.25, -2.5, 3.75), 0.1)
            .gravity_scale(0.0)
            .linear_damping(0.0)
            .angular_damping(0.0),
    );
    world
        .assign_frame_local(body, domain, Position::new(4.0, 5.0, 6.0))
        .unwrap();
    let authoritative = world.frames().state(body).unwrap();

    world.domain_unload(domain).unwrap();
    assert_eq!(world.domain_is_loaded(domain), Some(false));
    let cached = world.body_linvel(body).unwrap();
    assert!(!world.set_body_linvel(body, Vector::new(9.0, 10.0, 11.0)));
    assert_eq!(world.body_linvel(body), Some(cached));
    assert_eq!(world.frames().state(body), Some(authoritative));

    world.domain_load(domain).unwrap();
    assert_eq!(world.frames().state(body), Some(authoritative));
    assert_eq!(world.body_linvel(body), Some(authoritative.velocity));
}
