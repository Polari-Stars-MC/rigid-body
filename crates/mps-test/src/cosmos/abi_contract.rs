//! The **argument-landing** contract of the `mps-cosmos` C ABI.
//!
//! ## Why this file exists
//!
//! The physics depth of `mps-cosmos` is already well covered -- `hohmann_transfer_validation`
//! checks delta-v against the textbook closed-form solution, `convergence` runs 100k steps to check specific-energy conservation, and `drift_matrix`
//! compares Verlet with Yoshida4Kahan. **What is missing is not physics, it is the ABI surface**.
//!
//! A symbol-by-symbol scan of the 42 entry points in `cosmos.h` found 22 that `mps-test` never mentions once.
//!
//! ## What this file tests
//!
//! 1. **Mechanical equivalence**: `step_n(dt, n)` must agree with `n` calls to `step(dt)`
//! 2. **Value landing**: `cosmos_body_mass` must return the mass given at insertion
//! 3. **Three arguments are bypassed** (see below; this pins the known design)
//! 4. **Lifetime**: `cosmos_builder_destroy` can safely destroy a builder that was never inserted
//!
//! ## One API trap that must be pinned
//!
//! The header comment of `integrator.rs` states:
//!
//! > Orbital integration (this module): position/linear velocity are advanced by explicit Verlet, **bypassing the rapier force laws**.
//! > rapier `step`: only runs collision detection, constraint solving and pose/angular-velocity integration. To that end bodies get
//! > `gravity_scale=0` and no `user_force` is injected; this module **writes the results back directly** around step.
//! > `translation`/`linvel`。
//!
//! The consequence is that three builder arguments have no effect on **dynamic bodies taken over by the orbital integrator**:
//!
//! | Entry point | Why it has no effect |
//! | --- | --- |
//! | `cosmos_builder_set_gravity_scale` | gravity comes from the n-body Verlet path, which ignores the rapier scale |
//! | `cosmos_builder_set_linear_damping` | rapier `step` applies damping, which the `linvel` written back by the integrator immediately overwrites |
//! | `cosmos_builder_lock_translations` | a rapier solver constraint, bypassed because the integrator writes `translation` directly |
//!
//! All three have valid signatures, return success and really push the value into the builder -- **yet they do nothing for orbital bodies**.
//! The tests below **pin this status quo**; they do not endorse it. If this division of labour is changed later, the tests will speak up and
//! remind you to update them in step.
//!
//! ## What is not tested
//!
//! The 8 `cosmos_world_radio_*` entry points of the radio subsystem are **not in this file**. It is a whole
//! subsystem (`radio.rs` 747 lines + `mps-test/cosmos/radio.rs` 657 lines) and its tests go through the internal
//! API rather than the C ABI. Covering the ABI layer needs a separate round; **this is honestly recorded as uncovered**.

use mps_cosmos::CosmosWorld;
use mps_cosmos::ffi::{
    cosmos_body_mass, cosmos_body_translation_out, cosmos_builder_destroy,
    cosmos_builder_lock_translations, cosmos_builder_set_gravity_scale,
    cosmos_builder_set_linear_damping, cosmos_fixed_body_builder, cosmos_satellite_builder,
    cosmos_world_create, cosmos_world_destroy, cosmos_world_insert_body,
    cosmos_world_insert_body_as_gravity_source, cosmos_world_step, cosmos_world_step_n,
};
use mps_formula::ffi::Vec3;

/// Solar mass (kg), used as the gravity source.
const CENTRAL_MASS: f64 = 1.989e30;

fn make_world() -> *mut CosmosWorld {
    let w = cosmos_world_create(0.01, 4, 1, 1, 1, 1.0e6);
    assert!(!w.is_null(), "cosmos_world_create returned null");
    w
}

/// Place a fixed point mass at the origin as the gravity source.
fn add_central(world: *mut CosmosWorld) -> u64 {
    let b = cosmos_fixed_body_builder(0.0, 0.0, 0.0);
    assert!(!b.is_null());
    let id = cosmos_world_insert_body_as_gravity_source(world, b, CENTRAL_MASS);
    assert_ne!(id, 0, "gravity source insertion failed");
    id
}

/// Insert a satellite body with the default parameters and return its handle.
fn add_satellite(
    world: *mut CosmosWorld,
    mass: f64,
    px: f64,
    py: f64,
    pz: f64,
    vx: f64,
    vy: f64,
    vz: f64,
) -> u64 {
    let b = cosmos_satellite_builder(mass, px, py, pz, vx, vy, vz, 1.0);
    assert!(!b.is_null(), "satellite_builder returned null");
    let id = cosmos_world_insert_body(world, b);
    assert_ne!(id, 0, "satellite insertion failed");
    id
}

fn translation(world: *mut CosmosWorld, body: u64) -> (f64, f64, f64) {
    let mut out = Vec3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };
    assert_eq!(cosmos_body_translation_out(world, body, &mut out), 1);
    (out.x, out.y, out.z)
}

fn dist(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    let dx = a.0 - b.0;
    let dy = a.1 - b.1;
    let dz = a.2 - b.2;
    (dx * dx + dy * dy + dz * dz).sqrt()
}

// -- 1. step_n must equal repeated step ---------------------------------

/// The result of `cosmos_world_step_n(w, dt, n)` must equal `n` calls to `cosmos_world_step(w, dt)`.
///
/// Mechanical equivalence. It catches: one step too few or too many, `dt` mistaken for the total duration, and the batch path using a different integrator.
#[test]
fn step_n_matches_repeated_step() {
    let dt = 0.01;
    const N: u32 = 20;

    let wa = make_world();
    add_central(wa);
    let ba = add_satellite(wa, 1000.0, 1.0e7, 0.0, 0.0, 0.0, 7000.0, 0.0);

    let wb = make_world();
    add_central(wb);
    let bb = add_satellite(wb, 1000.0, 1.0e7, 0.0, 0.0, 0.0, 7000.0, 0.0);

    let rc = cosmos_world_step_n(wa, dt, N);
    assert!(rc >= 0, "step_n returned a negative value {rc}");
    for _ in 0..N {
        let rc = cosmos_world_step(wb, dt);
        assert!(rc >= 0, "step returned a negative value {rc}");
    }

    let pa = translation(wa, ba);
    let pb = translation(wb, bb);

    // It must really have moved, otherwise the equivalence is trivial.
    assert!(
        dist(pa, (1.0e7, 0.0, 0.0)) > 1.0,
        "the satellite barely moved after 20 steps, so the equivalence assertion is meaningless: {pa:?}"
    );
    assert!(
        dist(pa, pb) < 1e-6,
        "step_n and repeated step disagree: {pa:?} vs {pb:?} (difference {})",
        dist(pa, pb)
    );

    cosmos_world_destroy(wa);
    cosmos_world_destroy(wb);
}

// -- 2. The mass must land -----------------------------------------------

/// `cosmos_body_mass` must return the mass given at insertion.
#[test]
fn body_mass_reflects_the_inserted_mass() {
    let world = make_world();
    add_central(world);
    let sat = add_satellite(world, 1234.5, 1.0e7, 0.0, 0.0, 0.0, 7000.0, 0.0);

    let m = cosmos_body_mass(world, sat);
    assert!(
        (m - 1234.5).abs() < 1e-6,
        "inserted 1234.5 kg, read back {m}"
    );

    cosmos_world_destroy(world);
}

// -- 3. The three setters have no effect on orbital bodies (pins the documented design) ------

/// `gravity_scale = 0` must **not** switch off the n-body gravity acting on an orbital body.
///
/// It pins the `integrator.rs` design: gravity runs on an independent Verlet path that ignores the rapier scale.
///
/// Central mass `1.989e30`, distance `1e7 m` -> `a ~ 1.33e6 m/s^2`, so after `0.5 s` it should have fallen
/// about `1.7e5 m`.
#[test]
fn gravity_scale_does_not_stop_orbital_gravity() {
    let dt = 0.01;
    let world = make_world();
    add_central(world);

    let b = cosmos_satellite_builder(1000.0, 1.0e7, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    assert!(!b.is_null());
    cosmos_builder_set_gravity_scale(b, 0.0);
    let sat = cosmos_world_insert_body(world, b);
    assert_ne!(sat, 0);

    let p0 = translation(world, sat);
    for _ in 0..50 {
        cosmos_world_step(world, dt);
    }
    let moved = dist(p0, translation(world, sat));

    assert!(
        moved > 1.0e4,
        "the gravity on an orbital body must not be switched off by gravity_scale (the integrator.rs design); measured movement only {moved:.1} m; if this division of labour changes, update this line and "
    );

    cosmos_world_destroy(world);
}

/// `lock_translations` must **not** freeze a dynamic body taken over by the orbital integrator.
#[test]
fn lock_translations_does_not_freeze_an_orbital_body() {
    let dt = 0.01;
    let world = make_world();
    add_central(world);

    let b = cosmos_satellite_builder(1000.0, 1.0e7, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    assert!(!b.is_null());
    cosmos_builder_lock_translations(b);
    let sat = cosmos_world_insert_body(world, b);
    assert_ne!(sat, 0);

    let p0 = translation(world, sat);
    for _ in 0..50 {
        cosmos_world_step(world, dt);
    }
    let moved = dist(p0, translation(world, sat));

    assert!(
        moved > 1.0e4,
        "an orbital body must not be frozen by lock_translations (the integrator writes translation directly); measured movement only {moved:.1} m; if the division changes, update this line and "
    );

    cosmos_world_destroy(world);
}

/// `linear_damping` must **not** slow down a dynamic body taken over by the orbital integrator.
///
/// Damping is applied by rapier `step`, but the integrator then overwrites `linvel` with the Verlet result.
#[test]
fn linear_damping_does_not_slow_an_orbital_body() {
    let dt = 0.01;
    let world = make_world();
    // No gravity source is added: the only possible source of velocity change is damping.
    let b = cosmos_satellite_builder(1000.0, 0.0, 0.0, 0.0, 100.0, 0.0, 0.0, 1.0);
    assert!(!b.is_null());
    cosmos_builder_set_linear_damping(b, 50.0); // huge damping, 0.02 s time constant
    let sat = cosmos_world_insert_body(world, b);
    assert_ne!(sat, 0);

    let p0 = translation(world, sat);
    for _ in 0..50 {
        cosmos_world_step(world, dt);
    }
    let travelled = dist(p0, translation(world, sat));
    let undamped = 100.0 * 50.0 * dt; // 50 m

    assert!(
        travelled > undamped * 0.9,
        "the linear_damping of an orbital body is bypassed (expected a full {undamped} m of travel), measured {travelled:.3} m; if the division changes, update this line and "
    );

    cosmos_world_destroy(world);
}

// -- 4. builder_destroy must safely destroy an unused builder -----------------

/// Create a builder but **do not insert** it into the world, then destroy it -- it must not crash.
///
/// In the normal flow `world_insert_*` consumes the builder via `Box::from_raw`; `builder_destroy`
/// is only for the "created it and then did not want it" path. Both builder construction paths are covered once.
#[test]
fn builder_destroy_accepts_an_unused_builder() {
    let b = cosmos_satellite_builder(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    assert!(!b.is_null());
    cosmos_builder_destroy(b);

    let f = cosmos_fixed_body_builder(1.0, 2.0, 3.0);
    assert!(!f.is_null());
    cosmos_builder_destroy(f);
}
