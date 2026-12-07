//! JNI surface: the launching pad a Java host can stand on.
//!
//! `cosmos/rocket.rs` flies the three-stage ascent through the Rust API. This file
//! proves the **same wiring is reachable from Java**: create the world, register
//! Earth as a J2 gravity source, set it as the central body, switch atmospheric drag
//! on, create the shared arena, push one `AddForce` command through the mapped ring,
//! step once and read the state back - all through the published JNI entries, with no
//! extra per-body round trip in between.
//!
//! Three things are pinned here, and each of them is a rule the ascent depends on:
//!
//! 1. **Thrust really is `F/m`.** One `AddForce` command must change the velocity by
//!    exactly `F*dt/m`. The engine's other force (celestial gravity) is identical in
//!    both runs, so the twin-world difference is the thrust increment alone.
//! 2. **Mass cannot change.** `cosmosBodyMass` must still report the mass the body
//!    was built with after the burn - the reason staging is modelled as one world per
//!    stage instead of an in-place mass update.
//! 3. **The drag switch is a real switch.** Two otherwise identical worlds in a low
//!    circular orbit, one with `enable_drag = 1` and a large frontal area, must drift
//!    apart measurably: the atmosphere is genuine, not a flag that is stored and
//!    ignored.
//!
//! The `test_env()` / `class()` pair follows `jni_cosmos_houyi.rs`: the entries never
//! touch the `JNIEnv` or the class of these tests, so a dangling non-null `JNIEnv`
//! and a null `jclass` are enough to call them exactly as the JVM would.

use mps_cosmos::arena::{
    MPS_COSMOS_CMD_HOST_PROTOCOL_SHIFT, MPS_COSMOS_CMD_OFF_ARG0, MPS_COSMOS_CMD_OFF_BODY,
    MPS_COSMOS_CMD_OFF_TYPE, MPS_COSMOS_CMD_PROTOCOL_VERSION, OFF_CMD_RING, OFF_CMD_WRITE,
    OFF_FLAGS,
};

/// Earth's built-in celestial id (`0 = Sun .. 9 = Neptune`).
const EARTH_ID: i32 = 3;

/// Spherical-harmonic degree requested for Earth's gravity source.
const MAX_SH_DEGREE: i32 = 2;

/// Integration step (s). Small enough that each step is a single substep.
const DT: f64 = 1.0;

/// Body mass used by both worlds (kg).
const MASS: f64 = 1_000.0;

/// `CommandType::AddForce`.
const ADD_FORCE: u32 = 0;

/// Earth's equatorial radius (m) - the altitude datum the engine uses.
const R_EARTH: f64 = 6_378_136.3;

/// Earth's gravitational parameter (m^3/s^2).
const MU: f64 = 3.986_004_414_7e14;

fn test_env() -> ljni::JNIEnv<'static> {
    unsafe { ljni::JNIEnv::from_raw(std::ptr::NonNull::dangling().as_ptr()).unwrap() }
}

fn class() -> ljni::sys::jclass {
    std::ptr::null_mut()
}

/// One world built entirely through the JNI surface, plus its arena address.
struct JniLauncher {
    world: i64,
    body: i64,
    arena_address: u64,
    arena_size: u64,
}

impl JniLauncher {
    /// Build a world with Earth registered as a J2 gravity source and as the central
    /// body, one body of [`MASS`] kg in the given state, and the arena created.
    fn build(position: [f64; 3], velocity: [f64; 3], cd: f64, area: f64, drag: bool) -> Self {
        // dt, solver iterations, CCD substeps, orbit integration (2 = Yoshida4),
        // Verlet substeps, n-body softening.
        let world = mps::cosmosWorldCreate(test_env(), class(), DT, 1, 0, 2, 1, 0.0);
        assert_ne!(world, 0, "cosmosWorldCreate failed");

        let source =
            mps::cosmosWorldAddCelestial(test_env(), class(), world, EARTH_ID, MAX_SH_DEGREE);
        assert!(
            source >= 0,
            "cosmosWorldAddCelestial(Earth) must register a source, got {source}"
        );
        assert_ne!(
            mps::cosmosWorldSetCentralBody(test_env(), class(), world, EARTH_ID),
            0,
            "cosmosWorldSetCentralBody(Earth) failed"
        );

        let builder = mps::cosmosSatelliteBuilder(
            test_env(),
            class(),
            MASS,
            position[0],
            position[1],
            position[2],
            velocity[0],
            velocity[1],
            velocity[2],
            5.0,
        );
        let body = mps::cosmosWorldInsertBody(test_env(), class(), world, builder);
        assert!(body > 0, "cosmosWorldInsertBody failed");

        assert_ne!(
            mps::cosmosWorldSetPerturbation(
                test_env(),
                class(),
                world,
                body,
                cd,
                area,
                i32::from(drag),
                1.3,
                0.0,
                0,
            ),
            0,
            "cosmosWorldSetPerturbation failed"
        );

        let mut address: u64 = 0;
        let mut size: u64 = 0;
        assert_eq!(
            mps::cosmosWorldCreateSharedArena(
                test_env(),
                class(),
                world,
                16,
                16,
                (&raw mut address) as i64,
                (&raw mut size) as i64,
            ),
            1,
            "cosmosWorldCreateSharedArena failed"
        );
        assert_ne!(address, 0, "the arena must have a base address");
        assert!(size > 128, "the arena must be larger than its header");

        Self {
            world,
            body,
            arena_address: address,
            arena_size: size,
        }
    }

    /// Step `n` times, asserting every step reports the full `dt` in milliseconds.
    fn advance(&self, n: u32) {
        let expected = (DT * 1000.0) as i32;
        for _ in 0..n {
            let r = mps::cosmosWorldStep(test_env(), class(), self.world, DT);
            assert_eq!(
                r, expected,
                "a {DT} s step must report {expected} ms, got {r}"
            );
        }
    }

    fn velocity(&self) -> [f64; 3] {
        let mut out = [f64::NAN; 3];
        assert_ne!(
            mps::cosmosBodyLinvelOut(
                test_env(),
                class(),
                self.world,
                self.body,
                out.as_mut_ptr() as i64,
            ),
            0,
            "cosmosBodyLinvelOut failed"
        );
        out
    }

    fn position(&self) -> [f64; 3] {
        let mut out = [f64::NAN; 3];
        assert_ne!(
            mps::cosmosBodyTranslationOut(
                test_env(),
                class(),
                self.world,
                self.body,
                out.as_mut_ptr() as i64,
            ),
            0,
            "cosmosBodyTranslationOut failed"
        );
        out
    }

    fn mass(&self) -> f64 {
        mps::cosmosBodyMass(test_env(), class(), self.world, self.body)
    }

    /// Write one `AddForce` command into the mapped arena command ring, exactly as a
    /// Java host writes it into its `ByteBuffer`: declare the command-protocol
    /// version once in the header `flags` word, fill the slot, publish with
    /// `cmd_write`.
    fn push_add_force(&self, force: [f64; 3]) {
        let base = self.arena_address as *mut u8;
        unsafe {
            // The command ring base is written into the header when the arena is made.
            let ring = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
            (base.add(OFF_FLAGS) as *mut u32).write_unaligned(
                MPS_COSMOS_CMD_PROTOCOL_VERSION << MPS_COSMOS_CMD_HOST_PROTOCOL_SHIFT,
            );
            let slot = base.add(ring);
            (slot.add(MPS_COSMOS_CMD_OFF_TYPE as usize) as *mut u32).write_unaligned(ADD_FORCE);
            (slot.add(MPS_COSMOS_CMD_OFF_BODY as usize) as *mut u32).write_unaligned(0);
            let args = slot.add(MPS_COSMOS_CMD_OFF_ARG0 as usize) as *mut f64;
            args.write_unaligned(force[0]);
            args.add(1).write_unaligned(force[1]);
            args.add(2).write_unaligned(force[2]);
            (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(1);
        }
    }

    fn destroy(self) {
        mps::cosmosWorldDestroySharedArena(test_env(), class(), self.world);
        mps::cosmosWorldDestroy(test_env(), class(), self.world);
    }
}

fn norm(a: [f64; 3]) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// A state in a 200 km circular equatorial orbit, heading east.
fn low_orbit_state() -> ([f64; 3], [f64; 3]) {
    let r = R_EARTH + 200_000.0;
    let speed = (MU / r).sqrt();
    ([r, 0.0, 0.0], [0.0, speed, 0.0])
}

/// One `AddForce` command through the JNI arena becomes exactly `F*dt/m` of velocity,
/// and the body's mass is still the mass it was built with.
#[test]
fn jni_add_force_command_delivers_the_expected_velocity_increment() {
    let (position, velocity) = low_orbit_state();
    // A modest push so the thrust increment is easy to read against gravity.
    let thrust = [0.0, 1_000.0, 0.0];

    let driven = JniLauncher::build(position, velocity, 2.2, 10.0, false);
    let reference = JniLauncher::build(position, velocity, 2.2, 10.0, false);

    // The mass is a build-time property: no command in this file can change it.
    assert_eq!(driven.mass(), MASS, "cosmosBodyMass reports the built mass");

    // A second world is independently wired (each owns its own arena).
    assert_eq!(
        reference.arena_size, driven.arena_size,
        "same arena capacity"
    );
    assert_ne!(
        reference.arena_address, driven.arena_address,
        "each world maps its own arena"
    );

    driven.push_add_force(thrust);
    driven.advance(1);
    reference.advance(1);

    let measured = sub(driven.velocity(), reference.velocity());
    let expected = norm(thrust) * DT / MASS;
    let relative = (norm(measured) / expected - 1.0).abs();
    println!(
        "one AddForce: F = {} N for {DT} s on {MASS} kg -> dv = {:.12e} m/s expected, \
         {:.12e} m/s measured ({:.3e} relative), increment {:?}",
        norm(thrust),
        expected,
        norm(measured),
        relative,
        measured
    );
    assert!(
        relative < 1e-9,
        "the thrust increment must be F*dt/m: expected {expected:.12e}, measured {:.12e}",
        norm(measured)
    );
    // The push was along +y and gravity is radial: the increment's y component is the
    // thrust, and nothing leaked into x/z.
    assert!(
        (measured[1] / expected - 1.0).abs() < 1e-9,
        "the increment must lie along the commanded axis: {measured:?}"
    );
    assert!(
        measured[0].abs() < 1e-9 * expected && measured[2].abs() < 1e-9 * expected,
        "a +y thrust must not produce x/z velocity: {measured:?}"
    );

    // Mass is unchanged after the step as well: the arena carries force, never mass.
    assert_eq!(driven.mass(), MASS, "mass after the burn");

    // The arena drained the command: the ring is empty again after the step.
    let cmd_write = unsafe {
        ((driven.arena_address as *mut u8).add(OFF_CMD_WRITE) as *const u32).read_unaligned()
    };
    assert_eq!(cmd_write, 0, "the drained command ring must be empty");

    driven.destroy();
    reference.destroy();
}

/// The drag switch is not decoration: with a large frontal area, a low circular orbit
/// bleeds speed measurably faster with drag on than with it off.
#[test]
fn jni_drag_switch_changes_the_trajectory() {
    let (position, velocity) = low_orbit_state();
    let steps = 60;
    // A big cross-section so the thin upper atmosphere still produces a visible
    // deceleration within a minute; m/(Cd*A) = 0.45 kg/m^2 is a balloon-class ratio.
    let area = 1_000.0;

    let dragging = JniLauncher::build(position, velocity, 2.2, area, true);
    let frictionless = JniLauncher::build(position, velocity, 2.2, area, false);

    dragging.advance(steps);
    frictionless.advance(steps);

    let v_drag = norm(dragging.velocity());
    let v_clean = norm(frictionless.velocity());
    let r_drag = norm(dragging.position());
    let r_clean = norm(frictionless.position());
    println!(
        "drag on/off over {} s in a 200 km circular orbit: |v| {:.6} vs {:.6} m/s \
         (delta {:.6} m/s), |r| {:.3} vs {:.3} m",
        steps as f64 * DT,
        v_drag,
        v_clean,
        v_clean - v_drag,
        r_drag,
        r_clean
    );

    assert!(
        v_clean - v_drag > 0.05,
        "drag must remove measurable speed from a low orbit: clean {v_clean:.6} m/s vs \
         dragging {v_drag:.6} m/s (delta {:.6} m/s)",
        v_clean - v_drag
    );
    assert!(
        v_drag < v_clean,
        "drag can only slow the body down: {v_drag:.6} m/s vs {v_clean:.6} m/s"
    );
    assert!(
        r_drag < r_clean,
        "drag must also cost altitude: {r_drag:.3} m vs {r_clean:.3} m"
    );

    // Both worlds were given the atmosphere of the same Earth: the difference is the
    // switch, not a different central body.
    assert_eq!(dragging.mass(), frictionless.mass(), "identical bodies");

    dragging.destroy();
    frictionless.destroy();
}
