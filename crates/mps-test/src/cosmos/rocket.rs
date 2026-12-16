//! Three-stage rocket ascent to a 200 km orbit, flown on the real `mps-cosmos` engine.
//!
//! A Saturn-V class three-stage launcher lifts off from the equator heading east,
//! flies a gravity turn and inserts a 100 t payload into a ~200 km orbit. The point
//! of the test is not the flight dynamics for its own sake: it is the **Δv ledger**,
//! i.e. the numbers a README table can quote, produced by the engine a Java host
//! actually runs (one `AddForce` command per step through the shared-memory arena,
//! Earth registered as a J2 gravity source, atmospheric drag on).
//!
//! # Vehicle
//!
//! | stage | dry mass | propellant | thrust | Isp |
//! |---|---|---|---|---|
//! | 1 (S-IC-like) | 130 000 kg | 2 150 000 kg | 34 500 000 N | 263 s |
//! | 2 (S-II-like) | 40 000 kg | 450 000 kg | 5 000 000 N | 421 s |
//! | 3 (S-IVB-like) | 12 000 kg | 105 000 kg | 1 000 000 N | 421 s |
//! | payload | 100 000 kg | — | — | — |
//!
//! Liftoff mass 2 987 000 kg, liftoff TWR 1.1778. Earth is the built-in celestial
//! id 3 (`CelestialBodyId::Earth`) with `mu = 3.986_004_414_7e14 m³/s²` and
//! `Re = 6_378_136.3 m` (the *equatorial* radius, which is also the altitude datum
//! the engine's atmosphere uses), and a sidereal surface speed `omega*Re =
//! 465.101034 m/s`. Initial state: `p = (Re, 0, 0)`, `v = (0, omega*Re, 0)`.
//!
//! # ABI constraints this design works around
//!
//! 1. **Mass is a build-time property.** There is no runtime mass setter and no
//!    "remove body" entry in the published ABI, so a stage separation cannot be
//!    expressed inside a running world.
//! 2. **Staging is therefore new world + state transfer**, the pattern
//!    `jni/jni_cosmos_houyi.rs` established: read the state, build a world whose
//!    single body has the next stage's mass, insert the state unchanged, continue.
//!    Three stages means three worlds.
//! 3. **Thrust only exists through the arena command ring.** `CommandType::AddForce`
//!    (= 0) with `a0..a2` as the force vector is the only channel, so [`burn`]
//!    writes one command per step, stamps the host protocol version into the header
//!    `flags` word and steps.
//!
//! # The constant-mass trick, and the drag bias it causes
//!
//! A stage burns propellant, but the body's mass in the engine is frozen at the
//! stage's liftoff mass `m0`. Injecting the raw `thrust` would therefore give the
//! wrong acceleration `T/m0` instead of `T/m(t)`. Instead [`burn`] injects
//!
//! ```text
//! F(t) = thrust * m0 / m(t),        m(t) = m0 - mdot*t,   mdot = thrust / (Isp*g0)
//! ```
//!
//! so the **thrust acceleration is exactly** `T/m(t)` and the delivered Δv over a
//! stage equals its Tsiolkovsky ideal Δv (up to the midpoint-quadrature bias, below
//! 1e-5 relative). Engine drag, however, still divides by the *constant* `m0`, so a
//! drag force computed for the real propellant-starved mass `m(t)` is applied as
//! `F_drag/m0` rather than `F_drag/m(t)`: **the drag deceleration the trajectory
//! feels is only `m(t)/m0` of the true one** — 837 t / 2 987 t = 0.280 at S-IC
//! burnout and 257 t / 707 t = 0.363 at S-II burnout, i.e. the real drag loss is up
//! to 3.6x what the ascent pays, and largest exactly where aerodynamic forces still
//! matter. That bias is a *fraction of a loss that is itself small*: the whole drag
//! loss of this ascent is 15.3 m/s, so a factor-3.6 understatement is worth ~55 m/s
//! and sits well inside the ledger tolerances below. The drag loss the test prints is
//! the engine's own force (`perturbation::atmospheric_drag_force`, the exact function
//! the stepper calls, with the same constant `m0`), so what it reports is what the
//! trajectory actually felt — not an idealised value.
//!
//! # Atmosphere fidelity (state it loudly, do not fake it)
//!
//! The built-in Earth row carries `surface_density = 1.225 kg/m³` and
//! `scale_height = 8 500 m`. Those two numbers are now the *anchor and the fallback*
//! rather than the whole model: the engine's terrestrial path
//! (`perturbation::atmosphere_density_at_model`) resolves Earth to the **US Standard
//! Atmosphere 1976** (`mps_formula::spaceflight::standard_atmosphere_density`,
//! scaled by `surface_density/1.225`, which is 1.0 for this row), and keeps the
//! single exponential `1.225*exp(-h/8500)` only for non-terrestrial bodies. The
//! change is what makes the numbers below physical: the exponential was **3.3x too
//! thick at 50 km** (3.42e-3 vs 1.03e-3 kg/m³) and **17x too thick at 100 km**
//! (9.52e-6 vs 5.60e-7 kg/m³) - i.e. it exaggerated max-Q and then died: 7.4e-11
//! kg/m³ at 200 km against the standard's 2.54e-10, so orbital drag was
//! unrepresentable in *both* directions. With US76 the ascent's drag loss fell from
//! 18.3 to 15.3 m/s (the exponential was fatter above 20 km but *thinner* below
//! 15 km, where the vehicle is at max-Q, so the two nearly cancel in the integral —
//! the honest statement is "the profile changed a lot, the integrated loss less
//! so"). The atmosphere is really there and really acting: the test asserts a
//! positive drag loss, the ledger test pins `surface_density`/`scale_height`, and
//! `jni/jni_rocket.rs` proves the drag switch changes a trajectory.
//!
//! Both perturbation paths the engine has must see that same density: the explicit
//! integrator (which flies this ascent) calls it from `integrator.rs`, the
//! `RapierForce` injection path from `world.rs`, and
//! `cosmos::perturbation::both_integration_paths_see_the_same_drag_density` fails if
//! one is switched without the other.
//!
//! # Guidance
//!
//! [`pitch_angle`] is the thrust **elevation above the local horizon** as a
//! piecewise-linear table in time (a launch-vehicle pitch program, see
//! `PITCH_PROGRAM`): vertical for the first 10 s, a fast pitch-over to 31.6° by
//! S-IC burnout, then a slow flattening (19.6° at 599 s, 3.5° at 1 134 s) that
//! follows the gravity turn's natural curve. Stage 3 is closed loop: it burns until
//! the osculating apogee, from `mps_formula::spaceflight::kepler::state_to_elements`,
//! reaches 300 km while the insertion perigee clears 170 km.
//!
//! **Deviation from the briefing, and why (measured, not assumed).** The briefing
//! asked for the pitch-over to *reach 85-90° from vertical by the end of stage 1 and
//! hold that angle for stages 2 and 3*. That flight profile cannot reach orbit with
//! this vehicle, and the numbers say so: reached by S-IC burnout it leaves the stack
//! at 35-40 km and ~2.7 km/s, where the gravity deficit is 9.5-1.1 = ~8.4 m/s² while
//! a thrust direction 87° from vertical supplies only `a_T*cos(87°) = 0.09*a_T` ≈
//! 3 m/s² of it during stage 2 (`T/W = 0.72` at S-II ignition). The stack sinks back
//! into the atmosphere and the run degenerates into a re-entry: with the 85/87/90°
//! variants of the same table, stage 2 ends between -100 km and +60 km altitude, and
//! the drag term (which then fights a denser atmosphere at hypersonic speed) runs
//! into the km/s. A thrust direction that flattens to 78.4° from vertical at insertion
//! (11.6° elevation) is what a launcher of this thrust-to-weight actually flies, so
//! that is what the table encodes. The pitch program is a documented constant, not a
//! per-run fudge: those four breakpoints are the whole guidance, and the test pins the
//! resulting bounded orbit, 170 km perigee floor, and Δv ledger.
//!
//! # What the ascent measures (the numbers the README quotes)
//!
//! Measured with the US Standard Atmosphere 1976 on Earth (the exponential figure
//! in brackets is what the same code produced before the model upgrade, for the
//! re-baselining diff):
//!
//! ```text
//! mdot      13376.505455 / 1211.064386 / 242.212877 kg/s (unchanged: T/(Isp*g0))
//! full burn   160.729572 /  371.573969 / 433.502963 s   (unchanged: propellant/mdot)
//!
//! S-IC   burns 160.730 s, delivers 3281.189 m/s, gravity loss 494.454, drag 15.285
//! S-II   burns 371.574 s, delivers 4177.955 m/s, gravity loss 400.022, drag  0.176
//! S-IVB  burns 336.000 s, delivers 1940.716 m/s, gravity loss  -11.809, drag  0.000
//!        (exponential era: 496.268 / 407.862 / -1.517 gravity, 17.668 / 0.658 / 0.000 drag,
//!         S-IVB 332.500 s and 1914.989 m/s)
//! cutoff at t = 868.304 s, 173.961 km: 7836.479 m/s against 7799.715 m/s circular (+0.471 %)
//! orbit 171.678 x 301.249 km, e = 0.009794, a = 6614.600 km
//! ledger: ideal 10189.800 >= delivered 9399.860 >= required 8269.506
//!         (7371.378 speed + 882.667 gravity + 15.461 drag), steering shortfall 1130.353
//! coast: one revolution of 5353.852 s, |h| drift 5.025e-7 relative, energy -3.0130379e7 J/kg
//! ```
//!
//! Reproduction:
//! ```text
//! cargo test -p mps-test --lib cosmos::rocket -- --nocapture
//! ```

#![cfg(test)]

use mps_cosmos::arena::{
    MPS_COSMOS_CMD_HOST_PROTOCOL_SHIFT, MPS_COSMOS_CMD_OFF_ARG0, MPS_COSMOS_CMD_OFF_BODY,
    MPS_COSMOS_CMD_OFF_TYPE, MPS_COSMOS_CMD_PROTOCOL_VERSION, MPS_COSMOS_CMD_SLOT_STRIDE,
    OFF_CMD_RING, OFF_CMD_WRITE, OFF_FLAGS,
};
use mps_cosmos::bodies::satellite_builder;
use mps_cosmos::gravity::{CelestialSource, celestial_acceleration};
use mps_cosmos::offset::Position;
use mps_cosmos::perturbation::{
    atmosphere_density_at, atmosphere_density_at_model, atmospheric_drag_force,
};
use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration, PerturbationConfig};
use mps_formula::celestial_data::{CelestialBody, CelestialBodyId, get_celestial_body};
use mps_formula::ffi::StateVector;
use mps_formula::spaceflight::kepler::{state_to_elements, tsiolkovsky_delta_v_checked};
use rapier3d::prelude::{RigidBodyHandle, Vector};

// ---------------------------------------------------------------------------
// Launcher constants
// ---------------------------------------------------------------------------

/// Standard gravity, the `g0` of the Isp definition (m/s²).
pub(crate) const G0: f64 = 9.806_65;

/// Earth's gravitational parameter (m³/s²), the launcher-table value.
pub(crate) const MU: f64 = 3.986_004_414_7e14;

/// Earth's **equatorial** radius (m). This is both the launch radius and the
/// altitude datum the engine's atmosphere uses (`|r| - equatorial_radius`), so the
/// two must not drift apart.
pub(crate) const R_EARTH: f64 = 6_378_136.3;

/// Earth's sidereal rotation rate (rad/s).
pub(crate) const EARTH_OMEGA: f64 = 7.292_115_0e-5;

/// Sidereal surface speed at the equator (m/s): `omega*Re = 465.101034`.
pub(crate) const SURFACE_SPEED: f64 = EARTH_OMEGA * R_EARTH;

/// The built-in celestial id of Earth (`0 = Sun .. 9 = Neptune`).
pub(crate) const EARTH_ID: u32 = CelestialBodyId::Earth as u32;

/// Highest spherical-harmonic degree requested for Earth's gravity source.
pub(crate) const MAX_SH_DEGREE: u32 = 2;

/// Integration step (s): one `world.step(DT)` and one arena command per step.
pub(crate) const DT: f64 = 0.5;

/// Atmosphere comparison altitude above the equatorial radius (m).
pub(crate) const TARGET_ALTITUDE: f64 = 200_000.0;

/// Minimum target osculating apogee altitude for the insertion orbit (m).
pub(crate) const TARGET_APOGEE_ALTITUDE: f64 = 300_000.0;

/// Payload mass carried by every stage of the stack (kg).
pub(crate) const PAYLOAD_MASS: f64 = 100_000.0;

/// Drag coefficient used for every stage.
pub(crate) const DRAG_CD: f64 = 2.2;

/// Frontal area used for every stage (m²).
pub(crate) const DRAG_AREA: f64 = 10.0;

/// Body radius handed to `satellite_builder` (only sets the inertia estimate).
const BODY_RADIUS: f64 = 5.0;

/// Arena capacities: one dynamic body, one command slot in use.
const ARENA_BODIES: u32 = 8;
const ARENA_COMMANDS: u32 = 8;

/// `CommandType::AddForce`, the only thrust channel the ABI offers.
const ADD_FORCE: u32 = 0;

/// The ascent pitch program: `(t, elevation above the local horizon in degrees)`.
///
/// Breakpoints, and what each segment is for:
/// * `t < 10 s` — vertical, to clear the pad before any lateral thrust;
/// * `10 s -> 153 s` — pitch-over through the dense atmosphere (reaching 31.6°
///   elevation, 58.4° from vertical, at S-IC burnout);
/// * `153 s -> 599 s` — the gravity turn proper: the elevation bleeds off to 19.6°
///   while the stack coasts up to ~190 km and the velocity vector flattens with it;
/// * `599 s -> 1134 s` — the insertion flattening, down to 3.5° and held there.
///
/// A pure "constant pitch rate to 85-90° from vertical by S-IC burnout" is not
/// flyable here; see the module header for the measured reason.
const PITCH_PROGRAM: [(f64, f64); 4] = [(10.0, 90.0), (153.0, 31.6), (599.0, 19.6), (1134.0, 3.5)];

/// One stage of the launcher.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Stage {
    /// Stage label, for assertion messages.
    pub label: &'static str,
    /// Structural mass of the stage itself (kg).
    pub dry_mass: f64,
    /// Propellant load (kg).
    pub propellant: f64,
    /// Vacuum/sea-level thrust as tabulated (N).
    pub thrust: f64,
    /// Specific impulse (s).
    pub isp: f64,
}

impl Stage {
    /// Effective exhaust velocity `Isp*g0` (m/s).
    pub(crate) fn exhaust_velocity(&self) -> f64 {
        self.isp * G0
    }

    /// Propellant mass flow `mdot = T/(Isp*g0)` (kg/s).
    pub(crate) fn mass_flow(&self) -> f64 {
        self.thrust / self.exhaust_velocity()
    }

    /// Time to burn the whole propellant load at that mass flow (s).
    pub(crate) fn full_burn_time(&self) -> f64 {
        self.propellant / self.mass_flow()
    }
}

/// The launcher: three stages, bottom up (S-IC-like, S-II-like, S-IVB-like).
pub(crate) fn launcher() -> [Stage; 3] {
    [
        Stage {
            label: "S-IC-like",
            dry_mass: 130_000.0,
            propellant: 2_150_000.0,
            thrust: 34_500_000.0,
            isp: 263.0,
        },
        Stage {
            label: "S-II-like",
            dry_mass: 40_000.0,
            propellant: 450_000.0,
            thrust: 5_000_000.0,
            isp: 421.0,
        },
        Stage {
            label: "S-IVB-like",
            dry_mass: 12_000.0,
            propellant: 105_000.0,
            thrust: 1_000_000.0,
            isp: 421.0,
        },
    ]
}

/// Stage `i` (0-based, 0 = first stage).
pub(crate) fn stage_of(i: usize) -> Stage {
    launcher()[i]
}

/// Mass of the **whole stack** at the start of stage `i`: the stage's own dry mass
/// plus its propellant plus every stage above it plus the payload (kg).
///
/// This is also the mass the engine body carries during stage `i`, and therefore
/// the denominator of the constant-mass trick.
pub(crate) fn m0_stacked(i: usize) -> f64 {
    let stages = launcher();
    PAYLOAD_MASS
        + stages[i..]
            .iter()
            .map(|s| s.dry_mass + s.propellant)
            .sum::<f64>()
}

/// Mass of the stack at the end of stage `i` (all of that stage's propellant gone).
pub(crate) fn mf_stacked(i: usize) -> f64 {
    m0_stacked(i) - stage_of(i).propellant
}

/// The ideal (Tsiolkovsky) Δv of stage `i` in its place on the stack (m/s).
pub(crate) fn tsiolkovsky(i: usize) -> f64 {
    let stage = stage_of(i);
    tsiolkovsky_delta_v_checked(stage.isp, G0, m0_stacked(i), mf_stacked(i))
        .expect("the stacked masses are finite and m0 > mf")
}

/// Thrust elevation above the local horizon at mission time `t` (radians).
///
/// Piecewise-linear through [`PITCH_PROGRAM`], clamped at both ends.
pub(crate) fn pitch_angle(t: f64) -> f64 {
    let (mut t0, mut e0) = PITCH_PROGRAM[0];
    let mut elevation = e0;
    if t > t0 {
        for &(t1, e1) in &PITCH_PROGRAM[1..] {
            if t <= t1 {
                elevation = e0 + (e1 - e0) * (t - t0) / (t1 - t0);
                break;
            }
            (t0, e0) = (t1, e1);
            elevation = e1;
        }
    }
    elevation.to_radians()
}

// ---------------------------------------------------------------------------
// World construction, state read-back
// ---------------------------------------------------------------------------

/// A rigid-body state: position and velocity in the root frame (SI units).
#[derive(Clone, Copy, Debug)]
pub(crate) struct State {
    pub position: Vector,
    pub velocity: Vector,
}

impl State {
    /// Radius from the central body's centre (m).
    pub(crate) fn radius(&self) -> f64 {
        self.position.length()
    }

    /// Altitude above the equatorial radius (m) — the engine's own datum.
    pub(crate) fn altitude(&self) -> f64 {
        self.radius() - R_EARTH
    }

    /// Speed (m/s).
    pub(crate) fn speed(&self) -> f64 {
        self.velocity.length()
    }

    /// Finite in both position and velocity.
    pub(crate) fn is_finite(&self) -> bool {
        self.position.x.is_finite()
            && self.position.y.is_finite()
            && self.position.z.is_finite()
            && self.velocity.x.is_finite()
            && self.velocity.y.is_finite()
            && self.velocity.z.is_finite()
    }

    /// Local unit "up" (radial) direction.
    fn up(&self) -> Vector {
        self.position / self.radius()
    }

    /// Local unit along-track direction for an eastward equatorial launch:
    /// `+y` is east when the vehicle sits on `+x`.
    fn east(&self) -> Vector {
        let up = self.up();
        Vector::new(-up.y, up.x, 0.0)
    }

    /// The osculating elements of this state about Earth.
    fn elements(&self) -> Option<mps_formula::ffi::OrbitalElements> {
        state_to_elements(
            StateVector {
                position: mps_formula::ffi::Vec3 {
                    x: self.position.x,
                    y: self.position.y,
                    z: self.position.z,
                },
                velocity: mps_formula::ffi::Vec3 {
                    x: self.velocity.x,
                    y: self.velocity.y,
                    z: self.velocity.z,
                },
            },
            MU,
        )
    }

    /// Osculating apogee and perigee radius above the equatorial radius (m), when
    /// the orbit is bound.
    pub(crate) fn apsides(&self) -> Option<(f64, f64)> {
        let el = self.elements()?;
        let apsis = |factor: f64| el.semi_major_axis * factor - R_EARTH;
        Some((apsis(1.0 + el.eccentricity), apsis(1.0 - el.eccentricity)))
    }

    /// Specific orbital energy `v²/2 - mu/r` (J/kg).
    pub(crate) fn specific_energy(&self) -> f64 {
        0.5 * self.speed() * self.speed() - MU / self.radius()
    }

    /// Specific angular momentum vector (m²/s).
    pub(crate) fn angular_momentum(&self) -> Vector {
        self.position.cross(self.velocity)
    }
}

/// The built-in Earth, as the engine's celestial catalogue hands it out.
pub(crate) fn earth() -> &'static CelestialBody {
    get_celestial_body(CelestialBodyId::Earth)
}

/// The state a launcher sits in before the countdown: on the equator, heading east
/// at the sidereal surface speed.
pub(crate) fn launch_state() -> State {
    State {
        position: Vector::new(R_EARTH, 0.0, 0.0),
        velocity: Vector::new(0.0, SURFACE_SPEED, 0.0),
    }
}

/// Build a world that carries one body of `mass` kg in `state`, with Earth
/// registered as a J2 gravity source and as the central body, per-body atmospheric
/// drag switched on, and a shared arena ready for thrust commands.
///
/// The body's mass is fixed here for the whole step sequence — the reason staging is
/// modelled as one world per stage.
pub(crate) fn build_world(mass: f64, state: State) -> (CosmosWorld, RigidBodyHandle) {
    let earth = earth();
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: DT,
        solver_iterations: 1,
        ccd_substeps: 0,
        n_body_softening_sq: 0.0,
        central_body: Some(earth),
        orbit_integration: OrbitIntegration::Yoshida4,
        verlet_substeps: 1,
        ..CosmosWorldConfig::default()
    });
    // Earth as a J2 gravity source. At LEO radii the engine's adaptive selector picks
    // its closed-form ellipsoid model (r < 2*Re, flattening > 0), which carries J2
    // through the flattening; `max_sh_degree` only starts to bite above 2*Re.
    world.add_celestial(CelestialSource::new(earth, MAX_SH_DEGREE));
    world.set_central_body(Some(earth));

    let body = world.insert_body(satellite_builder(
        mass,
        state.position,
        state.velocity,
        BODY_RADIUS,
    ));
    world.set_perturbation(
        body,
        PerturbationConfig {
            drag_coefficient: DRAG_CD,
            area: DRAG_AREA,
            enable_drag: true,
            ..PerturbationConfig::default()
        },
    );
    assert!(
        world.create_shared_arena(ARENA_BODIES, ARENA_COMMANDS),
        "the arena is the only thrust channel"
    );
    (world, body)
}

/// Read a body's state back out of the world.
pub(crate) fn read_state(world: &CosmosWorld, body: RigidBodyHandle) -> State {
    State {
        position: world.body_translation(body).expect("live launcher body"),
        velocity: world.body_linvel(body).expect("live launcher body"),
    }
}

// ---------------------------------------------------------------------------
// Burning: one arena AddForce command per step
// ---------------------------------------------------------------------------

/// What one stage burn produced.
#[derive(Clone, Copy, Debug)]
pub(crate) struct BurnOutcome {
    /// `∫|F|/m0 dt`: the Δv the engine actually put into the stack (m/s).
    pub delivered_dv: f64,
    /// `∫ -a_gravity·v̂ dt`: the gravity loss, counted positive when it opposes the
    /// motion (m/s). Negative = a gravity gain while descending.
    pub gravity_loss: f64,
    /// `∫ |F_drag|/m0 dt`: the engine's own drag deceleration, integrated (m/s).
    pub drag_loss: f64,
    /// Burn duration actually flown (s).
    pub duration: f64,
    /// Steps taken.
    pub steps: u32,
    /// State at cutoff/burnout.
    pub state: State,
    /// Every intermediate state stayed finite.
    pub finite: bool,
}

/// Write one `AddForce` command for body 0 into the arena command ring.
///
/// Mirrors what a Java host does through the mapped `ByteBuffer`: stamp the command
/// protocol version into the header `flags` word (the drain rejects an undeclared
/// batch), then fill the slot's type/body/`a0..a2` fields and publish it by bumping
/// `cmd_write`.
///
/// # Safety
/// `base` must be the live arena base address returned by `shared_arena_address()`
/// for a world whose arena has at least one command slot.
unsafe fn write_add_force(base: *mut u8, cmd_ring_base: usize, slot: usize, force: Vector) {
    unsafe {
        (base.add(OFF_FLAGS) as *mut u32)
            .write_unaligned(MPS_COSMOS_CMD_PROTOCOL_VERSION << MPS_COSMOS_CMD_HOST_PROTOCOL_SHIFT);
        let p = base.add(cmd_ring_base + slot * MPS_COSMOS_CMD_SLOT_STRIDE as usize);
        (p.add(MPS_COSMOS_CMD_OFF_TYPE as usize) as *mut u32).write_unaligned(ADD_FORCE);
        (p.add(MPS_COSMOS_CMD_OFF_BODY as usize) as *mut u32).write_unaligned(0);
        let args = p.add(MPS_COSMOS_CMD_OFF_ARG0 as usize) as *mut f64;
        args.write_unaligned(force.x);
        args.add(1).write_unaligned(force.y);
        args.add(2).write_unaligned(force.z);
        (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(slot as u32 + 1);
    }
}

/// The engine's own gravitational acceleration at `position` (m/s²), i.e. exactly
/// what the stepper feeds the integrator for the registered celestial source.
fn gravity_acceleration(world: &CosmosWorld, position: Vector) -> Vector {
    let source = world.celestials().first().expect("Earth is registered");
    celestial_acceleration(source.offset_to(Position::from_vector(position)), source)
}

/// The engine's own atmospheric drag deceleration magnitude at `state` (m/s²).
///
/// Calls the same `atmospheric_density_at_model` (Earth -> US Standard Atmosphere
/// 1976) and the same `atmospheric_drag_force` the stepper calls, with the same
/// constant body mass, so this is the acceleration the trajectory really felt
/// (see the module header's drag-bias note).
fn drag_deceleration(state: &State, mass: f64) -> f64 {
    let earth = earth();
    let density = atmosphere_density_at_model(earth, state.altitude());
    if density <= 0.0 {
        return 0.0;
    }
    let atmosphere = Vector::new(0.0, 0.0, earth.rotation_rate).cross(state.position);
    atmospheric_drag_force(
        state.velocity,
        atmosphere,
        density,
        DRAG_CD,
        DRAG_AREA,
        mass,
    )
    .map(|f| f.length() / mass)
    .unwrap_or(0.0)
}

/// Fly a stage: one `AddForce` command per step, `world.step(DT)`, accumulate the Δv
/// ledger, until `max_duration` elapses or `stop` reports the stage is done.
///
/// `force_at(elapsed, state)` returns the world-frame thrust force in newtons. It is
/// evaluated at the **midpoint** of each step, so a step's thrust is the average of
/// the endpoints to second order and `delivered_dv` reproduces `∫T/m(t) dt` to better
/// than 1e-5 relative (a start-of-step evaluation would be a left-endpoint Riemann
/// sum and would under-report the ideal Δv by ~0.5%).
///
/// `stop` is evaluated **after** each step, so a stage always takes at least one step;
/// the stage that ends on propellant exhaustion simply never fires it.
pub(crate) fn burn(
    world: &mut CosmosWorld,
    body: RigidBodyHandle,
    max_duration: f64,
    force_at: impl Fn(f64, &State) -> Vector,
    mut stop: impl FnMut(&State) -> bool,
) -> BurnOutcome {
    let mass = world.body_mass(body).expect("live launcher body");
    let base = world.shared_arena_address() as *mut u8;
    assert!(!base.is_null(), "the arena must exist before burning");
    let cmd_ring_base = unsafe { (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize };

    let mut outcome = BurnOutcome {
        delivered_dv: 0.0,
        gravity_loss: 0.0,
        drag_loss: 0.0,
        duration: 0.0,
        steps: 0,
        state: read_state(world, body),
        finite: true,
    };

    loop {
        let elapsed = outcome.duration;
        let remaining = max_duration - elapsed;
        if remaining <= 1e-9 {
            break;
        }
        let step = remaining.min(DT);
        let before = read_state(world, body);
        if !before.is_finite() {
            outcome.finite = false;
            break;
        }

        // Losses are evaluated at the pre-step state, where the stepper evaluates them.
        let speed = before.speed();
        if speed > 0.0 {
            let gravity = gravity_acceleration(world, before.position);
            outcome.gravity_loss -= gravity.dot(before.velocity / speed) * step;
        }
        outcome.drag_loss += drag_deceleration(&before, mass) * step;

        let force = force_at(elapsed + 0.5 * step, &before);
        unsafe { write_add_force(base, cmd_ring_base, 0, force) };
        world.step(step);

        outcome.delivered_dv += force.length() / mass * step;
        outcome.duration += step;
        outcome.steps += 1;

        let after = read_state(world, body);
        if !after.is_finite() {
            outcome.finite = false;
            outcome.state = after;
            break;
        }
        if stop(&after) {
            outcome.state = after;
            break;
        }
    }

    outcome.state = read_state(world, body);
    outcome
}

/// The thrust force (world frame, N) of `stage` at `elapsed` seconds into the burn,
/// steered along [`pitch_angle`] of the **mission clock** `t`.
///
/// The magnitude is the constant-mass correction `T*m0/m(t)` from the module header.
pub(crate) fn stage_thrust(
    stage: &Stage,
    stage_m0: f64,
    elapsed: f64,
    t: f64,
    state: &State,
) -> Vector {
    let mass = stage_m0 - stage.mass_flow() * elapsed;
    let force = stage.thrust * stage_m0 / mass.max(1e-9);
    let elevation = pitch_angle(t);
    let up = state.up();
    let east = state.east();
    let direction = east * elevation.cos() + up * elevation.sin();
    direction * force
}

// ---------------------------------------------------------------------------
// Coasting
// ---------------------------------------------------------------------------

/// What a coast produced.
#[derive(Clone, Copy, Debug)]
pub(crate) struct CoastOutcome {
    /// Duration flown (s).
    pub duration: f64,
    /// Steps taken.
    pub steps: u32,
    /// Largest relative change of `|h|` seen during the coast.
    pub angular_momentum_drift: f64,
    /// Specific orbital energy at the end (J/kg).
    pub specific_energy: f64,
    /// Every intermediate state stayed finite.
    pub finite: bool,
}

/// Coast with no thrust (`world.step(DT)` only), watching specific angular momentum.
///
/// `|h|` must be conserved for a purely central field; this world's field is
/// axisymmetric about the pole and the orbit is equatorial, so `h` is conserved
/// exactly in exact arithmetic and the drift reported here is integrator error.
pub(crate) fn coast(world: &mut CosmosWorld, body: RigidBodyHandle, duration: f64) -> CoastOutcome {
    let start = read_state(world, body);
    let h0 = start.angular_momentum().length();
    let mut outcome = CoastOutcome {
        duration: 0.0,
        steps: 0,
        angular_momentum_drift: 0.0,
        specific_energy: start.specific_energy(),
        finite: true,
    };
    while outcome.duration < duration - 1e-9 {
        let step = (duration - outcome.duration).min(DT);
        world.step(step);
        outcome.duration += step;
        outcome.steps += 1;
        let state = read_state(world, body);
        if !state.is_finite() {
            outcome.finite = false;
            break;
        }
        let drift = (state.angular_momentum().length() / h0 - 1.0).abs();
        outcome.angular_momentum_drift = outcome.angular_momentum_drift.max(drift);
        outcome.specific_energy = state.specific_energy();
    }
    outcome
}

// ---------------------------------------------------------------------------
// The ascent
// ---------------------------------------------------------------------------

/// Everything the ascent produced, stage by stage.
#[derive(Debug)]
pub(crate) struct Ascent {
    /// Per stage: burn outcome.
    pub stages: Vec<BurnOutcome>,
    /// State at S-IVB cutoff.
    pub cutoff: State,
    /// Mission clock at S-IVB cutoff (s).
    pub cutoff_time: f64,
}

/// Fly the whole three-stage ascent: vertical until the pitch program turns the
/// stack, then stage-by-stage with a state transfer between worlds.
///
/// Returns the per-stage outcomes, the cutoff state and the world/body of the last
/// stage, so the caller can coast that same body afterwards.
pub(crate) fn fly_ascent() -> (Ascent, CosmosWorld, RigidBodyHandle) {
    let mut stages = Vec::with_capacity(3);
    let mut state = launch_state();
    let mut clock = 0.0;
    let mut world_opt: Option<(CosmosWorld, RigidBodyHandle)> = None;

    for i in 0..3 {
        if let Some((mut w, b)) = world_opt.take() {
            w.destroy_shared_arena();
            drop((w, b));
        }
        let stage = stage_of(i);
        let stage_m0 = m0_stacked(i);
        let (mut world, body) = build_world(stage_m0, state);
        let full_burn = stage.full_burn_time();
        let t0 = clock;
        let outcome = burn(
            &mut world,
            body,
            full_burn,
            |elapsed, s| stage_thrust(&stage, stage_m0, elapsed, t0 + elapsed, s),
            |s| {
                // Closed loop only on the last stage: burn until the osculating
                // apogee clears the target altitude.
                if i < 2 {
                    return false;
                }
                match s.apsides() {
                    Some((apogee, _)) => apogee >= TARGET_APOGEE_ALTITUDE,
                    None => true,
                }
            },
        );
        state = outcome.state;
        clock += outcome.duration;
        stages.push(outcome);
        world_opt = Some((world, body));
    }

    let (world, body) = world_opt.expect("three worlds were built");
    (
        Ascent {
            stages,
            cutoff: state,
            cutoff_time: clock,
        },
        world,
        body,
    )
}

/// The orbital period implied by a semi-major axis (s).
fn orbital_period(semi_major_axis: f64) -> f64 {
    std::f64::consts::TAU * (semi_major_axis.powi(3) / MU).sqrt()
}

// ---------------------------------------------------------------------------
// Assertions
// ---------------------------------------------------------------------------

/// Full ascent: three stages, three worlds, bounded LEO insertion, then one full
/// revolution of coast. Prints every number the README quotes.
#[test]
fn three_stage_rocket_reaches_a_low_earth_orbit() {
    let stages = launcher();

    // ── 1. The propellant ledger ────────────────────────────────────────────
    // mdot = T/(Isp*g0) and t_burn = propellant/mdot, against the pinned table.
    const MASS_FLOW: [f64; 3] = [
        13_376.505_455_413_888,
        1_211.064_385_959_534_8,
        242.212_877_191_906_93,
    ];
    const FULL_BURN: [f64; 3] = [
        160.729_572_246_376_82,
        371.573_968_5,
        433.502_963_250_000_05,
    ];
    for (i, stage) in stages.iter().enumerate() {
        assert!(
            (stage.mass_flow() / MASS_FLOW[i] - 1.0).abs() < 1e-9,
            "{}: mdot = T/(Isp*g0) = {} but the ledger says {}",
            stage.label,
            stage.mass_flow(),
            MASS_FLOW[i]
        );
        assert!(
            (stage.full_burn_time() / FULL_BURN[i] - 1.0).abs() < 1e-9,
            "{}: burn time = propellant/mdot = {} but the ledger says {}",
            stage.label,
            stage.full_burn_time(),
            FULL_BURN[i]
        );
    }

    // ── Fly the ascent ─────────────────────────────────────────────────────
    let (ascent, mut world, body) = fly_ascent();
    // Staging happened three times: three stage burns, each in the world its own mass
    // required. The mass really does change at a boundary (that is why it cannot be
    // done in place), and each stage is the one the ledger says it is.
    assert_eq!(ascent.stages.len(), 3, "three stages must be flown");
    assert!(
        m0_stacked(0) > m0_stacked(1) && m0_stacked(1) > m0_stacked(2),
        "the stack must lighten at every separation"
    );
    assert!(
        (m0_stacked(1) - (m0_stacked(0) - stage_of(0).propellant - stage_of(0).dry_mass)).abs()
            < 1e-9,
        "S-IC separation must remove the whole first stage, structure included"
    );

    for (i, stage) in stages.iter().enumerate() {
        let out = &ascent.stages[i];
        println!(
            "stage {} ({}): burned {:.3} s of {:.3} s ({} steps), delivered dv {:.3} m/s, \
             gravity loss {:.3} m/s, drag loss {:.4} m/s, cutoff altitude {:.3} km",
            i + 1,
            stage.label,
            out.duration,
            stage.full_burn_time(),
            out.steps,
            out.delivered_dv,
            out.gravity_loss,
            out.drag_loss,
            out.state.altitude() / 1000.0
        );
        assert!(out.finite, "stage {} produced a non-finite state", i + 1);
        // Stages 1 and 2 end on propellant exhaustion: the burn must be complete.
        if i < 2 {
            assert!(
                (out.duration - stage.full_burn_time()).abs() <= DT,
                "stage {} must burn its whole propellant load: {:.3} s of {:.3} s",
                i + 1,
                out.duration,
                stage.full_burn_time()
            );
        }
    }

    // Stage 3 is the closed-loop one: it stops on the apogee condition, so it keeps
    // part of its load (a real insertion never burns the whole S-IVB).
    let s3 = stage_of(2);
    let stage3_left = s3.propellant - s3.mass_flow() * ascent.stages[2].duration;
    println!(
        "S-IVB cutoff leaves {:.3} kg of {:.3} kg propellant ({:.2} %): the third stage is \
         closed-loop limited, not propellant limited",
        stage3_left,
        s3.propellant,
        100.0 * stage3_left / s3.propellant
    );
    assert!(
        stage3_left > 0.0,
        "the apogee cutoff must cut the third stage short of exhaustion"
    );
    assert!(
        ascent.stages[2].duration < s3.full_burn_time(),
        "stage 3 stops on the apogee condition, before its propellant runs out"
    );

    // The delivered Δv of a full burn is the Tsiolkovsky ideal Δv: that is the whole
    // point of the constant-mass trick, and it is what makes the ledger exact.
    let ideal: Vec<f64> = (0..3).map(tsiolkovsky).collect();
    let ideal_total: f64 = ideal.iter().sum();
    for i in 0..2 {
        assert!(
            (ascent.stages[i].delivered_dv / ideal[i] - 1.0).abs() < 1e-4,
            "stage {}: delivered {} m/s must equal its ideal {} m/s (midpoint quadrature)",
            i + 1,
            ascent.stages[i].delivered_dv,
            ideal[i]
        );
    }
    assert!(
        ascent.stages[2].delivered_dv <= ideal[2],
        "the closed-loop S-IVB cutoff can only cut the ideal Δv short"
    );

    // ── 2. The inserted orbit ──────────────────────────────────────────────
    let cutoff = ascent.cutoff;
    let (apogee, perigee) = cutoff.apsides().expect("the cutoff state is bound");
    let elements = cutoff.elements().expect("the cutoff state is bound");
    let circular = (MU / cutoff.radius()).sqrt();
    println!(
        "cutoff at t = {:.3} s: altitude {:.3} km, speed {:.3} m/s (circular {:.3} m/s, \
         {:.3} %), perigee {:.3} km, apogee {:.3} km, e = {:.6}, a = {:.3} km",
        ascent.cutoff_time,
        cutoff.altitude() / 1000.0,
        cutoff.speed(),
        circular,
        (cutoff.speed() / circular - 1.0) * 100.0,
        perigee / 1000.0,
        apogee / 1000.0,
        elements.eccentricity,
        elements.semi_major_axis / 1000.0
    );
    assert!(
        perigee >= 170_000.0,
        "perigee {:.3} km must clear the 170 km lower insertion bound",
        perigee / 1000.0
    );
    assert!(
        apogee <= 400_000.0,
        "apogee {:.3} km must stay under 400 km",
        apogee / 1000.0
    );
    assert!(
        (0.0..=0.03).contains(&elements.eccentricity),
        "eccentricity {:.6} must be within [0, 0.03]",
        elements.eccentricity
    );

    // ── 3. The cutoff speed against the local circular speed ──────────────
    assert!(
        (cutoff.speed() / circular - 1.0).abs() < 0.02,
        "cutoff speed {:.3} m/s must be within 2% of the local circular speed {:.3} m/s",
        cutoff.speed(),
        circular
    );

    // ── 4. The Δv ledger ──────────────────────────────────────────────────
    let delivered_total: f64 = ascent.stages.iter().map(|s| s.delivered_dv).sum();
    let gravity_loss: f64 = ascent.stages.iter().map(|s| s.gravity_loss).sum();
    let drag_loss: f64 = ascent.stages.iter().map(|s| s.drag_loss).sum();
    // Required: raise the speed from the sidereal launch speed to the insertion speed
    // and pay the along-track losses. Steering loss is whatever is left over.
    let required = (cutoff.speed() - SURFACE_SPEED) + gravity_loss + drag_loss;
    let steering = delivered_total - required;
    println!(
        "dv ledger: ideal {:.3} m/s (stages {:.3} / {:.3} / {:.3}), delivered {:.3} m/s \
         (stages {:.3} / {:.3} / {:.3}), required {:.3} m/s = {:.3} speed + {:.3} gravity \
         + {:.3} drag, steering loss {:.3} m/s",
        ideal_total,
        ideal[0],
        ideal[1],
        ideal[2],
        delivered_total,
        ascent.stages[0].delivered_dv,
        ascent.stages[1].delivered_dv,
        ascent.stages[2].delivered_dv,
        required,
        cutoff.speed() - SURFACE_SPEED,
        gravity_loss,
        drag_loss,
        steering
    );
    assert!(
        ascent.stages[2].delivered_dv > 0.0,
        "the third stage must burn, not be cut off at ignition"
    );
    assert!(
        delivered_total <= ideal_total * (1.0 + 1e-6),
        "delivered Δv {:.3} m/s cannot exceed the ideal {:.3} m/s (only quadrature slack)",
        delivered_total,
        ideal_total
    );
    assert!(
        delivered_total >= required,
        "delivered Δv {:.3} m/s must cover the required {:.3} m/s (speed + gravity + drag); \
         steering loss would then be negative",
        delivered_total,
        required
    );
    assert!(
        drag_loss > 0.0,
        "Earth's built-in atmosphere is real: the drag loss must be positive"
    );

    // ── 5. One full revolution of coast ───────────────────────────────────
    assert!(
        cutoff.specific_energy() < 0.0,
        "a bound orbit must have negative specific energy: {:.6} J/kg",
        cutoff.specific_energy()
    );
    let period = orbital_period(elements.semi_major_axis);
    let coasted = coast(&mut world, body, period);
    println!(
        "coast: {:.3} s (one revolution of {:.3} s, {} steps), |h| drift {:.3e} relative, \
         specific energy {:.6} J/kg",
        coasted.duration,
        period,
        coasted.steps,
        coasted.angular_momentum_drift,
        coasted.specific_energy
    );
    assert!(coasted.finite, "the coast produced a non-finite state");
    assert!(
        coasted.angular_momentum_drift < 1e-6,
        "specific angular momentum must be conserved over a revolution: drift {:.3e}",
        coasted.angular_momentum_drift
    );
    assert!(
        coasted.specific_energy < 0.0,
        "the coasted state must stay bound: {:.6} J/kg",
        coasted.specific_energy
    );

    world.destroy_shared_arena();
}

/// The mass/Δv arithmetic the README table is built from, without flying anything.
#[test]
fn staging_bookkeeping_reproduces_the_mass_ledger() {
    let stages = launcher();

    // Liftoff mass and the mass of the stack at each staging event.
    assert_eq!(m0_stacked(0), 2_987_000.0, "liftoff mass");
    assert_eq!(m0_stacked(1), 707_000.0, "stack at S-IC separation");
    assert_eq!(m0_stacked(2), 217_000.0, "stack at S-II separation");
    assert_eq!(mf_stacked(0), 837_000.0, "S-IC burnout mass");
    assert_eq!(mf_stacked(1), 257_000.0, "S-II burnout mass");
    assert_eq!(mf_stacked(2), 112_000.0, "S-IVB burnout mass");

    // Stage 1 lifts the pad: TWR must be between 1.1 and 1.4 for this vehicle.
    let twr = stage_of(0).thrust / (m0_stacked(0) * G0);
    println!("liftoff TWR = {twr:.9}");
    assert!(
        (1.1..=1.4).contains(&twr),
        "liftoff TWR {twr} must be within [1.1, 1.4]"
    );

    // Each stage's Δv is exactly what Tsiolkovsky predicts for these numbers, and the
    // three of them add up to the ideal the ascent ledger is checked against.
    const IDEAL: [f64; 3] = [
        3_281.195_222_688_4,
        4_177.955_328_938_083,
        2_730.649_542_308_745_4,
    ];
    let mut total = 0.0;
    for (i, stage) in stages.iter().enumerate() {
        let dv = tsiolkovsky(i);
        total += dv;
        println!(
            "stage {} ({}): m0 {:.0} kg -> mf {:.0} kg, Isp {:.0} s, ideal dv {:.6} m/s",
            i + 1,
            stage.label,
            m0_stacked(i),
            mf_stacked(i),
            stage.isp,
            dv
        );
        assert!(
            (dv / IDEAL[i] - 1.0).abs() < 1e-9,
            "stage {}: Tsiolkovsky Δv {} must equal the pinned {}",
            i + 1,
            dv,
            IDEAL[i]
        );
        // The stage really is a stage: propellant outweighs structure, and the mass
        // ratio is above 1 so the Δv is positive.
        assert!(
            stage.propellant > stage.dry_mass,
            "stage {} is propellant-rich",
            i + 1
        );
        assert!(m0_stacked(i) > mf_stacked(i), "stage {} has m0 > mf", i + 1);
    }
    println!("total ideal dv = {total:.6} m/s");
    assert!(
        (total / 10_189.800_094 - 1.0).abs() < 1e-9,
        "total ideal Δv {total} must equal the pinned 10189.800094 m/s"
    );

    // Earth's built-in atmosphere is the one the drag term uses: assert it is there,
    // with its documented numbers, so a data change cannot silently disable drag.
    let earth = earth();
    assert_eq!(EARTH_ID, 3, "Earth is the built-in celestial id 3");
    assert!(
        earth.surface_density > 0.0 && earth.scale_height > 0.0,
        "Earth has an atmosphere"
    );
    assert!(
        (earth.surface_density - 1.225).abs() < 1e-12
            && (earth.scale_height - 8_500.0).abs() < 1e-9,
        "the drag model expects the documented 1.225 kg/m3 / 8500 m atmosphere, got {}/{}",
        earth.surface_density,
        earth.scale_height
    );
    assert!(
        (earth.gm / MU - 1.0).abs() < 1e-9 && (earth.equatorial_radius - R_EARTH).abs() < 1e-6,
        "the launcher table must agree with the built-in Earth data"
    );
    // Surface density the launch actually starts in, and the density drag really sees
    // at insertion: the atmosphere is real, and it is thin exactly where it should be.
    // Both models are printed: the exponential is the one the row still documents for
    // every non-terrestrial body, the standard profile is the one Earth flies.
    println!(
        "atmosphere (exponential | US76): rho(0 km) = {:.6} | {:.6} kg/m3, \
         rho(50 km) = {:.6e} | {:.6e}, rho(100 km) = {:.6e} | {:.6e}, \
         rho(200 km) = {:.6e} | {:.6e} kg/m3",
        atmosphere_density_at(earth, 0.0),
        atmosphere_density_at_model(earth, 0.0),
        atmosphere_density_at(earth, 50_000.0),
        atmosphere_density_at_model(earth, 50_000.0),
        atmosphere_density_at(earth, 100_000.0),
        atmosphere_density_at_model(earth, 100_000.0),
        atmosphere_density_at(earth, TARGET_ALTITUDE),
        atmosphere_density_at_model(earth, TARGET_ALTITUDE),
    );

    // The pitch program is a documented constant table: 90° (vertical) on the pad,
    // then monotone flattening, never steeper than 90° and never below the last knot.
    assert_eq!(
        pitch_angle(0.0).to_degrees(),
        90.0,
        "the stack leaves the pad vertical"
    );
    assert_eq!(
        pitch_angle(9.99).to_degrees(),
        90.0,
        "still vertical below 10 s"
    );
    let mut previous = pitch_angle(0.0);
    for k in 0..4_000 {
        let t = 0.5 * k as f64;
        let now = pitch_angle(t);
        assert!(
            now <= previous + 1e-12,
            "the pitch program must flatten monotonically at t={t}"
        );
        assert!(
            (0.0..=std::f64::consts::FRAC_PI_2).contains(&now),
            "pitch out of range at t={t}"
        );
        previous = now;
    }
}
