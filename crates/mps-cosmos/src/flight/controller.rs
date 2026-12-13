//! `flight::controller` — the stateful handle a C host holds on to.
//!
//! [`super::dynamics`] is a *function* layer: every call takes the body, the two
//! rotors, the atmosphere, gravity, the pilot controls and a [`StepConfig`]. A C
//! host cannot hold that argument list across calls (the rotors are a dozen
//! `f64`s, the atmosphere and gravity are Rust trait objects), so this module
//! keeps the immutable half — rotor description, rotor speed, reference area,
//! timestep, stations, air density, gravity — plus the mutable half — the pilot
//! controls and a step counter — in one object bound to one rigid body.
//!
//! # What this module is not
//!
//! It is **not** a second flight model. Every physical number it reports is
//! produced by [`super::dynamics::total_forces_and_moments`] or
//! [`super::dynamics::simulate_one_step`], and the trim answer comes straight
//! from [`super::trim::Trimmer`]. There is no averaging, no smoothing and no
//! hidden state beyond the five control channels and the step counter.
//!
//! # Environment models
//!
//! A controller carries a **constant** air density and a **constant** gravity
//! magnitude (`-g` along the world `-z`), i.e. exactly
//! [`super::ConstantGravity`] plus [`ConstantAtmosphere`]. Both are
//! deliberately the simplest models the crate has: a height-dependent density
//! table exists in `crate::perturbation`, but it is keyed by a celestial body
//! and a solar-activity setting, which is scene configuration rather than
//! flight-controller configuration.
//!
//! # Consequence for the caller
//!
//! [`FlightController::step`] advances the **Rapier body** (translation, linear
//! velocity, attitude and angular velocity), the same way
//! [`super::dynamics::simulate_one_step`] does. A body that is registered in a
//! frame scope has its authoritative coordinates in the frame graph and is
//! advanced by the frame path instead, so flying such a body through this
//! controller would be overwritten by the next `step`. That limitation is stated
//! in the C entries' documentation as well.

use super::dynamics::{
    FlightControls, FlightDynamics, RigidBodyState, StepConfig, default_airfoil, simulate_one_step,
    total_forces_and_moments,
};
use super::trim::{
    FlightTarget, TrimControls, TrimError, Trimmer, airframe_principal_inertia,
    principal_inertia_valid,
};
use super::{Atmosphere, ConstantGravity};
use mps_formula::rotor::RotorParams;
use rapier3d::prelude::{RigidBody, Vector};

/// A constant-density atmosphere.
///
/// The flight model reads density once per evaluation, at the body's altitude;
/// this model answers the same value at every altitude, so a controlled test (or
/// a host flying inside one thin altitude band) has no density gradient to
/// account for. It refuses a non-positive density, because the rotor model
/// divides by it.
#[derive(Clone, Copy, Debug)]
pub struct ConstantAtmosphere {
    /// Air density (kg/m³), finite and positive.
    pub density: f64,
}

impl Atmosphere for ConstantAtmosphere {
    fn density(&self, _altitude: f64) -> Option<f64> {
        Some(self.density)
    }
}

/// Everything a controller needs that is not a per-step pilot input.
///
/// `Copy` on purpose: the hot path copies it out of the controller so the
/// controller itself can be mutated while the body is borrowed mutably.
#[derive(Clone, Copy, Debug)]
pub struct FlightConfig {
    /// Main rotor.
    pub rotor: RotorParams,
    /// Tail rotor (anti-torque).
    pub tail_rotor: RotorParams,
    /// Main-rotor angular speed at full throttle (rad/s).
    pub rotor_omega: f64,
    /// Airframe equivalent flat-plate area `f = S·C_d` (m²); `0` neglects parasite drag.
    pub flat_plate_area: f64,
    /// Distance from the centre of gravity to the tail rotor (m): the lever arm
    /// the anti-torque force is derived from (`T = Q / boom`). Finite and
    /// positive; the tail rotor's own radius is only its disc size.
    pub tail_boom: f64,
    /// Integration timestep one step advances (s).
    pub dt: f64,
    /// Blade-element stations per rotor evaluation.
    pub stations: u32,
    /// Constant air density (kg/m³), finite and positive.
    pub air_density: f64,
    /// Constant gravity magnitude `g` (m/s²), applied as `(0, 0, -g)`.
    pub gravity: f64,
}

impl FlightConfig {
    /// Whether every field is inside the domain
    /// [`total_forces_and_moments`] and [`simulate_one_step`] accept.
    ///
    /// This is not cosmetic: a `NaN` collective or a zero rotor speed makes
    /// every later step return `None`, which a host would read as "the
    /// controller stopped working" long after the cause. `stations >= 2` is the
    /// blade-element model's own floor — a one-station sweep has no spanwise
    /// integral to take.
    pub fn valid(&self) -> bool {
        self.rotor.valid()
            && self.tail_rotor.valid()
            && self.rotor_omega.is_finite()
            && self.rotor_omega > 0.0
            && self.flat_plate_area.is_finite()
            && self.flat_plate_area >= 0.0
            && self.tail_boom.is_finite()
            && self.tail_boom > 0.0
            && self.dt.is_finite()
            && self.dt > 0.0
            && self.stations >= 2
            && self.air_density.is_finite()
            && self.air_density > 0.0
            && self.gravity.is_finite()
    }

    /// The per-step configuration [`simulate_one_step`] takes.
    fn step_config(&self) -> StepConfig {
        StepConfig {
            rotor_omega: self.rotor_omega,
            flat_plate_area: self.flat_plate_area,
            tail_boom: self.tail_boom,
            dt: self.dt,
            stations: self.stations,
        }
    }

    /// The fixed atmosphere this configuration describes.
    fn atmosphere(&self) -> ConstantAtmosphere {
        ConstantAtmosphere {
            density: self.air_density,
        }
    }

    /// The fixed gravity this configuration describes.
    fn gravity(&self) -> ConstantGravity {
        ConstantGravity { g: self.gravity }
    }
}

/// One evaluation of the flight model: the force/moment totals plus the two
/// scalars a host needs to make sense of them.
///
/// `acceleration` is `force_world / mass` (the mass the model was evaluated at),
/// so a host does not have to re-read the body's mass to convert. The report is
/// a snapshot: it holds no reference to the controller and stays valid after the
/// controller is disposed.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FlightReport {
    /// Total force in the world frame (N): rotors + airframe drag + gravity.
    pub force_world: Vector,
    /// Total moment in the body frame (N·m).
    pub moment_body: Vector,
    /// `force_world / mass` (m/s²).
    pub acceleration: Vector,
    /// Main-rotor thrust (N).
    pub rotor_thrust: f64,
    /// Main-rotor reaction torque (N·m).
    pub rotor_torque: f64,
    /// Momentum-theory induced velocity used by the blade-element sweep (m/s).
    pub induced_velocity: f64,
    /// Rotor + parasite power total (W).
    pub total_power: f64,
    /// The mass the report was evaluated at (kg).
    pub mass: f64,
    /// The main-rotor angular speed actually applied: `rotor_omega · throttle`
    /// with the throttle clamped to `[0, 1]` (rad/s).
    pub applied_rotor_speed: f64,
    /// How many steps this controller has advanced the body (monotonic).
    pub steps: u64,
}

impl FlightReport {
    /// Assemble a report from one [`FlightDynamics`] evaluation.
    fn assemble(
        dynamics: FlightDynamics,
        mass: f64,
        config: &FlightConfig,
        controls: &FlightControls,
        steps: u64,
    ) -> Self {
        let acceleration = if mass > 0.0 {
            dynamics.force_world / mass
        } else {
            Vector::ZERO
        };
        Self {
            force_world: dynamics.force_world,
            moment_body: dynamics.moment_body,
            acceleration,
            rotor_thrust: dynamics.rotor_thrust,
            rotor_torque: dynamics.rotor_torque,
            induced_velocity: dynamics.induced_velocity,
            total_power: dynamics.total_power,
            mass,
            applied_rotor_speed: config.rotor_omega * controls.throttle.clamp(0.0, 1.0),
            steps,
        }
    }
}

/// A flight controller bound to one rigid body.
///
/// Holds the rotor/step/environment configuration, the current pilot controls, an
/// optional principal-inertia override and a step counter; everything else is
/// recomputed per call so nothing can go stale. Construction validates the
/// configuration once ([`FlightConfig::valid`]); every later setter validates its
/// own input.
///
/// The inertia override is the one piece of airframe data the configuration cannot
/// carry (it mirrors a published C struct with no inertia field), so a host that
/// knows the body's real tensor stores it here instead of letting the trim solver
/// fall back to [`airframe_principal_inertia`]'s thin-disc estimate. It survives
/// controller steps and control changes; it is not part of the world archive (the
/// archive stores [`FlightConfig`] only, and the override is runtime state like the
/// controls and the step counter).
#[derive(Clone, Debug)]
pub struct FlightController {
    config: FlightConfig,
    controls: FlightControls,
    steps: u64,
    principal_inertia: Option<Vector>,
}

impl FlightController {
    /// Create a controller for a validated configuration.
    ///
    /// Returns `None` for a configuration the flight model would refuse (see
    /// [`FlightConfig::valid`]) instead of storing one that silently produces no
    /// force later.
    pub fn new(config: FlightConfig) -> Option<Self> {
        if !config.valid() {
            return None;
        }
        Some(Self {
            config,
            controls: FlightControls::default(),
            steps: 0,
            principal_inertia: None,
        })
    }

    /// The configuration this controller was created with.
    pub fn config(&self) -> FlightConfig {
        self.config
    }

    /// The pilot controls currently applied.
    pub fn controls(&self) -> FlightControls {
        self.controls
    }

    /// Replace the pilot controls. `false` (and nothing written) when a channel
    /// is not finite — [`FlightControls::valid`]'s domain.
    pub fn set_controls(&mut self, controls: FlightControls) -> bool {
        if !controls.valid() {
            return false;
        }
        self.controls = controls;
        true
    }

    /// How many steps this controller has advanced the body.
    pub fn steps(&self) -> u64 {
        self.steps
    }

    /// The principal-inertia override this controller holds, in kg·m² on the body
    /// axes: `x` roll, `y` pitch, `z` yaw.
    ///
    /// `None` means no override is stored, i.e. the trim solver falls back to
    /// [`airframe_principal_inertia`]'s estimate. This reads the **stored** value,
    /// not the value in effect; [`Self::effective_principal_inertia`] answers the
    /// second question.
    pub fn principal_inertia(&self) -> Option<Vector> {
        self.principal_inertia
    }

    /// Store a principal-inertia override, replacing any previous one.
    ///
    /// Returns `false` — and stores nothing — when a component is not finite or
    /// not strictly positive ([`principal_inertia_valid`]). That is the whole
    /// domain of a principal tensor: the trim residual divides a moment by it, and
    /// a zero or negative axis would make the division meaningless instead of
    /// merely wrong. The setter refuses such a tensor at the door so a later trim
    /// cannot fail for a reason the host no longer remembers.
    ///
    /// An override only affects the angular residual of a
    /// [`FlightTarget::LevelFlight`] trim ([`Self::trim`]); hover reports a zero
    /// angular residual by construction.
    pub fn set_principal_inertia(&mut self, inertia: Vector) -> bool {
        if !principal_inertia_valid(inertia) {
            return false;
        }
        self.principal_inertia = Some(inertia);
        true
    }

    /// Drop the principal-inertia override, returning the trim solver to the
    /// airframe estimate.
    ///
    /// `true` when an override was stored and removed, `false` when there was
    /// nothing to clear. Both leave the controller with no override, which is why
    /// clearing is idempotent rather than an error.
    pub fn clear_principal_inertia(&mut self) -> bool {
        self.principal_inertia.take().is_some()
    }

    /// The principal inertia a trim of this controller uses for a body of `mass`:
    /// the override when one is stored, otherwise
    /// [`airframe_principal_inertia`]'s thin-disc estimate.
    ///
    /// `None` means neither is available — no override and an estimate the mass or
    /// rotor radius cannot support (non-positive mass, a degenerate radius, an
    /// overflowing `m·R²`). The C entry that publishes this answers `0` for that
    /// case instead of inventing a tensor.
    pub fn effective_principal_inertia(&self, mass: f64) -> Option<Vector> {
        match self.principal_inertia {
            Some(inertia) => Some(inertia),
            None => airframe_principal_inertia(mass, &self.config.rotor),
        }
    }

    /// Evaluate the force/moment totals at the body's current state **without
    /// advancing it**.
    ///
    /// `None` when the flight model refuses the state: a zero-mass body (Rapier
    /// reports `0` for a fixed body), a **stopped rotor** (`throttle == 0` makes the
    /// applied angular speed zero, and the blade-element model refuses a
    /// non-positive speed instead of dividing by it), or any other value the model
    /// has left its domain. A fresh controller therefore holds zeroed controls and
    /// cannot be evaluated until a throttle is set — which is why the C entry
    /// documents it rather than letting a host discover it as "the controller is
    /// broken".
    pub fn evaluate(&self, body: &RigidBody) -> Option<FlightReport> {
        let state = RigidBodyState::from_body(body);
        let airfoil = default_airfoil(&self.config.rotor);
        let atmosphere = self.config.atmosphere();
        let gravity = self.config.gravity();
        let dynamics = total_forces_and_moments(
            &state,
            &self.config.rotor,
            &self.config.tail_rotor,
            &atmosphere,
            &gravity,
            &self.controls,
            self.config.rotor_omega,
            self.config.flat_plate_area,
            self.config.tail_boom,
            &airfoil,
            self.config.stations,
        )?;
        Some(FlightReport::assemble(
            dynamics,
            state.mass,
            &self.config,
            &self.controls,
            self.steps,
        ))
    }

    /// Advance the body by exactly one configured timestep and report it.
    ///
    /// The step is [`simulate_one_step`]: semi-implicit Euler on the linear
    /// channels, body-frame Euler on the angular ones. `None` when the model
    /// refuses the step; the body is then left untouched and the counter does
    /// not move.
    pub fn step(&mut self, body: &mut RigidBody) -> Option<FlightReport> {
        let airfoil = default_airfoil(&self.config.rotor);
        let atmosphere = self.config.atmosphere();
        let gravity = self.config.gravity();
        let step = self.config.step_config();
        let mass = body.mass();
        let dynamics = simulate_one_step(
            body,
            &self.config.rotor,
            &self.config.tail_rotor,
            &atmosphere,
            &gravity,
            &self.controls,
            &step,
            &airfoil,
        )?;
        self.steps = self.steps.saturating_add(1);
        Some(FlightReport::assemble(
            dynamics,
            mass,
            &self.config,
            &self.controls,
            self.steps,
        ))
    }

    /// Solve the trim for `target` with this controller's rotor, step and
    /// environment configuration.
    ///
    /// The mass and the altitude come from the target (the Rust solver takes
    /// them explicitly, it does not read them off the body): trimming asks "what
    /// controls balance *this* mass at *this* altitude", which is a question
    /// about the aircraft, not about where it happens to be flying. The tail
    /// boom of the configuration is the lever arm the anti-torque force is
    /// derived from, so the trimmed point cancels the main-rotor torque instead
    /// of fighting a lateral force derived from it.
    ///
    /// The angular residual the answer reports is an acceleration in rad/s²:
    /// `I⁻¹ · moment_body`, with `I` the principal inertia this controller holds —
    /// the override set through [`Self::set_principal_inertia`] when there is one,
    /// otherwise the estimate [`super::trim::airframe_principal_inertia`] derives
    /// from the target mass and the main-rotor radius (the configuration has no
    /// inertia field, because it mirrors the published C struct). A host whose body
    /// has different mass properties gets a proportionally different residual, not
    /// an arbitrary one; [`super::trim::trim_residual`] evaluates the same quantity
    /// against an explicit inertia.
    pub fn trim(&self, target: FlightTarget) -> Result<TrimControls, TrimError> {
        let atmosphere = self.config.atmosphere();
        let gravity = self.config.gravity();
        Trimmer::trim_with_inertia(
            &target,
            &self.config.rotor,
            &self.config.tail_rotor,
            &atmosphere,
            &gravity,
            self.config.rotor_omega,
            self.config.flat_plate_area,
            self.config.tail_boom,
            self.config.stations,
            self.principal_inertia,
        )
    }
}

/// Whether a trim answer meets the solver's own stop tolerance.
///
/// [`FlightController::trim`] forwards [`Trimmer::trim`], and that function
/// returns `Ok` even when it exhausts its iteration budget: the returned
/// [`TrimControls`] is then the last iterate, with a residual that can be orders
/// of magnitude above the tolerance it stopped looking for. "The solver answered"
/// and "the answer is a converged trim" are therefore two facts, and this is the
/// predicate for the second one. The C ABI uses it so a host is not told
/// "converged" when the solver merely gave up; a host that wants the best answer
/// anyway reads the residual out of the report.
///
/// A hover trim on a real airframe does reach this tolerance now that the
/// anti-torque force is derived from the boom lever arm and the lateral cyclic
/// trims it; the predicate stays because an unusable rotor or an extreme mass can
/// still exhaust the iteration budget.
///
/// The two residuals are the same two accelerations the solver drives to zero:
/// `residual_lin` in m/s² and `residual_ang` in rad/s² (`I⁻¹ · moment_body` against
/// the airframe's principal inertia — the controller's override when one is set,
/// otherwise [`super::trim::airframe_principal_inertia`]'s estimate, see
/// [`FlightController::trim`]).
/// Because the angular residual is a real acceleration rather than a torque divided
/// by a placeholder constant, one tolerance is comparable across airframes: a
/// heavier or larger aircraft is allowed the same angular acceleration, which is
/// exactly what "the state is not rotating any faster than this" means.
pub fn trim_converged(trim: &TrimControls) -> bool {
    trim.residual_lin <= super::trim::TOLERANCE_LINEAR
        && trim.residual_ang <= super::trim::TOLERANCE_ANGULAR
}
