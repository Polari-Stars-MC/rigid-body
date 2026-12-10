//! `flight::dynamics` — 6-DOF flight-dynamics force/moment synthesis and
//! one-step integration for a single rotorcraft `RigidBody`.
//!
//! This is the Rapier-touching integration layer that the
//! `mps_formula::rotor` pure-computation functions feed into.  One call to
//! [`simulate_one_step`] extracts the body's state (translation, linear
//! velocity, angular velocity, rotation), evaluates rotor + atmosphere +
//! gravity totals, and advances the body one semi-implicit Euler step.
//!
//! ## Force architecture
//!
//! Convention: the rotor thrust axis is the body's **+z** axis.  The
//! `FlightControls` carry collective, cyclic (longitudinal + lateral),
//! tail-rotor collective, and a yaw pedal; they produce world-frame forces
//! and a body-frame torque which are added to gravity and the airframe's
//! translational drag.  The body's principal inertia is used to convert
//! body-frame torque into angular-velocity increment `Δω = I⁻¹·τ·dt`.
//!
//! ## The tail rotor and its lever arm
//!
//! The tail rotor's anti-torque force acts at the **tail boom**, `tail_boom`
//! metres aft of the centre of gravity (body `-x`), with its thrust axis along
//! body `+y`.  The moment that force produces about the centre of gravity is
//! therefore `r × F = -boom · T` about body `z`, which cancels the main rotor's
//! reaction torque `+Q` exactly when `T = Q / boom`.
//!
//! The lever arm is the **boom**, not the tail rotor's own radius: using the
//! radius (the model before this one) overstates the force by `boom /
//! tail_radius` - a factor of about five on a real airframe - so a few hundred
//! N·m of main-rotor torque became a multi-kN lateral force that no collective
//! setting could trim.
//!
//! ### Sources
//!
//! - Leishman, *Principles of Helicopter Aerodynamics*, §6 (rotor-body
//!   coupling), §8 (flight dynamics).
//! - Johnson, *Helicopter Theory*, §15 (equations of motion).

use super::{Atmosphere, Gravity, body_to_world, world_to_body};
use mps_formula::rotor::{
    BladeElementResult, LinearAirfoil, PitchDistribution, RotorParams, blade_element::Airfoil,
    compute_rotor_forces, rotor_climb_power, rotor_figure_of_merit, rotor_flat_plate_area,
    rotor_forward_induced_velocity, rotor_hover_induced_velocity, rotor_parasite_power,
    rotor_profile_power, rotor_total_power,
};
use rapier3d::prelude::{RigidBody, Rotation, Vector};

/// Pilot / control inputs.  All angles in rad; the collector is in m or
/// dimensionless depending on the airframe model.  The convention here is
/// the classical helicopter 4-channel set:
///
/// | field | meaning |
/// |---|---|
/// | `collective` | main-rotor collective pitch (rad) — lifts the aircraft |
/// | `cyclic_lon` | longitudinal cyclic pitch (rad) — pitches nose up/down |
/// | `cyclic_lat` | lateral cyclic pitch (rad) — rolls left/right |
/// | `tail_collective` | tail-rotor collective (rad) — yaw control / anti-torque |
/// | `throttle` | engine throttle setting `[0,1]`; sets main-rotor `ω` as `ω₀·throttle` |
#[derive(Clone, Copy, Debug, Default)]
pub struct FlightControls {
    pub collective: f64,
    pub cyclic_lon: f64,
    pub cyclic_lat: f64,
    pub tail_collective: f64,
    pub throttle: f64,
}

impl FlightControls {
    /// Validate: collective and cyclic are finite; throttle is `[0,1]`-ish
    /// (clamped to that range by the user, we reject only non-finite).
    pub fn valid(&self) -> bool {
        self.collective.is_finite()
            && self.cyclic_lon.is_finite()
            && self.cyclic_lat.is_finite()
            && self.tail_collective.is_finite()
            && self.throttle.is_finite()
    }
}

/// Snapshot of a Rapier `RigidBody`'s 6-DOF state as the integrator sees it.
///
/// Hand-built (no allocation) so the per-step inner loop stays heap-free.
/// The body-frame linear velocity `v_body` is `world_to_body(rotation, linvel)`
/// because rotor aerodynamics are naturally body-frame quantities.
#[derive(Clone, Copy, Debug, Default)]
pub struct RigidBodyState {
    pub position: Vector,
    pub linvel_world: Vector,
    pub angvel_body: Vector,
    pub rotation: Rotation,
    pub mass: f64,
}

impl RigidBodyState {
    /// Read the 6-DOF state from a Rapier `RigidBody` (`&mut` because we may
    /// wake it later; here it's read-only).
    pub fn from_body(body: &RigidBody) -> Self {
        let rotation = *body.rotation();
        let linvel_world = body.linvel();
        // rapier3d-f64 `angvel()` returns an `AngVector` (a `Vector` alias);
        // for a 3-D body the angular velocity lives in the local frame.
        let angvel_body = Vector::new(body.angvel().x, body.angvel().y, body.angvel().z);
        let mass = body.mass();
        Self {
            position: body.translation(),
            linvel_world,
            angvel_body,
            rotation,
            mass,
        }
    }

    /// Body-frame linear velocity (⋔ of the world-frame velocity by the
    /// inverse rotation).
    pub fn linvel_body(&self) -> Vector {
        world_to_body(&self.rotation, self.linvel_world)
    }
}

/// Aggregated force/moment report from one flight-dynamics evaluation.
/// Useful for tests and for instrumenting the trim solver.
#[derive(Clone, Copy, Debug, Default)]
pub struct FlightDynamics {
    pub force_world: Vector,
    pub moment_body: Vector,
    pub rotor_thrust: f64,
    pub rotor_torque: f64,
    pub induced_velocity: f64,
    pub total_power: f64,
}

/// Compute the aggregated force/moment on a rotorcraft body for one step,
/// using momentum theory for the induced velocity and BET for the rotor
/// forces.  `flat_plate_area` is the airframe equivalent flat-plate area
/// `f = S·C_d` (m²) — supply `0` to neglect parasite drag — and `tail_boom` is
/// the distance from the centre of gravity to the tail rotor (m), i.e. the lever
/// arm its anti-torque force acts on.
///
/// The main rotor's thrust axis is the body **+z**; the tail rotor's thrust
/// axis is the body **+y**, applied at the tail boom (body `-x`, `tail_boom`
/// metres aft) so that it produces the `-Q` moment that cancels the main
/// rotor's reaction torque.  `rotor_omega` is the nominal main-rotor angular
/// speed (rad/s) at full throttle; the actual `ω` is
/// `rotor_omega · max(0, throttle)`.
#[allow(clippy::too_many_arguments)]
pub fn total_forces_and_moments(
    state: &RigidBodyState,
    rotor: &RotorParams,
    tail_rotor: &RotorParams,
    atmosphere: &dyn Atmosphere,
    gravity: &dyn Gravity,
    controls: &FlightControls,
    rotor_omega: f64,
    flat_plate_area: f64,
    tail_boom: f64,
    airfoil: &dyn Airfoil,
    stations: u32,
) -> Option<FlightDynamics> {
    if !state.mass.is_finite()
        || state.mass <= 0.0
        || !rotor.valid()
        || !tail_rotor.valid()
        || !controls.valid()
        || !rotor_omega.is_finite()
        || rotor_omega <= 0.0
        || !tail_boom.is_finite()
        || tail_boom <= 0.0
    {
        return None;
    }
    let rho = atmosphere.density(state.position.z)?;
    let g_vec = gravity.gravity_vector(state.position.z);
    let omega = rotor_omega * controls.throttle.clamp(0.0, 1.0);

    // Body-frame wind (assume steady air, no wind vector yet): body-frame
    // forward speed along +x, vertical along +z; the rotor inflow is
    // perpendicular to the disk → along body +z, opposite to thrust.
    let v_body = state.linvel_body();
    // axial component of free stream along the thrust axis (+z body)
    let axial = v_body.z;
    let horizontal = (v_body.x * v_body.x + v_body.y * v_body.y).sqrt();

    // --- Main rotor induced velocity via momentum theory ------------------
    let thrust_guess = state.mass * (g_vec).length(); // hover guess
    let v_i = rotor_forward_induced_velocity(thrust_guess, rho, rotor.radius, axial)?;
    // BET integration for the main rotor (uniform collective pitch; cyclic
    // is modelled as a tilt of the thrust vector in body frame handled
    // below — the BEM sweep itself is rotationally symmetric here).
    let main_pitch = PitchDistribution::Uniform {
        theta: controls.collective,
    };
    let bem: BladeElementResult =
        compute_rotor_forces(rotor, v_i, omega, rho, &main_pitch, airfoil, stations)?;
    // Body-frame main rotor force: thrust along +z, tilt by cyclic.
    // Cyclic longitudinal (pitch nose-up) tilts the thrust forward → +x body
    // negative cyclic_lon tilts it back.  Lateral cyclic rolls the disk.
    let main_thrust_body = bem.thrust;
    let main_force_body = Vector::new(
        main_thrust_body * (-controls.cyclic_lon),
        main_thrust_body * (-controls.cyclic_lat),
        main_thrust_body,
    );
    // hub moment ≈ thrust × hinge offset × cyclic (body frame); sign matches
    // the standard hinge-offset formula `M = T·e·θ_c` (Leishman §4.12).
    let e = rotor.hinge_offset;
    let main_moment_body = Vector::new(
        main_thrust_body * e * controls.cyclic_lon,
        main_thrust_body * e * controls.cyclic_lat,
        bem.torque, // +Q rotor torque about thrust axis
    );

    // --- Tail rotor ------------------------------------------------------
    // The anti-torque force is derived from the moment it has to produce, so it
    // divides by the *boom* - the arm between the centre of gravity and the tail
    // rotor - and not by the rotor's own radius: `T = Q / boom`.  It is then
    // applied at the boom, and the moment follows from `r × F`.
    //
    // The tail rotor is a small propeller; we use momentum theory directly for
    // its induced velocity (single call, uncoupled to the main rotor's).
    let tail_thrust_anti_torque = bem.torque / tail_boom;
    let _v_i_tail = rotor_hover_induced_velocity(tail_thrust_anti_torque, rho, tail_rotor.radius)?;
    // The pilot's tail collective scales the anti-torque thrust: `0.0` is the
    // trimmed point (`T = Q / boom`, so the yaw moment cancels) and `-1.0` takes
    // the tail rotor out of the loop altogether.
    let sigma_t = 1.0 + controls.tail_collective;
    // Station `boom` metres aft of the centre of gravity; thrust along body +y
    // gives `r × F = (0, 0, -boom·T)`, i.e. `-Q` about the yaw axis.
    let tail_station_body = Vector::new(-tail_boom, 0.0, 0.0);
    let tail_force_body = Vector::new(0.0, tail_thrust_anti_torque * sigma_t, 0.0);
    let tail_moment_body = tail_station_body.cross(tail_force_body);

    // --- Airframe parasite drag (body frame) ------------------------------
    let parasite_drag_body = if flat_plate_area > 0.0 && horizontal > 1.0e-6 {
        let q = 0.5 * rho * v_body.x * v_body.x * v_body.x.signum();
        let fx = -q * flat_plate_area;
        Vector::new(fx, 0.0, 0.0)
    } else {
        Vector::ZERO
    };

    // --- Combine ---------------------------------------------------------
    let force_body = main_force_body + tail_force_body + parasite_drag_body;
    let moment_body = main_moment_body + tail_moment_body;
    // Gravity (world frame).
    let gravity_force_world = g_vec * state.mass;
    let main_force_world = body_to_world(&state.rotation, force_body);

    let force_world = main_force_world + gravity_force_world;
    // moment stays in body frame (Euler's equation): Δω = I⁻¹·(τ − ω × Iω)·dt

    // --- Power accounting -------------------------------------------------
    let induced_p = bem.induced_power;
    let profile_p = rotor_profile_power(rotor, rho, omega).unwrap_or(bem.profile_power);
    let climb_p = rotor_climb_power(bem.thrust, axial).unwrap_or(0.0);
    let parasite_p = rotor_parasite_power(rho, horizontal, flat_plate_area).unwrap_or(0.0);
    let total_p = rotor_total_power(induced_p, profile_p, climb_p, parasite_p).unwrap_or(0.0);

    // Figure of merit is available for instrumentation; we expose per-step
    // power sums rather than FM (which the caller may form themselves).
    let _ = rotor_figure_of_merit(induced_p, total_p.max(1.0e-9));

    Some(FlightDynamics {
        force_world,
        moment_body,
        rotor_thrust: bem.thrust,
        rotor_torque: bem.torque,
        induced_velocity: v_i,
        total_power: total_p,
    })
}

/// Advance a rotorcraft `RigidBody` one time-step `dt` using the
/// aggregated flight-dynamics forces and moments.
///
/// Semi-implicit Euler (`v += a·dt; x += v·dt`) on the linear channels;
/// body-frame angular momentum update `ω += I⁻¹·τ·dt` (coriolis-like
/// gyroscopic `ω × Iω` term neglected for the per-step convention — the
/// flight envelope where it matters is small for a small UAV/rotorcraft;
/// callers wanting gyroscopic forces should hook the Rapier force pipeline).
///
/// Per-step configuration for [`simulate_one_step`]: the scalar/setup
/// parameters that don't change across the integration step.
pub struct StepConfig {
    /// Main-rotor angular speed (rad/s).
    pub rotor_omega: f64,
    /// Reference flat-plate area (m²) for the airframe.
    pub flat_plate_area: f64,
    /// Distance from the centre of gravity to the tail rotor (m), the lever arm
    /// of the anti-torque force; must be finite and positive.
    pub tail_boom: f64,
    /// Integration timestep (s).
    pub dt: f64,
    /// Number of blade-element stations used by the rotor model.
    pub stations: u32,
}

/// Returns the `FlightDynamics` report so tests and the trim solver can
/// inspect the per-step force totals.
pub fn simulate_one_step(
    body: &mut RigidBody,
    rotor: &RotorParams,
    tail_rotor: &RotorParams,
    atmosphere: &dyn Atmosphere,
    gravity: &dyn Gravity,
    controls: &FlightControls,
    cfg: &StepConfig,
    airfoil: &dyn Airfoil,
) -> Option<FlightDynamics> {
    let dt = cfg.dt;
    if !dt.is_finite() || dt <= 0.0 {
        return None;
    }
    let state = RigidBodyState::from_body(body);
    let report = total_forces_and_moments(
        &state,
        rotor,
        tail_rotor,
        atmosphere,
        gravity,
        controls,
        cfg.rotor_omega,
        cfg.flat_plate_area,
        cfg.tail_boom,
        airfoil,
        cfg.stations,
    )?;

    // Linear: semi-implicit Euler.
    let a = report.force_world / state.mass;
    let v_new = body.linvel() + a * dt;
    let x_new = body.translation() + v_new * dt;
    body.set_linvel(v_new, true);
    body.set_translation(x_new, true);

    // Angular: body-frame Euler equation Δω = I⁻¹·τ·dt. Use the body's
    // principal inertia (rapier stores it as `principal_inertia()` on the
    // local mass props; we read via the mass-props accessor).
    let mprops = body.mass_properties();
    let p = mprops.local_mprops.principal_inertia();
    let i_vec = Vector::new(p.x.max(1.0e-12), p.y.max(1.0e-12), p.z.max(1.0e-12));
    let domega = Vector::new(
        report.moment_body.x / i_vec.x,
        report.moment_body.y / i_vec.y,
        report.moment_body.z / i_vec.z,
    ) * dt;
    // Rapier's angvel for a 3-D body is reported in the local frame already;
    // update it in the local frame.
    let w = body.angvel();
    let w_new = Vector::new(w.x + domega.x, w.y + domega.y, w.z + domega.z);
    body.set_angvel(w_new, true);

    // Orientation: apply Δθ = ω·dt as a quaternion increment. Rapier's
    // `from_scaled_axis` accepts the full rotation vector and performs the
    // half-angle conversion internally.
    let dtheta = Vector::new(w_new.x * dt, w_new.y * dt, w_new.z * dt);
    let dq = rapier3d::prelude::Rotation::from_scaled_axis(dtheta);
    let current = *body.rotation();
    let new_rot = current * dq;
    body.set_rotation(new_rot, true);

    Some(report)
}

/// Flat-plate-airframe convenience wrapper around
/// [`rotor_flat_plate_area`] — callers that have `S` and `C_d` separately.
pub fn flat_plate_area(reference_area: f64, drag_coefficient: f64) -> Option<f64> {
    rotor_flat_plate_area(reference_area, drag_coefficient)
}

/// A convenience airfoil builder — the default [`LinearAirfoil`] polar for
/// the main rotor of a small UAV, derived from `RotorParams`.
pub fn default_airfoil(rotor: &RotorParams) -> LinearAirfoil {
    LinearAirfoil::from_rotor(rotor)
}

/// Standard gravity used only to turn specific impulse (s) into exhaust speed.
/// This finite burn does not call the impulsive Tsiolkovsky equation.
const STANDARD_GRAVITY: f64 = 9.80665;

/// One finite-burn step of a variable-mass rocket.
///
/// `mass` and `dry_mass` are kilograms, `specific_impulse` is seconds,
/// `mass_flow` is kg/s (positive when propellant is leaving the vehicle),
/// `thrust_direction` is a world- or body-frame direction that is normalised
/// here, and `dt` is seconds.
///
/// Propellant consumed this step is `min(mass_flow * dt, max(mass - dry_mass, 0))`.
/// Once nothing remains above dry mass, thrust and the velocity increment are
/// both zero and the returned mass is the current mass (already dry, so it
/// stays at dry mass). Exhaust speed is `specific_impulse * 9.80665`. The
/// actual flow is consumed mass over `dt`, thrust is that flow times exhaust
/// speed, and the velocity increment uses the step's average mass
/// `mass - consumed / 2`:
///
/// `delta_v = (thrust / average_mass) * dt * unit(thrust_direction)`.
///
/// Returns `None` when any input is non-finite, `dry_mass` is negative or
/// greater than `mass`, `mass_flow` or `specific_impulse` is negative, `dt` is
/// not strictly positive, or `thrust_direction` is the zero vector. This
/// function does not read or write a rigid body.
pub fn rocket_burn_step(
    mass: f64,
    dry_mass: f64,
    specific_impulse: f64,
    mass_flow: f64,
    thrust_direction: Vector,
    dt: f64,
) -> Option<(f64, Vector)> {
    if !mass.is_finite()
        || !dry_mass.is_finite()
        || !specific_impulse.is_finite()
        || !mass_flow.is_finite()
        || !thrust_direction.x.is_finite()
        || !thrust_direction.y.is_finite()
        || !thrust_direction.z.is_finite()
        || !dt.is_finite()
        || dry_mass < 0.0
        || dry_mass > mass
        || mass_flow < 0.0
        || specific_impulse < 0.0
        || dt <= 0.0
    {
        return None;
    }
    let direction_length = thrust_direction.length();
    if direction_length == 0.0 || !direction_length.is_finite() {
        return None;
    }
    let unit = thrust_direction / direction_length;
    let available = (mass - dry_mass).max(0.0);
    let consumed = (mass_flow * dt).min(available);
    let new_mass = mass - consumed;
    if consumed == 0.0 {
        return Some((new_mass, Vector::ZERO));
    }
    let exhaust_speed = specific_impulse * STANDARD_GRAVITY;
    let actual_flow = consumed / dt;
    let thrust = actual_flow * exhaust_speed;
    let average_mass = mass - consumed * 0.5;
    if !average_mass.is_finite() || average_mass <= 0.0 || !thrust.is_finite() {
        return None;
    }
    let delta_v = unit * ((thrust / average_mass) * dt);
    if !new_mass.is_finite()
        || !delta_v.x.is_finite()
        || !delta_v.y.is_finite()
        || !delta_v.z.is_finite()
    {
        return None;
    }
    Some((new_mass, delta_v))
}

/// One finite-burn step whose exhaust speed includes nozzle back-pressure.
///
/// Shares every mass, flow and average-mass rule of [`rocket_burn_step`]. The
/// ideal exhaust speed is still `specific_impulse * 9.80665`. When this step
/// actually consumes propellant, that speed is passed to
/// [`mps_formula::spaceflight::nozzle_exit_velocity`] together with
/// `exit_pressure` (Pa), `ambient_pressure` (Pa), `exit_area` (m²) and the
/// actual flow (`consumed / dt`). The returned effective speed replaces the
/// ideal speed in thrust and `delta_v`. Matched pressures (`p_e == p_a`)
/// therefore reproduce [`rocket_burn_step`] exactly. A higher ambient pressure
/// reduces the effective speed and the velocity increment.
///
/// A dry step (consumed mass is zero) does not call the nozzle formula: thrust
/// and the velocity increment are zero, as in [`rocket_burn_step`]. `None` from
/// the nozzle formula, or any invalid input that [`rocket_burn_step`] already
/// rejects, makes this function return `None`. This function does not read or
/// write a rigid body.
pub fn rocket_burn_step_with_nozzle(
    mass: f64,
    dry_mass: f64,
    specific_impulse: f64,
    mass_flow: f64,
    thrust_direction: Vector,
    dt: f64,
    exit_pressure: f64,
    ambient_pressure: f64,
    exit_area: f64,
) -> Option<(f64, Vector)> {
    if !exit_pressure.is_finite() || !ambient_pressure.is_finite() || !exit_area.is_finite() {
        return None;
    }
    if !mass.is_finite()
        || !dry_mass.is_finite()
        || !specific_impulse.is_finite()
        || !mass_flow.is_finite()
        || !thrust_direction.x.is_finite()
        || !thrust_direction.y.is_finite()
        || !thrust_direction.z.is_finite()
        || !dt.is_finite()
        || dry_mass < 0.0
        || dry_mass > mass
        || mass_flow < 0.0
        || specific_impulse < 0.0
        || dt <= 0.0
    {
        return None;
    }
    let direction_length = thrust_direction.length();
    if direction_length == 0.0 || !direction_length.is_finite() {
        return None;
    }
    let unit = thrust_direction / direction_length;
    let available = (mass - dry_mass).max(0.0);
    let consumed = (mass_flow * dt).min(available);
    let new_mass = mass - consumed;
    if consumed == 0.0 {
        return Some((new_mass, Vector::ZERO));
    }
    let ideal_exhaust_speed = specific_impulse * STANDARD_GRAVITY;
    let actual_flow = consumed / dt;
    let exhaust_speed = mps_formula::spaceflight::nozzle_exit_velocity(
        ideal_exhaust_speed,
        exit_pressure,
        ambient_pressure,
        exit_area,
        actual_flow,
    )?;
    let thrust = actual_flow * exhaust_speed;
    let average_mass = mass - consumed * 0.5;
    if !average_mass.is_finite() || average_mass <= 0.0 || !thrust.is_finite() {
        return None;
    }
    let delta_v = unit * ((thrust / average_mass) * dt);
    if !new_mass.is_finite()
        || !delta_v.x.is_finite()
        || !delta_v.y.is_finite()
        || !delta_v.z.is_finite()
    {
        return None;
    }
    Some((new_mass, delta_v))
}

/// Apply one finite burn to a pure mass and velocity, without a rigid body.
///
/// Calls [`rocket_burn_step`] and adds its velocity increment to `velocity`.
/// That increment is already a [`Vector`], the same type as `velocity`, so the
/// two are added directly. Returns `(new_mass, velocity + delta_v)`.
///
/// Returns `None` when [`rocket_burn_step`] returns `None`. This function does
/// not call `set_linvel` or `set_body_mass`. The caller writes the returned
/// mass and velocity onto a rigid body if it wants to.
pub fn apply_burn_to_state(
    mass: f64,
    velocity: Vector,
    dry_mass: f64,
    isp: f64,
    mass_flow: f64,
    direction: Vector,
    dt: f64,
) -> Option<(f64, Vector)> {
    let (new_mass, delta_v) = rocket_burn_step(mass, dry_mass, isp, mass_flow, direction, dt)?;
    let new_velocity = velocity + delta_v;
    if !new_velocity.x.is_finite() || !new_velocity.y.is_finite() || !new_velocity.z.is_finite() {
        return None;
    }
    Some((new_mass, new_velocity))
}
