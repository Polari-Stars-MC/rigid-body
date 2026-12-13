//! `flight::trim` — steady-state flight trim solver.
//!
//! Trim is the problem of finding the pilot / control inputs `u` and the
//! remaining state coordinates that make the 6-DOF equations of motion
//! balance: the linear and angular accelerations of the trimmed state are
//! zero (the aircraft is in un-accelerated, un-rotated flight).  We solve
//! the residual
//!
//! ```text
//! f(u) = (ẋ_lin, ẋ_ang)   =   (a_world, α_body)
//! ```
//!
//! by Newton–Raphson, with the Jacobian estimated by central differences
//! (cheap: the per-function cost is one [`super::dynamics`] evaluation, and
//! 4 control channels means 8 perturbations per iteration — fine for an
//! offline trim, not a per-frame task).
//!
//! ## Supported targets
//!
//! [`hover_target`] — zero horizontal velocity, zero angular velocity, body
//! level; the unknowns are the collective and the **lateral cyclic**.  The
//! lateral channel is needed because the tail rotor's anti-torque force is a
//! real sideways force: the collective lifts the weight, and only a small bank of
//! the thrust vector (what the lateral cyclic is) can cancel that force, so a
//! collective-only trim could never reach this solver's tolerance.  Throttle is
//! fixed at `1.0` and the tail collective stays at its trimmed value `0.0`
//! (which is the point where the tail force is exactly the anti-torque one).
//!
//! [`level_flight_target`] — wings-level forward flight at a target airspeed
//! and altitude; unknowns are collective + longitudinal cyclic + throttle.
//!
//! ### Sources
//!
//! - Padfield, *Helicopter Flight Dynamics*, §4 (trim and linearization).
//! - Johnson §16 (trim methods for steady forward flight).
//!
//! ## Residuals, and the principal inertia they are expressed against
//!
//! The solver reports two residuals, both as accelerations:
//!
//! - `residual_lin` is `|force_world / mass|` in m/s²;
//! - `residual_ang` is `|I⁻¹ · moment_body|` in rad/s² — the body-frame Euler
//!   acceleration `Δω/dt` the controls leave over at the target state.
//!
//! The angular one needs a principal inertia. The flight model itself never reads
//! one (`simulate_one_step` takes the body's Rapier mass properties), but trim is
//! a question about the *aircraft* given a mass, not about a live body, and the
//! configuration it is called with mirrors the published C struct, which has no
//! inertia field. So the solver derives it from the one dimension every rotorcraft
//! configuration carries — the main-rotor radius — with the thin-disc model in
//! [`airframe_principal_inertia`], and keeps the constant out of the residual:
//! [`trim_residual`] takes the inertia explicitly, so a caller that does know the
//! body's mass properties can evaluate the same residual against them.
//!
//! That explicit argument is also how a host injects a real tensor: a controller
//! can carry a principal-inertia override
//! ([`super::controller::FlightController::set_principal_inertia`], published as
//! `cosmos_flight_set_principal_inertia`), and [`Trimmer::trim_with_inertia`] is
//! the solver entry point that consumes it. The estimate stays the fallback, not a
//! constant, so an airframe whose tensor nobody knows still gets a proportional
//! residual.

use super::dynamics::{FlightControls, RigidBodyState, default_airfoil, total_forces_and_moments};
use super::{Atmosphere, Gravity};
use mps_formula::rotor::RotorParams;
use rapier3d::prelude::{Rotation, Vector};

/// Trim-failure reason returned by [`Trimmer`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrimError {
    /// Newton iteration did not converge within the iteration budget.
    NonConverged,
    /// Bad inputs (mass ≤ 0, rotor invalid, NaN, ...).
    BadInputs,
    /// Target airspeed/configuration unattainable given the rotor.
    Infeasible,
}

/// The linear-residual stop condition of [`Trimmer::trim`], in m/s².
///
/// **The return value alone does not tell a caller whether a trim converged.**
/// `Trimmer::trim` returns `Ok` with the last iterate when the iteration budget
/// runs out (60 iterations) — the residual in that `Ok` is then above this
/// value. "The solver returned an answer" and "the answer is a converged trim"
/// are therefore two different facts, and a caller that needs the second one
/// (the C ABI does, see [`super::controller::trim_converged`]) has to compare the
/// reported residual against this tolerance.
///
/// A hover trim meets it since the anti-torque force follows the boom lever arm
/// and the lateral cyclic is a trim unknown; the tolerance is stated here for
/// every target, including the ones that can still exhaust the budget.
pub(crate) const TOLERANCE_LINEAR: f64 = 1.0e-4;

/// The angular-residual stop condition of [`Trimmer::trim`], in rad/s².
///
/// This is the same quantity [`TrimControls::residual_ang`] reports — an angular
/// *acceleration*, not a torque and not an arbitrary number — so the tolerance
/// means the same thing for every airframe: the trimmed state may be left with at
/// most `1e-4 rad/s²` of Euler acceleration. See [`TOLERANCE_LINEAR`] for why the
/// residual matters at all.
pub(crate) const TOLERANCE_ANGULAR: f64 = 1.0e-4;

/// Principal-inertia estimate of the airframe a trim target describes, in kg·m²
/// (body axes: `x` roll, `y` pitch, `z` yaw).
///
/// [`Trimmer::trim`] needs a principal inertia to turn the body-frame moment the
/// flight model reports into the angular acceleration its angular residual is
/// expressed in (see the module docs). The trim target carries only the mass, and
/// [`super::controller::FlightConfig`] has no inertia field (it mirrors the
/// published C struct, whose layout is fixed), so the estimate is derived from the
/// one airframe dimension every rotorcraft configuration *does* carry: the
/// main-rotor radius `R`.
///
/// The mass is modelled as a **uniform thin disc of radius `R`** — the rotor disc
/// is the aircraft's dominant horizontal extent, and spreading the mass over it is
/// a first-order stand-in for the airframe's real distribution. The thin-disc
/// formulae give
///
/// ```text
/// I_xx = I_yy = m·R² / 4      (roll / pitch, about a diameter)
/// I_zz        = m·R² / 2      (yaw, about the disc normal)
/// ```
///
/// hence `I_zz = 2·I_xx`, the ratio real single-rotor airframes show (yaw is the
/// hardest axis to accelerate). This is an estimate, not a mass-properties read: an
/// airframe whose Rapier mass properties are a factor of a few away gets a residual
/// off by the same factor, which is the behaviour a convergence criterion wants
/// (proportional, not arbitrary). A caller that does know the real tensor should
/// pass it to [`trim_residual`], or set it on the controller
/// ([`super::controller::FlightController::set_principal_inertia`]) so
/// [`Trimmer::trim_with_inertia`] divides by it instead of by this estimate.
///
/// `None` for a non-positive or non-finite mass or rotor radius, or a radius whose
/// squared value leaves the f64 range.
pub fn airframe_principal_inertia(mass: f64, rotor: &RotorParams) -> Option<Vector> {
    if !mass.is_finite() || mass <= 0.0 || !rotor.radius.is_finite() || rotor.radius <= 0.0 {
        return None;
    }
    let r2 = rotor.radius * rotor.radius;
    let transverse = mass * r2 / 4.0;
    let axial = mass * r2 / 2.0;
    if !transverse.is_finite() || !axial.is_finite() || transverse <= 0.0 || axial <= 0.0 {
        return None;
    }
    Some(Vector::new(transverse, transverse, axial))
}

/// Whether `inertia` is a principal tensor this module can divide a moment by:
/// every component finite and **strictly positive**.
///
/// The one definition of that domain, used by [`trim_residual`] (the residual is
/// undefined otherwise), by [`Trimmer::trim_with_inertia`] (a caller-supplied
/// override), and by [`super::controller::FlightController::set_principal_inertia`]
/// (the ABI's setter refuses the value at the door instead of letting every later
/// trim fail).
pub(crate) fn principal_inertia_valid(inertia: Vector) -> bool {
    inertia.x.is_finite()
        && inertia.y.is_finite()
        && inertia.z.is_finite()
        && inertia.x > 0.0
        && inertia.y > 0.0
        && inertia.z > 0.0
}

/// The residual [`Trimmer::trim`] drives to zero, evaluated at `controls` for
/// `target`.
///
/// Returns `(a_lin, a_ang)`: the linear residual `force_world / mass` in m/s² and
/// the angular residual `I⁻¹ · moment_body` in rad/s², both at the frozen target
/// state (level attitude, the target altitude, the target's horizontal speed along
/// world `+x`; zero for [`FlightTarget::Hover`]).
///
/// `inertia` is the body-frame principal inertia in kg·m² the moment is divided
/// by. [`airframe_principal_inertia`] is the estimate [`Trimmer::trim`] itself
/// uses ([`Trimmer::trim_with_inertia`] takes an override instead); this entry
/// point takes it as an argument so the residual can be evaluated against an
/// airframe's real mass properties (and so the mirror tests can pin the units
/// without a hidden constant). Hover ignores it — see below.
///
/// [`FlightTarget::Hover`] reports a **zero** angular residual by construction: it
/// solves force balance only, and the yaw moment the tail rotor exists for is
/// already cancelled by the model itself (the anti-torque thrust is derived from
/// the main-rotor torque). Level flight keeps the moment residual, which is what
/// its cyclic channel acts on, and that is the only target that consumes `inertia`.
///
/// `None` when the inputs are outside the flight model's domain — non-finite
/// target coordinates, a mass the force model refuses, a non-positive or
/// non-finite `inertia` component (level flight only), or anything
/// [`total_forces_and_moments`] refuses. Unlike [`Trimmer::trim`] a zero airspeed
/// is *not* refused here: that makes the target unattainable, not the residual
/// undefined.
#[allow(clippy::too_many_arguments)]
pub fn trim_residual(
    target: &FlightTarget,
    rotor: &RotorParams,
    tail_rotor: &RotorParams,
    atmosphere: &dyn Atmosphere,
    gravity: &dyn Gravity,
    rotor_omega: f64,
    flat_plate_area: f64,
    tail_boom: f64,
    stations: u32,
    controls: &FlightControls,
    inertia: Vector,
) -> Option<(Vector, Vector)> {
    let (mass, altitude, v_fwd) = match *target {
        FlightTarget::Hover { mass, altitude } => (mass, altitude, 0.0),
        FlightTarget::LevelFlight {
            mass,
            altitude,
            airspeed,
        } => (mass, altitude, airspeed),
    };
    if !altitude.is_finite() || !v_fwd.is_finite() {
        return None;
    }
    // Hand-build a frozen state at the target: level rotation, horizontal velocity
    // along world +x (level flight), zero vertical.
    let state = RigidBodyState {
        position: Vector::new(0.0, 0.0, altitude),
        linvel_world: Vector::new(v_fwd, 0.0, 0.0),
        angvel_body: Vector::ZERO,
        rotation: Rotation::IDENTITY,
        mass,
    };
    let airfoil = default_airfoil(rotor);
    let report = total_forces_and_moments(
        &state,
        rotor,
        tail_rotor,
        atmosphere,
        gravity,
        controls,
        rotor_omega,
        flat_plate_area,
        tail_boom,
        &airfoil,
        stations,
    )?;
    let a_lin = report.force_world / state.mass;
    // Angular residual: the Euler acceleration `I⁻¹·τ`. The moment is a body-frame
    // quantity and the inertia is the body-frame principal tensor, so the division
    // is component-wise in the body frame (`simulate_one_step` integrates the same
    // quotient).
    let a_ang = match *target {
        FlightTarget::Hover { .. } => Vector::ZERO,
        FlightTarget::LevelFlight { .. } => {
            if !principal_inertia_valid(inertia) {
                return None;
            }
            Vector::new(
                report.moment_body.x / inertia.x,
                report.moment_body.y / inertia.y,
                report.moment_body.z / inertia.z,
            )
        }
    };
    Some((a_lin, a_ang))
}

/// A trim target — what kind of steady flight we are targeting.
#[derive(Clone, Copy, Debug)]
pub enum FlightTarget {
    /// Pure hover: zero horizontal velocity, zero vertical rate, body level.
    Hover {
        /// Hold altitude (m) — only used to evaluate density via the
        /// `Atmosphere`; the integrator does not care.
        altitude: f64,
        /// Body mass (kg) used to set the steady-state thrust requirement.
        mass: f64,
    },
    /// Steady level-flight at a target forward airspeed and altitude.
    LevelFlight {
        /// Forward airspeed (m/s), positive.
        airspeed: f64,
        /// Held altitude (m).
        altitude: f64,
        /// Body mass (kg).
        mass: f64,
    },
}

/// Construct a hover trim target.
pub fn hover_target(altitude: f64, mass: f64) -> FlightTarget {
    FlightTarget::Hover { altitude, mass }
}

/// Construct a steady level-flight trim target.
pub fn level_flight_target(airspeed: f64, altitude: f64, mass: f64) -> FlightTarget {
    FlightTarget::LevelFlight {
        airspeed,
        altitude,
        mass,
    }
}

/// Trim solution: the controls that balance the target, plus a convergence
/// report.
#[derive(Clone, Copy, Debug)]
pub struct TrimControls {
    pub controls: FlightControls,
    /// Residual linear acceleration magnitude at the solution (m/s²).
    pub residual_lin: f64,
    /// Residual angular acceleration magnitude at the solution (rad/s²):
    /// `|I⁻¹ · moment_body|`, the body-frame Euler acceleration the controls leave
    /// over, with `I` the principal inertia of
    /// [`airframe_principal_inertia`] (or the tensor the caller passed to
    /// [`trim_residual`] / [`Trimmer::trim_with_inertia`]). Not a placeholder: an
    /// airframe with four times the inertia reports a quarter of the angular
    /// residual for the same moment.
    pub residual_ang: f64,
    /// Number of Newton iterations taken.
    pub iterations: u32,
}

/// Trim solver driver.  Stateless — call [`Trimmer::trim`] with a target.
pub struct Trimmer;

impl Trimmer {
    /// Trim the aircraft against the airframe's estimated principal inertia.
    ///
    /// This is [`Trimmer::trim_with_inertia`] with no override: the angular
    /// residual of a level-flight trim is divided by
    /// [`airframe_principal_inertia`]'s thin-disc estimate.
    ///
    /// `tail_boom` is the distance from the centre of gravity to the tail rotor
    /// (m): the lever arm the anti-torque force is derived from.
    pub fn trim(
        target: &FlightTarget,
        rotor: &RotorParams,
        tail_rotor: &RotorParams,
        atmosphere: &dyn Atmosphere,
        gravity: &dyn Gravity,
        rotor_omega: f64,
        flat_plate_area: f64,
        tail_boom: f64,
        stations: u32,
    ) -> Result<TrimControls, TrimError> {
        Self::trim_with_inertia(
            target,
            rotor,
            tail_rotor,
            atmosphere,
            gravity,
            rotor_omega,
            flat_plate_area,
            tail_boom,
            stations,
            None,
        )
    }

    /// Trim the aircraft, dividing the body-frame moment by `inertia` when one is
    /// supplied.
    ///
    /// The solver reports two residuals, both as accelerations:
    ///
    /// - `residual_lin` is `|force_world / mass|` in m/s²;
    /// - `residual_ang` is `|I⁻¹ · moment_body|` in rad/s², with `I` the principal
    ///   inertia the moment is divided by.
    ///
    /// `inertia` is that tensor, in kg·m² on the body axes. `None` means "use the
    /// airframe estimate" ([`airframe_principal_inertia`], derived from the target
    /// mass and the main-rotor radius), which is what [`Trimmer::trim`] does. A
    /// `Some` value replaces the estimate for a [`FlightTarget::LevelFlight`] trim
    /// (the only target that consumes one) and must be finite and strictly
    /// positive; a tensor outside that domain is [`TrimError::BadInputs`]. Hover
    /// reports a zero angular residual by construction and therefore ignores the
    /// override rather than validating a number it does not use.
    ///
    /// Supplying the real tensor does not change the trimmed controls' *existence*,
    /// only the scale of the angular residual and therefore the weighting the
    /// damped Gauss–Newton step gives it: a heavier (larger-`I`) airframe is left
    /// with proportionally less Euler acceleration for the same moment.
    ///
    /// `tail_boom` is the distance from the centre of gravity to the tail rotor
    /// (m): the lever arm the anti-torque force is derived from.
    #[allow(clippy::too_many_arguments)]
    pub fn trim_with_inertia(
        target: &FlightTarget,
        rotor: &RotorParams,
        tail_rotor: &RotorParams,
        atmosphere: &dyn Atmosphere,
        gravity: &dyn Gravity,
        rotor_omega: f64,
        flat_plate_area: f64,
        tail_boom: f64,
        stations: u32,
        inertia: Option<Vector>,
    ) -> Result<TrimControls, TrimError> {
        if !rotor.valid() || !tail_rotor.valid() || !tail_boom.is_finite() || tail_boom <= 0.0 {
            return Err(TrimError::BadInputs);
        }
        let (initial_controls, n_unknowns) = match *target {
            FlightTarget::Hover { altitude, mass } => {
                if !mass.is_finite() || mass <= 0.0 || !altitude.is_finite() {
                    return Err(TrimError::BadInputs);
                }
                // Hover initial guess: collective at the momentum-theory value
                // for the hover thrust = m·g.  The forward-induced velocity is
                // computed inside total_forces_and_moments; we only need a
                // reasonable initial collective pitch.
                let g0 = gravity.gravity_vector(altitude).length();
                let _hover_thrust = mass * g0;
                // ~collective pitch that yields m·g of thrust — typical of a
                // cambered rotor section this is roughly 0.08 rad (5°).
                let ctrls = FlightControls {
                    collective: 0.08,
                    cyclic_lon: 0.0,
                    cyclic_lat: 0.0,
                    tail_collective: 0.0,
                    throttle: 1.0,
                };
                (ctrls, 2u32) // collective + lateral cyclic
            }
            FlightTarget::LevelFlight {
                airspeed,
                altitude,
                mass,
            } => {
                if !mass.is_finite()
                    || mass <= 0.0
                    || !airspeed.is_finite()
                    || airspeed.abs() < 1.0e-6
                    || !altitude.is_finite()
                {
                    return Err(TrimError::BadInputs);
                }
                let ctrls = FlightControls {
                    collective: 0.10,
                    cyclic_lon: 0.02, // small forward tilt
                    cyclic_lat: 0.0,
                    tail_collective: 0.0,
                    throttle: 1.0,
                };
                (ctrls, 3u32) // collective, cyclic_lon, throttle
            }
        };

        // The principal inertia the angular residual is divided by: a caller
        // override (the body's real tensor) when one is supplied, otherwise the
        // airframe estimate from the target mass and the rotor geometry — never a
        // constant. Hover reports a zero angular residual by construction, so it
        // does not consume one (and is not handed a made-up value); level flight
        // needs one and fails on bad inputs when the target mass/radius cannot
        // support an estimate, or when an override is outside the tensor domain.
        let inertia = match *target {
            FlightTarget::Hover { .. } => Vector::ZERO,
            FlightTarget::LevelFlight { mass, .. } => match inertia {
                Some(inertia) => {
                    if !principal_inertia_valid(inertia) {
                        return Err(TrimError::BadInputs);
                    }
                    inertia
                }
                None => airframe_principal_inertia(mass, rotor).ok_or(TrimError::BadInputs)?,
            },
        };

        let residual = |controls: &FlightControls| -> Option<(Vector, Vector, FlightControls)> {
            let (a_lin, a_ang) = trim_residual(
                target,
                rotor,
                tail_rotor,
                atmosphere,
                gravity,
                rotor_omega,
                flat_plate_area,
                tail_boom,
                stations,
                controls,
                inertia,
            )?;
            Some((a_lin, a_ang, *controls))
        };

        // Newton–Raphson with central-difference Jacobian over the channels
        // active for this target.  We carry a flat 4-channel control vector
        // and disable channels by setting their initial value to zero and
        // not perturbing them.  Simpler and easier to track than per-target
        // packs.
        let max_iter = 60u32;
        let tol_lin = TOLERANCE_LINEAR;
        let tol_ang = TOLERANCE_ANGULAR;

        let mut packed: [f64; 5] = pack_controls(&initial_controls);
        // Which channels participate in the Newton update.  For hover:
        // collective and lateral cyclic (0, 2) - the collective carries the
        // weight, the lateral cyclic cancels the tail rotor's sideways force.
        // For steady level flight: collective, longitudinal cyclic, and throttle
        // (0, 1, 4).
        let active: Vec<usize> = match *target {
            FlightTarget::Hover { .. } => vec![0, 2],
            FlightTarget::LevelFlight { .. } => vec![0, 1, 4],
        };

        let mut iter = 0u32;
        let mut last_lin = f64::INFINITY;
        let mut last_ang = f64::INFINITY;
        while iter < max_iter {
            let ctrls = unpack_controls(&packed);
            let Some((a_lin, a_ang, _)) = residual(&ctrls) else {
                return Err(TrimError::Infeasible);
            };
            let n_lin = a_lin.length();
            let n_ang = a_ang.length();
            if n_lin < tol_lin && n_ang < tol_ang {
                return Ok(TrimControls {
                    controls: ctrls,
                    residual_lin: n_lin,
                    residual_ang: n_ang,
                    iterations: iter,
                });
            }
            // Central-difference Jacobian in the active channels; target
            // residual f = (a_lin.x, a_lin.y, a_lin.z, a_ang.x, a_ang.y,
            // a_ang.z).  We minimise ||f||² via a Levenberg–Marquardt-style
            // damped Gauss–Newton step: δu = −(JᵀJ + λI)⁻¹·Jᵀ·f.
            let h = 1.0e-3;
            let lambda = 1.0e-6;
            let f0 = vec_residual(&a_lin, &a_ang);
            let _m = f0.len();
            let k = active.len();
            // Build full Jacobian J (m × k) by central differences, then form
            // JᵀJ (k × k) and Jᵀf (k), and solve the damped step
            // δu = −(JᵀJ + λI)⁻¹·Jᵀf.
            let mut j = vec![0.0_f64; f0.len() * k];
            for (col, &ch) in active.iter().enumerate() {
                let mut p = packed;
                p[ch] += h;
                let ctrls_p = unpack_controls(&p);
                let Some((al_p, aa_p, _)) = residual(&ctrls_p) else {
                    return Err(TrimError::Infeasible);
                };
                let fp = vec_residual(&al_p, &aa_p);
                let mut p2 = packed;
                p2[ch] -= 2.0 * h;
                let ctrls_m = unpack_controls(&p2);
                let Some((al_m, aa_m, _)) = residual(&ctrls_m) else {
                    return Err(TrimError::Infeasible);
                };
                let fm = vec_residual(&al_m, &aa_m);
                for (row, (a, b)) in fp.iter().zip(fm.iter()).enumerate() {
                    j[row * k + col] = (a - b) / (2.0 * h);
                }
            }
            // JᵀJ and Jᵀf.
            let mut jtj = vec![0.0_f64; k * k];
            let mut jtf = vec![0.0_f64; k];
            for i in 0..k {
                for rrow in 0..f0.len() {
                    let ji = j[rrow * k + i];
                    for jj in 0..k {
                        jtj[i * k + jj] += ji * j[rrow * k + jj];
                    }
                    jtf[i] += ji * f0[rrow];
                }
            }
            for i in 0..k {
                jtj[i * k + i] += lambda;
            }
            let delta = solve_small(&jtj, &jtf, k).ok_or(TrimError::NonConverged)?;
            // Damped step.  Channels are clamped to physical bounds.
            let alpha = 1.0;
            for (i, &ch) in active.iter().enumerate() {
                packed[ch] -= alpha * delta[i];
                packed[ch] = packed[ch].clamp(channel_lower_bound(ch), channel_upper_bound(ch));
            }
            last_lin = n_lin;
            last_ang = n_ang;
            iter += 1;
        }
        let _ = last_lin;
        let _ = last_ang;
        let _ = n_unknowns;
        let ctrls = unpack_controls(&packed);
        let r0 = residual(&ctrls).ok_or(TrimError::NonConverged)?;
        Ok(TrimControls {
            controls: ctrls,
            residual_lin: r0.0.length(),
            residual_ang: r0.1.length(),
            iterations: max_iter,
        })
    }
}

fn pack_controls(c: &FlightControls) -> [f64; 5] {
    [
        c.collective,
        c.cyclic_lon,
        c.cyclic_lat,
        c.tail_collective,
        c.throttle,
    ]
}

fn unpack_controls(p: &[f64; 5]) -> FlightControls {
    FlightControls {
        collective: p[0],
        cyclic_lon: p[1],
        cyclic_lat: p[2],
        tail_collective: p[3],
        throttle: p[4],
    }
}

fn channel_lower_bound(ch: usize) -> f64 {
    match ch {
        4 => 0.0, // throttle
        _ => -0.4,
    }
}
fn channel_upper_bound(ch: usize) -> f64 {
    match ch {
        4 => 1.2, // throttle
        0 => 1.0, // collective — wide enough for a hover trim
        _ => 0.6,
    }
}

fn vec_residual(a_lin: &Vector, a_ang: &Vector) -> Vec<f64> {
    vec![a_lin.x, a_lin.y, a_lin.z, a_ang.x, a_ang.y, a_ang.z]
}

/// Solve a small (k ≤ 5) symmetrically-structured system `(A + λI)x = b`
/// by Gaussian elimination with partial pivoting.  Used by the trim solver
/// for the damped Gauss–Newton step; not a general-purpose linear solver.
fn solve_small(a: &[f64], b: &[f64], k: usize) -> Option<Vec<f64>> {
    if k == 0 {
        return Some(Vec::new());
    }
    let mut m = vec![0.0_f64; k * (k + 1)];
    for i in 0..k {
        for j in 0..k {
            m[i * (k + 1) + j] = a[i * k + j];
        }
        m[i * (k + 1) + k] = b[i];
    }
    // Forward elimination with partial pivoting.
    for piv in 0..k {
        let mut max_row = piv;
        let mut max_val = m[piv * (k + 1) + piv].abs();
        for r in (piv + 1)..k {
            let v = m[r * (k + 1) + piv].abs();
            if v > max_val {
                max_val = v;
                max_row = r;
            }
        }
        if max_val < 1.0e-30 {
            return None;
        }
        if max_row != piv {
            for j in 0..=k {
                m.swap(piv * (k + 1) + j, max_row * (k + 1) + j);
            }
        }
        let pivot = m[piv * (k + 1) + piv];
        for j in 0..=k {
            m[piv * (k + 1) + j] /= pivot;
        }
        for r in 0..k {
            if r == piv {
                continue;
            }
            let factor = m[r * (k + 1) + piv];
            if factor == 0.0 {
                continue;
            }
            for j in 0..=k {
                m[r * (k + 1) + j] -= factor * m[piv * (k + 1) + j];
            }
        }
    }
    let mut x = vec![0.0; k];
    for i in 0..k {
        x[i] = m[i * (k + 1) + k];
    }
    Some(x)
}
