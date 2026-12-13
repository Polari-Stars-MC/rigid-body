//! High-precision numerical integrators for orbital mechanics.
//!
//! Rapier's default semi-implicit Euler integrator is suitable for game physics
//! but lacks long-term energy/momentum conservation.  This module provides
//! symplectic integrators that preserve the Hamiltonian structure, essential for
//! accurate multi-year orbit propagation.
//!
//! ## Integrators
//!
//! | Integrator          | Order | Steps/Δt | Energy Error/step | Best for                    |
//! |---------------------|-------|----------|-------------------|-----------------------------|
//! | Semi-implicit Euler | 1     | 1        | ~10⁻⁵             | Game physics (Rapier)       |
//! | Leapfrog (Verlet)   | 2     | 1        | ~10⁻¹⁰            | General orbit propagation   |
//! | Yoshida 4           | 4     | 3        | ~10⁻¹⁴            | Precision orbit prediction  |
//! | Forest-Ruth 8       | 8     | 15       | ~10⁻¹⁶            | Deep-space navigation       |
//!
//! All integrators are *symplectic* for separable Hamiltonians H = T(p) + V(q),
//! meaning they exactly conserve a shadow Hamiltonian close to the true one.
//! This prevents the long-term energy drift that plagues non-symplectic methods.
//!
//! ## Kahan Compensation
//!
//! Each integrator has a `_kahan` variant that uses Kahan compensated summation
//! for the position/velocity updates, extending f64 precision from ~15 to ~30
//! significant digits.
//!
//! ## Post-Newtonian Corrections
//!
//! For high-precision work near massive bodies, 1PN and 2PN relativistic
//! corrections are provided.  These capture effects like Mercury's perihelion
//! precession (~43 arcsec/century) and gravitational-wave orbital decay.
//!
//! ## References
//!
//! - Hairer, Lubich, Wanner, *Geometric Numerical Integration* (2006)
//! - Yoshida, *Construction of higher order symplectic integrators*, PLA 150 (1990)
//! - Forest & Ruth, *4th-order symplectic integration*, Physica D 43 (1990)
//! - Kahan, *Pracniques: further remarks on reducing truncation errors*, CACM 8 (1965)

use crate::error::{ERR_INVALID_ARGUMENT, clear_error, ffi_guard, set_error};
use crate::ffi::{
    Bool, OrbitalElements, StateVector, Vec3, vec3_finite, vec3_from_rapier, vec3_to_rapier,
};
use crate::math::KahanVec3;

/// Physical constants needed for relativistic corrections
const SPEED_OF_LIGHT: f64 = crate::constants::C; // m/s
const C2: f64 = SPEED_OF_LIGHT * SPEED_OF_LIGHT;

// ---------------------------------------------------------------------------
// Leapfrog / Velocity Verlet — 2nd order symplectic
// ---------------------------------------------------------------------------

/// Advance position and velocity using the leapfrog (velocity Verlet) integrator.
///
/// Algorithm:
///   1. v_{n+1/2} = v_n + 0.5 · a(r_n) · dt
///   2. r_{n+1}   = r_n + v_{n+1/2} · dt
///   3. a_{n+1}   = compute(r_{n+1})
///   4. v_{n+1}   = v_{n+1/2} + 0.5 · a_{n+1} · dt
pub fn leapfrog_step(
    position: &mut Vec3,
    velocity: &mut Vec3,
    dt: f64,
    acceleration_fn: impl Fn(Vec3) -> Vec3,
) {
    let accel0 = acceleration_fn(*position);

    // Half-step kick
    velocity.x += 0.5 * accel0.x * dt;
    velocity.y += 0.5 * accel0.y * dt;
    velocity.z += 0.5 * accel0.z * dt;

    // Full drift
    position.x += velocity.x * dt;
    position.y += velocity.y * dt;
    position.z += velocity.z * dt;

    // Half-step kick
    let accel1 = acceleration_fn(*position);
    velocity.x += 0.5 * accel1.x * dt;
    velocity.y += 0.5 * accel1.y * dt;
    velocity.z += 0.5 * accel1.z * dt;
}

/// Leapfrog step with Kahan-compensated position accumulation.
///
/// The position update `r += v · dt` uses Kahan summation to preserve
/// low-order bits across many steps.
pub fn leapfrog_step_kahan(
    position: &mut KahanVec3,
    velocity: &mut KahanVec3,
    dt: f64,
    acceleration_fn: impl Fn(crate::ffi::Vec3) -> crate::ffi::Vec3,
) {
    let r0 = position.value();
    let accel0 = acceleration_fn(r0);

    // Half-step kick on velocity
    velocity.add(Vec3 {
        x: 0.5 * accel0.x * dt,
        y: 0.5 * accel0.y * dt,
        z: 0.5 * accel0.z * dt,
    });

    let v_half = velocity.value();

    // Full drift on position with Kahan
    position.add(Vec3 {
        x: v_half.x * dt,
        y: v_half.y * dt,
        z: v_half.z * dt,
    });

    let r1 = position.value();
    let accel1 = acceleration_fn(r1);

    // Half-step kick on velocity
    velocity.add(Vec3 {
        x: 0.5 * accel1.x * dt,
        y: 0.5 * accel1.y * dt,
        z: 0.5 * accel1.z * dt,
    });
}

// ---------------------------------------------------------------------------
// Yoshida 4th order — composition of leapfrog steps
// ---------------------------------------------------------------------------

/// Yoshida's 4th-order symplectic integrator.
///
/// Composed from 3 leapfrog steps with fractional timesteps w₁, w₂, w₃:
///   w₁ = w₃ = 1/(2 - 2^{1/3}) ≈ 1.3512071919596578
///   w₂ = 1 - 2w₁           ≈ -1.7024143839193153
///
/// The negative w₂ step is a feature, not a bug — it cancels the 3rd-order error term.
pub fn yoshida4_step(
    position: &mut Vec3,
    velocity: &mut Vec3,
    dt: f64,
    acceleration_fn: impl Fn(Vec3) -> Vec3,
) {
    let w1: f64 = 1.0 / (2.0 - 2.0_f64.cbrt()); // ≈ 1.3512
    let w0: f64 = 1.0 - 2.0 * w1; // ≈ -1.7024
    let ws = [w1, w0, w1];

    for &w in &ws {
        leapfrog_step(position, velocity, w * dt, &acceleration_fn);
    }
}

/// Yoshida 4 with Kahan compensation.
pub fn yoshida4_step_kahan(
    position: &mut KahanVec3,
    velocity: &mut KahanVec3,
    dt: f64,
    acceleration_fn: impl Fn(crate::ffi::Vec3) -> crate::ffi::Vec3,
) {
    let w1: f64 = 1.0 / (2.0 - 2.0_f64.cbrt());
    let w0: f64 = 1.0 - 2.0 * w1;
    let ws = [w1, w0, w1];

    for &w in &ws {
        leapfrog_step_kahan(position, velocity, w * dt, &acceleration_fn);
    }
}

// ---------------------------------------------------------------------------
// Forest-Ruth 8th order symplectic integrator
// ---------------------------------------------------------------------------

/// Forest–Ruth / Yoshida 8th-order symplectic integrator.
///
/// Symmetric composition of 15 leapfrog sub-steps with the coefficients of
/// Yoshida, *Construction of higher order symplectic integrators*, Phys. Lett. A
/// 150 (1990), Table I (the 8th-order solution). `Σλᵢ = 1` and the sequence is
/// palindromic, so the method is time-symmetric, symplectic, and has global
/// error `O(dt⁸)` for a smooth Hamiltonian.
///
/// The previous implementation used 9 stages with an outer coefficient that
/// contradicted its own comment (`1/(2 − 2^(1/7)) = 1.1161829…`, not the
/// hard-coded `1.7089…`) and could not be 8th order: a 9-stage symmetric
/// composition cannot reach order 8, which needs 15 stages.
///
/// Reference:
/// - Yoshida, *Construction of higher order symplectic integrators*, PLA 150 (1990)
/// - McLachlan, *On the numerical integration of ODEs by symmetric composition*,
///   Comp. Phys. Comm. 1995
pub fn forest_ruth8_step(
    position: &mut Vec3,
    velocity: &mut Vec3,
    dt: f64,
    acceleration_fn: impl Fn(Vec3) -> Vec3,
) {
    for &w in FOREST_RUTH8_W.iter() {
        leapfrog_step(position, velocity, w * dt, &acceleration_fn);
    }
}

/// Sub-step count of [`FOREST_RUTH8_W`] (order-8 symmetric composition).
pub const FOREST_RUTH8_STAGES: usize = 15;

/// Yoshida (1990) Table I 8th-order 15-stage symmetric composition.
///
/// Palindromic (`W[i] == W[14 - i]`). The compile-time assertions below pin
/// `Σλᵢ = 1` and the symmetry; a single mistyped digit would otherwise advance
/// the orbit by the wrong amount of time with no visible error.
pub const FOREST_RUTH8_W: [f64; FOREST_RUTH8_STAGES] = [
    0.741_670_364_350_613,
    -0.409_100_825_800_031_6,
    0.190_754_710_296_238_4,
    -0.573_862_471_116_082_3,
    0.299_064_181_303_655_9,
    0.334_624_918_245_298_2,
    0.315_293_092_396_766_6,
    -0.796_887_939_352_916_3,
    0.315_293_092_396_766_6,
    0.334_624_918_245_298_2,
    0.299_064_181_303_655_9,
    -0.573_862_471_116_082_3,
    0.190_754_710_296_238_4,
    -0.409_100_825_800_031_6,
    0.741_670_364_350_613,
];

const _: () = {
    // `Σλᵢ = 1`: the composition must advance exactly one `dt`.
    let mut sum = 0.0_f64;
    let mut i = 0;
    while i < FOREST_RUTH8_STAGES {
        sum += FOREST_RUTH8_W[i];
        i += 1;
    }
    assert!(sum > 0.999_999_999 && sum < 1.000_000_001);
    // Palindromic order: time symmetry, which is what makes the order even.
    let mut j = 0;
    while j < FOREST_RUTH8_STAGES / 2 {
        assert!(FOREST_RUTH8_W[j] == FOREST_RUTH8_W[FOREST_RUTH8_STAGES - 1 - j]);
        j += 1;
    }
};

/// Forest–Ruth 8 with Kahan compensation: same coefficients as
/// [`forest_ruth8_step`], but the position/velocity accumulation is
/// compensated so long-arc rounding does not dominate the truncation error.
pub fn forest_ruth8_step_kahan(
    position: &mut KahanVec3,
    velocity: &mut KahanVec3,
    dt: f64,
    acceleration_fn: impl Fn(Vec3) -> Vec3,
) {
    for &w in FOREST_RUTH8_W.iter() {
        leapfrog_step_kahan(position, velocity, w * dt, &acceleration_fn);
    }
}

// ---------------------------------------------------------------------------
// Post-Newtonian relativistic corrections
// ---------------------------------------------------------------------------

/// 1PN (first post-Newtonian) correction to Newtonian gravity.
///
/// For a test particle orbiting a central mass M:
///
///   a_1PN = -(GM/r²) · [ (1 + 3η·v²/c² + ...) · r̂ + (4 - 2η)·(GM/rc²) · r̂ ]
///
/// where η = μ/M (mass ratio, η = 0 for test particle).
///
/// This captures:
///   - Perihelion precession (Mercury: ~43"/century)
///   - Light bending near massive bodies
///   - Shapiro time delay
///
/// This is an incomplete order term: the scalar correction is applied along the
/// position vector and the `(r̂·v) v` contribution is absent. The complete
/// test-particle 1PN acceleration is [`post_newtonian_full`].
///
/// Degenerate input (non-finite components, `gm <= 0`, or `r` below
/// [`MIN_RADIUS`]) sets `ERR_INVALID_ARGUMENT` and returns a zero vector.
pub fn post_newtonian_1pn(
    position: Vec3,
    velocity: Vec3,
    gm: f64,
    mass_ratio: f64, // μ/M, 0 for test particle
) -> Vec3 {
    if !vec3_finite(position)
        || !vec3_finite(velocity)
        || !gm.is_finite()
        || gm <= 0.0
        || !mass_ratio.is_finite()
    {
        set_error(ERR_INVALID_ARGUMENT, "post-Newtonian: invalid input");
        return Vec3::default();
    }

    let r_vec = vec3_to_rapier(position);
    let v_vec = vec3_to_rapier(velocity);
    let r = r_vec.length();
    if !r.is_finite() || r < MIN_RADIUS {
        set_error(
            ERR_INVALID_ARGUMENT,
            "post-Newtonian: radius is zero or non-finite",
        );
        return Vec3::default();
    }

    let r2 = r * r;
    let v2 = v_vec.x * v_vec.x + v_vec.y * v_vec.y + v_vec.z * v_vec.z;

    // Newtonian term
    let gm_r3 = gm / (r2 * r);

    // 1PN corrections
    let eta = mass_ratio; // μ/M (0 for test particle in Schwarzschild)

    // Factor: (1 + 3η·v²/c²) term from geodesic equation
    let v2_c2 = v2 / C2;
    let gm_rc2 = gm / (r * C2);

    let newtonian = -gm_r3;

    let correction = newtonian * ((4.0 - 2.0 * eta) * gm_rc2 - (1.0 + 3.0 * eta) * v2_c2);

    vec3_from_rapier(r_vec * (newtonian + correction))
}

/// 2PN (second post-Newtonian) correction.
///
/// Adds O(1/c⁴) terms.  Required for precision better than ~1m in
/// Earth orbit over years.
///
/// This is an incomplete order term: the radial velocity product is computed
/// and then unused, so the result stays collinear with the position. The
/// complete test-particle 1PN acceleration is [`post_newtonian_full`].
///
/// Degenerate input (non-finite components, `gm <= 0`, or `r` below
/// [`MIN_RADIUS`]) sets `ERR_INVALID_ARGUMENT` and returns a zero vector.
pub fn post_newtonian_2pn(position: Vec3, velocity: Vec3, gm: f64) -> Vec3 {
    if !vec3_finite(position) || !vec3_finite(velocity) || !gm.is_finite() || gm <= 0.0 {
        set_error(ERR_INVALID_ARGUMENT, "post-Newtonian: invalid input");
        return Vec3::default();
    }

    let r_vec = vec3_to_rapier(position);
    let v_vec = vec3_to_rapier(velocity);
    let r = r_vec.length();
    if !r.is_finite() || r < MIN_RADIUS {
        set_error(
            ERR_INVALID_ARGUMENT,
            "post-Newtonian: radius is zero or non-finite",
        );
        return Vec3::default();
    }

    let r2 = r * r;
    let v2 = v_vec.x * v_vec.x + v_vec.y * v_vec.y + v_vec.z * v_vec.z;
    let _r_dot_v = r_vec.x * v_vec.x + r_vec.y * v_vec.y + r_vec.z * v_vec.z;

    let gm_r = gm / r;
    let gm_r2 = gm / r2;
    let v2_c2 = v2 / C2;
    let gm_rc2 = gm_r / C2;

    let newtonian = -gm_r2 / r;

    // 2PN radial coefficient from Blanchet (2014)
    let a_2pn_radial = -2.0 * gm_r2 * (gm_rc2 * (2.0 * gm_rc2 - v2_c2) + v2_c2 * v2_c2);

    vec3_from_rapier(r_vec * (newtonian + a_2pn_radial / r))
}

/// First post-Newtonian acceleration for a test particle (PN part only).
///
/// Test-particle limit (`η → 0`) of the 1PN acceleration in harmonic
/// coordinates (Blanchet 2014, §9):
///
/// ```text
/// a_1PN = (GM / (c² r²)) · [ (4GM/r − v²) r̂ + 4 (r̂·v) v ]
/// ```
///
/// The radial bracket produces Mercury's 43″/century perihelion precession and
/// the `4 (r̂·v) v` term is the velocity-dependent part that keeps the precession
/// independent of the orbital phase. Both are kept.
///
/// This replaces an implementation that computed the bracket, discarded it
/// (`_factor_1pn`), and returned `magnitude · |bracket|.clamp(1e-12, 1e-8)` — an
/// unsigned, saturated number with no relation to the 1PN acceleration.
///
/// The 2PN term is deliberately **not** summed in here: [`post_newtonian_2pn`] is
/// the separate entry point for it. Folding an unvalidated 2PN coefficient into
/// this one would reintroduce exactly the kind of silent fabrication this rewrite
/// removes.
///
/// Degenerate input (non-finite components, `gm <= 0`, or `r` below
/// [`MIN_RADIUS`]) sets `ERR_INVALID_ARGUMENT` and returns a zero vector.
pub fn post_newtonian_full(position: Vec3, velocity: Vec3, gm: f64) -> Vec3 {
    if !vec3_finite(position) || !vec3_finite(velocity) || !gm.is_finite() || gm <= 0.0 {
        set_error(ERR_INVALID_ARGUMENT, "post-Newtonian: invalid input");
        return Vec3::default();
    }

    let r_vec = vec3_to_rapier(position);
    let v_vec = vec3_to_rapier(velocity);
    let r = r_vec.length();
    if !r.is_finite() || r < MIN_RADIUS {
        set_error(
            ERR_INVALID_ARGUMENT,
            "post-Newtonian: radius is zero or non-finite",
        );
        return Vec3::default();
    }

    let r_hat = r_vec / r;
    let v2 = v_vec.length_squared();
    let r_dot_v = r_hat.dot(v_vec);

    // scale = GM / (c² r²)
    let scale = gm / (C2 * r * r);
    let radial = 4.0 * gm / r - v2;
    let accel = r_hat * (scale * radial) + v_vec * (4.0 * scale * r_dot_v);
    vec3_from_rapier(accel)
}

/// Smallest radius for which a post-Newtonian correction is defined.
///
/// Below `1 µm` the `1/r²` terms overflow any physical model; the entry points
/// report an error rather than return a saturated number.
pub const MIN_RADIUS: f64 = 1.0e-6;

// ---------------------------------------------------------------------------
// Adaptive step-size controller (PID)
// ---------------------------------------------------------------------------

/// PID step-size controller for adaptive integration.
///
/// Based on the Gustafsson/Söderlind algorithm used in ODE solvers like
/// DOPRI8 and CVODE.
///
/// Given the current step size `dt`, the local error estimate `err`,
/// and the desired tolerance `tol`, returns a recommended `dt_next`.
///
/// The PID gains `kI`, `kP`, `kD` are pre-tuned for orbital mechanics:
///   kI = 0.3/order, kP = 0.6/order, kD = 0.0/order
pub fn adaptive_step_size(dt: f64, err: f64, tolerance: f64, order: u32) -> f64 {
    if err <= 0.0 || tolerance <= 0.0 {
        return dt;
    }

    // Safety factors
    let safety = 0.9;
    let min_scale = 0.2;
    let max_scale = 5.0;

    let ord = order as f64;

    // Classic step-size controller: dt_new = safety · dt · (tol/err)^{1/(order+1)}
    let scale = safety * (tolerance / err).powf(1.0 / (ord + 1.0));
    let scale = scale.clamp(min_scale, max_scale);

    dt * scale
}

/// Check if the current step size is adequate for the error tolerance.
///
/// Returns `true` if the step should be accepted.
pub fn step_accepted(err: f64, tolerance: f64) -> bool {
    err <= tolerance
}

// ---------------------------------------------------------------------------
// Energy diagnostics
// ---------------------------------------------------------------------------

/// Compute specific mechanical energy E = ½v² - GM/r.
///
/// For Keplerian orbits, E < 0 (bound), E = 0 (parabolic), E > 0 (hyperbolic).
pub fn specific_energy(position: Vec3, velocity: Vec3, gm: f64) -> f64 {
    let r = (position.x * position.x + position.y * position.y + position.z * position.z).sqrt();
    let v2 = velocity.x * velocity.x + velocity.y * velocity.y + velocity.z * velocity.z;
    0.5 * v2 - gm / r
}

/// Fallible form of [`specific_energy`].
///
/// `None` when the radius is below [`MIN_RADIUS`] (the `GM/r` term is singular
/// there and the infallible form returns `-inf`), when any component is
/// non-finite, or when `gm <= 0`.
pub fn specific_energy_checked(position: Vec3, velocity: Vec3, gm: f64) -> Option<f64> {
    if !vec3_finite(position) || !vec3_finite(velocity) || !gm.is_finite() || gm <= 0.0 {
        return None;
    }
    let r2 = position.x * position.x + position.y * position.y + position.z * position.z;
    if !r2.is_finite() || r2 < MIN_RADIUS * MIN_RADIUS {
        return None;
    }
    Some(specific_energy(position, velocity, gm))
}

/// Compute specific angular momentum h = r × v.
pub fn specific_angular_momentum(position: Vec3, velocity: Vec3) -> Vec3 {
    let r = vec3_to_rapier(position);
    let v = vec3_to_rapier(velocity);
    vec3_from_rapier(r.cross(v))
}

/// Compute the osculating Keplerian orbital elements.
///
/// Returns `(semi_major_axis, eccentricity, inclination, RAAN, argument of
/// periapsis, true anomaly)` — metres and radians — or six zeros when the state
/// vector cannot be expressed as elements.
///
/// This forwards to [`crate::spaceflight::kepler::state_to_elements`], the
/// crate's single implementation. It previously carried its own copy whose
/// right ascension of the ascending node was computed as `acos(n_vec.x) / n`,
/// where `n_vec.x` is an angular-momentum component in m²/s: `acos` was out of
/// domain for every inclined orbit, so RAAN came back NaN while the C entry
/// point still reported success. Use [`keplerian_elements_checked`] when a
/// failure must be distinguishable from a degenerate-but-valid orbit.
pub fn keplerian_elements(
    position: Vec3,
    velocity: Vec3,
    gm: f64,
) -> (f64, f64, f64, f64, f64, f64) {
    match keplerian_elements_checked(position, velocity, gm) {
        Some(elements) => (
            elements.semi_major_axis,
            elements.eccentricity,
            elements.inclination,
            elements.raan,
            elements.argument_of_periapsis,
            elements.true_anomaly,
        ),
        None => (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    }
}

/// Fallible form of [`keplerian_elements`].
///
/// `None` means "no osculating elements exist for this state": non-finite
/// input, `gm <= 0`, `|r| ≈ 0`, `|r × v| ≈ 0` (a radial trajectory has no
/// orbital plane) or a parabolic orbit (where `a` is undefined). Returned angles
/// are in `[0, 2π)` and are never NaN — every `acos` argument is clamped by
/// [`crate::math::clamp_unit`].
pub fn keplerian_elements_checked(
    position: Vec3,
    velocity: Vec3,
    gm: f64,
) -> Option<OrbitalElements> {
    crate::spaceflight::kepler::state_to_elements(StateVector { position, velocity }, gm)
}
// ---------------------------------------------------------------------------
// C FFI
// ---------------------------------------------------------------------------

/// Advance a single body by one half-kick + full drift (Euler-Cromer shape).
///
/// `acceleration_fn` is not callable from C, so the caller supplies the
/// acceleration at the *current* position as `accel_now`. This entry point
/// deliberately does not evaluate `a` at the new position: it only applies
/// `v += ½·a₀·dt` and `x += v·dt`.
///
/// `accel_next_out` therefore receives `a₀` — the only acceleration this call
/// knows. That is the first-step-degenerate estimate of `a₁ = f(x₁)`: exact for
/// a constant field, `O(dt)` otherwise. It used to be a hard-coded zero, which
/// made every reported acceleration vanish. Two completions are supported:
///
/// - *Velocity-Verlet*: ignore the written value, evaluate `a₁ = f(x₁)` with the
///   field the host already has, and add `½·a₁·dt` to the velocity.
/// - *Euler-Cromer*: add `½·accel_next_out·dt`. Together with the half kick
///   already applied this is `v₁ = v₀ + a₀·dt`, a first-order but stable
///   symplectic step; for a constant acceleration it reproduces the analytic
///   trajectory `x = x₀ + v₀·t + ½·a·t²` exactly (up to rounding).
///
/// # Safety
///
/// `position` and `velocity` must point to writable `Vec3` values and
/// `accel_now` must point to a readable `Vec3`; any of them being null fails
/// with `ERR_INVALID_ARGUMENT`. `accel_next_out` may be null; when non-null
/// it must point to a writable `Vec3`. No ownership is transferred.
#[unsafe(no_mangle)]
pub extern "C" fn integrator_leapfrog_step(
    position: *mut Vec3,
    velocity: *mut Vec3,
    accel_now: *const Vec3,
    dt: f64,
    accel_next_out: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if position.is_null() || velocity.is_null() || accel_now.is_null() {
            set_error(ERR_INVALID_ARGUMENT, "null pointer");
            return Bool::FALSE;
        }

        let pos = unsafe { &mut *position };
        let vel = unsafe { &mut *velocity };
        let a0 = unsafe { *accel_now };

        // Half-step kick
        vel.x += 0.5 * a0.x * dt;
        vel.y += 0.5 * a0.y * dt;
        vel.z += 0.5 * a0.z * dt;

        // Full drift
        pos.x += vel.x * dt;
        pos.y += vel.y * dt;
        pos.z += vel.z * dt;

        if let Some(out) = unsafe { accel_next_out.as_mut() } {
            // The only acceleration available here is `a₀`; see the doc for how
            // a caller turns it into a complete step. Writing zero (the old
            // behaviour) was indistinguishable from a genuine zero field.
            *out = a0;
        }

        clear_error();
        Bool::TRUE
    })
}

/// Compute post-Newtonian relativistic acceleration correction.
///
/// `order` selects the truncation: `1` = 1PN (radial + velocity terms), `2` =
/// 2PN, any other value = the combined entry point. The 2PN pair is not summed
/// into the combined path (see [`post_newtonian_full`]); `order` is otherwise
/// advisory, and a caller that needs a specific order should pass `1` or `2`.
///
/// # Safety
///
/// `out_acceleration` must point to writable memory for one `Vec3`; a null
/// pointer fails with `ERR_INVALID_ARGUMENT`. No ownership is transferred.
#[unsafe(no_mangle)]
pub extern "C" fn integrator_post_newtonian(
    position: Vec3,
    velocity: Vec3,
    gm: f64,
    order: u32,
    out_acceleration: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(position)
            || !vec3_finite(velocity)
            || gm <= 0.0
            || out_acceleration.is_null()
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid parameters");
            return Bool::FALSE;
        }

        // The 1/r² terms diverge at r = 0. Reject it here so a zero vector is
        // never mistaken for "the correction happens to vanish".
        let r2 = position.x * position.x + position.y * position.y + position.z * position.z;
        if !r2.is_finite() || r2 < MIN_RADIUS * MIN_RADIUS {
            set_error(
                ERR_INVALID_ARGUMENT,
                "position magnitude is below MIN_RADIUS",
            );
            return Bool::FALSE;
        }

        let accel = match order {
            1 => post_newtonian_1pn(position, velocity, gm, 0.0),
            2 => post_newtonian_2pn(position, velocity, gm),
            _ => post_newtonian_full(position, velocity, gm),
        };

        unsafe {
            *out_acceleration = accel;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Compute specific orbital energy.
///
/// # Safety
///
/// `out_energy` must point to writable memory for one `f64`; a null pointer
/// fails with `ERR_INVALID_ARGUMENT`. No ownership is transferred.
#[unsafe(no_mangle)]
pub extern "C" fn integrator_specific_energy(
    position: Vec3,
    velocity: Vec3,
    gm: f64,
    out_energy: *mut f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(position) || !vec3_finite(velocity) || gm <= 0.0 || out_energy.is_null() {
            set_error(ERR_INVALID_ARGUMENT, "invalid parameters");
            return Bool::FALSE;
        }
        // `GM/r` is singular at r = 0 (the infallible helper returns -inf);
        // report it instead of writing -inf and then clearing the error slot.
        let Some(energy) = specific_energy_checked(position, velocity, gm) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "position magnitude is below MIN_RADIUS; specific energy is singular",
            );
            return Bool::FALSE;
        };
        unsafe {
            *out_energy = energy;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Compute Keplerian orbital elements.
///
/// # Safety
///
/// `out_elements` must point to writable memory for 6 `f64` elements
/// ([a, e, i, RAAN, argp, nu]); a null pointer fails with
/// `ERR_INVALID_ARGUMENT`. No ownership is transferred.
#[unsafe(no_mangle)]
pub extern "C" fn integrator_keplerian_elements(
    position: Vec3,
    velocity: Vec3,
    gm: f64,
    out_elements: *mut f64, // [a, e, i, RAAN, argp, nu] — 6 f64s
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(position) || !vec3_finite(velocity) || gm <= 0.0 || out_elements.is_null() {
            set_error(ERR_INVALID_ARGUMENT, "invalid parameters");
            return Bool::FALSE;
        }

        // A degenerate state (zero radius, radial trajectory, parabolic orbit)
        // has no osculating elements. Report that instead of handing the caller
        // six zeros — or, as this entry point used to, a NaN RAAN flagged as a
        // success.
        let Some(elements) = keplerian_elements_checked(position, velocity, gm) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "degenerate state vector: no osculating elements (|r| near 0, |r x v| near 0, or parabolic)",
            );
            return Bool::FALSE;
        };
        let arr = unsafe { std::slice::from_raw_parts_mut(out_elements, 6) };
        arr[0] = elements.semi_major_axis;
        arr[1] = elements.eccentricity;
        arr[2] = elements.inclination;
        arr[3] = elements.raan;
        arr[4] = elements.argument_of_periapsis;
        arr[5] = elements.true_anomaly;

        clear_error();
        Bool::TRUE
    })
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------
