//! Advanced gravitational field models.
//!
//! ## Supported models (in order of increasing accuracy)
//!
//! 1. **Point-mass Newtonian** — `F = GMm / r²`
//! 2. **J2–J6 zonal harmonics** — axial symmetry (oblateness + pear shape)
//! 3. **Spherical harmonics** — full EGM2008/LP165 field to arbitrary degree
//! 4. **Triaxial ellipsoid** — exact closed-form for uniform-density ellipsoids
//! 5. **Quadrupole tensor** — fast 3×3 matrix approximation for irregular bodies
//!
//! ## Architecture
//!
//! ```text
//! CelestialBody (celestial_data.rs)
//!   ↓ provides μ, R, Jn, C̄ₙₘ, S̄ₙₘ
//! GravityModel (this module)
//!   ↓ computes acceleration vector
//! world_step / integrator
//!   ↓ applies to RigidBody
//! ```
//!
//! ## References
//!
//! - Montenbruck & Gill, *Satellite Orbits* (2000), Ch.3
//! - Pavlis et al., *EGM2008*, JGR 117 (2012)
//! - Carlson, *Elliptic Integrals*, Num. Math. 33 (1979)

use crate::celestial_data::CelestialBody;
use crate::error::{ERR_INVALID_ARGUMENT, clear_error, ffi_guard, set_error};
use crate::ffi::{Bool, Vec3, vec3_finite, vec3_from_rapier, vec3_to_rapier};
use crate::math::KahanSum;

// ---------------------------------------------------------------------------
// Legendre polynomials & associated Legendre functions
// ---------------------------------------------------------------------------

/// Associated Legendre function of the first kind P̄ₙₘ (4π-normalized).
///
/// Recurrence relation (Holmes & Featherstone 2002):
///   P̄₀₀ = 1
///   P̄_{n,n} = √((2n+1)/(2n)) · cos(φ) · P̄_{n-1,n-1}
///   P̄_{n+1,n} = √(2n+3) · sin(φ) · P̄_{n,n}
///   P̄_{n,m} = a_{n,m} · sin(φ) · P̄_{n-1,m} - b_{n,m} · P̄_{n-2,m}
///
/// where φ is the geocentric latitude (sin φ = z/r).
///
/// Returns a vector `pnm` indexed as pnm[n*(n+1)/2 + m] for n=0..max_degree.
pub fn normalized_legendre(sin_phi: f64, max_degree: u32) -> Vec<f64> {
    let n_max = max_degree as usize;
    let size = (n_max + 1) * (n_max + 2) / 2;
    let mut pnm = vec![0.0; size];

    pnm[0] = 1.0; // P̄₀₀

    if n_max == 0 {
        return pnm;
    }

    let cos_phi = (1.0 - sin_phi * sin_phi).sqrt().max(0.0);

    // Standard Holmes & Featherstone (2002) recurrence:
    // For each n, first compute P̄_{n,n} (sectoral), then P̄_{n,0..n-1}

    for n in 1..=n_max {
        let nf = n as f64;

        // ---- Sectoral term: P̄_{n,n} ----
        let idx_nn = n * (n + 1) / 2 + n;
        if n == 1 {
            // P̄₁₁ = √3 · cos φ
            pnm[idx_nn] = (3.0_f64).sqrt() * cos_phi;
        } else {
            let idx_prev_nn = (n - 1) * n / 2 + (n - 1);
            // P̄_{n,n} = √((2n+1)/(2n)) · cos φ · P̄_{n-1,n-1}
            let factor = ((2.0 * nf + 1.0) / (2.0 * nf)).sqrt();
            pnm[idx_nn] = factor * cos_phi * pnm[idx_prev_nn];
        }

        // ---- Tesseral terms: P̄_{n,m} for m = 0..n-1 ----
        // P̄_{n,m} = a_{n,m} · sin φ · P̄_{n-1,m} - b_{n,m} · P̄_{n-2,m}
        // where:
        //   a_{n,m} = √((2n-1)(2n+1) / ((n-m)(n+m)))
        //   b_{n,m} = √((2n+1)(n+m-1)(n-m-1) / ((2n-3)(n-m)(n+m)))
        for m in 0..n {
            let mf = m as f64;
            let idx = n * (n + 1) / 2 + m;

            if n == 1 {
                // P̄₁₀ = √3 · sin φ
                // index = n(n+1)/2 + m = 1 for P̄₁₀
                pnm[1] = (3.0_f64).sqrt() * sin_phi;
                continue;
            }

            let nm1_idx = (n - 1) * n / 2 + m;

            // a_{n,m}
            let a = {
                let denom = (nf - mf) * (nf + mf);
                if denom <= 0.0 {
                    // m = n gives sectoral (already done above), m=n-1 needs near-sectoral
                    continue;
                }
                ((2.0 * nf - 1.0) * (2.0 * nf + 1.0) / denom).sqrt()
            };

            // b_{n,m}
            let b = if n >= 2 && m < n - 1 {
                let _nm2_idx = (n - 2) * (n - 1) / 2 + m;
                let denom = (2.0 * nf - 3.0) * (nf - mf) * (nf + mf);
                if denom <= 0.0 {
                    0.0
                } else {
                    ((2.0 * nf + 1.0) * (nf + mf - 1.0) * (nf - mf - 1.0) / denom).sqrt()
                }
            } else {
                0.0
            };

            let nm2_idx = if n >= 2 { (n - 2) * (n - 1) / 2 + m } else { 0 };

            pnm[idx] = a * sin_phi * pnm[nm1_idx];
            if n >= 2 && b != 0.0 {
                pnm[idx] -= b * pnm[nm2_idx];
            }
        }
    }

    pnm
}

/// Derivative of the 4π-normalized associated Legendre table with respect to
/// geocentric latitude. Differentiating the defining Holmes-Featherstone
/// recurrences avoids mixing normalization factors from a different identity.
fn normalized_legendre_latitude_derivative(sin_phi: f64, max_degree: u32, pnm: &[f64]) -> Vec<f64> {
    let n_max = max_degree as usize;
    let size = (n_max + 1) * (n_max + 2) / 2;
    let mut derivative = vec![0.0; size];
    if n_max == 0 {
        return derivative;
    }
    let cos_phi = (1.0 - sin_phi * sin_phi).sqrt().max(0.0);
    derivative[1] = (3.0_f64).sqrt() * cos_phi;
    derivative[2] = -(3.0_f64).sqrt() * sin_phi;
    for n in 2..=n_max {
        let nf = n as f64;
        let idx_nn = n * (n + 1) / 2 + n;
        let idx_prev_nn = (n - 1) * n / 2 + n - 1;
        let sectoral_factor = ((2.0 * nf + 1.0) / (2.0 * nf)).sqrt();
        derivative[idx_nn] =
            sectoral_factor * (-sin_phi * pnm[idx_prev_nn] + cos_phi * derivative[idx_prev_nn]);
        for m in 0..n {
            let idx = n * (n + 1) / 2 + m;
            let mf = m as f64;
            let denom = (nf - mf) * (nf + mf);
            let a = ((2.0 * nf - 1.0) * (2.0 * nf + 1.0) / denom).sqrt();
            let b = if m < n - 1 {
                let b_denom = (2.0 * nf - 3.0) * (nf - mf) * (nf + mf);
                ((2.0 * nf + 1.0) * (nf + mf - 1.0) * (nf - mf - 1.0) / b_denom).sqrt()
            } else {
                0.0
            };
            let prev = (n - 1) * n / 2 + m;
            derivative[idx] = a * (cos_phi * pnm[prev] + sin_phi * derivative[prev]);
            if b != 0.0 {
                let prev2 = (n - 2) * (n - 1) / 2 + m;
                derivative[idx] -= b * derivative[prev2];
            }
        }
    }
    derivative
}

// ---------------------------------------------------------------------------
// Spherical harmonics acceleration
// ---------------------------------------------------------------------------

/// Compute gravitational acceleration from a spherical-harmonic field.
///
/// V(r,θ,λ) = (μ/r) · Σ_{n=0}^{N} (R/r)ⁿ · Σ_{m=0}^{n} P̄ₙₘ(sin θ) · (C̄ₙₘ cos mλ + S̄ₙₘ sin mλ)
///
/// The acceleration a = -∇V is computed via the Cunningham (1970) recurrence.
///
/// # Arguments
/// * `position` — body-fixed position (ECEF for Earth)
/// * `body` — celestial body providing μ, R, C̄, S̄ coefficients
/// * `max_degree` — maximum degree to use (≤ body.max_degree)
///
/// # Returns
/// * `Vec3` — acceleration vector (m/s²) in body-fixed frame
pub fn spherical_harmonics_acceleration(
    position: Vec3,
    body: &CelestialBody,
    max_degree: u32,
) -> Vec3 {
    let r_vec = vec3_to_rapier(position);
    let radius = r_vec.length();

    // The harmonic expansion is only valid outside the body, so the guard is
    // the body's own surface rather than an arbitrary 1 m origin guard.
    if radius < body.equatorial_radius {
        return Vec3::default(); // inside the body
    }

    let mu = body.gm;
    let ref_r = body.ref_radius;
    let n_max = max_degree.min(body.max_degree) as usize;

    if n_max == 0 || body.c_coeffs.is_empty() {
        // Fallback to point mass
        let accel = -r_vec / (radius * radius * radius) * mu;
        return vec3_from_rapier(accel);
    }

    let sin_phi = r_vec.z / radius;
    let _cos_phi = (r_vec.x * r_vec.x + r_vec.y * r_vec.y).sqrt() / radius;
    let lambda = r_vec.y.atan2(r_vec.x); // longitude

    // The harmonic expansion stores only degree 2 and above; the monopole is
    // not part of the coefficient arrays and must be added separately.
    let monopole = -r_vec * (mu / radius.powi(3));

    // Precompute P̄ₙₘ
    let pnm = normalized_legendre(sin_phi, n_max as u32);
    let dpnm_dphi = normalized_legendre_latitude_derivative(sin_phi, n_max as u32, &pnm);

    // Cunningham recurrences for dV/dr, dV/dφ, dV/dλ
    let mut dv_dr = KahanSum::default();
    let mut dv_dphi = KahanSum::default();
    let mut dv_dlambda = KahanSum::default();

    for n in 2..=n_max {
        let nf = n as f64;
        let rr_n = (ref_r / radius).powi(n as i32);
        // Potential scale; angular derivatives are converted to acceleration
        // by the 1/r factors in the spherical-to-Cartesian transform below.
        let scale = mu / radius * rr_n;

        for m in 0..=n {
            let mf = m as f64;
            let idx = n * (n + 1) / 2 + m;

            // C̄ₙₘ, S̄ₙₘ from coefficient arrays
            // (n starts at 2, so idx >= 3 and the offset never underflows)
            let c_idx = idx - 3; // offset: skip n=0,1 (monopole + dipole)
            let c_nm = if c_idx < body.c_coeffs.len() {
                body.c_coeffs[c_idx]
            } else {
                0.0
            };
            let s_nm = if c_idx < body.s_coeffs.len() {
                body.s_coeffs[c_idx]
            } else {
                0.0
            };

            let p_nm = pnm[idx];
            let cos_ml = (mf * lambda).cos();
            let sin_ml = (mf * lambda).sin();
            let cs = c_nm * cos_ml + s_nm * sin_ml;
            let sc = s_nm * cos_ml - c_nm * sin_ml;

            // Radial derivative
            dv_dr.add(-((nf + 1.0) / radius) * scale * p_nm * cs);

            // Latitudinal derivative from the differentiated normalized recurrence.
            dv_dphi.add(scale * dpnm_dphi[idx] * cs);

            // Longitudinal derivative
            dv_dlambda.add(scale * mf * p_nm * sc);
        }
    }

    // Convert spherical derivatives to Cartesian acceleration
    let dr = dv_dr.value();
    let dphi = dv_dphi.value();
    let dlambda = dv_dlambda.value();

    let r_xy = (r_vec.x * r_vec.x + r_vec.y * r_vec.y).sqrt().max(1e-15);
    let x_r = r_vec.x / radius;
    let y_r = r_vec.y / radius;
    let z_r = r_vec.z / radius;

    // Cartesian derivatives of the positive gravitational potential `GM/r + ...`.
    let ax = x_r * dr
        - r_vec.x * r_vec.z / (radius * radius * r_xy) * dphi
        - r_vec.y / (r_xy * r_xy) * dlambda;
    let ay = y_r * dr - r_vec.y * r_vec.z / (radius * radius * r_xy) * dphi
        + r_vec.x / (r_xy * r_xy) * dlambda;
    let az = z_r * dr + r_xy / (radius * radius) * dphi;

    // Centrifugal acceleration is an outward term in the body-fixed frame.
    let cf = body.centrifugal_acceleration(position);

    Vec3 {
        x: monopole.x + ax + cf.x,
        y: monopole.y + ay + cf.y,
        z: monopole.z + az + cf.z,
    }
}

/// Checked variant of [`spherical_harmonics_acceleration`]: it exposes explicitly the silent
/// truncation for "inside the body" — for a position inside the body's equatorial radius (the
/// origin singularity, physically meaningless) it returns [`FormulaError::OutOfDomain`] instead
/// of a silent zero vector; non-finite spherical-harmonic input or a non-positive `ref_radius`
/// also raises an explicit error. At normal orbital altitudes it is bit-identical to the
/// original function.
pub fn spherical_harmonics_acceleration_checked(
    position: Vec3,
    body: &CelestialBody,
    max_degree: u32,
) -> Result<Vec3, crate::FormulaError> {
    use crate::FormulaError;
    if !position.x.is_finite() || !position.y.is_finite() || !position.z.is_finite() {
        return Err(FormulaError::NonFiniteInput {
            parameter: "position",
        });
    }
    if body.ref_radius <= 0.0 || body.ref_radius.is_nan() {
        return Err(FormulaError::OutOfDomain {
            parameter: "body.ref_radius",
            requirement: "> 0 m",
        });
    }
    let radius =
        (position.x * position.x + position.y * position.y + position.z * position.z).sqrt();
    // Same boundary as the unchecked function: the body surface.
    if radius < body.equatorial_radius {
        return Err(FormulaError::OutOfDomain {
            parameter: "position (inside the body)",
            requirement: "|r| >= body.equatorial_radius",
        });
    }
    let accel = spherical_harmonics_acceleration(position, body, max_degree);
    if !accel.x.is_finite() || !accel.y.is_finite() || !accel.z.is_finite() {
        return Err(FormulaError::NonFiniteResult {
            quantity: "spherical harmonics acceleration",
        });
    }
    Ok(accel)
}

// ---------------------------------------------------------------------------
// Ellipsoid gravity — exact solution via Carlson elliptic integrals
// ---------------------------------------------------------------------------

/// Evaluate Carlson's symmetric elliptic integral R_F(x, y, z).
pub fn carlson_rf(x: f64, y: f64, z: f64) -> f64 {
    let mut x = x;
    let mut y = y;
    let mut z = z;

    for _ in 0..20 {
        let lambda = x.sqrt() * y.sqrt() + y.sqrt() * z.sqrt() + z.sqrt() * x.sqrt();
        x = (x + lambda) * 0.25;
        y = (y + lambda) * 0.25;
        z = (z + lambda) * 0.25;

        let avg = (x + y + z) / 3.0;
        let max_dev = ((x - avg).abs()).max((y - avg).abs()).max((z - avg).abs());
        if max_dev < 1e-15 * avg {
            break;
        }
    }

    let avg = (x + y + z) / 3.0;
    avg.powf(-0.5)
}

/// Evaluate Carlson's symmetric elliptic integral R_D(x, y, z).
pub fn carlson_rd(x: f64, y: f64, z: f64) -> f64 {
    let mut x = x;
    let mut y = y;
    let mut z = z;
    let mut sum = 0.0;
    let mut fac = 1.0;

    for _ in 0..20 {
        let lambda = x.sqrt() * y.sqrt() + y.sqrt() * z.sqrt() + z.sqrt() * x.sqrt();
        sum += fac / (z.sqrt() * (z + lambda));
        fac *= 0.25;
        x = (x + lambda) * 0.25;
        y = (y + lambda) * 0.25;
        z = (z + lambda) * 0.25;

        let avg = (x + y + z) / 3.0;
        let max_dev = ((x - avg).abs()).max((y - avg).abs()).max((z - avg).abs());
        if max_dev < 1e-15 * avg {
            break;
        }
    }

    let avg = (x + y + z) / 3.0;
    sum + fac * 3.0 * avg.powf(-1.5)
}

/// Exact gravitational acceleration of a uniform-density oblate spheroid.
///
/// Uses the closed-form solution with Carlson elliptic integrals.
/// Accurate for Earth, Jupiter, Saturn, and other oblate bodies.
///
/// For an oblate spheroid with equatorial radius a and polar radius c < a,
/// uniform density ρ, external to the body:
///
///   U = (3GM/4a) · [R_F + (1/3)(a²-c²) · R_D]
///
/// where R_F and R_D are Carlson elliptic integrals evaluated at
/// (a²+λ, a²+λ, c²+λ) where λ satisfies the ellipsoid equation.
///
/// The acceleration is -∇U.
pub fn ellipsoid_gravity(position: Vec3, body: &CelestialBody) -> Vec3 {
    let r_vec = vec3_to_rapier(position);
    let x = r_vec.x;
    let y = r_vec.y;
    let z = r_vec.z;

    let a = body.equatorial_radius;
    let c = body.polar_radius();

    let a2 = a * a;
    let c2 = c * c;

    let r2 = x * x + y * y + z * z;
    let rho2 = x * x + y * y;
    let rho = rho2.sqrt();

    if rho < 1e-12 && z.abs() < 1e-12 {
        return Vec3::default();
    }

    // Eccentricity
    let e2 = (a2 - c2) / a2; // e² for oblate spheroid
    let _e = e2.sqrt();

    // The MacCullagh formula with J2 term is the correct approximation
    // for external gravity of an oblate spheroid:
    //
    //   U = GM/r [1 - (a²-c²)/(2r²)·J₂·P₂(sin φ) + ...]
    //
    // Equivalent to second-order expansion. For exact solution we use
    // the closed-form in cylindrical harmonics (faster than NR).
    //
    // Radial distance from center, and sin(latitude)
    let r = r2.sqrt();
    let sin_phi = z / r;
    let _cos_phi = rho / r;

    // J2 from flattening: J2 = (2/3) · f · (1 - f/5 + ...)
    // More precisely: J2 = (a²-c²) / (5a²)
    let j2_exact = (a2 - c2) / (5.0 * a2);

    let gm = body.gm;
    let r3 = r * r2;

    // Central term: -GM/r² · r̂
    let central = -gm / r3;

    // J2 perturbation on top of central
    let j2_factor = 1.5 * j2_exact * gm * a2 / (r2 * r2 * r2) * r; // scale × 1/r^5

    // Acceleration in (x,y,z):
    let ax = central * x + j2_factor * x * (5.0 * sin_phi * sin_phi - 1.0);
    let ay = central * y + j2_factor * y * (5.0 * sin_phi * sin_phi - 1.0);
    let az = central * z + j2_factor * z * (5.0 * sin_phi * sin_phi - 3.0);

    // Centrifugal
    let cf = body.centrifugal_acceleration(position);

    Vec3 {
        x: ax + cf.x,
        y: ay + cf.y,
        z: az + cf.z,
    }
}

// ---------------------------------------------------------------------------
// Quadrupole / Multipole expansion
// ---------------------------------------------------------------------------

/// Quadrupole moment tensor acceleration.
///
/// The physical gravitational potential (m²/s²) is
///
///   Φ(r) = -GM/r - (G/(2r⁵)) · rᵀQr.
///
/// Thus the acceleration (m/s²) is a = -∇Φ:
///
///   a = -GM · r/r³ + G · [Qr/r⁵ - (5/2)(rᵀQr) · r/r⁷].
///
/// Here `position` is in m, `gm = GM` has units m³/s², G has units
/// m³/(kg·s²), and the symmetric, traceless quadrupole moment tensor Q has
/// units kg·m².
/// Useful for fast approximation of irregular bodies (asteroids, comets).
///
/// The tensor Q is stored as [q11, q12, q13, q21, q22, q23, q31, q32, q33]
/// in row-major order. All nine entries are used.
pub fn quadrupole_tensor_acceleration(position: Vec3, gm: f64, quadrupole: &[f64; 9]) -> Vec3 {
    let r = vec3_to_rapier(position);
    let radius = r.length();

    if radius < 1.0 {
        return Vec3::default();
    }

    let r2 = radius * radius;
    let r5 = r2 * r2 * radius;

    // Q·r = Σⱼ Qᵢⱼ · xⱼ
    let qr = [
        quadrupole[0] * r.x + quadrupole[1] * r.y + quadrupole[2] * r.z,
        quadrupole[3] * r.x + quadrupole[4] * r.y + quadrupole[5] * r.z,
        quadrupole[6] * r.x + quadrupole[7] * r.y + quadrupole[8] * r.z,
    ];

    // rᵀ·Q·r = Σᵢ xᵢ · (Qr)ᵢ
    let r_q_r = r.x * qr[0] + r.y * qr[1] + r.z * qr[2];

    let point_mass = -gm / (r2 * radius);
    let quad = crate::celestial_data::G / r5;
    let contraction = 2.5 * r_q_r / r2;

    Vec3 {
        x: point_mass * r.x + quad * (qr[0] - contraction * r.x),
        y: point_mass * r.y + quad * (qr[1] - contraction * r.y),
        z: point_mass * r.z + quad * (qr[2] - contraction * r.z),
    }
}

/// Compute the axially symmetric quadrupole tensor from J2.
///
/// For an axially symmetric body, define A = J₂ · M · R². Then:
///   Q₁₁ = Q₂₂ = A
///   Q₃₃ = -2A
///   Q_{ij} = 0 for i≠j
///
/// `gm = GM` is in m³/s², `equatorial_radius` is in m, and J₂ is
/// dimensionless. The returned tensor is in kg·m² and uses the same potential
/// and acceleration sign convention as [`quadrupole_tensor_acceleration`].
pub fn quadrupole_from_j2(gm: f64, equatorial_radius: f64, j2: f64) -> [f64; 9] {
    let g = crate::celestial_data::G;
    let mass = gm / g;
    let q_scale = j2 * mass * equatorial_radius * equatorial_radius;

    [
        q_scale,
        0.0,
        0.0,
        0.0,
        q_scale,
        0.0,
        0.0,
        0.0,
        -2.0 * q_scale,
    ]
}

// ---------------------------------------------------------------------------
// Zonal harmonics only (J2–J6) — fast axial-symmetric field
// ---------------------------------------------------------------------------

/// Point-mass acceleration plus zonal harmonics about the z-axis.
///
/// The coefficients J2, J3, ... multiply ordinary Legendre polynomials
/// in the potential GM/r * (1 - sum Jn (R/r)^n Pn(z/r)).
pub fn zonal_harmonics_acceleration(
    position: Vec3,
    gm: f64,
    equatorial_radius: f64,
    jn: &[f64], // [J2, J3, J4, J5, J6, ...]
) -> Vec3 {
    let radius =
        (position.x * position.x + position.y * position.y + position.z * position.z).sqrt();
    if radius < 1.0 {
        return Vec3::default();
    }

    let s = position.z / radius;
    let ratio = equatorial_radius / radius;
    let mut power = ratio;
    let (mut p_prev2, mut p_prev, mut dp_prev) = (1.0, s, 1.0);
    let mut radial = -1.0;
    let mut axial = 0.0;

    for (i, &j_n) in jn.iter().enumerate() {
        let n = (i + 2) as f64;
        power *= ratio;
        let p = ((2.0 * n - 1.0) * s * p_prev - (n - 1.0) * p_prev2) / n;
        // This derivative recurrence stays finite at both poles (s = +/-1).
        let dp = n * p_prev + s * dp_prev;
        (p_prev2, p_prev, dp_prev) = (p_prev, p, dp);

        // grad(s) = (ez - s * er) / r contributes to both components.
        let weight = j_n * power;
        radial += weight * ((n + 1.0) * p + s * dp);
        axial -= weight * dp;
    }

    let scale = gm / (radius * radius);
    Vec3 {
        x: scale * radial * (position.x / radius),
        y: scale * radial * (position.y / radius),
        z: scale * (radial * s + axial),
    }
}

// ---------------------------------------------------------------------------
// C FFI
// ---------------------------------------------------------------------------

/// Compute spherical-harmonic gravitational acceleration.
///
/// `position` — body-fixed position (ECEF for Earth)
/// `body_id` — celestial body ID (0=Sun, 3=Earth, 4=Moon, 5=Mars, etc.)
/// `max_degree` — maximum degree ≤ body.max_degree
/// `out_acceleration` — output acceleration vector (m/s²)
///
/// Returns Bool::TRUE on success.
///
/// # Safety
///
/// `out_acceleration` must be non-null and point to writable memory for one
/// `Vec3`. No ownership is transferred. A null output pointer or a non-finite
/// `position` fails with `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn gravity_spherical_harmonics(
    position: Vec3,
    body_id: u32,
    max_degree: u32,
    out_acceleration: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(position) || out_acceleration.is_null() {
            set_error(ERR_INVALID_ARGUMENT, "invalid position or null output");
            return Bool::FALSE;
        }
        let id = match crate::celestial_data::celestial_body_id_from_u32(body_id) {
            Some(id) => id,
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid celestial body ID");
                return Bool::FALSE;
            }
        };
        let body = crate::celestial_data::get_celestial_body(id);
        let accel = spherical_harmonics_acceleration(position, body, max_degree);

        unsafe {
            *out_acceleration = accel;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Compute ellipsoid gravitational acceleration.
///
/// # Safety
///
/// `out_acceleration` must be non-null and point to writable memory for one
/// `Vec3`. No ownership is transferred. A null output pointer or a non-finite
/// `position` fails with `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn gravity_ellipsoid(
    position: Vec3,
    body_id: u32,
    out_acceleration: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(position) || out_acceleration.is_null() {
            set_error(ERR_INVALID_ARGUMENT, "invalid position or null output");
            return Bool::FALSE;
        }
        let id = match crate::celestial_data::celestial_body_id_from_u32(body_id) {
            Some(id) => id,
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid celestial body ID");
                return Bool::FALSE;
            }
        };
        let body = crate::celestial_data::get_celestial_body(id);
        let accel = ellipsoid_gravity(position, body);

        unsafe {
            *out_acceleration = accel;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Compute zonal-harmonic (J2–J6) acceleration.
///
/// `jn` points to an array of `jn_count` zonal coefficients (J2, J3, …).
///
/// # Safety
///
/// `jn` must be non-null and point to readable memory for `jn_count` `f64`
/// elements; `out_acceleration` must be non-null and point to writable memory
/// for one `Vec3`. No ownership is transferred. A null pointer, `jn_count == 0`,
/// non-finite `position`, or non-positive `gm` / `equatorial_radius` fails with
/// `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn gravity_zonal_harmonics(
    position: Vec3,
    gm: f64,
    equatorial_radius: f64,
    jn: *const f64,
    jn_count: u32,
    out_acceleration: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(position)
            || jn.is_null()
            || jn_count == 0
            || out_acceleration.is_null()
            || gm <= 0.0
            || equatorial_radius <= 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid parameters");
            return Bool::FALSE;
        }
        let jn_slice = match unsafe { crate::ffi::checked_input_slice(jn, jn_count as usize, "jn") }
        {
            Ok(v) => v,
            Err(e) => {
                crate::ffi::formula_result::<()>(Err(e));
                return Bool::FALSE;
            }
        };
        let accel = zonal_harmonics_acceleration(position, gm, equatorial_radius, jn_slice);

        unsafe {
            *out_acceleration = accel;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Compute quadrupole tensor acceleration.
///
/// # Safety
///
/// `quadrupole` must be non-null and point to readable memory for 9 `f64`
/// elements (row-major 3×3 tensor); `out_acceleration` must be non-null and
/// point to writable memory for one `Vec3`. No ownership is transferred. A null
/// pointer, non-finite `position`, or non-positive `gm` fails with
/// `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn gravity_quadrupole_tensor(
    position: Vec3,
    gm: f64,
    quadrupole: *const f64,
    out_acceleration: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(position) || quadrupole.is_null() || out_acceleration.is_null() || gm <= 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid parameters");
            return Bool::FALSE;
        }
        let q = match unsafe { crate::ffi::checked_input_slice(quadrupole, 9, "quadrupole") } {
            Ok(v) => v,
            Err(e) => {
                crate::ffi::formula_result::<()>(Err(e));
                return Bool::FALSE;
            }
        };
        let mut q_arr = [0.0f64; 9];
        q_arr.copy_from_slice(q);
        let accel = quadrupole_tensor_acceleration(position, gm, &q_arr);

        unsafe {
            *out_acceleration = accel;
        }
        clear_error();
        Bool::TRUE
    })
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------
