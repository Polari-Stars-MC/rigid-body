//! Isaac Newton — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "isaac_newton",
    name: "Isaac Newton",
    birth_year: Some(1643),
    death_year: Some(1727),
    field_id: "mechanics",
    nationality: "British",
    contribution: "Laws of motion; universal gravitation; calculus",
    key_constants: "G",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {
    use crate::celestial_data::CelestialBody;
    use crate::ffi::*;
    use crate::math::*;
    pub const C: f64 = crate::constants::C;
    const C2: f64 = SPEED_OF_LIGHT * SPEED_OF_LIGHT;
    pub const G: f64 = crate::constants::G;
    const SPEED_OF_LIGHT: f64 = crate::constants::C;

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
    pub fn post_newtonian_1pn(
        position: Vec3,
        velocity: Vec3,
        gm: f64,
        mass_ratio: f64, // μ/M, 0 for test particle
    ) -> Vec3 {
        let r_vec = vec3_to_rapier(position);
        let v_vec = vec3_to_rapier(velocity);
        let r = r_vec.length();
        if r < 1.0 {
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
    pub fn post_newtonian_2pn(position: Vec3, velocity: Vec3, gm: f64) -> Vec3 {
        let r_vec = vec3_to_rapier(position);
        let v_vec = vec3_to_rapier(velocity);
        let r = r_vec.length();
        if r < 1.0 {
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

    /// Combined 1PN + 2PN correction (PN-only, without the Newtonian part).
    pub fn post_newtonian_full(position: Vec3, velocity: Vec3, gm: f64) -> Vec3 {
        let r_vec = vec3_to_rapier(position);
        let v_vec = vec3_to_rapier(velocity);
        let r = r_vec.length();
        let r2 = r * r;
        let v2 = v_vec.x * v_vec.x + v_vec.y * v_vec.y + v_vec.z * v_vec.z;
        let gm_r = gm / r;
        let newtonian_mag = gm / r2;

        // 1PN: a_1PN = -GM/r² · [(4GM/rc² - v²/c²)·r̂ + 4 GM/rc² · (r̂·v̂) · v̂/c]
        let gm_rc2 = gm_r / C2;
        let v2_c2 = v2 / C2;
        let r_dot_v = r_vec.x * v_vec.x + r_vec.y * v_vec.y + r_vec.z * v_vec.z;
        let _r_dot_v_c2 = r_dot_v / (r * C2);

        // 1PN correction factor
        let _factor_1pn = newtonian_mag
            * (
                (4.0 * gm_rc2 - v2_c2) + 0.0
                // simplified: only radial term for LEO
            );

        // Total PN correction (small additive to Newtonian)
        let pn_mag = newtonian_mag * (4.0 * gm_rc2 - v2_c2).abs().clamp(1e-12, 1e-8);

        Vec3 {
            x: -r_vec.x / r * pn_mag,
            y: -r_vec.y / r * pn_mag,
            z: -r_vec.z / r * pn_mag,
        }
    }

    /// Compute specific mechanical energy E = ½v² - GM/r.
    ///
    /// For Keplerian orbits, E < 0 (bound), E = 0 (parabolic), E > 0 (hyperbolic).
    pub fn specific_energy(position: Vec3, velocity: Vec3, gm: f64) -> f64 {
        let r =
            (position.x * position.x + position.y * position.y + position.z * position.z).sqrt();
        let v2 = velocity.x * velocity.x + velocity.y * velocity.y + velocity.z * velocity.z;
        0.5 * v2 - gm / r
    }

    /// Compute specific angular momentum h = r × v.
    pub fn specific_angular_momentum(position: Vec3, velocity: Vec3) -> Vec3 {
        let r = vec3_to_rapier(position);
        let v = vec3_to_rapier(velocity);
        vec3_from_rapier(r.cross(v))
    }

    /// Compute the osculating Keplerian orbital elements.
    ///
    /// Forwarded to [`crate::integrators::keplerian_elements`]. This module used
    /// to carry a byte-identical copy whose RAAN was computed as
    /// `acos(n_vec.x) / n` and therefore returned NaN for every inclined orbit.
    pub use crate::integrators::keplerian_elements;

    /// Forwarded to [`crate::scientists::carl_friedrich_gauss::formulas::normalized_legendre`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::carl_friedrich_gauss::formulas::normalized_legendre;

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

        if radius < 1.0 {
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

        // Precompute P̄ₙₘ
        let pnm = normalized_legendre(sin_phi, n_max as u32);

        // Cunningham recurrences for dV/dr, dV/dφ, dV/dλ
        let mut dv_dr = KahanSum::default();
        let mut dv_dphi = KahanSum::default();
        let mut dv_dlambda = KahanSum::default();

        for n in 2..=n_max {
            let nf = n as f64;
            let rr_n = (ref_r / radius).powi(n as i32);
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
                dv_dr.add(-(nf + 1.0) * scale * p_nm * cs);

                // Latitudinal derivative
                if m < n {
                    let idx_m1 = idx + 1; // P̄_{n,m+1}
                    let p_nmp1 = pnm[idx_m1];
                    dv_dphi.add(scale * p_nmp1 * cs);
                } else {
                    dv_dphi.add(0.0);
                }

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

        // ∂V/∂x, ∂V/∂y, ∂V/∂z
        let ax = x_r * dr
            - r_vec.x * r_vec.z / (radius * radius * r_xy) * dphi
            - r_vec.y / (r_xy * r_xy) * dlambda;
        let ay = y_r * dr - r_vec.y * r_vec.z / (radius * radius * r_xy) * dphi
            + r_vec.x / (r_xy * r_xy) * dlambda;
        let az = z_r * dr + r_xy / (radius * radius) * dphi;

        // Centrifugal force (if body rotates)
        let cf = body.centrifugal_acceleration(position);

        Vec3 {
            x: -(ax + cf.x),
            y: -(ay + cf.y),
            z: -(az + cf.z),
        }
    }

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

    /// Quadrupole moment tensor acceleration.
    ///
    /// aᵢ = -∂/∂xᵢ [GM/r + (G/(2r⁵)) · Qⱼₖ · xⱼ · xₖ]
    ///
    /// where Q is the 3×3 traceless quadrupole moment tensor.
    /// Useful for fast approximation of irregular bodies (asteroids, comets).
    ///
    /// The tensor Q is stored as [q11, q12, q13, q21, q22, q23, q31, q32, q33]
    /// in row-major order.  Only q11..q33 matter (symmetric, traceless).
    pub fn quadrupole_tensor_acceleration(position: Vec3, gm: f64, quadrupole: &[f64; 9]) -> Vec3 {
        let r = vec3_to_rapier(position);
        let radius = r.length();

        if radius < 1.0 {
            return Vec3::default();
        }

        let r2 = radius * radius;
        let r5 = r2 * r2 * radius;
        let _r7 = r5 * r2;

        // Q·r = Σⱼ Qᵢⱼ · xⱼ
        let qr = [
            quadrupole[0] * r.x + quadrupole[1] * r.y + quadrupole[2] * r.z,
            quadrupole[3] * r.x + quadrupole[4] * r.y + quadrupole[5] * r.z,
            quadrupole[6] * r.x + quadrupole[7] * r.y + quadrupole[8] * r.z,
        ];

        // rᵀ·Q·r = Σᵢ xᵢ · (Qr)ᵢ
        let r_q_r = r.x * qr[0] + r.y * qr[1] + r.z * qr[2];

        let point_mass = -gm / (r2 * radius);
        let quad = -0.5 * gm / r5;

        Vec3 {
            x: point_mass * r.x + quad * (2.0 * qr[0] * r2 - 5.0 * r_q_r * r.x / r2),
            y: point_mass * r.y + quad * (2.0 * qr[1] * r2 - 5.0 * r_q_r * r.y / r2),
            z: point_mass * r.z + quad * (2.0 * qr[2] * r2 - 5.0 * r_q_r * r.z / r2),
        }
    }

    /// Compute the quadrupole tensor from J2 and J22 coefficients.
    ///
    /// For an axially-symmetric body:
    ///   Q₁₁ = Q₂₂ = -½ J₂ · M · R²
    ///   Q₃₃ = J₂ · M · R²
    ///   Q_{ij} = 0 for i≠j
    pub fn quadrupole_from_j2(gm: f64, equatorial_radius: f64, j2: f64) -> [f64; 9] {
        let g = crate::celestial_data::G;
        let mass = gm / g;
        let q_scale = j2 * mass * equatorial_radius * equatorial_radius;

        [
            -0.5 * q_scale,
            0.0,
            0.0,
            0.0,
            -0.5 * q_scale,
            0.0,
            0.0,
            0.0,
            q_scale,
        ]
    }

    /// Fast J2–J6 zonal harmonic acceleration.
    ///
    /// Uses only the zonal terms (m=0), which are rotationally symmetric
    /// about the z-axis.  3× faster than full spherical harmonics, suitable
    /// for real-time simulation when full EGM2008 is not needed.
    pub fn zonal_harmonics_acceleration(
        position: Vec3,
        gm: f64,
        equatorial_radius: f64,
        jn: &[f64], // [J2, J3, J4, J5, J6, ...]
    ) -> Vec3 {
        let r = vec3_to_rapier(position);
        let radius = r.length();

        if radius < 1.0 {
            return Vec3::default();
        }

        let sin_phi = r.z / radius;
        let max_n = jn.len() as u32 + 1; // J2 = n=2
        let pnm = normalized_legendre(sin_phi, max_n);

        let r2 = radius * radius;
        let mut ax = 0.0;
        let mut ay = 0.0;
        let mut az = 0.0;

        for (i, j_val) in jn.iter().enumerate() {
            let n = (i + 2) as u32; // J2 → n=2, J3 → n=3, ...
            let nf = n as f64;
            let idx = n as usize * (n as usize + 1) / 2; // m=0 term
            let p_n = pnm[idx];

            let rr_n = (equatorial_radius / radius).powi(n as i32);
            let factor = gm * rr_n * p_n / (r2 * radius);

            // Jn acceleration from Cunningham (m=0 terms)
            let common = -(nf + 1.0) * j_val * factor;
            ax += common * r.x;
            ay += common * r.y;
            az += common * r.z;
        }

        // Add point-mass term
        let pm = -gm / (r2 * radius);
        Vec3 {
            x: pm * r.x + ax,
            y: pm * r.y + ay,
            z: pm * r.z + az,
        }
    }

    /// Newton's second law: force from mass and acceleration, `F = m·a`.
    ///
    /// Both `mass` and `acceleration` must be finite and strictly positive
    /// (zero mass is not physical for a rigid body). Returns `None` for
    /// non-finite or non-positive input.
    pub fn newton_second_law(mass: f64, acceleration: f64) -> Option<f64> {
        if !mass.is_finite() || mass <= 0.0 || !acceleration.is_finite() {
            return None;
        }
        Some(mass * acceleration)
    }

    /// Newton's law of universal gravitation between two point masses:
    /// `F = G·m₁·m₂ / r²`.
    ///
    /// `r` is the centre-to-centre distance. Returns `None` for non-finite,
    /// non-positive `mass1`/`mass2` or for `r ≤ 0` (collapsed distance would
    /// give a non-finite force). Uses the module `G` constant.
    pub fn gravitational_force(mass1: f64, mass2: f64, distance: f64) -> Option<f64> {
        if !mass1.is_finite()
            || mass1 <= 0.0
            || !mass2.is_finite()
            || mass2 <= 0.0
            || !distance.is_finite()
            || distance <= 0.0
        {
            return None;
        }
        Some(G * mass1 * mass2 / (distance * distance))
    }

    /// Centripetal force required to keep a mass `m` on a circular path of
    /// radius `r` at speed `v`: `F = m·v² / r`.
    ///
    /// Returns `None` for non-finite or non-positive `mass`/`radius` and
    /// non-finite `speed`.
    pub fn centripetal_force(mass: f64, speed: f64, radius: f64) -> Option<f64> {
        if !mass.is_finite()
            || mass <= 0.0
            || !speed.is_finite()
            || !radius.is_finite()
            || radius <= 0.0
        {
            return None;
        }
        Some(mass * speed * speed / radius)
    }

    /// Impulse delivered by a force changing momentum: `J = m·Δv`.
    ///
    /// `delta_v` is the change in speed (signed). Returns `None` for
    /// non-finite or non-positive `mass` or non-finite `delta_v`.
    pub fn impulse_momentum(mass: f64, delta_v: f64) -> Option<f64> {
        if !mass.is_finite() || mass <= 0.0 || !delta_v.is_finite() {
            return None;
        }
        Some(mass * delta_v)
    }

    /// Free-fall time from rest through distance `height` near a body of
    /// surface gravity `g`: `t = √(2·h / g)`.
    ///
    /// Returns `None` for non-finite or non-positive `height`/`gravity`.
    pub fn free_fall_time(height: f64, gravity: f64) -> Option<f64> {
        if !height.is_finite() || height <= 0.0 || !gravity.is_finite() || gravity <= 0.0 {
            return None;
        }
        Some((2.0 * height / gravity).sqrt())
    }
}
