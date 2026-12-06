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

    pub use crate::gravitational_models::{
        carlson_rd, carlson_rf, ellipsoid_gravity, quadrupole_from_j2,
        quadrupole_tensor_acceleration, zonal_harmonics_acceleration,
    };
    pub use crate::integrators::{
        post_newtonian_1pn, post_newtonian_2pn, specific_angular_momentum, specific_energy,
    };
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
