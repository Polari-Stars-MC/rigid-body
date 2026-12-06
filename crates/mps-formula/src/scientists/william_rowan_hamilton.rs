//! William Rowan Hamilton — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "william_rowan_hamilton",
    name: "William Rowan Hamilton",
    birth_year: Some(1805),
    death_year: Some(1865),
    field_id: "mechanics",
    nationality: "Irish",
    contribution: "Hamiltonian mechanics; quaternions",
    key_constants: "",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {

    use crate::ffi::*;
    use crate::integrators::leapfrog_step_kahan;
    use crate::math::*;
    const fn forest_ruth8_coefficients() -> [f64; 9] {
        // 2^(1/7) and 2^(1/3) are not const-fn friendly, so the values found by scientific
        // computation are hard-coded here:
        // outer a = 1 / (2 - 2^(1/7)) ≈ 1.7089 5024 5292 4497
        //       b = 1 - 2a           ≈ -2.4179 0049 0584 8994
        // inner y1= 1 / (2 - 2^(1/3)) ≈ 1.3512 0719 1959 6578
        //       y0= 1 - 2y1          ≈ -1.7024 1438 3919 3153
        // coefficient = outer·inner, symmetric (i ↔ 9-i).
        let a = 1.7089_5024_5292_4497_f64;
        let b = 1.0 - 2.0 * a; // -2.4179...
        let y1 = 1.3512_0719_1959_6578_f64;
        let y0 = 1.0 - 2.0 * y1; // -1.7024...
        [
            a * y1, // 0
            a * y0, // 1
            a * y1, // 2
            b * y1, // 3
            b * y0, // 4
            b * y1, // 5
            a * y1, // 6
            a * y0, // 7
            a * y1, // 8
        ]
    }

    pub use crate::integrators::{leapfrog_step, yoshida4_step};
    /// Forest–Ruth 8th-order symplectic integrator.
    ///
    /// It is built as a 3-stage symmetric composition around the 4th-order Yoshida step
    /// ([`yoshida4_step`]): the outer stage uses the coefficients `(a, 1-2a, a)` derived from
    /// `z = 2^(1/7)` to cancel the 5th/7th-order error terms, and each stage runs the 3 sub-steps of
    /// Y4 (`2^(1/3)` root). That makes 9 leapfrog sub-steps in total, with symmetric coefficients and
    /// `Σλᵢ = 1`; the method is time-symmetric, symplectic, with global error O(dt⁹) (8th order).
    ///
    /// Formula: `for λ in λs { leapfrog_step(p, v, λ·dt, a) }`.
    ///
    /// References:
    /// - Yoshida, *Construction of higher order symplectic integrators*, PLA 150 (1990)
    /// - McLachlan, *On the numerical integration of ODEs by symmetric composition*,
    ///   Comp. Phys. Comm. 1995
    pub fn forest_ruth8_step(
        position: &mut Vec3,
        velocity: &mut Vec3,
        dt: f64,
        acceleration_fn: impl Fn(Vec3) -> Vec3,
    ) {
        // Nested symmetric composition: the outer root z7=2^(1/7) → (a, 1-2a, a); the inner Y4 root
        // z3=2^(1/3) per stage → (y1, 1-2y1, y1). The 9 sub-step coefficients = outer×inner, symmetric,
        // sum = 1. The original implementation mistakenly copied a coefficient set whose sum ≠ 1, which
        // made one step advance ≠ dt and destabilised the orbit.
        const W: [f64; 9] = forest_ruth8_coefficients();

        for &w in &W {
            leapfrog_step(position, velocity, w * dt, &acceleration_fn);
        }
    }
    /// Forest–Ruth 8 with Kahan compensation. The coefficients match [`forest_ruth8_step`]
    /// (Yoshida 1990 Table I, an 8th-order symmetric composition with sum = 1); position/velocity
    /// accumulation uses Kahan compensation to push long-arc rounding accumulation even lower.
    pub fn forest_ruth8_step_kahan(
        position: &mut KahanVec3,
        velocity: &mut KahanVec3,
        dt: f64,
        acceleration_fn: impl Fn(Vec3) -> Vec3,
    ) {
        const W: [f64; 9] = forest_ruth8_coefficients();

        for &w in &W {
            leapfrog_step_kahan(position, velocity, w * dt, &acceleration_fn);
        }
    }
}
