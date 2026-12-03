//! Jean le Rond d'Alembert — contribution catalogue and formula implementations.
//!
//! d'Alembert's principle and d'Alembert's paradox are the representative formulas. It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "jean_le_rond_dalembert",
    name: "Jean le Rond d'Alembert",
    birth_year: Some(1717),
    death_year: Some(1783),
    field_id: "fluid",
    nationality: "French",
    contribution: "d'Alembert's principle, d'Alembert's paradox",
    key_constants: "d'Alembert operator □",
};

/// Formula implementations under this scientist's name.
pub mod formulas {
    use crate::math::finite_non_negative;

    /// d'Alembert's paradox: the drag force on a body moving steadily through
    /// an *inviscid* (ideal) incompressible fluid is zero. This helper returns
    /// that idealised drag so callers can compare against real (viscous) drag.
    pub fn dalembert_paradox_drag() -> f64 {
        0.0
    }

    /// d'Alembert inertial force for a body of `mass` under acceleration `a`
    /// (the fictitious force introduced to keep Newton's law valid in an
    /// accelerating frame):
    ///
    /// ```text
    /// F_inertial = -mass · a
    /// ```
    pub fn dalembert_inertial_force(mass: f64, acceleration: f64) -> Option<f64> {
        if !finite_non_negative(mass) {
            return None;
        }
        Some(-mass * acceleration)
    }
}
