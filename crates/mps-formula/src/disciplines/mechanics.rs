//! Classical Mechanics — first-level discipline record.
//!
//! Aligned with the `scientists` module through `field_id = "mechanics"`. Pure data plus a
//! `pub use` window for the formulas: this file re-exports every scientist's `formulas::`
//! entry points in this discipline, so `crate::disciplines::mechanics::*` yields all of its
//! formulas. A name-colliding function keeps the first owner's binding (lexicographic order)
//! and later namesakes are re-exported under the `_<owner>` alias to avoid an E0252 duplicate
//! definition. It does not depend on Rapier / `WorldHandle`.

use super::Discipline;

/// Record of this discipline.
#[allow(dead_code)]
pub const DISCIPLINE: Discipline = Discipline {
    field_id: "mechanics",
    name_zh: "经典力学",
    name_en: "Classical Mechanics",
    parent_id: "",
    summary: "The laws of motion of particles and rigid bodies, Newton laws, Lagrangian/Hamiltonian formulations",
    key_symbols: "F=ma, L, H",
};

/// Re-export window for the formula functions of every scientist in this discipline (sorted lexicographically).
/// Later owners of a name-colliding function import it under the `_<owner>` alias, avoiding an E0252 duplicate definition.
///
/// It covers the `formulas` modules of the following scientists:
///   - `crate::scientists::galileo_galilei::formulas`
///   - `crate::scientists::isaac_newton::formulas`
///   - `crate::scientists::joseph_louis_lagrange::formulas`
///   - `crate::scientists::leonhard_euler::formulas`
///   - `crate::scientists::william_rowan_hamilton::formulas`
#[allow(unused_imports)]
pub use self::__formulas_reexports::*;

/// Private re-export relay module carrying every `pub use crate::scientists::...`.
/// The public layer is exposed only through the glob on the line above, which isolates the scope of `#[allow(unused_imports)]`.
mod __formulas_reexports {
    pub use crate::scientists::galileo_galilei::formulas::free_fall_distance;
    pub use crate::scientists::galileo_galilei::formulas::free_fall_velocity;
    pub use crate::scientists::galileo_galilei::formulas::inclined_plane_speed;
    pub use crate::scientists::galileo_galilei::formulas::pendulum_period_simple;
    pub use crate::scientists::galileo_galilei::formulas::projectile_range;
    pub use crate::scientists::isaac_newton::formulas::carlson_rd;
    pub use crate::scientists::isaac_newton::formulas::carlson_rf;
    pub use crate::scientists::isaac_newton::formulas::centripetal_force;
    pub use crate::scientists::isaac_newton::formulas::ellipsoid_gravity;
    pub use crate::scientists::isaac_newton::formulas::free_fall_time;
    pub use crate::scientists::isaac_newton::formulas::gravitational_force;
    pub use crate::scientists::isaac_newton::formulas::impulse_momentum;
    pub use crate::scientists::isaac_newton::formulas::keplerian_elements;
    pub use crate::scientists::isaac_newton::formulas::newton_second_law;
    pub use crate::scientists::isaac_newton::formulas::normalized_legendre;
    pub use crate::scientists::isaac_newton::formulas::post_newtonian_1pn;
    pub use crate::scientists::isaac_newton::formulas::post_newtonian_2pn;
    pub use crate::scientists::isaac_newton::formulas::post_newtonian_full;
    pub use crate::scientists::isaac_newton::formulas::quadrupole_from_j2;
    pub use crate::scientists::isaac_newton::formulas::quadrupole_tensor_acceleration;
    pub use crate::scientists::isaac_newton::formulas::specific_angular_momentum;
    pub use crate::scientists::isaac_newton::formulas::specific_energy;
    pub use crate::scientists::isaac_newton::formulas::spherical_harmonics_acceleration;
    pub use crate::scientists::isaac_newton::formulas::zonal_harmonics_acceleration;
    pub use crate::scientists::joseph_louis_lagrange::formulas::adaptive_step_size;
    pub use crate::scientists::joseph_louis_lagrange::formulas::carlson_rd as carlson_rd_joseph_louis_lagrange;
    pub use crate::scientists::joseph_louis_lagrange::formulas::carlson_rf as carlson_rf_joseph_louis_lagrange;
    pub use crate::scientists::joseph_louis_lagrange::formulas::step_accepted;
    pub use crate::scientists::leonhard_euler::formulas::blasius_displacement_thickness;
    pub use crate::scientists::leonhard_euler::formulas::blasius_momentum_thickness;
    pub use crate::scientists::leonhard_euler::formulas::blasius_thickness;
    pub use crate::scientists::leonhard_euler::formulas::compute_fluid_forces;
    pub use crate::scientists::leonhard_euler::formulas::euler_buckling_load;
    pub use crate::scientists::leonhard_euler::formulas::laminar_skin_friction;
    pub use crate::scientists::leonhard_euler::formulas::navier_stokes_simplified_step;
    pub use crate::scientists::leonhard_euler::formulas::slenderness_ratio;
    pub use crate::scientists::leonhard_euler::formulas::sph_estimate_density;
    pub use crate::scientists::leonhard_euler::formulas::sph_estimate_forces;
    pub use crate::scientists::leonhard_euler::formulas::sph_poly6_kernel;
    pub use crate::scientists::leonhard_euler::formulas::sph_spiky_gradient;
    pub use crate::scientists::leonhard_euler::formulas::sph_viscosity_laplacian;
    pub use crate::scientists::leonhard_euler::formulas::turbulent_skin_friction;
    pub use crate::scientists::william_rowan_hamilton::formulas::forest_ruth8_step;
    pub use crate::scientists::william_rowan_hamilton::formulas::forest_ruth8_step_kahan;
    pub use crate::scientists::william_rowan_hamilton::formulas::leapfrog_step;
    pub use crate::scientists::william_rowan_hamilton::formulas::yoshida4_step;
}
