//! Legacy domain module — the formulas have moved to `crate::scientists::albert_einstein::formulas::*`.
//! This file remains as a re-export compatibility layer, so the existing call path
//! `mps_formula::cosmology::<fn>` resolves to the corresponding scientist formula definition. Note that
//! the function bodies are identical to pierre_simon_laplace; albert_einstein is chosen explicitly to
//! avoid a glob conflict (E0252).

pub use crate::scientists::albert_einstein::formulas::einstein_de_sitter_age;
pub use crate::scientists::albert_einstein::formulas::friedmann_hubble_distance;
pub use crate::scientists::albert_einstein::formulas::hubble_flow_velocity;
pub use crate::scientists::albert_einstein::formulas::luminosity_distance_hubble;
