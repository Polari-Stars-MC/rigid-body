//! `rapier` / `state` / `molecular`: 3 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// =========================================================================
// Molecular dynamics — Lennard-Jones & Coulomb potential calculators + forces
// =========================================================================
// `mol` alias is declared in the top-level `use mps_core::rapier::{...}` block.
jni!(double molecularLennardJonesPotential(double r, double epsilon, double sigma) { mol::molecular_lennard_jones_potential(r, epsilon, sigma) });

jni!(double molecularCoulombPotential(double r, double q1, double q2, double k, double eps) { mol::molecular_coulomb_potential(r, q1, q2, k, eps) });

jni!(double molecularVacuumCoulombConstant() { mol::molecular_vacuum_coulomb_constant() });
