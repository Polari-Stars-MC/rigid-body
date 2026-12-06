//! `rapier` / `query` / `matmech`: 2 JNI entries.
//!
//! Purpose: spatial and numeric questions: casts, intersections, projections, evaluations.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean materialMechanicsVonMisesYieldCheck(double von_mises_stress, double yield_stress, long out) { mm::material_mechanics_von_mises_yield_check(von_mises_stress, yield_stress, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsTrescaYieldCheck(double sigma_1, double sigma_3, double yield_stress, long out) { mm::material_mechanics_tresca_yield_check(sigma_1, sigma_3, yield_stress, pm::<f64>(out)).0 as jbyte });
