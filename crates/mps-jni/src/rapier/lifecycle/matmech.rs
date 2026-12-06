//! `rapier` / `lifecycle` / `matmech`: 3 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean materialMechanicsFractureCheck(double stress_intensity, double fracture_toughness, long out) { mm::material_mechanics_fracture_check(stress_intensity, fracture_toughness, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsBeamDeflectionCenterPointLoad(double load, double span, double youngs_modulus, double moment_of_inertia, long out) { mm::material_mechanics_beam_deflection_center_point_load(load, span, youngs_modulus, moment_of_inertia, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsEulerBucklingLoad(double youngs_modulus, double moment_of_inertia, double effective_length_factor, double column_length, long out) { mm::material_mechanics_euler_buckling_load(youngs_modulus, moment_of_inertia, effective_length_factor, column_length, pm::<f64>(out)).0 as jbyte });
