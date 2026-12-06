//! `rapier` / `state` / `matmech`: 19 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// =========================================================================
// Material mechanics — Hooke / elastic moduli / yield / fracture / fatigue / beam
// =========================================================================
// All functions take `f64` inputs and a `long out` pointer to a caller-allocated
// `f64` slot; the computed value is written there and the result is `boolean`
// (false on invalid input or null out). `principal_stresses` writes 3 `f64` into
// a 24-byte buffer; `miners_damage` reads `count` `f64` from a `ratios` buffer.
jni!(boolean materialMechanicsHookesLawUniaxial(double stress, double youngs_modulus, long out) { mm::material_mechanics_hookes_law_uniaxial(stress, youngs_modulus, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsStressFromStrain(double youngs_modulus, double strain, long out) { mm::material_mechanics_stress_from_strain(youngs_modulus, strain, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsShearModulus(double youngs_modulus, double poisson_ratio, long out) { mm::material_mechanics_shear_modulus(youngs_modulus, poisson_ratio, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsBulkModulus(double youngs_modulus, double poisson_ratio, long out) { mm::material_mechanics_bulk_modulus(youngs_modulus, poisson_ratio, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsLameLambda(double youngs_modulus, double poisson_ratio, long out) { mm::material_mechanics_lame_lambda(youngs_modulus, poisson_ratio, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsVonMisesStress(double sx, double sy, double sz, double txy, double tyz, double tzx, long out) { mm::material_mechanics_von_mises_stress(sx, sy, sz, txy, tyz, tzx, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsTrescaShearStress(double sigma_1, double sigma_3, long out) { mm::material_mechanics_tresca_shear_stress(sigma_1, sigma_3, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsKiCenterCrack(double stress, double crack_half_length, long out) { mm::material_mechanics_ki_center_crack(stress, crack_half_length, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsKiEdgeCrack(double stress, double crack_length, long out) { mm::material_mechanics_ki_edge_crack(stress, crack_length, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsCriticalCrackLength(double stress, double fracture_toughness, long out) { mm::material_mechanics_critical_crack_length(stress, fracture_toughness, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsBasquinStressAmplitude(double cycles_to_failure, double fatigue_strength_coefficient, double fatigue_exponent, long out) { mm::material_mechanics_basquin_stress_amplitude(cycles_to_failure, fatigue_strength_coefficient, fatigue_exponent, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsBasquinCyclesToFailure(double stress_amplitude, double fatigue_strength_coefficient, double fatigue_exponent, long out) { mm::material_mechanics_basquin_cycles_to_failure(stress_amplitude, fatigue_strength_coefficient, fatigue_exponent, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsCoffinMansonStrainAmplitude(double cycles_to_failure, double ductility_coefficient, double ductility_exponent, long out) { mm::material_mechanics_coffin_manson_strain_amplitude(cycles_to_failure, ductility_coefficient, ductility_exponent, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsGoodmanCorrection(double stress_amplitude, double mean_stress, double ultimate_tensile, long out) { mm::material_mechanics_goodman_correction(stress_amplitude, mean_stress, ultimate_tensile, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsNortonCreepRate(double stress, double temperature, double a, double n, double activation_energy, double gas_constant, long out) { mm::material_mechanics_norton_creep_rate(stress, temperature, a, n, activation_energy, gas_constant, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsBeamBendingStress(double bending_moment, double distance_from_neutral_axis, double area_moment_of_inertia, long out) { mm::material_mechanics_beam_bending_stress(bending_moment, distance_from_neutral_axis, area_moment_of_inertia, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsSlendernessRatio(double effective_length_factor, double column_length, double radius_of_gyration, long out) { mm::material_mechanics_slenderness_ratio(effective_length_factor, column_length, radius_of_gyration, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsPrincipalStresses(double sx, double sy, double sz, double txy, double tyz, double tzx, long out) { mm::material_mechanics_principal_stresses(sx, sy, sz, txy, tyz, tzx, pm::<f64>(out)).0 as jbyte });

jni!(boolean materialMechanicsMinersDamage(long ratios, int count, long out) { mm::material_mechanics_miners_damage(p::<f64>(ratios), checked_u32_from_jint(count), pm::<f64>(out)).0 as jbyte });
