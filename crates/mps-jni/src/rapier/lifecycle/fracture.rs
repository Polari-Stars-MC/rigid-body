//! `rapier` / `lifecycle` / `fracture`: 7 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// =========================================================================
// Fracture mechanics — Griffith / S-N / Miner / stress intensity / fragments
// =========================================================================
// All `out_report` args are `long` pointers to C-layout report buffers written
// back to the caller (read with Unsafe). Report sizes/offsets (bytes):
//   StressIntensityReport 24: stress_intensity@0, critical@8(u8), safety_factor@16
//   GriffithReport        32: critical_stress@0, energy_release_rate@8, critical_er_rate@16, will_fracture@24(u8)
//   MinerDamageReport     24: damage@0, remaining_life_fraction@8, failed@16(u8)
//   SnCurveReport        16: cycles_to_failure@0, infinite_life@8(u8)
//   FractureEnergyReport 32: available_energy@0, surface_energy_required@8, fragment_kinetic_energy@16, will_fracture@24(u8)
//   FractureModeReport   24: mode@0(u32), driving_stress@8, mixed_mode_ratio@16
//   FractureReplaceReport 12: fragment_count@0(u32), joint_count@4(u32), removed_source@8(u8)
// `material` (fractureGriffithCriterion) is a `long` to a 40-byte FractureMaterial
//   buffer: youngs_modulus@0, poisson_ratio@8, fracture_toughness@16, surface_energy@24, density@32.
// `fragments` (worldReplaceBodyWithFractureFragments) is a `long` to an array of
//   96-byte FractureFragmentDesc buffers: local_center@0, half_extents@24, initial_velocity@48,
//   density@72, friction@80, restitution@88.
jni!(boolean fractureStressIntensityFactor(double stress, double crack_length, double geometry_factor, double fracture_toughness, long out_report) {
    fr::fracture_stress_intensity_factor(stress, crack_length, geometry_factor, fracture_toughness, pm::<StressIntensityReport>(out_report)).0 as jbyte
});

jni!(boolean fractureGriffithCriterion(double stress, double crack_length, long material, long out_report) {
    let Some(material) = read_arg(p::<FractureMaterial>(material)) else { return 0 };
    fr::fracture_griffith_criterion(stress, crack_length, material, pm::<GriffithReport>(out_report)).0 as jbyte
});

jni!(boolean fractureMinerDamage(long cycle_counts, int count, long cycles_to_failure, long out_report) {
    fr::fracture_miner_damage(p::<f64>(cycle_counts), p::<f64>(cycles_to_failure), checked_u32_from_jint(count), pm::<MinerDamageReport>(out_report)).0 as jbyte
});

jni!(boolean fractureSnCurveLife(double stress_amplitude, double coefficient, double exponent, double endurance_limit, long out_report) {
    fr::fracture_sn_curve_life(stress_amplitude, coefficient, exponent, endurance_limit, pm::<SnCurveReport>(out_report)).0 as jbyte
});

jni!(boolean fractureEnergyRelease(double strain_energy, double new_surface_area, double surface_energy, double kinetic_energy, long out_report) {
    fr::fracture_energy_release(strain_energy, new_surface_area, surface_energy, kinetic_energy, pm::<FractureEnergyReport>(out_report)).0 as jbyte
});

jni!(boolean fractureModeFromStress(double tensile_stress, double shear_stress, double compressive_stress, long out_report) {
    fr::fracture_mode_from_stress(tensile_stress, shear_stress, compressive_stress, pm::<FractureModeReport>(out_report)).0 as jbyte
});

jni!(boolean worldReplaceBodyWithFractureFragments(long world, long source_body, long fragments, int fragment_count, int connect_fragments, int remove_source, long out_body_handles, long out_joint_handles, int capacity, long out_report) {
    fr::world_replace_body_with_fracture_fragments(
        wm(world), source_body as RRaw, p::<FractureFragmentDesc>(fragments),
        checked_u32_from_jint(fragment_count), jb(connect_fragments), jb(remove_source),
        pm::<RRaw>(out_body_handles), pm::<JRaw>(out_joint_handles), checked_u32_from_jint(capacity),
        pm::<FractureReplaceReport>(out_report)).0 as jbyte
});
