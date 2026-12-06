//! `rapier` / `simulate` / `molecular`: 2 JNI entries.
//!
//! Purpose: advancing, syncing and applying forces to a live world.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// Apply intermolecular forces between two rigid bodies in the world.
// `particle_a` / `particle_b` are `long` pointers to a `MolecularParticle`
// byte buffer (80 bytes, C layout: position@0, velocity@24, mass@48, charge@56,
// epsilon@64, sigma@72 — each Vec3 is 24 bytes). `out_report` is a `long`
// pointer to a 128-byte `MolecularPairReport` buffer (displacement@0, distance@24,
// lennard_jones_potential@32, coulomb_potential@40, total_potential@48,
// lennard_jones_force@56, coulomb_force@80, total_force@104). The caller fills
// the two particle buffers with Unsafe; the report buffer is written back.
jni!(boolean molecularApplyPairForces(long world, long body_a, long body_b, long particle_a, long particle_b, double coulomb_constant, double relative_permittivity, double cutoff_radius, double softening, int lennard_jones_enabled, int coulomb_enabled, int wake_up, long out_report) {
    let (Some(particle_a), Some(particle_b)) = (
        read_arg(p::<MolecularParticle>(particle_a)),
        read_arg(p::<MolecularParticle>(particle_b)),
    ) else { return 0 };
    mol::molecular_apply_pair_forces(
        wm(world), body_a as RRaw, body_b as RRaw,
        particle_a, particle_b,
        MolecularForceLaw { coulomb_constant, relative_permittivity, cutoff_radius, softening, lennard_jones_enabled: jb(lennard_jones_enabled), coulomb_enabled: jb(coulomb_enabled) },
        jb(wake_up), pm::<MolecularPairReport>(out_report)).0 as jbyte
});

jni!(boolean molecularApplyPairForcesFlag(long world, long body_a, long body_b, long particle_a, long particle_b, double coulomb_constant, double relative_permittivity, double cutoff_radius, double softening, int lennard_jones_enabled, int coulomb_enabled, int wake_up, long out_report) {
    let (Some(particle_a), Some(particle_b)) = (
        read_arg(p::<MolecularParticle>(particle_a)),
        read_arg(p::<MolecularParticle>(particle_b)),
    ) else { return 0 };
    mol::molecular_apply_pair_forces_flag(
        wm(world), body_a as RRaw, body_b as RRaw,
        particle_a, particle_b,
        MolecularForceLaw { coulomb_constant, relative_permittivity, cutoff_radius, softening, lennard_jones_enabled: jb(lennard_jones_enabled), coulomb_enabled: jb(coulomb_enabled) },
        jb(wake_up), pm::<MolecularPairReport>(out_report)) as jbyte
});
