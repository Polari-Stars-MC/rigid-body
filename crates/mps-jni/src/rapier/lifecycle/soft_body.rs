//! `rapier` / `lifecycle` / `soft_body`: 28 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// ── Phase 5e: soft-body JNI gateway (exposes 15 soft_body_* FFIs to Java/FFM) ─────
// Maps one-to-one onto the mps-core FFIs of Phase 5a/5b/5d/5f. The FFM side links these
// `Java_org_polaris2023_mps_MPSNative_*` symbols directly through the Java 25 Linker, so this
// file is the gateway shared by JNI + FFM. Id-returning calls keep the `u32::MAX` sentinel (after conversion to jlong the Java
// side compares == 0xFFFFFFFFL); boolean calls return `Bool` via `.0 as jbyte` (0/1).
// Phase 5a: generic soft-body construction (any topology: particles / springs / XPBD distance constraints / tetrahedra)
jni!(long softBodyCreate(long world, double gravity_x, double gravity_y, double gravity_z) {
    id_or_fail(sb::soft_body_create(wm(world), v3(gravity_x, gravity_y, gravity_z)))
});

jni!(long softBodyClone(long world, int id) { id_or_fail(sb::soft_body_clone(wm(world), id as u32)) });

jni!(long softBodyAddParticle(long world, int id, double x, double y, double z, double mass, int pinned) {
    // 0 is a legal particle index; failure uses u32::MAX -> -1
    id_or_fail(sb::soft_body_add_particle(wm(world), id as u32, x, y, z, mass, jb(pinned)))
});

jni!(boolean softBodyAddSpring(long world, int id, int a, int b, double stiffness, double damping) { sb::soft_body_add_spring(wm(world), id as u32, a as u32, b as u32, stiffness, damping).0 as jbyte });

jni!(boolean softBodyAddDistanceConstraint(long world, int id, int a, int b, double compliance) { sb::soft_body_add_distance_constraint(wm(world), id as u32, a as u32, b as u32, compliance).0 as jbyte });

jni!(boolean softBodyAddTetrahedron(long world, int id, int a, int b, int c, int d) { sb::soft_body_add_tetrahedron(wm(world), id as u32, a as u32, b as u32, c as u32, d as u32).0 as jbyte });

// Phase 21: adaptive tetrahedron subdivision (1 -> 4 barycentric split)
jni!(int softBodySubdivideTetrahedra(long world, int id, double maxEdgeLen) { sb::soft_body_subdivide_tetrahedra(wm(world), id as u32, maxEdgeLen) as jint });

jni!(boolean softBodyAddTriangle(long world, int id, int a, int b, int c) { sb::soft_body_add_triangle(wm(world), id as u32, a as u32, b as u32, c as u32).0 as jbyte });

jni!(boolean softBodyAddBending(long world, int id, int p, int q) { sb::soft_body_add_bending(wm(world), id as u32, p as u32, q as u32).0 as jbyte });

jni!(long softBodyBuildTetraMesh(long world, double gravity_x, double gravity_y, double gravity_z, long particles, int particles_len, long tets, int tets_len, double particle_mass, double compliance, int iterations) { id_or_fail(sb::soft_body_build_tetra_mesh(wm(world), v3(gravity_x, gravity_y, gravity_z), p::<Vec3>(particles), checked_u32_from_jint(particles_len), p::<u32>(tets), checked_u32_from_jint(tets_len), particle_mass, compliance, checked_u32_from_jint(iterations))) });

// Phase 33: rope / hair soft-body builders
jni!(long softBodyBuildRope(long world, double start_x, double start_y, double start_z, double end_x, double end_y, double end_z, int n, double particle_mass, double compliance, int iterations, int pin_start, int pin_end, int closed, int bending) { id_or_fail(sb::soft_body_build_rope(wm(world), start_x, start_y, start_z, end_x, end_y, end_z, checked_u32_from_jint(n), particle_mass, compliance, checked_u32_from_jint(iterations), pin_start as u8, pin_end as u8, closed as u8, bending as u8)) });

// Phase 34: grid / block soft-body builders
jni!(long softBodyBuildGrid(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, int nx, int ny, int nz, double particle_mass, double compliance, int iterations, int pin_boundary) { id_or_fail(sb::soft_body_build_grid(wm(world), min_x, min_y, min_z, max_x, max_y, max_z, checked_u32_from_jint(nx), checked_u32_from_jint(ny), checked_u32_from_jint(nz), particle_mass, compliance, checked_u32_from_jint(iterations), pin_boundary as u8)) });

// Phase 4 + 5d: voxel-grid soft-body construction + destruction interlock
jni!(long softBodyVoxelBuild(long world, long voxels, int voxels_len, int size_x, int size_y, int size_z, double voxel_size, double origin_x, double origin_y, double origin_z, double particle_mass, double stiffness, double damping, int pin_boundary) {
    // 0 is a legal id; failure uses u32::MAX -> -1
    id_or_fail(sb::soft_body_voxel_build(wm(world), voxels as *const u8, checked_u32_from_jint(voxels_len), checked_u32_from_jint(size_x), checked_u32_from_jint(size_y), checked_u32_from_jint(size_z), voxel_size, v3(origin_x, origin_y, origin_z), particle_mass, stiffness, damping, jb(pin_boundary)))
});

jni!(boolean softBodyVoxelDig(long world, int id, int cell_x, int cell_y, int cell_z) { sb::soft_body_voxel_dig(wm(world), id as u32, cell_x as u32, cell_y as u32, cell_z as u32).0 as jbyte });

jni!(boolean softBodyRemoveParticle(long world, int id, int index) { sb::soft_body_remove_particle(wm(world), id as u32, index as u32).0 as jbyte });

jni!(boolean softBodyDestroy(long world, int id) { sb::soft_body_destroy(wm(world), id as u32).0 as jbyte });

jni!(boolean softBodyRestoreState(long world, int id, long data, int data_len) { sb::soft_body_restore_state(wm(world), id as u32, pm::<u8>(data), checked_u32_from_jint(data_len)).0 as jbyte });

jni!(boolean softBodyClearWind(long world, int id) { sb::soft_body_clear_wind(wm(world), id as u32).0 as jbyte });

// Phase 28: clear/disabling variants for the *set_* material toggles
jni!(boolean softBodyClearPressure(long world, int id) { sb::soft_body_clear_pressure(wm(world), id as u32).0 as jbyte });

jni!(boolean softBodyClearSelfCollision(long world, int id) { sb::soft_body_clear_self_collision(wm(world), id as u32).0 as jbyte });

jni!(boolean softBodyClearCrossCollision(long world, int id) { sb::soft_body_clear_cross_collision(wm(world), id as u32).0 as jbyte });

jni!(boolean softBodyClearVolumeConservation(long world, int id) { sb::soft_body_clear_volume_conservation(wm(world), id as u32).0 as jbyte });

jni!(boolean softBodyClearCohesion(long world, int id) { sb::soft_body_clear_cohesion(wm(world), id as u32).0 as jbyte });

// Phase 8: anchor any soft-body particle to a rigid body + unbind
jni!(boolean softBodyAttachParticle(long world, int id, int particle, long body, double ax, double ay, double az) { sb::soft_body_attach_particle(wm(world), id as u32, particle as u32, body as u64, Vec3 { x: ax, y: ay, z: az }).0 as jbyte });

jni!(boolean softBodyDetachParticle(long world, int id, int particle) { sb::soft_body_detach_particle(wm(world), id as u32, particle as u32).0 as jbyte });

jni!(boolean softBodyClearNeoHookean(long world, int id) { sb::soft_body_clear_neo_hookean(wm(world), id as u32).0 as jbyte });

jni!(boolean softBodyClearCorotated(long world, int id) { sb::soft_body_clear_corotated(wm(world), id as u32).0 as jbyte });

// Phase 5f: soft chain (soft_chain) JNI binding
jni!(long softChainCreate(long world, int nodeCount, double spacing, double nodeMass, double nodeRadius, long anchor, double ax, double ay, double az, double stiffness, double damping) {
    handle_or_fail(sb::soft_chain_create(wm(world), checked_u32_from_jint(nodeCount), spacing, nodeMass, nodeRadius, anchor as RRaw, v3(ax, ay, az), stiffness, damping) as u64)
});
