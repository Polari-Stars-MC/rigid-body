//! `rapier` / `readback` / `soft_body`: 12 JNI entries.
//!
//! Purpose: reading the native side back into Java: buffers, arrays, snapshots, state blobs.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean softBodyReadAabb(long world, int id, long out_min, long out_max, long out_centroid) { sb::soft_body_read_aabb(wcp(world), id as u32, pm::<Vec3>(out_min), pm::<Vec3>(out_max), pm::<Vec3>(out_centroid)).0 as jbyte });

jni!(boolean softBodySaveState(long world, int id, long out, int out_capacity) { sb::soft_body_save_state(wcp(world), id as u32, pm::<u8>(out), checked_u32_from_jint(out_capacity)).0 as jbyte });

// Phase 5i: topology read-back (for rendering) -- bulk read-back of particle positions/inverse masses + edges + tetrahedra.
jni!(int softBodyReadParticles(long world, int id, long out_pos, long out_inv_mass, int capacity) { sb::soft_body_read_particles(wcp(world), id as u32, pm::<Vec3>(out_pos), pm::<f64>(out_inv_mass), checked_u32_from_jint(capacity)) as jint });

jni!(int softBodyReadEdges(long world, int id, long out_edges, int capacity) { sb::soft_body_read_edges(wcp(world), id as u32, pm::<u32>(out_edges), checked_u32_from_jint(capacity)) as jint });

jni!(int softBodyReadTetrahedra(long world, int id, long out_tets, int capacity) { sb::soft_body_read_tetrahedra(wcp(world), id as u32, pm::<u32>(out_tets), checked_u32_from_jint(capacity)) as jint });

jni!(int softBodyReadTriangles(long world, int id, long out_tris, int capacity) { sb::soft_body_read_triangles(wcp(world), id as u32, pm::<u32>(out_tris), checked_u32_from_jint(capacity)) as jint });

jni!(int softBodyReadSurfaceMesh(long world, int id, long out_verts, int vert_cap, long out_tris, int tri_cap) {
    sb::soft_body_read_surface_mesh(wcp(world), id as u32, pm::<f64>(out_verts), checked_u32_from_jint(vert_cap), pm::<u32>(out_tris), checked_u32_from_jint(tri_cap)) as jint
});

jni!(int softBodyReadSurfaceTriangleCount(long world, int id) {
    sb::soft_body_read_surface_triangle_count(wcp(world), id as u32) as jint
});

jni!(int softBodyReadStress(long world, int id, long out_strain, int capacity) { sb::soft_body_read_stress(wcp(world), id as u32, pm::<f64>(out_strain), checked_u32_from_jint(capacity)) as jint });

jni!(int softBodyReadNormals(long world, int id, long out_normals, int capacity) { sb::soft_body_read_normals(wcp(world), id as u32, pm::<f64>(out_normals), checked_u32_from_jint(capacity)) as jint });

jni!(int softBodyReadContactForce(long world, int id, long out_fx, long out_fy, long out_fz, int capacity) { sb::soft_body_read_contact_force(wcp(world), id as u32, pm::<f64>(out_fx), pm::<f64>(out_fy), pm::<f64>(out_fz), checked_u32_from_jint(capacity)) as jint });

jni!(int softBodyReadSpringForces(long world, int id, long out_forces, int capacity) { sb::soft_body_read_spring_forces(wcp(world), id as u32, pm::<Vec3>(out_forces), checked_u32_from_jint(capacity)) as jint });
