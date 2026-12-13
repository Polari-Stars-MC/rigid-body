//! `rapier` / `lifecycle` / `fracture_mesh`: 13 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(int worldAutoFractureFromContactForces(long world, double scale, long out_ids, int out_cap) { fm::world_auto_fracture_from_contact_forces(wm(world), scale, if out_ids == 0 { std::ptr::null_mut() } else { pm::<u32>(out_ids) }, checked_u32_from_jint(out_cap)) as jint });

// ---- Fracture mesh bodies (fracturable composite rigid bodies) ----
// `fragments` is a `long` to an array of 96-byte FractureFragmentDesc entries
// (local_center@0, half_extents@24, initial_velocity@48, density@72,
// friction@80, restitution@88); `material` is a `long` to one 40-byte
// FractureMaterial buffer.
jni!(long fractureMeshBodyCreate(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz, long fragments, int fragment_count, long material, int connect_fragments) {
    let Some(material) = read_arg(p::<FractureMaterial>(material)) else { return -1 };
    handle_or_fail(fm::fracture_mesh_body_create(wm(world), sd(shape_type,a,b,c,d), v3(tx,ty,tz),
        p::<FractureFragmentDesc>(fragments), checked_u32_from_jint(fragment_count),
        material, jb(connect_fragments)) as u64)
});

jni!(boolean fractureMeshBodyTrigger(long world, int id) {
    fm::fracture_mesh_body_trigger(wm(world), u32_from_jint(id)).0 as jbyte
});

jni!(boolean fractureMeshBodySetTrigger(long world, int id, int mode, double threshold) {
    fm::fracture_mesh_body_set_trigger(wm(world), u32_from_jint(id), mode as u32, threshold).0 as jbyte
});

jni!(boolean fractureMeshBodySetTriggerStress(long world, int id, double threshold) {
    fm::fracture_mesh_body_set_trigger_stress(wm(world), u32_from_jint(id), threshold).0 as jbyte
});

jni!(boolean fractureMeshBodySetStress(long world, int id, double stress) {
    fm::fracture_mesh_body_set_stress(wm(world), u32_from_jint(id), stress).0 as jbyte
});

jni!(boolean fractureMeshBodyAddFatigueDamage(long world, int id, double damage) {
    fm::fracture_mesh_body_add_fatigue_damage(wm(world), u32_from_jint(id), damage).0 as jbyte
});

jni!(boolean fractureMeshBodyIsFractured(long world, int id) {
    fm::fracture_mesh_body_is_fractured(wm(world), u32_from_jint(id)).0 as jbyte
});

jni!(boolean fractureMeshBodyRemove(long world, int id) {
    fm::fracture_mesh_body_remove(wm(world), u32_from_jint(id)).0 as jbyte
});

// `seeds` is a `long` to an array of 24-byte Vec3 entries (x@0, y@8, z@16) in
// the body's local space; `edge_shrink` is a fraction in [0.0, 0.5) removed
// from each side of every fragment's half-extents (0.0 keeps exact cells).
jni!(long fractureMeshBodyCreateWithVoronoi(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, long seeds, int seed_count, long material, int connect_fragments, double edge_shrink) {
    let Some(material) = read_arg(p::<FractureMaterial>(material)) else { return -1 };
    fm::fracture_mesh_body_create_with_voronoi(wm(world), sd(shape_type,a,b,c,d), v3(tx,ty,tz),
        v3(min_x,min_y,min_z), v3(max_x,max_y,max_z),
        p::<Vec3>(seeds), checked_u32_from_jint(seed_count),
        material, jb(connect_fragments), edge_shrink) as jlong
});

jni!(boolean fractureMeshBodyEnableImpactDamage(long world, int id, double scale, double threshold) {
    fm::fracture_mesh_body_enable_impact_damage(wm(world), id_from_jint(id), scale, threshold).0 as jbyte
});

jni!(boolean fractureMeshBodyGetImpactDamage(long world, int id, long out_damage) {
    fm::fracture_mesh_body_get_impact_damage(wm(world), id_from_jint(id), pm::<f64>(out_damage)).0 as jbyte
});

// `granular_id == u32::MAX` unlinks the debris routing; the remaining
// parameters are ignored in that case.
jni!(boolean fractureMeshBodyLinkGranularDebris(long world, int id, int granular_id, double size_threshold, double grain_mass, double grain_radius) {
    fm::fracture_mesh_body_link_granular_debris(wm(world), id_from_jint(id), granular_id as u32, size_threshold, grain_mass, grain_radius).0 as jbyte
});
