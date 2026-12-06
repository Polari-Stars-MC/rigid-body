//! `rapier` / `state` / `collider`: 32 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(void colliderBuilderSetTranslation(long builder, double x, double y, double z) { col::collider_builder_set_translation(m::<CBH>(builder), v3(x, y, z)); });

jni!(void colliderBuilderSetRotation(long builder, double qi, double qj, double qk, double qw) {
    // Rapier's builder-level `set_rotation` consumes an axis-angle `Vec3`,
    // but Java/ColliderBody callers pass a unit quaternion (i, j, k, w).
    // Convert quaternion → axis-angle (axis * angle) here so the existing
    // FFI `collider_builder_set_rotation(builder, Vec3)` can be reused and
    // Java keeps its (x, y, z, w) quaternion signature — see SKILL §FFI.
    col::collider_builder_set_rotation(m::<CBH>(builder), quat_to_axis_angle(qt(qi, qj, qk, qw)))
});

jni!(void colliderBuilderSetPose(long builder, double x, double y, double z, double qi, double qj, double qk, double qw) { col::collider_builder_set_pose(m::<CBH>(builder), v3(x, y, z), qt(qi, qj, qk, qw)); });

jni!(void colliderBuilderSetSensor(long builder, int sensor) { col::collider_builder_set_sensor(m::<CBH>(builder), jb(sensor)); });

jni!(void colliderBuilderSetFriction(long builder, double friction) { col::collider_builder_set_friction(m::<CBH>(builder), friction); });

jni!(void colliderBuilderSetRestitution(long builder, double restitution) { col::collider_builder_set_restitution(m::<CBH>(builder), restitution); });

jni!(void colliderBuilderSetContactSkin(long builder, double skin) { col::collider_builder_set_contact_skin(m::<CBH>(builder), skin); });

jni!(void colliderBuilderSetDensity(long builder, double density) { col::collider_builder_set_density(m::<CBH>(builder), density); });

jni!(void colliderBuilderSetCollisionGroups(long builder, int memberships, int filter) { col::collider_builder_set_collision_groups(m::<CBH>(builder), grp(memberships, filter)); });

jni!(void colliderBuilderSetSolverGroups(long builder, int memberships, int filter) { col::collider_builder_set_solver_groups(m::<CBH>(builder), grp(memberships, filter)); });

jni!(void colliderBuilderSetActiveEvents(long builder, int bits) { col::collider_builder_set_active_events(m::<CBH>(builder), bits as u32); });

jni!(void colliderBuilderSetActiveHooks(long builder, int bits) { col::collider_builder_set_active_hooks(m::<CBH>(builder), bits as u32); });

jni!(void colliderBuilderSetContactForceEventThreshold(long builder, double threshold) { col::collider_builder_set_contact_force_event_threshold(m::<CBH>(builder), threshold); });

jni_e_c!(double_array colliderGetTranslation(env _env, class _class, long world, long handle) { vec3_to_j_double_array(_env, col::collider_get_translation(wcp(world), handle as CRaw)) });

jni_e_c!(double_array colliderGetRotation(env _env, class _class, long world, long handle) { quat_to_j_double_array(_env, col::collider_get_rotation(wcp(world), handle as CRaw)) });

jni!(void colliderGetTranslationOut(long world, long handle, long out_translation) { col::collider_get_translation_out(wcp(world), handle as CRaw, pm::<Vec3>(out_translation)); });

jni!(void colliderGetRotationOut(long world, long handle, long out_rotation) { col::collider_get_rotation_out(wcp(world), handle as CRaw, pm::<Quat>(out_rotation)); });

jni!(long colliderGetShapeSize(long world, long handle) { to_jint(col::collider_get_shape_count(wcp(world), handle as CRaw)) });

jni!(boolean colliderSetPose(long world, long handle, double x, double y, double z, double qi, double qj, double qk, double qw) { col::collider_set_pose(wm(world), handle as CRaw, v3(x, y, z), qt(qi, qj, qk, qw)).0 as jbyte });

jni!(boolean colliderSetTranslation(long world, long handle, double x, double y, double z) { col::collider_set_translation(wm(world), handle as CRaw, v3(x, y, z)).0 as jbyte });

jni!(boolean colliderSetRotation(long world, long handle, double qi, double qj, double qk, double qw) { col::collider_set_rotation(wm(world), handle as CRaw, qt(qi, qj, qk, qw)).0 as jbyte });

jni!(boolean colliderSetSensor(long world, long handle, int sensor) { col::collider_set_sensor(wm(world), handle as CRaw, jb(sensor)).0 as jbyte });

jni!(boolean colliderSetFriction(long world, long handle, double friction) { col::collider_set_friction(wm(world), handle as CRaw, friction).0 as jbyte });

jni!(boolean colliderSetFrictionCombineRule(long world, long handle, int rule) { col::collider_set_friction_combine_rule(wm(world), handle as CRaw, u32_from_jint(rule)).0 as jbyte });

jni!(boolean colliderSetRestitution(long world, long handle, double restitution) { col::collider_set_restitution(wm(world), handle as CRaw, restitution).0 as jbyte });

jni!(boolean colliderSetRestitutionCombineRule(long world, long handle, int rule) { col::collider_set_restitution_combine_rule(wm(world), handle as CRaw, u32_from_jint(rule)).0 as jbyte });

jni!(boolean colliderSetCollisionGroups(long world, long handle, int memberships, int filter) { col::collider_set_collision_groups(wm(world), handle as CRaw, grp(memberships, filter)).0 as jbyte });

jni!(boolean colliderSetSolverGroups(long world, long handle, int memberships, int filter) { col::collider_set_solver_groups(wm(world), handle as CRaw, grp(memberships, filter)).0 as jbyte });

jni!(boolean colliderSetActiveEvents(long world, long handle, int bits) { col::collider_set_active_events(wm(world), handle as CRaw, bits as u32).0 as jbyte });

jni!(boolean colliderSetActiveHooks(long world, long handle, int bits) { col::collider_set_active_hooks(wm(world), handle as CRaw, bits as u32).0 as jbyte });

jni!(boolean colliderSetContactForceEventThreshold(long world, long handle, double threshold) { col::collider_set_contact_force_event_threshold(wm(world), handle as CRaw, threshold).0 as jbyte });

jni!(double colliderGetDensity(long world, long handle) { col::collider_get_density(wcp(world), handle as CRaw) });
