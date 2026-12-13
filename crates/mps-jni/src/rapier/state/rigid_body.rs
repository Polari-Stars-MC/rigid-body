//! `rapier` / `state` / `rigid_body`: 38 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(void rigidBodyBuilderSetTranslation(long builder, double x, double y, double z) { rb::rigid_body_builder_set_translation(m::<RBH>(builder), v3(x, y, z)); });

jni!(void rigidBodyBuilderSetRotation(long builder, double x, double y, double z) { rb::rigid_body_builder_set_rotation(m::<RBH>(builder), v3(x, y, z)); });

jni!(void rigidBodyBuilderSetPose(long builder, double x, double y, double z, double qi, double qj, double qk, double qw) { rb::rigid_body_builder_set_pose(m::<RBH>(builder), v3(x, y, z), qt(qi, qj, qk, qw)); });

jni!(void rigidBodyBuilderSetAdditionalMassProperties(long builder, double cx, double cy, double cz, double mass, double lx, double ly, double lz) { rb::rigid_body_builder_set_additional_mass_properties(m::<RBH>(builder), v3(cx, cy, cz), mass, v3(lx, ly, lz)); });

jni!(void rigidBodyBuilderSetLinvel(long builder, double x, double y, double z) { rb::rigid_body_builder_set_linvel(m::<RBH>(builder), v3(x, y, z)); });

jni!(void rigidBodyBuilderSetAngvel(long builder, double x, double y, double z) { rb::rigid_body_builder_set_angvel(m::<RBH>(builder), v3(x, y, z)); });

jni!(void rigidBodyBuilderSetGravityScale(long builder, double value) { rb::rigid_body_builder_set_gravity_scale(m::<RBH>(builder), value); });

jni!(void rigidBodyBuilderSetLinearDamping(long builder, double value) { rb::rigid_body_builder_set_linear_damping(m::<RBH>(builder), value); });

jni!(void rigidBodyBuilderSetAngularDamping(long builder, double value) { rb::rigid_body_builder_set_angular_damping(m::<RBH>(builder), value); });

jni!(void rigidBodyBuilderSetCanSleep(long builder, int value) { rb::rigid_body_builder_set_can_sleep(m::<RBH>(builder), jb(value)); });

jni!(void rigidBodyBuilderSetEnabledRotations(long builder, int x, int y, int z) { rb::rigid_body_builder_set_enabled_rotations(m::<RBH>(builder), jb(x), jb(y), jb(z)); });

jni!(void rigidBodyBuilderSetUserData(long builder, long low, long high) { rb::rigid_body_builder_set_user_data(m::<RBH>(builder), low as u64, high as u64); });

jni!(void rigidBodyBuilderSetAdditionalMass(long builder, double mass) { rb::rigid_body_builder_set_additional_mass(m::<RBH>(builder), mass); });

jni!(int rigidBodyGetStatus(long world, long handle) { rb::rigid_body_get_status(wcp(world), handle as RRaw) as jint });

jni!(boolean rigidBodySetStatus(long world, long handle, int status, int wake_up) { rb::rigid_body_set_status(wm(world), handle as RRaw, body_status(status), jb(wake_up)).0 as jbyte });

jni_e_c!(double_array rigidBodyGetTranslation(env _env, class _class, long world, long body) { vec3_to_j_double_array(_env, rb::rigid_body_get_translation(wcp(world), body as RRaw)) });

jni_e_c!(double_array rigidBodyGetRotation(env _env, class _class, long world, long body) { quat_to_j_double_array(_env, rb::rigid_body_get_rotation(wcp(world), body as RRaw)) });

jni!(void rigidBodyGetTranslationOut(long world, long body, long out_translation) { rb::rigid_body_get_translation_out(wcp(world), body as RRaw, pm::<Vec3>(out_translation)); });

jni!(void rigidBodyGetRotationOut(long world, long body, long out_rotation) { rb::rigid_body_get_rotation_out(wcp(world), body as RRaw, pm::<Quat>(out_rotation)); });

jni!(boolean rigidBodySetPose(long world, long body, double x, double y, double z, double qi, double qj, double qk, double qw, int wake_up) { rb::rigid_body_set_pose(wm(world), body as RRaw, v3(x, y, z), qt(qi, qj, qk, qw), jb(wake_up)).0 as jbyte });

jni!(boolean rigidBodySetTranslation(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_set_translation(wm(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });

jni!(boolean rigidBodySetNextKinematicPosition(long world, long body, double x, double y, double z) { rb::rigid_body_set_next_kinematic_position(wm(world), body as RRaw, v3(x, y, z)).0 as jbyte });

jni!(boolean rigidBodySetRotation(long world, long body, double qi, double qj, double qk, double qw, int wake_up) { rb::rigid_body_set_rotation(wm(world), body as RRaw, qt(qi, qj, qk, qw), jb(wake_up)).0 as jbyte });

jni!(double rigidBodyGetMass(long world, long body) { rb::rigid_body_get_mass(wm(world), body as RRaw) });

jni_e_c!(double_array rigidBodyGetForce(env _env, class _class, long world, long body) { vec3_to_j_double_array(_env, rb::rigid_body_get_force(wcp(world), body as RRaw)) });

// Torque read-back: the C side writes the vector through an out pointer, so the
// Java surface takes a raw address (see `rigidBodyGetLinvelOut`). The count is 1 on
// success and 0 when the world/body is invalid (the error slot says which).
jni!(int rigidBodyGetTorqueOut(long world, long body, long out_torque) { rb::rigid_body_torque_out(wcp(world), body as RRaw, pm::<Vec3>(out_torque)) as jint });

jni_e_c!(double_array rigidBodyGetLinvel(env _env, class _class, long world, long body) { vec3_to_j_double_array(_env, rb::rigid_body_get_linvel(wcp(world), body as RRaw)) });

jni!(void rigidBodyGetLinvelOut(long world, long body, long out_linvel) { rb::rigid_body_get_linvel_out(wcp(world), body as RRaw, pm::<Vec3>(out_linvel)); });

jni!(boolean rigidBodySetLinvel(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_set_linvel(wm(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });

jni_e_c!(double_array rigidBodyGetAngvel(env _env, class _class, long world, long body) { vec3_to_j_double_array(_env, rb::rigid_body_get_angvel(wcp(world), body as RRaw)) });

jni!(void rigidBodyGetAngvelOut(long world, long body, long out_angvel) { rb::rigid_body_get_angvel_out(wcp(world), body as RRaw, pm::<Vec3>(out_angvel)); });

jni!(boolean rigidBodySetAngvel(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_set_angvel(wm(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });

jni!(boolean rigidBodyEnableCcd(long world, long body, int enabled) { rb::rigid_body_enable_ccd(wm(world), body as RRaw, jb(enabled)).0 as jbyte });

// The read side of `rigidBodyEnableCcd`: 0 is "disabled" and also the failure
// answer, so a caller checks `abiLastErrorCode()` to tell the two apart.
jni!(boolean rigidBodyGetCcdEnabled(long world, long body) { (rb::rigid_body_ccd_enabled(wcp(world), body as RRaw) != 0) as jbyte });

jni!(boolean rigidBodyIsSleeping(long world, long body) { rb::rigid_body_is_sleeping(wcp(world), body as RRaw).0 as jbyte });

jni!(boolean rigidBodySetSleep(long world, long body) { rb::rigid_body_sleep(wm(world), body as RRaw).0 as jbyte });

jni!(boolean rigidBodySetWakeUp(long world, long body, int strong) { rb::rigid_body_wake_up(wm(world), body as RRaw, jb(strong)).0 as jbyte });

jni!(boolean rigidBodyGetIsSleeping(long world, long body) { rb::rigid_body_is_sleeping(wcp(world), body as RRaw).0 as jbyte });
