//! `rapier` / `state` / `joints`: 16 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(void jointBuilderSetContactsEnabled(long builder, int enabled) { jo::joint_builder_set_contacts_enabled(m::<JBH>(builder), jb(enabled)); });

jni!(void jointBuilderSetLocalAnchor1(long builder, double x, double y, double z) { jo::joint_builder_set_local_anchor1(m::<JBH>(builder), v3(x,y,z)); });

jni!(void jointBuilderSetLocalAnchor2(long builder, double x, double y, double z) { jo::joint_builder_set_local_anchor2(m::<JBH>(builder), v3(x,y,z)); });

jni!(void jointBuilderSetLimits(long builder, int axis, double min, double max) { jo::joint_builder_set_limits(m::<JBH>(builder), joint_axis(axis), min, max); });

jni!(void jointBuilderSetMotorVelocity(long builder, int axis, double target_vel, double factor) { jo::joint_builder_set_motor_velocity(m::<JBH>(builder), joint_axis(axis), target_vel, factor); });

jni!(void jointBuilderSetMotorPosition(long builder, int axis, double target_pos, double stiffness, double damping) { jo::joint_builder_set_motor_position(m::<JBH>(builder), joint_axis(axis), target_pos, stiffness, damping); });

// Stored limits of an inserted impulse joint: one `limit_axes` mask plus six
// `(min, max)` pairs. The return value is the number of doubles written
// (`JOINT_LIMITS_OUT_LEN`), or 0 for a null world / out / unknown joint.
jni!(int worldJointLimitsOut(long world, long joint, long out) { jo::world_joint_limits_out(wcp(world), joint as JRaw, pm::<f64>(out)) as jint });

// Stored motors of an inserted impulse joint: one `motor_axes` mask plus six rows
// of `target_pos`, `target_vel`, `stiffness`, `damping`, `max_force`, `model`.
jni!(int worldJointMotorOut(long world, long joint, long out) { jo::world_joint_motor_out(wcp(world), joint as JRaw, pm::<f64>(out)) as jint });

// Force/torque servo for impulse joints (C ABI `world_joint_set_motor`). The multibody side has its own
// `worldMultibodyJointSetMotor`; the two signatures differ and cannot replace each other -- Java declares both separately.
jni!(boolean worldJointSetMotor(long world, long handle, int axis, double target, double stiffness, double damping, double max_force) {
    jo::world_joint_set_motor(wm(world), handle as JRaw, axis as u32, target, stiffness, damping, max_force).0 as jbyte
});

jni!(boolean worldMultibodyJointSetMotor(long world, long handle, int axis, double target, double stiffness) {
    jo::world_multibody_joint_set_motor(wm(world), handle as u64, axis as u32, target, stiffness).0 as jbyte
});

// A real brake: drop stiffness, keep damping. A servo (k>0) still pulls the joint back to the old target angle after release,
// whereas pure damping (k=0, c>0) has no target angle and only drains angular velocity -- that is what stops the joint.
jni!(boolean worldMultibodyJointSetSpringDamping(long world, long handle, int axis, double damping) {
    jo::world_multibody_joint_set_spring_damping(wm(world), handle as u64, axis as u32, damping).0 as jbyte
});

jni!(boolean worldMultibodyJointBrake(long world, long handle, int axis, double damping) {
    jo::world_multibody_joint_brake(wm(world), handle as u64, axis as u32, damping).0 as jbyte
});

// Read the joint's own generalized coordinate. For a body attached to a multibody, the solver overwrites its angvel every step,
// so observing joint motion can only read this.
jni!(double worldMultibodyJointGetCoordinate(long world, long handle, int axis) {
    jo::world_multibody_joint_get_coordinate(wm(world), handle as u64, axis as u32)
});

// Torque/force limit: corresponds to maxForce of `worldJointSetMotor` on the impulse-joint side.
// A real motor's available torque is a function of speed; the host computes the envelope per step via mps-formula::motors and writes it in.
jni!(boolean worldMultibodyJointSetMaxForce(long world, long handle, int axis, double max_force) {
    jo::world_multibody_joint_set_max_force(wm(world), handle as u64, axis as u32, max_force).0 as jbyte
});

jni!(double worldMultibodyJointGetMaxForce(long world, long handle, int axis) {
    jo::world_multibody_joint_get_max_force(wm(world), handle as u64, axis as u32)
});

// Authoritative generalized velocity: the solver uses it each step to overwrite body velocities internally, so torque-envelope computation must read this.
jni!(double worldMultibodyJointGetVelocity(long world, long handle, int axis) {
    jo::world_multibody_joint_get_velocity(wm(world), handle as u64, axis as u32)
});
