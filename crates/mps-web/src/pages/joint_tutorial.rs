use dioxus::prelude::*;
use dioxus_i18n::t;

// Code lives in module constants, never in an `rsx!` literal: a literal is parsed
// as a format string, so a brace in C or Java would start an interpolation.
// Interpolating the constant as an expression renders the text verbatim.

const JT_S2_C1: &str = r##"/* rigid_body.h: the joint builder and the impulse-joint lifecycle. */
struct JointBuilderHandle *joint_builder_create(uint32_t joint_type,
                                                struct Vec3 axis_or_primary,
                                                double b,
                                                double c);
void joint_builder_set_local_anchor1(struct JointBuilderHandle *builder, struct Vec3 anchor);
void joint_builder_set_local_anchor2(struct JointBuilderHandle *builder, struct Vec3 anchor);
void joint_builder_set_limits(struct JointBuilderHandle *builder,
                              uint32_t axis,
                              double min,
                              double max);
void joint_builder_set_motor_velocity(struct JointBuilderHandle *builder,
                                      uint32_t axis,
                                      double target_vel,
                                      double factor);
void joint_builder_set_motor_position(struct JointBuilderHandle *builder,
                                      uint32_t axis,
                                      double target_pos,
                                      double stiffness,
                                      double damping);
ImpulseJointHandleRaw world_insert_impulse_joint(struct WorldHandle *world,
                                                 RigidBodyHandleRaw body1,
                                                 RigidBodyHandleRaw body2,
                                                 struct JointBuilderHandle *builder,
                                                 struct Bool wake_up);
struct Bool world_remove_impulse_joint(struct WorldHandle *world,
                                       ImpulseJointHandleRaw handle,
                                       struct Bool wake_up);
void joint_builder_destroy(struct JointBuilderHandle *builder);"##;

const JT_S2_C2: &str = r##"// Body 1 is the frame, body 2 the panel. Both anchors name the same world
// point, each one written in its own body's local frame.
long hinge = jointBuilderCreate(1 /* Revolute */, 0.0, 1.0, 0.0, 0.0, 0.0);
jointBuilderSetLocalAnchor1(hinge, 0.0, 0.0, 0.0);
jointBuilderSetLocalAnchor2(hinge, -0.5, 0.0, 0.0);

long joint = worldInsertImpulseJoint(world, jamb, door, hinge, 1 /* wake_up */);
if (joint == -1) {                             // a Java handle reports -1, never 0
    throw new IllegalStateException("joint insert: " + abiLastErrorCode());
}
// jointBuilderDestroy(hinge) is now rejected with ERR_INVALID_ARGUMENT: the
// insert consumed the builder, even if that insert had failed.

worldRemoveImpulseJoint(world, joint, 1);      // drop it and wake both bodies"##;

const JT_S3_C5: &str = r##"final int ANGX = 3;

// At build time: one limit pair and one motor per builder. The axis argument
// picks the slot only for the spherical type; every other type has a fixed one.
long hinge = jointBuilderCreate(1 /* Revolute */, 0.0, 1.0, 0.0, 0.0, 0.0);
jointBuilderSetLimits(hinge, ANGX, 0.0, Math.toRadians(90.0));

// Velocity motor: stored as stiffness 0, damping = factor, target_vel = target.
jointBuilderSetMotorVelocity(hinge, ANGX, 0.6, 4.0);

// Position servo instead of a velocity motor: target plus gains.
// jointBuilderSetMotorPosition(hinge, ANGX, Math.toRadians(45.0), 120.0, 12.0);

// At run time the stored motor is rewritten in place. This always writes the
// axis asked for and always forces the force-based model.
worldJointSetMotor(world, joint, ANGX, Math.toRadians(60.0), 60.0, 8.0, 400.0);"##;

const JT_S4_C2: &str = r##"double angle = 0.0;
if (world_joint_axis_state(world, joint, 3 /* AngX */, &angle)) {
    /* radians for a revolute, metres for a prismatic */
}

double limits[JOINT_LIMITS_OUT_LEN];                 /* 13 doubles */
if (world_joint_limits_out(world, joint, limits) == JOINT_LIMITS_OUT_LEN) {
    uint32_t axes = (uint32_t)limits[0];             /* bit i = axis i limited */
    double lo = limits[1 + 2 * 3];                   /* AngX min */
    double hi = limits[2 + 2 * 3];                   /* AngX max */
}

double motors[JOINT_MOTOR_OUT_LEN];                  /* 37 doubles */
if (world_joint_motor_out(world, joint, motors) == JOINT_MOTOR_OUT_LEN) {
    uint32_t axes = (uint32_t)motors[0];             /* bit i = axis i motorised */
    double target_pos = motors[1 + 6 * 3];
    double target_vel = motors[2 + 6 * 3];
    double stiffness  = motors[3 + 6 * 3];
    double damping    = motors[4 + 6 * 3];
    double max_force  = motors[5 + 6 * 3];
    double model      = motors[6 + 6 * 3];           /* 0 acceleration, 1 force based */
}"##;

const JT_S4_C5: &str = r##"try (Arena arena = Arena.ofConfined()) {
    MemorySegment limits = arena.allocate(13 * 8, 8);      // JOINT_LIMITS_OUT_LEN
    MemorySegment motors = arena.allocate(37 * 8, 8);      // JOINT_MOTOR_OUT_LEN

    if (worldJointLimitsOut(world, joint, limits.address()) != 13)
        throw new IllegalStateException("limits: " + abiLastErrorCode());
    if (worldJointMotorOut(world, joint, motors.address()) != 37)
        throw new IllegalStateException("motors: " + abiLastErrorCode());

    long limited   = (long) limits.get(ValueLayout.JAVA_DOUBLE, 0);   // bit i: axis i limited
    long motorised = (long) motors.get(ValueLayout.JAVA_DOUBLE, 0);   // bit i: axis i motorised
    int row = 6 * 3;                                                  // the AngX row
    System.out.printf("limited 0x%x  motorised 0x%x%n", limited, motorised);
    System.out.printf("AngX [%.3f, %.3f] rad, target velocity %.3f rad/s%n",
            limits.get(ValueLayout.JAVA_DOUBLE, (1 + 2 * 3) * 8),
            limits.get(ValueLayout.JAVA_DOUBLE, (2 + 2 * 3) * 8),
            motors.get(ValueLayout.JAVA_DOUBLE, (2 + row) * 8));

    // No Java entry reads the joint coordinate itself, so the hinge angle comes
    // from the body rotation: Quat is i, j, k, w at 0, 8, 16, 24.
    MemorySegment q = arena.allocate(32, 8);
    rigidBodyGetRotationOut(world, door, q.address());
    double yaw = 2.0 * Math.atan2(q.get(ValueLayout.JAVA_DOUBLE, 8),
                                  q.get(ValueLayout.JAVA_DOUBLE, 24));
    System.out.printf("hinge angle %.3f rad%n", yaw);
}"##;

const JT_S5_C3: &str = r##"import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

final int DYNAMIC = 0, FIXED = 1;                 // BodyStatus_*
final int CUBOID = 1;                             // ShapeType_Cuboid
final int REVOLUTE = 1, ANGX = 3;                 // joint type tag, axis index

long world = worldCreate(0.0, -9.81, 0.0);

// The jamb: a fixed body whose origin is the hinge line. No collider is needed.
long jambBuilder = rigidBodyBuilderCreate(FIXED);
rigidBodyBuilderSetTranslation(jambBuilder, 0.0, 1.0, 0.0);
long jamb = worldInsertRigidBody(world, rigidBodyBuilderBuild(jambBuilder));

// The panel: 1 m wide, 2 m tall, 5 cm thick, centred half a metre from the hinge.
long doorBuilder = rigidBodyBuilderCreate(DYNAMIC);
rigidBodyBuilderSetTranslation(doorBuilder, 0.5, 1.0, 0.0);
long door = worldInsertRigidBody(world, rigidBodyBuilderBuild(doorBuilder));
worldInsertColliderWithParent(world,
        colliderBuilderBuild(colliderBuilderCreate(CUBOID, 0.5, 1.0, 0.025)), door);

// Revolute about +y: the panel can turn about the hinge and do nothing else.
long hinge = jointBuilderCreate(REVOLUTE, 0.0, 1.0, 0.0, 0.0, 0.0);
jointBuilderSetLocalAnchor1(hinge, 0.0, 0.0, 0.0);       // the jamb origin
jointBuilderSetLocalAnchor2(hinge, -0.5, 0.0, 0.0);      // the panel's left edge
jointBuilderSetLimits(hinge, ANGX, 0.0, Math.toRadians(90.0));
jointBuilderSetMotorVelocity(hinge, ANGX, 0.6, 4.0);     // open at 34 deg/s
long joint = worldInsertImpulseJoint(world, jamb, door, hinge, 1);
if (joint == -1) throw new IllegalStateException("joint: " + abiLastErrorCode());

try (Arena arena = Arena.ofConfined()) {
    MemorySegment q = arena.allocate(32, 8);             // Quat: i, j, k, w
    for (int s = 1; s <= 180; s++) {                     // 3 s at 60 Hz
        worldStep(world, 1.0 / 60.0);
        if (abiLastErrorCode() != 0) break;
        if (s % 60 != 0) continue;
        rigidBodyGetRotationOut(world, door, q.address());
        double yaw = Math.toDegrees(2.0 * Math.atan2(
                q.get(ValueLayout.JAVA_DOUBLE, 8), q.get(ValueLayout.JAVA_DOUBLE, 24)));
        System.out.printf("t=%.2f s  door %5.1f deg%n", s / 60.0, yaw);
    }

    MemorySegment limits = arena.allocate(13 * 8, 8);
    if (worldJointLimitsOut(world, joint, limits.address()) == 13)
        System.out.printf("limited 0x%x  AngX [%.2f, %.2f] rad%n",
                (long) limits.get(ValueLayout.JAVA_DOUBLE, 0),
                limits.get(ValueLayout.JAVA_DOUBLE, 7 * 8),   // 1 + 2 * 3
                limits.get(ValueLayout.JAVA_DOUBLE, 8 * 8));  // 2 + 2 * 3
}
worldRemoveImpulseJoint(world, joint, 1);
worldDestroy(world);"##;

const JT_S5_OUT: &str = r##"t=1.00 s  door  33.9 deg
t=2.00 s  door  68.7 deg
t=3.00 s  door  90.0 deg
limited 0x8  AngX [0.00, 1.57] rad"##;

/// Joints and articulations — the impulse and multibody joint paths, walked from
/// builder to read-back, then one door that swings on a hinge.
///
/// The prose lives in `i18n/locales/*.ftl` (`jt-*`); the code lives in the
/// constants above so the i18n pipeline can never mangle a snippet. Every C name
/// is one the generated header declares and every Java name is one the published
/// `MPSNative` class declares.
pub fn JointTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-joints", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("jt-tag") } }
                h1 { class: "page-title", { t!("jt-title") } }
                p { class: "page-desc", { t!("jt-desc") } }
            }
            div { class: "page-index", "T·9" }
        }

            // ── Intro ────────────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("jt-intro") } }
            }

            // ── 1. Two paths, one builder ────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("jt-s1-title") } }
                p { class: "p-lead", { t!("jt-s1-p1") } }
                p { class: "p-muted", { t!("jt-s1-p2") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("jt-s1-tab1-h1") } }
                            th { { t!("jt-s1-tab1-h2") } }
                            th { { t!("jt-s1-tab1-h3") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("jt-s1-tab1-r1c1") } }
                                td { { t!("jt-s1-tab1-r1c2") } }
                                td { { t!("jt-s1-tab1-r1c3") } }
                            }
                            tr {
                                td { { t!("jt-s1-tab1-r2c1") } }
                                td { { t!("jt-s1-tab1-r2c2") } }
                                td { { t!("jt-s1-tab1-r2c3") } }
                            }
                            tr {
                                td { { t!("jt-s1-tab1-r3c1") } }
                                td { { t!("jt-s1-tab1-r3c2") } }
                                td { { t!("jt-s1-tab1-r3c3") } }
                            }
                            tr {
                                td { { t!("jt-s1-tab1-r4c1") } }
                                td { { t!("jt-s1-tab1-r4c2") } }
                                td { { t!("jt-s1-tab1-r4c3") } }
                            }
                            tr {
                                td { { t!("jt-s1-tab1-r5c1") } }
                                td { { t!("jt-s1-tab1-r5c2") } }
                                td { { t!("jt-s1-tab1-r5c3") } }
                            }
                            tr {
                                td { { t!("jt-s1-tab1-r6c1") } }
                                td { { t!("jt-s1-tab1-r6c2") } }
                                td { { t!("jt-s1-tab1-r6c3") } }
                            }
                            tr {
                                td { { t!("jt-s1-tab1-r7c1") } }
                                td { { t!("jt-s1-tab1-r7c2") } }
                                td { { t!("jt-s1-tab1-r7c3") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("jt-s1-p4") } }
                p { class: "p-muted", { t!("jt-s1-p5") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("jt-s1-tab2-h1") } }
                            th { { t!("jt-s1-tab2-h2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("jt-s1-tab2-r1c1") } }
                                td { { t!("jt-s1-tab2-r1c2") } }
                            }
                            tr {
                                td { { t!("jt-s1-tab2-r2c1") } }
                                td { { t!("jt-s1-tab2-r2c2") } }
                            }
                            tr {
                                td { { t!("jt-s1-tab2-r3c1") } }
                                td { { t!("jt-s1-tab2-r3c2") } }
                            }
                            tr {
                                td { { t!("jt-s1-tab2-r4c1") } }
                                td { { t!("jt-s1-tab2-r4c2") } }
                            }
                            tr {
                                td { { t!("jt-s1-tab2-r5c1") } }
                                td { { t!("jt-s1-tab2-r5c2") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("jt-s1-p7") } }
            }

            // ── 2. Build, insert, remove ────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("jt-s2-title") } }
                p { class: "p-lead", { t!("jt-s2-p1") } }
                div { class: "code-block",
                    pre { code { { JT_S2_C1 } } }
                }
                p { class: "p-muted", { t!("jt-s2-p2") } }
                p { class: "p-muted", { t!("jt-s2-p3") } }
                div { class: "code-block",
                    pre { code { { JT_S2_C2 } } }
                }
                p { class: "p-muted", { t!("jt-s2-p4") } }
                p { class: "p-muted", { t!("jt-s2-p5") } }
            }

            // ── 3. Limits and motors ────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("jt-s3-title") } }
                p { class: "p-lead", { t!("jt-s3-p1") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("jt-s3-tab1-h1") } }
                            th { { t!("jt-s3-tab1-h2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("jt-s3-tab1-r1c1") } }
                                td { { t!("jt-s3-tab1-r1c2") } }
                            }
                            tr {
                                td { { t!("jt-s3-tab1-r2c1") } }
                                td { { t!("jt-s3-tab1-r2c2") } }
                            }
                            tr {
                                td { { t!("jt-s3-tab1-r3c1") } }
                                td { { t!("jt-s3-tab1-r3c2") } }
                            }
                            tr {
                                td { { t!("jt-s3-tab1-r4c1") } }
                                td { { t!("jt-s3-tab1-r4c2") } }
                            }
                            tr {
                                td { { t!("jt-s3-tab1-r5c1") } }
                                td { { t!("jt-s3-tab1-r5c2") } }
                            }
                            tr {
                                td { { t!("jt-s3-tab1-r6c1") } }
                                td { { t!("jt-s3-tab1-r6c2") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("jt-s3-p3") } }
                p { class: "p-muted", { t!("jt-s3-p4") } }
                div { class: "code-block",
                    pre { code { { JT_S3_C5 } } }
                }
                p { class: "p-muted", { t!("jt-s3-p6") } }
                p { class: "p-muted", { t!("jt-s3-p7") } }
            }

            // ── 4. Reading joint state ──────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("jt-s4-title") } }
                p { class: "p-lead", { t!("jt-s4-p1") } }
                div { class: "code-block",
                    pre { code { { JT_S4_C2 } } }
                }
                p { class: "p-muted", { t!("jt-s4-p3") } }
                p { class: "p-muted", { t!("jt-s4-p4") } }
                div { class: "code-block",
                    pre { code { { JT_S4_C5 } } }
                }
                p { class: "p-muted", { t!("jt-s4-p6") } }
                p { class: "p-muted", { t!("jt-s4-p7") } }
            }

            // ── 5. The working scene ────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("jt-s5-title") } }
                p { class: "p-lead", { t!("jt-s5-p1") } }
                p { class: "p-muted", { t!("jt-s5-p2") } }
                div { class: "code-block",
                    pre { code { { JT_S5_C3 } } }
                }
                p { class: "p-muted", { t!("jt-s5-p4") } }
                div { class: "code-block",
                    pre { code { { JT_S5_OUT } } }
                }
                p { class: "p-muted", { t!("jt-s5-p5") } }
                p { class: "p-muted", { t!("jt-s5-p6") } }
            }

        }
    }
}
