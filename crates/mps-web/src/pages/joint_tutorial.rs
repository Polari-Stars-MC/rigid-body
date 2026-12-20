use dioxus::prelude::*;
use dioxus_i18n::t;

// Code lives in module constants, never in an `rsx!` literal: a literal is parsed
// as a format string, so a brace in C or Java would start an interpolation.
// Interpolating the constant as an expression renders the text verbatim.

const JT_S2_C1: &str = r##"/* ⟦rigid_body.h：关节构建器和冲量关节生命周期。|rigid_body.h: the joint builder and the impulse-joint lifecycle.⟧ */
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

const JT_S2_C2: &str = r##"// ⟦刚体 1 是门框，刚体 2 是面板。两个锚点指向同一个世界|Body 1 is the frame, body 2 the panel. Both anchors name the same world⟧
// ⟦点，各自写在自身刚体的局部坐标系中。|point, each one written in its own body's local frame.⟧
long hinge = jointBuilderCreate(1 /* ⟦Revolute|Revolute⟧ */, 0.0, 1.0, 0.0, 0.0, 0.0);
jointBuilderSetLocalAnchor1(hinge, 0.0, 0.0, 0.0);
jointBuilderSetLocalAnchor2(hinge, -0.5, 0.0, 0.0);

long joint = worldInsertImpulseJoint(world, jamb, door, hinge, 1 /* ⟦wake_up|wake_up⟧ */);
if (joint == -1) {                             // ⟦Java 句柄报告 -1，从不报告 0|a Java handle reports -1, never 0⟧
    throw new IllegalStateException("joint insert: " + abiLastErrorCode());
}
// ⟦jointBuilderDestroy(hinge) 现在会以 ERR_INVALID_ARGUMENT 被拒绝：|jointBuilderDestroy(hinge) is now rejected with ERR_INVALID_ARGUMENT: the⟧
// ⟦插入操作消耗了构建器，即使该插入操作失败了。|insert consumed the builder, even if that insert had failed.⟧

worldRemoveImpulseJoint(world, joint, 1);      // ⟦丢弃它并唤醒两个刚体|drop it and wake both bodies⟧"##;

const JT_S3_C5: &str = r##"final int ANGX = 3;

// ⟦构建时：每个构建器一对限位和一个电机。轴参数|At build time: one limit pair and one motor per builder. The axis argument⟧
// ⟦仅为球形类型选择槽位；其他每种类型都有一个固定槽位。|picks the slot only for the spherical type; every other type has a fixed one.⟧
long hinge = jointBuilderCreate(1 /* ⟦Revolute|Revolute⟧ */, 0.0, 1.0, 0.0, 0.0, 0.0);
jointBuilderSetLimits(hinge, ANGX, 0.0, Math.toRadians(90.0));

// ⟦速度电机：存储为刚度 0，damping = factor，target_vel = target。|Velocity motor: stored as stiffness 0, damping = factor, target_vel = target.⟧
jointBuilderSetMotorVelocity(hinge, ANGX, 0.6, 4.0);

// ⟦位置伺服代替速度电机：目标加增益。|Position servo instead of a velocity motor: target plus gains.⟧
// ⟦jointBuilderSetMotorPosition(hinge, ANGX, Math.toRadians(45.0), 120.0, 12.0);|jointBuilderSetMotorPosition(hinge, ANGX, Math.toRadians(45.0), 120.0, 12.0);⟧

// ⟦运行时，已存储的电机被就地重写。这总是写入|At run time the stored motor is rewritten in place. This always writes the⟧
// ⟦所请求的轴，并总是强制使用基于力的模型。|axis asked for and always forces the force-based model.⟧
worldJointSetMotor(world, joint, ANGX, Math.toRadians(60.0), 60.0, 8.0, 400.0);"##;

const JT_S4_C2: &str = r##"double angle = 0.0;
if (world_joint_axis_state(world, joint, 3 /* ⟦AngX|AngX⟧ */, &angle)) {
    /* ⟦旋转关节用弧度，移动关节用米|radians for a revolute, metres for a prismatic⟧ */
}

double limits[JOINT_LIMITS_OUT_LEN];                 /* ⟦13 个 double|13 doubles⟧ */
if (world_joint_limits_out(world, joint, limits) == JOINT_LIMITS_OUT_LEN) {
    uint32_t axes = (uint32_t)limits[0];             /* ⟦第 i 位 = 轴 i 受限|bit i = axis i limited⟧ */
    double lo = limits[1 + 2 * 3];                   /* ⟦AngX 最小值|AngX min⟧ */
    double hi = limits[2 + 2 * 3];                   /* ⟦AngX 最大值|AngX max⟧ */
}

double motors[JOINT_MOTOR_OUT_LEN];                  /* ⟦37 个 double|37 doubles⟧ */
if (world_joint_motor_out(world, joint, motors) == JOINT_MOTOR_OUT_LEN) {
    uint32_t axes = (uint32_t)motors[0];             /* ⟦第 i 位 = 轴 i 启用电机|bit i = axis i motorised⟧ */
    double target_pos = motors[1 + 6 * 3];
    double target_vel = motors[2 + 6 * 3];
    double stiffness  = motors[3 + 6 * 3];
    double damping    = motors[4 + 6 * 3];
    double max_force  = motors[5 + 6 * 3];
    double model      = motors[6 + 6 * 3];           /* ⟦0 加速度，1 基于力|0 acceleration, 1 force based⟧ */
}"##;

const JT_S4_C5: &str = r##"try (Arena arena = Arena.ofConfined()) {
    MemorySegment limits = arena.allocate(13 * 8, 8);      // ⟦JOINT_LIMITS_OUT_LEN|JOINT_LIMITS_OUT_LEN⟧
    MemorySegment motors = arena.allocate(37 * 8, 8);      // ⟦JOINT_MOTOR_OUT_LEN|JOINT_MOTOR_OUT_LEN⟧

    if (worldJointLimitsOut(world, joint, limits.address()) != 13)
        throw new IllegalStateException("limits: " + abiLastErrorCode());
    if (worldJointMotorOut(world, joint, motors.address()) != 37)
        throw new IllegalStateException("motors: " + abiLastErrorCode());

    long limited   = (long) limits.get(ValueLayout.JAVA_DOUBLE, 0);   // ⟦第 i 位：轴 i 受限|bit i: axis i limited⟧
    long motorised = (long) motors.get(ValueLayout.JAVA_DOUBLE, 0);   // ⟦第 i 位：轴 i 启用电机|bit i: axis i motorised⟧
    int row = 6 * 3;                                                  // ⟦AngX 行|the AngX row⟧
    System.out.printf("limited 0x%x  motorised 0x%x%n", limited, motorised);
    System.out.printf("AngX [%.3f, %.3f] rad, target velocity %.3f rad/s%n",
            limits.get(ValueLayout.JAVA_DOUBLE, (1 + 2 * 3) * 8),
            limits.get(ValueLayout.JAVA_DOUBLE, (2 + 2 * 3) * 8),
            motors.get(ValueLayout.JAVA_DOUBLE, (2 + row) * 8));

    // ⟦没有 Java 入口直接读取关节坐标，因此铰链角来自|No Java entry reads the joint coordinate itself, so the hinge angle comes⟧
    // ⟦刚体旋转：Quat 的 i、j、k、w 位于 0、8、16、24。|from the body rotation: Quat is i, j, k, w at 0, 8, 16, 24.⟧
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

final int DYNAMIC = 0, FIXED = 1;                 // ⟦BodyStatus_*|BodyStatus_*⟧
final int CUBOID = 1;                             // ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧
final int REVOLUTE = 1, ANGX = 3;                 // ⟦关节类型标签，轴索引|joint type tag, axis index⟧

long world = worldCreate(0.0, -9.81, 0.0);

// ⟦门框：原点位于铰链线的固定刚体。不需要碰撞体。|The jamb: a fixed body whose origin is the hinge line. No collider is needed.⟧
long jambBuilder = rigidBodyBuilderCreate(FIXED);
rigidBodyBuilderSetTranslation(jambBuilder, 0.0, 1.0, 0.0);
long jamb = worldInsertRigidBody(world, rigidBodyBuilderBuild(jambBuilder));

// ⟦面板：宽 1 m、高 2 m、厚 5 cm，中心距铰链半米。|The panel: 1 m wide, 2 m tall, 5 cm thick, centred half a metre from the hinge.⟧
long doorBuilder = rigidBodyBuilderCreate(DYNAMIC);
rigidBodyBuilderSetTranslation(doorBuilder, 0.5, 1.0, 0.0);
long door = worldInsertRigidBody(world, rigidBodyBuilderBuild(doorBuilder));
worldInsertColliderWithParent(world,
        colliderBuilderBuild(colliderBuilderCreate(CUBOID, 0.5, 1.0, 0.025)), door);

// ⟦绕 +y 旋转：面板只能绕铰链转动，不能做其他运动。|Revolute about +y: the panel can turn about the hinge and do nothing else.⟧
long hinge = jointBuilderCreate(REVOLUTE, 0.0, 1.0, 0.0, 0.0, 0.0);
jointBuilderSetLocalAnchor1(hinge, 0.0, 0.0, 0.0);       // ⟦门框原点|the jamb origin⟧
jointBuilderSetLocalAnchor2(hinge, -0.5, 0.0, 0.0);      // ⟦面板左边缘|the panel's left edge⟧
jointBuilderSetLimits(hinge, ANGX, 0.0, Math.toRadians(90.0));
jointBuilderSetMotorVelocity(hinge, ANGX, 0.6, 4.0);     // ⟦以 34 度/秒打开|open at 34 deg/s⟧
long joint = worldInsertImpulseJoint(world, jamb, door, hinge, 1);
if (joint == -1) throw new IllegalStateException("joint: " + abiLastErrorCode());

try (Arena arena = Arena.ofConfined()) {
    MemorySegment q = arena.allocate(32, 8);             // ⟦Quat：i、j、k、w|Quat: i, j, k, w⟧
    for (int s = 1; s <= 180; s++) {                     // ⟦60 Hz 下 3 s|3 s at 60 Hz⟧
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
                limits.get(ValueLayout.JAVA_DOUBLE, 7 * 8),   // ⟦1 + 2 * 3|1 + 2 * 3⟧
                limits.get(ValueLayout.JAVA_DOUBLE, 8 * 8));  // ⟦2 + 2 * 3|2 + 2 * 3⟧
}
worldRemoveImpulseJoint(world, joint, 1);
worldDestroy(world);"##;

// JT_S5_C3 is the JNI program, so it is the jni frame of the group; these two
// carry the same door scene across C and FFM.
const JT_S5_C3_C: &str = r##"#include <math.h>
#include <stdio.h>

#include "rigid_body.h"

/* ⟦C 端的工作场景：一个固定门框、一块绕旋转关节摆动的面板，|The working scene from C: a fixed jamb, a panel that swings on a revolute⟧
   ⟦三秒后对关节状态进行一次遍历。|joint, and one pass over the joint state after three seconds.⟧ */
enum { DYNAMIC = 0, FIXED = 1 };          /* ⟦BodyStatus_*|BodyStatus_*⟧ */
enum { CUBOID = 1 };                      /* ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧ */
enum { REVOLUTE = 1, ANGX = 3 };          /* ⟦关节类型标签，轴索引|joint type tag, axis index⟧ */

struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });

/* ⟦门框：原点位于铰链线的固定刚体。不需要碰撞体。|The jamb: a fixed body whose origin is the hinge line. No collider is needed.⟧ */
struct RigidBodyBuilderHandle *jamb_builder = rigid_body_builder_create(FIXED);
rigid_body_builder_set_translation(jamb_builder, (struct Vec3){ 0.0, 1.0, 0.0 });
RigidBodyHandleRaw jamb = world_insert_rigid_body(world, rigid_body_builder_build(jamb_builder));

/* ⟦面板：宽 1 m、高 2 m、厚 5 cm，中心距铰链半米。|The panel: 1 m wide, 2 m tall, 5 cm thick, centred half a metre from the hinge.⟧ */
struct RigidBodyBuilderHandle *door_builder = rigid_body_builder_create(DYNAMIC);
rigid_body_builder_set_translation(door_builder, (struct Vec3){ 0.5, 1.0, 0.0 });
RigidBodyHandleRaw door = world_insert_rigid_body(world, rigid_body_builder_build(door_builder));
world_insert_collider_with_parent(world,
        collider_builder_build(collider_builder_create(CUBOID, (struct Vec3){ 0.5, 1.0, 0.025 })),
        door);

/* ⟦绕 +y 旋转：面板只能绕铰链转动，不能做其他运动。|Revolute about +y: the panel can turn about the hinge and do nothing else.⟧ */
struct JointBuilderHandle *hinge =
        joint_builder_create(REVOLUTE, (struct Vec3){ 0.0, 1.0, 0.0 }, 0.0, 0.0);
joint_builder_set_local_anchor1(hinge, (struct Vec3){ 0.0, 0.0, 0.0 });   /* ⟦门框原点|the jamb origin⟧ */
joint_builder_set_local_anchor2(hinge, (struct Vec3){ -0.5, 0.0, 0.0 });  /* ⟦面板左边缘|the panel's left edge⟧ */
joint_builder_set_limits(hinge, ANGX, 0.0, 1.5707963267948966);           /* ⟦90 度|90 deg⟧ */
joint_builder_set_motor_velocity(hinge, ANGX, 0.6, 4.0);                  /* ⟦以 34 度/秒打开|open at 34 deg/s⟧ */
ImpulseJointHandleRaw joint = world_insert_impulse_joint(world, jamb, door, hinge, Bool_TRUE);
if (joint == 0) {                             /* ⟦C 句柄报告 0，从不报告 -1|a C handle reports 0, never -1⟧ */
    fprintf(stderr, "joint: %s\n", last_error_message());
}

for (int s = 1; s <= 180; s++) {              /* ⟦60 Hz 下 3 s|3 s at 60 Hz⟧ */
    world_step(world, 1.0 / 60.0);
    if (last_error_code() != ERR_OK) break;
    if (s % 60 != 0) continue;
    struct Quat q;
    rigid_body_get_rotation_out(world, door, &q);            /* ⟦Quat：i、j、k、w|Quat: i, j, k, w⟧ */
    double yaw = 2.0 * atan2(q.j, q.w) * (180.0 / 3.141592653589793);
    printf("t=%.2f s  door %5.1f deg\n", s / 60.0, yaw);
}

double limits[JOINT_LIMITS_OUT_LEN];                          /* ⟦13 个 double|13 doubles⟧ */
if (world_joint_limits_out(world, joint, limits) == JOINT_LIMITS_OUT_LEN) {
    printf("limited 0x%x  AngX [%.2f, %.2f] rad\n",
            (unsigned)limits[0],
            limits[1 + 2 * 3],                                /* ⟦AngX 最小值|AngX min⟧ */
            limits[2 + 2 * 3]);                               /* ⟦AngX 最大值|AngX max⟧ */
}

world_remove_impulse_joint(world, joint, Bool_TRUE);
world_destroy(world);"##;

const JT_S5_C3_FFM: &str = r##"// ⟦FFM 没有 Java 声明：每个入口都是在运行|FFM carries no Java declaration: every entry is a symbol looked up at run⟧
// ⟦时查找的符号。刚体和关节句柄仍以 jlong 返回，与|time. The body and joint handles still come back as jlong, exactly as in the⟧
// ⟦JNI 程序完全相同；它们周围的指针是 segment。|JNI program; the pointers around them are segments.⟧
MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
MemoryLayout QUAT = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE);
MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);   // ⟦struct Bool|struct Bool⟧
Linker linker = Linker.nativeLinker();

try (Arena arena = Arena.ofConfined()) {
    SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(probeLib), arena);
    MethodHandle supportsFfm = linker.downcallHandle(
            probe.find("abi_supports_ffm").orElseThrow(), FunctionDescriptor.of(BOOL));
    if (((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0) == 0) {
        throw new IllegalStateException("cdylib reports no FFM surface");
    }
    SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(worldLib), arena);

    MethodHandle worldCreate = linker.downcallHandle(lib.find("world_create").orElseThrow(),
            FunctionDescriptor.of(ADDRESS, VEC3));
    MethodHandle bodyBuilderCreate = linker.downcallHandle(
            lib.find("rigid_body_builder_create").orElseThrow(),
            FunctionDescriptor.of(ADDRESS, JAVA_INT));
    MethodHandle setTranslation = linker.downcallHandle(
            lib.find("rigid_body_builder_set_translation").orElseThrow(),
            FunctionDescriptor.ofVoid(ADDRESS, VEC3));
    MethodHandle bodyBuilderBuild = linker.downcallHandle(
            lib.find("rigid_body_builder_build").orElseThrow(),
            FunctionDescriptor.of(ADDRESS, ADDRESS));
    MethodHandle insertBody = linker.downcallHandle(
            lib.find("world_insert_rigid_body").orElseThrow(),
            FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
    MethodHandle colliderCreate = linker.downcallHandle(
            lib.find("collider_builder_create").orElseThrow(),
            FunctionDescriptor.of(ADDRESS, JAVA_INT, VEC3));
    MethodHandle colliderBuild = linker.downcallHandle(
            lib.find("collider_builder_build").orElseThrow(),
            FunctionDescriptor.of(ADDRESS, ADDRESS));
    MethodHandle insertCollider = linker.downcallHandle(
            lib.find("world_insert_collider_with_parent").orElseThrow(),
            FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));
    MethodHandle jointBuilder = linker.downcallHandle(
            lib.find("joint_builder_create").orElseThrow(),
            FunctionDescriptor.of(ADDRESS, JAVA_INT, VEC3, C_DOUBLE, C_DOUBLE));
    MethodHandle anchor1 = linker.downcallHandle(
            lib.find("joint_builder_set_local_anchor1").orElseThrow(),
            FunctionDescriptor.ofVoid(ADDRESS, VEC3));
    MethodHandle anchor2 = linker.downcallHandle(
            lib.find("joint_builder_set_local_anchor2").orElseThrow(),
            FunctionDescriptor.ofVoid(ADDRESS, VEC3));
    MethodHandle setLimits = linker.downcallHandle(
            lib.find("joint_builder_set_limits").orElseThrow(),
            FunctionDescriptor.ofVoid(ADDRESS, JAVA_INT, C_DOUBLE, C_DOUBLE));
    MethodHandle motorVelocity = linker.downcallHandle(
            lib.find("joint_builder_set_motor_velocity").orElseThrow(),
            FunctionDescriptor.ofVoid(ADDRESS, JAVA_INT, C_DOUBLE, C_DOUBLE));
    MethodHandle insertJoint = linker.downcallHandle(
            lib.find("world_insert_impulse_joint").orElseThrow(),
            FunctionDescriptor.of(JAVA_LONG, ADDRESS, JAVA_LONG, JAVA_LONG, ADDRESS, BOOL));
    MethodHandle step = linker.downcallHandle(lib.find("world_step").orElseThrow(),
            FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
    MethodHandle lastCode = linker.downcallHandle(
            lib.find("last_error_code").orElseThrow(), FunctionDescriptor.of(JAVA_INT));
    MethodHandle rotationOut = linker.downcallHandle(
            lib.find("rigid_body_get_rotation_out").orElseThrow(),
            FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));
    MethodHandle limitsOut = linker.downcallHandle(
            lib.find("world_joint_limits_out").orElseThrow(),
            FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
    MethodHandle removeJoint = linker.downcallHandle(
            lib.find("world_remove_impulse_joint").orElseThrow(),
            FunctionDescriptor.of(BOOL, ADDRESS, JAVA_LONG, BOOL));
    MethodHandle worldDestroy = linker.downcallHandle(
            lib.find("world_destroy").orElseThrow(), FunctionDescriptor.ofVoid(ADDRESS));

    MemorySegment strong = arena.allocate(BOOL);
    strong.set(JAVA_BYTE, 0L, (byte) 1);

    MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));

    // ⟦门框：原点位于铰链线的固定刚体。不需要碰撞体。|The jamb: a fixed body whose origin is the hinge line. No collider is needed.⟧
    MemorySegment jambBuilder = (MemorySegment) bodyBuilderCreate.invokeExact(1 /* ⟦FIXED|FIXED⟧ */);
    setTranslation.invokeExact(jambBuilder, vec(arena, 0.0, 1.0, 0.0));
    long jamb = (long) insertBody.invokeExact(world,
            (MemorySegment) bodyBuilderBuild.invokeExact(jambBuilder));

    // ⟦面板：宽 1 m、高 2 m、厚 5 cm，中心距铰链半米。|The panel: 1 m wide, 2 m tall, 5 cm thick, centred half a metre from the hinge.⟧
    MemorySegment doorBuilder = (MemorySegment) bodyBuilderCreate.invokeExact(0 /* ⟦DYNAMIC|DYNAMIC⟧ */);
    setTranslation.invokeExact(doorBuilder, vec(arena, 0.5, 1.0, 0.0));
    long door = (long) insertBody.invokeExact(world,
            (MemorySegment) bodyBuilderBuild.invokeExact(doorBuilder));
    MemorySegment shaped = (MemorySegment) colliderCreate.invokeExact(
            1 /* ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧ */, vec(arena, 0.5, 1.0, 0.025));
    long panel = (long) insertCollider.invokeExact(world,
            (MemorySegment) colliderBuild.invokeExact(shaped), door);

    // ⟦绕 +y 旋转：面板只能绕铰链转动，不能做其他运动。|Revolute about +y: the panel can turn about the hinge and do nothing else.⟧
    MemorySegment hinge = (MemorySegment) jointBuilder.invokeExact(
            1 /* ⟦Revolute|Revolute⟧ */, vec(arena, 0.0, 1.0, 0.0), 0.0, 0.0);
    anchor1.invokeExact(hinge, vec(arena, 0.0, 0.0, 0.0));       // ⟦门框原点|the jamb origin⟧
    anchor2.invokeExact(hinge, vec(arena, -0.5, 0.0, 0.0));      // ⟦面板左边缘|the panel's left edge⟧
    setLimits.invokeExact(hinge, 3 /* ⟦AngX|AngX⟧ */, 0.0, Math.toRadians(90.0));
    motorVelocity.invokeExact(hinge, 3 /* ⟦AngX|AngX⟧ */, 0.6, 4.0);    // ⟦以 34 度/秒打开|open at 34 deg/s⟧
    long joint = (long) insertJoint.invokeExact(world, jamb, door, hinge, strong);
    if (joint == 0L) throw new IllegalStateException("joint: " + (int) lastCode.invokeExact());

    MemorySegment q = arena.allocate(QUAT);                      // ⟦Quat：i、j、k、w|Quat: i, j, k, w⟧
    for (int s = 1; s <= 180; s++) {                             // ⟦60 Hz 下 3 s|3 s at 60 Hz⟧
        step.invokeExact(world, 1.0 / 60.0);
        if ((int) lastCode.invokeExact() != 0) break;
        if (s % 60 != 0) continue;
        rotationOut.invokeExact(world, door, q);
        double yaw = Math.toDegrees(2.0 * Math.atan2(q.get(C_DOUBLE, 8L), q.get(C_DOUBLE, 24L)));
        System.out.printf("t=%.2f s  door %5.1f deg%n", s / 60.0, yaw);
    }

    MemorySegment table = arena.allocate(C_DOUBLE, 13);          // ⟦JOINT_LIMITS_OUT_LEN|JOINT_LIMITS_OUT_LEN⟧
    if ((int) limitsOut.invokeExact(world, joint, table) == 13) {
        System.out.printf("limited 0x%x  AngX [%.2f, %.2f] rad%n",
                (long) table.get(C_DOUBLE, 0L),
                table.get(C_DOUBLE, 7 * 8L),                     // ⟦1 + 2 * 3|1 + 2 * 3⟧
                table.get(C_DOUBLE, 8 * 8L));                    // ⟦2 + 2 * 3|2 + 2 * 3⟧
    }
    if (!ok((MemorySegment) removeJoint.invokeExact(arena, world, joint, strong)))
        throw new IllegalStateException("joint removal refused");
    worldDestroy.invokeExact(world);
}

static boolean ok(MemorySegment answer) {
    return answer.get(JAVA_BYTE, 0L) != 0;
}

static MemorySegment vec(Arena arena, double x, double y, double z) {
    MemorySegment v = arena.allocate(VEC3);
    v.set(C_DOUBLE, 0L, x);
    v.set(C_DOUBLE, 8L, y);
    v.set(C_DOUBLE, 16L, z);
    return v;
}"##;

const JT_S5_C3_RUST: &str = r##"// ⟦Rust 宿主的门场景：头文件中的 C 名称在此声明，因此|The door scene from a Rust host: the header's C names are declared here, so⟧
// ⟦ABI 按值传递的每个结构体在本文件中都是 #[repr(C)]。|every struct the ABI passes by value is #[repr(C)] in this file.⟧
use core::ffi::c_char;

#[repr(C)]
#[derive(Clone, Copy)]
struct Bool {
    _0: u8,
}

const BOOL_TRUE: Bool = Bool { _0: 1 };

#[repr(C)]
#[derive(Clone, Copy)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct Quat {
    i: f64,
    j: f64,
    k: f64,
    w: f64,
}

// ⟦不透明句柄：它们的布局属于库，只有指针跨越边界。|Opaque handles: their layout belongs to the library, only the pointer crosses.⟧
struct WorldHandle {
    _private: [u8; 0],
}
struct RigidBodyBuilderHandle {
    _private: [u8; 0],
}
struct RigidBodyMemHandle {
    _private: [u8; 0],
}
struct ColliderBuilderHandle {
    _private: [u8; 0],
}
struct ColliderMemHandle {
    _private: [u8; 0],
}
struct JointBuilderHandle {
    _private: [u8; 0],
}

const DYNAMIC: u32 = 0;
const FIXED: u32 = 1;
const CUBOID: u32 = 1;
const REVOLUTE: u32 = 1;
const ANGX: u32 = 3;

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn last_error_code() -> u32;
    fn last_error_message() -> *const c_char;

    fn rigid_body_builder_create(status: u32) -> *mut RigidBodyBuilderHandle;
    fn rigid_body_builder_set_translation(
        builder: *mut RigidBodyBuilderHandle,
        translation: Vec3,
    );
    fn rigid_body_builder_build(builder: *mut RigidBodyBuilderHandle) -> *mut RigidBodyMemHandle;
    fn world_insert_rigid_body(world: *mut WorldHandle, built: *mut RigidBodyMemHandle) -> u64;

    fn collider_builder_create(
        shape_type: u32,
        shape_data: Vec3,
    ) -> *mut ColliderBuilderHandle;
    fn collider_builder_build(builder: *mut ColliderBuilderHandle) -> *mut ColliderMemHandle;
    fn world_insert_collider_with_parent(
        world: *mut WorldHandle,
        memory_handle: *mut ColliderMemHandle,
        parent: u64,
    ) -> u64;

    fn joint_builder_create(
        joint_type: u32,
        axis_or_primary: Vec3,
        b: f64,
        c: f64,
    ) -> *mut JointBuilderHandle;
    fn joint_builder_set_local_anchor1(builder: *mut JointBuilderHandle, anchor: Vec3);
    fn joint_builder_set_local_anchor2(builder: *mut JointBuilderHandle, anchor: Vec3);
    fn joint_builder_set_limits(
        builder: *mut JointBuilderHandle,
        axis: u32,
        min: f64,
        max: f64,
    );
    fn joint_builder_set_motor_velocity(
        builder: *mut JointBuilderHandle,
        axis: u32,
        target_vel: f64,
        factor: f64,
    );
    fn world_insert_impulse_joint(
        world: *mut WorldHandle,
        body1: u64,
        body2: u64,
        builder: *mut JointBuilderHandle,
        wake_up: Bool,
    ) -> u64;
    fn world_remove_impulse_joint(world: *mut WorldHandle, handle: u64, wake_up: Bool) -> Bool;

    fn rigid_body_get_rotation_out(
        world: *const WorldHandle,
        handle: u64,
        out_rotation: *mut Quat,
    );
    fn world_joint_limits_out(world: *const WorldHandle, joint: u64, out: *mut f64) -> u32;
}

fn main() {
    unsafe {
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        if world.is_null() {
            let why = core::ffi::CStr::from_ptr(last_error_message());
            eprintln!("world: {}", why.to_string_lossy());
            return;
        }

        // ⟦门框：原点位于铰链线的固定刚体。不需要碰撞体。|The jamb: a fixed body whose origin is the hinge line. No collider is needed.⟧
        let jamb_builder = rigid_body_builder_create(FIXED);
        rigid_body_builder_set_translation(
            jamb_builder,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
        );
        let jamb = world_insert_rigid_body(world, rigid_body_builder_build(jamb_builder));

        // ⟦面板：宽 1 m、高 2 m、厚 5 cm，中心距铰链半米。|The panel: 1 m wide, 2 m tall, 5 cm thick, centred half a metre from the hinge.⟧
        let door_builder = rigid_body_builder_create(DYNAMIC);
        rigid_body_builder_set_translation(
            door_builder,
            Vec3 {
                x: 0.5,
                y: 1.0,
                z: 0.0,
            },
        );
        let door = world_insert_rigid_body(world, rigid_body_builder_build(door_builder));
        world_insert_collider_with_parent(
            world,
            collider_builder_build(collider_builder_create(
                CUBOID,
                Vec3 {
                    x: 0.5,
                    y: 1.0,
                    z: 0.025,
                },
            )),
            door,
        );

        // ⟦绕 +y 旋转：面板只能绕铰链转动，不能做其他运动。|Revolute about +y: the panel can turn about the hinge and do nothing else.⟧
        let hinge = joint_builder_create(
            REVOLUTE,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        joint_builder_set_local_anchor1(
            hinge,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        ); // ⟦门框原点|the jamb origin⟧
        joint_builder_set_local_anchor2(
            hinge,
            Vec3 {
                x: -0.5,
                y: 0.0,
                z: 0.0,
            },
        ); // ⟦面板左边缘|the panel's left edge⟧
        joint_builder_set_limits(hinge, ANGX, 0.0, core::f64::consts::FRAC_PI_2);
        joint_builder_set_motor_velocity(hinge, ANGX, 0.6, 4.0); // ⟦以 34 度/秒打开|open at 34 deg/s⟧
        let joint = world_insert_impulse_joint(world, jamb, door, hinge, BOOL_TRUE);
        if joint == 0 {
            // ⟦C 句柄报告 0，从不报告 -1|a C handle reports 0, never -1⟧
            eprintln!("joint: {}", last_error_code());
        }

        let mut q = Quat {
            i: 0.0,
            j: 0.0,
            k: 0.0,
            w: 1.0,
        };
        for s in 1..=180 {
            // ⟦60 Hz 下 3 s|3 s at 60 Hz⟧
            world_step(world, 1.0 / 60.0);
            if last_error_code() != 0 {
                break;
            }
            if s % 60 != 0 {
                continue;
            }
            rigid_body_get_rotation_out(world, door, &mut q); // ⟦Quat：i、j、k、w|Quat: i, j, k, w⟧
            let yaw = 2.0 * q.j.atan2(q.w) * (180.0 / core::f64::consts::PI);
            println!("t={:.2} s  door {:5.1} deg", s as f64 / 60.0, yaw);
        }

        // ⟦JOINT_LIMITS_OUT_LEN 是 13：掩码，然后逐轴的最小值/最大值。|JOINT_LIMITS_OUT_LEN is 13: the mask, then min/max per axis.⟧
        let mut limits = [0.0f64; 13];
        if world_joint_limits_out(world, joint, limits.as_mut_ptr()) == 13 {
            println!(
                "limited 0x{:x}  AngX [{:.2}, {:.2}] rad",
                limits[0] as u32,
                limits[1 + 2 * 3], // ⟦AngX 最小值|AngX min⟧
                limits[2 + 2 * 3], // ⟦AngX 最大值|AngX max⟧
            );
        }

        world_remove_impulse_joint(world, joint, BOOL_TRUE);
        world_destroy(world);
    }
}
// ⟦构建：cargo build --release -p mps-jni|build: cargo build --release -p mps-jni⟧
//        ⟦rustc door.rs --edition 2024 -L target/release -lmps|rustc door.rs --edition 2024 -L target/release -lmps⟧"##;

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
                    pre { code { { crate::code_loc::loc(JT_S2_C1) } } }
                }
                p { class: "p-muted", { t!("jt-s2-p2") } }
                p { class: "p-muted", { t!("jt-s2-p3") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(JT_S2_C2) } } }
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
                    pre { code { { crate::code_loc::loc(JT_S3_C5) } } }
                }
                p { class: "p-muted", { t!("jt-s3-p6") } }
                p { class: "p-muted", { t!("jt-s3-p7") } }
            }

            // ── 4. Reading joint state ──────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("jt-s4-title") } }
                p { class: "p-lead", { t!("jt-s4-p1") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(JT_S4_C2) } } }
                }
                p { class: "p-muted", { t!("jt-s4-p3") } }
                p { class: "p-muted", { t!("jt-s4-p4") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(JT_S4_C5) } } }
                }
                p { class: "p-muted", { t!("jt-s4-p6") } }
                p { class: "p-muted", { t!("jt-s4-p7") } }
            }

            // ── 5. The working scene ────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("jt-s5-title") } }
                p { class: "p-lead", { t!("jt-s5-p1") } }
                p { class: "p-muted", { t!("jt-s5-p2") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(JT_S5_C3_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(JT_S5_C3) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(JT_S5_C3_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(JT_S5_C3_RUST) } } }
                }
                p { class: "p-muted", { t!("jt-s5-p4") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(JT_S5_OUT) } } }
                }
                p { class: "p-muted", { t!("jt-s5-p5") } }
                p { class: "p-muted", { t!("jt-s5-p6") } }
            }

        }
    }
}
