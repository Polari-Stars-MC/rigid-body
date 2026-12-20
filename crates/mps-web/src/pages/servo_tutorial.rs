use dioxus::prelude::*;
use dioxus_i18n::t;

// Code lives in module constants, never in an `rsx!` literal: a literal is parsed
// as a format string, so a brace in C or Java would start an interpolation.
// Interpolating the constant as an expression renders the text verbatim.

const SV_API_C: &str = r##"/* ⟦rigid_body.h：十个伺服刚体入口。一个创建、四个目标|rigid_body.h: the ten servo-body entries. One create, four target⟧
   ⟦设置器、一个每步调用、两个读取器、一个句柄读取器、一个销毁。|setters, one per-step call, two readers, one handle reader, one destroy.⟧ */
uint32_t servo_body_create(struct WorldHandle *world,
                           struct ShapeDesc shape,
                           struct Vec3 translation,
                           double kp,
                           double kd,
                           double ki,
                           uint8_t axes);
struct Bool servo_body_set_target_position(struct WorldHandle *world,
                                           uint32_t id,
                                           struct Vec3 position);
struct Bool servo_body_set_target_rotation(struct WorldHandle *world,
                                           uint32_t id,
                                           struct Quat rotation);
struct Bool servo_body_set_target_velocity(struct WorldHandle *world,
                                           uint32_t id,
                                           struct Vec3 velocity);
struct Bool servo_body_set_target_angular_velocity(struct WorldHandle *world,
                                                   uint32_t id,
                                                   struct Vec3 velocity);
struct Bool servo_body_update(struct WorldHandle *world, uint32_t id, double dt);
struct Bool servo_body_get_translation(const struct WorldHandle *world,
                                       uint32_t id,
                                       struct Vec3 *out);
struct Bool servo_body_get_velocity(const struct WorldHandle *world,
                                    uint32_t id,
                                    struct Vec3 *out);
RigidBodyHandleRaw servo_body_get_rigid_body_handle(const struct WorldHandle *world,
                                                    uint32_t id);
struct Bool servo_body_destroy(struct WorldHandle *world, uint32_t id);"##;

const SV_STEP_C: &str = r##"/* ⟦每步顺序。修正量根据该步刚刚产生的位姿计算，|The per-step order. The correction is computed from the pose the step just⟧
   ⟦并由随后的一步积分。|produced and is integrated by the step that follows it.⟧ */
servo_body_set_target_position(world, gimbal, next_point);
/* ⟦设置器和更新都不会唤醒刚体，而稳定后的伺服是|Neither a setter nor the update wakes the body, and a settled servo is a⟧
   ⟦睡眠的：睡眠的刚体不参与积分。|sleeping one: a sleeping body is excluded from the integration.⟧ */
rigid_body_wake_up(world,
                   servo_body_get_rigid_body_handle(world, gimbal),
                   Bool_TRUE);

world_step(world, dt);                  /* ⟦积分，求解接触|integrate, resolve contacts⟧ */
servo_body_update(world, gimbal, dt);   /* ⟦加上了速度修正|add the velocity correction⟧ */

/* ⟦另一种受支持的顺序：在 world_step 之前调用 servo_body_update，|The other supported order: call servo_body_update before world_step and the⟧
   ⟦修正由为其计算的那一步积分，相位少一个 dt。|correction is integrated by the step it was computed for, one dt less phase.⟧
   ⟦选定一种顺序并保持：切换会改变增益的时间关系。|Pick one order and keep it: switching retimes the gains.⟧ */"##;

const SV_GAIN_C: &str = r##"/* ⟦一次 servo_body_update 步骤的形态。控制器返回一个速度|The shape of one servo_body_update step. The controller returns a velocity⟧
   ⟦变化，刚体将其加上；这里没有任何力。|change and the body adds it; nothing in here is a force.⟧ */
double position_error = target_position - body_position;  /* ⟦世界坐标米|world metres⟧ */
double velocity_error = target_velocity - body_velocity;  /* ⟦世界坐标 m/s|world m/s⟧ */

double dv = kp * position_error + kd * velocity_error;    /* ⟦PD 形式|PD form⟧ */

/* ⟦ki > 0 会加上随时间累积的同一位置误差：完整 PID。|ki > 0 adds the same position error accumulated over time: full PID.⟧
   ⟦没有入口会重置该累积器；销毁伺服是唯一的重置。|No entry resets that accumulator; destroying the servo is the only reset.⟧ */

body_velocity += dv;   /* ⟦按 axes 位域掩码，每轴一位|masked to the axes bitfield, one bit per axis⟧ */"##;

const SV_MAIN_C: &str = r##"#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });

    /* ⟦云台：被位置目标固定的平板。kp 60、kd 1、无|Gimbal: a flat plate held by a position target. kp 60, kd 1, no⟧
       ⟦积分项，axes 0 = 每个轴。|integral term, axes 0 = every axis.⟧ */
    struct ShapeDesc plate = { 1 /* ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧ */, 0.25, 0.05, 0.25, 0.0 };
    uint32_t gimbal = servo_body_create(world, plate,
                                        (struct Vec3){ 1.0, 1.5, 0.0 },
                                        60.0, 1.0, 0.0, 0);

    /* ⟦轮：半高 0.05 m、半径 0.35 m 的圆柱。kp 0 会|Wheel: a cylinder of half height 0.05 m and radius 0.35 m. kp 0 leaves⟧
       ⟦去掉两个位置项（线性与角共享增益），所以只有|both position terms out (linear and angular share the gain), so only the⟧
       ⟦速度目标驱动它。|velocity target drives it.⟧ */
    struct ShapeDesc disc = { 5 /* ⟦ShapeType_Cylinder|ShapeType_Cylinder⟧ */, 0.05, 0.35, 0.0, 0.0 };
    uint32_t wheel = servo_body_create(world, disc,
                                       (struct Vec3){ -1.0, 1.5, 0.0 },
                                       0.0, 1.0, 0.0, 0);
    if (gimbal == UINT32_MAX || wheel == UINT32_MAX) {
        fprintf(stderr, "servo create: %s\n", last_error_message());
        world_destroy(world);
        return 1;
    }

    /* ⟦世界空间，绕圆柱自身的轴（y）。|World space, about the cylinder's own axis (y).⟧ */
    servo_body_set_target_angular_velocity(world, wheel,
                                           (struct Vec3){ 0.0, 6.0, 0.0 });

    const double dt = 1.0 / 60.0;
    for (int step = 1; step <= 240; step++) {
        /* ⟦每秒一个航点，沿 +x 再前进 0.25 m。|One waypoint per second, 0.25 m further along +x.⟧ */
        if (step % 60 == 0) {
            double x = 1.0 + 0.25 * (step / 60);
            servo_body_set_target_position(world, gimbal,
                                           (struct Vec3){ x, 1.5, 0.0 });
            /* ⟦设置器不会唤醒刚体；一个在目标上停留足够久的伺服|The setter does not wake the body; a servo that has been on⟧
               ⟦会进入睡眠，而睡眠会跳过积分。|target long enough is asleep, and sleep skips integration.⟧ */
            rigid_body_wake_up(world,
                               servo_body_get_rigid_body_handle(world, gimbal),
                               Bool_TRUE);
        }
        world_step(world, dt);
        servo_body_update(world, gimbal, dt);
        servo_body_update(world, wheel, dt);
    }

    struct Vec3 position;
    if (servo_body_get_translation(world, gimbal, &position)._0) {
        printf("gimbal %.3f %.3f %.3f\n", position.x, position.y, position.z);
    }

    servo_body_destroy(world, gimbal);
    servo_body_destroy(world, wheel);
    world_destroy(world);
    return 0;
}"##;

const SV_MAIN_JNI: &str = r##"import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

// ⟦在 main 中：args[0] 是世界 cdylib（libmps / mps.dll / libmps.dylib）。|Inside main: args[0] is the world cdylib (libmps / mps.dll / libmps.dylib).⟧
System.load(args[0]);

final int CUBOID = 1, CYLINDER = 5;              // ⟦ShapeType_Cuboid, ShapeType_Cylinder|ShapeType_Cuboid, ShapeType_Cylinder⟧
final double DT = 1.0 / 60.0;

long world = worldCreate(0.0, -9.81, 0.0);

// ⟦servoBodyCreate 通过句柄失败契约报告密集 id，|servoBodyCreate reports the dense id through the handle failure contract,⟧
// ⟦该契约把 0 映射为 -1，所以一个世界的第一个伺服以 -1 到达且无法|which maps 0 to -1, so the first servo of a world arrives as -1 and cannot be⟧
// ⟦被寻址。用一个停在场景下方 1 km 的一次性伺服占据 id 0；它|addressed. Claim id 0 with a throwaway parked 1 km below the scene; it leaves⟧
// ⟦会随世界一起离开，因为 servoBodyDestroy(-1) 也会被拒绝。|with the world, because servoBodyDestroy(-1) is refused too.⟧
servoBodyCreate(world, CUBOID, 0.05, 0.05, 0.05, 0.0, 0.0, -1000.0, 0.0, 0.0, 0.0, 0.0, 0);

int gimbal = (int) servoBodyCreate(world, CUBOID, 0.25, 0.05, 0.25, 0.0,
        1.0, 1.5, 0.0, 60.0, 1.0, 0.0, 0);                 // ⟦kp 60、kd 1，纯 PD|kp 60, kd 1, pure PD⟧
int wheel = (int) servoBodyCreate(world, CYLINDER, 0.05, 0.35, 0.0, 0.0,
        -1.0, 1.5, 0.0, 0.0, 1.0, 0.0, 0);                 // ⟦kp 0：仅速度|kp 0: velocity only⟧
if (abiLastErrorCode() != 0) {
    throw new IllegalStateException("servo: " + abiLastErrorCode());
}

servoBodySetTargetAngularVelocity(world, wheel, 0.0, 6.0, 0.0);

for (int step = 1; step <= 240; step++) {
    if (step % 60 == 0) {                                  // ⟦每秒一个航点|one waypoint per second⟧
        servoBodySetTargetPosition(world, gimbal, 1.0 + 0.25 * (step / 60), 1.5, 0.0);
        // ⟦唤醒是宿主的职责：稳定后的伺服刚体会睡眠，而睡眠的|Waking is the host's job: a settled servo body sleeps, and a sleeping⟧
        // ⟦刚体不参与积分，所以新目标会保持无效。|body is not integrated, so the new target would stay inert.⟧
        rigidBodyWakeUp(world, servoBodyGetRigidBodyHandle(world, gimbal), 1);
    }
    worldStep(world, DT);
    servoBodyUpdate(world, gimbal, DT);
    servoBodyUpdate(world, wheel, DT);
}

try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(24, 8);                // ⟦Vec3 = 3 x f64|Vec3 = 3 x f64⟧
    if (servoBodyGetTranslation(world, gimbal, p.address())) {
        System.out.printf("gimbal %.3f %.3f %.3f%n",
                p.get(ValueLayout.JAVA_DOUBLE, 0),
                p.get(ValueLayout.JAVA_DOUBLE, 8),
                p.get(ValueLayout.JAVA_DOUBLE, 16));
    }
}

servoBodyDestroy(world, gimbal);
servoBodyDestroy(world, wheel);
worldDestroy(world);"##;

const SV_MAIN_FFM: &str = r##"import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

// ⟦FFM 不带 Java 声明：下面每个入口都是在|FFM carries no Java declaration: every entry below is a symbol looked up at⟧
// ⟦运行时查找的符号。mps-ffm 只是探测库；伺服入口位于世界|run time. mps-ffm is only the probe; the servo entries live in the world⟧
// ⟦cdylib 中，所以两个库都按路径打开。|cdylib, so both libraries are opened by path.⟧
MemoryLayout VEC3  = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
MemoryLayout SHAPE = MemoryLayout.structLayout(JAVA_INT, MemoryLayout.paddingLayout(4),
        C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE);           // ⟦ShapeDesc：u32 + 四个 f64|ShapeDesc: u32 + four f64⟧
MemoryLayout BOOL  = MemoryLayout.structLayout(JAVA_BYTE); // ⟦struct Bool|struct Bool⟧
Linker linker = Linker.nativeLinker();

try (Arena arena = Arena.ofConfined()) {
    // ⟦先探测：探测 cdylib 回答它是否有 FFM 接口。|Probe first: the probe cdylib answers whether it has an FFM surface.⟧
    SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(probeLib), arena);
    MethodHandle supportsFfm = linker.downcallHandle(
            probe.find("abi_supports_ffm").orElseThrow(), FunctionDescriptor.of(BOOL));
    if (((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0) == 0) {
        throw new IllegalStateException("cdylib reports no FFM surface");
    }

    SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(worldLib), arena);
    MethodHandle worldCreate = linker.downcallHandle(lib.find("world_create").orElseThrow(),
            FunctionDescriptor.of(ADDRESS, VEC3));
    MethodHandle servoCreate = linker.downcallHandle(lib.find("servo_body_create").orElseThrow(),
            FunctionDescriptor.of(JAVA_INT, ADDRESS, SHAPE, VEC3,
                    C_DOUBLE, C_DOUBLE, C_DOUBLE, JAVA_BYTE));
    MethodHandle setPosition = linker.downcallHandle(
            lib.find("servo_body_set_target_position").orElseThrow(),
            FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, VEC3));
    MethodHandle setAngularVelocity = linker.downcallHandle(
            lib.find("servo_body_set_target_angular_velocity").orElseThrow(),
            FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, VEC3));
    MethodHandle worldStep = linker.downcallHandle(lib.find("world_step").orElseThrow(),
            FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
    MethodHandle update = linker.downcallHandle(lib.find("servo_body_update").orElseThrow(),
            FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE));
    MethodHandle bodyHandle = linker.downcallHandle(
            lib.find("servo_body_get_rigid_body_handle").orElseThrow(),
            FunctionDescriptor.of(JAVA_LONG, ADDRESS, JAVA_INT));
    MethodHandle wake = linker.downcallHandle(lib.find("rigid_body_wake_up").orElseThrow(),
            FunctionDescriptor.of(BOOL, ADDRESS, JAVA_LONG, BOOL));
    MemorySegment strong = arena.allocate(BOOL);
    strong.set(JAVA_BYTE, 0L, (byte) 1);

    MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));

    MemorySegment plate = arena.allocate(SHAPE);
    plate.set(JAVA_INT, 0L, 1);                            // ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧
    plate.set(C_DOUBLE, 8L, 0.25);                         // ⟦a，位于填充后的 u32 之后|a, after the padded u32⟧
    plate.set(C_DOUBLE, 16L, 0.05);                        // ⟦b|b⟧
    plate.set(C_DOUBLE, 24L, 0.25);                        // ⟦c|c⟧
    int gimbal = (int) servoCreate.invokeExact(world, plate,
            vec(arena, 1.0, 1.5, 0.0), 60.0, 1.0, 0.0, (byte) 0);

    MemorySegment disc = arena.allocate(SHAPE);
    disc.set(JAVA_INT, 0L, 5);                             // ⟦ShapeType_Cylinder|ShapeType_Cylinder⟧
    disc.set(C_DOUBLE, 8L, 0.05);                          // ⟦半高|half height⟧
    disc.set(C_DOUBLE, 16L, 0.35);                         // ⟦半径|radius⟧
    int wheel = (int) servoCreate.invokeExact(world, disc,
            vec(arena, -1.0, 1.5, 0.0), 0.0, 1.0, 0.0, (byte) 0);

    setAngularVelocity.invokeExact(arena, world, wheel, vec(arena, 0.0, 6.0, 0.0));

    for (int step = 1; step <= 240; step++) {
        if (step % 60 == 0) {
            setPosition.invokeExact(arena, world, gimbal,
                    vec(arena, 1.0 + 0.25 * (step / 60), 1.5, 0.0));
            // ⟦唤醒是宿主的职责：稳定后的伺服刚体会睡眠，而睡眠|Waking is the host's job: a settled servo body sleeps, and sleep⟧
            // ⟦会跳过积分，所以新目标会保持无效。|skips the integration, so the new target would stay inert.⟧
            long body = (long) bodyHandle.invokeExact(world, gimbal);
            wake.invokeExact(arena, world, body, strong);
        }
        worldStep.invokeExact(world, 1.0 / 60.0);
        update.invokeExact(arena, world, gimbal, 1.0 / 60.0);
        update.invokeExact(arena, world, wheel, 1.0 / 60.0);
    }
}

static MemorySegment vec(Arena arena, double x, double y, double z) {
    MemorySegment v = arena.allocate(VEC3);
    v.set(C_DOUBLE, 0L, x);
    v.set(C_DOUBLE, 8L, y);
    v.set(C_DOUBLE, 16L, z);
    return v;
}"##;

const SV_MAIN_RUST: &str = r##"// ⟦servo.rs —— 以 Rust 宿主实现同样的平板和轮：rigid_body.h 是唯一的|servo.rs -- the same plate and wheel as a Rust host: rigid_body.h is the only⟧
// ⟦契约，所以结构体和每个入口都在这里声明。|contract, so the structs and every entry are declared here.⟧

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Bool {
    _0: u8,
}

const TRUE: Bool = Bool { _0: 1 };

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct ShapeDesc {
    shape_type: u32, // ⟦第一个 double 之前有 4 字节填充|4 bytes of padding before the first double⟧
    a: f64,
    b: f64,
    c: f64,
    d: f64,
}

#[repr(C)]
struct WorldHandle {
    _private: [u8; 0],
}

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn rigid_body_wake_up(world: *mut WorldHandle, handle: u64, strong: Bool) -> Bool;
    fn servo_body_create(
        world: *mut WorldHandle,
        shape: ShapeDesc,
        translation: Vec3,
        kp: f64,
        kd: f64,
        ki: f64,
        axes: u8,
    ) -> u32;
    fn servo_body_set_target_position(
        world: *mut WorldHandle,
        id: u32,
        position: Vec3,
    ) -> Bool;
    fn servo_body_set_target_angular_velocity(
        world: *mut WorldHandle,
        id: u32,
        velocity: Vec3,
    ) -> Bool;
    fn servo_body_update(world: *mut WorldHandle, id: u32, dt: f64) -> Bool;
    fn servo_body_get_translation(
        world: *const WorldHandle,
        id: u32,
        out: *mut Vec3,
    ) -> Bool;
    fn servo_body_get_rigid_body_handle(world: *const WorldHandle, id: u32) -> u64;
    fn servo_body_destroy(world: *mut WorldHandle, id: u32) -> Bool;
    fn last_error_code() -> u32;
}

const SHAPE_CUBOID: u32 = 1;
const SHAPE_CYLINDER: u32 = 5;
const DT: f64 = 1.0 / 60.0;

fn main() {
    unsafe {
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        assert!(!world.is_null(), "world_create refused");

        // ⟦云台：被位置目标固定的平板。kp 60、kd 1、无|Gimbal: a flat plate held by a position target. kp 60, kd 1, no⟧
        // ⟦积分项，axes 0 = 每个轴。|integral term, axes 0 = every axis.⟧
        let gimbal = servo_body_create(
            world,
            ShapeDesc {
                shape_type: SHAPE_CUBOID,
                a: 0.25,
                b: 0.05,
                c: 0.25,
                d: 0.0,
            },
            Vec3 {
                x: 1.0,
                y: 1.5,
                z: 0.0,
            },
            60.0,
            1.0,
            0.0,
            0,
        );

        // ⟦轮：半高 0.05 m、半径 0.35 m 的圆柱。kp 0 会|Wheel: a cylinder of half height 0.05 m and radius 0.35 m. kp 0 leaves⟧
        // ⟦去掉两个位置项（线性与角共享增益），所以只有|both position terms out (linear and angular share the gain), so only the⟧
        // ⟦速度目标驱动它。|velocity target drives it.⟧
        let wheel = servo_body_create(
            world,
            ShapeDesc {
                shape_type: SHAPE_CYLINDER,
                a: 0.05,
                b: 0.35,
                c: 0.0,
                d: 0.0,
            },
            Vec3 {
                x: -1.0,
                y: 1.5,
                z: 0.0,
            },
            0.0,
            1.0,
            0.0,
            0,
        );
        assert!(
            gimbal != u32::MAX && wheel != u32::MAX,
            "servo create: {}",
            last_error_code()
        );

        // ⟦世界空间，绕圆柱自身的轴（y）。|World space, about the cylinder's own axis (y).⟧
        servo_body_set_target_angular_velocity(
            world,
            wheel,
            Vec3 {
                x: 0.0,
                y: 6.0,
                z: 0.0,
            },
        );

        for step in 1..=240 {
            // ⟦每秒一个航点，沿 +x 再前进 0.25 m。|One waypoint per second, 0.25 m further along +x.⟧
            if step % 60 == 0 {
                let x = 1.0 + 0.25 * (step / 60) as f64;
                servo_body_set_target_position(
                    world,
                    gimbal,
                    Vec3 { x, y: 1.5, z: 0.0 },
                );
                // ⟦设置器不会唤醒刚体；一个在目标上停留足够久的伺服|The setter does not wake the body; a servo that has been on⟧
                // ⟦会进入睡眠，而睡眠会跳过积分。|target long enough is asleep, and sleep skips integration.⟧
                rigid_body_wake_up(
                    world,
                    servo_body_get_rigid_body_handle(world, gimbal),
                    TRUE,
                );
            }
            world_step(world, DT);
            servo_body_update(world, gimbal, DT);
            servo_body_update(world, wheel, DT);
        }

        let mut position = Vec3::default();
        if servo_body_get_translation(world, gimbal, &mut position)._0 != 0 {
            println!(
                "gimbal {:.3} {:.3} {:.3}",
                position.x, position.y, position.z
            );
        }

        servo_body_destroy(world, gimbal);
        servo_body_destroy(world, wheel);
        world_destroy(world);
    }
}"##;

/// Servo bodies — the sixth body type: one create entry, four world-space
/// targets, one velocity write per step, then a gimbal that holds a plate and a
/// wheel that spins on a velocity target.
///
/// The prose lives in `i18n/locales/*.ftl` (`sv-*`); the code lives in the
/// constants above so the i18n pipeline can never mangle a snippet. Every C name
/// is one the generated header declares and every Java name is one `mps-jni`
/// exports through its `jni!` macros.
pub fn ServoTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-servo", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("sv-tag") } }
                h1 { class: "page-title", { t!("sv-title") } }
                p { class: "page-desc", { t!("sv-desc") } }
            }
            div { class: "page-index", "T·42" }
        }

            // ── Intro ────────────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("sv-intro") } }
            }

            // ── 1. Build it, then give it four targets ───────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("sv-s1-title") } }
                p { class: "p-lead", { t!("sv-s1-p1") } }
                p { class: "p-muted", { t!("sv-s1-cap") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(SV_API_C) } } }
                }
                p { class: "p-muted", { t!("sv-s1-p2") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("sv-s1-tab1-h1") } }
                            th { { t!("sv-s1-tab1-h2") } }
                            th { { t!("sv-s1-tab1-h3") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("sv-s1-tab1-r1c1") } }
                                td { { t!("sv-s1-tab1-r1c2") } }
                                td { { t!("sv-s1-tab1-r1c3") } }
                            }
                            tr {
                                td { { t!("sv-s1-tab1-r2c1") } }
                                td { { t!("sv-s1-tab1-r2c2") } }
                                td { { t!("sv-s1-tab1-r2c3") } }
                            }
                            tr {
                                td { { t!("sv-s1-tab1-r3c1") } }
                                td { { t!("sv-s1-tab1-r3c2") } }
                                td { { t!("sv-s1-tab1-r3c3") } }
                            }
                            tr {
                                td { { t!("sv-s1-tab1-r4c1") } }
                                td { { t!("sv-s1-tab1-r4c2") } }
                                td { { t!("sv-s1-tab1-r4c3") } }
                            }
                            tr {
                                td { { t!("sv-s1-tab1-r5c1") } }
                                td { { t!("sv-s1-tab1-r5c2") } }
                                td { { t!("sv-s1-tab1-r5c3") } }
                            }
                            tr {
                                td { { t!("sv-s1-tab1-r6c1") } }
                                td { { t!("sv-s1-tab1-r6c2") } }
                                td { { t!("sv-s1-tab1-r6c3") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("sv-s1-p3") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("sv-s1-tab2-h1") } }
                            th { { t!("sv-s1-tab2-h2") } }
                            th { { t!("sv-s1-tab2-h3") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("sv-s1-tab2-r1c1") } }
                                td { { t!("sv-s1-tab2-r1c2") } }
                                td { { t!("sv-s1-tab2-r1c3") } }
                            }
                            tr {
                                td { { t!("sv-s1-tab2-r2c1") } }
                                td { { t!("sv-s1-tab2-r2c2") } }
                                td { { t!("sv-s1-tab2-r2c3") } }
                            }
                            tr {
                                td { { t!("sv-s1-tab2-r3c1") } }
                                td { { t!("sv-s1-tab2-r3c2") } }
                                td { { t!("sv-s1-tab2-r3c3") } }
                            }
                            tr {
                                td { { t!("sv-s1-tab2-r4c1") } }
                                td { { t!("sv-s1-tab2-r4c2") } }
                                td { { t!("sv-s1-tab2-r4c3") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("sv-s1-p4") } }
                p { class: "p-muted", { t!("sv-s1-p5") } }
            }

            // ── 2. The one call per step ────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("sv-s2-title") } }
                p { class: "p-lead", { t!("sv-s2-p1") } }
                p { class: "p-muted", { t!("sv-s2-cap") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(SV_STEP_C) } } }
                }
                p { class: "p-muted", { t!("sv-s2-p2") } }
                p { class: "p-muted", { t!("sv-s2-p3") } }
                p { class: "p-muted", { t!("sv-s2-p4") } }
                p { class: "p-muted", { t!("sv-s2-p5") } }
            }

            // ── 3. Gains and stability ──────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("sv-s3-title") } }
                p { class: "p-lead", { t!("sv-s3-p1") } }
                p { class: "p-muted", { t!("sv-s3-cap") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(SV_GAIN_C) } } }
                }
                p { class: "p-muted", { t!("sv-s3-p2") } }
                p { class: "p-muted", { t!("sv-s3-p3") } }
                p { class: "p-muted", { t!("sv-s3-p4") } }
            }

            // ── 4. Servo body or joint motor ────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("sv-s4-title") } }
                p { class: "p-lead", { t!("sv-s4-p1") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("sv-s4-tab1-h1") } }
                            th { { t!("sv-s4-tab1-h2") } }
                            th { { t!("sv-s4-tab1-h3") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("sv-s4-tab1-r1c1") } }
                                td { { t!("sv-s4-tab1-r1c2") } }
                                td { { t!("sv-s4-tab1-r1c3") } }
                            }
                            tr {
                                td { { t!("sv-s4-tab1-r2c1") } }
                                td { { t!("sv-s4-tab1-r2c2") } }
                                td { { t!("sv-s4-tab1-r2c3") } }
                            }
                            tr {
                                td { { t!("sv-s4-tab1-r3c1") } }
                                td { { t!("sv-s4-tab1-r3c2") } }
                                td { { t!("sv-s4-tab1-r3c3") } }
                            }
                            tr {
                                td { { t!("sv-s4-tab1-r4c1") } }
                                td { { t!("sv-s4-tab1-r4c2") } }
                                td { { t!("sv-s4-tab1-r4c3") } }
                            }
                            tr {
                                td { { t!("sv-s4-tab1-r5c1") } }
                                td { { t!("sv-s4-tab1-r5c2") } }
                                td { { t!("sv-s4-tab1-r5c3") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("sv-s4-p3") } }
            }

            // ── 5. The working scene ────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("sv-s5-title") } }
                p { class: "p-lead", { t!("sv-s5-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(SV_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(SV_MAIN_JNI) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(SV_MAIN_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(SV_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("sv-s5-p2") } }
                p { class: "p-muted", { t!("sv-s5-p3") } }
                p { class: "p-muted", { t!("sv-s5-p4") } }
            }

        }
    }
}
