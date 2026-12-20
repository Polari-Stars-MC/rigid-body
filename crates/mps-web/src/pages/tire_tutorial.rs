use dioxus::prelude::*;
use dioxus_i18n::t;

// The code lives in module-level constants: braces inside an `rsx!` literal are
// parsed as an interpolation, and Java is full of braces. Interpolating a
// constant renders the text verbatim.

const TI_MAIN_C: &str = r##"// ⟦tire_test.c——一个轮胎模型、一次过弯和一次制动测试。|tire_test.c -- one tire model, a corner and a braking test.⟧
// ⟦构建：cc tire_test.c -I crates/mps-core/include -L target/release -lmps -o tire_test|Build: cc tire_test.c -I crates/mps-core/include -L target/release -lmps -o tire_test⟧
#include <stdint.h>
#include <stdio.h>
#include "rigid_body.h"

#define DT (1.0 / 60.0)

static struct Vec3 v3(double x, double y, double z) {
    struct Vec3 v = { x, y, z };
    return v;
}

static int ok(struct Bool b) { return b._0 != 0; }

// ⟦按头文件顺序执行一帧：步进，然后控制器，然后轮胎。|One frame in the header's order: step, then the controller, then the tires.⟧
static void frame(struct WorldHandle *world, uint32_t car, uint32_t tire) {
    world_step(world, DT);
    vehicle_controller_update(world, car, DT);
    tire_model_update(world, tire, DT);
}

int main(void) {
    struct WorldHandle *world = world_create(v3(0.0, -9.81, 0.0));
    if (!world) return 1;

    // ⟦固定地面，其顶面在 y = 0。|Fixed ground with its top face at y = 0.⟧
    struct RigidBodyBuilderHandle *gb = rigid_body_builder_create(BodyStatus_Fixed);
    rigid_body_builder_set_translation(gb, v3(0.0, -0.1, 0.0));
    RigidBodyHandleRaw ground = world_insert_rigid_body(world, rigid_body_builder_build(gb));
    struct ColliderBuilderHandle *gc =
            collider_builder_create(ShapeType_Cuboid, v3(50.0, 0.1, 50.0));
    world_insert_collider_with_parent(world, collider_builder_build(gc), ground);

    // ⟦底盘和四个车轮。车轴为 -Z 时，up x axle 沿 -X 方向，因此|Chassis and four wheels. With axle -Z, up x axle points along -X, so the⟧
    // ⟦x = -0.9 处的两个车轮是前轮对。|two wheels at x = -0.9 are the front pair.⟧
    struct ShapeDesc chassis = { ShapeType_Cuboid, 1.0, 0.3, 2.0, 0.0 };
    uint32_t car = vehicle_controller_create(world, chassis, v3(0.0, 1.0, 0.0));
    if (car == UINT32_MAX) return 1;

    const double xs[2] = { -0.9, 0.9 }, zs[2] = { -1.5, 1.5 };
    for (uint32_t i = 0; i < 4; ++i) {
        uint32_t wheel = vehicle_controller_add_wheel(world, car,
                v3(xs[i / 2], 0.0, zs[i % 2]),
                v3(0.0, -1.0, 0.0), v3(0.0, 0.0, -1.0),
                0.3, 0.4, 24.0, 0.8, 0.8, 1.5, 0.3, 6000.0, 0.5);
        if (wheel == UINT32_MAX) return 1;
    }

    // ⟦每个车轮一个轮胎；参数按车轮分别设置，不合并。|One tire per wheel; parameters are per wheel, not merged.⟧
    uint32_t tire = tire_model_create(world, car, 4);
    if (tire == UINT32_MAX) return 1;
    for (uint32_t w = 0; w < 4; ++w) {
        if (!ok(tire_model_set_params(world, tire, w,
                1.4, 1.3, 0.12, 0.15, 0.85, 1.2))) return 1;
    }

    for (int i = 0; i < 90; ++i) frame(world, car, tire);   // ⟦在地面上静置|settle on the ground⟧

    // ⟦过弯：转动前轮对，驱动后轮对，让滑移逐渐建立。|Corner: steer the front pair, drive the rear pair, let the slips build.⟧
    for (uint32_t w = 0; w < 2; ++w)
        vehicle_controller_set_steering(world, car, w, 0.12);
    for (uint32_t w = 2; w < 4; ++w)
        vehicle_controller_set_engine_force(world, car, w, 1200.0);
    for (int i = 0; i < 180; ++i) frame(world, car, tire);

    double fx, fy;
    tire_model_get_forces(world, tire, 0, &fx, &fy);       // ⟦被转向的前轮|steered front wheel⟧
    printf("corner front: fx=%8.1f N fy=%8.1f N\n", fx, fy);
    tire_model_get_forces(world, tire, 2, &fx, &fy);       // ⟦被驱动的后轮|driven rear wheel⟧
    printf("corner rear:  fx=%8.1f N fy=%8.1f N\n", fx, fy);

    // ⟦制动测试：锁住四个车轮，在滚动时和静止时各读取一次。|Braking test: lock all four, read once while rolling and once at rest.⟧
    for (uint32_t w = 0; w < 4; ++w) {
        vehicle_controller_set_engine_force(world, car, w, 0.0);
        vehicle_controller_set_steering(world, car, w, 0.0);
        vehicle_controller_set_brake(world, car, w, 1.0e9);
    }
    for (int i = 0; i < 10; ++i) frame(world, car, tire);
    tire_model_get_forces(world, tire, 2, &fx, &fy);
    printf("brake rolling: fx=%8.1f N fy=%8.1f N\n", fx, fy);
    for (int i = 0; i < 180; ++i) frame(world, car, tire);
    tire_model_get_forces(world, tire, 2, &fx, &fy);
    printf("brake at rest: fx=%8.1f N fy=%8.1f N\n", fx, fy);

    tire_model_remove(world, tire);
    vehicle_controller_destroy(world, car);
    world_destroy(world);
    return 0;
}"##;

const TI_MAIN_JNI: &str = r##"// ⟦MPSNative.java（包 org.polaris2023.mps）——五个轮胎声明。|MPSNative.java (package org.polaris2023.mps) -- the five tire declarations.⟧
public static native long tireModelCreate(long world, int vehicle_id, int wheel_count);
public static native boolean tireModelSetParams(long world, int id, int wheel_index,
        double peak_mu_long, double peak_mu_lat, double peak_slip_ratio,
        double peak_slip_angle, double load_sensitivity, double ellipse_factor);
public static native boolean tireModelUpdate(long world, int id, double dt);
public static native boolean tireModelGetForces(long world, int id, int wheel_index,
        long out_fx, long out_fy);
public static native boolean tireModelRemove(long world, int id);

// ⟦MPSTest.java——import static org.polaris2023.mps.MPSNative.*;|MPSTest.java -- import static org.polaris2023.mps.MPSNative.*;⟧
// ⟦`world` 来自 worldCreate；其余是同一套装置。|`world` comes from worldCreate; the rest is the same rig.⟧
static final double DT = 1.0 / 60.0;

long gb = rigidBodyBuilderCreate(1);                    // ⟦BodyStatus_Fixed|BodyStatus_Fixed⟧
rigidBodyBuilderSetTranslation(gb, 0, -0.1, 0);
long ground = worldInsertRigidBody(world, rigidBodyBuilderBuild(gb));
long gc = colliderBuilderCreate(1, 50, 0.1, 50);        // ⟦长方体半尺寸|cuboid half extents⟧
worldInsertColliderWithParent(world, colliderBuilderBuild(gc), ground);

long car = vehicleControllerCreate(world, 1, 1.0, 0.3, 2.0, 0, 0, 1.0, 0);
if (car == 4294967295L) throw new IllegalStateException("vehicle failed");
int vid = car < 0 ? 0 : (int) car;   // ⟦稠密 id 0 会报告为 -1|dense id 0 is reported as -1⟧
for (int i = 0; i < 4; i++) {
    int wheel = vehicleControllerAddWheel(world, vid,
            i < 2 ? -0.9 : 0.9, 0, i % 2 == 0 ? -1.5 : 1.5,
            0, -1, 0, 0, 0, -1, 0.3, 0.4, 24, 0.8, 0.8, 1.5, 0.3, 6000, 0.5);
    if (wheel < 0) throw new IllegalStateException("wheel: " + abiLastErrorCode());
}

long tire = tireModelCreate(world, vid, 4);
if (tire == 4294967295L) throw new IllegalStateException("tire failed");
int tid = tire < 0 ? 0 : (int) tire;  // ⟦与 vid 相同的稠密 id 哨兵碰撞|same dense-id sentinel collision as vid⟧
for (int w = 0; w < 4; w++)
    if (!tireModelSetParams(world, tid, w, 1.4, 1.3, 0.12, 0.15, 0.85, 1.2))
        throw new IllegalStateException("params: " + abiLastErrorCode());

try (Arena arena = Arena.ofConfined()) {
    MemorySegment fx = arena.allocate(ValueLayout.JAVA_DOUBLE);
    MemorySegment fy = arena.allocate(ValueLayout.JAVA_DOUBLE);

    for (int i = 0; i < 90; i++) {                      // ⟦静置|settle⟧
        worldStep(world, DT);
        vehicleControllerUpdate(world, vid, DT);
        tireModelUpdate(world, tid, DT);
    }

    for (int w = 0; w < 2; w++) vehicleControllerSetSteering(world, vid, w, 0.12);
    for (int w = 2; w < 4; w++) vehicleControllerSetEngineForce(world, vid, w, 1200);
    for (int i = 0; i < 180; i++) {                     // ⟦过弯|corner⟧
        worldStep(world, DT);
        vehicleControllerUpdate(world, vid, DT);
        tireModelUpdate(world, tid, DT);
    }

    if (!tireModelGetForces(world, tid, 0, fx.address(), fy.address()))
        throw new IllegalStateException("forces: " + abiLastErrorCode());
    System.out.printf("corner front: fx=%.1f N fy=%.1f N%n",
            fx.get(ValueLayout.JAVA_DOUBLE, 0), fy.get(ValueLayout.JAVA_DOUBLE, 0));

    for (int w = 0; w < 4; w++) {
        vehicleControllerSetEngineForce(world, vid, w, 0);
        vehicleControllerSetSteering(world, vid, w, 0);
        vehicleControllerSetBrake(world, vid, w, 1.0e9);
    }
    for (int i = 0; i < 10; i++) {                      // ⟦仍在滚动|still rolling⟧
        worldStep(world, DT);
        vehicleControllerUpdate(world, vid, DT);
        tireModelUpdate(world, tid, DT);
    }
    tireModelGetForces(world, tid, 2, fx.address(), fy.address());
    System.out.printf("brake rolling: fx=%.1f N%n", fx.get(ValueLayout.JAVA_DOUBLE, 0));
    for (int i = 0; i < 180; i++) {                     // ⟦已停止|stopped⟧
        worldStep(world, DT);
        vehicleControllerUpdate(world, vid, DT);
        tireModelUpdate(world, tid, DT);
    }
    tireModelGetForces(world, tid, 2, fx.address(), fy.address());
    System.out.printf("brake at rest: fx=%.1f N%n", fx.get(ValueLayout.JAVA_DOUBLE, 0));
}
tireModelRemove(world, tid);
vehicleControllerDestroy(world, vid);
worldDestroy(world);"##;

const TI_MAIN_FFM: &str = r##"// ⟦宿主已经从 T·6 拥有 `MemorySegment world` 和 `int vid`，以及|The host already owns `MemorySegment world` and `int vid` from T·6, plus its⟧
// ⟦world_step / vehicle_controller_update / 控制接口的 downcall 句柄。|downcall handles for world_step / vehicle_controller_update / the controls.⟧
Linker linker = Linker.nativeLinker();
SymbolLookup lib = SymbolLookup.libraryLookup(args[0], arena);   // ⟦同一个 cdylib|same cdylib⟧

// ⟦struct Bool 是一个字节，按值返回；将其镜像为分组布局。|struct Bool is one byte, returned by value; mirror it as a group layout.⟧
MemoryLayout BOOL = MemoryLayout.structLayout(ValueLayout.JAVA_BYTE);

MethodHandle supportsFfm = linker.downcallHandle(lib.find("abi_supports_ffm").orElseThrow(),
        FunctionDescriptor.of(BOOL));
if (((MemorySegment) supportsFfm.invokeExact()).get(ValueLayout.JAVA_BYTE, 0) == 0)
    throw new IllegalStateException("not an FFM-capable build");

MethodHandle create = linker.downcallHandle(lib.find("tire_model_create").orElseThrow(),
        FunctionDescriptor.of(ValueLayout.JAVA_INT, ValueLayout.ADDRESS,
                ValueLayout.JAVA_INT, ValueLayout.JAVA_INT));
MethodHandle setParams = linker.downcallHandle(lib.find("tire_model_set_params").orElseThrow(),
        FunctionDescriptor.of(BOOL, ValueLayout.ADDRESS, ValueLayout.JAVA_INT,
                ValueLayout.JAVA_INT, ValueLayout.JAVA_DOUBLE, ValueLayout.JAVA_DOUBLE,
                ValueLayout.JAVA_DOUBLE, ValueLayout.JAVA_DOUBLE, ValueLayout.JAVA_DOUBLE,
                ValueLayout.JAVA_DOUBLE));
MethodHandle update = linker.downcallHandle(lib.find("tire_model_update").orElseThrow(),
        FunctionDescriptor.of(BOOL, ValueLayout.ADDRESS, ValueLayout.JAVA_INT,
                ValueLayout.JAVA_DOUBLE));
MethodHandle getForces = linker.downcallHandle(lib.find("tire_model_get_forces").orElseThrow(),
        FunctionDescriptor.of(BOOL, ValueLayout.ADDRESS, ValueLayout.JAVA_INT,
                ValueLayout.JAVA_INT, ValueLayout.ADDRESS, ValueLayout.ADDRESS));
MethodHandle remove = linker.downcallHandle(lib.find("tire_model_remove").orElseThrow(),
        FunctionDescriptor.of(BOOL, ValueLayout.ADDRESS, ValueLayout.JAVA_INT));

int tire = (int) create.invokeExact(world, vid, 4);
if (tire == -1) throw new IllegalStateException("tire_model_create failed");
for (int w = 0; w < 4; w++) {
    MemorySegment r = (MemorySegment) setParams.invokeExact(world, tire, w,
            1.4, 1.3, 0.12, 0.15, 0.85, 1.2);
    if (r.get(ValueLayout.JAVA_BYTE, 0) == 0)
        throw new IllegalStateException("tire_model_set_params failed");
}

MemorySegment fx = arena.allocate(ValueLayout.JAVA_DOUBLE);
MemorySegment fy = arena.allocate(ValueLayout.JAVA_DOUBLE);

// ⟦宿主转动前轮对并驱动后轮对，然后步进汽车；|The host steers the front pair and drives the rear pair, then steps the car;⟧
// ⟦stepCar 是已有的 world_step + vehicle_controller_update 组合。|stepCar is its existing world_step + vehicle_controller_update pair.⟧
for (int i = 0; i < 180; i++) {
    stepCar(world, vid);
    ((MemorySegment) update.invokeExact(world, tire, 1.0 / 60.0))
            .get(ValueLayout.JAVA_BYTE, 0);
}
if (((MemorySegment) getForces.invokeExact(world, tire, 0, fx, fy))
        .get(ValueLayout.JAVA_BYTE, 0) == 0)
    throw new IllegalStateException("tire_model_get_forces failed");
System.out.printf("corner front: fx=%.1f N fy=%.1f N%n",
        fx.get(ValueLayout.JAVA_DOUBLE, 0), fy.get(ValueLayout.JAVA_DOUBLE, 0));

// ⟦宿主将每个车轮的 engine 设为 0、brake 设为 1e9 后，再次读取。|After the host sets engine 0 and brake 1e9 on every wheel, read again.⟧
for (int i = 0; i < 10; i++) {
    stepCar(world, vid);
    MemorySegment updated = (MemorySegment) update.invokeExact(world, tire, 1.0 / 60.0);
}
if (((MemorySegment) getForces.invokeExact(world, tire, 2, fx, fy))
        .get(ValueLayout.JAVA_BYTE, 0) != 0)
    System.out.printf("brake rolling: fx=%.1f N%n", fx.get(ValueLayout.JAVA_DOUBLE, 0));

MemorySegment removed = (MemorySegment) remove.invokeExact(world, tire);"##;

const TI_MAIN_RUST: &str = r##"// ⟦tire.rs——通过 C ABI 的一个轮胎模型、一次过弯和一次制动测试。|tire.rs - one tire model, a corner and a braking test through the C ABI.⟧
// ⟦构建：rustc tire.rs -L target/release|Build: rustc tire.rs -L target/release⟧
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Vec3 { x: f64, y: f64, z: f64 }

// ⟦struct Bool 是一个字节：非零字段为真。|struct Bool is one byte: a non-zero field is true.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Bool { _0: u8 }

impl Bool {
    fn ok(self) -> bool { self._0 != 0 }
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct ShapeDesc { shape_type: u32, a: f64, b: f64, c: f64, d: f64 }

// ⟦句柄保持不透明：只有指针值跨越这个边界。|Handles stay opaque: only the pointer value crosses this boundary.⟧
#[repr(C)]
struct WorldHandle { _private: [u8; 0] }
#[repr(C)]
struct RigidBodyBuilderHandle { _private: [u8; 0] }
#[repr(C)]
struct RigidBodyMemHandle { _private: [u8; 0] }
#[repr(C)]
struct ColliderBuilderHandle { _private: [u8; 0] }
#[repr(C)]
struct ColliderMemHandle { _private: [u8; 0] }

#[link(name = "mps")]
unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn rigid_body_builder_create(status: u32) -> *mut RigidBodyBuilderHandle;
    fn rigid_body_builder_build(builder: *mut RigidBodyBuilderHandle) -> *mut RigidBodyMemHandle;
    fn rigid_body_builder_set_translation(builder: *mut RigidBodyBuilderHandle,
                                          translation: Vec3);
    fn world_insert_rigid_body(world: *mut WorldHandle,
                               memory_handle: *mut RigidBodyMemHandle) -> u64;
    fn collider_builder_create(shape_type: u32, shape_data: Vec3) -> *mut ColliderBuilderHandle;
    fn collider_builder_build(builder: *mut ColliderBuilderHandle) -> *mut ColliderMemHandle;
    fn world_insert_collider_with_parent(world: *mut WorldHandle,
                                         memory_handle: *mut ColliderMemHandle,
                                         parent: u64) -> u64;
    fn vehicle_controller_create(world: *mut WorldHandle, shape: ShapeDesc,
                                 translation: Vec3) -> u32;
    fn vehicle_controller_add_wheel(world: *mut WorldHandle, id: u32,
                                    chassis_connection_cs: Vec3, direction_cs: Vec3,
                                    axle_cs: Vec3, suspension_rest_length: f64, radius: f64,
                                    suspension_stiffness: f64, suspension_compression: f64,
                                    suspension_damping: f64, friction_slip: f64,
                                    max_suspension_travel: f64, max_suspension_force: f64,
                                    side_friction_stiffness: f64) -> u32;
    fn vehicle_controller_set_steering(world: *mut WorldHandle, id: u32,
                                       wheel_index: u32, steering: f64) -> Bool;
    fn vehicle_controller_set_engine_force(world: *mut WorldHandle, id: u32,
                                           wheel_index: u32, force: f64) -> Bool;
    fn vehicle_controller_set_brake(world: *mut WorldHandle, id: u32,
                                    wheel_index: u32, brake: f64) -> Bool;
    fn vehicle_controller_update(world: *mut WorldHandle, id: u32, dt: f64) -> Bool;
    fn vehicle_controller_destroy(world: *mut WorldHandle, id: u32) -> Bool;
    fn tire_model_create(world: *mut WorldHandle, vehicle_id: u32, wheel_count: u32) -> u32;
    fn tire_model_set_params(world: *mut WorldHandle, id: u32, wheel_index: u32,
                             peak_mu_long: f64, peak_mu_lat: f64, peak_slip_ratio: f64,
                             peak_slip_angle: f64, load_sensitivity: f64,
                             ellipse_factor: f64) -> Bool;
    fn tire_model_update(world: *mut WorldHandle, id: u32, dt: f64) -> Bool;
    fn tire_model_get_forces(world: *mut WorldHandle, id: u32, wheel_index: u32,
                             out_fx: *mut f64, out_fy: *mut f64) -> Bool;
    fn tire_model_remove(world: *mut WorldHandle, id: u32) -> Bool;
}

const DT: f64 = 1.0 / 60.0;

fn v3(x: f64, y: f64, z: f64) -> Vec3 { Vec3 { x, y, z } }

// ⟦按头文件顺序执行一帧：步进，然后控制器，然后轮胎。|One frame in the header's order: step, then the controller, then the tires.⟧
unsafe fn frame(world: *mut WorldHandle, car: u32, tire: u32) {
    // ⟦SAFETY：汽车和轮胎在整个运行期间都在这个世上存活。|SAFETY: car and tire are live on this world for the whole run.⟧
    unsafe {
        world_step(world, DT);
        vehicle_controller_update(world, car, DT);
        tire_model_update(world, tire, DT);
    }
}

fn main() {
    // ⟦SAFETY：世界 cdylib 在整个进程生命周期内已加载，并且|SAFETY: the world cdylib is loaded for the process lifetime, and every⟧
    // ⟦下面的每个句柄都来自此函数中对该世界的创建调用。|handle below comes from a create call on this world in this function.⟧
    unsafe {
        let world = world_create(v3(0.0, -9.81, 0.0));
        if world.is_null() { return; }

        // ⟦固定地面，其顶面在 y = 0。|Fixed ground with its top face at y = 0.⟧
        let gb = rigid_body_builder_create(1);              // ⟦BodyStatus_Fixed|BodyStatus_Fixed⟧
        rigid_body_builder_set_translation(gb, v3(0.0, -0.1, 0.0));
        let ground = world_insert_rigid_body(world, rigid_body_builder_build(gb));
        let gc = collider_builder_create(1, v3(50.0, 0.1, 50.0));  // ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧
        world_insert_collider_with_parent(world, collider_builder_build(gc), ground);

        // ⟦底盘和四个车轮。车轴为 -Z 时，up x axle 沿 -X 方向，因此|Chassis and four wheels. With axle -Z, up x axle points along -X, so⟧
        // ⟦x = -0.9 处的两个车轮是前轮对。|the two wheels at x = -0.9 are the front pair.⟧
        let chassis = ShapeDesc { shape_type: 1, a: 1.0, b: 0.3, c: 2.0, d: 0.0 };
        let car = vehicle_controller_create(world, chassis, v3(0.0, 1.0, 0.0));
        if car == u32::MAX { world_destroy(world); return; }

        let xs = [-0.9, 0.9];
        let zs = [-1.5, 1.5];
        for i in 0..4u32 {
            let wheel = vehicle_controller_add_wheel(
                world, car,
                v3(xs[(i / 2) as usize], 0.0, zs[(i % 2) as usize]),
                v3(0.0, -1.0, 0.0), v3(0.0, 0.0, -1.0),
                0.3, 0.4, 24.0, 0.8, 0.8, 1.5, 0.3, 6000.0, 0.5);
            if wheel == u32::MAX { world_destroy(world); return; }
        }

        // ⟦每个车轮一个轮胎；参数按车轮分别设置，不合并。|One tire per wheel; parameters are per wheel, not merged.⟧
        let tire = tire_model_create(world, car, 4);
        if tire == u32::MAX { world_destroy(world); return; }
        for w in 0..4u32 {
            if !tire_model_set_params(world, tire, w,
                                      1.4, 1.3, 0.12, 0.15, 0.85, 1.2).ok() {
                world_destroy(world);
                return;
            }
        }

        for _ in 0..90 { frame(world, car, tire); }         // ⟦在地面上静置|settle on the ground⟧

        // ⟦过弯：转动前轮对，驱动后轮对，让滑移逐渐建立。|Corner: steer the front pair, drive the rear pair, let the slips build.⟧
        for w in 0..2u32 { vehicle_controller_set_steering(world, car, w, 0.12); }
        for w in 2..4u32 { vehicle_controller_set_engine_force(world, car, w, 1200.0); }
        for _ in 0..180 { frame(world, car, tire); }

        let (mut fx, mut fy) = (0.0, 0.0);
        tire_model_get_forces(world, tire, 0, &mut fx, &mut fy);     // ⟦被转向的前轮|steered front wheel⟧
        println!("corner front: fx={:8.1} N fy={:8.1} N", fx, fy);
        tire_model_get_forces(world, tire, 2, &mut fx, &mut fy);     // ⟦被驱动的后轮|driven rear wheel⟧
        println!("corner rear:  fx={:8.1} N fy={:8.1} N", fx, fy);

        // ⟦制动测试：锁住四个车轮，在滚动时和静止时各读取一次。|Braking test: lock all four, read once while rolling and once at rest.⟧
        for w in 0..4u32 {
            vehicle_controller_set_engine_force(world, car, w, 0.0);
            vehicle_controller_set_steering(world, car, w, 0.0);
            vehicle_controller_set_brake(world, car, w, 1.0e9);
        }
        for _ in 0..10 { frame(world, car, tire); }
        tire_model_get_forces(world, tire, 2, &mut fx, &mut fy);
        println!("brake rolling: fx={:8.1} N fy={:8.1} N", fx, fy);
        for _ in 0..180 { frame(world, car, tire); }
        tire_model_get_forces(world, tire, 2, &mut fx, &mut fy);
        println!("brake at rest: fx={:8.1} N fy={:8.1} N", fx, fy);

        tire_model_remove(world, tire);
        vehicle_controller_destroy(world, car);
        world_destroy(world);
    }
}"##;

/// Tire model — configure a Pacejka-style tire, drive a corner and a braking
/// test on the ray-cast vehicle, and read the force response back.
///
/// The prose is in `i18n/locales/*.ftl` (`ti-*`); the five C entries and five
/// JNI names below are the published surface in `rigid_body.h` and
/// `mps-jni/src/rapier/{lifecycle,state,simulate}/tire_model.rs`.
pub fn TireTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-tire", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("ti-tag") } }
                h1 { class: "page-title", { t!("ti-title") } }
                p { class: "page-desc", { t!("ti-desc") } }
            }
            div { class: "page-index", "T·44" }
        }

        // ── 1. What the tire model is ───────────────────────────────────
        div { class: "section-card",
            h2 { class: "section-heading", { t!("ti-s1-title") } }
            p { class: "p-lead", { t!("ti-s1-p1") } }
            p { class: "p-muted", { t!("ti-s1-p2") } }
            p { class: "p-muted", { t!("ti-s1-p3") } }
        }

        // ── 2. Parameters and curves ────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ti-s2-title") } }
            p { class: "p-lead", { t!("ti-s2-p1") } }
            p { class: "p-muted", { t!("ti-s2-p2") } }
            p { class: "p-muted", { t!("ti-s2-p3") } }
            p { class: "p-muted", { t!("ti-s2-p4") } }
        }

        // ── 3. The worked example, in all four bindings ─────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ti-s3-title") } }
            p { class: "p-lead", { t!("ti-s3-p1") } }
            p { class: "p-muted", { t!("ti-s3-p2") } }
            p { class: "p-muted", { t!("ti-s3-p3") } }

            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(TI_MAIN_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(TI_MAIN_JNI) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(TI_MAIN_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(TI_MAIN_RUST) } } }
            }

            p { class: "p-note", { t!("ti-s3-p4") } }
        }

        // ── 4. Reading the forces back ──────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ti-s4-title") } }
            p { class: "p-lead", { t!("ti-s4-p1") } }
            p { class: "p-muted", { t!("ti-s4-p2") } }
            p { class: "p-muted", { t!("ti-s4-p3") } }
            p { class: "p-muted", { t!("ti-s4-p4") } }
        }

        // ── 5. Compared with the ray-cast controller ────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ti-s5-title") } }
            p { class: "p-lead", { t!("ti-s5-p1") } }
            p { class: "p-muted", { t!("ti-s5-p2") } }
            div { class: "callout-note",
                p { { t!("ti-s5-p3") } }
            }
            p { class: "p-muted", { t!("ti-s5-p4") } }
        }

        // ── 6. Failure modes and field notes ────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ti-s6-title") } }
            ul { class: "ul-plain",
                li { { t!("ti-s6-ul1") } }
                li { { t!("ti-s6-ul2") } }
                li { { t!("ti-s6-ul3") } }
                li { { t!("ti-s6-ul4") } }
                li { { t!("ti-s6-ul5") } }
                li { { t!("ti-s6-ul6") } }
                li { { t!("ti-s6-ul7") } }
            }
        }

        }
    }
}
