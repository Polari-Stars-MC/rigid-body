use dioxus::prelude::*;
use dioxus_i18n::t;

const EX_S8_C1: &str = r##"long car = vehicleControllerCreate(world,
        1 /* ⟦Cuboid|Cuboid⟧ */, 1.0, 0.3, 2.0, 0,                // ⟦底盘半尺寸|chassis half-extents⟧
        0, 20, 0);                                       // ⟦生成点|spawn point⟧
int vid = (int) car;

for (double x : new double[] {-0.9, 0.9})
    for (double z : new double[] {-1.5, 1.5})
        vehicleControllerAddWheel(world, vid,
                x, 0, z,          // ⟦底盘空间中的悬挂锚点|suspension anchor in chassis space⟧
                0, -1, 0,         // ⟦悬挂方向（向下）|suspension direction (down)⟧
                0, 0, -1,         // ⟦车轴方向|axle direction⟧
                0.3,              // ⟦悬挂静止长度|suspension rest length⟧
                0.4,              // ⟦车轮半径|wheel radius⟧
                24.0, 0.8, 0.8,   // ⟦刚度 / 压缩阻尼 / 回弹阻尼|stiffness / compression damping / relaxation damping⟧
                1.5,              // ⟦侧向摩擦滑移|side friction slip⟧
                0.3,              // ⟦最大悬挂行程|max suspension travel⟧
                6000.0,           // ⟦最大悬挂力|max suspension force⟧
                0.5);             // ⟦侧向摩擦刚度|side friction stiffness⟧

vehicleControllerSetEngineForce(world, vid, 0, 1200);  // ⟦每个车轮|per wheel⟧
vehicleControllerSetSteering(world, vid, 0, Math.toRadians(6));
vehicleControllerUpdate(world, vid, dt);               // ⟦注入悬挂/轮胎力|inject suspension/tyre forces⟧
worldStep(world, dt);"##;

// The main example above is written against MPSNative, so it is the JNI surface
// of the group; these three carry the same controller across C, FFM and Rust.
const EX_S8_C1_C: &str = r##"#include <stdio.h>

#include "rigid_body.h"

/* ⟦C 端的同一控制器：一次创建、四个车轮，然后每步调用。|The same controller from C: one create, four wheels, then the per-step call.⟧
   ⟦每个向量都以 `struct Vec3` 按值传递。|Every vector travels by value as `struct Vec3`.⟧ */
const double xs[2] = { -0.9, 0.9 };
const double zs[2] = { -1.5, 1.5 };

uint32_t car = vehicle_controller_create(
        world,
        (struct ShapeDesc){ 1 /* ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧ */, 1.0, 0.3, 2.0, 0.0 },
        (struct Vec3){ 0.0, 20.0, 0.0 });                 /* ⟦生成点|spawn point⟧ */
if (car == UINT32_MAX) {
    fprintf(stderr, "vehicle: %s\n", last_error_message());
}

for (int i = 0; i < 2; i++) {
    for (int j = 0; j < 2; j++) {
        vehicle_controller_add_wheel(world, car,
                (struct Vec3){ xs[i], 0.0, zs[j] },       /* ⟦底盘空间中的悬挂锚点|suspension anchor in chassis space⟧ */
                (struct Vec3){ 0.0, -1.0, 0.0 },          /* ⟦悬挂方向（向下）|suspension direction (down)⟧ */
                (struct Vec3){ 0.0, 0.0, -1.0 },          /* ⟦车轴方向|axle direction⟧ */
                0.3,                                       /* ⟦悬挂静止长度|suspension rest length⟧ */
                0.4,                                       /* ⟦车轮半径|wheel radius⟧ */
                24.0, 0.8, 0.8,                            /* ⟦刚度 / 压缩 / 回弹|stiffness / compression / relaxation⟧ */
                1.5,                                       /* ⟦侧向摩擦滑移|side friction slip⟧ */
                0.3,                                       /* ⟦最大悬挂行程|max suspension travel⟧ */
                6000.0,                                    /* ⟦最大悬挂力|max suspension force⟧ */
                0.5);                                      /* ⟦侧向摩擦刚度|side friction stiffness⟧ */
    }
}

vehicle_controller_set_engine_force(world, car, 0, 1200.0);           /* ⟦每个车轮|per wheel⟧ */
vehicle_controller_set_steering(world, car, 0, 0.10471975511965977);  /* ⟦6 度|6 deg⟧ */
vehicle_controller_update(world, car, dt);                            /* ⟦注入悬挂/轮胎力|inject suspension/tyre forces⟧ */
world_step(world, dt);"##;

const EX_S8_C1_FFM: &str = r##"// ⟦FFM 没有 Java 声明：每个入口都是在运行|FFM carries no Java declaration: every entry is a symbol looked up at run⟧
// ⟦时查找的符号。struct ShapeDesc 和 struct Vec3 按值传递，因此各自是一个分组|time. struct ShapeDesc and struct Vec3 travel by value, so each is a group⟧
// ⟦布局，而单字节的 struct Bool 答复以 segment 形式到达。|layout, and the one-byte struct Bool answer arrives as a segment.⟧
MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
MemoryLayout SHAPE = MemoryLayout.structLayout(JAVA_INT, MemoryLayout.paddingLayout(4),
        C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE);           // ⟦ShapeDesc：u32 + 四个 f64|ShapeDesc: u32 + four f64⟧
MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);  // ⟦struct Bool|struct Bool⟧
Linker linker = Linker.nativeLinker();

try (Arena arena = Arena.ofConfined()) {
    // ⟦先探测：它回答已加载的 cdylib 是否具有 FFM 接口。|Probe first: it answers whether the loaded cdylib has an FFM surface.⟧
    SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(probeLib), arena);
    MethodHandle supportsFfm = linker.downcallHandle(
            probe.find("abi_supports_ffm").orElseThrow(), FunctionDescriptor.of(BOOL));
    if (((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0) == 0) {
        throw new IllegalStateException("cdylib reports no FFM surface");
    }
    SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(worldLib), arena);

    MethodHandle create = linker.downcallHandle(
            lib.find("vehicle_controller_create").orElseThrow(),
            FunctionDescriptor.of(JAVA_INT, ADDRESS, SHAPE, VEC3));   // ⟦按值传入的结构体|struct by value in⟧
    MethodHandle addWheel = linker.downcallHandle(
            lib.find("vehicle_controller_add_wheel").orElseThrow(),
            FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, VEC3, VEC3, VEC3,
                    C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE,
                    C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE));
    MethodHandle engine = linker.downcallHandle(
            lib.find("vehicle_controller_set_engine_force").orElseThrow(),
            FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, C_DOUBLE));
    MethodHandle steering = linker.downcallHandle(
            lib.find("vehicle_controller_set_steering").orElseThrow(),
            FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, C_DOUBLE));
    MethodHandle update = linker.downcallHandle(
            lib.find("vehicle_controller_update").orElseThrow(),
            FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE));
    MethodHandle step = linker.downcallHandle(lib.find("world_step").orElseThrow(),
            FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));

    int car = (int) create.invokeExact(world,
            shape(arena, 1 /* ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧ */, 1.0, 0.3, 2.0, 0.0),
            vec(arena, 0.0, 20.0, 0.0));                    // ⟦生成点|spawn point⟧
    for (double x : new double[] { -0.9, 0.9 }) {
        for (double z : new double[] { -1.5, 1.5 }) {
            int wheel = (int) addWheel.invokeExact(world, car,
                    vec(arena, x, 0.0, z),                  // ⟦底盘空间中的悬挂锚点|suspension anchor in chassis space⟧
                    vec(arena, 0.0, -1.0, 0.0),             // ⟦悬挂方向（向下）|suspension direction (down)⟧
                    vec(arena, 0.0, 0.0, -1.0),             // ⟦车轴方向|axle direction⟧
                    0.3, 0.4, 24.0, 0.8, 0.8,
                    1.5, 0.3, 6000.0, 0.5);
        }
    }

    // ⟦Bool 答复是一个字节；零字节表示拒绝。|A Bool answer is one byte; a zero byte is the refusal.⟧
    if (!ok((MemorySegment) engine.invokeExact(arena, world, car, 0, 1200.0)))
        throw new IllegalStateException("engine force refused");
    if (!ok((MemorySegment) steering.invokeExact(arena, world, car, 0, Math.toRadians(6.0))))
        throw new IllegalStateException("steering refused");
    if (!ok((MemorySegment) update.invokeExact(arena, world, car, dt)))
        throw new IllegalStateException("vehicle update refused");
    step.invokeExact(world, dt);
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
}

static MemorySegment shape(Arena arena, int type, double a, double b, double c, double d) {
    MemorySegment s = arena.allocate(SHAPE);
    s.set(JAVA_INT, 0L, type);
    s.set(C_DOUBLE, 8L, a);       // ⟦a，位于填充后的 u32 之后|a, after the padded u32⟧
    s.set(C_DOUBLE, 16L, b);
    s.set(C_DOUBLE, 24L, c);
    s.set(C_DOUBLE, 32L, d);
    return s;
}"##;

const EX_S8_C1_RUST: &str = r##"// ⟦Rust 宿主的同一控制器：ShapeDesc 和 Vec3 按值传递，并且|The same controller from a Rust host: ShapeDesc and Vec3 cross by value, and⟧
// ⟦每个车轮的调用以头文件中单字节的 struct Bool 作答。|the per-wheel calls answer with the header's one-byte struct Bool.⟧
use std::ffi::{c_char, CStr};

#[repr(C)]
#[derive(Clone, Copy)]
struct Vec3 { x: f64, y: f64, z: f64 }

#[repr(C)]
#[derive(Clone, Copy)]
struct Bool { _0: u8 }

// ⟦struct ShapeDesc：u32 shape_type，四个字节填充，然后是 a..d。|struct ShapeDesc: u32 shape_type, four bytes of padding, then a..d.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct ShapeDesc { shape_type: u32, a: f64, b: f64, c: f64, d: f64 }

#[repr(C)]
struct WorldHandle { _private: [u8; 0] }

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn vehicle_controller_create(
        world: *mut WorldHandle,
        shape: ShapeDesc,
        translation: Vec3,
    ) -> u32;
    fn vehicle_controller_add_wheel(
        world: *mut WorldHandle,
        id: u32,
        chassis_connection_cs: Vec3,
        direction_cs: Vec3,
        axle_cs: Vec3,
        suspension_rest_length: f64,
        radius: f64,
        suspension_stiffness: f64,
        suspension_compression: f64,
        suspension_damping: f64,
        friction_slip: f64,
        max_suspension_travel: f64,
        max_suspension_force: f64,
        side_friction_stiffness: f64,
    ) -> u32;
    fn vehicle_controller_set_engine_force(
        world: *mut WorldHandle,
        id: u32,
        wheel_index: u32,
        force: f64,
    ) -> Bool;
    fn vehicle_controller_set_steering(
        world: *mut WorldHandle,
        id: u32,
        wheel_index: u32,
        steering: f64,
    ) -> Bool;
    fn vehicle_controller_update(world: *mut WorldHandle, id: u32, dt: f64) -> Bool;
    fn last_error_message() -> *const c_char;
}

fn main() {
    unsafe {
        let world = world_create(Vec3 { x: 0.0, y: -9.81, z: 0.0 });
        if world.is_null() {
            eprintln!("world_create refused");
            return;
        }

        let chassis = ShapeDesc { shape_type: 1, a: 1.0, b: 0.3, c: 2.0, d: 0.0 };
        let car = vehicle_controller_create(world, chassis, Vec3 { x: 0.0, y: 20.0, z: 0.0 });
        if car == u32::MAX {
            eprintln!("vehicle: {}", last_message());
            world_destroy(world);
            return;
        }

        for x in [-0.9_f64, 0.9] {
            for z in [-1.5_f64, 1.5] {
                vehicle_controller_add_wheel(
                    world,
                    car,
                    Vec3 { x, y: 0.0, z },                     // ⟦底盘空间中的悬挂锚点|suspension anchor in chassis space⟧
                    Vec3 { x: 0.0, y: -1.0, z: 0.0 },          // ⟦悬挂方向（向下）|suspension direction (down)⟧
                    Vec3 { x: 0.0, y: 0.0, z: -1.0 },          // ⟦车轴方向|axle direction⟧
                    0.3,                                       // ⟦悬挂静止长度|suspension rest length⟧
                    0.4,                                       // ⟦车轮半径|wheel radius⟧
                    24.0, 0.8, 0.8,                            // ⟦刚度 / 压缩 / 回弹|stiffness / compression / relaxation⟧
                    1.5,                                       // ⟦侧向摩擦滑移|side friction slip⟧
                    0.3,                                       // ⟦最大悬挂行程|max suspension travel⟧
                    6000.0,                                    // ⟦最大悬挂力|max suspension force⟧
                    0.5,                                       // ⟦侧向摩擦刚度|side friction stiffness⟧
                );
            }
        }

        let dt = 1.0 / 60.0;
        let driven = vehicle_controller_set_engine_force(world, car, 0, 1200.0);  // ⟦每个车轮|per wheel⟧
        if driven._0 == 0 {
            eprintln!("engine force refused");
        }
        vehicle_controller_set_steering(world, car, 0, 6.0_f64.to_radians());     // ⟦6 度|6 deg⟧
        vehicle_controller_update(world, car, dt);             // ⟦注入悬挂/轮胎力|inject suspension/tyre forces⟧
        world_step(world, dt);

        world_destroy(world);
    }
}

// ⟦该槽位是借用的，下一次 FFI 调用会使其失效，所以现在就复制出来。|The slot is borrowed and the next FFI call invalidates it, so copy it out now.⟧
fn last_message() -> String {
    unsafe {
        let text = last_error_message();
        if text.is_null() {
            return String::new();
        }
        CStr::from_ptr(text).to_string_lossy().into_owned()
    }
}"##;

const EX_S9_C1: &str = r##"long zone = sensorZoneCreate(world,
        1 /* ⟦Cuboid|Cuboid⟧ */, 1.5, 1.0, 0.2, 0,                // ⟦门形体积|a door-shaped volume⟧
        0, 1, 0);
int zid = (int) zone;

sensorZoneSetEdge(world, zid, 1);        // ⟦仅在上升沿触发|fire only on the rising edge⟧

// ⟦每帧|each frame⟧
worldStep(world, dt);
if (sensorZonePoll(world, zid) && sensorZoneIsTriggered(world, zid)) {
    int n = sensorZoneContactCount(world, zid);
    sensorZoneGetContacts(world, zid, contacts.address(), n);   // ⟦ColliderHandleRaw 数组|array of ColliderHandleRaw⟧
    sensorZoneConsume(world, zid);       // ⟦消费它，使其不能触发两次|consume it so it cannot fire twice⟧
}"##;

/// Vehicles and trigger zones — a focused tutorial split out of the old examples chapter.
pub fn VehicleTriggerTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-vehicle-trigger", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tut-vt-tag") } }
                h1 { class: "page-title", { t!("tut-vt-title") } }
                p { class: "page-desc", { t!("tut-vt-desc") } }
            }
            div { class: "page-index", "T·6" }
        }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ex-s8-title") } }
                // EX_S8_C1 is itself the JNI program, so it is the jni frame.
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(EX_S8_C1_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(EX_S8_C1) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(EX_S8_C1_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(EX_S8_C1_RUST) } } }
                }
                p { class: "p-muted", { t!("ex-s8-p2") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s9-title") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(EX_S9_C1) } } }
                }
                p { class: "p-muted", { t!("ex-s9-p2") } }
            }

        }
    }
}
