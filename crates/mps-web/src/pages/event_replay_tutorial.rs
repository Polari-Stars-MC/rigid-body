use dioxus::prelude::*;
use dioxus_i18n::t;

const EX_S12_C1: &str = r##"worldInitCollisionEventRing(world, 4096);
worldInitContactForceEventRing(world, 1024);

// ⟦每帧|each frame⟧
worldStep(world, dt);

MemorySegment ev = arena.allocate(32L * 256);                     // ⟦CollisionEventRecord = 32 B|CollisionEventRecord = 32 B⟧
int n = worldDrainCollisionEventRing(world, ev.address(), 256);
for (int i = 0; i < n; i++) {
    long base = i * 32L;
    boolean started = ev.get(ValueLayout.JAVA_BYTE, base) != 0;    // ⟦开始 / 停止|started / stopped⟧
    long c1 = ev.get(ValueLayout.JAVA_LONG, base + 8);
    long c2 = ev.get(ValueLayout.JAVA_LONG, base + 16);
    boolean sensor = ev.get(ValueLayout.JAVA_BYTE, base + 24) != 0;
}"##;

// EX_S12_C1 is the JNI program, so it is the jni frame of the group; the two
// constants below are the same drain loop on the C and the FFM surface.
const EX_S12_C1_C: &str = r##"#include "rigid_body.h"

/* ⟦这些环只在初始化时创建：在第一次 world_step 之前分配它们。|The rings are init-time-only: allocate them before the first world_step.⟧ */
world_init_collision_event_ring(world, 4096);
world_init_contact_force_event_ring(world, 1024);

/* ⟦每帧|each frame⟧ */
world_step(world, dt);

/* ⟦CollisionEventRecord 为 32 字节：Bool started 位于 0，两个句柄位于 8 和|CollisionEventRecord is 32 bytes: Bool started at 0, the two handles at 8 and⟧
   ⟦16，Bool sensor 位于 24，Bool removed 紧接在 25。|16, Bool sensor at 24, and Bool removed follows at 25.⟧ */
struct CollisionEventRecord ev[256];
uint32_t n = world_drain_collision_event_ring(world, ev, 256);
for (uint32_t i = 0; i < n; i++) {
    int started = ev[i].started._0 != 0;    /* ⟦开始 / 停止|started / stopped⟧ */
    ColliderHandleRaw c1 = ev[i].collider1;
    ColliderHandleRaw c2 = ev[i].collider2;
    int sensor = ev[i].sensor._0 != 0;
}"##;

const EX_S12_C1_FFM: &str = r##"// ⟦CollisionEventRecord 为 32 B：Bool started 位于 0，两个句柄位于 8 和 16，|CollisionEventRecord is 32 B: Bool started at 0, the two handles at 8 and 16,⟧
// ⟦Bool sensor 位于 24，Bool removed 位于 25，然后填充到 8 字节对齐。|Bool sensor at 24 and Bool removed at 25, then padding to the 8-byte align.⟧
MemoryLayout EVENT = MemoryLayout.structLayout(JAVA_BYTE, MemoryLayout.paddingLayout(7),
        JAVA_LONG, JAVA_LONG, JAVA_BYTE, JAVA_BYTE, MemoryLayout.paddingLayout(6));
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

    MethodHandle initCollision = linker.downcallHandle(
            lib.find("world_init_collision_event_ring").orElseThrow(),
            FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT));
    MethodHandle initContactForce = linker.downcallHandle(
            lib.find("world_init_contact_force_event_ring").orElseThrow(),
            FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT));
    MethodHandle step = linker.downcallHandle(lib.find("world_step").orElseThrow(),
            FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
    MethodHandle drain = linker.downcallHandle(
            lib.find("world_drain_collision_event_ring").orElseThrow(),
            FunctionDescriptor.of(JAVA_INT, ADDRESS, ADDRESS, JAVA_INT));

    // ⟦仅初始化时：两个环都必须在第一次 world_step 之前存在。|Init-time only: both rings must exist before the first world_step.⟧
    if (!ok((MemorySegment) initCollision.invokeExact(arena, world, 4096)))
        throw new IllegalStateException("collision ring refused");
    if (!ok((MemorySegment) initContactForce.invokeExact(arena, world, 1024)))
        throw new IllegalStateException("contact-force ring refused");

    // ⟦每帧|each frame⟧
    step.invokeExact(world, dt);

    MemorySegment ev = arena.allocate(EVENT, 256);           // ⟦32 B x 256|32 B x 256⟧
    int n = (int) drain.invokeExact(world, ev, 256);
    for (int i = 0; i < n; i++) {
        long base = i * 32L;
        boolean started = ev.get(JAVA_BYTE, base) != 0;      // ⟦开始 / 停止|started / stopped⟧
        long c1 = ev.get(JAVA_LONG, base + 8);
        long c2 = ev.get(JAVA_LONG, base + 16);
        boolean sensor = ev.get(JAVA_BYTE, base + 24) != 0;
    }
}

static boolean ok(MemorySegment answer) {
    return answer.get(JAVA_BYTE, 0L) != 0;
}"##;

const EX_S12_C1_RUST: &str = r##"// ⟦来自 Rust 宿主的相同排空循环。C ABI 在此声明，因此|The same drain loop from a Rust host. The C ABI is declared here, so the⟧
// ⟦记录布局就是 rigid_body.h 中的布局，而不是随手定义的 Rust 结构体。|record layout is the one in rigid_body.h, not a Rust struct of convenience.⟧
use core::ffi::c_char;

#[repr(C)]
#[derive(Clone, Copy)]
struct Bool {
    _0: u8,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

// ⟦32 字节：Bool 位于 0，两个句柄位于 8 和 16，Bool sensor 位于 24，Bool|32 bytes: Bool at 0, the two handles at 8 and 16, Bool sensor at 24, Bool⟧
// ⟦removed 位于 25，然后填充到 8 字节对齐。|removed at 25, then padding to the 8-byte alignment.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct CollisionEventRecord {
    started: Bool,
    collider1: u64,
    collider2: u64,
    sensor: Bool,
    removed: Bool,
}

struct WorldHandle {
    _private: [u8; 0],
}

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn world_init_collision_event_ring(world: *mut WorldHandle, capacity: u32) -> Bool;
    fn world_init_contact_force_event_ring(world: *mut WorldHandle, capacity: u32) -> Bool;
    fn world_drain_collision_event_ring(
        world: *const WorldHandle,
        out_events: *mut CollisionEventRecord,
        capacity: u32,
    ) -> u32;
    fn last_error_message() -> *const c_char;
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

        // ⟦仅初始化时：两个环都必须在第一次 world_step 之前存在。|Init-time only: both rings must exist before the first world_step.⟧
        if world_init_collision_event_ring(world, 4096)._0 == 0
            || world_init_contact_force_event_ring(world, 1024)._0 == 0
        {
            eprintln!("ring refused");
        }

        // ⟦每帧|each frame⟧
        world_step(world, 1.0 / 60.0);

        let blank = CollisionEventRecord {
            started: Bool { _0: 0 },
            collider1: 0,
            collider2: 0,
            sensor: Bool { _0: 0 },
            removed: Bool { _0: 0 },
        };
        let mut events = [blank; 256];
        let n = world_drain_collision_event_ring(world, events.as_mut_ptr(), 256);
        for ev in &events[..n as usize] {
            let _started = ev.started._0 != 0; // ⟦开始 / 停止|started / stopped⟧
            let _pair = (ev.collider1, ev.collider2);
            let _sensor = ev.sensor._0 != 0;
        }

        world_destroy(world);
    }
}
// ⟦构建：cargo build --release -p mps-jni|build: cargo build --release -p mps-jni⟧
//        ⟦rustc replay.rs --edition 2024 -L target/release -lmps|rustc replay.rs --edition 2024 -L target/release -lmps⟧"##;

const EX_S13_C1: &str = r##"debugRecordingStart(world, 600);       // ⟦环形缓冲区；满时丢弃最旧的帧|ring buffer; the oldest frame is dropped when full⟧
// ⟦每步之后：|after each step:⟧
debugRecordingCapture(world);          // ⟦未录制时不执行操作，因此无条件调用它|no-op when not recording, so call it unconditionally⟧
debugRecordingStop(world);             // ⟦返回保留的帧数|returns the number of retained frames⟧

MemorySegment blob = arena.allocate(8L * blobSlotsF64);
int written = debugRecordingExport(world, blob.address(), blobSlotsF64);
// ⟦前两个槽位是 [frame_count, f64_per_frame_max]；每帧以 MPSDR01 魔数开头|the first two slots are [frame_count, f64_per_frame_max]; each frame starts with the MPSDR01 magic⟧"##;

/// Events and replay — a focused tutorial split out of the old examples chapter.
pub fn EventReplayTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-event-replay", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tut-er-tag") } }
                h1 { class: "page-title", { t!("tut-er-title") } }
                p { class: "page-desc", { t!("tut-er-desc") } }
            }
            div { class: "page-index", "T·8" }
        }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ex-s12-title") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(EX_S12_C1_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(EX_S12_C1) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(EX_S12_C1_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(EX_S12_C1_RUST) } } }
                }
                p { class: "p-muted", { t!("ex-s12-p2") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s13-title") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(EX_S13_C1) } } }
                }
                p { class: "p-muted", { t!("ex-s13-p2") } }
            }

        }
    }
}
