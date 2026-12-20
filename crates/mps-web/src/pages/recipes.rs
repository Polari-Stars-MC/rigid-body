use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, not in `rsx!` string literals: a
// literal inside `rsx!` is parsed as a format string, so the braces in Java would
// start an interpolation. Interpolating the constant as an expression renders the
// text verbatim.

const MPSNATIVE_JAVA: &str = r##"// ⟦MPSNative.java — 只含声明：包名、类、native 方法。|MPSNative.java — declarations only: package line, class, natives.⟧
package org.polaris2023.mps;

public final class MPSNative {
    private MPSNative() {}

    public static native long worldCreate(double gx, double gy, double gz);
    public static native void worldDestroy(long world);
    public static native void worldStep(long world, double dt);
    public static native long rigidBodyBuilderCreate(int status);
    public static native void rigidBodyBuilderSetTranslation(long builder, double x, double y, double z);
    public static native long rigidBodyBuilderBuild(long builder);
    public static native long worldInsertRigidBody(long world, long memory_handle);
    public static native long colliderBuilderCreateSphere(double x, double y, double z, double radius);
    public static native long colliderBuilderBuild(long builder);
    public static native long worldInsertColliderWithParent(long world, long memory_handle, long parent);
    public static native void rigidBodyGetTranslationOut(long world, long body, long out_translation);
    public static native int abiLastErrorCode();
}"##;

const MAIN_JAVA: &str = r##"// ⟦MPSTest.java — 程序本身；静态导入让不带类名的调用得以编译。|MPSTest.java — the program; the static import keeps unqualified calls compiling.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class MPSTest {
    private static final int DYNAMIC = 0;          // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧

    public static void main(String[] args) {
        System.load(args[0]);                      // ⟦libmps.so / mps.dll / libmps.dylib|libmps.so / mps.dll / libmps.dylib⟧

        long world = worldCreate(0, -9.81, 0);      // ⟦重力沿 -y|gravity along -y⟧
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetTranslation(builder, 0, 10, 0);
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));   // ⟦builder 所有权转移|builder ownership transfers⟧
        worldInsertColliderWithParent(
                world, colliderBuilderBuild(colliderBuilderCreateSphere(0, 0, 0, 0.5)), body);

        try (Arena arena = Arena.ofConfined()) {
            MemorySegment p = arena.allocate(24);   // ⟦Vec3 = 3 个 f64|Vec3 = 3 x f64⟧
            for (int i = 0; i < 240; i++) {
                worldStep(world, 1.0 / 60.0);
                if (abiLastErrorCode() != 0) {      // ⟦被拒：dt <= 0、NaN 或大于 1 s|rejected: dt <= 0, NaN, or above 1 s⟧
                    throw new IllegalStateException("step rejected: " + abiLastErrorCode());
                }
            }
            rigidBodyGetTranslationOut(world, body, p.address());
            System.out.printf("y = %.3f m%n", p.get(ValueLayout.JAVA_DOUBLE, 8));
        } finally {
            worldDestroy(world);
        }
    }
}"##;

const MAIN_JAVA_C: &str = r##"// ⟦MPSTest.c -- 针对生成头文件的同一个循环。|MPSTest.c -- the same loop against the generated header.⟧
#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) {
        fprintf(stderr, "world: %s\n", last_error_message());
        return 1;
    }

    struct RigidBodyBuilderHandle *builder =
        rigid_body_builder_create(0 /* ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧ */);
    rigid_body_builder_set_translation(builder, (struct Vec3){ 0.0, 10.0, 0.0 });
    RigidBodyHandleRaw body =
        world_insert_rigid_body(world, rigid_body_builder_build(builder));
    if (body == 0) {
        fprintf(stderr, "insert: %s\n", last_error_message());
        world_destroy(world);
        return 1;
    }

    struct Sphere ball = { { 0.0, 0.0, 0.0 }, 0.5 };   /* ⟦Vec3 中心，半径|Vec3 centre, radius⟧ */
    world_insert_collider_with_parent(
        world, collider_builder_build(collider_builder_create_sphere(ball)), body);

    for (int step = 0; step < 240; step++) {
        world_step(world, 1.0 / 60.0);
        if (last_error_code() != 0) {                  /* ⟦dt 超出 (0, 1] 会被拒绝|dt outside (0, 1] is refused⟧ */
            fprintf(stderr, "step %d: %s\n", step, last_error_message());
            world_destroy(world);
            return 1;
        }
    }

    struct Vec3 p;
    rigid_body_get_translation_out(world, body, &p);
    printf("y = %.3f m\n", p.y);

    world_destroy(world);
    return 0;
}"##;

const MAIN_JAVA_FFM: &str = r##"package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

/** ⟦没有 JNI 声明的同一个程序：每个入口都是 C 符号。|The same program with no JNI declarations: every entry is a C symbol.⟧ */
public final class RecipesFfm {
    static final MemoryLayout VEC3   = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout SPHERE = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout BOOL   = MemoryLayout.structLayout(JAVA_BYTE);

    public static void main(String[] args) throws Throwable {
        String probeLib = args[0];                  // ⟦mps_ffm.dll / libmps_ffm.so|mps_ffm.dll / libmps_ffm.so⟧
        String worldLib = args[1];                  // ⟦mps.dll / libmps.so|mps.dll / libmps.so⟧
        Linker linker = Linker.nativeLinker();

        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(probeLib), arena);
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(worldLib), arena);

            // ⟦探测库是能力声明；它不是世界库。|The probe is the capability statement; it is not the world library.⟧
            MethodHandle supportsFfm = linker.downcallHandle(
                    probe.find("abi_supports_ffm").orElseThrow(), FunctionDescriptor.of(BOOL));
            boolean ffm = ((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0L) != 0;
            if (!ffm) throw new IllegalStateException("cdylib reports no FFM surface");

            MethodHandle create = linker.downcallHandle(lib.find("world_create").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, VEC3));                // ⟦按值传入的结构体|struct by value in⟧
            MethodHandle builderCreate = linker.downcallHandle(
                    lib.find("rigid_body_builder_create").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, JAVA_INT));
            MethodHandle setTranslation = linker.downcallHandle(
                    lib.find("rigid_body_builder_set_translation").orElseThrow(),
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            MethodHandle builderBuild = linker.downcallHandle(
                    lib.find("rigid_body_builder_build").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertBody = linker.downcallHandle(
                    lib.find("world_insert_rigid_body").orElseThrow(),
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle sphereBuilder = linker.downcallHandle(
                    lib.find("collider_builder_create_sphere").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, SPHERE));
            MethodHandle colliderBuild = linker.downcallHandle(
                    lib.find("collider_builder_build").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertCollider = linker.downcallHandle(
                    lib.find("world_insert_collider_with_parent").orElseThrow(),
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));
            MethodHandle step = linker.downcallHandle(lib.find("world_step").orElseThrow(),
                    FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
            MethodHandle readOut = linker.downcallHandle(
                    lib.find("rigid_body_get_translation_out").orElseThrow(),
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle lastCode = linker.downcallHandle(
                    lib.find("last_error_code").orElseThrow(), FunctionDescriptor.of(JAVA_INT));
            MethodHandle destroy = linker.downcallHandle(lib.find("world_destroy").orElseThrow(),
                    FunctionDescriptor.ofVoid(ADDRESS));

            MemorySegment gravity = arena.allocate(VEC3);
            gravity.set(C_DOUBLE, 0L, 0.0);
            gravity.set(C_DOUBLE, 8L, -9.81);
            gravity.set(C_DOUBLE, 16L, 0.0);
            MemorySegment world = (MemorySegment) create.invokeExact(gravity);
            if (world.address() == 0L) throw new IllegalStateException("world_create refused");

            MemorySegment builder = (MemorySegment) builderCreate.invokeExact(0);
            MemorySegment at = arena.allocate(VEC3);
            at.set(C_DOUBLE, 0L, 0.0);
            at.set(C_DOUBLE, 8L, 10.0);
            at.set(C_DOUBLE, 16L, 0.0);
            setTranslation.invokeExact(builder, at);

            MemorySegment built = (MemorySegment) builderBuild.invokeExact(builder);
            long body = (long) insertBody.invokeExact(world, built);
            if (body == 0L) {
                throw new IllegalStateException("insert: " + (int) lastCode.invokeExact());
            }

            MemorySegment sphere = arena.allocate(SPHERE);              // ⟦中心，半径|centre, radius⟧
            sphere.set(C_DOUBLE, 0L, 0.0);
            sphere.set(C_DOUBLE, 8L, 0.0);
            sphere.set(C_DOUBLE, 16L, 0.0);
            sphere.set(C_DOUBLE, 24L, 0.5);
            MemorySegment colliderBuilder = (MemorySegment) sphereBuilder.invokeExact(sphere);
            MemorySegment collider = (MemorySegment) colliderBuild.invokeExact(colliderBuilder);
            long inserted = (long) insertCollider.invokeExact(world, collider, body);
            if (inserted == 0L) throw new IllegalStateException("collider refused");

            for (int i = 0; i < 240; i++) {
                step.invokeExact(world, 1.0 / 60.0);
                if ((int) lastCode.invokeExact() != 0) {
                    throw new IllegalStateException("step " + i + " refused");
                }
            }

            MemorySegment p = arena.allocate(VEC3, 8);
            readOut.invokeExact(world, body, p);
            System.out.printf("y = %.3f m%n", p.get(C_DOUBLE, 8L));

            destroy.invokeExact(world);
        }
    }
}"##;

const MAIN_JAVA_RUST: &str = r##"// ⟦MPSTest.rs -- 从 Rust 宿主运行的同一个循环。下面的名称是|MPSTest.rs -- the same loop from a Rust host. The names below are the⟧
// ⟦生成头文件的 C 导出；链接 cdylib 是宿主构建的工作，因此|generated header's C exports; linking the cdylib is the host build's job, so⟧
// ⟦程序只声明它们。|the program only declares them.⟧
use std::ffi::{c_char, CStr};

#[repr(C)]
#[derive(Clone, Copy)]
struct Vec3 { x: f64, y: f64, z: f64 }

#[repr(C)]
#[derive(Clone, Copy)]
struct Sphere { center: Vec3, radius: f64 }

// ⟦不透明句柄：头文件只公开标签，从不公开布局。|Opaque handles: the header publishes the tag, never the layout.⟧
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

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn rigid_body_builder_create(status: u32) -> *mut RigidBodyBuilderHandle;
    fn rigid_body_builder_set_translation(builder: *mut RigidBodyBuilderHandle, translation: Vec3);
    fn rigid_body_builder_build(builder: *mut RigidBodyBuilderHandle) -> *mut RigidBodyMemHandle;
    fn world_insert_rigid_body(world: *mut WorldHandle, memory_handle: *mut RigidBodyMemHandle) -> u64;
    fn collider_builder_create_sphere(sphere: Sphere) -> *mut ColliderBuilderHandle;
    fn collider_builder_build(builder: *mut ColliderBuilderHandle) -> *mut ColliderMemHandle;
    fn world_insert_collider_with_parent(
        world: *mut WorldHandle,
        memory_handle: *mut ColliderMemHandle,
        parent: u64,
    ) -> u64;
    fn rigid_body_get_translation_out(
        world: *const WorldHandle,
        handle: u64,
        out_translation: *mut Vec3,
    );
    fn last_error_code() -> u32;
    fn last_error_message() -> *const c_char;
}

fn main() {
    unsafe {
        let world = world_create(Vec3 { x: 0.0, y: -9.81, z: 0.0 });
        if world.is_null() {
            eprintln!("world: {}", last_message());
            return;
        }

        let builder = rigid_body_builder_create(0);            // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧
        rigid_body_builder_set_translation(builder, Vec3 { x: 0.0, y: 10.0, z: 0.0 });
        let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
        if body == 0 {
            eprintln!("insert: {}", last_message());
            world_destroy(world);
            return;
        }

        // ⟦struct Sphere 是 { struct Vec3 center; double radius; }，按值传递。|struct Sphere is { struct Vec3 center; double radius; }, passed by value.⟧
        let sphere = Sphere { center: Vec3 { x: 0.0, y: 0.0, z: 0.0 }, radius: 0.5 };
        let collider = collider_builder_build(collider_builder_create_sphere(sphere));
        if world_insert_collider_with_parent(world, collider, body) == 0 {
            eprintln!("collider: {}", last_message());
        }

        for step in 0..240 {
            world_step(world, 1.0 / 60.0);
            if last_error_code() != 0 {                        // ⟦dt 超出 (0, 1] 会被拒绝|dt outside (0, 1] is refused⟧
                eprintln!("step {step}: {}", last_message());
                break;
            }
        }

        let mut p = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
        rigid_body_get_translation_out(world, body, &mut p);
        println!("y = {:.3} m", p.y);

        world_destroy(world);
    }
}

// ⟦该槽是借用的，下一次 FFI 调用会使其失效，因此立即复制出来。|The slot is borrowed and the next FFI call invalidates it, so copy it out now.⟧
fn last_message() -> String {
    unsafe {
        let text = last_error_message();
        if text.is_null() {
            return String::from("(no message)");
        }
        CStr::from_ptr(text).to_string_lossy().into_owned()
    }
}"##;

const BUILD_SHELL: &str = r##"cargo fetch --locked                         # ⟦为离线解析填充缓存|populate the cache for offline resolution⟧
cargo build --release --locked -p mps-jni     # ⟦产物：[lib] name = "mps"|artifact: [lib] name = "mps"⟧
javac -d out MPSNative.java MPSTest.java      # ⟦两个文件，同一包和目录|both files, same package and directory⟧
java -cp out org.polaris2023.mps.MPSTest "$PWD/target/release/libmps.so""##;

const QUICKSTART_SHELL: &str = r##"cargo fetch --locked
cargo build --locked -p mps-jni
javac -d out crates/mps-test/java/quickstart/org/polaris2023/mps/MPSNative.java crates/mps-test/java/quickstart/org/polaris2023/mps/Quickstart.java
java --enable-preview -cp out org.polaris2023.mps.Quickstart --native "<mps.dll>""##;

const QUICKSTART_OUT: &str = r##"native library: <mps.dll>
mps ABI version: 5
cube y before stepping: 2.0000 m
cube y after 60 steps of 0.016667 s: 0.4998 m
second worldDestroy rejected with ERR_INVALID_ARGUMENT (2)
quickstart ok"##;

const ARENA_JAVA: &str = r##"public static native boolean worldCreateSharedArena(long world, int maxBodies, int maxColliders,
        int maxEvents, int maxCommands, long outAddress, long outSize);

MemorySegment outAddr = arena.allocate(8), outSize = arena.allocate(8);
if (!worldCreateSharedArena(world, 1024, 1024, 256, 64, outAddr.address(), outSize.address()))
    throw new IllegalStateException("arena: " + abiLastErrorCode());

long addr = outAddr.get(ValueLayout.JAVA_LONG, 0);     // ⟦两个输出参数是 u64 地址 / 长度|the two out params are a u64 address / length⟧
long size = outSize.get(ValueLayout.JAVA_LONG, 0);

MemorySegment a = MemorySegment.ofAddress(addr).reinterpret(size);
a.set(ValueLayout.JAVA_INT, 12, 3 << 16);              // ⟦握手：协议版本 3|handshake: protocol version 3⟧

int  stride = a.get(ValueLayout.JAVA_INT, 56);         // ⟦命令槽步长 (64)|command slot stride (64)⟧
int  n      = a.get(ValueLayout.JAVA_INT, 44);         // ⟦已写入但尚未取出的命令数|commands written but not yet drained⟧
long slot   = a.get(ValueLayout.JAVA_LONG, 96) + (long) n * stride;
a.set(ValueLayout.JAVA_INT, slot, 0);                  // ⟦0 = AddForce|0 = AddForce⟧
a.set(ValueLayout.JAVA_INT, slot + 4, bodyIndex);      // ⟦arena 索引，不是句柄|arena index, not a handle⟧
a.set(ValueLayout.JAVA_DOUBLE, slot + 8, fx);
a.set(ValueLayout.JAVA_DOUBLE, slot + 16, fy);
a.set(ValueLayout.JAVA_DOUBLE, slot + 24, fz);
a.set(ValueLayout.JAVA_INT, 44, n + 1);                // ⟦提交|commit⟧

worldStep(world, 1.0 / 60.0);                          // ⟦取出、步进、写回状态|drain, step, write state back⟧
int rejected = a.get(ValueLayout.JAVA_INT, 124);        // ⟦被拒命令总数；永远不要假设为 0|rejected-command total; never assume 0⟧"##;

const SEQLOCK_JAVA: &str = r##"long base = a.get(ValueLayout.JAVA_LONG, 152) + (long) bodyIndex * a.get(ValueLayout.JAVA_INT, 48);
long g1, g2;
double x, y, z;
do {
    g1 = a.get(ValueLayout.JAVA_LONG, base);
    x  = a.get(ValueLayout.JAVA_DOUBLE, base + 8);
    y  = a.get(ValueLayout.JAVA_DOUBLE, base + 16);
    z  = a.get(ValueLayout.JAVA_DOUBLE, base + 24);
    g2 = a.get(ValueLayout.JAVA_LONG, base);
} while (g1 != g2 || (g1 & 1) != 0);"##;

const SLOT_JAVA: &str = r##"double qx = a.get(ValueLayout.JAVA_DOUBLE, base + 96);
double qy = a.get(ValueLayout.JAVA_DOUBLE, base + 104);
double qz = a.get(ValueLayout.JAVA_DOUBLE, base + 112);
double qw = a.get(ValueLayout.JAVA_DOUBLE, base + 120);
int  flags      = a.get(ValueLayout.JAVA_INT, base + 128);   // ⟦bit0 = 已改变|bit0 = changed⟧
boolean changed = (flags & BODY_SLOT_FLAG_CHANGED) != 0;"##;

const COLD_JAVA: &str = r##"long coldBase   = a.get(ValueLayout.JAVA_LONG, 160);   // ⟦0 = 此 arena 没有冷区|0 = this arena has no cold region⟧
int  coldStride = a.get(ValueLayout.JAVA_INT, 168);
long cold       = coldBase + (long) bodyIndex * coldStride;
// ⟦cold + 0  generation(u64)  +8  handle(u64)      +16 mass            +24 inv_mass|cold + 0  generation(u64)  +8  handle(u64)      +16 mass            +24 inv_mass⟧
//      ⟦+32 linear_damping     +40 angular_damping  +48 gravity_scale  +56 locked_axes(u32)|+32 linear_damping     +40 angular_damping  +48 gravity_scale  +56 locked_axes(u32)⟧
//      ⟦+60 flags(u32: bit0 ccd_enabled, bit1 enabled, bit2 changed)|+60 flags(u32: bit0 ccd_enabled, bit1 enabled, bit2 changed)⟧"##;

/// Recipes — the working examples that used to live in the README.
///
/// The prose is in `i18n/locales/*.ftl` (`recipes-*`); the code lives in the
/// constants above so the page can never ship a snippet the site's own i18n
/// pipeline mangles. Every Java symbol used below is the published JNI surface
/// (`MPSNative`), and every C name is the generated header's.
pub fn Recipes() -> Element {
    rsx! {
        section { id: "sec-recipes", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("recipes-tag") } }
                h1 { class: "page-title", { t!("recipes-title") } }
                p { class: "page-desc", { t!("recipes-desc") } }
            }
            div { class: "page-index", "T·1" }
        }

        // ── 1. Smallest closed loop ─────────────────────────────────────
        div { class: "section-card",
            h2 { class: "section-heading", { t!("recipes-min-title") } }
            p { class: "p-lead", { t!("recipes-min-lead") } }
            p { class: "p-muted", { t!("recipes-min-files") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(MPSNATIVE_JAVA) } } }
            }
            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(MAIN_JAVA_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(MAIN_JAVA) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(MAIN_JAVA_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(MAIN_JAVA_RUST) } } }
            }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(BUILD_SHELL) } } }
            }

            div { class: "callout-note",
                p { { t!("recipes-min-error") } }
            }

            p { class: "p-muted", { t!("recipes-min-fixture") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(QUICKSTART_SHELL) } } }
            }

            p { class: "p-muted", { t!("recipes-min-output") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(QUICKSTART_OUT) } } }
            }

            p { class: "p-muted", { t!("recipes-min-pose") } }
        }

        // ── 2. Hot loop: the shared-memory arena ────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("recipes-hot-title") } }
            p { class: "p-lead", { t!("recipes-hot-lead") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(ARENA_JAVA) } } }
            }

            p { class: "p-muted", { t!("recipes-hot-header") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(SEQLOCK_JAVA) } } }
            }

            div { class: "callout-note",
                p { { t!("recipes-hot-slot") } }
            }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(SLOT_JAVA) } } }
            }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(COLD_JAVA) } } }
            }

            p { class: "p-muted", { t!("recipes-hot-cmd") } }
        }

        // ── 3. Per-body change detection ────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("recipes-changed-title") } }
            p { class: "p-lead", { t!("recipes-changed-lead") } }
            p { class: "p-muted", { t!("recipes-changed-why") } }
            div { class: "callout-note",
                p { { t!("recipes-changed-use") } }
            }
        }

        // ── 4. Field notes ──────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("recipes-notes-title") } }
            ul { class: "ul-plain",
                li { { t!("recipes-note-1") } }
                li { { t!("recipes-note-2") } }
                li { { t!("recipes-note-3") } }
                li { { t!("recipes-note-4") } }
                li { { t!("recipes-note-5") } }
                li { { t!("recipes-note-6") } }
                li { { t!("recipes-note-7") } }
                li { { t!("recipes-note-8") } }
                li { { t!("recipes-note-9") } }
                li { { t!("recipes-note-10") } }
            }
        }

        }
    }
}
