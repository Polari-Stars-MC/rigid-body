use dioxus::prelude::*;
use dioxus_i18n::t;

// Code lives in module constants, never in an `rsx!` literal: a literal is parsed
// as a format string, so a brace in C or Java would start an interpolation.
// Interpolating the constant as an expression renders the text verbatim.

const FH_LOAD_C: &str = r##"/* ⟦C 没有加载步骤：链接器把两个 cdylib 都记录为依赖。|C has no load step: the linker records both cdylibs as dependencies. The⟧
   ⟦世界 API 来自生成的头文件；探测模块没有生成的|world API comes from the generated header; the probe has no generated⟧
   ⟦头文件，因为 mps-ffm 是纯 Rust 的 cdylib，因此宿主自行编写这三个|header, because mps-ffm is a Rust-only cdylib, so the host writes the three⟧
   ⟦原型本身。|prototypes itself.⟧ */
#include <stdint.h>
#include "rigid_body.h"

extern uint32_t abi_version(void);
extern struct Bool abi_supports_ffm(void);
extern struct Bool abi_supports_jni(void);

/* ⟦cc main.c -I include -L target/release -lmps -lmps_ffm -o ffmhost|cc main.c -I include -L target/release -lmps -lmps_ffm -o ffmhost⟧ */"##;

const FH_LOAD_JNI: &str = r##"// ⟦JNI 宿主只加载一个文件：世界库就是其导出表|A JNI host loads one file: the world library is the one whose export table⟧
// ⟦携带 Java_org_polaris2023_mps_MPSNative_*。探测的答案已经是|carries Java_org_polaris2023_mps_MPSNative_*. The probe's answers are already⟧
// ⟦同一个类上的方法，在进程内转发到 mps-ffm，因此没有其他东西|methods on that same class, forwarded to mps-ffm in-process, so nothing else⟧
// ⟦需要加载。|has to be loaded.⟧
System.load(worldLib);            // ⟦libmps.so / mps.dll / libmps.dylib|libmps.so / mps.dll / libmps.dylib⟧

int version = abiVersion();       // ⟦Java_org_polaris2023_mps_MPSNative_abiVersion|Java_org_polaris2023_mps_MPSNative_abiVersion⟧"##;

const FH_LOAD_FFM: &str = r##"// ⟦FFM 没有绑定，也没有加载时符号表：它在运行|FFM has no binding and no load-time symbol table: it looks names up at run⟧
// ⟦时查找，因此由宿主决定询问哪个文件。|time, so the host decides which file to ask.⟧
Linker linker = Linker.nativeLinker();
Arena arena = Arena.ofConfined();
SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(probeLib), arena);  // ⟦mps_ffm|mps_ffm⟧
SymbolLookup world = SymbolLookup.libraryLookup(Path.of(worldLib), arena);  // ⟦libmps|libmps⟧

// ⟦另一种写法，当 JVM 已经用 System.load 加载文件时：|The other spelling, when the JVM already loaded the files with System.load:⟧
// ⟦loaderLookup() 搜索 JVM 已加载的每个库，无需路径。|loaderLookup() searches every library the JVM has loaded, no path needed.⟧
SymbolLookup loaded = SymbolLookup.loaderLookup();
MemorySegment setGravity = loaded.find("world_set_gravity").orElseThrow();"##;

const FH_LOAD_RUST: &str = r##"// ⟦没有运行时加载步骤：rustc 把两个 cdylib 交给链接器，由链接器记录|No run-time load step: rustc hands both cdylibs to the linker, which records⟧
// ⟦它们记录为依赖，与 cc 完全一致。世界入口从|them as dependencies, exactly as cc does. The world entries resolve from⟧
// ⟦libmps；探测入口没有生成的头文件，因为 mps-ffm 是|libmps; the probe entries have no generated header, because mps-ffm is a⟧
// ⟦纯 Rust 的 cdylib，因此宿主自行声明它们的原型。|Rust-only cdylib, so the host declares their prototypes itself.⟧
//⟦|⟧
// ⟦rustc ffmhost.rs --edition 2024 -L target/release -l dylib=mps -l dylib=mps_ffm -o ffmhost|rustc ffmhost.rs --edition 2024 -L target/release -l dylib=mps -l dylib=mps_ffm -o ffmhost⟧

// ⟦struct Bool 是一个字节；探测答案通过该字段读取。|struct Bool is one byte; the probe answers are read through this field.⟧
#[repr(C)]
struct Bool {
    _0: u8,
}

unsafe extern "C" {
    fn abi_version() -> u32;
    fn abi_supports_ffm() -> Bool;
    fn abi_supports_jni() -> Bool;
}"##;

const FH_PROBE_C: &str = r##"/* ⟦abi_version 是 uint32_t；两个能力答案是单字节结构|abi_version is uint32_t; the two capability answers are one-byte struct⟧
   ⟦Bool 值，因此通过其字段读取，永远不要强制转换为 int。|Bool values, so they are read through their field, never cast to int.⟧ */
uint32_t version = abi_version();
if (version != 5) {                       /* ⟦本版本中 ABI_VERSION 为 5|ABI_VERSION is 5 in this release⟧ */
    fprintf(stderr, "ABI %u, expected 5\n", version);
    return 1;                             /* ⟦不匹配会停止宿主，而不是给出警告|a mismatch stops a host, it is not a warning⟧ */
}
if (abi_supports_ffm()._0 != 0 && abi_supports_jni()._0 == 0) {
    /* ⟦这就是探测：一个普通的 extern "C" 接口，没有 Java_* 符号。|This is the probe: a plain extern "C" surface, no Java_* symbol.⟧ */
    printf("probe ok, abi %u\n", version);
}"##;

const FH_PROBE_JNI: &str = r##"// ⟦三个 Java 方法转发到 mps-ffm 定义的常量，在|The three Java methods forward to the constants mps-ffm defines, invoked⟧
// ⟦由 crates/mps-jni/src/abi/diagnostics.rs 在进程内调用。把它们理解为探测|in-process by crates/mps-jni/src/abi/diagnostics.rs. Read them as the probe's⟧
// ⟦对 FFM 接口和 Java_* 接口的陈述，而不是一次全新的|statement about the FFM surface and about the Java_* surface, not as a fresh⟧
// ⟦检测，发生在回答问题的库内部。|detection run inside the library that answered.⟧
int version  = abiVersion();
boolean ffm  = abiSupportsFfm();   // ⟦abi_supports_ffm()：C 接口是 extern "C"|abi_supports_ffm(): the C surface is extern "C"⟧
boolean jni  = abiSupportsJni();   // ⟦abi_supports_jni()：探测模块不定义任何 Java_* 符号|abi_supports_jni(): the probe defines no Java_* symbol⟧
if (version != 5) throw new IllegalStateException("ABI " + version);"##;

const FH_PROBE_FFM: &str = r##"// ⟦struct Bool 是一个字节，因此探测调用返回分组布局：下行调用|struct Bool is one byte, so a probe call returns a group layout: the downcall⟧
// ⟦句柄把 SegmentAllocator 作为第一个参数，并返回那个段|handle takes a SegmentAllocator as its first argument and returns the segment⟧
// ⟦保存该字节。|that holds the byte.⟧
MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);

MethodHandle version = linker.downcallHandle(probe.find("abi_version").orElseThrow(),
        FunctionDescriptor.of(JAVA_INT));
MethodHandle supportsFfm = linker.downcallHandle(probe.find("abi_supports_ffm").orElseThrow(),
        FunctionDescriptor.of(BOOL));
MethodHandle supportsJni = linker.downcallHandle(probe.find("abi_supports_jni").orElseThrow(),
        FunctionDescriptor.of(BOOL));

int abi = (int) version.invokeExact();
boolean ffm = ((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0L) != 0;
boolean jni = ((MemorySegment) supportsJni.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0L) != 0;
if (abi != 5) throw new IllegalStateException("ABI " + abi);"##;

const FH_PROBE_RUST: &str = r##"// ⟦abi_version 是 u32；两个能力答案是单字节结构体，因此它们|abi_version is u32; the two capability answers are one-byte structs, so they⟧
// ⟦通过其字段读取，永远不要强制转换为整数。|are read through their field, never cast to an integer.⟧
let version = unsafe { abi_version() };
if version != 5 {                       // ⟦本版本中 ABI_VERSION 为 5|ABI_VERSION is 5 in this release⟧
    eprintln!("ABI {version}, expected 5");
    std::process::exit(1);              // ⟦不匹配会停止宿主，而不是给出警告|a mismatch stops a host, it is not a warning⟧
}
if unsafe { abi_supports_ffm()._0 != 0 && abi_supports_jni()._0 == 0 } {
    // ⟦这就是探测：一个普通的 extern "C" 接口，没有 Java_* 符号。|This is the probe: a plain extern "C" surface, no Java_* symbol.⟧
    println!("probe ok, abi {version}");
}"##;

const FH_HANDLE_C: &str = r##"/* ⟦句柄是一个值，不是指针：world_insert_rigid_body 返回一个|A handle is a value, not a pointer: world_insert_rigid_body returns a⟧
   ⟦uint64_t，0 是被拒绝的插入所返回的值，因为 0 永远不会被分配。|uint64_t and 0 is what a refused insert returns, because 0 is never minted.⟧ */
RigidBodyHandleRaw body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
if (body == 0) {
    fprintf(stderr, "insert: %s\n", last_error_message());
}"##;

const FH_HANDLE_JNI: &str = r##"// ⟦Java 收到 jlong，JNI 层把失败转换为 -1，因此 0|Java receives a jlong, and the JNI layer translates failure to -1 so that 0⟧
// ⟦仍然是有效句柄（crates/mps-jni/src/prelude.rs, handle_or_fail）。|stays a valid handle (crates/mps-jni/src/prelude.rs, handle_or_fail).⟧
long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
if (body == -1L) throw new IllegalStateException("insert: " + abiLastErrorCode());"##;

const FH_HANDLE_FFM: &str = r##"// ⟦FFM 看到的是 C 返回类型，而不是 Java 约定：uint64_t，失败时为 0。|FFM sees the C return type, not the Java convention: uint64_t, 0 on failure.⟧
MethodHandle insert = linker.downcallHandle(world.find("world_insert_rigid_body").orElseThrow(),
        FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
long body = (long) insert.invokeExact(worldSegment, builtBody);
if (body == 0L) throw new IllegalStateException("insert refused");"##;

const FH_HANDLE_RUST: &str = r##"// ⟦句柄是一个值，不是指针：world_insert_rigid_body 返回 u64，0|A handle is a value, not a pointer: world_insert_rigid_body returns u64 and 0⟧
// ⟦就是被拒绝的插入所返回的值，因为 0 永远不会被分配。|is what a refused insert returns, because 0 is never minted.⟧
let body = unsafe { world_insert_rigid_body(world, rigid_body_builder_build(builder)) };
if body == 0 {
    let message = unsafe { std::ffi::CStr::from_ptr(last_error_message()) };
    eprintln!("insert: {}", message.to_string_lossy());
}"##;

const FH_VALUE_C: &str = r##"/* ⟦rigid_body.h 在传入时按值传递 struct Vec3，并在传出时|rigid_body.h passes struct Vec3 by value on the way in and writes results⟧
   ⟦通过指针写出结果。|through a pointer on the way out.⟧ */
struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });

struct Vec3 p;
rigid_body_get_translation_out(world, body, &p);   /* ⟦按引用|by reference⟧ */
printf("y = %.3f m\n", p.y);"##;

const FH_VALUE_JNI: &str = r##"// ⟦JNI 根本没有结构体参数：worldCreate 接收三个 double，而|JNI has no struct parameter at all: worldCreate takes three doubles, and the⟧
// ⟦输出形式把 24 字节缓冲区的地址作为 long 传入。|out form takes the address of a 24-byte buffer as a long.⟧
MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
long world = worldCreate(0.0, -9.81, 0.0);

try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(VEC3, 8);      // ⟦24 字节，f64 对齐|24 bytes, f64 alignment⟧
    rigidBodyGetTranslationOut(world, body, p.address());
    System.out.printf("y = %.3f m%n", p.get(JAVA_DOUBLE, 8L));
}"##;

const FH_VALUE_FFM: &str = r##"// ⟦一个入口，三个布局决定。|One entry, three layout decisions.⟧
MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);

// ⟦(1) 按值传入结构体：分组布局就是参数类型，那个段就是|(1) struct by value in: the group layout is the parameter type, the segment is⟧
//     ⟦链接器复制的值。|the value the linker copies.⟧
MethodHandle create = linker.downcallHandle(world.find("world_create").orElseThrow(),
        FunctionDescriptor.of(ADDRESS, VEC3));
MemorySegment gravity = arena.allocate(VEC3);
gravity.set(C_DOUBLE, 0L, 0.0);
gravity.set(C_DOUBLE, 8L, -9.81);
gravity.set(C_DOUBLE, 16L, 0.0);
MemorySegment worldSegment = (MemorySegment) create.invokeExact(gravity);

// ⟦(2) 按值返回结构体：分组布局就是返回类型，因此句柄|(2) struct by value out: the group layout is the return type, so the handle⟧
//     ⟦先接收 SegmentAllocator，再交回结构体的段。|takes a SegmentAllocator first and hands back the struct's segment.⟧
MethodHandle readByValue = linker.downcallHandle(
        world.find("rigid_body_get_translation").orElseThrow(),
        FunctionDescriptor.of(VEC3, ADDRESS, JAVA_LONG));
MemorySegment byValue = (MemorySegment) readByValue.invokeExact(arena, worldSegment, body);
double yByValue = byValue.get(C_DOUBLE, 8L);

// ⟦(3) 按引用返回结构体：指针是 ADDRESS，传入的段|(3) struct by reference out: the pointer is ADDRESS, and the segment you pass⟧
//     ⟦就是它写入的内存。|is the memory it writes.⟧
MethodHandle readByPointer = linker.downcallHandle(
        world.find("rigid_body_get_translation_out").orElseThrow(),
        FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));
MemorySegment out = arena.allocate(VEC3, 8);
readByPointer.invokeExact(worldSegment, body, out);
double yByPointer = out.get(C_DOUBLE, 8L);"##;

const FH_VALUE_RUST: &str = r##"// ⟦rigid_body.h 在传入时按值传递 struct Vec3，并在传出时|rigid_body.h passes struct Vec3 by value on the way in and writes results⟧
// ⟦通过指针写出结果；#[repr(C)] 就是全部契约。|through a pointer on the way out; #[repr(C)] is the whole contract.⟧
#[repr(C)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

let world = unsafe { world_create(Vec3 { x: 0.0, y: -9.81, z: 0.0 }) };

let mut p = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
unsafe { rigid_body_get_translation_out(world, body, &mut p) };   // ⟦按引用|by reference⟧
println!("y = {:.3} m", p.y);"##;

const FH_SLOT_C: &str = r##"/* ⟦world_step 返回 void：被拒绝的 dt 只能从错误槽看到，并且|world_step returns void: a rejected dt is visible only in the error slot, and⟧
   ⟦该槽位对所属 cdylib 是线程局部的。|that slot is thread-local to this cdylib.⟧ */
world_step(world, 0.0);                           /* ⟦超出 (0, 1]：被拒绝|outside (0, 1]: refused⟧ */
if (last_error_code() != ERR_OK) {
    fprintf(stderr, "%s: %s\n",
            error_code_name(last_error_code()),   /* ⟦静态名称|static name⟧ */
            last_error_message());                /* ⟦借用，下一次调用会使其失效|borrowed, next call invalidates⟧ */
}
last_error_clear();                               /* ⟦从已知槽位开始这一批|start the batch from a known slot⟧ */"##;

const FH_SLOT_JNI: &str = r##"// ⟦两个通道，而不是一个：-1 表示“返回句柄的调用被拒绝”，而错误码|Two channels, not one: -1 says "handle-returning call refused", while the code⟧
// ⟦在 abiLastErrorCode() 中给出原因。worldStep 返回 void，因此只有槽位能说明情况。|in abiLastErrorCode() says why. worldStep is void, so only the slot can speak.⟧
worldStep(world, 0.0);
int code = abiLastErrorCode();
if (code != 0) throw new IllegalStateException(code + " " + abiLastErrorMessage());
abiClearLastError();"##;

const FH_SLOT_FFM: &str = r##"// ⟦错误槽访问器来自与失败调用相同的查找：该|The slot accessors come from the same lookup as the call that failed: the⟧
// ⟦槽位是按 cdylib 独立的，因此通过探测模块读取看不到这个错误。|slot is per cdylib, so reading it through the probe cannot see this error.⟧
MethodHandle lastCode = linker.downcallHandle(world.find("last_error_code").orElseThrow(),
        FunctionDescriptor.of(JAVA_INT));
MethodHandle lastMessage = linker.downcallHandle(world.find("last_error_message").orElseThrow(),
        FunctionDescriptor.of(ADDRESS));
MethodHandle lastClear = linker.downcallHandle(world.find("last_error_clear").orElseThrow(),
        FunctionDescriptor.ofVoid());

worldStep.invokeExact(worldSegment, 0.0);         // ⟦被拒绝：dt 必须位于 (0, 1]|refused: dt must be in (0, 1]⟧
int err = (int) lastCode.invokeExact();
if (err != 0) {
    MemorySegment text = ((MemorySegment) lastMessage.invokeExact()).reinterpret(Long.MAX_VALUE);
    System.out.println(err + " " + text.getString(0));
}
lastClear.invokeExact();"##;

const FH_SLOT_RUST: &str = r##"// ⟦world_step 不返回任何东西：被拒绝的 dt 只能从错误槽看到，|world_step returns nothing: a rejected dt is visible only in the error slot,⟧
// ⟦并且该槽位对所属 cdylib 是线程局部的。|and that slot is thread-local to this cdylib.⟧
unsafe { world_step(world, 0.0) };                    // ⟦超出 (0, 1]：被拒绝|outside (0, 1]: refused⟧
let code = unsafe { last_error_code() };
if code != 0 {
    let name = unsafe { std::ffi::CStr::from_ptr(error_code_name(code)) };
    let message = unsafe { std::ffi::CStr::from_ptr(last_error_message()) };
    eprintln!("{}: {}", name.to_string_lossy(), message.to_string_lossy());
}
unsafe { last_error_clear() };                        // ⟦从已知槽位开始这一批|start the batch from a known slot⟧"##;

const FH_MAIN_C: &str = r##"#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

/* ⟦探测模块是独立的 cdylib，不导出头文件：三个手写的|The probe is a separate cdylib and exports no header: three hand-written⟧
   ⟦原型就是全部契约。|prototypes are the whole contract.⟧ */
extern uint32_t abi_version(void);
extern struct Bool abi_supports_ffm(void);

int main(void) {
    if (abi_version() != 5 || abi_supports_ffm()._0 == 0) {
        fprintf(stderr, "probe refused: abi %u\n", abi_version());
        return 1;
    }

    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) {
        fprintf(stderr, "world: %s\n", last_error_message());
        return 1;
    }

    /* ⟦一个动态球体，半径 0.5 m，位于原点上方 10 m。|One dynamic sphere, 0.5 m radius, 10 m above the origin.⟧ */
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

    /* ⟦collider_builder_create_sphere 按值接收 struct Sphere。|collider_builder_create_sphere takes struct Sphere by value.⟧ */
    struct Sphere ball = { { 0.0, 0.0, 0.0 }, 0.5 };
    world_insert_collider_with_parent(
        world, collider_builder_build(collider_builder_create_sphere(ball)), body);

    for (int step = 0; step < 240; step++) {
        world_step(world, 1.0 / 60.0);
        if (last_error_code() != ERR_OK) {
            fprintf(stderr, "step %d: %s\n", step, last_error_message());
            break;
        }
    }

    struct Vec3 p;
    rigid_body_get_translation_out(world, body, &p);
    printf("y = %.3f m\n", p.y);

    world_destroy(world);
    return 0;
}"##;

const FH_MAIN_JNI: &str = r##"package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

/** ⟦通过 JNI 接口的同一场景。|The same scene through the JNI surface.⟧ */
public final class FfmHostJni {
    public static void main(String[] args) {
        System.load(args[0]);                       // ⟦libmps / mps.dll / libmps.dylib|libmps / mps.dll / libmps.dylib⟧

        if (abiVersion() != 5) throw new IllegalStateException("ABI " + abiVersion());
        if (!abiSupportsFfm()) throw new IllegalStateException("no FFM surface");

        long world = worldCreate(0.0, -9.81, 0.0);
        if (world == 0L) throw new IllegalStateException("world: " + abiLastErrorMessage());

        long builder = rigidBodyBuilderCreate(0);   // ⟦0 = BodyStatus_Dynamic|0 = BodyStatus_Dynamic⟧
        rigidBodyBuilderSetTranslation(builder, 0.0, 10.0, 0.0);
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        if (body == -1L) throw new IllegalStateException("insert: " + abiLastErrorCode());

        worldInsertColliderWithParent(world,
                colliderBuilderBuild(colliderBuilderCreateSphere(0.0, 0.0, 0.0, 0.5)), body);

        for (int step = 0; step < 240; step++) {
            worldStep(world, 1.0 / 60.0);
            if (abiLastErrorCode() != 0) {
                throw new IllegalStateException("step " + step + ": " + abiLastErrorMessage());
            }
        }

        try (Arena arena = Arena.ofConfined()) {
            MemorySegment p = arena.allocate(24, 8);   // ⟦struct Vec3，f64 对齐|struct Vec3, f64 alignment⟧
            rigidBodyGetTranslationOut(world, body, p.address());
            System.out.printf("y = %.3f m%n", p.get(ValueLayout.JAVA_DOUBLE, 8L));
        }

        worldDestroy(world);
    }
}"##;

const FH_MAIN_FFM: &str = r##"package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

/** ⟦没有绑定层的同一场景：每个入口都按其 C 符号名查找。|The same scene with no binding layer: every entry by its C symbol name.⟧ */
public final class FfmHostFfm {
    static final MemoryLayout VEC3   = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout SPHERE = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout BOOL   = MemoryLayout.structLayout(JAVA_BYTE);

    public static void main(String[] args) {
        String probeLib = args[0];                  // ⟦mps_ffm.dll / libmps_ffm.so|mps_ffm.dll / libmps_ffm.so⟧
        String worldLib = args[1];                  // ⟦mps.dll / libmps.so|mps.dll / libmps.so⟧

        Linker linker = Linker.nativeLinker();
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(probeLib), arena);
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(worldLib), arena);

            // ⟦先探测：版本，然后 FFM 能力位（单字节结构体）。|Probe first: version, then the FFM capability bit (one-byte struct).⟧
            MethodHandle abiVersion = linker.downcallHandle(
                    probe.find("abi_version").orElseThrow(), FunctionDescriptor.of(JAVA_INT));
            MethodHandle supportsFfm = linker.downcallHandle(
                    probe.find("abi_supports_ffm").orElseThrow(), FunctionDescriptor.of(BOOL));
            int version = (int) abiVersion.invokeExact();
            boolean ffm = ((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0L) != 0;
            if (version != 5 || !ffm) throw new IllegalStateException("probe: " + version);

            MethodHandle create = linker.downcallHandle(lib.find("world_create").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, VEC3));               // ⟦按值传入的结构体|struct by value in⟧
            MethodHandle builderCreate = linker.downcallHandle(
                    lib.find("rigid_body_builder_create").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, JAVA_INT));
            MethodHandle setTranslation = linker.downcallHandle(
                    lib.find("rigid_body_builder_set_translation").orElseThrow(),
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));           // ⟦按值传入的结构体|struct by value in⟧
            MethodHandle builderBuild = linker.downcallHandle(
                    lib.find("rigid_body_builder_build").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertBody = linker.downcallHandle(
                    lib.find("world_insert_rigid_body").orElseThrow(),
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle sphereBuilder = linker.downcallHandle(
                    lib.find("collider_builder_create_sphere").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, SPHERE));             // ⟦按值传入的结构体|struct by value in⟧
            MethodHandle colliderBuild = linker.downcallHandle(
                    lib.find("collider_builder_build").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertCollider = linker.downcallHandle(
                    lib.find("world_insert_collider_with_parent").orElseThrow(),
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));
            MethodHandle worldStep = linker.downcallHandle(lib.find("world_step").orElseThrow(),
                    FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
            MethodHandle readOut = linker.downcallHandle(
                    lib.find("rigid_body_get_translation_out").orElseThrow(),
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));  // ⟦指针输出|pointer out⟧
            MethodHandle lastCode = linker.downcallHandle(
                    lib.find("last_error_code").orElseThrow(), FunctionDescriptor.of(JAVA_INT));
            MethodHandle worldDestroy = linker.downcallHandle(
                    lib.find("world_destroy").orElseThrow(), FunctionDescriptor.ofVoid(ADDRESS));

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

            MemorySegment builtBody = (MemorySegment) builderBuild.invokeExact(builder);
            long body = (long) insertBody.invokeExact(world, builtBody);
            if (body == 0L) {
                throw new IllegalStateException("insert refused: " + (int) lastCode.invokeExact());
            }

            // ⟦struct Sphere：先是中心，然后是半径，四个 f64 连续排列。|struct Sphere: centre, then radius, four f64 in a row.⟧
            MemorySegment sphere = arena.allocate(SPHERE);
            sphere.set(C_DOUBLE, 0L, 0.0);
            sphere.set(C_DOUBLE, 8L, 0.0);
            sphere.set(C_DOUBLE, 16L, 0.0);
            sphere.set(C_DOUBLE, 24L, 0.5);
            MemorySegment colliderBuilder = (MemorySegment) sphereBuilder.invokeExact(sphere);
            MemorySegment builtCollider = (MemorySegment) colliderBuild.invokeExact(colliderBuilder);
            long collider = (long) insertCollider.invokeExact(world, builtCollider, body);
            if (collider == 0L) throw new IllegalStateException("collider refused");

            for (int step = 0; step < 240; step++) {
                worldStep.invokeExact(world, 1.0 / 60.0);
                if ((int) lastCode.invokeExact() != 0) {
                    throw new IllegalStateException("step " + step + " refused");
                }
            }

            MemorySegment p = arena.allocate(VEC3, 8);
            readOut.invokeExact(world, body, p);
            System.out.printf("y = %.3f m%n", p.get(C_DOUBLE, 8L));

            worldDestroy.invokeExact(world);
        }
    }
}"##;

const FH_MAIN_RUST: &str = r##"// ⟦ffmhost.rs - 通过 C ABI 的同一场景：一个世界、一个动态球体、|ffmhost.rs - the same scene through the C ABI: one world, one dynamic sphere,⟧
// ⟦240 步，一次 y 读取。探测入口和世界入口在此声明；|240 steps, one y read. The probe and the world entries are declared here;⟧
// ⟦两个 cdylib 都已链接，且两个头文件都未包含。|both cdylibs are linked, and neither header is included.⟧
//⟦|⟧
// ⟦rustc ffmhost.rs --edition 2024 -L target/release -l dylib=mps -l dylib=mps_ffm -o ffmhost|rustc ffmhost.rs --edition 2024 -L target/release -l dylib=mps -l dylib=mps_ffm -o ffmhost⟧

#[derive(Clone, Copy)]
#[repr(C)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

#[derive(Clone, Copy)]
#[repr(C)]
struct Sphere {
    center: Vec3,
    radius: f64,
}

// ⟦struct Bool 是一个字节；读取字段，永远不要转换为 bool。|struct Bool is one byte; read the field, never cast it to a bool.⟧
#[derive(Clone, Copy)]
#[repr(C)]
struct Bool {
    _0: u8,
}

#[repr(C)]
struct WorldHandle {
    _opaque: [u8; 0],
}

#[repr(C)]
struct RigidBodyBuilderHandle {
    _opaque: [u8; 0],
}

#[repr(C)]
struct RigidBodyMemHandle {
    _opaque: [u8; 0],
}

#[repr(C)]
struct ColliderBuilderHandle {
    _opaque: [u8; 0],
}

#[repr(C)]
struct ColliderMemHandle {
    _opaque: [u8; 0],
}

unsafe extern "C" {
    // ⟦mps-ffm：探测模块，它没有生成的头文件。|mps-ffm: the probe, which has no generated header.⟧
    fn abi_version() -> u32;
    fn abi_supports_ffm() -> Bool;

    // ⟦mps：世界 ABI，按 rigid_body.h 声明。|mps: the world ABI, declared from rigid_body.h.⟧
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn world_insert_rigid_body(world: *mut WorldHandle,
                               memory_handle: *mut RigidBodyMemHandle) -> u64;
    fn rigid_body_builder_create(status: u32) -> *mut RigidBodyBuilderHandle;
    fn rigid_body_builder_set_translation(builder: *mut RigidBodyBuilderHandle,
                                          translation: Vec3);
    fn rigid_body_builder_build(builder: *mut RigidBodyBuilderHandle)
        -> *mut RigidBodyMemHandle;
    fn collider_builder_create_sphere(sphere: Sphere) -> *mut ColliderBuilderHandle;
    fn collider_builder_build(builder: *mut ColliderBuilderHandle) -> *mut ColliderMemHandle;
    fn world_insert_collider_with_parent(world: *mut WorldHandle,
                                         memory_handle: *mut ColliderMemHandle,
                                         parent: u64) -> u64;
    fn rigid_body_get_translation_out(world: *const WorldHandle, handle: u64,
                                      out_translation: *mut Vec3);
    fn last_error_code() -> u32;
    fn last_error_message() -> *const std::ffi::c_char;
}

fn main() {
    unsafe {
        // ⟦先探测：版本，然后 FFM 能力位。|Probe first: version, then the FFM capability bit.⟧
        if abi_version() != 5 || abi_supports_ffm()._0 == 0 {
            eprintln!("probe refused: abi {}", abi_version());
            std::process::exit(1);
        }

        let world = world_create(Vec3 { x: 0.0, y: -9.81, z: 0.0 });
        if world.is_null() {
            let message = std::ffi::CStr::from_ptr(last_error_message());
            eprintln!("world: {}", message.to_string_lossy());
            std::process::exit(1);
        }

        // ⟦一个动态球体，半径 0.5 m，位于原点上方 10 m。|One dynamic sphere, 0.5 m radius, 10 m above the origin.⟧
        let builder = rigid_body_builder_create(0);              // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧
        rigid_body_builder_set_translation(builder, Vec3 { x: 0.0, y: 10.0, z: 0.0 });
        let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
        if body == 0 {
            let message = std::ffi::CStr::from_ptr(last_error_message());
            eprintln!("insert: {}", message.to_string_lossy());
            world_destroy(world);
            std::process::exit(1);
        }

        // ⟦collider_builder_create_sphere 按值接收 struct Sphere。|collider_builder_create_sphere takes struct Sphere by value.⟧
        let ball = Sphere {
            center: Vec3 { x: 0.0, y: 0.0, z: 0.0 },
            radius: 0.5,
        };
        world_insert_collider_with_parent(
            world,
            collider_builder_build(collider_builder_create_sphere(ball)),
            body,
        );

        for step in 0..240 {
            world_step(world, 1.0 / 60.0);
            if last_error_code() != 0 {
                let message = std::ffi::CStr::from_ptr(last_error_message());
                eprintln!("step {step}: {}", message.to_string_lossy());
                break;
            }
        }

        let mut p = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
        rigid_body_get_translation_out(world, body, &mut p);
        println!("y = {:.3} m", p.y);

        world_destroy(world);
    }
}"##;

const FH_BUILD_C: &str = r##"# ⟦先构建两个 cdylib；探测模块没有头文件需要安装。|The two cdylibs first; the probe has no header to install.⟧
cargo build --release --locked -p mps-ffm -p mps-jni

# ⟦同时链接两者：世界 API 从 libmps 解析，探测入口从 libmps_ffm 解析。|Link both: the world API resolves from libmps, the probe from libmps_ffm.⟧
cc main.c -I crates/mps-core/include -L target/release -lmps -lmps_ffm -o ffmhost
./ffmhost"##;

const FH_BUILD_JNI: &str = r##"# ⟦一个本地文件。MPSNative.java 精确声明本程序调用的方法。|One native file. MPSNative.java declares exactly the methods this program calls.⟧
javac -d out MPSNative.java FfmHostJni.java
java -cp out org.polaris2023.mps.FfmHostJni target/release/libmps.so"##;

const FH_BUILD_FFM: &str = r##"# ⟦完全不需要声明：程序中的布局就是完整的契约。|No declarations at all: the layouts in the program are the whole contract.⟧
# ⟦FFM 还要求运行下行调用的模块启用本地访问。|FFM also wants native access enabled for the module that runs the downcalls.⟧
javac -d out FfmHostFfm.java
java --enable-native-access=ALL-UNNAMED -cp out org.polaris2023.mps.FfmHostFfm \
     target/release/libmps_ffm.so target/release/libmps.so"##;

const FH_BUILD_RUST: &str = r##"# ⟦先构建两个 cdylib；探测模块没有头文件需要安装。|The two cdylibs first; the probe has no header to install.⟧
cargo build --release --locked -p mps-ffm -p mps-jni

# ⟦同时链接两者：世界 ABI 从 libmps 解析，探测入口从 libmps_ffm 解析。|Link both: the world ABI resolves from libmps, the probe from libmps_ffm.⟧
rustc ffmhost.rs --edition 2024 -L target/release -l dylib=mps -l dylib=mps_ffm -o ffmhost
./ffmhost"##;

/// Host integration — calling the same simulation from C, from JNI and through
/// `java.lang.foreign`, with the C ABI as the reference for both Java paths.
///
/// The prose lives in `i18n/locales/*.ftl` (`fh-*`); the code lives in the
/// constants above so the i18n pipeline can never mangle a snippet. Every world
/// C name here is declared by the generated `rigid_body.h` (the `abi_*` probe
/// names are defined in `crates/mps-ffm/src/lib.rs` and have no header), and
/// every Java name is a `MPSNative` entry exported by `crates/mps-jni`.
pub fn FfmHostTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-ffm-host", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("fh-tag") } }
                h1 { class: "page-title", { t!("fh-title") } }
                p { class: "page-desc", { t!("fh-desc") } }
            }
            div { class: "page-index", "T·53" }
        }

            // ── Intro ────────────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("fh-intro") } }
            }

            // ── 1. Two cdylibs, one world ────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("fh-s1-title") } }
                p { class: "p-lead", { t!("fh-s1-p1") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("fh-s1-tab-h1") } }
                            th { { t!("fh-s1-tab-h2") } }
                            th { { t!("fh-s1-tab-h3") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("fh-s1-tab-r1c1") } }
                                td { { t!("fh-s1-tab-r1c2") } }
                                td { { t!("fh-s1-tab-r1c3") } }
                            }
                            tr {
                                td { { t!("fh-s1-tab-r2c1") } }
                                td { { t!("fh-s1-tab-r2c2") } }
                                td { { t!("fh-s1-tab-r2c3") } }
                            }
                            tr {
                                td { { t!("fh-s1-tab-r3c1") } }
                                td { { t!("fh-s1-tab-r3c2") } }
                                td { { t!("fh-s1-tab-r3c3") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("fh-s1-cap") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(FH_LOAD_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(FH_LOAD_JNI) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(FH_LOAD_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(FH_LOAD_RUST) } } }
                }
                p { class: "p-muted", { t!("fh-s1-p2") } }
            }

            // ── 2. The version probe ─────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("fh-s2-title") } }
                p { class: "p-lead", { t!("fh-s2-p1") } }
                p { class: "p-muted", { t!("fh-s2-cap") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(FH_PROBE_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(FH_PROBE_JNI) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(FH_PROBE_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(FH_PROBE_RUST) } } }
                }
                p { class: "p-muted", { t!("fh-s2-p2") } }
                p { class: "p-muted", { t!("fh-s2-p3") } }
            }

            // ── 3. Handles, structs, output parameters ───────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("fh-s3-title") } }
                p { class: "p-lead", { t!("fh-s3-p1") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("fh-s3-tab-h1") } }
                            th { { t!("fh-s3-tab-h2") } }
                            th { { t!("fh-s3-tab-h3") } }
                            th { { t!("fh-s3-tab-h4") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("fh-s3-tab-r1c1") } }
                                td { { t!("fh-s3-tab-r1c2") } }
                                td { { t!("fh-s3-tab-r1c3") } }
                                td { { t!("fh-s3-tab-r1c4") } }
                            }
                            tr {
                                td { { t!("fh-s3-tab-r2c1") } }
                                td { { t!("fh-s3-tab-r2c2") } }
                                td { { t!("fh-s3-tab-r2c3") } }
                                td { { t!("fh-s3-tab-r2c4") } }
                            }
                            tr {
                                td { { t!("fh-s3-tab-r3c1") } }
                                td { { t!("fh-s3-tab-r3c2") } }
                                td { { t!("fh-s3-tab-r3c3") } }
                                td { { t!("fh-s3-tab-r3c4") } }
                            }
                            tr {
                                td { { t!("fh-s3-tab-r4c1") } }
                                td { { t!("fh-s3-tab-r4c2") } }
                                td { { t!("fh-s3-tab-r4c3") } }
                                td { { t!("fh-s3-tab-r4c4") } }
                            }
                            tr {
                                td { { t!("fh-s3-tab-r5c1") } }
                                td { { t!("fh-s3-tab-r5c2") } }
                                td { { t!("fh-s3-tab-r5c3") } }
                                td { { t!("fh-s3-tab-r5c4") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("fh-s3-cap") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(FH_HANDLE_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(FH_HANDLE_JNI) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(FH_HANDLE_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(FH_HANDLE_RUST) } } }
                }
                p { class: "p-muted", { t!("fh-s3-p2") } }
            }

            // ── 4. By value in, by reference out ─────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("fh-s4-title") } }
                p { class: "p-lead", { t!("fh-s4-p1") } }
                p { class: "p-muted", { t!("fh-s4-cap") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(FH_VALUE_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(FH_VALUE_JNI) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(FH_VALUE_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(FH_VALUE_RUST) } } }
                }
                p { class: "p-muted", { t!("fh-s4-p2") } }
                p { class: "p-muted", { t!("fh-s4-p3") } }
            }

            // ── 5. The error slot ────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("fh-s5-title") } }
                p { class: "p-lead", { t!("fh-s5-p1") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("fh-s5-tab-h1") } }
                            th { { t!("fh-s5-tab-h2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("fh-s5-tab-r1c1") } }
                                td { { t!("fh-s5-tab-r1c2") } }
                            }
                            tr {
                                td { { t!("fh-s5-tab-r2c1") } }
                                td { { t!("fh-s5-tab-r2c2") } }
                            }
                            tr {
                                td { { t!("fh-s5-tab-r3c1") } }
                                td { { t!("fh-s5-tab-r3c2") } }
                            }
                            tr {
                                td { { t!("fh-s5-tab-r4c1") } }
                                td { { t!("fh-s5-tab-r4c2") } }
                            }
                            tr {
                                td { { t!("fh-s5-tab-r5c1") } }
                                td { { t!("fh-s5-tab-r5c2") } }
                            }
                            tr {
                                td { { t!("fh-s5-tab-r6c1") } }
                                td { { t!("fh-s5-tab-r6c2") } }
                            }
                            tr {
                                td { { t!("fh-s5-tab-r7c1") } }
                                td { { t!("fh-s5-tab-r7c2") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("fh-s5-cap") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(FH_SLOT_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(FH_SLOT_JNI) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(FH_SLOT_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(FH_SLOT_RUST) } } }
                }
                p { class: "p-muted", { t!("fh-s5-p2") } }
            }

            // ── 6. Same scene, two hosts ─────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("fh-s6-title") } }
                p { class: "p-lead", { t!("fh-s6-p1") } }
                p { class: "p-muted", { t!("fh-s6-cap") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(FH_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(FH_MAIN_JNI) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(FH_MAIN_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(FH_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("fh-s6-p2") } }
                p { class: "p-muted", { t!("fh-s6-cap2") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(FH_BUILD_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(FH_BUILD_JNI) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(FH_BUILD_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(FH_BUILD_RUST) } } }
                }
                p { class: "p-muted", { t!("fh-s6-p3") } }
            }

        }
    }
}
