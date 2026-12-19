use dioxus::prelude::*;
use dioxus_i18n::t;

// Code lives in module constants, never in an `rsx!` literal: a literal is parsed
// as a format string, so a brace in C or Java would start an interpolation.
// Interpolating the constant as an expression renders the text verbatim.

const FH_LOAD_C: &str = r##"/* C has no load step: the linker records both cdylibs as dependencies. The
   world API comes from the generated header; the probe has no generated
   header, because mps-ffm is a Rust-only cdylib, so the host writes the three
   prototypes itself. */
#include <stdint.h>
#include "rigid_body.h"

extern uint32_t abi_version(void);
extern struct Bool abi_supports_ffm(void);
extern struct Bool abi_supports_jni(void);

/* cc main.c -I include -L target/release -lmps -lmps_ffm -o ffmhost */"##;

const FH_LOAD_JNI: &str = r##"// A JNI host loads one file: the world library is the one whose export table
// carries Java_org_polaris2023_mps_MPSNative_*. The probe's answers are already
// methods on that same class, forwarded to mps-ffm in-process, so nothing else
// has to be loaded.
System.load(worldLib);            // libmps.so / mps.dll / libmps.dylib

int version = abiVersion();       // Java_org_polaris2023_mps_MPSNative_abiVersion"##;

const FH_LOAD_FFM: &str = r##"// FFM has no binding and no load-time symbol table: it looks names up at run
// time, so the host decides which file to ask.
Linker linker = Linker.nativeLinker();
Arena arena = Arena.ofConfined();
SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(probeLib), arena);  // mps_ffm
SymbolLookup world = SymbolLookup.libraryLookup(Path.of(worldLib), arena);  // libmps

// The other spelling, when the JVM already loaded the files with System.load:
// loaderLookup() searches every library the JVM has loaded, no path needed.
SymbolLookup loaded = SymbolLookup.loaderLookup();
MemorySegment setGravity = loaded.find("world_set_gravity").orElseThrow();"##;

const FH_LOAD_RUST: &str = r##"// No run-time load step: rustc hands both cdylibs to the linker, which records
// them as dependencies, exactly as cc does. The world entries resolve from
// libmps; the probe entries have no generated header, because mps-ffm is a
// Rust-only cdylib, so the host declares their prototypes itself.
//
// rustc ffmhost.rs --edition 2024 -L target/release -l dylib=mps -l dylib=mps_ffm -o ffmhost

// struct Bool is one byte; the probe answers are read through this field.
#[repr(C)]
struct Bool {
    _0: u8,
}

unsafe extern "C" {
    fn abi_version() -> u32;
    fn abi_supports_ffm() -> Bool;
    fn abi_supports_jni() -> Bool;
}"##;

const FH_PROBE_C: &str = r##"/* abi_version is uint32_t; the two capability answers are one-byte struct
   Bool values, so they are read through their field, never cast to int. */
uint32_t version = abi_version();
if (version != 5) {                       /* ABI_VERSION is 5 in this release */
    fprintf(stderr, "ABI %u, expected 5\n", version);
    return 1;                             /* a mismatch stops a host, it is not a warning */
}
if (abi_supports_ffm()._0 != 0 && abi_supports_jni()._0 == 0) {
    /* This is the probe: a plain extern "C" surface, no Java_* symbol. */
    printf("probe ok, abi %u\n", version);
}"##;

const FH_PROBE_JNI: &str = r##"// The three Java methods forward to the constants mps-ffm defines, invoked
// in-process by crates/mps-jni/src/abi/diagnostics.rs. Read them as the probe's
// statement about the FFM surface and about the Java_* surface, not as a fresh
// detection run inside the library that answered.
int version  = abiVersion();
boolean ffm  = abiSupportsFfm();   // abi_supports_ffm(): the C surface is extern "C"
boolean jni  = abiSupportsJni();   // abi_supports_jni(): the probe defines no Java_* symbol
if (version != 5) throw new IllegalStateException("ABI " + version);"##;

const FH_PROBE_FFM: &str = r##"// struct Bool is one byte, so a probe call returns a group layout: the downcall
// handle takes a SegmentAllocator as its first argument and returns the segment
// that holds the byte.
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

const FH_PROBE_RUST: &str = r##"// abi_version is u32; the two capability answers are one-byte structs, so they
// are read through their field, never cast to an integer.
let version = unsafe { abi_version() };
if version != 5 {                       // ABI_VERSION is 5 in this release
    eprintln!("ABI {version}, expected 5");
    std::process::exit(1);              // a mismatch stops a host, it is not a warning
}
if unsafe { abi_supports_ffm()._0 != 0 && abi_supports_jni()._0 == 0 } {
    // This is the probe: a plain extern "C" surface, no Java_* symbol.
    println!("probe ok, abi {version}");
}"##;

const FH_HANDLE_C: &str = r##"/* A handle is a value, not a pointer: world_insert_rigid_body returns a
   uint64_t and 0 is what a refused insert returns, because 0 is never minted. */
RigidBodyHandleRaw body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
if (body == 0) {
    fprintf(stderr, "insert: %s\n", last_error_message());
}"##;

const FH_HANDLE_JNI: &str = r##"// Java receives a jlong, and the JNI layer translates failure to -1 so that 0
// stays a valid handle (crates/mps-jni/src/prelude.rs, handle_or_fail).
long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
if (body == -1L) throw new IllegalStateException("insert: " + abiLastErrorCode());"##;

const FH_HANDLE_FFM: &str = r##"// FFM sees the C return type, not the Java convention: uint64_t, 0 on failure.
MethodHandle insert = linker.downcallHandle(world.find("world_insert_rigid_body").orElseThrow(),
        FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
long body = (long) insert.invokeExact(worldSegment, builtBody);
if (body == 0L) throw new IllegalStateException("insert refused");"##;

const FH_HANDLE_RUST: &str = r##"// A handle is a value, not a pointer: world_insert_rigid_body returns u64 and 0
// is what a refused insert returns, because 0 is never minted.
let body = unsafe { world_insert_rigid_body(world, rigid_body_builder_build(builder)) };
if body == 0 {
    let message = unsafe { std::ffi::CStr::from_ptr(last_error_message()) };
    eprintln!("insert: {}", message.to_string_lossy());
}"##;

const FH_VALUE_C: &str = r##"/* rigid_body.h passes struct Vec3 by value on the way in and writes results
   through a pointer on the way out. */
struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });

struct Vec3 p;
rigid_body_get_translation_out(world, body, &p);   /* by reference */
printf("y = %.3f m\n", p.y);"##;

const FH_VALUE_JNI: &str = r##"// JNI has no struct parameter at all: worldCreate takes three doubles, and the
// out form takes the address of a 24-byte buffer as a long.
MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
long world = worldCreate(0.0, -9.81, 0.0);

try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(VEC3, 8);      // 24 bytes, f64 alignment
    rigidBodyGetTranslationOut(world, body, p.address());
    System.out.printf("y = %.3f m%n", p.get(JAVA_DOUBLE, 8L));
}"##;

const FH_VALUE_FFM: &str = r##"// One entry, three layout decisions.
MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);

// (1) struct by value in: the group layout is the parameter type, the segment is
//     the value the linker copies.
MethodHandle create = linker.downcallHandle(world.find("world_create").orElseThrow(),
        FunctionDescriptor.of(ADDRESS, VEC3));
MemorySegment gravity = arena.allocate(VEC3);
gravity.set(C_DOUBLE, 0L, 0.0);
gravity.set(C_DOUBLE, 8L, -9.81);
gravity.set(C_DOUBLE, 16L, 0.0);
MemorySegment worldSegment = (MemorySegment) create.invokeExact(gravity);

// (2) struct by value out: the group layout is the return type, so the handle
//     takes a SegmentAllocator first and hands back the struct's segment.
MethodHandle readByValue = linker.downcallHandle(
        world.find("rigid_body_get_translation").orElseThrow(),
        FunctionDescriptor.of(VEC3, ADDRESS, JAVA_LONG));
MemorySegment byValue = (MemorySegment) readByValue.invokeExact(arena, worldSegment, body);
double yByValue = byValue.get(C_DOUBLE, 8L);

// (3) struct by reference out: the pointer is ADDRESS, and the segment you pass
//     is the memory it writes.
MethodHandle readByPointer = linker.downcallHandle(
        world.find("rigid_body_get_translation_out").orElseThrow(),
        FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));
MemorySegment out = arena.allocate(VEC3, 8);
readByPointer.invokeExact(worldSegment, body, out);
double yByPointer = out.get(C_DOUBLE, 8L);"##;

const FH_VALUE_RUST: &str = r##"// rigid_body.h passes struct Vec3 by value on the way in and writes results
// through a pointer on the way out; #[repr(C)] is the whole contract.
#[repr(C)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

let world = unsafe { world_create(Vec3 { x: 0.0, y: -9.81, z: 0.0 }) };

let mut p = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
unsafe { rigid_body_get_translation_out(world, body, &mut p) };   // by reference
println!("y = {:.3} m", p.y);"##;

const FH_SLOT_C: &str = r##"/* world_step returns void: a rejected dt is visible only in the error slot, and
   that slot is thread-local to this cdylib. */
world_step(world, 0.0);                           /* outside (0, 1]: refused */
if (last_error_code() != ERR_OK) {
    fprintf(stderr, "%s: %s\n",
            error_code_name(last_error_code()),   /* static name */
            last_error_message());                /* borrowed, next call invalidates */
}
last_error_clear();                               /* start the batch from a known slot */"##;

const FH_SLOT_JNI: &str = r##"// Two channels, not one: -1 says "handle-returning call refused", while the code
// in abiLastErrorCode() says why. worldStep is void, so only the slot can speak.
worldStep(world, 0.0);
int code = abiLastErrorCode();
if (code != 0) throw new IllegalStateException(code + " " + abiLastErrorMessage());
abiClearLastError();"##;

const FH_SLOT_FFM: &str = r##"// The slot accessors come from the same lookup as the call that failed: the
// slot is per cdylib, so reading it through the probe cannot see this error.
MethodHandle lastCode = linker.downcallHandle(world.find("last_error_code").orElseThrow(),
        FunctionDescriptor.of(JAVA_INT));
MethodHandle lastMessage = linker.downcallHandle(world.find("last_error_message").orElseThrow(),
        FunctionDescriptor.of(ADDRESS));
MethodHandle lastClear = linker.downcallHandle(world.find("last_error_clear").orElseThrow(),
        FunctionDescriptor.ofVoid());

worldStep.invokeExact(worldSegment, 0.0);         // refused: dt must be in (0, 1]
int err = (int) lastCode.invokeExact();
if (err != 0) {
    MemorySegment text = ((MemorySegment) lastMessage.invokeExact()).reinterpret(Long.MAX_VALUE);
    System.out.println(err + " " + text.getString(0));
}
lastClear.invokeExact();"##;

const FH_SLOT_RUST: &str = r##"// world_step returns nothing: a rejected dt is visible only in the error slot,
// and that slot is thread-local to this cdylib.
unsafe { world_step(world, 0.0) };                    // outside (0, 1]: refused
let code = unsafe { last_error_code() };
if code != 0 {
    let name = unsafe { std::ffi::CStr::from_ptr(error_code_name(code)) };
    let message = unsafe { std::ffi::CStr::from_ptr(last_error_message()) };
    eprintln!("{}: {}", name.to_string_lossy(), message.to_string_lossy());
}
unsafe { last_error_clear() };                        // start the batch from a known slot"##;

const FH_MAIN_C: &str = r##"#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

/* The probe is a separate cdylib and exports no header: three hand-written
   prototypes are the whole contract. */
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

    /* One dynamic sphere, 0.5 m radius, 10 m above the origin. */
    struct RigidBodyBuilderHandle *builder =
        rigid_body_builder_create(0 /* BodyStatus_Dynamic */);
    rigid_body_builder_set_translation(builder, (struct Vec3){ 0.0, 10.0, 0.0 });
    RigidBodyHandleRaw body =
        world_insert_rigid_body(world, rigid_body_builder_build(builder));
    if (body == 0) {
        fprintf(stderr, "insert: %s\n", last_error_message());
        world_destroy(world);
        return 1;
    }

    /* collider_builder_create_sphere takes struct Sphere by value. */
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

/** The same scene through the JNI surface. */
public final class FfmHostJni {
    public static void main(String[] args) {
        System.load(args[0]);                       // libmps / mps.dll / libmps.dylib

        if (abiVersion() != 5) throw new IllegalStateException("ABI " + abiVersion());
        if (!abiSupportsFfm()) throw new IllegalStateException("no FFM surface");

        long world = worldCreate(0.0, -9.81, 0.0);
        if (world == 0L) throw new IllegalStateException("world: " + abiLastErrorMessage());

        long builder = rigidBodyBuilderCreate(0);   // 0 = BodyStatus_Dynamic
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
            MemorySegment p = arena.allocate(24, 8);   // struct Vec3, f64 alignment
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

/** The same scene with no binding layer: every entry by its C symbol name. */
public final class FfmHostFfm {
    static final MemoryLayout VEC3   = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout SPHERE = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout BOOL   = MemoryLayout.structLayout(JAVA_BYTE);

    public static void main(String[] args) {
        String probeLib = args[0];                  // mps_ffm.dll / libmps_ffm.so
        String worldLib = args[1];                  // mps.dll / libmps.so

        Linker linker = Linker.nativeLinker();
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(probeLib), arena);
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(worldLib), arena);

            // Probe first: version, then the FFM capability bit (one-byte struct).
            MethodHandle abiVersion = linker.downcallHandle(
                    probe.find("abi_version").orElseThrow(), FunctionDescriptor.of(JAVA_INT));
            MethodHandle supportsFfm = linker.downcallHandle(
                    probe.find("abi_supports_ffm").orElseThrow(), FunctionDescriptor.of(BOOL));
            int version = (int) abiVersion.invokeExact();
            boolean ffm = ((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0L) != 0;
            if (version != 5 || !ffm) throw new IllegalStateException("probe: " + version);

            MethodHandle create = linker.downcallHandle(lib.find("world_create").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, VEC3));               // struct by value in
            MethodHandle builderCreate = linker.downcallHandle(
                    lib.find("rigid_body_builder_create").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, JAVA_INT));
            MethodHandle setTranslation = linker.downcallHandle(
                    lib.find("rigid_body_builder_set_translation").orElseThrow(),
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));           // struct by value in
            MethodHandle builderBuild = linker.downcallHandle(
                    lib.find("rigid_body_builder_build").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertBody = linker.downcallHandle(
                    lib.find("world_insert_rigid_body").orElseThrow(),
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle sphereBuilder = linker.downcallHandle(
                    lib.find("collider_builder_create_sphere").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, SPHERE));             // struct by value in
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
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));  // pointer out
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

            // struct Sphere: centre, then radius, four f64 in a row.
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

const FH_MAIN_RUST: &str = r##"// ffmhost.rs - the same scene through the C ABI: one world, one dynamic sphere,
// 240 steps, one y read. The probe and the world entries are declared here;
// both cdylibs are linked, and neither header is included.
//
// rustc ffmhost.rs --edition 2024 -L target/release -l dylib=mps -l dylib=mps_ffm -o ffmhost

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

// struct Bool is one byte; read the field, never cast it to a bool.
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
    // mps-ffm: the probe, which has no generated header.
    fn abi_version() -> u32;
    fn abi_supports_ffm() -> Bool;

    // mps: the world ABI, declared from rigid_body.h.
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
        // Probe first: version, then the FFM capability bit.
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

        // One dynamic sphere, 0.5 m radius, 10 m above the origin.
        let builder = rigid_body_builder_create(0);              // BodyStatus_Dynamic
        rigid_body_builder_set_translation(builder, Vec3 { x: 0.0, y: 10.0, z: 0.0 });
        let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
        if body == 0 {
            let message = std::ffi::CStr::from_ptr(last_error_message());
            eprintln!("insert: {}", message.to_string_lossy());
            world_destroy(world);
            std::process::exit(1);
        }

        // collider_builder_create_sphere takes struct Sphere by value.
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

const FH_BUILD_C: &str = r##"# The two cdylibs first; the probe has no header to install.
cargo build --release --locked -p mps-ffm -p mps-jni

# Link both: the world API resolves from libmps, the probe from libmps_ffm.
cc main.c -I crates/mps-core/include -L target/release -lmps -lmps_ffm -o ffmhost
./ffmhost"##;

const FH_BUILD_JNI: &str = r##"# One native file. MPSNative.java declares exactly the methods this program calls.
javac -d out MPSNative.java FfmHostJni.java
java -cp out org.polaris2023.mps.FfmHostJni target/release/libmps.so"##;

const FH_BUILD_FFM: &str = r##"# No declarations at all: the layouts in the program are the whole contract.
# FFM also wants native access enabled for the module that runs the downcalls.
javac -d out FfmHostFfm.java
java --enable-native-access=ALL-UNNAMED -cp out org.polaris2023.mps.FfmHostFfm \
     target/release/libmps_ffm.so target/release/libmps.so"##;

const FH_BUILD_RUST: &str = r##"# The two cdylibs first; the probe has no header to install.
cargo build --release --locked -p mps-ffm -p mps-jni

# Link both: the world ABI resolves from libmps, the probe from libmps_ffm.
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
                    pre { "data-lang": "c", code { { FH_LOAD_C } } }
                    pre { "data-lang": "jni", code { { FH_LOAD_JNI } } }
                    pre { "data-lang": "ffm", code { { FH_LOAD_FFM } } }
                    pre { "data-lang": "rust", code { { FH_LOAD_RUST } } }
                }
                p { class: "p-muted", { t!("fh-s1-p2") } }
            }

            // ── 2. The version probe ─────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("fh-s2-title") } }
                p { class: "p-lead", { t!("fh-s2-p1") } }
                p { class: "p-muted", { t!("fh-s2-cap") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { FH_PROBE_C } } }
                    pre { "data-lang": "jni", code { { FH_PROBE_JNI } } }
                    pre { "data-lang": "ffm", code { { FH_PROBE_FFM } } }
                    pre { "data-lang": "rust", code { { FH_PROBE_RUST } } }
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
                    pre { "data-lang": "c", code { { FH_HANDLE_C } } }
                    pre { "data-lang": "jni", code { { FH_HANDLE_JNI } } }
                    pre { "data-lang": "ffm", code { { FH_HANDLE_FFM } } }
                    pre { "data-lang": "rust", code { { FH_HANDLE_RUST } } }
                }
                p { class: "p-muted", { t!("fh-s3-p2") } }
            }

            // ── 4. By value in, by reference out ─────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("fh-s4-title") } }
                p { class: "p-lead", { t!("fh-s4-p1") } }
                p { class: "p-muted", { t!("fh-s4-cap") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { FH_VALUE_C } } }
                    pre { "data-lang": "jni", code { { FH_VALUE_JNI } } }
                    pre { "data-lang": "ffm", code { { FH_VALUE_FFM } } }
                    pre { "data-lang": "rust", code { { FH_VALUE_RUST } } }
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
                    pre { "data-lang": "c", code { { FH_SLOT_C } } }
                    pre { "data-lang": "jni", code { { FH_SLOT_JNI } } }
                    pre { "data-lang": "ffm", code { { FH_SLOT_FFM } } }
                    pre { "data-lang": "rust", code { { FH_SLOT_RUST } } }
                }
                p { class: "p-muted", { t!("fh-s5-p2") } }
            }

            // ── 6. Same scene, two hosts ─────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("fh-s6-title") } }
                p { class: "p-lead", { t!("fh-s6-p1") } }
                p { class: "p-muted", { t!("fh-s6-cap") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { FH_MAIN_C } } }
                    pre { "data-lang": "jni", code { { FH_MAIN_JNI } } }
                    pre { "data-lang": "ffm", code { { FH_MAIN_FFM } } }
                    pre { "data-lang": "rust", code { { FH_MAIN_RUST } } }
                }
                p { class: "p-muted", { t!("fh-s6-p2") } }
                p { class: "p-muted", { t!("fh-s6-cap2") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { FH_BUILD_C } } }
                    pre { "data-lang": "jni", code { { FH_BUILD_JNI } } }
                    pre { "data-lang": "ffm", code { { FH_BUILD_FFM } } }
                    pre { "data-lang": "rust", code { { FH_BUILD_RUST } } }
                }
                p { class: "p-muted", { t!("fh-s6-p3") } }
            }

        }
    }
}
