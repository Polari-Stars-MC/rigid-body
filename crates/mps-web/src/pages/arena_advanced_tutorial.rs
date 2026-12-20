use dioxus::prelude::*;
use dioxus_i18n::t;

const EX_S1_C2: &str = r##"public static native long worldGetArenaSegmentCount(long world);
public static native long worldGetArenaSegmentAddress(long world, int index);
public static native long worldGetArenaSegmentSize(long world, int index);          // ⟦<= MPS_CORE_ARENA_SEGMENT_BYTES|<= MPS_CORE_ARENA_SEGMENT_BYTES⟧
public static native long worldGetArenaSegmentLogicalStart(long world, int index);
public static native long worldGetArenaSegmentBodyBase(long world, int index);      // ⟦其中的第一个刚体槽|first body slot in it⟧
public static native long worldGetArenaSegmentBodyCapacity(long world, int index);
public static native long worldGetArenaSegmentHandleBase(long world, int index);
public static native long worldGetArenaSegmentHandleCapacity(long world, int index);

long count = worldGetArenaSegmentCount(world);
MemorySegment[] segments = new MemorySegment[(int) count];
long[] logicalStart = new long[(int) count];
for (int i = 0; i < count; i++) {
    segments[i] = MemorySegment.ofAddress(worldGetArenaSegmentAddress(world, i))
            .reinterpret(worldGetArenaSegmentSize(world, i));
    logicalStart[i] = worldGetArenaSegmentLogicalStart(world, i);   // ⟦它在布局中的位置|where it sits in the layout⟧
}"##;

const EX_S1_C2_C: &str = r##"/* ⟦这些 Java 名称是 world_get_shared_arena_segment_* 的简写形式，|The Java names are the short form of the world_get_shared_arena_segment_*⟧
   ⟦对应下面调用的 C 入口。|C entries called below.⟧ */
#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) {
        fprintf(stderr, "world: %s\n", last_error_message());
        return 1;
    }

    uint64_t arena_address = 0, arena_size = 0;
    if (world_create_shared_arena(world, 1024, 1024, 256, 64,
                                  &arena_address, &arena_size)._0 == 0) {
        fprintf(stderr, "arena: %s\n", last_error_message());
        world_destroy(world);
        return 1;
    }
    printf("arena 0x%llx, %llu bytes\n",
           (unsigned long long) arena_address, (unsigned long long) arena_size);

    uint32_t count = world_get_shared_arena_segment_count(world);
    for (uint32_t i = 0; i < count; i++) {
        uint64_t segment_address = world_get_shared_arena_segment_address(world, i);
        uint64_t segment_size = world_get_shared_arena_segment_size(world, i);
        uint64_t logical_start = world_get_shared_arena_segment_logical_start(world, i);
        uint32_t body_base = world_get_shared_arena_segment_body_base(world, i);
        uint32_t body_capacity = world_get_shared_arena_segment_body_capacity(world, i);
        uint32_t handle_base = world_get_shared_arena_segment_handle_base(world, i);
        uint32_t handle_capacity = world_get_shared_arena_segment_handle_capacity(world, i);

        /* ⟦每个段一次映射；逻辑布局仍以头文件为准。|One mapping per segment; the logical layout stays the header's.⟧ */
        printf("segment %u: 0x%llx + %llu at logical %llu, bodies %u+%u, handles %u+%u\n",
               i,
               (unsigned long long) segment_address,
               (unsigned long long) segment_size,
               (unsigned long long) logical_start,
               body_base, body_capacity, handle_base, handle_capacity);
    }

    world_destroy(world);
    return 0;
}"##;

const EX_S1_C2_FFM: &str = r##"package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

/** ⟦通过 Linker 和 SymbolLookup 的同一分段遍历：没有 JNI 声明。|The same segment walk through Linker and SymbolLookup: no JNI declarations.⟧ */
public final class ArenaAdvancedFfm {
    static final MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);

    public static void main(String[] args) throws Throwable {
        Linker linker = Linker.nativeLinker();
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(args[0]), arena);
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[1]), arena);

            MethodHandle supportsFfm = linker.downcallHandle(
                    probe.find("abi_supports_ffm").orElseThrow(), FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0L) == 0) {
                throw new IllegalStateException("cdylib reports no FFM surface");
            }

            MethodHandle create = linker.downcallHandle(lib.find("world_create").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle createArena = linker.downcallHandle(
                    lib.find("world_create_shared_arena").orElseThrow(),
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, JAVA_INT, JAVA_INT,
                            ADDRESS, ADDRESS));                      // ⟦按值返回 struct Bool|struct Bool by value out⟧
            MethodHandle segCount = linker.downcallHandle(
                    lib.find("world_get_shared_arena_segment_count").orElseThrow(),
                    FunctionDescriptor.of(JAVA_INT, ADDRESS));      // ⟦uint32_t|uint32_t⟧
            MethodHandle segAddress = linker.downcallHandle(
                    lib.find("world_get_shared_arena_segment_address").orElseThrow(),
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, JAVA_INT));   // ⟦uint64_t|uint64_t⟧
            MethodHandle segSize = linker.downcallHandle(
                    lib.find("world_get_shared_arena_segment_size").orElseThrow(),
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, JAVA_INT));
            MethodHandle segLogicalStart = linker.downcallHandle(
                    lib.find("world_get_shared_arena_segment_logical_start").orElseThrow(),
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, JAVA_INT));
            MethodHandle segBodyBase = linker.downcallHandle(
                    lib.find("world_get_shared_arena_segment_body_base").orElseThrow(),
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));    // ⟦uint32_t|uint32_t⟧
            MethodHandle segBodyCapacity = linker.downcallHandle(
                    lib.find("world_get_shared_arena_segment_body_capacity").orElseThrow(),
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));
            MethodHandle segHandleBase = linker.downcallHandle(
                    lib.find("world_get_shared_arena_segment_handle_base").orElseThrow(),
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));
            MethodHandle segHandleCapacity = linker.downcallHandle(
                    lib.find("world_get_shared_arena_segment_handle_capacity").orElseThrow(),
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));
            MethodHandle destroy = linker.downcallHandle(lib.find("world_destroy").orElseThrow(),
                    FunctionDescriptor.ofVoid(ADDRESS));

            MemorySegment gravity = arena.allocate(VEC3);
            gravity.set(C_DOUBLE, 0L, 0.0);
            gravity.set(C_DOUBLE, 8L, -9.81);
            gravity.set(C_DOUBLE, 16L, 0.0);
            MemorySegment world = (MemorySegment) create.invokeExact(gravity);
            if (world.address() == 0L) throw new IllegalStateException("world_create refused");

            MemorySegment outAddress = arena.allocate(JAVA_LONG);
            MemorySegment outSize = arena.allocate(JAVA_LONG);
            MemorySegment created = (MemorySegment) createArena.invokeExact(
                    arena, world, 1024, 1024, 256, 64, outAddress, outSize);
            if (created.get(JAVA_BYTE, 0L) == 0) {
                throw new IllegalStateException("world_create_shared_arena refused");
            }
            System.out.printf("arena 0x%x, %d bytes%n",
                    outAddress.get(JAVA_LONG, 0L), outSize.get(JAVA_LONG, 0L));

            int count = (int) segCount.invokeExact(world);
            for (int i = 0; i < count; i++) {
                long address = (long) segAddress.invokeExact(world, i);
                long size = (long) segSize.invokeExact(world, i);
                long logicalStart = (long) segLogicalStart.invokeExact(world, i);
                int bodyBase = (int) segBodyBase.invokeExact(world, i);
                int bodyCapacity = (int) segBodyCapacity.invokeExact(world, i);
                int handleBase = (int) segHandleBase.invokeExact(world, i);
                int handleCapacity = (int) segHandleCapacity.invokeExact(world, i);

                // ⟦每个段一次映射：各地址并不连续。|One mapping per segment: the addresses are not contiguous.⟧
                MemorySegment segment = MemorySegment.ofAddress(address).reinterpret(size);
                System.out.printf(
                        "segment %d: 0x%x + %d at logical %d, bodies %d+%d, handles %d+%d%n",
                        i, segment.address(), size, logicalStart,
                        bodyBase, bodyCapacity, handleBase, handleCapacity);
            }

            destroy.invokeExact(world);
        }
    }
}"##;

const EX_S2_C11: &str = r##"public static native int modesEnabled();          // ⟦位掩码：1 << modeId，0 = 仅经典 FFI|bitmask: 1 << modeId, 0 = classic FFI only⟧
public static native boolean modeAvailable(int mode);
public static native int modeContractVersion(int mode);   // ⟦模式不可用时为 0|0 when the mode is unavailable⟧

int ARENA  = 1;
int UNSAFE = 2;

int modes = modesEnabled();
if ((modes & (1 << ARENA)) != 0 && modeContractVersion(ARENA) == 1) {
    // ⟦驱动共享内存 arena：每帧一次调用，所有值来自缓冲区。|Drive the shared-memory arena: one call per frame, all values from the buffer.⟧
} else if ((modes & (1 << UNSAFE)) != 0) {
    // ⟦同一个 arena，通过 sun.misc.Unsafe 读取（JDK 8 / Android）。|Same arena, read through sun.misc.Unsafe (JDK 8 / Android).⟧
} else {
    // ⟦经典 FFI 回读。始终正确，但最慢。|Classic FFI read-back. Always correct, and slowest.⟧
}"##;

const EX_S1_C2_RUST: &str = r##"// ⟦从 Rust 宿主实现的同一分段遍历：八个访问器按头文件声明它们的|The same segment walk from a Rust host: the eight accessors are declared the⟧
// ⟦方式声明，且每个段始终保持为调用方拥有的内存。|way the header declares them, and every segment stays caller-owned memory.⟧
use std::ffi::{c_char, CStr};

#[repr(C)]
#[derive(Clone, Copy)]
struct Vec3 { x: f64, y: f64, z: f64 }

// ⟦struct Bool 在 C 侧是一个字节；绝不是 Rust bool。|struct Bool is one byte on the C side; never a Rust bool.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Bool { _0: u8 }

#[repr(C)]
struct WorldHandle { _private: [u8; 0] }

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_create_shared_arena(
        world: *mut WorldHandle,
        max_bodies: u32,
        max_colliders: u32,
        max_events: u32,
        max_commands: u32,
        out_address: *mut u64,
        out_size: *mut u64,
    ) -> Bool;
    fn world_get_shared_arena_segment_count(world: *const WorldHandle) -> u32;
    fn world_get_shared_arena_segment_address(world: *const WorldHandle, index: u32) -> u64;
    fn world_get_shared_arena_segment_size(world: *const WorldHandle, index: u32) -> u64;
    fn world_get_shared_arena_segment_logical_start(world: *const WorldHandle, index: u32) -> u64;
    fn world_get_shared_arena_segment_body_base(world: *const WorldHandle, index: u32) -> u32;
    fn world_get_shared_arena_segment_body_capacity(world: *const WorldHandle, index: u32) -> u32;
    fn world_get_shared_arena_segment_handle_base(world: *const WorldHandle, index: u32) -> u32;
    fn world_get_shared_arena_segment_handle_capacity(world: *const WorldHandle, index: u32) -> u32;
    fn last_error_message() -> *const c_char;
}

fn main() {
    unsafe {
        let world = world_create(Vec3 { x: 0.0, y: -9.81, z: 0.0 });
        if world.is_null() {
            eprintln!("world: {}", last_message());
            return;
        }

        let (mut address, mut size) = (0u64, 0u64);
        if world_create_shared_arena(world, 1024, 1024, 256, 64, &mut address, &mut size)._0 == 0 {
            eprintln!("arena: {}", last_message());
            world_destroy(world);
            return;
        }
        println!("arena {address:#x}, {size} bytes");

        for index in 0..world_get_shared_arena_segment_count(world) {
            let segment_address = world_get_shared_arena_segment_address(world, index);
            let segment_size = world_get_shared_arena_segment_size(world, index);
            let logical_start = world_get_shared_arena_segment_logical_start(world, index);
            let body_base = world_get_shared_arena_segment_body_base(world, index);
            let body_capacity = world_get_shared_arena_segment_body_capacity(world, index);
            let handle_base = world_get_shared_arena_segment_handle_base(world, index);
            let handle_capacity = world_get_shared_arena_segment_handle_capacity(world, index);

            // ⟦每个段一次映射；逻辑布局仍以头文件为准。|One mapping per segment; the logical layout stays the header's.⟧
            println!("segment {index}: {segment_address:#x} + {segment_size} at logical {logical_start}, bodies {body_base}+{body_capacity}, handles {handle_base}+{handle_capacity}");
        }

        world_destroy(world);
    }
}

fn last_message() -> String {
    unsafe {
        let text = last_error_message();
        if text.is_null() {
            return String::new();
        }
        CStr::from_ptr(text).to_string_lossy().into_owned()
    }
}"##;

/// Arena advanced — a focused tutorial split out of the old examples chapter.
pub fn ArenaAdvancedTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-arena", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tut-arena-tag") } }
                h1 { class: "page-title", { t!("tut-arena-title") } }
                p { class: "page-desc", { t!("tut-arena-desc") } }
            }
            div { class: "page-index", "T·2" }
        }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ex-s1-title") } }
                p { class: "p-lead", { t!("ex-s1-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(EX_S1_C2_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(EX_S1_C2) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(EX_S1_C2_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(EX_S1_C2_RUST) } } }
                }
                p { class: "p-muted", { t!("ex-s1-p3") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s2-title") } }
                p { class: "p-lead", { t!("ex-s2-p1") } }
                ol { class: "ol-plain",
                    li { { t!("ex-s2-ol2-1") } }
                    li { { t!("ex-s2-ol2-2") } }
                }
                p { class: "p-muted", { t!("ex-s2-p3") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("ex-s2-t4-h1") } }
                            th { { t!("ex-s2-t4-h2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("ex-s2-t4-r1c1") } }
                                td { { t!("ex-s2-t4-r1c2") } }
                            }
                            tr {
                                td { { t!("ex-s2-t4-r2c1") } }
                                td { { t!("ex-s2-t4-r2c2") } }
                            }
                            tr {
                                td { { t!("ex-s2-t4-r3c1") } }
                                td { { t!("ex-s2-t4-r3c2") } }
                            }
                            tr {
                                td { { t!("ex-s2-t4-r4c1") } }
                                td { { t!("ex-s2-t4-r4c2") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("ex-s2-p5") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("ex-s2-t6-h1") } }
                            th { { t!("ex-s2-t6-h2") } }
                        } }
                        tbody {
                        }
                    }
                }
                p { class: "p-muted", { t!("ex-s2-p7") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("ex-s2-t8-h1") } }
                            th { { t!("ex-s2-t8-h2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("ex-s2-t8-r1c1") } }
                                td { { t!("ex-s2-t8-r1c2") } }
                            }
                            tr {
                                td { { t!("ex-s2-t8-r2c1") } }
                                td { { t!("ex-s2-t8-r2c2") } }
                            }
                            tr {
                                td { { t!("ex-s2-t8-r3c1") } }
                                td { { t!("ex-s2-t8-r3c2") } }
                            }
                            tr {
                                td { { t!("ex-s2-t8-r4c1") } }
                                td { { t!("ex-s2-t8-r4c2") } }
                            }
                            tr {
                                td { { t!("ex-s2-t8-r5c1") } }
                                td { { t!("ex-s2-t8-r5c2") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("ex-s2-p9") } }
                p { class: "p-muted", { t!("ex-s2-p10") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(EX_S2_C11) } } }
                }
                p { class: "p-muted", { t!("ex-s2-p12") } }
                p { class: "p-muted", { t!("ex-s2-p13") } }
            }

        }
    }
}
