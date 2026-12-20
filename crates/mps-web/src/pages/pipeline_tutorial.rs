use dioxus::prelude::*;
use dioxus_i18n::t;

const EX_S5_C1: &str = r##"softPipelineSetPushPop(world, 1);
softPipelineSetStrainLimit(world, 1.05, 0.9, 4);       // ⟦上限 / omega / 迭代次数|limit / omega / iterations⟧
softPipelineSetBudget(world, 200_000, 600_000);        // ⟦每步粒子上限 / 边上限|per-step particle / edge caps⟧

long rope = softBodyBuildRope(world,
        0, 0, 5, 0, 0, 0,     // ⟦起点 / 终点|start / end⟧
        8, 1.0, 1e-5, 4,      // ⟦粒子数 / 粒子质量 / 柔度 / 迭代次数|particles / particle mass / compliance / iterations⟧
        1, 1, 0, 1);          // ⟦pin_start / pin_end / closed / bending|pin_start / pin_end / closed / bending⟧

worldStep(world, 1.0 / 60.0);"##;

const EX_S5_C1_C: &str = r##"#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) {
        fprintf(stderr, "world: %s\n", last_error_message());
        return 1;
    }

    if (soft_pipeline_set_push_pop(world, Bool_TRUE)._0 == 0) {
        fprintf(stderr, "push-pop: %s\n", last_error_message());
    }
    soft_pipeline_set_strain_limit(world, 1.05, 0.9, 4);  /* ⟦上限 / omega / 迭代次数|limit / omega / iterations⟧ */
    soft_pipeline_set_budget(world, 200000, 600000);       /* ⟦每步粒子上限 / 边上限|per-step particle / edge caps⟧ */

    uint32_t rope = soft_body_build_rope(world,
            0.0, 0.0, 5.0, 0.0, 0.0, 0.0,   /* ⟦起点 / 终点|start / end⟧ */
            8, 1.0, 1e-5, 4,               /* ⟦粒子数 / 粒子质量 / 柔度 / 迭代次数|particles / particle mass / compliance / iterations⟧ */
            1, 1, 0, 1);                   /* ⟦pin_start / pin_end / closed / bending|pin_start / pin_end / closed / bending⟧ */
    if (rope == UINT32_MAX) {
        fprintf(stderr, "rope: %s\n", last_error_message());
        world_destroy(world);
        return 1;
    }

    world_step(world, 1.0 / 60.0);
    if (last_error_code() != 0) {
        fprintf(stderr, "step: %s\n", last_error_message());
        world_destroy(world);
        return 1;
    }
    printf("rope %u\n", rope);

    world_destroy(world);
    return 0;
}"##;

const EX_S5_C1_FFM: &str = r##"import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

// ⟦通过 Linker/SymbolLookup 的同一组开关和绳索。管线设置函数|The same switches and rope through Linker/SymbolLookup. The pipeline setters⟧
// ⟦接收并返回 struct Bool，因此单字节分组布局出现在调用两侧。|take and return struct Bool, so the one-byte group layout appears on both sides.⟧
MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);
Linker linker = Linker.nativeLinker();

try (Arena arena = Arena.ofConfined()) {
    SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(probeLib), arena);
    MethodHandle supportsFfm = linker.downcallHandle(
            probe.find("abi_supports_ffm").orElseThrow(), FunctionDescriptor.of(BOOL));
    if (((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0L) == 0) {
        throw new IllegalStateException("cdylib reports no FFM surface");
    }

    SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(worldLib), arena);
    MethodHandle create = linker.downcallHandle(lib.find("world_create").orElseThrow(),
            FunctionDescriptor.of(ADDRESS, VEC3));
    MethodHandle setPushPop = linker.downcallHandle(
            lib.find("soft_pipeline_set_push_pop").orElseThrow(),
            FunctionDescriptor.of(BOOL, ADDRESS, BOOL));         // ⟦struct Bool 传入和返回|struct Bool in and out⟧
    MethodHandle setStrainLimit = linker.downcallHandle(
            lib.find("soft_pipeline_set_strain_limit").orElseThrow(),
            FunctionDescriptor.of(BOOL, ADDRESS, C_DOUBLE, C_DOUBLE, JAVA_INT));
    MethodHandle setBudget = linker.downcallHandle(
            lib.find("soft_pipeline_set_budget").orElseThrow(),
            FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT));
    MethodHandle buildRope = linker.downcallHandle(
            lib.find("soft_body_build_rope").orElseThrow(),
            FunctionDescriptor.of(JAVA_INT, ADDRESS,
                    C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE,
                    JAVA_INT, C_DOUBLE, C_DOUBLE, JAVA_INT,
                    JAVA_BYTE, JAVA_BYTE, JAVA_BYTE, JAVA_BYTE));
    MethodHandle step = linker.downcallHandle(lib.find("world_step").orElseThrow(),
            FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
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

    MemorySegment strong = arena.allocate(BOOL);
    strong.set(JAVA_BYTE, 0L, (byte) 1);
    MemorySegment enabled = (MemorySegment) setPushPop.invokeExact(arena, world, strong);
    if (enabled.get(JAVA_BYTE, 0L) == 0) throw new IllegalStateException("push-pop refused");

    setStrainLimit.invokeExact(arena, world, 1.05, 0.9, 4);
    setBudget.invokeExact(arena, world, 200_000, 600_000);

    int rope = (int) buildRope.invokeExact(world,
            0.0, 0.0, 5.0, 0.0, 0.0, 0.0,
            8, 1.0, 1e-5, 4,
            (byte) 1, (byte) 1, (byte) 0, (byte) 1);
    if (rope == -1) {                          // ⟦uint32_t UINT32_MAX 作为有符号 int|uint32_t UINT32_MAX as a signed int⟧
        throw new IllegalStateException("rope refused: " + (int) lastCode.invokeExact());
    }

    step.invokeExact(world, 1.0 / 60.0);
    if ((int) lastCode.invokeExact() != 0) throw new IllegalStateException("step refused");
    System.out.println("rope " + rope);

    destroy.invokeExact(world);
}"##;

const EX_S5_C1_RUST: &str = r##"// ⟦来自 Rust 宿主的同一组开关和绳索：管线设置函数接收并|The same switches and rope from a Rust host: the pipeline setters take and⟧
// ⟦返回头文件中的单字节 struct Bool，因此该类型出现在每次调用|return the header's one-byte struct Bool, so that type appears on both sides⟧
// ⟦的两侧。|of every call.⟧
use std::ffi::{c_char, CStr};

#[repr(C)]
#[derive(Clone, Copy)]
struct Vec3 { x: f64, y: f64, z: f64 }

#[repr(C)]
#[derive(Clone, Copy)]
struct Bool { _0: u8 }

const TRUE: Bool = Bool { _0: 1 };

#[repr(C)]
struct WorldHandle { _private: [u8; 0] }

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn soft_pipeline_set_push_pop(world: *mut WorldHandle, enabled: Bool) -> Bool;
    fn soft_pipeline_set_strain_limit(
        world: *mut WorldHandle,
        limit: f64,
        omega: f64,
        iterations: u32,
    ) -> Bool;
    fn soft_pipeline_set_budget(world: *mut WorldHandle, max_particles: u32, max_edges: u32) -> Bool;
    fn soft_body_build_rope(
        world: *mut WorldHandle,
        start_x: f64,
        start_y: f64,
        start_z: f64,
        end_x: f64,
        end_y: f64,
        end_z: f64,
        n: u32,
        particle_mass: f64,
        compliance: f64,
        iterations: u32,
        pin_start: u8,
        pin_end: u8,
        closed: u8,
        bending: u8,
    ) -> u32;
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

        if soft_pipeline_set_push_pop(world, TRUE)._0 == 0 {
            eprintln!("push-pop: {}", last_message());
        }
        soft_pipeline_set_strain_limit(world, 1.05, 0.9, 4);   // ⟦上限 / omega / 迭代次数|limit / omega / iterations⟧
        soft_pipeline_set_budget(world, 200_000, 600_000);     // ⟦每步粒子上限 / 边上限|per-step particle / edge caps⟧

        let rope = soft_body_build_rope(
            world,
            0.0, 0.0, 5.0, 0.0, 0.0, 0.0,                      // ⟦起点 / 终点|start / end⟧
            8, 1.0, 1e-5, 4,                                   // ⟦粒子数 / 质量 / 柔度 / 迭代次数|particles / mass / compliance / iterations⟧
            1, 1, 0, 1,                                        // ⟦pin_start / pin_end / closed / bending|pin_start / pin_end / closed / bending⟧
        );
        if rope == u32::MAX {
            eprintln!("rope: {}", last_message());
            world_destroy(world);
            return;
        }

        world_step(world, 1.0 / 60.0);
        if last_error_code() != 0 {
            eprintln!("step: {}", last_message());
            world_destroy(world);
            return;
        }
        println!("rope {rope}");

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

/// Pipelines and budgets — a focused tutorial split out of the old examples chapter.
pub fn PipelineTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-pipeline", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tut-pipe-tag") } }
                h1 { class: "page-title", { t!("tut-pipe-title") } }
                p { class: "page-desc", { t!("tut-pipe-desc") } }
            }
            div { class: "page-index", "T·4" }
        }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ex-s5-title") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(EX_S5_C1_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(EX_S5_C1) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(EX_S5_C1_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(EX_S5_C1_RUST) } } }
                }
                p { class: "p-muted", { t!("ex-s5-p2") } }
            }

        }
    }
}
