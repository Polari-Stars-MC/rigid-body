use dioxus::prelude::*;
use dioxus_i18n::t;

const EX_S5_C1: &str = r##"softPipelineSetPushPop(world, 1);
softPipelineSetStrainLimit(world, 1.05, 0.9, 4);       // limit / omega / iterations
softPipelineSetBudget(world, 200_000, 600_000);        // per-step particle / edge caps

long rope = softBodyBuildRope(world,
        0, 0, 5, 0, 0, 0,     // start / end
        8, 1.0, 1e-5, 4,      // particles / particle mass / compliance / iterations
        1, 1, 0, 1);          // pin_start / pin_end / closed / bending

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
    soft_pipeline_set_strain_limit(world, 1.05, 0.9, 4);  /* limit / omega / iterations */
    soft_pipeline_set_budget(world, 200000, 600000);       /* per-step particle / edge caps */

    uint32_t rope = soft_body_build_rope(world,
            0.0, 0.0, 5.0, 0.0, 0.0, 0.0,   /* start / end */
            8, 1.0, 1e-5, 4,               /* particles / particle mass / compliance / iterations */
            1, 1, 0, 1);                   /* pin_start / pin_end / closed / bending */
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

// The same switches and rope through Linker/SymbolLookup. The pipeline setters
// take and return struct Bool, so the one-byte group layout appears on both sides.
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
            FunctionDescriptor.of(BOOL, ADDRESS, BOOL));         // struct Bool in and out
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
    if (rope == -1) {                          // uint32_t UINT32_MAX as a signed int
        throw new IllegalStateException("rope refused: " + (int) lastCode.invokeExact());
    }

    step.invokeExact(world, 1.0 / 60.0);
    if ((int) lastCode.invokeExact() != 0) throw new IllegalStateException("step refused");
    System.out.println("rope " + rope);

    destroy.invokeExact(world);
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
                    pre { "data-lang": "c", code { { EX_S5_C1_C } } }
                    pre { "data-lang": "jni", code { { EX_S5_C1 } } }
                    pre { "data-lang": "ffm", code { { EX_S5_C1_FFM } } }
                }
                p { class: "p-muted", { t!("ex-s5-p2") } }
            }

        }
    }
}
