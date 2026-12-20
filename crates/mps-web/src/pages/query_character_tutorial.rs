use dioxus::prelude::*;
use dioxus_i18n::t;

const EX_S6_C2: &str = r##"public static native long queryCastRay(long world, double ox, double oy, double oz,
        double dx, double dy, double dz, double max_toi, int solid,
        int flags, int memberships, int filter, int use_groups,
        long exclude_collider, int use_exclude_collider,
        long exclude_rigid_body, int use_exclude_rigid_body, long out_hit);

MemorySegment hit = arena.allocate(48);                 // ⟦RayHit|RayHit⟧
long collider = queryCastRay(world,
        0, 2, 0,  0, -1, 0, 100,                        // ⟦从 (0,2,0) 垂直向下 100 m|from (0,2,0) 100 m straight down⟧
        1,                                              // ⟦solid = 1|solid = 1⟧
        0, 0, 0, 0,                                     // ⟦flags = 0，忽略 groups|flags = 0, groups ignored⟧
        0, 0,                                           // ⟦无碰撞体排除|no collider exclusion⟧
        myBody, 1,                                      // ⟦排除自己的刚体|exclude my own rigid body⟧
        hit.address());

if (collider > 0) {
    double toi = hit.get(ValueLayout.JAVA_DOUBLE, 8);   // ⟦到撞击处的距离（m）|distance to impact (m)⟧
    System.out.printf("ground at y = %.3f, collider %d%n", 2 - toi, collider);
}"##;
const EX_S7_C2: &str = r##"long id = characterBodyCreate(world,
        2 /* ⟦CapsuleY|CapsuleY⟧ */, 0.9 /* ⟦half_height|half_height⟧ */, 0.35 /* ⟦radius|radius⟧ */, 0, 0,
        0, 1, 0);                                        // ⟦出生点|spawn point⟧
int cid = (int) id;

characterBodySetAutostep(world, cid, 1, 0.35, 0.2, 0);            // ⟦0.35 m 的台阶|0.35 m steps⟧
characterBodySetSnapToGround(world, cid, 1, 0.5);                 // ⟦下坡不悬空|no floating downhill⟧
characterBodySetSlopeAngles(world, cid, Math.toRadians(50), Math.toRadians(40)); // ⟦攀爬 / 滑行|climb / slide⟧
characterBodySetSlide(world, cid, 1);

MemorySegment mv = arena.allocate(32);               // ⟦EffectiveCharacterMovement|EffectiveCharacterMovement⟧
boolean grounded = characterBodyMove(world, cid, dx, dy, dz, dt, mv.address());
if (grounded && jumpPressed) characterBodyMove(world, cid, 0, 0.45, 0, dt, mv.address());"##;

const EX_S7_C2_C: &str = r##"#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) {
        fprintf(stderr, "world: %s\n", last_error_message());
        return 1;
    }

    /* ⟦CapsuleY：一个 1.8 m 高的角色，半高 0.9 m、半径 0.35 m。|CapsuleY: a 1.8 m character, 0.9 m half height and 0.35 m radius.⟧ */
    struct ShapeDesc capsule = { 2 /* ⟦ShapeType_CapsuleY|ShapeType_CapsuleY⟧ */, 0.9, 0.35, 0.0, 0.0 };
    uint32_t cid = character_body_create(world, capsule, (struct Vec3){ 0.0, 1.0, 0.0 });
    if (cid == UINT32_MAX) {
        fprintf(stderr, "character: %s\n", last_error_message());
        world_destroy(world);
        return 1;
    }

    character_body_set_autostep(world, cid, Bool_TRUE, 0.35, 0.2, Bool_FALSE);
    character_body_set_snap_to_ground(world, cid, Bool_TRUE, 0.5);
    character_body_set_slope_angles(world, cid,
            50.0 * 3.141592653589793 / 180.0,   /* ⟦最大攀爬角|max climb⟧ */
            40.0 * 3.141592653589793 / 180.0);  /* ⟦最小滑行角|min slide⟧ */
    character_body_set_slide(world, cid, Bool_TRUE);

    struct EffectiveCharacterMovement mv =
            character_body_move(world, cid, (struct Vec3){ 0.1, 0.0, 0.0 }, 1.0 / 60.0);
    if (mv.grounded._0) {                       /* ⟦只有在地面上才能跳跃|jump only while on the ground⟧ */
        mv = character_body_move(world, cid, (struct Vec3){ 0.0, 0.45, 0.0 }, 1.0 / 60.0);
    }

    printf("character %u at %.3f %.3f %.3f (grounded %u, sliding %u)\n",
           cid, mv.translation.x, mv.translation.y, mv.translation.z,
           mv.grounded._0, mv.is_sliding_down_slope._0);

    world_destroy(world);
    return 0;
}"##;

const EX_S7_C2_FFM: &str = r##"package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

/** ⟦通过 C 符号访问的角色控制器：移动记录按值返回。|The character controller through C symbols: the movement record comes back by value.⟧ */
public final class CharacterFfm {
    static final MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    // ⟦struct ShapeDesc：u32 shape_type，四个字节的填充，然后是 a..d。|struct ShapeDesc: u32 shape_type, four bytes of padding, then a..d.⟧
    static final MemoryLayout SHAPE = MemoryLayout.structLayout(
            JAVA_INT, MemoryLayout.paddingLayout(4), C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);
    // ⟦EffectiveCharacterMovement：Vec3、grounded、sliding，然后是六个字节的填充。|EffectiveCharacterMovement: Vec3, grounded, sliding, then six bytes of padding.⟧
    static final MemoryLayout MOVEMENT = MemoryLayout.structLayout(
            VEC3, JAVA_BYTE, JAVA_BYTE, MemoryLayout.paddingLayout(6));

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

            MethodHandle createWorld = linker.downcallHandle(lib.find("world_create").orElseThrow(),
                    FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle createCharacter = linker.downcallHandle(
                    lib.find("character_body_create").orElseThrow(),
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, SHAPE, VEC3));   // ⟦uint32_t id|uint32_t id⟧
            MethodHandle setAutostep = linker.downcallHandle(
                    lib.find("character_body_set_autostep").orElseThrow(),
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, BOOL, C_DOUBLE, C_DOUBLE, BOOL));
            MethodHandle setSnap = linker.downcallHandle(
                    lib.find("character_body_set_snap_to_ground").orElseThrow(),
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, BOOL, C_DOUBLE));
            MethodHandle setSlope = linker.downcallHandle(
                    lib.find("character_body_set_slope_angles").orElseThrow(),
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE, C_DOUBLE));
            MethodHandle setSlide = linker.downcallHandle(
                    lib.find("character_body_set_slide").orElseThrow(),
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, BOOL));
            MethodHandle move = linker.downcallHandle(
                    lib.find("character_body_move").orElseThrow(),
                    FunctionDescriptor.of(MOVEMENT, ADDRESS, JAVA_INT, VEC3, C_DOUBLE));
            MethodHandle destroy = linker.downcallHandle(lib.find("world_destroy").orElseThrow(),
                    FunctionDescriptor.ofVoid(ADDRESS));

            MemorySegment gravity = arena.allocate(VEC3);
            gravity.set(C_DOUBLE, 0L, 0.0);
            gravity.set(C_DOUBLE, 8L, -9.81);
            gravity.set(C_DOUBLE, 16L, 0.0);
            MemorySegment world = (MemorySegment) createWorld.invokeExact(gravity);
            if (world.address() == 0L) throw new IllegalStateException("world_create refused");

            MemorySegment shape = arena.allocate(SHAPE);
            shape.set(JAVA_INT, 0L, 2);              // ⟦ShapeType_CapsuleY|ShapeType_CapsuleY⟧
            shape.set(C_DOUBLE, 8L, 0.9);            // ⟦half_height|half_height⟧
            shape.set(C_DOUBLE, 16L, 0.35);          // ⟦radius|radius⟧
            int cid = (int) createCharacter.invokeExact(world, shape, vec(arena, 0.0, 1.0, 0.0));
            if (cid == -1) throw new IllegalStateException("character_body_create refused");

            MemorySegment on = arena.allocate(BOOL);
            on.set(JAVA_BYTE, 0L, (byte) 1);
            MemorySegment off = arena.allocate(BOOL);
            off.set(JAVA_BYTE, 0L, (byte) 0);

            setAutostep.invokeExact(arena, world, cid, on, 0.35, 0.2, off);
            setSnap.invokeExact(arena, world, cid, on, 0.5);
            setSlope.invokeExact(arena, world, cid,
                    Math.toRadians(50.0), Math.toRadians(40.0));
            setSlide.invokeExact(arena, world, cid, on);

            MemorySegment mv = (MemorySegment) move.invokeExact(
                    arena, world, cid, vec(arena, 0.1, 0.0, 0.0), 1.0 / 60.0);
            if (mv.get(JAVA_BYTE, 24L) != 0) {       // ⟦grounded 位于偏移 24|grounded at offset 24⟧
                mv = (MemorySegment) move.invokeExact(
                        arena, world, cid, vec(arena, 0.0, 0.45, 0.0), 1.0 / 60.0);
            }

            System.out.printf("character %d at %.3f %.3f %.3f (grounded %d, sliding %d)%n",
                    cid,
                    mv.get(C_DOUBLE, 0L), mv.get(C_DOUBLE, 8L), mv.get(C_DOUBLE, 16L),
                    mv.get(JAVA_BYTE, 24L), mv.get(JAVA_BYTE, 25L));

            destroy.invokeExact(world);
        }
    }

    static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(C_DOUBLE, 0L, x);
        v.set(C_DOUBLE, 8L, y);
        v.set(C_DOUBLE, 16L, z);
        return v;
    }
}"##;

const EX_S7_C2_RUST: &str = r##"// ⟦Rust 宿主版本的角色控制器：ShapeDesc 和移动记录|The character controller from a Rust host: ShapeDesc and the movement record⟧
// ⟦都是普通的 repr(C) 类型，所以两者都按值原样跨越边界。|are plain repr(C) types, so both cross the boundary by value unchanged.⟧
use std::ffi::{c_char, CStr};

#[repr(C)]
#[derive(Clone, Copy)]
struct Vec3 { x: f64, y: f64, z: f64 }

#[repr(C)]
#[derive(Clone, Copy)]
struct Bool { _0: u8 }

const TRUE: Bool = Bool { _0: 1 };
const FALSE: Bool = Bool { _0: 0 };

// ⟦struct ShapeDesc：u32 shape_type，四个字节的填充，然后是 a..d。|struct ShapeDesc: u32 shape_type, four bytes of padding, then a..d.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct ShapeDesc { shape_type: u32, a: f64, b: f64, c: f64, d: f64 }

// ⟦struct EffectiveCharacterMovement：Vec3、grounded、sliding，六个字节的填充。|struct EffectiveCharacterMovement: Vec3, grounded, sliding, six bytes of padding.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct EffectiveCharacterMovement {
    translation: Vec3,
    grounded: Bool,
    is_sliding_down_slope: Bool,
}

#[repr(C)]
struct WorldHandle { _private: [u8; 0] }

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn character_body_create(world: *mut WorldHandle, shape: ShapeDesc, translation: Vec3) -> u32;
    fn character_body_set_autostep(
        world: *mut WorldHandle,
        id: u32,
        enabled: Bool,
        max_height: f64,
        min_width: f64,
        include_dynamic_bodies: Bool,
    ) -> Bool;
    fn character_body_set_snap_to_ground(
        world: *mut WorldHandle,
        id: u32,
        enabled: Bool,
        distance: f64,
    ) -> Bool;
    fn character_body_set_slope_angles(
        world: *mut WorldHandle,
        id: u32,
        max_climb_angle: f64,
        min_slide_angle: f64,
    ) -> Bool;
    fn character_body_set_slide(world: *mut WorldHandle, id: u32, slide: Bool) -> Bool;
    fn character_body_move(
        world: *mut WorldHandle,
        id: u32,
        desired: Vec3,
        dt: f64,
    ) -> EffectiveCharacterMovement;
    fn last_error_message() -> *const c_char;
}

fn main() {
    unsafe {
        let world = world_create(Vec3 { x: 0.0, y: -9.81, z: 0.0 });
        if world.is_null() {
            eprintln!("world: {}", last_message());
            return;
        }

        // ⟦CapsuleY：一个 1.8 m 高的角色，半高 0.9 m、半径 0.35 m。|CapsuleY: a 1.8 m character, 0.9 m half height and 0.35 m radius.⟧
        let capsule = ShapeDesc { shape_type: 2, a: 0.9, b: 0.35, c: 0.0, d: 0.0 };
        let cid = character_body_create(world, capsule, Vec3 { x: 0.0, y: 1.0, z: 0.0 });
        if cid == u32::MAX {
            eprintln!("character: {}", last_message());
            world_destroy(world);
            return;
        }

        character_body_set_autostep(world, cid, TRUE, 0.35, 0.2, FALSE);
        character_body_set_snap_to_ground(world, cid, TRUE, 0.5);
        character_body_set_slope_angles(
            world,
            cid,
            50.0_f64.to_radians(),                             // ⟦最大攀爬角|max climb⟧
            40.0_f64.to_radians(),                             // ⟦最小滑行角|min slide⟧
        );
        character_body_set_slide(world, cid, TRUE);

        let mut mv = character_body_move(world, cid, Vec3 { x: 0.1, y: 0.0, z: 0.0 }, 1.0 / 60.0);
        if mv.grounded._0 != 0 {                               // ⟦只有在地面上才能跳跃|jump only while on the ground⟧
            mv = character_body_move(world, cid, Vec3 { x: 0.0, y: 0.45, z: 0.0 }, 1.0 / 60.0);
        }

        println!(
            "character {cid} at {:.3} {:.3} {:.3} (grounded {}, sliding {})",
            mv.translation.x,
            mv.translation.y,
            mv.translation.z,
            mv.grounded._0,
            mv.is_sliding_down_slope._0
        );

        world_destroy(world);
    }
}

// ⟦该槽位是借用的，下一次 FFI 调用会使其失效，所以现在把它复制出来。|The slot is borrowed and the next FFI call invalidates it, so copy it out now.⟧
fn last_message() -> String {
    unsafe {
        let text = last_error_message();
        if text.is_null() {
            return String::new();
        }
        CStr::from_ptr(text).to_string_lossy().into_owned()
    }
}"##;

/// Queries and characters — a focused tutorial split out of the old examples chapter.
pub fn QueryCharacterTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-query-character", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tut-qc-tag") } }
                h1 { class: "page-title", { t!("tut-qc-title") } }
                p { class: "page-desc", { t!("tut-qc-desc") } }
            }
            div { class: "page-index", "T·5" }
        }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ex-s6-title") } }
                p { class: "p-lead", { t!("ex-s6-p1") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(EX_S6_C2) } } }
                }
                p { class: "p-muted", { t!("ex-s6-p3") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s7-title") } }
                p { class: "p-lead", { t!("ex-s7-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(EX_S7_C2_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(EX_S7_C2) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(EX_S7_C2_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(EX_S7_C2_RUST) } } }
                }
                p { class: "p-muted", { t!("ex-s7-p3") } }
            }

        }
    }
}
