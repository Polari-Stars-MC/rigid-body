use dioxus::prelude::*;
use dioxus_i18n::t;

const EX_S10_C1: &str = r##"// A fracturable body: one cuboid cut by Voronoi seeds
MemorySegment seeds = arena.allocate(24L * seedCount);            // array of Vec3
MemorySegment material = arena.allocate(40);                      // FractureMaterial
material.set(ValueLayout.JAVA_DOUBLE, 0, 50e9);                   // youngs_modulus
material.set(ValueLayout.JAVA_DOUBLE, 8, 0.25);                   // poisson_ratio
material.set(ValueLayout.JAVA_DOUBLE, 16, 1.2e6);                 // fracture_toughness
material.set(ValueLayout.JAVA_DOUBLE, 24, 120.0);                 // surface_energy
material.set(ValueLayout.JAVA_DOUBLE, 32, 2500.0);                // density

long glass = fractureMeshBodyCreateWithVoronoi(world,
        1 /* Cuboid */, 0.5, 1.0, 0.02, 0, 0, 5, 0,                 // a pane of glass
        -0.5, -1.0, -0.02, 0.5, 1.0, 0.02,                          // fracture bounds
        seeds.address(), seedCount,
        material.address(),
        1 /* connect_fragments */, 0.0 /* edge_shrink */);

fractureMeshBodySetTrigger(world, (int) glass, 1 /* stress intensity */, 1.0e6);

// after each step: whatever got hit hard enough breaks itself, returns the ids
int broken = worldAutoFractureFromContactForces(world, 1.0, idsBuffer.address(), 64);"##;

// EX_S10_C1 is the JNI program, so it is the jni frame of the group; the three
// constants below are the same pane on the C, the FFM and the Rust surface.
const EX_S10_C1_C: &str = r##"#include <stdio.h>

#include "rigid_body.h"

/* The same pane from C: the seeds are a caller-owned `struct Vec3` buffer and
   struct FractureMaterial travels by value. */
struct Vec3 seeds[8];                    /* the host fills in 8 local-space points */
struct FractureMaterial material = {
    50e9,                                /* youngs_modulus */
    0.25,                                /* poisson_ratio */
    1.2e6,                               /* fracture_toughness */
    120.0,                               /* surface_energy */
    2500.0,                              /* density */
};

uint32_t glass = fracture_mesh_body_create_with_voronoi(
        world,
        (struct ShapeDesc){ 1 /* ShapeType_Cuboid */, 0.5, 1.0, 0.02, 0.0 },   /* a pane of glass */
        (struct Vec3){ 0.0, 5.0, 0.0 },                  /* translation */
        (struct Vec3){ -0.5, -1.0, -0.02 },              /* aabb_min */
        (struct Vec3){ 0.5, 1.0, 0.02 },                 /* aabb_max */
        seeds, 8,
        material,
        Bool_TRUE,                                       /* connect_fragments */
        0.0);                                            /* edge_shrink */

fracture_mesh_body_set_trigger(world, glass, 1 /* stress intensity */, 1.0e6);

/* after each step: whatever got hit hard enough breaks itself, returns the ids */
uint32_t ids[64];
uint32_t broken = world_auto_fracture_from_contact_forces(world, 1.0, ids, 64);"##;

const EX_S10_C1_FFM: &str = r##"// The same pane through FFM: Vec3, ShapeDesc and FractureMaterial are group
// layouts, and the seed array is one contiguous segment.
MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
MemoryLayout SHAPE = MemoryLayout.structLayout(JAVA_INT, MemoryLayout.paddingLayout(4),
        C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE);            // ShapeDesc: u32 + four f64
MemoryLayout MATERIAL = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE,
        C_DOUBLE, C_DOUBLE);                                // FractureMaterial: five f64
MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);   // struct Bool
Linker linker = Linker.nativeLinker();

try (Arena arena = Arena.ofConfined()) {
    SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(probeLib), arena);
    MethodHandle supportsFfm = linker.downcallHandle(
            probe.find("abi_supports_ffm").orElseThrow(), FunctionDescriptor.of(BOOL));
    if (((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0) == 0) {
        throw new IllegalStateException("cdylib reports no FFM surface");
    }
    SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(worldLib), arena);

    MethodHandle voronoi = linker.downcallHandle(
            lib.find("fracture_mesh_body_create_with_voronoi").orElseThrow(),
            FunctionDescriptor.of(JAVA_INT, ADDRESS, SHAPE, VEC3, VEC3, VEC3,
                    ADDRESS, JAVA_INT, MATERIAL, BOOL, C_DOUBLE));
    MethodHandle setTrigger = linker.downcallHandle(
            lib.find("fracture_mesh_body_set_trigger").orElseThrow(),
            FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, C_DOUBLE));
    MethodHandle autoFracture = linker.downcallHandle(
            lib.find("world_auto_fracture_from_contact_forces").orElseThrow(),
            FunctionDescriptor.of(JAVA_INT, ADDRESS, C_DOUBLE, ADDRESS, JAVA_INT));

    MemorySegment seeds = arena.allocate(VEC3, 8);           // 8 x 24 B, local space
    MemorySegment material = arena.allocate(MATERIAL);
    material.set(C_DOUBLE, 0L, 50e9);                        // youngs_modulus
    material.set(C_DOUBLE, 8L, 0.25);                        // poisson_ratio
    material.set(C_DOUBLE, 16L, 1.2e6);                      // fracture_toughness
    material.set(C_DOUBLE, 24L, 120.0);                      // surface_energy
    material.set(C_DOUBLE, 32L, 2500.0);                     // density
    MemorySegment connect = arena.allocate(BOOL);
    connect.set(JAVA_BYTE, 0L, (byte) 1);

    int glass = (int) voronoi.invokeExact(world,
            shape(arena, 1 /* ShapeType_Cuboid */, 0.5, 1.0, 0.02, 0.0),
            vec(arena, 0.0, 5.0, 0.0),                       // translation
            vec(arena, -0.5, -1.0, -0.02),                   // aabb_min
            vec(arena, 0.5, 1.0, 0.02),                      // aabb_max
            seeds, 8,
            material,
            connect,                                         // connect_fragments
            0.0);                                            // edge_shrink

    if (!ok((MemorySegment) setTrigger.invokeExact(arena, world, glass, 1, 1.0e6))) {
        throw new IllegalStateException("fracture trigger refused");
    }

    // after each step: whatever got hit hard enough breaks itself, returns the ids
    MemorySegment ids = arena.allocate(JAVA_INT, 64);
    int broken = (int) autoFracture.invokeExact(world, 1.0, ids, 64);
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
    s.set(C_DOUBLE, 8L, a);       // a, after the padded u32
    s.set(C_DOUBLE, 16L, b);
    s.set(C_DOUBLE, 24L, c);
    s.set(C_DOUBLE, 32L, d);
    return s;
}"##;

const EX_S10_C1_RUST: &str = r##"// The same pane from a Rust host: the seeds are a caller-owned Vec3 buffer, and
// FractureMaterial crosses by value the way ShapeDesc does.
use std::ffi::{c_char, CStr};

#[repr(C)]
#[derive(Clone, Copy)]
struct Vec3 { x: f64, y: f64, z: f64 }

#[repr(C)]
#[derive(Clone, Copy)]
struct Bool { _0: u8 }

// struct ShapeDesc: u32 shape_type, four bytes of padding, then a..d.
#[repr(C)]
#[derive(Clone, Copy)]
struct ShapeDesc { shape_type: u32, a: f64, b: f64, c: f64, d: f64 }

// struct FractureMaterial: five f64, in header order.
#[repr(C)]
#[derive(Clone, Copy)]
struct FractureMaterial {
    youngs_modulus: f64,
    poisson_ratio: f64,
    fracture_toughness: f64,
    surface_energy: f64,
    density: f64,
}

#[repr(C)]
struct WorldHandle { _private: [u8; 0] }

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn fracture_mesh_body_create_with_voronoi(
        world: *mut WorldHandle,
        shape: ShapeDesc,
        translation: Vec3,
        aabb_min: Vec3,
        aabb_max: Vec3,
        seeds: *const Vec3,
        seed_count: u32,
        material: FractureMaterial,
        connect_fragments: Bool,
        edge_shrink: f64,
    ) -> u32;
    fn fracture_mesh_body_set_trigger(
        world: *mut WorldHandle,
        id: u32,
        mode: u32,
        threshold: f64,
    ) -> Bool;
    fn world_auto_fracture_from_contact_forces(
        world: *mut WorldHandle,
        scale: f64,
        out_ids: *mut u32,
        out_cap: u32,
    ) -> u32;
    fn last_error_message() -> *const c_char;
}

fn main() {
    unsafe {
        let world = world_create(Vec3 { x: 0.0, y: -9.81, z: 0.0 });
        if world.is_null() {
            eprintln!("world: {}", last_message());
            return;
        }

        // The host owns the seed buffer, in the pane's local space.
        let mut seeds = [Vec3 { x: 0.0, y: 0.0, z: 0.0 }; 8];
        for (index, seed) in seeds.iter_mut().enumerate() {
            let t = index as f64 / 8.0;
            *seed = Vec3 { x: -0.4 + 0.8 * t, y: -0.8 + 1.6 * t, z: 0.0 };
        }

        let material = FractureMaterial {
            youngs_modulus: 50e9,
            poisson_ratio: 0.25,
            fracture_toughness: 1.2e6,
            surface_energy: 120.0,
            density: 2500.0,
        };

        let glass = fracture_mesh_body_create_with_voronoi(
            world,
            ShapeDesc { shape_type: 1, a: 0.5, b: 1.0, c: 0.02, d: 0.0 },  // a pane of glass
            Vec3 { x: 0.0, y: 5.0, z: 0.0 },                               // translation
            Vec3 { x: -0.5, y: -1.0, z: -0.02 },                           // aabb_min
            Vec3 { x: 0.5, y: 1.0, z: 0.02 },                              // aabb_max
            seeds.as_ptr(),
            seeds.len() as u32,
            material,
            Bool { _0: 1 },                                                // connect_fragments
            0.0,                                                           // edge_shrink
        );

        if fracture_mesh_body_set_trigger(world, glass, 1, 1.0e6)._0 == 0 {
            eprintln!("fracture trigger refused");
        }

        // After each step: whatever got hit hard enough breaks itself.
        let mut ids = [0u32; 64];
        let broken = world_auto_fracture_from_contact_forces(
            world,
            1.0,
            ids.as_mut_ptr(),
            ids.len() as u32,
        );
        println!("{broken} bodies broke");

        world_destroy(world);
    }
}

// The slot is borrowed and the next FFI call invalidates it, so copy it out now.
fn last_message() -> String {
    unsafe {
        let text = last_error_message();
        if text.is_null() {
            return String::new();
        }
        CStr::from_ptr(text).to_string_lossy().into_owned()
    }
}"##;

const EX_S11_C1: &str = r##"byte[] chunk = new byte[16 * 16 * 16];     // 0 = empty, non-zero = solid
long cb = colliderBuilderCreateVoxelBytes(chunk,
        16, 16, 16,                        // grid size on each axis
        0.5, 0.5, 0.5,                     // cell size (m)
        ox, oy, oz,                        // chunk origin
        0 /* mode */, 0 /* dynamic_body */, 0, 0);
long ground = worldInsertCollider(world, colliderBuilderBuild(cb));   // static: no parent body"##;

/// Fracture and voxels — a focused tutorial split out of the old examples chapter.
pub fn FractureVoxelTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-fracture-voxel", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tut-fv-tag") } }
                h1 { class: "page-title", { t!("tut-fv-title") } }
                p { class: "page-desc", { t!("tut-fv-desc") } }
            }
            div { class: "page-index", "T·7" }
        }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ex-s10-title") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { EX_S10_C1_C } } }
                    pre { "data-lang": "jni", code { { EX_S10_C1 } } }
                    pre { "data-lang": "ffm", code { { EX_S10_C1_FFM } } }
                    pre { "data-lang": "rust", code { { EX_S10_C1_RUST } } }
                }
                p { class: "p-muted", { t!("ex-s10-p2") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s11-title") } }
                div { class: "code-block",
                    pre { code { { EX_S11_C1 } } }
                }
                p { class: "p-muted", { t!("ex-s11-p2") } }
            }

        }
    }
}
