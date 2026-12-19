use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is parsed
// as a format string, so a brace in Java would start an interpolation. Every
// symbol below is a published entry of the C header and of the JNI surface.

const GR_S1_C1: &str = r##"// One granular body: gravity, grain radius, then the four contact parameters
long id = softGranularCreate(world,
        0, -9.81, 0,          // body acceleration, applied to every grain
        0.03,                 // particle_radius, checked and not stored
        900.0,                // normal_stiffness k_n (N/m)
        0.6,                  // normal_damping c_n (N*s/m)
        0.65,                 // friction mu, the Coulomb cap
        0.35);                // tangential_damping, 0..1
if (id < 0) throw new IllegalStateException("granularCreate: " + abiLastErrorCode());
int pile = (int) id;      // every other granular entry takes an int id

// Grains are appended one at a time and keep the index they were given
for (int ix = 0; ix < 32; ix++)
    for (int iz = 0; iz < 32; iz++)
        for (int iy = 0; iy < 3; iy++)
            if (softGranularAddParticle(world, pile,
                    -1.0 + ix * 0.065, 0.05 + iy * 0.065, -1.0 + iz * 0.065,
                    0, 0, 0,              // at rest
                    0.0005,               // mass (kg)
                    0.03)                 // radius (m), one per grain
                    < 0)
                throw new IllegalStateException("addParticle: " + abiLastErrorCode());"##;

const GR_S3_C1: &str = r##"// A floor for the bed: a voxel collider with no parent body is static
long ground = worldInsertCollider(world, colliderBuilderBuild(
        colliderBuilderCreateVoxelAabb(-4, -0.5, -4, 4, 0, 4,
                0.5, 0.5, 0.5,        // cell size (m)
                0,                    // mode
                0,                    // dynamic_body
                0, 0)));              // small_voxel_limit, mesh_voxel_limit
if (ground < 0) throw new IllegalStateException("ground: " + abiLastErrorCode());

// Collision coupling: one proxy ball per grain, built for the current count
if (!softGranularEnableCollision(world, pile, 0.03, 1))
    throw new IllegalStateException("coupling: " + abiLastErrorCode());

for (int f = 0; f < 240; f++)
    worldStep(world, 1.0 / 60.0);
    // sync the proxies, rigid step, read the contacted poses back, DEM integrate

// The manual hook: one body, one dt. Do not combine it with worldStep for the
// same body in the same frame, or that cloud advances twice.
if (!softGranularStep(world, pile, 1.0 / 120.0))
    throw new IllegalStateException("granularStep: " + abiLastErrorCode());"##;

const GR_S4_C1: &str = r##"// pane is the id fractureMeshBodyCreateWithVoronoi returned for the pre-cut shell
// (the scene below builds it): a fracture mesh body whose pieces now have a home
if (!fractureMeshBodyLinkGranularDebris(world, pane, pile,
        0.12,      // size_threshold: largest half-extent, metres
        0.0005,    // grain_mass, caller-chosen, not derived from the piece
        0.03))     // grain_radius, the same radius as the bed
    throw new IllegalStateException("debris link: " + abiLastErrorCode());

// Every trigger path routes through the link: manual, stress, fatigue, contact force
fractureMeshBodySetTrigger(world, pane, 1 /* stress intensity */, 1.0e6);
fractureMeshBodyTrigger(world, pane);        // or break it by hand

// Unlink: -1 in the granular id slot, and the remaining arguments are ignored
// fractureMeshBodyLinkGranularDebris(world, pane, -1, 0.0, 0.0, 0.0);"##;

const GR_S5_C1: &str = r##"// Per-body count: unsigned, 0xFFFFFFFF for an unknown id, and not mapped to -1
long grains = softGranularParticleCount(world, pile);
System.out.printf("grains in the pile: %d%n", grains);

// Sizing probe: capacity 0 writes nothing and still answers the real total
int total = softGranularReadParticles(world, pile, 0, 0, 0);
MemorySegment pos = arena.allocate(24L * total, 8);        // 3 doubles per grain
MemorySegment vel = arena.allocate(24L * total, 8);
softGranularReadParticles(world, pile, pos.address(), vel.address(), total);
// The return value is the total again, not the number copied into the buffers

// The break counter: bodies fractured by this call, and the queue is consumed
MemorySegment ids = arena.allocate(4L * 64);             // u32 ids, 64 slots
int broken = worldAutoFractureFromContactForces(world, 1.0, ids.address(), 64);
System.out.printf("%d bodies broken, %d grains%n", broken, total);"##;

const GR_S6_C1: &str = r##"// Complete scene: a sand bed, a brittle shell, and the small pieces feeding the bed
long world = worldCreate(0, -9.81, 0);

try (Arena arena = Arena.ofConfined()) {
    // 1. The pile: one DEM body, grain radius and the four contact parameters
    long id = softGranularCreate(world, 0, -9.81, 0, 0.03, 900.0, 0.6, 0.65, 0.35);
    if (id < 0) throw new IllegalStateException("granularCreate: " + abiLastErrorCode());
    int pile = (int) id;

    // 2. The bed: three layers of 32 by 32 grains, at rest
    for (int ix = 0; ix < 32; ix++)
        for (int iz = 0; iz < 32; iz++)
            for (int iy = 0; iy < 3; iy++)
                if (softGranularAddParticle(world, pile,
                        -1.0 + ix * 0.065, 0.05 + iy * 0.065, -1.0 + iz * 0.065,
                        0, 0, 0, 0.0005, 0.03) < 0)
                    throw new IllegalStateException("grain: " + abiLastErrorCode());

    // 3. Ground, then the coupling: one proxy ball per grain, built now
    long ground = worldInsertCollider(world, colliderBuilderBuild(
            colliderBuilderCreateVoxelAabb(-4, -0.5, -4, 4, 0, 4,
                    0.5, 0.5, 0.5, 0, 0, 0, 0)));
    if (ground < 0) throw new IllegalStateException("ground: " + abiLastErrorCode());
    if (!softGranularEnableCollision(world, pile, 0.03, 1))
        throw new IllegalStateException("coupling: " + abiLastErrorCode());

    // 4. The shell: a pane of glass, 64 Voronoi cells, FractureMaterial is 5 doubles
    MemorySegment material = arena.allocate(40);
    material.set(ValueLayout.JAVA_DOUBLE, 0, 50e9);        // youngs_modulus
    material.set(ValueLayout.JAVA_DOUBLE, 8, 0.25);        // poisson_ratio
    material.set(ValueLayout.JAVA_DOUBLE, 16, 1.2e6);      // fracture_toughness
    material.set(ValueLayout.JAVA_DOUBLE, 24, 120.0);      // surface_energy
    material.set(ValueLayout.JAVA_DOUBLE, 32, 2500.0);     // density
    MemorySegment seeds = arena.allocate(24L * 64);        // 64 Vec3 seeds
    for (int i = 0; i < 64; i++) {                         // deterministic, no RNG
        seeds.set(ValueLayout.JAVA_DOUBLE, 24L * i,      -0.4 + 0.1 * (i % 8));
        seeds.set(ValueLayout.JAVA_DOUBLE, 24L * i + 8,  -0.9 + 0.225 * (i / 8));
        seeds.set(ValueLayout.JAVA_DOUBLE, 24L * i + 16, 0.0);
    }
    long paneId = fractureMeshBodyCreateWithVoronoi(world,
            1 /* Cuboid */, 0.5, 1.0, 0.02, 0, 0, 1.5, 0,
            -0.5, -1.0, -0.02, 0.5, 1.0, 0.02,             // fracture bounds
            seeds.address(), 64, material.address(),
            1 /* connect_fragments */, 0.0 /* edge_shrink */);
    if (paneId < 0) throw new IllegalStateException("pane: " + abiLastErrorCode());
    int pane = (int) paneId;

    // 5. The routing: small pieces become grains, the rest stay rigid fragments
    if (!fractureMeshBodyLinkGranularDebris(world, pane, pile, 0.12, 0.0005, 0.03))
        throw new IllegalStateException("debris link: " + abiLastErrorCode());
    fractureMeshBodySetTrigger(world, pane, 1 /* stress intensity */, 1.0e6);

    // 6. Every frame: one step, then that step's break counter
    MemorySegment ids = arena.allocate(4L * 64);           // u32 ids, at most 64
    for (int f = 0; f < 240; f++) {
        worldStep(world, 1.0 / 60.0);
        int broken = worldAutoFractureFromContactForces(world, 1.0, ids.address(), 64);
        if (broken > 0)
            System.out.printf("frame %d: %d broken, %d grains%n",
                    f, broken, softGranularParticleCount(world, pile));
    }

    // 7. Where the pile ended up: probe the total, then read the positions
    int total = softGranularReadParticles(world, pile, 0, 0, 0);
    MemorySegment pos = arena.allocate(24L * total, 8);
    softGranularReadParticles(world, pile, pos.address(), 0, total);
    System.out.printf("pile: %d grains%n", total);
} finally {
    worldDestroy(world);
}"##;

const GR_S6_C1_FFM: &str = r##"// GranularSceneFfm.java — the same sand bed, shell and debris routing through
// C symbols; the struct layouts and abi_supports_ffm probe are the only contract.
package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class GranularSceneFfm {
    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            C_DOUBLE.withName("x"), C_DOUBLE.withName("y"), C_DOUBLE.withName("z"));
    private static final MemoryLayout AABB = MemoryLayout.structLayout(
            VEC3.withName("mins"), VEC3.withName("maxs"));
    // VoxelColliderOptions: u32 mode, one-byte Bool, three pad bytes, two u32.
    private static final MemoryLayout VOXELS = MemoryLayout.structLayout(
            JAVA_INT.withName("mode"), JAVA_BYTE.withName("dynamic_body"),
            MemoryLayout.paddingLayout(3),
            JAVA_INT.withName("small_voxel_limit"), JAVA_INT.withName("mesh_voxel_limit"));
    // ShapeDesc: u32 shape_type, four pad bytes, four f64.
    private static final MemoryLayout SHAPE = MemoryLayout.structLayout(
            JAVA_INT.withName("shape_type"), MemoryLayout.paddingLayout(4),
            C_DOUBLE.withName("a"), C_DOUBLE.withName("b"),
            C_DOUBLE.withName("c"), C_DOUBLE.withName("d"));
    // FractureMaterial: five f64 passed by value.
    private static final MemoryLayout MATERIAL = MemoryLayout.structLayout(
            C_DOUBLE.withName("youngs_modulus"), C_DOUBLE.withName("poisson_ratio"),
            C_DOUBLE.withName("fracture_toughness"), C_DOUBLE.withName("surface_energy"),
            C_DOUBLE.withName("density"));
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);  // struct Bool

    private static final Linker LINKER = Linker.nativeLinker();

    private static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    private static boolean ok(MemorySegment group) {
        return group.get(JAVA_BYTE, 0L) != 0;
    }

    private static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(C_DOUBLE, 0L, x);
        v.set(C_DOUBLE, 8L, y);
        v.set(C_DOUBLE, 16L, z);
        return v;
    }

    public static void main(String[] args) throws Throwable {
        // args[0] = mps_ffm probe cdylib, args[1] = world cdylib (libmps / mps.dll).
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(args[0]), arena);
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[1]), arena);

            MethodHandle supportsFfm = fn(probe, "abi_supports_ffm", FunctionDescriptor.of(BOOL));
            if (!ok((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)))
                throw new IllegalStateException("cdylib reports no FFM surface");

            MethodHandle worldCreate = fn(lib, "world_create", FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle worldStep = fn(lib, "world_step", FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
            MethodHandle worldDestroy = fn(lib, "world_destroy", FunctionDescriptor.ofVoid(ADDRESS));
            MethodHandle lastCode = fn(lib, "last_error_code", FunctionDescriptor.of(JAVA_INT));

            MethodHandle granularCreate = fn(lib, "granular_create",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE));
            MethodHandle granularAdd = fn(lib, "granular_add_particle",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE));
            MethodHandle granularCount = fn(lib, "granular_particle_count",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));
            MethodHandle granularRead = fn(lib, "granular_read_particles",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, ADDRESS, ADDRESS, JAVA_INT));
            MethodHandle enableCollision = fn(lib, "granular_enable_collision",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE, BOOL));
            MethodHandle voxelAabb = fn(lib, "collider_builder_create_voxel_aabb",
                    FunctionDescriptor.of(ADDRESS, AABB, C_DOUBLE, C_DOUBLE, C_DOUBLE, VOXELS));
            MethodHandle colliderBuild = fn(lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertCollider = fn(lib, "world_insert_collider",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle voronoi = fn(lib, "fracture_mesh_body_create_with_voronoi",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, SHAPE, VEC3, VEC3, VEC3,
                            ADDRESS, JAVA_INT, MATERIAL, BOOL, C_DOUBLE));
            MethodHandle linkDebris = fn(lib, "fracture_mesh_body_link_granular_debris",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE));
            MethodHandle setTrigger = fn(lib, "fracture_mesh_body_set_trigger",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, C_DOUBLE));
            MethodHandle autoFracture = fn(lib, "world_auto_fracture_from_contact_forces",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, C_DOUBLE, ADDRESS, JAVA_INT));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));
            try {
                // 1. The pile: one DEM body, grain radius and the four contact parameters.
                int pile = (int) granularCreate.invokeExact(world, vec(arena, 0.0, -9.81, 0.0),
                        0.03, 900.0, 0.6, 0.65, 0.35);
                if (pile < 0)
                    throw new IllegalStateException("granularCreate: " + (int) lastCode.invokeExact());

                // 2. The bed: three layers of 32 by 32 grains, at rest.
                for (int ix = 0; ix < 32; ix++)
                    for (int iz = 0; iz < 32; iz++)
                        for (int iy = 0; iy < 3; iy++)
                            if ((int) granularAdd.invokeExact(world, pile,
                                    -1.0 + ix * 0.065, 0.05 + iy * 0.065, -1.0 + iz * 0.065,
                                    0.0, 0.0, 0.0, 0.0005, 0.03) < 0)
                                throw new IllegalStateException("grain: " + (int) lastCode.invokeExact());

                // 3. Ground, then the coupling: one proxy ball per grain, built now.
                MemorySegment aabb = arena.allocate(AABB);
                aabb.set(C_DOUBLE, 0L, -4.0);          // mins
                aabb.set(C_DOUBLE, 8L, -0.5);
                aabb.set(C_DOUBLE, 16L, -4.0);
                aabb.set(C_DOUBLE, 24L, 4.0);          // maxs
                aabb.set(C_DOUBLE, 32L, 0.0);
                aabb.set(C_DOUBLE, 40L, 4.0);
                MemorySegment options = arena.allocate(VOXELS);
                options.set(JAVA_INT, 0L, 0);          // mode
                options.set(JAVA_BYTE, 4L, (byte) 0);  // dynamic_body
                options.set(JAVA_INT, 8L, 0);          // small_voxel_limit
                options.set(JAVA_INT, 12L, 0);         // mesh_voxel_limit
                long ground = (long) insertCollider.invokeExact(world,
                        (MemorySegment) colliderBuild.invokeExact((MemorySegment) voxelAabb.invokeExact(
                                aabb, 0.5, 0.5, 0.5, options)));
                if (ground == 0L)
                    throw new IllegalStateException("ground: " + (int) lastCode.invokeExact());

                MemorySegment on = arena.allocate(BOOL);
                on.set(JAVA_BYTE, 0L, (byte) 1);
                if (!ok((MemorySegment) enableCollision.invokeExact(
                        (SegmentAllocator) arena, world, pile, 0.03, on)))
                    throw new IllegalStateException("coupling: " + (int) lastCode.invokeExact());

                // 4. The shell: a pane of glass, 64 Voronoi cells, FractureMaterial 5 doubles.
                MemorySegment material = arena.allocate(MATERIAL);
                material.set(C_DOUBLE, 0L, 50e9);      // youngs_modulus
                material.set(C_DOUBLE, 8L, 0.25);      // poisson_ratio
                material.set(C_DOUBLE, 16L, 1.2e6);    // fracture_toughness
                material.set(C_DOUBLE, 24L, 120.0);    // surface_energy
                material.set(C_DOUBLE, 32L, 2500.0);   // density
                MemorySegment seeds = arena.allocate(24L * 64);
                for (int i = 0; i < 64; i++) {         // deterministic, no RNG
                    seeds.set(C_DOUBLE, 24L * i,      -0.4 + 0.1 * (i % 8));
                    seeds.set(C_DOUBLE, 24L * i + 8,  -0.9 + 0.225 * (i / 8));
                    seeds.set(C_DOUBLE, 24L * i + 16, 0.0);
                }
                MemorySegment shape = arena.allocate(SHAPE);
                shape.set(JAVA_INT, 0L, 1);            // ShapeType_Cuboid
                shape.set(C_DOUBLE, 8L, 0.5);
                shape.set(C_DOUBLE, 16L, 1.0);
                shape.set(C_DOUBLE, 24L, 0.02);
                shape.set(C_DOUBLE, 32L, 0.0);
                int pane = (int) voronoi.invokeExact(world, shape,
                        vec(arena, 0.0, 0.0, 1.5),
                        vec(arena, -0.5, -1.0, -0.02), vec(arena, 0.5, 1.0, 0.02),
                        seeds, 64, material, on, 0.0);
                if (pane < 0)
                    throw new IllegalStateException("pane: " + (int) lastCode.invokeExact());

                // 5. The routing: small pieces become grains, the rest stay rigid fragments.
                if (!ok((MemorySegment) linkDebris.invokeExact(
                        (SegmentAllocator) arena, world, pane, pile, 0.12, 0.0005, 0.03)))
                    throw new IllegalStateException("debris link: " + (int) lastCode.invokeExact());
                if (!ok((MemorySegment) setTrigger.invokeExact(
                        (SegmentAllocator) arena, world, pane, 1, 1.0e6)))
                    throw new IllegalStateException("trigger: " + (int) lastCode.invokeExact());

                // 6. Every frame: one step, then that step's break counter.
                MemorySegment ids = arena.allocate(4L * 64);
                for (int f = 0; f < 240; f++) {
                    worldStep.invokeExact(world, 1.0 / 60.0);
                    int broken = (int) autoFracture.invokeExact(world, 1.0, ids, 64);
                    if (broken > 0)
                        System.out.printf("frame %d: %d broken, %d grains%n",
                                f, broken, (int) granularCount.invokeExact(world, pile));
                }

                // 7. Where the pile ended up: probe the total, then read the positions.
                int total = (int) granularRead.invokeExact(world, pile,
                        MemorySegment.NULL, MemorySegment.NULL, 0);
                MemorySegment pos = arena.allocate(24L * total, 8);
                int copied = (int) granularRead.invokeExact(world, pile, pos, MemorySegment.NULL, total);
                System.out.printf("pile: %d grains%n", total);
            } finally {
                worldDestroy.invokeExact(world);
            }
        }
    }
}"##;

/// Granular (DEM) debris — a sand pile that receives the small pieces of a fracture.
///
/// Prose lives in `i18n/locales/*.ftl` (`gr-*`); the code lives in the constants
/// above so a snippet can never be mangled by the i18n pipeline.
pub fn GranularTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-granular", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("gr-tag") } }
                h1 { class: "page-title", { t!("gr-title") } }
                p { class: "page-desc", { t!("gr-desc") } }
            }
            div { class: "page-index", "T·19" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("gr-intro") } }
        }

        // ── 1. The body and its grains ──────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("gr-s1-title") } }
            p { class: "p-lead", { t!("gr-s1-p1") } }
            div { class: "code-block",
                pre { code { { GR_S1_C1 } } }
            }
            p { class: "p-muted", { t!("gr-s1-p2") } }
            p { class: "p-muted", { t!("gr-s1-p3") } }
        }

        // ── 2. The arguments ────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("gr-s2-title") } }
            p { class: "p-lead", { t!("gr-s2-p1") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("gr-s2-t-h1") } }
                        th { { t!("gr-s2-t-h2") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("gr-s2-t-r1c1") } }
                            td { { t!("gr-s2-t-r1c2") } }
                        }
                        tr {
                            td { { t!("gr-s2-t-r2c1") } }
                            td { { t!("gr-s2-t-r2c2") } }
                        }
                        tr {
                            td { { t!("gr-s2-t-r3c1") } }
                            td { { t!("gr-s2-t-r3c2") } }
                        }
                        tr {
                            td { { t!("gr-s2-t-r4c1") } }
                            td { { t!("gr-s2-t-r4c2") } }
                        }
                        tr {
                            td { { t!("gr-s2-t-r5c1") } }
                            td { { t!("gr-s2-t-r5c2") } }
                        }
                        tr {
                            td { { t!("gr-s2-t-r6c1") } }
                            td { { t!("gr-s2-t-r6c2") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("gr-s2-p2") } }
            p { class: "p-muted", { t!("gr-s2-p3") } }
        }

        // ── 3. The step ─────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("gr-s3-title") } }
            p { class: "p-lead", { t!("gr-s3-p1") } }
            div { class: "code-block",
                pre { code { { GR_S3_C1 } } }
            }
            p { class: "p-muted", { t!("gr-s3-p2") } }
            p { class: "p-muted", { t!("gr-s3-p3") } }
            p { class: "p-muted", { t!("gr-s3-p4") } }
        }

        // ── 4. Debris routing ───────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("gr-s4-title") } }
            p { class: "p-lead", { t!("gr-s4-p1") } }
            div { class: "code-block",
                pre { code { { GR_S4_C1 } } }
            }
            p { class: "p-muted", { t!("gr-s4-p2") } }
            p { class: "p-muted", { t!("gr-s4-p3") } }
            p { class: "p-muted", { t!("gr-s4-p4") } }
        }

        // ── 5. Counters ─────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("gr-s5-title") } }
            p { class: "p-lead", { t!("gr-s5-p1") } }
            div { class: "code-block",
                pre { code { { GR_S5_C1 } } }
            }
            p { class: "p-muted", { t!("gr-s5-p2") } }
            p { class: "p-muted", { t!("gr-s5-p3") } }
        }

        // ── 6. The complete scene ───────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("gr-s6-title") } }
            p { class: "p-lead", { t!("gr-s6-p1") } }
            // No C frame: the complete program is the Java JNI surface itself.
            div { class: "code-lang-group",
                pre { "data-lang": "jni", code { { GR_S6_C1 } } }
                pre { "data-lang": "ffm", code { { GR_S6_C1_FFM } } }
            }
        }

        }
    }
}
