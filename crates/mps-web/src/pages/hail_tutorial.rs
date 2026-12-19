use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is
// parsed as a format string, so a brace in Java or C would start an
// interpolation. Every C name below is grepped from
// `crates/mps-core/include/rigid_body.h` (disaster_add_hail at 6244,
// disaster_apply_forces at 6330, fracture_mesh_body_enable_impact_damage at
// 8064, fracture_mesh_body_get_impact_damage at 8080,
// fracture_mesh_body_is_fractured at 8036,
// fracture_mesh_body_link_granular_debris at 8135, granular_create at 8220,
// granular_particle_count at 8255), every Java name is the `jni!` entry in
// `crates/mps-jni/src`, and every physical number is computed from
// `mps_formula::disasters` (G0 = 9.80665 m/s2, ice 917 kg/m3, air 1.225
// kg/m3, hail drag coefficient 0.47).

const HD_SCENE: &str = r##"// One row of four fracture-mesh panels under a hail cell
long world = worldCreate(0, 0, 0);   // zero gravity: the damage ledger is hail only

// Static ground slab, 40 m x 40 m, top face at y = 0
long ground = worldInsertCollider(world, colliderBuilderBuild(
        colliderBuilderCreateObb(0, -0.5, 0, 20, 0.5, 20, 0, 0, 0, 1)));
if (ground < 0) throw new IllegalStateException("ground: " + abiLastErrorCode());

// FractureMaterial: five doubles in the order the JNI entry reads them
MemorySegment material = arena.allocate(40);
material.set(ValueLayout.JAVA_DOUBLE, 0, 50e9);        // youngs_modulus (Pa)
material.set(ValueLayout.JAVA_DOUBLE, 8, 0.25);        // poisson_ratio
material.set(ValueLayout.JAVA_DOUBLE, 16, 1.2e6);      // fracture_toughness
material.set(ValueLayout.JAVA_DOUBLE, 24, 120.0);      // surface_energy
material.set(ValueLayout.JAVA_DOUBLE, 32, 2500.0);     // density (kg/m3)

int[] panels = new int[4];
MemorySegment seeds = arena.allocate(24L * 216);       // 216 Vec3 seeds, body-local
MemorySegment outId = arena.allocate(4);               // u32 out slot

for (int p = 0; p < 4; p++) {
    // 12 seeds across the 2 m width, 18 along the 3 m depth, on the mid-plane
    for (int s = 0; s < 216; s++) {
        int ix = s % 12, iz = s / 12;
        seeds.set(ValueLayout.JAVA_DOUBLE, 24L * s,      -1.0 + 2.0 * (ix + 0.5) / 12.0);
        seeds.set(ValueLayout.JAVA_DOUBLE, 24L * s + 8,   0.0);
        seeds.set(ValueLayout.JAVA_DOUBLE, 24L * s + 16, -1.5 + 3.0 * (iz + 0.5) / 18.0);
    }

    long raw = fractureMeshBodyCreateWithVoronoi(world,
            1 /* Cuboid */, 1.0, 0.04, 1.5, 0,          // half extents: 2 m x 0.08 m x 3 m
            -4.5 + p * 3.0, 0.04, 0,                    // laid flat, bottom face on the ground
            -1.0, -0.04, -1.5, 1.0, 0.04, 1.5,          // local bounds of the cut
            seeds.address(), 216, material.address(),
            1 /* connect_fragments */, 0.05 /* edge_shrink */);
    // This entry answers u32::MAX on failure, so the Java long is 4294967295
    if (raw == 0xFFFFFFFFL) throw new IllegalStateException("panel: " + abiLastErrorCode());
    panels[p] = (int) raw;                              // every other entry takes an int id

    // Per-panel ledger: damage per N s, and the damage value that fractures the body
    if (!fractureMeshBodyEnableImpactDamage(world, panels[p], 1.0e-4, 1.0))
        throw new IllegalStateException("impact damage: " + abiLastErrorCode());
}

// One hail cell: a 7.5 m disc, 100 expected impacts per m2 per second, 6 cm stones
if (disasterAddHail(world, 0, 0, 0, 7.5, 100.0, 0.03, outId.address()) != 0)
    throw new IllegalStateException("hail: " + abiLastErrorCode());
int hail = outId.get(ValueLayout.JAVA_INT, 0);"##;

const HD_FORMULA: &str = r##"use mps_formula::disasters::{
    hail_impulse, hail_kinetic_energy, hail_mass, hail_terminal_velocity, ICE_DENSITY,
};

let r = 0.03;                                                   // the cell's hail_radius
let m = hail_mass(r, ICE_DENSITY);                              // 0.1037 kg
let vt = hail_terminal_velocity(r, ICE_DENSITY, 1.225, 0.47);   // 35.35 m/s
let j = hail_impulse(m, vt);                                    // 3.666 N s
let e = hail_kinetic_energy(m, vt);                             // 64.8 J

// The core hail path calls the same three functions per stone: mass from
// ICE_DENSITY, terminal speed from the caller's air density and 0.47, then
// mass times speed. The world gravity is not an input to any of them."##;

const HD_READ: &str = r##"// The read-back: one f64 out slot, a boolean status, and a separate state flag
MemorySegment damage = arena.allocate(8);

for (int p = 0; p < panels.length; p++) {
    if (!fractureMeshBodyGetImpactDamage(world, panels[p], damage.address()))
        throw new IllegalStateException("damage: " + abiLastErrorCode());

    double d = damage.get(ValueLayout.JAVA_DOUBLE, 0);
    boolean broken = fractureMeshBodyIsFractured(world, panels[p]);

    // The read stays legal after the break: the value then stops at the trigger level
    System.out.printf("panel %d: damage %.4f, ratio %.3f, broken %b%n",
            p, d, d / 1.0, broken);
}"##;

const HD_STATS: &str = r##"// One row per second: the mean of the four per-panel damage ratios
MemorySegment damage = arena.allocate(8);
MemorySegment outBodies = arena.allocate(4);    // u32: bodies that received wind force
MemorySegment outImpacts = arena.allocate(4);   // u32: hail impulses in this call

for (int f = 0; f < 600; f++) {
    if (disasterAdvance(world, 1.0 / 60.0) != 0)
        throw new IllegalStateException("advance: " + abiLastErrorCode());
    if (disasterApplyForces(world, 1.225, 1.0, 6.0, 1.0 / 60.0, 1,
            outBodies.address(), outImpacts.address()) != 0)
        throw new IllegalStateException("apply: " + abiLastErrorCode());
    worldStep(world, 1.0 / 60.0);

    if (f % 60 != 0) continue;

    double sum = 0.0;
    int broken = 0;
    for (int p = 0; p < panels.length; p++) {
        if (!fractureMeshBodyGetImpactDamage(world, panels[p], damage.address()))
            throw new IllegalStateException("damage: " + abiLastErrorCode());
        sum += damage.get(ValueLayout.JAVA_DOUBLE, 0);   // threshold is 1.0, so this is the ratio
        if (fractureMeshBodyIsFractured(world, panels[p])) broken++;
    }
    System.out.printf("t=%4.1f s mean ratio %.3f, broken %d, impacts %d%n",
            f / 60.0, sum / panels.length, broken,
            outImpacts.get(ValueLayout.JAVA_INT, 0));
}"##;

const HD_DEBRIS: &str = r##"// A DEM body with no initial grains: it exists to receive the small pieces
long debrisId = softGranularCreate(world, 0, 0, 0,   // gravity zero, like the world
        0.02,            // particle_radius (m)
        900.0,           // normal_stiffness (N/m)
        0.6,             // normal_damping (N*s/m)
        0.65,            // friction
        0.35);           // tangential_damping, 0..1
if (debrisId < 0) throw new IllegalStateException("debris: " + abiLastErrorCode());
int debris = (int) debrisId;

// Link every panel before any trigger: the route is read when the fracture runs
for (int p = 0; p < panels.length; p++)
    if (!fractureMeshBodyLinkGranularDebris(world, panels[p], debris,
            0.12,        // size_threshold: largest fragment half-extent, metres
            0.0005,      // grain_mass (kg), caller-chosen
            0.02))       // grain_radius (m), the same radius as the DEM body
        throw new IllegalStateException("debris link: " + abiLastErrorCode());

// Unlink with -1 in the granular slot; the remaining arguments are then ignored
// fractureMeshBodyLinkGranularDebris(world, panels[0], -1, 0.0, 0.0, 0.0);

// After the breaks: how many grains the body received
System.out.printf("grains in the debris body: %d%n",
        softGranularParticleCount(world, debris));"##;

const HD_ALL: &str = r##"// Complete scene: four panels, one hail cell, 600 steps, damage statistics each second.
public static void main(String[] args) {
    System.load(args[0]);                              // libmps.so / mps.dll / libmps.dylib

    long world = worldCreate(0, 0, 0);                 // zero gravity: hail load is the whole ledger

    try (Arena arena = Arena.ofConfined()) {
        // 1. Static ground, 40 m x 40 m, top face at y = 0
        long ground = worldInsertCollider(world, colliderBuilderBuild(
                colliderBuilderCreateObb(0, -0.5, 0, 20, 0.5, 20, 0, 0, 0, 1)));
        if (ground < 0) throw new IllegalStateException("ground: " + abiLastErrorCode());

        // 2. The DEM body that receives the small fragments
        long debrisId = softGranularCreate(world, 0, 0, 0, 0.02, 900.0, 0.6, 0.65, 0.35);
        if (debrisId < 0) throw new IllegalStateException("debris: " + abiLastErrorCode());
        int debris = (int) debrisId;

        // 3. Four 2 m x 0.08 m x 3 m panels, each cut into 216 Voronoi cells
        MemorySegment material = arena.allocate(40);
        material.set(ValueLayout.JAVA_DOUBLE, 0, 50e9);        // youngs_modulus (Pa)
        material.set(ValueLayout.JAVA_DOUBLE, 8, 0.25);        // poisson_ratio
        material.set(ValueLayout.JAVA_DOUBLE, 16, 1.2e6);      // fracture_toughness
        material.set(ValueLayout.JAVA_DOUBLE, 24, 120.0);      // surface_energy
        material.set(ValueLayout.JAVA_DOUBLE, 32, 2500.0);     // density (kg/m3)

        int[] panels = new int[4];
        MemorySegment seeds = arena.allocate(24L * 216);
        for (int p = 0; p < 4; p++) {
            for (int s = 0; s < 216; s++) {
                int ix = s % 12, iz = s / 12;
                seeds.set(ValueLayout.JAVA_DOUBLE, 24L * s,      -1.0 + 2.0 * (ix + 0.5) / 12.0);
                seeds.set(ValueLayout.JAVA_DOUBLE, 24L * s + 8,   0.0);
                seeds.set(ValueLayout.JAVA_DOUBLE, 24L * s + 16, -1.5 + 3.0 * (iz + 0.5) / 18.0);
            }
            long raw = fractureMeshBodyCreateWithVoronoi(world,
                    1 /* Cuboid */, 1.0, 0.04, 1.5, 0,
                    -4.5 + p * 3.0, 0.04, 0,
                    -1.0, -0.04, -1.5, 1.0, 0.04, 1.5,
                    seeds.address(), 216, material.address(), 1, 0.05);
            if (raw == 0xFFFFFFFFL)
                throw new IllegalStateException("panel: " + abiLastErrorCode());
            panels[p] = (int) raw;

            // The ledger is installed before the first step; there is no disable entry
            if (!fractureMeshBodyEnableImpactDamage(world, panels[p], 1.0e-4, 1.0))
                throw new IllegalStateException("impact damage: " + abiLastErrorCode());
            if (!fractureMeshBodyLinkGranularDebris(world, panels[p], debris, 0.12, 0.0005, 0.02))
                throw new IllegalStateException("debris link: " + abiLastErrorCode());
        }

        // 4. One hail cell over the row: 7.5 m disc, 100 impacts per m2 per second, 6 cm stones
        MemorySegment outId = arena.allocate(4);
        if (disasterAddHail(world, 0, 0, 0, 7.5, 100.0, 0.03, outId.address()) != 0)
            throw new IllegalStateException("hail: " + abiLastErrorCode());
        int hail = outId.get(ValueLayout.JAVA_INT, 0);

        // 5. 600 frames of 1/60 s; a statistics line every second
        MemorySegment damage = arena.allocate(8);
        MemorySegment outBodies = arena.allocate(4);
        MemorySegment outImpacts = arena.allocate(4);
        double dt = 1.0 / 60.0;

        for (int f = 0; f < 600; f++) {
            if (disasterAdvance(world, dt) != 0)
                throw new IllegalStateException("advance: " + abiLastErrorCode());
            if (disasterApplyForces(world, 1.225, 1.0, 6.0, dt, 1,
                    outBodies.address(), outImpacts.address()) != 0)
                throw new IllegalStateException("apply: " + abiLastErrorCode());
            worldStep(world, dt);

            if (f % 60 != 0) continue;

            double sum = 0.0;
            int broken = 0;
            for (int p = 0; p < 4; p++) {
                if (!fractureMeshBodyGetImpactDamage(world, panels[p], damage.address()))
                    throw new IllegalStateException("damage: " + abiLastErrorCode());
                sum += damage.get(ValueLayout.JAVA_DOUBLE, 0);
                if (fractureMeshBodyIsFractured(world, panels[p])) broken++;
            }
            System.out.printf("t=%4.1f s mean ratio %.3f, broken %d, impacts %d, grains %d%n",
                    f * dt, sum / 4.0, broken,
                    outImpacts.get(ValueLayout.JAVA_INT, 0),
                    softGranularParticleCount(world, debris));
        }

        // Tear down: the source first, the world last
        if (disasterRemove(world, hail) != 0)
            throw new IllegalStateException("remove: " + abiLastErrorCode());
    } finally {
        worldDestroy(world);
    }
}"##;

// Java 22 FFM: the same scene, every rigid-body entry resolved by its C symbol.
const HD_ALL_FFM: &str = r##"package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

/** The complete hail scene with no binding layer. */
public final class HailFfm {
    private static final Linker LINKER = Linker.nativeLinker();

    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("x"), JAVA_DOUBLE.withName("y"), JAVA_DOUBLE.withName("z"));
    private static final MemoryLayout QUAT = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("i"), JAVA_DOUBLE.withName("j"),
            JAVA_DOUBLE.withName("k"), JAVA_DOUBLE.withName("w"));
    private static final MemoryLayout OBB = MemoryLayout.structLayout(
            VEC3.withName("center"), VEC3.withName("half_extents"), QUAT.withName("rotation"));
    // struct ShapeDesc: u32 shape_type, four f64 after the 4-byte pad = 40 bytes.
    private static final MemoryLayout SHAPE = MemoryLayout.structLayout(
            JAVA_INT.withName("shape_type"), MemoryLayout.paddingLayout(4),
            JAVA_DOUBLE.withName("a"), JAVA_DOUBLE.withName("b"),
            JAVA_DOUBLE.withName("c"), JAVA_DOUBLE.withName("d"));
    // struct FractureMaterial: five f64, 40 bytes.
    private static final MemoryLayout MATERIAL = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("youngs_modulus"), JAVA_DOUBLE.withName("poisson_ratio"),
            JAVA_DOUBLE.withName("fracture_toughness"), JAVA_DOUBLE.withName("surface_energy"),
            JAVA_DOUBLE.withName("density"));

    private static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    private static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(JAVA_DOUBLE, 0, x);
        v.set(JAVA_DOUBLE, 8, y);
        v.set(JAVA_DOUBLE, 16, z);
        return v;
    }

    public static void main(String[] args) throws Throwable {
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[0]), arena);

            MethodHandle supports = fn(lib, "abi_supports_ffm", FunctionDescriptor.of(JAVA_BYTE));
            if ((byte) supports.invokeExact() != 1)
                throw new IllegalStateException("cdylib reports no FFM surface");

            MethodHandle worldCreate = fn(lib, "world_create", FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle worldDestroy = fn(lib, "world_destroy", FunctionDescriptor.ofVoid(ADDRESS));
            MethodHandle worldStep = fn(lib, "world_step",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_DOUBLE));
            MethodHandle insertCollider = fn(lib, "world_insert_collider",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle obbBuilder = fn(lib, "collider_builder_create_obb",
                    FunctionDescriptor.of(ADDRESS, OBB));
            MethodHandle colliderBuild = fn(lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle granularCreate = fn(lib, "granular_create",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle voronoi = fn(lib, "fracture_mesh_body_create_with_voronoi",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, SHAPE, VEC3, VEC3, VEC3,
                            ADDRESS, JAVA_INT, MATERIAL, JAVA_BYTE, JAVA_DOUBLE));
            MethodHandle enableDamage = fn(lib, "fracture_mesh_body_enable_impact_damage",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle linkDebris = fn(lib, "fracture_mesh_body_link_granular_debris",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT, JAVA_INT,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle addHail = fn(lib, "disaster_add_hail",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, ADDRESS));
            MethodHandle advance = fn(lib, "disaster_advance",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_DOUBLE));
            MethodHandle applyForces = fn(lib, "disaster_apply_forces",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_BYTE, ADDRESS, ADDRESS));
            MethodHandle getDamage = fn(lib, "fracture_mesh_body_get_impact_damage",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT, ADDRESS));
            MethodHandle isFractured = fn(lib, "fracture_mesh_body_is_fractured",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            MethodHandle particleCount = fn(lib, "granular_particle_count",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));
            MethodHandle remove = fn(lib, "disaster_remove",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            MethodHandle lastError = fn(lib, "last_error_code", FunctionDescriptor.of(JAVA_INT));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, 0.0, 0.0));
            if (world.address() == 0) throw new IllegalStateException("world_create");
            try {
                // 1. Static ground, 40 m x 40 m, top face at y = 0.
                MemorySegment groundObb = arena.allocate(OBB);
                groundObb.set(JAVA_DOUBLE, 0, 0.0);
                groundObb.set(JAVA_DOUBLE, 8, -0.5);
                groundObb.set(JAVA_DOUBLE, 16, 0.0);
                groundObb.set(JAVA_DOUBLE, 24, 20.0);
                groundObb.set(JAVA_DOUBLE, 32, 0.5);
                groundObb.set(JAVA_DOUBLE, 40, 20.0);
                groundObb.set(JAVA_DOUBLE, 48, 0.0);
                groundObb.set(JAVA_DOUBLE, 56, 0.0);
                groundObb.set(JAVA_DOUBLE, 64, 0.0);
                groundObb.set(JAVA_DOUBLE, 72, 1.0);
                long ground = (long) insertCollider.invokeExact(world,
                        (MemorySegment) colliderBuild.invokeExact(
                                (MemorySegment) obbBuilder.invokeExact(groundObb)));
                if (ground == 0L) throw new IllegalStateException("ground");

                // 2. The DEM body that receives the small fragments.
                int debris = (int) granularCreate.invokeExact(world, vec(arena, 0.0, 0.0, 0.0),
                        0.02, 900.0, 0.6, 0.65, 0.35);
                if (debris == -1) throw new IllegalStateException("debris");

                // 3. Four 2 m x 0.08 m x 3 m panels, each cut into 216 Voronoi cells.
                MemorySegment material = arena.allocate(MATERIAL);
                material.set(JAVA_DOUBLE, 0, 50e9);        // youngs_modulus (Pa)
                material.set(JAVA_DOUBLE, 8, 0.25);        // poisson_ratio
                material.set(JAVA_DOUBLE, 16, 1.2e6);      // fracture_toughness
                material.set(JAVA_DOUBLE, 24, 120.0);      // surface_energy
                material.set(JAVA_DOUBLE, 32, 2500.0);     // density (kg/m3)

                MemorySegment shape = arena.allocate(SHAPE);
                shape.set(JAVA_INT, 0, 1);                 // ShapeType_Cuboid
                shape.set(JAVA_DOUBLE, 8, 1.0);            // half extents, 2 m x 0.08 m x 3 m
                shape.set(JAVA_DOUBLE, 16, 0.04);
                shape.set(JAVA_DOUBLE, 24, 1.5);

                int[] panels = new int[4];
                MemorySegment seeds = arena.allocate(24L * 216);
                for (int p = 0; p < 4; p++) {
                    for (int s = 0; s < 216; s++) {
                        int ix = s % 12, iz = s / 12;
                        seeds.set(JAVA_DOUBLE, 24L * s,      -1.0 + 2.0 * (ix + 0.5) / 12.0);
                        seeds.set(JAVA_DOUBLE, 24L * s + 8,   0.0);
                        seeds.set(JAVA_DOUBLE, 24L * s + 16, -1.5 + 3.0 * (iz + 0.5) / 18.0);
                    }
                    int raw = (int) voronoi.invokeExact(world, shape,
                            vec(arena, -4.5 + p * 3.0, 0.04, 0.0),
                            vec(arena, -1.0, -0.04, -1.5),
                            vec(arena, 1.0, 0.04, 1.5),
                            seeds, 216, material, (byte) 1, 0.05);
                    if (raw == -1) throw new IllegalStateException("panel " + p);
                    panels[p] = raw;

                    // The ledger is installed before the first step; there is no disable entry.
                    if ((byte) enableDamage.invokeExact(world, panels[p], 1.0e-4, 1.0) == 0)
                        throw new IllegalStateException("impact damage " + p);
                    if ((byte) linkDebris.invokeExact(world, panels[p], debris, 0.12, 0.0005, 0.02) == 0)
                        throw new IllegalStateException("debris link " + p);
                }

                // 4. One hail cell over the row: 7.5 m disc, 100 impacts per m2 per second.
                MemorySegment outId = arena.allocate(4);
                if ((byte) addHail.invokeExact(world, vec(arena, 0.0, 0.0, 0.0),
                        7.5, 100.0, 0.03, outId) != 0)
                    throw new IllegalStateException("hail");
                int hail = outId.get(JAVA_INT, 0);

                // 5. 600 frames of 1/60 s; a statistics line every second.
                MemorySegment damage = arena.allocate(8);
                MemorySegment outBodies = arena.allocate(4);
                MemorySegment outImpacts = arena.allocate(4);
                double dt = 1.0 / 60.0;
                for (int f = 0; f < 600; f++) {
                    if ((byte) advance.invokeExact(world, dt) != 0)
                        throw new IllegalStateException("advance");
                    if ((byte) applyForces.invokeExact(world, 1.225, 1.0, 6.0, dt,
                            (byte) 1, outBodies, outImpacts) != 0)
                        throw new IllegalStateException("apply forces");
                    worldStep.invokeExact(world, dt);

                    if (f % 60 != 0) continue;

                    double sum = 0.0;
                    int broken = 0;
                    for (int p = 0; p < 4; p++) {
                        if ((byte) getDamage.invokeExact(world, panels[p], damage) == 0)
                            throw new IllegalStateException("damage " + p);
                        sum += damage.get(JAVA_DOUBLE, 0);   // threshold 1.0: the ratio
                        if ((byte) isFractured.invokeExact(world, panels[p]) != 0) broken++;
                    }
                    System.out.printf(
                            "t=%4.1f s mean ratio %.3f, broken %d, impacts %d, grains %d%n",
                            f * dt, sum / 4.0, broken,
                            outImpacts.get(JAVA_INT, 0),
                            (int) particleCount.invokeExact(world, debris));
                }

                // Tear down: the source first, the world last.
                if ((byte) remove.invokeExact(world, hail) != 0)
                    throw new IllegalStateException("remove " + (int) lastError.invokeExact());
            } finally {
                worldDestroy.invokeExact(world);
            }
        }
    }
}"##;

/// Hail damage statistics — a hail source over a row of fracture-mesh panels.
///
/// Prose lives in `i18n/locales/*.ftl` (`hd-*`); the code lives in the
/// constants above so a snippet can never be mangled by the i18n pipeline.
/// Every C entry named here is a line in the generated header, every Java
/// name is the matching `jni!` method, and the physical numbers come from the
/// formula crate rather than from the page.
pub fn HailTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-hail", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("hd-tag") } }
                h1 { class: "page-title", { t!("hd-title") } }
                p { class: "page-desc", { t!("hd-desc") } }
            }
            div { class: "page-index", "T·39" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("hd-intro") } }
        }

        // ── 1. The panels and the hail cell ─────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("hd-s1-title") } }
            p { class: "p-lead", { t!("hd-s1-p1") } }
            p { class: "p-muted", { t!("hd-s1-p2") } }
            p { class: "p-muted", { t!("hd-s1-p3") } }
            div { class: "code-block",
                pre { code { { HD_SCENE } } }
            }
        }

        // ── 2. What one stone carries ───────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("hd-s2-title") } }
            p { class: "p-lead", { t!("hd-s2-p1") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("hd-s2-t-h1") } }
                        th { { t!("hd-s2-t-h2") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("hd-s2-t-r1c1") } }
                            td { { t!("hd-s2-t-r1c2") } }
                        }
                        tr {
                            td { { t!("hd-s2-t-r2c1") } }
                            td { { t!("hd-s2-t-r2c2") } }
                        }
                        tr {
                            td { { t!("hd-s2-t-r3c1") } }
                            td { { t!("hd-s2-t-r3c2") } }
                        }
                        tr {
                            td { { t!("hd-s2-t-r4c1") } }
                            td { { t!("hd-s2-t-r4c2") } }
                        }
                        tr {
                            td { { t!("hd-s2-t-r5c1") } }
                            td { { t!("hd-s2-t-r5c2") } }
                        }
                        tr {
                            td { { t!("hd-s2-t-r6c1") } }
                            td { { t!("hd-s2-t-r6c2") } }
                        }
                        tr {
                            td { { t!("hd-s2-t-r7c1") } }
                            td { { t!("hd-s2-t-r7c2") } }
                        }
                        tr {
                            td { { t!("hd-s2-t-r8c1") } }
                            td { { t!("hd-s2-t-r8c2") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("hd-s2-p2") } }
            div { class: "code-block",
                pre { code { { HD_FORMULA } } }
            }
            p { class: "p-muted", { t!("hd-s2-p3") } }
        }

        // ── 3. The ledger and the read-back ─────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("hd-s3-title") } }
            p { class: "p-lead", { t!("hd-s3-p1") } }
            p { class: "p-muted", { t!("hd-s3-p2") } }
            p { class: "p-muted", { t!("hd-s3-p3") } }
            p { class: "p-muted", { t!("hd-s3-p4") } }
            div { class: "code-block",
                pre { code { { HD_READ } } }
            }
        }

        // ── 4. Aggregating the row over time ────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("hd-s4-title") } }
            p { class: "p-lead", { t!("hd-s4-p1") } }
            p { class: "p-muted", { t!("hd-s4-p2") } }
            p { class: "p-muted", { t!("hd-s4-p3") } }
            div { class: "code-block",
                pre { code { { HD_STATS } } }
            }
        }

        // ── 5. From fragments to grains ─────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("hd-s5-title") } }
            p { class: "p-lead", { t!("hd-s5-p1") } }
            p { class: "p-muted", { t!("hd-s5-p2") } }
            p { class: "p-muted", { t!("hd-s5-p3") } }
            div { class: "code-block",
                pre { code { { HD_DEBRIS } } }
            }
        }

        // ── 6. The complete damage scene ────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("hd-s6-title") } }
            p { class: "p-lead", { t!("hd-s6-p1") } }
            p { class: "p-muted", { t!("hd-s6-p2") } }
            div { class: "code-lang-group",
                // No C frame: the page's complete program is the JNI one; this adds the C ABI through FFM.
                pre { "data-lang": "jni", code { { HD_ALL } } }
                pre { "data-lang": "ffm", code { { HD_ALL_FFM } } }
            }
        }

        }
    }
}
