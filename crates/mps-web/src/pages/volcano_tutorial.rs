use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, never in an `rsx!` string literal:
// a literal inside `rsx!` is parsed as a format string, and the braces in Java
// would start an interpolation. Interpolating the constant renders it verbatim.

const VT_TERRAIN_JAVA: &str = r##"// Java -- inside try (Arena arena = Arena.ofConfined()).
// A parentless collider is static terrain: it never moves with a body.
MemorySegment heights = arena.allocate(25 * 8L);
double[] grid = {
        4.0, 4.0, 4.0, 4.0, 4.0,
        4.0, 2.0, 1.0, 2.0, 4.0,
        4.0, 1.0, 0.0, 1.0, 4.0,
        4.0, 2.0, 1.0, 2.0, 4.0,
        4.0, 4.0, 4.0, 4.0, 4.0,
};
for (int i = 0; i < grid.length; i++)
    heights.set(ValueLayout.JAVA_DOUBLE, i * 8L, grid[i]);

long world = worldCreate(0, -9.81, 0);
if (world == 0)
    throw new IllegalStateException("worldCreate: " + abiLastErrorCode());

long terrain = colliderBuilderCreateHeightmap(heights.address(), 5, 5, 200.0, 1.0, 200.0);
if (terrain == 0)
    throw new IllegalStateException("heightmap: " + abiLastErrorCode());
worldInsertCollider(world, colliderBuilderBuild(terrain));

// Three rock spheres above the crater floor: one dynamic body, one collider each.
long[] bodies = new long[3];
double[][] spawn = {{20, 6, 0}, {30, 6, 20}, {40, 6, -20}};
for (int i = 0; i < bodies.length; i++) {
    long builder = rigidBodyBuilderCreate(0);   // 0 = dynamic
    rigidBodyBuilderSetTranslation(builder, spawn[i][0], spawn[i][1], spawn[i][2]);
    long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
    if (body == 0)
        throw new IllegalStateException("insert body: " + abiLastErrorCode());

    long sphere = colliderBuilderCreateSphere(0, 0, 0, 0.8);
    colliderBuilderSetDensity(sphere, 2700.0);
    worldInsertColliderWithParent(world, colliderBuilderBuild(sphere), body);
    bodies[i] = body;
}"##;

const VT_SOURCE_JAVA: &str = r##"// One source at the crater floor. lavaTemperature 0 selects 1473.15 K.
MemorySegment idSlot = arena.allocate(4);
int rc = volcanoAdd(world,
        0, 0, 0,              // vent x/y/z (m)
        200.0, 2000.0,        // plumeRadius (m), plumeHeight (m)
        60.0,                 // maxUpdraft (m/s)
        0.0,                  // lavaTemperature (K, 0 = basaltic default)
        3.0,                  // ejectaRate (bombs per second, 0 = off)
        idSlot.address());
if (rc != 0)
    throw new IllegalStateException("volcanoAdd: " + abiLastErrorCode());
int source = idSlot.get(ValueLayout.JAVA_INT, 0);"##;

const VT_READ_JAVA: &str = r##"MemorySegment flow = arena.allocate(24);    // Vec3: 3 x f64
MemorySegment temp = arena.allocate(8);     // f64, kelvin

// Sampled 100 m above the vent for a plume overlay.
if (volcanoSampleFlow(world, 0, 100, 0, flow.address()) != 0)
    throw new IllegalStateException("sampleFlow: " + abiLastErrorCode());
if (volcanoSampleTemperature(world, 0, 100, 0, temp.address()) != 0)
    throw new IllegalStateException("sampleTemperature: " + abiLastErrorCode());

double updraft = flow.get(ValueLayout.JAVA_DOUBLE, 8);    // m/s
double exposure = temp.get(ValueLayout.JAVA_DOUBLE, 0);   // K
System.out.printf("updraft %.2f m/s, exposure %.2f K%n", updraft, exposure);

// Per body: 0 = tracked, 3 = ERR_NOT_FOUND (no thermal state yet).
if (volcanoBodyTemperature(world, bodies[0], temp.address()) == 0)
    System.out.printf("body 0 at %.1f K%n", temp.get(ValueLayout.JAVA_DOUBLE, 0));"##;

const VT_MELT_JAVA: &str = r##"MemorySegment bombCount = arena.allocate(4);       // u32, bombs this call
MemorySegment melted = arena.allocate(4 * 8L);  // 4 packed handles (u64)
MemorySegment meltedCount = arena.allocate(4);  // u32, melted this call
MemorySegment bodyTemp = arena.allocate(8);

volcanoAdvance(world, dt);
int rc = volcanoApply(world,
        dt,
        600.0,   // meltPoint (K), a low demo threshold
        1.0,     // meltRate, fraction per second at twice the melt point
        0.8,     // heatExchangeRate (1/s)
        1,       // wakeUp, include sleeping bodies
        bombCount.address(),
        melted.address(),
        4,       // meltedCapacity
        meltedCount.address());
if (rc != 0)
    throw new IllegalStateException("volcanoApply: " + abiLastErrorCode());
worldStep(world, dt);

// T += heatExchangeRate * (exposure - T) * dt
// loss = meltRate * (T - meltPoint) / meltPoint, per second of the remaining mass
// massScale -= loss * dt; at massScale <= 0.05 the body is disabled in place
int newMelted = meltedCount.get(ValueLayout.JAVA_INT, 0);
for (int i = 0; i < newMelted; i++)
    System.out.printf("melted handle %d%n", melted.get(ValueLayout.JAVA_LONG, i * 8L));"##;

const VT_CLEAR_JAVA: &str = r##"MemorySegment bodyTemp = arena.allocate(8);   // from the melt loop
long[] meltedHandles = new long[4];          // filled from out_melted each frame
int meltedTotal = 0;

// Stop one source (source is the id volcanoAdd wrote): the per-body
// temperature and mass scale stay in place.
volcanoRemove(world, source);

// Stop everything: the sources and the whole thermal map are dropped.
if (volcanoClear(world) != 0)
    throw new IllegalStateException("volcanoClear: " + abiLastErrorCode());

// Melted handles are still disabled. Reading one proves the reset:
// status 3 = ERR_NOT_FOUND, because volcano_clear removed its thermal state.
for (int i = 0; i < meltedTotal; i++) {
    int status = volcanoBodyTemperature(world, meltedHandles[i], bodyTemp.address());
    double left = rigidBodyGetMass(world, meltedHandles[i]);
    System.out.printf("melted %d: status %d, mass %.1f kg%n",
            meltedHandles[i], status, left);
}"##;

const VT_SCENE_JAVA: &str = r##"import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.rapier.RapierNative.*;

public final class VolcanoScene {
    private static final double DT = 1.0 / 60.0;
    private static final int FRAMES = 600;

    public static void main(String[] args) {
        System.load(args[0]);
        long world = worldCreate(0, -9.81, 0);
        if (world == 0)
            throw new IllegalStateException("worldCreate: " + abiLastErrorCode());

        try (Arena arena = Arena.ofConfined()) {
            // ---- terrain: a 5 x 5 heightmap, 200 m across, centred at the origin ----
            MemorySegment heights = arena.allocate(25 * 8L);
            double[] grid = {
                    4.0, 4.0, 4.0, 4.0, 4.0,
                    4.0, 2.0, 1.0, 2.0, 4.0,
                    4.0, 1.0, 0.0, 1.0, 4.0,
                    4.0, 2.0, 1.0, 2.0, 4.0,
                    4.0, 4.0, 4.0, 4.0, 4.0,
            };
            for (int i = 0; i < grid.length; i++)
                heights.set(ValueLayout.JAVA_DOUBLE, i * 8L, grid[i]);

            long terrain = colliderBuilderCreateHeightmap(heights.address(), 5, 5, 200.0, 1.0, 200.0);
            if (terrain == 0)
                throw new IllegalStateException("heightmap: " + abiLastErrorCode());
            worldInsertCollider(world, colliderBuilderBuild(terrain));

            // ---- three dynamic rock spheres ----
            long[] bodies = new long[3];
            double[][] spawn = {{20, 6, 0}, {30, 6, 20}, {40, 6, -20}};
            for (int i = 0; i < bodies.length; i++) {
                long builder = rigidBodyBuilderCreate(0);   // 0 = dynamic
                rigidBodyBuilderSetTranslation(builder, spawn[i][0], spawn[i][1], spawn[i][2]);
                long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
                if (body == 0)
                    throw new IllegalStateException("insert body: " + abiLastErrorCode());

                long sphere = colliderBuilderCreateSphere(0, 0, 0, 0.8);
                colliderBuilderSetDensity(sphere, 2700.0);
                worldInsertColliderWithParent(world, colliderBuilderBuild(sphere), body);
                bodies[i] = body;
            }

            worldStep(world, DT);   // refresh the collider mass before the first apply

            double[] startMass = new double[bodies.length];
            for (int i = 0; i < bodies.length; i++)
                startMass[i] = rigidBodyGetMass(world, bodies[i]);

            // ---- one volcano source ----
            MemorySegment idSlot = arena.allocate(4);
            if (volcanoAdd(world, 0, 0, 0, 200.0, 2000.0, 60.0, 0.0, 3.0,
                    idSlot.address()) != 0)
                throw new IllegalStateException("volcanoAdd: " + abiLastErrorCode());

            MemorySegment bombCount = arena.allocate(4);
            MemorySegment melted = arena.allocate(4 * 8L);
            MemorySegment meltedCount = arena.allocate(4);
            MemorySegment bodyTemp = arena.allocate(8);
            long[] meltedHandles = new long[4];
            int meltedTotal = 0;
            long bombsTotal = 0;

            // ---- ten seconds: advance, apply, step ----
            for (int frame = 0; frame < FRAMES && meltedTotal < bodies.length; frame++) {
                volcanoAdvance(world, DT);
                int rc = volcanoApply(world,
                        DT,
                        600.0,   // meltPoint (K)
                        1.0,     // meltRate at twice the superheat, per second
                        0.8,     // heatExchangeRate (1/s)
                        1,       // wakeUp
                        bombCount.address(),
                        melted.address(),
                        4,       // meltedCapacity
                        meltedCount.address());
                if (rc != 0)
                    throw new IllegalStateException("volcanoApply: " + abiLastErrorCode());

                bombsTotal += Integer.toUnsignedLong(bombCount.get(ValueLayout.JAVA_INT, 0));
                int newMelted = meltedCount.get(ValueLayout.JAVA_INT, 0);
                for (int i = 0; i < newMelted && meltedTotal < meltedHandles.length; i++)
                    meltedHandles[meltedTotal++] = melted.get(ValueLayout.JAVA_LONG, i * 8L);

                worldStep(world, DT);

                if (frame % 60 == 0) {
                    for (int i = 0; i < bodies.length; i++) {
                        if (volcanoBodyTemperature(world, bodies[i], bodyTemp.address()) != 0)
                            continue;
                        double left = rigidBodyGetMass(world, bodies[i]);
                        System.out.printf("frame %3d body %d: %7.1f K, mass %.2f of start%n",
                                frame, i,
                                bodyTemp.get(ValueLayout.JAVA_DOUBLE, 0),
                                left / startMass[i]);
                    }
                }
            }

            System.out.printf("%d of %d bodies melted, %d bombs delivered%n",
                    meltedTotal, bodies.length, bombsTotal);

            // ---- cleanup: clear the field, keep the melted bodies disabled ----
            if (volcanoClear(world) != 0)
                throw new IllegalStateException("volcanoClear: " + abiLastErrorCode());

            for (int i = 0; i < meltedTotal; i++) {
                int status = volcanoBodyTemperature(world, meltedHandles[i], bodyTemp.address());
                double left = rigidBodyGetMass(world, meltedHandles[i]);
                System.out.printf("melted body %d: temperature status %d, mass %.1f kg%n",
                        meltedHandles[i], status, left);
            }
            for (int frame = 0; frame < 60; frame++)
                worldStep(world, DT);
        } finally {
            worldDestroy(world);
        }
    }
}"##;

const VT_SCENE_FFM: &str = r##"// VolcanoSceneFfm.java -- the same scene through java.lang.foreign: the heightmap,
// the three rocks, one source, and every volcano entry by its C symbol name.
import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class VolcanoSceneFfm {
    private static final Linker LINKER = Linker.nativeLinker();

    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    // struct Bool { uint8_t _0; } -- one byte, and the C error code is one byte too.
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);
    // struct Sphere { struct Vec3 center; double radius; }
    private static final MemoryLayout SPHERE = MemoryLayout.structLayout(VEC3, C_DOUBLE);

    private static final double DT = 1.0 / 60.0;
    private static final int FRAMES = 600;

    private static MethodHandle down(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(
                () -> new IllegalStateException("missing export: " + name)), fd);
    }

    private static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(C_DOUBLE, 0, x);
        v.set(C_DOUBLE, 8, y);
        v.set(C_DOUBLE, 16, z);
        return v;
    }

    public static void main(String[] args) throws Throwable {
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(args[0]), arena);  // mps_ffm
            MethodHandle supports = down(probe, "abi_supports_ffm", FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supports.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0) == 0)
                throw new IllegalStateException("cdylib reports no FFM surface");

            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[1]), arena);    // libmps
            MethodHandle worldCreate  = down(lib, "world_create", FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle worldStep    = down(lib, "world_step", FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
            MethodHandle worldDestroy = down(lib, "world_destroy", FunctionDescriptor.ofVoid(ADDRESS));

            MethodHandle heightmap = down(lib, "collider_builder_create_heightmap",
                    FunctionDescriptor.of(ADDRESS, ADDRESS, JAVA_INT, JAVA_INT, VEC3));
            MethodHandle colliderBuild  = down(lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertStatic   = down(lib, "world_insert_collider",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle bodyCreate   = down(lib, "rigid_body_builder_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_INT));
            MethodHandle bodyMove     = down(lib, "rigid_body_builder_set_translation",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            MethodHandle bodyBuild    = down(lib, "rigid_body_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle bodyInsert   = down(lib, "world_insert_rigid_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle sphereCreate = down(lib, "collider_builder_create_sphere",
                    FunctionDescriptor.of(ADDRESS, SPHERE));                  // struct by value in
            MethodHandle setDensity   = down(lib, "collider_builder_set_density",
                    FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
            MethodHandle colliderInsert = down(lib, "world_insert_collider_with_parent",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));
            MethodHandle bodyMass = down(lib, "rigid_body_get_mass",
                    FunctionDescriptor.of(C_DOUBLE, ADDRESS, JAVA_LONG));

            // The volcano entries answer with the one-byte C error code, never a Bool.
            MethodHandle volcanoAdd = down(lib, "volcano_add",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, ADDRESS));
            MethodHandle volcanoAdvance = down(lib, "volcano_advance",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, C_DOUBLE));
            MethodHandle volcanoApply = down(lib, "volcano_apply",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, BOOL,
                            ADDRESS, ADDRESS, JAVA_INT, ADDRESS));
            MethodHandle bodyTemperature = down(lib, "volcano_body_temperature",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle volcanoClear = down(lib, "volcano_clear",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));
            if (world.address() == 0L) throw new IllegalStateException("world_create");
            try {
                // ---- terrain: a 5 x 5 heightmap, 200 m across, centred at the origin ----
                MemorySegment heights = arena.allocate(25 * 8L, 8);
                double[] grid = {
                        4.0, 4.0, 4.0, 4.0, 4.0,
                        4.0, 2.0, 1.0, 2.0, 4.0,
                        4.0, 1.0, 0.0, 1.0, 4.0,
                        4.0, 2.0, 1.0, 2.0, 4.0,
                        4.0, 4.0, 4.0, 4.0, 4.0,
                };
                for (int i = 0; i < grid.length; i++)
                    heights.set(C_DOUBLE, i * 8L, grid[i]);

                MemorySegment terrain = (MemorySegment) heightmap.invokeExact(
                        heights, 5, 5, vec(arena, 200.0, 1.0, 200.0));
                if (terrain.address() == 0L) throw new IllegalStateException("heightmap");
                insertStatic.invokeExact(world, (MemorySegment) colliderBuild.invokeExact(terrain));

                // ---- three dynamic rock spheres ----
                long[] bodies = new long[3];
                double[][] spawn = {{20, 6, 0}, {30, 6, 20}, {40, 6, -20}};
                for (int i = 0; i < bodies.length; i++) {
                    MemorySegment builder = (MemorySegment) bodyCreate.invokeExact(0);   // 0 = dynamic
                    bodyMove.invokeExact(builder, vec(arena, spawn[i][0], spawn[i][1], spawn[i][2]));
                    long body = (long) bodyInsert.invokeExact(world,
                            (MemorySegment) bodyBuild.invokeExact(builder));
                    if (body == 0L) throw new IllegalStateException("insert body");

                    MemorySegment ball = arena.allocate(SPHERE);
                    ball.set(C_DOUBLE, 0, 0.0);        // Sphere.center
                    ball.set(C_DOUBLE, 8, 0.0);
                    ball.set(C_DOUBLE, 16, 0.0);
                    ball.set(C_DOUBLE, 24, 0.8);       // Sphere.radius
                    MemorySegment sphere = (MemorySegment) sphereCreate.invokeExact(ball);
                    setDensity.invokeExact(sphere, 2700.0);
                    colliderInsert.invokeExact(world,
                            (MemorySegment) colliderBuild.invokeExact(sphere), body);
                    bodies[i] = body;
                }

                worldStep.invokeExact(world, DT);   // refresh the collider mass before the first apply

                double[] startMass = new double[bodies.length];
                for (int i = 0; i < bodies.length; i++)
                    startMass[i] = (double) bodyMass.invokeExact(world, bodies[i]);

                // ---- one volcano source ----
                MemorySegment idSlot = arena.allocate(4);
                if ((byte) volcanoAdd.invokeExact(world, vec(arena, 0, 0, 0),
                        200.0, 2000.0, 60.0, 0.0, 3.0, idSlot) != 0)
                    throw new IllegalStateException("volcanoAdd");

                MemorySegment bombCount   = arena.allocate(4);
                MemorySegment melted      = arena.allocate(4 * 8L, 8);
                MemorySegment meltedCount = arena.allocate(4);
                MemorySegment bodyTemp    = arena.allocate(8, 8);
                MemorySegment wake        = arena.allocate(BOOL);
                wake.set(JAVA_BYTE, 0, (byte) 1);
                long[] meltedHandles = new long[4];
                int meltedTotal = 0;
                long bombsTotal = 0;

                // ---- ten seconds: advance, apply, step ----
                for (int frame = 0; frame < FRAMES && meltedTotal < bodies.length; frame++) {
                    if ((byte) volcanoAdvance.invokeExact(world, DT) != 0)
                        throw new IllegalStateException("volcanoAdvance");
                    if ((byte) volcanoApply.invokeExact(world, DT,
                            600.0,   // meltPoint (K)
                            1.0,     // meltRate at twice the superheat, per second
                            0.8,     // heatExchangeRate (1/s)
                            wake,
                            bombCount,
                            melted,
                            4,       // meltedCapacity
                            meltedCount) != 0)
                        throw new IllegalStateException("volcanoApply");

                    bombsTotal += Integer.toUnsignedLong(bombCount.get(JAVA_INT, 0));
                    int newMelted = meltedCount.get(JAVA_INT, 0);
                    for (int i = 0; i < newMelted && meltedTotal < meltedHandles.length; i++)
                        meltedHandles[meltedTotal++] = melted.get(JAVA_LONG, i * 8L);

                    worldStep.invokeExact(world, DT);

                    if (frame % 60 == 0) {
                        for (int i = 0; i < bodies.length; i++) {
                            if ((byte) bodyTemperature.invokeExact(world, bodies[i], bodyTemp) != 0)
                                continue;
                            double left = (double) bodyMass.invokeExact(world, bodies[i]);
                            System.out.printf("frame %3d body %d: %7.1f K, mass %.2f of start%n",
                                    frame, i,
                                    bodyTemp.get(C_DOUBLE, 0),
                                    left / startMass[i]);
                        }
                    }
                }

                System.out.printf("%d of %d bodies melted, %d bombs delivered%n",
                        meltedTotal, bodies.length, bombsTotal);

                // ---- cleanup: clear the field, keep the melted bodies disabled ----
                if ((byte) volcanoClear.invokeExact(world) != 0)
                    throw new IllegalStateException("volcanoClear");

                for (int i = 0; i < meltedTotal; i++) {
                    int status = (byte) bodyTemperature.invokeExact(world, meltedHandles[i], bodyTemp);
                    double left = (double) bodyMass.invokeExact(world, meltedHandles[i]);
                    System.out.printf("melted body %d: temperature status %d, mass %.1f kg%n",
                            meltedHandles[i], status, left);
                }
                for (int frame = 0; frame < 60; frame++)
                    worldStep.invokeExact(world, DT);
            } finally {
                worldDestroy.invokeExact(world);
            }
        }
    }
}"##;

/// A volcanic eruption scene — terrain, a source, heating, melting and cleanup.
///
/// Prose lives in `i18n/locales/*.ftl` (`vc-*`); the code lives in the
/// constants above so a Java snippet can never be mangled by the i18n pipeline.
pub fn VolcanoTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-volcano", class: "doc-section",

            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("vc-tag") } }
                    h1 { class: "page-title", { t!("vc-title") } }
                    p { class: "page-desc", { t!("vc-desc") } }
                }
                div { class: "page-index", "T·36" }
            }

            // ── Intro ───────────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("vc-intro") } }
            }

            // ── 1. Terrain ──────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("vc-s1-title") } }
                p { class: "p-lead", { t!("vc-s1-p1") } }
                p { class: "p-muted", { t!("vc-s1-p2") } }
                div { class: "code-block",
                    pre { code { { VT_TERRAIN_JAVA } } }
                }
            }

            // ── 2. Source ───────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("vc-s2-title") } }
                p { class: "p-lead", { t!("vc-s2-p1") } }
                p { class: "p-muted", { t!("vc-s2-p2") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("vc-s2-t-h1") } }
                            th { { t!("vc-s2-t-h2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("vc-s2-t-r1c1") } }
                                td { { t!("vc-s2-t-r1c2") } }
                            }
                            tr {
                                td { { t!("vc-s2-t-r2c1") } }
                                td { { t!("vc-s2-t-r2c2") } }
                            }
                            tr {
                                td { { t!("vc-s2-t-r3c1") } }
                                td { { t!("vc-s2-t-r3c2") } }
                            }
                            tr {
                                td { { t!("vc-s2-t-r4c1") } }
                                td { { t!("vc-s2-t-r4c2") } }
                            }
                            tr {
                                td { { t!("vc-s2-t-r5c1") } }
                                td { { t!("vc-s2-t-r5c2") } }
                            }
                            tr {
                                td { { t!("vc-s2-t-r6c1") } }
                                td { { t!("vc-s2-t-r6c2") } }
                            }
                        }
                    }
                }
                div { class: "code-block",
                    pre { code { { VT_SOURCE_JAVA } } }
                }
                p { class: "p-muted", { t!("vc-s2-p3") } }
            }

            // ── 3. Sampling ─────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("vc-s3-title") } }
                p { class: "p-lead", { t!("vc-s3-p1") } }
                p { class: "p-muted", { t!("vc-s3-p2") } }
                div { class: "code-block",
                    pre { code { { VT_READ_JAVA } } }
                }
                p { class: "p-muted", { t!("vc-s3-p3") } }
            }

            // ── 4. Melt pipeline ────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("vc-s4-title") } }
                p { class: "p-lead", { t!("vc-s4-p1") } }
                p { class: "p-muted", { t!("vc-s4-p2") } }
                div { class: "code-block",
                    pre { code { { VT_MELT_JAVA } } }
                }
                p { class: "p-muted", { t!("vc-s4-p3") } }
                div { class: "callout-note",
                    p { { t!("vc-s4-note") } }
                }
            }

            // ── 5. Cleanup ──────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("vc-s5-title") } }
                p { class: "p-lead", { t!("vc-s5-p1") } }
                div { class: "code-block",
                    pre { code { { VT_CLEAR_JAVA } } }
                }
                p { class: "p-muted", { t!("vc-s5-p2") } }
                p { class: "p-muted", { t!("vc-s5-p3") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("vc-s5-t-h1") } }
                            th { { t!("vc-s5-t-h2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("vc-s5-t-r1c1") } }
                                td { { t!("vc-s5-t-r1c2") } }
                            }
                            tr {
                                td { { t!("vc-s5-t-r2c1") } }
                                td { { t!("vc-s5-t-r2c2") } }
                            }
                            tr {
                                td { { t!("vc-s5-t-r3c1") } }
                                td { { t!("vc-s5-t-r3c2") } }
                            }
                            tr {
                                td { { t!("vc-s5-t-r4c1") } }
                                td { { t!("vc-s5-t-r4c2") } }
                            }
                            tr {
                                td { { t!("vc-s5-t-r5c1") } }
                                td { { t!("vc-s5-t-r5c2") } }
                            }
                            tr {
                                td { { t!("vc-s5-t-r6c1") } }
                                td { { t!("vc-s5-t-r6c2") } }
                            }
                            tr {
                                td { { t!("vc-s5-t-r7c1") } }
                                td { { t!("vc-s5-t-r7c2") } }
                            }
                            tr {
                                td { { t!("vc-s5-t-r8c1") } }
                                td { { t!("vc-s5-t-r8c2") } }
                            }
                            tr {
                                td { { t!("vc-s5-t-r9c1") } }
                                td { { t!("vc-s5-t-r9c2") } }
                            }
                        }
                    }
                }
            }

            // ── 6. Complete scene ───────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("vc-s6-title") } }
                p { class: "p-lead", { t!("vc-s6-p1") } }
                // No C frame: this program is already the JNI host, so the original
                // stays in the jni frame and only the FFM variant is added.
                div { class: "code-lang-group",
                    pre { "data-lang": "jni", code { { VT_SCENE_JAVA } } }
                    pre { "data-lang": "ffm", code { { VT_SCENE_FFM } } }
                }
            }
        }
    }
}
