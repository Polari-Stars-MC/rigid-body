use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is parsed
// as a format string, so a brace in Java would start an interpolation. Every
// symbol below is a published entry of the C header and of the JNI surface, and
// every number in the prose was computed from the formulas in
// `mps_formula::disasters` (G0 = 9.80665 m/s², ice 917 kg/m³, ISA air 1.225 kg/m³).

const WX_ADD: &str = r##"long world = worldCreate(0, -9.81, 0);

// The ground: one fixed slab so the town props have something to land on
long ground = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(1))); // BodyStatus_Fixed
worldInsertColliderWithParent(world,
        colliderBuilderBuild(colliderBuilderCreateObb(0, -0.5, 0, 200, 0.5, 200, 0, 0, 0, 1)),
        ground);

// A plaza of 24 dynamic crates: six columns by four rows, each 1 x 1.2 x 1 m
long[] crates = new long[24];
for (int i = 0; i < 24; i++) {
    long builder = rigidBodyBuilderCreate(0);                    // BodyStatus_Dynamic
    rigidBodyBuilderSetTranslation(builder,
            -60.0 + (i % 6) * 24.0, 0.6, -40.0 + (i / 6) * 20.0);
    long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
    worldInsertColliderWithParent(world,
            colliderBuilderBuild(colliderBuilderCreateObb(0, 0, 0, 0.5, 0.6, 0.5, 0, 0, 0, 1)),
            body);
    crates[i] = body;
}

// Three sources, three ids: each registration writes one per-world u32 slot
MemorySegment outId = arena.allocate(4);

// 1) Typhoon 30 km east: 45 m/s at a 30 km radius of maximum wind, drifting west-southwest
if (disasterAddTyphoon(world,
        30_000, 0, 0,        // centre: 30 km east of the plaza, at sea level
        45.0, 30_000.0,      // maxWind (m/s), radiusMaxWind (m)
        -8.0, 0, -3.0,       // translation (m/s)
        1.0,                 // spin: +1 counter-clockwise, the northern hemisphere
        0, 0, 0,             // inflow / heightExponent / refHeight: 0 selects 0.15 / 0.11 / 10 m
        outId.address()) != 0)
    throw new IllegalStateException("typhoon: " + abiLastErrorCode());
long typhoonId = outId.get(ValueLayout.JAVA_INT, 0);

// 2) Tornado downtown: 80 m/s at the 60 m core edge, a 1.5 km funnel moving east
if (disasterAddTornado(world,
        0, 0, 0,             // base: the plaza itself, the axis is vertical through it
        80.0, 60.0,          // maxWind (m/s), coreRadius (m)
        1_500.0,             // topHeight (m): the wind fades linearly to zero at 3 km
        4.0, 0, 0,           // translation (m/s)
        1.0, 0.35,           // spin: +1, updraft: 35 % of maxWind
        outId.address()) != 0)
    throw new IllegalStateException("tornado: " + abiLastErrorCode());
long tornadoId = outId.get(ValueLayout.JAVA_INT, 0);

// 3) Hail over the plaza: a 150 m disc, 400 expected impacts per m2 per second, 1 cm stones
if (disasterAddHail(world,
        0, 0, 0,             // disc centre, on the plaza
        150.0,               // radius (m)
        400.0,               // intensity: expected impacts per m2 of reference area per second
        0.01,                // hail radius (m)
        outId.address()) != 0)
    throw new IllegalStateException("hail: " + abiLastErrorCode());
long hailId = outId.get(ValueLayout.JAVA_INT, 0);"##;

const WX_STEP: &str = r##"MemorySegment outBodies  = arena.allocate(4);    // u32 out
MemorySegment outImpacts = arena.allocate(4);    // u32 out
MemorySegment pose       = arena.allocate(24);   // Vec3 = 3 x f64
MemorySegment vel        = arena.allocate(24);
double dt = 1.0 / 60.0;

for (int f = 0; f < 600; f++) {
    if (disasterAdvance(world, dt) != 0)                 // storm centres move, hail RNG ticks
        throw new IllegalStateException("advance: " + abiLastErrorCode());

    if (disasterApplyForces(world,
            1.225,   // air density (kg/m3); 0 also means the ISA 1.225 default
            1.0,     // drag coefficient
            2.5,     // reference area (m2), one value for every body
            dt,
            1,       // wakeUp: 1 also feeds sleeping bodies
            outBodies.address(), outImpacts.address()) != 0)
        throw new IllegalStateException("apply: " + abiLastErrorCode());

    worldStep(world, dt);

    int windBodies = outBodies.get(ValueLayout.JAVA_INT, 0);   // bodies that received wind force
    int impacts    = outImpacts.get(ValueLayout.JAVA_INT, 0);  // hail impulses in this call

    if (f % 60 == 0) {
        rigidBodyGetTranslationOut(world, crates[0], pose.address());
        rigidBodyGetLinvelOut(world, crates[0], vel.address());
        System.out.printf("t=%5.1f s bodies=%2d impacts=%4d crate0 y=%.3f m vy=%.3f m/s%n",
                f * dt, windBodies, impacts,
                pose.get(ValueLayout.JAVA_DOUBLE, 8),
                vel.get(ValueLayout.JAVA_DOUBLE, 8));
    }
}"##;

const WX_SAMPLE: &str = r##"MemorySegment wind = arena.allocate(24);   // out: 3 x f64 (m/s)
MemorySegment drop = arena.allocate(8);    // out: f64 (Pa)

// Both vortices add up here: two blocks east of the plaza, 10 m up
if (disasterSampleWind(world, 120, 10, 0, wind.address()) != 0)
    throw new IllegalStateException("wind: " + abiLastErrorCode());
System.out.printf("wind %.2f %.2f %.2f m/s%n",
        wind.get(ValueLayout.JAVA_DOUBLE, 0),
        wind.get(ValueLayout.JAVA_DOUBLE, 8),
        wind.get(ValueLayout.JAVA_DOUBLE, 16));

// The summed cyclostrophic core deficit at the same point, in Pa
if (disasterSamplePressureDrop(world, 120, 10, 0, 1.225, drop.address()) != 0)
    throw new IllegalStateException("pressure: " + abiLastErrorCode());
System.out.printf("pressure deficit %.1f Pa%n", drop.get(ValueLayout.JAVA_DOUBLE, 0));"##;

const WX_ALL: &str = r##"// Weather sandbox: one town scene, three disaster sources, 600 steps of 1/60 s.
public static void main(String[] args) {
    System.load(args[0]);                                  // libmps.so / mps.dll / libmps.dylib

    long world = worldCreate(0, -9.81, 0);

    // Ground slab, 400 x 400 m, top face at y = 0
    long ground = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(1)));
    worldInsertColliderWithParent(world,
            colliderBuilderBuild(colliderBuilderCreateObb(0, -0.5, 0, 200, 0.5, 200, 0, 0, 0, 1)),
            ground);

    // 24 dynamic crates on the plaza
    long[] crates = new long[24];
    for (int i = 0; i < 24; i++) {
        long builder = rigidBodyBuilderCreate(0);
        rigidBodyBuilderSetTranslation(builder,
                -60.0 + (i % 6) * 24.0, 0.6, -40.0 + (i / 6) * 20.0);
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        worldInsertColliderWithParent(world,
                colliderBuilderBuild(colliderBuilderCreateObb(0, 0, 0, 0.5, 0.6, 0.5, 0, 0, 0, 1)),
                body);
        crates[i] = body;
    }

    try (Arena arena = Arena.ofConfined()) {
        MemorySegment outId      = arena.allocate(4);
        MemorySegment outBodies  = arena.allocate(4);
        MemorySegment outImpacts = arena.allocate(4);
        MemorySegment pose       = arena.allocate(24);
        MemorySegment vel        = arena.allocate(24);
        MemorySegment wind       = arena.allocate(24);
        MemorySegment drop       = arena.allocate(8);

        // 1) Typhoon 30 km east, drifting west-southwest; 0 0 0 takes the model defaults
        if (disasterAddTyphoon(world, 30_000, 0, 0, 45.0, 30_000.0,
                -8.0, 0, -3.0, 1.0, 0, 0, 0, outId.address()) != 0)
            throw new IllegalStateException("typhoon: " + abiLastErrorCode());
        long typhoonId = outId.get(ValueLayout.JAVA_INT, 0);

        // 2) Tornado downtown, 80 m/s at the 60 m core edge, 1.5 km funnel moving east
        if (disasterAddTornado(world, 0, 0, 0, 80.0, 60.0, 1_500.0,
                4.0, 0, 0, 1.0, 0.35, outId.address()) != 0)
            throw new IllegalStateException("tornado: " + abiLastErrorCode());
        long tornadoId = outId.get(ValueLayout.JAVA_INT, 0);

        // 3) Hail over the plaza: 150 m disc, 400 expected impacts per m2 per second, 1 cm stones
        if (disasterAddHail(world, 0, 0, 0, 150.0, 400.0, 0.01, outId.address()) != 0)
            throw new IllegalStateException("hail: " + abiLastErrorCode());
        long hailId = outId.get(ValueLayout.JAVA_INT, 0);

        // The field before any step: both vortices summed, at 10 m above the ground
        if (disasterSampleWind(world, 120, 10, 0, wind.address()) != 0)
            throw new IllegalStateException("wind: " + abiLastErrorCode());
        System.out.printf("wind %.2f %.2f %.2f m/s%n",
                wind.get(ValueLayout.JAVA_DOUBLE, 0),
                wind.get(ValueLayout.JAVA_DOUBLE, 8),
                wind.get(ValueLayout.JAVA_DOUBLE, 16));

        double dt = 1.0 / 60.0;
        for (int f = 0; f < 600; f++) {
            if (disasterAdvance(world, dt) != 0)
                throw new IllegalStateException("advance: " + abiLastErrorCode());
            if (disasterApplyForces(world, 1.225, 1.0, 2.5, dt, 1,
                    outBodies.address(), outImpacts.address()) != 0)
                throw new IllegalStateException("apply: " + abiLastErrorCode());
            worldStep(world, dt);

            if (f % 60 == 0) {
                rigidBodyGetTranslationOut(world, crates[0], pose.address());
                rigidBodyGetLinvelOut(world, crates[0], vel.address());
                System.out.printf("t=%5.1f s bodies=%2d impacts=%4d crate0 y=%.3f m vy=%.3f m/s%n",
                        f * dt,
                        outBodies.get(ValueLayout.JAVA_INT, 0),
                        outImpacts.get(ValueLayout.JAVA_INT, 0),
                        pose.get(ValueLayout.JAVA_DOUBLE, 8),
                        vel.get(ValueLayout.JAVA_DOUBLE, 8));
            }
        }

        // Tear down in reverse order; disasterRemove reports a stale id with ERR_NOT_FOUND
        if (disasterRemove(world, hailId) != 0) throw new IllegalStateException("hail id");
        if (disasterRemove(world, tornadoId) != 0) throw new IllegalStateException("tornado id");
        if (disasterRemove(world, typhoonId) != 0) throw new IllegalStateException("typhoon id");
    } finally {
        worldDestroy(world);
    }
}"##;

/// Weather tutorial — a town scene driven by a typhoon, a tornado and a
/// hailstorm at the same time.
///
/// Prose lives in `i18n/locales/*.ftl` (`wx-*`); the code lives in the constants
/// above so a snippet can never be mangled by the i18n pipeline.
pub fn WeatherTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-weather", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("wx-tag") } }
                h1 { class: "page-title", { t!("wx-title") } }
                p { class: "page-desc", { t!("wx-desc") } }
            }
            div { class: "page-index", "T·35" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("wx-intro") } }
        }

        // ── 1. The scene and its three sources ──────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("wx-s1-title") } }
            p { class: "p-lead", { t!("wx-s1-p1") } }
            div { class: "code-block",
                pre { code { { WX_ADD } } }
            }
            p { class: "p-muted", { t!("wx-s1-p2") } }
        }

        // ── 2. What each parameter does ─────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("wx-s2-title") } }
            p { class: "p-lead", { t!("wx-s2-p1") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("wx-s2-t-h1") } }
                        th { { t!("wx-s2-t-h2") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("wx-s2-t-r1c1") } }
                            td { { t!("wx-s2-t-r1c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r2c1") } }
                            td { { t!("wx-s2-t-r2c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r3c1") } }
                            td { { t!("wx-s2-t-r3c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r4c1") } }
                            td { { t!("wx-s2-t-r4c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r5c1") } }
                            td { { t!("wx-s2-t-r5c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r6c1") } }
                            td { { t!("wx-s2-t-r6c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r7c1") } }
                            td { { t!("wx-s2-t-r7c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r8c1") } }
                            td { { t!("wx-s2-t-r8c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r9c1") } }
                            td { { t!("wx-s2-t-r9c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r10c1") } }
                            td { { t!("wx-s2-t-r10c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r11c1") } }
                            td { { t!("wx-s2-t-r11c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r12c1") } }
                            td { { t!("wx-s2-t-r12c2") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("wx-s2-p2") } }
        }

        // ── 3. Stepping, counters and body state ────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("wx-s3-title") } }
            p { class: "p-lead", { t!("wx-s3-p1") } }
            div { class: "code-block",
                pre { code { { WX_STEP } } }
            }
            p { class: "p-muted", { t!("wx-s3-p2") } }
            div { class: "callout-note",
                p { { t!("wx-s3-p3") } }
            }
            p { class: "p-muted", { t!("wx-s3-p4") } }
            p { class: "p-muted", { t!("wx-s3-p5") } }
        }

        // ── 4. Sampling the field at a point ────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("wx-s4-title") } }
            p { class: "p-lead", { t!("wx-s4-p1") } }
            div { class: "code-block",
                pre { code { { WX_SAMPLE } } }
            }
            p { class: "p-muted", { t!("wx-s4-p2") } }
            p { class: "p-muted", { t!("wx-s4-p3") } }
        }

        // ── 5. The complete sandbox ─────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("wx-s5-title") } }
            p { class: "p-lead", { t!("wx-s5-p1") } }
            div { class: "code-block",
                pre { code { { WX_ALL } } }
            }
            p { class: "p-muted", { t!("wx-s5-p2") } }
        }

        }
    }
}
