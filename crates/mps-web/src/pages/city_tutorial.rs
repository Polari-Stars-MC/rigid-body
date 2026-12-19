use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is parsed
// as a format string, so a brace in Java would start an interpolation. Every
// symbol below is a published entry of the C header and of the JNI surface, and
// every number quoted in the prose was checked against the header or the model
// it comes from.

const CT_BLOCK: &str = r##"// Ground, pile and six fracture meshes: the block the storms hit
long world = worldCreate(0, -9.81, 0);

// The ground: one fixed slab so the block and the debris have something to land on
long ground = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(1))); // BodyStatus_Fixed
worldInsertColliderWithParent(world,
        colliderBuilderBuild(colliderBuilderCreateObb(0, -0.5, 0, 200, 0.5, 200, 0, 0, 0, 1)),
        ground);

// The pile: one DEM body, a grain radius plus the four contact parameters
long pileId = softGranularCreate(world, 0, -9.81, 0,
        0.6,     // particle_radius (m): validated here and not stored
        2.0e5,   // normal_stiffness (N/m)
        40.0,    // normal_damping (N s/m)
        0.6,     // friction
        0.2);    // tangential_damping, 0..1
if (pileId < 0) throw new IllegalStateException("pile: " + abiLastErrorCode());
int pile = (int) pileId;

// One material for every building: FractureMaterial is five f64 slots
MemorySegment material = arena.allocate(40);
material.set(ValueLayout.JAVA_DOUBLE, 0, 30e9);      // youngs_modulus (Pa)
material.set(ValueLayout.JAVA_DOUBLE, 8, 0.2);       // poisson_ratio
material.set(ValueLayout.JAVA_DOUBLE, 16, 1.0e6);    // fracture_toughness
material.set(ValueLayout.JAVA_DOUBLE, 24, 100.0);    // surface_energy
material.set(ValueLayout.JAVA_DOUBLE, 32, 400.0);    // density (kg/m3)

int[] buildings = new int[6];
MemorySegment seeds = arena.allocate(24L * 24);      // 24 Vec3 seeds, reused per building
for (int b = 0; b < 6; b++) {
    double bx = -12.0 + (b % 3) * 12.0;              // three columns
    double bz = -6.0 + (b / 3) * 12.0;               // two rows

    // 24 seeds on a 2 x 4 x 3 lattice inside the local box of a 4 x 8 x 4 m block
    int s = 0;
    for (int ix = 0; ix < 2; ix++)
        for (int iy = 0; iy < 4; iy++)
            for (int iz = 0; iz < 3; iz++) {
                seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L,      -1.0 + ix * 2.0);
                seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L + 8,  -2.4 + iy * 1.6);
                seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L + 16, -1.2 + iz * 1.2);
                s++;
            }

    long raw = fractureMeshBodyCreateWithVoronoi(world,
            1 /* ShapeType_Cuboid */, 2.0, 4.0, 2.0, 0,   // half extents; d is unused
            bx, 4.0, bz,                                  // centre: the base sits at y = 0
            -2.0, -4.0, -2.0, 2.0, 4.0, 2.0,              // fracture box in local space
            seeds.address(), 24, material.address(),
            0 /* connect_fragments */, 0.05 /* edge_shrink */);
    if (raw == 0xFFFF_FFFFL)                          // u32::MAX: the create was rejected
        throw new IllegalStateException("building: " + abiLastErrorCode());
    buildings[b] = (int) raw;                         // the stable mesh id, not a body handle

    // Low break threshold: mode 1 (stress intensity), in the units fed to setStress
    if (!fractureMeshBodySetTrigger(world, buildings[b], 1, 2_000.0))
        throw new IllegalStateException("trigger: " + abiLastErrorCode());

    // Every piece below 2 m of largest half-extent becomes one grain in the pile
    if (!fractureMeshBodyLinkGranularDebris(world, buildings[b], pile,
            2.0,     // size_threshold: largest half-extent of the piece
            2_000.0, // grain_mass (kg), caller-chosen, not derived from the piece
            0.6))    // grain_radius (m), the radius the pile is addressed with
        throw new IllegalStateException("debris link: " + abiLastErrorCode());
}"##;

const CT_SOURCES: &str = r##"// Three sources, three ids: each registration writes one per-world u32 slot
MemorySegment outId = arena.allocate(4);

// 1) Typhoon 30 km east: 45 m/s at a 30 km radius of maximum wind, drifting west-southwest
if (disasterAddTyphoon(world,
        30_000, 0, 0,          // centre: 30 km east of the block
        45.0, 30_000.0,        // max_wind (m/s), radius_max_wind (m)
        -8.0, 0, -3.0,         // translation (m/s)
        1.0,                   // spin: +1 counter-clockwise
        0, 0, 0,               // inflow / height exponent / reference height: defaults
        outId.address()) != 0)
    throw new IllegalStateException("typhoon: " + abiLastErrorCode());
int typhoon = outId.get(ValueLayout.JAVA_INT, 0);

// 2) Tornado crossing the block: 80 m/s on a 12 m core edge, moving 4 m/s east
if (disasterAddTornado(world,
        0, 0, 0,               // base: the block centre, axis vertical
        80.0, 12.0,            // max_wind (m/s), core_radius (m)
        600.0,                 // top_height (m): the wind is gone at 1.2 km
        4.0, 0, 0,             // translation (m/s): the funnel drifts east
        1.0, 0.35,             // spin: +1, updraft: 35 % of max_wind
        outId.address()) != 0)
    throw new IllegalStateException("tornado: " + abiLastErrorCode());
int tornado = outId.get(ValueLayout.JAVA_INT, 0);

// 3) Hail over the block: a 40 m disc, 400 expected impacts per m2 of reference area
if (disasterAddHail(world,
        0, 0, 0,               // disc centre: the block
        40.0,                  // radius (m), a horizontal footprint
        400.0,                 // intensity: expected impacts per m2 of reference area per second
        0.01,                  // hail radius (m)
        outId.address()) != 0)
    throw new IllegalStateException("hail: " + abiLastErrorCode());
int hail = outId.get(ValueLayout.JAVA_INT, 0);"##;

const CT_FRAME: &str = r##"MemorySegment outBodies  = arena.allocate(4);    // u32: bodies that took wind force this call
MemorySegment outImpacts = arena.allocate(4);    // u32: hail impulses delivered this call
MemorySegment wind       = arena.allocate(24);   // Vec3: the sampled gust
double dt = 1.0 / 60.0;
int collapsed = 0;

for (int f = 0; f < 600; f++) {
    // 1. advance: every storm centre moves by translation * dt, the hail clock ticks
    if (disasterAdvance(world, dt) != 0)
        throw new IllegalStateException("advance: " + abiLastErrorCode());

    // 2. the host's break rule: sample the gust at each roof and report it as stress
    for (int b = 0; b < 6; b++) {
        boolean broken = fractureMeshBodyIsFractured(world, buildings[b]);
        if (abiLastErrorCode() != 0)                 // false also answers for a stale id
            throw new IllegalStateException("mesh " + buildings[b]);
        if (broken) continue;

        if (disasterSampleWind(world, -12.0 + (b % 3) * 12.0, 8.0, -6.0 + (b / 3) * 12.0,
                wind.address()) != 0)
            throw new IllegalStateException("wind: " + abiLastErrorCode());

        double vx = wind.get(ValueLayout.JAVA_DOUBLE, 0);
        double vy = wind.get(ValueLayout.JAVA_DOUBLE, 8);
        double vz = wind.get(ValueLayout.JAVA_DOUBLE, 16);
        double stress = 0.5 * 1.225 * (vx * vx + vy * vy + vz * vz);   // dynamic pressure (Pa)
        if (!fractureMeshBodySetStress(world, buildings[b], stress))
            throw new IllegalStateException("stress: " + abiLastErrorCode());
    }

    // 3. apply: wind drag and hail impulses on every dynamic body, before the step
    if (disasterApplyForces(world, 1.225, 1.0, 4.0, dt, 1,
            outBodies.address(), outImpacts.address()) != 0)
        throw new IllegalStateException("apply: " + abiLastErrorCode());

    // 4. step: integrate, tick the pile, and run the automatic fracture paths
    worldStep(world, dt);
    if (abiLastErrorCode() != 0)
        throw new IllegalStateException("step: " + abiLastErrorCode());

    // 5. count after the step, then re-sync the pile to the grains born this frame
    int down = 0;
    for (int b = 0; b < 6; b++) {
        if (fractureMeshBodyIsFractured(world, buildings[b])) down++;
        if (abiLastErrorCode() != 0)
            throw new IllegalStateException("mesh " + buildings[b]);
    }
    if (down != collapsed) {
        collapsed = down;
        if (!softGranularEnableCollision(world, pile, 0.6, 1))   // one proxy ball per grain
            throw new IllegalStateException("coupling: " + abiLastErrorCode());
    }
}"##;

const CT_COUNT: &str = r##"// The collapse count asks the mesh, never a body handle
int down = 0;
for (int b = 0; b < 6; b++) {
    boolean broken = fractureMeshBodyIsFractured(world, buildings[b]);
    if (abiLastErrorCode() != 0)          // false also answers for an unknown id
        throw new IllegalStateException("mesh " + buildings[b] + ": " + abiLastErrorCode());
    if (broken) down++;
}

// The two apply counters describe this call only: bodies that took wind, and
// hail impulses delivered. They are load, not collapse: they jump once the
// debris and the pile's proxy bodies enter the body loop
int windy   = outBodies.get(ValueLayout.JAVA_INT, 0);
int impacts = outImpacts.get(ValueLayout.JAVA_INT, 0);

// Debris total: the grains the six meshes routed into the pile
long grains = softGranularParticleCount(world, pile);   // 0xFFFFFFFF for an unknown id

// Accumulated contact damage is a separate number in N s; this page never
// enables the automatic path, so it keeps the value it was created with
MemorySegment damage = arena.allocate(8);
if (!fractureMeshBodyGetImpactDamage(world, buildings[0], damage.address()))
    throw new IllegalStateException("damage: " + abiLastErrorCode());
double contactDamage = damage.get(ValueLayout.JAVA_DOUBLE, 0);

// A body handle you do hold: 1 means Fixed, and a destroyed handle answers 1 too
int status = rigidBodyGetStatus(world, ground);
int error  = abiLastErrorCode();       // 0 = found, 3 = ERR_NOT_FOUND"##;

const CT_DEAD: &str = r##"// A break happens between frames (trigger, setStress) or inside world_step
// (the automatic impact-damage path): either way the source body is removed
if (fractureMeshBodyTrigger(world, buildings[2])) {
    // the body behind buildings[2] is gone; its pieces are grains or fragments
}

// The mesh id survives the break; the body handle never reached Java
boolean down = fractureMeshBodyIsFractured(world, buildings[2]);
if (abiLastErrorCode() != 0)
    throw new IllegalStateException("mesh: " + abiLastErrorCode());

// A stale body handle answers BodyStatus_Fixed (1) with ERR_NOT_FOUND (3);
// a live fixed body answers 1 with the error slot cleared
int status = rigidBodyGetStatus(world, ground);
if (status == 1 && abiLastErrorCode() == 3) {
    // destroyed: drop it from the array and never read it again
}

// A pose read on a destroyed handle writes (0, 0, 0) into the buffer and sets
// the error slot; it does not leave the old pose in place
MemorySegment pose = arena.allocate(24);
rigidBodyGetTranslationOut(world, ground, pose.address());
int why = abiLastErrorCode();                    // 0 while the ground is live

// Cleanup: remove the ground and the colliders attached to it
if (!worldRemoveRigidBody(world, ground, 1))
    throw new IllegalStateException("remove: " + abiLastErrorCode());
int gone = rigidBodyGetStatus(world, ground);    // 1 again, and why is now 3"##;

const CT_ALL: &str = r##"// The complete city simulation: six fracture meshes, three sources, 600 frames
public static void main(String[] args) {
    System.load(args[0]);                                   // libmps.so / mps.dll / libmps.dylib
    long world = worldCreate(0, -9.81, 0);

    try (Arena arena = Arena.ofConfined()) {
        // 1. Ground, pile, material and the six buildings
        long ground = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(1)));
        worldInsertColliderWithParent(world,
                colliderBuilderBuild(colliderBuilderCreateObb(0, -0.5, 0, 200, 0.5, 200, 0, 0, 0, 1)),
                ground);

        long pileId = softGranularCreate(world, 0, -9.81, 0, 0.6, 2.0e5, 40.0, 0.6, 0.2);
        if (pileId < 0) throw new IllegalStateException("pile: " + abiLastErrorCode());
        int pile = (int) pileId;

        MemorySegment material = arena.allocate(40);
        material.set(ValueLayout.JAVA_DOUBLE, 0, 30e9);     // youngs_modulus (Pa)
        material.set(ValueLayout.JAVA_DOUBLE, 8, 0.2);      // poisson_ratio
        material.set(ValueLayout.JAVA_DOUBLE, 16, 1.0e6);   // fracture_toughness
        material.set(ValueLayout.JAVA_DOUBLE, 24, 100.0);   // surface_energy
        material.set(ValueLayout.JAVA_DOUBLE, 32, 400.0);   // density (kg/m3)

        MemorySegment seeds = arena.allocate(24L * 24);
        int[] buildings = new int[6];
        for (int b = 0; b < 6; b++) {
            double bx = -12.0 + (b % 3) * 12.0;
            double bz = -6.0 + (b / 3) * 12.0;

            int s = 0;
            for (int ix = 0; ix < 2; ix++)
                for (int iy = 0; iy < 4; iy++)
                    for (int iz = 0; iz < 3; iz++) {
                        seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L,      -1.0 + ix * 2.0);
                        seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L + 8,  -2.4 + iy * 1.6);
                        seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L + 16, -1.2 + iz * 1.2);
                        s++;
                    }

            long raw = fractureMeshBodyCreateWithVoronoi(world,
                    1 /* Cuboid */, 2.0, 4.0, 2.0, 0,
                    bx, 4.0, bz,
                    -2.0, -4.0, -2.0, 2.0, 4.0, 2.0,
                    seeds.address(), 24, material.address(),
                    0 /* connect_fragments */, 0.05 /* edge_shrink */);
            if (raw == 0xFFFF_FFFFL)
                throw new IllegalStateException("building: " + abiLastErrorCode());
            buildings[b] = (int) raw;

            if (!fractureMeshBodySetTrigger(world, buildings[b], 1, 2_000.0))
                throw new IllegalStateException("trigger: " + abiLastErrorCode());
            if (!fractureMeshBodyLinkGranularDebris(world, buildings[b], pile, 2.0, 2_000.0, 0.6))
                throw new IllegalStateException("debris link: " + abiLastErrorCode());
        }

        // 2. The three sources
        MemorySegment outId = arena.allocate(4);
        if (disasterAddTyphoon(world, 30_000, 0, 0, 45.0, 30_000.0,
                -8.0, 0, -3.0, 1.0, 0, 0, 0, outId.address()) != 0)
            throw new IllegalStateException("typhoon: " + abiLastErrorCode());
        int typhoon = outId.get(ValueLayout.JAVA_INT, 0);

        if (disasterAddTornado(world, 0, 0, 0, 80.0, 12.0, 600.0,
                4.0, 0, 0, 1.0, 0.35, outId.address()) != 0)
            throw new IllegalStateException("tornado: " + abiLastErrorCode());
        int tornado = outId.get(ValueLayout.JAVA_INT, 0);

        if (disasterAddHail(world, 0, 0, 0, 40.0, 400.0, 0.01, outId.address()) != 0)
            throw new IllegalStateException("hail: " + abiLastErrorCode());
        int hail = outId.get(ValueLayout.JAVA_INT, 0);

        // 3. The frame loop
        MemorySegment outBodies  = arena.allocate(4);
        MemorySegment outImpacts = arena.allocate(4);
        MemorySegment wind       = arena.allocate(24);
        double dt = 1.0 / 60.0;
        int collapsed = 0;

        for (int f = 0; f < 600; f++) {
            if (disasterAdvance(world, dt) != 0)
                throw new IllegalStateException("advance: " + abiLastErrorCode());

            for (int b = 0; b < 6; b++) {
                boolean broken = fractureMeshBodyIsFractured(world, buildings[b]);
                if (abiLastErrorCode() != 0)
                    throw new IllegalStateException("mesh " + buildings[b]);
                if (broken) continue;

                if (disasterSampleWind(world, -12.0 + (b % 3) * 12.0, 8.0, -6.0 + (b / 3) * 12.0,
                        wind.address()) != 0)
                    throw new IllegalStateException("wind: " + abiLastErrorCode());

                double vx = wind.get(ValueLayout.JAVA_DOUBLE, 0);
                double vy = wind.get(ValueLayout.JAVA_DOUBLE, 8);
                double vz = wind.get(ValueLayout.JAVA_DOUBLE, 16);
                if (!fractureMeshBodySetStress(world, buildings[b],
                        0.5 * 1.225 * (vx * vx + vy * vy + vz * vz)))
                    throw new IllegalStateException("stress: " + abiLastErrorCode());
            }

            if (disasterApplyForces(world, 1.225, 1.0, 4.0, dt, 1,
                    outBodies.address(), outImpacts.address()) != 0)
                throw new IllegalStateException("apply: " + abiLastErrorCode());

            worldStep(world, dt);
            if (abiLastErrorCode() != 0)
                throw new IllegalStateException("step: " + abiLastErrorCode());

            int down = 0;
            for (int b = 0; b < 6; b++) {
                if (fractureMeshBodyIsFractured(world, buildings[b])) down++;
                if (abiLastErrorCode() != 0)
                    throw new IllegalStateException("mesh " + buildings[b]);
            }
            if (down != collapsed) {
                collapsed = down;
                if (!softGranularEnableCollision(world, pile, 0.6, 1))
                    throw new IllegalStateException("coupling: " + abiLastErrorCode());
            }

            if (f % 120 == 0)
                System.out.printf("t=%5.1f s collapsed=%d grains=%3d windy=%3d hail=%4d%n",
                        f * dt, collapsed,
                        softGranularParticleCount(world, pile),
                        outBodies.get(ValueLayout.JAVA_INT, 0),
                        outImpacts.get(ValueLayout.JAVA_INT, 0));
        }

        // 4. The summary
        int down = 0;
        for (int b = 0; b < 6; b++)
            if (fractureMeshBodyIsFractured(world, buildings[b])) down++;
        if (abiLastErrorCode() != 0)
            throw new IllegalStateException("mesh: " + abiLastErrorCode());
        System.out.printf("collapsed %d of 6, %d grains%n",
                down, softGranularParticleCount(world, pile));

        // 5. Teardown in dependency order: meshes, sources, world
        for (int b = 0; b < 6; b++)
            fractureMeshBodyRemove(world, buildings[b]);          // a no-op after a break
        if (disasterRemove(world, hail) != 0) throw new IllegalStateException("hail id");
        if (disasterRemove(world, tornado) != 0) throw new IllegalStateException("tornado id");
        if (disasterRemove(world, typhoon) != 0) throw new IllegalStateException("typhoon id");
    } finally {
        worldDestroy(world);
    }
}"##;

/// City tutorial — a block of fracture meshes hit by a typhoon, a tornado and a
/// hailstorm, with the debris routed into a granular body.
///
/// The prose is in `i18n/locales/*.ftl` (`ct-*`); the code lives in the
/// constants above so a snippet can never be mangled by the i18n pipeline.
pub fn CityTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-city", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("ct-tag") } }
                h1 { class: "page-title", { t!("ct-title") } }
                p { class: "page-desc", { t!("ct-desc") } }
            }
            div { class: "page-index", "T·37" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("ct-intro") } }
        }

        // ── 1. The block, the pile and the six meshes ───────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ct-s1-title") } }
            p { class: "p-lead", { t!("ct-s1-p1") } }
            div { class: "code-block",
                pre { code { { CT_BLOCK } } }
            }
            p { class: "p-muted", { t!("ct-s1-p2") } }
            p { class: "p-muted", { t!("ct-s1-p3") } }
        }

        // ── 2. The three sources and their parameters ───────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ct-s2-title") } }
            p { class: "p-lead", { t!("ct-s2-p1") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("ct-s2-h1") } }
                        th { { t!("ct-s2-h2") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("ct-s2-r1c1") } }
                            td { { t!("ct-s2-r1c2") } }
                        }
                        tr {
                            td { { t!("ct-s2-r2c1") } }
                            td { { t!("ct-s2-r2c2") } }
                        }
                        tr {
                            td { { t!("ct-s2-r3c1") } }
                            td { { t!("ct-s2-r3c2") } }
                        }
                        tr {
                            td { { t!("ct-s2-r4c1") } }
                            td { { t!("ct-s2-r4c2") } }
                        }
                        tr {
                            td { { t!("ct-s2-r5c1") } }
                            td { { t!("ct-s2-r5c2") } }
                        }
                        tr {
                            td { { t!("ct-s2-r6c1") } }
                            td { { t!("ct-s2-r6c2") } }
                        }
                        tr {
                            td { { t!("ct-s2-r7c1") } }
                            td { { t!("ct-s2-r7c2") } }
                        }
                        tr {
                            td { { t!("ct-s2-r8c1") } }
                            td { { t!("ct-s2-r8c2") } }
                        }
                        tr {
                            td { { t!("ct-s2-r9c1") } }
                            td { { t!("ct-s2-r9c2") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("ct-s2-p2") } }
            div { class: "code-block",
                pre { code { { CT_SOURCES } } }
            }
        }

        // ── 3. The frame order ──────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ct-s3-title") } }
            p { class: "p-lead", { t!("ct-s3-p1") } }
            p { class: "p-muted", { t!("ct-s3-p2") } }
            div { class: "code-block",
                pre { code { { CT_FRAME } } }
            }
            div { class: "callout-note",
                p { { t!("ct-s3-p3") } }
            }
            p { class: "p-muted", { t!("ct-s3-p4") } }
        }

        // ── 4. Counting what fell ───────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ct-s4-title") } }
            p { class: "p-lead", { t!("ct-s4-p1") } }
            div { class: "code-block",
                pre { code { { CT_COUNT } } }
            }
            p { class: "p-muted", { t!("ct-s4-p2") } }
            p { class: "p-muted", { t!("ct-s4-p3") } }
        }

        // ── 5. When a body dies mid-frame ───────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ct-s5-title") } }
            p { class: "p-lead", { t!("ct-s5-p1") } }
            p { class: "p-muted", { t!("ct-s5-p2") } }
            div { class: "code-block",
                pre { code { { CT_DEAD } } }
            }
            p { class: "p-muted", { t!("ct-s5-p3") } }
            div { class: "callout-note",
                p { { t!("ct-s5-p4") } }
            }
        }

        // ── 6. The complete simulation ──────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ct-s6-title") } }
            p { class: "p-lead", { t!("ct-s6-p1") } }
            div { class: "code-block",
                pre { code { { CT_ALL } } }
            }
            p { class: "p-muted", { t!("ct-s6-p2") } }
        }

        }
    }
}
