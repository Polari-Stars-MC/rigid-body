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
            div { class: "page-index", "T·18" }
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
            div { class: "code-block",
                pre { code { { GR_S6_C1 } } }
            }
        }

        }
    }
}
