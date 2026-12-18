use dioxus::prelude::*;
use dioxus_i18n::t;

const EX_S1_C2: &str = r##"public static native long worldGetArenaSegmentCount(long world);
public static native long worldGetArenaSegmentAddress(long world, int index);
public static native long worldGetArenaSegmentSize(long world, int index);          // <= MPS_CORE_ARENA_SEGMENT_BYTES
public static native long worldGetArenaSegmentLogicalStart(long world, int index);
public static native long worldGetArenaSegmentBodyBase(long world, int index);      // first body slot in it
public static native long worldGetArenaSegmentBodyCapacity(long world, int index);
public static native long worldGetArenaSegmentHandleBase(long world, int index);
public static native long worldGetArenaSegmentHandleCapacity(long world, int index);

long count = worldGetArenaSegmentCount(world);
MemorySegment[] segments = new MemorySegment[(int) count];
long[] logicalStart = new long[(int) count];
for (int i = 0; i < count; i++) {
    segments[i] = MemorySegment.ofAddress(worldGetArenaSegmentAddress(world, i))
            .reinterpret(worldGetArenaSegmentSize(world, i));
    logicalStart[i] = worldGetArenaSegmentLogicalStart(world, i);   // where it sits in the layout
}"##;
const EX_S2_C11: &str = r##"public static native int modesEnabled();          // bitmask: 1 << modeId, 0 = classic FFI only
public static native boolean modeAvailable(int mode);
public static native int modeContractVersion(int mode);   // 0 when the mode is unavailable

int ARENA  = 1;
int UNSAFE = 2;

int modes = modesEnabled();
if ((modes & (1 << ARENA)) != 0 && modeContractVersion(ARENA) == 1) {
    // Drive the shared-memory arena: one call per frame, all values from the buffer.
} else if ((modes & (1 << UNSAFE)) != 0) {
    // Same arena, read through sun.misc.Unsafe (JDK 8 / Android).
} else {
    // Classic FFI read-back. Always correct, and slowest.
}"##;
const EX_S3_C1: &str = r##"public static native long cosmosWorldCreate(double dt, int solverIterations, int ccdSubsteps,
        int orbitIntegration, int verletSubsteps, double nBodySofteningSq);
public static native boolean cosmosWorldSetCentralBody(long world, int celestialId);
public static native int cosmosWorldAddCelestial(long world, int celestialId, int maxShDegree);
public static native long cosmosSatelliteBuilder(double mass, double px, double py, double pz,
        double vx, double vy, double vz, double radius);
public static native long cosmosWorldInsertBody(long world, long builder);
public static native int cosmosWorldStep(long world, double dt);
public static native int cosmosBodyTranslationOut(long world, long body, long outTranslation);
public static native int cosmosWorldSave(long world, byte[] path);
public static native void cosmosWorldDestroy(long world);

// dt = 1 s, 8 solver iterations, 1 CCD substep, 2 = Yoshida4, 1 Verlet substep, no n-body softening
long world = cosmosWorldCreate(1.0, 8, 1, 2, 1, 0.0);
if (world == 0) throw new IllegalStateException("cosmos world: " + abiLastErrorCode());

cosmosWorldSetCentralBody(world, 3);       // 0 = Sun ... 3 = Earth ... 9 = Neptune; the central body sits at the origin
cosmosWorldAddCelestial(world, 3, 4);      // Earth gravity field, spherical harmonics to degree 4

// 1 t in a 7,000 km circular orbit (~7.546 km/s), radius 1 m
long satellite = cosmosWorldInsertBody(world,
        cosmosSatelliteBuilder(1000.0, 7.0e6, 0.0, 0.0, 0.0, 7.546e3, 0.0, 1.0));
if (satellite < 0) throw new IllegalStateException("insert: " + abiLastErrorCode());

try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(24);
    for (int i = 0; i < 5827; i++) {                  // about one orbit (T ~ 5827 s)
        int r = cosmosWorldStep(world, 1.0);           // >0 = advanced milliseconds (1 s -> 1000); <0 = skipped
        if (r < 0) { System.out.println("step " + i + " skipped (" + r + ")"); break; }
    }
    cosmosBodyTranslationOut(world, satellite, p.address());
    System.out.printf("satellite %.1f %.1f %.1f m%n",
            p.get(ValueLayout.JAVA_DOUBLE, 0),
            p.get(ValueLayout.JAVA_DOUBLE, 8),
            p.get(ValueLayout.JAVA_DOUBLE, 16));
}

byte[] path = "/var/tmp/mission.mps".getBytes(java.nio.charset.StandardCharsets.UTF_8);  // must be absolute
int rc = cosmosWorldSave(world, path);              // 1013 not absolute / 1015 not representable
if (rc != 0) System.out.println("save refused: " + rc);

cosmosWorldDestroy(world);"##;
const EX_S4_C2: &str = r##"use mps_formula::celestial_data::EARTH_GM;
use mps_formula::spaceflight::{kepler_period, plane_change_delta_v};

let (r_leo, r_geo) = (6_778_137.0, 42_164_000.0);          // 400 km LEO / GEO, metres

let period = kepler_period(EARTH_GM, r_leo).expect("r > 0");
let v_leo = (EARTH_GM / r_leo).sqrt();
let dv_plane = plane_change_delta_v(v_leo, 28.5_f64.to_radians()).unwrap();

println!("LEO period {:.1} min, 28.5 deg plane change {:.0} m/s", period / 60.0, dv_plane);"##;
const EX_S5_C1: &str = r##"softPipelineSetPushPop(world, 1);
softPipelineSetStrainLimit(world, 1.05, 0.9, 4);       // limit / omega / iterations
softPipelineSetBudget(world, 200_000, 600_000);        // per-step particle / edge caps

long rope = softBodyBuildRope(world,
        0, 0, 5, 0, 0, 0,     // start / end
        8, 1.0, 1e-5, 4,      // particles / particle mass / compliance / iterations
        1, 1, 0, 1);          // pin_start / pin_end / closed / bending

worldStep(world, 1.0 / 60.0);"##;
const EX_S6_C2: &str = r##"public static native long queryCastRay(long world, double ox, double oy, double oz,
        double dx, double dy, double dz, double max_toi, int solid,
        int flags, int memberships, int filter, int use_groups,
        long exclude_collider, int use_exclude_collider,
        long exclude_rigid_body, int use_exclude_rigid_body, long out_hit);

MemorySegment hit = arena.allocate(48);                 // RayHit
long collider = queryCastRay(world,
        0, 2, 0,  0, -1, 0, 100,                        // from (0,2,0) 100 m straight down
        1,                                              // solid = 1
        0, 0, 0, 0,                                     // flags = 0, groups ignored
        0, 0,                                           // no collider exclusion
        myBody, 1,                                      // exclude my own rigid body
        hit.address());

if (collider > 0) {
    double toi = hit.get(ValueLayout.JAVA_DOUBLE, 8);   // distance to impact (m)
    System.out.printf("ground at y = %.3f, collider %d%n", 2 - toi, collider);
}"##;
const EX_S7_C2: &str = r##"long id = characterBodyCreate(world,
        2 /* CapsuleY */, 0.9 /* half_height */, 0.35 /* radius */, 0, 0,
        0, 1, 0);                                        // spawn point
int cid = (int) id;

characterBodySetAutostep(world, cid, 1, 0.35, 0.2, 0);            // 0.35 m steps
characterBodySetSnapToGround(world, cid, 1, 0.5);                 // no floating downhill
characterBodySetSlopeAngles(world, cid, Math.toRadians(50), Math.toRadians(40)); // climb / slide
characterBodySetSlide(world, cid, 1);

MemorySegment mv = arena.allocate(32);               // EffectiveCharacterMovement
boolean grounded = characterBodyMove(world, cid, dx, dy, dz, dt, mv.address());
if (grounded && jumpPressed) characterBodyMove(world, cid, 0, 0.45, 0, dt, mv.address());"##;
const EX_S8_C1: &str = r##"long car = vehicleControllerCreate(world,
        1 /* Cuboid */, 1.0, 0.3, 2.0, 0,                // chassis half-extents
        0, 20, 0);                                       // spawn point
int vid = (int) car;

for (double x : new double[] {-0.9, 0.9})
    for (double z : new double[] {-1.5, 1.5})
        vehicleControllerAddWheel(world, vid,
                x, 0, z,          // suspension anchor in chassis space
                0, -1, 0,         // suspension direction (down)
                0, 0, -1,         // axle direction
                0.3,              // suspension rest length
                0.4,              // wheel radius
                24.0, 0.8, 0.8,   // stiffness / compression damping / relaxation damping
                1.5,              // side friction slip
                0.3,              // max suspension travel
                6000.0,           // max suspension force
                0.5);             // side friction stiffness

vehicleControllerSetEngineForce(world, vid, 0, 1200);  // per wheel
vehicleControllerSetSteering(world, vid, 0, Math.toRadians(6));
vehicleControllerUpdate(world, vid, dt);               // inject suspension/tyre forces
worldStep(world, dt);"##;
const EX_S9_C1: &str = r##"long zone = sensorZoneCreate(world,
        1 /* Cuboid */, 1.5, 1.0, 0.2, 0,                // a door-shaped volume
        0, 1, 0);
int zid = (int) zone;

sensorZoneSetEdge(world, zid, 1);        // fire only on the rising edge

// each frame
worldStep(world, dt);
if (sensorZonePoll(world, zid) && sensorZoneIsTriggered(world, zid)) {
    int n = sensorZoneContactCount(world, zid);
    sensorZoneGetContacts(world, zid, contacts.address(), n);   // array of ColliderHandleRaw
    sensorZoneConsume(world, zid);       // consume it so it cannot fire twice
}"##;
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
const EX_S11_C1: &str = r##"byte[] chunk = new byte[16 * 16 * 16];     // 0 = empty, non-zero = solid
long cb = colliderBuilderCreateVoxelBytes(chunk,
        16, 16, 16,                        // grid size on each axis
        0.5, 0.5, 0.5,                     // cell size (m)
        ox, oy, oz,                        // chunk origin
        0 /* mode */, 0 /* dynamic_body */, 0, 0);
long ground = worldInsertCollider(world, colliderBuilderBuild(cb));   // static: no parent body"##;
const EX_S12_C1: &str = r##"worldInitCollisionEventRing(world, 4096);
worldInitContactForceEventRing(world, 1024);

// each frame
worldStep(world, dt);

MemorySegment ev = arena.allocate(32L * 256);                     // CollisionEventRecord = 32 B
int n = worldDrainCollisionEventRing(world, ev.address(), 256);
for (int i = 0; i < n; i++) {
    long base = i * 32L;
    boolean started = ev.get(ValueLayout.JAVA_BYTE, base) != 0;    // started / stopped
    long c1 = ev.get(ValueLayout.JAVA_LONG, base + 8);
    long c2 = ev.get(ValueLayout.JAVA_LONG, base + 16);
    boolean sensor = ev.get(ValueLayout.JAVA_BYTE, base + 24) != 0;
}"##;
const EX_S13_C1: &str = r##"debugRecordingStart(world, 600);       // ring buffer; the oldest frame is dropped when full
// after each step:
debugRecordingCapture(world);          // no-op when not recording, so call it unconditionally
debugRecordingStop(world);             // returns the number of retained frames

MemorySegment blob = arena.allocate(8L * blobSlotsF64);
int written = debugRecordingExport(world, blob.address(), blobSlotsF64);
// the first two slots are [frame_count, f64_per_frame_max]; each frame starts with the MPSDR01 magic"##;

/// Working examples — migrated from the README.
///
/// Prose lives in `i18n/locales/*.ftl`; code lives in the constants above so a
/// snippet can never be mangled by the i18n pipeline.
pub fn Examples() -> Element {
    rsx! {
        section { id: "sec-examples", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("ex-tag") } }
                h1 { class: "page-title", { t!("ex-title") } }
                p { class: "page-desc", { t!("ex-desc") } }
            }
            div { class: "page-index", "01·6" }
        }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ex-s1-title") } }
                p { class: "p-lead", { t!("ex-s1-p1") } }
                div { class: "code-block",
                    pre { code { { EX_S1_C2 } } }
                }
                p { class: "p-muted", { t!("ex-s1-p3") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s2-title") } }
                p { class: "p-lead", { t!("ex-s2-p1") } }
                ol { class: "ol-plain",
                    li { { t!("ex-s2-ol2-1") } }
                    li { { t!("ex-s2-ol2-2") } }
                }
                p { class: "p-muted", { t!("ex-s2-p3") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("ex-s2-t4-h1") } }
                            th { { t!("ex-s2-t4-h2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("ex-s2-t4-r1c1") } }
                                td { { t!("ex-s2-t4-r1c2") } }
                            }
                            tr {
                                td { { t!("ex-s2-t4-r2c1") } }
                                td { { t!("ex-s2-t4-r2c2") } }
                            }
                            tr {
                                td { { t!("ex-s2-t4-r3c1") } }
                                td { { t!("ex-s2-t4-r3c2") } }
                            }
                            tr {
                                td { { t!("ex-s2-t4-r4c1") } }
                                td { { t!("ex-s2-t4-r4c2") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("ex-s2-p5") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("ex-s2-t6-h1") } }
                            th { { t!("ex-s2-t6-h2") } }
                        } }
                        tbody {
                        }
                    }
                }
                p { class: "p-muted", { t!("ex-s2-p7") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("ex-s2-t8-h1") } }
                            th { { t!("ex-s2-t8-h2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("ex-s2-t8-r1c1") } }
                                td { { t!("ex-s2-t8-r1c2") } }
                            }
                            tr {
                                td { { t!("ex-s2-t8-r2c1") } }
                                td { { t!("ex-s2-t8-r2c2") } }
                            }
                            tr {
                                td { { t!("ex-s2-t8-r3c1") } }
                                td { { t!("ex-s2-t8-r3c2") } }
                            }
                            tr {
                                td { { t!("ex-s2-t8-r4c1") } }
                                td { { t!("ex-s2-t8-r4c2") } }
                            }
                            tr {
                                td { { t!("ex-s2-t8-r5c1") } }
                                td { { t!("ex-s2-t8-r5c2") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("ex-s2-p9") } }
                p { class: "p-muted", { t!("ex-s2-p10") } }
                div { class: "code-block",
                    pre { code { { EX_S2_C11 } } }
                }
                p { class: "p-muted", { t!("ex-s2-p12") } }
                p { class: "p-muted", { t!("ex-s2-p13") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s3-title") } }
                div { class: "code-block",
                    pre { code { { EX_S3_C1 } } }
                }
                p { class: "p-muted", { t!("ex-s3-p2") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s4-title") } }
                p { class: "p-lead", { t!("ex-s4-p1") } }
                div { class: "code-block",
                    pre { code { { EX_S4_C2 } } }
                }
                p { class: "p-muted", { t!("ex-s4-p3") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s5-title") } }
                div { class: "code-block",
                    pre { code { { EX_S5_C1 } } }
                }
                p { class: "p-muted", { t!("ex-s5-p2") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s6-title") } }
                p { class: "p-lead", { t!("ex-s6-p1") } }
                div { class: "code-block",
                    pre { code { { EX_S6_C2 } } }
                }
                p { class: "p-muted", { t!("ex-s6-p3") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s7-title") } }
                p { class: "p-lead", { t!("ex-s7-p1") } }
                div { class: "code-block",
                    pre { code { { EX_S7_C2 } } }
                }
                p { class: "p-muted", { t!("ex-s7-p3") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s8-title") } }
                div { class: "code-block",
                    pre { code { { EX_S8_C1 } } }
                }
                p { class: "p-muted", { t!("ex-s8-p2") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s9-title") } }
                div { class: "code-block",
                    pre { code { { EX_S9_C1 } } }
                }
                p { class: "p-muted", { t!("ex-s9-p2") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s10-title") } }
                div { class: "code-block",
                    pre { code { { EX_S10_C1 } } }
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

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s12-title") } }
                div { class: "code-block",
                    pre { code { { EX_S12_C1 } } }
                }
                p { class: "p-muted", { t!("ex-s12-p2") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ex-s13-title") } }
                div { class: "code-block",
                    pre { code { { EX_S13_C1 } } }
                }
                p { class: "p-muted", { t!("ex-s13-p2") } }
            }

        }
    }
}
