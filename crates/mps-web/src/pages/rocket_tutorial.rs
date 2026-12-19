use dioxus::prelude::*;
use dioxus_i18n::t;

const RKT_S4_C1: &str = r##"// MPSNative declares the natives; this file is the program.
static final int    EARTH = 3;                       // 0 = Sun .. 9 = Neptune
static final double MU = 3.9860044147e14;            // m^3/s^2
static final double RE = 6_378_136.3e0;              // m — the engine's altitude basis
static final double G0 = 9.80665, DT = 0.5;

// dry, propellant, thrust, Isp per stage (bottom first)
static final double[][] ST = {
    {130_000, 2_150_000, 34_500_000, 263},
    { 40_000,   450_000,  5_000_000, 421},
    { 12_000,   105_000,  1_000_000, 421},
};
static final double PAYLOAD = 100_000;

// (time since liftoff [s], elevation above the local horizon [deg]) — a constant table,
// not a tuned feedback loop; see lesson 4 for why holding one angle cannot work.
static final double[][] PITCH = {{10, 90}, {153, 31.6}, {599, 19.6}, {1134, 3.5}};

static double stackedMass(int stage) {               // mass at this stage's ignition
    double m = PAYLOAD;
    for (int i = stage; i < ST.length; i++) m += ST[i][0] + ST[i][1];
    return m;
}

static double elevation(double t) {
    for (int i = PITCH.length - 1; i >= 0; i--)
        if (t >= PITCH[i][0]) return Math.toRadians(PITCH[i][1]);
    return Math.toRadians(PITCH[0][1]);
}

/** One stage: a fresh world, Earth with J2 + atmosphere, the body, and an arena for thrust. */
static long launch(int stage, double[] state, double[] speedSum) { ... }

// per step, inside the burn:
double m        = m0 - mdot * t;                     // what the mass WOULD be
double thrust   = ST[stage][2] * m0 / m;             // so a = F/m0 = T/m  (fact 1)
double el       = elevation(t);
double fx = thrust * Math.cos(el) * east.x, ... ;    // along-track + local vertical
writeCommand(arena, 0 /*AddForce*/, 0 /*body index*/, fx, fy, fz);
commit(arena);
int r = cosmosWorldStep(world, DT);                  // drain -> integrate -> publish"##;
const RKT_S5_C4: &str = r##"ideal     10 189.800 m/s   (3 281.195 + 4 177.955 + 2 730.650, Tsiolkovsky per stage)
delivered  9 399.860 m/s   (3 281.189 + 4 177.955 + 1 940.716, integral of T/m(t) over the burn)
required   8 269.506 m/s   (7 371.378 speed + 882.667 gravity + 15.461 drag)"##;

const RKT_S4_C1_FFM: &str = r##"import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

// RocketBurnFfm.java -- the burn loop's one native call through FFM. The stage
// table, the mass arithmetic and the shared-arena command stay host code, so this
// is RKT_S4_C1 with `world` as an ADDRESS instead of the JNI handle.
Linker linker = Linker.nativeLinker();
SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(worldLib), arena);
MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);   // struct Bool

// Probe the cdylib before the first call: a Bool return goes through an allocator.
MethodHandle supportsFfm = linker.downcallHandle(
        lib.find("abi_supports_ffm").orElseThrow(), FunctionDescriptor.of(BOOL));
if (((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0L) == 0)
    throw new IllegalStateException("not an FFM-capable build");

MethodHandle cosmosWorldStep = linker.downcallHandle(
        lib.find("cosmos_world_step").orElseThrow(),
        FunctionDescriptor.of(JAVA_INT, ADDRESS, C_DOUBLE));
MethodHandle lastErrorCode = linker.downcallHandle(
        lib.find("last_error_code").orElseThrow(), FunctionDescriptor.of(JAVA_INT));

// per step, inside the burn: the arithmetic and the command are the lines above,
// and only the step call changes shape.
writeCommand(arena, 0 /*AddForce*/, 0 /*body index*/, fx, fy, fz);
commit(arena);
int r = (int) cosmosWorldStep.invokeExact(world, DT);  // drain -> integrate -> publish
if (r < 0) throw new IllegalStateException(
        "step " + r + ", err " + (int) lastErrorCode.invokeExact());"##;

// The burn loop from a Rust host: the stage table, the mass arithmetic and the
// arena header stay host code, so only the step call and the error slot are
// declared. The full three-stage ascent (separations, pose seqlock, closed-loop
// stage-3 cutoff) is crates/mps-test/src/cosmos/rocket.rs.
const RKT_S4_C1_RUST: &str = r##"// rocket_burn.rs -- one burn stage through the C ABI from a Rust host.

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

// struct Bool is one byte in the header; this program passes none, but the
// layout is declared so the mirror stays complete.
#[repr(C)]
struct Bool {
    _0: u8,
}

#[repr(C)]
struct CosmosWorld {
    _private: [u8; 0],
}

#[repr(C)]
struct CosmosRigidBodyBuilder {
    _private: [u8; 0],
}

unsafe extern "C" {
    fn cosmos_world_create(
        dt: f64,
        solver_iterations: u32,
        ccd_substeps: u32,
        orbit_integration: u32,
        verlet_substeps: u32,
        n_body_softening_sq: f64,
    ) -> *mut CosmosWorld;
    fn cosmos_world_destroy(world: *mut CosmosWorld);
    fn cosmos_world_set_central_body(world: *mut CosmosWorld, id: i32) -> u8;
    fn cosmos_world_add_celestial(
        world: *mut CosmosWorld,
        celestial_id: i32,
        max_sh_degree: u32,
    ) -> i32;
    fn cosmos_satellite_builder(
        mass: f64,
        px: f64,
        py: f64,
        pz: f64,
        vx: f64,
        vy: f64,
        vz: f64,
        radius: f64,
    ) -> *mut CosmosRigidBodyBuilder;
    fn cosmos_world_insert_body(
        world: *mut CosmosWorld,
        builder: *mut CosmosRigidBodyBuilder,
    ) -> u64;
    fn cosmos_world_create_shared_arena(
        world: *mut CosmosWorld,
        max_bodies: u32,
        max_commands: u32,
        out_address: *mut u64,
        out_size: *mut u64,
    ) -> i32;
    fn cosmos_world_step(world: *mut CosmosWorld, dt: f64) -> i32;
    fn cosmos_body_linvel_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
    fn last_error_code() -> u32;
}

const MU_EARTH: f64 = 3.986004415e14; // m^3/s^2
const R_LEO: f64 = 7.0e6; // m, 622 km altitude
const G0: f64 = 9.80665;
const DT: f64 = 0.5; // s, one burn step
const BURN_S: f64 = 60.0;

// Stage 3 of the table: dry mass, propellant, thrust, Isp.
const DRY: f64 = 12_000.0;
const PROPELLANT: f64 = 105_000.0;
const THRUST: f64 = 1_000_000.0;
const ISP: f64 = 421.0;

// CommandType 0 = AddForce; the slot offsets are the shared arena protocol v3.
unsafe fn write_command(a: *mut u8, cmd: u32, body_index: u32, fx: f64, fy: f64, fz: f64) {
    unsafe {
        let ring = (a.add(96) as *const u64).read_unaligned(); // cmd_ring_offset
        let stride = (a.add(56) as *const u32).read_unaligned(); // cmd_slot_stride
        let cap = (a.add(28) as *const u32).read_unaligned(); // max_commands
        let n = (a.add(44) as *const u32).read_unaligned(); // cmd_write = pending commands
        let slot = a.add(ring as usize + (n % cap) as usize * stride as usize);
        (slot as *mut u32).write_unaligned(cmd);
        (slot.add(4) as *mut u32).write_unaligned(body_index); // arena index, not the handle
        (slot.add(8) as *mut f64).write_unaligned(fx);
        (slot.add(16) as *mut f64).write_unaligned(fy);
        (slot.add(24) as *mut f64).write_unaligned(fz);
        (a.add(44) as *mut u32).write_unaligned(n + 1); // commit: the next step drains it
    }
}

fn main() {
    unsafe {
        // A fresh world for the stage: Earth with the point-mass field.
        let world = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
        assert!(!world.is_null(), "world creation failed");
        assert_ne!(cosmos_world_set_central_body(world, 3), 0, "central body");
        assert!(cosmos_world_add_celestial(world, 3, 0) >= 0, "celestial");

        let m0 = DRY + PROPELLANT; // mass at this stage's ignition
        let mdot = THRUST / (ISP * G0);
        let v_leo = (MU_EARTH / R_LEO).sqrt();
        let body = cosmos_world_insert_body(
            world,
            cosmos_satellite_builder(m0, R_LEO, 0.0, 0.0, 0.0, v_leo, 0.0, 10.0),
        );
        assert_ne!(body, 0, "insert failed");

        let mut base: u64 = 0;
        let mut size: u64 = 0;
        assert_eq!(
            cosmos_world_create_shared_arena(world, 4, 64, &mut base, &mut size),
            1,
            "arena"
        );
        let a = base as *mut u8;

        // Mandatory handshake: flags bits 16..32 declare command protocol 3.
        let flags = (a.add(12) as *const u32).read_unaligned();
        (a.add(12) as *mut u32).write_unaligned((flags & 0xFFFF) | (3 << 16));

        let mut t = 0.0;
        let mut v = Vec3::default();
        while t < BURN_S {
            let m = m0 - mdot * t; // what the mass WOULD be
            let thrust = THRUST * m0 / m; // so a = F/m0 = T/m (fact 1)
            // Prograde at the insertion point; the page's PITCH table splits the
            // same thrust between along-track and local vertical.
            write_command(
                a, 0, /* AddForce */
                0, /* body index */
                0.0, thrust, 0.0,
            );
            let r = cosmos_world_step(world, DT); // drain -> integrate -> publish
            if r < 0 {
                panic!("step {r}, err {}", last_error_code());
            }
            assert_eq!(cosmos_body_linvel_out(world, body, &mut v), 1);
            t += DT;
        }

        let speed = (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
        println!(
            "after {BURN_S:.0} s: v {speed:.2} m/s, propellant {:.0} kg",
            mdot * t
        );

        cosmos_world_destroy(world);
    }
}"##;

/// A three-stage rocket reaches orbit — migrated from the README.
///
/// Prose lives in `i18n/locales/*.ftl`; code lives in the constants above so a
/// snippet can never be mangled by the i18n pipeline.
pub fn RocketTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-rocket", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("rkt-tag") } }
                h1 { class: "page-title", { t!("rkt-title") } }
                p { class: "page-desc", { t!("rkt-desc") } }
            }
            div { class: "page-index", "T·26" }
        }

            div { class: "section-card",
                p { class: "p-lead", { t!("rkt-s1-p1") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rkt-s2-title") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("rkt-s2-t1-h1") } }
                            th { { t!("rkt-s2-t1-h2") } }
                            th { { t!("rkt-s2-t1-h3") } }
                            th { { t!("rkt-s2-t1-h4") } }
                            th { { t!("rkt-s2-t1-h5") } }
                            th { { t!("rkt-s2-t1-h6") } }
                            th { { t!("rkt-s2-t1-h7") } }
                            th { { t!("rkt-s2-t1-h8") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("rkt-s2-t1-r1c1") } }
                                td { { t!("rkt-s2-t1-r1c2") } }
                                td { { t!("rkt-s2-t1-r1c3") } }
                                td { { t!("rkt-s2-t1-r1c4") } }
                                td { { t!("rkt-s2-t1-r1c5") } }
                                td { { t!("rkt-s2-t1-r1c6") } }
                                td { { t!("rkt-s2-t1-r1c7") } }
                                td { { t!("rkt-s2-t1-r1c8") } }
                            }
                            tr {
                                td { { t!("rkt-s2-t1-r2c1") } }
                                td { { t!("rkt-s2-t1-r2c2") } }
                                td { { t!("rkt-s2-t1-r2c3") } }
                                td { { t!("rkt-s2-t1-r2c4") } }
                                td { { t!("rkt-s2-t1-r2c5") } }
                                td { { t!("rkt-s2-t1-r2c6") } }
                                td { { t!("rkt-s2-t1-r2c7") } }
                                td { { t!("rkt-s2-t1-r2c8") } }
                            }
                            tr {
                                td { { t!("rkt-s2-t1-r3c1") } }
                                td { { t!("rkt-s2-t1-r3c2") } }
                                td { { t!("rkt-s2-t1-r3c3") } }
                                td { { t!("rkt-s2-t1-r3c4") } }
                                td { { t!("rkt-s2-t1-r3c5") } }
                                td { { t!("rkt-s2-t1-r3c6") } }
                                td { { t!("rkt-s2-t1-r3c7") } }
                                td { { t!("rkt-s2-t1-r3c8") } }
                            }
                            tr {
                                td { { t!("rkt-s2-t1-r4c1") } }
                                td { { t!("rkt-s2-t1-r4c2") } }
                                td { { t!("rkt-s2-t1-r4c3") } }
                                td { { t!("rkt-s2-t1-r4c4") } }
                                td { { t!("rkt-s2-t1-r4c5") } }
                                td { { t!("rkt-s2-t1-r4c6") } }
                                td { { t!("rkt-s2-t1-r4c7") } }
                                td { { t!("rkt-s2-t1-r4c8") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("rkt-s2-p2") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rkt-s3-title") } }
                ol { class: "ol-plain",
                    li { { t!("rkt-s3-ol1-1") } }
                    li { { t!("rkt-s3-ol1-2") } }
                    li { { t!("rkt-s3-ol1-3") } }
                }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rkt-s4-title") } }
                // No C frame: RKT_S4_C1 is a Java-side sketch whose launch body is elided.
                div { class: "code-lang-group",
                    pre { "data-lang": "jni", code { { RKT_S4_C1 } } }
                    pre { "data-lang": "ffm", code { { RKT_S4_C1_FFM } } }
                    pre { "data-lang": "rust", code { { RKT_S4_C1_RUST } } }
                }
                p { class: "p-muted", { t!("rkt-s4-p2") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rkt-s5-title") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("rkt-s5-t1-h1") } }
                            th { { t!("rkt-s5-t1-h2") } }
                            th { { t!("rkt-s5-t1-h3") } }
                            th { { t!("rkt-s5-t1-h4") } }
                            th { { t!("rkt-s5-t1-h5") } }
                            th { { t!("rkt-s5-t1-h6") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("rkt-s5-t1-r1c1") } }
                                td { { t!("rkt-s5-t1-r1c2") } }
                                td { { t!("rkt-s5-t1-r1c3") } }
                                td { { t!("rkt-s5-t1-r1c4") } }
                                td { { t!("rkt-s5-t1-r1c5") } }
                                td { { t!("rkt-s5-t1-r1c6") } }
                            }
                            tr {
                                td { { t!("rkt-s5-t1-r2c1") } }
                                td { { t!("rkt-s5-t1-r2c2") } }
                                td { { t!("rkt-s5-t1-r2c3") } }
                                td { { t!("rkt-s5-t1-r2c4") } }
                                td { { t!("rkt-s5-t1-r2c5") } }
                                td { { t!("rkt-s5-t1-r2c6") } }
                            }
                            tr {
                                td { { t!("rkt-s5-t1-r3c1") } }
                                td { { t!("rkt-s5-t1-r3c2") } }
                                td { { t!("rkt-s5-t1-r3c3") } }
                                td { { t!("rkt-s5-t1-r3c4") } }
                                td { { t!("rkt-s5-t1-r3c5") } }
                                td { { t!("rkt-s5-t1-r3c6") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("rkt-s5-p2") } }
                p { class: "p-muted", { t!("rkt-s5-p3") } }
                div { class: "code-block",
                    pre { code { { RKT_S5_C4 } } }
                }
                p { class: "p-muted", { t!("rkt-s5-p5") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rkt-s6-title") } }
                p { class: "p-lead", { t!("rkt-s6-p1") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rkt-s7-title") } }
                ol { class: "ol-plain",
                    li { { t!("rkt-s7-ol1-1") } }
                    li { { t!("rkt-s7-ol1-2") } }
                    li { { t!("rkt-s7-ol1-3") } }
                    li { { t!("rkt-s7-ol1-4") } }
                    li { { t!("rkt-s7-ol1-5") } }
                    li { { t!("rkt-s7-ol1-6") } }
                }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rkt-s8-title") } }
                p { class: "p-lead", { t!("rkt-s8-p1") } }
            }

        }
    }
}
