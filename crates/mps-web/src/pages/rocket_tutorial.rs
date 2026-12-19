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
