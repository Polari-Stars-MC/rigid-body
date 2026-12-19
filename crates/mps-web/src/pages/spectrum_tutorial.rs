use dioxus::prelude::*;
use dioxus_i18n::t;

const SPC_S1_C2: &str = r##"dust_lab/
  src/org/polaris2023/mps/MPSNative.java    native declarations (the class name must be exactly this)
  src/org/polaris2023/mps/DustLab.java      the program"##;
const SPC_S1_C3: &str = r##"cargo build --release -p mps-jni                        # the host library is always pure CPU
cargo build --release -p mps-gpu -p mps-vulkan  # dispatcher + backend; put them next to it
javac -d out src/org/polaris2023/mps/*.java
java -cp out org.polaris2023.mps.DustLab "$PWD/target/release/libmps.so""##;
const SPC_S2_C1: &str = r##"long world = worldCreate(0, -9.81, 0);

int fluid = (int) fluidCreate(world, 0, -9.81, 0,
        0.25,            // smoothing radius h
        2000.0,          // equation-of-state stiffness k
        1000.0,          // rest density
        0.01,            // viscosity
        0.02);           // surface tension
if (fluid < 0) throw new IllegalStateException("fluidCreate: " + abiLastErrorCode());

// 100k particles: an 80 x 80 x 16 block, 1 g each (built once, not per frame)
for (int i = 0; i < 80; i++)
    for (int j = 0; j < 80; j++)
        for (int k = 0; k < 16; k++)
            fluidAddParticle(world, fluid,
                    i * 0.1, 5.0 + k * 0.1, j * 0.1,
                    0, 0, 0, 1.0e-3);

// Force fields: one call each, applied to the whole pool, no per-particle loop
fluidForceFieldAddUniform(world, fluid, 0, -9.81, 0, 1);
fluidForceFieldAddWind(world, fluid, 6, 0, 0, 0.5, 1);
fluidForceFieldAddPointGravity(world, fluid, 4, 5, 4, 2.0, 0.5, 1);
fluidForceFieldAddVortex(world, fluid, 4, 5, 4, 0, 1, 0, 1.5, 1);"##;
const SPC_S3_C2: &str = r##"private static final int  QUEUE_CAP    = 1 << 16;   // must be a power of two, capped at 1 << 20
private static final int  QUEUE_STRIDE = 7;         // body_id + force(3) + torque(3)
private static final long Q_HEADER  = 64;           // capacity@0 head@8 tail@16 gen@24 stride@32 flags@36
private static final long Q_BITMAP  = ((QUEUE_CAP + 63) / 64) * 8;
private static final long Q_PAYLOAD = Q_HEADER + Q_BITMAP;
private static final VarHandle LONG = ValueLayout.JAVA_LONG.varHandle();

MemorySegment queue = arena.allocate(Q_PAYLOAD + (long) QUEUE_CAP * QUEUE_STRIDE * 8, 64);
queue.set(ValueLayout.JAVA_LONG, 0, QUEUE_CAP);      // capacity: a power of two, Rust derives the mask from it
queue.set(ValueLayout.JAVA_INT, 32, QUEUE_STRIDE);   // stride: 6 or 7"##;
const SPC_S3_C4: &str = r##"long head = (long) LONG.getAcquire(queue, 8L);
for (int s = 0; s < QUEUE_CAP; s++) {
    int  idx  = (int) ((head + s) & (QUEUE_CAP - 1));
    long slot = Q_PAYLOAD + (long) idx * QUEUE_STRIDE * 8;

    // The slot is an f64 array: the handle is written as a number (Rust casts slot[0] to u64), never bit-wise
    queue.set(ValueLayout.JAVA_DOUBLE, slot,      (double) handles[s]);
    queue.set(ValueLayout.JAVA_DOUBLE, slot + 8,  fx);
    queue.set(ValueLayout.JAVA_DOUBLE, slot + 16, fy);
    queue.set(ValueLayout.JAVA_DOUBLE, slot + 24, fz);
    queue.set(ValueLayout.JAVA_DOUBLE, slot + 32, tx);   // torque is omitted when stride = 6
    queue.set(ValueLayout.JAVA_DOUBLE, slot + 40, ty);
    queue.set(ValueLayout.JAVA_DOUBLE, slot + 48, tz);

    long word = Q_HEADER + ((long) idx >>> 6) * 8;       // bitmap: one bit per slot
    LONG.setRelease(queue, word, (long) LONG.get(queue, word) | (1L << (idx & 63)));
}
LONG.setRelease(queue, 8L, head + QUEUE_CAP);            // publish head

rigidBodyConsumeForceQueue(world, queue.address());       // consume and clear the bits, before worldStep
worldStep(world, 1.0 / 60.0);"##;
const SPC_S4_C1: &str = r##"fluidSetStackMode(world, fluid, 1);                       // per-cell: the GPU-friendly stack layout
fluidSetStepOptions(world, fluid, 1, 1, 1, 0);            // SIMD / parallel / do not skip the non-finite sweep
fluidSetPipelineLimits(world, fluid,
        200_000 /* particle cap */, 256 /* cells per axis */, 1 << 20 /* cell cap */, 1 << 22 /* pair cap */);

fluidSetGpuMode(world, fluid, 0);                         // 0 = AUTO: probe a device on the next step
fluidSetGpuThreshold(world, fluid, 4096);                 // below 4096 particles stay on the CPU (default 512)
fluidSetGpuAdapterPolicy(world, fluid, 0, 1, 1);          // no software adapters / reject virtual GPUs / third flag ignored (no f32 path)

fluidStep(world, fluid, 1.0 / 60.0);

// Did it really run on a GPU? Read the report instead of guessing (FluidBackendReport, 16 bytes)
MemorySegment backend = arena.allocate(16);
if (fluidGetBackend(world, fluid, backend.address())) {
    int     code      = backend.get(ValueLayout.JAVA_INT, 0);
    boolean onGpu     = backend.get(ValueLayout.JAVA_BYTE, 4) != 0;
    int     reason    = backend.get(ValueLayout.JAVA_INT, 8);
    boolean hasDevice = backend.get(ValueLayout.JAVA_BYTE, 12) != 0;
    System.out.printf("backend=%d gpu=%b reason=%d device=%b%n", code, onGpu, reason, hasDevice);
}"##;
const SPC_S5_C1: &str = r##"MemorySegment rgb = arena.allocate(24);                   // three f64: r / g / b

for (int f = 0; f < 600; f++) {
    pushForceBatch(queue, handles);                       // the write + publish loop from step 2
    rigidBodyConsumeForceQueue(world, queue.address());
    worldStep(world, 1.0 / 60.0);                         // rigid bodies
    fluidStep(world, fluid, 1.0 / 60.0);                   // particle cloud (force fields apply here)

    if (f % 20 != 0) continue;

    boolean ok = tyndallSpectralFullFromWorld(world,
            0 /* TYNDALL_SOURCE_FLUID */, fluid,          // read the particles straight out of the world
            0, 8, -6,                                     // ray origin
            0, -0.35, 1,                                  // ray direction
            12.0,                                         // ray length
            0.25,                                         // smoothing radius, match the SPH h
            0.9, 2.2, 5.4,                                // sigma_sca r/g/b - stronger at blue = bluish smoke
            1.0, 2.5, 6.0,                                // sigma_ext r/g/b
            0.6,                                          // Henyey-Greenstein anisotropy g
            1.0, 1.0, 1.0,                                // light rgb
            32,                                           // samples per segment
            3,                                            // multiple-scattering orders; 1 = single scattering
            0.5,                                          // geometric_factor
            rgb.address(), rgb.address() + 8, rgb.address() + 16);

    if (ok) {
        System.out.printf("frame %3d  rgb %.4f %.4f %.4f%n", f,
                rgb.get(ValueLayout.JAVA_DOUBLE, 0),
                rgb.get(ValueLayout.JAVA_DOUBLE, 8),
                rgb.get(ValueLayout.JAVA_DOUBLE, 16));
    }
}"##;
const SPC_S6_C2: &str = r##"use mps_formula::tyndall_spectral::{mie_spectral_samples, spectral_samples_to_rgb};

// 120 nm dust, refractive index 1.33 + 0.001i, 81 samples across 380-780 nm
let samples = mie_spectral_samples(120e-9, 1.33, 0.001, 81).expect("valid Mie parameters");
// samples: Vec<(lambda_nm, sigma_sca, sigma_ext)>, ascending

let spectrum: Vec<(f64, f64)> = samples.iter().map(|&(l, s, _)| (l, s)).collect();
print_spectrum(&spectrum);                        // your plot / dump

if let Some(rgb) = spectral_samples_to_rgb(&spectrum) {
    // linear sRGB, normalised by the y-bar integral: a flat spectrum is unit radiance
    println!("chromaticity ~= ({:.3}, {:.3}, {:.3})", rgb.r, rgb.g, rgb.b);
}"##;

/// A dust-cloud spectrum bench — migrated from the README.
///
/// Prose lives in `i18n/locales/*.ftl`; code lives in the constants above so a
/// snippet can never be mangled by the i18n pipeline.
pub fn SpectrumTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-spectrum", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("spc-tag") } }
                h1 { class: "page-title", { t!("spc-title") } }
                p { class: "page-desc", { t!("spc-desc") } }
            }
            div { class: "page-index", "T·27" }
        }

            div { class: "section-card",
                p { class: "p-lead", { t!("spc-s1-p1") } }
                div { class: "code-block",
                    pre { code { { SPC_S1_C2 } } }
                }
                div { class: "code-block",
                    pre { code { { SPC_S1_C3 } } }
                }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("spc-s2-title") } }
                div { class: "code-block",
                    pre { code { { SPC_S2_C1 } } }
                }
                p { class: "p-muted", { t!("spc-s2-p2") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("spc-s3-title") } }
                p { class: "p-lead", { t!("spc-s3-p1") } }
                div { class: "code-block",
                    pre { code { { SPC_S3_C2 } } }
                }
                p { class: "p-muted", { t!("spc-s3-p3") } }
                div { class: "code-block",
                    pre { code { { SPC_S3_C4 } } }
                }
                p { class: "p-muted", { t!("spc-s3-p5") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("spc-s4-title") } }
                div { class: "code-block",
                    pre { code { { SPC_S4_C1 } } }
                }
                p { class: "p-muted", { t!("spc-s4-p2") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("spc-s4-t3-h1") } }
                            th { { t!("spc-s4-t3-h2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("spc-s4-t3-r1c1") } }
                                td { { t!("spc-s4-t3-r1c2") } }
                            }
                            tr {
                                td { { t!("spc-s4-t3-r2c1") } }
                                td { { t!("spc-s4-t3-r2c2") } }
                            }
                            tr {
                                td { { t!("spc-s4-t3-r3c1") } }
                                td { { t!("spc-s4-t3-r3c2") } }
                            }
                            tr {
                                td { { t!("spc-s4-t3-r4c1") } }
                                td { { t!("spc-s4-t3-r4c2") } }
                            }
                            tr {
                                td { { t!("spc-s4-t3-r5c1") } }
                                td { { t!("spc-s4-t3-r5c2") } }
                            }
                            tr {
                                td { { t!("spc-s4-t3-r6c1") } }
                                td { { t!("spc-s4-t3-r6c2") } }
                            }
                            tr {
                                td { { t!("spc-s4-t3-r7c1") } }
                                td { { t!("spc-s4-t3-r7c2") } }
                            }
                            tr {
                                td { { t!("spc-s4-t3-r8c1") } }
                                td { { t!("spc-s4-t3-r8c2") } }
                            }
                            tr {
                                td { { t!("spc-s4-t3-r9c1") } }
                                td { { t!("spc-s4-t3-r9c2") } }
                            }
                            tr {
                                td { { t!("spc-s4-t3-r10c1") } }
                                td { { t!("spc-s4-t3-r10c2") } }
                            }
                            tr {
                                td { { t!("spc-s4-t3-r11c1") } }
                                td { { t!("spc-s4-t3-r11c2") } }
                            }
                            tr {
                                td { { t!("spc-s4-t3-r12c1") } }
                                td { { t!("spc-s4-t3-r12c2") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("spc-s4-p4") } }
                p { class: "p-muted", { t!("spc-s4-p5") } }
                p { class: "p-muted", { t!("spc-s4-p6") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("spc-s5-title") } }
                div { class: "code-block",
                    pre { code { { SPC_S5_C1 } } }
                }
                p { class: "p-muted", { t!("spc-s5-p2") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("spc-s6-title") } }
                p { class: "p-lead", { t!("spc-s6-p1") } }
                div { class: "code-block",
                    pre { code { { SPC_S6_C2 } } }
                }
                p { class: "p-muted", { t!("spc-s6-p3") } }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("spc-s7-title") } }
                ul { class: "ul-plain",
                    li { { t!("spc-s7-ul1-1") } }
                    li { { t!("spc-s7-ul1-2") } }
                    li { { t!("spc-s7-ul1-3") } }
                    li { { t!("spc-s7-ul1-4") } }
                }
            }

        }
    }
}
