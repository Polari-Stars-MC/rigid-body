use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, not in `rsx!` string literals: a
// literal inside `rsx!` is parsed as a format string, so the braces in Java would
// start an interpolation. Interpolating the constant as an expression renders the
// text verbatim.

const MPSNATIVE_JAVA: &str = r##"// MPSNative.java — declarations only: package line, class, natives.
package org.polaris2023.mps;

public final class MPSNative {
    private MPSNative() {}

    public static native long worldCreate(double gx, double gy, double gz);
    public static native void worldDestroy(long world);
    public static native void worldStep(long world, double dt);
    public static native long rigidBodyBuilderCreate(int status);
    public static native void rigidBodyBuilderSetTranslation(long builder, double x, double y, double z);
    public static native long rigidBodyBuilderBuild(long builder);
    public static native long worldInsertRigidBody(long world, long memory_handle);
    public static native long colliderBuilderCreateSphere(double x, double y, double z, double radius);
    public static native long colliderBuilderBuild(long builder);
    public static native long worldInsertColliderWithParent(long world, long memory_handle, long parent);
    public static native void rigidBodyGetTranslationOut(long world, long body, long out_translation);
    public static native int abiLastErrorCode();
}"##;

const MAIN_JAVA: &str = r##"// MPSTest.java — the program; the static import keeps unqualified calls compiling.
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class MPSTest {
    private static final int DYNAMIC = 0;          // BodyStatus_Dynamic

    public static void main(String[] args) {
        System.load(args[0]);                      // libmps.so / mps.dll / libmps.dylib

        long world = worldCreate(0, -9.81, 0);      // gravity along -y
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetTranslation(builder, 0, 10, 0);
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));   // builder ownership transfers
        worldInsertColliderWithParent(
                world, colliderBuilderBuild(colliderBuilderCreateSphere(0, 0, 0, 0.5)), body);

        try (Arena arena = Arena.ofConfined()) {
            MemorySegment p = arena.allocate(24);   // Vec3 = 3 x f64
            for (int i = 0; i < 240; i++) {
                worldStep(world, 1.0 / 60.0);
                if (abiLastErrorCode() != 0) {      // rejected: dt <= 0, NaN, or above 1 s
                    throw new IllegalStateException("step rejected: " + abiLastErrorCode());
                }
            }
            rigidBodyGetTranslationOut(world, body, p.address());
            System.out.printf("y = %.3f m%n", p.get(ValueLayout.JAVA_DOUBLE, 8));
        } finally {
            worldDestroy(world);
        }
    }
}"##;

const BUILD_SHELL: &str = r##"cargo fetch --locked                         # populate the cache for offline resolution
cargo build --release --locked -p mps-jni     # artifact: [lib] name = "mps"
javac -d out MPSNative.java MPSTest.java      # both files, same package and directory
java -cp out org.polaris2023.mps.MPSTest "$PWD/target/release/libmps.so""##;

const QUICKSTART_SHELL: &str = r##"cargo fetch --locked
cargo build --locked -p mps-jni
javac -d out crates/mps-test/java/quickstart/org/polaris2023/mps/MPSNative.java crates/mps-test/java/quickstart/org/polaris2023/mps/Quickstart.java
java --enable-preview -cp out org.polaris2023.mps.Quickstart --native "<mps.dll>""##;

const QUICKSTART_OUT: &str = r##"native library: <mps.dll>
mps ABI version: 5
cube y before stepping: 2.0000 m
cube y after 60 steps of 0.016667 s: 0.4998 m
second worldDestroy rejected with ERR_INVALID_ARGUMENT (2)
quickstart ok"##;

const ARENA_JAVA: &str = r##"public static native boolean worldCreateSharedArena(long world, int maxBodies, int maxColliders,
        int maxEvents, int maxCommands, long outAddress, long outSize);

MemorySegment outAddr = arena.allocate(8), outSize = arena.allocate(8);
if (!worldCreateSharedArena(world, 1024, 1024, 256, 64, outAddr.address(), outSize.address()))
    throw new IllegalStateException("arena: " + abiLastErrorCode());

long addr = outAddr.get(ValueLayout.JAVA_LONG, 0);     // the two out params are a u64 address / length
long size = outSize.get(ValueLayout.JAVA_LONG, 0);

MemorySegment a = MemorySegment.ofAddress(addr).reinterpret(size);
a.set(ValueLayout.JAVA_INT, 12, 3 << 16);              // handshake: protocol version 3

int  stride = a.get(ValueLayout.JAVA_INT, 56);         // command slot stride (64)
int  n      = a.get(ValueLayout.JAVA_INT, 44);         // commands written but not yet drained
long slot   = a.get(ValueLayout.JAVA_LONG, 96) + (long) n * stride;
a.set(ValueLayout.JAVA_INT, slot, 0);                  // 0 = AddForce
a.set(ValueLayout.JAVA_INT, slot + 4, bodyIndex);      // arena index, not a handle
a.set(ValueLayout.JAVA_DOUBLE, slot + 8, fx);
a.set(ValueLayout.JAVA_DOUBLE, slot + 16, fy);
a.set(ValueLayout.JAVA_DOUBLE, slot + 24, fz);
a.set(ValueLayout.JAVA_INT, 44, n + 1);                // commit

worldStep(world, 1.0 / 60.0);                          // drain, step, write state back
int rejected = a.get(ValueLayout.JAVA_INT, 124);        // rejected-command total; never assume 0"##;

const SEQLOCK_JAVA: &str = r##"long base = a.get(ValueLayout.JAVA_LONG, 152) + (long) bodyIndex * a.get(ValueLayout.JAVA_INT, 48);
long g1, g2;
double x, y, z;
do {
    g1 = a.get(ValueLayout.JAVA_LONG, base);
    x  = a.get(ValueLayout.JAVA_DOUBLE, base + 8);
    y  = a.get(ValueLayout.JAVA_DOUBLE, base + 16);
    z  = a.get(ValueLayout.JAVA_DOUBLE, base + 24);
    g2 = a.get(ValueLayout.JAVA_LONG, base);
} while (g1 != g2 || (g1 & 1) != 0);"##;

const SLOT_JAVA: &str = r##"double qx = a.get(ValueLayout.JAVA_DOUBLE, base + 96);
double qy = a.get(ValueLayout.JAVA_DOUBLE, base + 104);
double qz = a.get(ValueLayout.JAVA_DOUBLE, base + 112);
double qw = a.get(ValueLayout.JAVA_DOUBLE, base + 120);
int  flags      = a.get(ValueLayout.JAVA_INT, base + 128);   // bit0 = changed
boolean changed = (flags & BODY_SLOT_FLAG_CHANGED) != 0;"##;

const COLD_JAVA: &str = r##"long coldBase   = a.get(ValueLayout.JAVA_LONG, 160);   // 0 = this arena has no cold region
int  coldStride = a.get(ValueLayout.JAVA_INT, 168);
long cold       = coldBase + (long) bodyIndex * coldStride;
// cold + 0  generation(u64)  +8  handle(u64)      +16 mass            +24 inv_mass
//      +32 linear_damping     +40 angular_damping  +48 gravity_scale  +56 locked_axes(u32)
//      +60 flags(u32: bit0 ccd_enabled, bit1 enabled, bit2 changed)"##;

/// Recipes — the working examples that used to live in the README.
///
/// The prose is in `i18n/locales/*.ftl` (`recipes-*`); the code lives in the
/// constants above so the page can never ship a snippet the site's own i18n
/// pipeline mangles. Every Java symbol used below is the published JNI surface
/// (`MPSNative`), and every C name is the generated header's.
pub fn Recipes() -> Element {
    rsx! {
        section { id: "sec-recipes", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("recipes-tag") } }
                h1 { class: "page-title", { t!("recipes-title") } }
                p { class: "page-desc", { t!("recipes-desc") } }
            }
            div { class: "page-index", "T·1" }
        }

        // ── 1. Smallest closed loop ─────────────────────────────────────
        div { class: "section-card",
            h2 { class: "section-heading", { t!("recipes-min-title") } }
            p { class: "p-lead", { t!("recipes-min-lead") } }
            p { class: "p-muted", { t!("recipes-min-files") } }

            div { class: "code-block",
                pre { code { { MPSNATIVE_JAVA } } }
            }
            div { class: "code-block",
                pre { code { { MAIN_JAVA } } }
            }
            div { class: "code-block",
                pre { code { { BUILD_SHELL } } }
            }

            div { class: "callout-note",
                p { { t!("recipes-min-error") } }
            }

            p { class: "p-muted", { t!("recipes-min-fixture") } }
            div { class: "code-block",
                pre { code { { QUICKSTART_SHELL } } }
            }

            p { class: "p-muted", { t!("recipes-min-output") } }
            div { class: "code-block",
                pre { code { { QUICKSTART_OUT } } }
            }

            p { class: "p-muted", { t!("recipes-min-pose") } }
        }

        // ── 2. Hot loop: the shared-memory arena ────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("recipes-hot-title") } }
            p { class: "p-lead", { t!("recipes-hot-lead") } }

            div { class: "code-block",
                pre { code { { ARENA_JAVA } } }
            }

            p { class: "p-muted", { t!("recipes-hot-header") } }
            div { class: "code-block",
                pre { code { { SEQLOCK_JAVA } } }
            }

            div { class: "callout-note",
                p { { t!("recipes-hot-slot") } }
            }

            div { class: "code-block",
                pre { code { { SLOT_JAVA } } }
            }
            div { class: "code-block",
                pre { code { { COLD_JAVA } } }
            }

            p { class: "p-muted", { t!("recipes-hot-cmd") } }
        }

        // ── 3. Per-body change detection ────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("recipes-changed-title") } }
            p { class: "p-lead", { t!("recipes-changed-lead") } }
            p { class: "p-muted", { t!("recipes-changed-why") } }
            div { class: "callout-note",
                p { { t!("recipes-changed-use") } }
            }
        }

        // ── 4. Field notes ──────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("recipes-notes-title") } }
            ul { class: "ul-plain",
                li { { t!("recipes-note-1") } }
                li { { t!("recipes-note-2") } }
                li { { t!("recipes-note-3") } }
                li { { t!("recipes-note-4") } }
                li { { t!("recipes-note-5") } }
                li { { t!("recipes-note-6") } }
                li { { t!("recipes-note-7") } }
                li { { t!("recipes-note-8") } }
                li { { t!("recipes-note-9") } }
                li { { t!("recipes-note-10") } }
            }
        }

        }
    }
}
