use dioxus::prelude::*;
use dioxus_i18n::t;

use crate::metrics::{
    CORE_FFI_COUNT, FFI_COLLIDER, FFI_QUERY, FFI_RIGID_BODY, FFI_WORLD, JNI_METHOD_COUNT, VERSION,
};

const JNI_CODE_1: &str = r##"// ⟦mps-jni/src/rapier/lifecycle/world.rs|mps-jni/src/rapier/lifecycle/world.rs⟧
jni!(long worldCreate(double gravityX, double gravityY, double gravityZ) {
    to_jlong(wo::world_create(v3(gravityX, gravityY, gravityZ)))
});

// ⟦jni_e_c! 为需要它们的入口显式声明 env / class|jni_e_c! declares env / class explicitly for entries that need them⟧
jni_e_c!(int cosmosWorldLoad(env _env, class _class, long world, byte_array path) {
    // ⟦...|...⟧
});"##;
const JNI_CODE_2: &str = r##"// ⟦RigidBodyHandle -> jlong：mps-core 将 generation 放在高位、index 放在低位；|RigidBodyHandle -> jlong: mps-core packs the generation high and the index low;⟧
// ⟦cosmos 世界则将 index 放在高位、generation 放在低位。两者都加 1，以便|the cosmos world packs the index high and the generation low. Both add 1 so the⟧
// ⟦第一个 handle (0, 0) 永远不会与 Java 侧的失败哨兵 0 冲突。|first handle (0, 0) never collides with the Java-side failure sentinel 0.⟧
long builder = rigidBodyBuilderCreate(0);   // ⟦0 = 动态|0 = dynamic⟧
long body    = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));"##;
const JNI_CODE_3: &str = r##"// ⟦worldGetArenaDirectByteBuffer 用 NewDirectByteBuffer 包装原生 Arena|worldGetArenaDirectByteBuffer wraps the native Arena with NewDirectByteBuffer⟧
// ⟦成为 java.nio.ByteBuffer，因此 Java 侧读写无需 JNI 往返|into a java.nio.ByteBuffer, so Java-side reads and writes take zero JNI round trips⟧
ByteBuffer buf = MPSNative.worldGetArenaDirectByteBuffer(world);
DoubleBuffer db = buf.asDoubleBuffer();
db.position(OFFSET_BODY_0_LINVEL);
db.put(linvelX); db.put(linvelY); db.put(linvelZ);"##;

/// Java JNI Bindings — the `org.polaris2023.mps.MPSNative` surface exported by
/// `mps-jni` via `jni!` / `jni_e_c!` macros.
pub fn Jni() -> Element {
    rsx! {
        section { id: "sec-jni", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("jni-tag") } }
                h1 { class: "page-title", { t!("jni-title") } }
                p { class: "page-desc", { t!("jni-desc", methods: JNI_METHOD_COUNT) } }
            }
            div { class: "page-index", "11" }
        }

        // ── Macro codegen ────────────────────────────────────────────────────
        div { class: "section-card",
            h2 { { t!("jni-codegen-title") } }
            p { class: "p-lead", { t!("jni-codegen-lead") } }
            p { class: "p-muted", { t!("jni-codegen-body") } }
            div { class: "code-block",
                pre { code {
                    { crate::code_loc::loc(JNI_CODE_1) }
                } }
            }
            p { class: "p-note", { t!("jni-codegen-note") } }
        }

        // ── Panic isolation ─────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("jni-panic-title") } }
            p { class: "p-lead", { t!("jni-panic-lead") } }
            div { class: "callout-note",
                p { { t!("jni-panic-body") } }
            }
        }

        // ── Symbol mangling ─────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("jni-mangle-title") } }
            p { class: "p-muted", { t!("jni-mangle-desc") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("jni-col-class") } }
                        th { { t!("jni-col-symbol") } }
                    } }
                    tbody {
                        tr {
                            td { "org.polaris2023.mps.MPSNative" }
                            td { "Java_org_polaris2023_mps_MPSNative_<m>" }
                        }
                        tr {
                            td { "org.polaris2023.mps.collision.rapier.RapierConnect" }
                            td { "Java_org_polaris2023_mps_collision_rapier_RapierConnect_<m>" }
                        }
                    }
                }
            }
            p { class: "p-note", { t!("jni-mangle-note") } }
        }

        // ── API surface groups ─────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("jni-groups-title", ffi: CORE_FFI_COUNT) } }
            div { class: "feature-grid",
                div { class: "feature-card",
                    h3 { { t!("jni-group-abi-title") } }
                    p { { t!("jni-group-abi-desc") } }
                }
                div { class: "feature-card",
                    h3 { { t!("jni-group-world-title") } }
                    p { { t!("jni-group-world-desc", count: FFI_WORLD) } }
                }
                div { class: "feature-card",
                    h3 { { t!("jni-group-rb-title") } }
                    p { { t!("jni-group-rb-desc", count: FFI_RIGID_BODY) } }
                }
                div { class: "feature-card",
                    h3 { { t!("jni-group-collider-title") } }
                    p { { t!("jni-group-collider-desc", count: FFI_COLLIDER) } }
                }
                div { class: "feature-card",
                    h3 { { t!("jni-group-query-title") } }
                    p { { t!("jni-group-query-desc", count: FFI_QUERY) } }
                }
                div { class: "feature-card",
                    h3 { { t!("jni-group-events-title") } }
                    p { { t!("jni-group-events-desc") } }
                }
                div { class: "feature-card",
                    h3 { { t!("jni-group-forces-title") } }
                    p { { t!("jni-group-forces-desc") } }
                }
                div { class: "feature-card",
                    h3 { { t!("jni-group-aero-title") } }
                    p { { t!("jni-group-aero-desc") } }
                }
                div { class: "feature-card",
                    h3 { { t!("jni-group-arena-title") } }
                    p { { t!("jni-group-arena-desc") } }
                }
                div { class: "feature-card",
                    h3 { { t!("jni-group-cosmos-title") } }
                    p { { t!("jni-group-cosmos-desc") } }
                }
                div { class: "feature-card",
                    h3 { { t!("jni-group-spaceflight-title") } }
                    p { { t!("jni-group-spaceflight-desc") } }
                }
                div { class: "feature-card",
                    h3 { { t!("jni-group-disaster-title") } }
                    p { { t!("jni-group-disaster-desc") } }
                }
                div { class: "feature-card",
                    h3 { { t!("jni-group-volcano-title") } }
                    p { { t!("jni-group-volcano-desc") } }
                }
            }
        }

        // ── Handle packing ──────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("jni-handle-title") } }
            p { class: "p-lead", { t!("jni-handle-lead") } }
            div { class: "code-block",
                pre { code {
                    { crate::code_loc::loc(JNI_CODE_2) }
                } }
            }
            p { class: "p-note", { t!("jni-handle-note") } }
        }

        // ── Zero-copy Arena bridge ──────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("jni-arena-title") } }
            p { class: "p-lead", { t!("jni-arena-lead") } }
            div { class: "code-block",
                pre { code {
                    { crate::code_loc::loc(JNI_CODE_3) }
                } }
            }
            p { class: "p-muted", { t!("jni-arena-body") } }
        }

        // ── Deployment ──────────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("jni-deploy-title") } }
            ul { class: "ul-plain",
                li { { t!("jni-deploy-lib") } }
                li { { t!("jni-deploy-load") } }
                li { { t!("jni-deploy-version", version: VERSION) } }
            }
        }

        }
    }
}
