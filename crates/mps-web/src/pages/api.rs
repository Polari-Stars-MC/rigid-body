use dioxus::prelude::*;
use dioxus_i18n::t;

use crate::metrics::{
    CORE_FFI_COUNT, FFI_COLLIDER, FFI_DISASTER, FFI_QUERY, FFI_RIGID_BODY, FFI_VOLCANO, FFI_WORLD,
};

const API_CODE_3: &str = r##"// ⟦1. 创建世界（重力，m/s²）|1. Create a world (gravity, m/s²)⟧
struct WorldHandle *w = world_create((struct Vec3){ .x = 0.0, .y = -9.81, .z = 0.0 });

// ⟦2. 构建刚体并将其插入世界。|2. Build a rigid body and insert it into the world.⟧
//    ⟦`rigid_body_builder_build` 会消耗 builder，而|`rigid_body_builder_build` consumes the builder, and⟧
//    ⟦`world_insert_rigid_body` 会消耗构建好的刚体：两者都不要销毁。|`world_insert_rigid_body` consumes the built body: destroy neither.⟧
struct RigidBodyBuilderHandle *rb = rigid_body_builder_create(BodyStatus_Dynamic);
struct RigidBodyMemHandle *body  = rigid_body_builder_build(rb);
RigidBodyHandleRaw h             = world_insert_rigid_body(w, body);

// ⟦3. 步进|3. Step⟧
world_step(w, 1.0 / 60.0);

// ⟦4. 读回状态（出参数，打包句柄）|4. Read state back (out-parameter, packed handle)⟧
struct Vec3 p;
rigid_body_get_translation_out(w, h, &p);

// ⟦5. 销毁世界（使其发放的每个句柄失效）|5. Destroy the world (invalidates every handle it handed out)⟧
world_destroy(w);"##;
const API_CODE_1: &str = r##"// ⟦crates/mps-core/include/rigid_body.h|crates/mps-core/include/rigid_body.h⟧
// ⟦由 cbindgen:0.29.4 生成——请勿手动编辑。|Generated with cbindgen:0.29.4 — do not edit by hand.⟧
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

typedef struct WorldHandle WorldHandle;
typedef struct Vec3 {
  double x;
  double y;
  double z;
} Vec3;

struct WorldHandle *world_create(struct Vec3 gravity);"##;
const API_CODE_2: &str = r##"// ⟦错误码 + 线程局部消息对|error codes + thread-local message pair⟧
#define ERR_OK              0
#define ERR_NULL_POINTER    1
#define ERR_INVALID_ARGUMENT 2
#define ERR_NOT_FOUND        3
#define ERR_CAPACITY         4
#define ERR_UNSUPPORTED       5
#define ERR_INTERNAL          6

uint32_t last_error_code(void);
const char *last_error_message(void);
void last_error_clear(void);"##;

/// API Reference — the C ABI surface of `mps-core` as exported in
/// `crates/mps-core/include/rigid_body.h` by cbindgen.
pub fn Api() -> Element {
    rsx! {
        section { id: "sec-api", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("api-tag") } }
                h1 { class: "page-title", { t!("api-title") } }
                p { class: "page-desc", { t!("api-desc", total: CORE_FFI_COUNT) } }
            }
            div { class: "page-index", "14" }
        }

        // ── Header surface ──────────────────────────────────────────────────
        div { class: "section-card",
            h2 { { t!("api-header-title") } }
            p { class: "p-lead", { t!("api-header-lead", total: CORE_FFI_COUNT) } }
            p { class: "p-muted", { t!("api-header-body") } }
            div { class: "code-block",
                pre { code {
                    { crate::code_loc::loc(API_CODE_1) }
                } }
            }
        }

        // ── Function prefix breakdown ───────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("api-prefix-title") } }
            p { class: "p-lead", { t!("api-prefix-lead") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("api-col-prefix") } }
                        th { { t!("api-col-count") } }
                        th { { t!("api-col-domain") } }
                    } }
                    tbody {
                        tr { td { "world_*" } td { { FFI_WORLD } } td { { t!("api-row-world") } } }
                        tr { td { "rigid_body_*" } td { { FFI_RIGID_BODY } } td { { t!("api-row-rigid") } } }
                        tr { td { "collider_*" } td { { FFI_COLLIDER } } td { { t!("api-row-collider") } } }
                        tr { td { "query_*" } td { { FFI_QUERY } } td { { t!("api-row-query") } } }
                        tr { td { "disaster_*" } td { { FFI_DISASTER } } td { { t!("api-row-disaster") } } }
                        tr { td { "volcano_*" } td { { FFI_VOLCANO } } td { { t!("api-row-volcano") } } }
                    }
                }
            }
            p { class: "p-note", { t!("api-prefix-note") } }
        }

        // ── Common handle types ────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("api-handles-title") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("api-col-type") } }
                        th { { t!("api-col-scope") } }
                    } }
                    tbody {
                        tr { td { "WorldHandle" } td { { t!("api-handle-world") } } }
                        tr { td { "RigidBodyHandleRaw" } td { { t!("api-handle-rigid") } } }
                        tr { td { "ColliderHandleRaw" } td { { t!("api-handle-collider") } } }
                        tr { td { "RigidBodyBuilderHandle" } td { { t!("api-handle-rb-build") } } }
                        tr { td { "ColliderBuilderHandle" } td { { t!("api-handle-col-build") } } }
                        tr { td { "JointBuilderHandle" } td { { t!("api-handle-joint") } } }
                        tr { td { "RTreeHandle" } td { { t!("api-handle-rtree") } } }
                        tr { td { "CRbTreeHandle" } td { { t!("api-handle-crbtree") } } }
                        tr { td { "CharacterControllerHandle" } td { { t!("api-handle-cc") } } }
                    }
                }
            }
        }

        // ── Flat record types ──────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("api-records-title") } }
            p { class: "p-lead", { t!("api-records-lead") } }
            ul { class: "ul-plain",
                li { { t!("api-record-vec3") } }
                li { { t!("api-record-quat") } }
                li { { t!("api-record-aabb") } }
                li { { t!("api-record-shape") } }
                li { { t!("api-record-event") } }
                li { { t!("api-record-filter") } }
            }
        }

        // ── Error reporting ─────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("api-error-title") } }
            p { class: "p-lead", { t!("api-error-lead") } }
            div { class: "code-block",
                pre { code {
                    { crate::code_loc::loc(API_CODE_2) }
                } }
            }
            p { class: "p-note", { t!("api-error-note") } }
        }

        // ── World lifecycle ─────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("api-lifecycle-title") } }
            div { class: "code-block",
                pre { code {
                    { crate::code_loc::loc(API_CODE_3) }
                } }
            }
        }

        // ── ABI stability ──────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("api-stability-title") } }
            ul { class: "ul-plain",
                li { { t!("api-stability-cbindgen") } }
                li { { t!("api-stability-repr") } }
                li { { t!("api-stability-version") } }
                li { { t!("api-stability-redline") } }
            }
        }

        }
    }
}
