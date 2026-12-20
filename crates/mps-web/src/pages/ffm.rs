use dioxus::prelude::*;
use dioxus_i18n::t;

const FFM_CODE_1: &str = r##"// ⟦mps-ffm/src/lib.rs -- ABI 探测 + 版本协商|mps-ffm/src/lib.rs -- ABI probing + version negotiation⟧
// ⟦`ABI_VERSION` 当前为 5。破坏性升级：|`ABI_VERSION` is currently 5. The breaking bumps:⟧
//   ⟦v3：Cosmos 宇宙域层级 0..=7，arena slot 步长 160 -> 256|v3: Cosmos cosmic-domain levels 0..=7, arena slot stride 160 -> 256⟧
//   ⟦v4：命令协议 v3，64 字节命令 slot，flags 位 16..32|v4: command protocol v3, 64-byte command slot, flags bits 16..32⟧
//   ⟦v5：分段 arena（1 GiB 段，容量至 1e8，总计 1 TiB，|v5: segmented arenas (1 GiB segments, capacities to 1e8, 1 TiB total,⟧
//       ⟦头部 flag 位 0）|header flag bit 0)⟧
#[unsafe(no_mangle)]
pub extern "C" fn abi_version() -> u32 { ABI_VERSION }

#[unsafe(no_mangle)]
pub extern "C" fn abi_supports_ffm() -> Bool { Bool::TRUE }

#[unsafe(no_mangle)]
pub extern "C" fn abi_supports_jni() -> Bool { Bool::FALSE }

// ⟦v2 新增：公式层错误槽是否可从此处读取。|Added in v2: whether the formula-layer error slot is readable from here.⟧
#[unsafe(no_mangle)]
pub extern "C" fn abi_supports_formula_ffi() -> Bool { Bool::TRUE }

// ⟦新增：arena 是否已编译进来，以及按 cdylib 的错误槽规则（文本）。|Additive: the arena compiled in, and the per-cdylib error-slot rule as text.⟧
#[unsafe(no_mangle)]
pub extern "C" fn abi_supports_arena() -> Bool {
    er::ffi_guard(Bool::FALSE, || {
        Bool::from(mps_core::rapier::world::arena_compiled())
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn abi_error_slot_note() -> *const std::os::raw::c_char {
    er::ffi_guard(std::ptr::null(), || {
        c"errors are thread-local per cdylib; read last_error_* from the same library".as_ptr()
    })
}"##;
const FFM_CODE_2: &str = r##"// ⟦world_create 按值接收 struct Vec3：描述符携带一个结构体|world_create takes struct Vec3 by value: the descriptor carries one struct⟧
// ⟦布局，包含三个 C_DOUBLE 字段，而不是三个独立的 double 参数。|layout of three C_DOUBLE fields, not three separate double parameters.⟧
MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
MemorySegment gravity = arena.allocate(VEC3);
gravity.set(C_DOUBLE, 0L, gravityX);
gravity.set(C_DOUBLE, 8L, gravityY);
gravity.set(C_DOUBLE, 16L, gravityZ);
MethodHandle h = LINKER.downcallHandle(
    lookup.find("world_create"),
    FunctionDescriptor.of(ADDRESS, VEC3)
);
MemorySegment world = (MemorySegment) h.invokeExact(gravity);"##;

/// Java FFM Bindings — Foreign Function & Memory API (JEP 454) metadata
/// surface for Java 25+ callers via the `mps-ffm` crate.
pub fn Ffm() -> Element {
    rsx! {
        section { id: "sec-ffm", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("ffm-tag") } }
                h1 { class: "page-title", { t!("ffm-title") } }
                p { class: "page-desc", { t!("ffm-desc") } }
            }
            div { class: "page-index", "12" }
        }

        // ── What FFM is here ─────────────────────────────────────────────────
        div { class: "section-card",
            h2 { { t!("ffm-what-title") } }
            p { class: "p-lead", { t!("ffm-what-lead") } }
            p { class: "p-muted", { t!("ffm-what-body") } }
        }

        // ── ABI surface ──────────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ffm-surface-title") } }
            p { class: "p-lead", { t!("ffm-surface-lead") } }
            div { class: "code-block",
                pre { code {
                    { crate::code_loc::loc(FFM_CODE_1) }
                } }
            }
            p { class: "p-note", { t!("ffm-surface-note") } }
        }

        // ── JNI vs FFM comparison ────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ffm-vs-title") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("ffm-col-feature") } }
                        th { "JNI" }
                        th { "FFM" }
                    } }
                    tbody {
                        tr { td { { t!("ffm-row-min-java") } } td { "Java 8+" } td { "Java 22+ (JEP 454)" } }
                        tr { td { { t!("ffm-row-binding") } } td { { t!("ffm-row-jni-bind") } } td { { t!("ffm-row-ffm-bind") } } }
                        tr { td { { t!("ffm-row-overhead") } } td { { t!("ffm-row-jni-over") } } td { { t!("ffm-row-ffm-over") } } }
                        tr { td { { t!("ffm-row-memory") } } td { { t!("ffm-row-jni-mem") } } td { { t!("ffm-row-ffm-mem") } } }
                        tr { td { { t!("ffm-row-panic") } } td { { t!("ffm-row-jni-panic") } } td { { t!("ffm-row-ffm-panic") } } }
                    }
                }
            }
        }

        // ── Linker layout ───────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ffm-layout-title") } }
            p { class: "p-muted", { t!("ffm-layout-desc") } }
            div { class: "code-block",
                pre { code {
                    { crate::code_loc::loc(FFM_CODE_2) }
                } }
            }
        }

        // ── C ABI input ─────────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ffm-header-title") } }
            p { class: "p-lead", { t!("ffm-header-lead") } }
            ul { class: "ul-plain",
                li { { t!("ffm-header-cbindgen") } }
                li { { t!("ffm-header-structs") } }
                li { { t!("ffm-header-load") } }
            }
            p { class: "p-note", { t!("ffm-header-note") } }
        }

        // ── Allocation strategy ─────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ffm-alloc-title") } }
            div { class: "feature-grid",
                div { class: "feature-card",
                    h3 { { t!("ffm-alloc-segment-title") } }
                    p { { t!("ffm-alloc-segment-desc") } }
                }
                div { class: "feature-card",
                    h3 { { t!("ffm-alloc-arena-title") } }
                    p { { t!("ffm-alloc-arena-desc") } }
                }
                div { class: "feature-card",
                    h3 { { t!("ffm-alloc-shared-title") } }
                    p { { t!("ffm-alloc-shared-desc") } }
                }
            }
        }

        // ── Status ──────────────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ffm-status-title") } }
            div { class: "callout",
                p { { t!("ffm-status-body") } }
            }
        }

        }
    }
}
