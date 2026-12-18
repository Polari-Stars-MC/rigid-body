use dioxus::prelude::*;
use dioxus_i18n::t;

/// Shared Memory Arena — DirectByteBuffer bridge between Java and Rust physics state.
pub fn Arena() -> Element {
    rsx! {
        section { id: "sec-arena", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("arena-tag") } }
                h1 { class: "page-title", { t!("arena-title") } }
                p { class: "page-desc", { t!("arena-desc") } }
            }
            div { class: "page-index", "07" }
        }

        // ── Why an arena ──────────────────────────────────────────────────
        div { class: "section-card",
            h2 { { t!("arena-why-title") } }
            p { class: "p-lead", { t!("arena-why-lead") } }
            p { class: "p-muted", { t!("arena-why-body") } }
        }

        // ── Memory layout ─────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("arena-layout-title") } }
            p { class: "p-muted", { t!("arena-layout-desc") } }
            div { class: "code-block",
                pre { code {
                    "┌───────────────── Frame header — 176 B ─────────────────┐\n│ magic • version • flags (bits 16..32 = cmd protocol 3)  │\n│ capacities • region offsets • frame_generation          │\n├──────────────────────────┬──────────────────────────────┤\n│ BodySlot[N] — 144 B      │ generation • position        │\n│ (one seqlock per slot)   │ rotation • linear_vel        │\n│                          │ angular_vel • type • flags   │\n├──────────────────────────┼──────────────────────────────┤\n│ ColliderSlot[N] — 96 B   │ joint record — 128 B         │\n│ body cold record — 64 B  │ handle map • force report    │\n├──────────────────────────┼──────────────────────────────┤\n│ Command ring — 64 B slot │ Event ring — 64 B slot       │\n└──────────────────────────┴──────────────────────────────┘"
                } }
            }
        }

        // ── Sub-modules ───────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("arena-mods-title") } }
            ul { class: "ul-plain",
                li { { t!("arena-mod-header") } }
                li { { t!("arena-mod-layout") } }
                li { { t!("arena-mod-ring") } }
                li { { t!("arena-mod-holes") } }
            }
        }

        // ── Per-frame protocol ────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("arena-flow-title") } }
            ol { class: "ol-plain",
                li { { t!("arena-flow-step-1") } }
                li { { t!("arena-flow-step-2") } }
                li { { t!("arena-flow-step-3") } }
            }
            div { class: "callout-note",
                p { { t!("arena-flow-note") } }
            }
        }

        // ── Java side ──────────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("arena-java-title") } }
            p { class: "p-muted", { t!("arena-java-desc") } }
            div { class: "code-block",
                pre { code {
                    "// Java 21 — NewDirectByteBuffer + pure nio, no per-object JNI\nByteBuffer arena = worldGetArenaDirectByteBuffer(world);   // after worldCreateSharedArena\narena.order(ByteOrder.nativeOrder());\n// a segmented arena rejects that entry: loop worldGetArenaSegmentCount() over\n// worldGetArenaSegmentAddress / worldGetArenaSegmentSize, and map one buffer per segment\nint cmd = (int) arena.getLong(96);                        // header word: cmd_ring_offset\narena.putInt(cmd, 0)                                      // 64-byte slot: cmd_type\n     .putInt(cmd + 4, bodyIndex)                          // arena body index, not a handle\n     .putDouble(cmd + 8, fx);                             // a0..a6 live at 8..64\narena.putInt(44, 1);                                      // cmd_write: one queued command\nworldStep(world, dt);                                     // drain, step, publish every slot\ndouble x = arena.getDouble((int) arena.getLong(152) + 8); // body_slots_offset + pos_x"
                } }
            }
        }

        }
    }
}
