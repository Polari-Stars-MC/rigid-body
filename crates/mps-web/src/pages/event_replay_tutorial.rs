use dioxus::prelude::*;
use dioxus_i18n::t;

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

/// Events and replay — a focused tutorial split out of the old examples chapter.
pub fn EventReplayTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-event-replay", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tut-er-tag") } }
                h1 { class: "page-title", { t!("tut-er-title") } }
                p { class: "page-desc", { t!("tut-er-desc") } }
            }
            div { class: "page-index", "T·8" }
        }

            div { class: "section-card",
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
