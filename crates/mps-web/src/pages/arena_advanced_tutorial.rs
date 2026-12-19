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

/// Arena advanced — a focused tutorial split out of the old examples chapter.
pub fn ArenaAdvancedTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-arena", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tut-arena-tag") } }
                h1 { class: "page-title", { t!("tut-arena-title") } }
                p { class: "page-desc", { t!("tut-arena-desc") } }
            }
            div { class: "page-index", "T·2" }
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

        }
    }
}
