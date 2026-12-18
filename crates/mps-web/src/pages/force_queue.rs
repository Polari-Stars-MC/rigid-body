use dioxus::prelude::*;
use dioxus_i18n::t;

/// Force Queue Tutorial page — zero-copy shared-memory force application.
/// Live-worked example: Java enqueues forces → native consumes in world_step.
///
/// Code samples are stored as Rust raw string literals instead of in the FTL
/// catalogues: Fluent pattern values interpret `{` / `}` as inline-expression
/// delimiters rather than literal characters. Code blocks that legitimately
/// contain braces — C structs, Rust `fn { ... }`, Java `if (...) { ... }` —
/// must therefore live outside i18n.
const FFI_SAMPLE: &str = r#"
// Header struct (64 bytes, 64-byte aligned). `rigid_body.h` declares it
// OPAQUE (`typedef struct ForceQueueHeader ForceQueueHeader;`) because the
// bitmap and payload follow the header in memory; the layout below is the
// contract the Java producer must allocate against.
typedef struct ForceQueueHeader {
    uint64_t capacity;    // slots; power of 2, <= MAX_FORCE_QUEUE_CAPACITY
    uint64_t head;        // producer index — Java advances
    uint64_t tail;        // read index  — Rust advances
    uint64_t generation;  // incremented when `head` wraps (ABA guard)
    uint32_t stride;      // f64 per slot: 6 (body_id + force) or 7 (+ torque)
    uint32_t flags;       // bit 0 = paused
    // bitmap: (capacity + 63) / 64 u64 words
    // payload: capacity * stride f64 values
} ForceQueueHeader;

// Consumer — call once per frame, before world_step
uint32_t rigid_body_consume_force_queue(struct WorldHandle *world,
                                        struct ForceQueueHeader *queue);"#;

const JNI_SAMPLE: &str = r#"// Allocate queue (capacity must be power of 2)
ForceQueue queue = ForceQueue.allocate(capacity, 6); // stride 6 = force only

// Enqueue a force for body_id
int slot = queue.tryEnqueue();
if (slot >= 0) {
    queue.writeForce(slot, bodyId, fx, fy, fz);
    queue.commit(slot); // sets bitmap bit + releases head
}

// Once per frame, before worldStep: native consumes
RapierNative.rigidBodyConsumeForceQueue(worldHandle, queue.address());"#;

const FFM_SAMPLE: &str = r#"// Map native queue memory as MemorySegment
MemorySegment segment = (MemorySegment) ForceQueueFFM.mapQueue(capacity, 6);
ForceQueueHeader header = ForceQueueHeader.of(segment);

// Enqueue
int slot = ForceQueueFFM.tryEnqueue(header);
if (slot >= 0) {
    ForceQueueFFM.writeForce(header, slot, bodyId, fx, fy, fz);
    ForceQueueFFM.commit(header, slot);
}

// Consume via downcall
Linker linker = Linker.nativeLinker();
MethodHandle consume = linker.downcallHandle(
    SymbolLookup.loaderLookup().find("rigid_body_consume_force_queue").get(),
    FunctionDescriptor.of(ValueLayout.JAVA_INT,
        ValueLayout.ADDRESS, ValueLayout.ADDRESS)
);
consume.invokeExact(worldAddress, segment.address());"#;

const TEST_SAMPLE: &str = r#"#[test]
fn force_queue_integration_stride6_only_force() {
    // Bodies come from the builder pair, not from a `rigid_body_create_dynamic`
    // helper — no such export exists.
    let world = world_create(Vec3 { x: 0.0, y: -9.81, z: 0.0 });
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));

    // Header + bitmap + payload in one 64-byte-aligned allocation.
    // capacity must be a power of two; stride 6 = body_id + force[3]
    let capacity = 8u64;
    let stride = 6u32;
    let layout = Layout::from_size_align(
        64 + 8 + capacity as usize * stride as usize * 8, 64).unwrap();
    let hdr = unsafe { alloc(layout) } as *mut ForceQueueHeader;
    unsafe {
        core::ptr::write_bytes(hdr as *mut u8, 0, layout.size());
        (*hdr).capacity = capacity;
        (*hdr).stride = stride;
    }

    // Java-style producer: write slot 0, set its bitmap bit, advance head
    unsafe {
        let payload = (*hdr).payload_mut();
        payload[0] = body as f64;
        payload[1] = 10.0; // fx
        payload[2] = 20.0; // fy
        payload[3] = 30.0; // fz
        (*hdr).bitmap()[0].store(1, Ordering::Release);
        let head = core::ptr::addr_of_mut!((*hdr).head) as *mut AtomicU64;
        (*head).store(1, Ordering::Release);
    }

    // Native consume — returns ERR_OK and advances tail to 1
    assert_eq!(rigid_body_consume_force_queue(world, hdr), ERR_OK);

    unsafe {
        world_destroy(world);
        dealloc(hdr as *mut u8, layout);
    }
}"#;

#[component]
pub fn ForceQueue() -> Element {
    rsx! {
        section { id: "sec-force-queue", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("force-queue-tag") } }
                    h1 { class: "page-title", { t!("force-queue-title") } }
                    p { class: "page-desc", { t!("force-queue-desc") } }
                }
            }

            // Overview
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("force-queue-overview-title") } }
                p { class: "p-lead", { t!("force-queue-overview-lead") } }
                p { class: "p-lead", { t!("force-queue-overview-body") } }
            }

            // Memory Layout
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("force-queue-layout-title") } }
                p { class: "p-lead", { t!("force-queue-layout-desc") } }
                div { class: "code-block",
                    pre { code { { t!("force-queue-layout-diagram") } } }
                }
                div { class: "callout-note",
                    p { { t!("force-queue-layout-note") } }
                }
            }

            // Synchronization Model
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("force-queue-sync-title") } }
                p { class: "p-lead", { t!("force-queue-sync-lead") } }
                ul { class: "ul-plain",
                    li { { t!("force-queue-sync-li-1") } }
                    li { { t!("force-queue-sync-li-2") } }
                    li { { t!("force-queue-sync-li-3") } }
                    li { { t!("force-queue-sync-li-4") } }
                    li { { t!("force-queue-sync-li-5") } }
                    li { { t!("force-queue-sync-li-6") } }
                }
            }

            // Stride Modes
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("force-queue-stride-title") } }
                p { class: "p-lead", { t!("force-queue-stride-desc") } }
                div { class: "table-wrap",
                    table {
                        thead { tr { th { { t!("force-queue-stride-col-mode") } } th { { t!("force-queue-stride-col-desc") } } th { { t!("force-queue-stride-col-use") } } } }
                        tbody {
                            tr { td { code { "6" } } td { { t!("force-queue-stride-6-desc") } } td { { t!("force-queue-stride-6-use") } } }
                            tr { td { code { "7" } } td { { t!("force-queue-stride-7-desc") } } td { { t!("force-queue-stride-7-use") } } }
                        }
                    }
                }
            }

            // FFI Surface
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("force-queue-ffi-title") } }
                p { class: "p-lead", { t!("force-queue-ffi-desc") } }
                div { class: "code-block", pre { code { { FFI_SAMPLE } } } }
            }

            // Java Producer Example (JNI)
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("force-queue-jni-title") } }
                p { class: "p-lead", { t!("force-queue-jni-desc") } }
                div { class: "code-block", pre { code { { JNI_SAMPLE } } } }
            }

            // Java Producer Example (FFM)
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("force-queue-ffm-title") } }
                p { class: "p-lead", { t!("force-queue-ffm-desc") } }
                div { class: "code-block", pre { code { { FFM_SAMPLE } } } }
            }

            // Integration Test Reference
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("force-queue-test-title") } }
                p { class: "p-lead", { t!("force-queue-test-desc") } }
                div { class: "code-block", pre { code { { TEST_SAMPLE } } } }
            }

            // Performance Notes
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("force-queue-perf-title") } }
                ul { class: "ul-plain",
                    li { { t!("force-queue-perf-li-1") } }
                    li { { t!("force-queue-perf-li-2") } }
                    li { { t!("force-queue-perf-li-3") } }
                    li { { t!("force-queue-perf-li-4") } }
                }
            }
        }
    }
}
