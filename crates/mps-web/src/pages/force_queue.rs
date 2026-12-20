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
// ⟦头部结构体（64 字节，64 字节对齐）。`rigid_body.h` 将其声明为|Header struct (64 bytes, 64-byte aligned). `rigid_body.h` declares it⟧
// ⟦OPAQUE（`typedef struct ForceQueueHeader ForceQueueHeader;`），因为|OPAQUE (`typedef struct ForceQueueHeader ForceQueueHeader;`) because the⟧
// ⟦位图和负载在内存中紧跟在头部之后；下面的布局是|bitmap and payload follow the header in memory; the layout below is the⟧
// ⟦Java 生产者分配内存时必须遵循的约定。|contract the Java producer must allocate against.⟧
typedef struct ForceQueueHeader {
    uint64_t capacity;    // ⟦槽位数；2 的幂，<= MAX_FORCE_QUEUE_CAPACITY|slots; power of 2, <= MAX_FORCE_QUEUE_CAPACITY⟧
    uint64_t head;        // ⟦生产者索引 — Java 推进|producer index — Java advances⟧
    uint64_t tail;        // ⟦读取索引  — Rust 推进|read index  — Rust advances⟧
    uint64_t generation;  // ⟦当 `head` 回绕时递增（ABA 防护）|incremented when `head` wraps (ABA guard)⟧
    uint32_t stride;      // ⟦每槽 f64：6（body_id + force）或 7（+ torque）|f64 per slot: 6 (body_id + force) or 7 (+ torque)⟧
    uint32_t flags;       // ⟦第 0 位 = 暂停|bit 0 = paused⟧
    // ⟦位图：(capacity + 63) / 64 个 u64 字|bitmap: (capacity + 63) / 64 u64 words⟧
    // ⟦负载：capacity * stride 个 f64 值|payload: capacity * stride f64 values⟧
} ForceQueueHeader;

// ⟦消费者 — 每帧调用一次，在 world_step 之前|Consumer — call once per frame, before world_step⟧
uint32_t rigid_body_consume_force_queue(struct WorldHandle *world,
                                        struct ForceQueueHeader *queue);"#;

const JNI_SAMPLE: &str = r#"// ⟦分配队列（容量必须是 2 的幂）|Allocate queue (capacity must be power of 2)⟧
ForceQueue queue = ForceQueue.allocate(capacity, 6); // ⟦stride 6 = 仅力|stride 6 = force only⟧

// ⟦为 body_id 入队一个力|Enqueue a force for body_id⟧
int slot = queue.tryEnqueue();
if (slot >= 0) {
    queue.writeForce(slot, bodyId, fx, fy, fz);
    queue.commit(slot); // ⟦设置位图位 + 释放 head|sets bitmap bit + releases head⟧
}

// ⟦每帧一次，在 worldStep 之前：原生端消费|Once per frame, before worldStep: native consumes⟧
RapierNative.rigidBodyConsumeForceQueue(worldHandle, queue.address());"#;

const FFM_SAMPLE: &str = r#"// ⟦将原生队列内存映射为 MemorySegment|Map native queue memory as MemorySegment⟧
MemorySegment segment = (MemorySegment) ForceQueueFFM.mapQueue(capacity, 6);
ForceQueueHeader header = ForceQueueHeader.of(segment);

// ⟦入队|Enqueue⟧
int slot = ForceQueueFFM.tryEnqueue(header);
if (slot >= 0) {
    ForceQueueFFM.writeForce(header, slot, bodyId, fx, fy, fz);
    ForceQueueFFM.commit(header, slot);
}

// ⟦通过 downcall 消费|Consume via downcall⟧
Linker linker = Linker.nativeLinker();
MethodHandle consume = linker.downcallHandle(
    SymbolLookup.loaderLookup().find("rigid_body_consume_force_queue").get(),
    FunctionDescriptor.of(ValueLayout.JAVA_INT,
        ValueLayout.ADDRESS, ValueLayout.ADDRESS)
);
consume.invokeExact(worldAddress, segment.address());"#;

const TEST_SAMPLE: &str = r#"#[test]
fn force_queue_integration_stride6_only_force() {
    // ⟦刚体来自构建器对，而不是 `rigid_body_create_dynamic`|Bodies come from the builder pair, not from a `rigid_body_create_dynamic`⟧
    // ⟦辅助函数 — 不存在这样的导出。|helper — no such export exists.⟧
    let world = world_create(Vec3 { x: 0.0, y: -9.81, z: 0.0 });
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));

    // ⟦头部 + 位图 + 负载放在一次 64 字节对齐的分配中。|Header + bitmap + payload in one 64-byte-aligned allocation.⟧
    // ⟦容量必须是 2 的幂；stride 6 = body_id + force[3]|capacity must be a power of two; stride 6 = body_id + force[3]⟧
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

    // ⟦Java 风格生产者：写入槽 0，设置其位图位，推进 head|Java-style producer: write slot 0, set its bitmap bit, advance head⟧
    unsafe {
        let payload = (*hdr).payload_mut();
        payload[0] = body as f64;
        payload[1] = 10.0; // ⟦fx|fx⟧
        payload[2] = 20.0; // ⟦fy|fy⟧
        payload[3] = 30.0; // ⟦fz|fz⟧
        (*hdr).bitmap()[0].store(1, Ordering::Release);
        let head = core::ptr::addr_of_mut!((*hdr).head) as *mut AtomicU64;
        (*head).store(1, Ordering::Release);
    }

    // ⟦原生端消费 — 返回 ERR_OK 并将 tail 推进到 1|Native consume — returns ERR_OK and advances tail to 1⟧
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
                div { class: "code-block", pre { code { { crate::code_loc::loc(FFI_SAMPLE) } } } }
            }

            // Java Producer Example (JNI)
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("force-queue-jni-title") } }
                p { class: "p-lead", { t!("force-queue-jni-desc") } }
                div { class: "code-block", pre { code { { crate::code_loc::loc(JNI_SAMPLE) } } } }
            }

            // Java Producer Example (FFM)
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("force-queue-ffm-title") } }
                p { class: "p-lead", { t!("force-queue-ffm-desc") } }
                div { class: "code-block", pre { code { { crate::code_loc::loc(FFM_SAMPLE) } } } }
            }

            // Integration Test Reference
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("force-queue-test-title") } }
                p { class: "p-lead", { t!("force-queue-test-desc") } }
                div { class: "code-block", pre { code { { crate::code_loc::loc(TEST_SAMPLE) } } } }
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
