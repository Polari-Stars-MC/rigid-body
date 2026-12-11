//! `rapier` / `readback` / `world`: 5 JNI entries.
//!
//! Purpose: reading the native side back into Java: buffers, arrays, snapshots, state blobs.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(int worldDynamicBodySnapshotCount(long world) { wo::world_dynamic_body_snapshot_count(wcp(world)) as jint });

jni!(int worldDynamicBodySnapshot(long world, long out_handles, long out_values, int capacity) { wo::world_dynamic_body_snapshot(wcp(world),pm::<RRaw>(out_handles),pm::<f64>(out_values),u32_from_jint(capacity)) as jint });

jni!(int worldBodySnapshotCount(long world) { wo::world_body_snapshot_count(wcp(world)) as jint });

jni!(int worldBodySnapshot(long world, long out_handles, long out_values, int capacity) { wo::world_body_snapshot(wcp(world), pm::<RRaw>(out_handles), pm::<f64>(out_values), u32_from_jint(capacity)) as jint });

/// Returns the arena wrapped as a Java DirectByteBuffer.
///
/// This uses `NewDirectByteBuffer` — a standard JNI API since Java 1.4.
/// The returned ByteBuffer wraps the native arena memory directly, enabling
/// zero-JNI reads/writes from pure `java.nio.ByteBuffer` / `java.nio.DoubleBuffer`.
///
/// The buffer covers **segment 0 only**. A single `ByteBuffer` cannot describe a
/// larger arena (`java.nio.Buffer` indexes with an `int`), so a segmented arena
/// raises header `flags` bit `MPS_CORE_ARENA_FLAG_SEGMENTED` and the host maps
/// every segment through `worldGetArenaSegmentAddress` /
/// `worldGetArenaSegmentSize` instead.
#[unsafe(export_name = "Java_org_polaris2023_mps_MPSNative_worldGetArenaDirectByteBuffer")]
#[allow(non_snake_case)]
pub extern "system" fn worldGetArenaDirectByteBuffer(
    // `new_direct_byte_buffer` needs `&mut self`, so the by-value parameter is
    // taken mutably and a local mutable borrow is used below. The parameter is
    // a copy of the pointer the JVM hands over, exactly the shape `ljni`
    // expects; the exported symbol is unchanged.
    mut env: JNIEnv,
    _class: jclass,
    world: jlong,
) -> ljni::sys::jobject {
    // Same panic barrier as the `jni!` macro; `null` is the failure sentinel
    // for a `jobject`.
    crate::er::ffi_guard(std::ptr::null_mut(), || {
        let world = world as *mut WH;
        let addr = wo::world_get_shared_arena_address(world);
        let size = wo::world_get_shared_arena_size(world);
        if addr == 0 || size == 0 {
            return std::ptr::null_mut();
        }
        // Refuse loudly instead of letting `NewDirectByteBuffer` fail on a
        // capacity that does not fit its `int`: the host would only see `null`.
        if size > i32::MAX as u64 {
            er::set_error(
                er::ERR_UNSUPPORTED,
                "arena is larger than one ByteBuffer: map the segments reported by \
                 worldGetArenaSegmentCount / worldGetArenaSegmentAddress / \
                 worldGetArenaSegmentSize instead",
            );
            return std::ptr::null_mut();
        }
        unsafe { env.new_direct_byte_buffer(addr as _, size as _) }
            .map(|bb| bb.as_raw())
            .unwrap_or(std::ptr::null_mut())
    })
}

// Number of physical segments the shared arena is split into (0 without an arena).
jni!(long worldGetArenaSegmentCount(long world) {
    wo::world_get_shared_arena_segment_count(wcp(world)) as i64
});

// Address of arena segment `index` (0 when out of range). Map one buffer per segment.
jni!(long worldGetArenaSegmentAddress(long world, int index) {
    wo::world_get_shared_arena_segment_address(wcp(world), index as u32) as i64
});

// Size in bytes of arena segment `index` (never above MPS_CORE_ARENA_SEGMENT_BYTES).
jni!(long worldGetArenaSegmentSize(long world, int index) {
    wo::world_get_shared_arena_segment_size(wcp(world), index as u32) as i64
});

// Logical arena offset segment `index` starts at: resolves any logical offset to its segment.
jni!(long worldGetArenaSegmentLogicalStart(long world, int index) {
    wo::world_get_shared_arena_segment_logical_start(wcp(world), index as u32) as i64
});

// First body slot held by segment `index` (4294967295 = the segment holds no body slot).
jni!(long worldGetArenaSegmentBodyBase(long world, int index) {
    wo::world_get_shared_arena_segment_body_base(wcp(world), index as u32) as i64
});

// Number of body slots segment `index` holds.
jni!(long worldGetArenaSegmentBodyCapacity(long world, int index) {
    wo::world_get_shared_arena_segment_body_capacity(wcp(world), index as u32) as i64
});

// First body whose handle-map entry segment `index` holds (4294967295 = none).
jni!(long worldGetArenaSegmentHandleBase(long world, int index) {
    wo::world_get_shared_arena_segment_handle_base(wcp(world), index as u32) as i64
});

// Number of handle-map entries segment `index` holds.
jni!(long worldGetArenaSegmentHandleCapacity(long world, int index) {
    wo::world_get_shared_arena_segment_handle_capacity(wcp(world), index as u32) as i64
});
