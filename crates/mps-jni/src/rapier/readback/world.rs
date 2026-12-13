//! `rapier` / `readback` / `world`: 20 JNI entries.
//!
//! Purpose: reading the native side back into Java: buffers, arrays, snapshots, state blobs.
//! Domain: the MPS module the entries drive.
//!
//! The last seven entries are the lock-free plumbing: the mirror and ingress
//! rings are switched on by `worldMirrorEnable` / `worldIngressEnable` in
//! `state/world.rs`, and every way to read them back - the published pose, its
//! interpolated blend, the publish tick, and the counters of both rings - lives
//! here, together with the shared arena's rejected-command counter. They follow
//! the same out-parameter convention as `worldDynamicBodySnapshot`: a `long`
//! holding a native address, so a host can point at a `MemorySegment`, a
//! `ByteBuffer` or an `Unsafe` allocation without a JNI array copy, and pass `0`
//! to ask for the scalar answer alone.

use mps_core::rapier::ingress as ing;
use mps_core::rapier::mirror as mir;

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

// Bodies carried by the last completed mirror publish, plus the number dropped
// because the scene outgrew the reserved capacity, written as one `u64` at
// `out_overflow` (pass `0` for the count alone). Lock-free: like its C
// counterpart `world_mirror_stats` it reads the published snapshot only, so it
// answers while `worldStep` is running. Without a world, or with a mirror that
// was never enabled, the count is `0` and the buffer is left untouched.
//
// Java name <-> C export: `worldMirrorStats` <-> `world_mirror_stats`.
jni!(int worldMirrorStats(long world, long out_overflow) {
    mir::world_mirror_stats(wcp(world), pm::<u64>(out_overflow)) as jint
});

// The four ingress counters as consecutive `u64` values at `out_counters`:
// queued, applied, dropped (ring full), rejected (bad handle or non-finite
// value at drain). Returns `4` when the block was filled and `0` for a null
// world, exactly like `world_ingress_stats`; a null `out_counters` is refused
// with `ERR_NULL_POINTER` instead of being reported as a successful fill.
// Lock-free, so it can be polled between steps.
//
// Java name <-> C export: `worldIngressStats` <-> `world_ingress_stats`.
jni!(int worldIngressStats(long world, long out_counters) {
    let counters = pm::<u64>(out_counters);
    if counters.is_null() {
        er::set_error(
            er::ERR_NULL_POINTER,
            "worldIngressStats: out_counters must point at four u64 values",
        );
        return 0;
    }
    // SAFETY: the caller documents `out_counters` as four writable `u64`
    // values; the three offsets after the base stay inside that block.
    unsafe {
        ing::world_ingress_stats(
            wcp(world),
            counters,
            counters.add(1),
            counters.add(2),
            counters.add(3),
        ) as jint
    }
});

// Commands queued on the ingress ring but not yet applied (`world_ingress_pending`).
// Lock-free; `0` without a world or with the ring disabled.
//
// Java name <-> C export: `worldIngressPending` <-> `world_ingress_pending`.
jni!(int worldIngressPending(long world) {
    ing::world_ingress_pending(wcp(world)) as jint
});

// Tick of the last completed mirror publish, `0` while the mirror is off or
// before the first step published anything. Lock-free, like its C counterpart
// `world_mirror_tick`, so a render thread can poll it: read the tick, read one
// pose per body, then read the tick again and repeat the frame when it moved, so
// every body comes from the same pair of publishes.
//
// Java name <-> C export: `worldMirrorTick` <-> `world_mirror_tick`.
jni!(long worldMirrorTick(long world) {
    mir::world_mirror_tick(wcp(world)) as jlong
});

// One body's pose out of the published mirror, **without** taking the world
// gate, so it answers while `worldStep` runs. Writes `translation.xyz` followed
// by `rotation.wxyz` - 7 `f64` - at `out_values` and returns `7`. Answers `0`
// with the error slot set for a null world or a null buffer
// (`ERR_NULL_POINTER`), a capacity below 7 (`ERR_INVALID_ARGUMENT`), and a
// disabled mirror or a body that is not in the snapshot (`ERR_UNSUPPORTED`), so
// a host can tell "no pose published yet" from "the buffer is wrong".
//
// Java name <-> C export: `worldBodyPoseMirror` <-> `world_body_pose_mirror`.
jni!(int worldBodyPoseMirror(long world, long body, long out_values, int capacity) {
    mir::world_body_pose_mirror(
        wcp(world),
        body as u64,
        pm::<f64>(out_values),
        checked_u32_from_jint(capacity),
    ) as jint
});

// The same 7-value pose interpolated between the two most recent publishes:
// `alpha` 0 returns the previous tick, 1 the current one, and values in between
// a linear translation plus a shortest-arc quaternion slerp that is renormalised
// to unit length. `alpha` is clamped to `[0, 1]`, so a render clock that runs
// past either end never extrapolates a pose that was not simulated; a body with
// no usable previous sample answers its current pose for every `alpha`. A
// non-finite `alpha` is `ERR_INVALID_ARGUMENT`; every other failure mode is the
// one `worldBodyPoseMirror` reports.
//
// Java name <-> C export: `worldMirrorPoseBlend` <-> `world_mirror_pose_blend`.
jni!(int worldMirrorPoseBlend(long world, long body, double alpha, long out_values, int capacity) {
    mir::world_mirror_pose_blend(
        wcp(world),
        body as u64,
        alpha,
        pm::<f64>(out_values),
        checked_u32_from_jint(capacity),
    ) as jint
});

// Shared-arena commands the drain rejected since the arena was created: wrong
// command-protocol version, unknown `cmd_type`, a body index that is not live,
// a non-finite argument, a non-unit quaternion or a negative damping. `0` when
// the world has no arena, and without the `arena` feature. Unlike the three
// entries above this one takes the world gate, so it must not be polled from a
// thread that can hold it.
//
// Java name <-> C export: `worldArenaRejectedCommands` <->
// `world_get_shared_arena_rejected_commands`.
jni!(int worldArenaRejectedCommands(long world) {
    wo::world_get_shared_arena_rejected_commands(wcp(world)) as jint
});
