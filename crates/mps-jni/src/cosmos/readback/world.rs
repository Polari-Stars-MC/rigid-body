//! `cosmos` / `readback` / `world`: 15 JNI entries.
//!
//! Purpose: reading the native side back into Java: buffers, arrays, snapshots, state blobs.
//! Domain: the MPS module the entries drive.

use crate::cosmos::support::*;
use crate::prelude::*;

// Read the body's current position (3×f64). `out_translation` points to a 24-byte native buffer.
// Returns 1 = written; -1 = invalid handle or world is null (the same contract as the C entry
// `cosmos_body_translation_out`, which the hand-written copy used to answer with 0 for a null world).
jni_space!(int cosmosBodyTranslationOut(long world, long body, long out_translation) {
    let Some(w) = world_ref(world) else { return -1; };
    let Some(p) = w.body_translation(unpack_handle(body)) else { return -1; };
    // Preserve the established null-output no-op: a valid lookup reports
    // success without writing or changing the error slot.
    if out_translation == 0 {
        return 1;
    }
    let Some(out) = (unsafe {
        checked_output_slice(pm::<Vec3>(out_translation), 1, "cosmosBodyTranslationOut output")
    }) else {
        return -1;
    };
    out[0].x = p.x; out[0].y = p.y; out[0].z = p.z;
    1
});

// Read the body's current linear velocity (3×f64). Returns 1 = written; -1 = invalid handle or world is null
// (same contract as `cosmos_body_linvel_out`).
jni_space!(int cosmosBodyLinvelOut(long world, long body, long out_linvel) {
    let Some(w) = world_ref(world) else { return -1; };
    let Some(v) = w.body_linvel(unpack_handle(body)) else { return -1; };
    // Same compatibility contract as `cosmosBodyTranslationOut` above.
    if out_linvel == 0 {
        return 1;
    }
    let Some(out) = (unsafe {
        checked_output_slice(pm::<Vec3>(out_linvel), 1, "cosmosBodyLinvelOut output")
    }) else {
        return -1;
    };
    out[0].x = v.x; out[0].y = v.y; out[0].z = v.z;
    1
});

// Number of dynamic rigid bodies (for sizing cosmosWorldDynamicBodySnapshot: obtain N first,
// then allocate `long[N]` and `double[N * 7]` direct buffers on the Java side). Parallel to the mps-core
// `worldDynamicBodySnapshotCount` ABI (see PERFORMANCE_ANALYSIS.MD §11.1/§12.1,
// the M1 + L1 landing baseline).
jni_space!(int cosmosWorldDynamicBodySnapshotCount(long world) {
    let Some(w) = world_ref(world) else { return 0; };
    w.dynamic_body_count() as jint
});

// Bulk-snapshot dynamic body handles + poses (7 f64 per body: pos3 + quat4). See
// the `cosmos_world_dynamic_body_snapshot` docs of mps-cosmos.
//
// **Signature parallels mps-core `worldDynamicBodySnapshot`**: `long world, long
// out_handles, long out_values, int capacity` -- `out_handles` / `out_values`
// are allocated on the Java side with `Unsafe.allocateMemory` / `ByteBuffer.allocateDirect`
// as **native direct-memory pointers** (not jbyteArray / jdoubleArray). That gives:
//   - 0 JNI env copies, 1 contiguous native memcpy;
//   - 0 short-lived Java heap objects, 0 minor-GC pressure (the §11.2 / M2 requirement of PERFORMANCE_ANALYSIS.MD
//     is satisfied automatically by this shape);
//   - the Java side can map it to `MappedByteBuffer` or `MemorySegment` (Java 22+ FFM
//     path), sharing one code template with the mps-core path.
//
// Recommended Java-side usage (replaces N round trips of cosmosBodyTranslationOut):
//   int n = cosmosWorldDynamicBodySnapshotCount(world);
//   long handlesPtr = Unsafe.allocateMemory(n * 8L);
//   long valuesPtr  = Unsafe.allocateMemory(n * 7L * 8);
//   int written = cosmosWorldDynamicBodySnapshot(world, handlesPtr, valuesPtr, n);
//   // values[i*7..i*7+3] = pos, values[i*7+3..i*7+7] = quat(i,j,k,w)
//
// Returns 0 when the capacity is invalid / world is null; the failure reason is reported by abiLastErrorCode().
jni_space!(int cosmosWorldDynamicBodySnapshot(
        long world,
        long out_handles,
        long out_values,
        int capacity
    ) {
    mps_cosmos::ffi::cosmos_world_dynamic_body_snapshot(
        cwc(world),
        out_handles as isize as *mut u64,
        out_values as isize as *mut f64,
        checked_u32_from_jint(capacity),
    ) as jint
});

// Read the frame angular velocity (3×f64). Returns 1 = written, 0 = frame not found.
jni_space!(int cosmosFrameAngularVelocityOut(long world, int frame, long out_xyz) {
    mps_cosmos::ffi::cosmos_frame_angular_velocity_out(
        cwc(world), frame as u32, pm::<f64>(out_xyz),
    ) as jint
});

// Byte count per index component (16) and of the full index (48).
jni_space!(int cosmosSectorComponentBytes() {
    mps_cosmos::ffi::cosmos_sector_component_bytes() as jint
});

jni_space!(int cosmosSectorIndexBytes() {
    mps_cosmos::ffi::cosmos_sector_index_bytes() as jint
});

jni_space!(int cosmosDomainComponentBytes() {
    mps_cosmos::ffi::cosmos_domain_component_bytes() as jint
});

jni_space!(int cosmosDomainIndexBytes() {
    mps_cosmos::ffi::cosmos_domain_index_bytes() as jint
});

// ABI version of the `cosmos.h` symbol surface (currently 6; the history lives
// on `mps_cosmos::ffi::COSMOS_ABI_VERSION`). `abiVersion()` reports the
// **`mps-ffm` probe's** version — a different crate — so before this entry the
// Java side could not tell which cosmos constant semantics it was linked
// against. Read it once at deployment, before any frame-level constant or
// shared-arena stride is trusted.
//
// Java name <-> C export: `cosmosAbiVersion` <-> `cosmos_abi_version`.
jni_space!(int cosmosAbiVersion() {
    mps_cosmos::ffi::cosmos_abi_version() as jint
});

// World-level snapshot: save / cold start. path is an **absolute path** (UTF-8 byte string).
jni_e_c!(int cosmosWorldSave(env _env, class _class, long world, byte_array path) {
    let Some(bytes) = jbytearray_to_array(&_env, path) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_world_save(
        cwc(world), bytes.as_ptr(), bytes.len() as u32,
    ) as jint
});

// Read the body's in-frame position (3×f64). Returns 1 = in-frame coordinates, 0 = root-frame coordinates (the body carries no frame).
jni_space!(int cosmosBodyFrameLocalOut(long world, long body, long out_xyz) {
    mps_cosmos::ffi::cosmos_body_frame_local_out(
        cwc(world), body as u64, pm::<f64>(out_xyz),
    ) as jint
});

// Export the frame state as the two slot segments of a v3 recording. Capacity query: pass out = 0 -> returns
// (scope entry count << 16 | attach entry count). Either segment alone can be exported (pass 0 for the other).
jni_space!(int cosmosWorldExportFrameSlots(long world, long out_scopes, int out_scope_items,
        long out_attaches, int out_attach_items) {
    // `0` items is the documented "count query / skip this segment" mode, so a
    // negative one must not be collapsed onto it: `count_from_jint` refuses it and
    // leaves the reason in the error slot.
    let (Some(scope_items), Some(attach_items)) =
        (count_from_jint(out_scope_items), count_from_jint(out_attach_items))
    else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_world_export_frame_slots(
        cwc(world),
        pm::<f64>(out_scopes), scope_items,
        pm::<f64>(out_attaches), attach_items,
    ) as jint
});

// Export the **universe-domain segment** of the frame scopes (v5). out = 0 -> query only, returns the entry count.
// Not exporting this segment means the recorded frames lose domain membership -- dynamics stay bit-identical, so nothing goes red.
jni_space!(int cosmosWorldExportFrameDomains(long world, long out_domains, int out_items) {
    // Same contract as `cosmosWorldExportFrameSlots`: `0` is "count query only",
    // so a negative count is rejected instead of answering a plausible count.
    let Some(items) = count_from_jint(out_items) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_world_export_frame_domains(
        cwc(world),
        pm::<f64>(out_domains), items,
    ) as jint
});

/// Returns the cosmos arena wrapped as a Java DirectByteBuffer.
///
/// Parallel to the core `worldGetArenaDirectByteBuffer`, but pointing only at the cosmos world's arena.
/// Uses the standard JNI `NewDirectByteBuffer`: the returned `ByteBuffer` wraps the native arena
/// memory directly, so the Java side can do JNI-free reads/writes with `ByteBuffer` / `DoubleBuffer`.
///
/// The buffer is available only for a single-segment arena. A segmented arena
/// consists of independent allocations, so this entry rejects it with
/// `ERR_UNSUPPORTED` rather than pairing segment 0's address with the combined
/// logical size. The host maps every segment through
/// `cosmosWorldGetSharedArenaSegmentAddress` / `..._SegmentSize` instead.
#[unsafe(export_name = "Java_org_polaris2023_mps_MPSNative_cosmosWorldGetArenaDirectByteBuffer")]
#[allow(non_snake_case)]
pub extern "system" fn cosmosWorldGetArenaDirectByteBuffer(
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
        let world = cw(world);
        let addr = mps_cosmos::ffi::cosmos_world_get_shared_arena_address(world);
        let size = mps_cosmos::ffi::cosmos_world_get_shared_arena_size(world);
        if addr == 0 || size == 0 {
            return std::ptr::null_mut();
        }
        // The logical size of a segmented arena spans independent
        // allocations and cannot describe the extent at segment 0's address.
        let Some(capacity) = crate::arena_direct_buffer_capacity(
            size,
            mps_cosmos::arena::MPS_COSMOS_ARENA_SEGMENT_BYTES as u64,
        ) else {
            er::set_error(
                er::ERR_UNSUPPORTED,
                "cosmos arena is segmented or exceeds one ByteBuffer: map the segments reported by \
                 cosmosWorldGetSharedArenaSegmentCount / ..._SegmentAddress / ..._SegmentSize \
                 instead",
            );
            return std::ptr::null_mut();
        };
        unsafe { env.new_direct_byte_buffer(addr as _, capacity) }
            .map(|bb| bb.as_raw())
            .unwrap_or(std::ptr::null_mut())
    })
}
