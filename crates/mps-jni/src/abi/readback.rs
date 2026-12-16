//! `abi` / `readback` / `bridge`: 4 JNI entries.
//!
//! Purpose: reading the native side back into Java: buffers, arrays, snapshots, state blobs.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// =========================================================================
// Zero-copy bridge functions — eliminate per-frame JNI allocation
// =========================================================================
jni!(int bridgeBulkBodySnapshot(long world, long out_address, int capacity) {
    // `capacity` is a body count: the bridge answers `0` for anything `<= 0`, so a
    // negative value would look like "no bodies to publish" instead of a bad argument.
    let Some(capacity) = count_from_jint(capacity) else {
        return -1;
    };
    br::bulk_body_snapshot_to_direct_buffer(wcp(world), out_address, capacity as i32) as jint
});

jni!(int bridgeWriteF64Slice(long values, int value_count, long slot, int capacity) {
    if value_count < 0 {
        er::set_error(er::ERR_INVALID_ARGUMENT, "invalid value count");
        return 0;
    }
    if value_count == 0 {
        return unsafe { br::write_f64_slice(slot, &[], capacity) as jint };
    }
    let Some(v) = (unsafe {
        checked_input_slice(
            p::<f64>(values),
            value_count as usize,
            "bridgeWriteF64Slice values",
        )
    }) else {
        return 0;
    };
    unsafe { br::write_f64_slice(slot, v, capacity) as jint }
});

jni!(long bridgeVoxelColliderFromDirectBuffer(long world, long voxel_address, int size_x, int size_y, int size_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, double origin_x, double origin_y, double origin_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit) {
    handle_or_fail(br::voxel_collider_from_direct_buffer(wm(world), voxel_address, size_x, size_y, size_z, voxel_size_x, voxel_size_y, voxel_size_z, origin_x, origin_y, origin_z, mode, dynamic_body != 0, small_voxel_limit, mesh_voxel_limit) as u64)
});

// are consumed/freed on the Rust side; keep no-op to avoid double free.
#[unsafe(export_name = "Java_org_polaris2023_mps_collision_rapier_RapierConnect_RustMemoryFree")]
#[allow(non_snake_case)]
pub extern "system" fn RustMemoryFree(_env: JNIEnv, _class: jclass, _handle: jlong) {
    // Nothing to free, but the entry still crosses the JNI boundary, so it
    // takes the shared panic barrier like every other entry.
    crate::er::ffi_guard((), || {});
}
