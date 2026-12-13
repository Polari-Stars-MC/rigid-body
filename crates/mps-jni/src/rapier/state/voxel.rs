//! `rapier` / `state` / `voxel`: 5 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// In-place voxel editing: update the geometry of an already inserted voxel collider in place; the handle is unchanged.
// Flipping a single cell matches Minecraft dig/place one block best; bulk overwrite serves chunk reloads.
// Both functions require the collider to have been created by collider_builder_create_voxel* (the world
// keeps the source grid internally); otherwise they return false and report ERR_UNSUPPORTED.
jni!(boolean colliderVoxelEdit(long world, long handle, int x, int y, int z, int solid) {
    vx::collider_voxel_edit(wm(world), handle as CRaw, x as i64, y as i64, z as i64, solid).0 as jbyte
});

jni_e_c!(boolean colliderSetVoxels(env _env, class _class, long world, long handle, byte_array voxels, int size_x, int size_y, int size_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, double origin_x, double origin_y, double origin_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit) {
    // Same length contract as `colliderBuilderCreateVoxelBytes`: the in-place update
    // walks `size_x * size_y * size_z` cells of the pointer it is handed.
    let Some(needed) = crate::helper::voxel_len(
        checked_u32_from_jint(size_x),
        checked_u32_from_jint(size_y),
        checked_u32_from_jint(size_z),
    ) else {
        er::set_error(er::ERR_CAPACITY, "voxel grid size overflow");
        return 0;
    };
    let Some(values) = crate::helper::jbytearray_to_array_exact(&_env, voxels, needed, "voxel data") else {
        return 0;
    };
    vx::collider_set_voxels(
        wm(world),
        handle as CRaw,
        values.as_ptr(),
        checked_u32_from_jint(size_x),
        checked_u32_from_jint(size_y),
        checked_u32_from_jint(size_z),
        voxel_size_x, voxel_size_y, voxel_size_z,
        v3(origin_x, origin_y, origin_z),
        shape_type(mode),
        dynamic_body,
        checked_u32_from_jint(small_voxel_limit),
        checked_u32_from_jint(mesh_voxel_limit),
    ).0 as jbyte
});

jni!(boolean colliderVoxelCellAtPoint(long world, long collider, double px, double py, double pz, long out_block) {
    vx::collider_voxel_cell_at_point(
        wm(world),
        collider as CRaw,
        v3(px, py, pz),
        out_block as *mut vx::VoxelCoord,
    ).0 as jbyte
});

// Read whether a single voxel cell is solid (the read counterpart of collider_voxel_edit).
// out_solid is a caller-allocated 1-byte address that a Java `boolean` can be written to.
jni!(boolean colliderVoxelGet(long world, long collider, int x, int y, int z, long out_solid) {
    vx::collider_voxel_read_cell(
        wm(world),
        collider as CRaw,
        x as i64, y as i64, z as i64,
        out_solid as *mut u8,
    ).0 as jbyte
});

// Compound-baker: deterministically bake a voxel grid into a list of min/max boxes (6 f64 per box,
// world coordinates). Two-phase: out=0 queries the box count, then allocate a buffer and fetch the boxes. The Java side caches the box list per chunk
// coordinate and, on chunk reload, rebuilds from the cache with colliderBuilderCreateCompoundBoxes --
// zero voxel re-upload, zero re-bake.
// Returns the box count / 0 (invalid arguments or buffer too small; error code in abiLastErrorCode).
jni!(int voxelBakeBoxes(long voxels, int size_x, int size_y, int size_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, double origin_x, double origin_y, double origin_z, long out_boxes, int out_count) {
    vx::voxel_bake_boxes(
        p::<u8>(voxels),
        checked_u32_from_jint(size_x),
        checked_u32_from_jint(size_y),
        checked_u32_from_jint(size_z),
        voxel_size_x, voxel_size_y, voxel_size_z,
        v3(origin_x, origin_y, origin_z),
        pm::<f64>(out_boxes),
        checked_u32_from_jint(out_count),
    ) as jint
});
