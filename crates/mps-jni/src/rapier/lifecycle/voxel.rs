//! `rapier` / `lifecycle` / `voxel`: 13 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(long colliderBuilderCreateVoxels(long voxels, int size_x, int size_y, int size_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, double origin_x, double origin_y, double origin_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit) { ptr_or_fail(vx::collider_builder_create_voxels(p::<u8>(voxels), checked_u32_from_jint(size_x), checked_u32_from_jint(size_y), checked_u32_from_jint(size_z), voxel_size_x, voxel_size_y, voxel_size_z, v3(origin_x, origin_y, origin_z), VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: jb(dynamic_body), small_voxel_limit: checked_u32_from_jint(small_voxel_limit), mesh_voxel_limit: checked_u32_from_jint(mesh_voxel_limit) })) });

jni!(long colliderBuilderCreateVoxelsAuto(long voxels, int size_x, int size_y, int size_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, double origin_x, double origin_y, double origin_z, int dynamic_body) { ptr_or_fail(vx::collider_builder_create_voxels_auto(p::<u8>(voxels), checked_u32_from_jint(size_x), checked_u32_from_jint(size_y), checked_u32_from_jint(size_z), voxel_size_x, voxel_size_y, voxel_size_z, v3(origin_x, origin_y, origin_z), jb(dynamic_body))) });

jni_e_c!(long colliderBuilderCreateVoxelBytes(env _env, class _class, byte_array voxels, int size_x, int size_y, int size_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, double origin_x, double origin_y, double origin_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit) {
    // The C ABI receives the array pointer plus the three dimensions and walks
    // `size_x * size_y * size_z` cells, so the length of the copy is the only place the
    // real buffer size is known: a short `byte[]` (or a grid count that overflows) would
    // otherwise be read past its end inside the collider build.
    let Some(needed) = crate::helper::voxel_len(
        checked_u32_from_jint(size_x),
        checked_u32_from_jint(size_y),
        checked_u32_from_jint(size_z),
    ) else {
        er::set_error(er::ERR_CAPACITY, "voxel grid size overflow");
        return -1;
    };
    let Some(values) = crate::helper::jbytearray_to_array_exact(&_env, voxels, needed, "voxel data") else {
        return -1;
    };
    ptr_or_fail(vx::collider_builder_create_voxels(values.as_ptr(), checked_u32_from_jint(size_x), checked_u32_from_jint(size_y), checked_u32_from_jint(size_z), voxel_size_x, voxel_size_y, voxel_size_z, v3(origin_x, origin_y, origin_z), VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: jb(dynamic_body), small_voxel_limit: checked_u32_from_jint(small_voxel_limit), mesh_voxel_limit: checked_u32_from_jint(mesh_voxel_limit) }))
});

jni_e_c!(long colliderBuilderCreateVoxelBytesAuto(env _env, class _class, byte_array voxels, int size_x, int size_y, int size_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, double origin_x, double origin_y, double origin_z, int dynamic_body) {
    // Same length contract as `colliderBuilderCreateVoxelBytes`.
    let Some(needed) = crate::helper::voxel_len(
        checked_u32_from_jint(size_x),
        checked_u32_from_jint(size_y),
        checked_u32_from_jint(size_z),
    ) else {
        er::set_error(er::ERR_CAPACITY, "voxel grid size overflow");
        return -1;
    };
    let Some(values) = crate::helper::jbytearray_to_array_exact(&_env, voxels, needed, "voxel data") else {
        return -1;
    };
    ptr_or_fail(vx::collider_builder_create_voxels_auto(values.as_ptr(), checked_u32_from_jint(size_x), checked_u32_from_jint(size_y), checked_u32_from_jint(size_z), voxel_size_x, voxel_size_y, voxel_size_z, v3(origin_x, origin_y, origin_z), jb(dynamic_body)))
});

jni!(long colliderBuilderCreateVoxelAabb(double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit) {
    ptr_or_fail(vx::collider_builder_create_voxel_aabb(
        aa(min_x, min_y, min_z, max_x, max_y, max_z),
        voxel_size_x, voxel_size_y, voxel_size_z,
        VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: jb(dynamic_body), small_voxel_limit: checked_u32_from_jint(small_voxel_limit), mesh_voxel_limit: checked_u32_from_jint(mesh_voxel_limit) }
    ))
});

jni!(long colliderBuilderCreateVoxelAabbAuto(double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, int dynamic_body) {
    ptr_or_fail(vx::collider_builder_create_voxel_aabb_auto(
        aa(min_x, min_y, min_z, max_x, max_y, max_z),
        voxel_size_x, voxel_size_y, voxel_size_z,
        jb(dynamic_body)
    ))
});

jni!(long colliderBuilderCreateVoxelObb(double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, double voxel_size_x, double voxel_size_y, double voxel_size_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit) {
    ptr_or_fail(vx::collider_builder_create_voxel_obb(
        Obb { center: v3(cx, cy, cz), half_extents: v3(hx, hy, hz), rotation: qt(qi, qj, qk, qw) },
        voxel_size_x, voxel_size_y, voxel_size_z,
        VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: jb(dynamic_body), small_voxel_limit: checked_u32_from_jint(small_voxel_limit), mesh_voxel_limit: checked_u32_from_jint(mesh_voxel_limit) }
    ))
});

jni!(long colliderBuilderCreateVoxelObbAuto(double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, double voxel_size_x, double voxel_size_y, double voxel_size_z, int dynamic_body) {
    ptr_or_fail(vx::collider_builder_create_voxel_obb_auto(
        Obb { center: v3(cx, cy, cz), half_extents: v3(hx, hy, hz), rotation: qt(qi, qj, qk, qw) },
        voxel_size_x, voxel_size_y, voxel_size_z,
        jb(dynamic_body)
    ))
});

jni!(void voxelBuildStats(long voxels, int size_x, int size_y, int size_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, double origin_x, double origin_y, double origin_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit, long out_stats) {
    let stats = vx::voxel_build_stats(
        p::<u8>(voxels),
        checked_u32_from_jint(size_x),
        checked_u32_from_jint(size_y),
        checked_u32_from_jint(size_z),
        voxel_size_x, voxel_size_y, voxel_size_z,
        v3(origin_x, origin_y, origin_z),
        VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: jb(dynamic_body), small_voxel_limit: checked_u32_from_jint(small_voxel_limit), mesh_voxel_limit: checked_u32_from_jint(mesh_voxel_limit) },
    );
    if let Some(out) = unsafe { pm::<VoxelBuildStats>(out_stats).as_mut() } { *out = stats; }
});

jni!(void voxelAabbBuildStats(double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit, long out_stats) {
    let stats = vx::voxel_aabb_build_stats(
        aa(min_x, min_y, min_z, max_x, max_y, max_z),
        voxel_size_x, voxel_size_y, voxel_size_z,
        VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: jb(dynamic_body), small_voxel_limit: checked_u32_from_jint(small_voxel_limit), mesh_voxel_limit: checked_u32_from_jint(mesh_voxel_limit) },
    );
    if let Some(out) = unsafe { pm::<VoxelBuildStats>(out_stats).as_mut() } { *out = stats; }
});

jni!(void voxelObbBuildStats(double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, double voxel_size_x, double voxel_size_y, double voxel_size_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit, long out_stats) {
    let stats = vx::voxel_obb_build_stats(
        Obb { center: v3(cx, cy, cz), half_extents: v3(hx, hy, hz), rotation: qt(qi, qj, qk, qw) },
        voxel_size_x, voxel_size_y, voxel_size_z,
        VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: jb(dynamic_body), small_voxel_limit: checked_u32_from_jint(small_voxel_limit), mesh_voxel_limit: checked_u32_from_jint(mesh_voxel_limit) },
    );
    if let Some(out) = unsafe { pm::<VoxelBuildStats>(out_stats).as_mut() } { *out = stats; }
});

jni!(long worldInsertStaticVoxelAabb(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, int mode, int small_voxel_limit, int mesh_voxel_limit, double friction, double restitution) {
    handle_or_fail(vx::world_insert_static_voxel_aabb(wm(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), voxel_size_x, voxel_size_y, voxel_size_z, VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: Bool::FALSE, small_voxel_limit: checked_u32_from_jint(small_voxel_limit), mesh_voxel_limit: checked_u32_from_jint(mesh_voxel_limit) }, friction, restitution) as u64)
});

jni!(long worldInsertDynamicVoxelObb(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, double voxel_size_x, double voxel_size_y, double voxel_size_z, int mode, int small_voxel_limit, int mesh_voxel_limit, double density, double friction, double restitution) {
    handle_or_fail(vx::world_insert_dynamic_voxel_obb(wm(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }, voxel_size_x, voxel_size_y, voxel_size_z, VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: Bool::TRUE, small_voxel_limit: checked_u32_from_jint(small_voxel_limit), mesh_voxel_limit: checked_u32_from_jint(mesh_voxel_limit) }, density, friction, restitution) as u64)
});
