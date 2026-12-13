//! `rapier` / `lifecycle` / `collider`: 22 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(long worldInsertCollider(long world, long memory_handle) { handle_or_fail(col::world_insert_collider(wm(world), m::<CB>(memory_handle)) as u64) });

jni!(long worldInsertColliderWithParent(long world, long memory_handle, long parent) { handle_or_fail(col::world_insert_collider_with_parent(wm(world), m::<CB>(memory_handle), parent as RRaw) as u64) });

jni!(boolean worldRemoveCollider(long world, long handle, int wake_up) { col::world_remove_collider(wm(world), handle as CRaw, jb(wake_up)).0 as jbyte });

jni!(void colliderDestroyRaw(long collider) { col::collider_destroy_raw(m::<CB>(collider)); });

jni!(long colliderBuilderCreate(int shape_type, double a, double b, double c) { ptr_or_fail(col::collider_builder_create(self::shape_type(shape_type), v3(a, b, c))) });

jni!(long colliderBuilderCreateHalfSpace(double nx, double ny, double nz) { ptr_or_fail(col::collider_builder_create_halfspace(v3(nx, ny, nz))) });

jni_e_c!(long colliderBuilderCreateHeightmap(env _env, class _class, long data, int data_x, int data_y, double scale_x, double scale_y, double scale_z) { ptr_or_fail(col::collider_builder_create_heightmap(p::<f64>(data), checked_u32_from_jint(data_x), checked_u32_from_jint(data_y), Vec3 { x: scale_x, y: scale_y, z: scale_z })) });

jni!(long colliderBuilderCreateEx(int shape_type, double a, double b, double c, double d) { ptr_or_fail(col::collider_builder_create_ex(sd(shape_type, a, b, c, d))) });

jni!(long colliderBuilderCreateSphere(double x, double y, double z, double radius) { ptr_or_fail(col::collider_builder_create_sphere(Sphere { center: v3(x, y, z), radius })) });

jni!(long colliderBuilderCreateObb(double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw) { ptr_or_fail(col::collider_builder_create_obb(Obb {center: v3(cx, cy, cz),half_extents: v3(hx, hy, hz),rotation: qt(qi, qj, qk, qw),})) });

jni!(long colliderBuilderCreateCompoundBoxes(long box_data, int box_count) { ptr_or_fail(col::collider_builder_create_compound_boxes(p::<f64>(box_data), checked_u32_from_jint(box_count))) });

jni_e_c!(long colliderBuilderCreateCompoundBoxesArray(env _env, class _class, double_array box_data, int box_count) {
    let count = match usize::try_from(box_count) {
        Ok(value) => value,
        Err(_) => {
            er::set_error(er::ERR_INVALID_ARGUMENT, "negative compound box count");
            return -1;
        }
    };
    let Some(needed) = count.checked_mul(6) else {
        er::set_error(er::ERR_CAPACITY, "compound box count overflow");
        return -1;
    };
    let Some(values) = crate::helper::jdoublearray_to_array_exact(
        &_env,
        box_data,
        needed,
        "compound box data",
    ) else {
        return -1;
    };
    // `count` was already validated as non-negative above, so the narrowing back to
    // `u32` is exact and needs no second check.
    ptr_or_fail(col::collider_builder_create_compound_boxes(values.as_ptr(), count as u32))
});

jni!(long colliderBuilderCreateConvexHull(long points_xyz, int point_count) { ptr_or_fail(col::collider_builder_create_convex_hull(p::<f64>(points_xyz), checked_u32_from_jint(point_count))) });

jni!(long colliderBuilderCreatePointCloudBounds(long points_xyz, int point_count) { ptr_or_fail(col::collider_builder_create_point_cloud_bounds(p::<f64>(points_xyz), checked_u32_from_jint(point_count))) });

jni!(long colliderBuilderCreateDoubleBv(double a_min_x, double a_min_y, double a_min_z, double a_max_x, double a_max_y, double a_max_z, double b_min_x, double b_min_y, double b_min_z, double b_max_x, double b_max_y, double b_max_z) { ptr_or_fail(col::collider_builder_create_double_bv(aa(a_min_x,a_min_y,a_min_z,a_max_x,a_max_y,a_max_z), aa(b_min_x,b_min_y,b_min_z,b_max_x,b_max_y,b_max_z))) });

jni!(long colliderBuilderCreateSkewedObb(double cx, double cy, double cz, double ax_x, double ax_y, double ax_z, double ay_x, double ay_y, double ay_z, double az_x, double az_y, double az_z) { ptr_or_fail(col::collider_builder_create_skewed_obb(v3(cx,cy,cz), v3(ax_x,ax_y,ax_z), v3(ay_x,ay_y,ay_z), v3(az_x,az_y,az_z))) });

jni!(long colliderBuilderCreateDiscreteObb(long points_xyz, int point_count, int axis) { ptr_or_fail(col::collider_builder_create_discrete_obb(p::<f64>(points_xyz), checked_u32_from_jint(point_count), u32_from_jint(axis))) });

jni!(long colliderBuilderCreateFusedCollapsingBounds(long points_xyz, int point_count, double padding) { ptr_or_fail(col::collider_builder_create_fused_collapsing_bounds(p::<f64>(points_xyz), checked_u32_from_jint(point_count), padding)) });

jni!(long colliderBuilderCreateEdgeBvh(long vertices_xyz, int vertex_count, long edges, int edge_count, double radius) { ptr_or_fail(col::collider_builder_create_edge_bvh(p::<f64>(vertices_xyz), checked_u32_from_jint(vertex_count), p::<u32>(edges), checked_u32_from_jint(edge_count), radius)) });

jni!(long colliderBuilderCreateMedialSpheres(long spheres_xyzw, int sphere_count) { ptr_or_fail(col::collider_builder_create_medial_spheres(p::<f64>(spheres_xyzw), checked_u32_from_jint(sphere_count))) });

jni!(long colliderBuilderBuild(long builder) { ptr_or_fail(col::collider_builder_build(m::<CBH>(builder))) });

jni!(void colliderBuilderDestroy(long builder) { col::collider_builder_destroy(m::<CBH>(builder)); });
