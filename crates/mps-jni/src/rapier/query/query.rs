//! `rapier` / `query` / `query`: 24 JNI entries.
//!
//! Purpose: spatial and numeric questions: casts, intersections, projections, evaluations.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(long queryCastRay(long world, double ox, double oy, double oz, double dx, double dy, double dz, double max_toi, int solid, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_hit) {
    let world_ptr = wcp(world);
    if world_ptr.is_null() {
        er::set_error(er::ERR_NULL_POINTER, "world is null");
        return -1;
    }
    let filter_desc = query_filter_args!(flags, memberships, filter, use_groups, exclude_collider, use_exclude_collider, exclude_rigid_body, use_exclude_rigid_body);
    let hit = qu::query_cast_ray(world_ptr, v3(ox, oy, oz), v3(dx, dy, dz), max_toi, jb(solid), filter_desc);
    if out_hit != 0
        && let Some(out) = unsafe { pm::<RayHit>(out_hit).as_mut() } {
            *out = hit;
        }
    handle_or_fail(hit.collider as u64)
});

jni!(int queryCastRays(long world, long rays, int ray_count, double max_toi, int solid, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_hits, int capacity) {
    qu::query_cast_rays(wcp(world), p::<f64>(rays), checked_u32_from_jint(ray_count), max_toi, jb(solid), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<RayHit>(out_hits), checked_u32_from_jint(capacity)) as jint
});

jni!(long queryProjectPoint(long world, double x, double y, double z, double max_dist, int solid, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_projection) {
    let mut collider: CRaw = 0;
    let projection = qu::query_project_point(wcp(world), v3(x, y, z), max_dist, jb(solid), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), &mut collider as *mut CRaw);
    if let Some(out) = unsafe { pm::<PointProjection>(out_projection).as_mut() } { *out = projection; }
    handle_or_fail(collider as u64)
});

// Phase 5h: fill in JNI for the query *_out variants (bind query_cast_ray_out / query_project_point_out / query_cast_shape_out directly)
jni!(long queryCastRayOut(long world, double ox, double oy, double oz, double dx, double dy, double dz, double max_toi, int solid, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_hit) {
    let world_ptr = wcp(world);
    if world_ptr.is_null() { er::set_error(er::ERR_NULL_POINTER, "world is null"); return -1; }
    let filter_desc = query_filter_args!(flags, memberships, filter, use_groups, exclude_collider, use_exclude_collider, exclude_rigid_body, use_exclude_rigid_body);
    let hit = qu::query_cast_ray_out(world_ptr, v3(ox, oy, oz), v3(dx, dy, dz), max_toi, jb(solid), filter_desc, pm::<RayHit>(out_hit));
    handle_or_fail(hit as u64)
});

jni!(long queryProjectPointOut(long world, double x, double y, double z, double max_dist, int solid, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_collider, long out_projection) {
    let world_ptr = wcp(world);
    if world_ptr.is_null() { er::set_error(er::ERR_NULL_POINTER, "world is null"); return -1; }
    let filter_desc = query_filter_args!(flags, memberships, filter, use_groups, exclude_collider, use_exclude_collider, exclude_rigid_body, use_exclude_rigid_body);
    let collider = qu::query_project_point_out(world_ptr, v3(x, y, z), max_dist, jb(solid), filter_desc, pm::<CRaw>(out_collider), pm::<PointProjection>(out_projection));
    handle_or_fail(collider as u64)
});

jni!(long queryCastShapeOut(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz, double qi, double qj, double qk, double qw, double vx, double vy, double vz, double max_toi, double target_distance, int stop_at_penetration, int compute_impact_geometry_on_penetration, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_hit) {
    let hit = qu::query_cast_shape_out(wcp(world), sd(shape_type, a, b, c, d), v3(tx,ty,tz), qt(qi,qj,qk,qw), v3(vx,vy,vz), ShapeCastOptionsDesc { max_time_of_impact: max_toi, target_distance, stop_at_penetration: jb(stop_at_penetration), compute_impact_geometry_on_penetration: jb(compute_impact_geometry_on_penetration) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<ShapeCastHit>(out_hit));
    handle_or_fail(hit as u64)
});

jni!(int queryIntersectPointCount(long world, double x, double y, double z, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    qu::query_intersect_point_count(wcp(world), v3(x, y, z), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(int queryIntersectAabbCount(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    qu::query_intersect_aabb_count(wcp(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(int queryIntersectObb(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    qu::query_intersect_obb(wcp(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectSphere(long world, double cx, double cy, double cz, double radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    qu::query_intersect_sphere(wcp(world), Sphere { center: v3(cx,cy,cz), radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});

// Phase 5g: fill in JNI for the query_intersect family (sphere_all / *_count / *_count_all / *_counts / aabb / obb / rigid_bodies)
jni!(int queryIntersectSphereAll(long world, double cx, double cy, double cz, double radius, long out_handles, int capacity) {
    qu::query_intersect_sphere_all(wcp(world), Sphere { center: v3(cx,cy,cz), radius }, pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectSphereCount(long world, double cx, double cy, double cz, double radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    qu::query_intersect_sphere_count(wcp(world), Sphere { center: v3(cx,cy,cz), radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(int queryIntersectSphereCountAll(long world, double cx, double cy, double cz, double radius) {
    qu::query_intersect_sphere_count_all(wcp(world), Sphere { center: v3(cx,cy,cz), radius }) as jint
});

jni!(int queryIntersectSphereCounts(long world, long spheres, int queryCount, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_counts, int capacity) {
    qu::query_intersect_sphere_counts(wcp(world), p::<Sphere>(spheres), checked_u32_from_jint(queryCount), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<u32>(out_counts), checked_u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectAabb(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    qu::query_intersect_aabb(wcp(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectAabbCountAll(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z) {
    qu::query_intersect_aabb_count_all(wcp(world), aa(min_x,min_y,min_z,max_x,max_y,max_z)) as jint
});

jni!(int queryIntersectAabbCounts(long world, long aabbs, int queryCount, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_counts, int capacity) {
    qu::query_intersect_aabb_counts(wcp(world), p::<AabbDesc>(aabbs), checked_u32_from_jint(queryCount), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<u32>(out_counts), checked_u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectAabbRigidBodyCountAll(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z) {
    qu::query_intersect_aabb_rigid_body_count_all(wcp(world), aa(min_x,min_y,min_z,max_x,max_y,max_z)) as jint
});

jni!(int queryIntersectAabbRigidBodiesAll(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, long out_handles, int capacity) {
    qu::query_intersect_aabb_rigid_bodies_all(wcp(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), pm::<RRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectObbCount(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    qu::query_intersect_obb_count(wcp(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(int queryIntersectObbCountAll(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw) {
    qu::query_intersect_obb_count_all(wcp(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }) as jint
});

jni!(int queryIntersectObbCounts(long world, long obbs, int queryCount, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_counts, int capacity) {
    qu::query_intersect_obb_counts(wcp(world), p::<Obb>(obbs), checked_u32_from_jint(queryCount), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<u32>(out_counts), checked_u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectObbAll(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, long out_handles, int capacity) {
    qu::query_intersect_obb_all(wcp(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }, pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});

jni!(long queryCastShape(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz, double qi, double qj, double qk, double qw, double vx, double vy, double vz, double max_toi, double target_distance, int stop_at_penetration, int compute_impact_geometry_on_penetration, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_hit) {
    let hit = qu::query_cast_shape(
        wcp(world),
        sd(shape_type, a, b, c, d),
        v3(tx,ty,tz),
        qt(qi,qj,qk,qw),
        v3(vx,vy,vz),
        ShapeCastOptionsDesc { max_time_of_impact: max_toi, target_distance, stop_at_penetration: jb(stop_at_penetration), compute_impact_geometry_on_penetration: jb(compute_impact_geometry_on_penetration) },
        query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body),
    );
    if let Some(out) = unsafe { pm::<ShapeCastHit>(out_hit).as_mut() } { *out = hit; }
    handle_or_fail(hit.collider as u64)
});
