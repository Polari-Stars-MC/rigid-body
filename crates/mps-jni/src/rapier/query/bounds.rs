//! `rapier` / `query` / `bounds`: 24 JNI entries.
//!
//! Purpose: spatial and numeric questions: casts, intersections, projections, evaluations.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// Phase 5i: complete JNI for the bounds/neural geometry intersection family (capsule/ssv/ellipsoid/prism/cylinder/spherical_shell/neural_bounds)
// Capsule
jni!(int queryIntersectCapsuleCount(long world, double ax, double ay, double az, double bx, double by, double bz, double radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    bo::query_intersect_capsule_count(wcp(world), Capsule { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(int queryIntersectCapsuleCountAll(long world, double ax, double ay, double az, double bx, double by, double bz, double radius) {
    bo::query_intersect_capsule_count_all(wcp(world), Capsule { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }) as jint
});

jni!(int queryIntersectCapsule(long world, double ax, double ay, double az, double bx, double by, double bz, double radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    bo::query_intersect_capsule(wcp(world), Capsule { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectCapsuleAll(long world, double ax, double ay, double az, double bx, double by, double bz, double radius, long out_handles, int capacity) {
    bo::query_intersect_capsule_all(wcp(world), Capsule { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }, pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});

// Ssv
jni!(int queryIntersectSsvCount(long world, double ax, double ay, double az, double bx, double by, double bz, double radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    bo::query_intersect_ssv_count(wcp(world), Ssv { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(int queryIntersectSsvCountAll(long world, double ax, double ay, double az, double bx, double by, double bz, double radius) {
    bo::query_intersect_ssv_count_all(wcp(world), Ssv { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }) as jint
});

jni!(int queryIntersectSsv(long world, double ax, double ay, double az, double bx, double by, double bz, double radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    bo::query_intersect_ssv(wcp(world), Ssv { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectSsvAll(long world, double ax, double ay, double az, double bx, double by, double bz, double radius, long out_handles, int capacity) {
    bo::query_intersect_ssv_all(wcp(world), Ssv { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }, pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});

// Ellipsoid
jni!(int queryIntersectEllipsoidCount(long world, double cx, double cy, double cz, double rx, double ry, double rz, double qi, double qj, double qk, double qw, int segments, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    bo::query_intersect_ellipsoid_count(wcp(world), Ellipsoid { center: v3(cx,cy,cz), radii: v3(rx,ry,rz), rotation: qt(qi,qj,qk,qw), segments: checked_u32_from_jint(segments) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(int queryIntersectEllipsoidCountAll(long world, double cx, double cy, double cz, double rx, double ry, double rz, double qi, double qj, double qk, double qw, int segments) {
    bo::query_intersect_ellipsoid_count_all(wcp(world), Ellipsoid { center: v3(cx,cy,cz), radii: v3(rx,ry,rz), rotation: qt(qi,qj,qk,qw), segments: checked_u32_from_jint(segments) }) as jint
});

jni!(int queryIntersectEllipsoid(long world, double cx, double cy, double cz, double rx, double ry, double rz, double qi, double qj, double qk, double qw, int segments, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    bo::query_intersect_ellipsoid(wcp(world), Ellipsoid { center: v3(cx,cy,cz), radii: v3(rx,ry,rz), rotation: qt(qi,qj,qk,qw), segments: checked_u32_from_jint(segments) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectEllipsoidAll(long world, double cx, double cy, double cz, double rx, double ry, double rz, double qi, double qj, double qk, double qw, int segments, long out_handles, int capacity) {
    bo::query_intersect_ellipsoid_all(wcp(world), Ellipsoid { center: v3(cx,cy,cz), radii: v3(rx,ry,rz), rotation: qt(qi,qj,qk,qw), segments: checked_u32_from_jint(segments) }, pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});

// Prism
jni!(int queryIntersectPrismCount(long world, double cx, double cy, double cz, double radius, double half_height, int sides, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    bo::query_intersect_prism_count(wcp(world), Prism { center: v3(cx,cy,cz), radius, half_height, sides: checked_u32_from_jint(sides), rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(int queryIntersectPrismCountAll(long world, double cx, double cy, double cz, double radius, double half_height, int sides, double qi, double qj, double qk, double qw) {
    bo::query_intersect_prism_count_all(wcp(world), Prism { center: v3(cx,cy,cz), radius, half_height, sides: checked_u32_from_jint(sides), rotation: qt(qi,qj,qk,qw) }) as jint
});

jni!(int queryIntersectPrism(long world, double cx, double cy, double cz, double radius, double half_height, int sides, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    bo::query_intersect_prism(wcp(world), Prism { center: v3(cx,cy,cz), radius, half_height, sides: checked_u32_from_jint(sides), rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectPrismAll(long world, double cx, double cy, double cz, double radius, double half_height, int sides, double qi, double qj, double qk, double qw, long out_handles, int capacity) {
    bo::query_intersect_prism_all(wcp(world), Prism { center: v3(cx,cy,cz), radius, half_height, sides: checked_u32_from_jint(sides), rotation: qt(qi,qj,qk,qw) }, pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});

// Cylinder
jni!(int queryIntersectCylinderCount(long world, double cx, double cy, double cz, double radius, double half_height, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    bo::query_intersect_cylinder_count(wcp(world), Cylinder { center: v3(cx,cy,cz), radius, half_height, rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(int queryIntersectCylinderCountAll(long world, double cx, double cy, double cz, double radius, double half_height, double qi, double qj, double qk, double qw) {
    bo::query_intersect_cylinder_count_all(wcp(world), Cylinder { center: v3(cx,cy,cz), radius, half_height, rotation: qt(qi,qj,qk,qw) }) as jint
});

jni!(int queryIntersectCylinder(long world, double cx, double cy, double cz, double radius, double half_height, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    bo::query_intersect_cylinder(wcp(world), Cylinder { center: v3(cx,cy,cz), radius, half_height, rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectCylinderAll(long world, double cx, double cy, double cz, double radius, double half_height, double qi, double qj, double qk, double qw, long out_handles, int capacity) {
    bo::query_intersect_cylinder_all(wcp(world), Cylinder { center: v3(cx,cy,cz), radius, half_height, rotation: qt(qi,qj,qk,qw) }, pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});

// SphericalShell
jni!(int queryIntersectSphericalShellCount(long world, double cx, double cy, double cz, double inner_radius, double outer_radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    bo::query_intersect_spherical_shell_count(wcp(world), SphericalShell { center: v3(cx,cy,cz), inner_radius, outer_radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(int queryIntersectSphericalShellCountAll(long world, double cx, double cy, double cz, double inner_radius, double outer_radius) {
    bo::query_intersect_spherical_shell_count_all(wcp(world), SphericalShell { center: v3(cx,cy,cz), inner_radius, outer_radius }) as jint
});

jni!(int queryIntersectSphericalShell(long world, double cx, double cy, double cz, double inner_radius, double outer_radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    bo::query_intersect_spherical_shell(wcp(world), SphericalShell { center: v3(cx,cy,cz), inner_radius, outer_radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectSphericalShellAll(long world, double cx, double cy, double cz, double inner_radius, double outer_radius, long out_handles, int capacity) {
    bo::query_intersect_spherical_shell_all(wcp(world), SphericalShell { center: v3(cx,cy,cz), inner_radius, outer_radius }, pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});
