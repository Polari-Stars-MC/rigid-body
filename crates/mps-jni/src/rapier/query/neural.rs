//! `rapier` / `query` / `neural`: 4 JNI entries.
//!
//! Purpose: spatial and numeric questions: casts, intersections, projections, evaluations.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// NeuralBounds
jni!(int queryIntersectNeuralBoundsCount(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int sample_resolution, int hidden_width, int hidden_layers, int activation, double output_scale, double padding, long weights, int weight_count, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    neu::query_intersect_neural_bounds_count(wcp(world), NeuralBoundsDesc { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw), sample_resolution: checked_u32_from_jint(sample_resolution), hidden_width: checked_u32_from_jint(hidden_width), hidden_layers: checked_u32_from_jint(hidden_layers), activation: neural_activation(activation), output_scale, padding }, p::<f64>(weights), checked_u32_from_jint(weight_count), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(int queryIntersectNeuralBoundsCountAll(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int sample_resolution, int hidden_width, int hidden_layers, int activation, double output_scale, double padding, long weights, int weight_count) {
    neu::query_intersect_neural_bounds_count_all(wcp(world), NeuralBoundsDesc { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw), sample_resolution: checked_u32_from_jint(sample_resolution), hidden_width: checked_u32_from_jint(hidden_width), hidden_layers: checked_u32_from_jint(hidden_layers), activation: neural_activation(activation), output_scale, padding }, p::<f64>(weights), checked_u32_from_jint(weight_count)) as jint
});

jni!(int queryIntersectNeuralBounds(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int sample_resolution, int hidden_width, int hidden_layers, int activation, double output_scale, double padding, long weights, int weight_count, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    neu::query_intersect_neural_bounds(wcp(world), NeuralBoundsDesc { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw), sample_resolution: checked_u32_from_jint(sample_resolution), hidden_width: checked_u32_from_jint(hidden_width), hidden_layers: checked_u32_from_jint(hidden_layers), activation: neural_activation(activation), output_scale, padding }, p::<f64>(weights), checked_u32_from_jint(weight_count), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectNeuralBoundsAll(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int sample_resolution, int hidden_width, int hidden_layers, int activation, double output_scale, double padding, long weights, int weight_count, long out_handles, int capacity) {
    neu::query_intersect_neural_bounds_all(wcp(world), NeuralBoundsDesc { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw), sample_resolution: checked_u32_from_jint(sample_resolution), hidden_width: checked_u32_from_jint(hidden_width), hidden_layers: checked_u32_from_jint(hidden_layers), activation: neural_activation(activation), output_scale, padding }, p::<f64>(weights), checked_u32_from_jint(weight_count), pm::<CRaw>(out_handles), checked_u32_from_jint(capacity)) as jint
});
