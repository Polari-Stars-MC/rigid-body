use rapier3d::math::{Pose, Rotation, Vector};
use rapier3d::parry::query::ShapeCastOptions;
use rapier3d::parry::shape::SharedShape;
use rapier3d::prelude::{
    ActiveEvents, ActiveHooks, ColliderHandle, Group,
    ImpulseJointHandle as RapierImpulseJointHandle, InteractionGroups, InteractionTestMode,
    JointAxis, QueryFilter, QueryFilterFlags, RigidBodyHandle,
};

use super::types::{
    BodyStatus, ColliderHandleRaw, ImpulseJointHandleRaw, InteractionGroupsDesc, JointAxisDesc,
    JointTypeDesc, NeuralActivation, Quat, QueryFilterDesc, RigidBodyHandleRaw,
    ShapeCastOptionsDesc, ShapeDesc, ShapeType, Vec3, VoxelColliderMode,
};
use crate::rapier::forces::ForceLawType;

pub(crate) const MAX_OUTPUT_CAPACITY: u32 = 1_000_000;
pub(crate) const MAX_TREE_ENTRIES: usize = 1_000_000;

/// # Safety
/// `ptr` must point to `len` initialized, properly aligned values for the duration of the borrow.
pub(crate) unsafe fn checked_input_slice<'a, T>(ptr: *const T, len: usize) -> Option<&'a [T]> {
    if len == 0 {
        return Some(&[]);
    }
    let bytes = len.checked_mul(std::mem::size_of::<T>())?;
    if ptr.is_null()
        || !ptr.is_aligned()
        || bytes > isize::MAX as usize
        || (ptr as usize).checked_add(bytes).is_none()
    {
        return None;
    }
    Some(unsafe { std::slice::from_raw_parts(ptr, len) })
}

/// # Safety
/// `ptr` must point to `len` writable, properly aligned values for the duration of the borrow.
pub(crate) unsafe fn checked_output_slice<'a, T>(ptr: *mut T, len: usize) -> Option<&'a mut [T]> {
    if len == 0 {
        return Some(&mut []);
    }
    let bytes = len.checked_mul(std::mem::size_of::<T>())?;
    if ptr.is_null()
        || !ptr.is_aligned()
        || bytes > isize::MAX as usize
        || (ptr as usize).checked_add(bytes).is_none()
    {
        return None;
    }
    Some(unsafe { std::slice::from_raw_parts_mut(ptr, len) })
}

const INVALID_HANDLE_RAW: u64 = u64::MAX;

fn pack_handle_parts(id: u32, generation: u32) -> u64 {
    (((generation as u64) << 32) | (id as u64)).wrapping_add(1)
}

fn unpack_handle_parts(handle: u64) -> (u32, u32) {
    let raw = handle.checked_sub(1).unwrap_or(INVALID_HANDLE_RAW);
    ((raw & 0xffff_ffff) as u32, (raw >> 32) as u32)
}

pub fn vec3_to_rapier(value: Vec3) -> Vector {
    Vector::new(value.x, value.y, value.z)
}

pub(crate) fn vec3_finite(value: Vec3) -> bool {
    value.x.is_finite() && value.y.is_finite() && value.z.is_finite()
}

pub(crate) fn vec3_from_rapier(value: Vector) -> Vec3 {
    Vec3 {
        x: value.x,
        y: value.y,
        z: value.z,
    }
}

/// Returns true when `value` is finite and > 0.
#[inline]
pub(crate) fn finite_positive(value: f64) -> bool {
    value.is_finite() && value > 0.0
}

pub(crate) fn quat_to_rapier(value: Quat) -> Rotation {
    Rotation::from_xyzw(value.i, value.j, value.k, value.w)
}

pub(crate) fn quat_finite(value: Quat) -> bool {
    value.i.is_finite() && value.j.is_finite() && value.k.is_finite() && value.w.is_finite()
}

pub(crate) fn quat_from_rapier(value: Rotation) -> Quat {
    Quat {
        i: value.x,
        j: value.y,
        k: value.z,
        w: value.w,
    }
}

pub(crate) fn isometry_from_parts(translation: Vec3, rotation: Quat) -> Pose {
    Pose::from_parts(vec3_to_rapier(translation), quat_to_rapier(rotation))
}

pub fn pack_rigid_body_handle(handle: RigidBodyHandle) -> RigidBodyHandleRaw {
    let (id, generation) = handle.into_raw_parts();
    pack_handle_parts(id, generation)
}

pub fn unpack_rigid_body_handle(handle: RigidBodyHandleRaw) -> RigidBodyHandle {
    let (id, generation) = unpack_handle_parts(handle);
    RigidBodyHandle::from_raw_parts(id, generation)
}

pub fn pack_collider_handle(handle: ColliderHandle) -> ColliderHandleRaw {
    let (id, generation) = handle.into_raw_parts();
    pack_handle_parts(id, generation)
}

pub fn unpack_collider_handle(handle: ColliderHandleRaw) -> ColliderHandle {
    let (id, generation) = unpack_handle_parts(handle);
    ColliderHandle::from_raw_parts(id, generation)
}

pub fn pack_impulse_joint_handle(handle: RapierImpulseJointHandle) -> ImpulseJointHandleRaw {
    let (id, generation) = handle.into_raw_parts();
    pack_handle_parts(id, generation)
}

pub fn unpack_impulse_joint_handle(handle: ImpulseJointHandleRaw) -> RapierImpulseJointHandle {
    let (id, generation) = unpack_handle_parts(handle);
    RapierImpulseJointHandle::from_raw_parts(id, generation)
}

/// Registry-checked [`unpack_impulse_joint_handle`].
///
/// A raw handle this world never minted maps to a handle the arena cannot hold,
/// so every existing `impulse_joints.get(..)` not-found path (with its own
/// `ERR_NOT_FOUND` message) fires unchanged and no call site needs new error
/// handling. Same known limit as [`live_body`].
#[inline]
pub fn unpack_live_impulse_joint(
    live: &std::collections::HashSet<ImpulseJointHandleRaw>,
    handle: ImpulseJointHandleRaw,
) -> RapierImpulseJointHandle {
    if live.contains(&handle) {
        return unpack_impulse_joint_handle(handle);
    }
    RapierImpulseJointHandle::from_raw_parts(u32::MAX, u32::MAX)
}

/// Resolve a raw rigid-body handle through the world's mint registry, then the arena.
///
/// The raw encoding is `((generation << 32) | id) + 1` and carries no world
/// identity, so the arena alone cannot tell "this world minted that handle"
/// from "an unrelated world minted a bit-equal handle". `live` is the set of
/// raw handles this world minted; a handle outside it is reported as not found
/// even when the arena happens to hold a body in that slot.
///
/// Known limit (by design, since the encoding is ABI-frozen): a twin world fed
/// the same bodies in the same order mints bit-identical handles, and those are
/// inside `live`, so they still resolve. Closing that hole needs a world id in
/// the handle, which is an ABI change.
#[inline]
pub fn live_body<'w>(
    bodies: &'w rapier3d::prelude::RigidBodySet,
    live: &std::collections::HashSet<RigidBodyHandleRaw>,
    handle: RigidBodyHandleRaw,
) -> Option<&'w rapier3d::prelude::RigidBody> {
    if !live.contains(&handle) {
        return None;
    }
    bodies.get(unpack_rigid_body_handle(handle))
}

/// Mutable counterpart of [`live_body`].
#[inline]
pub fn live_body_mut<'w>(
    bodies: &'w mut rapier3d::prelude::RigidBodySet,
    live: &std::collections::HashSet<RigidBodyHandleRaw>,
    handle: RigidBodyHandleRaw,
) -> Option<&'w mut rapier3d::prelude::RigidBody> {
    if !live.contains(&handle) {
        return None;
    }
    bodies.get_mut(unpack_rigid_body_handle(handle))
}

/// Resolve a raw collider handle through the world's mint registry, then the arena.
///
/// Same contract and same known limit as [`live_body`]. Colliders minted by the C
/// ABI (`world_insert_collider`) are tracked explicitly; colliders created through
/// rapier's `insert_with_parent` (vehicle chassis, character body, servo body,
/// articulation links, soft-body / fluid / granular proxies, sensor zones) are
/// reached only through a body handle the caller already holds, so they are
/// tracked through their parent body instead of a second registry.
#[inline]
pub fn live_collider<'w>(
    colliders: &'w rapier3d::prelude::ColliderSet,
    live: &std::collections::HashSet<ColliderHandleRaw>,
    handle: ColliderHandleRaw,
) -> Option<&'w rapier3d::prelude::Collider> {
    let collider = colliders.get(unpack_collider_handle(handle))?;
    if live.contains(&handle) || collider.parent().is_some() {
        return Some(collider);
    }
    None
}

/// Mutable counterpart of [`live_collider`].
#[inline]
pub fn live_collider_mut<'w>(
    colliders: &'w mut rapier3d::prelude::ColliderSet,
    live: &std::collections::HashSet<ColliderHandleRaw>,
    handle: ColliderHandleRaw,
) -> Option<&'w mut rapier3d::prelude::Collider> {
    let collider = colliders.get_mut(unpack_collider_handle(handle))?;
    if live.contains(&handle) || collider.parent().is_some() {
        return Some(collider);
    }
    None
}

pub(crate) fn body_status_to_rapier(status: BodyStatus) -> rapier3d::prelude::RigidBodyType {
    match status {
        BodyStatus::Dynamic => rapier3d::prelude::RigidBodyType::Dynamic,
        BodyStatus::Fixed => rapier3d::prelude::RigidBodyType::Fixed,
        BodyStatus::KinematicPositionBased => {
            rapier3d::prelude::RigidBodyType::KinematicPositionBased
        }
        BodyStatus::KinematicVelocityBased => {
            rapier3d::prelude::RigidBodyType::KinematicVelocityBased
        }
    }
}

pub(crate) fn body_status_from_raw(value: u32) -> BodyStatus {
    match value {
        0 => BodyStatus::Dynamic,
        1 => BodyStatus::Fixed,
        2 => BodyStatus::KinematicPositionBased,
        3 => BodyStatus::KinematicVelocityBased,
        _ => BodyStatus::Fixed,
    }
}

pub(crate) fn body_status_from_rapier(status: rapier3d::prelude::RigidBodyType) -> BodyStatus {
    match status {
        rapier3d::prelude::RigidBodyType::Dynamic => BodyStatus::Dynamic,
        rapier3d::prelude::RigidBodyType::Fixed => BodyStatus::Fixed,
        rapier3d::prelude::RigidBodyType::KinematicPositionBased => {
            BodyStatus::KinematicPositionBased
        }
        rapier3d::prelude::RigidBodyType::KinematicVelocityBased => {
            BodyStatus::KinematicVelocityBased
        }
        // Upstream v0.36: rigid proxies of soft bodies, counted as dynamic by
        // `is_dynamic`. This project never creates them (its own soft bodies use
        // plain dynamic proxies), so this arm is unreachable in practice.
        rapier3d::prelude::RigidBodyType::SoftFrame => BodyStatus::Dynamic,
    }
}

pub(crate) fn body_status_to_raw(status: BodyStatus) -> u32 {
    status as u32
}

pub(crate) fn shape_type_from_raw(value: u32) -> ShapeType {
    match value {
        1 => ShapeType::Cuboid,
        2 => ShapeType::CapsuleY,
        3 => ShapeType::CapsuleX,
        4 => ShapeType::CapsuleZ,
        5 => ShapeType::Cylinder,
        6 => ShapeType::RoundCylinder,
        7 => ShapeType::Cone,
        8 => ShapeType::RoundCone,
        9 => ShapeType::RoundCuboid,
        _ => ShapeType::Ball,
    }
}

pub(crate) fn shape_from_desc(desc: ShapeDesc) -> SharedShape {
    match shape_type_from_raw(desc.shape_type) {
        ShapeType::Ball => SharedShape::ball(desc.a),
        ShapeType::Cuboid => SharedShape::cuboid(desc.a, desc.b, desc.c),
        ShapeType::CapsuleY => SharedShape::capsule_y(desc.a, desc.b),
        ShapeType::CapsuleX => SharedShape::capsule_x(desc.a, desc.b),
        ShapeType::CapsuleZ => SharedShape::capsule_z(desc.a, desc.b),
        ShapeType::Cylinder => SharedShape::cylinder(desc.a, desc.b),
        ShapeType::RoundCylinder => SharedShape::round_cylinder(desc.a, desc.b, desc.c),
        ShapeType::Cone => SharedShape::cone(desc.a, desc.b),
        ShapeType::RoundCone => SharedShape::round_cone(desc.a, desc.b, desc.c),
        ShapeType::RoundCuboid => SharedShape::round_cuboid(desc.a, desc.b, desc.c, desc.d),
    }
}

pub(crate) fn shape_desc_valid(desc: ShapeDesc) -> bool {
    if !desc.a.is_finite() || !desc.b.is_finite() || !desc.c.is_finite() || !desc.d.is_finite() {
        return false;
    }

    match shape_type_from_raw(desc.shape_type) {
        ShapeType::Ball => desc.a > 0.0,
        ShapeType::Cuboid => desc.a > 0.0 && desc.b > 0.0 && desc.c > 0.0,
        ShapeType::CapsuleY | ShapeType::CapsuleX | ShapeType::CapsuleZ => {
            desc.a > 0.0 && desc.b > 0.0
        }
        ShapeType::Cylinder | ShapeType::Cone => desc.a > 0.0 && desc.b > 0.0,
        ShapeType::RoundCylinder | ShapeType::RoundCone => {
            desc.a > 0.0 && desc.b > 0.0 && desc.c >= 0.0
        }
        ShapeType::RoundCuboid => desc.a > 0.0 && desc.b > 0.0 && desc.c > 0.0 && desc.d >= 0.0,
    }
}

pub(crate) fn voxel_collider_mode_from_raw(value: u32) -> VoxelColliderMode {
    match value {
        1 => VoxelColliderMode::Cuboids,
        2 => VoxelColliderMode::GreedyCuboids,
        3 => VoxelColliderMode::SurfaceMesh,
        _ => VoxelColliderMode::Auto,
    }
}

pub(crate) fn neural_activation_from_raw(value: u32) -> NeuralActivation {
    match value {
        1 => NeuralActivation::Tanh,
        2 => NeuralActivation::Sin,
        3 => NeuralActivation::Linear,
        _ => NeuralActivation::Relu,
    }
}

pub(crate) fn kdop_preset_from_raw(value: u32) -> rapier3d::geometry::KdopPreset {
    use rapier3d::geometry::KdopPreset::*;
    match value {
        14 => K14,
        18 => K18,
        26 => K26,
        _ => K6,
    }
}

pub(crate) fn joint_type_from_raw(value: u32) -> JointTypeDesc {
    match value {
        1 => JointTypeDesc::Revolute,
        2 => JointTypeDesc::Prismatic,
        3 => JointTypeDesc::Rope,
        4 => JointTypeDesc::Spring,
        5 => JointTypeDesc::Spherical,
        6 => JointTypeDesc::Wheel,
        _ => JointTypeDesc::Fixed,
    }
}

pub(crate) fn interaction_groups_to_rapier(groups: InteractionGroupsDesc) -> InteractionGroups {
    InteractionGroups::new(
        Group::from_bits_truncate(groups.memberships),
        Group::from_bits_truncate(groups.filter),
        InteractionTestMode::And,
    )
}

pub(crate) fn active_events_from_bits(bits: u32) -> ActiveEvents {
    ActiveEvents::from_bits_truncate(bits)
}

pub(crate) fn active_hooks_from_bits(bits: u32) -> ActiveHooks {
    ActiveHooks::from_bits_truncate(bits)
}

pub(crate) fn query_filter_from_desc(desc: QueryFilterDesc) -> QueryFilter<'static> {
    let mut filter = QueryFilter::from(QueryFilterFlags::from_bits_truncate(desc.flags));

    if desc.use_groups.0 != 0 {
        filter = filter.groups(interaction_groups_to_rapier(desc.groups));
    }
    if desc.use_exclude_collider.0 != 0 {
        filter = filter.exclude_collider(unpack_collider_handle(desc.exclude_collider));
    }
    if desc.use_exclude_rigid_body.0 != 0 {
        filter = filter.exclude_rigid_body(unpack_rigid_body_handle(desc.exclude_rigid_body));
    }

    filter
}

pub(crate) fn shape_cast_options_to_rapier(options: ShapeCastOptionsDesc) -> ShapeCastOptions {
    ShapeCastOptions {
        max_time_of_impact: options.max_time_of_impact,
        target_distance: options.target_distance,
        stop_at_penetration: options.stop_at_penetration.0 != 0,
        compute_impact_geometry_on_penetration: options.compute_impact_geometry_on_penetration.0
            != 0,
    }
}

pub(crate) fn joint_axis_to_rapier(axis: JointAxisDesc) -> JointAxis {
    match axis {
        JointAxisDesc::LinX => JointAxis::LinX,
        JointAxisDesc::LinY => JointAxis::LinY,
        JointAxisDesc::LinZ => JointAxis::LinZ,
        JointAxisDesc::AngX => JointAxis::AngX,
        JointAxisDesc::AngY => JointAxis::AngY,
        JointAxisDesc::AngZ => JointAxis::AngZ,
    }
}

pub(crate) fn joint_axis_from_raw(value: u32) -> JointAxisDesc {
    match value {
        1 => JointAxisDesc::LinY,
        2 => JointAxisDesc::LinZ,
        3 => JointAxisDesc::AngX,
        4 => JointAxisDesc::AngY,
        5 => JointAxisDesc::AngZ,
        _ => JointAxisDesc::LinX,
    }
}

// ---------------------------------------------------------------------------
// ForceLawType tag mapping — single source of truth for both directions
// ---------------------------------------------------------------------------

/// Canonical `ForceLawType` ↔ u32 tag table.  The tags match cbindgen's C enum
/// generation (0 = WorldGravity, 1 = UserForce, ...) and back both
/// `force_law_type_from_u32` and `force_law_type_tag`.
const FORCE_LAW_TYPE_TAGS: &[(ForceLawType, u32)] = &[
    (ForceLawType::WorldGravity, 0),
    (ForceLawType::UserForce, 1),
    (ForceLawType::NewtonianGravity, 2),
    (ForceLawType::CoulombFriction, 3),
    (ForceLawType::AirDrag, 4),
    (ForceLawType::Buoyancy, 5),
    (ForceLawType::Electromagnetic, 6),
    (ForceLawType::ElasticSpring, 7),
    (ForceLawType::PointGravity, 8),
    (ForceLawType::AerodynamicSurface, 9),
    (ForceLawType::AerodynamicVoxel, 10),
    (ForceLawType::FluidAABB, 11),
    (ForceLawType::MolecularLennardJones, 12),
    (ForceLawType::MolecularCoulomb, 13),
    // Tags 14–25 retired (space/trajectory/terrain variants removed after
    // `mps-cosmos` took over celestial/n-body/drag). ControlPID keeps 23.
    (ForceLawType::ControlPID, 23),
    // PHYSICS_EXPANSION_PLAN C1 variants occupy 27–29 (26 reserved for Custom).
    (ForceLawType::SolarWindPressure, 27),
    (ForceLawType::DynamicalFriction, 28),
    (ForceLawType::MonDGravity, 29),
    // C2–C4 variants occupy 30–33, matching `force_law_type_idx` in forces.rs.
    (ForceLawType::EddingtonRadiationPressure, 30),
    (ForceLawType::XrayIrradiation, 31),
    (ForceLawType::PulsarMagneticDipole, 32),
    (ForceLawType::JeansEscape, 33),
];

/// Convert a u32 tag to `ForceLawType`.  Returns `None` for out-of-range tags.
pub(crate) fn force_law_type_from_u32(tag: u32) -> Option<ForceLawType> {
    FORCE_LAW_TYPE_TAGS
        .iter()
        .find_map(|(ft, t)| (*t == tag).then_some(*ft))
}

/// Map a `ForceLawType` to its compact u32 tag (arena force report section).
/// `Custom` laws report 0xFF; variants outside the table report 0xFE.
pub(crate) fn force_law_type_tag(ft: ForceLawType) -> u32 {
    match ft {
        ForceLawType::Custom(_) => 0xFF,
        _ => FORCE_LAW_TYPE_TAGS
            .iter()
            .find(|(f, _)| *f == ft)
            .map_or(0xFE, |(_, t)| *t),
    }
}
