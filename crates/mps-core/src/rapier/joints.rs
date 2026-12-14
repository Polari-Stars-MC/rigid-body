use crate::rapier::ffi::types::{world_mut, world_ref};

use rapier3d::prelude::{
    FixedJointBuilder, GenericJointBuilder, ImpulseJointHandle as RapierImpulseJointHandle,
    JointAxesMask, JointAxis, MotorModel, PrismaticJointBuilder, RevoluteJointBuilder,
    RopeJointBuilder, SphericalJointBuilder, SpringJointBuilder, Vector, WheelJointBuilder,
};

use crate::rapier::error::{
    ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, clear_error, ffi_guard, set_error,
};
use crate::rapier::ffi::{
    Bool, ImpulseJointHandleRaw, JointAxisDesc, JointBuilderHandle, JointTypeDesc,
    RigidBodyHandleRaw, Vec3, WorldHandle, joint_axis_or_error, joint_axis_rapier_or_error,
    joint_axis_to_rapier, joint_type_from_raw, pack_impulse_joint_handle,
    unpack_live_impulse_joint, unpack_rigid_body_handle, vec3_finite, vec3_to_rapier,
};
use crate::rapier::registry::{register_builder, take_builder};
use rapier3d::dynamics::MultibodyJointHandle as RapierMultibodyJointHandle;
use rapier3d::math::{Pose, Rotation};

const EPSILON: f64 = 1.0e-9;

fn valid_axis(axis: Vec3) -> bool {
    vec3_finite(axis) && (axis.x * axis.x + axis.y * axis.y + axis.z * axis.z) > EPSILON
}

pub(crate) enum JointBuilderKind {
    Fixed(FixedJointBuilder),
    Revolute(RevoluteJointBuilder),
    Prismatic(PrismaticJointBuilder),
    Rope(RopeJointBuilder),
    Spring(SpringJointBuilder),
    Spherical(SphericalJointBuilder),
    Wheel(WheelJointBuilder),
}

pub struct GenericJointBuilderHandle {
    inner: GenericJointBuilder,
}

impl JointBuilderKind {
    fn set_contacts_enabled(&mut self, enabled: bool) {
        *self = match std::mem::replace(self, JointBuilderKind::Fixed(FixedJointBuilder::new())) {
            JointBuilderKind::Fixed(builder) => {
                JointBuilderKind::Fixed(builder.contacts_enabled(enabled))
            }
            JointBuilderKind::Revolute(builder) => {
                JointBuilderKind::Revolute(builder.contacts_enabled(enabled))
            }
            JointBuilderKind::Prismatic(builder) => {
                JointBuilderKind::Prismatic(builder.contacts_enabled(enabled))
            }
            JointBuilderKind::Rope(builder) => {
                JointBuilderKind::Rope(builder.contacts_enabled(enabled))
            }
            JointBuilderKind::Spring(builder) => {
                JointBuilderKind::Spring(builder.contacts_enabled(enabled))
            }
            JointBuilderKind::Spherical(builder) => {
                JointBuilderKind::Spherical(builder.contacts_enabled(enabled))
            }
            JointBuilderKind::Wheel(builder) => {
                JointBuilderKind::Wheel(builder.contacts_enabled(enabled))
            }
        };
    }

    fn set_local_anchor1(&mut self, anchor: Vector) {
        *self = match std::mem::replace(self, JointBuilderKind::Fixed(FixedJointBuilder::new())) {
            JointBuilderKind::Fixed(builder) => {
                JointBuilderKind::Fixed(builder.local_anchor1(anchor))
            }
            JointBuilderKind::Revolute(builder) => {
                JointBuilderKind::Revolute(builder.local_anchor1(anchor))
            }
            JointBuilderKind::Prismatic(builder) => {
                JointBuilderKind::Prismatic(builder.local_anchor1(anchor))
            }
            JointBuilderKind::Rope(builder) => {
                JointBuilderKind::Rope(builder.local_anchor1(anchor))
            }
            JointBuilderKind::Spring(builder) => {
                JointBuilderKind::Spring(builder.local_anchor1(anchor))
            }
            JointBuilderKind::Spherical(builder) => {
                JointBuilderKind::Spherical(builder.local_anchor1(anchor))
            }
            JointBuilderKind::Wheel(builder) => {
                JointBuilderKind::Wheel(builder.local_anchor1(anchor))
            }
        };
    }

    fn set_local_anchor2(&mut self, anchor: Vector) {
        *self = match std::mem::replace(self, JointBuilderKind::Fixed(FixedJointBuilder::new())) {
            JointBuilderKind::Fixed(builder) => {
                JointBuilderKind::Fixed(builder.local_anchor2(anchor))
            }
            JointBuilderKind::Revolute(builder) => {
                JointBuilderKind::Revolute(builder.local_anchor2(anchor))
            }
            JointBuilderKind::Prismatic(builder) => {
                JointBuilderKind::Prismatic(builder.local_anchor2(anchor))
            }
            JointBuilderKind::Rope(builder) => {
                JointBuilderKind::Rope(builder.local_anchor2(anchor))
            }
            JointBuilderKind::Spring(builder) => {
                JointBuilderKind::Spring(builder.local_anchor2(anchor))
            }
            JointBuilderKind::Spherical(builder) => {
                JointBuilderKind::Spherical(builder.local_anchor2(anchor))
            }
            JointBuilderKind::Wheel(builder) => {
                JointBuilderKind::Wheel(builder.local_anchor2(anchor))
            }
        };
    }

    fn set_limits(&mut self, axis: JointAxisDesc, min: f64, max: f64) {
        *self = match std::mem::replace(self, JointBuilderKind::Fixed(FixedJointBuilder::new())) {
            JointBuilderKind::Fixed(builder) => JointBuilderKind::Fixed(builder),
            JointBuilderKind::Revolute(builder) => {
                JointBuilderKind::Revolute(builder.limits([min, max]))
            }
            JointBuilderKind::Prismatic(builder) => {
                JointBuilderKind::Prismatic(builder.limits([min, max]))
            }
            JointBuilderKind::Rope(builder) => JointBuilderKind::Rope(builder),
            JointBuilderKind::Spring(builder) => JointBuilderKind::Spring(builder),
            JointBuilderKind::Spherical(builder) => {
                JointBuilderKind::Spherical(builder.limits(joint_axis_to_rapier(axis), [min, max]))
            }
            JointBuilderKind::Wheel(builder) => JointBuilderKind::Wheel(builder),
        };
    }

    fn set_motor_velocity(&mut self, axis: JointAxisDesc, target_vel: f64, factor: f64) {
        *self = match std::mem::replace(self, JointBuilderKind::Fixed(FixedJointBuilder::new())) {
            JointBuilderKind::Fixed(builder) => JointBuilderKind::Fixed(builder),
            JointBuilderKind::Revolute(builder) => {
                JointBuilderKind::Revolute(builder.motor_velocity(target_vel, factor))
            }
            JointBuilderKind::Prismatic(builder) => {
                JointBuilderKind::Prismatic(builder.motor_velocity(target_vel, factor))
            }
            JointBuilderKind::Rope(builder) => {
                JointBuilderKind::Rope(builder.motor_velocity(target_vel, factor))
            }
            JointBuilderKind::Spring(builder) => JointBuilderKind::Spring(builder),
            JointBuilderKind::Spherical(builder) => JointBuilderKind::Spherical(
                builder.motor_velocity(joint_axis_to_rapier(axis), target_vel, factor),
            ),
            JointBuilderKind::Wheel(builder) => JointBuilderKind::Wheel(builder),
        };
    }

    fn set_motor_position(
        &mut self,
        axis: JointAxisDesc,
        target_pos: f64,
        stiffness: f64,
        damping: f64,
    ) {
        *self = match std::mem::replace(self, JointBuilderKind::Fixed(FixedJointBuilder::new())) {
            JointBuilderKind::Fixed(builder) => JointBuilderKind::Fixed(builder),
            JointBuilderKind::Revolute(builder) => {
                JointBuilderKind::Revolute(builder.motor_position(target_pos, stiffness, damping))
            }
            JointBuilderKind::Prismatic(builder) => {
                JointBuilderKind::Prismatic(builder.motor_position(target_pos, stiffness, damping))
            }
            JointBuilderKind::Rope(builder) => {
                JointBuilderKind::Rope(builder.motor_position(target_pos, stiffness, damping))
            }
            JointBuilderKind::Spring(builder) => JointBuilderKind::Spring(builder),
            JointBuilderKind::Spherical(builder) => JointBuilderKind::Spherical(
                builder.motor_position(joint_axis_to_rapier(axis), target_pos, stiffness, damping),
            ),
            JointBuilderKind::Wheel(builder) => JointBuilderKind::Wheel(builder),
        };
    }
}

/// Creates a joint builder of the given type and returns an owned pointer to it.
///
/// # Safety
///
/// No pointers are dereferenced. The returned pointer is owned by the caller and
/// must be released with `joint_builder_destroy` (or consumed by
/// `world_insert_impulse_joint`). Invalid parameters fail with
/// `ERR_INVALID_ARGUMENT` and return null.
#[unsafe(no_mangle)]
pub extern "C" fn joint_builder_create(
    joint_type: u32,
    axis_or_primary: Vec3,
    b: f64,
    c: f64,
) -> *mut JointBuilderHandle {
    ffi_guard(std::ptr::null_mut(), || {
        if !vec3_finite(axis_or_primary) || !b.is_finite() || !c.is_finite() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "joint builder parameters must be finite",
            );
            return std::ptr::null_mut();
        }
        let Some(joint_type) = joint_type_from_raw(joint_type) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                &format!("joint_type: unknown joint type {joint_type}"),
            );
            return std::ptr::null_mut();
        };
        let inner = match joint_type {
            JointTypeDesc::Fixed => JointBuilderKind::Fixed(FixedJointBuilder::new()),
            JointTypeDesc::Revolute => {
                if !valid_axis(axis_or_primary) {
                    set_error(ERR_INVALID_ARGUMENT, "revolute axis must be non-zero");
                    return std::ptr::null_mut();
                }
                JointBuilderKind::Revolute(RevoluteJointBuilder::new(vec3_to_rapier(
                    axis_or_primary,
                )))
            }
            JointTypeDesc::Prismatic => {
                if !valid_axis(axis_or_primary) {
                    set_error(ERR_INVALID_ARGUMENT, "prismatic axis must be non-zero");
                    return std::ptr::null_mut();
                }
                JointBuilderKind::Prismatic(PrismaticJointBuilder::new(vec3_to_rapier(
                    axis_or_primary,
                )))
            }
            JointTypeDesc::Rope => {
                if b < 0.0 {
                    set_error(ERR_INVALID_ARGUMENT, "rope length must be non-negative");
                    return std::ptr::null_mut();
                }
                JointBuilderKind::Rope(RopeJointBuilder::new(b))
            }
            JointTypeDesc::Spring => {
                if b < 0.0 || c < 0.0 {
                    set_error(
                        ERR_INVALID_ARGUMENT,
                        "spring stiffness and damping must be non-negative",
                    );
                    return std::ptr::null_mut();
                }
                JointBuilderKind::Spring(SpringJointBuilder::new(axis_or_primary.x, b, c))
            }
            JointTypeDesc::Spherical => JointBuilderKind::Spherical(SphericalJointBuilder::new()),
            JointTypeDesc::Wheel => {
                if b < 0.0 || c < 0.0 {
                    set_error(
                        ERR_INVALID_ARGUMENT,
                        "wheel suspension stiffness and damping must be non-negative",
                    );
                    return std::ptr::null_mut();
                }
                JointBuilderKind::Wheel(WheelJointBuilder::new(axis_or_primary.x, b, c))
            }
        };

        let builder = Box::into_raw(Box::new(JointBuilderHandle { inner }));
        // The registry entry is what makes a second insert/destroy detectable.
        register_builder(builder);
        builder
    })
}

/// # Safety
///
/// `builder` must be a pointer returned by `joint_builder_create` (or null, which is a
/// no-op). Ownership is transferred to Rust and the pointer must not be used after
/// this call. A builder that was already inserted or destroyed is rejected with
/// `ERR_INVALID_ARGUMENT` and left untouched.
#[unsafe(no_mangle)]
pub extern "C" fn joint_builder_destroy(builder: *mut JointBuilderHandle) {
    ffi_guard((), || {
        if builder.is_null() {
            return;
        }
        // Ownership transfer: an unregistered pointer was already consumed, so
        // freeing it again would corrupt the heap.
        if !take_builder(builder) {
            set_error(ERR_INVALID_ARGUMENT, "joint builder was already released");
            return;
        }

        unsafe {
            drop(Box::from_raw(builder));
        }
    })
}

/// # Safety
///
/// `builder` must be a valid pointer returned by `joint_builder_create` and must
/// remain alive for the duration of the call.
#[unsafe(no_mangle)]
pub extern "C" fn joint_builder_set_contacts_enabled(
    builder: *mut JointBuilderHandle,
    enabled: Bool,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "joint builder is null");
            return;
        };
        builder.inner.set_contacts_enabled(enabled.0 != 0);
    })
}

/// # Safety
///
/// `builder` must be a valid pointer returned by `joint_builder_create` and must
/// remain alive for the duration of the call.
#[unsafe(no_mangle)]
pub extern "C" fn joint_builder_set_local_anchor1(builder: *mut JointBuilderHandle, anchor: Vec3) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "joint builder is null");
            return;
        };
        if !vec3_finite(anchor) {
            set_error(ERR_INVALID_ARGUMENT, "anchor must be finite");
            return;
        }
        builder.inner.set_local_anchor1(vec3_to_rapier(anchor));
    })
}

/// # Safety
///
/// `builder` must be a valid pointer returned by `joint_builder_create` and must
/// remain alive for the duration of the call.
#[unsafe(no_mangle)]
pub extern "C" fn joint_builder_set_local_anchor2(builder: *mut JointBuilderHandle, anchor: Vec3) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "joint builder is null");
            return;
        };
        if !vec3_finite(anchor) {
            set_error(ERR_INVALID_ARGUMENT, "anchor must be finite");
            return;
        }
        builder.inner.set_local_anchor2(vec3_to_rapier(anchor));
    })
}

/// # Safety
///
/// `builder` must be a valid pointer returned by `joint_builder_create` and must
/// remain alive for the duration of the call.
#[unsafe(no_mangle)]
pub extern "C" fn joint_builder_set_limits(
    builder: *mut JointBuilderHandle,
    axis: u32,
    min: f64,
    max: f64,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "joint builder is null");
            return;
        };
        if !min.is_finite() || !max.is_finite() || min > max {
            set_error(
                ERR_INVALID_ARGUMENT,
                "limits must be finite with min <= max",
            );
            return;
        }
        let Some(axis) = joint_axis_or_error(axis, "axis") else {
            return;
        };
        builder.inner.set_limits(axis, min, max);
    })
}

/// # Safety
///
/// `builder` must be a valid pointer returned by `joint_builder_create` and must
/// remain alive for the duration of the call.
#[unsafe(no_mangle)]
pub extern "C" fn joint_builder_set_motor_velocity(
    builder: *mut JointBuilderHandle,
    axis: u32,
    target_vel: f64,
    factor: f64,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "joint builder is null");
            return;
        };
        if !target_vel.is_finite() || !factor.is_finite() || factor < 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "motor velocity and factor must be finite, factor non-negative",
            );
            return;
        }
        let Some(axis) = joint_axis_or_error(axis, "axis") else {
            return;
        };
        builder.inner.set_motor_velocity(axis, target_vel, factor);
    })
}

/// # Safety
///
/// `builder` must be a valid pointer returned by `joint_builder_create` and must
/// remain alive for the duration of the call.
#[unsafe(no_mangle)]
pub extern "C" fn joint_builder_set_motor_position(
    builder: *mut JointBuilderHandle,
    axis: u32,
    target_pos: f64,
    stiffness: f64,
    damping: f64,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "joint builder is null");
            return;
        };
        if !target_pos.is_finite()
            || !stiffness.is_finite()
            || !damping.is_finite()
            || stiffness < 0.0
            || damping < 0.0
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "motor position parameters must be finite, stiffness/damping non-negative",
            );
            return;
        }
        let Some(axis) = joint_axis_or_error(axis, "axis") else {
            return;
        };
        builder
            .inner
            .set_motor_position(axis, target_pos, stiffness, damping);
    })
}

pub(crate) fn build_and_insert(
    world: &mut WorldHandle,
    body1: RigidBodyHandleRaw,
    body2: RigidBodyHandleRaw,
    builder: JointBuilderKind,
    wake_up: bool,
) -> RapierImpulseJointHandle {
    let body1 = unpack_rigid_body_handle(body1);
    let body2 = unpack_rigid_body_handle(body2);
    let handle = match builder {
        JointBuilderKind::Fixed(builder) => {
            world
                .inner
                .impulse_joints
                .insert(body1, body2, builder.build(), wake_up)
        }
        JointBuilderKind::Revolute(builder) => {
            world
                .inner
                .impulse_joints
                .insert(body1, body2, builder.build(), wake_up)
        }
        JointBuilderKind::Prismatic(builder) => {
            world
                .inner
                .impulse_joints
                .insert(body1, body2, builder.build(), wake_up)
        }
        JointBuilderKind::Rope(builder) => {
            world
                .inner
                .impulse_joints
                .insert(body1, body2, builder.build(), wake_up)
        }
        JointBuilderKind::Spring(builder) => {
            world
                .inner
                .impulse_joints
                .insert(body1, body2, builder.build(), wake_up)
        }
        JointBuilderKind::Spherical(builder) => {
            world
                .inner
                .impulse_joints
                .insert(body1, body2, builder.build(), wake_up)
        }
        JointBuilderKind::Wheel(builder) => {
            world
                .inner
                .impulse_joints
                .insert(body1, body2, builder.build(), wake_up)
        }
    };
    // Registry insert: the raw encoding has no world identity, so every world
    // records the handles it minted and lookups consult that set.
    world
        .inner
        .live_joints
        .insert(pack_impulse_joint_handle(handle));
    handle
}

/// Insert `builder` between `body1` and `body2`, consuming the builder.
///
/// Borrow-taking implementation behind `world_insert_impulse_joint`, so an
/// in-crate caller that already holds the world gate (for example the anvilkit
/// constraint entry) can insert a joint without re-entering the FFI.
pub(crate) fn world_insert_impulse_joint_impl(
    world: &mut WorldHandle,
    body1: RigidBodyHandleRaw,
    body2: RigidBodyHandleRaw,
    builder: *mut JointBuilderHandle,
    wake_up: Bool,
) -> ImpulseJointHandleRaw {
    if builder.is_null() {
        set_error(ERR_NULL_POINTER, "joint builder is null");
        return 0;
    }
    // The insert consumes the builder: taking the registration here keeps a later
    // `joint_builder_destroy` from freeing the same allocation a second time.
    if !take_builder(builder) {
        set_error(ERR_INVALID_ARGUMENT, "joint builder was already released");
        return 0;
    }

    let builder = unsafe { Box::from_raw(builder) };
    let JointBuilderHandle { inner: joint } = *builder;
    pack_impulse_joint_handle(build_and_insert(world, body1, body2, joint, wake_up.0 != 0))
}

/// # Safety
///
/// `world` must be a valid world pointer. `builder` must be a pointer returned by
/// `joint_builder_create`; its ownership is consumed by this call even when the
/// insert itself fails (a null pointer is the only input left alone), so the
/// caller must not destroy it afterwards.
#[unsafe(no_mangle)]
pub extern "C" fn world_insert_impulse_joint(
    world: *mut WorldHandle,
    body1: RigidBodyHandleRaw,
    body2: RigidBodyHandleRaw,
    builder: *mut JointBuilderHandle,
    wake_up: Bool,
) -> ImpulseJointHandleRaw {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };

        world_insert_impulse_joint_impl(world, body1, body2, builder, wake_up)
    })
}

/// Remove an impulse joint from the world.
///
/// Borrow-taking implementation behind `world_remove_impulse_joint`, so an
/// in-crate caller that already holds the world gate can remove a joint without
/// re-entering the FFI.
pub(crate) fn world_remove_impulse_joint_impl(
    world: &mut WorldHandle,
    handle: ImpulseJointHandleRaw,
    wake_up: Bool,
) -> Bool {
    world
        .inner
        .impulse_joints
        .remove(
            unpack_live_impulse_joint(&world.inner.live_joints, handle),
            wake_up.0 != 0,
        )
        .is_some()
        .into()
}

/// # Safety
///
/// `world` must be a valid world pointer and must remain alive for the duration of
/// the call.
#[unsafe(no_mangle)]
pub extern "C" fn world_remove_impulse_joint(
    world: *mut WorldHandle,
    handle: ImpulseJointHandleRaw,
    wake_up: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };

        world_remove_impulse_joint_impl(world, handle, wake_up)
    })
}

/// Create a Rapier GenericJoint with `locked` as a JointAxesMask bitmask.
#[unsafe(no_mangle)]
pub extern "C" fn generic_joint_builder_create(locked: u64) -> *mut GenericJointBuilderHandle {
    ffi_guard(std::ptr::null_mut(), || {
        let mask = JointAxesMask::from_bits_truncate(locked as u8);
        let builder = Box::into_raw(Box::new(GenericJointBuilderHandle {
            inner: GenericJointBuilder::new(mask),
        }));
        register_builder(builder);
        builder
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn generic_joint_builder_destroy(builder: *mut GenericJointBuilderHandle) {
    ffi_guard((), || {
        if builder.is_null() {
            return;
        }
        if !take_builder(builder) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "generic joint builder was already released",
            );
            return;
        }

        unsafe {
            drop(Box::from_raw(builder));
        }
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn generic_joint_builder_set_contacts_enabled(
    builder: *mut GenericJointBuilderHandle,
    enabled: Bool,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "generic joint builder is null");
            return;
        };
        builder.inner = builder.inner.contacts_enabled(enabled.0 != 0);
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn generic_joint_builder_set_local_anchor1(
    builder: *mut GenericJointBuilderHandle,
    anchor: Vec3,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "generic joint builder is null");
            return;
        };
        if !vec3_finite(anchor) {
            set_error(ERR_INVALID_ARGUMENT, "anchor must be finite");
            return;
        }
        builder.inner = builder.inner.local_anchor1(vec3_to_rapier(anchor));
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn generic_joint_builder_set_local_anchor2(
    builder: *mut GenericJointBuilderHandle,
    anchor: Vec3,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "generic joint builder is null");
            return;
        };
        if !vec3_finite(anchor) {
            set_error(ERR_INVALID_ARGUMENT, "anchor must be finite");
            return;
        }
        builder.inner = builder.inner.local_anchor2(vec3_to_rapier(anchor));
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn generic_joint_builder_set_limits(
    builder: *mut GenericJointBuilderHandle,
    axis: u32,
    min: f64,
    max: f64,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "generic joint builder is null");
            return;
        };
        if !min.is_finite() || !max.is_finite() || min > max {
            set_error(
                ERR_INVALID_ARGUMENT,
                "limits must be finite with min <= max",
            );
            return;
        }
        let Some(rapier_axis) = joint_axis_rapier_or_error(axis, "axis") else {
            return;
        };
        builder.inner = builder.inner.limits(rapier_axis, [min, max]);
    })
}

/// ForceBased position motor with stiffness/damping, plus optional max force
/// (call `generic_joint_builder_set_motor_max_force` afterwards).
#[unsafe(no_mangle)]
pub extern "C" fn generic_joint_builder_set_motor_position(
    builder: *mut GenericJointBuilderHandle,
    axis: u32,
    target_pos: f64,
    stiffness: f64,
    damping: f64,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "generic joint builder is null");
            return;
        };
        if !target_pos.is_finite()
            || !stiffness.is_finite()
            || !damping.is_finite()
            || stiffness < 0.0
            || damping < 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid motor position parameters");
            return;
        }
        let Some(axis) = joint_axis_rapier_or_error(axis, "axis") else {
            return;
        };
        builder.inner = builder
            .inner
            .motor_position(axis, target_pos, stiffness, damping)
            .motor_model(axis, MotorModel::ForceBased);
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn generic_joint_builder_set_motor_max_force(
    builder: *mut GenericJointBuilderHandle,
    axis: u32,
    max_force: f64,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "generic joint builder is null");
            return;
        };
        if !max_force.is_finite() || max_force < 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "max force must be finite and non-negative",
            );
            return;
        }
        let Some(axis) = joint_axis_rapier_or_error(axis, "axis") else {
            return;
        };
        builder.inner = builder.inner.motor_max_force(axis, max_force);
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn world_insert_generic_joint(
    world: *mut WorldHandle,
    body1: RigidBodyHandleRaw,
    body2: RigidBodyHandleRaw,
    builder: *mut GenericJointBuilderHandle,
    wake_up: Bool,
) -> ImpulseJointHandleRaw {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if builder.is_null() {
            set_error(ERR_NULL_POINTER, "generic joint builder is null");
            return 0;
        }
        // Consumes the builder: a later destroy must not free it again.
        if !take_builder(builder) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "generic joint builder was already released",
            );
            return 0;
        }
        let builder = unsafe { Box::from_raw(builder) };
        let b1 = unpack_rigid_body_handle(body1);
        let b2 = unpack_rigid_body_handle(body2);
        let handle =
            world
                .inner
                .impulse_joints
                .insert(b1, b2, builder.inner.build(), wake_up.0 != 0);
        world
            .inner
            .live_joints
            .insert(pack_impulse_joint_handle(handle));
        pack_impulse_joint_handle(handle)
    })
}

/// Read one joint-space coordinate (rad/m) of an impulse joint.
#[unsafe(no_mangle)]
pub extern "C" fn world_joint_axis_state(
    world: *mut WorldHandle,
    joint: ImpulseJointHandleRaw,
    axis: u32,
    out_angle: *mut f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return crate::rapier::ffi::Bool::FALSE;
        };
        if out_angle.is_null() {
            set_error(ERR_NULL_POINTER, "out_angle is null");
            return crate::rapier::ffi::Bool::FALSE;
        }
        let handle = unpack_live_impulse_joint(&world.inner.live_joints, joint);
        let Some(ij) = world.inner.impulse_joints.get(handle) else {
            set_error(ERR_NOT_FOUND, "impulse joint not found");
            return crate::rapier::ffi::Bool::FALSE;
        };
        let b1 = world.inner.bodies.get(ij.body1());
        let b2 = world.inner.bodies.get(ij.body2());
        let (Some(b1), Some(b2)) = (b1, b2) else {
            set_error(ERR_NOT_FOUND, "joint bodies not found");
            return crate::rapier::ffi::Bool::FALSE;
        };
        let Some(rapier_axis) = joint_axis_rapier_or_error(axis, "axis") else {
            return crate::rapier::ffi::Bool::FALSE;
        };
        let value = ij.data.position(b1, b2)[rapier_axis as usize];
        unsafe {
            *out_angle = value;
        }
        clear_error();
        crate::rapier::ffi::Bool::TRUE
    })
}

/// Number of `f64` values `world_joint_limits_out` writes.
///
/// One `limit_axes` mask plus six `(min, max)` pairs, one per joint axis.
pub const JOINT_LIMITS_OUT_LEN: usize = 13;

/// Number of `f64` values `world_joint_motor_out` writes.
///
/// One `motor_axes` mask plus six motor rows of six fields each.
pub const JOINT_MOTOR_OUT_LEN: usize = 37;

/// Read the stored limits of an impulse joint.
///
/// `out` receives `JOINT_LIMITS_OUT_LEN` `f64` values, written only on success:
///
/// | index | meaning |
/// |---|---|
/// | `0` | `limit_axes` bitmask: bit `i` set means axis `i` is limited |
/// | `1 + 2 * i` | `limits[i].min` |
/// | `2 + 2 * i` | `limits[i].max` |
///
/// Axes use the C ABI order: `0` = LinX, `1` = LinY, `2` = LinZ, `3` = AngX,
/// `4` = AngY, `5` = AngZ. Slots whose mask bit is clear still hold a value the
/// solver ignores, so a caller must test the mask instead of reading a default
/// range as a real limit.
///
/// The fork stores each joint type's single limit pair on a fixed slot no matter
/// which axis the MPS builder was given, and that slot is what this getter
/// reports:
///
/// * revolute -> AngX (the builder's principal axis lives in the local frames,
///   not in a different limit slot);
/// * prismatic -> LinX;
/// * rope -> LinX, `[0, max_dist]` from the constructor
///   (`joint_builder_set_limits` is ignored for this type);
/// * wheel -> LinY, `[0, rest_length]` from the constructor (`set_limits` is
///   ignored);
/// * spherical -> the axis passed to `joint_builder_set_limits`;
/// * fixed and spring -> no limit bit at all (`set_limits` is ignored).
///
/// Returns `JOINT_LIMITS_OUT_LEN` when the table was written, and 0 for a null
/// world, a null `out`, or an unknown joint (the error slot says which).
///
/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null. `out` must
/// be writable for `JOINT_LIMITS_OUT_LEN` `f64` values, or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_joint_limits_out(
    world: *const WorldHandle,
    joint: ImpulseJointHandleRaw,
    out: *mut f64,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if out.is_null() {
            set_error(ERR_NULL_POINTER, "out is null");
            return 0;
        }
        let handle = unpack_live_impulse_joint(&world.inner.live_joints, joint);
        let Some(ij) = world.inner.impulse_joints.get(handle) else {
            set_error(ERR_NOT_FOUND, "impulse joint not found");
            return 0;
        };
        // SAFETY: non-null and the caller contracts for JOINT_LIMITS_OUT_LEN
        // writable `f64` values.
        let table = unsafe { std::slice::from_raw_parts_mut(out, JOINT_LIMITS_OUT_LEN) };
        table[0] = ij.data.limit_axes.bits() as f64;
        for (axis, limit) in ij.data.limits.iter().enumerate() {
            table[1 + 2 * axis] = limit.min;
            table[2 + 2 * axis] = limit.max;
        }
        clear_error();
        JOINT_LIMITS_OUT_LEN as u32
    })
}

/// Read the stored motors of an impulse joint.
///
/// `out` receives `JOINT_MOTOR_OUT_LEN` `f64` values, written only on success:
///
/// | index | meaning |
/// |---|---|
/// | `0` | `motor_axes` bitmask: bit `i` set means axis `i` is motorised |
/// | `1 + 6 * i` | `target_pos` |
/// | `2 + 6 * i` | `target_vel` |
/// | `3 + 6 * i` | `stiffness` |
/// | `4 + 6 * i` | `damping` |
/// | `5 + 6 * i` | `max_force` |
/// | `6 + 6 * i` | `model`: 0 = acceleration-based, 1 = force-based |
///
/// Axes use the C ABI order (LinX, LinY, LinZ, AngX, AngY, AngZ); rows whose mask
/// bit is clear hold ignored defaults. `model` is not a motor parameter the MPS
/// builders take, but it decides how `stiffness`/`damping` are interpreted, so it
/// is reported next to them.
///
/// The fork collapses the builder's `factor` argument of
/// `joint_builder_set_motor_velocity` into `damping`: a velocity motor is stored
/// as `stiffness = 0`, `damping = factor`, `target_vel = target`, and it leaves
/// `target_pos` untouched. A position motor is stored as `target_vel = 0`,
/// `target_pos = target`, `stiffness`/`damping` as given.
///
/// Which axis a builder call lands on follows the same rule as
/// `world_joint_limits_out`: revolute -> AngX, prismatic -> LinX, rope -> LinX,
/// spring -> LinX (force-based, from the constructor), wheel -> LinY
/// (force-based, from the constructor), spherical -> the requested axis, fixed ->
/// no motor bit. `world_joint_set_motor` always writes the requested axis and
/// forces `model` to 1.
///
/// Returns `JOINT_MOTOR_OUT_LEN` when the table was written, and 0 for a null
/// world, a null `out`, or an unknown joint (the error slot says which).
///
/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null. `out` must
/// be writable for `JOINT_MOTOR_OUT_LEN` `f64` values, or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_joint_motor_out(
    world: *const WorldHandle,
    joint: ImpulseJointHandleRaw,
    out: *mut f64,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if out.is_null() {
            set_error(ERR_NULL_POINTER, "out is null");
            return 0;
        }
        let handle = unpack_live_impulse_joint(&world.inner.live_joints, joint);
        let Some(ij) = world.inner.impulse_joints.get(handle) else {
            set_error(ERR_NOT_FOUND, "impulse joint not found");
            return 0;
        };
        // SAFETY: non-null and the caller contracts for JOINT_MOTOR_OUT_LEN
        // writable `f64` values.
        let table = unsafe { std::slice::from_raw_parts_mut(out, JOINT_MOTOR_OUT_LEN) };
        table[0] = ij.data.motor_axes.bits() as f64;
        for (axis, motor) in ij.data.motors.iter().enumerate() {
            let base = 1 + 6 * axis;
            table[base] = motor.target_pos;
            table[base + 1] = motor.target_vel;
            table[base + 2] = motor.stiffness;
            table[base + 3] = motor.damping;
            table[base + 4] = motor.max_force;
            table[base + 5] = u8::from(motor.model == MotorModel::ForceBased) as f64;
        }
        clear_error();
        JOINT_MOTOR_OUT_LEN as u32
    })
}

/// Update a ForceBased position motor at runtime.
#[unsafe(no_mangle)]
pub extern "C" fn world_joint_set_motor(
    world: *mut WorldHandle,
    joint: ImpulseJointHandleRaw,
    axis: u32,
    target: f64,
    stiffness: f64,
    damping: f64,
    max_force: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return crate::rapier::ffi::Bool::FALSE;
        };
        if !target.is_finite()
            || !stiffness.is_finite()
            || !damping.is_finite()
            || !max_force.is_finite()
            || stiffness < 0.0
            || damping < 0.0
            || max_force < 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid motor parameters");
            return crate::rapier::ffi::Bool::FALSE;
        }
        let handle = unpack_live_impulse_joint(&world.inner.live_joints, joint);
        let Some(ij) = world.inner.impulse_joints.get_mut(handle, true) else {
            set_error(ERR_NOT_FOUND, "impulse joint not found");
            return crate::rapier::ffi::Bool::FALSE;
        };
        let Some(rapier_axis) = joint_axis_rapier_or_error(axis, "axis") else {
            return crate::rapier::ffi::Bool::FALSE;
        };
        let i = rapier_axis as usize;
        ij.data.motors[i].model = MotorModel::ForceBased;
        ij.data.motors[i].target_pos = target;
        ij.data.motors[i].stiffness = stiffness;
        ij.data.motors[i].damping = damping;
        ij.data.motors[i].max_force = max_force;
        ij.data.motor_axes |= JointAxesMask::from_bits_truncate(1u8 << i);
        clear_error();
        crate::rapier::ffi::Bool::TRUE
    })
}

/// Batch update ForceBased position motors: one call for many (joint, axis).
#[unsafe(no_mangle)]
pub extern "C" fn world_batch_set_motor(
    world: *mut WorldHandle,
    count: u32,
    joints: *const u64,
    axes: *const u32,
    targets: *const f64,
    stiffness: *const f64,
    damping: *const f64,
    max_forces: *const f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return Bool::FALSE;
        };
        if count == 0
            || count > 65536
            || joints.is_null()
            || axes.is_null()
            || targets.is_null()
            || stiffness.is_null()
            || damping.is_null()
            || max_forces.is_null()
        {
            return Bool::FALSE;
        }
        let count = count as usize;
        let joints = unsafe { std::slice::from_raw_parts(joints, count) };
        let axes = unsafe { std::slice::from_raw_parts(axes, count) };
        let targets = unsafe { std::slice::from_raw_parts(targets, count) };
        let stiffness = unsafe { std::slice::from_raw_parts(stiffness, count) };
        let damping = unsafe { std::slice::from_raw_parts(damping, count) };
        let max_forces = unsafe { std::slice::from_raw_parts(max_forces, count) };
        for i in 0..count {
            if !targets[i].is_finite()
                || !stiffness[i].is_finite()
                || !damping[i].is_finite()
                || !max_forces[i].is_finite()
                || stiffness[i] < 0.
                || damping[i] < 0.
                || max_forces[i] < 0.
            {
                return Bool::FALSE;
            }
            let handle = unpack_live_impulse_joint(&world.inner.live_joints, joints[i]);
            let Some(ij) = world.inner.impulse_joints.get_mut(handle, true) else {
                return Bool::FALSE;
            };
            let Some(rapier_axis) = joint_axis_rapier_or_error(axes[i], "axes") else {
                return Bool::FALSE;
            };
            let idx = rapier_axis as usize;
            ij.data.motors[idx].model = MotorModel::ForceBased;
            ij.data.motors[idx].target_pos = targets[i];
            ij.data.motors[idx].stiffness = stiffness[i];
            ij.data.motors[idx].damping = damping[i];
            ij.data.motors[idx].max_force = max_forces[i];
            ij.data.motor_axes |= JointAxesMask::from_bits_truncate(1u8 << idx);
        }
        Bool::TRUE
    })
}

/// Batch read joint-space coordinates (rad/m) for many (joint, axis) pairs.
#[unsafe(no_mangle)]
pub extern "C" fn world_batch_joint_axis_state(
    world: *const WorldHandle,
    count: u32,
    joints: *const u64,
    axes: *const u32,
    out: *mut f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            return Bool::FALSE;
        };
        if count == 0 || count > 65536 || joints.is_null() || axes.is_null() || out.is_null() {
            return Bool::FALSE;
        }
        let count = count as usize;
        let joints = unsafe { std::slice::from_raw_parts(joints, count) };
        let axes = unsafe { std::slice::from_raw_parts(axes, count) };
        let out = unsafe { std::slice::from_raw_parts_mut(out, count) };
        for i in 0..count {
            let handle = unpack_live_impulse_joint(&world.inner.live_joints, joints[i]);
            let Some(ij) = world.inner.impulse_joints.get(handle) else {
                return Bool::FALSE;
            };
            let Some(b1) = world.inner.bodies.get(ij.body1()) else {
                return Bool::FALSE;
            };
            let Some(b2) = world.inner.bodies.get(ij.body2()) else {
                return Bool::FALSE;
            };
            let Some(rapier_axis) = joint_axis_rapier_or_error(axes[i], "axes") else {
                return Bool::FALSE;
            };
            out[i] = ij.data.position(b1, b2)[rapier_axis as usize];
        }
        Bool::TRUE
    })
}

/// Move a joint axis toward a target, limiting the coordinate change to `max_step`.
///
/// This adjusts the connected subtree's pose directly. It bounds the movement per
/// call but does not model motor forces or allow external loads to oppose the move.
///
/// Returns TRUE when the joint was found.
#[unsafe(no_mangle)]
pub extern "C" fn world_joint_step_to_capped(
    world: *mut WorldHandle,
    joint: ImpulseJointHandleRaw,
    axis: u32,
    target: f64,
    max_step: f64,
) -> Bool {
    if !max_step.is_finite() || max_step <= 0.0 {
        set_error(ERR_INVALID_ARGUMENT, "max_step must be positive and finite");
        return Bool::FALSE;
    }
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !target.is_finite() {
            set_error(ERR_INVALID_ARGUMENT, "target is not finite");
            return Bool::FALSE;
        }
        let handle = unpack_live_impulse_joint(&world.inner.live_joints, joint);

        let h1;
        let h2;
        let current;
        let anchor_world;
        let axis_world;
        let linear_axis;
        {
            let Some(ij) = world.inner.impulse_joints.get(handle) else {
                set_error(ERR_NOT_FOUND, "impulse joint not found");
                return Bool::FALSE;
            };
            h1 = ij.body1();
            h2 = ij.body2();
            let Some(rapier_axis) = joint_axis_rapier_or_error(axis, "axis") else {
                return Bool::FALSE;
            };
            let (Some(b1), Some(b2)) = (world.inner.bodies.get(h1), world.inner.bodies.get(h2))
            else {
                set_error(ERR_NOT_FOUND, "joint bodies not found");
                return Bool::FALSE;
            };
            current = ij.data.position(b1, b2)[rapier_axis as usize];
            anchor_world = b1
                .position()
                .transform_point(ij.data.local_frame1.translation);
            let frame_rot = b1.rotation() * ij.data.local_frame1.rotation;
            let local_axis = match rapier_axis {
                JointAxis::AngX | JointAxis::LinX => Vector::X,
                JointAxis::AngY | JointAxis::LinY => Vector::Y,
                _ => Vector::Z,
            };
            axis_world = frame_rot * local_axis;
            linear_axis = matches!(
                rapier_axis,
                JointAxis::LinX | JointAxis::LinY | JointAxis::LinZ
            );
        }

        let wanted = target - current;
        if !wanted.is_finite() {
            set_error(ERR_INVALID_ARGUMENT, "current angle is not finite");
            return Bool::FALSE;
        }
        if wanted.abs() < 1.0e-12 {
            return Bool::TRUE;
        }
        // Bound the pose change itself. `max_step` is the maximum angular or
        // linear coordinate change per call; it is not a deadband around the
        // target.
        let delta = wanted.clamp(-max_step, max_step);

        let mut subtree: Vec<_> = vec![h2];
        let mut frontier: Vec<_> = vec![h2];
        let mut guard = 0usize;
        while !frontier.is_empty() && guard < 4096 {
            guard += 1;
            let mut next = Vec::new();
            for candidate in world.inner.impulse_joints.iter() {
                if frontier.iter().any(|p| *p == candidate.1.body1()) {
                    let child = candidate.1.body2();
                    if !subtree.contains(&child) {
                        subtree.push(child);
                        next.push(child);
                    }
                }
            }
            frontier = next;
        }

        if linear_axis {
            let translation = axis_world * delta;
            for h in subtree {
                let Some(body) = world.inner.bodies.get_mut(h) else {
                    continue;
                };
                let new_pos = body.position().translation + translation;
                let rotation = *body.rotation();
                body.set_position(Pose::from_parts(new_pos, rotation), true);
            }
        } else {
            let step_rot = Rotation::from_axis_angle(axis_world, delta);
            for h in subtree {
                let Some(body) = world.inner.bodies.get_mut(h) else {
                    continue;
                };
                let old_pos = body.position().translation;
                let old_rot = *body.rotation();
                let new_pos = anchor_world + step_rot * (old_pos - anchor_world);
                let new_rot = (step_rot * old_rot).normalize();
                body.set_position(Pose::from_parts(new_pos, new_rot), true);
            }
        }

        clear_error();
        Bool::TRUE
    })
}

// ======================= Multibody joints =======================
// Rapier has two joint systems:
//   * impulse joint   -- iterative constraint solving (the world_insert_impulse_joint family)
//   * multibody joint -- a multibody solver that solves the equations of motion directly (MultibodyJointSet)
// Multibody joints are more stable for serial mechanisms / motors, so a generic entry point is exposed to Java here.

fn pack_multibody_joint_handle(handle: RapierMultibodyJointHandle) -> u64 {
    // +1 offset: 0 is reserved for "failure" (the JNI layer's handle_or_fail only knows 0)
    let (index, generation) = handle.into_raw_parts();
    (((generation as u64) << 32) | (index as u64)) + 1
}

fn unpack_multibody_joint_handle(raw: u64) -> RapierMultibodyJointHandle {
    let value = raw.saturating_sub(1);
    RapierMultibodyJointHandle::from_raw_parts((value & 0xFFFF_FFFF) as u32, (value >> 32) as u32)
}

/// Multibody-joint lookup that also rejects a handle this world never minted.
///
/// `MultibodyJointSet::get` only compares index and generation, so a handle that
/// came from a different world lands on whatever joint happens to sit at that
/// slot here. The live set is what distinguishes "a joint of this world" from
/// "a number that happens to be in range", the same way `live_body` does for
/// rigid bodies.
pub(crate) fn live_multibody_joint(
    joints: &crate::rapier::world::PhysicsWorld,
    raw: RapierMultibodyJointHandle,
) -> Option<(&rapier3d::prelude::Multibody, usize)> {
    if !joints.live_multibody_joints.contains(&raw) {
        return None;
    }
    joints.multibody_joints.get(raw)
}

/// Mutable form of [`live_multibody_joint`].
pub(crate) fn live_multibody_joint_mut(
    joints: &mut crate::rapier::world::PhysicsWorld,
    raw: RapierMultibodyJointHandle,
) -> Option<(&mut rapier3d::prelude::Multibody, usize)> {
    if !joints.live_multibody_joints.contains(&raw) {
        return None;
    }
    joints.multibody_joints.get_mut(raw)
}

fn multibody_joint_from_builder(builder: JointBuilderKind) -> rapier3d::prelude::GenericJoint {
    match builder {
        JointBuilderKind::Fixed(b) => b.build().into(),
        JointBuilderKind::Revolute(b) => b.build().into(),
        JointBuilderKind::Prismatic(b) => b.build().into(),
        JointBuilderKind::Rope(b) => b.build().into(),
        JointBuilderKind::Spring(b) => b.build().into(),
        JointBuilderKind::Spherical(b) => b.build().into(),
        JointBuilderKind::Wheel(b) => b.build().into(),
    }
}

/// Connect two rigid bodies with a multibody joint (the equations-of-motion variant) and return the handle; `u64::MAX` = failure.
///
/// # Safety
/// `world` / `builder` must be valid pointers; after the call the builder's ownership transfers to this function.
#[unsafe(no_mangle)]
pub extern "C" fn world_insert_multibody_joint(
    world: *mut WorldHandle,
    body1: RigidBodyHandleRaw,
    body2: RigidBodyHandleRaw,
    builder: *mut JointBuilderHandle,
    wake_up: Bool,
) -> u64 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if builder.is_null() {
            set_error(ERR_NULL_POINTER, "joint builder is null");
            return 0;
        }
        // Consumes the builder; see `world_insert_impulse_joint_impl`.
        if !take_builder(builder) {
            set_error(ERR_INVALID_ARGUMENT, "joint builder was already released");
            return 0;
        }
        let builder = unsafe { Box::from_raw(builder) };
        let JointBuilderHandle { inner: joint } = *builder;
        let body1 = unpack_rigid_body_handle(body1);
        let body2 = unpack_rigid_body_handle(body2);
        match world.inner.multibody_joints.insert(
            body1,
            body2,
            multibody_joint_from_builder(joint),
            wake_up.0 != 0,
        ) {
            Some(handle) => {
                // Register before packing: the handle is only usable through this
                // world, and `live_multibody_joint*` is what enforces that.
                world.inner.live_multibody_joints.insert(handle);
                clear_error();
                pack_multibody_joint_handle(handle)
            }
            None => {
                set_error(ERR_INVALID_ARGUMENT, "multibody joint rejected");
                0
            }
        }
    })
}

/// Set the spring motor of a multibody joint (target angle + stiffness).
#[unsafe(no_mangle)]
pub extern "C" fn world_multibody_joint_set_motor(
    world: *mut WorldHandle,
    handle: u64,
    axis: u32,
    target: f64,
    stiffness: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !target.is_finite() || !stiffness.is_finite() || stiffness < 0.0 {
            set_error(ERR_INVALID_ARGUMENT, "invalid motor parameters");
            return Bool::FALSE;
        }
        let jh = unpack_multibody_joint_handle(handle);
        let Some((mb, link_id)) = live_multibody_joint_mut(&mut world.inner, jh) else {
            set_error(ERR_NOT_FOUND, "multibody joint not found");
            return Bool::FALSE;
        };
        let Some(link) = mb.link_mut(link_id) else {
            set_error(ERR_NOT_FOUND, "multibody link not found");
            return Bool::FALSE;
        };
        let Some(rapier_axis) = joint_axis_rapier_or_error(axis, "axis") else {
            return Bool::FALSE;
        };
        let dof = rapier_axis as usize;
        link.joint.set_spring(dof, stiffness, target);
        clear_error();
        Bool::TRUE
    })
}

/// Set the **torque limit** `[N·m]` or **force limit** `[N]` of one axis of a multibody joint.
///
/// The generalized force produced by the spring, `−k·(q − rest) − c·v`, is clamped to
/// `±max_force` before it reaches the solver. This corresponds to the `max_force`
/// argument of `world_joint_set_motor` on the impulse-joint side and is a capability
/// the multibody path was missing.
///
/// # Why it is needed
///
/// A real motor's available torque is a **function of speed**, not a constant. Without
/// this limit a caller can only "pick a stiffness and pray", and cannot express "this
/// motor produces at most this much force at this speed". With it, the caller computes
/// the envelope every step from the [`mps_formula::motors`] model and writes it in, so
/// the nine motor models apply to both joint paths at once.
///
/// `max_force = f64::MAX` means no limit (the default). `max_force = 0` makes that axis
/// produce no force at all while keeping the spring parameters — cheaper than removing
/// the joint and rebuilding it.
///
/// # Safety
///
/// `world` must be a pointer returned by `world_create` and not yet destroyed.
#[unsafe(no_mangle)]
pub extern "C" fn world_multibody_joint_set_max_force(
    world: *mut WorldHandle,
    handle: u64,
    axis: u32,
    max_force: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !max_force.is_finite() || max_force < 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "max force must be finite and non-negative",
            );
            return Bool::FALSE;
        }
        let jh = unpack_multibody_joint_handle(handle);
        let Some((mb, link_id)) = live_multibody_joint_mut(&mut world.inner, jh) else {
            set_error(ERR_NOT_FOUND, "multibody joint not found");
            return Bool::FALSE;
        };
        let Some(rapier_axis) = joint_axis_rapier_or_error(axis, "axis") else {
            return Bool::FALSE;
        };
        let dof = rapier_axis as usize;
        if !mb.set_joint_max_force(link_id, dof, max_force) {
            set_error(ERR_INVALID_ARGUMENT, "cannot cap that joint axis");
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}

/// The `u8`-returning variant; semantics as in [`world_multibody_joint_set_max_force`].
///
/// # Safety
///
/// Same as [`world_multibody_joint_set_max_force`].
#[unsafe(no_mangle)]
pub extern "C" fn world_multibody_joint_set_max_force_flag(
    world: *mut WorldHandle,
    handle: u64,
    axis: u32,
    max_force: f64,
) -> u8 {
    ffi_guard(0, || {
        world_multibody_joint_set_max_force(world, handle, axis, max_force).0
    })
}

/// Read the torque/force limit of one axis of a multibody joint; returns `NaN` on failure.
///
/// # Safety
///
/// `world` must be a pointer returned by `world_create` and not yet destroyed.
#[unsafe(no_mangle)]
pub extern "C" fn world_multibody_joint_get_max_force(
    world: *mut WorldHandle,
    handle: u64,
    axis: u32,
) -> f64 {
    ffi_guard(f64::NAN, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return f64::NAN;
        };
        let jh = unpack_multibody_joint_handle(handle);
        let Some((mb, link_id)) = live_multibody_joint(&world.inner, jh) else {
            set_error(ERR_NOT_FOUND, "multibody joint not found");
            return f64::NAN;
        };
        let Some(rapier_axis) = joint_axis_rapier_or_error(axis, "axis") else {
            return f64::NAN;
        };
        let dof = rapier_axis as usize;
        let Some(cap) = mb.joint_max_force(link_id, dof) else {
            set_error(ERR_NOT_FOUND, "multibody link or axis not found");
            return f64::NAN;
        };
        clear_error();
        cap
    })
}

/// Read the **generalized velocity** `[rad/s]` or `[m/s]` of one axis of a multibody joint; returns `NaN` on failure.
///
/// This is the **authoritative** velocity of a multibody-driven body: every step the
/// solver overwrites the body's `vels` with the generalized velocity, so the `angvel`
/// read back from the body may already have been overwritten. To compute the envelope
/// through `torque_at_speed(ω)` of [`mps_formula::motors`], ω must be read here.
///
/// # Safety
///
/// `world` must be a pointer returned by `world_create` and not yet destroyed.
#[unsafe(no_mangle)]
pub extern "C" fn world_multibody_joint_get_velocity(
    world: *mut WorldHandle,
    handle: u64,
    axis: u32,
) -> f64 {
    ffi_guard(f64::NAN, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return f64::NAN;
        };
        let jh = unpack_multibody_joint_handle(handle);
        let Some((mb, link_id)) = live_multibody_joint(&world.inner, jh) else {
            set_error(ERR_NOT_FOUND, "multibody joint not found");
            return f64::NAN;
        };
        let Some(rapier_axis) = joint_axis_rapier_or_error(axis, "axis") else {
            return f64::NAN;
        };
        let dof = rapier_axis as usize;
        let Some(v) = mb.joint_axis_velocity(link_id, dof) else {
            set_error(ERR_NOT_FOUND, "multibody link or axis not found");
            return f64::NAN;
        };
        clear_error();
        v
    })
}

/// Set the damping coefficient of a multibody joint's spring (`F = −k(q − rest) − c·v`).
///
/// It is independent of `stiffness`. The spring itself already carries an implicit
/// `−k·dt·v` term (required by backward-Euler consistency), which pins its damping at
/// `c = k`: raising the stiffness automatically raises the damping, so a "high damping,
/// low stiffness" braking behaviour cannot be requested on its own.
///
/// `damping = 0` restores the pre-change behaviour (bit-identical). `damping` must be
/// finite and `>= 0`.
///
/// # Why this is a "brake" and not just another servo
///
/// A servo (`k > 0`) can only drive the joint towards a target angle: when the caller
/// lets go without writing a target, the spring keeps pulling the joint back to the
/// last angle written, so the body oscillates around the target. Pure damping
/// (`k = 0, c > 0`) has no target angle and only drains angular velocity, so the joint
/// really stops.
///
/// # Safety
///
/// `world` must be a pointer returned by `world_create` and not yet destroyed.
#[unsafe(no_mangle)]
pub extern "C" fn world_multibody_joint_set_spring_damping(
    world: *mut WorldHandle,
    handle: u64,
    axis: u32,
    damping: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !damping.is_finite() || damping < 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "damping must be finite and non-negative",
            );
            return Bool::FALSE;
        }
        let jh = unpack_multibody_joint_handle(handle);
        let Some((mb, link_id)) = live_multibody_joint_mut(&mut world.inner, jh) else {
            set_error(ERR_NOT_FOUND, "multibody joint not found");
            return Bool::FALSE;
        };
        let Some(link) = mb.link_mut(link_id) else {
            set_error(ERR_NOT_FOUND, "multibody link not found");
            return Bool::FALSE;
        };
        let Some(rapier_axis) = joint_axis_rapier_or_error(axis, "axis") else {
            return Bool::FALSE;
        };
        let dof = rapier_axis as usize;
        link.joint.set_spring_damping(dof, damping);
        clear_error();
        Bool::TRUE
    })
}

/// The `u8`-returning variant; semantics as in [`world_multibody_joint_set_spring_damping`].
///
/// # Safety
///
/// Same as [`world_multibody_joint_set_spring_damping`].
#[unsafe(no_mangle)]
pub extern "C" fn world_multibody_joint_set_spring_damping_flag(
    world: *mut WorldHandle,
    handle: u64,
    axis: u32,
    damping: f64,
) -> u8 {
    ffi_guard(0, || {
        world_multibody_joint_set_spring_damping(world, handle, axis, damping).0
    })
}

/// Put one axis of a multibody joint into the "brake" state: turn the position
/// stiffness off and keep only damping.
///
/// Equivalent to `set_motor(target, 0.0)` + `set_spring_damping(damping)`; it is one
/// entry point because both steps must happen together — turning off only the stiffness
/// lets the joint drift freely, and adding only damping still lets the spring pull the
/// joint back to the old target.
///
/// `damping <= 0` means no braking (back to free), in which case the stiffness is
/// cleared as well.
///
/// # Safety
///
/// `world` must be a pointer returned by `world_create` and not yet destroyed.
#[unsafe(no_mangle)]
pub extern "C" fn world_multibody_joint_brake(
    world: *mut WorldHandle,
    handle: u64,
    axis: u32,
    damping: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !damping.is_finite() || damping < 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "damping must be finite and non-negative",
            );
            return Bool::FALSE;
        }
        let jh = unpack_multibody_joint_handle(handle);
        let Some((mb, link_id)) = live_multibody_joint_mut(&mut world.inner, jh) else {
            set_error(ERR_NOT_FOUND, "multibody joint not found");
            return Bool::FALSE;
        };
        let Some(rapier_axis) = joint_axis_rapier_or_error(axis, "axis") else {
            return Bool::FALSE;
        };
        let dof = rapier_axis as usize;
        // Turn the position stiffness off: rest is anchored to the current angle, so even a residual k produces no restoring force.
        let current = match mb.link(link_id) {
            Some(link) => link.joint.coordinate(dof),
            None => {
                set_error(ERR_NOT_FOUND, "multibody link not found");
                return Bool::FALSE;
            }
        };
        if let Some(link) = mb.link_mut(link_id) {
            link.joint.set_spring(dof, 0.0, current);
            link.joint.set_spring_damping(dof, damping);
        } else {
            set_error(ERR_NOT_FOUND, "multibody link not found");
            return Bool::FALSE;
        }
        // What actually makes the brake work is the multibody per-DoF damping vector
        // (it enters the mass-matrix diagonal as `dt·d`). `default_damping` fills every
        // free angular DoF with 0.1 — against `MOTOR_STIFFNESS = 1e7` that is
        // effectively nothing, which is exactly the numerical reason a motor cannot
        // stop after release. Here it is overwritten with the caller's value.
        if !mb.set_joint_damping(link_id, dof, damping) {
            set_error(ERR_INVALID_ARGUMENT, "cannot damp that joint axis");
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}

/// The `u8`-returning variant; semantics as in [`world_multibody_joint_brake`].
///
/// # Safety
///
/// Same as [`world_multibody_joint_brake`].
#[unsafe(no_mangle)]
pub extern "C" fn world_multibody_joint_brake_flag(
    world: *mut WorldHandle,
    handle: u64,
    axis: u32,
    damping: f64,
) -> u8 {
    ffi_guard(0, || {
        world_multibody_joint_brake(world, handle, axis, damping).0
    })
}

/// Read the generalized coordinate (angle or displacement) of a multibody joint on `axis`.
///
/// For a body attached to a multibody, `rigid_body_get_angvel` is **not** the
/// authoritative state: `multibody::update_velocities` overwrites `bodies.vels` with the
/// solver result every step. To observe whether braking took effect, the joint's own
/// coordinate has to be read — that is this entry point.
///
/// Returns `NaN` on failure. Success is judged the normal way for
/// `world_multibody_joint_get_coordinate`: an `f64` return type cannot carry an error
/// code, so the caller reads `abi_last_error_code`.
///
/// # Safety
///
/// `world` must be a pointer returned by `world_create` and not yet destroyed.
#[unsafe(no_mangle)]
pub extern "C" fn world_multibody_joint_get_coordinate(
    world: *mut WorldHandle,
    handle: u64,
    axis: u32,
) -> f64 {
    ffi_guard(f64::NAN, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return f64::NAN;
        };
        let jh = unpack_multibody_joint_handle(handle);
        let Some((mb, link_id)) = live_multibody_joint_mut(&mut world.inner, jh) else {
            set_error(ERR_NOT_FOUND, "multibody joint not found");
            return f64::NAN;
        };
        let Some(link) = mb.link_mut(link_id) else {
            set_error(ERR_NOT_FOUND, "multibody link not found");
            return f64::NAN;
        };
        let Some(rapier_axis) = joint_axis_rapier_or_error(axis, "axis") else {
            return f64::NAN;
        };
        let dof = rapier_axis as usize;
        clear_error();
        link.joint.coordinate(dof)
    })
}

/// Remove a multibody joint.
#[unsafe(no_mangle)]
pub extern "C" fn world_remove_multibody_joint(
    world: *mut WorldHandle,
    handle: u64,
    wake_up: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let jh = unpack_multibody_joint_handle(handle);
        // Drop the registration together with the joint: a later insert may reuse
        // the index, and a stale entry would then accept a handle that no longer
        // means anything.
        world.inner.live_multibody_joints.remove(&jh);
        world.inner.multibody_joints.remove(jh, wake_up.0 != 0);
        clear_error();
        Bool::TRUE
    })
}
