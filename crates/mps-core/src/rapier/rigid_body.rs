use crate::rapier::ffi::types::{world_mut, world_ref};

use rapier3d::prelude::{MassProperties, RigidBodyBuilder};

use crate::rapier::error::{
    ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, clear_error, ffi_guard, set_error,
};
use crate::rapier::ffi::{
    BodyStatus, Bool, Quat, RigidBodyBuilderHandle, RigidBodyHandleRaw, RigidBodyMemHandle, Vec3,
    WorldHandle, body_status_from_rapier, body_status_from_raw, body_status_to_rapier,
    body_status_to_raw, isometry_from_parts, live_body, live_body_mut, pack_collider_handle,
    pack_impulse_joint_handle, pack_rigid_body_handle, quat_finite, quat_from_rapier,
    quat_to_rapier, unpack_collider_handle, unpack_impulse_joint_handle, unpack_rigid_body_handle,
    vec3_finite, vec3_from_rapier, vec3_to_rapier,
};
use crate::rapier::registry::{register_builder, register_mem, take_builder, take_mem};

#[cfg(feature = "relative-force")]
use rapier3d::prelude::RigidBodyType;

fn builder_from_status(status: BodyStatus) -> RigidBodyBuilder {
    match status {
        BodyStatus::Dynamic => RigidBodyBuilder::dynamic(),
        BodyStatus::Fixed => RigidBodyBuilder::fixed(),
        BodyStatus::KinematicPositionBased => RigidBodyBuilder::kinematic_position_based(),
        BodyStatus::KinematicVelocityBased => RigidBodyBuilder::kinematic_velocity_based(),
    }
}

/// Creates a rigid body builder for the given body status.
///
/// An unknown `status` tag is rejected with `ERR_INVALID_ARGUMENT` and null is
/// returned (it used to be read as `Fixed`).
///
/// # Safety
///
/// Takes no pointers. The returned pointer is owned by the caller and must be released with
/// `rigid_body_builder_build` or `rigid_body_builder_destroy`.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_builder_create(status: u32) -> *mut RigidBodyBuilderHandle {
    ffi_guard(std::ptr::null_mut(), || {
        let Some(status) = body_status_from_raw(status) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                &format!("status: unknown body status {status}"),
            );
            return std::ptr::null_mut();
        };
        clear_error();
        let builder = Box::into_raw(Box::new(RigidBodyBuilderHandle {
            inner: builder_from_status(status),
        }));
        // The registry entry is what makes a second build/destroy detectable.
        register_builder(builder);
        builder
    })
}

/// Build the body described by `builder` and hand it back as an opaque handle.
///
/// # Safety
///
/// `builder` must be a live pointer returned by `rigid_body_builder_create` (or null); ownership
/// is taken and the pointer must not be used afterwards. A builder that was already built or
/// destroyed is rejected with `ERR_INVALID_ARGUMENT` and null is returned.
///
/// The returned handle is owned by the caller and must be released exactly once with
/// `rigid_body_destroy_raw` or consumed exactly once by `world_insert_rigid_body`; a second use of
/// the same pointer is rejected with `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_builder_build(
    builder: *mut RigidBodyBuilderHandle,
) -> *mut RigidBodyMemHandle {
    ffi_guard(std::ptr::null_mut(), || {
        if builder.is_null() {
            set_error(ERR_NULL_POINTER, "builder is null");
            return std::ptr::null_mut();
        }
        // Ownership transfer. A pointer that is no longer registered was already
        // built or destroyed; freeing it here would be a double free.
        if !take_builder(builder) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "rigid body builder was already released",
            );
            return std::ptr::null_mut();
        }

        let builder = unsafe { Box::from_raw(builder) };
        let RigidBodyBuilderHandle { inner } = *builder;
        clear_error();
        let body = Box::into_raw(Box::new(RigidBodyMemHandle {
            inner: inner.build(),
        }));
        // The registry entry is what makes a second destroy/insert detectable.
        register_mem(body);
        body
    })
}

/// # Safety
///
/// `builder` must be a pointer returned by `rigid_body_builder_create` (or null, which is a
/// no-op); ownership is taken and the pointer must not be used afterwards. A builder that was
/// already built or destroyed is rejected with `ERR_INVALID_ARGUMENT` and left untouched.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_builder_destroy(builder: *mut RigidBodyBuilderHandle) {
    ffi_guard((), || {
        if builder.is_null() {
            return;
        }
        if !take_builder(builder) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "rigid body builder was already released",
            );
            return;
        }

        unsafe {
            drop(Box::from_raw(builder));
        }
    })
}

/// # Safety
///
/// `rigid_body` must be a pointer returned by `rigid_body_builder_build` or
/// `world_copy_rigid_body` (or null, which is a no-op); ownership is taken and the pointer must
/// not be used afterwards. A handle that was already inserted or destroyed is rejected with
/// `ERR_INVALID_ARGUMENT` and left untouched.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_destroy_raw(rigid_body: *mut RigidBodyMemHandle) {
    ffi_guard((), || {
        if rigid_body.is_null() {
            return;
        }
        // Ownership transfer. A pointer that is no longer registered was already
        // inserted or destroyed; freeing it here would be a double free.
        if !take_mem(rigid_body) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "rigid body handle was already released",
            );
            return;
        }

        unsafe {
            drop(Box::from_raw(rigid_body));
        }
    })
}

/// # Safety
///
/// `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_builder_set_translation(
    builder: *mut RigidBodyBuilderHandle,
    translation: Vec3,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "builder is null");
            return;
        };
        if !vec3_finite(translation) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite builder translation");
            return;
        }

        let inner = std::mem::replace(&mut builder.inner, RigidBodyBuilder::dynamic());
        builder.inner = inner.translation(vec3_to_rapier(translation));
        clear_error();
    })
}

/// # Safety
///
/// `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_builder_set_rotation(
    builder: *mut RigidBodyBuilderHandle,
    rotation_axis_angle: Vec3,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "builder is null");
            return;
        };
        if !vec3_finite(rotation_axis_angle) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "non-finite builder rotation axis-angle",
            );
            return;
        }

        let inner = std::mem::replace(&mut builder.inner, RigidBodyBuilder::dynamic());
        builder.inner = inner.rotation(vec3_to_rapier(rotation_axis_angle));
        clear_error();
    })
}

/// # Safety
///
/// `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_builder_set_pose(
    builder: *mut RigidBodyBuilderHandle,
    translation: Vec3,
    rotation: Quat,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "builder is null");
            return;
        };
        if !vec3_finite(translation) || !quat_finite(rotation) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite builder pose");
            return;
        }

        let inner = std::mem::replace(&mut builder.inner, RigidBodyBuilder::dynamic());
        builder.inner = inner.pose(isometry_from_parts(translation, rotation));
        clear_error();
    })
}

/// # Safety
///
/// `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_builder_set_additional_mass_properties(
    builder: *mut RigidBodyBuilderHandle,
    center: Vec3,
    mass: f64,
    inertia: Vec3,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "builder is null");
            return;
        };
        if !vec3_finite(center)
            || !vec3_finite(inertia)
            || !mass.is_finite()
            || mass < 0.0
            || inertia.x < 0.0
            || inertia.y < 0.0
            || inertia.z < 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid additional mass properties");
            return;
        }

        let inner = std::mem::replace(&mut builder.inner, RigidBodyBuilder::dynamic());
        builder.inner = inner.additional_mass_properties(MassProperties::new(
            vec3_to_rapier(center),
            mass,
            vec3_to_rapier(inertia),
        ));
        clear_error();
    })
}

/// # Safety
///
/// `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_builder_set_linvel(
    builder: *mut RigidBodyBuilderHandle,
    linvel: Vec3,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "builder is null");
            return;
        };
        if !vec3_finite(linvel) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite builder linear velocity");
            return;
        }

        let inner = std::mem::replace(&mut builder.inner, RigidBodyBuilder::dynamic());
        builder.inner = inner.linvel(vec3_to_rapier(linvel));
        clear_error();
    })
}

/// # Safety
///
/// `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_builder_set_angvel(
    builder: *mut RigidBodyBuilderHandle,
    angvel: Vec3,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "builder is null");
            return;
        };
        if !vec3_finite(angvel) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite builder angular velocity");
            return;
        }

        let inner = std::mem::replace(&mut builder.inner, RigidBodyBuilder::dynamic());
        builder.inner = inner.angvel(vec3_to_rapier(angvel));
        clear_error();
    })
}

/// # Safety
///
/// `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_builder_set_gravity_scale(
    builder: *mut RigidBodyBuilderHandle,
    gravity_scale: f64,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "builder is null");
            return;
        };
        if !gravity_scale.is_finite() {
            set_error(ERR_INVALID_ARGUMENT, "non-finite builder gravity scale");
            return;
        }

        let inner = std::mem::replace(&mut builder.inner, RigidBodyBuilder::dynamic());
        builder.inner = inner.gravity_scale(gravity_scale);
        clear_error();
    })
}

/// # Safety
///
/// `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_builder_set_linear_damping(
    builder: *mut RigidBodyBuilderHandle,
    linear_damping: f64,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "builder is null");
            return;
        };
        if !linear_damping.is_finite() || linear_damping < 0.0 {
            set_error(ERR_INVALID_ARGUMENT, "invalid builder linear damping");
            return;
        }

        let inner = std::mem::replace(&mut builder.inner, RigidBodyBuilder::dynamic());
        builder.inner = inner.linear_damping(linear_damping);
        clear_error();
    })
}

/// # Safety
///
/// `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_builder_set_angular_damping(
    builder: *mut RigidBodyBuilderHandle,
    angular_damping: f64,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "builder is null");
            return;
        };
        if !angular_damping.is_finite() || angular_damping < 0.0 {
            set_error(ERR_INVALID_ARGUMENT, "invalid builder angular damping");
            return;
        }

        let inner = std::mem::replace(&mut builder.inner, RigidBodyBuilder::dynamic());
        builder.inner = inner.angular_damping(angular_damping);
        clear_error();
    })
}

/// # Safety
///
/// `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_builder_set_can_sleep(
    builder: *mut RigidBodyBuilderHandle,
    can_sleep: Bool,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "builder is null");
            return;
        };

        let inner = std::mem::replace(&mut builder.inner, RigidBodyBuilder::dynamic());
        builder.inner = inner.can_sleep(can_sleep.0 != 0);
        clear_error();
    })
}

/// # Safety
///
/// `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_builder_set_enabled_rotations(
    builder: *mut RigidBodyBuilderHandle,
    allow_x: Bool,
    allow_y: Bool,
    allow_z: Bool,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "builder is null");
            return;
        };

        let inner = std::mem::replace(&mut builder.inner, RigidBodyBuilder::dynamic());
        builder.inner = inner.enabled_rotations(allow_x.0 != 0, allow_y.0 != 0, allow_z.0 != 0);
        clear_error();
    })
}

/// # Safety
///
/// `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_builder_set_user_data(
    builder: *mut RigidBodyBuilderHandle,
    user_data_low: u64,
    user_data_high: u64,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "builder is null");
            return;
        };

        let user_data = (user_data_low as u128) | ((user_data_high as u128) << 64);
        let inner = std::mem::replace(&mut builder.inner, RigidBodyBuilder::dynamic());
        builder.inner = inner.user_data(user_data);
        clear_error();
    })
}

/// # Safety
///
/// `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_builder_set_additional_mass(
    builder: *mut RigidBodyBuilderHandle,
    mass: f64,
) {
    ffi_guard((), || {
        let Some(builder) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "builder is null");
            return;
        };
        if !mass.is_finite() || mass < 0.0 {
            set_error(ERR_INVALID_ARGUMENT, "invalid builder additional mass");
            return;
        }

        let inner = std::mem::replace(&mut builder.inner, RigidBodyBuilder::dynamic());
        builder.inner = inner.additional_mass(mass);
        clear_error();
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null. `memory_handle` must be a
/// pointer returned by `rigid_body_builder_build` or `world_copy_rigid_body`; ownership is taken
/// and the pointer must not be used afterwards. A handle that was already inserted or destroyed is
/// rejected with `ERR_INVALID_ARGUMENT` and 0 is returned.
#[unsafe(no_mangle)]
pub extern "C" fn world_insert_rigid_body(
    world: *mut WorldHandle,
    memory_handle: *mut RigidBodyMemHandle,
) -> RigidBodyHandleRaw {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if memory_handle.is_null() {
            set_error(ERR_NULL_POINTER, "rigid body pointer is null");
            return 0;
        }
        // Ownership transfer. A pointer that is no longer registered was already
        // inserted or destroyed; consuming it here would be a double free.
        if !take_mem(memory_handle) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "rigid body handle was already released",
            );
            return 0;
        }

        let handle = insert_rigid_body_built(world, unsafe { Box::from_raw(memory_handle).inner });
        clear_error();
        handle
    })
}

/// Apply one queued ingress command to the world.
///
/// Called by `world_step` while it holds the exclusive gate, which is the only
/// place a queued force or torque touches the world. Returns `false` when the
/// handle is unknown (removed or never inserted), which the ingress counts as a
/// rejection.
pub(crate) fn apply_ingress_command(
    inner: &mut crate::rapier::world::PhysicsWorld,
    kind: u64,
    handle: RigidBodyHandleRaw,
    value: [f64; 3],
) -> bool {
    let Some(body) = live_body_mut(&mut inner.bodies, &inner.live_bodies, handle) else {
        return false;
    };
    let vector = rapier3d::prelude::Vector::new(value[0], value[1], value[2]);
    if kind == crate::rapier::ingress::KIND_FORCE {
        body.add_force(vector, true);
    } else {
        body.add_torque(vector, true);
    }
    true
}

/// Insert an already-built body into a world the caller has locked.
///
/// Shared by the C entry point and by in-crate code (soft-body node
/// construction) that already holds the world guard: re-entering the entry
/// point from there would take the same gate twice on one thread, which the
/// gate rejects as a re-entrant write.
pub(crate) fn insert_rigid_body_built(
    world: &mut WorldHandle,
    mut built: rapier3d::dynamics::RigidBody,
) -> RigidBodyHandleRaw {
    world.inner.runtime_settings.apply_body(&mut built);
    let handle = world.inner.bodies.insert(built);
    world
        .inner
        .live_bodies
        .insert(pack_rigid_body_handle(handle));
    pack_rigid_body_handle(handle)
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_remove_rigid_body(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    remove_attached_colliders: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };

        // Registries are pruned alongside the arena: a removed body (and the
        // colliders/joints it took with it) must not stay in the world's mint
        // sets. The sets are membership tests for the entity entry points, so a
        // stale entry is both a leak and a stale handle the registry would keep
        // claiming, which is why the handles are collected before the removal.
        let removed_handle = unpack_rigid_body_handle(handle);
        let attached_colliders: Vec<crate::rapier::ffi::ColliderHandleRaw> = world
            .inner
            .bodies
            .get(removed_handle)
            .map(|body| {
                body.colliders()
                    .iter()
                    .map(|collider| pack_collider_handle(*collider))
                    .collect()
            })
            .unwrap_or_default();
        let attached_joints: Vec<crate::rapier::ffi::ImpulseJointHandleRaw> = world
            .inner
            .impulse_joints
            .attached_joints(removed_handle)
            .map(|(_, _, joint, _)| pack_impulse_joint_handle(joint))
            .collect();
        let attached_multibody_joints: Vec<rapier3d::prelude::MultibodyJointHandle> = world
            .inner
            .multibody_joints
            .attached_joints(removed_handle)
            .map(|(_, _, joint)| joint)
            .collect();

        let removed = world
            .inner
            .bodies
            .remove(
                removed_handle,
                &mut world.inner.islands,
                &mut world.inner.colliders,
                &mut world.inner.impulse_joints,
                &mut world.inner.multibody_joints,
                &mut world.inner.upstream_soft_bodies,
                remove_attached_colliders.0 != 0,
            )
            .is_some();
        if !removed {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        }
        world.inner.live_bodies.remove(&handle);
        // `remove_attached_colliders == 0` detaches the colliders, which stay
        // real world entities and keep their handle valid; only the ones the
        // removal actually dropped leave the registry.
        for collider in attached_colliders {
            if world
                .inner
                .colliders
                .get(unpack_collider_handle(collider))
                .is_none()
            {
                world.inner.live_colliders.remove(&collider);
            }
        }
        // rapier always removes the attached joints with the body.
        for joint in attached_joints {
            if world
                .inner
                .impulse_joints
                .get(unpack_impulse_joint_handle(joint))
                .is_none()
            {
                world.inner.live_joints.remove(&joint);
            }
        }
        for joint in attached_multibody_joints {
            if world.inner.multibody_joints.get(joint).is_none() {
                world.inner.live_multibody_joints.remove(&joint);
            }
        }
        // B1: a removed body must be cleared from every simulation-domain membership table, to avoid dangling handles.
        for members in world.inner.simulation_domains.values_mut() {
            members.remove(&removed_handle);
        }
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null. The returned pointer is
/// owned by the caller and must be released exactly once with `rigid_body_destroy_raw` or consumed
/// exactly once by `world_insert_rigid_body`.
#[unsafe(no_mangle)]
pub extern "C" fn world_copy_rigid_body(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
) -> *mut RigidBodyMemHandle {
    ffi_guard(std::ptr::null_mut(), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return std::ptr::null_mut();
        };

        let Some(rb) = live_body(&world.inner.bodies, &world.inner.live_bodies, handle).cloned()
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return std::ptr::null_mut();
        };

        clear_error();
        let copy = Box::into_raw(Box::new(RigidBodyMemHandle { inner: rb }));
        // Registered so a second destroy/insert of this pointer is rejected
        // instead of freeing the same allocation twice.
        register_mem(copy);
        copy
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_remove_rigid_body_flag(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    remove_attached_colliders: Bool,
) -> u8 {
    ffi_guard(0, || {
        world_remove_rigid_body(world, handle, remove_attached_colliders).0
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_get_status(
    world: *const WorldHandle,
    handle: RigidBodyHandleRaw,
) -> u32 {
    ffi_guard(body_status_to_raw(BodyStatus::Fixed), || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return body_status_to_raw(BodyStatus::Fixed);
        };

        let Some(body) = live_body(&world.inner.bodies, &world.inner.live_bodies, handle) else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return body_status_to_raw(BodyStatus::Fixed);
        };
        clear_error();
        body_status_to_raw(body_status_from_rapier(body.body_type()))
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_set_status(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    status: u32,
    wake_up: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };

        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };

        let Some(status) = body_status_from_raw(status) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                &format!("status: unknown body status {status}"),
            );
            return Bool::FALSE;
        };

        body.set_body_type(body_status_to_rapier(status), wake_up.0 != 0);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_get_translation(
    world: *const WorldHandle,
    handle: RigidBodyHandleRaw,
) -> Vec3 {
    ffi_guard(Vec3::default(), || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Vec3::default();
        };

        let Some(body) = live_body(&world.inner.bodies, &world.inner.live_bodies, handle) else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Vec3::default();
        };
        clear_error();
        vec3_from_rapier(body.translation())
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null. `out_translation` must be
/// a valid writable pointer to a `Vec3`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_get_translation_out(
    world: *const WorldHandle,
    handle: RigidBodyHandleRaw,
    out_translation: *mut Vec3,
) {
    ffi_guard((), || {
        let Some(out_translation) = (unsafe { out_translation.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "output pointer is null");
            return;
        };

        *out_translation = rigid_body_get_translation(world, handle);
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_get_rotation(
    world: *const WorldHandle,
    handle: RigidBodyHandleRaw,
) -> Quat {
    ffi_guard(Quat::default(), || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Quat::default();
        };

        let Some(body) = live_body(&world.inner.bodies, &world.inner.live_bodies, handle) else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Quat::default();
        };
        clear_error();
        quat_from_rapier(*body.rotation())
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null. `out_rotation` must be a
/// valid writable pointer to a `Quat`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_get_rotation_out(
    world: *const WorldHandle,
    handle: RigidBodyHandleRaw,
    out_rotation: *mut Quat,
) {
    ffi_guard((), || {
        let Some(out_rotation) = (unsafe { out_rotation.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "output pointer is null");
            return;
        };

        *out_rotation = rigid_body_get_rotation(world, handle);
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_set_pose(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    translation: Vec3,
    rotation: Quat,
    wake_up: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        if !vec3_finite(translation) || !quat_finite(rotation) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite body pose");
            return Bool::FALSE;
        }

        body.set_position(isometry_from_parts(translation, rotation), wake_up.0 != 0);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_set_translation(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    translation: Vec3,
    wake_up: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        if !vec3_finite(translation) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite body translation");
            return Bool::FALSE;
        }

        body.set_translation(vec3_to_rapier(translation), wake_up.0 != 0);
        clear_error();
        Bool::TRUE
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_set_next_kinematic_position(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    translation: Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        if !vec3_finite(translation) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite body translation");
            return Bool::FALSE;
        }

        let rotation = *body.rotation();
        body.set_next_kinematic_position(rapier3d::math::Pose::from_parts(
            vec3_to_rapier(translation),
            rotation,
        ));
        clear_error();
        Bool::TRUE
    })
}

/// Publish the **next** rotation of a position-driven kinematic body.
///
/// A `KinematicPositionBased` body is driven by its target pose: during the step
/// the engine derives both the linear and the angular velocity from the
/// difference between the current pose and the next one. Publishing only a
/// translation (see [`rigid_body_set_next_kinematic_position`]) leaves the next
/// rotation equal to the current one, so the derived angular velocity is zero no
/// matter how fast the body is supposed to spin.
///
/// Writing the *current* rotation instead
/// ([`rigid_body_set_rotation`]) is worse, because that setter pins both frames
/// at once: current and next become equal, the derived angular velocity stays
/// zero, and the body appears to teleport from one orientation to the next on
/// every step. A body resting on that surface keeps being shoved by a rotating
/// contact face that never carries a real angular velocity, which is what shakes
/// stacks apart.
///
/// This is why the entry exists next to the `position` variant: it is the
/// rotation counterpart that keeps the derived angular velocity - and therefore
/// the contact response - physically consistent.
///
/// A non-finite quaternion is rejected with `ERR_INVALID_ARGUMENT`, an unknown
/// handle with `ERR_NOT_FOUND`. The body keeps its current rotation: only the
/// target rotation changes.
///
/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_set_next_kinematic_rotation(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    rotation: Quat,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        if !quat_finite(rotation) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite body rotation");
            return Bool::FALSE;
        }

        body.set_next_kinematic_rotation(quat_to_rapier(rotation));
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_set_translation_flag(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    translation: Vec3,
    wake_up: Bool,
) -> u8 {
    ffi_guard(0, || {
        rigid_body_set_translation(world, handle, translation, wake_up).0
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_set_rotation(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    rotation: Quat,
    wake_up: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        if !quat_finite(rotation) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite body rotation");
            return Bool::FALSE;
        }

        body.set_rotation(quat_to_rapier(rotation), wake_up.0 != 0);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_set_rotation_flag(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    rotation: Quat,
    wake_up: Bool,
) -> u8 {
    ffi_guard(0, || {
        rigid_body_set_rotation(world, handle, rotation, wake_up).0
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_set_pose_flag(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    translation: Vec3,
    rotation: Quat,
    wake_up: Bool,
) -> u8 {
    ffi_guard(0, || {
        rigid_body_set_pose(world, handle, translation, rotation, wake_up).0
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_get_mass(world: *mut WorldHandle, handle: RigidBodyHandleRaw) -> f64 {
    ffi_guard(0.0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0.0;
        };
        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return 0.0;
        };

        clear_error();
        body.mass()
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_get_force(
    world: *const WorldHandle,
    handle: RigidBodyHandleRaw,
) -> Vec3 {
    ffi_guard(Vec3::default(), || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Vec3::default();
        };

        let Some(body) = live_body(&world.inner.bodies, &world.inner.live_bodies, handle) else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Vec3::default();
        };
        clear_error();
        vec3_from_rapier(body.user_force())
    })
}

/// Read the accumulated user torque of a body.
///
/// The torque is the one at the moment of the call: everything queued by
/// `rigid_body_add_torque` / `rigid_body_add_torque_at_local_point` since the
/// last `rigid_body_reset_torque`. In this fork a user torque is **not** cleared by
/// a step — it keeps being applied until it is reset — so the read-back stays
/// valid across steps. `rigid_body_get_force` is the legacy by-value counterpart;
/// a new vector-valued getter is `_out` because that shape keeps the return value
/// out of the ABI.
///
/// Returns 1 when the torque was written, 0 when `world` or `out_torque` is null
/// or `handle` does not name a live body (the error slot says which).
///
/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
/// `out_torque` must be a writable pointer to a `Vec3`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_torque_out(
    world: *const WorldHandle,
    handle: RigidBodyHandleRaw,
    out_torque: *mut Vec3,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if out_torque.is_null() {
            set_error(ERR_NULL_POINTER, "out_torque is null");
            return 0;
        }
        let Some(body) = live_body(&world.inner.bodies, &world.inner.live_bodies, handle) else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return 0;
        };
        unsafe {
            *out_torque = vec3_from_rapier(body.user_torque());
        }
        clear_error();
        1
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_get_linvel(
    world: *const WorldHandle,
    handle: RigidBodyHandleRaw,
) -> Vec3 {
    ffi_guard(Vec3::default(), || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Vec3::default();
        };

        let Some(body) = live_body(&world.inner.bodies, &world.inner.live_bodies, handle) else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Vec3::default();
        };
        clear_error();
        vec3_from_rapier(body.linvel())
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null. `out_linvel` must be a
/// valid writable pointer to a `Vec3`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_get_linvel_out(
    world: *const WorldHandle,
    handle: RigidBodyHandleRaw,
    out_linvel: *mut Vec3,
) {
    ffi_guard((), || {
        let Some(out_linvel) = (unsafe { out_linvel.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "output pointer is null");
            return;
        };

        *out_linvel = rigid_body_get_linvel(world, handle);
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_set_linvel(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    linvel: Vec3,
    wake_up: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        if !vec3_finite(linvel) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite body linear velocity");
            return Bool::FALSE;
        }

        body.set_linvel(vec3_to_rapier(linvel), wake_up.0 != 0);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_set_linvel_flag(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    linvel: Vec3,
    wake_up: Bool,
) -> u8 {
    ffi_guard(0, || {
        rigid_body_set_linvel(world, handle, linvel, wake_up).0
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_get_angvel(
    world: *const WorldHandle,
    handle: RigidBodyHandleRaw,
) -> Vec3 {
    ffi_guard(Vec3::default(), || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Vec3::default();
        };

        let Some(body) = live_body(&world.inner.bodies, &world.inner.live_bodies, handle) else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Vec3::default();
        };
        clear_error();
        vec3_from_rapier(body.angvel())
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null. `out_angvel` must be a
/// valid writable pointer to a `Vec3`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_get_angvel_out(
    world: *const WorldHandle,
    handle: RigidBodyHandleRaw,
    out_angvel: *mut Vec3,
) {
    ffi_guard((), || {
        let Some(out_angvel) = (unsafe { out_angvel.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "output pointer is null");
            return;
        };

        *out_angvel = rigid_body_get_angvel(world, handle);
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_set_angvel(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    angvel: Vec3,
    wake_up: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        if !vec3_finite(angvel) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite body angular velocity");
            return Bool::FALSE;
        }

        body.set_angvel(vec3_to_rapier(angvel), wake_up.0 != 0);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_set_angvel_flag(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    angvel: Vec3,
    wake_up: Bool,
) -> u8 {
    ffi_guard(0, || {
        rigid_body_set_angvel(world, handle, angvel, wake_up).0
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_add_force(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    force: Vec3,
    wake_up: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        // Lock-free ingress first: when enabled, the command is queued and the
        // world gate is never taken, so any number of writers can run alongside
        // each other and alongside a running `world_step`.
        if let Some(queued) = unsafe {
            crate::rapier::ingress::try_queue(
                world,
                crate::rapier::ingress::KIND_FORCE,
                handle,
                [force.x, force.y, force.z],
            )
        } {
            return queued;
        }
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        if !vec3_finite(force) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite body force");
            return Bool::FALSE;
        }

        body.add_force(vec3_to_rapier(force), wake_up.0 != 0);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_add_force_at_point(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    force: Vec3,
    point: Vec3,
    wake_up: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        if !vec3_finite(force) || !vec3_finite(point) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite body force or point");
            return Bool::FALSE;
        }

        body.add_force_at_point(vec3_to_rapier(force), vec3_to_rapier(point), wake_up.0 != 0);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[cfg(feature = "relative-force")]
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_add_force_at_local_point(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    force: Vec3,
    local_point: Vec3,
    wake_up: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        if !vec3_finite(force) || !vec3_finite(local_point) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite body force or local point");
            return Bool::FALSE;
        }
        if body.body_type() != RigidBodyType::Dynamic {
            set_error(
                ERR_INVALID_ARGUMENT,
                "relative force only works on dynamic bodies",
            );
            return Bool::FALSE;
        }

        let world_point = body.position().transform_point(vec3_to_rapier(local_point));
        body.add_force_at_point(vec3_to_rapier(force), world_point, wake_up.0 != 0);
        clear_error();
        Bool::TRUE
    })
}

/// Add a pure torque to a dynamic body.
///
/// `local_point` is validated for finiteness to preserve symmetry with the
/// force-at-local-point entry point, but it has no effect: torque is a free
/// vector and does not depend on the point where it is specified.
///
/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[cfg(feature = "relative-force")]
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_add_torque_at_local_point(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    torque: Vec3,
    _local_point: Vec3,
    wake_up: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        if !vec3_finite(torque) || !vec3_finite(_local_point) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "non-finite body torque or local point",
            );
            return Bool::FALSE;
        }
        if body.body_type() != RigidBodyType::Dynamic {
            set_error(
                ERR_INVALID_ARGUMENT,
                "relative torque only works on dynamic bodies",
            );
            return Bool::FALSE;
        }

        body.add_torque(vec3_to_rapier(torque), wake_up.0 != 0);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[cfg(feature = "relative-force")]
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_add_force_at_local_point_flag(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    force: Vec3,
    local_point: Vec3,
    wake_up: Bool,
) -> u8 {
    ffi_guard(0, || {
        rigid_body_add_force_at_local_point(world, handle, force, local_point, wake_up).0
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[cfg(feature = "relative-force")]
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_add_torque_at_local_point_flag(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    torque: Vec3,
    local_point: Vec3,
    wake_up: Bool,
) -> u8 {
    ffi_guard(0, || {
        rigid_body_add_torque_at_local_point(world, handle, torque, local_point, wake_up).0
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_reset_force(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    wake_up: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };

        body.reset_forces(wake_up.0 != 0);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_add_force_flag(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    force: Vec3,
    wake_up: Bool,
) -> u8 {
    ffi_guard(0, || rigid_body_add_force(world, handle, force, wake_up).0)
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_add_torque(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    torque: Vec3,
    wake_up: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        // See `rigid_body_add_force`: the ingress bypasses the gate entirely.
        if let Some(queued) = unsafe {
            crate::rapier::ingress::try_queue(
                world,
                crate::rapier::ingress::KIND_TORQUE,
                handle,
                [torque.x, torque.y, torque.z],
            )
        } {
            return queued;
        }
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        if !vec3_finite(torque) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite body torque");
            return Bool::FALSE;
        }

        body.add_torque(vec3_to_rapier(torque), wake_up.0 != 0);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_reset_torque(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    wake_up: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };

        body.reset_torques(wake_up.0 != 0);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_add_torque_flag(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    torque: Vec3,
    wake_up: Bool,
) -> u8 {
    ffi_guard(0, || {
        rigid_body_add_torque(world, handle, torque, wake_up).0
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_apply_impulse(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    impulse: Vec3,
    wake_up: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        if !vec3_finite(impulse) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite body impulse");
            return Bool::FALSE;
        }

        body.apply_impulse(vec3_to_rapier(impulse), wake_up.0 != 0);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_apply_impulse_flag(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    impulse: Vec3,
    wake_up: Bool,
) -> u8 {
    ffi_guard(0, || {
        rigid_body_apply_impulse(world, handle, impulse, wake_up).0
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_apply_torque_impulse(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    torque_impulse: Vec3,
    wake_up: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        if !vec3_finite(torque_impulse) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite body torque impulse");
            return Bool::FALSE;
        }

        body.apply_torque_impulse(vec3_to_rapier(torque_impulse), wake_up.0 != 0);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_apply_torque_impulse_flag(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    torque_impulse: Vec3,
    wake_up: Bool,
) -> u8 {
    ffi_guard(0, || {
        rigid_body_apply_torque_impulse(world, handle, torque_impulse, wake_up).0
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_enable_ccd(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    enabled: Bool,
) -> Bool {
    // Shim (migration step 2): forwards to the generic property channel. `Bool` maps to `f64` as 0/1.
    // The outer `ffi_guard` is kept: `verify_ffi_guard` requires every
    // `extern "C"` entry point to contain it directly instead of relying on a
    // guard inside the callee.
    ffi_guard(Bool::FALSE, || {
        rigid_body_set_param(world, handle, RIGID_BODY_PARAM_ENABLE_CCD, enabled.0 as f64)
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_enable_ccd_flag(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    enabled: Bool,
) -> u8 {
    ffi_guard(0, || rigid_body_enable_ccd(world, handle, enabled).0)
}

/// Read whether continuous collision detection is enabled for a body.
///
/// The value is the one Rapier actually stores, so it reflects both
/// `rigid_body_enable_ccd` and the generic property channel
/// (`rigid_body_set_param` with `RIGID_BODY_PARAM_ENABLE_CCD`).
///
/// Returns 1 when CCD is enabled and 0 when it is disabled **or** the query
/// failed; the error slot distinguishes a real "disabled" from a failure
/// (`ERR_NULL_POINTER` for a null world, `ERR_NOT_FOUND` for a dead handle).
///
/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_ccd_enabled(
    world: *const WorldHandle,
    handle: RigidBodyHandleRaw,
) -> u8 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        let Some(body) = live_body(&world.inner.bodies, &world.inner.live_bodies, handle) else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return 0;
        };
        clear_error();
        body.is_ccd_enabled() as u8
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_sleep(world: *mut WorldHandle, handle: RigidBodyHandleRaw) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = live_body_mut(&mut world.inner.bodies, &world.inner.live_bodies, handle)
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };

        body.sleep();
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_sleep_flag(world: *mut WorldHandle, handle: RigidBodyHandleRaw) -> u8 {
    ffi_guard(0, || rigid_body_sleep(world, handle).0)
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_wake_up(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    strong: Bool,
) -> Bool {
    // Shim (migration step 2): forwards to the generic property channel. `Bool` maps to `f64` as 0/1.
    // The outer `ffi_guard` is kept: `verify_ffi_guard` requires every
    // `extern "C"` entry point to contain it directly instead of relying on a
    // guard inside the callee.
    ffi_guard(Bool::FALSE, || {
        rigid_body_set_param(world, handle, RIGID_BODY_PARAM_WAKE_UP, strong.0 as f64)
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_wake_up_flag(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    strong: Bool,
) -> u8 {
    ffi_guard(0, || rigid_body_wake_up(world, handle, strong).0)
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_is_sleeping(
    world: *const WorldHandle,
    handle: RigidBodyHandleRaw,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };

        let Some(body) = live_body(&world.inner.bodies, &world.inner.live_bodies, handle) else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        clear_error();
        body.is_sleeping().into()
    })
}

/// # Safety
///
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_is_sleeping_flag(
    world: *const WorldHandle,
    handle: RigidBodyHandleRaw,
) -> u8 {
    ffi_guard(0, || rigid_body_is_sleeping(world, handle).0)
}

// ── Generic property channel (rigid_body batch) ─────────────────────────────
//
// The third module. Very few entry points can be absorbed here — a scan
// (docs/abi-merge-scan.md) shows that most of the 34 uncovered rigid-body setters are
// `Vec3 + Bool` shapes (applying forces/impulses) or vector-valued velocity/pose
// setters, and none of those is a "scalar property".
//
// ## Why only 3 properties
//
// * `simulation_domain` (u32) is **deliberately not absorbed**: it has to take the
//   query lock, detach the body from the old domain, and freeze it immediately when
//   the target domain is inactive. Those side effects do not belong in a generic
//   channel; leaving them in the dedicated entry point is safer. This is the "can be
//   merged but should not be" example.
// * The `Vec3 + Bool` batch (`add_force` / `apply_impulse` / `set_linvel` ...) needs a
//   "vector + optional flag" channel, which is a different design and not part of this
//   batch.
//
// The three that remain are all clean entity-level boolean/scalar switches.

/// Property numbers for `rigid_body_set_param`.
pub const RIGID_BODY_PARAM_ENABLE_CCD: u32 = 0;
/// `wake_up(strong)`: non-zero = strong wake-up (clears the sleep timer), zero = normal wake-up.
pub const RIGID_BODY_PARAM_WAKE_UP: u32 = 1;
/// `enabled`: pauses/resumes the simulation of this body.
pub const RIGID_BODY_PARAM_ENABLED: u32 = 2;

/// Number of rigid_body properties allocated so far.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_param_abi_version() -> u32 {
    ffi_guard(0, || 3)
}

/// Generic rigid-body property write channel.
///
/// Semantics as in `soft_body_set_param` / `collider_set_param` (the same three rules).
///
/// # Returns
/// `Bool::TRUE` on success; world null → `ERR_NULL_POINTER`; invalid handle →
/// `ERR_NOT_FOUND`; `param` unallocated or its payload non-finite →
/// `ERR_INVALID_ARGUMENT`.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_set_param(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    param: u32,
    value: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "rigid_body_set_param: world is null");
            return Bool::FALSE;
        };
        if !value.is_finite() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "rigid_body_set_param: value must be finite",
            );
            return Bool::FALSE;
        }
        let bh = unpack_rigid_body_handle(handle);
        let Some(body) = world.inner.bodies.get_mut(bh) else {
            set_error(ERR_NOT_FOUND, "rigid_body_set_param: body was not found");
            return Bool::FALSE;
        };
        match param {
            RIGID_BODY_PARAM_ENABLE_CCD => body.enable_ccd(value != 0.0),
            RIGID_BODY_PARAM_WAKE_UP => body.wake_up(value != 0.0),
            RIGID_BODY_PARAM_ENABLED => body.set_enabled(value != 0.0),
            _ => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "rigid_body_set_param: unknown param id \
                     (see rigid_body_param_abi_version)",
                );
                return Bool::FALSE;
            }
        }
        clear_error();
        Bool::TRUE
    })
}

/// The `u8`-returning variant; semantics as in [`rigid_body_set_param`].
///
/// # Safety
/// Same as [`rigid_body_set_param`].
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_set_param_flag(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    param: u32,
    value: f64,
) -> u8 {
    ffi_guard(0, || rigid_body_set_param(world, handle, param, value).0)
}

// ── Vector + optional flag channel ──────────────────────────────────
//
// A batch of entry points has the shape `(world, handle, Vec3, Bool)`: a vector
// payload plus a wake_up flag. `collider_set_vec3_param` cannot hold the trailing
// `Bool`, so a channel of its own is needed.
//
// ## Why not just add a parameter to the vec3 channel
//
// `collider_set_vec3_param(world, handle, param, x, y, z)` means "set this vector
// property to (x,y,z)". Adding a `wake_up` would change the channel's meaning to
// "set a value + maybe wake something up", while colliders have no notion of waking at
// all. Adding an unused parameter to an unrelated module pollutes the semantics, hence
// the separate `rigid_body_set_vec3_flag_param`.
//
// ## A semantic split that must be kept straight
//
// These 14 entry points fall into two classes whose **semantics are completely different**:
//
// | Kind | Examples | Semantics |
// | --- | --- | --- |
// | Accumulating | `add_force` / `add_torque` / `apply_impulse` | **adds** a contribution; repeated calls stack |
// | Setting | `set_linvel` / `set_angvel` / `set_translation` | **sets** the value, overwriting |
//
// Both share one signature shape, so they fit the same channel, but `param` must keep
// them apart — conflating `ADD_FORCE` and `SET_LINVEL` into one number would make
// "accumulate" and "overwrite" the same operation, which is a catastrophic semantic
// error.
//
// ## Handling of wake_up
//
// `Bool` is 0/1 on the C side and the channel receives it as `u8` (consistent with the
// repo's existing `_flag` convention). Non-zero means true, matching the dedicated
// entry points' `wake_up.0 != 0` test.

/// Property numbers for `rigid_body_set_vec3_flag_param`.
///
/// **The accumulating kind (0~3) and the setting kind (4~6) must be numbered separately** — see the semantic split above.
pub const RIGID_BODY_VEC3_ADD_FORCE: u32 = 0;
pub const RIGID_BODY_VEC3_ADD_TORQUE: u32 = 1;
pub const RIGID_BODY_VEC3_APPLY_IMPULSE: u32 = 2;
pub const RIGID_BODY_VEC3_APPLY_TORQUE_IMPULSE: u32 = 3;
pub const RIGID_BODY_VEC3_SET_LINVEL: u32 = 4;
pub const RIGID_BODY_VEC3_SET_ANGVEL: u32 = 5;
pub const RIGID_BODY_VEC3_SET_TRANSLATION: u32 = 6;

/// Number of "vector + flag" properties allocated so far.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_vec3_flag_param_abi_version() -> u32 {
    ffi_guard(0, || 7)
}

/// Vector + optional wake-up channel.
///
/// # Returns
/// `Bool::TRUE` on success; world null → `ERR_NULL_POINTER`; invalid handle →
/// `ERR_NOT_FOUND`; `param` unallocated or a component non-finite →
/// `ERR_INVALID_ARGUMENT`.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_set_vec3_flag_param(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    param: u32,
    x: f64,
    y: f64,
    z: f64,
    flag: u8,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "rigid_body_set_vec3_flag_param: world is null",
            );
            return Bool::FALSE;
        };
        let value = Vec3 { x, y, z };
        if !vec3_finite(value) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "rigid_body_set_vec3_flag_param: vector components must be finite",
            );
            return Bool::FALSE;
        }
        let bh = unpack_rigid_body_handle(handle);
        let Some(body) = world.inner.bodies.get_mut(bh) else {
            set_error(
                ERR_NOT_FOUND,
                "rigid_body_set_vec3_flag_param: body was not found",
            );
            return Bool::FALSE;
        };
        // Consistent with the dedicated entry points' `wake_up.0 != 0`: non-zero means true.
        let wake = flag != 0;
        let v = vec3_to_rapier(value);
        match param {
            // ── Accumulating kind: repeated calls stack ──
            RIGID_BODY_VEC3_ADD_FORCE => body.add_force(v, wake),
            RIGID_BODY_VEC3_ADD_TORQUE => body.add_torque(v, wake),
            RIGID_BODY_VEC3_APPLY_IMPULSE => body.apply_impulse(v, wake),
            RIGID_BODY_VEC3_APPLY_TORQUE_IMPULSE => body.apply_torque_impulse(v, wake),
            // ── Setting kind: overwrites the current value ──
            RIGID_BODY_VEC3_SET_LINVEL => body.set_linvel(v, wake),
            RIGID_BODY_VEC3_SET_ANGVEL => body.set_angvel(v, wake),
            RIGID_BODY_VEC3_SET_TRANSLATION => body.set_translation(v, wake),
            _ => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "rigid_body_set_vec3_flag_param: unknown param id \
                     (see rigid_body_vec3_flag_param_abi_version)",
                );
                return Bool::FALSE;
            }
        }
        clear_error();
        Bool::TRUE
    })
}
