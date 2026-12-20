//! Ev2 contact sampling through a new, additive C ABI.
//!
//! Call exactly once after each completed `world_step`, before the next step;
//! the solver's contact data describe the most recently completed step only.
//! The caller owns synchronization: these queries must not race stepping or
//! mutation of the same world. They never enable legacy contact-force events.

use crate::rapier::error::{
    ERR_CAPACITY, ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, clear_error, ffi_guard,
    set_error,
};
use crate::rapier::ffi::types::world_ref;
use crate::rapier::ffi::{Bool, ColliderHandleRaw, Vec3, WorldHandle, unpack_collider_handle};
use rapier3d::prelude::{FrictionModel, Vector};
use rapier3d::utils::OrthonormalBasis;

/// Solver impulses applied to `collider` by contacts with `ground` during the
/// most recently completed `world_step` (not a force and not an interval sum).
/// The tangent is in the **world** coordinate system; project to the contact
/// plane using `normal_world` before taking root-local X/Z components.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ContactPairImpulseReport {
    pub normal_impulse: f64,
    pub tangent_impulse_world: Vec3,
    /// Normal of the *accumulated* normal impulse applied to `collider`.
    /// Zero when no positive normal impulse was applied.
    pub normal_world: Vec3,
    /// Number of solver contacts with nonzero normal or tangent impulse.
    pub contact_count: u32,
    /// The world_step counter at which this report was sampled.
    pub step_index: u64,
}

/// Query a pair of live packed collider handles after a completed solver step.
///
/// This is intentionally pair-filtered: the caller identifies one foot and
/// one external ground collider; no other static surfaces or self-contacts are
/// mixed in. Zero contacts yield a valid, all-zero report. `step_index==0`
/// means no physics step has yet completed and is rejected.
///
/// # Safety
/// `world` must be a live `world_create` pointer, `out_report` must be an
/// aligned writable `ContactPairImpulseReport`. No concurrent `world_step`,
/// body mutation or contact-query operation on the same world is allowed.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_contact_pair_impulses(
    world: *const WorldHandle,
    collider: ColliderHandleRaw,
    ground: ColliderHandleRaw,
    out_report: *mut ContactPairImpulseReport,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if out_report.is_null() || !out_report.is_aligned() {
            set_error(
                ERR_NULL_POINTER,
                "contact impulse output pointer is null or unaligned",
            );
            return Bool::FALSE;
        }
        if collider == 0 || ground == 0 || collider == ground {
            set_error(
                ERR_INVALID_ARGUMENT,
                "contact pair requires distinct packed handles",
            );
            return Bool::FALSE;
        }
        let foot_handle = unpack_collider_handle(collider);
        let ground_handle = unpack_collider_handle(ground);
        if world.inner.colliders.get(foot_handle).is_none()
            || world.inner.colliders.get(ground_handle).is_none()
        {
            set_error(
                ERR_NOT_FOUND,
                "contact pair collider handle is stale or missing",
            );
            return Bool::FALSE;
        }
        if world.inner.region_tick == 0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "contact pair has no completed physics step",
            );
            return Bool::FALSE;
        }

        let mut report = ContactPairImpulseReport {
            step_index: world.inner.region_tick,
            ..ContactPairImpulseReport::default()
        };
        let mut normal_impulse_world = Vector::ZERO;
        let mut tangent_impulse_world = Vector::ZERO;
        // Simplified friction is solved once per manifold: the fork stores its
        // world-space impulse on each contact's warmstart field but never mirrors
        // it into `tangent_impulse` (which is the per-contact Coulomb output).
        let simplified_friction = matches!(
            world.inner.integration_parameters.friction_model,
            FrictionModel::Simplified
        );
        for pair in world.inner.narrow_phase.contact_pairs() {
            let matching = (pair.collider1 == foot_handle && pair.collider2 == ground_handle)
                || (pair.collider1 == ground_handle && pair.collider2 == foot_handle);
            if !matching {
                continue;
            }
            let sign = if pair.collider1 == foot_handle {
                -1.0
            } else {
                1.0
            };
            for manifold in pair.solver_manifolds() {
                let normal = manifold.data.normal;
                let tangents = normal.orthonormal_basis();
                let contacts = manifold.contacts();
                for contact in contacts {
                    let normal_impulse = contact.data.impulse;
                    let tangent = contact.data.tangent_impulse;
                    if normal_impulse != 0.0 || tangent.x != 0.0 || tangent.y != 0.0 {
                        report.contact_count = match report.contact_count.checked_add(1) {
                            Some(count) => count,
                            None => {
                                set_error(ERR_CAPACITY, "contact count overflow");
                                return Bool::FALSE;
                            }
                        };
                    }
                    report.normal_impulse += normal_impulse;
                    normal_impulse_world += sign * normal * normal_impulse;
                    if !simplified_friction {
                        tangent_impulse_world +=
                            sign * (tangents[0] * tangent.x + tangents[1] * tangent.y);
                    }
                }
                if simplified_friction && !contacts.is_empty() {
                    tangent_impulse_world += sign * contacts[0].data.warmstart_tangent_world;
                }
            }
        }
        if !report.normal_impulse.is_finite()
            || !normal_impulse_world.is_finite()
            || !tangent_impulse_world.is_finite()
            || report.normal_impulse < 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "nonfinite or negative solver impulse");
            return Bool::FALSE;
        }
        report.tangent_impulse_world = Vec3 {
            x: tangent_impulse_world.x,
            y: tangent_impulse_world.y,
            z: tangent_impulse_world.z,
        };
        if report.normal_impulse > 0.0 {
            let normal = normal_impulse_world.normalize_or_zero();
            report.normal_world = Vec3 {
                x: normal.x,
                y: normal.y,
                z: normal.z,
            };
        }
        // Publication is all-or-nothing: no caller buffer changes on failure.
        unsafe { *out_report = report };
        clear_error();
        Bool::TRUE
    })
}
