//! `shared_arena::payload` — the rapier-typed half of the shared arena.
//!
//! Everything here reads engine state and hands plain numbers to
//! [`mps_arena::Arena`]; everything the protocol owns (slot addressing, the
//! rings, the counter bookkeeping) lives there.  Two consequences worth keeping
//! in mind when editing:
//!
//! - A **rejection never reaches the body**.  The first rejection of a step is
//!   what the error slot reports and all of them are counted in the header, so a
//!   host sees "this command did not happen" instead of a plausible-looking
//!   wrong result.
//! - The flush loops do **not** zero their tail unconditionally; they call
//!   `finish_*_flush`, which reclaims only `[active .. previous]`.  See the
//!   `holes` module docs in `mps-arena` for why that is the whole point of the
//!   optimisation.

use std::sync::Arc;

use mps_arena::header::FORCE_REPORT_SLOTS;
use mps_arena::{Command, CommandType, QUAT_NORM_TOLERANCE};

use super::SharedPhysicsArena;
use crate::rapier::error::{ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_UNSUPPORTED, set_error};
use crate::rapier::events::CollectingEventHandler;
use crate::rapier::ffi::{Quat, force_law_type_tag, pack_rigid_body_handle, quat_to_rapier};

/// A rejected command: the error code to report and the message that names it.
type Rejection = (u32, &'static str);

impl SharedPhysicsArena {
    /// Drain the command ring and apply every command to its target body.
    ///
    /// `index_map` maps an arena index to the handle that currently occupies it;
    /// the caller rebuilds it (a handle is not an index, and rapier's body set
    /// reuses slots).
    ///
    /// Every command is either applied completely or rejected: an unknown
    /// `cmd_type`, a dead `body_index`, a non-finite argument, a non-unit
    /// quaternion or a negative damping never reaches the body.  The first
    /// rejection of the step is what the error slot reports; all of them are
    /// counted in the header so a host cannot miss them.
    pub fn apply_pending_commands(
        &self,
        bodies: &mut rapier3d::prelude::RigidBodySet,
        index_map: &[Option<rapier3d::prelude::RigidBodyHandle>],
    ) {
        let commands = self.drain_commands();
        if commands.is_empty() {
            return;
        }

        let protocol = self.host_protocol();
        if protocol != mps_arena::header::CMD_PROTOCOL_VERSION {
            // The whole batch is rejected.  Applying it would mean reading a v2
            // slot layout with v3 offsets, i.e. inventing forces and poses out
            // of whatever bytes happen to sit there.
            self.note_rejected_commands(commands.len() as u32);
            set_error(
                ERR_UNSUPPORTED,
                "shared arena command protocol mismatch: the host must write its \
                 command-protocol version into header flags bits 16..32 \
                 (MPS_CMD_PROTOCOL_VERSION); the batch was not applied",
            );
            return;
        }

        let mut first: Option<Rejection> = None;
        for command in &commands {
            if let Err(rejection) = apply_command(bodies, index_map, command) {
                self.note_rejected_command();
                if first.is_none() {
                    first = Some(rejection);
                }
            }
        }
        if let Some((code, message)) = first {
            set_error(code, message);
        }
    }

    /// Flush all active bodies to their arena slots.
    ///
    /// Called after `world_step` completes.  The body handle map is written in
    /// the same pass, so a host can correlate the body it inserted with the slot
    /// it reads.
    pub fn flush_all_bodies(&self, bodies: &rapier3d::prelude::RigidBodySet) {
        let mut index = 0u32;
        for (handle, body) in bodies.iter() {
            if index >= self.max_bodies() {
                break;
            }

            // Write body handle map (arena index → Rapier handle)
            self.write_body_handle(index, pack_rigid_body_handle(handle));

            let pos = body.translation();
            let vel = body.linvel();
            let angvel = body.angvel();

            let body_type = match body.body_type() {
                rapier3d::prelude::RigidBodyType::Dynamic => 0u32,
                rapier3d::prelude::RigidBodyType::Fixed => 1u32,
                rapier3d::prelude::RigidBodyType::KinematicVelocityBased => 2u32,
                rapier3d::prelude::RigidBodyType::KinematicPositionBased => 3u32,
                // Upstream v0.36 soft-body proxy: reported as dynamic, matching
                // `RigidBodyType::is_dynamic`.
                rapier3d::prelude::RigidBodyType::SoftFrame => 0u32,
            };

            let sleeping = if body.is_sleeping() { 1u32 } else { 0u32 };
            let user_data = (body.user_data & 0xFFFF_FFFF_FFFF_FFFF) as u64;

            self.flush_body(
                index, pos.x, pos.y, pos.z, vel.x, vel.y, vel.z, angvel.x, angvel.y, angvel.z,
                body_type, sleeping, user_data,
            );

            index += 1;
        }

        // Publish the count and reclaim the slots this flush did not fill.
        self.finish_body_flush(index);
    }

    /// Flush all colliders after world_step.
    ///
    /// Same shape as [`Self::flush_all_bodies`]: the count goes into the header
    /// and only the shrunken tail is reclaimed.
    pub fn flush_all_colliders(&self, colliders: &rapier3d::prelude::ColliderSet) {
        let mut index = 0u32;
        for (_handle, collider) in colliders.iter() {
            if index >= self.max_colliders() {
                break;
            }
            let pos = collider.translation();
            let parent = collider.parent().map_or(u32::MAX, |h| h.into_raw_parts().0);
            self.flush_collider(
                index,
                parent,
                pos.x,
                pos.y,
                pos.z,
                collider.friction(),
                collider.restitution(),
                collider.density(),
                if collider.is_sensor() { 1 } else { 0 },
                collider.active_events().bits(),
                collider.collision_groups().memberships.bits(),
                collider.collision_groups().filter.bits(),
            );
            index += 1;
        }
        self.finish_collider_flush(index);
    }

    /// Flush the per-frame ForceReport to the arena's force_report region.
    ///
    /// Writes up to [`FORCE_REPORT_SLOTS`] ForceLawType contributions so Java can
    /// read which force types are active and how much force each contributed.
    pub fn flush_force_breakdown(&self, report: &crate::rapier::forces::ForceReport) {
        let mut count = 0u32;
        for (law_type, contrib) in &report.contributions {
            if count as usize >= FORCE_REPORT_SLOTS {
                break;
            }
            self.write_force_contribution(
                count,
                [
                    contrib.total_force.x,
                    contrib.total_force.y,
                    contrib.total_force.z,
                ],
                contrib.body_count,
                force_law_type_tag(law_type),
            );
            count += 1;
        }

        // Publish the count and zero the slots this report did not fill.
        self.finish_force_report(count);
    }

    /// Flush integration parameters into the arena's integration_params region.
    pub fn flush_integration_params(
        &self,
        dt: f64,
        solver_iterations: u32,
        ccd_substeps: u32,
        gravity: &rapier3d::prelude::Vector,
    ) {
        self.write_integration_params(
            dt,
            solver_iterations,
            ccd_substeps,
            [gravity.x, gravity.y, gravity.z],
        );
    }

    /// Flush the aggregate force summary into the arena's force_summary region.
    pub fn flush_force_report(
        &self,
        max_reynolds: f64,
        total_external_force: &crate::rapier::ffi::Vec3,
        total_drag_force: &crate::rapier::ffi::Vec3,
        drag_body_count: u32,
        ext_force_body_count: u32,
    ) {
        self.write_force_summary(
            max_reynolds,
            [
                total_external_force.x,
                total_external_force.y,
                total_external_force.z,
            ],
            [total_drag_force.x, total_drag_force.y, total_drag_force.z],
            drag_body_count,
            ext_force_body_count,
        );
    }

    /// Flush collision and contact-force events from the event handler to the
    /// arena event ring.
    ///
    /// Called after `world_step` so Java can read events zero-JNI.
    pub(crate) fn flush_events_from_handler(&self, events: &Arc<CollectingEventHandler>) {
        // Drain collision events
        let col_count = events.collision_event_count();
        for i in 0..col_count {
            if let Some(evt) = events.collision_event(i) {
                let collider1 = (evt.collider1 & 0xFFFF_FFFF) as u32;
                let collider2 = (evt.collider2 & 0xFFFF_FFFF) as u32;
                let started = evt.started.0 != 0;
                let sensor = evt.sensor.0 != 0;
                let removed = evt.removed.0 != 0;
                self.push_collision_event(started, collider1, collider2, sensor, removed);
            }
        }

        // Drain contact force events
        let cf_count = events.contact_force_event_count();
        for i in 0..cf_count {
            if let Some(evt) = events.contact_force_event(i) {
                let collider1 = (evt.collider1 & 0xFFFF_FFFF) as u32;
                let collider2 = (evt.collider2 & 0xFFFF_FFFF) as u32;
                self.push_contact_force_event(
                    collider1,
                    collider2,
                    evt.total_force.x,
                    evt.total_force.y,
                    evt.total_force.z,
                    evt.total_force_magnitude,
                    evt.max_force_direction.x,
                    evt.max_force_direction.y,
                    evt.max_force_direction.z,
                );
            }
        }

        // The ring may already contain events from an earlier flush. Publish the
        // actual pending count from the producer/consumer indices; using the
        // number of events this flush produced made a full ring appear empty and
        // hid dropped events.
        self.sync_event_count();
    }
}

// ---------------------------------------------------------------------------
// Command application (command protocol v3)
// ---------------------------------------------------------------------------

/// Apply one drained command, or describe why it was rejected.
///
/// A rejection never touches the body: the caller counts it and reports the
/// first one, so a host sees "this command did not happen" instead of a
/// plausible-looking but wrong result.  See [`CommandType`] for the argument
/// layout of each command.
fn apply_command(
    bodies: &mut rapier3d::prelude::RigidBodySet,
    index_map: &[Option<rapier3d::prelude::RigidBodyHandle>],
    command: &Command,
) -> Result<(), Rejection> {
    let Some(kind) = command.kind() else {
        return Err((
            ERR_UNSUPPORTED,
            "unknown shared arena command type; the command was not applied",
        ));
    };

    // Only the arguments the command consumes are validated: the rest of the
    // slot is whatever the host left there.
    if command.args[..kind.arg_count()]
        .iter()
        .any(|value| !value.is_finite())
    {
        return Err((
            ERR_INVALID_ARGUMENT,
            "shared arena command argument is not finite; the command was not applied",
        ));
    }

    let handle = index_map
        .get(command.body_index as usize)
        .copied()
        .flatten()
        .ok_or((
            ERR_NOT_FOUND,
            "shared arena command targets a body index that is not live; the command was not applied",
        ))?;
    let body = bodies.get_mut(handle).ok_or((
        ERR_NOT_FOUND,
        "shared arena command targets a body that no longer exists; the command was not applied",
    ))?;

    match kind {
        CommandType::AddForce => body.add_force(vec_arg(command, 0), true),
        CommandType::AddTorque => body.add_torque(vec_arg(command, 0), true),
        CommandType::SetVelocity => body.set_linvel(vec_arg(command, 0), true),
        CommandType::SetPose => {
            let position = vec_arg(command, 0);
            let quat = command.quat_at(3);
            // All-zero is the v2-compatible "keep the current rotation"
            // sentinel, i.e. `commandSetPose(index, x, y, z)` without an
            // orientation.
            let rotation = if quat == [0.0; 4] {
                *body.rotation()
            } else {
                unit_quat(quat)?
            };
            body.set_position(rapier3d::math::Pose::from_parts(position, rotation), true);
        }
        CommandType::ApplyImpulse => body.apply_impulse(vec_arg(command, 0), true),
        CommandType::ApplyTorqueImpulse => body.apply_torque_impulse(vec_arg(command, 0), true),
        CommandType::WakeUp => body.wake_up(true),
        CommandType::Sleep => body.sleep(),
        CommandType::SetRotation => {
            body.set_rotation(unit_quat(command.quat_at(0))?, true);
        }
        CommandType::SetGravityScale => body.set_gravity_scale(command.args[0], true),
        CommandType::SetLinearDamping => {
            if command.args[0] < 0.0 {
                return Err((
                    ERR_INVALID_ARGUMENT,
                    "linear damping must be >= 0; the command was not applied",
                ));
            }
            body.set_linear_damping(command.args[0]);
        }
        CommandType::SetAngularDamping => {
            if command.args[0] < 0.0 {
                return Err((
                    ERR_INVALID_ARGUMENT,
                    "angular damping must be >= 0; the command was not applied",
                ));
            }
            body.set_angular_damping(command.args[0]);
        }
        CommandType::AddForceAtPoint => {
            body.add_force_at_point(vec_arg(command, 0), vec_arg(command, 3), true);
        }
        CommandType::SetRotationAxisAngle => {
            let axis_angle = vec_arg(command, 0);
            let angle = axis_angle.length();
            // A vector of magnitude ~0 is the identity rotation, not a no-op:
            // "set the orientation to the reference one" is a request, and
            // ignoring it would leave the body in an orientation nobody asked
            // for.
            let rotation = if angle > 1e-12 {
                rapier3d::math::Rotation::from_axis_angle(axis_angle / angle, angle)
            } else {
                rapier3d::math::Rotation::from_xyzw(0.0, 0.0, 0.0, 1.0)
            };
            body.set_rotation(rotation, true);
        }
        CommandType::SetAngularVelocity => body.set_angvel(vec_arg(command, 0), true),
        CommandType::ApplyImpulseAtPoint => {
            body.apply_impulse_at_point(vec_arg(command, 0), vec_arg(command, 3), true);
        }
    }

    Ok(())
}

/// `a<offset>..a<offset+2>` as a rapier vector.
fn vec_arg(command: &Command, offset: usize) -> rapier3d::math::Vector {
    let value = command.vec_at(offset);
    rapier3d::math::Vector::new(value[0], value[1], value[2])
}

/// Decode an `(x, y, z, w)` quaternion and require it to be unit-length.
///
/// Normalising instead would silently accept a protocol-v2 axis-angle vector
/// (the old meaning of command 8) and turn it into an unrelated orientation, so
/// anything outside [`QUAT_NORM_TOLERANCE`] is rejected.
fn unit_quat(value: [f64; 4]) -> Result<rapier3d::math::Rotation, Rejection> {
    let norm_sq =
        value[0] * value[0] + value[1] * value[1] + value[2] * value[2] + value[3] * value[3];
    if !norm_sq.is_finite() || (norm_sq.sqrt() - 1.0).abs() > QUAT_NORM_TOLERANCE {
        return Err((
            ERR_INVALID_ARGUMENT,
            "shared arena quaternion must be unit-length \
             (axis-angle vectors use command 13); the command was not applied",
        ));
    }
    Ok(quat_to_rapier(Quat {
        i: value[0],
        j: value[1],
        k: value[2],
        w: value[3],
    }))
}
