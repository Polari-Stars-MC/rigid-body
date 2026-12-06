//! `shared_arena::ring` submodule — lock-free SPSC command ring (Java→Rust)
//! and event ring (Rust→Java), plus the `flush_events_from_handler` bridge
//! from [`crate::rapier::events::CollectingEventHandler`].
//!
//! Split out of the original 1028-line `shared_arena.rs` per OPTIMIZATION.md
//! §N5.  Memory orderings here are the load-bearing bit: command drains use
//! plain `read_unaligned` (Java has already published with `Release` on its
//! `cmd_write` index bump, and Rust reads after observing a non-zero
//! `OFF_CMD_WRITE`); event pushes use `Release` on `event_write` and `Acquire`
//! on `event_read`.  Miri should re-validate the SPSC tests after any change
//! to this file — see OPTIMIZATION.md §4 risk note.

use std::sync::atomic::Ordering;

use rapier3d::math::{Pose, Rotation, Vector};
use rapier3d::prelude::{RigidBodyHandle, RigidBodySet};

use super::{
    CMD_ARG_COUNT, CMD_ARG_STRIDE, CMD_OFF_ARG0, CMD_OFF_BODY, CMD_OFF_TYPE, Command, CommandType,
    EVENT_SLOT_STRIDE, MPS_CMD_HOST_PROTOCOL_SHIFT, MPS_CMD_PROTOCOL_VERSION,
    MPS_CORE_CMD_SLOT_STRIDE, OFF_CMD_REJECTED, OFF_CMD_WRITE, OFF_FLAGS, QUAT_NORM_TOLERANCE,
};
use crate::rapier::error::{
    ERR_CAPACITY, ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_UNSUPPORTED, set_error,
};
use crate::rapier::ffi::{Quat, quat_to_rapier};

impl super::SharedPhysicsArena {
    // -----------------------------------------------------------------------
    // Command ring (Java writes, Rust reads)
    // -----------------------------------------------------------------------

    fn cmd_slot_ptr(&self, index: u32) -> *mut u8 {
        let wrapped = index % self.max_commands;
        unsafe {
            self.ptr
                .add(self.cmd_ring_offset + wrapped as usize * MPS_CORE_CMD_SLOT_STRIDE as usize)
        }
    }

    /// The command-protocol version the host declared in header `flags`.
    ///
    /// `0` means "the host never declared one" — a v2 host, or a host that
    /// forgot the handshake.  See [`super::MPS_CMD_PROTOCOL_VERSION`].
    pub fn host_protocol(&self) -> u32 {
        self.header_u32(OFF_FLAGS) >> MPS_CMD_HOST_PROTOCOL_SHIFT
    }

    /// Commands the drain rejected since the arena was created.
    ///
    /// A rejected command is always reported through the error slot as well, but
    /// only the first one per step names a message; this counter covers the
    /// rest and survives a later successful `world_step` clearing the slot.
    pub fn rejected_commands(&self) -> u32 {
        self.header_u32(OFF_CMD_REJECTED)
    }

    /// Number of commands the host has written and not yet been drained by a
    /// step.  `world_step` uses it to skip the arena-index rebuild on a frame
    /// with nothing to apply.
    pub fn pending_command_count(&self) -> u32 {
        self.header_u32(OFF_CMD_WRITE)
    }

    /// Account for one rejected command.
    ///
    /// `Ordering::Relaxed` matches the event-drop counter: this is a diagnostic
    /// tally, not a synchronisation edge, and the host reads it after the step
    /// that incremented it.
    pub(super) fn note_rejected_command(&self) {
        self.bump_header_u32(OFF_CMD_REJECTED, 1);
    }

    /// Drain all pending commands from the command ring.
    ///
    /// Called at the beginning of `world_step`; the caller validates and applies
    /// each [`Command`] (see `crate::rapier::world::apply_arena_command`).
    ///
    /// Protocol: Java (sole producer) writes a command slot and then bumps the
    /// write index at header offset `OFF_CMD_WRITE`; Rust (sole consumer)
    /// drains `[0, write)` here and resets the write index to 0.
    pub fn drain_commands(&self) -> Vec<Command> {
        let mut commands = Vec::new();
        // Clamp to ring capacity: a buggy/overflowing producer must not make
        // us read past the command ring into the event ring. The overflow is
        // still reported so commands cannot disappear silently.
        let requested = self.header_u32(OFF_CMD_WRITE);
        if requested > self.max_commands {
            set_error(
                ERR_CAPACITY,
                "shared arena command ring overflow; excess commands were discarded",
            );
        }
        let write = requested.min(self.max_commands);

        for read in 0..write {
            let slot = self.cmd_slot_ptr(read);
            let cmd_type = unsafe { (slot.add(CMD_OFF_TYPE) as *const u32).read_unaligned() };
            let body_index = unsafe { (slot.add(CMD_OFF_BODY) as *const u32).read_unaligned() };
            let mut args = [0.0f64; CMD_ARG_COUNT];
            for (index, arg) in args.iter_mut().enumerate() {
                *arg = unsafe {
                    (slot.add(CMD_OFF_ARG0 + index * CMD_ARG_STRIDE) as *const f64).read_unaligned()
                };
            }

            commands.push(Command {
                cmd_type,
                body_index,
                args,
            });
        }

        // Reset the write index: every drained frame starts with an empty ring.
        self.set_header_u32(OFF_CMD_WRITE, 0);

        commands
    }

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
        bodies: &mut RigidBodySet,
        index_map: &[Option<RigidBodyHandle>],
    ) {
        let commands = self.drain_commands();
        if commands.is_empty() {
            return;
        }

        let protocol = self.host_protocol();
        if protocol != MPS_CMD_PROTOCOL_VERSION {
            // The whole batch is rejected.  Applying it would mean reading a v2
            // slot layout with v3 offsets, i.e. inventing forces and poses out
            // of whatever bytes happen to sit there.
            for _ in 0..commands.len() {
                self.note_rejected_command();
            }
            set_error(
                ERR_UNSUPPORTED,
                "shared arena command protocol mismatch: the host must write its \
                 command-protocol version into header flags bits 16..32 \
                 (MPS_CMD_PROTOCOL_VERSION); the batch was not applied",
            );
            return;
        }

        let mut first: Option<(u32, &'static str)> = None;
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

    // -----------------------------------------------------------------------
    // Event ring (Rust writes, Java reads)
    // -----------------------------------------------------------------------

    fn event_slot_ptr(&self, index: u32) -> *mut u8 {
        let wrapped = index % self.max_events;
        unsafe {
            self.ptr
                .add(self.event_ring_offset + wrapped as usize * EVENT_SLOT_STRIDE as usize)
        }
    }

    /// Push a collision event to the event ring.
    pub fn push_collision_event(
        &self,
        started: bool,
        collider1: u32,
        collider2: u32,
        sensor: bool,
        removed: bool,
    ) {
        let write = self.event_write.load(Ordering::Relaxed);
        let read = self.event_read.load(Ordering::Acquire);

        // Ring full check
        if write.wrapping_sub(read) >= self.max_events {
            // A full ring is a throughput signal, not a failed step: count the
            // drop and let the host read the counter. Leaving ERR_CAPACITY in
            // the error slot would make a successful world_step look failed.
            self.dropped_events.fetch_add(1, Ordering::Relaxed);
            return; // drop event (ring full)
        }

        let slot = self.event_slot_ptr(write);

        let flags: u32 = if sensor { 1 } else { 0 } | if removed { 2 } else { 0 };

        unsafe {
            (slot as *mut u32).write_unaligned(if started { 0 } else { 1 });
            (slot.add(4) as *mut u32).write_unaligned(collider1);
            (slot.add(8) as *mut u32).write_unaligned(collider2);
            (slot.add(12) as *mut u32).write_unaligned(flags);
            // Zero out force fields
            (slot.add(16) as *mut f64).write_unaligned(0.0);
            (slot.add(24) as *mut f64).write_unaligned(0.0);
            (slot.add(32) as *mut f64).write_unaligned(0.0);
            (slot.add(40) as *mut f64).write_unaligned(0.0);
            (slot.add(48) as *mut f64).write_unaligned(0.0);
            (slot.add(56) as *mut f64).write_unaligned(0.0);
        }

        self.event_write
            .store(write.wrapping_add(1), Ordering::Release);
        // Update header event count
        let count = write.wrapping_add(1).wrapping_sub(read);
        self.set_header_u32(40, count.min(self.max_events));
    }

    /// Push a contact force event to the event ring.
    pub fn push_contact_force_event(
        &self,
        collider1: u32,
        collider2: u32,
        total_force_x: f64,
        total_force_y: f64,
        total_force_z: f64,
        total_force_mag: f64,
        max_force_x: f64,
        max_force_y: f64,
        _max_force_z: f64,
    ) {
        let write = self.event_write.load(Ordering::Relaxed);
        let read = self.event_read.load(Ordering::Acquire);

        if write.wrapping_sub(read) >= self.max_events {
            self.dropped_events.fetch_add(1, Ordering::Relaxed);
            return;
        }

        let slot = self.event_slot_ptr(write);

        unsafe {
            (slot as *mut u32).write_unaligned(2); // ContactForce
            (slot.add(4) as *mut u32).write_unaligned(collider1);
            (slot.add(8) as *mut u32).write_unaligned(collider2);
            (slot.add(12) as *mut u32).write_unaligned(0);
            (slot.add(16) as *mut f64).write_unaligned(total_force_x);
            (slot.add(24) as *mut f64).write_unaligned(total_force_y);
            (slot.add(32) as *mut f64).write_unaligned(total_force_z);
            (slot.add(40) as *mut f64).write_unaligned(total_force_mag);
            (slot.add(48) as *mut f64).write_unaligned(max_force_x);
            (slot.add(56) as *mut f64).write_unaligned(max_force_y);
        }

        self.event_write
            .store(write.wrapping_add(1), Ordering::Release);
        let count = write.wrapping_add(1).wrapping_sub(read);
        self.set_header_u32(40, count.min(self.max_events));
    }

    /// Reset event ring (called after Java drains events).
    pub fn reset_event_ring(&self) {
        let write = self.event_write.load(Ordering::Relaxed);
        self.event_read.store(write, Ordering::Release);
        self.set_header_u32(40, 0);
    }

    // -----------------------------------------------------------------------
    // Full flush after world_step
    // -----------------------------------------------------------------------

    /// Flush collision and contact-force events from the event handler to the arena event ring.
    ///
    /// Called after `world_step` so Java can read events zero-JNI.
    pub(crate) fn flush_events_from_handler(
        &self,
        events: &std::sync::Arc<crate::rapier::events::CollectingEventHandler>,
    ) {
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

        // The ring may already contain events from an earlier flush. Publish
        // the actual pending count from the producer/consumer indices; using
        // `evt_count` here made a full ring appear empty and hid dropped events.
        let write = self.event_write.load(Ordering::Acquire);
        let read = self.event_read.load(Ordering::Acquire);
        self.set_header_u32(40, write.wrapping_sub(read).min(self.max_events));
    }
}

// ---------------------------------------------------------------------------
// Command application (command protocol v3)
// ---------------------------------------------------------------------------

/// Apply one drained command, or describe why it was rejected.
///
/// A rejection never touches the body: the caller counts it and reports the
/// first one, so a host sees "this command did not happen" instead of a
/// plausible-looking but wrong result.  See [`super::CommandType`] for the
/// argument layout of each command.
fn apply_command(
    bodies: &mut RigidBodySet,
    index_map: &[Option<RigidBodyHandle>],
    command: &Command,
) -> Result<(), (u32, &'static str)> {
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
            body.set_position(Pose::from_parts(position, rotation), true);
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
                Rotation::from_axis_angle(axis_angle / angle, angle)
            } else {
                Rotation::from_xyzw(0.0, 0.0, 0.0, 1.0)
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
fn vec_arg(command: &Command, offset: usize) -> Vector {
    let value = command.vec_at(offset);
    Vector::new(value[0], value[1], value[2])
}

/// Decode an `(x, y, z, w)` quaternion and require it to be unit-length.
///
/// Normalising instead would silently accept a protocol-v2 axis-angle vector
/// (the old meaning of command 8) and turn it into an unrelated orientation, so
/// anything outside [`QUAT_NORM_TOLERANCE`] is rejected.
fn unit_quat(value: [f64; 4]) -> Result<Rotation, (u32, &'static str)> {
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
