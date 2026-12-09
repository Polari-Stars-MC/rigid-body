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

use std::ffi::c_void;

use std::sync::Arc;

use mps_arena::header::{
    BODY_SLOT_FLAGS_OFFSET, COLLIDER_SLOT_FLAGS_OFFSET, FORCE_REPORT_SLOTS, JOINT_FLAG_ENABLED,
    JOINT_FLAG_VALID, OFF_BODY_COUNT, OFF_COLLIDER_COUNT, OFF_COLLIDER_SLOT_STRIDE,
    OFF_COLLIDER_SLOTS, OFF_FRAME_GENERATION, OFF_JOINT_COUNT, OFF_JOINT_FLAGS, OFF_JOINT_RESERVED,
    OFF_JOINT_SLOT_STRIDE, OFF_JOINT_SLOTS,
};
use mps_arena::{Command, CommandType, QUAT_NORM_TOLERANCE};
use mps_mode_abi::publish::{
    COLLIDER_TAIL_OFFSET, FLAVOUR_RIGID_BODIES, JOINT_TAIL_OFFSET, MpsBodySlotV1,
    MpsColliderSlotV1, MpsJointSlotV1, MpsPublisherConfigV1, MpsPublisherHostV1,
    PUBLISH_SPLIT_LAYOUT, PUBLISHER_ABI_VERSION,
};

use super::{MPS_CORE_BODY_SLOT_STRIDE, MPS_CORE_HEADER_SIZE, SharedPhysicsArena};
use crate::rapier::error::{
    ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_UNSUPPORTED, ffi_guard, set_error,
};
use crate::rapier::events::CollectingEventHandler;
use crate::rapier::ffi::{
    Quat, force_law_type_tag, pack_impulse_joint_handle, pack_rigid_body_handle, quat_to_rapier,
};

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
    ///
    /// Each body writes two records:
    ///
    /// - the **hot slot** (`MPS_CORE_BODY_SLOT_STRIDE`, 128 bytes): generation,
    ///   pose, both velocities, the body kind/sleeping words, `user_data` and the
    ///   orientation quaternion at 96..128. This is the record a per-frame loop
    ///   reads, and the rotation is appended after every pre-existing field, so
    ///   widening the slot moved no offset a host already reads.
    /// - the **cold record** (`MPS_CORE_BODY_COLD_SLOT_STRIDE`, 64 bytes, in the
    ///   optional region laid out last): mass, inverse mass, both dampings, the
    ///   gravity scale, the locked-axes bits and the CCD/enabled flags. Every one
    ///   of them is read off the body itself — nothing is invented here — and
    ///   `inv_mass` is `1 / mass` (`0` for a body with no mass, such as a fixed
    ///   body) because the fork exposes no inverse-mass accessor.
    pub fn flush_all_bodies(&self, bodies: &rapier3d::prelude::RigidBodySet) {
        self.flush_hot_body_slots(bodies);
        self.flush_all_body_side_records(bodies);
    }

    /// Write the hot slot of every body, then publish the count; answers the count.
    ///
    /// Split out of [`Self::flush_all_bodies`] so the delegate publication path
    /// ([`Self::publish_body_slots_through_library`]) can have the hot slots
    /// written by the library while the side records stay here: the publisher
    /// contract does not carry the cold records or the handle map yet, and this
    /// split is the one place that says so.
    pub fn flush_hot_body_slots(&self, bodies: &rapier3d::prelude::RigidBodySet) -> u32 {
        let mut index = 0u32;
        for (_handle, body) in bodies.iter() {
            if index >= self.max_bodies() {
                break;
            }
            self.flush_hot_body_slot(index, body);
            index += 1;
        }

        // Publish the count and reclaim the slots this flush did not fill.
        self.finish_body_flush(index);
        index
    }

    /// Write the body handle map and the body cold record of every body, then
    /// publish the cold count.
    ///
    /// These are the two per-body regions the publisher contract does **not**
    /// carry ([`mps_mode_abi::publish`]), so a host that delegates the hot slots
    /// to a library keeps them here — in-tree, read from the same world — until a
    /// later contract version can describe them. The bytes are exactly the ones
    /// [`Self::flush_all_bodies`] has always published; only the order between
    /// the two disjoint regions changed.
    pub fn flush_all_body_side_records(&self, bodies: &rapier3d::prelude::RigidBodySet) {
        let mut index = 0u32;
        for (handle, body) in bodies.iter() {
            if index >= self.max_bodies() {
                break;
            }

            // Write body handle map (arena index → Rapier handle). The same
            // packing is published in the cold record, so a host can tell which
            // body the cold fields belong to without walking the hot slot.
            let handle_raw = pack_rigid_body_handle(handle);
            self.write_body_handle(index, handle_raw);
            self.flush_cold_record(index, handle_raw, body);

            index += 1;
        }

        self.finish_body_cold_flush(index);
    }

    /// Write one body's hot slot: the record a per-frame loop reads.
    ///
    /// One field table for both publication paths: the in-tree loop and the
    /// record the library publishes are filled here and in [`fill_body_record`],
    /// and the two are pinned to each other by
    /// `mps-test`'s byte-identity test. The body kind goes through
    /// [`body_type_tag`], so the mapping exists once.
    fn flush_hot_body_slot(&self, index: u32, body: &rapier3d::prelude::RigidBody) {
        let pos = body.translation();
        let vel = body.linvel();
        let angvel = body.angvel();
        let rotation = body.rotation();

        self.flush_body(
            index,
            pos.x,
            pos.y,
            pos.z,
            vel.x,
            vel.y,
            vel.z,
            angvel.x,
            angvel.y,
            angvel.z,
            body_type_tag(body),
            u32::from(body.is_sleeping()),
            (body.user_data & 0xFFFF_FFFF_FFFF_FFFF) as u64,
            rotation.x,
            rotation.y,
            rotation.z,
            rotation.w,
        );
    }

    /// Write one body's cold record: the fields a per-frame loop almost never
    /// reads.
    ///
    /// `mass()` is the collider-derived mass the solver uses (0 for a fixed
    /// body), so the published inverse mass follows from it instead of from a
    /// second engine call.
    fn flush_cold_record(&self, index: u32, handle_raw: u64, body: &rapier3d::prelude::RigidBody) {
        let mass = body.mass();
        self.flush_body_cold(
            index,
            handle_raw,
            mass,
            if mass > 0.0 { 1.0 / mass } else { 0.0 },
            body.linear_damping(),
            body.angular_damping(),
            body.gravity_scale(),
            u32::from(body.locked_axes().bits()),
            body.is_ccd_enabled(),
            body.is_enabled(),
        );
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
            // One field table for both publication paths: this loop and the record
            // the library publishes both read the collider through
            // [`collider_fields`], so a field added to the record is added here too
            // instead of drifting.
            let fields = collider_fields(collider);
            self.flush_collider(
                index,
                fields.parent_body_index,
                fields.position[0],
                fields.position[1],
                fields.position[2],
                fields.friction,
                fields.restitution,
                fields.density,
                fields.sensor,
                fields.active_events,
                fields.memberships,
                fields.filter,
            );
            index += 1;
        }
        self.finish_collider_flush(index);
    }

    /// Flush every impulse joint into the arena's joint region, one 128-byte
    /// record per joint (the field table is in [`super`]'s module docs).
    ///
    /// Records are published in `ImpulseJointSet::iter()` order; the count goes
    /// into header `joint_count` and only the shrunken tail is reclaimed, the
    /// same rule the body and collider flushes follow. The flush stops at the
    /// arena's joint capacity, so the published count can never point past the
    /// region.
    ///
    /// # What is published
    ///
    /// - `handle`: [`pack_impulse_joint_handle`], i.e. the same packing the body
    ///   handle map uses for a body handle.
    /// - `kind`: the joint kind, on the published `JointTypeDesc` numbering (the
    ///   numbers `joint_builder_create` accepts, so a host reads one table for
    ///   both directions). It is derived from the joint's locked-axes mask:
    ///
    ///   ```text
    ///   kind  joint      locked-axes mask
    ///   0     Fixed      LIN_X|LIN_Y|LIN_Z|ANG_X|ANG_Y|ANG_Z
    ///   1     Revolute   LIN_X|LIN_Y|LIN_Z|ANG_Y|ANG_Z
    ///   2     Prismatic  LIN_Y|LIN_Z|ANG_X|ANG_Y|ANG_Z
    ///   3     Rope       (none)
    ///   5     Spherical  LIN_X|LIN_Y|LIN_Z
    ///   6     Wheel      LIN_X|LIN_Z|ANG_Z
    ///   7     Generic    any other mask (a `generic_joint_builder_*` joint)
    ///   ```
    ///
    ///   `4` (Spring) is **never** published: a spring joint is built on the same
    ///   empty locked-axes mask as a rope joint, so the two are indistinguishable
    ///   from a record and both report `3`. The record is a summary, not the
    ///   joint: use the joint FFI getters when the exact identity matters.
    /// - `flags` bit 0: the joint is enabled (`JointEnabled::Enabled`); bit 1 is
    ///   added by the shared writer.
    /// - `body1` / `body2`: [`pack_rigid_body_handle`] — the arena-handle
    ///   encoding the existing body handle map publishes — or `0` for a side
    ///   attached to the world.
    /// - `anchor1` / `anchor2`: the joint frames' translations in body-local
    ///   space (`local_frame1/2.translation`).
    /// - `impulse`: the **linear-axis** part of the impulse the fork's solver
    ///   wrote back for this step, `joint.impulses[0..3]` in the fork's axis
    ///   order (`LIN_X, LIN_Y, LIN_Z`). This fork stores a joint's impulses as
    ///   one `SpatialVector` per axis — a six-element array in 3D — of which the
    ///   last three (`ANG_X, ANG_Y, ANG_Z`) are **not** published: the approved
    ///   record has room for a single 3-vector. Nothing is invented here: an axis
    ///   the solver left alone is whatever the fork stored for it, which is zero
    ///   for a joint that did not act along that axis this step. Read the angular
    ///   components through the FFI joint getters (or a later record version).
    /// - `dof_count`: the degrees of freedom the joint leaves **free**, derived
    ///   from the same mask as `6 - popcount(locked_axes)`:
    ///
    ///   ```text
    ///   kind      dof_count
    ///   Fixed     0
    ///   Revolute  1
    ///   Prismatic 1
    ///   Spherical 3
    ///   Wheel     3   (LIN_Y and ANG_X are free, LIN_Y is coupled to the
    ///                  suspension motor — see the note below)
    ///   Rope      6   (empty mask; the rope's distance coupling is not
    ///                  subtracted)
    ///   Generic   6 - popcount(mask)
    ///   ```
    ///
    ///   Coupled axes are **not** subtracted, so a rope/spring or wheel joint can
    ///   report one more than its effective mobility. The number is a
    ///   mask-derived summary, not a mobility solver answer.
    pub fn flush_all_joints(&self, joints: &rapier3d::prelude::ImpulseJointSet) {
        let mut index = 0u32;
        for (handle, joint) in joints.iter() {
            if index >= self.max_joints() {
                break;
            }
            // One field table for both publication paths, exactly like the collider
            // flush above: this loop and the library's record both read the joint
            // through [`joint_fields`].
            let fields = joint_fields(handle, joint);
            self.flush_joint(
                index,
                fields.handle,
                fields.kind,
                fields.flags,
                fields.body1,
                fields.body2,
                fields.anchor1,
                fields.anchor2,
                fields.impulse,
                fields.dof_count,
            );
            index += 1;
        }

        // Publish the count and reclaim the records this flush did not fill.
        self.finish_joint_flush(index);
    }

    /// Flush the per-frame ForceReport to the arena's force_report region.    ///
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
// Collider and joint field tables: one reading per record, two writers
// ---------------------------------------------------------------------------
//
// The in-tree flush loops and the record-driven publisher both publish the
// collider and joint regions, and they must publish the *same* bytes. The way to
// keep two writers honest is not to write the field table twice: each record is
// read once here, and the two paths differ only in how the same numbers reach the
// slot — `Arena::flush_collider` / `Arena::flush_joint` for the in-tree path, the
// record's opaque tail for the library path. `mps-test`'s byte-identity tests pin
// the two, so a field added in one place fails the build or the test instead of
// drifting.

/// Bytes of the collider slot's payload: everything the host owns, from the byte
/// behind the seqlock generation up to the flags word.
const COLLIDER_TAIL_BYTES: usize = COLLIDER_SLOT_FLAGS_OFFSET - COLLIDER_TAIL_OFFSET;

/// Bytes of the joint record's payload: the shared prefix in front of the flags
/// word, then everything behind it up to the reserved tail, which the shared writer
/// publishes as zero.
const JOINT_TAIL_BYTES: usize =
    (OFF_JOINT_FLAGS - JOINT_TAIL_OFFSET) + (OFF_JOINT_RESERVED - OFF_JOINT_FLAGS - 4);

/// Tail byte index of the first joint word behind the flags word.
const JOINT_TAIL_AFTER_FLAGS: usize = OFF_JOINT_FLAGS - JOINT_TAIL_OFFSET;

/// The collider fields both publication paths read off one collider.
struct ColliderFields {
    parent_body_index: u32,
    position: [f64; 3],
    friction: f64,
    restitution: f64,
    density: f64,
    sensor: u32,
    active_events: u32,
    memberships: u32,
    filter: u32,
}

impl ColliderFields {
    /// The collider slot's payload bytes, in slot order.
    ///
    /// Tail byte `n` is slot byte `n + COLLIDER_TAIL_OFFSET`, and the offsets below
    /// are the collider-slot table's (`mps_arena::header`): parent index at 0, its
    /// reserved word at 4 (published as zero), the pose at 8, the three material
    /// words at 32/40/48, and the four collider words at 56..72.
    fn tail(&self) -> [u8; COLLIDER_TAIL_BYTES] {
        let mut tail = [0u8; COLLIDER_TAIL_BYTES];
        put_u32(&mut tail, 0, self.parent_body_index);
        // 4..8 stays zero: the collider slot's reserved word.
        put_f64(&mut tail, 8, self.position[0]);
        put_f64(&mut tail, 16, self.position[1]);
        put_f64(&mut tail, 24, self.position[2]);
        put_f64(&mut tail, 32, self.friction);
        put_f64(&mut tail, 40, self.restitution);
        put_f64(&mut tail, 48, self.density);
        put_u32(&mut tail, 56, self.sensor);
        put_u32(&mut tail, 60, self.active_events);
        put_u32(&mut tail, 64, self.memberships);
        put_u32(&mut tail, 68, self.filter);
        tail
    }
}

/// The joint fields both publication paths read off one joint.
struct JointFields {
    handle: u64,
    kind: u32,
    /// The payload's own flags word, including the "this record holds a published
    /// joint" bit the shared writer publishes. Both paths publish this same word:
    /// `Arena::flush_joint` ORs the bit in again (idempotently) and the record hands
    /// it over unchanged, so the two agree without either path reconstructing it.
    flags: u32,
    body1: u64,
    body2: u64,
    anchor1: [f64; 3],
    anchor2: [f64; 3],
    impulse: [f64; 3],
    dof_count: u32,
}

impl JointFields {
    /// The joint record's payload bytes, in record order.
    ///
    /// Tail byte `n < JOINT_TAIL_AFTER_FLAGS` is slot byte `n + JOINT_TAIL_OFFSET`
    /// (the shared prefix in front of the flags word); from there on, tail byte `n`
    /// is slot byte `n + JOINT_TAIL_OFFSET + 4`, which is what "the tail fills the
    /// region across the flags word" means. The offsets are the joint-record
    /// table's: handle at 0, kind at 8, both bodies at 12/20, both anchors at
    /// 28/52, the impulse at 76 and the degree count at 100.
    fn tail(&self) -> [u8; JOINT_TAIL_BYTES] {
        let mut tail = [0u8; JOINT_TAIL_BYTES];
        put_u64(&mut tail, 0, self.handle);
        put_u32(&mut tail, 8, self.kind);
        put_u64(&mut tail, JOINT_TAIL_AFTER_FLAGS, self.body1);
        put_u64(&mut tail, JOINT_TAIL_AFTER_FLAGS + 8, self.body2);
        for (component, value) in self.anchor1.into_iter().enumerate() {
            put_f64(
                &mut tail,
                JOINT_TAIL_AFTER_FLAGS + 16 + component * 8,
                value,
            );
        }
        for (component, value) in self.anchor2.into_iter().enumerate() {
            put_f64(
                &mut tail,
                JOINT_TAIL_AFTER_FLAGS + 40 + component * 8,
                value,
            );
        }
        for (component, value) in self.impulse.into_iter().enumerate() {
            put_f64(
                &mut tail,
                JOINT_TAIL_AFTER_FLAGS + 64 + component * 8,
                value,
            );
        }
        put_u32(&mut tail, JOINT_TAIL_AFTER_FLAGS + 88, self.dof_count);
        tail
    }
}

/// Read one collider into the field table both writers publish.
fn collider_fields(collider: &rapier3d::prelude::Collider) -> ColliderFields {
    let pos = collider.translation();
    ColliderFields {
        // A collider with no parent publishes `u32::MAX`, the "no parent" word the
        // published collider-slot table names.
        parent_body_index: collider.parent().map_or(u32::MAX, |h| h.into_raw_parts().0),
        position: [pos.x, pos.y, pos.z],
        friction: collider.friction(),
        restitution: collider.restitution(),
        density: collider.density(),
        sensor: if collider.is_sensor() { 1 } else { 0 },
        active_events: collider.active_events().bits(),
        memberships: collider.collision_groups().memberships.bits(),
        filter: collider.collision_groups().filter.bits(),
    }
}

/// Read one joint into the field table both writers publish.
fn joint_fields(
    handle: rapier3d::prelude::ImpulseJointHandle,
    joint: &rapier3d::prelude::ImpulseJoint,
) -> JointFields {
    let data = &joint.data;
    let frame1 = data.local_frame1.translation;
    let frame2 = data.local_frame2.translation;
    let mut flags = if matches!(data.enabled, rapier3d::prelude::JointEnabled::Enabled) {
        JOINT_FLAG_ENABLED
    } else {
        0
    };
    flags |= JOINT_FLAG_VALID;
    JointFields {
        handle: pack_impulse_joint_handle(handle),
        kind: joint_kind_tag(data),
        flags,
        body1: pack_rigid_body_handle(joint.body1()),
        body2: pack_rigid_body_handle(joint.body2()),
        anchor1: [frame1.x, frame1.y, frame1.z],
        anchor2: [frame2.x, frame2.y, frame2.z],
        // Linear-axis components only; see `flush_all_joints`' doc comment.
        impulse: [joint.impulses[0], joint.impulses[1], joint.impulses[2]],
        dof_count: joint_dof_count(data),
    }
}

/// Place one `u32` into a record tail, in the arena's native byte order.
fn put_u32(tail: &mut [u8], at: usize, value: u32) {
    tail[at..at + 4].copy_from_slice(&value.to_ne_bytes());
}

/// Place one `u64` into a record tail, in the arena's native byte order.
fn put_u64(tail: &mut [u8], at: usize, value: u64) {
    tail[at..at + 8].copy_from_slice(&value.to_ne_bytes());
}

/// Place one `f64` into a record tail as its bit pattern, like every other
/// payload word in this arena.
fn put_f64(tail: &mut [u8], at: usize, value: f64) {
    tail[at..at + 8].copy_from_slice(&value.to_bits().to_ne_bytes());
}

// ---------------------------------------------------------------------------
// Joint records: kind tag and degree-of-freedom count
// ---------------------------------------------------------------------------

/// The published kind tag of a joint, derived from its locked-axes mask.
///
/// The numbers are `JointTypeDesc`'s (0 Fixed, 1 Revolute, 2 Prismatic, 3 Rope,
/// 4 Spring, 5 Spherical, 6 Wheel), the same table `joint_builder_create` takes,
/// so a host reads and writes one numbering. `7` is "generic": a joint built from
/// an arbitrary mask (`generic_joint_builder_*`). `4` is never produced — a
/// spring joint shares the rope joint's empty mask — see [`
/// super::SharedPhysicsArena::flush_all_joints`].
fn joint_kind_tag(data: &rapier3d::prelude::GenericJoint) -> u32 {
    use rapier3d::prelude::JointAxesMask;
    // A wheel joint is the one kind of the published table that has no `as_*`
    // conversion in the fork, so it is recognized by its locked-axes mask.
    let wheel_axes = JointAxesMask::LIN_X | JointAxesMask::LIN_Z | JointAxesMask::ANG_Z;
    if data.as_fixed().is_some() {
        0
    } else if data.as_revolute().is_some() {
        1
    } else if data.as_prismatic().is_some() {
        2
    } else if data.as_rope().is_some() {
        3
    } else if data.as_spherical().is_some() {
        5
    } else if data.locked_axes == wheel_axes {
        6
    } else {
        7
    }
}

/// Degrees of freedom a joint leaves free: `6 - popcount(locked_axes)` in 3D.
///
/// Derived from the mask, not from an analytical mobility, so coupled axes are
/// not subtracted (a rope/spring joint reports 6, a wheel joint 3). See
/// [`super::SharedPhysicsArena::flush_all_joints`] for the per-kind table.
fn joint_dof_count(data: &rapier3d::prelude::GenericJoint) -> u32 {
    const SPATIAL_DOF: u32 = 6;
    SPATIAL_DOF.saturating_sub(data.locked_axes.bits().count_ones())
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

// ---------------------------------------------------------------------------
// The record-driven publisher: the host half of contract v3
// ---------------------------------------------------------------------------
//
// `mps-arena` exports `mps_arena_publish_frame_v1`, which runs a whole
// publication frame from plain records. This section is the only place that
// *fills* those records: it reads a `RigidBodySet`, a `ColliderSet` and an
// `ImpulseJointSet` and turns each record into the one the contract documents, so
// the library never has to know what a rapier body, collider or joint is.
// Everything else the library needs — slot addressing, the seqlock window, the
// changed bit, the three counts, the frame counter — stays there.
//
// Every record this section builds must publish the same bytes as the in-tree
// writer, and the `mps-test` mirror asserts it for all three regions
// (`the_library_publishes_the_same_*_bytes_as_the_in_tree_writer` in
// `rapier/shared_arena`'s tests). A field added to a record is therefore added on
// both paths, or the tests fail instead of the two drifting apart.
//
// The collider and joint records are *entirely* opaque to the library: this file
// fills their tails from the field tables in this module ([`collider_fields`],
// [`joint_fields`]), which are the same tables the in-tree flushes use.

/// Bytes of the rigid-body flavour's tail: the orientation, four `f64` in
/// `(x, y, z, w)` order.
///
/// The rigid-body slot keeps it at offset 96, immediately behind the shared
/// prefix, and the flags word follows at 128 — so the tail exactly fills the gap
/// between the prefix and the flags word, which is why the tail rule of the
/// contract reproduces the in-tree bytes.
const ORIENTATION_TAIL_BYTES: usize = 4 * core::mem::size_of::<f64>();

/// The wire encoding of a body kind, in the numbering the body-slot table uses.
///
/// One mapping for both publication paths: the in-tree flush and the publisher
/// record both go through this function.
fn body_type_tag(body: &rapier3d::prelude::RigidBody) -> u32 {
    match body.body_type() {
        rapier3d::prelude::RigidBodyType::Dynamic => 0u32,
        rapier3d::prelude::RigidBodyType::Fixed => 1u32,
        rapier3d::prelude::RigidBodyType::KinematicVelocityBased => 2u32,
        rapier3d::prelude::RigidBodyType::KinematicPositionBased => 3u32,
        // Upstream v0.36 soft-body proxy: reported as dynamic, matching
        // `RigidBodyType::is_dynamic`.
        rapier3d::prelude::RigidBodyType::SoftFrame => 0u32,
    }
}

/// Fill one publisher record from one body.
///
/// The fixed fields are the shared body-slot prefix; the orientation travels in
/// the record's opaque tail because that is where the rigid-body slot keeps it,
/// and the library must not know that those bytes are a rotation. The caller
/// starts from [`MpsBodySlotV1::ZEROED`], so every byte this function does not
/// name publishes as zero.
fn fill_body_record(record: &mut MpsBodySlotV1, index: u32, body: &rapier3d::prelude::RigidBody) {
    let pos = body.translation();
    let vel = body.linvel();
    let angvel = body.angvel();
    let rotation = body.rotation();

    record.index = index;
    record.body_type = body_type_tag(body);
    record.sleeping = u32::from(body.is_sleeping());
    // The slot publishes the low 64 bits of the body's `u128` user value; the
    // high half has never been part of the ABI.
    record.user_data = (body.user_data & 0xFFFF_FFFF_FFFF_FFFF) as u64;
    record.position = [pos.x, pos.y, pos.z];
    record.linvel = [vel.x, vel.y, vel.z];
    record.angvel = [angvel.x, angvel.y, angvel.z];
    // The orientation is the flavour tail: four `f64` in `(x, y, z, w)` order,
    // one word each, at the offsets the rigid-body slot publishes them.
    for (component, value) in [rotation.x, rotation.y, rotation.z, rotation.w]
        .into_iter()
        .enumerate()
    {
        let at = component * core::mem::size_of::<f64>();
        record.tail[at..at + core::mem::size_of::<f64>()].copy_from_slice(&value.to_ne_bytes());
    }
    record.tail_len = ORIENTATION_TAIL_BYTES as u32;
    record.flags = 0;
}

/// Fill one publisher record from one collider.
///
/// The collider slot has no fixed prefix the library writes, so the whole payload
/// is the tail: [`COLLIDER_TAIL_BYTES`] bytes, in the record order
/// [`ColliderFields::tail`] states. The caller starts from
/// [`MpsColliderSlotV1::ZEROED`], so a byte this function does not name publishes
/// as zero — which is what the collider slot's reserved words are.
fn fill_collider_record(
    record: &mut MpsColliderSlotV1,
    index: u32,
    collider: &rapier3d::prelude::Collider,
) {
    let fields = collider_fields(collider);
    record.index = index;
    record.tail[..COLLIDER_TAIL_BYTES].copy_from_slice(&fields.tail());
    record.tail_len = COLLIDER_TAIL_BYTES as u32;
    // The collider slot's flags word carries only the changed bit, which the
    // library computes.
    record.flags = 0;
}

/// Fill one publisher record from one joint.
///
/// The joint record is opaque from its first payload byte, so the tail is the whole
/// payload: [`JOINT_TAIL_BYTES`] bytes in the order [`JointFields::tail`] states.
/// The flags word travels as the host's own, because the joint record's payload bits
/// (enabled, published) live in it.
fn fill_joint_record(
    record: &mut MpsJointSlotV1,
    index: u32,
    handle: rapier3d::prelude::ImpulseJointHandle,
    joint: &rapier3d::prelude::ImpulseJoint,
) {
    let fields = joint_fields(handle, joint);
    record.index = index;
    record.flags = fields.flags;
    record.tail[..JOINT_TAIL_BYTES].copy_from_slice(&fields.tail());
    record.tail_len = JOINT_TAIL_BYTES as u32;
}

/// The host state behind the publisher vtable's `context` pointer.
///
/// The contract hands one opaque pointer back to every callback, and this is what
/// the callbacks cast it to. It carries the three sets and the arena-index orders
/// their `iter()` yields, rebuilt by `frame_begin`: the library walks arena
/// indices, while a rapier set is addressed by handle, so the orders are
/// materialised once per frame instead of walked once per index.
///
/// The sets are raw pointers so the callbacks can cast the opaque `context` back
/// without inventing a lifetime it does not have; they are dereferenced only
/// between `publish_slots_through_library`'s entry and return, which is the window
/// the callback contract gives. A null set means "this frame carries no record of
/// that region": the configuration then declares no region for it, and the library
/// runs no callback.
struct FrameProvider {
    bodies: *const rapier3d::prelude::RigidBodySet,
    colliders: *const rapier3d::prelude::ColliderSet,
    joints: *const rapier3d::prelude::ImpulseJointSet,
    body_handles: Vec<rapier3d::prelude::RigidBodyHandle>,
    collider_handles: Vec<rapier3d::prelude::ColliderHandle>,
    joint_handles: Vec<rapier3d::prelude::ImpulseJointHandle>,
}

/// `frame_begin`: rebuild the arena-index orders the three walks need.
extern "C" fn provider_frame_begin(context: *mut c_void) {
    ffi_guard((), || {
        // SAFETY: the context pointer is the `FrameProvider` the caller of
        // `publish_slots_through_library` keeps alive for the frame, and the
        // library hands it back unchanged.
        let Some(provider) = (unsafe { context.cast::<FrameProvider>().as_mut() }) else {
            return;
        };
        // SAFETY: the three sets outlive the frame call.
        let bodies = unsafe { &*provider.bodies };
        provider.body_handles.clear();
        provider
            .body_handles
            .extend(bodies.iter().map(|(handle, _body)| handle));
        // A region the caller did not hand over keeps an empty index, so no
        // collider or joint walk can ever run against a set that is not there.
        provider.collider_handles.clear();
        if !provider.colliders.is_null() {
            // SAFETY: the collider set outlives the frame call.
            let colliders = unsafe { &*provider.colliders };
            provider
                .collider_handles
                .extend(colliders.iter().map(|(handle, _collider)| handle));
        }
        provider.joint_handles.clear();
        if !provider.joints.is_null() {
            // SAFETY: the joint set outlives the frame call.
            let joints = unsafe { &*provider.joints };
            provider
                .joint_handles
                .extend(joints.iter().map(|(handle, _joint)| handle));
        }
    })
}

/// `body_count`: how many body records this frame carries.
///
/// The contract reads a non-zero answer as a host error, which is what a panic
/// behind [`ffi_guard`] answers with too.
extern "C" fn provider_body_count(context: *mut c_void, out: *mut u32) -> i32 {
    ffi_guard(1, || {
        if out.is_null() {
            return 1;
        }
        // SAFETY: see `provider_frame_begin`.
        let Some(provider) = (unsafe { context.cast::<FrameProvider>().as_ref() }) else {
            return 1;
        };
        let count = u32::try_from(provider.body_handles.len()).unwrap_or(u32::MAX);
        // SAFETY: `out` was just checked non-null, and the library passes one of
        // its own words.
        unsafe { out.write(count) };
        0
    })
}

/// `body_slot`: fill the record for one arena index.
///
/// Any answer other than `0` (skip) or `1` (publish) is a host error, which is
/// why a missing body or a panicking fill answers `-1` instead of silently
/// publishing a stale slot.
extern "C" fn provider_body_slot(context: *mut c_void, index: u32, out: *mut MpsBodySlotV1) -> i32 {
    ffi_guard(-1, || {
        if out.is_null() {
            return -1;
        }
        // SAFETY: see `provider_frame_begin`.
        let Some(provider) = (unsafe { context.cast::<FrameProvider>().as_ref() }) else {
            return -1;
        };
        let Some(&handle) = provider.body_handles.get(index as usize) else {
            return -1;
        };
        // SAFETY: the body set outlives the frame call.
        let bodies = unsafe { &*provider.bodies };
        let Some(body) = bodies.get(handle) else {
            return -1;
        };
        let mut record = MpsBodySlotV1::ZEROED;
        fill_body_record(&mut record, index, body);
        // SAFETY: `out` was just checked non-null and points at a record the
        // library owns.
        unsafe { out.write(record) };
        // 1 = publish this index.
        1
    })
}

/// `collider_count`: how many collider records this frame carries.
extern "C" fn provider_collider_count(context: *mut c_void, out: *mut u32) -> i32 {
    ffi_guard(1, || {
        if out.is_null() {
            return 1;
        }
        // SAFETY: see `provider_frame_begin`.
        let Some(provider) = (unsafe { context.cast::<FrameProvider>().as_ref() }) else {
            return 1;
        };
        let count = u32::try_from(provider.collider_handles.len()).unwrap_or(u32::MAX);
        // SAFETY: `out` was just checked non-null.
        unsafe { out.write(count) };
        0
    })
}

/// `collider_slot`: fill the record for one collider slot.
extern "C" fn provider_collider_slot(
    context: *mut c_void,
    index: u32,
    out: *mut MpsColliderSlotV1,
) -> i32 {
    ffi_guard(-1, || {
        if out.is_null() {
            return -1;
        }
        // SAFETY: see `provider_frame_begin`.
        let Some(provider) = (unsafe { context.cast::<FrameProvider>().as_ref() }) else {
            return -1;
        };
        if provider.colliders.is_null() {
            return -1;
        }
        let Some(&handle) = provider.collider_handles.get(index as usize) else {
            return -1;
        };
        // SAFETY: the collider set outlives the frame call.
        let colliders = unsafe { &*provider.colliders };
        let Some(collider) = colliders.get(handle) else {
            return -1;
        };
        let mut record = MpsColliderSlotV1::ZEROED;
        fill_collider_record(&mut record, index, collider);
        // SAFETY: `out` was just checked non-null and points at a record the
        // library owns.
        unsafe { out.write(record) };
        1
    })
}

/// `joint_count`: how many joint records this frame carries.
extern "C" fn provider_joint_count(context: *mut c_void, out: *mut u32) -> i32 {
    ffi_guard(1, || {
        if out.is_null() {
            return 1;
        }
        // SAFETY: see `provider_frame_begin`.
        let Some(provider) = (unsafe { context.cast::<FrameProvider>().as_ref() }) else {
            return 1;
        };
        let count = u32::try_from(provider.joint_handles.len()).unwrap_or(u32::MAX);
        // SAFETY: `out` was just checked non-null.
        unsafe { out.write(count) };
        0
    })
}

/// `joint_slot`: fill the record for one joint record slot.
extern "C" fn provider_joint_slot(
    context: *mut c_void,
    index: u32,
    out: *mut MpsJointSlotV1,
) -> i32 {
    ffi_guard(-1, || {
        if out.is_null() {
            return -1;
        }
        // SAFETY: see `provider_frame_begin`.
        let Some(provider) = (unsafe { context.cast::<FrameProvider>().as_ref() }) else {
            return -1;
        };
        if provider.joints.is_null() {
            return -1;
        }
        let Some(&handle) = provider.joint_handles.get(index as usize) else {
            return -1;
        };
        // SAFETY: the joint set outlives the frame call.
        let joints = unsafe { &*provider.joints };
        let Some(joint) = joints.get(handle) else {
            return -1;
        };
        let mut record = MpsJointSlotV1::ZEROED;
        fill_joint_record(&mut record, index, handle, joint);
        // SAFETY: `out` was just checked non-null and points at a record the
        // library owns.
        unsafe { out.write(record) };
        1
    })
}

/// The arena layout this crate builds, in the numbers contract v3 asks for.
///
/// Every number is this crate's own published constant, `mps-arena`'s canonical
/// offset, or a word this arena publishes in its own header (`collider_slots`, the
/// two strides, `max_colliders`/`max_joints`), and the `const` block in [`super`]
/// pins them to each other, so a stride that moves takes the configuration with it
/// instead of leaving a stale literal here.
///
/// `colliders`/`joints` say whether this frame carries that region at all. A
/// region that is not carried — the caller did not hand the set over, or the arena
/// has no such region — is declared with a **zero stride** and every one of its
/// other words zero, which the driver reads as "publish nothing here". That is why
/// the body-only entry point publishes exactly the frame contract v2 published.
fn publisher_config(
    arena: &SharedPhysicsArena,
    colliders: bool,
    joints: bool,
) -> MpsPublisherConfigV1 {
    let collider_region = colliders && arena.header_u64(OFF_COLLIDER_SLOTS) != 0;
    let joint_region = joints && arena.header_u64(OFF_JOINT_SLOTS) != 0;
    MpsPublisherConfigV1 {
        abi_version: PUBLISHER_ABI_VERSION,
        flavour: FLAVOUR_RIGID_BODIES,
        header_bytes: MPS_CORE_HEADER_SIZE as u32,
        body_slot_stride: MPS_CORE_BODY_SLOT_STRIDE,
        flags_offset: BODY_SLOT_FLAGS_OFFSET as u32,
        frame_generation_offset: OFF_FRAME_GENERATION as u32,
        body_count_offset: OFF_BODY_COUNT as u32,
        reserved0: 0,
        reserved: [0; 2],
        collider_slots_offset: if collider_region {
            arena.header_u64(OFF_COLLIDER_SLOTS)
        } else {
            0
        },
        collider_slot_stride: if collider_region {
            arena.header_u32(OFF_COLLIDER_SLOT_STRIDE)
        } else {
            0
        },
        collider_flags_offset: if collider_region {
            COLLIDER_SLOT_FLAGS_OFFSET as u32
        } else {
            0
        },
        collider_count_offset: if collider_region {
            OFF_COLLIDER_COUNT as u32
        } else {
            0
        },
        collider_capacity: if collider_region {
            arena.max_colliders()
        } else {
            0
        },
        joint_slots_offset: if joint_region {
            arena.header_u64(OFF_JOINT_SLOTS)
        } else {
            0
        },
        joint_slot_stride: if joint_region {
            arena.header_u32(OFF_JOINT_SLOT_STRIDE)
        } else {
            0
        },
        joint_flags_offset: if joint_region {
            OFF_JOINT_FLAGS as u32
        } else {
            0
        },
        joint_count_offset: if joint_region {
            OFF_JOINT_COUNT as u32
        } else {
            0
        },
        joint_capacity: if joint_region { arena.max_joints() } else { 0 },
        reserved_v3: [0; 2],
    }
}

/// The vtable of callbacks that fills a frame's records from this crate's world.
///
/// `frame_end` is null: the provider owns nothing that has to be released, and a
/// null hook is the contract's way of saying so. The two optional regions carry
/// their callbacks only when the matching configuration word declares them — the
/// driver refuses a declared region without them, so the two halves cannot
/// disagree about which regions the frame has.
fn publisher_host(colliders: bool, joints: bool) -> MpsPublisherHostV1 {
    MpsPublisherHostV1 {
        frame_begin: Some(provider_frame_begin),
        frame_end: None,
        body_count: Some(provider_body_count),
        body_slot: Some(provider_body_slot),
        reserved: [0; 2],
        collider_count: colliders.then_some(provider_collider_count),
        collider_slot: colliders.then_some(provider_collider_slot),
        joint_count: joints.then_some(provider_joint_count),
        joint_slot: joints.then_some(provider_joint_slot),
        reserved_v3: [0; 2],
    }
}

impl SharedPhysicsArena {
    /// Publish this frame's hot body slots through the record-driven publisher
    /// `mps-arena` exports (`mps_arena_publish_frame_v1`).
    ///
    /// This is the delegate half of the publication call site. The library
    /// receives the arena base, its length, the layout and the vtable above, with
    /// `context` pointing at a provider built from `bodies` here. It receives
    /// **no** `PhysicsWorld` and no rapier type, which is the whole point: the
    /// same shipped library can publish for a host whose world is not this
    /// crate's.
    ///
    /// Returns a `PUBLISH_*` code — `PUBLISH_OK` when the frame was published, or
    /// the first thing that stopped it. `PUBLISH_SPLIT_LAYOUT` is produced here,
    /// before the call: a segmented arena is several mappings and the v1 contract
    /// addresses one contiguous buffer, so the caller keeps the in-tree writer for
    /// such an arena.
    ///
    /// The collider and joint regions are **not** declared to the library by this
    /// entry: it publishes exactly the frame contract v2 published (the hot body
    /// slots and the body count). The body handle map and the cold records are still
    /// not in the contract — [`Self::flush_all_body_side_records`] publishes them
    /// in-tree — and neither is anything else outside the three record regions.
    /// [`Self::publish_world_slots_through_library`] is the entry that publishes all
    /// three regions in one window.
    pub fn publish_body_slots_through_library(
        &self,
        bodies: &rapier3d::prelude::RigidBodySet,
    ) -> i32 {
        self.publish_slots_through_library(bodies, None, None)
    }

    /// Publish one whole frame — bodies, then colliders, then joints — through the
    /// record-driven publisher, in **one** frame window.
    ///
    /// The three regions are published, counted and closed inside the one window the
    /// library opens, so a reader that brackets its reads with the frame counter
    /// sees either the whole step or none of it — the same guarantee
    /// [`Self::flush_all_bodies`] + `flush_all_colliders` + `flush_all_joints` gives
    /// in-tree. A region the arena does not have, or one whose set the caller did
    /// not pass, is simply not declared and publishes nothing.
    ///
    /// A host that wants the cold body records and the handle map as well still
    /// publishes those in-tree ([`Self::flush_all_body_side_records`]): they are not
    /// in the contract, so they never cross this call.
    pub fn publish_world_slots_through_library(
        &self,
        world: &crate::rapier::world::PhysicsWorld,
    ) -> i32 {
        self.publish_slots_through_library(
            &world.bodies,
            Some(&world.colliders),
            Some(&world.impulse_joints),
        )
    }

    /// The one implementation both entry points share: declare the regions the
    /// caller asked for, fill the provider and run one library frame.
    fn publish_slots_through_library(
        &self,
        bodies: &rapier3d::prelude::RigidBodySet,
        colliders: Option<&rapier3d::prelude::ColliderSet>,
        joints: Option<&rapier3d::prelude::ImpulseJointSet>,
    ) -> i32 {
        if self.segment_count() != 1 {
            return PUBLISH_SPLIT_LAYOUT;
        }
        // A region the arena does not have is not declared, whatever the caller
        // hands over: the driver would write into an offset the layout never
        // reserved.
        let colliders = colliders
            .filter(|_| self.header_u64(OFF_COLLIDER_SLOTS) != 0 && self.max_colliders() != 0);
        let joints =
            joints.filter(|_| self.header_u64(OFF_JOINT_SLOTS) != 0 && self.max_joints() != 0);
        let mut provider = FrameProvider {
            bodies: bodies as *const _,
            colliders: colliders.map_or(std::ptr::null(), |set| set as *const _),
            joints: joints.map_or(std::ptr::null(), |set| set as *const _),
            body_handles: Vec::with_capacity(bodies.len()),
            collider_handles: Vec::with_capacity(colliders.map_or(0, |set| set.len())),
            joint_handles: Vec::with_capacity(joints.map_or(0, |set| set.len())),
        };
        let config = publisher_config(self, colliders.is_some(), joints.is_some());
        let host = publisher_host(colliders.is_some(), joints.is_some());
        // SAFETY: `provider` is a live local for the whole call, `self` is the one
        // mapping checked above (its base pointer and length describe it), and this
        // thread is the arena's only writer — `world_step` publishes from one job
        // at a time, and every other writer of this arena goes through the same
        // step.
        unsafe {
            mps_arena::publish::mps_arena_publish_frame_v1(
                self.as_ptr().cast_mut(),
                self.size() as u64,
                &config,
                &host,
                (&mut provider as *mut FrameProvider).cast::<c_void>(),
            )
        }
    }
}

const _: () = {
    // The rigid-body tail is exactly the gap between the shared prefix and the
    // flags word, which is what makes the tail rule reproduce the in-tree bytes.
    assert!(
        ORIENTATION_TAIL_BYTES
            == mps_arena::header::BODY_SLOT_FLAGS_OFFSET - mps_mode_abi::publish::BODY_TAIL_OFFSET
    );
    assert!(ORIENTATION_TAIL_BYTES <= mps_mode_abi::publish::BODY_TAIL_CAPACITY);
    // The record's fixed fields describe the slot's own first 96 bytes.
    assert!(mps_mode_abi::publish::BODY_TAIL_OFFSET == 96);
    // The collider tail is the collider slot's whole payload: it starts behind the
    // seqlock generation and ends at the flags word, so publishing it verbatim
    // reproduces the in-tree record byte for byte.
    assert!(COLLIDER_TAIL_OFFSET + COLLIDER_TAIL_BYTES == COLLIDER_SLOT_FLAGS_OFFSET);
    assert!(COLLIDER_TAIL_BYTES <= mps_mode_abi::publish::COLLIDER_TAIL_CAPACITY);
    // The joint tail is the joint record's whole payload: the shared prefix in
    // front of the flags word plus everything behind it up to the reserved tail,
    // which the shared writer publishes as zero. The last tail word therefore ends
    // four bytes behind `OFF_JOINT_RESERVED` — the flags word itself.
    assert!(JOINT_TAIL_OFFSET + JOINT_TAIL_BYTES + 4 == OFF_JOINT_RESERVED);
    assert!(JOINT_TAIL_BYTES <= mps_mode_abi::publish::JOINT_TAIL_CAPACITY);
    // The two record capacities reserve the whole record: the joint record's
    // reserved tail is the only part of the slot neither path writes, and it is
    // exactly the 12 bytes the shared table names.
    assert!(OFF_JOINT_RESERVED + 12 == mps_arena::header::JOINT_SLOT_BYTES);
};
