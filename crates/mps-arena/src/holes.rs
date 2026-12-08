//! `mps_arena::holes` — body slots, collider slots, joint records, the body
//! handle map and the per-force-type breakdown.
//!
//! The "holes" naming: the body and collider slot arrays and the joint-record
//! array are the variably-populated "holes" inside the arena's contiguous
//! layout, written by the engine after each step and read by the host with no
//! FFI call at all.
//!
//! # Slot writers are wire-format code, not physics
//!
//! Everything here takes plain numbers (`f64`, `u32`, `u64`) and writes them at
//! fixed offsets. Reading rapier's (or cosmos's) state and deciding what those
//! numbers are is the payload crate's job: an arena that carries a coordinate
//! index in its slot instead of a pose uses the same seqlock protocol and the
//! same bookkeeping with different field widths.
//!
//! # Seqlock protocol
//!
//! Every slot starts with an 8-byte generation counter.  The writer bumps it to
//! odd *before* writing the payload and back to even *after* writing, both with
//! `Release` stores; a host reads `gen_before` → payload → `gen_after`, and
//! `gen_before == gen_after && even` means "consistent".  A cleared slot has
//! generation 0.
//!
//! # Optional regions
//!
//! Collider slots, the body handle map, the force report and the joint region
//! are optional: an arena that has none of them publishes offset 0 for the
//! region and reserves no bytes for it (see [`crate::segments::LayoutSpec`]).
//! The writers below are inert in that case — they return instead of writing
//! into the header at offset 0 — so a payload crate never has to ask whether a
//! region exists.
//!
//! # Body slot layout
//!
//! ```text
//! Offset  Size   Field
//! 0       8      generation (u64) — even = stable, odd = writing
//! 8       8      pos_x (f64)
//! 16      8      pos_y (f64)
//! 24      8      pos_z (f64)
//! 32      8      vel_x (f64)
//! 40      8      vel_y (f64)
//! 48      8      vel_z (f64)
//! 56      8      angvel_x (f64)
//! 64      8      angvel_y (f64)
//! 72      8      angvel_z (f64)
//! 80      4      body_type (u32: 0=Dynamic, 1=Fixed, 2=KinematicVelocity, 3=KinematicPosition)
//! 84      4      sleeping (u32: 0=awake, 1=sleeping)
//! 88      8      user_data (u64, low 64 bits of u128)
//! 96      32     quat x, y, z, w (4 × f64, unit quaternion in (x, y, z, w) order)
//! ```
//!
//! The hot slot is 128 bytes; every field up to `user_data` keeps the offset it
//! had when the slot was 96 bytes, so the rotation was appended rather than
//! squeezed in.
//!
//! # Body cold record layout
//!
//! A per-body field a per-frame loop almost never reads does not belong in the
//! hot slot: every body would pay for it on every frame. Those fields live in a
//! separate, optional cold region holding one record per body slot, laid out
//! **last** in the arena (after the joint region), so switching it on moves no
//! offset a host already reads:
//!
//! ```text
//! Offset  Size   Field
//! 0       8      generation (u64) — even = stable, odd = writing, 0 = empty
//! 8       8      handle (u64, the payload crate's body handle)
//! 16      8      mass (f64)
//! 24      8      inv_mass (f64)
//! 32      8      linear_damping (f64)
//! 40      8      angular_damping (f64)
//! 48      8      gravity_scale (f64)
//! 56      4      locked_axes (u32, the payload crate's own bit numbering)
//! 60      4      flags (u32: bit0 = ccd_enabled, bit1 = enabled)
//! ```
//!
//! A cold record is seqlock-guarded exactly like a hot slot, so a host reads it
//! with the same `generation → payload → generation` loop. It is reached through
//! the header's published `body_cold_slots` base, which is why a host that wants
//! one of these fields pays a second lookup **only** when it actually wants it.

use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

use crate::Arena;
use crate::header::{
    BODY_COLD_SLOT_BYTES, FORCE_REPORT_SLOT_SIZE, FORCE_REPORT_SLOTS, JOINT_FLAG_VALID,
    JOINT_SLOT_BYTES, OFF_BODY_COLD_ANGULAR_DAMPING, OFF_BODY_COLD_FLAGS, OFF_BODY_COLD_GENERATION,
    OFF_BODY_COLD_GRAVITY_SCALE, OFF_BODY_COLD_HANDLE, OFF_BODY_COLD_INV_MASS,
    OFF_BODY_COLD_LINEAR_DAMPING, OFF_BODY_COLD_LOCKED_AXES, OFF_BODY_COLD_MASS, OFF_BODY_COUNT,
    OFF_COLLIDER_COUNT, OFF_FORCE_LAW_COUNT, OFF_JOINT_ANCHOR1, OFF_JOINT_ANCHOR2, OFF_JOINT_BODY1,
    OFF_JOINT_BODY2, OFF_JOINT_DOF_COUNT, OFF_JOINT_FLAGS, OFF_JOINT_HANDLE, OFF_JOINT_IMPULSE,
    OFF_JOINT_KIND, OFF_JOINT_RESERVED,
};
use crate::segments::HANDLE_ENTRY_BYTES;

impl Arena {
    // -----------------------------------------------------------------------
    // Body slot access
    // -----------------------------------------------------------------------

    /// Get a pointer to a body slot (the caller guarantees `index` is in range).
    pub fn body_slot_ptr(&self, index: u32) -> *mut u8 {
        self.at(self.body_slots_offset + index as usize * self.spec.body_slot_stride as usize)
    }

    /// Flush a single body's state to its arena slot.
    ///
    /// `body_type` and `sleeping` are the wire encoding the header documents
    /// (see the module docs); the payload crate maps its own body kinds onto
    /// them. The four `quat_*` components are the body's orientation as a unit
    /// quaternion in `(x, y, z, w)` order — the order every quaternion in this
    /// ABI uses — and they are appended **after** every pre-existing field, so
    /// widening the slot from 96 to 128 bytes moved no offset a host already
    /// reads.
    #[allow(clippy::too_many_arguments)] // layout-frozen slot writer
    pub fn flush_body(
        &self,
        index: u32,
        pos_x: f64,
        pos_y: f64,
        pos_z: f64,
        vel_x: f64,
        vel_y: f64,
        vel_z: f64,
        angvel_x: f64,
        angvel_y: f64,
        angvel_z: f64,
        body_type: u32,
        sleeping: u32,
        user_data: u64,
        quat_x: f64,
        quat_y: f64,
        quat_z: f64,
        quat_w: f64,
    ) {
        if index >= self.max_bodies {
            return;
        }

        let slot = self.body_slot_ptr(index);

        unsafe {
            // Increment generation to odd (writing)
            let gen_ptr = &*(slot as *const AtomicU64);
            let current_gen = gen_ptr.load(Ordering::Relaxed);
            gen_ptr.store(current_gen.wrapping_add(1) | 1, Ordering::Release);

            // Write data (atomic stores, so the seqlock payload is not a Rust
            // data race on weakly-ordered targets).
            (&*(slot.add(8) as *const AtomicU64)).store(pos_x.to_bits(), Ordering::Relaxed);
            (&*(slot.add(16) as *const AtomicU64)).store(pos_y.to_bits(), Ordering::Relaxed);
            (&*(slot.add(24) as *const AtomicU64)).store(pos_z.to_bits(), Ordering::Relaxed);
            (&*(slot.add(32) as *const AtomicU64)).store(vel_x.to_bits(), Ordering::Relaxed);
            (&*(slot.add(40) as *const AtomicU64)).store(vel_y.to_bits(), Ordering::Relaxed);
            (&*(slot.add(48) as *const AtomicU64)).store(vel_z.to_bits(), Ordering::Relaxed);
            (&*(slot.add(56) as *const AtomicU64)).store(angvel_x.to_bits(), Ordering::Relaxed);
            (&*(slot.add(64) as *const AtomicU64)).store(angvel_y.to_bits(), Ordering::Relaxed);
            (&*(slot.add(72) as *const AtomicU64)).store(angvel_z.to_bits(), Ordering::Relaxed);
            (&*(slot.add(80) as *const AtomicU32)).store(body_type, Ordering::Relaxed);
            (&*(slot.add(84) as *const AtomicU32)).store(sleeping, Ordering::Relaxed);
            (&*(slot.add(88) as *const AtomicU64)).store(user_data, Ordering::Relaxed);
            // The rotation is the appended tail: 32 bytes that start where the
            // 96-byte slot used to end.
            (&*(slot.add(96) as *const AtomicU64)).store(quat_x.to_bits(), Ordering::Relaxed);
            (&*(slot.add(104) as *const AtomicU64)).store(quat_y.to_bits(), Ordering::Relaxed);
            (&*(slot.add(112) as *const AtomicU64)).store(quat_z.to_bits(), Ordering::Relaxed);
            (&*(slot.add(120) as *const AtomicU64)).store(quat_w.to_bits(), Ordering::Relaxed);

            // Increment generation to even (done writing)
            gen_ptr.store(current_gen.wrapping_add(2), Ordering::Release);
        }
    }

    /// Mark a body slot as empty (no longer in use).
    pub fn clear_body_slot(&self, index: u32) {
        if index >= self.max_bodies {
            return;
        }
        let slot = self.body_slot_ptr(index);
        unsafe {
            // Generation 0 is what the host treats as "empty slot".
            (&*(slot as *const AtomicU64)).store(0, Ordering::Release);
        }
    }

    // -----------------------------------------------------------------------
    // Body handle map — arena index → the owning crate's body handle
    // -----------------------------------------------------------------------

    /// Write a body handle into the handle map.
    ///
    /// The handle is opaque here: the payload crate packs its own handle type
    /// into the `u64` the map stores, which is what lets a host correlate the
    /// body it inserted with its arena slot without knowing the handle layout.
    pub fn write_body_handle(&self, index: u32, handle_raw: u64) {
        if self.body_handle_map_offset == 0 || index >= self.max_bodies {
            return;
        }
        unsafe {
            let slot = self.at(self.body_handle_map_offset + index as usize * HANDLE_ENTRY_BYTES);
            (&*(slot as *const AtomicU64)).store(handle_raw, Ordering::Relaxed);
        }
    }

    /// Publish the number of bodies the caller just flushed and reclaim the
    /// slots that the previous flush filled but this one did not.
    ///
    /// The tail is not zeroed unconditionally: slots `[active .. max_bodies]`
    /// were already generation 0 when the first flush allocated them
    /// (`alloc_zeroed` covers it), so only the `[active .. previous]` range — the
    /// part that "was filled last time and shrank this time" — has to be
    /// cleared.  In the steady state (unchanged count) that is no write at all,
    /// which is the whole point: a 1000-active / 4096-capacity arena used to
    /// spend ~24 KB of write bandwidth per tick zeroing slots nobody reads.
    pub fn finish_body_flush(&self, active: u32) {
        self.set_header_u32(OFF_BODY_COUNT, active);
        let prev = self.prev_body_active_count.load(Ordering::Relaxed);
        if active < prev {
            for i in active..prev {
                self.clear_body_slot(i);
            }
        }
        self.prev_body_active_count.store(active, Ordering::Relaxed);
    }

    // -----------------------------------------------------------------------
    // Body cold records — one record per body slot, in the last region
    // -----------------------------------------------------------------------

    /// Get a pointer to a body cold record (the caller guarantees `index` is in
    /// range).
    pub fn body_cold_slot_ptr(&self, index: u32) -> *mut u8 {
        self.at(
            self.body_cold_slots_offset + index as usize * self.spec.body_cold_slot_stride as usize
        )
    }

    /// Flush one body's cold record, seqlock-guarded exactly like the hot slot.
    ///
    /// The record is [`BODY_COLD_SLOT_BYTES`] bytes; the field table is in
    /// [`crate::header`]. These are the per-body fields a per-frame loop almost
    /// never reads, so they live in their own region and cost the hot path
    /// nothing: a host pays for this second lookup only when it actually wants
    /// one of these values.
    ///
    /// `ccd_enabled` and `enabled` are the payload's own body flags; this writer
    /// turns them into [`crate::header::BODY_COLD_FLAG_CCD_ENABLED`] and
    /// [`crate::header::BODY_COLD_FLAG_ENABLED`], so the bit numbering stays in
    /// one place and the payload never has to remember it.
    #[allow(clippy::too_many_arguments)] // layout-frozen record writer
    pub fn flush_body_cold(
        &self,
        index: u32,
        handle: u64,
        mass: f64,
        inv_mass: f64,
        linear_damping: f64,
        angular_damping: f64,
        gravity_scale: f64,
        locked_axes: u32,
        ccd_enabled: bool,
        enabled: bool,
    ) {
        if !self.has_body_cold() || index >= self.max_bodies {
            return;
        }
        debug_assert!(
            self.spec.body_cold_slot_stride as usize >= BODY_COLD_SLOT_BYTES,
            "the cold stride has to hold at least one whole record",
        );
        let mut flags = 0u32;
        if ccd_enabled {
            flags |= crate::header::BODY_COLD_FLAG_CCD_ENABLED;
        }
        if enabled {
            flags |= crate::header::BODY_COLD_FLAG_ENABLED;
        }
        let slot = self.body_cold_slot_ptr(index);
        unsafe {
            let gen_ptr = &*(slot.add(OFF_BODY_COLD_GENERATION) as *const AtomicU64);
            let current_gen = gen_ptr.load(Ordering::Relaxed);
            gen_ptr.store(current_gen.wrapping_add(1) | 1, Ordering::Release);

            (&*(slot.add(OFF_BODY_COLD_HANDLE) as *const AtomicU64))
                .store(handle, Ordering::Relaxed);
            (&*(slot.add(OFF_BODY_COLD_MASS) as *const AtomicU64))
                .store(mass.to_bits(), Ordering::Relaxed);
            (&*(slot.add(OFF_BODY_COLD_INV_MASS) as *const AtomicU64))
                .store(inv_mass.to_bits(), Ordering::Relaxed);
            (&*(slot.add(OFF_BODY_COLD_LINEAR_DAMPING) as *const AtomicU64))
                .store(linear_damping.to_bits(), Ordering::Relaxed);
            (&*(slot.add(OFF_BODY_COLD_ANGULAR_DAMPING) as *const AtomicU64))
                .store(angular_damping.to_bits(), Ordering::Relaxed);
            (&*(slot.add(OFF_BODY_COLD_GRAVITY_SCALE) as *const AtomicU64))
                .store(gravity_scale.to_bits(), Ordering::Relaxed);
            (&*(slot.add(OFF_BODY_COLD_LOCKED_AXES) as *const AtomicU32))
                .store(locked_axes, Ordering::Relaxed);
            (&*(slot.add(OFF_BODY_COLD_FLAGS) as *const AtomicU32)).store(flags, Ordering::Relaxed);

            gen_ptr.store(current_gen.wrapping_add(2), Ordering::Release);
        }
    }

    /// Mark a body cold record as empty (generation 0, which is what a host
    /// treats as "no cold record in this slot").
    pub fn clear_body_cold_slot(&self, index: u32) {
        if !self.has_body_cold() || index >= self.max_bodies {
            return;
        }
        let slot = self.body_cold_slot_ptr(index);
        unsafe {
            (&*(slot as *const AtomicU64)).store(0, Ordering::Release);
        }
    }

    /// Publish the number of cold records the caller just flushed and reclaim the
    /// records the previous flush filled but this one did not.
    ///
    /// Same shape as [`Arena::finish_body_flush`]: only `[active .. previous]` is
    /// cleared, so a stable body count costs no write bandwidth at all.
    pub fn finish_body_cold_flush(&self, active: u32) {
        if !self.has_body_cold() {
            return;
        }
        let prev = self.prev_body_cold_active_count.load(Ordering::Relaxed);
        if active < prev {
            for i in active..prev {
                self.clear_body_cold_slot(i);
            }
        }
        self.prev_body_cold_active_count
            .store(active, Ordering::Relaxed);
    }

    // -----------------------------------------------------------------------
    // Force report — per-force-type contributions
    // -----------------------------------------------------------------------
    /// Write one force-report contribution slot.
    ///
    /// `type_tag` is the payload crate's own force-type tag; this crate only
    /// stores it.  The region holds up to [`FORCE_REPORT_SLOTS`] entries of
    /// [`FORCE_REPORT_SLOT_SIZE`] bytes: `total_force(24) + body_count(4) +
    /// type_tag(4)`.
    pub fn write_force_contribution(
        &self,
        slot: u32,
        total_force: [f64; 3],
        body_count: u32,
        type_tag: u32,
    ) {
        if self.force_report_offset == 0 || slot as usize >= FORCE_REPORT_SLOTS {
            return;
        }
        let offset = self.force_report_offset + slot as usize * FORCE_REPORT_SLOT_SIZE;
        unsafe {
            (&*(self.at(offset) as *const AtomicU64))
                .store(total_force[0].to_bits(), Ordering::Relaxed);
            (&*(self.at(offset + 8) as *const AtomicU64))
                .store(total_force[1].to_bits(), Ordering::Relaxed);
            (&*(self.at(offset + 16) as *const AtomicU64))
                .store(total_force[2].to_bits(), Ordering::Relaxed);
            (&*(self.at(offset + 24) as *const AtomicU32)).store(body_count, Ordering::Relaxed);
            (&*(self.at(offset + 28) as *const AtomicU32)).store(type_tag, Ordering::Relaxed);
        }
    }

    /// Zero the force-report slots the caller did not fill, then publish how
    /// many it did fill.
    ///
    /// Clearing the tail is not cosmetic: a host that reads
    /// `force_law_count` entries would otherwise see last step's contributions
    /// for a force type that is no longer active.
    pub fn finish_force_report(&self, count: u32) {
        if self.force_report_offset == 0 {
            return;
        }
        self.set_header_u32(OFF_FORCE_LAW_COUNT, count);
        for slot in count as usize..FORCE_REPORT_SLOTS {
            let offset = self.force_report_offset + slot * FORCE_REPORT_SLOT_SIZE;
            unsafe {
                (self.at(offset) as *mut f64).write_unaligned(0.0);
                (self.at(offset + 8) as *mut f64).write_unaligned(0.0);
                (self.at(offset + 16) as *mut f64).write_unaligned(0.0);
                (self.at(offset + 24) as *mut u32).write_unaligned(0);
            }
        }
    }

    // -----------------------------------------------------------------------
    // Collider slot access
    // -----------------------------------------------------------------------

    fn collider_slot_ptr(&self, index: u32) -> *mut u8 {
        self.at(
            self.collider_slots_offset + index as usize * self.spec.collider_slot_stride as usize
        )
    }

    /// Flush a single collider's state.  Layout (80 bytes):
    ///   offset 0 : generation (u64)
    ///   offset 8 : parent_body_index (u32) + padding (4)
    ///   offset 16: pos_x, pos_y, pos_z (3 × f64)
    ///   offset 40: friction (f64)
    ///   offset 48: restitution (f64)
    ///   offset 56: density (f64)
    ///   offset 64: sensor (u32), active_events (u32)
    ///   offset 72: collision_groups_memberships (u32), filter (u32)
    #[allow(clippy::too_many_arguments)] // layout-frozen slot writer
    pub fn flush_collider(
        &self,
        index: u32,
        parent_body_index: u32,
        pos_x: f64,
        pos_y: f64,
        pos_z: f64,
        friction: f64,
        restitution: f64,
        density: f64,
        sensor: u32,
        active_events: u32,
        collision_groups_memberships: u32,
        collision_groups_filter: u32,
    ) {
        if !self.has_collider_slots() || index >= self.max_colliders {
            return;
        }
        let slot = self.collider_slot_ptr(index);
        unsafe {
            let gen_ptr = &*(slot as *const AtomicU64);
            let current_gen = gen_ptr.load(Ordering::Relaxed);
            gen_ptr.store(current_gen.wrapping_add(1) | 1, Ordering::Release);

            (&*(slot.add(8) as *const AtomicU32)).store(parent_body_index, Ordering::Relaxed);
            (&*(slot.add(16) as *const AtomicU64)).store(pos_x.to_bits(), Ordering::Relaxed);
            (&*(slot.add(24) as *const AtomicU64)).store(pos_y.to_bits(), Ordering::Relaxed);
            (&*(slot.add(32) as *const AtomicU64)).store(pos_z.to_bits(), Ordering::Relaxed);
            (&*(slot.add(40) as *const AtomicU64)).store(friction.to_bits(), Ordering::Relaxed);
            (&*(slot.add(48) as *const AtomicU64)).store(restitution.to_bits(), Ordering::Relaxed);
            (&*(slot.add(56) as *const AtomicU64)).store(density.to_bits(), Ordering::Relaxed);
            (&*(slot.add(64) as *const AtomicU32)).store(sensor, Ordering::Relaxed);
            (&*(slot.add(68) as *const AtomicU32)).store(active_events, Ordering::Relaxed);
            (&*(slot.add(72) as *const AtomicU32))
                .store(collision_groups_memberships, Ordering::Relaxed);
            (&*(slot.add(76) as *const AtomicU32))
                .store(collision_groups_filter, Ordering::Relaxed);

            gen_ptr.store(current_gen.wrapping_add(2), Ordering::Release);
        }
    }

    /// Mark a collider slot as empty.
    pub fn clear_collider_slot(&self, index: u32) {
        if !self.has_collider_slots() || index >= self.max_colliders {
            return;
        }
        let slot = self.collider_slot_ptr(index);
        unsafe {
            (&*(slot as *const AtomicU64)).store(0, Ordering::Release);
        }
    }

    /// Publish the number of colliders the caller just flushed and reclaim the
    /// slots the previous flush filled but this one did not.
    ///
    /// Same shape as [`Arena::finish_body_flush`]: only the `[active ..
    /// previous]` range is cleared, so a stable collider count costs no write
    /// bandwidth at all.
    pub fn finish_collider_flush(&self, active: u32) {
        self.set_header_u32(OFF_COLLIDER_COUNT, active);
        let prev = self.prev_collider_active_count.load(Ordering::Relaxed);
        if active < prev {
            for i in active..prev {
                self.clear_collider_slot(i);
            }
        }
        self.prev_collider_active_count
            .store(active, Ordering::Relaxed);
    }

    // -----------------------------------------------------------------------
    // Joint records — arena index → one 128-byte record per joint
    // -----------------------------------------------------------------------

    /// Get a pointer to a joint record (the caller guarantees `index` is in
    /// range).
    pub fn joint_slot_ptr(&self, index: u32) -> *mut u8 {
        self.at(self.joint_slots_offset + index as usize * self.spec.joint_slot_stride as usize)
    }

    /// Flush one joint record, seqlock-guarded exactly like a body slot.
    ///
    /// The record is [`JOINT_SLOT_BYTES`] bytes; the field table is in
    /// [`crate::header`].  Everything here is a plain number, and that is on
    /// purpose: what a joint *is* — how its kind is tagged, how its handle is
    /// packed, what its impulse means — belongs to the payload crate, so this
    /// crate never learns what a joint is.
    ///
    /// `flags` carries the payload's own bits (bit 0 is "enabled"); this writer
    /// adds [`JOINT_FLAG_VALID`] so a published record says so without the
    /// payload having to remember.  The reserved tail is written as zero, so a
    /// host never reads a previous record's leftovers there.
    #[allow(clippy::too_many_arguments)] // layout-frozen record writer
    pub fn flush_joint(
        &self,
        index: u32,
        handle: u64,
        kind: u32,
        flags: u32,
        body1: u64,
        body2: u64,
        anchor1: [f64; 3],
        anchor2: [f64; 3],
        impulse: [f64; 3],
        dof_count: u32,
    ) {
        if !self.has_joint_slots() || index >= self.spec.max_joints {
            return;
        }
        let slot = self.joint_slot_ptr(index);
        unsafe {
            let gen_ptr = &*(slot as *const AtomicU64);
            let current_gen = gen_ptr.load(Ordering::Relaxed);
            gen_ptr.store(current_gen.wrapping_add(1) | 1, Ordering::Release);

            (&*(slot.add(OFF_JOINT_HANDLE) as *const AtomicU64)).store(handle, Ordering::Relaxed);
            (&*(slot.add(OFF_JOINT_KIND) as *const AtomicU32)).store(kind, Ordering::Relaxed);
            (&*(slot.add(OFF_JOINT_FLAGS) as *const AtomicU32))
                .store(flags | JOINT_FLAG_VALID, Ordering::Relaxed);
            (&*(slot.add(OFF_JOINT_BODY1) as *const AtomicU64)).store(body1, Ordering::Relaxed);
            (&*(slot.add(OFF_JOINT_BODY2) as *const AtomicU64)).store(body2, Ordering::Relaxed);
            for (axis, value) in anchor1.iter().enumerate() {
                (&*(slot.add(OFF_JOINT_ANCHOR1 + axis * 8) as *const AtomicU64))
                    .store(value.to_bits(), Ordering::Relaxed);
            }
            for (axis, value) in anchor2.iter().enumerate() {
                (&*(slot.add(OFF_JOINT_ANCHOR2 + axis * 8) as *const AtomicU64))
                    .store(value.to_bits(), Ordering::Relaxed);
            }
            for (axis, value) in impulse.iter().enumerate() {
                (&*(slot.add(OFF_JOINT_IMPULSE + axis * 8) as *const AtomicU64))
                    .store(value.to_bits(), Ordering::Relaxed);
            }
            (&*(slot.add(OFF_JOINT_DOF_COUNT) as *const AtomicU32))
                .store(dof_count, Ordering::Relaxed);
            for offset in (OFF_JOINT_RESERVED..JOINT_SLOT_BYTES).step_by(4) {
                (&*(slot.add(offset) as *const AtomicU32)).store(0, Ordering::Relaxed);
            }

            gen_ptr.store(current_gen.wrapping_add(2), Ordering::Release);
        }
    }

    /// Mark a joint record as empty (generation 0, which is what a host treats
    /// as "no joint in this slot").
    pub fn clear_joint_slot(&self, index: u32) {
        if !self.has_joint_slots() || index >= self.spec.max_joints {
            return;
        }
        let slot = self.joint_slot_ptr(index);
        unsafe {
            (&*(slot as *const AtomicU64)).store(0, Ordering::Release);
        }
    }

    /// Publish the number of joints the caller just flushed and reclaim the
    /// records the previous flush filled but this one did not.
    ///
    /// Same shape as [`Arena::finish_body_flush`]: only `[active .. previous]` is
    /// cleared, so a stable joint count costs no write bandwidth at all.
    pub fn finish_joint_flush(&self, active: u32) {
        if !self.has_joint_slots() {
            return;
        }
        self.set_joint_count(active);
        let prev = self.prev_joint_active_count.load(Ordering::Relaxed);
        if active < prev {
            for i in active..prev {
                self.clear_joint_slot(i);
            }
        }
        self.prev_joint_active_count
            .store(active, Ordering::Relaxed);
    }
}
