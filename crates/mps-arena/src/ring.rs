//! `mps_arena::ring` — the lock-free SPSC command ring (host to engine) and the
//! event ring (engine to host).
//!
//! # Command ring protocol
//!
//! The host is the sole producer, the engine the sole consumer.  Before writing
//! any command, the host must declare the protocol it speaks by writing
//! `protocol_version << 16` into the header `flags` field (offset 12); the bit
//! range leaves the arena's own low flags untouched.  A host that declares
//! nothing, or declares a version this build does not speak, gets every command
//! rejected — the alternative (writing v2 slots into a v3 ring) would be silent
//! memory misinterpretation.
//!
//! For each command, the host writes a command slot at
//! `cmd_ring_offset + cmd_write * cmd_slot_stride` and then bumps `cmd_write`
//! (header offset 44).  At the start of a step the engine drains slots
//! `[0, min(cmd_write, max_commands))` and resets `cmd_write` to 0, so the ring
//! never wraps within a frame and `cmd_write` doubles as the pending-command
//! count.  A `cmd_write` beyond the capacity is clamped (a buggy producer must
//! not make the engine read past the ring into the event ring) and reported, so
//! commands cannot disappear silently.
//!
//! # Memory orderings
//!
//! The orderings here are the load-bearing bit: the drain uses plain
//! `read_unaligned` (the host has already published with `Release` on its
//! `cmd_write` index bump, and the engine reads after observing a non-zero
//! `OFF_CMD_WRITE`); event pushes use `Release` on `event_write` and `Acquire`
//! on `event_read`.  The SPSC tests in `mps-test` should be re-validated under
//! Miri after any change to this file.
//!
//! # Event ring protocol
//!
//! The engine is the sole producer here, the host the consumer.  A full ring is
//! a throughput signal, not a failed step: the event is dropped and counted in
//! [`Arena::dropped_events`](crate::Arena::dropped_events) instead of reporting
//! an error, because a successful step must not leave a stale `ERR_CAPACITY`
//! behind.
//!
//! The ring is optional: an arena with an event capacity of 0 (or a zero event
//! slot stride in its [`ArenaSpec`](crate::ArenaSpec)) has no event region at
//! all, and an event pushed into it is dropped and counted by the same rule —
//! there is no index to wrap and no slot to write.

use std::sync::atomic::Ordering;

use crate::Arena;
use crate::header::{
    CMD_HOST_PROTOCOL_SHIFT, EVENT_SLOT_BYTES, OFF_CMD_REJECTED, OFF_CMD_WRITE,
    OFF_EVENT_COLLIDER1, OFF_EVENT_COLLIDER2, OFF_EVENT_COUNT, OFF_EVENT_FLAGS, OFF_EVENT_FORCE0,
    OFF_EVENT_KIND, OFF_FLAGS,
};
use crate::layout::{
    CMD_ARG_COUNT, CMD_ARG_STRIDE, CMD_OFF_ARG0, CMD_OFF_BODY, CMD_OFF_TYPE, Command,
};

impl Arena {
    // -----------------------------------------------------------------------
    // Command ring (the host writes, the engine reads)
    // -----------------------------------------------------------------------

    fn cmd_slot_ptr(&self, index: u32) -> *mut u8 {
        let wrapped = index % self.max_commands;
        self.at(self.cmd_ring_offset + wrapped as usize * self.spec.cmd_slot_stride as usize)
    }

    /// The command-protocol version the host declared in header `flags`.
    ///
    /// `0` means "the host never declared one" — a v2 host, or a host that
    /// forgot the handshake.  See [`crate::header::CMD_PROTOCOL_VERSION`].
    pub fn host_protocol(&self) -> u32 {
        self.header_u32(OFF_FLAGS) >> CMD_HOST_PROTOCOL_SHIFT
    }

    /// Declare the command-protocol version this host speaks.
    ///
    /// This is the write half of the handshake: a host calls it once after
    /// mapping the arena, before the first command, and the drain then accepts
    /// the batch only when the declaration matches what this build speaks.
    pub fn declare_protocol(&self, version: u32) {
        self.set_flags(version << CMD_HOST_PROTOCOL_SHIFT);
    }

    /// Commands the drain rejected since the arena was created.
    ///
    /// A rejected command is reported through the error slot as well, but only
    /// the first one per step names a message; this counter covers the rest and
    /// survives a later successful step clearing the slot.
    pub fn rejected_commands(&self) -> u32 {
        self.header_u32(OFF_CMD_REJECTED)
    }

    /// Number of commands the host has written and that no step has drained yet.
    pub fn pending_command_count(&self) -> u32 {
        self.header_u32(OFF_CMD_WRITE)
    }

    /// Whether the host wrote more commands than the ring holds.
    pub fn command_ring_overflow(&self) -> bool {
        self.pending_command_count() > self.max_commands
    }

    /// Account for one rejected command.
    ///
    /// `Relaxed` matches the event-drop counter: this is a diagnostic tally, not
    /// a synchronisation edge, and the host reads it after the step that
    /// incremented it.
    pub fn note_rejected_command(&self) {
        self.bump_header_u32(OFF_CMD_REJECTED, 1);
    }

    /// Account for a whole rejected batch (a protocol mismatch rejects every
    /// command in it).
    pub fn note_rejected_commands(&self, count: u32) {
        if count != 0 {
            self.bump_header_u32(OFF_CMD_REJECTED, count);
        }
    }

    /// Drain all pending commands from the command ring.
    ///
    /// The caller validates and applies each [`Command`]; this crate only reads
    /// the slots.  The write index is reset to 0 before returning, so every
    /// drained frame starts with an empty ring.
    pub fn drain_commands(&self) -> Vec<Command> {
        let mut commands = Vec::new();
        // Clamp to ring capacity: a buggy/overflowing producer must not make us
        // read past the command ring into the event ring.
        let write = self.pending_command_count().min(self.max_commands);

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

    // -----------------------------------------------------------------------
    // Event ring (the engine writes, the host reads)
    // -----------------------------------------------------------------------

    /// Pointer to event slot `index` (only called when the ring exists).
    fn event_slot_ptr(&self, index: u32) -> *mut u8 {
        let wrapped = index % self.max_events;
        self.at(self.event_ring_offset + wrapped as usize * self.spec.event_slot_stride as usize)
    }

    /// Events dropped because the ring was full (since arena creation).
    pub fn dropped_events(&self) -> u32 {
        self.dropped_events.load(Ordering::Relaxed)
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
        if !self.has_event_ring() {
            // No event ring at all (`mps-cosmos` has none): there is no slot to
            // wrap an index into, so the event is dropped and counted instead of
            // addressing a region that does not exist.
            self.dropped_events.fetch_add(1, Ordering::Relaxed);
            return;
        }
        let write = self.event_write.load(Ordering::Relaxed);
        let read = self.event_read.load(Ordering::Acquire);

        // Ring full check
        if write.wrapping_sub(read) >= self.max_events {
            // A full ring is a throughput signal, not a failed step: count the
            // drop and let the host read the counter. Leaving ERR_CAPACITY in
            // the error slot would make a successful step look failed.
            self.dropped_events.fetch_add(1, Ordering::Relaxed);
            return; // drop event (ring full)
        }

        let slot = self.event_slot_ptr(write);

        let flags: u32 = if sensor { 1 } else { 0 } | if removed { 2 } else { 0 };

        debug_assert!(
            self.spec.event_slot_stride as usize >= EVENT_SLOT_BYTES,
            "the event slot stride has to hold at least one whole record",
        );
        unsafe {
            (slot.add(OFF_EVENT_KIND) as *mut u32).write_unaligned(if started { 0 } else { 1 });
            (slot.add(OFF_EVENT_COLLIDER1) as *mut u32).write_unaligned(collider1);
            (slot.add(OFF_EVENT_COLLIDER2) as *mut u32).write_unaligned(collider2);
            (slot.add(OFF_EVENT_FLAGS) as *mut u32).write_unaligned(flags);
            // Zero out force fields
            (slot.add(OFF_EVENT_FORCE0) as *mut f64).write_unaligned(0.0);
            (slot.add(OFF_EVENT_FORCE0 + 8) as *mut f64).write_unaligned(0.0);
            (slot.add(OFF_EVENT_FORCE0 + 16) as *mut f64).write_unaligned(0.0);
            (slot.add(OFF_EVENT_FORCE0 + 24) as *mut f64).write_unaligned(0.0);
            (slot.add(OFF_EVENT_FORCE0 + 32) as *mut f64).write_unaligned(0.0);
            (slot.add(OFF_EVENT_FORCE0 + 40) as *mut f64).write_unaligned(0.0);
        }

        self.event_write
            .store(write.wrapping_add(1), Ordering::Release);
        // Update header event count
        let count = write.wrapping_add(1).wrapping_sub(read);
        self.set_header_u32(OFF_EVENT_COUNT, count.min(self.max_events));
    }

    /// Push a contact force event to the event ring.
    #[allow(clippy::too_many_arguments)] // layout-frozen slot writer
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
        if !self.has_event_ring() {
            // Same rule as `push_collision_event`: without a ring the event is
            // dropped and counted, never written into a nonexistent region.
            self.dropped_events.fetch_add(1, Ordering::Relaxed);
            return;
        }
        let write = self.event_write.load(Ordering::Relaxed);
        let read = self.event_read.load(Ordering::Acquire);

        if write.wrapping_sub(read) >= self.max_events {
            self.dropped_events.fetch_add(1, Ordering::Relaxed);
            return;
        }

        let slot = self.event_slot_ptr(write);

        debug_assert!(
            self.spec.event_slot_stride as usize >= EVENT_SLOT_BYTES,
            "the event slot stride has to hold at least one whole record",
        );
        unsafe {
            (slot.add(OFF_EVENT_KIND) as *mut u32).write_unaligned(2); // ContactForce
            (slot.add(OFF_EVENT_COLLIDER1) as *mut u32).write_unaligned(collider1);
            (slot.add(OFF_EVENT_COLLIDER2) as *mut u32).write_unaligned(collider2);
            (slot.add(OFF_EVENT_FLAGS) as *mut u32).write_unaligned(0);
            (slot.add(OFF_EVENT_FORCE0) as *mut f64).write_unaligned(total_force_x);
            (slot.add(OFF_EVENT_FORCE0 + 8) as *mut f64).write_unaligned(total_force_y);
            (slot.add(OFF_EVENT_FORCE0 + 16) as *mut f64).write_unaligned(total_force_z);
            (slot.add(OFF_EVENT_FORCE0 + 24) as *mut f64).write_unaligned(total_force_mag);
            (slot.add(OFF_EVENT_FORCE0 + 32) as *mut f64).write_unaligned(max_force_x);
            (slot.add(OFF_EVENT_FORCE0 + 40) as *mut f64).write_unaligned(max_force_y);
        }

        self.event_write
            .store(write.wrapping_add(1), Ordering::Release);
        let count = write.wrapping_add(1).wrapping_sub(read);
        self.set_header_u32(OFF_EVENT_COUNT, count.min(self.max_events));
    }

    /// Reset the event ring (called after the host drained its events).
    pub fn reset_event_ring(&self) {
        let write = self.event_write.load(Ordering::Relaxed);
        self.event_read.store(write, Ordering::Release);
        self.set_header_u32(OFF_EVENT_COUNT, 0);
    }

    /// Republish `event_count` from the producer/consumer indices.
    ///
    /// The ring may already contain events from an earlier push, so the count a
    /// host reads has to be the *pending* count — using the number of events a
    /// single flush produced made a full ring appear empty and hid drops.
    pub fn sync_event_count(&self) {
        let write = self.event_write.load(Ordering::Acquire);
        let read = self.event_read.load(Ordering::Acquire);
        self.set_header_u32(
            OFF_EVENT_COUNT,
            write.wrapping_sub(read).min(self.max_events),
        );
    }
}
