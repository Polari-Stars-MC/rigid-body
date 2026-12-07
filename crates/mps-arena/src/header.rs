//! `mps_arena::header` — the header wire format: field offsets, flag bits, the
//! command-protocol handshake, and the small fixed regions a host reads
//! zero-JNI (integration parameters, force summary).
//!
//! # Header layout (all fields 8-byte aligned)
//!
//! ```text
//! Offset  Size   Field
//! 0       8      magic (u64, identifies the arena flavour; from the spec)
//! 8       4      version (u32, layout version; from the spec)
//! 12      4      flags (u32 — bits 0..16 are the arena's own flags, bits
//!                16..32 carry the command-protocol version the host speaks;
//!                see [`CMD_PROTOCOL_VERSION`])
//! 16      4      max_bodies (u32)
//! 20      4      max_colliders (u32)
//! 24      4      max_events (u32)
//! 28      4      max_commands (u32)
//! 32      4      body_count (u32, live bodies)
//! 36      4      collider_count (u32, live colliders)
//! 40      4      event_count (u32, pending events)
//! 44      4      cmd_write (u32 — command write index / pending count:
//!                the host bumps it for each command written,
//!                this crate resets it to 0 after draining)
//! 48      4      body_slot_stride (u32)
//! 52      4      collider_slot_stride (u32)
//! 56      4      cmd_slot_stride (u32)
//! 60      4      event_slot_stride (u32)
//! 64      8      body_handle_map_offset (u64, offset from the arena base)
//! 72      8      force_report_offset (u64, per-force-type breakdown)
//! 80      8      integration_params_offset (u64, 40-byte region)
//! 88      8      force_summary_offset (u64, 64-byte region)
//! 96      8      cmd_ring_offset (u64)
//! 104     8      event_ring_offset (u64)
//! 112     8      collider_slots_offset (u64)
//! 120     4      force_law_count (u32, number of active force-type entries)
//! 124     4      cmd_rejected (u32 — cumulative commands the drain rejected;
//!                written by the engine, read by the host)
//! ```
//!
//! Region offsets are written into the header when the arena is created; a host
//! must read them from the header instead of recomputing them from capacities.
//! An offset of **0** means the arena does not have that region at all (it
//! occupies no bytes): that is how an arena with no collider slots, no event
//! ring and no force-law diagnostics says "none" — see
//! [`crate::layout::ArenaSpec`] and [`crate::segments::LayoutSpec`].
//!
//! # Why the offsets are constants and the strides are not
//!
//! The header *shape* is the protocol, so it is identical in every arena that
//! speaks it (a host reads the same word at the same offset in either one). The
//! *values* it carries — magic, version, strides, capacities — are per-arena and
//! come from [`crate::layout::ArenaSpec`].

use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

use crate::Arena;

/// Header offset of the magic word (`u64`).
pub const OFF_MAGIC: usize = 0;
/// Header offset of the layout version (`u32`).
pub const OFF_VERSION: usize = 8;
/// Header offset of `flags`: bits 0..16 are the arena's own flags, bits 16..32
/// carry the command-protocol version declared by the host.
pub const OFF_FLAGS: usize = 12;
/// Header offset of `max_bodies` (`u32`).
pub const OFF_MAX_BODIES: usize = 16;
/// Header offset of `max_colliders` (`u32`).
pub const OFF_MAX_COLLIDERS: usize = 20;
/// Header offset of `max_events` (`u32`).
pub const OFF_MAX_EVENTS: usize = 24;
/// Header offset of `max_commands` (`u32`).
pub const OFF_MAX_COMMANDS: usize = 28;
/// Header offset of `body_count` (`u32`, bodies flushed by the last step).
pub const OFF_BODY_COUNT: usize = 32;
/// Header offset of `collider_count` (`u32`, colliders flushed by the last step).
pub const OFF_COLLIDER_COUNT: usize = 36;
/// Header offset of `event_count` (`u32`, events pending in the event ring).
pub const OFF_EVENT_COUNT: usize = 40;
/// Header offset of `cmd_write` (`u32`): the SPSC command-ring write index,
/// which doubles as the pending-command count.
pub const OFF_CMD_WRITE: usize = 44;
/// Header offset of `body_slot_stride` (`u32`).
pub const OFF_BODY_SLOT_STRIDE: usize = 48;
/// Header offset of `collider_slot_stride` (`u32`).
pub const OFF_COLLIDER_SLOT_STRIDE: usize = 52;
/// Header offset of `cmd_slot_stride` (`u32`).
pub const OFF_CMD_SLOT_STRIDE: usize = 56;
/// Header offset of `event_slot_stride` (`u32`).
pub const OFF_EVENT_SLOT_STRIDE: usize = 60;
/// Header offset of `body_handle_map_offset` (`u64`).
pub const OFF_BODY_HANDLE_MAP: usize = 64;
/// Header offset of `force_report_offset` (`u64`).
pub const OFF_FORCE_REPORT: usize = 72;
/// Header offset of `integration_params_offset` (`u64`).
pub const OFF_INTEGRATION_PARAMS: usize = 80;
/// Header offset of `force_summary_offset` (`u64`).
pub const OFF_FORCE_SUMMARY: usize = 88;
/// Header offset of `cmd_ring_offset` (`u64`).
pub const OFF_CMD_RING: usize = 96;
/// Header offset of `event_ring_offset` (`u64`).
pub const OFF_EVENT_RING: usize = 104;
/// Header offset of `collider_slots_offset` (`u64`).
pub const OFF_COLLIDER_SLOTS: usize = 112;
/// Header offset of `force_law_count` (`u32`).
pub const OFF_FORCE_LAW_COUNT: usize = 120;
/// Header offset of the cumulative rejected-command counter (`u32`).
pub const OFF_CMD_REJECTED: usize = 124;

/// Command-protocol version this crate speaks.
///
/// The host declares the version it speaks in header `flags`, shifted left by
/// [`CMD_HOST_PROTOCOL_SHIFT`]; the drain rejects every command when the
/// declaration is missing or differs, because reading a slot layout the host did
/// not write is silent memory misinterpretation.
pub const CMD_PROTOCOL_VERSION: u32 = 3;
/// Bit offset of the host's protocol declaration inside the header `flags` field.
pub const CMD_HOST_PROTOCOL_SHIFT: u32 = 16;

/// Integration-params region: `dt(8) + solver_iterations(4) + ccd_substeps(4) +
/// gravity(24)`.
pub const INTEGRATION_PARAMS_SIZE: usize = 40;
/// Force-summary region: `max_reynolds(8) + external force(24) + drag force(24) +
/// counts(8)`.
pub const FORCE_SUMMARY_SIZE: usize = 64;
/// Number of per-force-type contribution slots in the force-report region.
pub const FORCE_REPORT_SLOTS: usize = 32;
/// Bytes per force-report contribution slot.
pub const FORCE_REPORT_SLOT_SIZE: usize = 32;

impl Arena {
    // -----------------------------------------------------------------------
    // Header initialisation
    // -----------------------------------------------------------------------

    /// Write the static header: magic, layout version, capacities, strides and
    /// the region offsets the host reads instead of recomputing them.
    ///
    /// Called once by [`Arena::new`] on a freshly zeroed arena, before any host
    /// can see it, so plain unaligned stores are enough.
    pub(crate) fn init_header(&self) {
        let spec = self.spec;
        unsafe {
            (self.at(OFF_MAGIC) as *mut u64).write_unaligned(spec.magic);
            (self.at(OFF_VERSION) as *mut u32).write_unaligned(spec.version);
            (self.at(OFF_FLAGS) as *mut u32).write_unaligned(0);
            (self.at(OFF_MAX_BODIES) as *mut u32).write_unaligned(self.max_bodies);
            (self.at(OFF_MAX_COLLIDERS) as *mut u32).write_unaligned(self.max_colliders);
            (self.at(OFF_MAX_EVENTS) as *mut u32).write_unaligned(self.max_events);
            (self.at(OFF_MAX_COMMANDS) as *mut u32).write_unaligned(self.max_commands);
            (self.at(OFF_BODY_SLOT_STRIDE) as *mut u32).write_unaligned(spec.body_slot_stride);
            (self.at(OFF_COLLIDER_SLOT_STRIDE) as *mut u32)
                .write_unaligned(spec.collider_slot_stride);
            (self.at(OFF_CMD_SLOT_STRIDE) as *mut u32).write_unaligned(spec.cmd_slot_stride);
            (self.at(OFF_EVENT_SLOT_STRIDE) as *mut u32).write_unaligned(spec.event_slot_stride);
            // Region offsets (the host reads these instead of recomputing)
            (self.at(OFF_BODY_HANDLE_MAP) as *mut u64)
                .write_unaligned(self.body_handle_map_offset as u64);
            (self.at(OFF_FORCE_REPORT) as *mut u64)
                .write_unaligned(self.force_report_offset as u64);
            (self.at(OFF_INTEGRATION_PARAMS) as *mut u64)
                .write_unaligned(self.integration_params_offset as u64);
            (self.at(OFF_FORCE_SUMMARY) as *mut u64)
                .write_unaligned(self.force_summary_offset as u64);
            (self.at(OFF_CMD_RING) as *mut u64).write_unaligned(self.cmd_ring_offset as u64);
            (self.at(OFF_EVENT_RING) as *mut u64).write_unaligned(self.event_ring_offset as u64);
            (self.at(OFF_COLLIDER_SLOTS) as *mut u64)
                .write_unaligned(self.collider_slots_offset as u64);
        }
    }

    // -----------------------------------------------------------------------
    // Header accessors
    // -----------------------------------------------------------------------

    /// Read a header word as an atomic `u32`.
    pub fn header_u32(&self, offset: usize) -> u32 {
        debug_assert_eq!(offset % std::mem::align_of::<AtomicU32>(), 0);
        unsafe { (&*(self.at(offset) as *const AtomicU32)).load(Ordering::Acquire) }
    }

    /// Write a header word as an atomic `u32`.
    pub fn set_header_u32(&self, offset: usize, value: u32) {
        debug_assert_eq!(offset % std::mem::align_of::<AtomicU32>(), 0);
        unsafe { (&*(self.at(offset) as *const AtomicU32)).store(value, Ordering::Release) }
    }

    /// Add `by` to a diagnostic counter in the header and return the new value.
    ///
    /// `Relaxed` matches the event-drop counter: these are tallies the host
    /// reads after the step, not synchronisation edges.
    pub(crate) fn bump_header_u32(&self, offset: usize, by: u32) -> u32 {
        debug_assert_eq!(offset % std::mem::align_of::<AtomicU32>(), 0);
        unsafe { (&*(self.at(offset) as *const AtomicU32)).fetch_add(by, Ordering::Relaxed) + by }
    }

    /// Read a header word as an atomic `u64`.
    pub fn header_u64(&self, offset: usize) -> u64 {
        debug_assert_eq!(offset % std::mem::align_of::<AtomicU64>(), 0);
        unsafe { (&*(self.at(offset) as *const AtomicU64)).load(Ordering::Acquire) }
    }

    /// Set flags in the header atomically.
    pub fn set_flags(&self, flags: u32) {
        let ptr = self.at(OFF_FLAGS) as *mut AtomicU32;
        unsafe {
            (*ptr).fetch_or(flags, Ordering::Release);
        }
    }

    /// Clear flags in the header atomically.
    pub fn clear_flags(&self, flags: u32) {
        let ptr = self.at(OFF_FLAGS) as *mut AtomicU32;
        unsafe {
            (*ptr).fetch_and(!flags, Ordering::Release);
        }
    }

    /// The `flags` word, including both the arena's own bits and the host's
    /// protocol declaration.
    pub fn flags(&self) -> u32 {
        self.header_u32(OFF_FLAGS)
    }

    // -----------------------------------------------------------------------
    // Integration parameters (zero-JNI read/write by the host)
    // -----------------------------------------------------------------------

    /// Flush integration parameters into the integration_params region.
    ///
    /// An arena that does not publish the region (offset 0, see
    /// [`crate::layout::ArenaSpec::has_force_regions`]) drops the write instead
    /// of storing into the header at offset 0.
    pub fn write_integration_params(
        &self,
        dt: f64,
        solver_iterations: u32,
        ccd_substeps: u32,
        gravity: [f64; 3],
    ) {
        let base = self.integration_params_offset;
        if base == 0 {
            return;
        }
        unsafe {
            (&*(self.at(base) as *const AtomicU64)).store(dt.to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 8) as *const AtomicU32)).store(solver_iterations, Ordering::Relaxed);
            (&*(self.at(base + 12) as *const AtomicU32)).store(ccd_substeps, Ordering::Relaxed);
            (&*(self.at(base + 16) as *const AtomicU64))
                .store(gravity[0].to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 24) as *const AtomicU64))
                .store(gravity[1].to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 32) as *const AtomicU64))
                .store(gravity[2].to_bits(), Ordering::Relaxed);
        }
    }

    /// Flush the aggregate force summary into the force_summary region.
    ///
    /// Same rule as [`Arena::write_integration_params`]: an arena without the
    /// region (offset 0) drops the write.
    pub fn write_force_summary(
        &self,
        max_reynolds: f64,
        total_external_force: [f64; 3],
        total_drag_force: [f64; 3],
        drag_body_count: u32,
        ext_force_body_count: u32,
    ) {
        let base = self.force_summary_offset;
        if base == 0 {
            return;
        }
        unsafe {
            (&*(self.at(base) as *const AtomicU64))
                .store(max_reynolds.to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 8) as *const AtomicU64))
                .store(total_external_force[0].to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 16) as *const AtomicU64))
                .store(total_external_force[1].to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 24) as *const AtomicU64))
                .store(total_external_force[2].to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 32) as *const AtomicU64))
                .store(total_drag_force[0].to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 40) as *const AtomicU64))
                .store(total_drag_force[1].to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 48) as *const AtomicU64))
                .store(total_drag_force[2].to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 56) as *const AtomicU32)).store(drag_body_count, Ordering::Relaxed);
            (&*(self.at(base + 60) as *const AtomicU32))
                .store(ext_force_body_count, Ordering::Relaxed);
        }
    }
}
