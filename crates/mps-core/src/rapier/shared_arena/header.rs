//! `shared_arena::header` submodule — header field accessors, flag
//! manipulation, integration-params and force-summary region writes.
//!
//! Split out of the original 1028-line `shared_arena.rs` per OPTIMIZATION.md
//! §N5.  All methods here extend [`super::SharedPhysicsArena`] and address
//! raw header bytes via the `OFF_*` constants re-exported from `super`.

use std::sync::atomic::{AtomicU32, Ordering};

impl super::SharedPhysicsArena {
    // -----------------------------------------------------------------------
    // Header initialisation
    // -----------------------------------------------------------------------

    /// Write the static header: magic, layout version, capacities, strides and
    /// the region offsets the host reads instead of recomputing them.
    ///
    /// Called once by [`super::SharedPhysicsArena::new`] on a freshly zeroed
    /// arena, before any host can see it, so plain unaligned stores are enough.
    pub(super) fn init_header(&self) {
        use super::{
            COLLIDER_SLOT_STRIDE, EVENT_SLOT_STRIDE, MPS_ARENA_VERSION, MPS_CORE_ARENA_MAGIC,
            MPS_CORE_BODY_SLOT_STRIDE, MPS_CORE_CMD_SLOT_STRIDE, OFF_BODY_HANDLE_MAP, OFF_CMD_RING,
            OFF_COLLIDER_SLOTS, OFF_EVENT_RING, OFF_FORCE_REPORT, OFF_FORCE_SUMMARY,
            OFF_INTEGRATION_PARAMS,
        };
        unsafe {
            (self.at(0) as *mut u64).write_unaligned(MPS_CORE_ARENA_MAGIC);
            (self.at(8) as *mut u32).write_unaligned(MPS_ARENA_VERSION);
            (self.at(12) as *mut u32).write_unaligned(0);
            (self.at(16) as *mut u32).write_unaligned(self.max_bodies);
            (self.at(20) as *mut u32).write_unaligned(self.max_colliders);
            (self.at(24) as *mut u32).write_unaligned(self.max_events);
            (self.at(28) as *mut u32).write_unaligned(self.max_commands);
            (self.at(48) as *mut u32).write_unaligned(MPS_CORE_BODY_SLOT_STRIDE);
            (self.at(52) as *mut u32).write_unaligned(COLLIDER_SLOT_STRIDE);
            (self.at(56) as *mut u32).write_unaligned(MPS_CORE_CMD_SLOT_STRIDE);
            (self.at(60) as *mut u32).write_unaligned(EVENT_SLOT_STRIDE);
            // Region offsets (Java reads these instead of recomputing)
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

    /// Events dropped because the ring was full (since arena creation).
    pub fn dropped_events(&self) -> u32 {
        self.dropped_events.load(Ordering::Relaxed)
    }

    pub fn header_u32(&self, offset: usize) -> u32 {
        use std::sync::atomic::{AtomicU32, Ordering};
        debug_assert_eq!(offset % std::mem::align_of::<AtomicU32>(), 0);
        unsafe { (&*(self.at(offset) as *const AtomicU32)).load(Ordering::Acquire) }
    }

    pub(super) fn set_header_u32(&self, offset: usize, value: u32) {
        use std::sync::atomic::{AtomicU32, Ordering};
        debug_assert_eq!(offset % std::mem::align_of::<AtomicU32>(), 0);
        unsafe { (&*(self.at(offset) as *const AtomicU32)).store(value, Ordering::Release) }
    }

    /// Add `by` to a diagnostic counter in the header and return the new value.
    ///
    /// `Relaxed` matches the event-drop counter: these are tallies the host
    /// reads after the step, not synchronisation edges.
    pub(super) fn bump_header_u32(&self, offset: usize, by: u32) -> u32 {
        use std::sync::atomic::{AtomicU32, Ordering};
        debug_assert_eq!(offset % std::mem::align_of::<AtomicU32>(), 0);
        unsafe { (&*(self.at(offset) as *const AtomicU32)).fetch_add(by, Ordering::Relaxed) + by }
    }

    pub fn header_u64(&self, offset: usize) -> u64 {
        use std::sync::atomic::{AtomicU64, Ordering};
        debug_assert_eq!(offset % std::mem::align_of::<AtomicU64>(), 0);
        unsafe { (&*(self.at(offset) as *const AtomicU64)).load(Ordering::Acquire) }
    }

    /// Set flags in the header atomically.
    pub fn set_flags(&self, flags: u32) {
        let ptr = self.at(12) as *mut AtomicU32;
        unsafe {
            (*ptr).fetch_or(flags, Ordering::Release);
        }
    }

    /// Clear flags in the header atomically.
    pub fn clear_flags(&self, flags: u32) {
        let ptr = self.at(12) as *mut AtomicU32;
        unsafe {
            (*ptr).fetch_and(!flags, Ordering::Release);
        }
    }

    // -----------------------------------------------------------------------
    // Integration parameters (zero-JNI read/write by Java)
    // -----------------------------------------------------------------------

    /// Flush integration parameters into the arena's integration_params region.
    pub fn flush_integration_params(
        &self,
        dt: f64,
        solver_iterations: u32,
        ccd_substeps: u32,
        gravity: &rapier3d::prelude::Vector,
    ) {
        let base = self.integration_params_offset;
        use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
        unsafe {
            (&*(self.at(base) as *const AtomicU64)).store(dt.to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 8) as *const AtomicU32)).store(solver_iterations, Ordering::Relaxed);
            (&*(self.at(base + 12) as *const AtomicU32)).store(ccd_substeps, Ordering::Relaxed);
            (&*(self.at(base + 16) as *const AtomicU64))
                .store(gravity.x.to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 24) as *const AtomicU64))
                .store(gravity.y.to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 32) as *const AtomicU64))
                .store(gravity.z.to_bits(), Ordering::Relaxed);
        }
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
        let base = self.force_summary_offset;
        use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
        unsafe {
            (&*(self.at(base) as *const AtomicU64))
                .store(max_reynolds.to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 8) as *const AtomicU64))
                .store(total_external_force.x.to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 16) as *const AtomicU64))
                .store(total_external_force.y.to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 24) as *const AtomicU64))
                .store(total_external_force.z.to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 32) as *const AtomicU64))
                .store(total_drag_force.x.to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 40) as *const AtomicU64))
                .store(total_drag_force.y.to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 48) as *const AtomicU64))
                .store(total_drag_force.z.to_bits(), Ordering::Relaxed);
            (&*(self.at(base + 56) as *const AtomicU32)).store(drag_body_count, Ordering::Relaxed);
            (&*(self.at(base + 60) as *const AtomicU32))
                .store(ext_force_body_count, Ordering::Relaxed);
        }
    }
}
