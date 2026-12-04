//! Step-end published read-only mirror of rigid-body poses.
//!
//! # Why this exists
//!
//! `world_step` holds the world gate exclusively for a whole frame (force laws,
//! `pipeline.step`, soft/fluid/granular read-back). Every `world_ref` query that
//! arrives during that window waits for the step to finish, so a host that reads
//! poses or casts rays from a render/net thread pays a full step of latency at
//! the tail — microseconds to milliseconds, depending on the scene.
//!
//! The mirror removes that wait without weakening the exclusive gate: the step
//! thread copies the final poses into a seqlock-protected buffer at the end of
//! every step, and the read-only entry points ([`world_body_pose_mirror`] and
//! friends) read that buffer **without touching the gate at all**. A reader
//! therefore never blocks, and never observes a torn pose: it either gets a
//! consistent snapshot from tick N or no answer at all.
//!
//! # Cost
//!
//! * Disabled (default): the mirror is three atomics and one pointer; `publish`
//!   is a load plus a branch, so a world that never enables it pays nothing.
//! * Enabled: one 64-byte cache line per published body (`generation`,
//!   translation, rotation as `f64` bits) and one O(n) store pass per step. The
//!   pose pass reads the same `bodies` the arena flush already walks, so it does
//!   not add a second traversal of the work buffers.
//!
//! # Semantics
//!
//! A mirror read returns the pose **as of the last completed step**. It does not
//! see mutations that were applied after that step, so a host that writes a pose
//! and immediately mirrors it will still see the previous value. That is why the
//! mirror is opt-in: hosts that need write-then-read visibility keep using the
//! locked getters.
//!
//! # Capacity
//!
//! The buffer is sized once, when the mirror is enabled. Publishing never
//! reallocates: a scene that grows past the reserved capacity has its extra
//! bodies reported by `world_mirror_stats` and simply not mirrored.
//! Reallocating would have to free a buffer a reader may still be walking, and
//! leaking the old one per growth event is a worse trade than asking the host to
//! reserve once.

use std::sync::atomic::{AtomicBool, AtomicPtr, AtomicU64, AtomicUsize, Ordering};

use crate::rapier::error::{
    ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, ERR_UNSUPPORTED, clear_error, ffi_guard, set_error,
};
use crate::rapier::ffi::Bool;
use crate::rapier::ffi::types::{WorldHandle, world_handle_unlocked};

/// Value slots per body: generation + translation(3) + rotation/quaternion(4).
/// Eight `u64` = one cache line, so a published body is one line wide.
pub(crate) const SLOTS_PER_BODY: usize = 8;
const SLOT_GENERATION: usize = 0;
const SLOT_TRANSLATION: usize = 1;
const SLOT_ROTATION: usize = 4;

/// Upper bound on the reserved body count, mirroring the arena conventions
/// elsewhere in this crate: the C ABI carries a bare count, so it is capped
/// before any allocation is sized from it.
pub const MAX_MIRROR_BODIES: u32 = 1 << 20;

/// Lock-free, seqlock-published pose snapshot. Lives in the `WorldHandle` shell
/// (never freed) so readers can reach it without taking the world gate.
pub(crate) struct BodyMirror {
    /// Set by `world_mirror_enable`; `false` means `publish` is a no-op.
    enabled: AtomicBool,
    /// Odd while a step is copying poses, even when the snapshot is complete.
    seq: AtomicU64,
    /// Number of completed publishes, i.e. the tick the snapshot belongs to.
    tick: AtomicU64,
    /// Bodies published by the last pass (bounded by `capacity`).
    count: AtomicU64,
    /// Reserved body count, fixed at enable time.
    capacity: AtomicUsize,
    /// Leaked `capacity * SLOTS_PER_BODY` atomics. Never freed and never
    /// reallocated while any reader may hold it; re-enabling leaks the previous
    /// buffer on purpose.
    slots: AtomicPtr<AtomicU64>,
    /// Total number of publishes so far that had to drop bodies because the
    /// scene grew past `capacity`.
    overflow: AtomicU64,
}

impl BodyMirror {
    pub(crate) const fn new() -> Self {
        Self {
            enabled: AtomicBool::new(false),
            seq: AtomicU64::new(0),
            tick: AtomicU64::new(0),
            count: AtomicU64::new(0),
            capacity: AtomicUsize::new(0),
            slots: AtomicPtr::new(std::ptr::null_mut()),
            overflow: AtomicU64::new(0),
        }
    }

    pub(crate) fn is_enabled(&self) -> bool {
        self.enabled.load(Ordering::Acquire)
    }

    /// Reserve `capacity` body slots and turn the mirror on.
    ///
    /// Returns `false` when `capacity` is zero or above [`MAX_MIRROR_BODIES`].
    /// Enabling twice replaces the buffer; the previous allocation is leaked
    /// because a reader may still be walking it (see the module docs).
    pub(crate) fn enable(&self, capacity: u32) -> bool {
        let capacity = capacity as usize;
        if capacity == 0 || capacity > MAX_MIRROR_BODIES as usize {
            return false;
        }
        // Publish the new snapshot as empty before swapping the buffer, so a
        // reader that already loaded the old pointer cannot pair it with a
        // non-zero `count`.
        self.enabled.store(false, Ordering::Release);
        self.seq.fetch_add(1, Ordering::AcqRel);
        self.count.store(0, Ordering::Release);

        let slots = Box::into_raw(
            (0..capacity * SLOTS_PER_BODY)
                .map(|_| AtomicU64::new(0))
                .collect::<Vec<_>>()
                .into_boxed_slice(),
        ) as *mut AtomicU64;
        self.capacity.store(capacity, Ordering::Release);
        self.slots.store(slots, Ordering::Release);
        self.seq.fetch_add(1, Ordering::Release);
        self.overflow.store(0, Ordering::Release);
        self.enabled.store(true, Ordering::Release);
        true
    }

    pub(crate) fn disable(&self) {
        self.enabled.store(false, Ordering::Release);
        self.count.store(0, Ordering::Release);
    }

    pub(crate) fn tick(&self) -> u64 {
        self.tick.load(Ordering::Acquire)
    }

    pub(crate) fn count(&self) -> u32 {
        self.count.load(Ordering::Acquire) as u32
    }

    pub(crate) fn overflow(&self) -> u64 {
        self.overflow.load(Ordering::Acquire)
    }

    /// Copy every body pose into the mirror. Called at the end of `world_step`,
    /// on the step thread, while the world gate is held exclusively.
    ///
    /// The `generation` slot lets a reader reject a handle that has been removed
    /// and re-used since the snapshot was taken.
    pub(crate) fn publish(&self, bodies: &rapier3d::prelude::RigidBodySet) {
        if !self.is_enabled() {
            return;
        }
        let capacity = self.capacity.load(Ordering::Acquire);
        let slots = self.slots.load(Ordering::Acquire);
        if slots.is_null() || capacity == 0 {
            return;
        }
        // SAFETY: the buffer is `capacity * SLOTS_PER_BODY` atomics allocated
        // in `enable` and never freed; `capacity` is only replaced together
        // with a fresh (also never-freed) allocation.
        let slots = unsafe { std::slice::from_raw_parts(slots, capacity * SLOTS_PER_BODY) };

        self.seq.fetch_add(1, Ordering::AcqRel);
        let mut published = 0usize;
        let mut dropped = 0u64;
        for (handle, body) in bodies.iter() {
            let (index, generation) = handle.into_raw_parts();
            let index = index as usize;
            if index >= capacity {
                dropped += 1;
                continue;
            }
            let base = index * SLOTS_PER_BODY;
            let pose = body.position();
            slots[base + SLOT_GENERATION].store(generation as u64, Ordering::Relaxed);
            slots[base + SLOT_TRANSLATION].store(pose.translation.x.to_bits(), Ordering::Relaxed);
            slots[base + SLOT_TRANSLATION + 1].store(
                pose.translation.y.to_bits(),
                Ordering::Relaxed,
            );
            slots[base + SLOT_TRANSLATION + 2].store(
                pose.translation.z.to_bits(),
                Ordering::Relaxed,
            );
            slots[base + SLOT_ROTATION].store(pose.rotation.w.to_bits(), Ordering::Relaxed);
            slots[base + SLOT_ROTATION + 1].store(pose.rotation.x.to_bits(), Ordering::Relaxed);
            slots[base + SLOT_ROTATION + 2].store(pose.rotation.y.to_bits(), Ordering::Relaxed);
            slots[base + SLOT_ROTATION + 3].store(pose.rotation.z.to_bits(), Ordering::Relaxed);
            published = published.max(index + 1);
        }
        self.count.store(published as u64, Ordering::Release);
        self.tick.fetch_add(1, Ordering::AcqRel);
        self.overflow.fetch_add(dropped, Ordering::Relaxed);
        self.seq.fetch_add(1, Ordering::Release);
    }

    /// Read the pose of `body_handle` as of the last completed step.
    ///
    /// Returns `None` when the mirror is off, the body is outside the published
    /// range, its raw handle predates the snapshot, or the snapshot kept
    /// changing for the whole retry budget (a step publishing in a tight loop).
    pub(crate) fn read_pose(&self, body_handle: u64) -> Option<[f64; 7]> {
        if !self.is_enabled() {
            return None;
        }
        // Unpack the same layout `pack_handle_parts` uses: raw = (gen << 32 | id) + 1.
        let raw = body_handle.checked_sub(1)?;
        let index = (raw & 0xffff_ffff) as usize;
        let generation = (raw >> 32) as u32;

        for _ in 0..64 {
            let seq = self.seq.load(Ordering::Acquire);
            if seq & 1 == 1 {
                std::hint::spin_loop();
                continue;
            }
            let capacity = self.capacity.load(Ordering::Acquire);
            let slots = self.slots.load(Ordering::Acquire);
            if slots.is_null() || index >= capacity {
                return None;
            }
            let count = self.count.load(Ordering::Acquire) as usize;
            if index >= count {
                return None;
            }
            // SAFETY: same never-freed buffer as in `publish`.
            let slots = unsafe { std::slice::from_raw_parts(slots, capacity * SLOTS_PER_BODY) };
            let base = index * SLOTS_PER_BODY;
            let read_generation = slots[base + SLOT_GENERATION].load(Ordering::Acquire);
            let mut pose = [0.0f64; 7];
            for (offset, value) in pose.iter_mut().enumerate() {
                *value = f64::from_bits(
                    slots[base + SLOT_TRANSLATION + offset].load(Ordering::Relaxed),
                );
            }
            if self.seq.load(Ordering::Acquire) != seq {
                continue;
            }
            if read_generation != generation as u64 {
                return None;
            }
            return Some(pose);
        }
        None
    }
}

impl Default for BodyMirror {
    fn default() -> Self {
        Self::new()
    }
}

/// Reserve the mirror buffer and enable lock-free pose reads for `world`.
///
/// `capacity` is the maximum number of bodies the mirror will carry; bodies
/// beyond it are skipped and counted in the `overflow` word of
/// `world_mirror_stats`. Call it before the first step (it takes the world gate,
/// so it blocks while a step runs).
///
/// Returns `FALSE` for a null/stale world, a zero capacity, or a capacity above
/// `MAX_MIRROR_BODIES`.
///
/// # Safety
/// `world` must be a pointer returned by `world_create` or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_mirror_enable(world: *mut WorldHandle, capacity: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_gate, world)) = (unsafe { crate::rapier::ffi::types::world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if capacity == 0 || capacity > MAX_MIRROR_BODIES {
            set_error(
                ERR_INVALID_ARGUMENT,
                "world_mirror_enable: capacity must be in 1..=MPS_MIRROR_MAX_BODIES",
            );
            return Bool::FALSE;
        }
        if !world.mirror.enable(capacity) {
            set_error(ERR_INVALID_ARGUMENT, "world_mirror_enable: capacity rejected");
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Turn the mirror off. Subsequent reads report `ERR_UNSUPPORTED`; the reserved
/// buffer stays allocated (it is never freed, see the module docs).
///
/// # Safety
/// `world` must be a valid world pointer and must not be stepped concurrently.
#[unsafe(no_mangle)]
pub extern "C" fn world_mirror_disable(world: *mut WorldHandle) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_gate, world)) = (unsafe { crate::rapier::ffi::types::world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        world.mirror.disable();
        clear_error();
        Bool::TRUE
    })
}

/// Read a body pose from the published mirror **without taking the world gate**,
/// so the call returns immediately even while `world_step` is running.
///
/// Writes `translation.xyz` followed by `rotation.wijk` into `out_values` and
/// returns `7`. Returns `0` when the mirror is disabled or the body is not in the
/// snapshot (see [`BodyMirror::read_pose`]).
///
/// # Safety
/// `world` must be a pointer returned by `world_create` or null. `out_values`
/// must point to at least `capacity` writable `f64` values.
#[unsafe(no_mangle)]
pub extern "C" fn world_body_pose_mirror(
    world: *const WorldHandle,
    body_handle: u64,
    out_values: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world_handle_unlocked(world) }) else {
            return 0;
        };
        if out_values.is_null() {
            set_error(ERR_NULL_POINTER, "output buffer is null");
            return 0;
        }
        if capacity < 7 {
            set_error(ERR_INVALID_ARGUMENT, "output capacity must be at least 7");
            return 0;
        }
        if !world.mirror.is_enabled() {
            set_error(
                ERR_UNSUPPORTED,
                "body mirror is not enabled; call world_mirror_enable first",
            );
            return 0;
        }
        let Some(pose) = world.mirror.read_pose(body_handle) else {
            set_error(
                ERR_UNSUPPORTED,
                "body is not in the published mirror snapshot",
            );
            return 0;
        };
        // SAFETY: the caller guarantees room for `capacity >= 7` values.
        unsafe {
            for (index, value) in pose.iter().enumerate() {
                *out_values.add(index) = *value;
            }
        }
        clear_error();
        7
    })
}

/// Tick of the last completed mirror publish, or `0` when the mirror is off.
/// Also lock-free.
///
/// # Safety
/// `world` must be a pointer returned by `world_create` or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_mirror_tick(world: *const WorldHandle) -> u64 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world_handle_unlocked(world) }) else {
            return 0;
        };
        world.mirror.tick()
    })
}

/// Bodies carried by the last publish, and how many were dropped because the
/// scene outgrew the reserved capacity. Lock-free.
///
/// # Safety
/// `world` must be a pointer returned by `world_create` or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_mirror_stats(world: *const WorldHandle, overflow: *mut u64) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world_handle_unlocked(world) }) else {
            return 0;
        };
        if !overflow.is_null() {
            // SAFETY: the caller passed a writable `u64`.
            unsafe {
                *overflow = world.mirror.overflow();
            }
        }
        world.mirror.count()
    })
}
