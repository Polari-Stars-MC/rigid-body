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
//! * Disabled (default): the mirror is a few atomics and two pointers;
//!   `publish` is a load plus a branch, so a world that never enables it pays
//!   nothing.
//! * Enabled: two 64-byte cache lines per reserved body — one for the current
//!   pose (`generation`, translation, rotation as `f64` bits) and one for the
//!   previous-tick pose (`stamp`, translation, rotation) — and one O(n) store
//!   pass per step. The pose pass reads the same `bodies` the arena flush
//!   already walks, so it does not add a second traversal of the work buffers.
//!   The previous-tick line is `+64 B` per reserved body (for example `+64 MiB`
//!   at [`MAX_MIRROR_BODIES`]); a host that only reads current poses still
//!   pays for it, because a slot must be reserved before the first step and the
//!   buffer is never reallocated while readers may hold it.
//!
//! # Semantics
//!
//! A mirror read returns the pose **as of the last completed step**. It does not
//! see mutations that were applied after that step, so a host that writes a pose
//! and immediately mirrors it will still see the previous value. That is why the
//! mirror is opt-in: hosts that need write-then-read visibility keep using the
//! locked getters.
//!
//! # Interpolation
//!
//! Every publish also keeps the pose it is about to overwrite as that body's
//! *previous-tick* pose, so [`world_mirror_pose_blend`] can answer a render
//! clock that runs between two simulation steps instead of forcing it to
//! duplicate the last frame. `alpha` 0 is the previous tick, 1 is the current
//! tick (the last completed publish), and a value in between is a linear
//! position lerp plus a shortest-arc quaternion slerp normalised to unit
//! length. A body whose stored previous-tick sample is not exactly one publish
//! old — first frame after insertion, a reused arena slot, a body skipped by
//! capacity, or a publish gap — reports its current pose for every `alpha`, so
//! an interpolated pose is always between two poses that were actually
//! simulated (or is one of them).
//!
//! The previous-tick pose lives in a second buffer with its own stride: the
//! current-pose slot layout (`SLOTS_PER_BODY`, the offsets the existing
//! `world_body_pose_mirror` path reads) is unchanged.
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

/// Value slots per body in the separate previous-tick buffer: stamp +
/// translation(3) + rotation/quaternion(4). Eight `u64` again, so a body's
/// previous tick is one cache line and the current-pose layout stays byte for
/// byte what it was.
pub(crate) const PREV_SLOTS_PER_BODY: usize = 8;
/// One-based publish number that produced the stored previous-tick pose; `0`
/// means the slot has no previous-tick sample.
const PREV_SLOT_STAMP: usize = 0;
const PREV_SLOT_TRANSLATION: usize = 1;
const PREV_SLOT_ROTATION: usize = 4;
// The previous-tick copy loop copies 7 words starting at
// `PREV_SLOT_TRANSLATION`, so translation(3) must be immediately followed by
// rotation(4) — the same contiguous shape `SLOTS_PER_BODY` uses.
const _: () = assert!(PREV_SLOT_ROTATION == PREV_SLOT_TRANSLATION + 3);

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
    /// Leaked `capacity * PREV_SLOTS_PER_BODY` atomics holding the previous
    /// tick's pose. Separate from `slots` so the current-pose layout is
    /// untouched; same never-freed discipline.
    prev_slots: AtomicPtr<AtomicU64>,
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
            prev_slots: AtomicPtr::new(std::ptr::null_mut()),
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
        // A zeroed generation word would compare equal to a live handle whose
        // arena generation is zero, which would let a never-published body look
        // like it had a previous-tick sample. `u64::MAX` matches no `u32`
        // generation, so the first publish always takes the "no previous tick"
        // branch.
        // SAFETY: `slots` owns `capacity * SLOTS_PER_BODY` words.
        let fresh = unsafe { std::slice::from_raw_parts_mut(slots, capacity * SLOTS_PER_BODY) };
        for body in 0..capacity {
            fresh[body * SLOTS_PER_BODY + SLOT_GENERATION].store(u64::MAX, Ordering::Relaxed);
        }
        let prev_slots = Box::into_raw(
            (0..capacity * PREV_SLOTS_PER_BODY)
                .map(|_| AtomicU64::new(0))
                .collect::<Vec<_>>()
                .into_boxed_slice(),
        ) as *mut AtomicU64;
        self.capacity.store(capacity, Ordering::Release);
        self.slots.store(slots, Ordering::Release);
        self.prev_slots.store(prev_slots, Ordering::Release);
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
    ///
    /// The pose the buffer still holds for a body becomes that body's
    /// previous-tick sample before the new pose overwrites it, so a reader can
    /// interpolate between the two most recent publishes. A body whose slot
    /// does not carry the same generation (first publish after insertion, a
    /// reused arena slot) has no previous-tick sample and reports as such.
    pub(crate) fn publish(&self, bodies: &rapier3d::prelude::RigidBodySet) {
        if !self.is_enabled() {
            return;
        }
        let capacity = self.capacity.load(Ordering::Acquire);
        let slots = self.slots.load(Ordering::Acquire);
        let prev_slots = self.prev_slots.load(Ordering::Acquire);
        if slots.is_null() || prev_slots.is_null() || capacity == 0 {
            return;
        }
        // SAFETY: the buffer is `capacity * SLOTS_PER_BODY` atomics allocated
        // in `enable` and never freed; `capacity` is only replaced together
        // with a fresh (also never-freed) allocation.
        let slots = unsafe { std::slice::from_raw_parts(slots, capacity * SLOTS_PER_BODY) };
        // SAFETY: same discipline as `slots`, with the previous-tick stride.
        let prev =
            unsafe { std::slice::from_raw_parts(prev_slots, capacity * PREV_SLOTS_PER_BODY) };

        self.seq.fetch_add(1, Ordering::AcqRel);
        // One-based publish number this pass is about to complete: the values
        // in the buffer right now are publish `tick`, so a stored previous
        // sample is accepted by a reader only when the snapshot tick equals the
        // stamp (exactly one publish apart).
        let next_stamp = self.tick.load(Ordering::Relaxed) + 1;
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
            let prev_base = index * PREV_SLOTS_PER_BODY;
            let pose = body.position();
            // The current slot still holds the previous publish. A matching
            // generation means those values are that publish's pose for this
            // very body, so they are the previous-tick sample; anything else
            // (sentinel after `enable`, a reused slot) means there is none.
            let previous_generation = slots[base + SLOT_GENERATION].load(Ordering::Relaxed);
            if previous_generation == generation as u64 {
                for offset in 0..7 {
                    prev[prev_base + PREV_SLOT_TRANSLATION + offset].store(
                        slots[base + SLOT_TRANSLATION + offset].load(Ordering::Relaxed),
                        Ordering::Relaxed,
                    );
                }
                prev[prev_base + PREV_SLOT_STAMP].store(next_stamp, Ordering::Relaxed);
            } else {
                prev[prev_base + PREV_SLOT_STAMP].store(0, Ordering::Relaxed);
            }
            slots[base + SLOT_GENERATION].store(generation as u64, Ordering::Relaxed);
            slots[base + SLOT_TRANSLATION].store(pose.translation.x.to_bits(), Ordering::Relaxed);
            slots[base + SLOT_TRANSLATION + 1]
                .store(pose.translation.y.to_bits(), Ordering::Relaxed);
            slots[base + SLOT_TRANSLATION + 2]
                .store(pose.translation.z.to_bits(), Ordering::Relaxed);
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
                *value =
                    f64::from_bits(slots[base + SLOT_TRANSLATION + offset].load(Ordering::Relaxed));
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

    /// Read the pose of `body_handle` interpolated between the previous and the
    /// current published tick. `alpha` must already be clamped to `[0, 1]`.
    ///
    /// Returns `None` under the same conditions as [`Self::read_pose`]. When the
    /// body has no previous-tick sample — or its sample is not exactly one
    /// publish old — the current pose is returned for every `alpha`.
    pub(crate) fn read_pose_blend(&self, body_handle: u64, alpha: f64) -> Option<[f64; 7]> {
        if !self.is_enabled() {
            return None;
        }
        // Same handle unpacking as `read_pose`: raw = (gen << 32 | id) + 1.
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
            let prev_slots = self.prev_slots.load(Ordering::Acquire);
            if slots.is_null() || prev_slots.is_null() || index >= capacity {
                return None;
            }
            let count = self.count.load(Ordering::Acquire) as usize;
            if index >= count {
                return None;
            }
            // The publish number the snapshot belongs to, loaded inside the
            // same seqlock window as the pose words so the stamp check below
            // cannot pair a previous tick with a different current tick.
            let tick = self.tick.load(Ordering::Acquire);
            // SAFETY: both buffers are `capacity * stride` atomics allocated in
            // `enable` and never freed.
            let slots = unsafe { std::slice::from_raw_parts(slots, capacity * SLOTS_PER_BODY) };
            let previous =
                unsafe { std::slice::from_raw_parts(prev_slots, capacity * PREV_SLOTS_PER_BODY) };
            let base = index * SLOTS_PER_BODY;
            let prev_base = index * PREV_SLOTS_PER_BODY;
            let read_generation = slots[base + SLOT_GENERATION].load(Ordering::Acquire);
            let mut current = [0.0f64; 7];
            for (offset, value) in current.iter_mut().enumerate() {
                *value =
                    f64::from_bits(slots[base + SLOT_TRANSLATION + offset].load(Ordering::Relaxed));
            }
            let stamp = previous[prev_base + PREV_SLOT_STAMP].load(Ordering::Acquire);
            let mut before = [0.0f64; 7];
            for (offset, value) in before.iter_mut().enumerate() {
                *value = f64::from_bits(
                    previous[prev_base + PREV_SLOT_TRANSLATION + offset].load(Ordering::Relaxed),
                );
            }
            if self.seq.load(Ordering::Acquire) != seq {
                continue;
            }
            if read_generation != generation as u64 {
                return None;
            }
            // A stamp equal to the snapshot tick means the sample came from the
            // immediately preceding publish; anything else (0 for "never", an
            // older stamp for a body that missed a publish) has no usable
            // previous tick.
            if tick == 0 || stamp != tick {
                return Some(current);
            }
            return Some(blend_pose(&before, &current, alpha));
        }
        None
    }
}

/// Blend two 7-value mirror poses (`translation.xyz` then `rotation.wxyz`).
///
/// `alpha == 0` and `alpha == 1` return the endpoint arrays bit for bit; the
/// caller has already clamped the range, so an interior value never
/// extrapolates. A non-finite input (which no validated body pose can produce)
/// falls back to the current tick instead of returning NaNs.
fn blend_pose(before: &[f64; 7], current: &[f64; 7], alpha: f64) -> [f64; 7] {
    if alpha <= 0.0 {
        return *before;
    }
    if alpha >= 1.0 {
        return *current;
    }
    let mut out = *current;
    if !before
        .iter()
        .chain(current.iter())
        .all(|value| value.is_finite())
    {
        return out;
    }
    for axis in 0..3 {
        out[axis] = before[axis] + (current[axis] - before[axis]) * alpha;
    }
    let first = [before[3], before[4], before[5], before[6]];
    let second = [current[3], current[4], current[5], current[6]];
    let rotation = slerp(first, second, alpha);
    out[3..7].copy_from_slice(&rotation);
    out
}

/// Shortest-arc spherical linear interpolation of two `(w, x, y, z)`
/// quaternions.
///
/// The mirror stores the pose quaternions rapier produced, which are unit
/// length, but the result is normalised anyway: the C caller gets a rotation it
/// can apply without a second normalise, and a degenerate pair falls back to
/// the current tick instead of returning a zero-length quaternion.
fn slerp(first: [f64; 4], second: [f64; 4], alpha: f64) -> [f64; 4] {
    let dot =
        first[0] * second[0] + first[1] * second[1] + first[2] * second[2] + first[3] * second[3];
    // q and -q describe the same rotation. Flip the second one when the dot
    // product is negative so the arc taken is the short one: a host that writes
    // a pose with the opposite sign convention must not see the body spin 360
    // degrees between two ticks.
    let (second, dot) = if dot < 0.0 {
        ([-second[0], -second[1], -second[2], -second[3]], -dot)
    } else {
        (second, dot)
    };
    let dot = dot.clamp(0.0, 1.0);
    if dot > 0.999_5 {
        // The rotations are (nearly) identical and slerp's `sin(theta)` divisor
        // collapses; a normalised lerp is stable and within the tolerance of an
        // arc this short.
        let lerped = [
            first[0] + (second[0] - first[0]) * alpha,
            first[1] + (second[1] - first[1]) * alpha,
            first[2] + (second[2] - first[2]) * alpha,
            first[3] + (second[3] - first[3]) * alpha,
        ];
        return normalize_quaternion(lerped).unwrap_or(second);
    }
    let theta = dot.acos();
    let sin_theta = theta.sin();
    // `dot` in `(-1, 0.9995]` keeps this away from zero, but a body pose that
    // is not unit length could still land here; fall back to the current tick
    // rather than divide by rounding noise.
    if sin_theta.partial_cmp(&1.0e-9) != Some(std::cmp::Ordering::Greater) {
        return normalize_quaternion(second).unwrap_or(second);
    }
    let weight_first = ((1.0 - alpha) * theta).sin() / sin_theta;
    let weight_second = (alpha * theta).sin() / sin_theta;
    let blended = [
        first[0] * weight_first + second[0] * weight_second,
        first[1] * weight_first + second[1] * weight_second,
        first[2] * weight_first + second[2] * weight_second,
        first[3] * weight_first + second[3] * weight_second,
    ];
    normalize_quaternion(blended).unwrap_or(second)
}

/// Normalise a `(w, x, y, z)` quaternion, or `None` when it is zero/non-finite.
fn normalize_quaternion(value: [f64; 4]) -> Option<[f64; 4]> {
    let norm =
        (value[0] * value[0] + value[1] * value[1] + value[2] * value[2] + value[3] * value[3])
            .sqrt();
    if !norm.is_finite() || norm < 1.0e-12 {
        return None;
    }
    Some([
        value[0] / norm,
        value[1] / norm,
        value[2] / norm,
        value[3] / norm,
    ])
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
                "world_mirror_enable: capacity must be in 1..=MAX_MIRROR_BODIES",
            );
            return Bool::FALSE;
        }
        if !world.mirror.enable(capacity) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "world_mirror_enable: capacity rejected",
            );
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
/// Returns `0` and sets the thread-local error slot for a null `world`
/// (`ERR_NULL_POINTER`), a null output buffer (`ERR_NULL_POINTER`), a capacity
/// below 7 (`ERR_INVALID_ARGUMENT`), a disabled mirror or a body absent from the
/// snapshot (`ERR_UNSUPPORTED`). The slot is cleared on success — the same
/// contract as [`world_mirror_pose_blend`].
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
            set_error(ERR_NULL_POINTER, "world is null");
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

/// Read a body pose interpolated between the two most recent mirror ticks,
/// **without taking the world gate**.
///
/// `alpha` picks the moment between the previous publish (the pose the last
/// step started from) and the current one (the pose the last step ended at):
/// `0.0` returns the previous tick, `1.0` the current tick, and values in
/// between a linear translation plus a shortest-arc quaternion slerp that is
/// renormalised to unit length. `alpha` is clamped to `[0, 1]` first, so a
/// render clock that runs slightly past either end never extrapolates a pose
/// that was not simulated. A body without a usable previous-tick sample (first
/// frame after insertion, a reused arena slot, capacity overflow, or a skipped
/// publish) returns its current pose for every `alpha`.
///
/// Writes 7 `f64` — `translation.xyz` followed by `rotation.wxyz` — into
/// `out_values` after checking `capacity >= 7`, and returns `7`. Returns `0`
/// and sets the thread-local error slot for a null `world`
/// (`ERR_NULL_POINTER`), a null output buffer (`ERR_NULL_POINTER`), a capacity
/// below 7 or a non-finite `alpha` (`ERR_INVALID_ARGUMENT`), a disabled mirror
/// or a body absent from the snapshot (`ERR_UNSUPPORTED`). The error slot is
/// cleared on success.
///
/// # Concurrency
///
/// This is the same lock-free seqlock read as [`world_body_pose_mirror`]: it
/// never blocks on `world_step`, retries while a publish is in flight, and
/// returns `0` instead of a torn pose when a step keeps cutting in for the
/// whole retry budget. A host that blends a whole frame should read
/// `world_mirror_tick`, read one pose per body, then read the tick again and
/// repeat the frame when it moved, so all bodies come from the same pair of
/// ticks.
///
/// # Safety
/// `world` must be a pointer returned by `world_create` or null. `out_values`
/// must point to at least `capacity` writable `f64` values.
#[unsafe(no_mangle)]
pub extern "C" fn world_mirror_pose_blend(
    world: *const WorldHandle,
    body_handle: u64,
    alpha: f64,
    out_values: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world_handle_unlocked(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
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
        if !alpha.is_finite() {
            set_error(ERR_INVALID_ARGUMENT, "alpha must be finite");
            return 0;
        }
        if !world.mirror.is_enabled() {
            set_error(
                ERR_UNSUPPORTED,
                "body mirror is not enabled; call world_mirror_enable first",
            );
            return 0;
        }
        let alpha = alpha.clamp(0.0, 1.0);
        let Some(pose) = world.mirror.read_pose_blend(body_handle, alpha) else {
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
