//! Debug recording (Jolt-Viewer-style capture & replay) — FFI ring buffer of
//! per-frame body snapshots.
//!
//! Frame layout (little-endian, matches the export blob):
//! `MPSDR01` (8B) | body_count u32 | dt f64 | then per body:
//! packed handle u64 + 13 f64 (pos3 + quat4 + linvel3 + angvel3) — the same
//! 13-lane layout as `world_body_snapshot`.
//!
//! **v2 event section (optional, backward compatible)**: `debug_recording_capture`
//! copies the world's queued collision / contact-force events before taking the
//! snapshot and appends a section at the frame tail:
//! `event_count u32 | per event: kind u32 + handleA u64 + handleB u64`
//! (5 f64 slots per event, kind: 1=collision-start, 2=collision-stop,
//! 3=contact-force). A v1 decoder identifies the version from the low 32 bits of
//! the `magic` slot: v1 magic `...3131`, v2 magic `...3231` ("MPSDR02") — a
//! decoder that reads a v1 magic stops at the end of the body table and never
//! misreads the event section; a v2 decoder that reads a v1 magic knows the frame
//! tail carries no event section. Neither the old nor the new viewer misreads the
//! other.
//!
//! **The event section is a read-only copy.** Recording never drains the world's
//! event queues: the host owns them and `world_clear_events` is the only drain.
//! A capture therefore stamps the frame with the events that are queued *at
//! capture time* (the host may already have drained them, in which case the
//! frame carries fewer events, or none), and a queued event stays readable by
//! the host after the capture — see `collect_frame_events`.

//! **v3 frame-scope section (optional, backward compatible)**: the cosmos side
//! has had "reference frames + authoritative in-frame coordinates + frame
//! rotation pose"; none of that state lives in the 13 rigid-body lanes, yet
//! replay must reproduce it (otherwise "same in-frame coordinates + different
//! frame pose" would give a different trajectory).
//!
//! This file belongs to `mps-core` and, per the one-way dependency rule,
//! **cannot** depend on `mps-cosmos`. So it
//! only provides the container and codec for a **generic extra section**
//! (importing no cosmos type), and the universe side serialises the frame state
//! into `f64` slots according to that layout and feeds them in.
//!
//! ```text
//! scope_count  1 slot
//! per scope (12 slots, plus parent in later versions):
//!   scope_id+1   frame id (0 is reserved for "none")
//!   parent_id+1  parent frame id (0 = root)
//!   origin_x/y/z frame origin position in the root frame
//!   quat_i/j/k/w frame orientation relative to the parent (a static frame writes 0,0,0,1)
//!   omega_x/y/z  frame angular velocity (measured in this frame)
//! attach_count 1 slot
//! per attach (8 slots):
//!   handle_bits  rigid body packed handle (`f64::from_bits`)
//!   frame_id+1   owning frame (0 = no frame)
//!   local_x/y/z  **authoritative in-frame coordinates** (not the root-frame cached view of `translation`!)
//!   vel_x/y/z    in-frame velocity
//! ```
//!
//! Why the attach section must exist: `pos` in the 13 lanes is the root-frame
//! cached view, and at `1e26 m` it cannot even hold an offset of `7e6` (the ulp
//! is `2.2e10 m`). Only in-frame coordinates replay losslessly.
//!
//! An old decoder stops at the end of the body table according to the magic
//! version (the v1/v2 interpretation path is unchanged), and a new decoder only
//! looks for the scope / attach sections once it reads `MPSDR03` — the three
//! versions never misread each other.
//!

use crate::rapier::ffi::types::{world_mut, world_ref};

use crate::rapier::error::{
    ERR_CAPACITY, ERR_INTERNAL, ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_OK,
    ERR_UNSUPPORTED, ffi_guard, set_error,
};
use crate::rapier::ffi::{Bool, MAX_OUTPUT_CAPACITY, WorldHandle, pack_rigid_body_handle};

/// v1 frame magic: `MPSDR01` (the version number is in the low 16 bits: `..01`).
const RECORDING_MAGIC_V1: u64 = 0x4d50534452303131;
/// v2 frame magic: `MPSDR02` (the frame tail carries an event section).
const RECORDING_MAGIC_V2: u64 = 0x4d50534452303231;
/// v3 frame magic: `MPSDR03` (the frame tail carries the event section + the frame-scope / attach sections).
const RECORDING_MAGIC_V3: u64 = 0x4d50534452303331;
/// v4 frame magic: `MPSDR04` (the scope section grows to 16 slots; the last 4 slots are **star-domain sector** metadata).
///
/// A separate version number instead of reusing v3: the sector index is **authoritative metadata** (after replay, `Frame::sector()` must still be there), and a v3 decoder does not know those 4 slots — it would step by 12 slots and then read the sector data at slot 13 as the next scope's id. The version number is the only thing that makes an old decoder stop explicitly.
///
const RECORDING_MAGIC_V4: u64 = 0x4d50534452303431;
/// v5 frame magic: `MPSDR05` (appends a **universe-domain** section at the frame tail).
///
/// Why the version number must change: a v5 frame has one whole section more than v4, so a v4 decoder thinks the frame is over once it has read the attach section and takes the extra slots for **the next frame's magic**. The version number is the only thing that makes an old decoder stop explicitly.
///
/// Why the domain index **cannot** go into f64 slots (v4's star domain used `as f64` on slots 13..16): the star domain is `i128` and confined to `2^52`, so `as f64` is bit-exact; a universe-domain index is **256 bits** (96 bytes of two's complement) and `as f64` would drop the high bits. Packing the raw bytes with `f64::from_bits` is worse: the two's complement of a negative index starts with `0xFF`, and the bit pattern `0xFFF8...` is exactly a **NaN**, which a Java `double` round trip may quiet into another NaN — the index would silently change.
///
/// So v5 uses 8 slots per domain entry and stores the index as **4 uint64 limbs** (converted into exactly representable small integers, never producing NaN/Inf), reassembled and interpreted as 96 bytes of big-endian two's complement.
const RECORDING_MAGIC_V5: u64 = 0x4d50534452303531;

/// f64 slots per universe-domain entry in the v5 section.
///
/// Layout: `[0] frame_id+1, [1] edge_exp+1, [2] has-index flag, [3..27] 24 × 32-bit half-limbs`.
///
/// 24 half-limbs = 96 bytes (3 components × 32 bytes of big-endian two's complement, see `mps-cosmos::domain`). Slot 2 separately marks "has an index": `DomainIndex(0,0,0)` is a **legal** domain (the domain containing the origin) and must not be conflated with a "non-domain frame" all-zero entry.
const DOMAIN_SLOTS: usize = 27;

/// 96-byte index -> 24 32-bit half-limbs (big-endian, in component order).
///
/// Why not pack the bytes directly with `f64::from_bits`: the 32-byte two's complement of a negative index starts with `0xFF`, and the bit pattern `0xFFF8...` is exactly a **NaN**, which a Java `double` round trip may quiet into another NaN — the index would silently change.
///
/// Why 32-bit rather than 64-bit half-limbs: an `f64` can only represent integers ≤ `2^53` exactly, so 64-bit limbs would lose bits. At 4 bytes per group every value is < `2^32`, which `f64` represents exactly, so the round trip is lossless.
fn index_halves(bytes: &[u8; 96]) -> [f64; 24] {
    let mut out = [0.0f64; 24];
    for (i, half) in out.iter_mut().enumerate() {
        let start = i * 4;
        let mut buf = [0u8; 4];
        buf.copy_from_slice(&bytes[start..start + 4]);
        *half = u32::from_be_bytes(buf) as f64;
    }
    out
}

/// Per-frame per-body payload: handle + 13 f64 lanes.
const LANES_PER_BODY: usize = 13;

/// Per-event payload in f64 slots: kind + handleA + handleB.
const SLOTS_PER_EVENT: usize = 5;

/// f64 slots per frame-scope entry (v4):
///
/// ```text
/// 0      scope_id + 1
/// 1      parent_id + 1 (0 = root)
/// 2..5   origin_x/y/z (parent-relative)
/// 5..9   quat_i/j/k/w (parent-relative)
/// 9..12  omega_x/y/z
/// 12     sector_edge_exp + 1 (0 = **not a star-domain sector**)
/// 13..16 sector_x/y/z (i128 lattice index; 0 when not a sector)
/// ```
///
/// # Why an i128 fits safely into f64 slots
///
/// The recorded slots are f64. An `i128` looks like it cannot fit, but it is already specified that an index's **exact radius** is `2^52` (not the `i128` type range). Integers within `2^52` are **bit-exact** in f64, so a legal index ↔ f64 is lossless.
///
/// An out-of-range index is rejected in `add_sector` (`SectorIndexOutOfRange`) and can never reach the recording. So no 16-byte encoding is needed here — that is the ABI/arena's business ([`SECTOR_INDEX_BYTES`]); the recording is a **slot format**, and f64 is more compact.
///
const SCOPE_SLOTS: usize = 16;

/// f64 slots per "framed-body attachment" entry:
/// `handle` + `frame_id` + in-frame position (3) + in-frame velocity (3).
const ATTACH_SLOTS: usize = 8;

/// Event kinds (written into the kind slot).
pub(crate) const EVENT_COLLISION_STARTED: u32 = 1;
pub(crate) const EVENT_COLLISION_STOPPED: u32 = 2;
pub(crate) const EVENT_CONTACT_FORCE: u32 = 3;
/// **Cross-frame reparenting** (comet capture / escape, see §5).
///
/// The slot layout reuses the three semantic fields of the event section: `kind = 4`, `handleA` = the rigid body's packed handle, `handleB` = **the frame id after reparenting** (`+1` encoded, consistent with the scope section).
///
/// Why it deserves an event of its own: capture is a **discrete state change**, not the product of continuous evolution. From per-frame poses alone a viewer can see "the trajectory shape changed", but not "at this instant it switched reference frame" — and replay needs the latter to explain the former.
///
pub(crate) const EVENT_FRAME_CHANGE: u32 = 4;

/// The captured content of one frame.
///
/// A named struct instead of a tuple: every section added from v1 to v3 would add another tuple element, and `VecDeque<(f64, Vec<..>, Vec<..>, Vec<..>)>` had already become unreadable (clippy rejects it too).
struct CapturedFrame {
    dt: f64,
    /// Per body `(packed_handle, 13 lanes)`.
    bodies: Vec<(u64, [f64; LANES_PER_BODY])>,
    /// The v2 event section; empty = none (the frame magic falls back to v1/v3 depending on the scope).
    events: Vec<[f64; SLOTS_PER_EVENT]>,
    /// The v3 frame-scope section; empty = none.
    scopes: Vec<[f64; SCOPE_SLOTS]>,
    /// The v3 framed-body attachment section; empty = none.
    attaches: Vec<[f64; ATTACH_SLOTS]>,
    /// The v5 universe-domain section; empty = none.
    ///
    /// Separate from the scope section: a domain index is 96 bytes, and cramming it into the 16 scope slots would change `SCOPE_SLOTS` in the ABI (a constant already published to hosts). A separate section only lengthens the recordings that **contain domain frames**.
    domains: Vec<[f64; DOMAIN_SLOTS]>,
}

impl CapturedFrame {
    /// Whether this frame is v3+ (a version that carries the frame-scope section).
    ///
    /// This test decides **whether the event section has a count field**: a v3+ frame always writes the event count (even `0`), whereas v1/v2 frames follow the old convention of omitting an empty section entirely. See [`Self::event_section_slots`].
    fn is_v3_plus(&self) -> bool {
        !self.scopes.is_empty() || !self.attaches.is_empty()
    }

    /// Slots occupied by the event section.
    ///
    /// **A key clarification of the v3+ format**: in v1/v2 an empty section is omitted entirely (v2 signals "there are events" through the magic), but a v3+ frame has two extra sections, so a decoder cannot infer from the slots themselves whether the event count is present — a `0` could mean either "an empty event section" or "the scope count". So a v3+ frame **always** writes the event-count field (even `0`), which makes the section boundary interpretable.
    fn event_section_slots(&self) -> usize {
        if self.is_v3_plus() {
            1 + self.events.len() * SLOTS_PER_EVENT
        } else {
            event_section_len(self.events.len())
        }
    }

    /// f64 slots this frame needs when exported (including the three magic/count/dt slots).
    fn f64_len(&self) -> usize {
        frame_f64_len(self.bodies.len())
            + self.event_section_slots()
            + scope_section_len(self.scopes.len())
            + attach_section_len(self.attaches.len())
            + domain_section_len(self.domains.len())
    }

    /// This frame's magic.
    ///
    /// The criterion is not "does it have sections" but **which decoder version can read these slots**:
    ///
    /// - a universe-domain section → v5 (a v4 decoder thinks the frame ends after attach and would take the domain slots for the next frame's magic);
    /// - any scope carrying sector metadata (slot 12 non-zero) → v4 (a v3 decoder would misalign);
    /// - otherwise a scope/attach section → v3;
    /// - otherwise an event section → v2;
    /// - otherwise v1.
    ///
    /// Basing the decision on the content instead of storing another bool keeps marker and content from the same source, so "the marker says v5 but the section is empty" cannot become self-contradictory.
    fn magic(&self) -> u64 {
        if !self.domains.is_empty() {
            return RECORDING_MAGIC_V5;
        }
        let has_sector = self.scopes.iter().any(|s| s[12] != 0.0);
        if has_sector {
            RECORDING_MAGIC_V4
        } else if self.is_v3_plus() {
            RECORDING_MAGIC_V3
        } else if !self.events.is_empty() {
            RECORDING_MAGIC_V2
        } else {
            RECORDING_MAGIC_V1
        }
    }
}

/// The ring recording buffer. Capacity is counted in frames; overflow overwrites the oldest frame (Jolt Viewer semantics: always keep the most recent N frames). Each entry in `frames` is the serialised tail of a frame blob (magic excluded), avoiding a second copy on export.
#[derive(Default)]
pub(crate) struct RecordingBuffer {
    /// The retained frames (`VecDeque` makes dropping the oldest one cheap).
    frames: std::collections::VecDeque<CapturedFrame>,
    max_frames: usize,
    /// Total number of old frames dropped (written into the header on export so the replayer can align).
    dropped: u64,
    /// v2 mode: set after `enable_events` is called; later frames carry an event section.
    events_enabled: bool,
    /// v3 mode: set after `set_frame_scopes` is called; later frames carry a frame-scope section.
    /// The world side feeds it again on every capture (frame state changes step by step, so it cannot be set once).
    scopes_enabled: bool,
    /// The frame-scope entries to append to the next `capture` frame tail (filled by
    /// `debug_recording_push_frame_scope`).
    pending_scopes: Vec<[f64; SCOPE_SLOTS]>,
    /// The framed-body attachments to append to the next `capture` frame tail (filled
    /// by `debug_recording_push_frame_attach`).
    pending_attaches: Vec<[f64; ATTACH_SLOTS]>,
    /// The universe-domain entries to append to the next `capture` frame tail (v5,
    /// filled by `debug_recording_push_frame_domain`).
    pending_domains: Vec<[f64; DOMAIN_SLOTS]>,
    /// **Discrete events** pushed in by the host (currently only cross-frame reparenting); merged into the event section on capture.
    ///
    /// Kept separate from `pending_scopes` because the semantics differ: scope/attach are **state snapshots**, whereas these are **change records**. Mixing them would entangle "does this frame have state" with "what happened during this frame".
    pending_events: Vec<[f64; SLOTS_PER_EVENT]>,
    active: bool,
}

impl RecordingBuffer {
    fn start(&mut self, max_frames: u32) {
        self.frames.clear();
        self.dropped = 0;
        self.max_frames = (max_frames as usize).max(1);
        self.pending_scopes.clear();
        self.pending_attaches.clear();
        self.pending_domains.clear();
        self.pending_events.clear();
        self.scopes_enabled = false;
        self.active = true;
    }

    fn capture(
        &mut self,
        bodies_set: &rapier3d::dynamics::RigidBodySet,
        dt: f64,
        events: Vec<[f64; SLOTS_PER_EVENT]>,
        scopes: Vec<[f64; SCOPE_SLOTS]>,
        attaches: Vec<[f64; ATTACH_SLOTS]>,
        domains: Vec<[f64; DOMAIN_SLOTS]>,
    ) {
        if !self.active {
            return;
        }
        // Reuse the shared 13-lane snapshot helper (pos3 + quat4 + linvel3 +
        // angvel3), which also handles the parallel path for large worlds.
        let handles: Vec<_> = bodies_set
            .iter()
            .filter(|(_, b)| b.is_enabled())
            .map(|(h, _)| h)
            .collect();
        let snaps = crate::rapier::parallel::body_pose_snapshots(&handles, bodies_set, true);
        let bodies: Vec<(u64, [f64; LANES_PER_BODY])> = handles
            .iter()
            .zip(snaps)
            .map(|(h, snap)| (pack_rigid_body_handle(*h), snap))
            .collect();
        if self.frames.len() == self.max_frames {
            self.frames.pop_front();
            self.dropped += 1;
        }
        self.frames.push_back(CapturedFrame {
            dt,
            bodies,
            events,
            scopes,
            attaches,
            domains,
        });
    }

    fn stop(&mut self) -> usize {
        self.active = false;
        self.frames.len()
    }
}

/// Start capturing. Replaces any previous recording. `max_frames` is the ring
/// capacity; once full, the oldest frame is dropped.
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_start(world: *mut WorldHandle, max_frames: u32) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if max_frames == 0 || max_frames > MAX_OUTPUT_CAPACITY {
            set_error(ERR_INVALID_ARGUMENT, "max_frames out of range");
            return 0;
        }
        let buf = world
            .inner
            .debug_recording
            .get_or_insert_with(Default::default);
        buf.start(max_frames);
        ERR_OK
    })
}

/// Capture one frame of the current world state. No-op (returns ERR_OK) when
/// recording is not active — a hot caller can capture unconditionally after
/// every step without branching on the Java side.
///
/// With the event section enabled the frame tail copies the collision /
/// contact-force events that are queued on the world at this instant. The copy
/// is strictly read-only: the capture never removes a queued event, so a host
/// that drains its own queue after `debug_recording_capture` still sees every
/// event of the same step (`world_clear_events` remains the only drain).
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_capture(world: *mut WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        let dt = world.inner.integration_parameters.dt;
        let events_enabled = world
            .inner
            .debug_recording
            .as_ref()
            .is_some_and(|b| b.active && b.events_enabled);
        // Pre-collect events before taking the &mut on the buffer (the event
        // queue lives on the same world struct — split borrows won't work
        // through Option::as_mut on the same field chain).
        let events = if events_enabled {
            collect_frame_events(&world.inner)
        } else {
            Vec::new()
        };
        // v3 section: fed by the **world side** before capture (frame state changes every step);
        // here we only take the copy stashed in the buffer and consume it (no cross-frame leakage).
        let (scopes, attaches, domains) = world
            .inner
            .debug_recording
            .as_mut()
            .map(|b| {
                (
                    std::mem::take(&mut b.pending_scopes),
                    std::mem::take(&mut b.pending_attaches),
                    std::mem::take(&mut b.pending_domains),
                )
            })
            .unwrap_or_default();
        // Discrete events pushed by the host (cross-frame reparenting) are merged into the event section: they describe "what happened during this frame".
        // The order is "collision events first, reparenting after" — reparenting changes the coordinate system, so it belongs after the collisions.
        //
        // **Merged only when `events_enabled`**: a host that did not enable the event section should not silently receive the v2/v3 format because of one capture. Dropping them is a deliberate trade-off (enable the event section first if you want captures recorded).
        let mut events = events;
        if events_enabled {
            let extra = world
                .inner
                .debug_recording
                .as_mut()
                .map(|b| std::mem::take(&mut b.pending_events))
                .unwrap_or_default();
            events.extend(extra);
        }
        match world.inner.debug_recording.as_mut() {
            Some(buf) if buf.active => {
                buf.capture(&world.inner.bodies, dt, events, scopes, attaches, domains);
                ERR_OK
            }
            _ => ERR_OK, // inactive: silent no-op by contract
        }
    })
}

/// Collect the world's queued collision / contact-force events as v2 event slots.
/// Handles are the raw packed collider handles from the event records
/// (`CollisionEventRecord.collider1/2` are already packed u64s).
///
/// Read-only by contract: the legacy event queues belong to the host
/// (`world_clear_events` is the only drain), so a capture copies them and never
/// consumes them. `CollectingEventHandler::collision_events` /
/// `contact_force_events` only copy — they take the queue lock, copy
/// `min(out.len(), queue.len())` records out and release the lock — so sizing the
/// scratch buffer to the queue's real length keeps every queued event visible
/// without touching the world state. `debug_recording_capture` holds the world's
/// exclusive gate, which is the same gate `world_step` takes, so no event can be
/// produced between the count and the copy.
///
/// There is **no fixed event cap**: the old implementation copied into a
/// `[_; 256]` scratch array and then cleared the queues, which silently dropped
/// event 257 onward and stole the same frame's events from the host. The only
/// bound here is the queue's own record capacity (`events.rs`), so the frame tail
/// always mirrors what the host could still read.
///
/// Errors are silent: a recording must never turn event collection into a
/// capture failure.
fn collect_frame_events(world: &crate::rapier::world::PhysicsWorld) -> Vec<[f64; SLOTS_PER_EVENT]> {
    let queued_collisions = world.events.collision_event_count();
    let queued_contact_forces = world.events.contact_force_event_count();
    let mut collisions =
        vec![crate::rapier::ffi::CollisionEventRecord::default(); queued_collisions];
    let mut forces =
        vec![crate::rapier::ffi::ContactForceEventRecord::default(); queued_contact_forces];
    let collision_count = world.events.collision_events(&mut collisions) as usize;
    let contact_force_count = world.events.contact_force_events(&mut forces) as usize;

    let mut events = Vec::with_capacity(collision_count + contact_force_count);
    for c in &collisions[..collision_count] {
        let kind = if c.started.0 != 0 {
            EVENT_COLLISION_STARTED
        } else {
            EVENT_COLLISION_STOPPED
        };
        events.push([
            kind as f64,
            f64::from_bits(c.collider1),
            f64::from_bits(c.collider2),
            0.0,
            0.0,
        ]);
    }
    for f in &forces[..contact_force_count] {
        events.push([
            EVENT_CONTACT_FORCE as f64,
            f64::from_bits(f.collider1),
            f64::from_bits(f.collider2),
            f.total_force_magnitude,
            f.max_force_magnitude,
        ]);
    }
    events
}

/// Stop capturing. Returns the retained frame count (oldest-dropped frames
/// are NOT counted).
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_stop(world: *mut WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        match world.inner.debug_recording.as_mut() {
            Some(buf) if buf.active => buf.stop() as u32,
            _ => {
                set_error(ERR_UNSUPPORTED, "recording not active");
                0
            }
        }
    })
}

/// Drop the retained recording (frees memory). Returns ERR_OK.
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_drop(world: *mut WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        world.inner.debug_recording = None;
        ERR_OK
    })
}

/// Size of one exported frame in f64 slots: magic(1) + count(1) + dt(1) +
/// per-body (handle 1 + 13 lanes).
fn frame_f64_len(body_count: usize) -> usize {
    3 + body_count * (1 + LANES_PER_BODY)
}

/// Export the retained recording into `out` (capacity `out_len` f64 slots).
/// Returns the number of f64 slots written. Blob layout: per frame,
/// `MPSDR01`-magic slot + body_count + dt + per body (packed handle + 13
/// lanes). A leading slot carries the frame count so a replay viewer can
/// allocate: `[frame_count, f64_per_frame_max, ...frames]`.
///
/// # Safety
/// `world` must be a valid world pointer (or null); `out` must point to
/// `out_len` writable f64s.
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_export(
    world: *mut WorldHandle,
    out: *mut f64,
    out_len: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        let Some(buf) = world.inner.debug_recording.as_ref() else {
            set_error(ERR_UNSUPPORTED, "no recording");
            return 0;
        };
        if buf.active {
            set_error(ERR_UNSUPPORTED, "recording still active; call stop first");
            return 0;
        }
        let total: usize = buf.frames.iter().map(CapturedFrame::f64_len).sum();
        let header = 2usize; // [frame_count, dropped]
        if out.is_null() {
            // Size query.
            return (total + header).min(u32::MAX as usize) as u32;
        }
        if (out_len as usize) < total + header {
            set_error(ERR_CAPACITY, "export buffer too small");
            return 0;
        }
        let out = unsafe { std::slice::from_raw_parts_mut(out, out_len as usize) };
        out[0] = buf.frames.len() as f64;
        out[1] = buf.dropped as f64;
        let mut i = header;
        for frame in &buf.frames {
            out[i] = f64::from_bits(frame.magic());
            out[i + 1] = frame.bodies.len() as f64;
            out[i + 2] = frame.dt;
            i += 3;
            for &(h, lanes) in &frame.bodies {
                out[i] = f64::from_bits(h);
                out[i + 1..i + 1 + LANES_PER_BODY].copy_from_slice(&lanes);
                i += 1 + LANES_PER_BODY;
            }
            // A v3+ frame always writes the event count (even 0): see CapturedFrame::event_section_slots.
            if frame.is_v3_plus() || !frame.events.is_empty() {
                out[i] = frame.events.len() as f64;
                i += 1;
                for e in &frame.events {
                    out[i..i + SLOTS_PER_EVENT].copy_from_slice(e);
                    i += SLOTS_PER_EVENT;
                }
            }
            if !frame.scopes.is_empty() {
                out[i] = frame.scopes.len() as f64;
                i += 1;
                for s in &frame.scopes {
                    out[i..i + SCOPE_SLOTS].copy_from_slice(s);
                    i += SCOPE_SLOTS;
                }
            }
            if !frame.attaches.is_empty() {
                out[i] = frame.attaches.len() as f64;
                i += 1;
                for a in &frame.attaches {
                    out[i..i + ATTACH_SLOTS].copy_from_slice(a);
                    i += ATTACH_SLOTS;
                }
            }
            if !frame.domains.is_empty() {
                out[i] = frame.domains.len() as f64;
                i += 1;
                for d in &frame.domains {
                    out[i..i + DOMAIN_SLOTS].copy_from_slice(d);
                    i += DOMAIN_SLOTS;
                }
            }
        }
        (i) as u32
    })
}

/// Read one retained frame (by ring index, 0 = oldest retained) into `out`
/// (capacity `out_len` f64 slots). Layout: `[body_count, dt, then per body
/// handle + 13 lanes]`. Returns lanes written or 0 on error / index OOB.
/// Used by a live viewer to poll frames without exporting the whole blob.
///
/// # Safety
/// `world` must be a valid world pointer (or null); `out` must point to
/// `out_len` writable f64s.
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_frame(
    world: *mut WorldHandle,
    frame_index: u32,
    out: *mut f64,
    out_len: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        let Some(buf) = world.inner.debug_recording.as_ref() else {
            set_error(ERR_UNSUPPORTED, "no recording");
            return 0;
        };
        let Some(frame) = buf.frames.get(frame_index as usize) else {
            set_error(ERR_NOT_FOUND, "frame index out of range");
            return 0;
        };
        let need = frame_f64_len(frame.bodies.len()) - 1
            // **Must use `event_section_slots()`, not `event_section_len()`**: the latter returns 0 for 0 events, whereas a v3+ frame **always** writes an event-count slot (even `0`, otherwise a decoder cannot tell "an empty event section" from "the scope count"). Using `_len` would leave `need` one slot short → for a v3+ frame with zero events (the most common case) the next write goes 1 slot out of bounds, the panic is swallowed by `ffi_guard(0, …)` into "return 0", and the first half of the frame has already been written into the host buffer.
            + frame.event_section_slots()
            + scope_section_len(frame.scopes.len())
            + attach_section_len(frame.attaches.len())
            + domain_section_len(frame.domains.len()); // without the magic slot
        if out.is_null() || (out_len as usize) < need {
            set_error(ERR_CAPACITY, "frame buffer too small");
            return 0;
        }
        let out = unsafe { std::slice::from_raw_parts_mut(out, out_len as usize) };
        out[0] = frame.bodies.len() as f64;
        out[1] = frame.dt;
        let mut i = 2;
        for &(h, lanes) in &frame.bodies {
            out[i] = f64::from_bits(h);
            out[i + 1..i + 1 + LANES_PER_BODY].copy_from_slice(&lanes);
            i += 1 + LANES_PER_BODY;
        }
        // Same as export: a v3+ frame always writes the event count (even 0).
        if frame.is_v3_plus() || !frame.events.is_empty() {
            out[i] = frame.events.len() as f64;
            i += 1;
            for e in &frame.events {
                out[i..i + SLOTS_PER_EVENT].copy_from_slice(e);
                i += SLOTS_PER_EVENT;
            }
        }
        if !frame.scopes.is_empty() {
            out[i] = frame.scopes.len() as f64;
            i += 1;
            for s in &frame.scopes {
                out[i..i + SCOPE_SLOTS].copy_from_slice(s);
                i += SCOPE_SLOTS;
            }
        }
        if !frame.attaches.is_empty() {
            out[i] = frame.attaches.len() as f64;
            i += 1;
            for a in &frame.attaches {
                out[i..i + ATTACH_SLOTS].copy_from_slice(a);
                i += ATTACH_SLOTS;
            }
        }
        if !frame.domains.is_empty() {
            out[i] = frame.domains.len() as f64;
            i += 1;
            for d in &frame.domains {
                out[i..i + DOMAIN_SLOTS].copy_from_slice(d);
                i += DOMAIN_SLOTS;
            }
        }
        i as u32
    })
}

/// Event section length in f64 slots (0 when empty; else 1 count slot +
/// 5 slots per event).
fn event_section_len(event_count: usize) -> usize {
    if event_count == 0 {
        0
    } else {
        1 + event_count * SLOTS_PER_EVENT
    }
}

/// frame-scope section length in f64 slots (0 when empty; else 1 count slot +
/// 11 slots per scope)。
fn scope_section_len(scope_count: usize) -> usize {
    if scope_count == 0 {
        0
    } else {
        1 + scope_count * SCOPE_SLOTS
    }
}

/// attach section length in f64 slots (0 when empty; else 1 count slot +
/// 8 slots per attach)。
fn attach_section_len(attach_count: usize) -> usize {
    if attach_count == 0 {
        0
    } else {
        1 + attach_count * ATTACH_SLOTS
    }
}

/// v5 universe-domain section length in f64 slots (0 when empty; else 1 count
/// slot + `DOMAIN_SLOTS` per domain)。
fn domain_section_len(domain_count: usize) -> usize {
    if domain_count == 0 {
        0
    } else {
        1 + domain_count * DOMAIN_SLOTS
    }
}

/// Enable (or disable) the v2 event section: subsequent captures record this
/// step's collision start/stop and contact-force events into the frame tail
/// and stamp frames with the `MPSDR02` magic. Frames captured while disabled
/// carry the `MPSDR01` magic and no event section — both old and new viewers
/// decode either layout via the magic check.
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_enable_events(world: *mut WorldHandle, enable: Bool) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        match world.inner.debug_recording.as_mut() {
            Some(buf) => {
                buf.events_enabled = enable == Bool::TRUE;
                ERR_OK
            }
            None => {
                set_error(ERR_UNSUPPORTED, "no recording; call start first");
                0
            }
        }
    })
}

/// Append one frame-scope entry to the capture of the **next** frame.
///
/// Layout (16 f64 slots per item; this entry fills the first 12 and the last 4 are left to
/// [`debug_recording_push_frame_sector`]):
///
/// ```text
///  0      scope_id + 1
///  1      parent_id + 1 (0 = root)
///  2..5   origin_xyz (parent-relative)
///  5..9   quat_ijKw (parent-relative)
///  9..12  omega_xyz
/// 12      sector_edge_exp + 1 (0 = not a star-domain sector)
/// 13..16 sector_x/y/z (i128 lattice point, lossless in f64)
/// ```
///
/// `parent_id` is what lets the replayer rebuild the **topology**: `origin_in_root` alone restores the dynamics but not the parent/child relations, and then `can_interact` / nested-rotation checks would disagree with the original world.
///
/// Typical usage (every step, before capture):
///
/// ```text
/// debug_recording_clear_frame_scopes(world);
/// for each frame: debug_recording_push_frame_scope(world, id, parent, ox,oy,oz, qi,qj,qk,qw, wx,wy,wz);
/// for each sector frame: debug_recording_push_frame_sector(world, id, edge_exp, x, y, z);
/// for each framed body: debug_recording_push_frame_attach(world, handle, frame, lx,ly,lz, vx,vy,vz);
/// debug_recording_capture(world);
/// ```
///
/// A frame without sector metadata is stamped `MPSDR03`; with it, `MPSDR04` (a v3 decoder steps by 12 slots and would misread the sector slots as the next scope's id, so the version number is what makes it stop).
/// A world that never touches frame scopes stays v1/v2 — **the format does not change by a single bit**.
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_push_frame_scope(
    world: *mut WorldHandle,
    scope_id: u32,
    parent_id: u32,
    origin_x: f64,
    origin_y: f64,
    origin_z: f64,
    quat_i: f64,
    quat_j: f64,
    quat_k: f64,
    quat_w: f64,
    omega_x: f64,
    omega_y: f64,
    omega_z: f64,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return ERR_NULL_POINTER;
        };
        let all = [
            origin_x, origin_y, origin_z, quat_i, quat_j, quat_k, quat_w, omega_x, omega_y, omega_z,
        ];
        if !all.iter().all(|v| v.is_finite()) {
            set_error(ERR_INVALID_ARGUMENT, "frame scope values must be finite");
            return ERR_INVALID_ARGUMENT;
        }
        match world.inner.debug_recording.as_mut() {
            Some(buf) if buf.active => {
                let mut slot = [0.0f64; SCOPE_SLOTS];
                slot[0] = scope_id as f64;
                slot[1] = parent_id as f64;
                slot[2] = origin_x;
                slot[3] = origin_y;
                slot[4] = origin_z;
                slot[5] = quat_i;
                slot[6] = quat_j;
                slot[7] = quat_k;
                slot[8] = quat_w;
                slot[9] = omega_x;
                slot[10] = omega_y;
                slot[11] = omega_z;
                buf.pending_scopes.push(slot);
                buf.scopes_enabled = true;
                ERR_OK
            }
            Some(_) => {
                set_error(ERR_UNSUPPORTED, "recording not active");
                ERR_UNSUPPORTED
            }
            None => {
                set_error(ERR_UNSUPPORTED, "no recording; call start first");
                ERR_UNSUPPORTED
            }
        }
    })
}

/// Clear this frame's pending frame-scope entries (call it first in every step).
///
/// Without clearing, entries accumulate across steps — frame state changes every step, so accumulating stitches history into one frame.
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_clear_frame_scopes(world: *mut WorldHandle) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return ERR_NULL_POINTER;
        };
        match world.inner.debug_recording.as_mut() {
            Some(buf) => {
                // Every per-frame list, not just scopes and attaches. Domains and
                // discrete events are pending state of the same frame; leaving them
                // would stitch the previous step into the next capture.
                buf.pending_scopes.clear();
                buf.pending_attaches.clear();
                buf.pending_domains.clear();
                buf.pending_events.clear();
                ERR_OK
            }
            None => ERR_OK, // inactive: silent no-op, same contract as capture
        }
    })
}

/// Append one **framed-body attachment** to the capture of the next frame (v3).
///
/// Layout (8 f64 slots per item): `handle` (packed u64 via `f64::from_bits`) + `frame_id+1` + in-frame position (3) + in-frame velocity (3).
///
/// This is the section that is **easiest to skip and least skippable** in v3: `pos` in the 13 lanes is the root-frame cached view, and at `1e26 m` it cannot even hold an offset of `7e6` (ulp `2.2e10 m`). Only with the in-frame coordinates can the replayer rebuild the state losslessly.
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_push_frame_attach(
    world: *mut WorldHandle,
    handle: u64,
    frame_id: u32,
    local_x: f64,
    local_y: f64,
    local_z: f64,
    vel_x: f64,
    vel_y: f64,
    vel_z: f64,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return ERR_NULL_POINTER;
        };
        let all = [local_x, local_y, local_z, vel_x, vel_y, vel_z];
        if !all.iter().all(|v| v.is_finite()) {
            set_error(ERR_INVALID_ARGUMENT, "frame attach values must be finite");
            return ERR_INVALID_ARGUMENT;
        }
        match world.inner.debug_recording.as_mut() {
            Some(buf) if buf.active => {
                let mut slot = [0.0f64; ATTACH_SLOTS];
                slot[0] = f64::from_bits(handle);
                slot[1] = frame_id as f64;
                slot[2] = local_x;
                slot[3] = local_y;
                slot[4] = local_z;
                slot[5] = vel_x;
                slot[6] = vel_y;
                slot[7] = vel_z;
                buf.pending_attaches.push(slot);
                buf.scopes_enabled = true;
                ERR_OK
            }
            Some(_) => {
                set_error(ERR_UNSUPPORTED, "recording not active");
                ERR_UNSUPPORTED
            }
            None => {
                set_error(ERR_UNSUPPORTED, "no recording; call start first");
                ERR_UNSUPPORTED
            }
        }
    })
}

/// Append one **universe-domain entry** to the capture of the next frame (v5).
///
/// Layout (`DOMAIN_SLOTS` = 27 f64 slots per item): `frame_id+1` + `edge_exp+1` + a "has index" flag + 24 × 32-bit half-limbs (the 96-byte index, 4 bytes per group, big-endian).
///
/// # Why the index uses 32-bit half-limbs instead of `f64::from_bits`
///
/// The 96-byte two's complement of a negative index starts with `0xFF`, and when it is sliced into `f64` bit patterns 8 bytes at a time, `0xFFF8...` is exactly a **NaN**. A Java `double` round trip may quiet a signalling NaN into another NaN and the index silently changes — with no error. Each of the 24 32-bit integers is < `2^32`, which `f64` represents exactly, so the round trip is lossless.
///
/// A null `index_bytes` or a length other than 96 → that frame is recorded as "no domain index" (a non-domain frame).
///
/// # Safety
/// `index_bytes` must point to 96 readable bytes, or be null.
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_push_frame_domain(
    world: *mut WorldHandle,
    frame_id: u32,
    edge_exp: u32,
    index_bytes: *const u8,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return ERR_NULL_POINTER;
        };
        if frame_id == 0 {
            // 0 is the failure sentinel; a domain entry must point to a real frame.
            set_error(ERR_INVALID_ARGUMENT, "frame id 0 is the failure sentinel");
            return ERR_INVALID_ARGUMENT;
        }
        let mut slot = [0.0f64; DOMAIN_SLOTS];
        slot[0] = frame_id as f64;
        slot[1] = edge_exp as f64 + 1.0;
        if index_bytes.is_null() {
            slot[2] = 0.0;
        } else {
            // SAFETY: the caller guarantees 96 readable bytes.
            let mut bytes = [0u8; 96];
            bytes.copy_from_slice(unsafe { std::slice::from_raw_parts(index_bytes, 96) });
            let halves = index_halves(&bytes);
            slot[2] = 1.0;
            slot[3..3 + 24].copy_from_slice(&halves);
        }
        match world.inner.debug_recording.as_mut() {
            Some(buf) if buf.active => {
                buf.pending_domains.push(slot);
                // The domain section is what makes this a v5 frame; enabling it tells capture to write it.
                buf.scopes_enabled = true;
                ERR_OK
            }
            Some(_) => {
                set_error(ERR_UNSUPPORTED, "recording not active");
                ERR_UNSUPPORTED
            }
            None => {
                set_error(ERR_UNSUPPORTED, "no recording; call start first");
                ERR_UNSUPPORTED
            }
        }
    })
}

/// How many f64 slots one universe-domain entry occupies (the ABI form of `DOMAIN_SLOTS`).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_domain_slots() -> u32 {
    ffi_guard(0, || DOMAIN_SLOTS as u32)
}

/// Number of framed-body attachments pending for this frame (diagnostics).
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_frame_attach_count(world: *mut WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        world
            .inner
            .debug_recording
            .as_ref()
            .map_or(0, |b| b.pending_attaches.len() as u32)
    })
}

/// Number of frame-scope entries pending for this frame (diagnostics: confirms the host really fed them in).
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_frame_scope_count(world: *mut WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        world
            .inner
            .debug_recording
            .as_ref()
            .map_or(0, |b| b.pending_scopes.len() as u32)
    })
}

/// Attach **star-domain sector** metadata to a frame-scope that was **already pushed** (v4).
///
/// `scope_id` must be **exactly** the one `debug_recording_push_frame_scope` just received (including its `+1` encoding) — this entry looks the slot up precisely. A "look up by bare frame id" variant is deliberately not provided: with two encodings coexisting, whether `frame_id = 2` means frame 2 or "encoded 2" would have to be re-decided at every call site, and getting it wrong gives **the sector identity to a different frame**, silently and hard to trace.
///
/// No matching frame → returns `ERR_NOT_FOUND` and changes no slot (not a silent drop: that would turn "it was a sector but was not recorded" into silent data loss).
///
/// `x/y/z` are `i128` lattice indices. **Passing them as f64 here is safe**: an index's exact radius is `2^52`, and out-of-range indices are rejected in `add_sector`, so a legal index ↔ f64 is bit-lossless. Only the ABI/arena side needs the 16-byte encoding (that side has no notion of f64).
///
/// # Safety
/// `world` must be a valid world pointer (or null).
///
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_push_frame_sector(
    world: *mut WorldHandle,
    scope_id: u32,
    edge_exp: u32,
    x: f64,
    y: f64,
    z: f64,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return ERR_NULL_POINTER;
        };
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            set_error(ERR_INVALID_ARGUMENT, "sector index must be finite");
            return ERR_INVALID_ARGUMENT;
        }
        if edge_exp > 1023 {
            set_error(ERR_INVALID_ARGUMENT, "edge_exp must be <= 1023");
            return ERR_INVALID_ARGUMENT;
        }
        match world.inner.debug_recording.as_mut() {
            Some(buf) if buf.active => {
                let want = scope_id as f64;
                let Some(slot) = buf
                    .pending_scopes
                    .iter_mut()
                    .find(|s| s[0].to_bits() == want.to_bits())
                else {
                    set_error(ERR_NOT_FOUND, "no pending scope with that scope_id");
                    return ERR_NOT_FOUND;
                };
                slot[12] = edge_exp as f64 + 1.0;
                slot[13] = x;
                slot[14] = y;
                slot[15] = z;
                buf.scopes_enabled = true;
                ERR_OK
            }
            Some(_) => {
                set_error(ERR_UNSUPPORTED, "recording not active");
                ERR_UNSUPPORTED
            }
            None => {
                set_error(ERR_UNSUPPORTED, "no recording; call start first");
                ERR_UNSUPPORTED
            }
        }
    })
}

/// How many f64 slots one frame-scope entry occupies (hosts size the export buffer with it).
///
/// The ABI form of the compile-time constant `SCOPE_SLOTS`: cbindgen does not export Rust constants into the header, so the host asks through this entry point. It goes through `ffi_guard` even though it cannot panic, because `verify_ffi_guard` is a **static** scan (a hard rule in AGENTS.md) and the allow-list is reserved for entries with a three-way tail-call reason — a pure constant does not get an exception.
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_scope_slots() -> u32 {
    ffi_guard(0, || SCOPE_SLOTS as u32)
}

/// How many f64 slots one framed-body attachment entry occupies (the ABI form of `ATTACH_SLOTS`).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_attach_slots() -> u32 {
    ffi_guard(0, || ATTACH_SLOTS as u32)
}

/// Push one **cross-frame reparenting** event (comet capture / escape, see §5).
///
/// It appears in the event section of the **next** frame: `kind = 4`, `handleA` = the rigid body's packed handle, `handleB` = the frame id after reparenting (`+1` encoded, consistent with the scope section). The meaning is "this frame, this body changed reference frame" — per-frame poses let a viewer see the trajectory shape jump, but only the event can explain **why**.
///
/// `debug_recording_enable_events` must be called first: with the event section disabled this call is **silently dropped** and reports success, so that a single capture cannot push the host into the v2/v3 format (the host should choose the format explicitly). The host simply calls it after a successful `reparent_frame` on the `cosmos` side.
///
/// # Safety
/// `world` must be a valid world pointer (or null).
///
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_push_frame_change(
    world: *mut WorldHandle,
    body: u64,
    new_frame: u32,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return ERR_NULL_POINTER;
        };
        match world.inner.debug_recording.as_mut() {
            Some(buf) if buf.active => {
                if !buf.events_enabled {
                    return ERR_OK;
                }
                buf.pending_events.push([
                    EVENT_FRAME_CHANGE as f64,
                    f64::from_bits(body),
                    f64::from_bits((new_frame as u64).wrapping_add(1)),
                    0.0,
                    0.0,
                ]);
                ERR_OK
            }
            Some(_) => {
                set_error(ERR_UNSUPPORTED, "recording not active");
                ERR_UNSUPPORTED
            }
            None => {
                set_error(ERR_UNSUPPORTED, "no recording; call start first");
                ERR_UNSUPPORTED
            }
        }
    })
}
