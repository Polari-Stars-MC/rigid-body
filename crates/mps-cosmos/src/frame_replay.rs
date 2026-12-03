//! The **replayer** for recording v3: turn the frame-scope state in a blob back into a world state that can keep stepping.
//!
//! # What problem it solves
//!
//!  only **wrote** the frame state into the recording. Writing it in is not the same as being able to use it: the authoritative state is
//! `(frame_id, in-frame coordinates)`, while the blob is still flat `f64` slots. This module does three things:
//!
//! ```text
//! decode  : &[f64]      → FrameRecording      (verify the version by magic, decode with a per-section cursor)
//! restore : FrameRecording → FrameScope        (rebuild the frame-graph topology + per-body in-frame state)
//! verify  : FrameRecording ↔ FrameScope        (the pre-replay self-check against silent misalignment)
//! ```
//!
//! # Three non-negotiable constraints
//!
//! 1. **Only `MPSDR03` is accepted.** v1/v2 frames carry no frame state, so "restoring" a frame scope from them would mean
//!    inventing data. `decode` returns [`ReplayError::NotFrameScopeV3`] for v1/v2 instead of guessing.
//! 2. **In-frame coordinates are authoritative, `translation` is not.** `restore` writes only the in-frame coordinates and in-frame
//!    velocity, and the root-frame cached view is then rederived by `FrameScope`'s existing path. The 13-lane
//!    `pos` is never inverted back into in-frame coordinates - at `1e26 m` that would wipe `7e6` out to 0.
//! 3. **The topology is rebuilt from `parent_id`, not flattened.** Flattening (hanging everything off the root) is dynamically equivalent,
//!    but `can_interact` and the nested-rotation check then disagree with the original world - "the replay result is right but the behaviour
//!    changed" is the hardest class of bug to track down, so flattening is rejected.
//!

use crate::frames::{FrameError, FrameId};
use crate::offset::{Offset, Position};
use crate::sector::SectorIndex;
use rapier3d::prelude::{RigidBodyHandle, Rotation, Vector};

/// The v3 frame magic (`MPSDR03`). Bit-identical to `RECORDING_MAGIC_V3` in `mps-core`.
pub const RECORDING_MAGIC_V3: u64 = 0x4d50534452303331;
/// The v4 frame magic (`MPSDR04`): the last 4 slots of the scope section carry **sector block** metadata.
///
/// Not accepting v4 would make **any real recording whose scene contains a block frame fail to replay at all** - the recording side picks
/// the version by content, not by what the caller would like.
pub const RECORDING_MAGIC_V4: u64 = 0x4d50534452303431;
/// The v5 frame magic (`MPSDR05`): a **domain** section is appended at the end of the frame.
///
/// Why the domain index gets its own section instead of being squeezed into the scope slots: the index is 96 bytes (3 × 32 bytes of two's complement),
/// while `SCOPE_SLOTS = 16` is an **ABI constant already published to hosts**, and changing it would force every host to recompile.
/// A separate section only makes recordings that contain domain frames longer.
///
/// Why not pack with `f64::from_bits`: a negative index's two's complement starts with `0xFF`, and the bit pattern `0xFFF8...`
/// is **NaN**, and a Java `double` round trip may quieten it - the index would change silently and raise no error.
/// So the index is stored as 32-bit halves (each < `2^32`, exact in `f64`).
pub const RECORDING_MAGIC_V5: u64 = 0x4d50534452303531;
/// Slots per entry in the v5 domain section (matches `DOMAIN_SLOTS` in `mps-core`).
///
/// `[0] frame+1, [1] edge_exp+1, [2] has an index?, [3..27] 24 × 32-bit halves`.
pub const DOMAIN_SLOTS: usize = 27;
/// Number of index halves (96 bytes ÷ 4).
const DOMAIN_HALVES: usize = 24;
/// The v1 frame magic (`MPSDR01`): no frame section, unusable for replaying frame scopes.
pub const RECORDING_MAGIC_V1: u64 = 0x4d50534452303131;
/// The v2 frame magic (`MPSDR02`): has an event section, still no frame section.
pub const RECORDING_MAGIC_V2: u64 = 0x4d50534452303231;

/// The 13-lane per-body payload (identical to `world_body_snapshot`).
pub const LANES_PER_BODY: usize = 13;
/// Slots per entry in the v3 scope section (matches `SCOPE_SLOTS` in `mps-core`).
///
/// From v4 it is **16**: the last 4 slots are the sector block metadata.
pub const SCOPE_SLOTS: usize = 16;
/// Slots per entry in the v3 attach section (matches `ATTACH_SLOTS` in `mps-core`).
pub const ATTACH_SLOTS: usize = 8;
/// Slots per entry in the v2 event section.
pub const EVENT_SLOTS: usize = 5;

/// Why a replay fails. Every variant is a branch where not failing would go silently wrong.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReplayError {
    /// The magic is not v3: there is no frame section.
    NotFrameScopeV3 { magic: u64 },
    /// The blob is too short / a section cursor went out of bounds (a truncated recording or mixed versions).
    Truncated { need: usize, have: usize },
    /// A slot holds a non-finite value or an illegal count (negative, non-integer).
    CorruptSlot { section: &'static str },
    /// The frame graph itself rejected the rebuild (unknown parent, depth exceeded, non-finite origin).
    FrameGraph(FrameError),
}

impl From<FrameError> for ReplayError {
    fn from(e: FrameError) -> Self {
        Self::FrameGraph(e)
    }
}

/// The recorded state of one frame (the intermediate form decoded from scope slots).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RecordedFrame {
    /// Frame id (`0` = "none", so the real id is `slot - 1`).
    pub frame: FrameId,
    /// Parent frame; `None` = a root.
    pub parent: Option<FrameId>,
    /// Displacement of the frame origin **relative to the parent** (i.e. `Frame`'s own representation, not a root-relative quantity).
    ///
    /// Storing parent-relative quantities is deliberate: root-relative ones would have to be recomputed by multiplying/adding along the chain, and that is not
    /// bit-reversible (`inverse() * x` followed by `* inverse()` loses ulp). A parent-relative quantity is a direct copy, so
    /// replay is bit-exact by construction - that is the core trade-off.
    pub origin: Offset,
    /// Orientation of the frame **relative to the parent** (as above, a direct copy).
    pub rotation: Rotation,
    /// The frame's angular velocity (measured in this frame, rad/s).
    pub angular_velocity: Vector,
    /// Whether this frame is a **sector block**; `None` = it is not.
    ///
    /// This is authoritative metadata added in v4: the block index **cannot** be derived from the origin - whether this frame is a
    /// block has no other evidence. Losing it leaves the replayed world dynamically bit-identical
    /// (the origin is copied exactly), but `Frame::sector()` disappears and the host's per-block load/unload stops working.
    ///
    pub sector: Option<(SectorIndex, u32)>,
}

/// The recorded state of one in-frame body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RecordedAttach {
    /// The C ABI **packed handle** (including the `+1` offset, see `crate::ffi::pack_handle`).
    ///
    /// It is not unpacked into a `RigidBodyHandle` here: the replay target world may not have that body yet, and unpacking too early
    /// would only give a dangling handle; [`ReplayTarget::attach`] unpacks it on demand.
    pub packed_handle: u64,
    /// The frame it belongs to.
    pub frame: FrameId,
    /// **Authoritative in-frame coordinates** (not the root-frame view in `translation`).
    pub position: Position,
    /// In-frame velocity.
    pub velocity: Vector,
}

/// One **cross-frame re-parent** (comet capture / escape,  §5).
///
/// The recording's event section records it as `kind = 4`; the replay side decodes it for the host / viewer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FrameChange {
    /// The C ABI packed handle (including the `+1` offset).
    pub packed_handle: u64,
    /// The frame after the re-parent.
    pub new_frame: FrameId,
}

/// The decoded content of one recorded frame.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FrameRecording {
    /// This frame's `dt`.
    pub dt: f64,
    /// The frame table (roots first, ascending id).
    pub frames: Vec<RecordedFrame>,
    /// The in-frame body table.
    pub attaches: Vec<RecordedAttach>,
    /// The v5 domain table: frame id -> (index, edge_exp).
    ///
    /// **The index is an Option**: in the recording "this frame is a domain but has no index" (the writer passed null) and
    /// "this frame is not a domain" (absent from this table) are two different things. Early versions decoded the former as
    /// [0u8; 96], so a "non-domain frame" became a real origin domain (0,0,0) after replay - the dynamics stayed
    /// bit-identical, so it never raised an error; it simply added a spurious domain for per-domain load/unload.
    ///
    /// A separate table rather than a field on `RecordedFrame`: the domain section is indexed by **frame id**, while the scope
    /// section is in order of appearance; they are related by id, avoiding any requirement that "domain entries line up one-to-one with scope entries" (one frame
    /// may appear in only one of the two).
    pub domains: Vec<(Option<[u8; 96]>, u32, FrameId)>,
    /// The **cross-frame re-parent** events that happened in this frame (order = recording order).
    ///
    /// Note it is not needed for restoration: every body in `attaches` already carries "which frame it is in now".
    /// It exists to answer **"why did the trajectory bend here"** - a capture is a discrete state change, and looking at the
    /// pose alone does not reveal the cause.
    pub frame_changes: Vec<FrameChange>,
}

/// Kind numbers in the event section (value-for-value identical to `EVENT_*` in `mps-core`).
const EVENT_COLLISION_STARTED: u32 = 1;
const EVENT_COLLISION_STOPPED: u32 = 2;
const EVENT_CONTACT_FORCE: u32 = 3;
const EVENT_FRAME_CHANGE: u32 = 4;

/// All frames in one recording (the product of `decode_all`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Recording {
    /// The per-frame contents (in the blob's frame order).
    pub frames: Vec<FrameRecording>,
}

/// Read one blob slot as a `usize` count: it must be a non-negative integer and finite.
fn count_slot(raw: f64, section: &'static str) -> Result<usize, ReplayError> {
    if !raw.is_finite() || raw < 0.0 || raw.fract() != 0.0 || raw > u32::MAX as f64 {
        return Err(ReplayError::CorruptSlot { section });
    }
    Ok(raw as usize)
}

/// Read one blob slot as a `u32` id (as above, plus a range check).
fn id_slot(raw: f64, section: &'static str) -> Result<u32, ReplayError> {
    let n = count_slot(raw, section)?;
    u32::try_from(n).map_err(|_| ReplayError::CorruptSlot { section })
}

/// Read one run of `SCOPE_SLOTS` slots as a `RecordedFrame`.
///
/// The frame-id slot uses **`+1` encoding** (`0` is reserved for "none"), so 1 must be subtracted when decoding; forgetting that shifts the whole
/// frame table by one, and the replay carries on in a "plausible-looking" wrong world - worse than crashing.
fn decode_scope(slots: &[f64]) -> Result<RecordedFrame, ReplayError> {
    debug_assert_eq!(slots.len(), SCOPE_SLOTS);
    let scope_id = id_slot(slots[0], "scope")?;
    let parent_id = id_slot(slots[1], "scope")?;
    // `scope_id == 0` means "none" in the encoding, so seeing it is corruption (every entry of the frame table is a real frame).
    if scope_id == 0 {
        return Err(ReplayError::CorruptSlot { section: "scope" });
    }
    let nums = &slots[2..];
    if !nums.iter().all(|v| v.is_finite()) {
        return Err(ReplayError::CorruptSlot { section: "scope" });
    }
    let (ox, oy, oz) = (nums[0], nums[1], nums[2]);
    let (qi, qj, qk, qw) = (nums[3], nums[4], nums[5], nums[6]);
    let (wx, wy, wz) = (nums[7], nums[8], nums[9]);
    // **No normalisation**: a recording is a lossless transport, not a validator. Normalising would change the last few bits and
    // make "restore from recording" no longer bit-identical - exactly the deviation a replay can least tolerate.
    // Degenerate input (non-finite / zero norm) is treated as corruption rather than silently falling back to the identity orientation.
    let rotation = Rotation::from_xyzw(qi, qj, qk, qw);
    let (qx, qy, qz, qw_c) = (rotation.x, rotation.y, rotation.z, rotation.w);
    let norm_sq = qx * qx + qy * qy + qz * qz + qw_c * qw_c;
    if !norm_sq.is_finite() || norm_sq <= f64::MIN_POSITIVE {
        return Err(ReplayError::CorruptSlot { section: "scope" });
    }
    Ok(RecordedFrame {
        frame: FrameId::from_index(scope_id - 1),
        parent: if parent_id == 0 {
            None
        } else {
            Some(FrameId::from_index(parent_id - 1))
        },
        origin: Offset::new(ox, oy, oz),
        rotation,
        angular_velocity: Vector::new(wx, wy, wz),
        sector: decode_sector_fields(slots)?,
    })
}

/// Decode the **sector block** metadata from scope slots 12..16 (v4, ).
///
/// Slot 12 holds `edge_exp + 1`, with `0` = not a block (a v3 frame always has this value, so a v3 frame decodes to
/// `None` - backward compatibility needs no extra branch). Slots 13..16 are the `i128` lattice index stored as f64:
/// the exactness radius of the index is `2^52`, and legal values are bit-exact in f64, so this step is lossless.
///
/// A run shorter than 16 slots (a v3 frame) is treated as "not a block" outright - v3 not having those 4 slots is a format fact,
/// not corruption.
///
fn decode_sector_fields(slots: &[f64]) -> Result<Option<(SectorIndex, u32)>, ReplayError> {
    let Some(flag) = slots.get(12).copied() else {
        return Ok(None);
    };
    if flag == 0.0 {
        return Ok(None);
    }
    let raw_exp = count_slot(flag, "scope")?;
    // The encoding is `edge_exp + 1`, so `1..=1024` corresponds to the legal exponents `0..=1023`.
    let edge_exp =
        u32::try_from(raw_exp - 1).map_err(|_| ReplayError::CorruptSlot { section: "scope" })?;
    if edge_exp > crate::sector::MAX_EDGE_EXP {
        return Err(ReplayError::CorruptSlot { section: "scope" });
    }
    // The index slots have to be **exact integers**: a non-integer or an out-of-range value means the recording is broken (`add_sector` would
    // have rejected it, but a recording can be rewritten by a third party).
    let step = |raw: f64| -> Result<i128, ReplayError> {
        let bad = ReplayError::CorruptSlot { section: "scope" };
        if !raw.is_finite() || raw.fract() != 0.0 {
            return Err(bad);
        }
        let index = raw as i128;
        if SectorIndex::new(index, 0, 0).is_representable() {
            Ok(index)
        } else {
            Err(bad)
        }
    };
    let index = SectorIndex::new(step(slots[13])?, step(slots[14])?, step(slots[15])?);
    Ok(Some((index, edge_exp)))
}

/// Read one run of `ATTACH_SLOTS` slots as a `RecordedAttach`. `handle` goes through `f64::from_bits`.
fn decode_attach(slots: &[f64]) -> Result<RecordedAttach, ReplayError> {
    debug_assert_eq!(slots.len(), ATTACH_SLOTS);
    let packed = slots[0].to_bits();
    let frame_id = id_slot(slots[1], "attach")?;
    let nums = &slots[2..];
    if !nums.iter().all(|v| v.is_finite()) {
        return Err(ReplayError::CorruptSlot { section: "attach" });
    }
    Ok(RecordedAttach {
        packed_handle: packed,
        // `frame_id+1` encoding, so subtract 1 when decoding.
        //
        // **`0` is a hard error, not "the root frame"**: every entry in this table is the binding of an **in-frame body**,
        // and `0` in the encoding means "no frame" - such a body should not appear here. Early versions used
        // `saturating_sub(1)`, so a corrupt blob silently hung the rigid body on frame 0 (the root):
        // a body that belongs at 1e26 m was interpreted as root-frame coordinates, losing all in-frame precision, while the dynamics
        // kept running with no error. `decode_scope` has always treated the same encoding as a hard error, and this aligns with it.
        frame: {
            if frame_id == 0 {
                return Err(ReplayError::CorruptSlot { section: "attach" });
            }
            FrameId::from_index(frame_id - 1)
        },
        position: Position::new(nums[0], nums[1], nums[2]),
        velocity: Vector::new(nums[3], nums[4], nums[5]),
    })
}

/// Decode one v5 domain entry (`DOMAIN_SLOTS` slots).
///
/// Checks: the frame id is non-zero, `edge_exp` is a legal integer, all 24 halves are within `0..=u32::MAX` and have no
/// fractional part. Failing any one is `CorruptSlot` - a corrupt recording must not quietly become a
/// "plausible" domain index (that kind of error only shows up hours later as "the domain membership changed for no reason").
fn decode_domain(slots: &[f64]) -> Result<(Option<[u8; 96]>, u32, FrameId), ReplayError> {
    debug_assert_eq!(slots.len(), DOMAIN_SLOTS);
    let frame_id = id_slot(slots[0], "domain")?;
    if frame_id == 0 {
        return Err(ReplayError::CorruptSlot { section: "domain" });
    }
    let edge_raw = slots[1];
    if !edge_raw.is_finite() || edge_raw < 1.0 || edge_raw > (u32::MAX as f64) {
        return Err(ReplayError::CorruptSlot { section: "domain" });
    }
    let edge_exp = (edge_raw as u32) - 1;
    let frame = FrameId::from_index(frame_id - 1);

    let has_index = slots[2];
    if has_index == 0.0 {
        // "domain frame but no index" (the writer passed a null index). **Not** the origin domain: an all-zero index is a
        // legal domain number, and treating it as a default would turn "no index" into "in domain (0,0,0)" out of thin air.
        return Ok((None, edge_exp, frame));
    }
    if has_index != 1.0 {
        return Err(ReplayError::CorruptSlot { section: "domain" });
    }
    let halves = &slots[3..3 + DOMAIN_HALVES];
    let mut bytes = [0u8; 96];
    for (i, half) in halves.iter().enumerate() {
        if !half.is_finite() || *half < 0.0 || *half > u32::MAX as f64 || half.fract() != 0.0 {
            return Err(ReplayError::CorruptSlot { section: "domain" });
        }
        bytes[i * 4..i * 4 + 4].copy_from_slice(&(*half as u32).to_be_bytes());
    }
    Ok((Some(bytes), edge_exp, frame))
}

/// Split a 96-byte index into 24 32-bit halves (the inverse of `decode_domain`).
///
/// Same origin as `mps-core::rapier::debug_recording::index_halves`: the two sides have to agree bit for bit,
/// otherwise recording and replay drift apart silently.
pub fn domain_halves(bytes: &[u8; 96]) -> [f64; DOMAIN_HALVES] {
    let mut out = [0.0f64; DOMAIN_HALVES];
    for (i, half) in out.iter_mut().enumerate() {
        let start = i * 4;
        let mut buf = [0u8; 4];
        buf.copy_from_slice(&bytes[start..start + 4]);
        *half = u32::from_be_bytes(buf) as f64;
    }
    out
}

/// `CosmosWorld` as a replay target: restore a v3 recording into a world that can keep stepping.
///
/// It lives here rather than in a test because the **host** also needs it to "load and keep running".
impl crate::frame_replay::ReplayTarget for crate::world::CosmosWorld {
    fn has_frame(&self, frame: FrameId) -> bool {
        self.frames().graph().frame(frame).is_some()
    }

    fn add_root(&mut self) -> FrameId {
        self.frames_mut().graph_mut().add_root()
    }

    fn add_child(&mut self, parent: FrameId, origin: Offset) -> Result<FrameId, FrameError> {
        // Frames are created in their static shape first; the orientation and angular velocity are then set uniformly to the recorded values by `set_frame_state`
        // (both places set the same value, avoiding drift from "a field was missed while creating").
        self.frames_mut()
            .graph_mut()
            .add_child(parent, origin, None)
    }

    fn set_frame_state(
        &mut self,
        frame: FrameId,
        origin: Offset,
        rotation: Rotation,
        angular_velocity: Vector,
    ) -> Result<(), FrameError> {
        let graph = self.frames_mut().graph_mut();
        if !graph.set_origin(frame, origin) {
            return Err(FrameError::UnknownFrame);
        }
        if !graph.set_rotation(frame, rotation) {
            return Err(FrameError::UnknownFrame);
        }
        if !graph.set_angular_velocity(frame, angular_velocity) {
            return Err(FrameError::UnknownFrame);
        }
        Ok(())
    }

    fn set_sector(
        &mut self,
        frame: FrameId,
        index: SectorIndex,
        edge_exp: u32,
    ) -> Result<(), FrameError> {
        if self
            .frames_mut()
            .graph_mut()
            .set_sector(frame, index, edge_exp)
        {
            Ok(())
        } else {
            Err(FrameError::SectorIndexOutOfRange)
        }
    }

    fn set_domain(
        &mut self,
        frame: FrameId,
        index_bytes: [u8; 96],
        edge_exp: u32,
    ) -> Result<(), FrameError> {
        // 96 bytes -> `DomainIndex`. `set_domain` does the width check and the encoding itself; beyond 256 bits it
        // returns false - replay does not guess and does not truncate.
        let index = crate::domain::DomainIndex::from_bytes(&index_bytes);
        if self
            .frames_mut()
            .graph_mut()
            .set_domain(frame, index, edge_exp)
        {
            Ok(())
        } else {
            Err(FrameError::DomainIndexOutOfRange)
        }
    }

    fn clear_sector(&mut self, frame: FrameId) -> Result<(), FrameError> {
        if self.frames_mut().graph_mut().clear_sector(frame) {
            Ok(())
        } else {
            Err(FrameError::UnknownFrame)
        }
    }

    fn clear_domain(&mut self, frame: FrameId) -> Result<(), FrameError> {
        if self.frames_mut().graph_mut().clear_domain(frame) {
            Ok(())
        } else {
            Err(FrameError::UnknownFrame)
        }
    }

    fn attach(
        &mut self,
        packed_handle: u64,
        frame: FrameId,
        position: Position,
        velocity: Vector,
    ) -> Result<(), FrameError> {
        // 0 is the failure sentinel; unpacking gives u64::MAX, no body is found, and `UnknownFrame` follows naturally.
        let raw = packed_handle.checked_sub(1).unwrap_or(u64::MAX);
        let handle = RigidBodyHandle::from_raw_parts(
            ((raw >> 32) & 0xFFFF_FFFF) as u32,
            (raw & 0xFFFF_FFFF) as u32,
        );
        self.replay_attach(handle, frame, position, velocity)
    }
}

impl FrameRecording {
    /// Decode the frame state from **one frame**'s v3 slots, returning `(content, slots consumed)`.
    ///
    /// `slots[0]` must be `body_count` (i.e. **not** including the magic slot), matching the layout
    /// returned by `debug_recording_frame`:
    ///
    /// ```text
    /// body_count | dt | bodies.. | event_count | events..
    ///            | scope_count | scopes.. | attach_count | attaches..
    ///            | [domain_count | domains..]        <- v5 only
    /// ```
    ///
    /// The event section **always** has a count slot (`0` = none); that is the shape change v3 made relative to v2: v2 decided "is there an
    /// event section" from the magic, v3 from a count slot. That way one decoder can consume both the frame slices of
    /// `debug_recording_export` and the read-back of `debug_recording_frame`,
    /// without writing two sets of cursor logic for the two sources (two sets means two places that can drift).
    ///
    /// **The domain section only appears in v5**, so the caller has to tell this function whether the frame is v5: a v4 or earlier frame
    /// ends right after the attach section, and reading one more count slot unconditionally here would take the **next frame's
    /// magic** for a domain count.
    pub fn decode_frame_slots(
        slots: &[f64],
        has_domain_section: bool,
    ) -> Result<(Self, usize), ReplayError> {
        let mut cursor = 0usize;
        let take = |cursor: &mut usize, section: &'static str| -> Result<usize, ReplayError> {
            let raw = *slots.get(*cursor).ok_or(ReplayError::Truncated {
                need: *cursor + 1,
                have: slots.len(),
            })?;
            let n = count_slot(raw, section)?;
            *cursor += 1;
            Ok(n)
        };

        let body_count = take(&mut cursor, "body")?;
        let dt = *slots.get(cursor).ok_or(ReplayError::Truncated {
            need: cursor + 1,
            have: slots.len(),
        })?;
        cursor += 1;
        cursor = cursor
            .checked_add(body_count * (1 + LANES_PER_BODY))
            .ok_or(ReplayError::Truncated {
                need: usize::MAX,
                have: slots.len(),
            })?;
        if slots.len() < cursor {
            return Err(ReplayError::Truncated {
                need: cursor,
                have: slots.len(),
            });
        }

        // Event section: replay does not need collision / contact-force events (the cursor just walks over them), but **cross-frame re-parents must be kept** -
        // they are the only explanation of "why did the trajectory bend here", and the evidence a host uses to check "my capture calls match
        // the recording".
        let event_count = take(&mut cursor, "event")?;
        let events_start = cursor;
        let events_end =
            cursor
                .checked_add(event_count * EVENT_SLOTS)
                .ok_or(ReplayError::Truncated {
                    need: usize::MAX,
                    have: slots.len(),
                })?;
        if slots.len() < events_end {
            return Err(ReplayError::Truncated {
                need: events_end,
                have: slots.len(),
            });
        }
        let mut frame_changes = Vec::new();
        for i in 0..event_count {
            let base = events_start + i * EVENT_SLOTS;
            let kind = id_slot(slots[base], "event")?;
            debug_assert!(matches!(
                kind,
                EVENT_COLLISION_STARTED
                    | EVENT_COLLISION_STOPPED
                    | EVENT_CONTACT_FORCE
                    | EVENT_FRAME_CHANGE
            ));
            if kind == EVENT_FRAME_CHANGE {
                // slot 1 = handle (bits), slot 2 = new frame id + 1.
                let packed = slots[base + 1].to_bits();
                let new_frame = id_slot(slots[base + 2], "event")?;
                if new_frame == 0 {
                    return Err(ReplayError::CorruptSlot { section: "event" });
                }
                frame_changes.push(FrameChange {
                    packed_handle: packed,
                    new_frame: FrameId::from_index(new_frame - 1),
                });
            }
        }
        cursor = events_end;

        let scope_count = take(&mut cursor, "scope")?;
        let scope_end =
            cursor
                .checked_add(scope_count * SCOPE_SLOTS)
                .ok_or(ReplayError::Truncated {
                    need: usize::MAX,
                    have: slots.len(),
                })?;
        if slots.len() < scope_end {
            return Err(ReplayError::Truncated {
                need: scope_end,
                have: slots.len(),
            });
        }
        let mut frames = Vec::with_capacity(scope_count);
        for i in 0..scope_count {
            let base = cursor + i * SCOPE_SLOTS;
            frames.push(decode_scope(&slots[base..base + SCOPE_SLOTS])?);
        }
        cursor = scope_end;

        let attach_count = take(&mut cursor, "attach")?;
        let attach_end =
            cursor
                .checked_add(attach_count * ATTACH_SLOTS)
                .ok_or(ReplayError::Truncated {
                    need: usize::MAX,
                    have: slots.len(),
                })?;
        if slots.len() < attach_end {
            return Err(ReplayError::Truncated {
                need: attach_end,
                have: slots.len(),
            });
        }
        let mut attaches = Vec::with_capacity(attach_count);
        for i in 0..attach_count {
            let base = cursor + i * ATTACH_SLOTS;
            attaches.push(decode_attach(&slots[base..base + ATTACH_SLOTS])?);
        }
        cursor = attach_end;

        // The v5 domain section. Only v5 frames have it; other versions end here.
        let mut domains = Vec::new();
        if has_domain_section {
            let domain_count = take(&mut cursor, "domain")?;
            let domain_end =
                cursor
                    .checked_add(domain_count * DOMAIN_SLOTS)
                    .ok_or(ReplayError::Truncated {
                        need: usize::MAX,
                        have: slots.len(),
                    })?;
            if slots.len() < domain_end {
                return Err(ReplayError::Truncated {
                    need: domain_end,
                    have: slots.len(),
                });
            }
            for i in 0..domain_count {
                let base = cursor + i * DOMAIN_SLOTS;
                domains.push(decode_domain(&slots[base..base + DOMAIN_SLOTS])?);
            }
            cursor = domain_end;
        }

        Ok((
            Self {
                dt,
                frames,
                attaches,
                domains,
                frame_changes,
            },
            cursor,
        ))
    }
}

/// Decode a whole blob (the output of `debug_recording_export`).
///
/// Blob layout: `[frame_count, dropped, frame by frame...]`; each frame
/// `magic | body_count | dt | bodies.. | event_count | events.. |
///  scope_count | scopes.. | attach_count | attaches..`.
///
/// Only `MPSDR03` is accepted: v1/v2 frames have no frame section, so "restoring" a frame scope from them is inventing data.
/// See .
pub fn decode_recording(blob: &[f64]) -> Result<Vec<FrameRecording>, ReplayError> {
    if blob.len() < 2 {
        return Err(ReplayError::Truncated {
            need: 2,
            have: blob.len(),
        });
    }
    let frame_count = count_slot(blob[0], "header")?;
    let mut cursor = 2usize;
    let mut out = Vec::with_capacity(frame_count);
    for _ in 0..frame_count {
        let magic = *blob.get(cursor).ok_or(ReplayError::Truncated {
            need: cursor + 1,
            have: blob.len(),
        })?;
        let magic = magic.to_bits();
        // v3 and v4 are accepted: their section layout is the same, v4 only adds sector block metadata in scope slots 12..16.
        // v1/v2 are rejected: they have no frame section, and restoring out of thin air is inventing data.
        if magic != RECORDING_MAGIC_V3 && magic != RECORDING_MAGIC_V4 && magic != RECORDING_MAGIC_V5
        {
            return Err(ReplayError::NotFrameScopeV3 { magic });
        }
        // After the magic comes the shape `decode_frame_slots` understands.
        let body_start = cursor + 1;
        let tail = blob.get(body_start..).ok_or(ReplayError::Truncated {
            need: body_start + 1,
            have: blob.len(),
        })?;
        let is_v5 = magic == RECORDING_MAGIC_V5;
        let (frame, consumed) = FrameRecording::decode_frame_slots(tail, is_v5)?;
        out.push(frame);
        cursor = body_start + consumed;
    }
    Ok(out)
}

/// The minimal world-side interface a replay needs.
///
/// A trait instead of grabbing `CosmosWorld` directly: that way the replay logic can be driven by pure unit tests, and `mps-cosmos` need not
/// gain a batch of test-only methods on `CosmosWorld` just for replay.
pub trait ReplayTarget {
    /// Whether that frame already exists.
    fn has_frame(&self, frame: FrameId) -> bool;
    /// Create a root frame and return its new id.
    fn add_root(&mut self) -> FrameId;
    /// Create a child frame under a parent.
    fn add_child(&mut self, parent: FrameId, origin: Offset) -> Result<FrameId, FrameError>;
    /// **Set the frame state to the recorded values** (parent-relative origin / orientation / angular velocity).
    ///
    /// This step cannot be skipped: `restore` means "set it to this state", not "create it and be done".
    /// A rotating frame's `rotation` advances in `step`; creating without setting would leave the restored world at the identity
    /// orientation, with the Coriolis / centrifugal terms of the continuation all wrong - **and no error**, just numbers slowly diverging.
    fn set_frame_state(
        &mut self,
        frame: FrameId,
        origin: Offset,
        rotation: Rotation,
        angular_velocity: Vector,
    ) -> Result<(), FrameError>;
    /// Register a rigid body under a frame (in-frame coordinates given directly).
    ///
    /// `packed_handle` is the C ABI encoding (including the `+1` offset); the implementation uses
    /// `crate::ffi::unpack_handle` to get the `RigidBodyHandle` back.
    fn attach(
        &mut self,
        packed_handle: u64,
        frame: FrameId,
        position: Position,
        velocity: Vector,
    ) -> Result<(), FrameError>;

    /// Set the frame's **sector block** metadata to the recorded values.
    ///
    /// The default implementation is a no-op, for replay targets that do not care about blocks; `CosmosWorld` overrides it.
    /// Note this is a **required** step, not an optional optimisation: without it, `Frame::sector()` disappears after
    /// replay and the host's per-block load/unload stops working - while the dynamics stay bit-identical, so this
    /// omission **turns no numeric test red**.
    ///
    fn set_sector(
        &mut self,
        _frame: FrameId,
        _index: SectorIndex,
        _edge_exp: u32,
    ) -> Result<(), FrameError> {
        Ok(())
    }

    /// Clear the frame's **sector block** metadata.
    ///
    /// The pair of [`Self::set_sector`]: in a recording "this frame is not a block" is a **definite fact**
    /// (the corresponding slot in v4/v5 is written as 0.0), not "no information". Writing without clearing makes the replay result depend on
    /// the target world's prior state - the same recording fed to an empty world and to a used one yields two different identities.
    fn clear_sector(&mut self, _frame: FrameId) -> Result<(), FrameError> {
        Ok(())
    }

    /// Clear the frame's **domain** metadata. Same reasoning as [`Self::clear_sector`].
    fn clear_domain(&mut self, _frame: FrameId) -> Result<(), FrameError> {
        Ok(())
    }

    /// The default implementation is a **no-op**: a test double that only cares about frame state should not be forced to implement domain semantics.
    ///
    /// But the real implementation (`CosmosWorld`) must override it - otherwise the replayed world loses domain membership,
    /// and that is silent (the dynamics stay bit-identical). The same trap was already hit once with `set_sector`;
    /// this comment exists so that it is not hit a second time.
    ///
    fn set_domain(
        &mut self,
        _frame: FrameId,
        _index_bytes: [u8; 96],
        _edge_exp: u32,
    ) -> Result<(), FrameError> {
        Ok(())
    }
}

/// Restore one recorded frame into `target`.
///
/// # Three stages (the order cannot change)
///
/// 1. **Validate the topology**: the frame table is in ascending id, so a parent id must be smaller than its child's and the parent must be in the table.
///    A forged or corrupt parent id fails here instead of leaving half a world behind.
/// 2. **Create the missing frames** (existing ones are skipped - a replay changes state, it does not swap worlds).
/// 3. **Set every frame's state to the recorded values** (including existing frames). Skip this and rotating frames keep running at their
///    old orientation, diverging silently.
///
/// Finally each body is registered with its authoritative in-frame coordinates and its **in-frame** velocity (not the root-frame cached view).
pub fn restore_frame<T: ReplayTarget>(
    target: &mut T,
    recording: &FrameRecording,
) -> Result<(), ReplayError> {
    // ---- 1. validate the topology ----
    for (i, f) in recording.frames.iter().enumerate() {
        if i > 0 && recording.frames[i - 1].frame.index() >= f.frame.index() {
            // The frame table must be strictly ascending in id with no duplicates, otherwise the "parent before child" inference fails.
            return Err(ReplayError::FrameGraph(FrameError::UnknownFrame));
        }
        if let Some(parent) = f.parent {
            if parent.index() >= f.frame.index() {
                return Err(ReplayError::FrameGraph(FrameError::UnknownParent));
            }
            if !recording.frames.iter().any(|g| g.frame == parent) {
                return Err(ReplayError::FrameGraph(FrameError::UnknownParent));
            }
        }
    }

    // ---- 2. create the missing frames (the table is ascending in id -> one pass suffices, the parent is always built first) ----
    for f in &recording.frames {
        if target.has_frame(f.frame) {
            continue;
        }
        match f.parent {
            None => {
                let id = target.add_root();
                if id != f.frame {
                    return Err(ReplayError::FrameGraph(FrameError::UnknownFrame));
                }
            }
            Some(parent) => {
                // The parent-relative origin comes straight from the recording, never recomputed.
                let id = target.add_child(parent, f.origin)?;
                if id != f.frame {
                    return Err(ReplayError::FrameGraph(FrameError::UnknownFrame));
                }
            }
        }
    }

    // ---- 3. set every frame's state to the recorded values (including existing frames) ----
    for f in &recording.frames {
        target.set_frame_state(f.frame, f.origin, f.rotation, f.angular_velocity)?;
        // The block metadata is set separately: it is not "the frame's coordinates" but "the frame's identity". Setting it apart keeps
        // errors like "forgot to restore the identity" visible when reading, instead of buried in a list of arguments.
        //
        // **Write and clear come in pairs**: in a recording "this frame is not a block" is a definite fact (the corresponding slot holds
        // 0.0), not "no information". Writing without clearing means the same recording fed to a "used world"
        // keeps the target's prior block membership while an empty world gets none - the replay result depends on the target state.
        match f.sector {
            Some((index, edge_exp)) => target.set_sector(f.frame, index, edge_exp)?,
            None => target.clear_sector(f.frame)?,
        }
    }

    // Domain membership (v5): for the same reason as sectors, it is **identity**, not coordinates. Without restoring it the replayed
    // world's dynamics stay bit-identical, but `Frame::domain()` disappears and the host's per-domain load/unload stops working.
    //
    // The `None` state (a domain frame without an index) goes through `clear_domain`, **not** by writing an all-zero index - all-zero is a
    // legal domain number, and treating it as a default would turn "no index" into "in domain (0,0,0)" out of thin air.
    for (bytes, edge_exp, frame) in &recording.domains {
        match bytes {
            Some(b) => target.set_domain(*frame, *b, *edge_exp)?,
            None => target.clear_domain(*frame)?,
        }
    }

    for a in &recording.attaches {
        target.attach(a.packed_handle, a.frame, a.position, a.velocity)?;
    }
    Ok(())
}

/// Restore **two raw slot runs** (no blob header, no magic) into `target`.
///
/// This is the implementation of the C ABI `cosmos_world_restore_frame_slots` and the shortest path for "record it and feed it straight back":
/// `scopes` / `attaches` are exactly the output shape of
/// [`crate::world::CosmosWorld::encode_frame_recording`].
///
/// The only difference from [`decode_recording`] is the entrance shape (no frame header or magic here); both end up in
/// the same [`restore_frame`], so the behaviour cannot drift.
pub fn restore_from_slots<T: ReplayTarget>(
    target: &mut T,
    scope_slots: &[f64],
    attach_slots: &[f64],
) -> Result<(), ReplayError> {
    if !scope_slots.len().is_multiple_of(SCOPE_SLOTS) {
        return Err(ReplayError::CorruptSlot { section: "scope" });
    }
    if !attach_slots.len().is_multiple_of(ATTACH_SLOTS) {
        return Err(ReplayError::CorruptSlot { section: "attach" });
    }
    // Split into fixed-length arrays: `as_chunks` guarantees "one entry = 12 slots" in the type,
    // removing `chunks_exact`'s run-time length check (a ragged split was already rejected above).
    let (scope_chunks, _) = scope_slots.as_chunks::<SCOPE_SLOTS>();
    let (attach_chunks, _) = attach_slots.as_chunks::<ATTACH_SLOTS>();
    let mut frames = Vec::with_capacity(scope_chunks.len());
    for chunk in scope_chunks {
        frames.push(decode_scope(chunk)?);
    }
    let mut attaches = Vec::with_capacity(attach_chunks.len());
    for chunk in attach_chunks {
        attaches.push(decode_attach(chunk)?);
    }
    let recording = FrameRecording {
        dt: 0.0,
        frames,
        attaches,
        // The raw-slot entrance carries no domain section: the domain table exists only in a whole blob (it is keyed by frame id,
        // and callers of the raw-slot entrance usually only care about state).
        domains: Vec::new(),
        // The raw-slot entrance carries no event section: re-parent records exist only in a whole blob.
        frame_changes: Vec::new(),
    };
    restore_frame(target, &recording)
}

/// Pin the slot counts at compile time (per `AGENTS.md`, source crates carry no `#[cfg(test)]`; shape conventions are expressed
/// as `const` assertions). The behaviour tests are in `crates/mps-test/src/cosmos/frame_replay.rs`.
const _: () = {
    assert!(SCOPE_SLOTS == 16);
    assert!(ATTACH_SLOTS == 8);
    assert!(EVENT_SLOTS == 5);
    assert!(DOMAIN_SLOTS == 27);
};

/// Restore frames' domain membership from a **raw domain section** (the patch for the v5 shortcut path).
///
/// Why this is needed: `restore_from_slots` only takes the scope/attach runs, while domain membership lives in a **third section**.
/// Its C ABI signature is **already published**, and adding a parameter breaks it; so the domain section gets this separate entrance.
///
/// **Not calling it raises no error** - the replayed world simply loses `Frame::domain()` while the dynamics stay bit-identical.
/// This is exactly the easiest thing to miss on the "shortcut path around full decoding": a real recording through [`decode_recording`]
/// carries the domain table, while a host doing "record it and feed it straight back" has to add this step explicitly.
///
/// The shape of `domain_slots` is the third section of
/// [`crate::world::CosmosWorld::encode_frame_recording`] ([`DOMAIN_SLOTS`] slots per entry).
pub fn restore_domains_from_slots<T: ReplayTarget>(
    target: &mut T,
    domain_slots: &[f64],
) -> Result<(), ReplayError> {
    if !domain_slots.len().is_multiple_of(DOMAIN_SLOTS) {
        return Err(ReplayError::CorruptSlot { section: "domain" });
    }
    let (chunks, _) = domain_slots.as_chunks::<DOMAIN_SLOTS>();
    for chunk in chunks {
        let (bytes, edge_exp, frame) = decode_domain(chunk)?;
        match bytes {
            Some(b) => target.set_domain(frame, b, edge_exp)?,
            None => target.clear_domain(frame)?,
        }
    }
    Ok(())
}
