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
//! 128     8      frame_generation (u64 — odd while a frame is open, even when
//!                closed; see [`FRAME_HEADER_BYTES`])
//! 136     4      joint_count (u32, joints published by the last flush)
//! 140     4      joint_slot_stride (u32, bytes per joint record)
//! 144     8      joint_slots_offset (u64)
//! 152     8      body_slots_offset (u64 — byte offset of the first body slot;
//!                published so a host never derives it from a header size)
//! 160     8      body_cold_slots_offset (u64 — byte offset of the body cold
//!                region, 0 = the arena has none)
//! 168     4      body_cold_slot_stride (u32, bytes per cold record)
//! ```
//!
//! Region offsets are written into the header when the arena is created; a host
//! must read them from the header instead of recomputing them from capacities.
//! An offset of **0** means the arena does not have that region at all (it
//! occupies no bytes): that is how an arena with no collider slots, no event
//! ring and no force-law diagnostics says "none" — see
//! [`crate::layout::ArenaSpec`] and [`crate::segments::LayoutSpec`].
//!
//! # Two header widths: the regional header and the frame-bearing header
//!
//! The first [`REGION_HEADER_BYTES`] bytes are the **regional header**: magic,
//! version, capacities, counts, strides and the region offsets. Every arena that
//! speaks this protocol has them.
//!
//! The words at [`OFF_FRAME_GENERATION`] and above are the **frame-bearing
//! header**, which ends at [`FRAME_HEADER_BYTES`]. An arena flavour whose
//! `header_size` is smaller than that simply does not have them — the fields do
//! not exist, the bytes at those offsets are the first payload byte, and
//! **nothing may touch them**. That is what [`crate::layout::ArenaSpec::has_frame_generation`]
//! decides, and every accessor below checks it before it stores anything, so an
//! arena that publishes a 128-byte header (such as `mps-cosmos`) cannot have its
//! body slots overwritten by a frame counter, a joint count or a body-slot base.
//!
//! A flavour that publishes the bigger header (such as `mps-core`, 176 bytes)
//! gets the extra words: the frame counter, the joint-region words,
//! [`OFF_BODY_SLOTS`] (the base of the body-slot array) and the two words that
//! describe the body cold region ([`OFF_BODY_COLD_SLOTS`],
//! [`OFF_BODY_COLD_SLOT_STRIDE`]). The base is *published* rather than implied on
//! purpose — a host that derived it from a header size it remembered read the
//! wrong bytes in silence when the header grew from 128 to 160, and again when it
//! grew from 160 to 176.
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

/// Bytes of the **regional header**: magic, version, capacities, counts, strides
/// and the region offsets of the collider slots, the handle map, the force-law
/// blocks, the command ring and the event ring.
///
/// This is the header an arena that publishes neither frame nor joint state has,
/// and it is the part every arena flavour shares byte for byte.
pub const REGION_HEADER_BYTES: usize = 128;

/// Header offset of `frame_generation` (`u64`).
///
/// Odd while a frame is being written, even when it is closed. See
/// [`Arena::begin_frame`] for the protocol; the field does not exist in an arena
/// whose `header_size` is below [`FRAME_HEADER_BYTES`].
pub const OFF_FRAME_GENERATION: usize = 128;
/// Header offset of `joint_count` (`u32`): joints published by the last flush.
pub const OFF_JOINT_COUNT: usize = 136;
/// Header offset of `joint_slot_stride` (`u32`): bytes per joint record.
pub const OFF_JOINT_SLOT_STRIDE: usize = 140;
/// Header offset of `joint_slots_offset` (`u64`, 0 = the arena has no joint
/// region).
pub const OFF_JOINT_SLOTS: usize = 144;
/// Header offset of `body_slots_offset` (`u64`): the byte offset of the first
/// body slot from the arena base.
///
/// Published so that no host derives the body-slot base from a header size it
/// remembers: the rigid-body header grew from 128 to 160 bytes (and later to
/// 176), and a host that kept the old number addresses the wrong bytes without
/// any error at all.
///
/// The field follows the same rule as the frame and joint words — an arena whose
/// `header_size` stops below [`FRAME_HEADER_BYTES`] does not have it, the bytes
/// at this offset are a body slot there, and nothing may read or write it. Such
/// a host keeps the legacy rule: the body slots start right after its own
/// header.
pub const OFF_BODY_SLOTS: usize = 152;

/// Header offset of `body_cold_slots_offset` (`u64`): the byte offset of the
/// body cold region from the arena base (0 = the arena has no cold region).
///
/// The cold region holds one [`BODY_COLD_SLOT_BYTES`]-byte record per body slot
/// — the fields a host needs only occasionally (mass, damping, gravity scale,
/// locked axes, the enable/CCD flags). It is laid out **last** in the arena, so
/// switching it on moves no offset a host already reads, and it is optional the
/// same way every other region is: capacity 0 means no bytes and offset 0.
///
/// Like [`OFF_BODY_SLOTS`] it exists only in the frame-bearing header.
pub const OFF_BODY_COLD_SLOTS: usize = 160;

/// Header offset of `body_cold_slot_stride` (`u32`): bytes per body cold
/// record.
///
/// A host multiplies this by the body index and adds the published
/// [`OFF_BODY_COLD_SLOTS`] base; it must never assume the 64 of today's record,
/// for the same reason it must not assume a header size.
pub const OFF_BODY_COLD_SLOT_STRIDE: usize = 168;

/// Bytes of the **frame-bearing header**: the regional header plus
/// `frame_generation`, `joint_count`, `joint_slot_stride`, `joint_slots_offset`,
/// `body_slots_offset`, `body_cold_slots_offset` and `body_cold_slot_stride`.
///
/// A field at an offset `>=` the arena's own `header_size` does not exist and
/// must not be touched. Because the body-slot base belongs to this header, an
/// arena that publishes it states where its body slots start instead of leaving
/// the host to infer it; an arena that stops at [`REGION_HEADER_BYTES`] carries
/// neither the frame words nor the base.
///
/// 176 is a whole number of 8-byte words: the last word ends at 172 and the
/// record is padded to keep the first body slot 8-byte aligned.
pub const FRAME_HEADER_BYTES: usize = 176;

/// Bytes per joint record (the joint slot stride of every arena that publishes
/// joints).
///
/// ```text
/// Offset  Size   Field
/// 0       8      generation (u64) — even = stable, odd = writing
/// 8       8      handle (u64, the payload crate's impulse-joint handle)
/// 16      4      kind (u32, see the payload crate's joint-kind table)
/// 20      4      flags (u32: bit0 = enabled, bit1 = valid)
/// 24      8      body1 (u64, the payload crate's body handle, 0 = none)
/// 32      8      body2 (u64)
/// 40      24     anchor1 (3 × f64, body1-local)
/// 64      24     anchor2 (3 × f64, body2-local)
/// 88      24     impulse (3 × f64)
/// 112     4      dof_count (u32)
/// 116     12     reserved (zero)
/// ```
pub const JOINT_SLOT_BYTES: usize = 128;

/// Joint-record offset of the seqlock generation (`u64`).
pub const OFF_JOINT_GENERATION: usize = 0;
/// Joint-record offset of the impulse-joint handle (`u64`).
pub const OFF_JOINT_HANDLE: usize = 8;
/// Joint-record offset of the joint kind (`u32`).
pub const OFF_JOINT_KIND: usize = 16;
/// Joint-record offset of the flags word (`u32`).
pub const OFF_JOINT_FLAGS: usize = 20;
/// Joint-record offset of `body1` (`u64`).
pub const OFF_JOINT_BODY1: usize = 24;
/// Joint-record offset of `body2` (`u64`).
pub const OFF_JOINT_BODY2: usize = 32;
/// Joint-record offset of `anchor1` (3 × `f64`).
pub const OFF_JOINT_ANCHOR1: usize = 40;
/// Joint-record offset of `anchor2` (3 × `f64`).
pub const OFF_JOINT_ANCHOR2: usize = 64;
/// Joint-record offset of `impulse` (3 × `f64`).
pub const OFF_JOINT_IMPULSE: usize = 88;
/// Joint-record offset of `dof_count` (`u32`).
pub const OFF_JOINT_DOF_COUNT: usize = 112;
/// Joint-record offset of the reserved tail (12 bytes, always zero).
pub const OFF_JOINT_RESERVED: usize = 116;

/// Joint-record `flags` bit 0: the joint is enabled.
pub const JOINT_FLAG_ENABLED: u32 = 1 << 0;
/// Joint-record `flags` bit 1: the record holds a published joint. A cleared
/// slot has generation 0 instead, so a host can use either as "empty".
pub const JOINT_FLAG_VALID: u32 = 1 << 1;
/// Joint-record `flags` bit 2: the payload in this record differs from the
/// payload the **previous** published frame carried.
///
/// The joint-record twin of [`BODY_SLOT_FLAG_CHANGED`], computed exactly the
/// same way: the writer reads the record's current payload back (one arena, one
/// region, one writer, so those bytes *are* the previous frame's), compares it
/// with the payload it is about to write, and publishes the answer in the same
/// seqlock window. The bit lives in the flags word the record already had — bit0
/// is "enabled" and bit1 is "valid" — so version 7 added **no field and no
/// byte**: the record stays 128 bytes and the reserved tail stays zero.
pub const JOINT_FLAG_CHANGED: u32 = 1 << 2;

/// Bytes per body hot slot in the rigid-body flavour (arena version 6).
///
/// ```text
/// Offset  Size   Field
///  0      8      generation (u64) — even = stable, odd = writing, 0 = empty
///  8      8      pos_x (f64)
/// 16      8      pos_y (f64)
/// 24      8      pos_z (f64)
/// 32      8      linvel_x (f64)
/// 40      8      linvel_y (f64)
/// 48      8      linvel_z (f64)
/// 56      8      angvel_x (f64)
/// 64      8      angvel_y (f64)
/// 72      8      angvel_z (f64)
/// 80      4      body_type (u32)
/// 84      4      sleeping (u32)
/// 88      8      user_data (u64)
/// 96      32     quat x, y, z, w (4 × f64)
/// 128     4      flags (u32: bit0 = [`BODY_SLOT_FLAG_CHANGED`], bits 1..31
///                reserved and published as zero)
/// 132     12     reserved (published as zero)
/// ```
///
/// Version 6 **appended** the flags word and its reserved tail to the 128-byte
/// record version 5 published, so every field a host already reads keeps its
/// offset. The flags word is where a body says "the payload I carry differs from
/// the one the previous published frame carried", which is what lets a host skip
/// re-uploading a body that did not move.
pub const BODY_SLOT_BYTES: usize = 144;

/// Body-slot offset of the `flags` word (`u32`).
pub const BODY_SLOT_FLAGS_OFFSET: usize = 128;

/// Body-slot `flags` bit 0: the payload in this slot differs from the payload
/// the **previous** published frame carried.
///
/// The writer computes it by reading the slot's current payload bytes — which
/// *are* the previous frame's, because one arena holds one region and one writer
/// owns it — comparing them with the payload it is about to write, and publishing
/// the answer in the same seqlock window as that payload. So a reader must treat
/// the bit as "differs from the frame published before the one I am reading",
/// **not** as "the body changed at all" and not as "the body moved": a body whose
/// pose is unchanged but whose `user_data` or sleeping word changed also sets it,
/// and a body that moved and moved back to the same bits clears it.
pub const BODY_SLOT_FLAG_CHANGED: u32 = 1 << 0;

/// Bytes per body cold record (the cold-record stride of every arena that
/// publishes the body cold region).
///
/// The cold region carries the per-body fields a per-frame loop almost never
/// needs, one record per body slot, so the hot body slot stays a single record:
///
/// ```text
/// Offset  Size   Field
/// 0       8      generation (u64) — even = stable, odd = writing, 0 = empty
/// 8       8      handle (u64, the payload crate's body handle)
/// 16      8      mass (f64)
/// 24      8      inv_mass (f64)
/// 32      8      linear_damping (f64)
/// 40      8      angular_damping (f64)
/// 48      8      gravity_scale (f64)
/// 56      4      locked_axes (u32, the payload crate's own bit numbering)
/// 60      4      flags (u32: bit0 = ccd_enabled, bit1 = enabled,
///                bit2 = [`BODY_COLD_FLAG_CHANGED`])
/// ```
///
/// It is guarded by the same seqlock as every other slot in this arena: the
/// generation goes odd before the payload and even after it, and a cleared
/// record has generation 0.
pub const BODY_COLD_SLOT_BYTES: usize = 64;

/// Body-cold-record offset of the seqlock generation (`u64`).
pub const OFF_BODY_COLD_GENERATION: usize = 0;
/// Body-cold-record offset of the payload's body handle (`u64`).
pub const OFF_BODY_COLD_HANDLE: usize = 8;
/// Body-cold-record offset of `mass` (`f64`).
pub const OFF_BODY_COLD_MASS: usize = 16;
/// Body-cold-record offset of `inv_mass` (`f64`).
pub const OFF_BODY_COLD_INV_MASS: usize = 24;
/// Body-cold-record offset of `linear_damping` (`f64`).
pub const OFF_BODY_COLD_LINEAR_DAMPING: usize = 32;
/// Body-cold-record offset of `angular_damping` (`f64`).
pub const OFF_BODY_COLD_ANGULAR_DAMPING: usize = 40;
/// Body-cold-record offset of `gravity_scale` (`f64`).
pub const OFF_BODY_COLD_GRAVITY_SCALE: usize = 48;
/// Body-cold-record offset of the locked-axes bits (`u32`).
pub const OFF_BODY_COLD_LOCKED_AXES: usize = 56;
/// Body-cold-record offset of the flags word (`u32`).
pub const OFF_BODY_COLD_FLAGS: usize = 60;

/// Body-cold-record `flags` bit 0: continuous collision detection is on.
pub const BODY_COLD_FLAG_CCD_ENABLED: u32 = 1 << 0;
/// Body-cold-record `flags` bit 1: the body is enabled (not disabled by the
/// application).
pub const BODY_COLD_FLAG_ENABLED: u32 = 1 << 1;
/// Body-cold-record `flags` bit 2: the record's payload differs from the payload
/// the **previous** published frame carried — the cold-record twin of
/// [`BODY_SLOT_FLAG_CHANGED`], computed the same way against the cold record's
/// current bytes.
///
/// The bit lives in the existing flags word, so the cold record needs no new
/// field and no new bytes. The comparison deliberately excludes the flags word
/// itself, which is why flipping `ccd_enabled` or `enabled` alone does **not**
/// set it: the bit answers "did the measurable payload change", and the two flag
/// bits are published beside it for a host to compare itself.
pub const BODY_COLD_FLAG_CHANGED: u32 = 1 << 2;

/// Bytes per collider slot in the rigid-body flavour (arena version 7).
///
/// ```text
/// Offset  Size   Field
///  0      8      generation (u64) — even = stable, odd = writing, 0 = empty
///  8      4      parent_body_index (u32, arena index; u32::MAX = no parent)
/// 12      4      reserved (published as zero)
/// 16      24     pos x, y, z (3 × f64)
/// 40      8      friction (f64)
/// 48      8      restitution (f64)
/// 56      8      density (f64)
/// 64      4      sensor (u32)
/// 68      4      active_events (u32, the payload's own bit set)
/// 72      4      collision_groups memberships (u32)
/// 76      4      collision_groups filter (u32)
/// 80      4      flags (u32: bit0 = [`COLLIDER_SLOT_FLAG_CHANGED`], bits 1..31
///                reserved and published as zero)
/// 84      12     reserved (published as zero)
/// ```
///
/// Version 7 **appended** the flags word and its reserved tail to the 80-byte
/// record version 6 published, so every field a host already reads keeps its
/// offset. The flags word is where a collider says "the payload I carry differs
/// from the one the previous published frame carried", which is what lets a host
/// skip re-uploading a collider that did not move.
pub const COLLIDER_SLOT_BYTES: usize = 96;

/// Collider-slot offset of the `flags` word (`u32`).
pub const COLLIDER_SLOT_FLAGS_OFFSET: usize = 80;

/// Collider-slot `flags` bit 0: the payload in this slot differs from the payload
/// the **previous** published frame carried.
///
/// This is the collider-side twin of [`BODY_SLOT_FLAG_CHANGED`] and shares its
/// one definition: *differs from the frame published immediately before the one
/// you are reading* — never "changed at all", never "moved". A collider whose
/// position is unchanged but whose friction or collision-group word changed sets
/// it, and one that moved and moved back to the same bits clears it.
pub const COLLIDER_SLOT_FLAG_CHANGED: u32 = 1 << 0;

/// Bytes per event record (the event-slot stride of every arena that publishes
/// an event ring).
///
/// ```text
/// Offset  Size   Field
///  0      4      kind (u32: 0 = collision started, 1 = collision stopped,
///                2 = contact force)
///  4      4      collider1 (u32, arena index)
///  8      4      collider2 (u32, arena index)
/// 12      4      flags (u32: bit0 = sensor, bit1 = removed)
/// 16      8      force_x (f64; the collision writer publishes zero here)
/// 24      8      force_y (f64)
/// 32      8      force_z (f64)
/// 40      8      total_force_mag (f64)
/// 48      8      max_force_x (f64)
/// 56      8      max_force_y (f64)
/// ```
///
/// The collision writer publishes the four header words and zeroes the six force
/// words; the contact-force writer publishes the header words and the six force
/// values. Both fill the record through its last byte, so an event slot stride
/// below this width would make one event's write run into the next slot.
pub const EVENT_SLOT_BYTES: usize = 64;

/// Event-record offset of the event kind (`u32`).
pub const OFF_EVENT_KIND: usize = 0;
/// Event-record offset of the first collider's arena index (`u32`).
pub const OFF_EVENT_COLLIDER1: usize = 4;
/// Event-record offset of the second collider's arena index (`u32`).
pub const OFF_EVENT_COLLIDER2: usize = 8;
/// Event-record offset of the flags word (`u32`).
pub const OFF_EVENT_FLAGS: usize = 12;
/// Event-record offset of the first force word (`f64`).
pub const OFF_EVENT_FORCE0: usize = 16;

const _: () = {
    // The event record: the four header words, then the six force words the
    // collision writer zeroes and the contact-force writer publishes. The last
    // force word ends exactly at `EVENT_SLOT_BYTES`, which is why a shorter
    // event slot stride cannot hold one record.
    assert!(OFF_EVENT_KIND == 0);
    assert!(OFF_EVENT_COLLIDER1 == 4 && OFF_EVENT_COLLIDER2 == 8 && OFF_EVENT_FLAGS == 12);
    assert!(OFF_EVENT_FORCE0 == 16);
    assert!(OFF_EVENT_FORCE0 + 6 * 8 == EVENT_SLOT_BYTES);
    assert!(EVENT_SLOT_BYTES.is_multiple_of(8));
};

const _: () = {
    // The collider record: the flags word is the appended tail of the payload,
    // and the reserved bytes after it are exactly what is left of the record.
    assert!(COLLIDER_SLOT_FLAGS_OFFSET == 80);
    assert!(COLLIDER_SLOT_FLAGS_OFFSET + 4 <= COLLIDER_SLOT_BYTES);
    assert!(COLLIDER_SLOT_BYTES - COLLIDER_SLOT_FLAGS_OFFSET == 16);
    assert!(COLLIDER_SLOT_BYTES.is_multiple_of(8));
    assert!(COLLIDER_SLOT_FLAG_CHANGED == 1);
    // The joint's changed bit shares the word with "enabled" and "valid", so it
    // has to be a bit of its own: an overlap would make "the record changed"
    // indistinguishable from "the joint is enabled".
    assert!(JOINT_FLAG_CHANGED & (JOINT_FLAG_ENABLED | JOINT_FLAG_VALID) == 0);
};

const _: () = {
    // The hot body slot: the flags word is the appended tail of the payload, and
    // the reserved bytes after it are exactly what is left of the record. A field
    // that moved has to move the stride too.
    assert!(BODY_SLOT_FLAGS_OFFSET == 128);
    assert!(BODY_SLOT_FLAGS_OFFSET + 4 <= BODY_SLOT_BYTES);
    assert!(BODY_SLOT_BYTES - BODY_SLOT_FLAGS_OFFSET == 16);
    assert!(BODY_SLOT_BYTES.is_multiple_of(8));
    // The flags word follows the 128-byte payload version 5 published, and the
    // changed bit is the only bit the writer may set.
    assert!(BODY_SLOT_FLAG_CHANGED == 1);
};

const _: () = {
    // One record, one stride: the table above and `BODY_COLD_SLOT_BYTES` are the
    // same wire format, so a field that moved has to move the stride too.
    assert!(OFF_BODY_COLD_GENERATION == 0);
    assert!(OFF_BODY_COLD_HANDLE == 8);
    assert!(OFF_BODY_COLD_MASS == 16);
    assert!(OFF_BODY_COLD_INV_MASS == 24);
    assert!(OFF_BODY_COLD_LINEAR_DAMPING == 32);
    assert!(OFF_BODY_COLD_ANGULAR_DAMPING == 40);
    assert!(OFF_BODY_COLD_GRAVITY_SCALE == 48);
    assert!(OFF_BODY_COLD_LOCKED_AXES == 56);
    assert!(OFF_BODY_COLD_FLAGS == 60);
    assert!(OFF_BODY_COLD_FLAGS + 4 == BODY_COLD_SLOT_BYTES);
    assert!(BODY_COLD_SLOT_BYTES.is_multiple_of(8));
    // The changed bit shares the word with the two body flags, so it has to be a
    // bit of its own: an overlap would make "the record changed" indistinguish-
    // able from "ccd is on".
    assert!(BODY_COLD_FLAG_CHANGED & (BODY_COLD_FLAG_CCD_ENABLED | BODY_COLD_FLAG_ENABLED) == 0);
};

const _: () = {
    // One record, one stride: the table above and `JOINT_SLOT_BYTES` are the
    // same wire format, and the reserved tail is exactly what is left.
    assert!(OFF_JOINT_RESERVED + 12 == JOINT_SLOT_BYTES);
    assert!(OFF_JOINT_DOF_COUNT + 4 == OFF_JOINT_RESERVED);
    assert!(OFF_JOINT_IMPULSE + 24 == OFF_JOINT_DOF_COUNT);
    assert!(OFF_JOINT_ANCHOR2 + 24 == OFF_JOINT_IMPULSE);
    assert!(OFF_JOINT_HANDLE == 8 && OFF_JOINT_FLAGS == 20 && OFF_JOINT_BODY1 == 24);
    // The frame-bearing fields live past the regional header, inside the
    // frame-bearing header, and `mps-core`'s published size must be able to hold
    // them.
    assert!(OFF_FRAME_GENERATION == REGION_HEADER_BYTES);
    assert!(OFF_JOINT_SLOTS + 8 == OFF_BODY_SLOTS);
    assert!(OFF_BODY_SLOTS + 8 == OFF_BODY_COLD_SLOTS);
    assert!(OFF_BODY_COLD_SLOTS + 8 == OFF_BODY_COLD_SLOT_STRIDE);
    // The cold words end before the header record does: the record is padded to
    // a whole 8-byte word so the first body slot stays aligned.
    assert!(OFF_BODY_COLD_SLOT_STRIDE + 4 <= FRAME_HEADER_BYTES);
    assert!(FRAME_HEADER_BYTES == 176);
    assert!(FRAME_HEADER_BYTES.is_multiple_of(8));
};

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
            // The frame-bearing words exist only when the published header is
            // wide enough to hold them. An arena whose `header_size` stops at
            // the regional header must not have these offsets written at all:
            // they are the first payload bytes there.
            if spec.has_frame_generation() {
                (self.at(OFF_FRAME_GENERATION) as *mut u64).write_unaligned(0);
                (self.at(OFF_JOINT_COUNT) as *mut u32).write_unaligned(0);
                (self.at(OFF_JOINT_SLOT_STRIDE) as *mut u32)
                    .write_unaligned(spec.joint_slot_stride);
                (self.at(OFF_JOINT_SLOTS) as *mut u64)
                    .write_unaligned(self.joint_slots_offset as u64);
                // The body-slot base, published once and never rewritten: a host
                // reads it instead of deriving it from a header size.
                (self.at(OFF_BODY_SLOTS) as *mut u64)
                    .write_unaligned(self.body_slots_offset as u64);
                // The body cold region: its base and the record stride it is cut
                // on. Both are 0 for an arena that publishes no cold region, and
                // the region is laid out last, so publishing it moved no offset a
                // host already reads.
                (self.at(OFF_BODY_COLD_SLOTS) as *mut u64)
                    .write_unaligned(self.body_cold_slots_offset as u64);
                (self.at(OFF_BODY_COLD_SLOT_STRIDE) as *mut u32)
                    .write_unaligned(spec.body_cold_slot_stride);
            }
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

    /// Write a header word as an atomic `u64`.
    ///
    /// `Release`, the counterpart of [`Self::header_u64`]'s `Acquire`: the words
    /// stored this way (`frame_generation` above all) are the ones a host polls
    /// to decide whether what it just read is a whole frame.
    pub fn set_header_u64(&self, offset: usize, value: u64) {
        debug_assert_eq!(offset % std::mem::align_of::<AtomicU64>(), 0);
        unsafe { (&*(self.at(offset) as *const AtomicU64)).store(value, Ordering::Release) }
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
    // Frame, joint, body-slot-base and body-cold words (absent below
    // `FRAME_HEADER_BYTES`)
    // -----------------------------------------------------------------------

    /// Whether this arena's header is wide enough to carry `frame_generation`,
    /// `joint_count`, `joint_slot_stride`, `joint_slots_offset`,
    /// `body_slots_offset`, `body_cold_slots_offset` and
    /// `body_cold_slot_stride`.
    ///
    /// Every accessor below is inert when this is false: the words at those
    /// offsets are the first payload byte of a smaller-header arena, so storing
    /// into them would overwrite a body slot.
    pub fn has_frame_header(&self) -> bool {
        self.spec.has_frame_generation()
    }

    /// `joint_count`: the number of joints the last flush published.
    ///
    /// 0 for an arena that has no frame-bearing header or no joint region — both
    /// mean "there are no joint records to read", so the count and the region
    /// offset agree.
    pub fn joint_count(&self) -> u32 {
        if !self.has_frame_header() {
            return 0;
        }
        self.header_u32(OFF_JOINT_COUNT)
    }

    /// Publish the number of joints the caller just flushed.
    ///
    /// Captured in [`Arena::finish_joint_flush`], which also reclaims the slots
    /// a previous, longer flush filled.
    pub fn set_joint_count(&self, count: u32) {
        if !self.has_frame_header() {
            return;
        }
        self.set_header_u32(OFF_JOINT_COUNT, count);
    }

    /// `joint_slot_stride`: bytes per joint record (0 = no joint region).
    pub fn joint_slot_stride(&self) -> u32 {
        if !self.has_frame_header() {
            return 0;
        }
        self.header_u32(OFF_JOINT_SLOT_STRIDE)
    }

    /// `joint_slots_offset`: byte offset of the joint region from the arena base
    /// (0 = the arena has no joint region).
    ///
    /// Read the region from here rather than recomputing it: it is laid out
    /// last, after the event ring, so every older region keeps its offset.
    pub fn joint_slots(&self) -> u64 {
        if !self.has_frame_header() {
            return 0;
        }
        self.header_u64(OFF_JOINT_SLOTS)
    }

    /// `body_slots_offset`: byte offset of the first body slot from the arena
    /// base.
    ///
    /// The base is written once by [`Arena::new`], before any host can see the
    /// header, and never rewritten, so no special ordering is involved in
    /// reading it: this is the same `Acquire` load as every other header word.
    ///
    /// 0 for an arena whose header stops below [`FRAME_HEADER_BYTES`] (such as
    /// `mps-cosmos`, 128 bytes): the word does not exist there — the bytes at
    /// [`OFF_BODY_SLOTS`] are a body slot — so it is never read as a base and a
    /// host of such an arena keeps the legacy rule (the body slots start right
    /// after its own header).
    pub fn body_slots(&self) -> u64 {
        if !self.has_frame_header() {
            return 0;
        }
        self.header_u64(OFF_BODY_SLOTS)
    }

    /// `body_cold_slots_offset`: byte offset of the body cold region from the
    /// arena base (0 = the arena has no cold region).
    ///
    /// The cold region is laid out **last** — after the event ring and after the
    /// joint region — so it is the one region a payload can start publishing
    /// without moving anything a host already reads. A host reaches a body's cold
    /// record as `body_cold_slots() + index * body_cold_slot_stride()` and reads
    /// it under the same seqlock rule as a hot slot; that second lookup is why the
    /// per-frame loop never has to touch these bytes.
    ///
    /// 0 for an arena whose header stops below [`FRAME_HEADER_BYTES`] (such as
    /// `mps-cosmos`, 128 bytes): the word does not exist there — the bytes at
    /// [`OFF_BODY_COLD_SLOTS`] are payload — so it is never read as a base.
    pub fn body_cold_slots(&self) -> u64 {
        if !self.has_frame_header() {
            return 0;
        }
        self.header_u64(OFF_BODY_COLD_SLOTS)
    }

    /// `body_cold_slot_stride`: bytes per body cold record (0 = no cold region).
    ///
    /// Read this instead of assuming [`BODY_COLD_SLOT_BYTES`]: the record is a
    /// wire format of its own, and a host that hard-codes its width reads the next
    /// body's record as a field of this one when it grows.
    pub fn body_cold_slot_stride(&self) -> u32 {
        if !self.has_frame_header() {
            return 0;
        }
        self.header_u32(OFF_BODY_COLD_SLOT_STRIDE)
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
