#ifndef MPS_UNSAFE_H
#define MPS_UNSAFE_H

#pragma once

/* Generated with cbindgen:0.29.4 */

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

/**
 * Version of the symbols published behind [`mps_unsafe_mode_descriptor_v1`].
 *
 * Independent of [`abi::ABI_VERSION`] (the `mps_unsafe_*` metadata contract):
 * that one numbers the C entries a mapped-arena host calls, this one numbers the
 * access-mode handshake described by `mps-mode-abi`.
 */
#define MODE_CONTRACT_VERSION 1

/**
 * Version of this metadata contract (the symbol set and the out-parameter
 * shapes).
 *
 * Distinct from the *command* protocol version
 * ([`layout::PROTOCOL_VERSION`]): this one changes when the entries below
 * change, that one when the command ring changes. A host that reads a
 * different number than it was built against is talking to a stale library and
 * should refuse it rather than guess.
 */
#define ABI_VERSION 1

/**
 * The call succeeded.
 */
#define ERR_OK 0

/**
 * A required out-pointer was null.
 */
#define ERR_NULL_POINTER 1

/**
 * An argument is outside the domain this build accepts (here: an unknown body
 * slot flavour id).
 */
#define ERR_INVALID_ARGUMENT 2

/**
 * A lookup named something that does not exist.
 */
#define ERR_NOT_FOUND 3

/**
 * A capacity was exceeded.
 */
#define ERR_CAPACITY 4

/**
 * A feature or protocol version this build does not speak.
 */
#define ERR_UNSUPPORTED 5

/**
 * A panic was caught at the boundary and turned into a status.
 */
#define ERR_INTERNAL 6

/**
 * Header offset of the arena magic (`u64`) — identifies the flavour.
 */
#define HEADER_MAGIC_OFFSET 0

/**
 * Width of the magic word (`u64`).
 */
#define HEADER_MAGIC_WIDTH 8

/**
 * Header offset of the layout version (`u32`).
 */
#define HEADER_VERSION_OFFSET 8

/**
 * Width of the layout version (`u32`).
 */
#define HEADER_VERSION_WIDTH 4

/**
 * Header offset of `flags`: bits 0..16 are the arena's own flags, bits 16..32
 * carry the command-protocol version the host declares.
 */
#define HEADER_FLAGS_OFFSET 12

/**
 * Width of the `flags` word (`u32`).
 */
#define HEADER_FLAGS_WIDTH 4

/**
 * Header offset of `max_bodies` (`u32`).
 */
#define HEADER_MAX_BODIES_OFFSET 16

/**
 * Header offset of `max_colliders` (`u32`).
 */
#define HEADER_MAX_COLLIDERS_OFFSET 20

/**
 * Header offset of `max_events` (`u32`).
 */
#define HEADER_MAX_EVENTS_OFFSET 24

/**
 * Header offset of `max_commands` (`u32`).
 */
#define HEADER_MAX_COMMANDS_OFFSET 28

/**
 * Width of a capacity word (`u32`).
 */
#define HEADER_CAPACITY_WIDTH 4

/**
 * Header offset of `body_count` (`u32`, bodies the last flush wrote).
 */
#define HEADER_BODY_COUNT_OFFSET 32

/**
 * Header offset of `collider_count` (`u32`).
 */
#define HEADER_COLLIDER_COUNT_OFFSET 36

/**
 * Header offset of `event_count` (`u32`, events pending in the event ring).
 */
#define HEADER_EVENT_COUNT_OFFSET 40

/**
 * Header offset of `cmd_write` (`u32`): the command-ring write index, which
 * doubles as the pending-command count. A host bumps it after writing a slot
 * with a release-ordered store; the engine resets it to 0 after draining.
 */
#define HEADER_CMD_WRITE_OFFSET 44

/**
 * Width of a counter word (`body_count`, `cmd_write`, ...).
 */
#define HEADER_COUNTER_WIDTH 4

/**
 * Header offset of `body_slot_stride` (`u32`).
 */
#define HEADER_BODY_SLOT_STRIDE_OFFSET 48

/**
 * Header offset of `collider_slot_stride` (`u32`).
 */
#define HEADER_COLLIDER_SLOT_STRIDE_OFFSET 52

/**
 * Header offset of `cmd_slot_stride` (`u32`).
 */
#define HEADER_CMD_SLOT_STRIDE_OFFSET 56

/**
 * Header offset of `event_slot_stride` (`u32`).
 */
#define HEADER_EVENT_SLOT_STRIDE_OFFSET 60

/**
 * Width of a stride word (`u32`).
 */
#define HEADER_STRIDE_WIDTH 4

/**
 * Header offset of `body_handle_map_offset` (`u64`; 0 = the arena has none).
 */
#define HEADER_BODY_HANDLE_MAP_OFFSET 64

/**
 * Width of a region-offset word (`u64`).
 */
#define HEADER_REGION_OFFSET_WIDTH 8

/**
 * Header offset of `force_report_offset` (`u64`; 0 = absent).
 */
#define HEADER_FORCE_REPORT_OFFSET 72

/**
 * Header offset of `integration_params_offset` (`u64`; 0 = absent).
 */
#define HEADER_INTEGRATION_PARAMS_OFFSET 80

/**
 * Header offset of `force_summary_offset` (`u64`; 0 = absent).
 */
#define HEADER_FORCE_SUMMARY_OFFSET 88

/**
 * Header offset of `cmd_ring_offset` (`u64`).
 */
#define HEADER_CMD_RING_OFFSET 96

/**
 * Header offset of `event_ring_offset` (`u64`; 0 = the arena has none).
 */
#define HEADER_EVENT_RING_OFFSET 104

/**
 * Header offset of `collider_slots_offset` (`u64`; 0 = the arena has none).
 */
#define HEADER_COLLIDER_SLOTS_OFFSET 112

/**
 * Header offset of `force_law_count` (`u32`).
 */
#define HEADER_FORCE_LAW_COUNT_OFFSET 120

/**
 * Header offset of `cmd_rejected` (`u32`): cumulative commands the drain threw
 * away, written by the engine and read by the host.
 */
#define HEADER_CMD_REJECTED_OFFSET 124

/**
 * Header offset of `frame_generation` (`u64`): odd while a frame is being
 * published, even when it is closed. Only an arena that publishes the
 * frame-bearing header has this word (see [`FRAME_HEADER_BYTES`]); the same
 * offset is the first body slot of an arena that stops at
 * [`HEADER_BYTES`].
 */
#define HEADER_FRAME_GENERATION_OFFSET 128

/**
 * Header offset of `joint_count` (`u32`): joint records the last flush wrote.
 */
#define HEADER_JOINT_COUNT_OFFSET 136

/**
 * Header offset of `joint_slot_stride` (`u32`): bytes per joint record.
 */
#define HEADER_JOINT_SLOT_STRIDE_OFFSET 140

/**
 * Header offset of `joint_slots` (`u64`; 0 = the arena has no joint region).
 */
#define HEADER_JOINT_SLOTS_OFFSET 144

/**
 * Header offset of `body_slots` (`u64`): the byte offset of the first body slot
 * from the arena base.
 *
 * A host reads the body-slot base here instead of deriving it from a header
 * size it remembers. That derivation is exactly what broke when the
 * rigid-body header grew from 128 to 160 bytes (and again to 176): the base
 * moved, the host kept its literal, and every slot was read 32 bytes off with no
 * error anywhere.
 *
 * Only an arena that publishes the frame-bearing header has this word; a legacy
 * 128-byte-header arena ([`HEADER_BYTES`]) publishes none, and its body slots
 * start right after its header.
 */
#define HEADER_BODY_SLOTS_OFFSET 152

/**
 * Header offset of `body_cold_slots` (`u64`): the byte offset of the body cold
 * region from the arena base (0 = the arena has no cold region).
 *
 * The cold region is laid out **last** (after the joint region), one record per
 * body slot, and holds the per-body fields a per-frame loop almost never reads.
 * A host reaches body `i`'s cold record as
 * `body_cold_slots + i * body_cold_slot_stride`.
 */
#define HEADER_BODY_COLD_SLOTS_OFFSET 160

/**
 * Header offset of `body_cold_slot_stride` (`u32`): bytes per body cold record.
 *
 * Read it instead of assuming [`CORE_BODY_COLD_STRIDE`]: the cold record is a
 * wire format of its own, and a host that hard-codes its width reads the next
 * body's record as a field of this one when it grows.
 */
#define HEADER_BODY_COLD_SLOT_STRIDE_OFFSET 168

/**
 * Bytes of the **regional** header: every word a host needs to find the rings
 * and the rejected-command counter, and the header size of the narrower shipped
 * flavour (`mps-cosmos`).
 *
 * This is only the *legacy* body-slot base: an arena that publishes the
 * frame-bearing header states its base at [`HEADER_BODY_SLOTS_OFFSET`] instead,
 * because "the slots start at the header size" stopped being derivable once the
 * two shipped headers stopped being the same width.
 */
#define HEADER_BYTES 128

/**
 * Bytes of the **frame-bearing** header: the regional header plus
 * `frame_generation`, `joint_count`, `joint_slot_stride`, `joint_slots`,
 * `body_slots` — the published body-slot base — and the two body-cold words
 * (`body_cold_slots`, `body_cold_slot_stride`).
 *
 * A word at an offset `>=` the arena's own header size does not exist, so a
 * host that mapped a 128-byte-header arena must not read past
 * [`HEADER_BYTES`]. An arena that publishes this header publishes its
 * body-slot base too, and that base is this number.
 */
#define FRAME_HEADER_BYTES 176

/**
 * Bytes of header before the first body slot in the rigid-body flavour
 * (`mps-core`, arena version 5): the 176-byte frame-bearing header, which is the
 * same number the header publishes at [`HEADER_BODY_SLOTS_OFFSET`].
 */
#define CORE_HEADER_BYTES 176

/**
 * Command-protocol version a host must speak (protocol v3).
 */
#define PROTOCOL_VERSION 3

/**
 * Bit offset of the host's protocol declaration inside the header `flags` word.
 */
#define PROTOCOL_SHIFT 16

/**
 * The word a host ORs into header `flags` before its first command.
 *
 * The drain rejects the whole batch when this declaration is missing or names
 * another version, so it is not an optimisation: it is the handshake.
 */
#define FLAGS_HANDSHAKE (PROTOCOL_VERSION << PROTOCOL_SHIFT)

/**
 * Mask of the arena's own flag bits inside `flags` (bits 0..16).
 */
#define FLAGS_ARENA_BITS 65535

/**
 * Mask of the host's protocol declaration inside `flags` (bits 16..32).
 */
#define FLAGS_PROTOCOL_BITS 4294901760

/**
 * `flags` bit set when the arena spans more than one host mapping.
 *
 * A host that sees this must map every segment through the `segment_*`
 * accessors instead of mapping `address()` + `size()` as one buffer. Both
 * shipped flavours use bit 0 (the bit is an `ArenaSpec` field, so it is
 * per-arena, and `mps-test` pins the two against each other).
 */
#define SEGMENTED_FLAG 1

/**
 * Byte offset of `cmd_type` (`u32`) inside a command slot.
 */
#define COMMAND_TYPE_OFFSET 0

/**
 * Byte offset of `body_index` (`u32`) inside a command slot. This is an arena
 * index, not a handle.
 */
#define COMMAND_BODY_OFFSET 4

/**
 * Byte offset of `a0`, the first `f64` argument, inside a command slot.
 */
#define COMMAND_ARG_BASE 8

/**
 * Distance between two consecutive `f64` arguments.
 */
#define COMMAND_ARG_STRIDE 8

/**
 * Number of `f64` arguments one command slot carries.
 */
#define COMMAND_ARG_COUNT 7

/**
 * Stride of one command slot in bytes (64 for protocol v3).
 *
 * The same arithmetic `mps-arena` asserts (`arg base + arg count * arg stride`)
 * rather than a second copy of the number it produces.
 */
#define COMMAND_SLOT_STRIDE (COMMAND_ARG_BASE + (COMMAND_ARG_COUNT * COMMAND_ARG_STRIDE))

/**
 * Wire number of `AddForce` (arguments: `a0..a2` force at the centre of mass).
 */
#define COMMAND_ADD_FORCE 0

/**
 * Highest command number this build understands.
 */
#define COMMAND_TYPE_MAX 15

/**
 * Fixed logical block size of one physical segment (1 GiB).
 *
 * A host mapping indexes with an `int`, so one mapping can never exceed
 * `i32::MAX` bytes; a larger arena is one logical address space split over
 * several allocations of at most this many bytes each. Written as the decimal
 * value (not `1024 * 1024 * 1024`) so the C macro needs no integer-width
 * reasoning.
 */
#define SEGMENT_BYTES 1073741824

/**
 * Hard cap on how many segments one arena may be split into (1024 x 1 GiB).
 */
#define MAX_SEGMENTS 1024

/**
 * Smallest segment size the planner accepts.
 *
 * Below one page a segment cannot hold a single access unit, so a plan asking
 * for it is refused rather than producing an empty mapping.
 */
#define MIN_SEGMENT_BYTES 4096

/**
 * A body slot field the flavour does not publish.
 *
 * `u32::MAX` matches the sentinel the arena crates already use for "no such
 * index" (`SegmentDescriptor::body_base`, `SECTOR_EDGE_EXP_NONE`), so a host
 * can test for it without a second convention.
 */
#define BODY_SLOT_NO_FIELD UINT32_MAX

/**
 * Body-slot flavour id of `mps-core` (a rigid-body world).
 */
#define FLAVOUR_CORE 0

/**
 * Body-slot flavour id of `mps-cosmos` (the space simulator).
 */
#define FLAVOUR_COSMOS 1

/**
 * Body-slot `flags` bit 0: the payload in the slot differs from the payload the
 * **previous** published frame carried.
 *
 * The writer computes it by comparing the bytes the slot already holds (which
 * *are* the previous frame's payload — one arena, one region, one writer) with
 * the payload it is about to publish, then releasing both under the same
 * seqlock window. A host must therefore read it as "differs from the frame
 * published before the one I am reading": not "changed at all", and not "the
 * body moved". A host that skips the re-upload of an unchanged body is using it
 * as intended.
 */
#define BODY_SLOT_FLAG_CHANGED 1

/**
 * Bytes of `mps-core`'s body-slot tail: `body_type(4) + sleeping(4) +
 * user_data(8) + quat(32) + flags(4) + reserved(12)`.
 *
 * Derived from the published numbers, not restated: the tail starts at
 * [`CORE_BODY_SLOT`]'s `extra` (80) and runs to its `stride` (144), so the
 * number is `144 - 80 = 64` — it grew from 48 by exactly the 4-byte flags word
 * plus its 12 reserved bytes.
 */
#define CORE_BODY_SLOT_TAIL_BYTES 64

/**
 * Bytes of `mps-cosmos`'s body-slot tail: the sector index (48) + its
 * `edge_exp` (4) + the domain `edge_exp` (4) + alignment (8) + the domain index
 * (96).
 */
#define COSMOS_BODY_SLOT_TAIL_BYTES 160

/**
 * Bytes per body cold record (`mps-core`, arena version 5).
 */
#define CORE_BODY_COLD_STRIDE 64

/**
 * Body-cold-record offset of the seqlock generation (`u64`).
 */
#define CORE_BODY_COLD_GENERATION_OFFSET 0

/**
 * Body-cold-record offset of the payload's body handle (`u64`).
 */
#define CORE_BODY_COLD_HANDLE_OFFSET 8

/**
 * Body-cold-record offset of `mass` (`f64`).
 */
#define CORE_BODY_COLD_MASS_OFFSET 16

/**
 * Body-cold-record offset of `inv_mass` (`f64`).
 */
#define CORE_BODY_COLD_INV_MASS_OFFSET 24

/**
 * Body-cold-record offset of `linear_damping` (`f64`).
 */
#define CORE_BODY_COLD_LINEAR_DAMPING_OFFSET 32

/**
 * Body-cold-record offset of `angular_damping` (`f64`).
 */
#define CORE_BODY_COLD_ANGULAR_DAMPING_OFFSET 40

/**
 * Body-cold-record offset of `gravity_scale` (`f64`).
 */
#define CORE_BODY_COLD_GRAVITY_SCALE_OFFSET 48

/**
 * Body-cold-record offset of the locked-axes bits (`u32`).
 */
#define CORE_BODY_COLD_LOCKED_AXES_OFFSET 56

/**
 * Body-cold-record offset of the flags word (`u32`).
 */
#define CORE_BODY_COLD_FLAGS_OFFSET 60

/**
 * Body-cold-record `flags` bit 0: continuous collision detection is on.
 */
#define BODY_COLD_FLAG_CCD_ENABLED 1

/**
 * Body-cold-record `flags` bit 1: the body is enabled.
 */
#define BODY_COLD_FLAG_ENABLED 2

/**
 * Body-cold-record `flags` bit 2: the record's payload differs from the payload
 * the **previous** published frame carried.
 *
 * The cold-record twin of [`BODY_SLOT_FLAG_CHANGED`], computed the same way
 * against the cold record's own bytes, published in the existing flags word —
 * so the cold record needed no new field and no new bytes. Because the
 * comparison excludes the flags word itself, flipping `ccd_enabled` or
 * `enabled` alone does not set it; the two body-flag bits sit beside it for a
 * host to compare itself.
 */
#define BODY_COLD_FLAG_CHANGED 4

/**
 * Bytes per collider slot in the rigid-body flavour (arena version 7).
 *
 * The 80-byte record every earlier version published, plus the appended
 * `flags` word at [`COLLIDER_FLAGS_OFFSET`] and twelve reserved bytes that are
 * always zero. Both were appended, so no collider field a host already reads
 * moved. Read the stride out of the header (`collider_slot_stride`, offset 52)
 * instead of using this number: it is what today's record is, not what an
 * arbitrary arena publishes.
 */
#define COLLIDER_STRIDE_CORE 96

/**
 * Collider-slot offset of the `flags` word (`u32`).
 */
#define COLLIDER_FLAGS_OFFSET 80

/**
 * Collider-slot `flags` bit 0: the payload in this slot differs from the payload
 * the **previous** published frame carried.
 *
 * The collider-side twin of [`BODY_SLOT_FLAG_CHANGED`], and the same definition
 * as [`BODY_COLD_FLAG_CHANGED`] and [`JOINT_FLAG_CHANGED`]: *differs from the
 * frame published immediately before the one you are reading* — never "changed
 * at all", never "moved". A collider whose position is unchanged but whose
 * friction or collision-group word changed sets it; one that moved and moved
 * back to the same bits clears it.
 */
#define COLLIDER_FLAG_CHANGED 1

/**
 * Bytes per joint record (the stride the rigid-body arena publishes at header
 * offset 140).
 */
#define JOINT_SLOT_STRIDE 128

/**
 * Joint-record offset of the `flags` word (`u32`).
 */
#define JOINT_FLAGS_OFFSET 20

/**
 * Joint-record `flags` bit 0: the joint is enabled.
 */
#define JOINT_FLAG_ENABLED 1

/**
 * Joint-record `flags` bit 1: the record holds a published joint. A cleared
 * slot has generation 0 instead, so a host can use either as "empty".
 */
#define JOINT_FLAG_VALID 2

/**
 * Joint-record `flags` bit 2: the payload in this record differs from the
 * payload the **previous** published frame carried.
 *
 * The joint-record twin of [`BODY_SLOT_FLAG_CHANGED`], computed exactly the same
 * way against the record's own bytes. It lives in the flags word the record
 * already had (bit0 is enabled, bit1 valid), so no field and no byte was added:
 * the record stays [`JOINT_SLOT_STRIDE`] bytes and the reserved tail stays zero.
 */
#define JOINT_FLAG_CHANGED 4

/**
 * The offsets and stride of one arena flavour's body slot.
 *
 * Every field is a byte offset inside the slot except [`Self::stride`], which
 * is the distance between two slots. All fields are `u32` (never `usize`) so
 * the struct has one layout in every host language and a C host can read it
 * through a pointer without a translation step.
 */
typedef struct BodySlotLayout {
  /**
   * Distance between two consecutive slots, in bytes.
   */
  uint32_t stride;
  /**
   * Offset of the seqlock generation counter (`u64`): even = stable,
   * odd = a writer is inside the slot, 0 = the slot is empty.
   */
  uint32_t generation;
  /**
   * Offset of `pos_x` (`f64`); `pos_y` and `pos_z` follow at +8 and +16.
   */
  uint32_t pose_x;
  /**
   * Offset of the pose quaternion (`f64` x 4) as `x, y, z, w`, or
   * [`BODY_SLOT_NO_FIELD`] when the flavour publishes no rotation at all.
   *
   * `mps-core` publishes one at +96 (arena version 5, appended after
   * `user_data`): a host reads a body's orientation straight out of the hot
   * slot instead of asking the engine for it. `mps-cosmos` still does not —
   * its tail is the coordinate index — so the field holds
   * [`BODY_SLOT_NO_FIELD`] there, and a host that reads it gets "no such
   * field" instead of a plausible offset pointing at the sector block.
   */
  uint32_t quat;
  /**
   * Offset of `vel_x` (`f64`); `vel_y` and `vel_z` follow at +8 and +16.
   */
  uint32_t linvel;
  /**
   * Offset of `angvel_x` (`f64`); the other two components follow at +8/+16.
   */
  uint32_t angvel;
  /**
   * Offset of the flavour's own tail, i.e. everything after the eight words
   * every flavour shares. The tail always runs to the end of the slot, so
   * [`Self::tail_bytes`] is `stride - extra`.
   */
  uint32_t extra;
  /**
   * Offset of the slot's `flags` word (`u32`), or [`BODY_SLOT_NO_FIELD`] when
   * the flavour publishes none.
   *
   * `mps-core` publishes one at +128 (arena version 6, appended after the
   * rotation): bit0 is [`BODY_SLOT_FLAG_CHANGED`], "the payload in this slot
   * differs from the payload the previous published frame carried", and bits
   * 1..31 are zero. The twelve bytes behind it are reserved and always zero.
   * `mps-cosmos` has no flags word, so the field holds
   * [`BODY_SLOT_NO_FIELD`] there rather than an offset pointing into its
   * coordinate index.
   */
  uint32_t flags;
} BodySlotLayout;

#ifdef __cplusplus
extern "C" {
#endif // __cplusplus

/**
 * Report the version of this metadata contract.
 *
 * The first symbol a host should call: a mismatched [`ABI_VERSION`] means the
 * rest of the symbol set cannot be trusted, so a host refuses the library
 * instead of probing it.
 */
uint32_t mps_unsafe_abi_version(void);

/**
 * Report the word a host must OR into the header `flags` field (offset
 * [`layout::HEADER_FLAGS_OFFSET`]) before it writes its first command.
 *
 * The value is `PROTOCOL_VERSION << PROTOCOL_SHIFT`, i.e. the command-protocol
 * declaration in bits 16..32; the arena's own flag bits (0..16) are untouched
 * by the OR. The engine's drain rejects the whole batch when the declaration is
 * missing or names another version, so this is a handshake and not a hint.
 *
 * Call it once, after mapping and before the first `cmd_write` bump; repeating
 * it is harmless (the OR is idempotent).
 */
uint32_t mps_unsafe_flags_handshake(void);

/**
 * Fill a [`BodySlotLayout`] for a body-slot flavour id.
 *
 * `flavour` is [`layout::FLAVOUR_CORE`] (0, a rigid-body arena) or
 * [`layout::FLAVOUR_COSMOS`] (1, the space simulator). Any other value is
 * refused with [`ERR_INVALID_ARGUMENT`] rather than defaulted: guessing a slot
 * layout would make a host read the wrong words with no diagnostic.
 *
 * A host learns which flavour it mapped from the header `magic` word
 * ([`layout::HEADER_MAGIC_OFFSET`]), not from this call.
 *
 * # Safety
 *
 * `out` must be null or point to a writable [`BodySlotLayout`] valid for the
 * duration of the call. A null `out` is reported as [`ERR_NULL_POINTER`]: the
 * entry has exactly one answer, so a caller asking for nothing is a bug.
 */
uint32_t mps_unsafe_body_slot_layout(uint32_t flavour, struct BodySlotLayout *out);

/**
 * Report the geometry of one command slot (command protocol v3).
 *
 * All six values come from [`crate::layout`]; each out-pointer may be null, and
 * the values a host passes null for are simply not written:
 *
 * - `out_type` — byte offset of `cmd_type` (`u32`);
 * - `out_body` — byte offset of `body_index` (`u32`, an arena index);
 * - `out_arg_base` — byte offset of `a0`, the first `f64` argument;
 * - `out_arg_stride` — distance between two consecutive arguments;
 * - `out_arg_count` — number of `f64` arguments in the slot;
 * - `out_slot_stride` — distance between two slots.
 *
 * The slot a host writes is at
 * `cmd_ring_offset + index * slot_stride`, where `cmd_ring_offset` is read from
 * the header ([`layout::HEADER_CMD_RING_OFFSET`]) and `index` is the value the
 * host is about to publish as `cmd_write`.
 *
 * # Safety
 *
 * Every `out` pointer must be null or point to a writable `u32` valid for the
 * duration of the call.
 */
uint32_t mps_unsafe_command_slot_geometry(uint32_t *out_type,
                                          uint32_t *out_body,
                                          uint32_t *out_arg_base,
                                          uint32_t *out_arg_stride,
                                          uint32_t *out_arg_count,
                                          uint32_t *out_slot_stride);

/**
 * Report how an arena is cut into host mappings.
 *
 * - `out_segment_bytes` — the fixed logical size of one segment (`u64`);
 * - `out_max_segments` — the hard cap on how many segments an arena may span;
 * - `out_segmented_flag` — the header `flags` bit
 *   ([`layout::HEADER_FLAGS_OFFSET`]) that says the arena needs more than one
 *   mapping, i.e. that the host must map every segment instead of mapping
 *   `address()` + `size()` as one buffer.
 *
 * Each out-pointer may be null and is then skipped.
 *
 * # Safety
 *
 * Every `out` pointer must be null or point to a writable value of the type it
 * names (`u64`, `u32`, `u32`) valid for the duration of the call.
 */
uint32_t mps_unsafe_segment_geometry(uint64_t *out_segment_bytes,
                                     uint32_t *out_max_segments,
                                     uint32_t *out_segmented_flag);

#ifdef __cplusplus
}  // extern "C"
#endif  // __cplusplus

#endif  /* MPS_UNSAFE_H */
