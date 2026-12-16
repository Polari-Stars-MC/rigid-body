#ifndef COSMOS_H
#define COSMOS_H

#pragma once

/* Generated with cbindgen:0.29.4 */

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

/**
 * Magic number identifying a valid cosmos arena: "COSMAREN".
 */
#define MPS_COSMOS_ARENA_MAGIC 4850186914974811470

/**
 * Current cosmos arena layout version — increment on any layout change.
 *
 * In the header cbindgen `[export] rename` exports it as **`COSMOS_ARENA_VERSION`**: it
 * no longer clashes with the same-named macro in mps-core's `rigid_body.h` (that side was renamed to `MPS_ARENA_VERSION`), so
 * a host can include both headers without triggering a macro redefinition. The Rust-side constant name stays
 * `ARENA_VERSION` as it was (existing users such as mps-test are unaffected).
 *
 * v4 unified the command ring with mps-core's command protocol v3: the command
 * slot widened from 40 to 64 bytes and `body_index` moved from offset 8 to 4,
 * so a command written by the same host code means the same thing in either
 * arena.
 *
 * v5 added the two words `mps-core` has published since arena version 4: a
 * cross-slot **frame generation** and a per-body **changed bit**. Both fit
 * inside the sizes v4 published — the 128-byte header and the 256-byte body
 * slot — so this version moves no offset a host already reads:
 *
 * - `frame_generation` (`u64`) sits at header offset 112
 *   ([`OFF_FRAME_GENERATION`]), the word the shared regional header reserves for
 *   this flavour's collider-slot base: cosmos has no collider side at all, so
 *   the word is dead here and reusing it keeps the header 128 bytes,
 * - the body slot's `flags` word (`u32`) sits at slot offset 152
 *   ([`OFF_BODY_FLAGS`]), the first word of the alignment padding v3 left
 *   between the domain `edge_exp` and the domain index: bit 0 is
 *   [`MPS_COSMOS_BODY_SLOT_FLAG_CHANGED`], "the payload in this slot differs
 *   from the one the previous published frame carried".
 */
#define COSMOS_ARENA_VERSION 5

/**
 * Body slot stride (must match Java side exactly).
 *
 * v2 appended the **sector block index** at the tail: 48 bytes (3 × 16 bytes of big-endian two's complement) +
 * `edge_exp` (`u32`) + alignment padding. 96 -> 160.
 *
 * v3 added the **domain index** on top: 96 bytes (3 × 32 bytes of big-endian two's complement) + `edge_exp`.
 * 160 → 256.
 *
 * ```text
 *   0..8     handle (u64)
 *   8..80    pos3 / vel3 / angvel3(9 × f64)
 *  80..84    body_type (u32)
 *  84..88    sleeping (u32)
 *  88..96    user_data (u64)
 *  96..112   sector index x (i128, 16 bytes of big-endian two's complement)
 * 112..128   sector index y
 * 128..144   sector index z
 * 144..148   sector edge_exp (u32); u32::MAX = the body is in no sector block
 * 148..152   domain edge_exp (u32); u32::MAX = the body is in no domain
 * 152..160   reserved (alignment)
 * 160..192   domain index x (BigInt, 256 bits, 32 bytes of big-endian two's complement)
 * 192..224   domain index y
 * 224..256   domain index z
 * ```
 *
 * v5 uses the first word of the alignment padding v3 left between the domain
 * `edge_exp` and the domain index: `152..156` carries the body's `flags` word
 * and `156..160` stays reserved (published as zero on every flush), so the
 * record keeps its 256 bytes and every field above keeps its offset. The flags
 * word is where a body says "the payload I carry differs from the one the
 * previous published frame carried", which is what lets a host skip the upload
 * of a body it already holds.
 *
 * Both index levels use **big-endian two's complement**: Java's `new BigInteger(bytes)` reads it directly, so the host needs no
 * custom decoding at all.
 *
 * # Why the domain index is 96 bytes instead of variable length
 *
 * A domain index is a `BigInt` (unbounded), but an arena slot has to be fixed length. The trade-off and its argument are in
 * [`crate::domain`]: 256 bits cover `±2^335 m`, 74 orders of magnitude more than the observable universe;
 * a wider index is already rejected at frame-build time ([`crate::frames::FrameError::DomainIndexOutOfRange`]),
 * so by this point it can always be encoded.
 *
 * # Why the "containing block" is recorded and not just "the containing frame"
 *
 * Sectors and domains are both **blocks**: every entity in one piece of space shares the same lattice index. When the host
 * loads and unloads by block and does per-block LOD, what it needs is exactly "which block does this body belong to". A body may live in a
 * planet frame (far deeper than a sector), so what is recorded here is the **nearest** ancestor of that level, not its own frame.
 *
 */
#define MPS_COSMOS_BODY_SLOT_STRIDE 256

/**
 * Command slot stride — command protocol v3: 64 bytes, the same field offsets
 * as mps-core's command ring (`cmd_type@0`, `body_index@4`, `a0..a6@8..64`).
 */
#define MPS_COSMOS_CMD_SLOT_STRIDE 64

/**
 * Byte offset of the `cmd_type` field inside a command slot.
 */
#define MPS_COSMOS_CMD_OFF_TYPE 0

/**
 * Byte offset of the `body_index` field inside a command slot.
 */
#define MPS_COSMOS_CMD_OFF_BODY 4

/**
 * Byte offset of `a0`, the first `f64` argument, inside a command slot.
 */
#define MPS_COSMOS_CMD_OFF_ARG0 8

/**
 * Distance between two consecutive `f64` arguments inside a command slot.
 */
#define MPS_COSMOS_CMD_ARG_STRIDE 8

/**
 * Number of `f64` arguments a command slot carries.
 */
#define MPS_COSMOS_CMD_ARG_COUNT 7

/**
 * Command-protocol version this build speaks (shared with mps-core).
 *
 * The host declares the version it speaks in header `flags`, shifted left by
 * [`MPS_COSMOS_CMD_HOST_PROTOCOL_SHIFT`]; the drain rejects every command with
 * `ERR_UNSUPPORTED` when the declaration is missing or differs.
 */
#define MPS_COSMOS_CMD_PROTOCOL_VERSION 3

/**
 * Bit offset of the host's protocol declaration inside the header `flags` field.
 */
#define MPS_COSMOS_CMD_HOST_PROTOCOL_SHIFT 16

/**
 * Header size in bytes.
 *
 * Still 128: version 5's frame generation lives in a word the regional header
 * already reserves (offset 112, see [`OFF_FRAME_GENERATION`]) and the changed
 * bit lives in the body slot's existing padding, so neither the header nor the
 * slot grew. The host-side `mps-unsafe` library publishes this number for the
 * cosmos flavour, and a host that has not been rebuilt would mis-map every slot
 * if it moved.
 */
#define MPS_COSMOS_HEADER_SIZE 128

/**
 * Upper bounds for arena capacities — defense against absurd FFI requests.
 */
#define MPS_COSMOS_MAX_ARENA_BODIES 100000000

#define MPS_COSMOS_MAX_ARENA_COMMANDS 100000000

/**
 * Fixed logical block size of one arena segment (1 GiB).
 *
 * One host mapping indexes with an `int`, so it can never exceed `i32::MAX`
 * bytes.  A larger arena is split into segments of at most this size.
 */
#define MPS_COSMOS_ARENA_SEGMENT_BYTES ((1024 * 1024) * 1024)

/**
 * Hard cap on how many segments an arena may be split into (1024 x 1 GiB).
 */
#define MPS_COSMOS_ARENA_MAX_SEGMENTS 1024

/**
 * Header `flags` bit 0: the arena spans more than one mapping, so the host must
 * use the `cosmos_world_get_shared_arena_segment_*` accessors instead of
 * mapping `address()` + `size()` as one buffer.
 */
#define MPS_COSMOS_ARENA_FLAG_SEGMENTED 1

/**
 * Hard cap on the total arena allocation, summed over every segment
 * (1024 segments x 1 GiB = 1 TiB).
 *
 * Segmentation removed the old fixed 256 MiB ceiling: the real limit is now the
 * segment count times the segment size, and beyond that the allocator itself.
 */
#define MPS_COSMOS_MAX_ARENA_TOTAL_BYTES (((1024 * 1024) * 1024) * 1024)

#define OFF_BODY_COUNT 32

#define OFF_CMD_WRITE 44

#define OFF_BODY_SLOT_BASE MPS_COSMOS_HEADER_SIZE

/**
 * Header offset (u64) storing the command-ring base offset (dynamic: depends on
 * max_bodies).  Read this at map time instead of recomputing the layout.
 */
#define OFF_CMD_RING 96

/**
 * Header offset of `flags`: bits 0..16 are the arena's own flags, bits 16..32
 * carry the command-protocol version declared by the host.
 */
#define OFF_FLAGS 12

/**
 * Header offset of the cumulative rejected-command counter (u32, written by
 * Rust, read by the host).
 */
#define OFF_CMD_REJECTED 124

/**
 * Header offset of `frame_generation` (`u64`): the cross-slot frame counter.
 *
 * **Odd while a writer is inside a frame, even when the arena is stable.** That
 * is the contract `mps-core` publishes at its own offset 128 (one bump to odd
 * before the first slot write, one bump to even after the last), and this arena
 * keeps the same discipline so a host validates a read the same way in either
 * flavour:
 *
 * ```text
 * before = generation();   // must be even
 * read every slot you need;
 * after  = generation();   // must equal `before`
 * ```
 *
 * A mismatch (or an odd `before`) means a frame was published in the middle of
 * the read, so the slots may come from two different steps and the host re-reads.
 * The per-slot seqlock only guarantees one slot at a time; this word is what
 * makes a whole frame coherent, and it is the first thing a host reads.
 *
 * The word is the shared regional header's **collider-slot base**
 * (`mps_arena::header::OFF_COLLIDER_SLOTS`). Cosmos has no collider side at all —
 * [`ArenaSpec::collider_side`] is false, `max_colliders` and
 * `collider_slot_stride` are both 0 — so that word is dead in this flavour and
 * nothing ever reads a collider base out of a cosmos arena. Reusing it is what
 * keeps the header at 128 bytes, which the host-side `mps-unsafe` library
 * publishes for this flavour; a new header word would move every slot base in a
 * host that was not rebuilt. The assertions at the bottom of the constants pin
 * that reasoning: the moment this arena grows a collider side, the build fails
 * instead of silently publishing a base where a generation lives.
 */
#define OFF_FRAME_GENERATION 112

/**
 * Body-slot offset of the sector-chunk index (48 bytes: 3 × 16 BE two's complement).
 */
#define OFF_BODY_SECTOR_INDEX 96

/**
 * Body-slot offset of `edge_exp` (`u32`); `u32::MAX` = not inside any sector chunk.
 */
#define OFF_BODY_SECTOR_EDGE_EXP 144

/**
 * Sentinel for [`OFF_BODY_SECTOR_EDGE_EXP`]: the body is not inside any sector chunk.
 */
#define SECTOR_EDGE_EXP_NONE UINT32_MAX

/**
 * Body-slot offset of the universe-domain index (96 bytes: 3 × 32 BE two's complement).
 */
#define OFF_BODY_DOMAIN_INDEX 160

/**
 * Body-slot offset of the domain `edge_exp` (`u32`); `u32::MAX` = no enclosing domain.
 */
#define OFF_BODY_DOMAIN_EDGE_EXP 148

/**
 * Sentinel for [`OFF_BODY_DOMAIN_EDGE_EXP`]: the body is not inside any universe domain.
 */
#define DOMAIN_EDGE_EXP_NONE UINT32_MAX

/**
 * Body-slot offset of the `flags` word (`u32`).
 *
 * The word sits in the alignment padding v3 left between the domain `edge_exp`
 * (148) and the domain index (160): `152..156` is `flags`, `156..160` stays
 * reserved and is published as zero on every flush. So version 5 added a field
 * to the 256-byte record **without moving any existing one** — a host that read
 * a v4 slot reads the same bytes at the same offsets, and the slot stride stays
 * [`MPS_COSMOS_BODY_SLOT_STRIDE`].
 *
 * A host reads it under the same seqlock loop as the payload (generation →
 * payload → generation), because the bit describes exactly the payload published
 * beside it.
 */
#define OFF_BODY_FLAGS 152

/**
 * Body-slot `flags` bit 0: the payload in this slot differs from the payload the
 * **previous** published frame carried.
 *
 * The cosmos twin of `mps-core`'s `BODY_SLOT_FLAG_CHANGED` — same bit number,
 * same meaning, and literally the same comparison: the writer builds the payload
 * it is about to publish, compares it with the bytes the slot already holds
 * (which *are* the previous published frame's, because one arena holds one
 * region and one writer owns it), and publishes the answer inside that payload's
 * seqlock window through `mps_arena::holes::publish_slot`.
 *
 * A reader must therefore treat it as "differs from the frame published
 * **immediately before** the one I am reading" — **never** as "the body changed
 * at all" and never as "the body moved":
 *
 * - it is recomputed from scratch on every flush, so a body that changed once
 *   and then stops reads 0 on the next frame,
 * - it compares every payload word, so a sector or domain block change (not just
 *   a pose change) sets it, and a payload that comes back to byte-for-byte the
 *   previous frame's value clears it,
 * - a slot that was never published carries generation 0 and a zero flags word,
 *   so it never claims a change.
 *
 * The prefix mirrors `MPS_COSMOS_ARENA_FLAG_SEGMENTED`: this is cosmos's own
 * macro name so a host can include both `cosmos.h` and `rigid_body.h`.
 */
#define MPS_COSMOS_BODY_SLOT_FLAG_CHANGED (1 << 0)

/**
 * Tolerance on `|‖q‖ − 1|` for a quaternion received over the command ring.
 *
 * The ring is untrusted cross-process input, so a quaternion that is not
 * already unit-length is rejected instead of normalised: normalising would
 * silently accept the protocol-v2 axis-angle form of command 8 (and turn it
 * into an unrelated orientation).
 */
#define QUAT_NORM_TOLERANCE 1e-3

/**
 * Highest command number this build understands.
 */
#define CommandType_MAX (uint32_t)ApplyImpulseAtPoint

/**
 * Hard cap on the candidate budget of one near-field query.
 *
 * The budget arrives from the C ABI as a `u32` and every candidate costs one full particle
 * derivation plus one offset subtraction, so an uncapped request is a request that never
 * returns: `0xFFFF_FFFF` candidates is ~4.3e9 derivations. 65536 draws is already a few
 * milliseconds, far above the few hundred any caller asks for, and it keeps the per-query
 * allocation (`HashSet` + result vector) bounded.
 */
#define MPS_COSMOS_MAX_NEAR_BUDGET 65536

/**
 * Archive file magic number (written little-endian as `MPSD`).
 */
#define DOMAIN_ARCHIVE_MAGIC 1146310733

/**
 * Archive format version. v2 added frame topology / level / name / sector metadata;
 * v4 switched the timestamp to `i64` microseconds; v5 appends an optional
 * **angular-velocity section** after the body records; v6 adds an optional
 * **exact anchor** to a frame record (see [`ArchivedFrame::anchor`]); v7 appends an
 * optional **body-class section** (see [`ArchivedBody::class`]).
 */
#define DOMAIN_ARCHIVE_VERSION 7

/**
 * Oldest version this decoder still reads.
 *
 * Migration policy is the same as [`crate::world_store::WORLD_ARCHIVE_MIN_VERSION`]:
 * **every new section is optional**, so old archives stay readable by a new
 * program, while an old program must reject a newer archive (it cannot invent
 * the missing section).
 *
 * The value is `4`, not `1`, because this repository has only ever written v4
 * domain archives (see the version matrix in the module docs). Fabricating a
 * v1–v3 layout would turn "unrecognised format" into "silently loads the wrong
 * world".
 */
#define DOMAIN_ARCHIVE_MIN_VERSION 4

#define ERR_OK 0

#define ERR_NULL_POINTER 1

#define ERR_INVALID_ARGUMENT 2

#define ERR_NOT_FOUND 3

#define ERR_CAPACITY 4

#define ERR_UNSUPPORTED 5

#define ERR_INTERNAL 6

/**
 * Version of the `cosmos.h` symbol surface.
 *
 * Consumers should compare this against the value they compiled against before
 * using any frame-level constant. History:
 *
 * - `1` / `2`: initial surface and the additive-only revision.
 * - `3`: **breaking** — a `CosmosLevel::Domain` level was inserted between the
 *   universe and the galaxy, so every `COSMOS_LEVEL_*` value shifted by one and
 *   `MPS_COSMOS_BODY_SLOT_STRIDE` in the shared arena changed from 160 to 256. A host that
 *   hard-codes level numbers or slot strides from the older headers must rebuild.
 * - `4`: additive only — `cosmos_body_set_angvel`,
 *   `cosmos_body_add_torque_impulse`, `cosmos_body_angvel_out`,
 *   `cosmos_abi_version` itself, plus a `caught_up` flag on the domain
 *   catch-up report. No existing symbol changed.
 * - `5`: additive symbols of the flight layer and body removal, and **one
 *   appended struct field**: `CosmosFlightConfig::tail_boom` (the anti-torque
 *   force's lever arm) landed at the end of the struct, so every earlier field
 *   offset is unchanged but a host compiled against a 4 header must rebuild
 *   before it passes a `CosmosFlightConfig`. `cosmos_world_set_atmosphere_model`
 *   / `cosmos_world_atmosphere_model` joined the same revision.
 * - `6`: additive only — the orbit-diagnostics exits (`cosmos_mean_motion`,
 *   `cosmos_mean_motion_ratio`, `cosmos_eccentricity_vector`,
 *   `cosmos_kozai_period`, the FFI exits of the pure functions in
 *   `orbit_diagnostics`) plus the `cosmos_roche_limit_for` wrapper of
 *   `CosmosWorld::roche_limit_for`. No existing symbol changed.
 * - `7`: additive only — the principal-inertia overrides
 *   (`cosmos_flight_set_principal_inertia`,
 *   `cosmos_flight_clear_principal_inertia`,
 *   `cosmos_flight_principal_inertia_out`), so a trim answer can be judged
 *   against the host's own inertia tensor instead of the thin-disc estimate.
 *   No existing symbol changed.
 * - `8`: additive only — the satellite constructor
 *   `cosmos_frame_add_satellite`, the C shape of `FrameGraph::add_satellite`.
 *   Two parameters are new to this ABI: the satellite's **name** as a UTF-8
 *   `name` / `name_len` byte pair (the same shape `cosmos_frame_set_name`
 *   already publishes) and the `uint64_t *out` that receives the new frame id,
 *   plus a 64-bit `parent` handle. The entry is a new symbol; every existing
 *   symbol, struct field and constant is unchanged, so a host compiled against
 *   a `7` header keeps loading without a rebuild.
 */
#define COSMOS_ABI_VERSION 8

/**
 * The world-level planet override's "infer it from the central body" code, the
 * value [`cosmos_world_atmosphere_model`] reports for a world that never set one.
 */
#define COSMOS_ATMOSPHERE_INFER -1

/**
 * [`cosmos_world_set_atmosphere_model`] code: the US Standard Atmosphere 1976.
 */
#define COSMOS_ATMOSPHERE_EARTH 0

/**
 * [`cosmos_world_set_atmosphere_model`] code: the Mars engineering profile.
 */
#define COSMOS_ATMOSPHERE_MARS 1

/**
 * [`cosmos_world_set_atmosphere_model`] code: the Titan engineering profile.
 */
#define COSMOS_ATMOSPHERE_TITAN 2

/**
 * [`cosmos_world_set_atmosphere_model`] code: the Jupiter engineering profile.
 */
#define COSMOS_ATMOSPHERE_JUPITER 3

/**
 * Result codes for frame-scope registration.
 *
 * Numbered separately from `ERR_*` (`0..6`, the generic ABI errors): this group answers "**can in-frame dynamics
 * be used at all**", and the host needs to tell an illegal argument apart from "this mode / frame does not support it".
 *
 * They all enter `cosmos.h` with the `COSMOS_FRAME_` prefix - generic names like `OK` / `UNKNOWN_FRAME` would pollute the
 * host preprocessor's namespace (unlike `ERR_*`, which is an existing C-ecosystem convention,
 * this group was added by this repository).
 */
#define COSMOS_FRAME_OK 0

/**
 * The frame does not exist (a handle from another graph / an out-of-range index).
 */
#define COSMOS_FRAME_UNKNOWN_FRAME 1001

/**
 * The frame carries an orientation but this crate cannot carry its dynamics (today this only happens when the frame graph is inconsistent).
 *
 *  onwards a rotating frame **can** carry
 * dynamics (the Coriolis / centrifugal terms are implemented); `1008` is the new "cannot do it".
 */
#define COSMOS_FRAME_ROTATING 1002

/**
 * The current integration mode does not support frame scopes (`RapierForce` / `*Kahan`).
 * Frame-scope assignment returns this stable code and leaves the body unassigned.
 */
#define COSMOS_FRAME_UNSUPPORTED_MODE 1003

/**
 * The coordinate contains `NaN`/`Inf` (including a non-finite frame angular velocity).
 */
#define COSMOS_FRAME_NON_FINITE 1004

/**
 * The rigid-body handle does not exist, or that body is not in a frame scope.
 */
#define COSMOS_FRAME_UNKNOWN_BODY 1005

/**
 * The two frames have different roots (no common coordinates).
 */
#define COSMOS_FRAME_DIFFERENT_ROOT 1006

/**
 * The frame chain depth exceeds `MAX_FRAME_DEPTH`.
 */
#define COSMOS_FRAME_DEPTH_EXCEEDED 1007

/**
 * An ancestor frame is also rotating: the fictitious forces of two nested rotations need hop-by-hop coordinate transforms, not implemented yet.
 *
 * The approximation (simply adding the angular velocities) is exactly right when coaxial and silently wrong otherwise, so it is rejected.
 * Frame-scope assignment returns this stable code and leaves the body's prior frame assignment unchanged.
 */
#define COSMOS_FRAME_NESTED_ROTATION 1008

/**
 * Levels in the wrong order: the child's `FrameLevel` is not strictly deeper than the parent's.
 *
 * Such a graph is numerically convertible, but it bypasses the common ancestor it should go through and pushes cross-scale conversion back to "subtracting
 * two `1e26` values". Rejected at graph-build time instead of being discovered after a trajectory has quietly drifted.
 */
#define COSMOS_FRAME_LEVEL_OUT_OF_ORDER 1009

/**
 * The sector lattice index exceeds 2^52: the origin is no longer exact.
 *
 * Space outside a sector should be carried directly by the galaxy frame instead of being forced into a sector.
 */
#define COSMOS_FRAME_SECTOR_OUT_OF_RANGE 1010

/**
 * The domain index exceeds the 256-bit encoding range.
 *
 * `BigInt` is unbounded, but arena slots / JNI `byte[]` / C buffers are a fixed 96 bytes. An over-wide index is
 * **rejected** rather than truncated - truncation would silently stack two very distant domains into one.
 */
#define COSMOS_FRAME_DOMAIN_OUT_OF_RANGE 1011

/**
 * IO error of the domain **file archive** (an illegal path, an unwritable directory, a missing or corrupt archive).
 *
 * Kept apart from the frame-graph errors: the file system is not the frame graph's business, and mixing it into the group above would make the host think
 * the "coordinate system is inconsistent" when the disk is simply full or the path misspelled.
 */
#define COSMOS_FRAME_ARCHIVE_IO 1012

/**
 * The archive path was rejected: it is not an **absolute** path, or not valid UTF-8.
 *
 * It gets its own code because it is **caller error** (unlike environmental problems such as a full disk or a missing file),
 * and the host should handle its own bugs separately from incidental environmental failures.
 */
#define COSMOS_FRAME_ARCHIVE_PATH 1013

/**
 * Failure codes of the **world-level snapshot**: an unrecognised integrator ordinal / celestial id / body type in the archive, or frame ids and handles
 * that do not match.
 *
 * One code of its own: these are not "the disk broke" but "the archive and this program's world model are not from the same source".
 * The host should tell the user to upgrade instead of retrying.
 *
 */
#define COSMOS_FRAME_WORLD_INCOMPATIBLE 1014

/**
 * `cosmos_world_save` refused to write: the world contains a source the archive
 * format cannot express (a host-constructed `CelestialBody` that is in neither
 * the solar-system table nor the stellar/exoplanet tables).
 *
 * A separate code because the save did **not** fail for an environmental reason:
 * nothing was written, and retrying will not help. The old behaviour encoded such
 * a source with an illegal kind byte `0xFF`, so the save returned success while
 * the file could never be read back — a failure that only surfaced on load, long
 * after the data it held was gone.
 */
#define COSMOS_FRAME_WORLD_UNREPRESENTABLE 1015

/**
 * The requested separation cannot be resolved at the scale the two frames share.
 *
 * `position_in_ancestor` stops at the nearest common ancestor, so a nearby pair under a
 * far ancestor loses every significant bit of its difference: at `1e21 m` one ulp is
 * `2.2e5 m`, so asking for a one-kilometre separation there has no representable answer.
 * The engine returns this instead of a plausible-looking number, because a wrong force is
 * worse than a refused query. Callers should move the points into a deeper common frame —
 * the sector lattice already does that internally for same-galaxy pairs.
 */
#define COSMOS_FRAME_PRECISION_EXHAUSTED 1016

/**
 * Standard level ordinals ( / ): universe 0 -> **domain 1** -> galaxy 2 ->
 * sector 3 -> barycenter 4 -> star 5 -> planet 6 -> satellite 7.
 *
 * `add_child` only validates that the child is strictly deeper.
 *
 * # The breaking change in v3
 *
 * Inserting the "domain" level shifted the old 1..6 all by +1 (galaxy 1 -> 2 ... satellite 6 -> 7). That is why
 * `mps-ffm::ABI_VERSION` went from 2 to 3 at the same time: a host that hard-coded the old level numbers must recompile.
 */
#define COSMOS_LEVEL_UNIVERSE 0

/**
 * Domain (BigInt lattice, ). See [`COSMOS_LEVEL_UNIVERSE`].
 */
#define COSMOS_LEVEL_DOMAIN 1

/**
 * See [`COSMOS_LEVEL_UNIVERSE`].
 */
#define COSMOS_LEVEL_GALAXY 2

/**
 * See [`COSMOS_LEVEL_UNIVERSE`].
 */
#define COSMOS_LEVEL_SECTOR 3

/**
 * Multi-star barycentre: the common centre of mass of several stars.
 */
#define COSMOS_LEVEL_BARYCENTER 4

/**
 * The **stellar system** anchor (level 5). Same ordinal as
 * [`COSMOS_LEVEL_STAR`], which is the historical name for this level.
 *
 * Level 5 models the system a star's coordinates hang from, not one star: an
 * individual star is an anchor point plus orbital elements *inside* the system, so
 * an S-type planet hangs here with its origin on that star and a P-type planet hangs
 * here with `origin_local ≈ 0`. Splitting "star" and "system" would need a ninth
 * level, and the chain is fixed at eight.
 *
 * The old constant is kept because it is a published `#define`; both are 5.
 */
#define COSMOS_LEVEL_STELLAR_SYSTEM 5

/**
 * See [`COSMOS_LEVEL_STELLAR_SYSTEM`] — the historical name of level 5.
 */
#define COSMOS_LEVEL_STAR 5

/**
 * See [`COSMOS_LEVEL_UNIVERSE`].
 */
#define COSMOS_LEVEL_PLANET 6

/**
 * See [`COSMOS_LEVEL_UNIVERSE`].
 */
#define COSMOS_LEVEL_SATELLITE 7

/**
 * The description is not usable: a non-positive `mu`, an inverted range, `count == 0` or an
 * eccentricity of 1 or more.
 */
#define COSMOS_SPEC_INVALID 1020

/**
 * The output buffer was smaller than the result; the first `capacity` entries were written
 * and `written` says how many fit.
 */
#define COSMOS_SPEC_TRUNCATED 1021

/**
 * The query frame is not the belt's parent frame: coordinates in different frames are not
 * the same kind of value, so this is an error rather than an empty list.
 */
#define COSMOS_SPEC_FOREIGN_FRAME 1022

/**
 * The v4 frame magic (`MPSDR04`): the last 4 slots of the scope section carry **sector block** metadata.
 *
 * Not accepting v4 would make **any real recording whose scene contains a block frame fail to replay at all** - the recording side picks
 * the version by content, not by what the caller would like.
 */
#define RECORDING_MAGIC_V4 5571044291959075889

/**
 * The v5 frame magic (`MPSDR05`): a **domain** section is appended at the end of the frame.
 *
 * Why the domain index gets its own section instead of being squeezed into the scope slots: the index is 96 bytes (3 × 32 bytes of two's complement),
 * while `SCOPE_SLOTS = 16` is an **ABI constant already published to hosts**, and changing it would force every host to recompile.
 * A separate section only makes recordings that contain domain frames longer.
 *
 * Why not pack with `f64::from_bits`: a negative index's two's complement starts with `0xFF`, and the bit pattern `0xFFF8...`
 * is **NaN**, and a Java `double` round trip may quieten it - the index would change silently and raise no error.
 * So the index is stored as 32-bit halves (each < `2^32`, exact in `f64`).
 */
#define RECORDING_MAGIC_V5 5571044291959076145

/**
 * Slots per entry in the v5 domain section (matches `DOMAIN_SLOTS` in `mps-core`).
 *
 * `[0] frame+1, [1] edge_exp+1, [2] has an index?, [3..27] 24 × 32-bit halves`.
 */
#define DOMAIN_SLOTS 27

/**
 * A celestial gravity source registered in the world.
 *
 * Hard cap: the zonal expansion has at most five terms J2..J6, so they fit on the stack, avoiding a `vec!` per body per source per substep.
 * Since P1.11 it is used in `CelestialSource::new` as the pre-filter buffer length.
 */
#define MAX_ZONAL 5

/**
 * Default near-field threshold factor: point summation runs for |d| ≤ 8·bounding_radius. 8 gives a monopole with ~1.5% error in r²,
 * which is enough for a typical thin-shell or flattened distribution to transition into the monopole.
 */
#define NEAR_FIELD_FACTOR 8.0

/**
 * Near-field Plummer softening ε² (in m²). The 1 m default matches the old hard-cutoff radius -
 * for r < ε the acceleration decays continuously (replacing the old "r<1 -> ZERO" jump), and for r ≥ ε the branch is
 * bit-identical to the original formula (honouring "the original method is unchanged").
 *
 * A host needing a different scale (asteroid vs giant planet) can override this constant or use
 * [`point_mass_acceleration_with_softening`] to pass it explicitly; the default MC scene
 * only needs [`point_mass_acceleration`].
 */
#define NEAR_FIELD_SOFTENING_SQ 1.0

/**
 * Maximum number of reflections
 */
#define MAX_BOUNCES 3

/**
 * Fraction of the energy kept per reflection
 */
#define REFLECT_ATTENUATION 0.8

/**
 * Minimum distance for a hit test (m)
 */
#define HIT_EPS 1.0e-6

/**
 * The astronomical unit (m). Kept so callers that sized ranges in AU still compile;
 * the default wave speed no longer uses it.
 */
#define AU 1.495978707e11

/**
 * Default wave speed (m/s): the vacuum speed of light, the same value the Doppler shift divides by.
 * Written as a literal rather than `mps_formula::constants::C` so cbindgen can emit the numeric
 * macro into `cosmos.h`; the two are the same number (see that constant).
 *
 * The previous default was `100 * AU` m/s (100 AU/s, about 5.0e13 m/s, far faster than light, so a
 * wavefront crossed interstellar distances in milliseconds). That disagreed with the Doppler formula,
 * which hard-codes vacuum `c`. Worlds that never call [`RadioWorld::set_wave_speed`] now propagate at
 * `c`; Java may still override the speed after the world is built. An invalid override falls back here.
 * Changing this constant changes the propagation delay of every world that never set a wave speed.
 */
#define WAVE_SPEED 299792458.0

/**
 * Background noise floor (W): the wavefront is destroyed once its strength drops below it.
 * Range = [`max_range`] = sqrt(energy / noise floor): 100 W omnidirectional is about 3.16e11 m (≈2.11 AU).
 * At [`WAVE_SPEED`] that flight takes about 1054 s; the old 100 AU/s default crossed it in about 21 ms.
 */
#define NOISE_FLOOR 1.0e-21

/**
 * Lower bound of the sensitivity floor (W)
 */
#define MIN_SENSITIVITY 1.0e-15

/**
 * **Upper bound on the edge-length exponent** (edge = 2^exp, exp <= 1023).
 *
 * 1023 is the largest f64 exponent: one more bit of 2^k turns into inf and every lattice operation becomes NaN.
 *
 * Previously this number was hard-coded in 8 places (sector.rs / domain.rs / edit.rs / ffi.rs /
 * frame_replay.rs), and changing any one of them gave two different answers to "which exponents are legal". Now
 * they are one and the same constant.
 */
#define MAX_EDGE_EXP 1023

/**
 * Bytes each index component occupies in FFI / JNI / the arena (16 bytes of big-endian two's complement).
 */
#define SECTOR_COMPONENT_BYTES 16

/**
 * Bytes in a complete index (3 components).
 */
#define SECTOR_INDEX_BYTES (3 * SECTOR_COMPONENT_BYTES)

/**
 * Number of decimal places a galaxy coordinate is stored with (metres).
 *
 * Fixed on purpose: a varying scale makes `1.0` and `1.000000` unequal and their
 * encodings different, which would break both comparison and hashing.
 */
#define GALAXY_SCALE 6

/**
 * Upper bound on the number of catch-up steps.
 *
 * A very long gap degenerates into large steps with lower accuracy: this path serves "catch up a few hours or days offline",
 * while genuine month- or year-spanning propagation should use an analytic model instead of grinding through every `dt`.
 *
 */
#define MAX_CATCH_UP_STEPS 4096

/**
 * Resolution of the timestamp: how many **microseconds** per second.
 *
 * The timestamp is an `i64` rather than an f64: at `t ≈ 1e12 s` (about 30 000 years) the ulp of f64 is already
 * `1.2e-4 s`, and further out not even milliseconds are representable - while the timestamp is **part of the archive**, and once it loses precision
 * "how far behind is this domain" can never be worked out. An integer tick has no such problem.
 *
 * Microseconds are the intersection of two constraints: `i64` microseconds span about ±292 000 years (enough on cosmic scales),
 * while nanoseconds span only ±292 years (a single galactic simulation can overflow that).
 *
 */
#define TIME_MICROS_PER_SEC 1000000

/**
 * World snapshot magic number (written little-endian as `MPSW`).
 */
#define WORLD_ARCHIVE_MAGIC 1465077837

/**
 * World snapshot format version.
 *
 * v6: `central_body` went from a bare solar-system id to a full identity (`CelestialIdentity`: kind + name),
 * symmetric with the celestial-source table encoding - when a host registers a nearby star as the central body, the old encoding could only write
 * `CELESTIAL_ID_UNKNOWN`, which is necessarily incompatible on read-back.
 *
 * v7: a frame record may carry an exact anchor ([`ArchivedFrame::anchor`]), and the tail gains an
 * optional declared-body-class section ([`ArchivedBody::class`]). Both are optional, so every v1..v6
 * archive still decodes; the reverse does not hold, because an old program cannot know either field.
 *
 * v8: the tail gains one section with the **environment configuration** the force laws consume:
 * the per-body [`PerturbationConfig`](crate::world::PerturbationConfig) of every body that has
 * one, the world's [`crate::perturbation::SpaceWeather`] and its
 * [`AtmosphereModel`](mps_formula::spaceflight::AtmosphereModel) override. All three used to be
 * dropped by a save, so a cold start silently flew a world without drag, radiation pressure,
 * solar wind, friction, eclipse attenuation, tides and the solar-activity density modulation -
 * the trajectory diverged from the first step and no number reported an error. A v1..v7 archive
 * decodes with all three unset and says so through [`WorldArchive::environment_config_lost`].
 *
 * v9: the tail gains two further sections with the **configuration** of the two runtime scenes the
 * world can own: the [`FlightConfig`] of every attached flight controller
 * ([`ArchivedFlightController`]), and the radio sub-world's enabled flag / wave speed /
 * transceiver table / reflector table ([`ArchivedRadio`]). Both used to be dropped by a save, so a
 * cold start silently turned a flying aircraft back into a falling rigid body and a radio scene
 * into a dead one - with no number reporting an error. The runtime half (pilot controls, step
 * counter, signals in flight, wavefront clock) is deliberately **not** stored. A v1..v8 archive
 * decodes with no controller and radio disabled, and says so through
 * [`WorldArchive::flight_controllers_lost`] / [`WorldArchive::radio_config_lost`].
 */
#define WORLD_ARCHIVE_VERSION 9

/**
 * Oldest version that can be read.
 *
 * Migration policy: **new fields are always optional**, so an old archive can be read by a new program (`from_v1` only fills in defaults).
 * The reverse does not hold - an old program must reject a new archive, because a missing field cannot be filled in.
 */
#define WORLD_ARCHIVE_MIN_VERSION 1

/**
 * Sentinel meaning "this celestial has no solar-system id" (`0`..=9 are all legal
 * ids, so `0` cannot be reused for "unknown").
 */
#define CELESTIAL_ID_UNKNOWN UINT8_MAX

/**
 * Copper's temperature coefficient of resistance, per kelvin.
 */
#define RareEarthMotor_COPPER_TEMP_COEFF 3.93e-3

/**
 * Command types understood by the cosmos arena command ring.
 *
 * The numbering is [`mps_arena::CommandType`]'s — the one shared definition
 * both `mps-core` and `mps-cosmos` re-export, so the two crates do not keep
 * one copy each any more. This enum is only a *declaration* of that table
 * for cbindgen, which cannot follow a re-export out of another crate; the
 * assertions at the end of this module pin every discriminant, the slot
 * stride and the field offsets to the shared values, and `mps-test`'s
 * `arena_protocol_parity` guard re-checks them at run time.
 */
enum CommandType
#if defined(__cplusplus) || __STDC_VERSION__ >= 202311L
  : uint32_t
#endif // defined(__cplusplus) || __STDC_VERSION__ >= 202311L
 {
  /**
   * `a0..a2` = force (N) at the centre of mass.
   */
  AddForce = 0,
  /**
   * `a0..a2` = torque (N·m).
   */
  AddTorque = 1,
  /**
   * `a0..a2` = linear velocity (m/s).
   */
  SetVelocity = 2,
  /**
   * `a0..a2` = position, `a3..a6` = unit quaternion `(x, y, z, w)`.  An
   * all-zero quaternion keeps the current rotation (the v2 behaviour).
   */
  SetPose = 3,
  /**
   * `a0..a2` = impulse (N·s) at the centre of mass.
   */
  ApplyImpulse = 4,
  /**
   * `a0..a2` = angular impulse (N·m·s).
   */
  ApplyTorqueImpulse = 5,
  /**
   * Wake the body.  No arguments.
   */
  WakeUp = 6,
  /**
   * Put the body to sleep.  No arguments.
   */
  Sleep = 7,
  /**
   * `a0..a3` = unit quaternion `(x, y, z, w)`.
   */
  SetRotation = 8,
  /**
   * `a0` = gravity scale.
   */
  SetGravityScale = 9,
  /**
   * `a0` = linear damping (>= 0).
   */
  SetLinearDamping = 10,
  /**
   * `a0` = angular damping (>= 0).
   */
  SetAngularDamping = 11,
  /**
   * `a0..a2` = force (N), `a3..a5` = world-space application point.
   */
  AddForceAtPoint = 12,
  /**
   * `a0..a2` = axis scaled by the angle (magnitude = rad); a zero-length
   * vector sets the identity rotation.
   */
  SetRotationAxisAngle = 13,
  /**
   * `a0..a2` = angular velocity (rad/s).
   */
  SetAngularVelocity = 14,
  /**
   * `a0..a2` = impulse (N·s), `a3..a5` = world-space application point.
   */
  ApplyImpulseAtPoint = 15,
};
#ifndef __cplusplus
#if __STDC_VERSION__ >= 202311L
typedef enum CommandType CommandType;
#else
typedef uint32_t CommandType;
#endif // __STDC_VERSION__ >= 202311L
#endif // __cplusplus

/**
 * The standard hierarchy: descend this chain one scale at a time.
 *
 * ```text
 * Universe -> Domain -> Galaxy -> Sector -> Barycenter -> Star -> Planet -> Satellite
 * ```
 *
 * # Why this enum exists
 *
 * A depth cap is just a number; it does not stop anyone from hanging a satellite frame directly under the universe root. Such a graph is
 * numerically legal (coordinates still convert), but it **loses the geometric meaning**: cross-scale conversion bypasses
 * the common ancestor it should go through, which brings the old "subtracting two `1e26` values" problem straight back. Levels make that mistake get rejected at
 * [`super::FrameGraph::add_child_leveled`] time instead of waiting until some trajectory has quietly
 * drifted off before anyone notices.
 *
 * Validation has exactly one rule: **the child level must be strictly deeper than the parent's**. Skipping levels is allowed (a planet hung directly under
 * a star), inverting them is not (a satellite as the parent of a planet). A few levels add a **parent rule** on top of the ordering, because "deeper" alone
 * does not give the level its meaning: a barycentre is an anchor inside a galaxy or sector, a sector block only exists inside a galaxy
 * ([`super::FrameGraph::add_sector`]), and a satellite only orbits a planet ([`super::FrameGraph::add_satellite`]). Those rules are enforced by the
 * constructors and reported by [`super::FrameGraph::validate_structure`].
 *
 * Multiple stars use [`FrameLevel::Barycenter`] as the anchor point: the common barycentre of two or more stars becomes one
 * reference point with each star frame beneath it. That way "is star A orbiting star B or the other way round" never has to be answered -
 * both are anchored to the same point.
 *
 * The meaning of each level is documented in its own file under [`hierarchy`].
 *
 */
enum FrameLevel
#if defined(__cplusplus) || __STDC_VERSION__ >= 202311L
  : uint8_t
#endif // defined(__cplusplus) || __STDC_VERSION__ >= 202311L
 {
  /**
   * Universe (the top of the inertial reference).
   */
  Universe = 0,
  /**
   * **Domain**: one block of the universe, identified by a BigInt lattice index.
   */
  Domain = 1,
  /**
   * Galaxy.
   */
  Galaxy = 2,
  /**
   * Sector (one block inside a galaxy).
   */
  Sector = 3,
  /**
   * **Multi-star barycentre**: the common centre of mass of several stars, with the star frames beneath it.
   */
  Barycenter = 4,
  /**
   * **Stellar system**: the anchor a star system's coordinates hang from.
   *
   * Its origin is meant to sit on the barycentre of the star(s) it contains, so
   * `origin_local` is ~0 and the f64 grid is spent on the planets, not on the
   * distance from the galaxy (see [`super::hierarchy::star`] for the scale and the
   * reason the diagnostic name stays `"star"`).
   *
   * An individual star is **not** a frame at this level: it is an anchor point plus
   * orbital elements inside the system. A planet orbiting one star (S-type) hangs from
   * this frame with its origin at that star; a planet orbiting the barycentre (P-type)
   * hangs from the same frame with `origin_local ≈ 0`. Two frame levels cannot express
   * "star" and "system" separately without adding a ninth level, and the chain is fixed.
   */
  StellarSystem = 5,
  /**
   * Planet.
   */
  Planet = 6,
  /**
   * Satellite.
   */
  Satellite = 7,
};
#ifndef __cplusplus
#if __STDC_VERSION__ >= 202311L
typedef enum FrameLevel FrameLevel;
#else
typedef uint8_t FrameLevel;
#endif // __STDC_VERSION__ >= 202311L
#endif // __cplusplus

/**
 * The **two-level block** a rigid body belongs to (sector + domain), written into the body slot in one go by
 * [`SharedArena::flush_all_bodies_with_chunks`].
 *
 * `sector` is a value (`i128` is cheap and `Copy`); `domain` is a reference (`DomainEntry` holds a
 * `BigInt`, which must not be copied per body per step). Both are "the nearest ancestor of that level", `None` = not inside any
 * block of that level.
 */
typedef struct ChunkRef ChunkRef;

/**
 * Opaque C ABI builder handle (the `CosmosRigidBodyBuilder *` in `cosmos.h`).
 *
 * cbindgen runs with `parse_deps = true` (including `mps-formula`) but only generates declarations for functions **defined
 * inside this crate**: previously the `extern "C"` signatures used rapier's
 * `RigidBodyBuilder` directly, so the header ended up with a bare `RigidBodyBuilder *` carrying no typedef at all and
 * `cosmos.h` could not compile on its own. This type follows mps-core's `RigidBodyBuilderHandle`
 * (no `repr` attribute plus a private `inner` field -> cbindgen emits only
 * `typedef struct CosmosRigidBodyBuilder CosmosRigidBodyBuilder;`).
 *
 * `#[repr(transparent)]` is deliberately not added (otherwise cbindgen looks through the single-field struct and emits the header's
 * typedef as an alias to an undefined `RigidBodyBuilder`, so `cosmos.h` again fails to
 * compile). The FFI layer exposes this wrapper through a separate, small,
 * never-freed handle shell whose address is the pointer handed to C/JNI; the
 * real wrapper allocation, including this `RigidBodyBuilder`, is released
 * normally by destroy or insertion. Both C and JNI creation go through the same
 * C constructor, so both paths allocate and register this exact wrapper type.
 */
typedef struct CosmosRigidBodyBuilder CosmosRigidBodyBuilder;

/**
 * The space physics world. Every public API manages the internal `RigidBodySet` and friends itself.
 *
 * `Clone` is hand-written (not derived) because `PhysicsPipeline` does not implement `Clone` - it is a
 * stateless working object (it rebuilds temporary structures inside every `step`), so cloning can simply restore it with `::new()`.
 * Use case: scene snapshots and rollback (undo in a simulator, parallel Monte Carlo worlds).
 * The cost is a deep copy of the whole body/collider set; very large scenes should consider `Arc`-sharing the read-only configuration.
 */
typedef struct CosmosWorld CosmosWorld;

/* Declared by both published headers (`rigid_body.h` and `cosmos.h`).
 * A host that links both libraries includes both headers in one
 * translation unit, where a second definition of this struct tag is a
 * redefinition error (C11 6.7.2.1, and C++ alike). Whichever header is
 * included first owns the definition, so the pair is order-independent
 * and each header is self-contained on its own. */
#ifndef MPS_VEC3_DEFINED
#define MPS_VEC3_DEFINED
typedef struct Vec3 {
  double x;
  double y;
  double z;
} Vec3;
#endif

/**
 * C ABI mirror of [`crate::domain_store::DomainRestoreReport`].
 *
 * Written by [`cosmos_domain_restore_out`] and
 * [`cosmos_domain_restore_catch_up_out`]; the older entry points keep their own
 * signatures (adding parameters would break every existing caller).
 *
 * `angular_velocity_lost` is the field those older entry points cannot express:
 * `1` means the archive was v4 or older, so every body in the domain was restored
 * with zero angular velocity. A host that ignores it sees a rotating system come
 * back frozen, with no numeric error anywhere.
 */
typedef struct CosmosDomainRestoreReport {
  /**
   * Timestamp stored in the archive (`i64` microseconds).
   */
  int64_t archive_micros;
  /**
   * World timestamp at restore time (`i64` microseconds).
   */
  int64_t world_micros;
  /**
   * `world_micros - archive_micros` (`> 0` = the domain was behind).
   */
  int64_t gap_micros;
  /**
   * Effective catch-up sub-step in seconds (`0` = no catch-up ran).
   */
  double sub_dt;
  /**
   * Catch-up steps actually run (`0` = none).
   */
  uint32_t catch_up_steps;
  /**
   * `1` = every attempted catch-up step advanced the world.
   */
  uint8_t caught_up;
  /**
   * `1` = the step count was clamped (the backlog was not consumed).
   */
  uint8_t truncated;
  /**
   * `1` = the archive carried no angular velocities (v4 or older); restored as zero.
   */
  uint8_t angular_velocity_lost;
} CosmosDomainRestoreReport;

/**
 * A belt described by an orbit family, mirroring [`crate::belt::BeltSpec`].
 *
 * Every range is inclusive and must be ordered; `count` is the nominal population (never
 * iterated) and `seed` is what makes two otherwise identical belts differ. A save file only
 * has to keep these numbers - every body is derived from them.
 */
typedef struct CosmosBeltSpec {
  /**
   * The frame the belt lives in (a handle from `cosmos_frame_add_*`).
   */
  uint32_t parent;
  /**
   * Gravitational parameter of the central body [m^3/s^2].
   */
  double mu;
  /**
   * Inclusive semi-major axis range [m].
   */
  double semi_major_axis_min;
  /**
   * Inclusive semi-major axis range [m].
   */
  double semi_major_axis_max;
  /**
   * Inclusive eccentricity range (`max < 1`).
   */
  double eccentricity_min;
  /**
   * Inclusive eccentricity range (`max < 1`).
   */
  double eccentricity_max;
  /**
   * Inclusive inclination range [rad].
   */
  double inclination_min;
  /**
   * Inclusive inclination range [rad].
   */
  double inclination_max;
  /**
   * Inclusive true-anomaly range [rad].
   */
  double phase_min;
  /**
   * Inclusive true-anomaly range [rad].
   */
  double phase_max;
  /**
   * Inclusive body radius range [m].
   */
  double radius_min;
  /**
   * Inclusive body radius range [m].
   */
  double radius_max;
  /**
   * Nominal population (used to scale sampling, never to iterate).
   */
  uint64_t count;
  /**
   * Deterministic seed: the only thing that distinguishes two otherwise identical belts.
   */
  uint64_t seed;
} CosmosBeltSpec;

/**
 * One derived belt body, in the belt's parent frame.
 */
typedef struct CosmosBeltParticle {
  /**
   * The frame the coordinate is expressed in (the belt's parent).
   */
  uint32_t frame;
  /**
   * Position [m].
   */
  double x;
  /**
   * Position [m].
   */
  double y;
  /**
   * Position [m].
   */
  double z;
  /**
   * Body radius [m].
   */
  double radius_m;
} CosmosBeltParticle;

/**
 * One star of a multiple system, mirroring [`crate::star_system::StarSpec`].
 */
typedef struct CosmosStarSpec {
  /**
   * Mass [kg].
   */
  double mass_kg;
  /**
   * Semi-major axis of this star's orbit around the barycentre [m].
   */
  double semi_major_axis_m;
  /**
   * Eccentricity (`0 <= e < 1`).
   */
  double eccentricity;
  /**
   * Inclination [rad].
   */
  double inclination_rad;
  /**
   * Longitude of the ascending node [rad].
   */
  double raan_rad;
  /**
   * Argument of periapsis [rad].
   */
  double argument_of_periapsis_rad;
  /**
   * True anomaly at the epoch [rad].
   */
  double phase_rad;
} CosmosStarSpec;

/**
 * Where one star sits, in the stellar-system frame ([m]).
 */
typedef struct CosmosStarAnchor {
  /**
   * Offset from the barycentre [m].
   */
  double x;
  /**
   * Offset from the barycentre [m].
   */
  double y;
  /**
   * Offset from the barycentre [m].
   */
  double z;
} CosmosStarAnchor;

/**
 * One rotor's physical description, mirroring [`RotorParams`] field for field.
 *
 * All quantities are SI: metres, radians, per-radian. A rotor that is degenerate
 * (`radius <= 0`, `n_blades == 0`, a non-finite angle, a non-positive lift slope or
 * chord) is rejected by the flight model itself; the numbers are handed through
 * unchanged rather than clamped, so the rejection stays visible.
 */
typedef struct CosmosRotorParams {
  /**
   * Rotor radius [m].
   */
  double radius;
  /**
   * Number of blades.
   */
  uint32_t n_blades;
  /**
   * Blade chord [m].
   */
  double chord;
  /**
   * Flapping-hinge offset from the hub centre [m] (`0` for a teetering rotor).
   */
  double hinge_offset;
  /**
   * 2-D lift-curve slope `a0 = dC_L/dalpha` [1/rad] (`2*pi` for a thin flat plate).
   */
  double lift_slope;
  /**
   * Blade pitch at which the section produces no lift [rad].
   */
  double zero_lift_alpha;
  /**
   * Zero-lift profile drag coefficient `Cd0`.
   */
  double profile_cd0;
  /**
   * Induced-drag polar coefficient `k` in `Cd = Cd0 + k*C_L^2`.
   */
  double cd_k;
} CosmosRotorParams;

/**
 * Everything a flight controller needs that is not a per-step pilot input, mirroring
 * [`crate::flight::controller::FlightConfig`].
 *
 * The atmosphere and gravity are the two **constant** models the crate ships
 * (`ConstantAtmosphere`, `ConstantGravity`): one air density, one gravity magnitude along
 * world `-z`. A height-dependent density table exists in `crate::perturbation`, but it is
 * keyed by a celestial body plus a solar-activity setting, i.e. scene configuration, and is
 * deliberately not part of a per-body controller.
 */
typedef struct CosmosFlightConfig {
  /**
   * Main rotor.
   */
  struct CosmosRotorParams main_rotor;
  /**
   * Tail rotor (anti-torque, thrust along body `+y` at the tail boom).
   */
  struct CosmosRotorParams tail_rotor;
  /**
   * Main-rotor angular speed at full throttle [rad/s]; must be positive.
   */
  double rotor_omega;
  /**
   * Airframe equivalent flat-plate area `f = S*Cd` [m^2]; `0` neglects parasite drag.
   */
  double flat_plate_area;
  /**
   * Distance from the centre of gravity to the tail rotor [m]: the lever arm
   * the anti-torque force is derived from. Must be finite and positive. The
   * force is `main-rotor torque / tail_boom`, applied at the boom, so the
   * moment it produces about the centre of gravity cancels the torque; the
   * tail rotor's own radius is only its disc size and does not enter that
   * derivation. Added in v6 (appended, so every earlier field offset is
   * unchanged).
   */
  double tail_boom;
  /**
   * Timestep one step advances [s]; must be positive.
   */
  double dt;
  /**
   * Blade-element stations per rotor evaluation; must be at least 2 (a
   * one-station sweep has no spanwise integral).
   */
  uint32_t stations;
  /**
   * Constant air density [kg/m^3]; must be finite and positive (the rotor model divides by it).
   */
  double air_density;
  /**
   * Constant gravity magnitude `g` [m/s^2], applied as `(0, 0, -g)`.
   */
  double gravity;
} CosmosFlightConfig;

/**
 * The pilot inputs of a four-channel helicopter model, mirroring
 * [`crate::flight::FlightControls`].
 *
 * All channels must be finite. `throttle` is clamped to `[0, 1]` by the model when it turns
 * into a rotor speed; the pitch channels are used as given (a negative collective is a legal
 * input, it just produces downward thrust).
 *
 * `Default` is the all-zero set: no collective, no cyclic, no throttle.
 */
typedef struct CosmosFlightControls {
  /**
   * Main-rotor collective pitch [rad].
   */
  double collective;
  /**
   * Longitudinal cyclic pitch [rad] (nose up / down).
   */
  double cyclic_lon;
  /**
   * Lateral cyclic pitch [rad] (roll).
   */
  double cyclic_lat;
  /**
   * Tail-rotor collective [rad] (yaw / anti-torque).
   */
  double tail_collective;
  /**
   * Throttle `[0, 1]`; multiplies `rotor_omega`.
   */
  double throttle;
} CosmosFlightControls;

/**
 * One evaluation of the flight model, mirroring
 * [`crate::flight::controller::FlightReport`].
 *
 * This is a snapshot, not a handle: it stays valid after the controller is disposed or the
 * body is removed. `acceleration` is `force / mass`, so a host does not have to re-read the
 * body's mass to interpret the force.
 */
typedef struct CosmosFlightReport {
  /**
   * Total force in the world frame [N]: rotors + airframe drag + gravity.
   */
  double force_x;
  /**
   * See [`CosmosFlightReport::force_x`].
   */
  double force_y;
  /**
   * See [`CosmosFlightReport::force_x`].
   */
  double force_z;
  /**
   * Total moment in the body frame [N*m].
   */
  double moment_x;
  /**
   * See [`CosmosFlightReport::moment_x`].
   */
  double moment_y;
  /**
   * See [`CosmosFlightReport::moment_x`].
   */
  double moment_z;
  /**
   * `force / mass` in the world frame [m/s^2].
   */
  double acceleration_x;
  /**
   * See [`CosmosFlightReport::acceleration_x`].
   */
  double acceleration_y;
  /**
   * See [`CosmosFlightReport::acceleration_x`].
   */
  double acceleration_z;
  /**
   * Main-rotor thrust [N].
   */
  double rotor_thrust;
  /**
   * Main-rotor reaction torque [N*m].
   */
  double rotor_torque;
  /**
   * Momentum-theory induced velocity the blade-element sweep used [m/s].
   */
  double induced_velocity;
  /**
   * Rotor + parasite power total [W].
   */
  double total_power;
  /**
   * The mass the report was evaluated at [kg].
   */
  double mass;
  /**
   * The main-rotor angular speed actually applied (`rotor_omega * throttle`) [rad/s].
   */
  double applied_rotor_speed;
  /**
   * How many steps this controller has advanced the body (monotonic, `0` before the first step).
   */
  uint64_t steps;
} CosmosFlightReport;

/**
 * A trim solution plus its convergence report, mirroring [`crate::flight::TrimControls`].
 *
 * The controls are *answers*, not commands: nothing is applied to the controller or to the
 * body. A host that wants to fly the trimmed point copies them into
 * [`cosmos_flight_set_controls`] itself.
 */
typedef struct CosmosFlightTrim {
  /**
   * Trimmed main-rotor collective pitch [rad].
   */
  double collective;
  /**
   * Trimmed longitudinal cyclic pitch [rad].
   */
  double cyclic_lon;
  /**
   * Trimmed lateral cyclic pitch [rad] (the hover trim's second unknown: it
   * cancels the tail rotor's sideways force).
   */
  double cyclic_lat;
  /**
   * Trimmed tail-rotor collective [rad].
   */
  double tail_collective;
  /**
   * Trimmed throttle.
   */
  double throttle;
  /**
   * Residual linear acceleration magnitude at the solution [m/s^2].
   */
  double residual_linear;
  /**
   * Residual angular acceleration magnitude at the solution [rad/s^2].
   */
  double residual_angular;
  /**
   * Newton iterations taken.
   */
  uint32_t iterations;
} CosmosFlightTrim;

typedef struct Bool {
  uint8_t _0;
} Bool;
#define Bool_FALSE (Bool){ ._0 = 0 }
#define Bool_TRUE (Bool){ ._0 = 1 }

typedef struct RocheLimitReport {
  double fluid_roche_limit;
  double rigid_roche_limit;
  struct Bool inside_fluid_limit;
  struct Bool inside_rigid_limit;
} RocheLimitReport;



/**
 * The old name of [`Self::StellarSystem`], kept so existing callers keep compiling.
 *
 * Level 5 models the **stellar system**, not a single star, and the two cannot be
 * separate levels without making the chain nine deep. Use [`Self::StellarSystem`] in
 * new code.
 */
#define FrameLevel_Star StellarSystem















#ifdef __cplusplus
extern "C" {
#endif // __cplusplus

/**
 * Return the `cosmos.h` ABI version (see [`COSMOS_ABI_VERSION`] for history).
 *
 * This is the only way a host that links just this library can tell which
 * constant semantics it is talking to; the `mps-ffm` probe's `ABI_VERSION`
 * belongs to a different crate and cannot be observed from here.
 */
uint32_t cosmos_abi_version(void);

/**
 * Build a dynamic rigid-body builder (mass in kg, initial position / velocity).
 * The returned `*mut` is a handle-shell pointer; the caller later passes it to
 * `cosmos_world_insert_body`. A failure (panic or failed shell registration)
 * returns null; on shell-registration failure the freshly created real builder
 * is released before returning.
 */
struct CosmosRigidBodyBuilder *cosmos_satellite_builder(double mass,
                                                        double px,
                                                        double py,
                                                        double pz,
                                                        double vx,
                                                        double vy,
                                                        double vz,
                                                        double radius);

/**
 * Build a fixed (static) rigid-body builder - suitable as the central body of an n-body gravity source.
 */
struct CosmosRigidBodyBuilder *cosmos_fixed_body_builder(double px,
                                                         double py,
                                                         double pz);

void cosmos_builder_set_linear_damping(struct CosmosRigidBodyBuilder *builder, double value);

void cosmos_builder_set_angular_damping(struct CosmosRigidBodyBuilder *builder, double value);

void cosmos_builder_set_gravity_scale(struct CosmosRigidBodyBuilder *builder, double value);

/**
 * **Enable** the translation lock (the dynamic body stops translating and can only rotate). `RigidBodyBuilder::lock_translations`
 * is a self-consuming chain API, so it is rewritten **in place** here: `ptr::read` takes the value out, consumes it,
 * and `ptr::write` puts it back into the same memory.
 *
 * It used to be `Box::from_raw` -> transform -> `Box::into_raw(Box::new(..))` with the new address thrown away:
 * the old memory was freed and the `builder` handle became a dangling pointer, so the caller's next set/insert was a
 * use-after-free (which even "looks fine" when the allocator happens to reuse the same address).
 */
void cosmos_builder_lock_translations(struct CosmosRigidBodyBuilder *builder);

/**
 * Explicitly free a builder that has **not been inserted**. After
 * `cosmos_world_insert_body` ownership has already moved, and this function
 * must **not** be called again. null is a no-op. A handle that was never
 * registered, already destroyed/consumed, or misaligned is not freed; the
 * error slot reports `ERR_INVALID_ARGUMENT` ("stale or not created here").
 *
 * The real builder allocation is released normally; its small handle shell
 * stays allocated but is removed from the live set, so the old handle remains
 * rejected forever.
 */
void cosmos_builder_destroy(struct CosmosRigidBodyBuilder *builder);

/**
 * Create a `CosmosWorld`.
 *
 * Parameters:
 * - `dt`: integration step (seconds), legal range `0 < dt ≤ 10`;
 * - `solver_iterations`, `ccd_substeps`: rapier solver parameters;
 * - `orbit_integration`: 0 = `RapierForce` (the default), 1 = `Verlet`,
 *   2 = `Yoshida4`,3 = `Yoshida4Kahan`,4 = `ForestRuth8`,5 = `ForestRuth8Kahan`;
 *   `6..=u32::MAX` is illegal and returns null (`ERR_INVALID_ARGUMENT`) - previously an unrecognised value
 *   silently fell back to first-order `RapierForce`, so the caller believed a higher-order integrator was selected while semi-implicit Euler ran;
 * - `verlet_substeps`: internal substep count of the Verlet path (≥1, effective only in `Verlet` mode);
 * - `n`: the n-body mutual-attraction softening square term (m²); 0 means no softening.
 *
 * Returns a handle-shell pointer on success. A failure (panic or failed shell
 * registration) returns null; on shell-registration failure the freshly
 * created real world is released before returning.
 */
struct CosmosWorld *cosmos_world_create(double dt,
                                        uint32_t solver_iterations,
                                        uint32_t ccd_substeps,
                                        uint32_t orbit_integration,
                                        uint32_t verlet_substeps,
                                        double n_body_softening_sq);

/**
 * Destroy an owning world registration. null is a no-op.
 *
 * A handle that was never registered, already destroyed, or misaligned is not
 * freed. The error slot reports `ERR_INVALID_ARGUMENT` ("stale or not created
 * here"), and a second call on the same handle takes that path. The real world
 * allocation is released normally; its small handle shell stays allocated but
 * is removed from the live set, so the old handle remains rejected forever.
 */
void cosmos_world_destroy(struct CosmosWorld *world);

/**
 * Set the Sun's position (the direction reference for radiation pressure).
 *
 * A non-finite position is rejected with `ERR_INVALID_ARGUMENT` and nothing is written: the
 * neighbouring perturbation setters refuse NaN/Inf the same way, and a NaN Sun would poison the
 * light-pressure direction of every body that enables it.
 */
void cosmos_world_set_sun_position(struct CosmosWorld *world, struct Vec3 pos);

/**
 * Set or change the n-body central body (by integer id: 0=Sun..9=Neptune). A **negative** id clears it.
 * Returns 1 on success / 0 on failure (a null world, or an id that names no body).
 *
 * The negative id is the only "clear" sentinel. An id outside `0..=9` (e.g. 42) is rejected with
 * `ERR_INVALID_ARGUMENT` rather than folded into "clear": the two are different intentions, and the
 * old code made an unusable id indistinguishable from a deliberate clear while still returning success.
 */
uint8_t cosmos_world_set_central_body(struct CosmosWorld *world,
                                      int32_t id);

/**
 * Register a celestial gravity source. For `celestial_id` see `cosmos_world_set_central_body`;
 * `max_sh_degree` limits the highest degree of the spherical-harmonic expansion (bounded by `body.max_degree`).
 * Returns the index of the source registered in the world (≥0 on success; -1 for a bad argument or a null world).
 */
int32_t cosmos_world_add_celestial(struct CosmosWorld *world,
                                   int32_t celestial_id,
                                   uint32_t max_sh_degree);

/**
 * Register a natural-satellite (moon) gravity source, looked up by index in
 * `mps_formula::celestial_data::MOONS`. Out of range or an empty world returns -1; success returns the internal index (same meaning as `add_celestial`).
 */
int32_t cosmos_world_add_moon(struct CosmosWorld *world,
                              int32_t moon_index);

/**
 * Register an already-inserted rigid body as an n-body mutual-attraction point source (with a mass in kg).
 * `body` is the packed handle returned by `cosmos_world_insert_body`. Returns 1 / 0.
 *
 * `mass` must be finite and positive - if it is not, 0 is returned (`ERR_INVALID_ARGUMENT`) and no source is registered
 * (the same rejection semantics as `world::add_n_body`).
 */
uint8_t cosmos_world_add_n_body(struct CosmosWorld *world,
                                uint64_t body,
                                double mass);

/**
 * Insert a builder and return the packed body handle (`0` = failure). Builder
 * ownership transfers. The mass is also registered as an n-body source. An
 * invalid `mass` (non-finite / non-positive) skips the source registration, but
 * the builder is still inserted (its handle is returned).
 *
 * Failure is `0`, matching every other `*_out` style entry point: `pack_handle`
 * adds 1, so `0` can never be a real handle. When `world` is null the real
 * builder is **dropped** here (ownership transferred, so a host that obeys the
 * contract does not leak it on a failed insert). Its handle shell stays
 * allocated but is removed from the live set, so the old builder handle can
 * never be reused.
 */
uint64_t cosmos_world_insert_body_as_gravity_source(struct CosmosWorld *world,
                                                    struct CosmosRigidBodyBuilder *builder,
                                                    double mass);

/**
 * Insert a builder and return the packed body handle (`0` = failure). Builder
 * ownership transfers.
 *
 * Failure is `0` (see [`cosmos_world_insert_body_as_gravity_source`]); a null
 * `world` still drops the real builder instead of leaking it, while the handle
 * shell stays allocated and unregistered.
 */
uint64_t cosmos_world_insert_body(struct CosmosWorld *world,
                                  struct CosmosRigidBodyBuilder *builder);

/**
 * Set a rigid body's environmental perturbation configuration (atmospheric drag + solar radiation pressure + solar-wind dynamic pressure +
 * Chandrasekhar dynamical friction). Returns 1 / 0.
 *
 * Every numeric parameter must be finite (0 is a legal "not configured" value): `NaN`/`±Inf` would be injected
 * straight into the total force by atmospheric_drag / solar_pressure / solar_wind / dynamical_friction
 * and pollute the integration state. Invalid -> returns 0 (`ERR_INVALID_ARGUMENT`) without
 * touching the perturbation table. The `enable_*` int switches take no part in validation.
 *
 * `sun_position` is set separately through `cosmos_world_set_sun_position`; the solar-wind direction
 * reuses the world direction `sun_position -> rigid-body position`.
 */
uint8_t cosmos_world_set_perturbation(struct CosmosWorld *world,
                                      uint64_t body,
                                      double drag_coefficient,
                                      double area,
                                      int32_t enable_drag,
                                      double reflectivity,
                                      double optical_area,
                                      int32_t enable_solar,
                                      double solar_wind_proton_density,
                                      double solar_wind_speed,
                                      double solar_wind_area,
                                      int32_t enable_solar_wind,
                                      double friction_background_density,
                                      double friction_coulomb_log,
                                      int32_t enable_dynamical_friction);

/**
 * Enable the optional solar-activity (F10.7) modulation of the atmospheric density the drag path
 * uses. Returns 1 / 0.
 *
 * - `f107` - today's F10.7 solar flux (sfu);
 * - `f107_ref` - the reference flux the mean density model is tabulated at (sfu, typically the
 *   quiet-Sun 70 sfu);
 * - `alpha` - the density sensitivity in `1/sfu`
 *   (`mps_formula::spaceflight::perturbation::SOLAR_ACTIVITY_ALPHA_PER_SFU` is the documented
 *   default). `alpha == 0.0` is legal and means "no modulation" (the factor is exactly 1.0).
 *
 * The density is corrected as `rho * exp(alpha * (f107 - f107_ref))` by **both** drag paths (the
 * explicit integrators and the `RapierForce` force injection), because they read the same world
 * slot. **Off by default**: a world that never calls this entry produces exactly the density,
 * the drag force and the trajectory it produced before this entry existed.
 *
 * Every argument must be finite and the resulting factor must stay finite and positive;
 * otherwise the call returns 0 with `ERR_INVALID_ARGUMENT` and leaves the setting untouched. A
 * null `world` returns 0 with `ERR_NULL_POINTER` in the error slot.
 */
uint8_t cosmos_world_set_space_weather(struct CosmosWorld *world,
                                       double f107,
                                       double f107_ref,
                                       double alpha);

/**
 * Report whether a solar-activity (F10.7) density modulation is active, and its parameters.
 * Returns 1 when a setting is active, 0 when it is not.
 *
 * Out-pointer contract (the same shape as `cosmos_body_translation_out`): each of `out_f107`,
 * `out_f107_ref` and `out_alpha` points at a writable `f64` and is only written on a `1` return -
 * `f107`, `f107_ref` and `alpha` respectively. Any of them may be null, and a null one is simply
 * not written (the others still are), so a caller that only wants "is it on?" can pass three
 * nulls. On a `0` return **nothing is written**: the outputs keep whatever the caller had, so a
 * stale value can never be mistaken for the current setting.
 *
 * A `0` return with `ERR_OK` in the error slot means "no setting is active" (a freshly created
 * world, one that was cleared, or one restored from an archive); a `0` return with
 * `ERR_NULL_POINTER` means `world` was null.
 */
uint8_t cosmos_world_space_weather_out(const struct CosmosWorld *world,
                                       double *out_f107,
                                       double *out_f107_ref,
                                       double *out_alpha);

/**
 * Force one planet's atmosphere profile in the drag path, or go back to inferring
 * it. Returns 1 / 0.
 *
 * `model` is one of [`COSMOS_ATMOSPHERE_EARTH`], [`COSMOS_ATMOSPHERE_MARS`],
 * [`COSMOS_ATMOSPHERE_TITAN`], [`COSMOS_ATMOSPHERE_JUPITER`], or
 * [`COSMOS_ATMOSPHERE_INFER`] to clear the override. The selected profile is what
 * **both** drag paths read - the `RapierForce` force injection and the explicit
 * integrators - because they read the same world slot, so a world can never fly
 * two different atmospheres. Without an override the planet is inferred from the
 * central body's name, which is how every scene worked before this entry.
 *
 * The override selects the *profile*, not the *anchor*: a central body that
 * declares a density still scales it (`surface_density / model datum`), exactly
 * as it does for the inferred planet, and a body that declares none is flown
 * unscaled.
 *
 * A null `world` returns 0 with `ERR_NULL_POINTER`; an unknown `model` code
 * returns 0 with `ERR_INVALID_ARGUMENT` and leaves the setting untouched.
 */
uint8_t cosmos_world_set_atmosphere_model(struct CosmosWorld *world, int32_t model);

/**
 * Report the forced planet of the drag path: one of the [`COSMOS_ATMOSPHERE_*`]
 * codes, or [`COSMOS_ATMOSPHERE_INFER`] when the profile is inferred from the
 * central body (the default).
 *
 * A null `world` also answers [`COSMOS_ATMOSPHERE_INFER`], with `ERR_NULL_POINTER`
 * in the error slot; the answer alone therefore means "no override is in effect"
 * in both cases and the error slot distinguishes them.
 */
int32_t cosmos_world_atmosphere_model(const struct CosmosWorld *world);

/**
 * Advance one step and return an `int`-encoded `StepResult`:
 * - `>0`: `Stepped(n)` - the seconds actually advanced ×1000;
 * - `-1`: `Substepped` (the substeps finished);
 * - `-2`: `Skipped(NonFinite)` (dt is NaN/Inf);
 * - `-3`:`Skipped(NonPositive)`(dt ≤ 0);
 * - `-4`: `Skipped(TooLarge)` (dt exceeds the hard 10 s cap);
 * - [`i32::MIN`]: the **panic fallback sentinel** ([`STEP_PANIC_SENTINEL`]) - impossible to confuse with
 *   any legal return; in that case `set_error(ERR_INTERNAL, "internal panic")` has already run and the
 *   host can tell it apart with `abiLastErrorCode`.
 *
 * A null `world` returns `-2` (the only "nothing was advanced" code this entry has) **and** writes
 * `ERR_NULL_POINTER` into the error slot, exactly like [`cosmos_world_step_n`]: without the error slot a
 * null pointer and a non-finite `dt` were bit-for-bit the same answer to the host.
 */
int32_t cosmos_world_step(struct CosmosWorld *world,
                          double dt);

/**
 * Loop ` times advancing `dt`; any illegal step rejects the whole batch.
 * Returns 0 = success; 1 = NonFinite; 2 = NonPositive; 3 = TooLarge. A null `world` returns 1 with
 * `ERR_NULL_POINTER` in the error slot, so "no world" is distinguishable from "dt is not finite".
 */
int32_t cosmos_world_step_n(struct CosmosWorld *world, double dt, uint32_t n);

/**
 * Create the shared-memory arena (the Java zero-copy command channel + state read-back).
 *
 * Writes `out_address` / `out_size` (passing ` skips the corresponding output); the returned `*mut CosmosWorld`
 * is unchanged. A world has at most one arena; if one already exists it is kept as it is and `false` is returned. The capacity must be >0 and
 * no more than the limit, and the total allocation must fit the segmented budget: one segment is at most
 * 1 GiB and an arena may span at most 1024 of them (1 TiB in total, `arena::MPS_COSMOS_ARENA_MAX_SEGMENTS`).
 * A larger arena raises the `MPS_COSMOS_ARENA_FLAG_SEGMENTED` header bit, so the host has to map every segment
 * through `cosmos_world_get_shared_arena_segment_*` instead of one buffer. Java uses `out_address`/`out_size` to map this memory
 * as a native-order `ByteBuffer`; command-ring writes and zero-copy body-slot reads both go through it.
 *
 * # Safety
 * `world` must be a valid pointer produced by `cosmos_world_create`, or null; `out_address` /
 * `out_size`, if non-null, must point at 8 bytes of writable memory.
 */
int32_t cosmos_world_create_shared_arena(struct CosmosWorld *world,
                                         uint32_t max_bodies,
                                         uint32_t max_commands,
                                         uint64_t *out_address,
                                         uint64_t *out_size);

/**
 * Destroy the shared arena (if any). A null world is a no-op. Java must have released the `ByteBuffer` mapping
 * of that arena before destroying it, otherwise it is a use-after-free.
 *
 * # Safety
 * `world` must be a valid pointer produced by `cosmos_world_create`, or null.
 */
void cosmos_world_destroy_shared_arena(struct CosmosWorld *world);

/**
 * Get the arena base address (0 when there is no arena). The address source for Java's `ByteBuffer` mapping.
 *
 * # Safety
 * `world` must be a valid pointer produced by `cosmos_world_create`, or null.
 */
uint64_t cosmos_world_get_shared_arena_address(const struct CosmosWorld *world);

/**
 * Get the total arena size in bytes (0 when there is no arena). The capacity source for Java's `ByteBuffer` mapping.
 *
 * # Safety
 * `world` must be a valid pointer produced by `cosmos_world_create`, or null.
 */
uint64_t cosmos_world_get_shared_arena_size(const struct CosmosWorld *world);

/**
 * Number of shared-arena commands the drain rejected since the arena was
 * created (0 when there is no arena).
 *
 * A command is rejected when the host declared the wrong command-protocol
 * version, named a `cmd_type` this build does not know, targeted a body index
 * that is not live, passed a non-finite argument, sent a quaternion that is not
 * unit-length, or asked for a negative damping.  The first rejection of a step
 * is also what `abiLastError*` reports; this counter covers the rest and is not
 * cleared by a later successful step.
 *
 * # Safety
 * `world` must be a valid pointer produced by `cosmos_world_create`, or null.
 */
uint32_t cosmos_world_get_shared_arena_rejected_commands(const struct CosmosWorld *world);

/**
 * Number of physical segments the shared arena is split into (0 when there is
 * no arena).
 *
 * `1` for every arena small enough to fit in one host mapping, which is every
 * configuration that was legal before segmentation existed: such a host keeps
 * mapping `cosmos_world_get_shared_arena_address` + `..._size` as one buffer. A
 * larger arena raises header `flags` bit `MPS_COSMOS_ARENA_FLAG_SEGMENTED` and
 * the host maps segment `0..count` through the `..._segment_*` accessors.
 *
 * # Safety
 * `world` must be a valid pointer produced by `cosmos_world_create`, or null.
 */
uint32_t cosmos_world_get_shared_arena_segment_count(const struct CosmosWorld *world);

/**
 * Address of arena segment `index` (0 without an arena, or out of range).
 *
 * # Safety
 * `world` must be a valid pointer produced by `cosmos_world_create`, or null.
 */
uint64_t cosmos_world_get_shared_arena_segment_address(const struct CosmosWorld *world,
                                                       uint32_t index);

/**
 * Size in bytes of arena segment `index` (0 without an arena, or out of range).
 * Never exceeds `MPS_COSMOS_ARENA_SEGMENT_BYTES`.
 *
 * # Safety
 * `world` must be a valid pointer produced by `cosmos_world_create`, or null.
 */
uint64_t cosmos_world_get_shared_arena_segment_size(const struct CosmosWorld *world,
                                                    uint32_t index);

/**
 * Logical arena offset segment `index` starts at (0 when out of range).
 *
 * With the per-segment size this resolves any logical offset to its segment;
 * the region offsets and strides in the header stay authoritative.
 *
 * # Safety
 * `world` must be a valid pointer produced by `cosmos_world_create`, or null.
 */
uint64_t cosmos_world_get_shared_arena_segment_logical_start(const struct CosmosWorld *world,
                                                             uint32_t index);

/**
 * First body slot (arena index) held by segment `index`, or `u32::MAX`.
 *
 * # Safety
 * `world` must be a valid pointer produced by `cosmos_world_create`, or null.
 */
uint32_t cosmos_world_get_shared_arena_segment_body_base(const struct CosmosWorld *world,
                                                         uint32_t index);

/**
 * Number of body slots segment `index` holds (0 when it holds none). A host
 * that maps segments reads body `i` from the segment whose
 * `[body_base, body_base + body_capacity)` range contains `i`.
 *
 * # Safety
 * `world` must be a valid pointer produced by `cosmos_world_create`, or null.
 */
uint32_t cosmos_world_get_shared_arena_segment_body_capacity(const struct CosmosWorld *world,
                                                             uint32_t index);

/**
 * First body whose handle-map entry segment `index` holds (`u32::MAX` when it
 * holds none).
 *
 * # Safety
 * `world` must be a valid pointer produced by `cosmos_world_create`, or null.
 */
uint32_t cosmos_world_get_shared_arena_segment_handle_base(const struct CosmosWorld *world,
                                                           uint32_t index);

/**
 * Number of handle-map entries segment `index` holds (0 when none).
 *
 * # Safety
 * `world` must be a valid pointer produced by `cosmos_world_create`, or null.
 */
uint32_t cosmos_world_get_shared_arena_segment_handle_capacity(const struct CosmosWorld *world,
                                                               uint32_t index);

/**
 * Get a rigid body's current position (3×f64). `out` points at a 24-byte native buffer (`Vec3`).
 * Returns 1 on success / -1 for an invalid handle or a null world.
 */
int32_t cosmos_body_translation_out(const struct CosmosWorld *world,
                                    uint64_t body,
                                    struct Vec3 *out);

/**
 * Get a rigid body's current linear velocity (3×f64). Returns 1 on success / -1 on failure.
 */
int32_t cosmos_body_linvel_out(const struct CosmosWorld *world, uint64_t body, struct Vec3 *out);

/**
 * Get a rigid body's mass (kg). `-1.0` means an invalid handle or a null world.
 */
double cosmos_body_mass(const struct CosmosWorld *world, uint64_t body);

/**
 * Set a body's angular velocity (rad/s, world axes).
 *
 * Added because the C ABI had no way to give a body spin: the only channel was
 * the arena command ring's `AddTorque`, which the explicit integration path
 * previously did not consume at all.
 *
 * Returns `0` (`ERR_OK`) on success, `ERR_NULL_POINTER` for a null world,
 * `ERR_INVALID_ARGUMENT` for non-finite input, `ERR_NOT_FOUND` for an unknown
 * body handle. New symbol; no published signature changed.
 */
uint32_t cosmos_body_set_angvel(struct CosmosWorld *world,
                                uint64_t body,
                                double x,
                                double y,
                                double z);

/**
 * Apply an instantaneous angular impulse (N·m·s) at the body's center of mass.
 *
 * Uses `w += I^-1 * impulse` with the body's world-space inverse inertia, i.e.
 * the same relation rapier applies for `apply_torque_impulse`. Unlike
 * [`cosmos_body_set_angvel`] this composes with whatever spin the body already
 * has.
 *
 * Returns `0` (`ERR_OK`) on success, `ERR_NULL_POINTER`, `ERR_INVALID_ARGUMENT`
 * (non-finite components) or `ERR_NOT_FOUND` (unknown handle). New symbol.
 */
uint32_t cosmos_body_add_torque_impulse(struct CosmosWorld *world,
                                        uint64_t body,
                                        double x,
                                        double y,
                                        double z);

/**
 * Read a body's angular velocity (rad/s, world axes). `1` = ok / `-1` = failure.
 */
int32_t cosmos_body_angvel_out(const struct CosmosWorld *world, uint64_t body, struct Vec3 *out);

/**
 * Hill sphere radius (m): the range a rigid body dominates by its own gravity when it acts as a satellite, complementary to the Roche limit.
 *
 * The primary's mass is recovered from the GM/G of the body registered by `cosmos_world_set_central_body`; the satellite's mass
 * comes from the rigid body itself; `semi_major_axis` (m) and `eccentricity` (0..=1) are supplied by the
 * caller. `N` means no `central_body` / an invalid handle / an illegal parameter.
 */
double cosmos_hill_radius_for(const struct CosmosWorld *world,
                              uint64_t body,
                              double semi_major_axis,
                              double eccentricity);

/**
 * The current number of dynamic rigid bodies.
 */
uint32_t cosmos_world_dynamic_body_count(const struct CosmosWorld *world);

/**
 * Dynamic rigid-body count (for sizing a `cosmos_world_dynamic_body_snapshot` call).
 *
 * In the current implementation this returns the same number as [`cosmos_world_dynamic_body_count`];
 * it is exported separately with its own count so that the ABI shape lines up with mps-core's
 * `world_dynamic_body_snapshot_count` - Java can use the exact same Java code pattern: first call
 * `cosmosWorldDynamicBodySnapshotCount` to get N, allocate `long[N]` and
 * `double[N * 7]`, then call `cosmosWorldDynamicBodySnapshot` once to pull all the data.
 *
 * # Safety
 * `world` may be null (returns 0); in every other case it must be a valid pointer produced by `cosmos_world_create`.
 */
uint32_t cosmos_world_dynamic_body_snapshot_count(const struct CosmosWorld *world);

/**
 * Batch-snapshot the handles + poses of the dynamic rigid bodies (7 f64 per body: pos3 + quat4).
 *
 * Exactly parallel to mps-core's `world_dynamic_body_snapshot`, for the same purpose: merge the per-tick
 * path, in which Java used to make N round trips through `cosmos_body_translation_out` to read every pos, into
 * **one JNI call + one contiguous f64[]** - the position-read latency for N=1000 satellites drops
 * from ~600 µs/tick to ~50 µs/tick (see the performance analysis notes §11.1 / §12.1,
 * the M1 + L1 same-root change).
 *
 * # Layout
 * - `out_handles[i]`: `pack_handle = ((idx << 32) | generation) + 1` - identical to
 *   every other cosmos body-handle ABI such as `cosmos_insert_body` / `cosmos_body_translation_out`
 *   (`0` is reserved for failure).
 * - `out_values[i * 7 .. i * 7 + 3]`: position `pos.x, pos.y, pos.z`
 * - `out_values[i * 7 + 3 .. i * 7 + 7]`: rotation `quat.i, quat.j, quat.k, quat.w`
 *   (in the same order as rapier3d's `Rotation::xyzw`, so Java can map it directly onto
 *   `Quatd(i, j, k, w)` or JOML's `Quaterniond`).
 *
 * Only dynamic rigid bodies (`is_dynamic() == true`) are written; fixed / kinematic ones are skipped - consistent with
 * `dynamic_body_count` / `cosmosWorldDynamicBodySnapshotCount`. If the capacity
 * is not enough it fills up to `capacity` and returns the actual count; the caller should allocate by count first.
 *
 * # Return value
 * The number of bodies actually written; any illegal precondition returns 0 (and calls `set_error`):
 * - a null `world` -> `ERR_NULL_POINTER`, returns 0
 * - `out_handles` / `out_values` null, or `capacity == 0`,
 *   or `capacity > MAX_OUTPUT_CAPACITY` -> `ERR_CAPACITY`, returns 0
 *
 * # Safety
 * `out_handles` points at room for at least `capacity` `u64`s; `out_values` points at room for at least
 * `capacity * 7` `f64`s. `world` must be a pointer produced by `cosmos_world_create`
 * or null. The caller should not let another thread touch these two buffers until the write finishes.
 */
uint32_t cosmos_world_dynamic_body_snapshot(const struct CosmosWorld *world,
                                            uint64_t *out_handles,
                                            double *out_values,
                                            uint32_t capacity);

/**
 * Enable the radio sub-world. Afterwards bodies can be registered as reflectors and transceivers can be registered and transmit.
 */
uint8_t cosmos_world_enable_radio(struct CosmosWorld *world);

/**
 * Query whether the radio sub-world is enabled.
 */
uint8_t cosmos_world_radio_enabled(const struct CosmosWorld *world);

/**
 * Set the radio wave speed (m/s). Java calls this once after building the cosmos world; an invalid value falls back to the default.
 * Returns 1 on success / 0 for an invalid world or radio not enabled.
 */
uint8_t cosmos_world_radio_set_wave_speed(struct CosmosWorld *world,
                                          double speed);

/**
 * Read back the current radio wave speed (m/s); an invalid world or disabled radio returns 0.
 */
double cosmos_world_radio_wave_speed(const struct CosmosWorld *world);

/**
 * Register a reflecting body: `body` is a packed rigid-body handle (`pack_handle`) and `radius` is in metres.
 */
uint8_t cosmos_world_radio_add_reflector(struct CosmosWorld *world,
                                         uint64_t body,
                                         double radius);

/**
 * Remove a reflecting body.
 */
void cosmos_world_radio_remove_reflector(struct CosmosWorld *world, uint64_t body);

/**
 * Register or overwrite a transceiver node.
 *
 * Parameter layout (all f64, in order):
 * `id, px, py, pz, vx, vy, vz, dx, dy, dz, frequency, power, sensitivity,
 *  rx_gain, tx_gain, beam_angle, owner_body, rx_beam_angle`.
 * `owner_body`: the handle of the rigid body the node belongs to (a ship); 0 means none (used to skip reflection off the source itself).
 */
uint8_t cosmos_world_radio_register_node(struct CosmosWorld *world,
                                         const double *values);

/**
 * Unregister a transceiver node (`id` is passed as its u64 bit pattern in an f64 slot, i.e. `f64::from_bits(id)`).
 */
void cosmos_world_radio_unregister_node(struct CosmosWorld *world,
                                        double id);

/**
 * Submit an active signal (a transmission).
 *
 * Parameter layout (f64, in order):
 * `id, birth_ms, ox, oy, oz, ovx, ovy, ovz, odx, ody, odz,
 *  frequency, energy, tx_gain, beam_angle, owner_body`
 */
uint8_t cosmos_world_radio_submit_signal(struct CosmosWorld *world, const double *values);

/**
 * Take this round's propagation results: `out` points at a buffer of `capacity * 4` f64s,
 * each entry = `signal_id, rx_node_id, received_power, received_frequency` (ids stored as f64 bit patterns).
 * Returns the actual number of entries.
 *
 * - `capacity == 0` -> returns 0 (`ERR_INVALID_ARGUMENT`), checked before the out pointer;
 * - a null `out` with `capacity > 0` -> returns 0 (`ERR_NULL_POINTER`).
 */
uint32_t cosmos_world_radio_take_results(struct CosmosWorld *world,
                                         double *out,
                                         uint32_t capacity);

/**
 * Advance radio propagation by one round explicitly (called after nodes / signals are submitted; reads the latest body positions).
 * Returns 1 on success / 0 for an invalid world or radio not enabled.
 */
uint8_t cosmos_world_radio_step(struct CosmosWorld *world);

/**
 * Automatic recentring: only when the `pivot` rigid body is more than `threshold` metres from the world origin is the
 * floating-origin recentring performed with the pivot position as reference (see `CosmosWorld::recenter`).
 *
 * Returns 1 = a recentre was performed, with `out_offset` (3×f64, 24 bytes) receiving the actual translation;
 * returns 0 = not triggered (the distance is under the threshold / an invalid pivot / an illegal threshold) or the world
 * is null - not triggering is not an error, so no error slot is written. `threshold <= 0` counts as an illegal configuration
 * and writes `ERR_INVALID_ARGUMENT`.
 *
 * # Safety
 * `world` must be a pointer returned by `cosmos_world_create` (or null); `out_offset`
 * may be null (the caller only wants the boolean), and if non-null it must point at 3 writable f64s.
 */
uint8_t cosmos_world_auto_recenter(struct CosmosWorld *world,
                                   uint64_t pivot,
                                   double threshold,
                                   double *out_offset);

/**
 * Create a new root frame and return its frame id (`>= 1`; `0` = failure).
 *
 * A frame id is a monotonic handle **within this world**; it is never reused and must not cross worlds (passing one from another world yields
 * [`COSMOS_FRAME_UNKNOWN_FRAME`]).
 */
uint32_t cosmos_frame_add_root(struct CosmosWorld *world);

/**
 * Create a child frame under `parent` with its origin offset from the parent by `(dx, dy, dz)` metres; returns the child's id.
 *
 * A static frame (identity orientation, no rotation). For a **rotating frame** such as a planet-fixed one, use
 * [`cosmos_frame_add_child_spinning`].
 */
uint32_t cosmos_frame_add_child(struct CosmosWorld *world,
                                uint32_t parent,
                                double dx,
                                double dy,
                                double dz);

/**
 * Create a child frame with a **standard level** under `parent` (, static frame).
 *
 * `level` is a `COSMOS_LEVEL_*` (0..=7). When the parent declares a level and the child's is not strictly deeper,
 * `COSMOS_FRAME_LEVEL_OUT_OF_ORDER` is returned - the check exists because "a satellite hanging under the universe
 * root" is numerically computable but bypasses the common ancestor it should go through, taking cross-scale conversion back to "subtracting two `1e26`
 * values".
 *
 * Returns the frame id (`>= 1`; `0` = failure).
 *
 */
uint32_t cosmos_frame_add_child_leveled(struct CosmosWorld *world,
                                        uint32_t parent,
                                        double dx,
                                        double dy,
                                        double dz,
                                        uint32_t level);

/**
 * Create a **satellite** frame under the planet frame `parent` (the finest level of the standard chain, ).
 *
 * This is the C shape of `FrameGraph::add_satellite`. [`cosmos_frame_add_child_leveled`]
 * with `level = COSMOS_LEVEL_SATELLITE` would accept any strictly shallower parent, so
 * `Universe -> Satellite` (or a satellite hung under a barycentre) could be built without
 * a word and reported only later by `validate_structure`. A satellite is defined as a body
 * orbiting a **planet**, so this entry applies that rule at the first moment a caller can
 * be told: a parent whose declared level is anything other than `COSMOS_LEVEL_PLANET`
 * yields `COSMOS_FRAME_LEVEL_OUT_OF_ORDER` and **allocates no frame**. An unannotated
 * parent (no declared level, e.g. a plain [`cosmos_frame_add_root`] tree) is accepted for
 * the same compatibility reason as [`cosmos_frame_add_sector`]: old graphs carry no level
 * information, and such a graph is still reported by the validator as
 * `SatelliteOutsidePlanet`.
 *
 * `name` / `name_len` is the satellite's **human-readable name** as UTF-8 bytes
 * (`"Moon"`, `"ISS"`) - the same shape as [`cosmos_frame_set_name`], for the same reason:
 * it enters no computation, only diagnostics / recording / archives. A null `name` or
 * `name_len == 0` means "unnamed". Names are **not** unique keys: two satellites of one
 * planet may share a name, and nothing looks a satellite up by name.
 *
 * `(ox, oy, oz)` is the displacement from the planet frame's origin in metres - identical
 * to [`cosmos_frame_add_child`]'s offset shape. A non-finite component is refused before
 * anything is allocated.
 *
 * On success the **new frame id** (the same `>= 1` 1-based handle every frame entry uses,
 * widened to 64 bits here so the out-parameter does not need a second width convention)
 * is written to `out` and `1` is returned. On any failure it returns `0`, **`out` is not
 * written** (a rejected call can never be mistaken for a frame id the caller forgot to
 * initialise; the same rule as [`cosmos_flight_principal_inertia_out`]), and the thread's
 * error slot carries the reason:
 *
 * - `ERR_NULL_POINTER`: null `world`, or null `out`.
 * - `ERR_INVALID_ARGUMENT`: a non-finite offset, or a `name` that is not valid UTF-8.
 * - `ERR_CAPACITY`: `name_len` above the output cap.
 * - `COSMOS_FRAME_UNKNOWN_FRAME`: `parent` does not exist in this world. This covers the
 *   1-based encoding's `0` ("no frame") and any handle wider than the frame table as well,
 *   because both decode to a frame that cannot exist.
 * - `COSMOS_FRAME_LEVEL_OUT_OF_ORDER`: `parent` exists but is not a planet frame; also
 *   the same-level case "a satellite under a satellite".
 * - `COSMOS_FRAME_DEPTH_EXCEEDED`: the parent already sits at `MAX_FRAME_DEPTH`.
 *
 * A satellite frame is the **leaf** of the chain, so its orientation / velocities start at
 * the defaults (identity, not spinning, origin at rest); [`cosmos_frame_set_rotation`],
 * [`cosmos_frame_set_angular_velocity`] and friends change them afterwards.
 *
 */
uint32_t cosmos_frame_add_satellite(struct CosmosWorld *world,
                                    uint64_t parent,
                                    const uint8_t *name,
                                    uint32_t name_len,
                                    double ox,
                                    double oy,
                                    double oz,
                                    uint64_t *out);

/**
 * Set a frame's origin to the **mass-weighted barycentre** of several mass points (multi-star anchoring, ).
 *
 * `members` is a flat `[x, y, z, mass, x, y, z, mass, ...]` (4 f64 per group),
 * with coordinates expressed in `frame`'s **parent frame**. The origin is `Σmᵢrᵢ / Σmᵢ`, so "who orbits whom" never has
 * to be answered: every star is anchored to the same point.
 *
 * Parent coordinates rather than root coordinates are mandatory: computing the barycentre at `1e26` wipes out a `1e16` separation completely.
 *
 * Returns `0` = success; anything else is a `COSMOS_FRAME_*` code.
 */
uint32_t cosmos_frame_set_barycenter(struct CosmosWorld *world,
                                     uint32_t frame,
                                     const double *members,
                                     uint32_t member_count);

/**
 * **Re-parent an in-frame body across frames** (comet capture / escape, ).
 *
 * Coordinates convert through the **nearest common ancestor**, the velocity is rebased, and then the root-frame cached view is rebuilt. An escape is the reverse call
 * (planet frame -> star frame), through the same entrance.
 *
 * Returns `0` = success; anything else is a `COSMOS_FRAME_*` code (`DIFFERENT_ROOT` means the two frames are not in
 * the same tree; on failure **no state changes**).
 *
 */
uint32_t cosmos_body_reparent_frame(struct CosmosWorld *world,
                                    uint64_t body,
                                    uint32_t new_frame);

/**
 * Create a **sector** frame under `galaxy` with its origin computed from a uniform i64 lattice.
 *
 * A sector is a **uniform i64 lattice**: exact index, exact origin, and the spacing between adjacent sectors is always exactly `2^edge_exp`.
 * The origin **must not** come freely from the caller - allowing a free offset means throwing those three exactness properties away, so only the
 * index and the edge-length exponent are accepted here.
 *
 * Returns the frame id (`>= 1`; `0` = failure).
 *
 * `index_bytes` points at **48 bytes**: each of the three components is 16 bytes of **big-endian two's complement**
 * ([`crate::sector::SECTOR_INDEX_BYTES`]). That shape is for Java's
 * `new BigInteger(byte[])` - the two sides need no byte-order or sign-bit convention.
 *
 */
uint32_t cosmos_frame_add_sector(struct CosmosWorld *world,
                                 uint32_t galaxy,
                                 uint32_t edge_exp,
                                 const uint8_t *index_bytes);

/**
 * Read a frame's sector index (writing 48 bytes of big-endian two's complement) and its edge-length exponent. Returns `1` = it is a sector frame, `0` = it is not.
 */
uint32_t cosmos_frame_sector_out(const struct CosmosWorld *world,
                                 uint32_t frame,
                                 uint8_t *out_index_bytes,
                                 uint32_t *out_edge_exp);

/**
 * Look up the sector index of a **galaxy-coordinate** point (writing 48 bytes of big-endian two's complement).
 *
 * Returns `1` = found, `0` = the graph has no sector subdivision yet, the coordinate is not finite, or the index exceeds `2^52`.
 */
uint32_t cosmos_world_sector_of(const struct CosmosWorld *world,
                                double x,
                                double y,
                                double z,
                                uint8_t *out_index_bytes);

/**
 * The **exactness radius** of a sector index (`2^52`), written as 16 bytes of big-endian two's complement.
 *
 * The ABI form of `MAX_SECTOR_INDEX`. **It has to be a function**: a `#define` would give the C side
 * `1 << 52` - in C that is shifting an `int` left by 52 bits (undefined behaviour). And it is an `i128`,
 * so it can only be passed as 16 bytes.
 *
 * See .
 */
uint32_t cosmos_sector_max_index_out(uint8_t *out_index_bytes);

/**
 * Bytes each index component occupies in FFI / JNI / the arena (16).
 */
uint32_t cosmos_sector_component_bytes(void);

/**
 * Bytes in a complete sector index (48 = 3 × 16).
 */
uint32_t cosmos_sector_index_bytes(void);

/**
 * Default sector edge-length exponent (`edge = 2^53 m ≈ 0.95 ly`).
 */
uint32_t cosmos_sector_default_edge_exp(void);

/**
 * Create a **domain** frame under `universe` with its origin computed from the lattice.
 *
 * `index_bytes` points at **96 bytes** ([`crate::domain::DOMAIN_INDEX_BYTES`]).
 * Returns the frame id (`>= 1`; `0` = failure).
 *
 */
uint32_t cosmos_frame_add_domain(struct CosmosWorld *world,
                                 uint32_t universe,
                                 uint32_t edge_exp,
                                 const uint8_t *index_bytes);

/**
 * Read a frame's domain index (writing 96 bytes) and its edge-length exponent. Returns `1` = it is a domain frame, `0` = it is not.
 */
uint32_t cosmos_frame_domain_out(const struct CosmosWorld *world,
                                 uint32_t frame,
                                 uint8_t *out_index_bytes,
                                 uint32_t *out_edge_exp);

/**
 * Look up the domain index of a **world-coordinate** point (writing 96 bytes).
 *
 * Returns `1` = found, `0` = the graph has no domain subdivision yet, the coordinate is not finite, or the index found exceeds 256 bits.
 */
uint32_t cosmos_world_domain_of(const struct CosmosWorld *world,
                                double x,
                                double y,
                                double z,
                                uint8_t *out_index_bytes);

/**
 * Bytes per domain-index component (32) and per complete index (96).
 */
uint32_t cosmos_domain_component_bytes(void);

/**
 * Bytes in a complete domain index (96 = 3 × 32).
 */
uint32_t cosmos_domain_index_bytes(void);

/**
 * Default domain edge-length exponent (`2^80 m ≈ 1.21e24 m`).
 */
uint32_t cosmos_domain_default_edge_exp(void);

/**
 * Bring a domain frame under load/unload management. Returns `0` = success.
 *
 * Call after building the domain frame (`cosmos_frame_add_domain`) before unloading it.
 * Repeated registration is idempotent. An unknown or unregistered frame cannot be unloaded and
 * yields `COSMOS_FRAME_UNKNOWN_FRAME`.
 */
uint32_t cosmos_domain_register(struct CosmosWorld *world, uint32_t frame);

/**
 * **Unload** a domain: snapshot the authoritative state into the cache and freeze the dynamic bodies inside it.
 *
 * After unloading, the bodies inside that domain are frozen from integration and appear in the
 * arena as **empty slots** (`gen = 0`), so the host no longer reserves mirror memory for them.
 * Unload does not destroy the bodies or their cached state. If it is already unloaded it returns
 * `COSMOS_FRAME_OK` (idempotent); an unknown or unregistered frame returns
 * `COSMOS_FRAME_UNKNOWN_FRAME`.
 */
uint32_t cosmos_domain_unload(struct CosmosWorld *world,
                              uint32_t frame);

/**
 * **Load** a domain: restore the frame state and the bodies' authoritative state from the cache, and restore the body types.
 *
 * If it is already loaded it returns `0` (idempotent).
 */
uint32_t cosmos_domain_load(struct CosmosWorld *world,
                            uint32_t frame);

/**
 * Whether that domain is loaded. Returns `1` = loaded, `0` = unloaded, `-1` = that frame is not a registered domain.
 */
int32_t cosmos_domain_is_loaded(const struct CosmosWorld *world,
                                uint32_t frame);

/**
 * Number of loaded domains.
 */
uint32_t cosmos_domain_loaded_count(const struct CosmosWorld *world);

/**
 * The cosmos **timestamp** (seconds): the simulation timeline shared by the whole world.
 *
 * A domain archive records it, and reloading uses it to compute the gap.
 *
 */
int64_t cosmos_world_time(const struct CosmosWorld *world);

/**
 * Set the timeline to a given instant (aligning the epoch for an offline continuation). Returns `0` = success.
 *
 * It only changes the time label and touches no body or frame state; to "evolve the world to a given instant" use
 * [`cosmos_domain_restore_catch_up`].
 */
uint32_t cosmos_world_set_time(struct CosmosWorld *world,
                               int64_t micros);

/**
 * **Load the archive + catch up to the world's now**.
 *
 * The domain was unloaded for Δt, and reloading catches that Δt up: only the domain's bodies take part in the integration, the rest stay temporarily frozen, and
 * the world's `dt` steps the advance. The catch-up **does not advance the world clock** (it consumes the backlog).
 *
 * `out_steps` (may be null) receives the number of steps actually caught up; `out_gap` (may be null) receives the gap in seconds.
 *
 * Returns `0` = success; `1013` = the path is not absolute; `1012` = a missing or corrupt file / other IO.
 *
 */
uint32_t cosmos_domain_restore_catch_up(struct CosmosWorld *world,
                                        uint32_t frame,
                                        const uint8_t *path,
                                        uint32_t path_len,
                                        uint32_t *out_steps,
                                        int64_t *out_gap);

/**
 * Number of unloaded domains.
 */
uint32_t cosmos_domain_unloaded_count(const struct CosmosWorld *world);

/**
 * **Unload and archive** a domain to the **absolute file path** `path` ( §7).
 *
 * The path must be **absolute** (`C:\saves\dom1.mpsdom`, `/saves/dom1.mpsdom`): a relative path
 * drifts with the host's working directory, so two unloads of the same domain could land in different files. A relative path returns
 * `COSMOS_FRAME_ARCHIVE_PATH`(1013) and **changes no state**.
 *
 * A missing target directory is created automatically; the write is atomic (`.tmp` + `rename`).
 *
 * Returns `0` = success; `1013` = the path is not absolute / not valid UTF-8; `1012` = another IO failure;
 * anything else is a `COSMOS_FRAME_*` frame-graph code.
 *
 */
uint32_t cosmos_domain_archive(struct CosmosWorld *world,
                               uint32_t frame,
                               const uint8_t *path,
                               uint32_t path_len);

/**
 * Read an archive back **from an absolute file path** and restore a domain ( §7).
 *
 * The three checks are in [`CosmosWorld::domain_restore`]: the frame id must match, the frames the archive references must still be in
 * the frame graph, and the checksum must be right. Failing any one of them changes **no** world state.
 *
 * Returns `0` = success; `1013` = the path is not absolute; `1012` = a missing or corrupt file / other IO.
 *
 */
uint32_t cosmos_domain_restore(struct CosmosWorld *world,
                               uint32_t frame,
                               const uint8_t *path,
                               uint32_t path_len);

/**
 * **Read a domain archive and restore it**, reporting the full outcome.
 *
 * Increment-only sibling of [`cosmos_domain_restore`]: same arguments plus
 * `out_report`. The out pointer may be null, in which case nothing is written.
 *
 * Returns `0` = success; `1013` = path not absolute; `1012` = missing/corrupt
 * file or other IO; otherwise a `COSMOS_FRAME_*` frame-graph code.
 */
uint32_t cosmos_domain_restore_out(struct CosmosWorld *world,
                                   uint32_t frame,
                                   const uint8_t *path,
                                   uint32_t path_len,
                                   struct CosmosDomainRestoreReport *out_report);

/**
 * **Read a domain archive, restore it and catch up to "now"**, reporting the
 * full outcome.
 *
 * Increment-only sibling of [`cosmos_domain_restore_catch_up`]: it keeps that
 * entry point's `out_steps`/`out_gap` information inside `out_report` *and* adds
 * `angular_velocity_lost`, which the older pointer pair cannot express.
 *
 * Returns the same codes as [`cosmos_domain_restore_catch_up`].
 */
uint32_t cosmos_domain_restore_catch_up_out(struct CosmosWorld *world,
                                            uint32_t frame,
                                            const uint8_t *path,
                                            uint32_t path_len,
                                            struct CosmosDomainRestoreReport *out_report);

/**
 * **Save the whole world as a snapshot** to an absolute path.
 *
 * Unlike the session-level `cosmos_domain_archive`, this also stores the **body definitions** (mass, principal inertia, body type,
 * damping, `gravity_scale`) together with the **gravity sources** (n-body point sources, celestial J zonals), so
 * "save -> process exits -> a new process reads it back -> keep running" holds.
 *
 * The path must be **absolute** (same as `cosmos_domain_archive`: a relative path drifts with the working directory).
 * A missing directory is created automatically; the write is atomic.
 *
 * Returns `0` = success; `1013` = the path is not absolute; `1012` = the write failed;
 * `1015` = the world cannot be expressed by the archive format (see
 * [`COSMOS_FRAME_WORLD_UNREPRESENTABLE`]) — nothing is written in that case.
 *
 */
uint32_t cosmos_world_save(const struct CosmosWorld *world,
                           const uint8_t *path,
                           uint32_t path_len);

/**
 * **Cold start**: read a world snapshot back from an absolute path and rebuild the **whole** world.
 *
 * The semantics are "become that world", not "merge": the existing frame graph / bodies / gravity sources are cleared. Merging would produce
 * an unexplainable hybrid whenever handles collide.
 *
 * Returns `0` = success; `1013` = the path is not absolute; `1012` = the file is missing or corrupt;
 * `1014` = the archive and this program's world model are not from the same source (an unrecognised integrator ordinal / celestial id / body type, or frame ids and
 * handles that do not match).
 *
 */
uint32_t cosmos_world_load(struct CosmosWorld *world,
                           const uint8_t *path,
                           uint32_t path_len);

/**
 * Read the level ordinal a frame declares (`0..=7`); `-1` when undeclared and `-2` when the frame does not exist.
 */
int32_t cosmos_frame_level(const struct CosmosWorld *world,
                           uint32_t frame);

/**
 * Set a frame's **human-readable name** (UTF-8; the names `mps-cosmos` writes are Chinese, so callers pass UTF-8 bytes and the length is counted in bytes).
 *
 * A null `n` or `ame_len == 0` = **clear** the name ("empty name" and "no name" are the same
 * thing, see `FrameGraph::set_name`). Once written it goes to disk with the domain archive and comes back on restore
 * ( §7).
 *
 * The name **takes part in no computation**: the state stepped out before and after a rename is bit-identical.
 *
 * Returns `0` = success; `ERR_NULL_POINTER` = a null world; `ERR_INVALID_ARGUMENT` =
 * not valid UTF-8; `ERR_CAPACITY` = too long; `COSMOS_FRAME_UNKNOWN_FRAME` = no such frame.
 *
 */
uint32_t cosmos_frame_set_name(struct CosmosWorld *world,
                               uint32_t frame,
                               const uint8_t *name,
                               uint32_t name_len);

/**
 * Read the **UTF-8 byte length** of a frame's name (no NUL included).
 *
 * Returns `>= 0` = the byte count (`0` = no name); `-1` = no such frame.
 *
 * The first half of a two-pass read: ask for the length first, then allocate a buffer and call [`cosmos_frame_name_out`]. That way
 * the ABI neither has to "guess a large enough buffer" nor write half a UTF-8 code point into the caller's memory.
 *
 * **The JNI side does not expose this one separately**: `cosmosFrameName` composes the two passes internally and returns the
 * `jstring` directly. That is not an omission - the two-pass form solves a **memory management** problem of C callers (who allocates,
 * how large), while Java's `String` is managed by the JVM, and exposing it would only add a pointless round trip for the host.
 * So "no JNI" for these two entry points is a design decision, not a coverage gap.
 */
int64_t cosmos_frame_name_len(const struct CosmosWorld *world,
                              uint32_t frame);

/**
 * Write a frame's name bytes (UTF-8) into `out_name` (**no NUL is written**).
 *
 * Returns the **complete byte count** of the name regardless of whether it was actually written:
 *
 * - `out_name` non-null and `capacity >= the returned length` -> it was written;
 * - otherwise **not one byte is written**; the caller grows the buffer to the returned size and calls again (no truncated UTF-8 can appear).
 *
 * `0` = no name; `-1` = a null world or no such frame.
 */
int64_t cosmos_frame_name_out(const struct CosmosWorld *world,
                              uint32_t frame,
                              uint8_t *out_name,
                              uint32_t capacity);

/**
 * Create a **rotating** frame (a planet-fixed one) under `parent` with origin offset `(dx, dy, dz)` metres and
 *
 * a body living in such a frame receives the Coriolis force `−2ω×v` and the centrifugal force `−ω×(ω×r)` (`
 * ). The frame's orientation advances by `ω·dt`
 * on every `step`, so a replay that reproduces the same `dt` sequence lines up bit for bit.
 *
 * Returns `COSMOS_FRAME_NESTED_ROTATION` when an ancestor frame is also rotating (rejected rather than approximated).
 */
uint32_t cosmos_frame_add_child_spinning(struct CosmosWorld *world,
                                         uint32_t parent,
                                         double dx,
                                         double dy,
                                         double dz,
                                         double wx,
                                         double wy,
                                         double wz);

/**
 * Set a frame's angular velocity (`0` = stop rotating). Returns `0` = success, otherwise a `COSMOS_FRAME_*` code.
 */
uint32_t cosmos_frame_set_angular_velocity(struct CosmosWorld *world,
                                           uint32_t frame,
                                           double wx,
                                           double wy,
                                           double wz);

/**
 * Set a frame's orientation relative to its parent (quaternion `(qi, qj, qk, qw)`).
 *
 * Independent of the angular velocity: the orientation is the **current angle** and the angular velocity its rate of change. `step` advances the orientation only by the angular velocity,
 * and this entrance is for initialising a frame to some epoch angle.
 * Returns `0` = success, otherwise a `COSMOS_FRAME_*` code.
 */
uint32_t cosmos_frame_set_rotation(struct CosmosWorld *world,
                                   uint32_t frame,
                                   double qi,
                                   double qj,
                                   double qk,
                                   double qw);

/**
 * Read a frame's angular velocity relative to its parent (3×f64). Returns `1` = written, `0` = no such frame.
 */
uint32_t cosmos_frame_angular_velocity_out(const struct CosmosWorld *world,
                                           uint32_t frame,
                                           double *out_xyz);

/**
 * Register a rigid body under `frame` with the **in-frame coordinates supplied directly by the caller** (`lx, ly, lz` metres).
 *
 * This is the correct entrance for multi-scale scenes: deriving them from root-frame coordinates loses bits (`1e26 + 7e6 == 1e26`).
 * Returns `0` = success; anything else is a code from the [`COSMOS_FRAME_OK`] family.
 * `COSMOS_FRAME_UNSUPPORTED_MODE` and `COSMOS_FRAME_NESTED_ROTATION` are stable capability refusals;
 * on either result the body remains in its prior frame. Bodies in distinct frames do not collide;
 * cross-frame contact is unsupported and filtered by collision groups.
 */
uint32_t cosmos_body_assign_frame_local(struct CosmosWorld *world,
                                        uint64_t body,
                                        uint32_t frame,
                                        double lx,
                                        double ly,
                                        double lz);

/**
 * Remove a rigid body's frame scope (back to the root-frame path). Returns `1` = removed, `0` = it had none.
 */
uint32_t cosmos_body_detach_frame(struct CosmosWorld *world,
                                  uint64_t body);

/**
 * Get a rigid body's **in-frame** position (3×f64, 24 bytes); when it has no frame the root-frame position is written and 0 is returned.
 *
 * Returns `1` = in-frame coordinates were written, `0` = root-frame coordinates were written (the body has no frame).
 */
uint32_t cosmos_body_frame_local_out(const struct CosmosWorld *world,
                                     uint64_t body,
                                     double *out_xyz);

/**
 * Get the id of the frame a rigid body belongs to (1-based); returns 0 when it has no frame.
 */
uint32_t cosmos_body_frame_id(const struct CosmosWorld *world, uint64_t body);

/**
 * The current number of in-frame rigid bodies (the quantified form of `frames.is_active()`).
 */
uint32_t cosmos_world_framed_body_count(const struct CosmosWorld *world);

/**
 * Number of frames (roots included; discarded slots excluded - this module offers no removal).
 */
uint32_t cosmos_world_frame_count(const struct CosmosWorld *world);

/**
 * Displacement between two bodies, computed **in the coordinates of their nearest common ancestor** (the correct entrance for cross-scale gravity).
 *
 * Writes 3×f64 into `out_xyz`; returns `0` = success, anything else a code from the [`COSMOS_FRAME_OK`] family
 * (typically: the two bodies have different roots -> `DIFFERENT_ROOT`; either has no frame -> `UNKNOWN_FRAME`).
 */
uint32_t cosmos_separation_between_bodies(const struct CosmosWorld *world,
                                          uint64_t body_a,
                                          uint64_t body_b,
                                          double *out_xyz);

/**
 * Slots per scope entry (12). For the host to size its buffers.
 */
uint32_t cosmos_frame_scope_slots(void);

/**
 * Slots per attach entry (8).
 */
uint32_t cosmos_frame_attach_slots(void);

/**
 * Export the current frame-scope state as the **two slot runs of a v3 recording**, written into the caller's buffers.
 *
 * Pass `(null, 0, null, 0)` first to query the capacity: the high 16 bits of the return value are the scope **entry count** and
 * the low 16 bits the attach **entry count** (in cosmic scenes both are single digits to tens, so 16 bits suffice). Then allocate by
 * `entry count × cosmos_frame_scope_slots()` / `× cosmos_frame_attach_slots()`.
 *
 * Only one of the two runs may be exported (pass `n` for the other pointer to say "not wanted").
 *
 * These two runs are exactly the argument shape of `debug_recording_push_frame_scope` /
 * `debug_recording_push_frame_attach`, so the caller needs no conversion of its own.
 * For the layout see .
 */
uint32_t cosmos_world_export_frame_slots(const struct CosmosWorld *world,
                                         double *out_scopes,
                                         uint32_t out_scope_items,
                                         double *out_attaches,
                                         uint32_t out_attach_items);

/**
 * Export the **domain section** of the current frame scope (v5, ).
 *
 * A separate entrance rather than an extra parameter on [`cosmos_world_export_frame_slots`]: that entrance
 * is an **already published** ABI (both the parameter list and the return encoding are compiled into host binaries), so adding a parameter breaks it.
 *
 * - `out_domains == null` -> query only, returning the **number of domain entries**;
 * - otherwise returns `0` = success, `COSMOS_FRAME_UNKNOWN_FRAME` = the buffer is too small.
 *
 * Each entry takes `cosmos_frame_domain_slots()` f64 slots, in the same shape as
 * the arguments of `debug_recording_push_frame_domain`. **Not exporting the domain section means the recorded frames
 * lose their domain membership**, while the dynamics stay bit-identical - and that omission turns no numeric test red.
 *
 */
uint32_t cosmos_world_export_frame_domains(const struct CosmosWorld *world,
                                           double *out_domains,
                                           uint32_t out_domain_items);

/**
 * How many f64 slots one domain entry takes (the ABI form of `DOMAIN_SLOTS`).
 */
uint32_t cosmos_frame_domain_slots(void);

/**
 * **Restore** the frame scope from the two slot runs of a v3 recording (load and keep running).
 *
 * The shape of `scopes` / `attaches` matches the output of [`cosmos_world_export_frame_slots`] and
 * the arguments of `debug_recording_push_frame_*` exactly - recording it and feeding it back needs no conversion.
 *
 * The semantics are "set the state to the recorded values": existing frames are overwritten (orientation and angular velocity included), missing frames are
 * created from the topology, and in-frame bodies are found by `packed_handle`. So the caller has to run the same scene construction first to get
 * the same handles, and then call this entrance.
 *
 * Returns `0` = success; anything else is a `COSMOS_FRAME_*` code.
 */
uint32_t cosmos_world_restore_frame_slots(struct CosmosWorld *world,
                                          const double *scopes,
                                          uint32_t scope_items,
                                          const double *attaches,
                                          uint32_t attach_items);

/**
 * **The full path**: decode a whole recording blob and apply it to this world (domain section and cross-frame re-parents included).
 *
 * Why this is needed: cosmos_world_restore_frame_slots only takes the scope/attach runs (that is
 * the published ABI shape), and the domain run has to be patched in with cosmos_world_restore_frame_domains.
 * And **the only path that gets all the information in one go** is `frame_replay::decode_recording` - it parses
 * the frame header, the magic and each frame's four sections (event/scope/attach/domain). It used to have **no C ABI exit at all**,
 * so an external host had to take the shortcut, and the most natural usage, "record it and feed it straight back", meant stitching three calls together.
 *
 * `blob` is the f64 slots exported by a recording (the output of debug_recording_export). `blob_items` is
 * the **slot count**, not a byte count.
 *
 * Returns `0` = success; COSMOS_FRAME_NON_FINITE = the blob is corrupt;
 * COSMOS_FRAME_UNKNOWN_FRAME = the topology does not connect (a parent frame does not exist, etc.).
 *
 * The semantics are "apply frame by frame in recording order": when the same frame id appears in a later recording, the later one wins -
 * consistent with `restore_frame`'s "set to the recorded values".
 *
 */
uint32_t cosmos_world_restore_recording(struct CosmosWorld *world,
                                        const double *blob,
                                        uint32_t blob_items);

/**
 * How many frames a recording blob holds (for allocation and validation; `0` = the blob is too short or corrupt).
 *
 * Used together with [cosmos_world_restore_recording]: the host asks for the frame count first and then decides whether it is worth
 * taking the full path (with many frames it is slower than the raw-slot path, because it parses four sections per frame).
 */
uint32_t cosmos_recording_frame_count(const double *blob,
                                      uint32_t blob_items);

/**
 * Restore frames' domain membership from a **raw domain run** (v5,  §7).
 *
 * Why no extra parameter on `cosmos_world_restore_frame_slots`: that entrance is an **already published**
 * ABI and adding a parameter breaks it. The domain run gets this separate entrance.
 *
 * **Not calling it raises no error** - the replayed world simply loses `Frame::domain()` while the dynamics stay bit-identical.
 * A real recording through `decode_recording` carries the domain table; a host doing "record it and feed it straight back" must add it
 * explicitly.
 *
 * `domain_items` is the **entry count** (not the slot count), with `cosmos_frame_domain_slots()` slots per entry.
 * Returns `0` = success; `COSMOS_FRAME_NON_FINITE` = a corrupt slot (a non-integer half, etc.).
 *
 */
uint32_t cosmos_world_restore_frame_domains(struct CosmosWorld *world,
                                            const double *domains,
                                            uint32_t domain_items);

/**
 * Build other star systems inside the Milky Way from the built-in star catalogue (`Star` frames plus their own `Sector` frames).
 *
 * `galaxy`: the Milky Way frame. Passing `0` means **there is none** and this entrance builds a
 * `Universe -> Domain -> Galaxy` skeleton itself; a non-zero value is reused (usually the solar system's, to avoid
 * two Milky Ways).
 *
 * Returns the number of `Star` frames created successfully (a failure returns `ERR_*`). `0` could also mean "the catalogue is empty" -
 * that is a compile-time constant, so it cannot happen in practice.
 *
 * # Why a count instead of an output array
 *
 * Frame ids can be enumerated afterwards with [`cosmos_frame_child_count`] / [`cosmos_frame_child_at`],
 * or looked up by name ([`cosmos_frame_by_name`]). Giving every entrance an output pointer would bloat the ABI
 * surface, while the only thing actually needed, "how many were built", is satisfied by one count.
 */
uint32_t cosmos_world_build_nearby_stars(struct CosmosWorld *world,
                                         uint64_t galaxy);

/**
 * Register the catalogue's stars as gravity sources. `n` = register only the nearest `n`; passing `0` means **all**.
 *
 * Returns how many were registered. Note this requires [`cosmos_world_build_nearby_stars`] to have been called first
 * - sources without a frame are skipped.
 *
 * `n` exists because **the number of gravity sources directly sets the per-step cost**: 29 stars would make a "one ship only"
 * scene evaluate dozens of gravities per step, while most scenes only care about the nearest one.
 */
uint32_t cosmos_world_register_stellar_gravity(struct CosmosWorld *world,
                                               uint32_t n);

/**
 * Build `Planet` frames from the built-in exoplanet data (each under its host star's frame).
 *
 * Returns the number of `Planet` frames created successfully. A planet whose host star frame does not exist is skipped - so
 * [`cosmos_world_build_nearby_stars`].
 */
uint32_t cosmos_world_build_exoplanets(struct CosmosWorld *world);

/**
 * Register exoplanets as gravity sources (those with an unknown `mass_earth` are skipped). Returns how many were registered.
 *
 * Requires [`cosmos_world_build_exoplanets`] to have been called first.
 */
uint32_t cosmos_world_register_exoplanet_gravity(struct CosmosWorld *world);

/**
 * The centre-of-mass position of a celestial gravity source in the **root frame**. Returns `1` = success, `0` = failure.
 *
 * Why it is needed: the meaning of [`CelestialSource::position`] depends on `frame` - declaring a frame
 * means **in-frame** coordinates. To get "where is this star in the root frame" one must convert through the frame graph, i.e. go through
 * this entrance. `index` is in `0..cosmos_world_celestial_count()`.
 *
 * The position is written into `out` (3 `f64`s, `x y z`).
 */
uint32_t cosmos_world_celestial_root_position(const struct CosmosWorld *world,
                                              uint32_t index,
                                              double *out);

/**
 * Look a frame up **by name**, returning its frame id (`>= 1`); `0` = not found.
 *
 * The name is the natural key between the host and the data layer: the built-in star catalogue uses star names, exoplanets use planet names and star systems use
 * a sector index. With it the `build_*` entrances need no handle arrays and the host need not walk the frame tree itself.
 *
 * Duplicate names return the **first** match; use iteration for all of them. A null `name` or `name_len == 0` returns `0`
 * (an empty name is not a key - an empty string and null mean the same in `cosmos_frame_set_name`).
 */
uint32_t cosmos_frame_by_name(const struct CosmosWorld *world,
                              const uint8_t *name,
                              uint32_t name_len);

/**
 * The number of celestial gravity sources (`0..count` is the valid `index` range of the most recent
 * `cosmos_world_celestial_root_position`).
 */
uint32_t cosmos_world_celestial_count(const struct CosmosWorld *world);

/**
 * Validates a belt description without creating anything. Returns 0 when it is usable, or
 * [`COSMOS_SPEC_INVALID`].
 */
uint32_t cosmos_belt_validate(const struct CosmosBeltSpec *spec);

/**
 * Derives the `index`-th body of a belt. The same index always yields the same body.
 */
uint32_t cosmos_belt_particle(const struct CosmosBeltSpec *spec,
                              uint64_t index,
                              struct CosmosBeltParticle *out);

/**
 * Deterministic near-field sample: draws `budget` candidates and keeps those inside `radius_m`
 * of `(x, y, z)` **expressed in `frame`**, which must be the belt's parent.
 *
 * This is a sample, not an enumeration: the cost is `budget`, not the population. Writes at
 * most `capacity` entries and stores how many were written in `written`; returns
 * [`COSMOS_SPEC_TRUNCATED`] when there were more hits than `capacity`.
 *
 * `budget` is clamped to [`crate::belt::MPS_COSMOS_MAX_NEAR_BUDGET`] (65536) and to the belt's population
 * before anything is derived, and every index is drawn at most once per call: a `u32::MAX`
 * budget is a bounded amount of work, not a hang, and the returned entries are distinct bodies.
 */
uint32_t cosmos_belt_particles_near(const struct CosmosBeltSpec *spec,
                                    uint32_t frame,
                                    double x,
                                    double y,
                                    double z,
                                    double radius_m,
                                    uint32_t budget,
                                    struct CosmosBeltParticle *out,
                                    uint32_t capacity,
                                    uint32_t *written);

/**
 * Builds a barycentre and a stellar-system frame from `count` stars under `parent`.
 *
 * Writes the two frame handles to `out_barycenter` / `out_system` and returns 0. The system
 * frame's origin is the barycentre, so a P-type planet attaches there with a zero origin.
 */
uint32_t cosmos_star_system_build(struct CosmosWorld *world,
                                  uint32_t parent,
                                  double mu,
                                  const struct CosmosStarSpec *stars,
                                  uint32_t count,
                                  uint32_t *out_barycenter,
                                  uint32_t *out_system);

/**
 * Where star `index` of that description sits **relative to the barycentre**, which is the
 * origin to pass to [`cosmos_star_system_attach_planet`] for an S-type planet.
 *
 * A pure computation from the same description the build used, so the host does not have to
 * reproduce the mass weighting (or get it wrong) to place a planet on a star.
 */
uint32_t cosmos_star_system_star_position(double mu,
                                          const struct CosmosStarSpec *stars,
                                          uint32_t count,
                                          uint32_t index,
                                          struct CosmosStarAnchor *out);

/**
 * Creates a planet frame under the stellar-system frame `system`, with its origin at
 * `(x, y, z)` in that frame.
 *
 * Pass the zero vector for a P-type planet (orbits the barycentre) or the value from
 * [`cosmos_star_system_star_position`] for an S-type one (orbits that star). Writes the new
 * frame handle to `out_planet` and returns 0.
 */
uint32_t cosmos_star_system_attach_planet(struct CosmosWorld *world,
                                          uint32_t system,
                                          double x,
                                          double y,
                                          double z,
                                          uint32_t *out_planet);

/**
 * Attaches an **exact anchor** to a frame, in the self-describing encoding of
 * [`crate::storage::StoredCoord`].
 *
 * The anchor is archive-only state: the frame's f64 origin stays authoritative for every
 * computation and for physics, and this value exists so a save file can keep a galaxy
 * catalogue position that f64 cannot hold. Pass the bytes produced by the same encoding the
 * archive uses (tag byte + payload); the length must be exact.
 */
uint32_t cosmos_frame_set_exact_anchor(struct CosmosWorld *world,
                                       uint32_t frame,
                                       const uint8_t *bytes,
                                       uint32_t len);

/**
 * Writes the exact anchor attached to `frame`, in the same encoding
 * [`cosmos_frame_set_exact_anchor`] takes. Returns the number of bytes written in `written`,
 * or 0 in `written` when the frame has no anchor (which is not an error).
 */
uint32_t cosmos_frame_exact_anchor_out(const struct CosmosWorld *world,
                                       uint32_t frame,
                                       uint8_t *out,
                                       uint32_t capacity,
                                       uint32_t *written);

/**
 * Declares what a body is. The declaration is independent of its frame and is **not** rejected
 * when the frame disagrees (see `crate::body_role`); use the returned status only for a body
 * that does not exist.
 */
uint32_t cosmos_body_set_class(struct CosmosWorld *world,
                               uint64_t body,
                               uint32_t tag,
                               uint32_t frame,
                               int32_t star);

/**
 * Reads back the declaration written by [`cosmos_body_set_class`]. Returns `1` when the body has
 * a class (and fills the outs), `0` when it has none, or a status code on failure.
 */
uint32_t cosmos_body_class_out(const struct CosmosWorld *world,
                               uint64_t body,
                               uint32_t *out_tag,
                               uint32_t *out_frame,
                               int32_t *out_star);

/**
 * Number of rigid bodies of **any** type currently in the world (`0` for a null world).
 *
 * [`cosmos_world_dynamic_body_count`] counts only the dynamic ones; this is the companion of
 * [`cosmos_world_remove_body`], whose effect is visible here whichever body type was removed
 * (removing a fixed gravity source leaves the dynamic count unchanged).
 */
uint32_t cosmos_world_body_count(const struct CosmosWorld *world);

/**
 * Remove a rigid body and every trace of it (`1` = removed, `0` = refused).
 *
 * The teardown is [`crate::CosmosWorld::remove_body`], documented step by step there; in
 * short: the Rapier body, the frame scope (in-frame state, declared body class, framed-handle
 * list), its n-body point mass, its radio reflector, its flight controller, the per-slot
 * perturbation / Kahan / arena-command tables, its entry in any unloaded domain's cache, and
 * finally a re-flush of the shared arena so the host's zero-copy reader sees the removal
 * **without waiting for a step** (the slots compact, the header body count drops, and the
 * vacated slot either carries the body that moved up into it or is generation 0, which is
 * what a host reads as an empty slot).
 *
 * Refusal is never a panic and never a silent success: `0` is returned and the thread-local
 * error slot carries
 * - `ERR_NOT_FOUND` when `body` is not a live body — already removed, an out-of-range packed
 *   value, or the `0` failure sentinel;
 * - `ERR_NULL_POINTER` when `world` is null.
 *
 * It does not touch the timeline, the domain registry, the celestial sources or the world's
 * configuration: removing one body is not a scene reset. Removing a body that another body's
 * in-frame state referred to does not rewrite that other body's coordinates — the frame graph
 * keeps frames, not bodies, as its anchors.
 *
 * New symbol (v5); no published signature changed.
 */
uint8_t cosmos_world_remove_body(struct CosmosWorld *world, uint64_t body);

/**
 * Attach a flight controller to `body`, replacing any controller already there.
 *
 * The controller owns the rotor description, the rotor speed, the reference area, the
 * timestep, the station count, the constant air density and the constant gravity of
 * [`CosmosFlightConfig`], plus the pilot controls and a step counter; the body supplies
 * position, velocity and mass, which are read fresh on every call (nothing is cached, so
 * nothing can go stale).
 *
 * Returns `0` (`ERR_OK`) on success, `ERR_NULL_POINTER` for a null `world` or `config`,
 * `ERR_NOT_FOUND` when `body` is not a live body, and `ERR_INVALID_ARGUMENT` when the
 * configuration is outside the flight model's domain (`FlightConfig::valid`: valid rotor
 * parameters, `rotor_omega > 0`, `dt > 0`, `stations >= 2`, `flat_plate_area >= 0`,
 * `tail_boom > 0`, `air_density > 0`, everything finite). A refused configuration stores
 * nothing.
 *
 * The new controller starts with **zeroed pilot inputs**, i.e. throttle 0, i.e. a stopped
 * rotor — and the blade-element model refuses a non-positive rotor speed, so
 * [`cosmos_flight_evaluate`] and [`cosmos_flight_step`] refuse the body until
 * [`cosmos_flight_set_controls`] sets a throttle. That is the layer's real behaviour, not a
 * bug hidden by a default that would silently start a burn.
 *
 * It does not dispose a controller when the body is later removed — that is
 * [`cosmos_world_remove_body`]'s job, and it does it.
 */
uint32_t cosmos_flight_controller_create(struct CosmosWorld *world,
                                         uint64_t body,
                                         const struct CosmosFlightConfig *config);

/**
 * Dispose the flight controller attached to `body`.
 *
 * Returns `0` (`ERR_OK`) when a controller was dropped, `ERR_NOT_FOUND` when the body had
 * none (an unknown handle included — a controller is per body, so a stale handle cannot have
 * one either), `ERR_NULL_POINTER` for a null `world`.
 *
 * Disposing stops the burn exactly as far as this layer has a burn: after it,
 * [`cosmos_flight_step`] refuses the body and the world's own integrators are the only thing
 * left moving it. The body itself is not touched or removed.
 */
uint32_t cosmos_flight_controller_destroy(struct CosmosWorld *world, uint64_t body);

/**
 * `1` when `body` has a flight controller, `0` otherwise (including a null world or an
 * unknown handle). Not an error: absence is the answer.
 */
uint32_t cosmos_flight_controller_exists(const struct CosmosWorld *world, uint64_t body);

/**
 * Set the four pilot channels plus the throttle of the controller bound to `body`.
 *
 * Returns `0` (`ERR_OK`), `ERR_NULL_POINTER`, `ERR_NOT_FOUND` (no controller for that body)
 * or `ERR_INVALID_ARGUMENT` (a channel is not finite; nothing is written).
 *
 * The values are stored, not applied: the burn happens on the next
 * [`cosmos_flight_step`], and [`cosmos_flight_evaluate`] sees them immediately.
 */
uint32_t cosmos_flight_set_controls(struct CosmosWorld *world,
                                    uint64_t body,
                                    const struct CosmosFlightControls *controls);

/**
 * Read back the pilot controls the controller of `body` currently holds.
 *
 * Returns `0` (`ERR_OK`) when the out was filled, `ERR_NULL_POINTER`, `ERR_NOT_FOUND` (no
 * controller for that body).
 */
uint32_t cosmos_flight_controls_out(const struct CosmosWorld *world,
                                    uint64_t body,
                                    struct CosmosFlightControls *out);

/**
 * Evaluate the controller of `body` at the body's **current** state without advancing it.
 *
 * This is `total_forces_and_moments`: the total world-frame force (rotors + airframe drag +
 * gravity), the body-frame moment, the resulting acceleration, the main-rotor thrust and
 * reaction torque, the induced velocity and the power total. It answers "what is the
 * aircraft doing right now" and costs one blade-element sweep; nothing is integrated and
 * nothing is stored.
 *
 * Returns `0` (`ERR_OK`) when the out was filled, `ERR_NULL_POINTER`, `ERR_NOT_FOUND` (a
 * handle with no controller), or `ERR_INVALID_ARGUMENT` when the flight model refuses the
 * current state — a zero-mass body (Rapier reports `0` for a fixed body), a **stopped
 * rotor** (throttle `0` makes the applied angular speed zero and the blade-element model
 * refuses a non-positive speed), a density the rotor model cannot divide by, or a
 * configuration that has left the model's domain.
 */
uint32_t cosmos_flight_evaluate(const struct CosmosWorld *world,
                                uint64_t body,
                                struct CosmosFlightReport *out);

/**
 * Advance the body flown by its controller `steps` times and report the **last** step.
 *
 * `steps` must be at least 1 (a zero would advance nothing and report a stale state, which
 * is why it is refused rather than treated as a query — [`cosmos_flight_evaluate`] is the
 * query). The body is moved by `simulate_one_step`: semi-implicit Euler on the linear
 * channels and the body-frame Euler equation on the angular ones, with the attitude advanced
 * by the full scaled-axis increment. The counter in the report is monotonic.
 *
 * Returns `0` (`ERR_OK`), `ERR_NULL_POINTER`, `ERR_NOT_FOUND` (a handle with no controller),
 * `ERR_INVALID_ARGUMENT` (`steps == 0`, or the model refuses a step — a stopped rotor
 * included; the body is then left at the last successful step).
 *
 * **What it does not do**: it does not touch the world's clock, its timestamp, the shared
 * arena, or any other body. It also does not fly a body that is inside a frame scope
 * correctly: such a body's authoritative coordinates live in the frame graph and are
 * advanced by the frame path, which overwrites the Rapier translation this entry writes.
 */
uint32_t cosmos_flight_step(struct CosmosWorld *world,
                            uint64_t body,
                            uint32_t steps,
                            struct CosmosFlightReport *out);

/**
 * Solve the hover trim for the controller of `body` and write the answer out.
 *
 * Hover means: zero horizontal velocity, zero angular velocity, body level. The unknowns are
 * the main-rotor collective with the throttle held at 1, and the **lateral cyclic**, which
 * cancels the tail rotor's sideways force; the yaw moment itself is already balanced because
 * the model derives the anti-torque thrust from the main-rotor torque and the tail boom. The
 * solver is [`crate::flight::Trimmer::trim`], Newton–Raphson with a central-difference
 * Jacobian and a damped Gauss–Newton step.
 *
 * `mass` (kg) and `altitude` (m) are **inputs**: the Rust solver takes the aircraft's mass
 * from the caller (it does not read it off the body), because "what collective holds *this*
 * mass" is a question about the aircraft, not about where it currently is. `altitude` only
 * selects the density in the environment model, and this controller's is constant, so the
 * altitude's only role is the convergence report's own bookkeeping.
 *
 * The result is **not applied**: [ `CosmosFlightTrim` ] is a proposal. Copy it into
 * [`cosmos_flight_set_controls`] to fly it.
 *
 * Returns `0` (`ERR_OK`) when the answer is inside the solver's own tolerance,
 * `ERR_NULL_POINTER`, `ERR_NOT_FOUND` (no controller), `ERR_INVALID_ARGUMENT` (a non-finite /
 * non-positive mass or altitude — the solver's `BadInputs`), or `ERR_UNSUPPORTED`:
 *
 * - **the solver gave up**: `Trimmer::trim` returns `Ok` with its last iterate when the
 *   60-iteration budget runs out, so this entry compares the reported residual against the
 *   solver's own stop tolerance ([`crate::flight::trim_converged`]) instead of reporting
 *   "converged" for "answered". The out-struct is still filled — it is the best answer found,
 *   with its residual — and nothing is applied;
 * - or the rotor cannot hold this target (`Infeasible`).
 *
 * **Why this used to answer `ERR_UNSUPPORTED`** — the anti-torque thrust was derived by dividing
 * the main-rotor torque by the *tail rotor radius* instead of by the tail boom, which turned a
 * few hundred N·m into a multi-kN lateral force no collective could cancel, and the trim landed
 * at a residual of a few m/s². With the force derived from the boom (`tail_boom`) and applied at
 * the boom, a hover trim on a real airframe converges and this entry answers `ERR_OK`.
 */
uint32_t cosmos_flight_trim_hover(const struct CosmosWorld *world,
                                  uint64_t body,
                                  double altitude,
                                  double mass,
                                  struct CosmosFlightTrim *out);

/**
 * Solve a steady level-flight trim for the controller of `body` and write the answer out.
 *
 * Level flight means wings-level forward flight at `airspeed` (m/s) and `altitude` (m). The
 * unknowns are the collective, the longitudinal cyclic and the throttle. Everything else is
 * identical to [`cosmos_flight_trim_hover`]: the answer is a proposal, `mass` is an input,
 * `ERR_UNSUPPORTED` also means "the solver's best answer is above its own tolerance", and the
 * same status codes apply (`ERR_INVALID_ARGUMENT` additionally covers a zero airspeed, which
 * is not a level-flight trim).
 */
uint32_t cosmos_flight_trim_level(const struct CosmosWorld *world,
                                  uint64_t body,
                                  double airspeed,
                                  double altitude,
                                  double mass,
                                  struct CosmosFlightTrim *out);

/**
 * Store the airframe's **principal inertia** on the flight controller of `body` (additive symbol).
 *
 * The trim solver needs a principal inertia to turn the body-frame moment the flight
 * model reports into the angular acceleration its `residual_angular` is expressed in,
 * and [`CosmosFlightConfig`] cannot carry one (its layout is published and fixed). Until
 * this entry existed the solver therefore *estimated* it from the only dimension every
 * rotorcraft configuration carries — the main-rotor radius `R` — as a uniform thin disc
 * (`I_xx = I_yy = m*R^2/4`, `I_zz = m*R^2/2`, see
 * [`crate::flight::airframe_principal_inertia`]). That estimate is proportional, so a
 * host whose body has a different mass distribution got a residual off by the same
 * factor. This entry is how the host injects the real tensor.
 *
 * `ix`, `iy`, `iz` are the principal moments in kg*m^2 on the body axes: `x` roll, `y`
 * pitch, `z` yaw. **Every component must be finite and strictly positive** — a principal
 * tensor is divided into a moment per axis, so a zero or negative axis is not a usable
 * inertia. The value is stored on the controller of `body`; it is runtime state (like
 * the pilot controls and the step counter), so it is not written into a world archive.
 *
 * What it changes: the `residual_angular` of **level-flight trims**
 * ([`cosmos_flight_trim_level`]) and of the trim solver [`crate::flight::Trimmer`] is now
 * `|I^-1 * moment_body|` against this tensor instead of against the estimate; for the same
 * moment an airframe with four times the inertia reports a quarter of the residual. A
 * hover trim reports a zero angular residual by construction and does not consume it.
 * [`cosmos_flight_principal_inertia_out`] reads back the value in effect.
 *
 * Returns `0` (`ERR_OK`) on success, `ERR_NULL_POINTER` for a null `world`,
 * `ERR_NOT_FOUND` when `body` has no flight controller (attach one with
 * [`cosmos_flight_controller_create`] first), and `ERR_INVALID_ARGUMENT` when a
 * component is not finite or not strictly positive (nothing is stored).
 */
uint32_t cosmos_flight_set_principal_inertia(struct CosmosWorld *world,
                                             uint64_t body,
                                             double ix,
                                             double iy,
                                             double iz);

/**
 * Drop the principal-inertia override of `body`'s flight controller, returning the trim
 * solver to the thin-disc estimate (additive symbol).
 *
 * This is the inverse of [`cosmos_flight_set_principal_inertia`]: after it,
 * [`cosmos_flight_trim_level`]'s `residual_angular` is divided by
 * [`crate::flight::airframe_principal_inertia`]'s estimate again, and
 * [`cosmos_flight_principal_inertia_out`] answers that estimate.
 *
 * Returns `0` (`ERR_OK`) when the controller of `body` now holds no override — including
 * a controller that held none already (clearing is idempotent, not an error),
 * `ERR_NULL_POINTER` for a null `world`, and `ERR_NOT_FOUND` when `body` has no flight
 * controller.
 */
uint32_t cosmos_flight_clear_principal_inertia(struct CosmosWorld *world, uint64_t body);

/**
 * Read the principal inertia **in effect** for `body`'s flight controller (additive
 * symbol): the override when one was stored with
 * [`cosmos_flight_set_principal_inertia`], otherwise the thin-disc estimate.
 *
 * `out` must point at **3 writable `f64`s**, filled `x` roll, `y` pitch, `z` yaw (kg*m^2).
 * The failure answer is `0` with the thread-local error slot set; the success answer is
 * `3`, the number of `f64`s written — deliberately not `ERR_OK`, so a host can tell
 * "three values" from "no values" from the return alone.
 *
 * Failures: `ERR_NULL_POINTER` for a null `world` or `out`; `ERR_NOT_FOUND` when `body`
 * has no flight controller; and `ERR_INVALID_ARGUMENT` when the controller exists but no
 * inertia is in effect — no override is stored **and** the estimate is unavailable
 * because the body's mass is not positive (Rapier reports `0` for a fixed body) or the
 * configured main-rotor radius cannot support one. The out buffer is left untouched on
 * every failure.
 */
uint32_t cosmos_flight_principal_inertia_out(const struct CosmosWorld *world,
                                             uint64_t body,
                                             double *out);

/**
 * In-frame velocity after the Hohmann departure burn.
 *
 * `velocity` is the ship's current in-frame tangential velocity. The departure
 * delta-v is taken from `hohmann_transfer` and applied along that velocity.
 * The result is written to `out` and is not applied to any rigid body; the
 * caller writes it with the existing velocity setter. This entry does not
 * detect periapsis or fire the burn.
 *
 * Returns `0` (`ERR_OK`) on success. `ERR_NULL_POINTER` when `out` is null.
 * `ERR_INVALID_ARGUMENT` when `mu`, `radius1`, or `radius2` is not a finite
 * positive value, or when `velocity` is zero or non-finite (no direction is
 * guessed). `out` is left untouched on failure.
 */
uint32_t cosmos_hohmann_departure_velocity(double mu,
                                           double radius1,
                                           double radius2,
                                           struct Vec3 velocity,
                                           struct Vec3 *out);

/**
 * One finite-burn step: new mass and the velocity increment, not a new body velocity.
 *
 * Propellant use, thrust and `delta_v` follow [`crate::flight::dynamics::rocket_burn_step`].
 * Nothing is written onto a rigid body; the caller applies `out_delta_v` itself.
 *
 * Returns `0` (`ERR_OK`) on success. `ERR_NULL_POINTER` when either output pointer
 * is null. `ERR_INVALID_ARGUMENT` when the burn inputs are rejected (non-finite
 * values, dry mass above the current mass or negative, negative flow or specific
 * impulse, `dt` not strictly positive, or a zero thrust direction). Neither output
 * is written on failure.
 */
uint32_t cosmos_rocket_burn_step(double mass,
                                 double dry_mass,
                                 double specific_impulse,
                                 double mass_flow,
                                 struct Vec3 thrust_direction,
                                 double dt,
                                 double *out_mass,
                                 struct Vec3 *out_delta_v);

/**
 * Apply one finite burn onto a rigid body and report the resulting mass.
 *
 * `body` is the packed handle returned by `cosmos_world_insert_body`. Mass,
 * specific impulse, flow, direction and `dt` are forwarded to
 * [`CosmosWorld::apply_body_burn`], which writes the new mass and the new
 * linear velocity. The new mass is also written to `out_mass`.
 *
 * Returns `0` (`ERR_OK`) on success. `ERR_NULL_POINTER` when `world` or
 * `out_mass` is null. `ERR_NOT_FOUND` when the packed handle does not name a
 * body. `ERR_INVALID_ARGUMENT` when the burn inputs are rejected. `out_mass`
 * is left untouched on every failure.
 */
uint32_t cosmos_apply_body_burn(struct CosmosWorld *world,
                                uint64_t body,
                                double dry_mass,
                                double isp,
                                double mass_flow,
                                struct Vec3 direction,
                                double dt,
                                double *out_mass);

/**
 * Mean motion `n = sqrt(GM / a³)` (rad/s) of a two-body orbit.
 *
 * The C ABI exit of [`crate::orbit_diagnostics::mean_motion`]: the same value
 * the internal function returns, with the failure case reported through
 * `ERR_INVALID_ARGUMENT` instead of the internal `0` sentinel.
 *
 * Returns `0` (`ERR_OK`) on success, writing `n` to `out`. `ERR_INVALID_ARGUMENT`
 * when `gm` or `semi_major_axis` is not finite and positive.
 */
uint32_t cosmos_mean_motion(double gm, double semi_major_axis, double *out);

/**
 * Ratio of the Keplerian mean motions of two orbits, `n1/n2`.
 * Commensurability suggests a resonance candidate. Confirming resonance
 * requires additional dynamical evidence such as resonant-angle libration.
 *
 * The C ABI exit of [`crate::orbit_diagnostics::mean_motion_ratio`].
 *
 * Returns `0` (`ERR_OK`) on success, writing the ratio to `out`.
 * `ERR_INVALID_ARGUMENT` when any of the four inputs is not finite and positive.
 */
uint32_t cosmos_mean_motion_ratio(double gm1,
                                  double semi_major_axis1,
                                  double gm2,
                                  double semi_major_axis2,
                                  double *out);

/**
 * Laplace-Runge-Lenz (eccentricity) vector `e_vec = (v × h)/GM − r̂` with
 * `h = r × v` the specific angular momentum; its magnitude is the eccentricity
 * and it points towards periapsis.
 *
 * The C ABI exit of [`crate::orbit_diagnostics::eccentricity_vector`]. The
 * position / velocity components are relative to the primary in metres and m/s
 * in one inertial basis. Vector components rotate with that basis.
 *
 * Returns `0` (`ERR_OK`) on success, writing the vector to `out`.
 * `ERR_INVALID_ARGUMENT` when `gm` is not finite and positive, or any position
 * or velocity component is not finite. A degenerate state with no angular
 * momentum (`h = 0`, a purely radial orbit) is **not** an error: the internal
 * function answers the zero vector for it and that zero vector is what `out`
 * receives.
 */
uint32_t cosmos_eccentricity_vector(double position_x,
                                    double position_y,
                                    double position_z,
                                    double velocity_x,
                                    double velocity_y,
                                    double velocity_z,
                                    double gm,
                                    struct Vec3 *out);

/**
 * Legacy Kozai-Lidov timescale proxy (s), retained for compatibility,
 * `P_KL = (2/(3π)) · ((M1+M3)/M3) · (a_out/a_in)³ · (1−e_out²)^{3/2} · P_out`.
 *
 * The C ABI exit of [`crate::orbit_diagnostics::kozai_period`].
 * Its `a_out^4.5` scaling differs from the quadrupole secular-timescale law.
 * It assumes a dominant tertiary and omits the inner companion mass,
 * stability and inclination checks. Use only as a legacy diagnostic proxy.
 *
 * Returns `0` (`ERR_OK`) on success, writing the period to `out`.
 * `ERR_INVALID_ARGUMENT` when a semi-major axis or a mass is not finite and
 * positive, or `outer_eccentricity` is not finite and inside `[0, 1)` — the
 * internal function answers `0` for those, which would read as a zero-length
 * cycle rather than as a rejected query.
 */
uint32_t cosmos_kozai_period(double inner_semi_major_axis,
                             double outer_semi_major_axis,
                             double outer_eccentricity,
                             double primary_mass,
                             double tertiary_mass,
                             double *out);

/**
 * Roche limit report for a rigid body in this world — the world-side wrapper
 * of [`CosmosWorld::roche_limit_for`], the criterion complementary to
 * [`cosmos_hill_radius_for`]: the Roche limit is the distance at which a
 * satellite is torn apart by the primary's tides.
 *
 * The primary's data comes from the body registered by
 * `cosmos_world_set_central_body` (its `equatorial_radius` and `gm` fix the
 * primary's mean density); `secondary_density` (kg/m³) is the satellite's
 * density and must come from the caller, since a `RigidBody` carries none. The
 * orbital distance is the body's current distance to the central body's centre
 * of mass. The four fields of `RocheLimitReport` are written to `out`.
 *
 * Returns `0` (`ERR_OK`) on success. `ERR_NULL_POINTER` when `world` is null.
 * `ERR_INVALID_ARGUMENT` when the handle is stale, `secondary_density` is not
 * finite and positive, or no usable central body is registered.
 * `ERR_NOT_FOUND` when the packed handle names no body. `out` is left
 * untouched on every failure.
 *
 * # Safety
 * `world` may be null (answered with `ERR_NULL_POINTER`); otherwise it must be
 * a pointer produced by `cosmos_world_create`. `out` may be null (the caller
 * does not need the report) or point at room for one `RocheLimitReport`.
 */
uint32_t cosmos_roche_limit_for(const struct CosmosWorld *world,
                                uint64_t body,
                                double secondary_density,
                                struct RocheLimitReport *out);

#ifdef __cplusplus
}  // extern "C"
#endif  // __cplusplus

#endif  /* COSMOS_H */
