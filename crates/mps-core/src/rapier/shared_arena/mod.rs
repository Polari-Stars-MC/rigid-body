//! Shared-memory physics arena — zero-JNI data access from Java.
//!
//! This module is the **adapter**: the arena protocol itself (header wire
//! format, command ring, segmented layout, slot bookkeeping) lives in
//! [`mps_arena`], because the workspace ships two arenas that speak one
//! protocol.  What stays here is everything that is rapier-typed: the payload
//! writers that read `RigidBodySet` / `ColliderSet` / `ForceReport`, and the
//! `world_*arena*` C entries in [`crate::rapier::world`] that publish it.
//!
//! ```text
//! mps_arena::Arena            protocol: header, command ring, event ring,
//!   │                         segments, body/collider slot writers
//!   └── SharedPhysicsArena     this module: `new` + the rapier payload
//!         │                    (`Deref` forwards the protocol methods, so
//!         │                    every existing call site is unchanged)
//!         └── world.inner.shared_arena
//! ```
//!
//! `c_abi` holds the *declaration* half: cbindgen reads source text and does
//! not follow a re-export out of another crate, so the items that appear in the
//! published `rigid_body.h` (`CommandType`, `CMD_ARG_COUNT`,
//! `QUAT_NORM_TOLERANCE`) are declared there and pinned to `mps-arena`'s
//! canonical table by compile-time assertions.
//!
//! ## Motivation
//!
//! Traditional JNI/FFM physics requires one native call per read (get position,
//! get velocity, get event) and one call per write (add force, set pose).  For
//! 100 bodies this is 200+ JNI calls per frame — ~20 µs overhead just crossing
//! the FFI boundary.
//!
//! The shared arena eliminates this entirely:
//!
//! ```text
//! Before (JNI-per-operation):
//!   Java → JNI → Rust  (×200 per frame)  = 20 µs overhead
//!
//! After (shared arena):
//!   Java reads arena directly   (×200, in pure Java)  = 0.05 µs
//!   Java writes commands to ring (×100, in pure Java)  = 0.03 µs
//!   world_step signals Rust      (×1, JNI)             = 0.10 µs
//! ```
//!
//! **160× faster** per-frame data exchange.
//!
//! ## Architecture
//!
//! ```text
//! ┌─────────────────── Rust (this module) ──────────────────┐
//! │ SharedPhysicsArena                                       │
//! │   header:    version, body_count, collider_count, flags  │
//! │   body_slots: [BodySlot; N]          ← written by Rust  │
//! │   cmd_queue:  lock-free SPSC ring    ← read by Rust     │
//! │   event_ring: lock-free SPSC ring    ← written by Rust  │
//! │                                                          │
//! │ world_step:                                              │
//! │   1. drain cmd_queue  → apply forces / set poses         │
//! │   2. pipeline.step()  → Rapier physics                   │
//! │   3. flush body_slots ← write latest state               │
//! │   4. flush event_ring ← write collision/contact events   │
//! └──────────────────────────────────────────────────────────┘
//!         ↑ memory-mapped (mmap / Box::leak + DirectByteBuffer)
//!         ↓
//! ┌─────────────────── Java (MemorySegment) ─────────────────┐
//! │ SharedPhysicsArena arena =                                │
//! │   SharedPhysicsArena.map(arenaPtr, arenaSize);            │
//! │                                                           │
//! │ // READ (zero JNI):                                       │
//! │ double[] pos = arena.readBodyPosition(bodyIndex);         │
//! │ CollisionEvent[] events = arena.readEvents();             │
//! │                                                           │
//! │ // WRITE (zero JNI):                                      │
//! │ arena.commandAddForce(bodyIndex, fx, fy, fz);             │
//! │ arena.commandSetPose(bodyIndex, x, y, z, qx, qy, qz, qw); │
//! │                                                           │
//! │ // COMMIT (1 JNI call):                                   │
//! │ world.step();  // Rust drains cmds, steps, flushes state  │
//! └───────────────────────────────────────────────────────────┘
//! ```
//!
//! ## Synchronization protocol
//!
//! Every `BodySlot` has a `generation` counter.  Rust increments it atomically
//! **before** writing new data and **after** writing is complete.  Java reads
//! `gen_before` → reads data → reads `gen_after`.  If `gen_before == gen_after`
//! and both are even, the data is consistent.
//!
//! ## Memory layout (all fields 8-byte aligned)
//!
//! ```text
//! Offset  Size   Field
//! 0       8      magic: 0x4D50535F4152454E ("MPS_AREN")
//! 8       4      version (u32)
//! 12      4      flags (u32 — bits 0..16 are the crate's own flags, bits
//!                16..32 carry the command-protocol version the host speaks;
//!                see `MPS_CMD_PROTOCOL_VERSION`)
//! 16      4      max_bodies (u32)
//! 20      4      max_colliders (u32)
//! 24      4      max_events (u32)
//! 28      4      max_commands (u32)
//! 32      4      body_count (u32, live bodies)
//! 36      4      collider_count (u32, live colliders)
//! 40      4      event_count (u32, pending events)
//! 44      4      cmd_write (u32 — command write index / pending count:
//!                Java bumps it for each command written,
//!                Rust resets it to 0 after draining)
//! 48      4      body_slot_stride (u32)
//! 52      4      collider_slot_stride (u32)
//! 56      4      cmd_slot_stride (u32)
//! 60      4      event_slot_stride (u32)
//! 64      8      body_handle_map_offset (u64, offset from ptr to handle map)
//! 72      8      force_report_offset (u64, per-ForceLawType breakdown, 32 × 32 bytes)
//! 80      8      integration_params_offset (u64, 40-byte region, see below)
//! 88      8      force_summary_offset (u64, 64-byte region, see below)
//! 96      8      cmd_ring_offset (u64)
//! 104     8      event_ring_offset (u64)
//! 112     8      collider_slots_offset (u64)
//! 120     4      force_law_count (u32, number of active ForceLawType entries)
//! 124     4      cmd_rejected (u32 — cumulative commands the drain rejected;
//!                written by Rust, read by the host)
//! 128     8      frame_generation (u64 — odd while a frame is open, even when
//!                it is closed; see "Frame generation" below)
//! 136     4      joint_count (u32, joints published by the last flush)
//! 140     4      joint_slot_stride (u32, bytes per joint record)
//! 144     8      joint_slots_offset (u64, 0 = the arena has no joint region)
//! 152     8      body_slots_offset (u64, byte offset of the first body slot;
//!                published so a host never derives it from a header size)
//! 160     8      body_cold_slots_offset (u64, byte offset of the body cold
//!                region, 0 = the arena has no cold region)
//! 168     4      body_cold_slot_stride (u32, bytes per body cold record)
//! 172     4      (alignment padding to 176)
//! 176     —      body_slots[max_bodies × body_slot_stride]
//! ...     —      collider_slots[max_colliders × collider_slot_stride]
//! ...     —      body_handle_map[max_bodies × 8]
//! ...     —      force_report[32 × 32]             (per-ForceLawType contributions)
//! ...     —      integration_params[40]
//! ...     —      force_summary[64]
//! ...     —      cmd_ring[max_commands × cmd_slot_stride]
//! ...     —      event_ring[max_events × event_slot_stride]
//! ...     —      joint_slots[max_joints × joint_slot_stride]
//! ...     —      body_cold_slots[max_bodies × body_cold_slot_stride]  (last region)
//! ```
//!
//! The joint region and then the body cold region are **last**, after the event
//! ring, so enabling joints and later the cold region moved no offset a host
//! already read. The 48 bytes between the 128-byte regional header and the
//! 176-byte record are the frame-bearing words (`frame_generation`,
//! `joint_count`, `joint_slot_stride`, `joint_slots`, `body_slots_offset` — the
//! published base of the body slots — and the two cold words:
//! `body_cold_slots`, `body_cold_slot_stride`): an arena flavour that keeps a
//! 128-byte header (`mps-cosmos`) publishes none of them and gets neither the
//! frame counter, the joint region, a published body-slot base nor a cold
//! region.
//!
//! ## Frame generation
//!
//! `frame_generation` (offset 128) is the **cross-slot** consistency contract, on
//! top of the per-slot seqlocks described above.  A per-slot generation says "this
//! one slot is stable"; it says nothing about whether the slots a reader read
//! belong to the same step.  So the arena flushes with:
//!
//! ```text
//! world_step:  frame_generation++ (odd)  → write every body/collider/joint slot
//!              frame_generation++ (even)
//! Java:        g0 = frame_generation(); if g0 is odd, retry
//!              read the slots
//!              g1 = frame_generation(); consistent iff g1 == g0
//! ```
//!
//! Both increments are `Release` stores and the host's loads are `Acquire`, so a
//! torn frame is observable (and therefore retryable), never silently accepted.
//!
//! ## Joint record layout (128 bytes, seqlock-guarded like a body slot)
//!
//! ```text
//! Offset  Size   Field
//! 0       8      generation (u64) — even = stable, odd = writing
//! 8       8      handle (u64, the Rapier impulse-joint handle packed like a body
//!                handle)
//! 16      4      kind (u32, see the joint-kind table below)
//! 20      4      flags (u32: bit0 = enabled, bit1 = valid, bit2 = changed)
//! 24      8      body1 (u64, packed Rapier body handle; 0 = attached to nothing)
//! 32      8      body2 (u64)
//! 40      24     anchor1 (3 × f64, body1-local joint frame translation)
//! 64      24     anchor2 (3 × f64, body2-local joint frame translation)
//! 88      24     impulse (3 × f64, the linear-axis components of this step's
//!                joint impulse — see `flush_all_joints`)
//! 112     4      dof_count (u32, degrees of freedom the joint leaves free)
//! 116     12     reserved (zero)
//! ```
//! Region offsets are written into the header by `new()`; Java must read
//! them from the header instead of recomputing them from capacities.
//!
//! ## BodySlot layout (144 bytes, 8-byte aligned)
//!
//! ```text
//! Offset  Size   Field
//! 0       8      generation (u64) — even = stable, odd = writing
//! 8       8      pos_x (f64)
//! 16      8      pos_y (f64)
//! 24      8      pos_z (f64)
//! 32      8      vel_x (f64)
//! 40      8      vel_y (f64)
//! 48      8      vel_z (f64)
//! 56      8      angvel_x (f64)
//! 64      8      angvel_y (f64)
//! 72      8      angvel_z (f64)
//! 80      4      body_type (u32: 0=Dynamic, 1=Fixed, 2=KinematicVelocity, 3=KinematicPosition)
//! 84      4      sleeping (u32: 0=awake, 1=sleeping)
//! 88      8      user_data (u64, low 64 bits of u128)
//! 96      32     quat x, y, z, w (4 × f64, unit quaternion in (x, y, z, w) order)
//! 128     4      flags (u32: bit0 = changed, bits 1..31 reserved and zero)
//! 132     12     reserved (always zero)
//! ```
//!
//! The rotation and then the flags word were **appended**: v5 widened the slot
//! from 96 to 128 bytes and v6 from 128 to 144, so every field above kept the
//! offset it had, and a host that reads a pose reads one slot of 144 bytes per
//! body per frame — no FFI call and no second lookup.
//!
//! ### The changed bit
//!
//! `flags` bit0 (`mps_arena::header::BODY_SLOT_FLAG_CHANGED`) is set when the
//! payload this frame publishes differs from the payload the **previous** frame
//! published, and cleared when it is byte-for-byte identical. The arena holds one
//! region, so the slot's current bytes *are* the previous frame's payload: the
//! writer reads them into a stack buffer, compares them with the payload it is
//! about to write, and then takes the seqlock (generation to odd), writes payload
//! plus bit, and releases. A host reads the bit **inside** the same generation
//! window as the payload, and must interpret it as "differs from the frame
//! published before the one I am reading" — not as "changed at all", and not as
//! "the body moved". A host that uses it to skip a re-upload of an unchanged body
//! is using it exactly as intended.
//!
//! The cold record's flags word carries the same answer as bit2
//! (`mps_arena::header::BODY_COLD_FLAG_CHANGED`), computed the same way against
//! the cold record's own bytes. So do the collider slot's flags word (bit0,
//! `mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED`, arena version 7) and the
//! joint record's (bit2, `mps_arena::header::JOINT_FLAG_CHANGED`, also version 7):
//! one definition — "differs from the frame published immediately before the one
//! you are reading" — and one writer rule behind all of them.
//!
//! ## BodyColdSlot layout (64 bytes, seqlock-guarded like a body slot)
//!
//! The per-body fields a per-frame loop almost never needs live in a **separate,
//! optional** region — one cold record per body slot, laid out last — so reading
//! a pose never pays for them. A host reaches one through the header's published
//! `body_cold_slots` offset, which is why a cold field costs a second lookup only
//! when a host actually wants it:
//!
//! ```text
//! Offset  Size   Field
//! 0       8      generation (u64) — even = stable, odd = writing, 0 = empty
//! 8       8      handle (u64, packed RigidBodyHandle, the same packing the
//!                body handle map uses)
//! 16      8      mass (f64, `RigidBody::mass()`; 0 for a fixed body)
//! 24      8      inv_mass (f64, `1 / mass`, or 0 when the mass is 0)
//! 32      8      linear_damping (f64)
//! 40      8      angular_damping (f64)
//! 48      8      gravity_scale (f64)
//! 56      4      locked_axes (u32, `LockedAxes::bits()`)
//! 60      4      flags (u32: bit0 = ccd_enabled, bit1 = enabled,
//!                bit2 = changed)
//! ```
//!
//! The cold region is optional exactly like the other regions: stride 0 means no
//! bytes and a published offset of 0. Its capacity is `max_bodies` — one record
//! per hot slot — so it needs no capacity word of its own.
//!
//! ## ColliderSlot layout (96 bytes, seqlock-guarded like a body slot)
//!
//! ```text
//! Offset  Size   Field
//! 0       8      generation (u64) — even = stable, odd = writing, 0 = empty
//! 8       4      parent_body_index (u32, arena index; u32::MAX = no parent)
//! 12      4      reserved (zero)
//! 16      24     pos x, y, z (3 × f64)
//! 40      8      friction (f64)
//! 48      8      restitution (f64)
//! 56      8      density (f64)
//! 64      4      sensor (u32)
//! 68      4      active_events (u32, the collider's own bit set)
//! 72      4      collision_groups memberships (u32)
//! 76      4      collision_groups filter (u32)
//! 80      4      flags (u32: bit0 = changed, bits 1..31 reserved and zero)
//! 84      12     reserved (always zero)
//! ```
//!
//! Version 7 **appended** the flags word and its reserved tail to the 80-byte
//! record every earlier version published, so no collider field a host already
//! reads moved — but the published stride (header offset `52`) grew from 80 to
//! 96, which is exactly why a host must read it instead of keeping a literal.
//! `flags` bit0 (`mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED`) carries the same
//! answer as the body slot's bit0, computed by the same writer rule.
//!
//! ## CommandSlot layout (64 bytes, command protocol v3)
//!
//! ```text
//! Offset  Size   Field
//! 0       4      cmd_type (u32, see `CommandType`)
//! 4       4      body_index (u32, arena index — not a handle)
//! 8       8      a0 (f64)
//! 16      8      a1 (f64)
//! 24      8      a2 (f64)
//! 32      8      a3 (f64)
//! 40      8      a4 (f64)
//! 48      8      a5 (f64)
//! 56      8      a6 (f64)
//! ```
//!
//! v3 appended `a3..a6`; the first 32 bytes are byte-identical to v2, so a host
//! that reads `cmd_slot_stride` from the header keeps working for the
//! three-argument commands.
//!
//! ### Command table
//!
//! ```text
//! #   name                  arguments
//! 0   AddForce              a0..a2 force (centre of mass)
//! 1   AddTorque             a0..a2 torque
//! 2   SetVelocity           a0..a2 linear velocity
//! 3   SetPose               a0..a2 position, a3..a6 unit quaternion (x,y,z,w)
//!                           — an all-zero quaternion keeps the current rotation
//! 4   ApplyImpulse          a0..a2 impulse (centre of mass)
//! 5   ApplyTorqueImpulse    a0..a2 angular impulse
//! 6   WakeUp                —
//! 7   Sleep                 —
//! 8   SetRotation           a0..a3 unit quaternion (x,y,z,w)
//! 9   SetGravityScale       a0
//! 10  SetLinearDamping      a0 (>= 0)
//! 11  SetAngularDamping     a0 (>= 0)
//! 12  AddForceAtPoint       a0..a2 force, a3..a5 world-space point
//! 13  SetRotationAxisAngle  a0..a2 axis scaled by angle (magnitude = rad)
//! 14  SetAngularVelocity    a0..a2 angular velocity
//! 15  ApplyImpulseAtPoint   a0..a2 impulse, a3..a5 world-space point
//! ```
//!
//! A command is either applied completely or rejected: an unknown `cmd_type`, an
//! out-of-range `body_index`, a non-finite argument, a non-unit quaternion or a
//! negative damping sets an error code and skips the command.  Rejections are
//! counted in the header field `cmd_rejected` (offset 124) so a host can notice
//! a rejected batch without inspecting the error slot after every step.
//!
//! ### Command ring protocol
//!
//! Java is the sole producer, Rust the sole consumer.  Before writing any
//! command, the host must declare the protocol it speaks by writing
//! `protocol_version << 16` into the header `flags` field (offset 12); the bit
//! range leaves the crate's own low flags untouched.  A host that declares
//! nothing, or declares a version this build does not speak, gets every
//! command rejected with `ERR_UNSUPPORTED` — the alternative (writing v2 slots
//! into a v3 ring) would be silent memory misinterpretation.
//!
//! For each command, Java writes a `CommandSlot` at
//! `cmd_ring_offset + cmd_write * cmd_slot_stride` and then bumps `cmd_write`
//! (header offset 44).  At the start of `world_step`, Rust drains slots
//! `[0, min(cmd_write, max_commands))` and resets `cmd_write` to 0, so the ring
//! never wraps within a frame and `cmd_write` doubles as the pending-command
//! count.
//!
//! ## EventSlot layout (64 bytes)
//!
//! ```text
//! Offset  Size   Field
//! 0       4      event_type (u32: 0=CollisionStart, 1=CollisionStop, 2=ContactForce)
//! 4       4      collider1_index (u32)
//! 8       4      collider2_index (u32)
//! 12      4      flags (u32: bit0=sensor, bit1=removed)
//! 16      8      total_force_x (f64)
//! 24      8      total_force_y (f64)
//! 32      8      total_force_z (f64)
//! 40      8      total_force_magnitude (f64)
//! 48      8      max_force_x (f64)
//! 56      8      max_force_y (f64)
//! ```
//!
//! ## ForceContribution layout (32 bytes, 32 slots for ForceLawType 0..31)
//!
//! ```text
//! Offset  Size   Field
//! 0       8      total_force_x (f64, Kahan-accumulated, N)
//! 8       8      total_force_y (f64)
//! 16      8      total_force_z (f64)
//! 24      4      body_count (u32, bodies that received this force type)
//! 28      4      reserved
//! ```
//!
//! ## IntegrationParams layout (40 bytes)
//!
//! ```text
//! Offset  Size   Field
//! 0       8      dt (f64)
//! 8       4      solver_iterations (u32)
//! 12      4      ccd_substeps (u32)
//! 16      8      gravity_x (f64)
//! 24      8      gravity_y (f64)
//! 32      8      gravity_z (f64)
//! ```
//!
//! ## ForceSummary layout (64 bytes)
//!
//! ```text
//! Offset  Size   Field
//! 0       8      max_reynolds_number (f64)
//! 8       8      total_external_force_x (f64)
//! 16      8      total_external_force_y (f64)
//! 24      8      total_external_force_z (f64)
//! 32      8      total_drag_force_x (f64)
//! 40      8      total_drag_force_y (f64)
//! 48      8      total_drag_force_z (f64)
//! 56      4      drag_body_count (u32)
//! 60      4      external_force_body_count (u32)
//! ```
//!
//! ## BodyHandleMap layout (8 bytes per body)
//!
//! ```text
//! Offset  Size   Field
//! 0       8      handle_raw (u64, Rapier RigidBodyHandle packed as u64)
//! ```
//!
//! This maps arena index → Rust `RigidBodyHandle` so Java can correlate
//! the body it inserted with its arena slot.
//!
//! ## The arena descriptor, the publication epoch and the ByteBuffer lifetime
//!
//! An arena is allocated **once**, by `world_create_shared_arena`, and never
//! resized: a scene that needs different capacities destroys the arena and
//! creates a new one, which is a new allocation and may sit at a different
//! address with a different size (or coincidentally reuse the old address).
//! `world_shared_arena_address` + `world_shared_arena_size` are two separate
//! reads, so a destroy/create on another thread can land between them and hand
//! a host "the new address with the old size". A host therefore fetches the
//! three words **together**, from one world-gate snapshot, with
//! `world_shared_arena_descriptor`:
//!
//! ```text
//! u64 descriptor[3];
//! if (world_shared_arena_descriptor(world, descriptor, 3) == 3) {
//!     map(descriptor[0], descriptor[1]);   // address, size
//!     remember(descriptor[2]);             // epoch
//! }
//! ```
//!
//! The **epoch** is a per-allocation publication counter: it starts at `0`
//! when the arena is created, increments by one on every publication window
//! `world_step` closes, and is therefore strictly increasing while that arena
//! lives. It is a Rust-side atomic field of [`SharedPhysicsArena`], not a header
//! word, so a host must ask for it instead of reading the mapping, and a
//! recreating host cannot confuse the two values: a descriptor whose epoch is
//! **smaller** than the one the host last saw, or whose address/size changed,
//! describes a different allocation. That is exactly the question a host has to
//! answer before it keeps rendering through a cached buffer.
//!
//! The epoch is not a frame counter. `frame_generation` (header offset 128) is
//! the per-slot consistency contract a host re-reads around the slots of *one*
//! frame; the epoch answers "is this still the same arena at all".
//!
//! ## ByteBuffer lifetime (read this before caching a mapping)
//!
//! A `java.nio.ByteBuffer` / FFM `MemorySegment` created over the arena is only
//! valid for as long as the arena it was mapped from. In particular:
//!
//! - `world_destroy_shared_arena` frees the allocation. Every buffer mapped over
//!   it becomes a use-after-free and must be released **before** the destroy
//!   call (the JNI `worldGetArenaDirectByteBuffer` result is no exception).
//! - A later `world_create_shared_arena` is a new allocation. A host that wants
//!   to keep reading must fetch a fresh descriptor and build a fresh buffer; the
//!   old buffer is dead even when the allocator happens to return the same
//!   address, because the new arena starts a new epoch and new contents.
//! - There is no resize to observe: "the arena grew" always means "destroy,
//!   create with larger capacities, re-fetch the descriptor".
//! - A segmented arena cannot be mapped as one buffer at all (see the module
//!   header); the descriptor still reports the base address and the logical
//!   size, and the segment accessors describe the mappings.
//!
//! ## Submodule layout
//!
//! - `c_abi` — the declarations that appear in `include/rigid_body.h`
//!   (`CommandType`, `CMD_ARG_COUNT`, `QUAT_NORM_TOLERANCE`), pinned to
//!   `mps-arena`'s canonical table at compile time.
//! - `payload` — the rapier-typed half: command application, the body and
//!   collider flush loops, the force report and the event-handler bridge.

use std::ops::Deref;
use std::sync::atomic::{AtomicU64, Ordering};

use mps_arena::{ArenaSpec, SegmentDescriptor};

use crate::rapier::error::{ERR_CAPACITY, set_error};

// The wire format is owned by `mps-arena`; these paths are the ones this crate
// published before the extraction, so nothing else in `mps-core` (or in the
// `mps-test` mirror) has to change.
pub use mps_arena::layout::{CMD_ARG_COUNT, Command, CommandType, QUAT_NORM_TOLERANCE};

mod c_abi;
mod payload;

// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------

/// Magic number identifying a valid arena: "MPS_AREN"
pub const MPS_CORE_ARENA_MAGIC: u64 = 0x4D50535F4152454E;

/// Current arena layout version — increment when layout changes.
///
/// Named `MPS_ARENA_VERSION` (not `ARENA_VERSION`) because cbindgen turns this
/// const into a C macro in `include/rigid_body.h`, and a bare `ARENA_VERSION`
/// macro would collide with `cosmos.h`'s `ARENA_VERSION 1` when a host includes
/// both headers. A protocol v3 (new arena layout) must still bump this value.
///
/// v3 widened the command slot from 32 to 64 bytes (see [`CommandType`]), so
/// every host has to re-read `cmd_slot_stride` from the header instead of
/// hard-coding 32.
///
/// v4 widened the header from 128 to 160 bytes (the frame counter and the three
/// joint-region words, plus alignment padding) and appended the joint region
/// after the event ring, so a host has to re-read `body_slots_offset`-implied
/// numbers — in practice `MPS_CORE_HEADER_SIZE` and the `joint_*` words — and
/// must not keep the old 128 anywhere.
///
/// v5 widened the body slot from 96 to 128 bytes (the rotation was **appended**,
/// so no existing field moved), grew the header from 160 to 176 bytes (the two
/// body-cold words) and appended an optional body cold region after the joint
/// region. A host must re-read `MPS_CORE_BODY_SLOT_STRIDE`,
/// `MPS_CORE_HEADER_SIZE` and the `body_cold_*` words instead of keeping the old
/// 96 / 160 anywhere.
///
/// v6 widened the body slot from 128 to 144 bytes again — the `flags` word at
/// offset 128 (bit0 = "this payload differs from the one the previous published
/// frame carried") and its 12 zero reserved bytes were **appended**, so every
/// field a host already reads kept its offset, the header stayed 176 bytes and
/// no header word was added. A host must re-read `MPS_CORE_BODY_SLOT_STRIDE`
/// (and, on the cold side, bit2 of the existing flags word) instead of keeping
/// the old 128.
///
/// v7 gives the collider slot a `flags` word too: the 80-byte record grew to 96
/// bytes with `flags` at 80 (bit0 = the same "differs from the previous published
/// frame" answer) and 12 zero reserved bytes behind it, so no existing collider
/// field moved but `COLLIDER_SLOT_STRIDE` /
/// [`MPS_CORE_COLLIDER_SLOT_STRIDE`] did. The joint record keeps its 128 bytes:
/// its existing flags word gained bit2 with that same meaning. No header word was
/// added or moved, and a host must re-read the collider stride (offset 52)
/// instead of keeping the old 80.
pub const MPS_ARENA_VERSION: u32 = 7;

/// Backward-compatible Rust alias so in-workspace readers (mps-test version
/// pins) keep compiling. cbindgen does not export `pub use` items, so this
/// alias never appears in the generated header — `MPS_ARENA_VERSION` is the
/// only macro there.
#[doc(hidden)]
pub use MPS_ARENA_VERSION as ARENA_VERSION;

/// Strides (must match Java side exactly)
///
/// 144 bytes: the 96-byte record every arena shares up to `user_data`, the
/// body's orientation as four `f64` at 96..128, and then the appended `flags`
/// word at 128 (`mps_arena::header::BODY_SLOT_FLAG_CHANGED`) plus 12 reserved
/// bytes that are always zero. Both were appended, so every offset a host
/// already reads kept its number.
pub const MPS_CORE_BODY_SLOT_STRIDE: u32 = 144;
/// Body cold record stride — one 64-byte record per body slot, in the optional
/// cold region laid out last (see the module docs for the field table).
pub const MPS_CORE_BODY_COLD_SLOT_STRIDE: u32 = 64;
/// Collider slot stride — 96 bytes since arena version 7: the 80-byte record
/// every earlier version published, then the appended `flags` word at 80
/// (`mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED`) and 12 reserved bytes that
/// are always zero. Both were appended, so every collider field a host already
/// reads kept its offset.
pub const MPS_CORE_COLLIDER_SLOT_STRIDE: u32 = 96;
/// The stride under the name this crate has always published it with. Kept as
/// one more spelling of the same published number rather than a second value:
/// the two are pinned to each other below.
pub const COLLIDER_SLOT_STRIDE: u32 = 96;
/// Command slot stride — 64 bytes in command protocol v3 (was 32 in v2).
pub const MPS_CORE_CMD_SLOT_STRIDE: u32 = 64;
/// Event record stride — the 64-byte event record `mps_arena::header` owns.
///
/// A literal (not `mps_arena::header::EVENT_SLOT_BYTES`) for the same reason as
/// [`MPS_CORE_CMD_ARG_COUNT`]: cbindgen emits this const as the C macro
/// `EVENT_SLOT_STRIDE` and cannot render a cross-crate path into a macro body,
/// so the number stays here and is pinned to `mps-arena`'s value by an assertion
/// below — a drift fails the build instead of publishing a header that disagrees
/// with the ring behind it.
pub const EVENT_SLOT_STRIDE: u32 = 64;
/// Joint record stride — one 128-byte record per joint (see the module docs for
/// the field table).
pub const MPS_CORE_JOINT_SLOT_STRIDE: u32 = 128;

/// Byte offset of the `cmd_type` field inside a command slot.
pub const MPS_CORE_CMD_OFF_TYPE: u32 = 0;
/// Byte offset of the `body_index` field inside a command slot.
pub const MPS_CORE_CMD_OFF_BODY: u32 = 4;
/// Byte offset of `a0`, the first `f64` argument, inside a command slot.
pub const MPS_CORE_CMD_OFF_ARG0: u32 = 8;
/// Distance between two consecutive `f64` arguments inside a command slot.
pub const MPS_CORE_CMD_ARG_STRIDE: u32 = 8;
/// Number of `f64` arguments a command slot carries.
///
/// A literal (not `CMD_ARG_COUNT`) because cbindgen emits it as a C macro: a
/// cross-item reference would leave `#define ... CMD_ARG_COUNT` in the header,
/// which no C compiler can resolve. The assertion below pins the two together.
pub const MPS_CORE_CMD_ARG_COUNT: u32 = 7;

/// Command-protocol version this build speaks.
///
/// The host declares the version it speaks in header `flags`, shifted left by
/// [`MPS_CMD_HOST_PROTOCOL_SHIFT`]; the drain rejects every command with
/// `ERR_UNSUPPORTED` when the declaration is missing or differs.
pub const MPS_CMD_PROTOCOL_VERSION: u32 = 3;
/// Bit offset of the host's protocol declaration inside the header `flags` field.
pub const MPS_CMD_HOST_PROTOCOL_SHIFT: u32 = 16;
/// Header offset of the cumulative rejected-command counter.
pub const MPS_CORE_CMD_REJECTED_OFFSET: u32 = 124;

/// Header size in bytes.
///
/// 176 = the frame-bearing header, which carries the frame counter, the three
/// joint-region words, `body_slots_offset` (offset 152, value 176 — the base of
/// the body slots, published so a host never derives it from a header size) and
/// the two body-cold words (`body_cold_slots` at 160, `body_cold_slot_stride` at
/// 168). 128 is the *regional* header every arena flavour shares; the 48 extra
/// bytes hold the frame words, the joint words, that base and the cold words.
pub const MPS_CORE_HEADER_SIZE: usize = 176;

/// Upper bounds for arena capacities — defense against absurd FFI requests.
///
/// `1e8` is the largest capacity the segmented layout can describe: every slot
/// index stays a `u32`, and the total allocation stays inside
/// [`MPS_CORE_MAX_ARENA_TOTAL_BYTES`]. It is *not* a memory recommendation —
/// 1e8 body slots alone are 10 GB of host RSS.
pub const MPS_CORE_MAX_ARENA_BODIES: u32 = 100_000_000;
pub const MPS_CORE_MAX_ARENA_COLLIDERS: u32 = 100_000_000;
pub const MPS_CORE_MAX_ARENA_EVENTS: u32 = 100_000_000;
pub const MPS_CORE_MAX_ARENA_COMMANDS: u32 = 100_000_000;

/// Number of joint records every `mps-core` arena reserves.
///
/// Unlike the body, collider, event and command capacities — which the host
/// chooses per arena — the joint capacity is fixed here, because
/// `world_create_shared_arena`'s parameter list is published ABI and may not
/// grow a parameter. Every core arena therefore reserves this many 128-byte
/// records, i.e. 2 MiB, whatever its body capacity is: a joint needs two bodies,
/// but a scene can easily hold more joints than bodies (a ragdoll, a chain), so
/// deriving the capacity from `max_bodies` would silently truncate real scenes.
/// A scene with more joints than this publishes the first `MPS_CORE_MAX_JOINTS`
/// records and `joint_count` stops there — it never reports a count the region
/// cannot hold.
pub const MPS_CORE_MAX_JOINTS: u32 = 16_384;
/// Fixed logical block size of one arena segment (1 GiB).
///
/// The arena is one logical address space split over several allocations of at
/// most this many bytes each, because a host mapping (`java.nio.ByteBuffer`,
/// FFM `MemorySegment` created from a `jint`-capacity buffer) is limited to
/// `i32::MAX` bytes per mapping. 1 GiB leaves the `int` index arithmetic four
/// doublings of headroom.
pub const MPS_CORE_ARENA_SEGMENT_BYTES: usize = 1024 * 1024 * 1024;
/// Hard cap on how many segments an arena may be split into (1024 × 1 GiB).
pub const MPS_CORE_ARENA_MAX_SEGMENTS: u32 = 1024;
/// Header `flags` bit 0: the arena spans more than one mapping, so the host must
/// use the `world_get_shared_arena_segment_*` accessors instead of mapping
/// `address()` + `size()` as one buffer.
pub const MPS_CORE_ARENA_FLAG_SEGMENTED: u32 = 1;
/// Hard cap on the total arena allocation, summed over every segment
/// (1024 segments × 1 GiB = 1 TiB).
///
/// Segmentation removed the old fixed 256 MiB ceiling: the real limit is now the
/// segment count times the segment size, and beyond that the allocator itself.
pub const MPS_CORE_MAX_ARENA_TOTAL_BYTES: usize = 1024 * 1024 * 1024 * 1024;

/// Integration params region: dt(8) + solver_iterations(4) + ccd_substeps(4) + gravity(24)
pub const INTEGRATION_PARAMS_SIZE: usize = 40;
/// Force summary region: max_reynolds(8) + external force(24) + drag force(24) + counts(8)
pub const FORCE_SUMMARY_SIZE: usize = 64;

const _: () = {
    // The numbers above are published ABI (they become C macros), so they stay
    // literal here; every one of them is also pinned to the value `mps-arena`
    // actually uses, and a mismatch fails the build instead of shipping a
    // header that disagrees with the machinery behind it.
    assert!(MPS_CORE_CMD_ARG_COUNT as usize == CMD_ARG_COUNT);
    assert!(
        MPS_CORE_CMD_SLOT_STRIDE as usize == MPS_CORE_CMD_OFF_ARG0 as usize + CMD_ARG_COUNT * 8
    );
    assert!(MPS_CORE_CMD_OFF_TYPE as usize == mps_arena::layout::CMD_OFF_TYPE);
    assert!(MPS_CORE_CMD_OFF_BODY as usize == mps_arena::layout::CMD_OFF_BODY);
    assert!(MPS_CORE_CMD_OFF_ARG0 as usize == mps_arena::layout::CMD_OFF_ARG0);
    assert!(MPS_CORE_CMD_ARG_STRIDE as usize == mps_arena::layout::CMD_ARG_STRIDE);
    assert!(MPS_CMD_PROTOCOL_VERSION == mps_arena::header::CMD_PROTOCOL_VERSION);
    assert!(MPS_CMD_HOST_PROTOCOL_SHIFT == mps_arena::header::CMD_HOST_PROTOCOL_SHIFT);
    assert!(MPS_CORE_CMD_REJECTED_OFFSET as usize == mps_arena::header::OFF_CMD_REJECTED);
    assert!(INTEGRATION_PARAMS_SIZE == mps_arena::header::INTEGRATION_PARAMS_SIZE);
    assert!(FORCE_SUMMARY_SIZE == mps_arena::header::FORCE_SUMMARY_SIZE);
    assert!(MPS_CORE_ARENA_SEGMENT_BYTES <= i32::MAX as usize);
    // The published header has to be wide enough to carry the frame counter, the
    // joint-region words and the body-slot base, and the joint stride has to be
    // the record size the shared writer stores. Both are numbers a host reads, so
    // a mismatch fails the build instead of shipping a header that disagrees with
    // the arena.
    assert!(MPS_CORE_HEADER_SIZE == mps_arena::header::FRAME_HEADER_BYTES);
    assert!(MPS_CORE_HEADER_SIZE >= mps_arena::header::REGION_HEADER_BYTES);
    assert!(
        MPS_CORE_HEADER_SIZE.is_multiple_of(8),
        "the body slots stay 8-byte aligned"
    );
    assert!(MPS_CORE_JOINT_SLOT_STRIDE as usize == mps_arena::header::JOINT_SLOT_BYTES);
    assert!(MPS_CORE_JOINT_SLOT_STRIDE.is_multiple_of(8));
    // The event record is the one the shared ring stores, and its stride is
    // published as a C macro, so the literal is pinned to `mps-arena` here.
    assert!(EVENT_SLOT_STRIDE as usize == mps_arena::header::EVENT_SLOT_BYTES);
    assert!(EVENT_SLOT_STRIDE.is_multiple_of(8));
    // The frame-bearing words are the 48 bytes after the regional header: the
    // joint region offset follows the joint words, the published body-slot base
    // closes the slot words, and the two body-cold words close the record.
    assert!(mps_arena::header::OFF_FRAME_GENERATION + 8 == mps_arena::header::OFF_JOINT_COUNT);
    assert!(mps_arena::header::OFF_JOINT_COUNT + 4 == mps_arena::header::OFF_JOINT_SLOT_STRIDE);
    assert!(mps_arena::header::OFF_JOINT_SLOT_STRIDE + 4 == mps_arena::header::OFF_JOINT_SLOTS);
    assert!(mps_arena::header::OFF_JOINT_SLOTS + 8 == mps_arena::header::OFF_BODY_SLOTS);
    assert!(mps_arena::header::OFF_BODY_SLOTS == 152);
    assert!(mps_arena::header::OFF_BODY_SLOTS + 8 == mps_arena::header::OFF_BODY_COLD_SLOTS);
    assert!(
        mps_arena::header::OFF_BODY_COLD_SLOTS + 8 == mps_arena::header::OFF_BODY_COLD_SLOT_STRIDE
    );
    assert!(mps_arena::header::OFF_BODY_COLD_SLOTS == 160);
    assert!(mps_arena::header::OFF_BODY_COLD_SLOT_STRIDE == 168);
    assert!(
        mps_arena::header::OFF_BODY_COLD_SLOT_STRIDE + 4 <= mps_arena::header::FRAME_HEADER_BYTES
    );
    assert!(MPS_CORE_HEADER_SIZE == mps_arena::header::FRAME_HEADER_BYTES);
    assert!(MPS_CORE_HEADER_SIZE == 176);
    // A joint record is one access unit and the flavour asks for the region, so
    // the segment planner can cut on it.
    assert!(MPS_CORE_MAX_JOINTS != 0);
    // The body slot is the hot record plus the appended rotation and the
    // appended flags word, and the cold record is the one the shared writer
    // stores: both are published strides, so a mismatch here fails the build
    // instead of shipping a header that disagrees with the writers.
    assert!(MPS_CORE_BODY_SLOT_STRIDE as usize == mps_arena::header::BODY_SLOT_BYTES);
    assert!(MPS_CORE_BODY_SLOT_STRIDE == 144);
    assert!(MPS_CORE_BODY_SLOT_STRIDE.is_multiple_of(8));
    assert!(MPS_CORE_BODY_COLD_SLOT_STRIDE as usize == mps_arena::header::BODY_COLD_SLOT_BYTES);
    assert!(MPS_CORE_BODY_COLD_SLOT_STRIDE.is_multiple_of(8));
    // The collider record is the one the shared writer stores, and its new
    // `flags` word sits where the shared header publishes it: v7 appended it to
    // the 80-byte record, so the stride is 96 and no earlier field moved.
    assert!(MPS_CORE_COLLIDER_SLOT_STRIDE as usize == mps_arena::header::COLLIDER_SLOT_BYTES);
    assert!(MPS_CORE_COLLIDER_SLOT_STRIDE == 96);
    assert!(MPS_CORE_COLLIDER_SLOT_STRIDE == COLLIDER_SLOT_STRIDE);
    assert!(MPS_CORE_COLLIDER_SLOT_STRIDE.is_multiple_of(8));
    assert!(mps_arena::header::COLLIDER_SLOT_FLAGS_OFFSET < MPS_CORE_COLLIDER_SLOT_STRIDE as usize);
    // A v6 host reading a v7 arena with its old 80 would read the next collider's
    // generation word as this collider's friction.
    assert!(mps_arena::header::COLLIDER_SLOT_FLAGS_OFFSET == 80);
    assert!(mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED == 1);
    assert!(mps_arena::header::JOINT_FLAG_CHANGED == 4);
    // The cold region holds one record per body slot, and it is published by the
    // flavour, so the layout can size it without a second capacity word.
    assert!(mps_arena::header::BODY_COLD_SLOT_BYTES == 64);
    // The record-driven publisher contract (v3, `mps_mode_abi::publish`) is handed
    // the same geometry this header publishes: the shared body prefix ends where
    // the flavour tail starts, the rigid-body tail (the orientation) is exactly the
    // gap between that prefix and the flags word, the collider and joint tails are
    // the payload each of those records publishes, and the header words the
    // publisher writes are the ones this crate publishes.
    assert!(mps_mode_abi::publish::PUBLISHER_ABI_VERSION == 3);
    assert!(mps_mode_abi::publish::BODY_TAIL_OFFSET == 96);
    assert!(
        mps_mode_abi::publish::BODY_TAIL_OFFSET + 4 * core::mem::size_of::<f64>()
            == mps_arena::header::BODY_SLOT_FLAGS_OFFSET
    );
    assert!(mps_mode_abi::publish::BODY_TAIL_CAPACITY >= 4 * core::mem::size_of::<f64>());
    // The two opaque regions start behind the seqlock generation, because the
    // library writes none of their words, and each record's tail is what the
    // in-tree writer publishes there.
    assert!(mps_mode_abi::publish::COLLIDER_TAIL_OFFSET == core::mem::size_of::<u64>());
    assert!(
        mps_mode_abi::publish::COLLIDER_TAIL_CAPACITY
            >= mps_arena::header::COLLIDER_SLOT_FLAGS_OFFSET
                - mps_mode_abi::publish::COLLIDER_TAIL_OFFSET
    );
    assert!(mps_mode_abi::publish::JOINT_TAIL_OFFSET == core::mem::size_of::<u64>());
    assert!(
        mps_mode_abi::publish::JOINT_TAIL_CAPACITY
            >= mps_arena::header::OFF_JOINT_RESERVED - mps_mode_abi::publish::JOINT_TAIL_OFFSET - 4
    );
    assert!(mps_arena::header::OFF_BODY_COUNT == 32);
    assert!(mps_arena::header::OFF_FRAME_GENERATION == 128);
};

/// How many generation windows one `world_step` publication opens.
///
/// One in the default build: `begin_frame` → every slot writer → `end_frame`, so
/// the published frame counter moves by two per step and a host that reads
/// `frame_generation` before and after a slot read sees either a whole frame or a
/// readable mixture of none.
///
/// Two in the `arena-library-publisher` build. The hot body slots — and the body
/// count — are published by `mps-arena`'s record-driven entry, which owns its own
/// `begin_frame`/`end_frame` pair, and the regions the publisher contract does not
/// carry yet (the body handle map, the body cold records, the collider and the
/// joint records) follow in a second window. That is a real consequence of the
/// delegate build and not a detail: a host reader that wants both kinds of region
/// must read them across the two windows of one step, or read the hot slots only.
/// When a later contract version can describe those regions, the second window
/// disappears and this constant goes back to 1 — it is the published statement of
/// the split, so a reader never has to guess it.
pub const PUBLICATION_WINDOWS_PER_STEP: u64 = if cfg!(feature = "arena-library-publisher") {
    2
} else {
    1
};

// ---------------------------------------------------------------------------
// The per-arena parameters
// ---------------------------------------------------------------------------

/// The values `mps-core` publishes to its own C header, in the form the shared
/// machinery consumes.
///
/// `mps-cosmos` supplies its own: a 256-byte body slot, a different magic and
/// layout version, no collider slots and no event ring.
fn arena_spec() -> ArenaSpec {
    ArenaSpec {
        magic: MPS_CORE_ARENA_MAGIC,
        version: MPS_ARENA_VERSION,
        header_size: MPS_CORE_HEADER_SIZE as u32,
        body_slot_stride: MPS_CORE_BODY_SLOT_STRIDE,
        collider_slot_stride: COLLIDER_SLOT_STRIDE,
        cmd_slot_stride: MPS_CORE_CMD_SLOT_STRIDE,
        event_slot_stride: EVENT_SLOT_STRIDE,
        max_joints: MPS_CORE_MAX_JOINTS,
        joint_slot_stride: MPS_CORE_JOINT_SLOT_STRIDE,
        body_cold_slot_stride: MPS_CORE_BODY_COLD_SLOT_STRIDE,
        max_bodies: MPS_CORE_MAX_ARENA_BODIES,
        max_colliders: MPS_CORE_MAX_ARENA_COLLIDERS,
        // A rigid-body world has a collider side: the collider slots and the
        // three force-law diagnostics regions always belong to this flavour,
        // whatever collider capacity a given `world_create_shared_arena` call
        // asks for.
        collider_side: true,
        max_events: MPS_CORE_MAX_ARENA_EVENTS,
        max_commands: MPS_CORE_MAX_ARENA_COMMANDS,
        segment_bytes: MPS_CORE_ARENA_SEGMENT_BYTES as u32,
        max_segments: MPS_CORE_ARENA_MAX_SEGMENTS,
        max_total_bytes: MPS_CORE_MAX_ARENA_TOTAL_BYTES,
        flag_segmented: MPS_CORE_ARENA_FLAG_SEGMENTED,
    }
}

// ---------------------------------------------------------------------------
// Arena struct
// ---------------------------------------------------------------------------

/// A shared-memory arena that maps physics state for zero-copy access.
///
/// The arena is a single contiguous allocation.  The header is at offset 0,
/// followed by body slots, command ring, and event ring.
///
/// The protocol lives in [`mps_arena::Arena`], which this type wraps.  The
/// forwarding is a `Deref`, so `arena.header_u32(..)`, `arena.flush_body(..)`
/// and every other protocol method keep their old call shape, while the
/// rapier-typed payload methods are inherent here (see the `payload` submodule).
///
/// # Safety
///
/// The arena pointer is shared with Java via `DirectByteBuffer`.  Java reads
/// and writes to it concurrently.  All cross-thread access uses atomic
/// operations and the generation-counter protocol.
pub struct SharedPhysicsArena {
    /// The protocol half: header, rings, segments and slot writers.
    arena: mps_arena::Arena,
    /// Publication epoch of **this allocation**: starts at `0` when the arena is
    /// created and is incremented by [`Self::end_frame`], i.e. once per frame
    /// window this writer closes (one per `world_step` in both publication
    /// builds). It is a Rust-side atomic rather than a header word on purpose:
    /// a host asks for it through `world_shared_arena_descriptor` instead of
    /// trusting bytes it can write, and a destroyed-and-recreated arena is a
    /// fresh `SharedPhysicsArena` whose epoch starts over — which is what lets a
    /// host notice that its cached mapping belongs to the previous allocation.
    publish_epoch: AtomicU64,
}

impl Deref for SharedPhysicsArena {
    type Target = mps_arena::Arena;

    fn deref(&self) -> &Self::Target {
        &self.arena
    }
}

impl SharedPhysicsArena {
    /// Create a new arena with the given capacities.
    ///
    /// Returns the arena and the raw pointer (for passing to Java), or `None`
    /// if a capacity exceeds `MAX_ARENA_*`, the total size exceeds
    /// `MPS_CORE_MAX_ARENA_TOTAL_BYTES`, or the allocation fails.
    pub fn new(
        max_bodies: u32,
        max_colliders: u32,
        max_events: u32,
        max_commands: u32,
    ) -> Option<Self> {
        mps_arena::Arena::new(
            arena_spec(),
            max_bodies,
            max_colliders,
            max_events,
            max_commands,
        )
        .map(|arena| Self {
            arena,
            publish_epoch: AtomicU64::new(0),
        })
    }

    /// Walk the publication epoch one step forward.
    ///
    /// Called by [`Self::end_frame`] once per closed frame window, i.e. exactly
    /// once per `world_step` that publishes this arena. `Release` on the writer
    /// and `Acquire` in [`Self::publish_epoch`] pair up: a host that has seen
    /// epoch `n` has also seen every slot write of the frame that produced it.
    fn advance_publish_epoch(&self) {
        self.publish_epoch.fetch_add(1, Ordering::Release);
    }

    /// The publication epoch of this allocation (`0` before the first publish).
    ///
    /// Starts at `0` when the arena is created and strictly increases while the
    /// arena lives, so a smaller value than the host last saw means the arena was
    /// destroyed and recreated. See the module docs for the full contract; the
    /// C entry that hands address, size and epoch out together is
    /// `world_shared_arena_descriptor`.
    pub fn publish_epoch(&self) -> u64 {
        self.publish_epoch.load(Ordering::Acquire)
    }

    /// Open a publication window. Same contract as
    /// [`mps_arena::Arena::begin_frame`].
    ///
    /// Inherent on purpose: it shadows the `Deref` target only to keep the pair
    /// [`Self::begin_frame`] / [`Self::end_frame`] in one place, where the epoch
    /// is advanced on the close.
    pub fn begin_frame(&self) {
        self.arena.begin_frame();
    }

    /// Close a publication window and advance the publication epoch.
    ///
    /// Same frame-generation contract as [`mps_arena::Arena::end_frame`]: the
    /// header word goes even, and a second close without an open frame is a
    /// no-op for it. The epoch follows the close, so one `world_step` costs one
    /// increment in both publication builds — the default build's single window
    /// and the `arena-library-publisher` build's second (in-tree) window.
    pub fn end_frame(&self) {
        self.arena.end_frame();
        self.advance_publish_epoch();
    }

    /// Plan the segments for a set of capacities without allocating.
    ///
    /// A host calls this to learn the shape of the arena it is about to create
    /// (and may use it to pre-size its mappings); the tests use it to pin the
    /// plan. `None` when a capacity is out of range, the layout is larger than
    /// [`MPS_CORE_MAX_ARENA_TOTAL_BYTES`], or it would need more than
    /// [`MPS_CORE_ARENA_MAX_SEGMENTS`] segments.
    pub fn segment_plan(
        max_bodies: u32,
        max_colliders: u32,
        max_events: u32,
        max_commands: u32,
    ) -> Option<Vec<SegmentDescriptor>> {
        mps_arena::Arena::segment_plan(
            &arena_spec(),
            max_bodies,
            max_colliders,
            max_events,
            max_commands,
        )
    }

    /// [`Self::segment_plan`] with an explicit segment size, in bytes.
    ///
    /// The segment size is a parameter (instead of only the shipped 1 GiB
    /// constant) so the plan can be exercised at a size that fits a test, and so
    /// a host that needs a different mapping granularity gets the same rule.
    /// `segment_bytes` below 4096 is rejected.
    pub fn segment_plan_with(
        max_bodies: u32,
        max_colliders: u32,
        max_events: u32,
        max_commands: u32,
        segment_bytes: u64,
        max_segments: u32,
    ) -> Option<Vec<SegmentDescriptor>> {
        mps_arena::Arena::segment_plan_with(
            &arena_spec(),
            max_bodies,
            max_colliders,
            max_events,
            max_commands,
            segment_bytes,
            max_segments,
        )
    }

    /// Drain all pending commands from the command ring.
    ///
    /// Same contract as [`mps_arena::Arena::drain_commands`], plus the one
    /// `mps-core`-specific side effect: a write index past the ring capacity is
    /// reported through the thread-local error slot, so a host that overflows
    /// the ring sees `ERR_CAPACITY` rather than silently losing commands.
    ///
    /// Called at the beginning of `world_step`; the caller validates and applies
    /// each [`Command`].
    pub fn drain_commands(&self) -> Vec<Command> {
        if self.arena.command_ring_overflow() {
            set_error(
                ERR_CAPACITY,
                "shared arena command ring overflow; excess commands were discarded",
            );
        }
        self.arena.drain_commands()
    }
}
