//! `mps-unsafe` — the `sun.misc.Unsafe` accessor for the shared arenas.
//!
//! # Who this crate is for
//!
//! The workspace ships three ways for a host to read an arena: the JNI surface
//! (`mps-jni`, one call per value), the FFM surface (`mps-ffm`, one
//! `MemorySegment` downcall per call site) and this one. A host picks this
//! crate's half when it cannot or will not use `java.lang.foreign`:
//!
//! - **JDK 8.** There is no `java.lang.foreign` at all (it finalized in 22), so
//!   `sun.misc.Unsafe` is the only way to read a mapped buffer without a
//!   `ByteBuffer` method call and its bounds/order bookkeeping per access.
//! - **Android.** ART's `sun.misc.Unsafe` is public enough to use directly, and
//!   the class has no module system to open; the platform is also where a
//!   per-frame JNI call is most expensive.
//! - **A host that wants no downcall overhead.** Every FFM/JNI crossing costs
//!   tens of nanoseconds; a step that pushes thousands of commands or reads
//!   thousands of poses spends more time at the boundary than in the engine.
//!   `Unsafe` reads the same bytes as ordinary field access.
//!
//! # The two halves
//!
//! ```text
//! metadata surface (Rust)              generated Java class (hand-written)
//! ──────────────────────               ────────────────────────────────────
//! src/layout.rs  the wire-format       java/.../NativeMemory.java
//!                tables: header          the reflective `theUnsafe` bootstrap
//!                offsets/widths, flag    plus volatile/ordered/plain accessors
//!                bits, protocol version  and a `view(offset, length)` sub-view
//!                and shift, command
//!                slot geometry,        java/.../SharedArena.java
//!                segment geometry,       the arena itself: header accessors by
//!                body-slot layouts       name, `bodySlot(i)`, `coldSlot(i)`,
//!                                        `commandSlot(i)`, `pushForceCommand(..)`,
//!                                        `segment(i)`, `readPose(i, out7)` and
//!                                        `rotationOf(i, out4)` (seqlock loops)
//! src/abi.rs     the `mps_unsafe_*`
//!                C entries that
//!                report the same
//!                numbers to a
//!                native host
//! ```
//!
//! The Rust half is *metadata only*: it allocates nothing, owns no arena and
//! never touches host memory except through the caller's `*mut` out-parameters.
//! A host calls it once, at map time, to learn the geometry of the arena it is
//! about to drive; the per-frame work is the Java class, which reads the arena
//! directly. `build.rs` publishes the same numbers to C as
//! `include/mps_unsafe.h`, so a non-Java host gets the identical contract.
//!
//! # The one rule: no number defined here that `mps-arena` already defines
//!
//! `mps-arena` owns the protocol — the header wire format, the command slot, the
//! ring semantics, the segmented layout. Every constant here that it already
//! publishes is a *reference* (`mps_arena::header::OFF_FLAGS as u32`,
//! `mps_arena::CMD_ARG_COUNT as u32`, the `CommandType` discriminants), never a
//! copy, so a wire-format change cannot leave this crate describing yesterday's
//! arena.
//!
//! What is genuinely not in `mps-arena` is the **payload** — the body-slot
//! layouts `mps-core` and `mps-cosmos` actually write, the body cold record
//! `mps-core` appends, and the shipped segment geometry each of them passes in as
//! an `ArenaSpec`. Those are literals here (this crate must not link a physics
//! engine to publish them), and the mirror test
//! `the_published_body_slot_layouts_match_the_real_writers` is what keeps them
//! honest: it builds one real arena of each flavour, writes one body through that
//! crate's own flush path and reads the bytes back at the offsets published by
//! [`layout::CORE_BODY_SLOT`] / [`layout::COSMOS_BODY_SLOT`] (and, for the cold
//! record, at the offsets of [`layout::CORE_BODY_COLD`]).
//!
//! # Modules
//!
//! - [`layout`] — the metadata tables, all `pub const`, plus
//!   [`layout::BodySlotLayout`] / [`layout::BodyColdSlotLayout`] and their
//!   instances (the 128-byte hot slot with the rotation, and the 64-byte cold
//!   record that carries the rarely-read per-body fields).
//! - [`abi`] — the `mps_unsafe_*` `extern "C"` entries, each inside the local
//!   panic barrier (`mps-arena` is dependency-free and ships no `ffi_guard`, so
//!   this crate carries the `catch_unwind` equivalent of
//!   `mps_gpu_abi::guard_status` and does not grow a `mps-core` dependency for
//!   it).

pub mod abi;
pub mod layout;

pub use abi::ABI_VERSION;
pub use layout::{
    BodyColdSlotLayout, BodySlotLayout, CORE_BODY_COLD, CORE_BODY_SLOT, COSMOS_BODY_SLOT,
};
