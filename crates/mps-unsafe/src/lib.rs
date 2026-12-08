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
//!
//! # The access-mode bundle entry
//!
//! The `cdylib` target exports one symbol, [`mps_unsafe_mode_descriptor_v1`]: the
//! descriptor that says "this library is the Unsafe access mode, contract
//! version 1". A host probes the file next to itself, reads the descriptor and
//! reports the mode as available; nothing else crosses. The value it returns is
//! [`MODE_DESCRIPTOR`], the same `static` [`mode_descriptor`] hands out, so a
//! host on either path sees one address for the process lifetime.
//!
//! Three decisions around that one symbol are worth stating, because each of them
//! looks arbitrary on its own:
//!
//! - **The symbol carries this mode's name, not the bundle's.** `mps-arena`
//!   exports `mps_arena_mode_descriptor_v1` and this crate exports
//!   `mps_unsafe_mode_descriptor_v1`. Two libraries that both define one global
//!   name cannot be linked into a single binary (`LNK2005`, "multiple
//!   definition"), and `mps-test` links both crates, so the names have to differ.
//!   The consequence is the good one: no Cargo feature has to hide either export,
//!   and a host that resolved a name already knows which library answered.
//! - **The Rust signature is typed and the generated header does not carry it.**
//!   The entry answers `*const mps_mode_abi::ModeDescriptor`. `build.rs` runs
//!   cbindgen over this crate, and cbindgen resolves a type it cannot see by name
//!   — a typed export would put `const ModeDescriptor *…` into `mps_unsafe.h`
//!   with `ModeDescriptor` declared nowhere, and the header would stop compiling
//!   as C11. So `cbindgen.toml` excludes this one name from the header
//!   (`[export] exclude`). Nothing is lost: no C host calls the entry; it is
//!   resolved by name from the loader (`dlsym` / `GetProcAddress`) after
//!   `dlopen`, never linked against, and the loader only ever sees an address.
//! - **It carries no `ffi_guard`.** The rule exists so a panic cannot cross the
//!   boundary, and every entry that does work follows it. This one cannot panic:
//!   its body is the address of a `static` that holds no pointer, no allocation
//!   and no arithmetic, so the compiler folds it to a constant address. A barrier
//!   would catch an unwind that has no edge to travel. The day this entry grows a
//!   real body, it grows a barrier with it.

pub mod abi;
pub mod layout;

pub use abi::ABI_VERSION;
pub use layout::{
    BodyColdSlotLayout, BodySlotLayout, CORE_BODY_COLD, CORE_BODY_SLOT, COSMOS_BODY_SLOT,
};

// ---------------------------------------------------------------------------
// The access-mode bundle entry
// ---------------------------------------------------------------------------

/// Version of the symbols published behind [`mps_unsafe_mode_descriptor_v1`].
///
/// Independent of [`abi::ABI_VERSION`] (the `mps_unsafe_*` metadata contract):
/// that one numbers the C entries a mapped-arena host calls, this one numbers the
/// access-mode handshake described by `mps-mode-abi`.
pub const MODE_CONTRACT_VERSION: u32 = 1;

/// The descriptor this library publishes when a host probes it as Unsafe mode.
///
/// A `static`, so every call of [`mps_unsafe_mode_descriptor_v1`] (and of
/// [`mode_descriptor`]) hands out the same address.
pub static MODE_DESCRIPTOR: mps_mode_abi::ModeDescriptor = mps_mode_abi::descriptor(
    mps_mode_abi::MODE_UNSAFE,
    MODE_CONTRACT_VERSION,
    mps_mode_abi::MODE_SYMBOLS,
    "unsafe",
);

/// The address of [`MODE_DESCRIPTOR`], as a plain Rust function.
///
/// The typed accessor for a Rust caller: it is what the exported
/// [`mps_unsafe_mode_descriptor_v1`] calls, and it answers with the identical
/// pointer. It is also the path a test uses, because the exported name is a
/// loader-level symbol rather than something a Rust caller needs.
pub fn mode_descriptor() -> *const mps_mode_abi::ModeDescriptor {
    &MODE_DESCRIPTOR as *const mps_mode_abi::ModeDescriptor
}

/// The access-mode descriptor: the one symbol this library exports.
///
/// A host resolves it by name (`mps_unsafe_mode_descriptor_v1`, recorded in
/// [`mps_mode_abi::UNSAFE_DESCRIPTOR_SYMBOL`] and returned by
/// [`mps_mode_abi::descriptor_symbol`] for [`mps_mode_abi::MODE_UNSAFE`]), hands
/// the result to [`mps_mode_abi::check_descriptor`] with
/// [`mps_mode_abi::MODE_UNSAFE`] as the expected mode, and only then believes the
/// library is an Unsafe-mode bundle entry. The pointer is the address of
/// [`MODE_DESCRIPTOR`], so it is stable for the process lifetime and has no
/// release counterpart.
///
/// The Rust signature is typed. The generated C header does not declare this
/// entry (`cbindgen.toml` excludes it, because cbindgen cannot name another
/// crate's type and an undeclared type would make the header invalid C11); a C
/// host resolves the address with the loader and reads it as
/// `const struct ModeDescriptor *(*)(void)`, which is the same ABI.
///
/// The export cannot panic — its body is the address of a `static` — so it
/// carries no panic barrier; see the crate docs for the full argument.
#[unsafe(no_mangle)]
pub extern "C" fn mps_unsafe_mode_descriptor_v1() -> *const mps_mode_abi::ModeDescriptor {
    mode_descriptor()
}
