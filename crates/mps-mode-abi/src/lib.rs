//! The C contract between the mps host library and the optional access-mode
//! libraries.
//!
//! # Why this crate exists
//!
//! The engine ships one host library (`mps`, the JNI cdylib) that a host may
//! extend with an optional *access mode*: a second shared library that sits next
//! to it and teaches the host a faster way to read and write the world
//! (`mps-arena` for the shared-memory arena, `mps-unsafe` for the
//! `sun.misc.Unsafe` view of it). The host opens whichever of them is present at
//! run time, exactly the way it opens a GPU backend:
//!
//! ```text
//! mps (host) --dlopen--> mps-arena   (arena mode)
//!            \-----------> mps-unsafe (Unsafe mode)
//! ```
//!
//! Three libraries, and none of them may name a crate of another's world: the
//! host is a JVM cdylib that must not link a physics engine twice, and each mode
//! library must be usable by a host that has never heard of the others. So all
//! three share this module: plain `#[repr(C)]` data, integer status codes and the
//! name of the one symbol each mode library exports. No dependencies, no
//! allocation, no behaviour beyond three helpers, so it links into all three
//! without dragging anything along.
//!
//! # The bundle model
//!
//! A deployment is described by which libraries are shipped, not by a build flag:
//! shipping `mps` alone gives the classic FFI read-back (one JNI call per value,
//! correct everywhere and slowest); `mps` plus `mps-arena` gives **arena mode**
//! (the host maps one buffer per world and reads whole frames out of it); `mps`
//! plus `mps-unsafe` gives **Unsafe mode** (the same arena, read through
//! `sun.misc.Unsafe` for hosts on JDK 8 or Android where `java.lang.foreign` does
//! not exist). Loading both is legal — the modes are additive, and the host
//! reports one state per mode instead of a single "current mode". A missing
//! library is not an error: it means the host keeps the slower path it already
//! had, and the reason is reported so a deployment mistake is visible instead of
//! silent.
//!
//! # The handshake
//!
//! ```text
//! host                                          mode library
//! ─────────────────────────────────────────     ─────────────────────────────
//! dlopen("mps-arena.dll")                    →
//! dlsym("mps_arena_mode_descriptor_v1")      →  *const ModeDescriptor
//! check_descriptor(desc, MODE_ARENA)         →  DESCRIPTOR_OK | a refusal code
//! ```
//!
//! The descriptor is `static` data in the mode library, so it outlives every
//! call and never needs a release entry point. The host reads the four fields it
//! needs (magic, ABI version, mode, contract version) and treats anything it does
//! not understand as a refusal.
//!
//! # One symbol per mode
//!
//! Every mode library exports a symbol named after its own mode
//! ([`ARENA_DESCRIPTOR_SYMBOL`], [`UNSAFE_DESCRIPTOR_SYMBOL`]) instead of one
//! name shared by all of them. The reason is not cosmetic:
//!
//! - **Two mode libraries must be linkable into one binary.** `mps-arena` and
//!   `mps-unsafe` both ship an `rlib` next to their `cdylib`, and a binary that
//!   links both — the mirror test crate, or a host that wants both access paths
//!   in one process — would otherwise contain two definitions of the same global
//!   symbol and fail to link (`LNK2005`, "multiple definition"). Distinct names
//!   make the collision impossible, so no crate needs a build flag to hide its
//!   export.
//! - **The resolved name says which library answered.** A host that resolves a
//!   symbol out of a file learns from the name alone which mode the file claims
//!   to be, before it reads a single field; a single shared name would leave that
//!   question to the descriptor, i.e. to a pointer that must be dereferenced
//!   before anything is known about it.
//!
//! [`descriptor_symbol`] is the one table that maps a mode id to its symbol, so a
//! host and every mode library agree by construction.
//!
//! # The second contract: the record-driven publisher
//!
//! The descriptor answers *which* library is installed. It never let the library
//! do the engine's work, and that is what made a stripped host useless: the
//! shared-memory arena publisher reads `PhysicsWorld`'s private fields, so a
//! host without the publisher could not hand the job to a library that had one.
//!
//! [`publish`] is the second contract of the bundle and answers that: one
//! exported entry point ([`publish::ARENA_PUBLISH_SYMBOL`]) that runs a whole
//! publication frame from a stream of plain body records the host fills through
//! a vtable. The library never sees the world; the host never re-implements the
//! slot writer, the seqlock window, the changed bit or the frame counter. It is
//! versioned separately ([`publish::PUBLISHER_ABI_VERSION`]) because
//! [`MODE_ABI_VERSION`] numbers the descriptor, and that descriptor keeps its
//! version-1 shape and symbol count on purpose: this round adds a symbol, it does
//! not repurpose one.
//!
//! # Rules
//!
//! - Every struct is `#[repr(C)]` and every field is a fixed-width integer or a
//!   fixed-size byte array. No `usize`, no `String`, no `bool`, no Rust enum.
//! - Adding a field or a symbol is not allowed in place: bump
//!   [`MODE_ABI_VERSION`] and add `_v2` names (one per mode, see
//!   [`descriptor_symbol`]), so a stale library is refused instead of misread.
//!   That is the same rule the GPU contract states (`mps-gpu-abi`), and it is the
//!   reason the symbol carries a version suffix.
//! - A descriptor whose `abi_version` is *newer* than [`MODE_ABI_VERSION`] is
//!   refused rather than reinterpreted: the fields this version reads may have
//!   moved, and a misread descriptor is worse than a missing library.
//! - Text crosses as a fixed-size `NUL`-padded byte buffer, never as a Rust
//!   string, so neither side owns the other's allocator.

/// Layout and symbol-set version of this contract.
///
/// A mode library that reports a *newer* number is refused before any other
/// field is trusted; see [`DESCRIPTOR_ABI_TOO_NEW`].
pub const MODE_ABI_VERSION: u32 = 1;

/// Contract v2 of the bundle: the record-driven arena publisher (`mps-arena`
/// exports [`publish::ARENA_PUBLISH_SYMBOL`]).
///
/// Kept out of the crate root's names so the two contracts stay visibly
/// separate: the descriptor says which library answered, [`publish`] lets that
/// library publish a frame. See the module docs for why the descriptor's own
/// version and symbol count are untouched.
pub mod publish;

/// The symbol `mps-arena` exports: `fn() -> *const ModeDescriptor`.
///
/// The trailing `NUL` is part of the bytes so the same constant can be handed to
/// a `dlsym`-shaped lookup unchanged; [`descriptor_symbol`] is the lookup keyed
/// by mode id.
pub const ARENA_DESCRIPTOR_SYMBOL: &[u8] = b"mps_arena_mode_descriptor_v1\0";

/// The symbol `mps-unsafe` exports: `fn() -> *const ModeDescriptor`.
///
/// Same shape and same `NUL` convention as [`ARENA_DESCRIPTOR_SYMBOL`]; the two
/// names differ because two libraries that both define one global name cannot be
/// linked into the same binary.
pub const UNSAFE_DESCRIPTOR_SYMBOL: &[u8] = b"mps_unsafe_mode_descriptor_v1\0";

/// The magic word a well-formed descriptor starts with.
///
/// [`u64::from_le_bytes`] of the ASCII bytes `MPS_MODE`, so the eight bytes read
/// `MPS_MODE` in a hex dump on a little-endian machine, which is what makes a
/// wrong pointer obvious while debugging.
pub const DESCRIPTOR_MAGIC: u64 = u64::from_le_bytes(*b"MPS_MODE");

/// The descriptor symbol of `mode`, or `None` for a mode id this contract does
/// not define.
///
/// The `None` arm is the contract's answer to "which symbol would a library of
/// mode 999 export": there is none, so a host must not resolve anything for it.
/// A `const fn` so a mode library can name its own symbol in a `const` context
/// and a host can compare against it without a table at run time.
pub const fn descriptor_symbol(mode: u32) -> Option<&'static [u8]> {
    match mode {
        MODE_ARENA => Some(ARENA_DESCRIPTOR_SYMBOL),
        MODE_UNSAFE => Some(UNSAFE_DESCRIPTOR_SYMBOL),
        _ => None,
    }
}

/// [`descriptor_symbol`]'s signature, for a host that resolves it.
///
/// The pointer is `static` data inside the mode library: it stays valid for as
/// long as that library is loaded, and it has no release counterpart. A host that
/// unloads the library while it still holds the pointer breaks the rule this
/// contract exists to state, which is why the loader in the host library keeps
/// every `Library` alive for the life of the process.
pub type DescriptorFn = unsafe extern "C" fn() -> *const ModeDescriptor;

// ── Mode ids ────────────────────────────────────────────────────────────────
//
// `1 << mode` is the bit the host's `modesEnabled()` mask uses, so the numbering
// starts at 1 and 3.. is reserved for a later mode: a host that does not know a
// mode id simply never sees its bit set.

/// The shared-memory arena mode (`mps-arena`).
pub const MODE_ARENA: u32 = 1;
/// The `sun.misc.Unsafe` mode (`mps-unsafe`).
pub const MODE_UNSAFE: u32 = 2;
/// Number of mode ids this contract defined at version 1.
pub const MODE_COUNT: usize = 2;

/// Every mode id this contract defines, in ascending order.
pub const MODES: [u32; MODE_COUNT] = [MODE_ARENA, MODE_UNSAFE];

// ── Status codes ────────────────────────────────────────────────────────────
//
// `check_descriptor` answers one of these. They are a closed set on purpose:
// each code names one thing the host can be told to fix (ship the right library,
// upgrade the host, ship the right mode, fix the library's name), and a single
// "not OK" would hide which.

/// The descriptor is well formed and belongs to the expected mode.
pub const DESCRIPTOR_OK: u32 = 0;
/// The first eight bytes are not [`DESCRIPTOR_MAGIC`]: this is not a descriptor,
/// or it is a descriptor of something else entirely.
pub const DESCRIPTOR_BAD_MAGIC: u32 = 1;
/// The library speaks a newer ABI than this host. Refused, never reinterpreted.
pub const DESCRIPTOR_ABI_TOO_NEW: u32 = 2;
/// A well-formed descriptor, but for a different mode than the one being probed.
pub const DESCRIPTOR_MODE_MISMATCH: u32 = 3;
/// The name field is empty, unterminated inside its 16 bytes, or not printable
/// ASCII.
pub const DESCRIPTOR_BAD_NAME: u32 = 4;

/// Capacity of [`ModeDescriptor::name`], including the terminating `NUL`.
pub const NAME_CAPACITY: usize = 16;

/// How many symbols a mode library publishes at contract version 1.
///
/// One: the descriptor entry named by [`descriptor_symbol`] for its own mode.
/// The field exists so a host can tell "this library publishes nothing else yet"
/// from "this library should publish more than I can see"; it is informational,
/// and the host resolves the symbol it needs and treats a miss as its own
/// resolution failure.
pub const MODE_SYMBOLS: u32 = 1;

/// What a mode library tells the host about itself.
///
/// `static` in the mode library, returned by that library's descriptor symbol
/// (see [`descriptor_symbol`]) as a constant pointer: nothing here is allocated
/// per call, so no release entry point exists and a host may copy the whole
/// struct at any time.
///
/// Version 1 is fixed. A field added later means a `ModeDescriptorV2` and a
/// `_v2` symbol name per mode, never an edit here.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModeDescriptor {
    /// [`DESCRIPTOR_MAGIC`]. First, so a dereferenced wrong pointer is caught by
    /// the cheapest possible comparison.
    pub magic: u64,
    /// [`MODE_ABI_VERSION`] of the library. Strictly newer is refused.
    pub abi_version: u32,
    /// Which mode this *is*: [`MODE_ARENA`] or [`MODE_UNSAFE`] — the same value
    /// [`descriptor_symbol`] was called with to find the entry point.
    pub mode: u32,
    /// Version of the symbols the mode library publishes behind the descriptor.
    /// Bumped when a symbol's signature changes, independently of
    /// [`MODE_ABI_VERSION`], which covers the descriptor itself.
    pub contract_version: u32,
    /// Capability bits. Must be zero in version 1; a host ignores what it does
    /// not know, so a later version can set them without a new struct.
    pub flags: u32,
    /// The mode's short name (`arena`, `unsafe`), `NUL`-padded and
    /// `NUL`-terminated. Written by [`write_name`], read by [`read_name`].
    pub name: [u8; NAME_CAPACITY],
    /// Number of symbols published behind the descriptor; [`MODE_SYMBOLS`] today.
    pub symbol_count: u32,
    /// Must be zero.
    pub reserved: u32,
}

impl ModeDescriptor {
    /// A descriptor with nothing filled in.
    ///
    /// `magic` and `abi_version` are already right so the only fields left are
    /// the ones that identify the mode; a zeroed value would fail
    /// [`check_descriptor`] with [`DESCRIPTOR_BAD_MAGIC`], which is exactly what
    /// a mistaken `Default::default()` should do.
    pub const EMPTY: Self = Self {
        magic: DESCRIPTOR_MAGIC,
        abi_version: MODE_ABI_VERSION,
        mode: 0,
        contract_version: 0,
        flags: 0,
        name: [0; NAME_CAPACITY],
        symbol_count: MODE_SYMBOLS,
        reserved: 0,
    };
}

/// Build the descriptor a mode library publishes, at compile time.
///
/// `const`, so a mode library can put the result in a `static` and return its
/// address from its own descriptor symbol (the one [`descriptor_symbol`] names)
/// without ever constructing anything at run time — which is what lets that entry
/// point be panic-free by construction.
///
/// The name is truncated to [`NAME_CAPACITY`] - 1 bytes so the terminating `NUL`
/// always fits; a truncated name still passes [`check_descriptor`] because
/// truncation cannot move the terminator out of the buffer.
pub const fn descriptor(
    mode: u32,
    contract_version: u32,
    symbol_count: u32,
    name: &str,
) -> ModeDescriptor {
    ModeDescriptor {
        magic: DESCRIPTOR_MAGIC,
        abi_version: MODE_ABI_VERSION,
        mode,
        contract_version,
        flags: 0,
        name: pack_name(name),
        symbol_count,
        reserved: 0,
    }
}

/// Write `text` into a descriptor's name field, `NUL`-padded and `NUL`-terminated.
///
/// The runtime twin of [`descriptor`]'s name handling, so a library that builds
/// its descriptor at run time and one that builds it at compile time produce
/// byte-identical fields.
pub fn write_name(descriptor: &mut ModeDescriptor, text: &str) {
    descriptor.name = pack_name(text);
}

/// Read a descriptor's name, up to the first `NUL`.
///
/// An unterminated or non-UTF-8 field reads as `""` instead of panicking: this
/// runs on host-side bytes that [`check_descriptor`] has not necessarily blessed
/// yet.
pub fn read_name(descriptor: &ModeDescriptor) -> &str {
    let end = descriptor
        .name
        .iter()
        .position(|byte| *byte == 0)
        .unwrap_or(NAME_CAPACITY);
    core::str::from_utf8(&descriptor.name[..end]).unwrap_or("")
}

/// [`pack_name`] body: the one place a name is copied into a descriptor.
const fn pack_name(text: &str) -> [u8; NAME_CAPACITY] {
    let mut out = [0u8; NAME_CAPACITY];
    let bytes = text.as_bytes();
    let room = NAME_CAPACITY - 1;
    let take = if bytes.len() < room {
        bytes.len()
    } else {
        room
    };
    let mut index = 0;
    while index < take {
        out[index] = bytes[index];
        index += 1;
    }
    out
}

/// Whether a name field is non-empty, terminated inside its capacity, and
/// printable ASCII.
fn name_is_well_formed(name: &[u8; NAME_CAPACITY]) -> bool {
    let Some(end) = name.iter().position(|byte| *byte == 0) else {
        // No terminator inside the field: a host that copied it as a C string
        // would read past the end of the descriptor.
        return false;
    };
    if end == 0 {
        // Empty: nothing to report, and probably a descriptor whose constructor
        // was never called.
        return false;
    }
    // A mode name is display text and a diagnostics key at once; restricting it
    // to printable ASCII is what keeps both usable without an encoding argument.
    name[..end].iter().all(|byte| (0x20..=0x7e).contains(byte))
}

/// Decide whether a descriptor may be used for `expected_mode`.
///
/// Pure: no allocation, no I/O, no dependence on where the descriptor came from,
/// so the host calls it on a pointer it just resolved and the mirror tests call
/// it on a struct they built.
///
/// The checks run in this order, and the first failure wins, because that is the
/// order in which the information becomes trustworthy: the magic says the bytes
/// are a descriptor at all, the ABI version says which layout they have, the mode
/// says whether it is the one asked for, and only then is the text read.
///
/// Returns [`DESCRIPTOR_OK`] or one of the other `DESCRIPTOR_*` codes. An
/// `abi_version` at or below [`MODE_ABI_VERSION`] is accepted — every field this
/// version reads existed in every older revision — while a newer one is refused
/// with [`DESCRIPTOR_ABI_TOO_NEW`].
pub fn check_descriptor(descriptor: &ModeDescriptor, expected_mode: u32) -> u32 {
    if descriptor.magic != DESCRIPTOR_MAGIC {
        return DESCRIPTOR_BAD_MAGIC;
    }
    if descriptor.abi_version > MODE_ABI_VERSION {
        return DESCRIPTOR_ABI_TOO_NEW;
    }
    if descriptor.mode != expected_mode {
        return DESCRIPTOR_MODE_MISMATCH;
    }
    if !name_is_well_formed(&descriptor.name) {
        return DESCRIPTOR_BAD_NAME;
    }
    DESCRIPTOR_OK
}

/// A short English description of a `DESCRIPTOR_*` code, for reports and test
/// failure messages.
///
/// A name, not an error message: the host formats its own diagnostics around it.
pub fn status_text(status: u32) -> &'static str {
    match status {
        DESCRIPTOR_OK => "ok",
        DESCRIPTOR_BAD_MAGIC => "bad magic",
        DESCRIPTOR_ABI_TOO_NEW => "abi version too new",
        DESCRIPTOR_MODE_MISMATCH => "mode mismatch",
        DESCRIPTOR_BAD_NAME => "bad name",
        _ => "unknown status",
    }
}

// The wire layout is part of the contract, so a silent change is a compile error
// rather than a wrong read on the other side: 8 + 4 + 4 + 4 + 4 + 16 + 4 + 4.
const _: () = assert!(core::mem::size_of::<ModeDescriptor>() == 48);

// `mode` is the field the host dispatches on, so the ids must fit the mask the
// host builds from them.
const _: () = assert!(MODE_UNSAFE < 32);
