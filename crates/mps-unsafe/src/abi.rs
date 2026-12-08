//! `mps_unsafe::abi` — the `mps_unsafe_*` C entries.
//!
//! # What these entries are for
//!
//! A host that reaches the arena through `sun.misc.Unsafe` (or a hand-written C
//! batch reader) needs the arena's geometry exactly once: at map time, before
//! it writes the first command and before it reads the first body slot. These
//! five symbols answer that question and nothing else — they do not create an
//! arena, allocate, or keep state between calls:
//!
//! | symbol | answers |
//! | --- | --- |
//! | [`mps_unsafe_abi_version`] | which version of *this* contract is installed |
//! | [`mps_unsafe_flags_handshake`] | the word to OR into header `flags` before the first command |
//! | [`mps_unsafe_body_slot_layout`] | where a body slot's fields are, per flavour |
//! | [`mps_unsafe_command_slot_geometry`] | where a command slot's fields are |
//! | [`mps_unsafe_segment_geometry`] | how the arena is cut into host mappings |
//!
//! The numbers themselves live in [`crate::layout`], so a Rust host reads them
//! as constants and a foreign host calls these entries: one definition, two
//! front doors. `build.rs` emits `include/mps_unsafe.h` from this module, so a C
//! host sees the same declarations.
//!
//! # Return convention
//!
//! Every entry returns a `u32` status: [`ERR_OK`] on success, otherwise one of
//! the codes below. The values are the repo's existing error numbering
//! (`mps-core`'s `ERR_OK` / `ERR_NULL_POINTER` / `ERR_INVALID_ARGUMENT` /
//! `ERR_INTERNAL`); they are restated here as literals because this crate must
//! not depend on `mps-core` to publish a status code, and `mps-test` pins the
//! two tables against each other.
//!
//! An out-pointer that is null is *not* an error for the two multi-value
//! entries: a host may pass null for a value it does not need, and the entry
//! skips it. That keeps a one-value host from having to own five temporaries,
//! and is why a null out-pointer can never fault here.
//!
//! # Panics
//!
//! None of these entries can panic by construction, but a panic must never
//! cross the C ABI: `mps-arena` is dependency-free and ships no `ffi_guard`, and
//! this crate deliberately does not grow a `mps-core` dependency for it, so the
//! barrier is local — the same `catch_unwind` shape `mps-gpu-abi` uses
//! (`guard_status`). A caught panic becomes [`ERR_INTERNAL`].

use core::panic::AssertUnwindSafe;

use crate::layout::{self, BodySlotLayout};

/// Version of this metadata contract (the symbol set and the out-parameter
/// shapes).
///
/// Distinct from the *command* protocol version
/// ([`layout::PROTOCOL_VERSION`]): this one changes when the entries below
/// change, that one when the command ring changes. A host that reads a
/// different number than it was built against is talking to a stale library and
/// should refuse it rather than guess.
pub const ABI_VERSION: u32 = 1;

/// The call succeeded.
pub const ERR_OK: u32 = 0;
/// A required out-pointer was null.
pub const ERR_NULL_POINTER: u32 = 1;
/// An argument is outside the domain this build accepts (here: an unknown body
/// slot flavour id).
pub const ERR_INVALID_ARGUMENT: u32 = 2;
/// A lookup named something that does not exist.
pub const ERR_NOT_FOUND: u32 = 3;
/// A capacity was exceeded.
pub const ERR_CAPACITY: u32 = 4;
/// A feature or protocol version this build does not speak.
pub const ERR_UNSUPPORTED: u32 = 5;
/// A panic was caught at the boundary and turned into a status.
pub const ERR_INTERNAL: u32 = 6;

/// The panic barrier every exported symbol runs inside.
///
/// Mirrors `mps_gpu_abi::guard_status` (and `mps-core`'s `ffi_guard`) without
/// taking a dependency on either: a caught panic becomes [`ERR_INTERNAL`]
/// instead of unwinding into the host's C frame, which on this side of the
/// boundary is a JVM that cannot survive it.
///
/// `AssertUnwindSafe` is used because the closures capture raw out-pointers: a
/// `*mut T` is not `UnwindSafe`, and the value it points at is host memory that
/// this crate only ever writes once per call, after the null check.
fn guard_status<F>(f: F) -> u32
where
    F: FnOnce() -> u32,
{
    match std::panic::catch_unwind(AssertUnwindSafe(f)) {
        Ok(status) => status,
        Err(_) => ERR_INTERNAL,
    }
}

/// Store `value` through `out`, unless the host asked for nothing.
///
/// The pointer contract is the one the exported entries document in their
/// `# Safety` sections: `out` is null or points to a writable `u32` that stays
/// valid for the duration of the call.
fn store_u32(out: *mut u32, value: u32) {
    if out.is_null() {
        return;
    }
    unsafe { out.write_unaligned(value) };
}

/// [`store_u32`] for a `u64` out-parameter.
///
/// Same pointer contract, with a `u64` pointee.
fn store_u64(out: *mut u64, value: u64) {
    if out.is_null() {
        return;
    }
    unsafe { out.write_unaligned(value) };
}

/// Report the version of this metadata contract.
///
/// The first symbol a host should call: a mismatched [`ABI_VERSION`] means the
/// rest of the symbol set cannot be trusted, so a host refuses the library
/// instead of probing it.
#[unsafe(no_mangle)]
pub extern "C" fn mps_unsafe_abi_version() -> u32 {
    guard_status(|| ABI_VERSION)
}

/// Report the word a host must OR into the header `flags` field (offset
/// [`layout::HEADER_FLAGS_OFFSET`]) before it writes its first command.
///
/// The value is `PROTOCOL_VERSION << PROTOCOL_SHIFT`, i.e. the command-protocol
/// declaration in bits 16..32; the arena's own flag bits (0..16) are untouched
/// by the OR. The engine's drain rejects the whole batch when the declaration is
/// missing or names another version, so this is a handshake and not a hint.
///
/// Call it once, after mapping and before the first `cmd_write` bump; repeating
/// it is harmless (the OR is idempotent).
#[unsafe(no_mangle)]
pub extern "C" fn mps_unsafe_flags_handshake() -> u32 {
    guard_status(|| layout::FLAGS_HANDSHAKE)
}

/// Fill a [`BodySlotLayout`] for a body-slot flavour id.
///
/// `flavour` is [`layout::FLAVOUR_CORE`] (0, a rigid-body arena) or
/// [`layout::FLAVOUR_COSMOS`] (1, the space simulator). Any other value is
/// refused with [`ERR_INVALID_ARGUMENT`] rather than defaulted: guessing a slot
/// layout would make a host read the wrong words with no diagnostic.
///
/// A host learns which flavour it mapped from the header `magic` word
/// ([`layout::HEADER_MAGIC_OFFSET`]), not from this call.
///
/// # Safety
///
/// `out` must be null or point to a writable [`BodySlotLayout`] valid for the
/// duration of the call. A null `out` is reported as [`ERR_NULL_POINTER`]: the
/// entry has exactly one answer, so a caller asking for nothing is a bug.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_unsafe_body_slot_layout(
    flavour: u32,
    out: *mut BodySlotLayout,
) -> u32 {
    guard_status(|| {
        let Some(slot) = layout::body_slot_layout(flavour) else {
            return ERR_INVALID_ARGUMENT;
        };
        if out.is_null() {
            return ERR_NULL_POINTER;
        }
        // SAFETY: `out` is non-null and, per this function's contract, points to
        // a writable `BodySlotLayout`.
        unsafe { out.write_unaligned(slot) };
        ERR_OK
    })
}

/// Report the geometry of one command slot (command protocol v3).
///
/// All six values come from [`crate::layout`]; each out-pointer may be null, and
/// the values a host passes null for are simply not written:
///
/// - `out_type` — byte offset of `cmd_type` (`u32`);
/// - `out_body` — byte offset of `body_index` (`u32`, an arena index);
/// - `out_arg_base` — byte offset of `a0`, the first `f64` argument;
/// - `out_arg_stride` — distance between two consecutive arguments;
/// - `out_arg_count` — number of `f64` arguments in the slot;
/// - `out_slot_stride` — distance between two slots.
///
/// The slot a host writes is at
/// `cmd_ring_offset + index * slot_stride`, where `cmd_ring_offset` is read from
/// the header ([`layout::HEADER_CMD_RING_OFFSET`]) and `index` is the value the
/// host is about to publish as `cmd_write`.
///
/// # Safety
///
/// Every `out` pointer must be null or point to a writable `u32` valid for the
/// duration of the call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_unsafe_command_slot_geometry(
    out_type: *mut u32,
    out_body: *mut u32,
    out_arg_base: *mut u32,
    out_arg_stride: *mut u32,
    out_arg_count: *mut u32,
    out_slot_stride: *mut u32,
) -> u32 {
    guard_status(|| {
        store_u32(out_type, layout::COMMAND_TYPE_OFFSET);
        store_u32(out_body, layout::COMMAND_BODY_OFFSET);
        store_u32(out_arg_base, layout::COMMAND_ARG_BASE);
        store_u32(out_arg_stride, layout::COMMAND_ARG_STRIDE);
        store_u32(out_arg_count, layout::COMMAND_ARG_COUNT);
        store_u32(out_slot_stride, layout::COMMAND_SLOT_STRIDE);
        ERR_OK
    })
}

/// Report how an arena is cut into host mappings.
///
/// - `out_segment_bytes` — the fixed logical size of one segment (`u64`);
/// - `out_max_segments` — the hard cap on how many segments an arena may span;
/// - `out_segmented_flag` — the header `flags` bit
///   ([`layout::HEADER_FLAGS_OFFSET`]) that says the arena needs more than one
///   mapping, i.e. that the host must map every segment instead of mapping
///   `address()` + `size()` as one buffer.
///
/// Each out-pointer may be null and is then skipped.
///
/// # Safety
///
/// Every `out` pointer must be null or point to a writable value of the type it
/// names (`u64`, `u32`, `u32`) valid for the duration of the call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_unsafe_segment_geometry(
    out_segment_bytes: *mut u64,
    out_max_segments: *mut u32,
    out_segmented_flag: *mut u32,
) -> u32 {
    guard_status(|| {
        store_u64(out_segment_bytes, layout::SEGMENT_BYTES);
        store_u32(out_max_segments, layout::MAX_SEGMENTS);
        store_u32(out_segmented_flag, layout::SEGMENTED_FLAG);
        ERR_OK
    })
}
