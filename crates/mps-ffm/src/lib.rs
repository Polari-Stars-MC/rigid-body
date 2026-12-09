//! ABI probe and compatibility cdylib (loaded as `mps_ffm_probe`, or under any
//! name a Java host prefers).
//!
//! Responsibilities:
//!
//! 1. **ABI version probe**: `abi_version` / `abi_supports_ffm` /
//!    `abi_supports_jni`. A JVM host (FFM `Linker` or JNI
//!    `System.loadLibrary`) calls these right after loading to confirm the symbol
//!    surface matches, instead of discovering a silent ABI drift as a failure
//!    later.
//! 2. **Formula-layer error channel**: `last_error_*` / `error_code_name` are
//!    exported here too. The roughly 200 pure-formula C entry points of
//!    `mps-formula` (`chaos_*`, `em_*`, `wo_*`, `rel_*`, ...) can be linked
//!    directly from the JVM through FFM without going through `mps-core`'s world
//!    API, and a host that loads only this probe plus the formula functions could
//!    not read their error slot before. This library statically links the same
//!    `mps-formula`, so the slot the formula entry points write is the slot these
//!    accessors read.
//!
//! **Slot pairing**: the thread-local slot is per **cdylib instance**. A JVM that
//! loads both `mps_rigid_body` (mps-jni) and this library has two copies of the
//! `mps-formula` statics, and the slots are not shared. Read `last_error_*` from
//! the same library that produced the error. `abi_error_slot_note` exports that
//! rule as machine-readable text.

use mps_core::rapier::error as er;
use mps_core::rapier::ffi::Bool;

/// Version of the top-level symbol surface. A host compares this after loading
/// and refuses to work on a mismatch.
///
/// # Version history
///
/// - **v1** initial probe surface;
/// - **v2** additive only (new symbols, no change to existing semantics);
/// - **v3** **breaking**: Cosmos gained a "cosmic domain" level, so
///   `COSMOS_LEVEL_*` moved from `0..=6` to `0..=7` (galaxy 1→2, sector 2→3,
///   barycenter 3→4, star 4→5, planet 5→6, satellite 6→7), the depth budget went
///   from 6 to 7, and the Cosmos arena slot stride went from 160 to 256. A host
///   that hard-codes the old level numbers or slot offsets must be rebuilt —
///   which is exactly what the version bump is for.
/// - **v4** **breaking**: command protocol v3. The shared command ring of both
///   arenas widened its slot from 32 (core) / 40 (cosmos) bytes to a single
///   64-byte layout with `body_index` at offset 4 and `a0..a6` at 8..64, the
///   command numbering was unified, `SetPose`/`SetRotation` carry a quaternion,
///   `AddForceAtPoint` is applied instead of rejected, and a host must declare
///   the protocol version in header `flags` bits 16..32 or every command is
///   rejected.
/// - **v5** **breaking**: segmented arenas. Both arenas may now span several
///   host mappings (1 GiB per segment), so the capacity caps rose from 1e6 to
///   1e8, `MPS_*_MAX_ARENA_TOTAL_BYTES` became a 1 TiB total instead of a
///   256 MiB ceiling, header `flags` bit 0 marks a segmented arena, and eight
///   `*_segment_*` accessors were added per crate. The logical layout, slot
///   strides and command protocol are unchanged, so a host that only reads
///   `address` + `size` keeps working while the arena fits in one segment.
pub const ABI_VERSION: u32 = 5;

#[unsafe(no_mangle)]
pub extern "C" fn abi_version() -> u32 {
    er::ffi_guard(0, || ABI_VERSION)
}

/// FFM availability: this library is a plain `extern "C"` surface, so an FFM
/// `Linker::downcall` reaches it directly.
#[unsafe(no_mangle)]
pub extern "C" fn abi_supports_ffm() -> Bool {
    er::ffi_guard(Bool::FALSE, || Bool::TRUE)
}

/// JNI availability: the JNI symbol surface belongs to `mps_rigid_body`
/// (mps-jni). This library carries no `Java_*` symbols, so a JNI host should load
/// mps-jni. Returning FALSE explicitly means a probe no longer has to discover
/// that through a failed load.
#[unsafe(no_mangle)]
pub extern "C" fn abi_supports_jni() -> Bool {
    er::ffi_guard(Bool::FALSE, || Bool::FALSE)
}

/// Whether the formula-layer C ABI is inside this library's probe coverage: a
/// host can use it to decide "the formula error slot is readable from here".
/// Always TRUE since ABI v2.
#[unsafe(no_mangle)]
pub extern "C" fn abi_supports_formula_ffi() -> Bool {
    er::ffi_guard(Bool::FALSE, || Bool::TRUE)
}

/// Whether the shared-memory arena implementation is compiled into this library.
///
/// A build-time fact that the run-time bundle probe cannot see: a deployment can
/// ship `mps-arena.dll` next to a host library that was built without the arena,
/// and the file's presence then says nothing about whether the host can serve
/// it. TRUE means the `world_*arena*` entries behave as documented; FALSE means
/// they all refuse with `ERR_UNSUPPORTED` (and `world_create_shared_arena` is the
/// entry that says so, with `last_error_*` carrying the reason).
///
/// Additive symbol: it only reports a fact, so it does not change `ABI_VERSION`.
/// The answer comes from `mps-core` itself
/// (`mps_core::rapier::world::arena_compiled`) instead of a second `cfg` test
/// here, so the probe cannot disagree with the implementation it reports on.
#[unsafe(no_mangle)]
pub extern "C" fn abi_supports_arena() -> Bool {
    er::ffi_guard(Bool::FALSE, || {
        Bool::from(mps_core::rapier::world::arena_compiled())
    })
}

/// Machine-readable description of the slot-pairing rule (for probes and logs):
/// inside one JVM the thread-local error slots of the mps-jni and mps-ffm
/// cdylibs are not shared, so an error must be read from the library that
/// reported it. The returned pointer is `'static`, read-only and must not be
/// freed.
///
/// # Safety
///
/// Takes no arguments. The returned pointer refers to a `'static`
/// NUL-terminated string owned by this library: read-only, never freed by the
/// caller.
#[unsafe(no_mangle)]
pub extern "C" fn abi_error_slot_note() -> *const std::os::raw::c_char {
    er::ffi_guard(std::ptr::null(), || {
        c"errors are thread-local per cdylib; read last_error_* from the same library that reported the error".as_ptr()
    })
}

// ---------------------------------------------------------------------------
// Formula-layer error channel: `last_error_code` / `last_error_message` /
// `last_error_clear` / `error_code_name` are not redefined here. They already
// carry `#[no_mangle]` in the mps-core rlib and therefore appear in this
// cdylib's export table once linked. The `mps-formula` statically linked here and
// the one inside mps-core are the same compilation unit, so the slot the formula
// entries write is the slot these four accessors read.
//
// (If mps-core ever stops re-exporting them, forward them here with
// `#[no_mangle]` — but do not define a symbol the rlib already defines, or MSVC
// reports LNK2005.)
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Formula-layer smoke probe: a host calls this once after loading to confirm the
// formula C ABI is really callable and the error slot is really readable
// (invalid input -> ERR_INVALID_ARGUMENT -> `last_error_code` returns 2).
// ERR_OK means the whole chain is healthy; any other code lets the Java side
// conclude "the formula layer is broken".
// ---------------------------------------------------------------------------

/// # Safety
///
/// Takes no arguments and has no side effects (the probe clears the error slot
/// itself).
#[unsafe(no_mangle)]
pub extern "C" fn abi_formula_ffi_healthcheck() -> u32 {
    er::ffi_guard(ERR_INTERNAL_CODE, || {
        use mps_formula::error::{ERR_INVALID_ARGUMENT, ERR_OK};
        er::last_error_clear();
        // Drive a real formula C entry point (`wo_wavenumber`): invalid input
        // must produce a NaN sentinel plus ERR_INVALID_ARGUMENT in the slot, and
        // valid input a definite value with the slot back at OK. Both halves must
        // pass for the chain to count as healthy.
        let bad = mps_formula::wave_optics::wo_wavenumber(-1.0);
        let bad_code = er::last_error_code();
        if !(bad.is_nan() && bad_code == ERR_INVALID_ARGUMENT) {
            return if bad_code == ERR_OK {
                ERR_INTERNAL_CODE
            } else {
                bad_code
            };
        }
        let good = mps_formula::wave_optics::wo_wavenumber(1.0);
        let good_code = er::last_error_code();
        // 2π / 1 m = 6.283185307..., accurate to the last two digits of f64.
        if (good - std::f64::consts::TAU).abs() > 1e-12 || good_code != ERR_OK {
            return if good_code == ERR_OK {
                ERR_INTERNAL_CODE
            } else {
                good_code
            };
        }
        er::last_error_clear();
        ERR_OK
    })
}

/// Local copy of `ERR_INTERNAL` (the probe's own "ran, but the result violates
/// the contract" classification).
const ERR_INTERNAL_CODE: u32 = 6;

// ---------------------------------------------------------------------------
// End-to-end smoke probes (added in v3 without touching `ABI_VERSION`, because
// they only add symbols): a minimal round trip through the real mps-core world
// API, proving "the world surface works too once this probe library is loaded".
// The main world channel is still mps-jni; these probes are the fallback for
// load diagnostics — a JVM that suspects `mps_rigid_body` is broken calls them
// first to tell "the library did not link" apart from "the JNI layer is broken".
// ---------------------------------------------------------------------------

/// Recording round-trip probe: create a world, start recording, capture two
/// frames, stop, export in the two-stage form, then check the blob header
/// (`[2, 0]`) and that the first frame's magic is MPSDR01. Returns ERR_OK (0)
/// when healthy; otherwise an error code (ERR_INTERNAL = 6 means "it ran, but the
/// result violates the contract").
///
/// The probe creates and destroys its own world and leaves no global state; the
/// error slot is cleared to OK at the end.
///
/// # Safety
///
/// Takes no arguments. Internally uses the safe wrappers (`world_create` /
/// `world_destroy`), so no raw pointer is dereferenced out of bounds.
#[unsafe(no_mangle)]
pub extern "C" fn abi_recording_roundtrip_probe() -> u32 {
    er::ffi_guard(ERR_INTERNAL_CODE, || {
        use mps_core::rapier::debug_recording::{
            debug_recording_capture, debug_recording_export, debug_recording_start,
            debug_recording_stop,
        };
        use mps_core::rapier::ffi::Vec3;
        use mps_formula::error::ERR_OK;
        er::last_error_clear();
        // Call the rlib's FFI functions directly: same compilation unit, so the
        // symbols do not travel through the dynamic export table.
        let world = mps_core::rapier::world::world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        if world.is_null() {
            return ERR_INTERNAL_CODE;
        }
        let fail = ERR_INTERNAL_CODE;
        // Start recording, capture twice, stop, export (two-stage form).
        let started = debug_recording_start(world, 16);
        debug_recording_capture(world);
        debug_recording_capture(world);
        let stopped = debug_recording_stop(world);
        let size = debug_recording_export(world, std::ptr::null_mut(), 0);
        if started == 0 || stopped != 2 || size < 2 {
            mps_core::rapier::world::world_destroy(world);
            return fail;
        }
        let mut blob = vec![0.0f64; size as usize];
        let written = debug_recording_export(world, blob.as_mut_ptr(), size);
        mps_core::rapier::world::world_destroy(world);
        if written != size {
            return fail;
        }
        // Header: frame_count == 2, dropped == 0; first frame magic == MPSDR01.
        let frames = blob[0] as u32;
        let dropped = blob[1] as u32;
        let magic = f64::to_bits(blob[2]);
        // MPSDR01 = the f64 bit pattern of "MPSDR01" (bit-identical to the
        // constant in debug_recording.rs).
        const MAGIC_V1: u64 = 0x4d50_5344_5230_3131;
        if frames != 2 || dropped != 0 || magic != MAGIC_V1 {
            return fail;
        }
        er::last_error_clear();
        ERR_OK
    })
}

/// Voxel-bake determinism probe: bake the same 4×2×4 voxel grid twice and compare
/// the resulting box lists element by element (the precondition for the
/// client-side cache). ERR_OK means healthy.
///
/// # Safety
///
/// Takes no arguments. The voxel grid lives on the probe's stack and nothing runs
/// concurrently.
#[unsafe(no_mangle)]
pub extern "C" fn abi_voxel_bake_determinism_probe() -> u32 {
    er::ffi_guard(ERR_INTERNAL_CODE, || {
        use mps_core::rapier::ffi::Vec3;
        use mps_core::rapier::voxel::voxel_bake_boxes;
        use mps_formula::error::ERR_OK;
        er::last_error_clear();
        // 4×2×4 grid: the left half is solid (should merge into one box), the
        // right half is interleaved (several boxes).
        let (sx, sy, sz) = (4u32, 2u32, 4u32);
        let mut voxels = vec![0u8; (sx * sy * sz) as usize];
        for x in 0..2usize {
            for y in 0..sy as usize {
                for z in 0..sz as usize {
                    voxels[(y * sz as usize + z) * sx as usize + x] = 1;
                }
            }
        }
        voxels[3] = 1; // One extra voxel in the top-right corner -> a second box.
        let bake = |out: &mut Vec<f64>| -> u32 {
            voxel_bake_boxes(
                voxels.as_ptr(),
                sx,
                sy,
                sz,
                1.0,
                1.0,
                1.0,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                out.as_mut_ptr(),
                (out.len() / 6).max(1) as u32,
            )
        };
        // Two-stage: query the count first, then allocate and bake.
        let count = bake(&mut Vec::new());
        if count == 0 {
            return ERR_INTERNAL_CODE;
        }
        let mut a = vec![0.0f64; count as usize * 6];
        let n_a = bake(&mut a);
        let mut b = vec![0.0f64; count as usize * 6];
        let n_b = bake(&mut b);
        if n_a != count || n_b != count || a != b {
            return ERR_INTERNAL_CODE;
        }
        er::last_error_clear();
        ERR_OK
    })
}
