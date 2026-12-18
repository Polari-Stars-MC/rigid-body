//! Mirror of the loadable GPU stack: the version-2 C contract, the dispatcher's
//! candidate resolution, the host's code mappings and the device/CPU parity
//! tests.
//!
//! There is exactly one backend left: `mps-vulkan`, an `f64` implementation of
//! the eleven-symbol contract that the host reaches through the `mps-gpu`
//! dispatcher. The four former backends (`mps-wgpu`, `mps-cuda`, `mps-cann`,
//! `mps-opencl`) and the per-stage mirror files that read their sources are gone;
//! version 2 has no `f32` path and no rigid contact symbol, so a mirror of those
//! files would pin a contract nothing publishes any more.
//!
//! What is testable here without a driver:
//!
//! * `abi_contract`: the numbers the host and the backend agree on - the
//!   `ABI_VERSION = 2`, the 80-byte `f64` parameter block, the stage structs
//!   with their `f64` pointers, every status/API/precision/class code and the
//!   two reserved words of the policy struct;
//! * `backend`: a mirror of `mps-gpu/src/backend.rs` - the single `vulkan`
//!   candidate, the two library spellings, the environment variables and the
//!   rule that one missing symbol rejects the whole library;
//! * `device`: a mirror of the host's `rapier/gpu/device.rs` - an unknown
//!   precision code now falls back to `f64`, an unknown API code still falls
//!   back to Vulkan, and an unknown class to `Unknown`;
//! * `loader_contract`: the loader with no library, with a path that does not
//!   exist, with bytes that are not a library, and the difference between "a
//!   library is loaded" (`available`) and "a device answered"
//!   (`loader::device_ready`) - the distinction the parity tests key their skip
//!   on;
//! * `device_parity`, when a device is present: the fluid pair stage and the
//!   soft strain limiter through the C ABI, compared with the CPU reference in
//!   `f64`. With no device, each test asserts that the device path did *not* run,
//!   that the reason code names a real condition, and that the CPU fallback is
//!   the reference, bit for bit.
//! * `emu64`: the `f64`-on-three-`f32`-limbs arithmetic (`mps-emu64`) the Ascend
//!   kernels transliterate, compared with `f64` itself. It needs no device, which
//!   is the point: with no Ascend hardware in reach, the mirror of the reference
//!   arithmetic is the evidence the CANN backend has.
//!
//! `mps-vulkan` is `cdylib`-only, so nothing here links it. Where a private
//! function or a kernel source has to agree with the contract, the mirror reads
//! the source text instead of pretending to call it.

pub mod abi_contract;
// Mirror of `mps-gpu/src/backend.rs`: dispatcher candidate order and symbols.
pub mod backend;
// Mirror of the host's `rapier/gpu/device.rs`: API, class and precision codes.
pub mod device;
// End to end through the dispatcher, when a backend library is present.
pub mod device_parity;
// Mirror of `mps-emu64/src/lib.rs`: the `f64` on three `f32` limbs the Ascend
// kernels transliterate, compared with `f64` itself rather than with a device.
pub mod emu64;
pub mod loader_contract;

/// Strip comments from Rust- or C-like source text, keeping string literals.
///
/// Source-contract tests must not be satisfied by a marker that only appears in
/// a doc comment or an ordinary comment. This removes `//` line comments and
/// `/* ... */` block comments (including doc comments, which are line or block
/// comments in the lexer). String literals are kept; the body of a Rust raw
/// string is treated as source too, because the kernel sources are embedded in
/// raw strings and their comments must not satisfy an assertion either.
pub(crate) fn code_only(source: &str) -> String {
    let bytes = source.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut at = 0usize;
    while at < bytes.len() {
        if bytes[at] == b'/' && at + 1 < bytes.len() {
            if bytes[at + 1] == b'/' {
                at += 2;
                while at < bytes.len() && bytes[at] != b'\n' {
                    at += 1;
                }
                continue;
            }
            if bytes[at + 1] == b'*' {
                at += 2;
                let mut depth = 1usize;
                while at < bytes.len() && depth > 0 {
                    if bytes[at] == b'/' && at + 1 < bytes.len() && bytes[at + 1] == b'*' {
                        depth += 1;
                        at += 2;
                    } else if bytes[at] == b'*' && at + 1 < bytes.len() && bytes[at + 1] == b'/' {
                        depth -= 1;
                        at += 2;
                    } else {
                        at += 1;
                    }
                }
                out.push(b' ');
                continue;
            }
        }
        if let Some((body_start, hashes)) = raw_string_start(bytes, at) {
            let terminator = {
                let mut terminator = vec![b'"'];
                terminator.extend(std::iter::repeat_n(b'#', hashes));
                terminator
            };
            if let Some(rel) = find_bytes(&bytes[body_start..], &terminator) {
                let body_end = body_start + rel;
                out.extend_from_slice(&bytes[at..body_start]);
                let body = std::str::from_utf8(&bytes[body_start..body_end])
                    .expect("comment stripping preserves UTF-8");
                out.extend_from_slice(code_only(body).as_bytes());
                out.extend_from_slice(&bytes[body_end..body_end + terminator.len()]);
                at = body_end + terminator.len();
                continue;
            }
            out.extend_from_slice(&bytes[at..]);
            break;
        }
        if bytes[at] == b'"' {
            out.push(b'"');
            at += 1;
            while at < bytes.len() {
                out.push(bytes[at]);
                if bytes[at] == b'\\' && at + 1 < bytes.len() {
                    out.push(bytes[at + 1]);
                    at += 2;
                    continue;
                }
                if bytes[at] == b'"' {
                    at += 1;
                    break;
                }
                at += 1;
            }
            continue;
        }
        out.push(bytes[at]);
        at += 1;
    }
    String::from_utf8(out).expect("comment stripping preserves UTF-8")
}

fn is_ident_byte(byte: Option<u8>) -> bool {
    matches!(byte, Some(b) if b.is_ascii_alphanumeric() || b == b'_')
}

/// Return `(body_start, hash_count)` when a raw string starts at `at`.
fn raw_string_start(bytes: &[u8], at: usize) -> Option<(usize, usize)> {
    if is_ident_byte(at.checked_sub(1).map(|index| bytes[index])) {
        return None;
    }
    let mut cursor = at;
    if bytes.get(cursor) == Some(&b'b') {
        cursor += 1;
    }
    if bytes.get(cursor) != Some(&b'r') {
        return None;
    }
    cursor += 1;
    let mut hashes = 0usize;
    while bytes.get(cursor) == Some(&b'#') {
        hashes += 1;
        cursor += 1;
    }
    if bytes.get(cursor) != Some(&b'"') {
        return None;
    }
    Some((cursor + 1, hashes))
}

fn find_bytes(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    if needle.is_empty() || needle.len() > haystack.len() {
        return None;
    }
    haystack
        .windows(needle.len())
        .position(|window| window == needle)
}
