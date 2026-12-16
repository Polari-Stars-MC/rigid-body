//! Mirror of the loadable GPU stack: the C contract, the loader, the registration
//! entries and the backend/CPU parity tests.
//!
//! The device code itself is not linkable here - it lives in a shared library
//! that this machine may not have - but everything around it is testable, and it
//! is what actually breaks in practice:
//!
//! * the contract: struct sizes, parameter-block offsets, strides and status
//!   codes, cross-checked against the kernel sources `include_str!` reads, so the
//!   host and every backend cannot drift apart without a test failing;
//! * the loader: what happens with no library, with a path that does not exist,
//!   with bytes that are not a library, and the difference between "a library is
//!   loaded" (`available`) and "a device answered" (`loader::device_ready`) -
//!   the distinction the parity tests key their skip on;
//! * the registration entries: a bad path must fail, and must not disturb a
//!   library that is already loaded;
//! * parity, when a device is present: the fluid pair stage through the C ABI,
//!   the rigid contact relaxation through the fork's `PhysicsWorld` (the host
//!   publishes no rigid-GPU C entry), and the soft strain limiter through the
//!   soft-pipeline ABI. With no device, each test asserts that the device path
//!   did *not* run and that the CPU fallback is the reference, bit for bit.
//!
//! The `gpu` feature links `mps-gpu-abi` and `mps-cuda` on purpose: the four
//! backends export the same twelve symbols, so one test binary can link at most
//! one of them. The mirrors above read the other backends as text instead.

pub mod abi_contract;
// Mirror of `mps-cann/src/acl.rs`: the AscendCL runtime loader contract.
pub mod acl;
// Mirror of `mps-gpu/src/backend.rs`: dispatcher candidate order and symbols.
pub mod backend;
// Mirror of `mps-cann/src/binary.rs`: the CANN kernel inventory and lookup.
pub mod binary;
// Mirror of the four backend `device.rs` modules.
pub mod device;
// End to end through the dispatcher, when a backend library is present.
pub mod device_parity;
// Mirror of the two native `driver.rs` modules: result classification.
pub mod driver;
// Mirror of `mps-wgpu/src/fluid.rs`.
pub mod fluid;
// Mirror of `mps-wgpu/src/fluid_kernel.rs`.
pub mod fluid_kernel;
// Mirror of the three backend fluid stages.
pub mod fluid_stage;
// Mirror of the CUDA/OpenCL/CANN kernel entry-point inventory.
pub mod kernels;
pub mod loader_contract;
// Mirror of `mps-cuda/src/nvrtc.rs`.
pub mod nvrtc;
// Mirror of `mps-wgpu/src/rigid.rs`.
pub mod rigid;
// Mirror of `mps-wgpu/src/rigid_kernel.rs`.
pub mod rigid_kernel;
// Mirror of the three backend rigid stages.
pub mod rigid_stage;
// Mirror of `mps-wgpu/src/soft.rs`.
pub mod soft;
// Mirror of `mps-wgpu/src/soft_kernel.rs`.
pub mod soft_kernel;
// Mirror of the three backend soft stages.
pub mod soft_stage;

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
