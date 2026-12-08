//! Shared cbindgen invocation for crates that publish a C header
//! (`mps-core`'s `rigid_body.h`, `mps-cosmos`' `cosmos.h` and `mps-unsafe`'s
//! `mps_unsafe.h`).
//!
//! Before §7 each crate carried its own `build.rs` that differed only by a
//! single `header_path` literal and by the `cbindgen.toml` filename, which
//! forced two copies of the same cbindgen boilerplate. Both crate roots
//! declared an identical `cbindgen = "0.29.4"` build-time dependency. We
//! pull that single 22-line invocation here so:
//!
//! - The cbindgen invocation step (+ version pin + error message) lives in
//!   one place.
//! - Each crate's `build.rs` shrinks to a 3-line call that only pins down
//!   its own `cargo:rerun-if-changed` paths and its `cbindgen.toml` /
//!   `include/<header>.h` names.
//! - Crates that don't need cbindgen don't carry the build dep at all.
//!
//! Usage from a crate's `build.rs`:
//!
//! ```no_run
//! // crates/mps-core/build.rs
//! use std::path::PathBuf;
//!
//! fn main() {
//!     println!("cargo:rerun-if-changed=src");
//!     println!("cargo:rerun-if-changed=cbindgen.toml");
//!     let crate_dir = PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").unwrap());
//!     mps_build_common::run_cbindgen(&crate_dir, "rigid_body.h");
//! }
//! ```
//!
//! See OPTIMIZATION.md §7 for background.

use std::path::Path;

/// Types that both published headers declare with a complete definition.
///
/// `rigid_body.h` and `cosmos.h` are generated from different crates, but a
/// host that links both libraries includes both headers in one translation
/// unit, where a second `struct Tag { ... }` definition of the same tag is a
/// redefinition error (C11 6.7.2.1, and C++ alike) that the `-Wall -Werror`
/// header gate turns into a build failure. Every header therefore wraps the
/// definition in the same include guard: the first header included defines the
/// type, the second reuses it, and either header still compiles on its own.
///
/// The definition itself is cbindgen's output, untouched — only the guard
/// around it is added here, so the layout cannot drift from the Rust struct
/// cbindgen read it from. A name that cbindgen stops emitting panics the build
/// rather than silently producing a header without the type.
const SHARED_TYPES: &[(&str, &str)] = &[("Vec3", "MPS_VEC3_DEFINED")];

/// Comment emitted directly above a guarded shared definition.
const SHARED_TYPE_NOTE: &str = r#"/* Declared by both published headers (`rigid_body.h` and `cosmos.h`).
 * A host that links both libraries includes both headers in one
 * translation unit, where a second definition of this struct tag is a
 * redefinition error (C11 6.7.2.1, and C++ alike). Whichever header is
 * included first owns the definition, so the pair is order-independent
 * and each header is self-contained on its own. */
"#;

/// Wraps each [`SHARED_TYPES`] definition in `include/<header>` with its guard.
///
/// `guard_shared` is false for a header that declares none of them (see
/// [`run_cbindgen_standalone`]); the header is then written exactly as cbindgen
/// rendered it.
///
/// # Panics
///
/// Panics when a listed type is not emitted as a plain `typedef struct <name>`
/// block any more. That means the Rust type or the cbindgen configuration
/// changed shape, and silently writing a header without the guard would restore
/// the redefinition bug this function exists to prevent.
fn guard_shared_types(header: &mut String, header_name: &str, guard_shared: bool) {
    if !guard_shared {
        return;
    }
    for (type_name, guard) in SHARED_TYPES {
        let open = format!("typedef struct {type_name} {{");
        let start = header.find(&open).unwrap_or_else(|| {
            panic!(
                "mps-build-common: {header_name} no longer defines `{type_name}` as `{open}`; \
                 update SHARED_TYPES in crates/mps-build-common/src/lib.rs"
            )
        });
        let close = format!("\n}} {type_name};\n");
        let end = start
            + header[start..].find(&close).unwrap_or_else(|| {
                panic!(
                    "mps-build-common: the `{type_name}` definition in {header_name} does not \
                         end with `{close}`; update SHARED_TYPES"
                )
            })
            + close.len();
        let definition = &header[start..end];
        let guarded =
            format!("{SHARED_TYPE_NOTE}#ifndef {guard}\n#define {guard}\n{definition}#endif\n");
        header.replace_range(start..end, &guarded);
    }
}

/// Invokes cbindgen for the crate located at `crate_dir`, reading its
/// `cbindgen.toml` (falling back to cbindgen defaults if the file is
/// absent), generating a header, and writing it to
/// `crate_dir/include/<header_name>`.
///
/// Definitions of the types listed in [`SHARED_TYPES`] are wrapped in a shared
/// include guard on the way out; see that constant for why.
///
/// # Panics
///
/// Panics with a contextual message if `cbindgen.toml` cannot be read or
/// cbindgen fails to parse the crate. The panic is intentional — build
/// failures are part of the build script contract, and silence would hide
/// header-generation regressions from the CI gate.
pub fn run_cbindgen(crate_dir: &Path, header_name: &str) {
    generate(crate_dir, header_name, true);
}

/// [`run_cbindgen`] for a header that declares none of [`SHARED_TYPES`].
///
/// The shared-type guard is not a general-purpose step: it *panics* when a
/// listed type is absent from the header, because for `rigid_body.h` and
/// `cosmos.h` a missing `Vec3` means cbindgen lost a definition that every host
/// links against. `mps-unsafe`'s `mps_unsafe.h` publishes no value struct at
/// all — integers, one `#[repr(C)]` table and five function declarations — so
/// it would trip that panic on the type it never had. This variant produces the
/// same cbindgen output without the guard, and shares the rest of the
/// invocation (config discovery, the offline `cargo metadata`, the contextual
/// panic messages, the write to `include/<header_name>`) so a fix in one place
/// still reaches all three headers.
pub fn run_cbindgen_standalone(crate_dir: &Path, header_name: &str) {
    generate(crate_dir, header_name, false);
}

/// The one cbindgen invocation; `guard_shared` selects the shared-type guard.
fn generate(crate_dir: &Path, header_name: &str, guard_shared: bool) {
    let include_dir = crate_dir.join("include");
    std::fs::create_dir_all(&include_dir).unwrap_or_else(|err| {
        panic!(
            "mpd-build-common: failed to create {} for cbindgen output: {err}",
            include_dir.display()
        )
    });

    let header_path = include_dir.join(header_name);

    let config =
        cbindgen::Config::from_file(crate_dir.join("cbindgen.toml")).unwrap_or_else(|err| {
            // Fall back to defaults if the file is missing — but panic if
            // it exists but cannot be parsed (likely a TOML typo).
            if crate_dir.join("cbindgen.toml").is_file() {
                panic!(
                    "mpd-build-common: cbindgen.toml exists at {} but failed to parse: {err}",
                    crate_dir.join("cbindgen.toml").display()
                );
            }
            cbindgen::Config::default()
        });

    // `cbindgen::Builder::with_crate` shells out to `cargo metadata` from
    // inside this build script. That nested cargo inherits the build-script
    // environment, which cargo does *not* populate with `CARGO_NET_OFFLINE`,
    // so the nested call happily tries to download every package in the
    // resolve graph — including platform-specific ones the current target
    // never builds (e.g. `alsa` on Windows). On a machine whose cargo
    // registry cache is read-only, or with no network, header generation then
    // fails with a message that points at cbindgen instead of at the real
    // cause. Force the nested call offline: it then cannot reach the network
    // and fails fast if something is genuinely missing.
    //
    // Precondition for that to work: the registry cache must already hold
    // every package in `Cargo.lock` *for all targets*, not just the ones this
    // build compiles. `cargo metadata` resolves the whole workspace graph and
    // reads the manifest of each package in it, so a package gated to a
    // target this job never builds (e.g. `ab_glyph`) must still be on disk —
    // and a narrow `cargo build -p <one crate>` does not fetch it. CI
    // therefore runs `cargo fetch --locked` before building, which is the
    // command that fills the all-target cache; without it this script dies
    // with `failed to download ... --offline was specified`.
    //
    // SAFETY: build scripts are single-threaded at this point and this runs
    // before any thread is spawned.
    unsafe { std::env::set_var("CARGO_NET_OFFLINE", "true") };

    let bindings = cbindgen::Builder::new()
        .with_config(config)
        .with_crate(crate_dir)
        .generate()
        .unwrap_or_else(|err| {
            panic!(
                "mpd-build-common: cbindgen failed to generate {header_name} for {}: {err}",
                crate_dir.display()
            )
        });

    // `write_to_file` would skip the shared-type guard, which has to wrap the
    // definition *cbindgen emitted* — so render to memory first, guard, then
    // write the file.
    let mut bytes = Vec::new();
    bindings.write(&mut bytes);
    let mut header = String::from_utf8(bytes).unwrap_or_else(|err| {
        panic!("mps-build-common: cbindgen output for {header_name} is not UTF-8: {err}")
    });
    guard_shared_types(&mut header, header_name, guard_shared);
    std::fs::write(&header_path, header.as_bytes()).unwrap_or_else(|err| {
        panic!(
            "mps-build-common: failed to write {}: {err}",
            header_path.display()
        )
    });
}
