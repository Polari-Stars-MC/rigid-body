//! Generates `include/mps_unsafe.h` from the declarations in `src/`.
//!
//! The invocation itself is [`mps_build_common`]'s, exactly like `mps-core`'s
//! `rigid_body.h` and `mps-cosmos`' `cosmos.h`: one cbindgen call, one pinned
//! cbindgen version, one place where "the header the build regenerated" is
//! written. What differs is the *variant*: this header declares no `Vec3`, so it
//! takes [`mps_build_common::run_cbindgen_standalone`] and skips the shared-type
//! guard that the other two headers need for their one common struct.

use std::env;
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-changed=src");
    println!("cargo:rerun-if-changed=cbindgen.toml");
    // The Java sources are not compiled by cargo, but they are part of what this
    // crate publishes; a change there is a change to the crate's output.
    println!("cargo:rerun-if-changed=java");

    let crate_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("manifest dir"));
    mps_build_common::run_cbindgen_standalone(&crate_dir, "mps_unsafe.h");
}
