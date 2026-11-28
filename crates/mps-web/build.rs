// build.rs — copy the `public/` directory (containing index.html) next to the
// binary so Dioxus fullstack's SSR `ServeConfig::new()` can find it at runtime
// via `current_exe().parent().join("public")`.
//
// This is a *local development* convenience: it makes `cargo run -p mps-web`
// produce a runnable server without requiring the `dx` CLI to bundle assets.
//
// Do not rely on it from CI. The copy is a side effect that lives outside
// cargo's fingerprint tracking: any layer that restores the build-script
// fingerprint while dropping entries at the profile root — `Swatinem/rust-cache`
// does exactly that with `target/<profile>/public` — makes cargo skip this
// script and leaves the directory missing, which panics the SSR runtime. The
// deploy workflow therefore sets `DIOXUS_PUBLIC_PATH` explicitly instead of
// depending on build ordering.
use std::path::{Path, PathBuf};

fn main() {
    let manifest_dir = PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").unwrap());
    let src_public = manifest_dir.join("public");

    // OUT_DIR is typically `<target>/<profile>/build/<pkg>-<hash>/out`.
    // Walk up to the profile dir (.. 4 levels) and place `public/` there,
    // next to the binary.
    let out_dir = PathBuf::from(std::env::var("OUT_DIR").unwrap());
    let profile_dir = out_dir
        .ancestors()
        .nth(3)
        .expect("OUT_DIR should have at least 3 parent dirs to reach the profile dir");

    let dst_public = profile_dir.join("public");

    if !src_public.exists() {
        println!(
            "cargo:warning=mps-web: no `public/` directory found in manifest; SSR will return 404"
        );
        return;
    }

    // Rerun if the public dir contents change.
    println!("cargo:rerun-if-changed=public/");

    copy_dir_recursive(&src_public, &dst_public);
}

fn copy_dir_recursive(src: &Path, dst: &Path) {
    // Surface failures instead of swallowing them: a silently missing
    // `public/` turns into a runtime panic in the SSR server, which is much
    // harder to trace back to the build script.
    if let Err(e) = std::fs::create_dir_all(dst) {
        println!(
            "cargo:warning=mps-web: cannot create {}: {e}",
            dst.display()
        );
        return;
    }
    for entry in std::fs::read_dir(src).expect("failed to read public dir") {
        let entry = entry.expect("bad dir entry");
        let from = entry.path();
        let to = dst.join(entry.file_name());
        if from.is_dir() {
            copy_dir_recursive(&from, &to);
        } else if let Err(e) = std::fs::copy(&from, &to) {
            println!("cargo:warning=mps-web: cannot copy {}: {e}", from.display());
        }
    }
}
