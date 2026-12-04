//! ffi_guard coverage guard (AGENTS.md: every `extern "C"` entry point uses
//! `ffi_guard`).
//!
//! Statically scans `mps-core/src/rapier/**/*.rs` and `mps-cosmos/src/ffi.rs`:
//! find every `pub ... extern "C" fn` definition and require a panic barrier in the
//! body — `ffi_guard` (the full entry point) or `ffi_scalar` (the scalar-exit
//! variant, the catch_unwind wrapper introduced by `75671f7`, semantically
//! equivalent).

#[cfg(test)]
mod tests {
    use std::fs;
    use std::path::{Path, PathBuf};

    fn collect_rs_files(dir: &Path) -> Vec<PathBuf> {
        let mut out = Vec::new();
        let Ok(entries) = fs::read_dir(dir) else {
            return out;
        };
        for entry in entries.flatten() {
            let p = entry.path();
            if p.is_dir() {
                out.extend(collect_rs_files(&p));
            } else if p.extension().and_then(|s| s.to_str()) == Some("rs") {
                out.push(p);
            }
        }
        out
    }

    fn sibling_crate_dir(subdir: &str) -> PathBuf {
        let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        manifest.parent().expect("crates/ parent").join(subdir)
    }

    /// Scan one file's `pub extern "C"` definitions and return (function name,
    /// whether the body contains a panic barrier (ffi_guard/ffi_scalar), line
    /// number). The body is scanned from the signature line to the next top-level
    /// `}` (approximate — good enough for this guard, since FFI bodies are usually
    /// short).
    fn scan_extern_c(path: &Path) -> Vec<(String, bool, usize)> {
        let Ok(content) = fs::read_to_string(path) else {
            return Vec::new();
        };
        let lines: Vec<&str> = content.lines().collect();
        let mut results = Vec::new();
        let mut i = 0usize;
        while i < lines.len() {
            let line = lines[i];
            let is_def = line.contains("extern \"C\"")
                && line.contains("fn ")
                && !line.trim_start().starts_with("//");
            if is_def {
                let name = line
                    .split("fn ")
                    .nth(1)
                    .and_then(|rest| {
                        rest.split(|c: char| !(c.is_alphanumeric() || c == '_'))
                            .next()
                    })
                    .unwrap_or("<unknown>")
                    .to_string();
                // Body scan: the signature line (with a trailing `{`, or a later
                // line) lifts depth from 0 to ≥1, and the scan ends when depth
                // returns to 0 (the line after the closing `}` is top level — this
                // handles multi-line signatures and a `#[unsafe(no_mangle)]`
                // prefix).
                let mut body = String::new();
                let mut j = i;
                let mut depth = 0usize;
                let mut seen_open = false;
                while j < lines.len() {
                    let l = lines[j];
                    depth += l.matches('{').count();
                    depth -= l.matches('}').count();
                    if depth > 0 {
                        seen_open = true;
                    }
                    body.push_str(l);
                    body.push('\n');
                    if seen_open && depth == 0 {
                        break;
                    }
                    j += 1;
                }
                let guarded = body.contains("ffi_guard") || body.contains("ffi_scalar");
                results.push((name, guarded, i + 1));
                i = j.max(i + 1);
            } else {
                i += 1;
            }
        }
        results
    }

    /// Allow-list of entries that deliberately carry no ffi_guard/ffi_scalar. Every
    /// entry needs a reason comment — a reviewer seeing a new allow-list entry
    /// should challenge it.
    const ALLOWLIST: &[&str] = &[
        // Pure constant construction: returns a repr(C) struct by value, with no
        // pointer, no allocation and no panic path. Wrapping it in ffi_guard would
        // only introduce a meaningless return-value problem (the guard needs a
        // sentinel return value).
        "world_cross_validate_default_config",
        // Pure forwarding shim: tail-calls straight into a full entry point that
        // already carries ffi_guard, so wrapping it a second time only complicates
        // the error-slot semantics (the inner layer already writes the code).
        "fracture_mesh_body_set_trigger_stress",
        // The next three likewise tail-call the set_wheel_field shim, which carries
        // ffi_guard inside.
        "vehicle_controller_set_engine_force",
        "vehicle_controller_set_brake",
        "vehicle_controller_set_steering",
        // tail-calls world_set_region_active (which contains ffi_guard).
        "world_wake_region",
    ];

    #[test]
    fn every_core_extern_c_uses_ffi_guard() {
        let dir = sibling_crate_dir("mps-core/src/rapier");
        let mut offenders = Vec::new();
        let mut checked = 0usize;
        for path in collect_rs_files(&dir) {
            for (name, guarded, line) in scan_extern_c(&path) {
                checked += 1;
                if !guarded && !ALLOWLIST.contains(&name.as_str()) {
                    let rel = path.file_name().and_then(|s| s.to_str()).unwrap_or("?");
                    offenders.push(format!("{rel}:{line} {name}"));
                }
            }
        }
        assert!(
            checked > 800,
            "scan sanity: expected 800+ extern \"C\" defs in mps-core, got {checked} \
             (scan broke? fix collect path)"
        );
        assert!(
            offenders.is_empty(),
            "extern \"C\" fns without ffi_guard (AGENTS.md hard rule):\n  {}",
            offenders.join("\n  ")
        );
    }

    #[test]
    fn every_cosmos_extern_c_uses_ffi_guard() {
        let dir = sibling_crate_dir("mps-cosmos/src");
        let mut offenders = Vec::new();
        let mut checked = 0usize;
        for path in collect_rs_files(&dir) {
            for (name, guarded, line) in scan_extern_c(&path) {
                checked += 1;
                if !guarded && !ALLOWLIST.contains(&name.as_str()) {
                    let rel = path.file_name().and_then(|s| s.to_str()).unwrap_or("?");
                    offenders.push(format!("{rel}:{line} {name}"));
                }
            }
        }
        assert!(
            checked > 30,
            "scan sanity: expected 30+ extern \"C\" defs in mps-cosmos, got {checked}"
        );
        assert!(
            offenders.is_empty(),
            "extern \"C\" fns without ffi_guard (AGENTS.md hard rule):\n  {}",
            offenders.join("\n  ")
        );
    }

    /// The formula crate has its own `ffi_guard`
    /// (`crates/mps-formula/src/error.rs`), which is a separate implementation
    /// from the one in `mps-core`. AGENTS.md's rule ("every `extern "C"` entry
    /// is wrapped in `ffi_guard`") therefore applies here too — but this test
    /// did not exist, so for `mps-formula` the rule was a verbal convention.
    ///
    /// It was clean when the check was added (162/162), which is exactly why an
    /// unguarded entry added tomorrow would have gone unnoticed: nothing was
    /// looking. The scan is text-based, so it cannot prove the guard is *wired
    /// up correctly* — only that the identifier appears inside the body. That is
    /// the same strength the other two scans have.
    #[test]
    fn every_formula_extern_c_uses_ffi_guard() {
        let dir = sibling_crate_dir("mps-formula/src");
        let mut offenders = Vec::new();
        let mut checked = 0usize;
        for path in collect_rs_files(&dir) {
            for (name, guarded, line) in scan_extern_c(&path) {
                checked += 1;
                if !guarded && !FORMULA_ALLOWLIST.contains(&name.as_str()) {
                    let rel = path.file_name().and_then(|s| s.to_str()).unwrap_or("?");
                    offenders.push(format!("{rel}:{line} {name}"));
                }
            }
        }
        assert!(
            checked > 100,
            "scan sanity: expected 100+ extern \"C\" defs in mps-formula, got {checked} \
             (scan broke? fix collect path)"
        );
        assert!(
            offenders.is_empty(),
            "extern \"C\" fns in mps-formula without ffi_guard (AGENTS.md hard rule):\n  {}",
            offenders.join("\n  ")
        );
    }

    /// Deliberate exceptions for `mps-formula`. Keep empty unless a concrete
    /// entry genuinely cannot take a guard; every addition needs a reason
    /// comment here, same policy as `ALLOWLIST`.
    const FORMULA_ALLOWLIST: &[&str] = &[];

    /// `mps-ffm` is a shipped cdylib, and it used to sit outside every scan:
    /// the eight probe exports were the only `extern "C"` entry points in the
    /// workspace that nothing looked at. They now all wrap `er::ffi_guard`.
    #[test]
    fn every_ffm_extern_c_uses_ffi_guard() {
        let dir = sibling_crate_dir("mps-ffm/src");
        let mut offenders = Vec::new();
        let mut checked = 0usize;
        for path in collect_rs_files(&dir) {
            for (name, guarded, line) in scan_extern_c(&path) {
                checked += 1;
                if !guarded {
                    let rel = path.file_name().and_then(|s| s.to_str()).unwrap_or("?");
                    offenders.push(format!("{rel}:{line} {name}"));
                }
            }
        }
        assert!(
            checked >= 8,
            "scan sanity: expected 8 extern \"C\" defs in mps-ffm, got {checked} \
             (scan broke? fix collect path)"
        );
        assert!(
            offenders.is_empty(),
            "extern \"C\" fns in mps-ffm without ffi_guard (AGENTS.md hard rule):\n  {}",
            offenders.join("\n  ")
        );
    }
}
