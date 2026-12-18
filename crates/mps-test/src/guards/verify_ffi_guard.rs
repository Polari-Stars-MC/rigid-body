//! ffi_guard coverage guard (AGENTS.md: every `extern "C"` entry point uses
//! `ffi_guard`).
//!
//! Statically scans the FFI surface of every shipped library:
//!
//! - `mps-core/src/rapier/**/*.rs`, `mps-cosmos/src`, `mps-formula/src` and
//!   `mps-ffm/src`: every `pub ... extern "C" fn` definition needs a panic
//!   barrier in the body — `ffi_guard` (the full entry point) or `ffi_scalar`
//!   (the scalar-exit variant, the catch_unwind wrapper introduced by `75671f7`,
//!   semantically equivalent).
//! - the two GPU libraries (`mps-gpu`, the dispatcher, and `mps-vulkan`, the
//!   only backend): every `extern "C" fn` needs the `mps-gpu-abi` barrier,
//!   `guard_status` or `guard_len`.
//! - `mps-jni/src`: every `extern "system" fn` needs `ffi_guard`, or a body
//!   that opens straight into one of the three entry macros — whose own bodies
//!   are asserted separately.
//!
//! `mps-gpu-abi` itself exports no function (only function-pointer type
//! aliases), so it has nothing to scan; the GPU libraries are loadable shared
//! objects the host and the dispatcher `dlopen`, and a panic unwinding out of
//! one of them crosses the C ABI into the host, which is what the barrier exists
//! to stop.

#[cfg(test)]
mod tests {
    use crate::fixture_paths::{collect_rs_files, sibling_crate_dir};
    use std::fs;
    use std::path::Path;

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
                // Comments are not evidence: `scan_exports` (GPU/JNI) already
                // strips them, and this scan used to accept a `// ffi_guard goes
                // here` note as a barrier. A body that only *mentions* the guard
                // in prose is exactly the case the rule exists for.
                let code = code_only(&body);
                let guarded = code.contains("ffi_guard") || code.contains("ffi_scalar");
                results.push((name, guarded, i + 1));
                i = j.max(i + 1);
            } else {
                i += 1;
            }
        }
        results
    }

    /// Whether `line` defines an exported entry point of the ABI `abi`
    /// (`extern "C"` / `extern "system"`).
    ///
    /// The marker must be followed by `fn <name>`: a function-pointer *type*
    /// (`type F = unsafe extern "C" fn() -> T`), a function pointer used as a
    /// generic argument (`library.get::<unsafe extern "C" fn()>`), a
    /// foreign-block declaration (`unsafe extern "system" { fn dladdr(..); }`)
    /// and a comment are not definitions and must not be scanned as one — the
    /// GPU libraries carry all of those two shapes.
    fn is_export_def(line: &str, abi: &str) -> bool {
        let line = line.trim_start();
        if line.starts_with("//") {
            return false;
        }
        let Some(at) = line.find(abi) else {
            return false;
        };
        let after = line[at + abi.len()..].trim_start();
        let Some(rest) = after.strip_prefix("fn") else {
            return false;
        };
        let name = rest.trim_start();
        name.starts_with(|c: char| c.is_alphabetic() || c == '_')
    }

    /// The function name of a definition line, for the report.
    fn export_name(line: &str) -> String {
        line.split("fn ")
            .nth(1)
            .and_then(|rest| {
                rest.split(|c: char| !(c.is_alphanumeric() || c == '_'))
                    .next()
            })
            .unwrap_or("<unknown>")
            .to_string()
    }

    /// The body text of the item whose signature starts at `start`, and the
    /// index of the line the next top-level item begins at. Brace-depth
    /// counting from the signature line — the same approximation
    /// [`scan_extern_c`] uses.
    fn item_body(lines: &[&str], start: usize) -> (String, usize) {
        let mut body = String::new();
        let mut depth = 0usize;
        let mut seen_open = false;
        let mut j = start;
        while j < lines.len() {
            let line = lines[j];
            depth += line.matches('{').count();
            depth -= line.matches('}').count();
            if depth > 0 {
                seen_open = true;
            }
            body.push_str(line);
            body.push('\n');
            if seen_open && depth == 0 {
                return (body, j + 1);
            }
            j += 1;
        }
        (body, j)
    }

    /// Drop comments, so a barrier named inside a comment (a cbindgen note, a
    /// remark about the guard itself) does not count as one. Approximate like
    /// the rest of this guard: no string-literal tracking, and no body in the
    /// scanned libraries holds a `//` or `/*` inside a string literal.
    fn code_only(text: &str) -> String {
        let bytes = text.as_bytes();
        let mut out = String::with_capacity(text.len());
        let mut i = 0usize;
        while i < bytes.len() {
            if bytes[i] == b'/' && i + 1 < bytes.len() {
                if bytes[i + 1] == b'/' {
                    while i < bytes.len() && bytes[i] != b'\n' {
                        i += 1;
                    }
                    continue;
                }
                if bytes[i + 1] == b'*' {
                    i += 2;
                    while i + 1 < bytes.len() && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                        i += 1;
                    }
                    i = (i + 2).min(bytes.len());
                    continue;
                }
            }
            let ch = text[i..].chars().next().unwrap_or('\0');
            out.push(ch);
            i += ch.len_utf8();
        }
        out
    }

    /// The body of `macro_rules! <name> { ... }`, brace-matched from its opening
    /// brace. `None` when the macro is gone.
    fn macro_body(content: &str, name: &str) -> Option<String> {
        let header = format!("macro_rules! {name} {{");
        let start = content.find(&header)?;
        let open = start + header.len() - 1;
        let mut depth = 0usize;
        let mut end = open;
        for (offset, ch) in content[open..].char_indices() {
            match ch {
                '{' => depth += 1,
                '}' => {
                    depth -= 1;
                    if depth == 0 {
                        end = open + offset;
                        break;
                    }
                }
                _ => {}
            }
        }
        Some(content[open..=end].to_string())
    }

    /// Scan one file for exported entry-point definitions of `abi`, returning
    /// (function name, whether the body carries a barrier, line number).
    ///
    /// A body is covered when it names one of `barriers` outside comments, or
    /// when it opens straight into one of `delegates` — a macro invocation,
    /// whose generated barrier is asserted where the macro is defined.
    fn scan_exports(
        path: &Path,
        abi: &str,
        barriers: &[&str],
        delegates: &[&str],
    ) -> Vec<(String, bool, usize)> {
        let Ok(content) = fs::read_to_string(path) else {
            return Vec::new();
        };
        let lines: Vec<&str> = content.lines().collect();
        let mut results = Vec::new();
        let mut i = 0usize;
        while i < lines.len() {
            if !is_export_def(lines[i], abi) {
                i += 1;
                continue;
            }
            let name = export_name(lines[i]);
            let (body, next) = item_body(&lines, i);
            // What the body opens with, after the signature's opening brace: a
            // macro invocation means the macro generated this entry.
            let after_open = match body.find('{') {
                Some(at) => body[at + 1..].trim_start(),
                None => "",
            };
            let code = code_only(&body);
            let covered = delegates
                .iter()
                .any(|prefix| after_open.starts_with(prefix))
                || barriers.iter().any(|barrier| code.contains(barrier));
            results.push((name, covered, i + 1));
            i = next.max(i + 1);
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

    /// The two GPU libraries: the dispatcher and its one loadable backend. Every
    /// `extern "C"` export must carry the `mps-gpu-abi` panic barrier
    /// (`guard_status` / `guard_len`) — a panic unwinding out of the backend into
    /// the dispatcher, and from there into the host, is what the barrier exists
    /// to stop.
    #[test]
    fn every_gpu_extern_c_uses_a_guard() {
        // (crate `src` subdirectory, exports it ships today). The numbers are
        // scan-sanity checks: a drifted one means the definition detection
        // stopped matching, not that a library gained an export — the offenders
        // list is what catches a new unguarded export.
        //
        // `mps-vulkan` is the version-2 backend, which exports the eleven names
        // in `DEVICE_SYMBOLS`. `mps-gpu` is the dispatcher: it exports those same
        // eleven on behalf of the backend it selected, plus the two
        // `DISPATCHER_SYMBOLS`, so its scan finds thirteen.
        const CRATES: &[(&str, usize)] = &[
            ("mps-gpu/src", 13),
            ("mps-vulkan/src", 11),
            ("mps-cann/src", 11),
        ];
        let mut offenders = Vec::new();
        let mut checked = 0usize;
        for (subdir, expected) in CRATES {
            let dir = sibling_crate_dir(subdir);
            let mut seen = 0usize;
            for path in collect_rs_files(&dir) {
                for (name, guarded, line) in
                    scan_exports(&path, "extern \"C\"", &["guard_status", "guard_len"], &[])
                {
                    seen += 1;
                    if !guarded {
                        let rel = path.file_name().and_then(|s| s.to_str()).unwrap_or("?");
                        offenders.push(format!("{subdir}/{rel}:{line} {name}"));
                    }
                }
            }
            assert!(
                seen >= *expected,
                "scan sanity: expected {expected}+ extern \"C\" defs in {subdir}, got {seen} \
                 (scan broke? fix definition detection)"
            );
            checked += seen;
        }
        assert!(
            checked >= 24,
            "scan sanity: expected 24+ extern \"C\" defs across the GPU libraries, got {checked} \
             (scan broke? fix definition detection)"
        );
        assert!(
            offenders.is_empty(),
            "extern \"C\" fns in the GPU libraries without guard_status/guard_len \
             (AGENTS.md hard rule):\n  {}",
            offenders.join("\n  ")
        );
    }

    /// `mps-jni` exports `extern "system"` entries, which the `extern "C"` scans
    /// never looked at: the entire Java surface crossed the JNI boundary with
    /// nothing asserting a panic barrier, and a panic there kills the JVM. Two
    /// shapes are allowed — a body that delegates to one of the three entry
    /// macros (the macro's own barrier covers it, asserted by
    /// [`Self::jni_entry_macros_generate_a_barrier`]), and a hand-written body,
    /// which must name `ffi_guard` itself.
    #[test]
    fn every_jni_extern_system_uses_ffi_guard() {
        let dir = sibling_crate_dir("mps-jni/src");
        let mut offenders = Vec::new();
        let mut checked = 0usize;
        for path in collect_rs_files(&dir) {
            // The macro *definitions* expand into the entries; the expansions
            // are asserted by `jni_entry_macros_generate_a_barrier`, so the
            // definition file holds no entry point of its own.
            if path.file_name().and_then(|s| s.to_str()) == Some("macros.rs") {
                continue;
            }
            for (name, guarded, line) in scan_exports(
                &path,
                "extern \"system\"",
                &["ffi_guard"],
                &["jni!(", "jni_e_c!(", "jni_space!("],
            ) {
                checked += 1;
                if !guarded {
                    let rel = path.file_name().and_then(|s| s.to_str()).unwrap_or("?");
                    offenders.push(format!("{rel}:{line} {name}"));
                }
            }
        }
        assert!(
            checked >= 4,
            "scan sanity: expected 4+ extern \"system\" entries in mps-jni, got {checked} \
             (scan broke? fix definition detection)"
        );
        assert!(
            offenders.is_empty(),
            "extern \"system\" fns in mps-jni without ffi_guard (AGENTS.md hard rule):\n  {}",
            offenders.join("\n  ")
        );
    }

    /// The three entry macros generate every ordinary JNI entry, so the barrier
    /// they generate is the only thing standing between a panic in a
    /// Java-facing entry and the JVM: each macro body must wrap the `extern
    /// "system" fn` it expands to in `ffi_guard` itself. The hand-written
    /// entries are covered by [`Self::every_jni_extern_system_uses_ffi_guard`].
    #[test]
    fn jni_entry_macros_generate_a_barrier() {
        let path = sibling_crate_dir("mps-jni/src/macros.rs");
        let content = fs::read_to_string(&path).expect("mps-jni/src/macros.rs is readable");
        for name in ["jni", "jni_e_c", "jni_space"] {
            let body = macro_body(&content, name).unwrap_or_else(|| {
                panic!("macro_rules! {name} is gone from mps-jni/src/macros.rs")
            });
            assert!(
                body.contains("ffi_guard"),
                "the {name}! macro does not wrap the entries it generates in ffi_guard \
                 (AGENTS.md hard rule): a panic would cross into the JVM"
            );
        }
    }
}
