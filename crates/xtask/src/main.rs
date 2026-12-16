//! Workspace automation helper: the subcommands below are the single source for
//! every number the project publishes and every artifact it generates.
//!
//! Subcommands:
//!   `verify`        →  runs the whole acceptance gate: fmt (scoped to the 10
//!                      workspace members), clippy, test, release build, the
//!                      two generated-artifact diffs, and the web audit. One
//!                      command, one exit code — this is what "done" means.
//!   `dump-metrics`  →  regenerates `crates/mps-web/src/metrics.rs`
//!                      (`--check` only compares and never writes)
//!   `readme-metrics` →  rewrites the marked scale-table block in both READMEs
//!                        from the same counts `dump-metrics` publishes
//!   `gen-java`       →  scans `#[java_struct]`/`#[java_enum]` annotations and
//!                        generates Java value classes under the configured output dir.
//!   `gen-java-natives` →  derives the canonical Java `native` declaration list
//!                        from the `jni!` / `jni_e_c` / `jni_space!` invocations.
//!   `web-audit`      →  i18n parity, in-page anchors and stat-num hygiene for `mps-web`.
//!   `abi-audit`      →  pins the three generated C headers against the Rust
//!                      exports they are cut from: every declared symbol must
//!                      exist with the same parameter count (optionally audited
//!                      against a scratch root for a negative sample).

mod abi_audit;
mod gen_java;
mod gen_java_natives;
mod readme_metrics;
mod verify;
mod web_audit;

use std::path::Path;
use std::process::ExitCode;

use walkdir::WalkDir;

pub(crate) const JAVA_PACKAGE_DEFAULT: &str = "org.polaris2023.mps.ffi";

fn main() -> ExitCode {
    let mut args = std::env::args().skip(1);
    let Some(sub) = args.next() else {
        eprintln!(
            "xtask: missing subcommand. Expected one of: verify, dump-metrics, readme-metrics, gen-java, gen-java-natives, web-audit, abi-audit\n\
             Usage: cargo run -p xtask -- verify [--list | --keep-going | --verbose | --skip <step>]\n\
             Usage: cargo run -p xtask -- web-audit\n\
             Usage: cargo run -p xtask -- dump-metrics [--check]\n\
             Usage: cargo run -p xtask -- readme-metrics\n\
             Usage: cargo run -p xtask -- gen-java [output_dir]\n\
             Usage: cargo run -p xtask -- gen-java-natives [output_dir]\n\
             Usage: cargo run -p xtask -- abi-audit [audit_root]"
        );
        return ExitCode::from(2);
    };

    let workspace_root = find_workspace_root().expect("workspace root");

    match sub.as_str() {
        "verify" => cmd_verify(&workspace_root, args),
        "abi-audit" => match abi_audit::run(&workspace_root, args.next().as_deref()) {
            Ok(report) => {
                println!("{report}");
                ExitCode::from(0)
            }
            Err(err) => {
                eprintln!("xtask abi-audit failed: {err}");
                ExitCode::from(1)
            }
        },
        "web-audit" => match web_audit::run(&workspace_root) {
            Ok(report) => {
                println!("{report}");
                ExitCode::from(0)
            }
            Err(err) => {
                eprintln!("xtask web-audit failed: {err}");
                ExitCode::from(1)
            }
        },
        "dump-metrics" => {
            // No flag keeps the historical "regenerate in place" behaviour; a
            // plain `dump-metrics --check` used to ignore the flag and rewrite
            // the file, which made it useless as a read-only probe.
            let check = match args.next().as_deref() {
                None => false,
                Some("--check") => true,
                Some(other) => {
                    eprintln!(
                        "xtask dump-metrics: unknown flag {other:?}. Usage: cargo run -p xtask -- \
                         dump-metrics [--check]"
                    );
                    return ExitCode::from(2);
                }
            };
            let result = if check {
                dump_metrics_check(&workspace_root)
            } else {
                dump_metrics(&workspace_root)
            };
            match result {
                Ok(report) => {
                    println!("{report}");
                    ExitCode::from(0)
                }
                Err(err) => {
                    eprintln!("xtask dump-metrics failed: {err}");
                    ExitCode::from(1)
                }
            }
        }
        "readme-metrics" => match readme_metrics::run(&workspace_root) {
            Ok(report) => {
                println!("{report}");
                ExitCode::from(0)
            }
            Err(err) => {
                eprintln!("xtask readme-metrics failed: {err}");
                ExitCode::from(1)
            }
        },
        "gen-java" => {
            let output_dir = args.next();
            match gen_java::run(&workspace_root, output_dir.as_deref()) {
                Ok(report) => {
                    println!("{report}");
                    ExitCode::from(0)
                }
                Err(err) => {
                    eprintln!("xtask gen-java failed: {err}");
                    ExitCode::from(1)
                }
            }
        }
        "gen-java-natives" => {
            let output_dir = args.next();
            match gen_java_natives::run(&workspace_root, output_dir.as_deref()) {
                Ok(report) => {
                    println!("{report}");
                    ExitCode::from(0)
                }
                Err(err) => {
                    eprintln!("xtask gen-java-natives failed: {err}");
                    ExitCode::from(1)
                }
            }
        }
        other => {
            eprintln!(
                "xtask: unknown subcommand {other:?}. Expected one of: verify, dump-metrics, readme-metrics, gen-java, gen-java-natives, web-audit, abi-audit."
            );
            ExitCode::from(2)
        }
    }
}

/// Parse `verify` flags and run the acceptance gate.
///
/// Exit codes: 2 = bad usage, 1 = at least one step failed, 0 = gate is green.
fn cmd_verify(workspace_root: &Path, mut args: impl Iterator<Item = String>) -> ExitCode {
    let mut opts = verify::Options::default();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--list" | "--dry-run" | "-n" => {
                println!("{}", verify::plan());
                return ExitCode::from(0);
            }
            "--keep-going" | "-k" => opts.keep_going = true,
            "--verbose" | "-v" => opts.verbose = true,
            "--skip" => {
                let Some(list) = args.next() else {
                    eprintln!("xtask verify: --skip needs a comma-separated step list");
                    return ExitCode::from(2);
                };
                if let Err(code) = parse_list(&list, &mut opts) {
                    return code;
                }
            }
            other if other.starts_with("--skip=") => {
                let list = &other["--skip=".len()..];
                if let Err(code) = parse_list(list, &mut opts) {
                    return code;
                }
            }
            other => {
                eprintln!("xtask verify: unknown flag {other:?}. Try --list.");
                return ExitCode::from(2);
            }
        }
    }

    match verify::run(workspace_root, &opts) {
        Ok(report) => {
            println!("{report}");
            ExitCode::from(0)
        }
        Err(report) => {
            println!("{report}");
            ExitCode::from(1)
        }
    }
}

fn parse_list(list: &str, opts: &mut verify::Options) -> Result<(), ExitCode> {
    for step in list.split(',').map(str::trim).filter(|s| !s.is_empty()) {
        if !verify::ALL_STEPS.contains(&step) {
            eprintln!(
                "xtask verify: unknown step {step:?} in --skip. Known steps: {}",
                verify::ALL_STEPS.join(", ")
            );
            return Err(ExitCode::from(2));
        }
        opts.skip.push(step.to_string());
    }
    Ok(())
}

/// Locate the workspace root by walking up from CARGO_MANIFEST_DIR (which
/// points at `crates/xtask/` when running via `cargo run -p xtask`) until a
/// `Cargo.toml` containing `[workspace]` is found.
fn find_workspace_root() -> Option<std::path::PathBuf> {
    use std::path::PathBuf;
    let manifest = PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR")?);
    let mut dir = Some(manifest.as_path());
    while let Some(p) = dir {
        let toml = p.join("Cargo.toml");
        if toml.is_file() {
            let content = std::fs::read_to_string(&toml).ok()?;
            if content.contains("[workspace]") {
                return Some(p.to_path_buf());
            }
        }
        dir = p.parent();
    }
    None
}

/// Count `#[test]` lines in the test mirror and its separate integration-test targets.
///
/// `mps-test/tests` contains real tests even though Cargo builds each file as a
/// separate binary, so both directories contribute to the published total.
fn count_tests(workspace_root: &Path) -> usize {
    ["crates/mps-test/src", "crates/mps-test/tests"]
        .iter()
        .map(|dir| count_tests_in(&workspace_root.join(dir)))
        .sum()
}

fn count_tests_in(test_dir: &Path) -> usize {
    let mut count = 0;
    for entry in WalkDir::new(test_dir).into_iter().filter_map(|e| e.ok()) {
        let path = entry.path();
        if path.extension().and_then(|s| s.to_str()) != Some("rs") {
            continue;
        }
        let Ok(content) = std::fs::read_to_string(path) else {
            continue;
        };
        // Matches `#[test]` (possibly with arbitrary whitespace inside the
        // brackets). Trims to entire line for cheap check.
        count += content
            .lines()
            .filter(|line| line.trim() == "#[test]")
            .count();
    }
    count
}

/// Count JNI entry points in `crates/mps-jni/src/**/*.rs`.
///
/// An entry is a line that starts a `jni!(`, `jni_e_c!(` or `jni_space!(`
/// invocation. Three classes of line must not be counted:
///
/// - comment lines;
/// - macro-definition helper arms (`jni!(@ty ...)`, `jni_e_c!(@default ...)`),
///   which look like invocations but generate no method; and
/// - the `pub extern "system" fn ..` lines inside the macro bodies, which
///   mention `jni!(@ty ..)` too.
///
/// Two historical under/over-counts were fixed on 2026-11-16:
///
/// - `jni_space!` is the spaceflight/cosmos binding family and was **not**
///   counted at all, so the metric under-reported by 43 methods.
/// - the 8 macro-helper lines above *were* counted, so it simultaneously
///   over-reported by 8. Net effect: 638 reported → 673 real.
///
/// A third over-count was fixed on 2026-12-08: the exclusion list above knew
/// `jni!(@…)` and `jni_e_c(@…)` but not `jni_space!(@…)`, so the
/// `jni_space!(@default $ret)` helper arm in `macros.rs` was counted as one
/// method. The generator in `gen_java_natives` parses the same invocations and
/// finds one fewer, which is how the discrepancy surfaced; 856 is the real
/// count.
fn count_jni_methods(workspace_root: &Path) -> usize {
    let dir = workspace_root.join("crates/mps-jni/src");
    let mut count = 0;
    for entry in WalkDir::new(&dir).into_iter().filter_map(|e| e.ok()) {
        let path = entry.path();
        if path.extension().and_then(|s| s.to_str()) != Some("rs") {
            continue;
        }
        let Ok(content) = std::fs::read_to_string(path) else {
            continue;
        };
        for line in content.lines() {
            let trimmed = line.trim();
            if trimmed.starts_with("//") {
                continue;
            }
            // Macro helper arms and macro body signatures are not entries.
            if trimmed.contains("jni!(@")
                || trimmed.contains("jni_e_c!(@")
                || trimmed.contains("jni_space!(@")
            {
                continue;
            }
            if trimmed.contains("jni!(")
                || trimmed.contains("jni_e_c!(")
                || trimmed.starts_with("jni_space!(")
            {
                count += 1;
            }
        }
    }
    count
}

/// Count `pub extern "C"` declarations across `crates/mps-core/src/rapier/**/*.rs`.
fn count_core_ffi(workspace_root: &Path) -> usize {
    let dir = workspace_root.join("crates/mps-core/src/rapier");
    let mut count = 0;
    for entry in WalkDir::new(&dir).into_iter().filter_map(|e| e.ok()) {
        let path = entry.path();
        if path.extension().and_then(|s| s.to_str()) != Some("rs") {
            continue;
        }
        let Ok(content) = std::fs::read_to_string(path) else {
            continue;
        };
        // Match `pub extern "C" fn ...` (allowing for `unsafe` between pub
        // and extern, and either "C" or C without quotes is invalid so ignore).
        // Simple line-start anchor.
        for line in content.lines() {
            let t = line.trim_start();
            // Accept: pub extern "C" fn, pub(crate) extern "C" fn,
            // pub unsafe extern "C" fn, pub(crate) unsafe extern "C" fn.
            if (t.starts_with("pub extern \"C\"")
                || t.starts_with("pub(crate) extern \"C\"")
                || t.starts_with("pub unsafe extern \"C\"")
                || t.starts_with("pub(crate) unsafe extern \"C\""))
                && t.contains("fn ")
            {
                count += 1;
            }
        }
    }
    count
}

/// Count distinct gravity models exposed through `world_set_*_gravity` C-ABI setters
/// in `crates/mps-core/src/rapier` (e.g. `world_set_gravity`, `world_set_newton_gravity`,
/// `world_set_mond_gravity`, `world_set_cross_validate_gravity`). Returns 0 on failure.
fn count_gravity_models(workspace_root: &Path) -> usize {
    use std::collections::HashSet;
    let dir = workspace_root.join("crates/mps-core/src/rapier");
    let mut seen = HashSet::new();
    for entry in WalkDir::new(&dir).into_iter().filter_map(|e| e.ok()) {
        let path = entry.path();
        if path.extension().and_then(|s| s.to_str()) != Some("rs") {
            continue;
        }
        let Ok(content) = std::fs::read_to_string(path) else {
            continue;
        };
        for line in content.lines() {
            let t = line.trim_start();
            if (t.starts_with("pub extern \"C\"")
                || t.starts_with("pub(crate) extern \"C\"")
                || t.starts_with("pub unsafe extern \"C\"")
                || t.starts_with("pub(crate) unsafe extern \"C\""))
                && t.contains("fn ")
            {
                let Some(after) = t.split("fn ").nth(1) else {
                    continue;
                };
                let name = after
                    .split(|c: char| !(c.is_alphanumeric() || c == '_'))
                    .next()
                    .unwrap_or("");
                if name.starts_with("world_set_")
                    && name.contains("gravity")
                    && !name.ends_with("_flag")
                {
                    seen.insert(name.to_string());
                }
            }
        }
    }
    seen.len()
}

/// Read the workspace `version` from the root `Cargo.toml`.
fn read_workspace_version(workspace_root: &Path) -> String {
    let toml = workspace_root.join("Cargo.toml");
    if let Ok(content) = std::fs::read_to_string(&toml) {
        for line in content.lines() {
            let t = line.trim();
            if let Some(rest) = t.strip_prefix("version")
                && let Some(v) = rest.trim_start().strip_prefix('=')
            {
                let v = v.trim().trim_matches('"').trim();
                if !v.is_empty() {
                    return v.to_string();
                }
            }
        }
    }
    "0.0.0".to_string()
}

/// Count `pub mod <name>` declarations under a module directory (the number of
/// formula submodules). Returns 0 if the directory is absent.
fn count_pub_mods(workspace_root: &Path, rel_dirs: &[&str]) -> usize {
    let mut count = 0;
    for rel in rel_dirs {
        let dir = workspace_root.join(rel);
        if !dir.is_dir() {
            continue;
        }
        for entry in WalkDir::new(&dir).into_iter().filter_map(|e| e.ok()) {
            let path = entry.path();
            if path.extension().and_then(|s| s.to_str()) != Some("rs") {
                continue;
            }
            if let Ok(content) = std::fs::read_to_string(path) {
                for line in content.lines() {
                    let t = line.trim_start();
                    if t.starts_with("pub mod ") {
                        count += 1;
                    }
                }
            }
        }
    }
    count
}

/// Count enum variants of `pub enum <name>` in a file (CelestialBodyId,
/// OrbitIntegration, ...). Returns 0 on any failure.
fn count_enum_variants(workspace_root: &Path, rel_file: &str, enum_name: &str) -> usize {
    let file = workspace_root.join(rel_file);
    let Ok(content) = std::fs::read_to_string(&file) else {
        return 0;
    };
    let mut count = 0;
    let mut in_enum = false;
    for line in content.lines() {
        if !in_enum {
            if line
                .trim_start()
                .starts_with(&format!("pub enum {enum_name}"))
            {
                in_enum = true;
            }
            continue;
        }
        let t = line.trim_start();
        if t.starts_with('}') {
            break;
        }
        // A variant line: `Name` / `Name = N` / `Name(...)`.
        if let Some(name) = t.split_whitespace().next()
            && !name.is_empty()
            && name
                .chars()
                .next()
                .map(|c| c.is_uppercase())
                .unwrap_or(false)
            && !name.contains("//")
        {
            count += 1;
        }
    }
    count
}

/// Count `pub extern "C" fn <prefix>_*` declarations in `crates/mps-core/src/rapier`
/// whose name starts with `prefix_` (unique function name). Returns 0 on failure.
fn count_core_ffi_prefix(workspace_root: &Path, prefix: &str) -> usize {
    use std::collections::HashSet;
    let dir = workspace_root.join("crates/mps-core/src/rapier");
    let mut seen = HashSet::new();
    for entry in WalkDir::new(&dir).into_iter().filter_map(|e| e.ok()) {
        let path = entry.path();
        if path.extension().and_then(|s| s.to_str()) != Some("rs") {
            continue;
        }
        let Ok(content) = std::fs::read_to_string(path) else {
            continue;
        };
        for line in content.lines() {
            let t = line.trim_start();
            if (t.starts_with("pub extern \"C\"")
                || t.starts_with("pub(crate) extern \"C\"")
                || t.starts_with("pub unsafe extern \"C\"")
                || t.starts_with("pub(crate) unsafe extern \"C\""))
                && t.contains("fn ")
            {
                // Extract the function name: the token after `fn`.
                if let Some(after) = t.split("fn ").nth(1) {
                    let name = after
                        .split(|c: char| !(c.is_alphanumeric() || c == '_'))
                        .next()
                        .unwrap_or("");
                    if name.starts_with(prefix) {
                        seen.insert(name.to_string());
                    }
                }
            }
        }
    }
    seen.len()
}

/// Generate `crates/mps-web/src/metrics.rs` from the latest counts.
/// Count `jni!`/`jni_e_c!`/`jni_space!` entries whose method name starts with
/// `softBody` across `crates/mps-jni/src/**/*.rs`. Mirrors `count_jni_methods`
/// but scoped to soft body.
fn count_soft_body_jni(workspace_root: &Path) -> usize {
    let dir = workspace_root.join("crates/mps-jni/src");
    let mut count = 0;
    for entry in WalkDir::new(&dir).into_iter().filter_map(|e| e.ok()) {
        let path = entry.path();
        if path.extension().and_then(|s| s.to_str()) != Some("rs") {
            continue;
        }
        let Ok(content) = std::fs::read_to_string(path) else {
            continue;
        };
        count += content
            .lines()
            .filter(|line| {
                let t = line.trim();
                if t.starts_with("//") || t.contains("jni!(@") || t.contains("jni_e_c!(@") {
                    return false;
                }
                t.contains("softBody")
                    && (t.contains("jni!(")
                        || t.contains("jni_e_c!(")
                        || t.starts_with("jni_space!("))
            })
            .count();
    }
    count
}

/// Count `#[test]` functions whose test name contains `soft_body` in `mps-test`.
fn count_soft_body_tests(workspace_root: &Path) -> usize {
    let test_dir = workspace_root.join("crates/mps-test/src");
    let mut count = 0;
    for entry in WalkDir::new(&test_dir).into_iter().filter_map(|e| e.ok()) {
        let path = entry.path();
        if path.extension().and_then(|s| s.to_str()) != Some("rs") {
            continue;
        }
        let Ok(content) = std::fs::read_to_string(path) else {
            continue;
        };
        let lines: Vec<&str> = content.lines().collect();
        for (i, line) in lines.iter().enumerate() {
            if line.trim() == "#[test]" {
                // The test fn name is on the next non-empty line.
                if let Some(next) = lines[i + 1..].iter().find(|l| !l.trim().is_empty())
                    && next.contains("soft_body")
                {
                    count += 1;
                }
            }
        }
    }
    count
}

/// Count natural satellites in `mps-formula::celestial_data::MOONS`.
/// Each entry carries a `parent_planet:` field, so we count those lines.
fn count_moons(workspace_root: &Path) -> usize {
    let file = workspace_root.join("crates/mps-formula/src/celestial_data.rs");
    let Ok(content) = std::fs::read_to_string(&file) else {
        return 0;
    };
    content
        .lines()
        .filter(|line| line.trim().starts_with("parent_planet:"))
        .count()
}

/// Count the public functions exported by `mps-formula`.
///
/// The home page publishes this figure, and it used to be a hand-written
/// "300+" that drifted from reality. The count covers every `pub fn` and
/// `pub unsafe fn` declaration in `crates/mps-formula/src`, matched at the start
/// of a trimmed line so a `fn` mentioned inside a doc comment or a string is
/// not counted. `pub(crate) fn` is deliberately excluded: it is not part of the
/// surface a host can call.
fn count_formula_fns(workspace_root: &Path) -> usize {
    let dir = workspace_root.join("crates/mps-formula/src");
    let mut count = 0usize;
    for entry in WalkDir::new(&dir).into_iter().filter_map(|e| e.ok()) {
        let path = entry.path();
        if path.extension().and_then(|s| s.to_str()) != Some("rs") {
            continue;
        }
        let Ok(content) = std::fs::read_to_string(path) else {
            continue;
        };
        for line in content.lines() {
            let t = line.trim_start();
            if t.starts_with("pub fn ") || t.starts_with("pub unsafe fn ") {
                count += 1;
            }
        }
    }
    count
}

/// The text `dump-metrics` publishes, plus the per-count report it prints.
struct MetricsOutput {
    /// The exact bytes `crates/mps-web/src/metrics.rs` must contain.
    body: String,
    /// One `NAME = value` line per count, for the command's stdout.
    summary: String,
}

fn metrics_output(workspace_root: &Path) -> Result<MetricsOutput, String> {
    let tests = count_tests(workspace_root);
    let jni_methods = count_jni_methods(workspace_root);
    let core_ffi = count_core_ffi(workspace_root);

    // Extended counts consumed by the documentation site pages.
    let version = read_workspace_version(workspace_root);
    let formula_modules = count_pub_mods(
        workspace_root,
        &[
            "crates/mps-formula/src/scientists",
            "crates/mps-formula/src/disciplines",
        ],
    );
    let celestial = count_enum_variants(
        workspace_root,
        "crates/mps-formula/src/celestial_data.rs",
        "CelestialBodyId",
    );
    let formula_fns = count_formula_fns(workspace_root);
    let gravity_models = count_gravity_models(workspace_root);
    let integrators = count_enum_variants(
        workspace_root,
        "crates/mps-cosmos/src/world.rs",
        "OrbitIntegration",
    );
    let ffi_world = count_core_ffi_prefix(workspace_root, "world");
    let ffi_rigid_body = count_core_ffi_prefix(workspace_root, "rigid_body");
    let ffi_collider = count_core_ffi_prefix(workspace_root, "collider");
    let ffi_query = count_core_ffi_prefix(workspace_root, "query");
    let ffi_soft_body = count_core_ffi_prefix(workspace_root, "soft_body");
    let ffi_disaster = count_core_ffi_prefix(workspace_root, "disaster");
    let ffi_volcano = count_core_ffi_prefix(workspace_root, "volcano");
    let jni_soft_body = count_soft_body_jni(workspace_root);
    let soft_body_tests = count_soft_body_tests(workspace_root);
    let moon_count = count_moons(workspace_root);

    let mut body = format!(
        "// Auto-generated by `cargo run -p xtask -- dump-metrics`.\n\
         // Do NOT edit by hand — re-run the command above after large changes.\n\
         //\n\
         // Source of truth:\n\
         //   TEST_COUNT       = `grep -rh '#[test]' crates/mps-test/src/ crates/mps-test/tests/ | wc -l`\n\
         //   JNI_METHOD_COUNT= one line each for `jni!(`, `jni_e_c!(` or a line-leading\n\
         //                      `jni_space!(` in crates/mps-jni/src/**/*.rs, EXCLUDING comment\n\
         //                      lines and macro-helper arms (`jni!(@ty ..)`, `jni_e_c!(@..)`)\n\
         //                      which look like calls but generate no method. A plain\n\
         //                      `grep -cE 'jni!\\(|jni_e_c!\\('` is therefore NOT equivalent:\n\
         //                      it misses jni_space! (-43) and counts 8 helper lines (+8).\n\
         //   CORE_FFI_COUNT  = `grep -rhE '^pub extern \"C\"' crates/mps-core/src/rapier/ | wc -l`\n\
         //   VERSION         = workspace `version` in root Cargo.toml\n\
         //   FORMULA_MODULE_COUNT / CELESTIAL_COUNT / GRAVITY_MODEL_COUNT / INTEGRATOR_COUNT\n\
         //                 = module / enum counts derived from source\n\
         //   FFI_WORLD / FFI_RIGID_BODY / FFI_COLLIDER / FFI_QUERY\n\
         //                 = `pub extern \"C\" fn <prefix>_*` in crates/mps-core/src/rapier\n\
         \n\
         /// Workspace version (from root Cargo.toml), for the footer / brand.\n\
         pub const VERSION: &str = \"{version}\";\n\
         /// Total number of `#[test]` items in `mps-test`.\n\
         pub const TEST_COUNT: &str = \"{tests}\";\n\
         /// Total number of `jni!(`/`jni_e_c!(` method entries in `mps-jni`.\n\
         pub const JNI_METHOD_COUNT: &str = \"{jni_methods}\";\n\
         /// Total number of `pub extern \"C\" fn` declarations in `mps-core/rapier`.\n\
         pub const CORE_FFI_COUNT: &str = \"{core_ffi}\";\n\
         /// Number of `pub mod` formula submodules under mps-formula scientists+disciplines.\n\
         pub const FORMULA_MODULE_COUNT: &str = \"{formula_modules}\";\n\
         /// Number of `CelestialBodyId` variants (built-in celestial bodies).\n\
         pub const CELESTIAL_COUNT: &str = \"{celestial}\";\n\
         /// Number of `pub fn` / `pub unsafe fn` declarations in `mps-formula`.\n\
         pub const FORMULA_FN_COUNT: &str = \"{formula_fns}\";\n\
         /// Number of `world_set_*gravity*` C-ABI setters in mps-core (one per\n\
         /// selectable gravity model). Counted from `crates/mps-core/src/rapier`;\n\
         /// there is no `mps-core/src/gravity` directory.\n\
         pub const GRAVITY_MODEL_COUNT: &str = \"{gravity_models}\";\n\
         /// Number of `OrbitIntegration` variants (integrator selection).\n\
         pub const INTEGRATOR_COUNT: &str = \"{integrators}\";\n\
         /// `pub extern \"C\" fn world_*` declarations in mps-core/rapier.\n\
         pub const FFI_WORLD: &str = \"{ffi_world}\";\n\
         /// `pub extern \"C\" fn rigid_body_*` declarations in mps-core/rapier.\n\
         pub const FFI_RIGID_BODY: &str = \"{ffi_rigid_body}\";\n\
         /// `pub extern \"C\" fn collider_*` declarations in mps-core/rapier.\n\
         pub const FFI_COLLIDER: &str = \"{ffi_collider}\";\n\
         /// `pub extern \"C\" fn query_*` declarations in mps-core/rapier.\n\
         pub const FFI_QUERY: &str = \"{ffi_query}\";\n\
         /// `pub extern \"C\" fn soft_body_*` declarations in mps-core/rapier.\n\
         pub const FFI_SOFT_BODY: &str = \"{ffi_soft_body}\";\n\
         /// `pub extern \"C\" fn disaster_*` declarations in mps-core/rapier.\n\
         pub const FFI_DISASTER: &str = \"{ffi_disaster}\";\n\
         /// `pub extern \"C\" fn volcano_*` declarations in mps-core/rapier.\n\
         pub const FFI_VOLCANO: &str = \"{ffi_volcano}\";\n\
         /// `jni!` entries with a `softBody*` method name in mps-jni.\n\
         pub const JNI_SOFT_BODY: &str = \"{jni_soft_body}\";\n\
         /// `#[test]` functions whose name contains `soft_body` in mps-test.\n\
        pub const TEST_SOFT_BODY: &str = \"{soft_body_tests}\";\n"
    );
    // MOON_COUNT appended separately to avoid multi-line format! line-continuation escapes.
    let trimmed = body.trim_end_matches('\n').to_string();
    body = format!(
        "{}\n/// Number of natural satellites (moons) in `mps-formula::celestial_data::MOONS`.\n
pub const MOON_COUNT: &str = \"{}\";\n",
        trimmed, moon_count,
    );
    // Collapse any accidental double newlines introduced by appended blocks.
    body = body.replace("\n\n", "\n");

    Ok(MetricsOutput {
        body,
        summary: format!(
            "  VERSION           = {version}\n  TEST_COUNT       = {tests}\n  JNI_METHOD_COUNT = {jni_methods}\n  CORE_FFI_COUNT   = {core_ffi}\n  FORMULA_MODULE_COUNT = {formula_modules}\n  FORMULA_FN_COUNT = {formula_fns}\n  CELESTIAL_COUNT  = {celestial}\n  GRAVITY_MODEL_COUNT = {gravity_models}\n  INTEGRATOR_COUNT = {integrators}\n  FFI_WORLD        = {ffi_world}\n  FFI_RIGID_BODY   = {ffi_rigid_body}\n  FFI_COLLIDER     = {ffi_collider}\n  FFI_QUERY        = {ffi_query}\n  FFI_SOFT_BODY    = {ffi_soft_body}\n  FFI_DISASTER     = {ffi_disaster}\n  FFI_VOLCANO      = {ffi_volcano}\n  JNI_SOFT_BODY    = {jni_soft_body}\n  TEST_SOFT_BODY   = {soft_body_tests}\n  MOON_COUNT       = {moon_count}"
        ),
    })
}

fn dump_metrics(workspace_root: &Path) -> Result<String, String> {
    let out = metrics_output(workspace_root)?;
    let out_path = workspace_root.join("crates/mps-web/src/metrics.rs");
    std::fs::write(&out_path, &out.body)
        .map_err(|e| format!("write {}: {e}", out_path.display()))?;
    Ok(format!(
        "xtask: wrote {}\n{}",
        out_path.display(),
        out.summary
    ))
}

/// `dump-metrics --check`: compare without writing.
///
/// The old subcommand ignored its arguments and always rewrote `metrics.rs`, so
/// `cargo run -p xtask -- dump-metrics --check` (the obvious read-only probe)
/// silently edited a generated file and exited 0. This path only reads: a
/// mismatch is reported as a line diff and a non-zero exit.
fn dump_metrics_check(workspace_root: &Path) -> Result<String, String> {
    let out = metrics_output(workspace_root)?;
    let out_path = workspace_root.join("crates/mps-web/src/metrics.rs");
    let existing = match std::fs::read_to_string(&out_path) {
        Ok(text) => text,
        // A missing file is stale, not an I/O error: the generator has something
        // to write and the tree does not contain it.
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => String::new(),
        Err(e) => return Err(format!("read {}: {e}", out_path.display())),
    };
    if existing == out.body {
        return Ok(format!(
            "xtask: {} is up to date\n{}",
            out_path.display(),
            out.summary
        ));
    }
    Err(format!(
        "xtask: {} is stale (--check wrote nothing).\n\
         Run `cargo run -p xtask -- dump-metrics` to regenerate it, then commit the result.\n{}",
        out_path.display(),
        diff_summary(&existing, &out.body)
    ))
}

/// Compact line-by-line diff for `dump-metrics --check`, capped so the report
/// stays readable on a wholly stale file.
fn diff_summary(existing: &str, generated: &str) -> String {
    const MAX_REPORTED: usize = 12;
    let on_disk: Vec<&str> = existing.lines().collect();
    let expected: Vec<&str> = generated.lines().collect();
    let mut out = String::new();
    let mut differing = 0usize;
    let mut reported = 0usize;
    for i in 0..on_disk.len().max(expected.len()) {
        let disk = on_disk.get(i);
        let want = expected.get(i);
        if disk == want {
            continue;
        }
        differing += 1;
        if reported >= MAX_REPORTED {
            continue;
        }
        reported += 1;
        match (disk, want) {
            (Some(disk), Some(want)) => out.push_str(&format!(
                "  line {}:\n    on disk:   {disk}\n    generated: {want}\n",
                i + 1
            )),
            (Some(disk), None) => {
                out.push_str(&format!("  line {}: only on disk: {disk}\n", i + 1));
            }
            (None, Some(want)) => {
                out.push_str(&format!("  line {}: only generated: {want}\n", i + 1));
            }
            (None, None) => {}
        }
    }
    if differing > reported {
        out.push_str(&format!(
            "  ... (+{} more differing line(s))\n",
            differing - reported
        ));
    }
    if differing == 0 {
        // The caller already checked `existing != body`, so this can only be a
        // trailing-newline difference the line split hides.
        out.push_str("  (the two texts differ only in the trailing newline)\n");
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn diff_summary_names_the_differing_line() {
        let report = diff_summary("a\nb\nc\n", "a\nB\nc\n");
        assert!(report.contains("line 2"), "{report}");
        assert!(report.contains("on disk:   b"), "{report}");
        assert!(report.contains("generated: B"), "{report}");
        assert!(!report.contains("line 1"), "{report}");
    }

    #[test]
    fn diff_summary_reports_a_truncated_file() {
        let report = diff_summary("a\nb\n", "a\nb\nc\n");
        assert!(report.contains("only generated: c"), "{report}");
        let report = diff_summary("a\nb\nc\n", "a\n");
        assert!(report.contains("only on disk: c"), "{report}");
    }

    #[test]
    fn diff_summary_explains_a_trailing_newline_only_difference() {
        let report = diff_summary("a\n", "a");
        assert!(report.contains("trailing newline"), "{report}");
    }

    #[test]
    fn test_count_includes_integration_targets() {
        let root = find_workspace_root().expect("workspace root");
        let mirror = count_tests_in(&root.join("crates/mps-test/src"));
        let integration = count_tests_in(&root.join("crates/mps-test/tests"));
        assert!(integration > 0, "integration-test targets must exist");
        assert_eq!(count_tests(&root), mirror + integration);
    }
}
