//! `xtask verify` — the single acceptance gate for this workspace.
//!
//! Before this subcommand the definition of "done" was spread across
//! `AGENTS.md`, `docs/CHECKPOINT_RECOVERY.md`, the CI workflow jobs and five
//! guard tests — and the copies had already drifted (AGENTS.md
//! told you to run `cargo fmt --all --check`, which CI explicitly forbids
//! because `--all` reflows the vendored `rapier/` against the fork's own
//! baseline). A human could carry the real procedure in their head; an agent
//! could not.
//!
//! This module runs every CI check in one local pass and reports one exit
//! code. It is not a second CI: each step shells out to a command the
//! per-crate workflows (`.github/workflows/ci-*.yml`, sharing `_crate.yml`)
//! also run. CI splits the same checks by crate and runs only the crates a
//! change touches; this gate runs all of them, so it is the whole-workspace view.
//!
//! Steps, in order:
//!
//! ```text
//! fmt            cargo fmt --check -p <every workspace member>   (never --all)
//! clippy         cargo clippy --all-targets -- -D warnings
//! features       cargo clippy --all-targets --all-features -- -D warnings
//! test           cargo test
//! build-release  cargo build --release        (also regenerates both headers)
//! headers        git diff --exit-code -- crates/{mps-core,mps-cosmos}/include/*
//! headers-cc     one .c including both headers, `cc -fsyntax-only -Wall -Werror`
//! metrics        in-process `dump-metrics`, then git diff on metrics.rs
//! javagen        in-process `gen-java`, then `javac` over target/javagen
//! web-audit      the nine web_audit.rs checks (i18n parity, anchors, nav, ids,
//!                stat-num, api symbols, variable keys, placeholder bindings,
//!                unused keys), in process
//! abi-audit      in-process `abi-audit`: every function the generated C
//!                headers declare has a Rust export in the same crate
//! readme-metrics in-process `readme-metrics`, then git diff on both READMEs
//! ```
//!
//! The generated-artifact steps run *after* the builds because cbindgen writes
//! the headers from a `build.rs`: a stale header is only visible once something
//! has had the chance to regenerate it.
//!
//! Windows note: `cargo test` rebuilds `target/debug/xtask.exe`, which is the
//! image currently executing this gate. Cargo skips the link because we just
//! built it, so this is normally a non-issue; if a future cargo ever relinks it,
//! `--skip test` keeps the gate usable.
//!
//! Host limits worth knowing (both are *this machine*, not this repo):
//!
//! - `clippy`/`test` build `mps-web`, which pulls `reqwest` → `rustls` → `ring`,
//!   and `ring` compiles C. If the host has no working C toolchain for the
//!   active Rust target, those steps fail on `ring` and the gate reports it.
//!   That is a real "CI would fail here" signal for a dev box, not a false
//!   positive — the fix is the toolchain, not skipping the step.
//! - `headers-cc` needs `cc`/`gcc`/`clang` and `javagen` needs `javac`. Both used to report a
//!   **pass** when the tool was missing, which made the gate green for a reason that had nothing
//!   to do with the code. A missing toolchain is now a failure that names the tool; the deliberate
//!   escape hatch is `--skip <step>`, which stays visible in the summary as "skipped (--skip)"
//!   instead of masquerading as a check that ran.
//!
//! `web-audit` used to shell out to a Python script, which made the gate depend
//! on an interpreter the Rust toolchain does not ship. It now runs in process
//! (see `web_audit.rs`), so every step is Rust.

use std::path::Path;
use std::process::Command;
use std::time::{Duration, Instant};

/// Steps in the order CI runs them.
pub(crate) const ALL_STEPS: &[&str] = &[
    "fmt",
    "clippy",
    "features",
    "test",
    "build-release",
    "headers",
    "headers-cc",
    "metrics",
    "javagen",
    "web-audit",
    "abi-audit",
    "readme-metrics",
];

/// One-line description of each step, for `--list` and the summary table.
fn describe(step: &str) -> &'static str {
    match step {
        "fmt" => {
            "rustfmt over the 16 workspace members only (never `--all`: the vendored rapier fork has its own baseline)"
        }
        "clippy" => "clippy over all targets with -D warnings",
        "features" => {
            "clippy over all targets with --all-features (the gated ABI surface is built by nothing else)"
        }
        "test" => "the full default-feature test suite (includes every in-repo guard test)",
        "build-release" => "release build; also regenerates rigid_body.h / cosmos.h via cbindgen",
        "headers" => "generated C headers are byte-identical to a fresh build",
        "headers-cc" => {
            "both headers compile together in one translation unit, and the header's \
             feature-gated export notice matches the ABI guard's allowlist"
        }
        "metrics" => "crates/mps-web/src/metrics.rs matches the generator",
        "javagen" => {
            "regenerate the Java value classes and compile them with javac (the output used to be uncompilable)"
        }
        "web-audit" => {
            "i18n parity, in-page anchors, stat-num hygiene (in process, crates/xtask/src/web_audit.rs)"
        }
        "abi-audit" => {
            "every C declaration in the generated headers resolves to a Rust export in the same \
             crate (in process, crates/xtask/src/abi_audit.rs)"
        }
        "readme-metrics" => {
            "both README scale tables and intro bullets still carry the counts dump-metrics \
             publishes (in process, crates/xtask/src/readme_metrics.rs)"
        }
        _ => "unknown step",
    }
}

#[derive(Default)]
pub(crate) struct Options {
    pub keep_going: bool,
    pub skip: Vec<String>,
    pub verbose: bool,
}

struct StepOutcome {
    name: &'static str,
    ok: bool,
    detail: String,
    elapsed: Duration,
}

/// Human-readable plan, printed by `xtask verify --list`.
pub(crate) fn plan() -> String {
    let mut out =
        String::from("xtask verify — acceptance gate (all checks of .github/workflows/ci-*.yml)\n");
    for (i, step) in ALL_STEPS.iter().enumerate() {
        out.push_str(&format!("  {}. {:<14} {}\n", i + 1, step, describe(step)));
        out.push_str(&format!("     {}\n", command_preview(step)));
    }
    out.push_str(
        "\nflags: --list | --keep-going | --verbose | --skip <step>[,<step>...]\n\
         exit:  0 = every step passed, 1 = at least one step failed, 2 = bad usage\n",
    );
    out
}

/// The exact command a step runs, for `--list` and failure messages.
fn command_preview(step: &str) -> &'static str {
    match step {
        "fmt" => "cargo fmt --check -p <workspace member>...",
        "clippy" => "cargo clippy --all-targets -- -D warnings",
        "features" => "cargo clippy --all-targets --all-features -- -D warnings",
        "test" => "cargo test",
        "build-release" => "cargo build --release",
        "headers" => {
            "git diff --exit-code -- crates/mps-core/include/rigid_body.h crates/mps-cosmos/include/cosmos.h"
        }
        "headers-cc" => {
            "cc -fsyntax-only on one .c that includes rigid_body.h and cosmos.h together + \
             feature-gate notice vs mps-test/build.rs FEATURE_GATED"
        }
        "metrics" => {
            "dump-metrics (in process) + git diff --exit-code -- crates/mps-web/src/metrics.rs"
        }
        "javagen" => "gen-java (in process) + javac over target/javagen",
        "web-audit" => "web-audit (in process)",
        "abi-audit" => "abi-audit (in process)",
        "readme-metrics" => "readme-metrics (in process) + git diff on README.md / README-en.md",
        _ => "?",
    }
}

pub(crate) fn run(root: &Path, opts: &Options) -> Result<String, String> {
    for name in &opts.skip {
        if !ALL_STEPS.contains(&name.as_str()) {
            return Err(format!(
                "unknown step {name:?} in --skip. Known steps: {}",
                ALL_STEPS.join(", ")
            ));
        }
    }

    let started = Instant::now();
    let mut outcomes: Vec<StepOutcome> = Vec::new();
    let mut failed_detail = String::new();

    // `headers` and `metrics` compare against what a build just produced. If
    // every build step was skipped, say so instead of implying the comparison
    // proved something it could not.
    let any_build = ["clippy", "test", "build-release"]
        .iter()
        .any(|s| !opts.skip.iter().any(|k| k == s));

    for &step in ALL_STEPS {
        if opts.skip.iter().any(|k| k == step) {
            outcomes.push(StepOutcome {
                name: step,
                ok: true,
                detail: "skipped (--skip)".to_string(),
                elapsed: Duration::ZERO,
            });
            println!("[skip] {step}");
            continue;
        }

        println!("[ .. ] {step} — {}", describe(step));
        let begun = Instant::now();
        let result = match step {
            "fmt" => step_fmt(root, opts),
            "clippy" => step_cargo(
                root,
                opts,
                "clippy",
                &["clippy", "--all-targets", "--", "-D", "warnings"],
            ),
            "features" => step_cargo(
                root,
                opts,
                "features",
                &[
                    "clippy",
                    "--all-targets",
                    "--all-features",
                    "--",
                    "-D",
                    "warnings",
                ],
            ),
            "test" => step_cargo(root, opts, "test", &["test"]),
            "build-release" => step_cargo(root, opts, "build-release", &["build", "--release"]),
            "headers" => step_headers(root),
            "headers-cc" => step_headers_cc(root),
            "metrics" => step_metrics(root),
            "javagen" => step_javagen(root),
            "web-audit" => step_web_audit(root),
            "abi-audit" => step_abi_audit(root),
            "readme-metrics" => step_readme_metrics(root),
            other => Err(format!("internal: no implementation for step {other:?}")),
        };
        let elapsed = begun.elapsed();

        let outcome = match result {
            Ok(detail) => StepOutcome {
                name: step,
                ok: true,
                detail,
                elapsed,
            },
            Err(detail) => StepOutcome {
                name: step,
                ok: false,
                detail: detail.clone(),
                elapsed,
            },
        };

        if outcome.ok {
            println!("[ ok ] {step} ({})", fmt_dur(outcome.elapsed));
            if !outcome.detail.is_empty() {
                println!("       {}", outcome.detail.replace('\n', "\n       "));
            }
        } else {
            println!("[FAIL] {step} ({})", fmt_dur(outcome.elapsed));
            println!("       {}", outcome.detail.replace('\n', "\n       "));
            println!("       next: {}", command_preview(step));
            failed_detail.push_str(&format!("- {step}: {}\n", first_line(&outcome.detail)));
            outcomes.push(outcome);
            if !opts.keep_going {
                break;
            }
            continue;
        }
        outcomes.push(outcome);
    }

    let total = started.elapsed();
    let ran = outcomes
        .iter()
        .filter(|o| o.detail != "skipped (--skip)")
        .count();
    let passed = outcomes
        .iter()
        .filter(|o| o.ok && o.detail != "skipped (--skip)")
        .count();
    let failed: Vec<&str> = outcomes.iter().filter(|o| !o.ok).map(|o| o.name).collect();

    let mut report = String::new();
    report.push_str("\nverify summary\n");
    for o in &outcomes {
        let mark = if o.detail == "skipped (--skip)" {
            "--"
        } else if o.ok {
            "ok"
        } else {
            "FAIL"
        };
        report.push_str(&format!(
            "  {mark:<4} {:<14} {:>8}\n",
            o.name,
            fmt_dur(o.elapsed)
        ));
    }
    if !any_build {
        report.push_str(
            "  note: every build step was skipped, so the headers/metrics diffs \
             compared against whatever was already on disk\n",
        );
    }

    if failed.is_empty() {
        report.push_str(&format!(
            "\nverify: {passed}/{ran} steps passed in {}\n",
            fmt_dur(total)
        ));
        Ok(report)
    } else {
        report.push_str(&format!(
            "\nverify: FAILED ({passed}/{ran} steps passed, {} failed: {}) after {}\n{}",
            failed.len(),
            failed.join(", "),
            fmt_dur(total),
            failed_detail,
        ));
        Err(report)
    }
}

// ---------------------------------------------------------------------------
// steps
// ---------------------------------------------------------------------------

fn step_fmt(root: &Path, opts: &Options) -> Result<String, String> {
    let packages = member_packages(root)?;
    let mut args: Vec<String> = vec!["fmt".into(), "--check".into()];
    for p in &packages {
        args.push("-p".into());
        args.push(p.clone());
    }
    let args_ref: Vec<&str> = args.iter().map(String::as_str).collect();
    run_tool(root, opts, cargo_program(), &args_ref, "cargo fmt --check")?;
    Ok(format!(
        "{} workspace members, vendored rapier/ untouched",
        packages.len()
    ))
}

fn step_cargo(root: &Path, opts: &Options, name: &str, args: &[&str]) -> Result<String, String> {
    run_tool(
        root,
        opts,
        cargo_program(),
        args,
        &format!("cargo {}", args.join(" ")),
    )?;
    Ok(format!("{name} clean"))
}

fn step_headers(root: &Path) -> Result<String, String> {
    let paths = [
        "crates/mps-core/include/rigid_body.h",
        "crates/mps-cosmos/include/cosmos.h",
    ];
    let diff = git_diff(root, &paths)?;
    if !diff.trim().is_empty() {
        return Err(format!(
            "generated header(s) differ from a fresh build — do NOT hand-edit them.\n\
             Rebuild (cargo build --release) and commit the regenerated files together with the \
             Rust change that produced them.\n\n{diff}"
        ));
    }
    Ok("rigid_body.h / cosmos.h up to date".to_string())
}

/// Compile one translation unit that includes **both** generated headers.
///
/// Each header is self-contained on its own (CI syntax-checks them one by one),
/// but a host that links both libraries includes both. They used to define the
/// same macro names with different values (`ARENA_MAGIC`, `BODY_SLOT_STRIDE`
/// 96 vs 256, `CMD_SLOT_STRIDE` 32 vs 40), so the second `#include` either fails
/// under `-Werror` or silently wins and the host walks the wrong arena layout.
/// The command slot is now one shared protocol (`MPS_CORE_CMD_SLOT_STRIDE` and
/// `MPS_COSMOS_CMD_SLOT_STRIDE` are both 64 with identical field offsets); the
/// body slot still differs by design (96 vs 256), which is why the macros keep
/// their crate prefixes and a host must read the strides from each header.
///
/// The step also owns the *link* half of that contract, which no compiler can
/// check: `rigid_body.h` declares 31 exports that the default build does not
/// compile (`anvilkit-bridge` and `relative-force`). They have to stay in the
/// header — they are the published ABI when the feature is on — so the header
/// carries a notice listing exactly which names are gated by which feature,
/// and this step fails when that notice and the `FEATURE_GATED` table in
/// `crates/mps-test/build.rs` (the list the link-time ABI guard uses) disagree.
/// Without it the notice would be prose that rots the first time a feature-gated
/// export is added.
fn step_headers_cc(root: &Path) -> Result<String, String> {
    let syntax = syntax_check_headers(root)?;
    let notice = header_feature_notice(root)?;
    let allowlist = feature_gated_allowlist(root)?;

    let mut problems: Vec<String> = Vec::new();
    for (feature, names) in &allowlist {
        let documented = notice.get(feature);
        match documented {
            None => problems.push(format!(
                "feature `{feature}` is listed in mps-test/build.rs but the header notice has \
                 no section for it"
            )),
            Some(documented) => {
                for name in names {
                    if !documented.contains(name) {
                        problems.push(format!(
                            "`{name}` is feature-gated on `{feature}` in mps-test/build.rs but \
                             is missing from the header notice"
                        ));
                    }
                }
                for name in documented {
                    if !names.contains(name) {
                        problems.push(format!(
                            "the header notice lists `{name}` under `{feature}`, but \
                             mps-test/build.rs does not gate it on that feature"
                        ));
                    }
                }
            }
        }
    }
    for (feature, names) in &notice {
        if !allowlist.contains_key(feature) {
            problems.push(format!(
                "the header notice documents feature `{feature}` ({} symbol(s)), but \
                 mps-test/build.rs has no such gate — a host would refuse to link symbols \
                 that the default build actually exports",
                names.len()
            ));
        }
    }
    if !problems.is_empty() {
        return Err(format!(
            "the feature-gated notice in rigid_body.h and the ABI guard disagree.\n\
             Fix crates/mps-core/cbindgen.toml (`after_includes`) and crates/mps-test/build.rs \
             (`FEATURE_GATED`) together:\n- {}",
            problems.join("\n- ")
        ));
    }

    let gated: usize = allowlist.values().map(|names| names.len()).sum();
    Ok(format!(
        "{syntax}; {gated} feature-gated export(s) documented and in sync with the ABI guard"
    ))
}

fn syntax_check_headers(root: &Path) -> Result<String, String> {
    let source = "#include \"crates/mps-core/include/rigid_body.h\"\n\
                  #include \"crates/mps-cosmos/include/cosmos.h\"\n\
                  int main(void) { return 0; }\n";
    let probe = root.join("target").join("mps_headers_both.c");
    if let Some(parent) = probe.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    std::fs::write(&probe, source)
        .map_err(|e| format!("could not write {}: {e}", probe.display()))?;

    let mut missing = Vec::new();
    for compiler in ["cc", "gcc", "clang"] {
        let output = std::process::Command::new(compiler)
            .arg(format!("-I{}", root.display()))
            .args(["-fsyntax-only", "-std=c11", "-Wall", "-Werror"])
            .arg(&probe)
            .output();
        match output {
            Ok(output) if output.status.success() => {
                return Ok(format!("both headers compile together ({compiler})"));
            }
            Ok(output) => {
                let text = format!(
                    "{}{}",
                    String::from_utf8_lossy(&output.stdout),
                    String::from_utf8_lossy(&output.stderr)
                );
                return Err(format!(
                    "{compiler} rejected a .c that includes both generated headers:\n{}",
                    tail_lines(&text, 40)
                ));
            }
            // Not installed: try the next one.
            Err(_) => missing.push(compiler),
        }
    }
    // No compiler at all is a **failure**, not a skip. This gate exists to answer "would CI be
    // green?"; silently dropping a check makes the answer "green" for a reason unrelated to the
    // code (the same argument the module header makes for `ring`: the fix is the toolchain, not
    // skipping the step). The deliberate escape hatch is `--skip headers-cc`, which is visible in
    // the summary instead of looking like a pass.
    Err(format!(
        "no C compiler on PATH (tried {}), so the two generated headers were NOT syntax-checked \
         and this step proves nothing.\n\
         Install a C toolchain (or put `cc`, `gcc` or `clang` on PATH), or pass `--skip headers-cc` \
         to leave the check out of this run deliberately.",
        missing.join(", ")
    ))
}

/// Parse the feature-gated notice out of `crates/mps-core/include/rigid_body.h`.
///
/// The notice is emitted by cbindgen's `after_includes` (see
/// `crates/mps-core/cbindgen.toml`), so it is part of the generated artifact
/// and cannot be appended by this tool: a build would erase anything added
/// afterwards. Shape: a `Feature-gated exports` comment block holding
/// `feature:` section headers, each followed by one symbol name per line.
fn header_feature_notice(
    root: &Path,
) -> Result<std::collections::BTreeMap<String, Vec<String>>, String> {
    let path = root.join("crates/mps-core/include/rigid_body.h");
    let text =
        std::fs::read_to_string(&path).map_err(|e| format!("read {}: {e}", path.display()))?;
    parse_feature_notice(&text).ok_or_else(|| {
        format!(
            "{} has no `Feature-gated exports` notice. It is generated from \
             crates/mps-core/cbindgen.toml (`after_includes`); do not delete it — a host \
             cannot tell which declared symbols the default build does not export without it.",
            path.display()
        )
    })
}

/// Extract `feature -> [symbol, ...]` from the notice block, or `None` when
/// the block is absent.
fn parse_feature_notice(header: &str) -> Option<std::collections::BTreeMap<String, Vec<String>>> {
    let marker = header.find("Feature-gated exports")?;
    let body_start = marker;
    let body_end = body_start + header[body_start..].find("*/")?;
    let mut out: std::collections::BTreeMap<String, Vec<String>> =
        std::collections::BTreeMap::new();
    let mut current: Option<String> = None;
    for raw in header[body_start..body_end].lines() {
        // Strip the comment decoration a `/* ... */` block carries.
        let line = raw
            .trim()
            .trim_start_matches('*')
            .trim_start_matches('/')
            .trim();
        if line.is_empty() {
            continue;
        }
        // Prose lines hold spaces or punctuation; only single tokens matter.
        if line.contains(' ') {
            continue;
        }
        if let Some(feature) = line.strip_suffix(':') {
            if is_symbol_token(feature, true) {
                current = Some(feature.to_string());
                out.entry(feature.to_string()).or_default();
            }
            continue;
        }
        if let Some(feature) = &current
            && is_symbol_token(line, false)
        {
            out.entry(feature.clone())
                .or_default()
                .push(line.to_string());
        }
    }
    if out.is_empty() { None } else { Some(out) }
}

/// A single Cargo-feature name (dashes allowed) or C symbol (underscores).
fn is_symbol_token(token: &str, allow_dash: bool) -> bool {
    !token.is_empty()
        && token.chars().all(|c| {
            c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_' || (allow_dash && c == '-')
        })
}

/// Parse the `FEATURE_GATED` table out of `crates/mps-test/build.rs`.
///
/// That table is the ABI guard's allowlist: those names are declared by the
/// headers and deliberately not linked by the default build. Reading it keeps
/// one source of truth instead of a third copy inside the gate.
fn feature_gated_allowlist(
    root: &Path,
) -> Result<std::collections::BTreeMap<String, Vec<String>>, String> {
    let path = root.join("crates/mps-test/build.rs");
    let text =
        std::fs::read_to_string(&path).map_err(|e| format!("read {}: {e}", path.display()))?;
    parse_feature_gated(&text).map_err(|e| format!("{}: {e}", path.display()))
}

fn parse_feature_gated(
    text: &str,
) -> Result<std::collections::BTreeMap<String, Vec<String>>, String> {
    let start = text.find("const FEATURE_GATED").ok_or_else(|| {
        "no `const FEATURE_GATED` — the ABI guard's contract changed and this gate has to follow it"
            .to_string()
    })?;
    let end = text[start..]
        .find("\n];")
        .map(|i| start + i)
        .ok_or_else(|| "could not find the end of the FEATURE_GATED table".to_string())?;

    let mut out: std::collections::BTreeMap<String, Vec<String>> =
        std::collections::BTreeMap::new();
    let mut pairs = 0usize;
    for (name, feature) in string_pairs(&text[start..end]) {
        pairs += 1;
        out.entry(feature).or_default().push(name);
    }
    if pairs == 0 {
        return Err(
            "the FEATURE_GATED table holds no `(\"symbol\", \"feature\")` entries".to_string(),
        );
    }
    Ok(out)
}

/// Every `("a", "b")` pair in a slice of Rust source, in order.
///
/// Whitespace around the tuple's elements is insignificant (rustfmt turns a
/// long entry into a three-line tuple), and `//` comments are dropped first so
/// prose such as `("not", "a", "tuple")` inside a comment cannot be read as an
/// entry. The table only holds identifiers and feature names, so a naive
/// comment strip is safe here.
fn string_pairs(source: &str) -> Vec<(String, String)> {
    let mut stripped = String::with_capacity(source.len());
    for line in source.lines() {
        stripped.push_str(match line.find("//") {
            Some(at) => &line[..at],
            None => line,
        });
        stripped.push('\n');
    }
    let source = stripped.as_str();
    let bytes = source.as_bytes();

    let mut pairs = Vec::new();
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] != b'(' {
            i += 1;
            continue;
        }
        let mut j = i + 1;
        while j < bytes.len() && bytes[j].is_ascii_whitespace() {
            j += 1;
        }
        if j >= bytes.len() || bytes[j] != b'"' {
            i += 1;
            continue;
        }
        let Some((first, after)) = read_string_literal(source, j + 1) else {
            i += 1;
            continue;
        };
        j = after;
        while j < bytes.len() && bytes[j].is_ascii_whitespace() {
            j += 1;
        }
        if j >= bytes.len() || bytes[j] != b',' {
            i += 1;
            continue;
        }
        j += 1;
        while j < bytes.len() && bytes[j].is_ascii_whitespace() {
            j += 1;
        }
        if j >= bytes.len() || bytes[j] != b'"' {
            i += 1;
            continue;
        }
        let Some((second, after)) = read_string_literal(source, j + 1) else {
            i += 1;
            continue;
        };
        pairs.push((first, second));
        i = after;
    }
    pairs
}

/// Read a plain `"..."` literal whose opening quote is at `from - 1`.
fn read_string_literal(source: &str, from: usize) -> Option<(String, usize)> {
    let bytes = source.as_bytes();
    let mut j = from;
    while j < bytes.len() {
        match bytes[j] {
            b'"' => return Some((source[from..j].to_string(), j + 1)),
            b'\\' | b'\n' => return None,
            _ => j += 1,
        }
    }
    None
}

/// Regenerate the Java value classes and compile them.
///
/// The generator used to emit code that referenced a `NativeMemory` class which
/// did not exist anywhere, and wrote an `int` ternary into a `byte` setter — both
/// invisible because nothing ever compiled the output. `javac` is optional on a
/// dev box (the compile is skipped with a loud message), but present in CI.
fn step_javagen(root: &Path) -> Result<String, String> {
    crate::gen_java::run(root, None)?;
    let out_base = root.join("target/javagen");

    let mut sources: Vec<std::path::PathBuf> = Vec::new();
    let mut stack = vec![out_base.clone()];
    while let Some(dir) = stack.pop() {
        let Ok(entries) = std::fs::read_dir(&dir) else {
            continue;
        };
        for entry in entries.flatten() {
            let p = entry.path();
            if p.is_dir() {
                stack.push(p);
            } else if p.extension().and_then(|s| s.to_str()) == Some("java") {
                sources.push(p);
            }
        }
    }
    if sources.is_empty() {
        return Err(format!(
            "gen-java wrote no .java files to {}",
            out_base.display()
        ));
    }

    // `javac @argfile` keeps the command line short enough for every platform.
    let argfile = root.join("target").join("mps_javagen_sources.txt");
    if let Some(parent) = argfile.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    let listing = sources
        .iter()
        .map(|p| p.display().to_string())
        .collect::<Vec<_>>()
        .join("\n");
    std::fs::write(&argfile, listing)
        .map_err(|e| format!("could not write {}: {e}", argfile.display()))?;

    let classes = out_base.join("classes");
    std::fs::create_dir_all(&classes)
        .map_err(|e| format!("could not create {}: {e}", classes.display()))?;
    let output = std::process::Command::new("javac")
        .args(["-encoding", "UTF-8", "-nowarn", "-d"])
        .arg(&classes)
        .arg(format!("@{}", argfile.display()))
        .output();
    match output {
        Ok(output) if output.status.success() => {
            Ok(format!("{} generated classes compile", sources.len()))
        }
        Ok(output) => Err(format!(
            "javac rejected the generated classes:\n{}",
            tail_lines(
                &format!(
                    "{}{}",
                    String::from_utf8_lossy(&output.stdout),
                    String::from_utf8_lossy(&output.stderr)
                ),
                40
            )
        )),
        // A missing `javac` is a **failure**, not a skip: the step's whole job is "the generated
        // value classes compile", and reporting success without compiling anything would make the
        // gate green for a reason that has nothing to do with the code. `--skip javagen` is the
        // deliberate way to leave it out (visible in the summary, unlike a quiet pass).
        Err(_) => Err(format!(
            "javac is not on PATH, so the {} generated classes were NOT compiled and this step \
             proves nothing.\n\
             Install a JDK (or put `javac` on PATH), or pass `--skip javagen` to leave the check \
             out of this run deliberately.",
            sources.len()
        )),
    }
}

fn step_metrics(root: &Path) -> Result<String, String> {
    // Regenerate in-process rather than shelling out to
    // `cargo run -p xtask -- dump-metrics`: this binary is already xtask, and a
    // nested cargo would contend for the target-dir lock.
    crate::dump_metrics(root).map_err(|e| format!("dump-metrics failed: {e}"))?;
    let paths = ["crates/mps-web/src/metrics.rs"];
    let diff = git_diff(root, &paths)?;
    if !diff.trim().is_empty() {
        return Err(format!(
            "metrics.rs did not match the generator and has now been regenerated.\n\
             This compares the working tree against git HEAD, so it fails both when the file\n\
             was forgotten (`cargo test` counts changed but nobody re-ran dump-metrics) and when\n\
             it was regenerated but not yet committed. Commit the regeneration — never hand-edit\n\
             the file. All 18 constants are covered here; the in-repo guard only recomputes 3.\n\n{diff}"
        ));
    }
    Ok("metrics.rs up to date (18 constants)".to_string())
}

fn step_web_audit(root: &Path) -> Result<String, String> {
    crate::web_audit::run(root)
}

/// `abi-audit` — the generated C headers are the published contract, and the
/// Rust exports are its only implementation. It ran only when a human
/// remembered to invoke it, so s210's output was effectively advisory; wiring
/// it into the gate makes "the header declares something nothing defines" fail
/// here. The optional scratch-root argument exists for negative samples and is
/// deliberately not passed by the gate: a check that audits a different tree
/// would prove nothing about this one.
fn step_abi_audit(root: &Path) -> Result<String, String> {
    crate::abi_audit::run(root, None)
}

/// `readme-metrics` — the two README scale tables are generated data. The
/// command rewrites the marked block (and the version / crate count in the
/// intro bullet) in place, then the same `git diff HEAD` comparison `metrics`
/// uses decides whether the tree really contains what the generator produces.
/// Like `metrics`, it fails both when a count changed without regenerating and
/// when a regeneration is not committed.
fn step_readme_metrics(root: &Path) -> Result<String, String> {
    crate::readme_metrics::run(root)?;
    let paths = ["README.md", "README-en.md"];
    let diff = git_diff(root, &paths)?;
    if !diff.trim().is_empty() {
        return Err(format!(
            "the README scale tables did not match their source counts and have now been \
             regenerated.\n\
             This compares the working tree against git HEAD: commit the regenerated READMEs \
             together with the change that moved a count. Never hand-edit the marked block.\n\n{diff}"
        ));
    }
    Ok("README.md / README-en.md scale tables up to date".to_string())
}

// ---------------------------------------------------------------------------
// helpers
// ---------------------------------------------------------------------------

fn cargo_program() -> &'static str {
    // `cargo run` exports the cargo that invoked us; prefer it over PATH so a
    // rustup shim mismatch cannot silently pick a different toolchain.
    static CARGO: std::sync::OnceLock<String> = std::sync::OnceLock::new();
    CARGO.get_or_init(|| std::env::var("CARGO").unwrap_or_else(|_| "cargo".to_string()))
}

fn run_tool(
    root: &Path,
    opts: &Options,
    program: &str,
    args: &[&str],
    label: &str,
) -> Result<(), String> {
    let output = Command::new(program)
        .args(args)
        .current_dir(root)
        .output()
        .map_err(|e| format!("could not start `{label}` ({program}): {e}"))?;

    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    if opts.verbose && (!stdout.is_empty() || !stderr.is_empty()) {
        println!("--- {label} stdout ---\n{stdout}--- {label} stderr ---\n{stderr}--- end ---");
    }
    if output.status.success() {
        return Ok(());
    }
    let tail = tail_lines(&format!("{stderr}{stdout}"), 40);
    let code = output
        .status
        .code()
        .map(|c| c.to_string())
        .unwrap_or_else(|| "signal".to_string());
    Err(format!("`{label}` failed (exit {code}):\n{tail}"))
}

/// `git diff HEAD -- <paths>`: the generated file as it exists in the working
/// tree **and** the index, against the last commit.
///
/// Comparing against the index (`git diff -- <paths>`) would treat a freshly
/// staged regeneration as clean, so a gate run right after `git add` would go
/// green while the file it just rewrote is still uncommitted. Comparing against
/// `HEAD` makes "the tree contains exactly what the generator produces, and it
/// is committed" the single condition — which is what CI's `git diff
/// --exit-code` step asserts on a fresh checkout.
fn git_diff(root: &Path, paths: &[&str]) -> Result<String, String> {
    let output = Command::new("git")
        .arg("diff")
        .arg("HEAD")
        .arg("--")
        .args(paths)
        .current_dir(root)
        .output()
        .map_err(|e| format!("could not run git (is it on PATH?): {e}"))?;
    if !output.status.success() {
        return Err(format!(
            "git diff failed: {}",
            String::from_utf8_lossy(&output.stderr).trim()
        ));
    }
    Ok(String::from_utf8_lossy(&output.stdout).to_string())
}

/// Package names of every root-`Cargo.toml` workspace member.
///
/// Read from the manifests instead of hardcoding a list: a new member crate
/// must be picked up by the fmt step automatically, otherwise the gate would
/// quietly stop checking it. Only the `members = [ ... ]` literal form used by
/// this repo is parsed; anything else is an error, never a silent fallback to
/// `--all` (which is the bug this step exists to prevent).
fn member_packages(root: &Path) -> Result<Vec<String>, String> {
    let manifest = root.join("Cargo.toml");
    let text = std::fs::read_to_string(&manifest)
        .map_err(|e| format!("read {}: {e}", manifest.display()))?;

    let mut members: Vec<String> = Vec::new();
    let mut in_members = false;
    for raw in text.lines() {
        let line = raw.trim();
        if line.starts_with('#') {
            continue;
        }
        if !in_members {
            if line.replace(' ', "").starts_with("members=[") {
                in_members = true;
            }
            continue;
        }
        if line.starts_with(']') {
            break;
        }
        if let Some(start) = line.find('"')
            && let Some(end) = line[start + 1..].find('"')
        {
            members.push(line[start + 1..start + 1 + end].to_string());
        }
    }
    if members.is_empty() {
        return Err(
            "could not parse `members = [...]` from the root Cargo.toml; refusing to fall back \
             to `cargo fmt --all`, which would reformat the vendored rapier fork"
                .to_string(),
        );
    }

    let mut packages = Vec::new();
    for member in &members {
        let path = root.join(member).join("Cargo.toml");
        let text =
            std::fs::read_to_string(&path).map_err(|e| format!("read {}: {e}", path.display()))?;
        let name = text
            .lines()
            .map(str::trim)
            .find_map(|l| l.strip_prefix("name"))
            .and_then(|rest| rest.trim_start().strip_prefix('='))
            .map(|v| v.trim().trim_matches('"').to_string())
            .filter(|v| !v.is_empty())
            .ok_or_else(|| format!("no `name = ...` in {}", path.display()))?;
        packages.push(name);
    }
    Ok(packages)
}

fn tail_lines(text: &str, n: usize) -> String {
    let lines: Vec<&str> = text.lines().collect();
    let start = lines.len().saturating_sub(n);
    lines[start..].join("\n")
}

fn first_line(text: &str) -> String {
    text.lines().next().unwrap_or("").trim().to_string()
}

fn fmt_dur(d: Duration) -> String {
    let secs = d.as_secs();
    if secs >= 60 {
        format!("{}m{:02}s", secs / 60, secs % 60)
    } else if secs > 0 {
        format!("{secs}.{:01}s", d.subsec_millis() / 100)
    } else {
        format!("{}ms", d.as_millis())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;

    fn as_sets(
        map: std::collections::BTreeMap<String, Vec<String>>,
    ) -> std::collections::BTreeMap<String, BTreeSet<String>> {
        map.into_iter()
            .map(|(k, v)| (k, v.into_iter().collect()))
            .collect()
    }

    #[test]
    fn notice_parser_reads_sections_and_ignores_prose() {
        let header = r#"
/* -------------------------------------------------------------------------
 * Feature-gated exports - NOT part of the default build
 *
 * Every symbol listed below is declared by this header but defined only when
 * the named Cargo feature is enabled.
 *
 * anvilkit-bridge:
 *   anvilkit_app_create
 *   anvilkit_app_destroy
 * relative-force:
 *   world_set_relative_force_enabled
 * ------------------------------------------------------------------------- */
"#;
        let parsed = parse_feature_notice(header).expect("the notice is present");
        assert_eq!(
            parsed,
            std::collections::BTreeMap::from([
                (
                    "anvilkit-bridge".to_string(),
                    vec![
                        "anvilkit_app_create".to_string(),
                        "anvilkit_app_destroy".to_string()
                    ]
                ),
                (
                    "relative-force".to_string(),
                    vec!["world_set_relative_force_enabled".to_string()]
                ),
            ])
        );
        assert!(parse_feature_notice("/* nothing here */").is_none());
    }

    #[test]
    fn abi_guard_parser_reads_multiline_tuples() {
        let source = r#"
const FEATURE_GATED: &[(&str, &str)] = &[
    // a comment with ("not", "a", "tuple") noise
    ("anvilkit_app_create", "anvilkit-bridge"),
    (
        "material_hertz_contact_force",
        "anvilkit-bridge",
    ),
    ("world_remove_relative_force", "relative-force"),
];
"#;
        let parsed = parse_feature_gated(source).expect("the table is present");
        assert_eq!(
            parsed,
            std::collections::BTreeMap::from([
                (
                    "anvilkit-bridge".to_string(),
                    vec![
                        "anvilkit_app_create".to_string(),
                        "material_hertz_contact_force".to_string()
                    ]
                ),
                (
                    "relative-force".to_string(),
                    vec!["world_remove_relative_force".to_string()]
                ),
            ])
        );
    }

    /// The `after_includes` text in `cbindgen.toml` is emitted verbatim into
    /// `rigid_body.h`, so this compares the checked-in contract against the
    /// table the link-time ABI guard uses — without needing a rebuild.
    #[test]
    fn cbindgen_notice_matches_the_abi_guard_allowlist() {
        let manifest = Path::new(env!("CARGO_MANIFEST_DIR"));
        let root = manifest
            .parent()
            .expect("crates/")
            .parent()
            .expect("workspace root")
            .to_path_buf();

        let toml_path = root.join("crates/mps-core/cbindgen.toml");
        let toml = std::fs::read_to_string(&toml_path)
            .map_err(|e| format!("read {}: {e}", toml_path.display()))
            .expect("cbindgen.toml is readable");
        let opener = "after_includes = \"\"\"";
        let start = toml.find(opener).expect("after_includes block exists") + opener.len();
        let end = start + toml[start..].find("\"\"\"").expect("block is terminated");
        let notice = parse_feature_notice(&toml[start..end]).expect("the notice is present");

        let allowlist =
            feature_gated_allowlist(&root).expect("the ABI guard allowlist is readable");
        assert_eq!(
            as_sets(notice),
            as_sets(allowlist),
            "the header notice and crates/mps-test/build.rs FEATURE_GATED disagree; \
             change crates/mps-core/cbindgen.toml and the allowlist together"
        );
    }

    /// `abi-audit` and `readme-metrics` were subcommands nothing in CI or in
    /// this gate ever called: a stale generated header or README table could
    /// only be caught by someone remembering the command. Pin them into
    /// `ALL_STEPS` so the regression is a failing test, not a memory exercise.
    #[test]
    fn all_steps_include_the_documentation_generators() {
        for step in ["abi-audit", "readme-metrics"] {
            assert!(
                ALL_STEPS.contains(&step),
                "{step:?} must be part of the acceptance gate; ALL_STEPS = {ALL_STEPS:?}"
            );
            assert_ne!(
                describe(step),
                "unknown step",
                "{step:?} is in ALL_STEPS but has no description"
            );
            assert_ne!(
                command_preview(step),
                "?",
                "{step:?} is in ALL_STEPS but has no command preview"
            );
        }
        // The docs generators run after every build, for the same reason the
        // header/metrics diffs do: a build is what can make them stale.
        let first_doc_step = ALL_STEPS
            .iter()
            .position(|step| *step == "abi-audit")
            .expect("abi-audit is in ALL_STEPS");
        assert!(
            ALL_STEPS[..first_doc_step].contains(&"build-release"),
            "abi-audit/readme-metrics must run after build-release"
        );
    }
}
