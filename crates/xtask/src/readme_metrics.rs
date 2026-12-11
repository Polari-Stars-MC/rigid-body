//! `xtask readme-metrics` — keep the two README scale tables in sync with the
//! generated metrics (POA s204).
//!
//! `dump-metrics` regenerates `crates/mps-web/src/metrics.rs` from the source
//! tree, but nothing carried those numbers into the READMEs: the published
//! tables were hand-copied and drifted (142 tests, 26 formula functions and 35
//! JNI entries behind `metrics.rs`, with one README still claiming 18 crates
//! while the workspace has 19 members). The README is the one published
//! surface with no guard, so this subcommand turns its scale table into a
//! generated block instead of prose:
//!
//! - the scale table in both `README.md` and `README-en.md` is wrapped in
//!   [`METRICS_BEGIN`] / [`METRICS_END`] HTML comments, and this command
//!   rewrites the block in place;
//! - the values come from the same scans `dump-metrics` runs (the helpers in
//!   the crate root), plus the three counts only the README publishes:
//!   workspace members, the `mps-cosmos` C surface and the `mps-formula` C
//!   surface;
//! - the version and the crate count in each README's opening bullet are
//!   rewritten too, so the "19 crates" claim cannot go stale either;
//! - a missing marker is an error, never a silent skip: a README without the
//!   block has no synced table, and the command says so.
//!
//! Row labels are prose in two languages and stay in the READMEs, where they
//! were written: this tool rewrites value cells positionally, keeps every
//! label byte it finds, and checks the language-independent part of each label
//! ([`RowSpec::needle`]) so a table whose rows were reordered fails loudly
//! instead of being rewritten into nonsense. That is also why no Chinese text
//! lives in this file — the published Chinese labels are data, and data stays
//! in the document that publishes it.
//!
//! The mirror side lives in `crates/mps-test/src/guards/readme_metrics.rs`,
//! which parses the same marked blocks and fails CI when a number disagrees
//! with `metrics.rs`.

use std::path::Path;

use walkdir::WalkDir;

/// Opening marker of the auto-synced scale-table block in both READMEs.
pub(crate) const METRICS_BEGIN: &str = "<!-- metrics:begin -->";
/// Closing marker of the auto-synced scale-table block in both READMEs.
pub(crate) const METRICS_END: &str = "<!-- metrics:end -->";

/// The READMEs this command syncs, at the workspace root.
const READMES: [&str; 2] = ["README.md", "README-en.md"];

/// The only ASCII anchor both opening bullets share: the first bold value in
/// the line is the version, the one right after this clause is the crate
/// count, in either language.
const INTRO_ANCHOR: &str = "edition 2024";

/// Every number the two README scale tables publish.
///
/// The values shared with `dump-metrics` are recomputed from the same source
/// scans, so the two commands cannot disagree; the rest are counted here
/// because only the README publishes them.
struct Snapshot {
    /// Workspace members declared in the root `Cargo.toml` (the vendored
    /// `rapier/` is its own workspace and is excluded, so it is not counted).
    crates: usize,
    tests: usize,
    jni_methods: usize,
    core_ffi: usize,
    cosmos_ffi: usize,
    formula_ffi: usize,
    formula_modules: usize,
    formula_fns: usize,
    celestial: usize,
    moons: usize,
    gravity_models: usize,
    integrators: usize,
    version: String,
}

/// One data row of the scale table.
struct RowSpec {
    /// Language-independent substring the row's label must carry.
    ///
    /// Both tables are published in two languages, so the label itself is
    /// prose this tool must not carry. `None` marks a row whose label holds
    /// no ASCII in either language (the celestial-bodies and gravity-model
    /// rows): those are rewritten by position alone.
    needle: Option<&'static str>,
    /// The value the row must carry, rendered from the snapshot.
    value: String,
}

/// The scale-table rows, in the order both READMEs publish them.
fn rows(snapshot: &Snapshot) -> Vec<RowSpec> {
    let formula_pair = format!("{} / {}", snapshot.formula_modules, snapshot.formula_fns);
    let bodies_pair = format!("{} / {}", snapshot.celestial, snapshot.moons);
    let models_pair = format!("{} / {}", snapshot.gravity_models, snapshot.integrators);
    vec![
        RowSpec {
            needle: Some("crate"),
            value: snapshot.crates.to_string(),
        },
        RowSpec {
            needle: Some("mps-test"),
            value: snapshot.tests.to_string(),
        },
        RowSpec {
            needle: Some("mps-formula"),
            value: formula_pair,
        },
        RowSpec {
            needle: Some("mps-core"),
            value: snapshot.core_ffi.to_string(),
        },
        RowSpec {
            needle: Some("mps-cosmos"),
            value: snapshot.cosmos_ffi.to_string(),
        },
        RowSpec {
            needle: Some("mps-formula"),
            value: snapshot.formula_ffi.to_string(),
        },
        RowSpec {
            needle: Some("JNI"),
            value: snapshot.jni_methods.to_string(),
        },
        RowSpec {
            needle: None,
            value: bodies_pair,
        },
        RowSpec {
            needle: None,
            value: models_pair,
        },
    ]
}

/// Recompute the published snapshot from the source tree.
///
/// Every shared value calls the same helper `dump-metrics` calls, which is
/// what keeps the two subcommands on one data source.
fn compute_snapshot(workspace_root: &Path) -> Snapshot {
    Snapshot {
        crates: count_workspace_members(workspace_root),
        tests: crate::count_tests(workspace_root),
        jni_methods: crate::count_jni_methods(workspace_root),
        core_ffi: crate::count_core_ffi(workspace_root),
        cosmos_ffi: count_crate_ffi(workspace_root, "crates/mps-cosmos/src"),
        formula_ffi: count_crate_ffi(workspace_root, "crates/mps-formula/src"),
        formula_modules: crate::count_pub_mods(
            workspace_root,
            &[
                "crates/mps-formula/src/scientists",
                "crates/mps-formula/src/disciplines",
            ],
        ),
        formula_fns: crate::count_formula_fns(workspace_root),
        celestial: crate::count_enum_variants(
            workspace_root,
            "crates/mps-formula/src/celestial_data.rs",
            "CelestialBodyId",
        ),
        moons: crate::count_moons(workspace_root),
        gravity_models: crate::count_gravity_models(workspace_root),
        integrators: crate::count_enum_variants(
            workspace_root,
            "crates/mps-cosmos/src/world.rs",
            "OrbitIntegration",
        ),
        version: crate::read_workspace_version(workspace_root),
    }
}

/// Rewrite the marked block of both READMEs with the current numbers.
pub(crate) fn run(workspace_root: &Path) -> Result<String, String> {
    let snapshot = compute_snapshot(workspace_root);
    let mut lines = Vec::new();
    for name in READMES {
        let path = workspace_root.join(name);
        let changed = sync_readme(&path, name, &snapshot)?;
        lines.push(format!(
            "{name}: {}",
            if changed {
                "scale table and intro bullet rewritten"
            } else {
                "already in sync"
            }
        ));
    }
    Ok(format!(
        "xtask readme-metrics\n  \
         {files}\n  \
         crates={crates} tests={tests} jni_methods={jni_methods} \
         core_ffi={core_ffi} cosmos_ffi={cosmos_ffi} formula_ffi={formula_ffi} \
         formula_modules={formula_modules} formula_fns={formula_fns} \
         celestial={celestial} moons={moons} gravity_models={gravity_models} \
         integrators={integrators} version={version}",
        files = lines.join("\n  "),
        crates = snapshot.crates,
        tests = snapshot.tests,
        jni_methods = snapshot.jni_methods,
        core_ffi = snapshot.core_ffi,
        cosmos_ffi = snapshot.cosmos_ffi,
        formula_ffi = snapshot.formula_ffi,
        formula_modules = snapshot.formula_modules,
        formula_fns = snapshot.formula_fns,
        celestial = snapshot.celestial,
        moons = snapshot.moons,
        gravity_models = snapshot.gravity_models,
        integrators = snapshot.integrators,
        version = snapshot.version,
    ))
}

/// Rewrite one README: the marked table block plus the intro bullet.
///
/// Returns whether the file changed, so the report can say "already in sync".
fn sync_readme(path: &Path, name: &str, snapshot: &Snapshot) -> Result<bool, String> {
    let content =
        std::fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    let (block_start, block_end) = locate_block(&content, name)?;
    let body = rewrite_block(&content[block_start..block_end], name, snapshot)?;
    let mut updated = String::with_capacity(content.len() + body.len());
    updated.push_str(&content[..block_start]);
    updated.push_str(&body);
    updated.push_str(&content[block_end..]);
    let updated = sync_intro(&updated, snapshot);
    if updated == content {
        return Ok(false);
    }
    std::fs::write(path, &updated).map_err(|e| format!("write {}: {e}", path.display()))?;
    Ok(true)
}

/// Byte range of the marked block, markers excluded.
///
/// A missing marker is an error: the README then has no synced block, and the
/// caller must know instead of silently leaving stale numbers in place.
fn locate_block(content: &str, name: &str) -> Result<(usize, usize), String> {
    let start = content.find(METRICS_BEGIN).ok_or_else(|| {
        format!("{name}: no {METRICS_BEGIN} marker — add it around the scale table")
    })?;
    let after_begin = start + METRICS_BEGIN.len();
    let end_at = content[after_begin..]
        .find(METRICS_END)
        .map(|at| at + after_begin)
        .ok_or_else(|| {
            format!("{name}: no {METRICS_END} marker — the marked block never closes")
        })?;
    Ok((after_begin, end_at))
}

/// Rewrite the marked block: every data row keeps its label and gets the
/// value its position calls for.
///
/// The first two table lines are the header and the separator and are kept
/// verbatim. A row count that no longer matches [`rows`], or a label that no
/// longer carries its row's [`RowSpec::needle`], is an error naming the row:
/// a silently rewritten table is worse than a failing command.
fn rewrite_block(block: &str, name: &str, snapshot: &Snapshot) -> Result<String, String> {
    let rows = rows(snapshot);
    let mut out: Vec<String> = Vec::new();
    let mut table_lines = 0usize;
    let mut data_seen = 0usize;
    for line in block.lines() {
        let trimmed = line.trim();
        if !trimmed.starts_with('|') {
            out.push(line.to_string());
            continue;
        }
        table_lines += 1;
        // Lines 1 and 2 of the table are the header and the separator.
        if table_lines <= 2 {
            out.push(line.to_string());
            continue;
        }
        let spec = rows.get(data_seen).ok_or_else(|| {
            format!(
                "{name}: the scale table has more than {} data rows — add the new row to the list in xtask's readme_metrics",
                rows.len()
            )
        })?;
        let label = trimmed
            .split('|')
            .map(str::trim)
            .find(|cell| !cell.is_empty())
            .unwrap_or_default();
        if let Some(needle) = spec.needle
            && !label.contains(needle)
        {
            return Err(format!(
                "{name}: data row {data_seen} no longer mentions {needle:?} (label {label:?}) — \
                 the table's row order changed; fix the row list in xtask's readme_metrics"
            ));
        }
        out.push(format!("| {label} | {value} |", value = spec.value));
        data_seen += 1;
    }
    if table_lines < 2 {
        return Err(format!("{name}: the marked block holds no table"));
    }
    if data_seen != rows.len() {
        return Err(format!(
            "{name}: the scale table has {data_seen} data rows, expected {} — \
             update the row list in xtask's readme_metrics",
            rows.len()
        ));
    }
    Ok(format!("{}\n", out.join("\n")))
}

/// Keep the version and the workspace-crate count in the opening bullet in
/// sync.
///
/// The bullet's only shared ASCII anchor is [`INTRO_ANCHOR`]: the first bold
/// value in the line is the version and the bold pair right after the clause
/// is the crate count, in either language. The unit inside that second bold
/// (the Chinese or the English crate word) is published prose and is taken from
/// the file, so only its number is rewritten.
fn sync_intro(content: &str, snapshot: &Snapshot) -> String {
    let mut out = String::with_capacity(content.len());
    for line in content.split_inclusive('\n') {
        let Some(at) = line.find(INTRO_ANCHOR) else {
            out.push_str(line);
            continue;
        };
        let (head, tail) = line.split_at(at);
        let fixed = replace_first_bold(head, &snapshot.version)
            .and_then(|head| {
                replace_bold_number(tail, snapshot.crates).map(|tail| format!("{head}{tail}"))
            })
            .unwrap_or_else(|| line.to_string());
        out.push_str(&fixed);
    }
    out
}

/// Replace the content of the first `**…**` pair in `text` with `value`.
fn replace_first_bold(text: &str, value: &str) -> Option<String> {
    let open = text.find("**")?;
    let after_open = &text[open + 2..];
    let close = after_open.find("**")?;
    Some(format!(
        "{}**{value}**{}",
        &text[..open],
        &after_open[close + 2..]
    ))
}

/// Replace the leading integer of the first `**…**` pair in `text`, keeping
/// the unit that follows it.
fn replace_bold_number(text: &str, value: usize) -> Option<String> {
    let open = text.find("**")?;
    let after_open = &text[open + 2..];
    let close = after_open.find("**")?;
    let inner = &after_open[..close];
    let digits: String = inner.chars().take_while(|c| c.is_ascii_digit()).collect();
    if digits.is_empty() {
        return None;
    }
    Some(format!(
        "{}**{value}{}**{}",
        &text[..open],
        &inner[digits.len()..],
        &after_open[close + 2..]
    ))
}

/// Count the workspace members declared in the root `Cargo.toml`.
///
/// The README publishes this number ("19 crates") and the manifest is its only
/// source of truth: `rapier/` is a separate workspace pulled in as a path
/// dependency, so it is not a member and is not counted. The `members` array
/// is scanned as an array — comment lines inside it name no member.
fn count_workspace_members(workspace_root: &Path) -> usize {
    let Ok(content) = std::fs::read_to_string(workspace_root.join("Cargo.toml")) else {
        return 0;
    };
    let mut count = 0usize;
    let mut in_members = false;
    for line in content.lines() {
        let t = line.trim();
        if !in_members {
            if t.starts_with("members") && t.contains('[') {
                in_members = true;
                let rest = &t[t.find('[').expect("checked `contains('[')`") + 1..];
                count += quoted_entries(rest);
                if rest.contains(']') {
                    break;
                }
            }
            continue;
        }
        if t.starts_with(']') {
            break;
        }
        if t.starts_with('#') {
            continue;
        }
        count += quoted_entries(t);
    }
    count
}

/// Count the double-quoted strings in a fragment of a TOML array.
fn quoted_entries(text: &str) -> usize {
    let text = match text.find(']') {
        Some(at) => &text[..at],
        None => text,
    };
    text.split('"')
        .skip(1)
        .step_by(2)
        .filter(|entry| !entry.trim().is_empty())
        .count()
}

/// Count `pub extern "C"` declarations across a crate's `src` tree.
///
/// Mirrors [`crate::count_core_ffi`], which only walks `mps-core/src/rapier`:
/// the `mps-cosmos` (`cosmos_*`) and `mps-formula` C surfaces the README
/// publishes live in their own crates and are counted the same way.
fn count_crate_ffi(workspace_root: &Path, rel_dir: &str) -> usize {
    let dir = workspace_root.join(rel_dir);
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
            let t = line.trim_start();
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
