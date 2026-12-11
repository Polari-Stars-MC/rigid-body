//! README scale-table sync guard (POA s204).
//!
//! **The rule this guard pins**: the README scale tables are generated from the
//! same `metrics.rs` counts the documentation site renders, by
//! `cargo run -p xtask -- readme-metrics`; they are never hand-copied, because
//! a hand-copied number rots silently.
//!
//! `cargo run -p xtask -- readme-metrics` rewrites the marked scale-table block
//! of both `README.md` and `README-en.md` from the same counts `dump-metrics`
//! publishes in `crates/mps-web/src/metrics.rs`. Nothing checked that the
//! rewrite had actually happened, so the tables were hand-copied prose: they
//! drifted by 142 tests, 26 formula functions and 35 JNI entries, and one
//! README still claimed 18 crates while the workspace has 19 members. The
//! README is the only published surface with no guard; this module is that
//! guard.
//!
//! What it proves, per README:
//!
//! - the scale table is wrapped in `<!-- metrics:begin -->` /
//!   `<!-- metrics:end -->` (an unmarked table is one the subcommand cannot
//!   sync, so it fails instead of being ignored);
//! - the rows backed by a `metrics.rs` constant — `TEST_COUNT`,
//!   `JNI_METHOD_COUNT`, `CORE_FFI_COUNT`, `FORMULA_MODULE_COUNT` /
//!   `FORMULA_FN_COUNT` — carry the generated value;
//! - the opening bullet carries `metrics.rs::VERSION` and the workspace member
//!   count parsed from the root `Cargo.toml`.
//!
//! The comparison is against the generated constants, never a literal number,
//! so refreshing `metrics.rs` (and then re-running `readme-metrics`) keeps both
//! sides green without touching this file.
//!
//! The `metrics.rs` parser and the workspace-member scan deliberately duplicate
//! the ones in `xtask`: `xtask` is a bin crate with no lib target, so this
//! mirror cannot depend on it (the same reason `verify_metrics_sync` duplicates
//! its scans). If a scan changes there, mirror the change here.

#[cfg(test)]
mod tests {
    use crate::fixture_paths::project_root;
    use std::collections::BTreeMap;
    use std::fs;

    /// Must match the markers `xtask readme-metrics` writes.
    const METRICS_BEGIN: &str = "<!-- metrics:begin -->";
    /// Must match the markers `xtask readme-metrics` writes.
    const METRICS_END: &str = "<!-- metrics:end -->";

    /// Read a published README from the workspace root.
    fn readme(name: &str) -> String {
        let path = project_root().join(name);
        fs::read_to_string(&path).unwrap_or_else(|e| panic!("read {}: {e}", path.display()))
    }

    /// The marked scale-table block of a README, markers excluded.
    fn marked_block(content: &str, file: &str) -> String {
        let start = content.find(METRICS_BEGIN).unwrap_or_else(|| {
            panic!(
                "{file}: no {METRICS_BEGIN} marker — wrap the scale table in it \
                 (`cargo run -p xtask -- readme-metrics` rewrites that block)"
            )
        });
        let after_begin = start + METRICS_BEGIN.len();
        let end = content[after_begin..]
            .find(METRICS_END)
            .map(|at| at + after_begin)
            .unwrap_or_else(|| {
                panic!("{file}: no {METRICS_END} marker — the marked block never closes")
            });
        content[after_begin..end].to_string()
    }

    /// The value cell of the table row whose label contains `needle`.
    fn row_value(block: &str, needle: &str) -> Option<String> {
        for line in block.lines() {
            let trimmed = line.trim();
            if !trimmed.starts_with('|') {
                continue;
            }
            let cells: Vec<&str> = trimmed
                .split('|')
                .map(str::trim)
                .filter(|cell| !cell.is_empty())
                .collect();
            if cells.len() >= 2 && cells[0].contains(needle) {
                return Some(cells[1].to_string());
            }
        }
        None
    }

    /// Parse `crates/mps-web/src/metrics.rs` into (name, value) pairs.
    fn parse_metrics_rs() -> BTreeMap<String, String> {
        let path = project_root().join("crates/mps-web/src/metrics.rs");
        let Ok(content) = fs::read_to_string(&path) else {
            return BTreeMap::new();
        };
        let mut out = BTreeMap::new();
        for line in content.lines() {
            if let Some(rest) = line.trim_start().strip_prefix("pub const ")
                && let Some(colon_idx) = rest.find(':')
            {
                let name = rest[..colon_idx].trim().to_string();
                if let Some(eq_idx) = rest[colon_idx..].find('=') {
                    let rhs = &rest[colon_idx + eq_idx + 1..];
                    if let (Some(start), Some(end)) = (rhs.find('"'), rhs.rfind('"'))
                        && end > start
                    {
                        let value = rhs[start + 1..end].to_string();
                        out.insert(name, value);
                    }
                }
            }
        }
        out
    }

    /// One constant out of the parsed `metrics.rs`.
    fn metric(metrics: &BTreeMap<String, String>, name: &str) -> String {
        metrics
            .get(name)
            .unwrap_or_else(|| {
                panic!(
                    "metrics.rs has no {name} const — re-run \
                     `cargo run -p xtask -- dump-metrics`"
                )
            })
            .clone()
    }

    /// Count the workspace members declared in the root `Cargo.toml`.
    ///
    /// Mirrors the scan in `xtask`'s `readme_metrics` module: the vendored
    /// `rapier/` is its own workspace and is excluded, so it is not a member
    /// and is not counted, and comment lines inside the `members` array name
    /// no member.
    fn count_workspace_members() -> usize {
        let Ok(content) = fs::read_to_string(project_root().join("Cargo.toml")) else {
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

    /// The scale tables must carry the generated values, key for key.
    ///
    /// The row labels are per-language, so each README names the needle it
    /// expects; a missing row and a wrong value are both failures — a table
    /// that silently lost a row is exactly as stale as one with old numbers.
    #[test]
    fn readme_scale_tables_match_the_generated_metrics() {
        let metrics = parse_metrics_rs();
        if metrics.is_empty() {
            panic!(
                "crates/mps-web/src/metrics.rs is missing or unparseable — run \
                 `cargo run -p xtask -- dump-metrics`."
            );
        }
        let tests = metric(&metrics, "TEST_COUNT");
        let jni_methods = metric(&metrics, "JNI_METHOD_COUNT");
        let core_ffi = metric(&metrics, "CORE_FFI_COUNT");
        let formula_fns = metric(&metrics, "FORMULA_FN_COUNT");
        let formula_modules = metric(&metrics, "FORMULA_MODULE_COUNT");
        let crates = count_workspace_members().to_string();
        let formula_pair = format!("{formula_modules} / {formula_fns}");

        let zh: &[(&str, &str)] = &[
            ("工作区 crate", crates.as_str()),
            ("测试数", tests.as_str()),
            ("`mps-formula` 子模块", formula_pair.as_str()),
            ("`mps-core` C 导出", core_ffi.as_str()),
            ("JNI 入口", jni_methods.as_str()),
        ];
        let en: &[(&str, &str)] = &[
            ("Workspace crates", crates.as_str()),
            ("Tests (`mps-test`", tests.as_str()),
            ("submodules (disciplines", formula_pair.as_str()),
            ("`mps-core` C exports", core_ffi.as_str()),
            ("JNI entries", jni_methods.as_str()),
        ];

        let mut errors: Vec<String> = Vec::new();
        for (file, rows) in [("README.md", zh), ("README-en.md", en)] {
            let block = marked_block(&readme(file), file);
            for (needle, expected) in rows {
                match row_value(&block, needle) {
                    Some(found) if found == *expected => {}
                    Some(found) => errors.push(format!(
                        "{file}: row {needle:?} says {found:?}, metrics.rs says {expected:?}"
                    )),
                    None => errors.push(format!("{file}: no row {needle:?} in the metrics block")),
                }
            }
        }
        assert!(
            errors.is_empty(),
            "README scale tables disagree with the generated metrics:\n  {}\n\n  \
             Re-run `cargo run -p xtask -- readme-metrics` to rewrite both tables, \
             and `cargo run -p xtask -- dump-metrics` if metrics.rs itself is stale.",
            errors.join("\n  ")
        );
    }

    /// The opening bullet must carry the generated version and the live crate
    /// count: the "18 crates" claim sat in `README-en.md` while the workspace
    /// had 19 members, next to a table that said 19.
    #[test]
    fn readme_intro_bullet_matches_the_generated_metrics() {
        let metrics = parse_metrics_rs();
        let version = metric(&metrics, "VERSION");
        let crates = count_workspace_members();
        let zh = readme("README.md");
        let en = readme("README-en.md");
        let cases = [
            (
                "README.md",
                &zh,
                format!("**{version}**"),
                format!("**{crates} 个 crate**"),
            ),
            (
                "README-en.md",
                &en,
                format!("**{version}**"),
                format!("**{crates} crates**"),
            ),
        ];
        let mut errors: Vec<String> = Vec::new();
        for (file, content, version_bold, crates_bold) in cases {
            let Some(line) = content.lines().find(|l| l.contains("edition 2024")) else {
                errors.push(format!("{file}: no opening bullet with `edition 2024`"));
                continue;
            };
            if !line.contains(&version_bold) {
                errors.push(format!("{file}: intro bullet lacks {version_bold:?}"));
            }
            if !line.contains(&crates_bold) {
                errors.push(format!("{file}: intro bullet lacks {crates_bold:?}"));
            }
        }
        assert!(
            errors.is_empty(),
            "README intro bullets disagree with the generated metrics:\n  {}\n\n  \
             Re-run `cargo run -p xtask -- readme-metrics` to rewrite both bullets.",
            errors.join("\n  ")
        );
    }
}
