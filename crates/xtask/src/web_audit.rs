//! `xtask web-audit` — the mps-web documentation guards.
//!
//! These three checks used to live in `crates/mps-web/scripts/web_audit.py`,
//! which made the single acceptance gate depend on a Python interpreter that
//! the Rust toolchain does not provide. They are ported here so the gate is one
//! toolchain and one exit code.
//!
//! The checks, in the order the report lists them:
//!
//! 1. **i18n key parity** — every key in `en.ftl` must exist in `zh-CN.ftl` and
//!    vice versa. A key present on one side only silently falls back to the
//!    other language (or to the key name) at render time.
//! 2. **anchor integrity** — every `#sec-*` href referenced from a page must
//!    resolve to an `id: "sec-*"` defined by some page. A dead in-page anchor is
//!    invisible in a green build; it only shows up when a reader clicks.
//! 3. **stat-num hygiene** — every `class: "stat-num"` must render a
//!    `metrics::*` constant, never a hardcoded literal. This is what keeps the
//!    published counts in step with the generated `metrics.rs`; the same failure
//!    mode is why the markdown docs carried stale totals for months.
//! 4. **API example symbols** — every ABI-looking identifier on the API page must
//!    exist as an export in a generated header. The page documented a function
//!    that never existed, and nothing compiled the examples.

use std::collections::BTreeSet;
use std::path::Path;

/// Directory holding the Fluent translation files.
const I18N_DIR: &str = "crates/mps-web/src/i18n/locales";
/// Directory holding the page builders; one `.rs` file per page.
const PAGES_DIR: &str = "crates/mps-web/src/pages";
/// The two locales that must stay symmetric.
const LOCALES: [&str; 2] = ["en.ftl", "zh-CN.ftl"];

/// Run all three guards and return one report line per passing check.
///
/// Returns `Err` with every failure in one message: a reader should not have to
/// re-run the audit once per broken key to see the whole list.
pub(crate) fn run(root: &Path) -> Result<String, String> {
    let sources = page_sources(root)?;
    let mut notes: Vec<String> = Vec::new();
    let mut errors: Vec<String> = Vec::new();

    match i18n_parity(root) {
        Ok(note) => notes.push(note),
        Err(mut e) => errors.append(&mut e),
    }
    match anchor_integrity(&sources) {
        Ok(note) => notes.push(note),
        Err(mut e) => errors.append(&mut e),
    }
    match stat_num_hygiene(&sources) {
        Ok(note) => notes.push(note),
        Err(mut e) => errors.append(&mut e),
    }
    match api_example_symbols(root) {
        Ok(note) => notes.push(note),
        Err(mut e) => errors.append(&mut e),
    }

    if errors.is_empty() {
        Ok(notes.join("; "))
    } else {
        Err(format!(
            "{} web-audit failure(s):\n  {}",
            errors.len(),
            errors.join("\n  ")
        ))
    }
}

/// Every page source, sorted so the report is stable across machines.
fn page_sources(root: &Path) -> Result<Vec<String>, String> {
    let dir = root.join(PAGES_DIR);
    let mut paths: Vec<std::path::PathBuf> = std::fs::read_dir(&dir)
        .map_err(|e| format!("read {}: {e}", dir.display()))?
        .filter_map(|entry| entry.ok().map(|e| e.path()))
        .filter(|p| p.is_file() && p.extension().and_then(|e| e.to_str()) == Some("rs"))
        .collect();
    paths.sort();
    if paths.is_empty() {
        return Err(format!(
            "no page sources under {} — the audit would pass while checking nothing",
            dir.display()
        ));
    }
    let mut sources = Vec::with_capacity(paths.len());
    for path in paths {
        sources.push(
            std::fs::read_to_string(&path).map_err(|e| format!("read {}: {e}", path.display()))?,
        );
    }
    Ok(sources)
}

/// Keys defined by one Fluent file.
///
/// A Fluent message starts at column 0 with an identifier followed by `=`.
/// Continuation lines are indented and are not keys, so they are skipped by the
/// same rule that makes a key a key: it begins at the start of the line.
fn fluent_keys(path: &Path) -> Result<BTreeSet<String>, String> {
    let text =
        std::fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    let mut keys = BTreeSet::new();
    for raw in text.lines() {
        let line = raw.strip_suffix('\r').unwrap_or(raw);
        if line.trim_start().is_empty() || line.trim_start().starts_with('#') {
            continue;
        }
        let Some(eq) = line.find('=') else {
            continue;
        };
        let key = line[..eq].trim_end();
        if key.is_empty() {
            continue;
        }
        if key
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
        {
            keys.insert(key.to_string());
        }
    }
    Ok(keys)
}

fn i18n_parity(root: &Path) -> Result<String, Vec<String>> {
    let en_path = root.join(I18N_DIR).join(LOCALES[0]);
    let zh_path = root.join(I18N_DIR).join(LOCALES[1]);
    let en = fluent_keys(&en_path).map_err(|e| vec![format!("i18n: {e}")])?;
    let zh = fluent_keys(&zh_path).map_err(|e| vec![format!("i18n: {e}")])?;

    let mut errors = Vec::new();
    let missing_zh: Vec<&String> = en.difference(&zh).collect();
    let orphan_en: Vec<&String> = zh.difference(&en).collect();
    if !missing_zh.is_empty() {
        errors.push(format!(
            "i18n: keys present in en.ftl but MISSING in zh-CN.ftl: {}",
            join(missing_zh)
        ));
    }
    if !orphan_en.is_empty() {
        errors.push(format!(
            "i18n: keys present in zh-CN.ftl but MISSING in en.ftl (orphans): {}",
            join(orphan_en)
        ));
    }
    if errors.is_empty() {
        Ok(format!(
            "i18n parity en={} zh={} symmetric",
            en.len(),
            zh.len()
        ))
    } else {
        Err(errors)
    }
}

/// `id: "sec-…"` definitions and `#sec-…` references across every page.
fn anchor_integrity(sources: &[String]) -> Result<String, Vec<String>> {
    let mut defined: BTreeSet<String> = BTreeSet::new();
    let mut referenced: BTreeSet<String> = BTreeSet::new();

    for source in sources {
        for (start, _) in occurrences(source, "id:") {
            let Some(anchor) = quoted_anchor(source, start + 3, true) else {
                continue;
            };
            defined.insert(anchor);
        }
        for (start, _) in occurrences(source, "#sec-") {
            let anchor = scan_while(source, start + "#sec-".len(), |c| {
                c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-'
            });
            if anchor.is_empty() {
                continue;
            }
            referenced.insert(format!("sec-{anchor}"));
        }
    }

    let missing: Vec<String> = referenced.difference(&defined).cloned().collect();
    if missing.is_empty() {
        Ok(format!(
            "anchors {} referenced / {} defined, all resolve",
            referenced.len(),
            defined.len()
        ))
    } else {
        Err(vec![format!(
            "anchors: referenced #sec-* with no matching id: {}",
            missing.join(", ")
        )])
    }
}

/// Read the `"sec-…"` string literal that must follow `id:` at `from`.
///
/// Only the literal form is accepted: `id: "sec-foo"`. Anything else (a
/// constant, a formatted string) cannot be resolved statically and is skipped
/// rather than guessed at.
fn quoted_anchor(source: &str, from: usize, require_sec: bool) -> Option<String> {
    let rest = source.get(from..)?;
    let after_space = rest.trim_start();
    let literal = after_space.strip_prefix('"')?;
    let end = literal.find('"')?;
    let value = &literal[..end];
    if require_sec {
        value.strip_prefix("sec-").map(|s| format!("sec-{s}"))
    } else {
        Some(value.to_string())
    }
}

fn stat_num_hygiene(sources: &[String]) -> Result<String, Vec<String>> {
    let mut errors: Vec<String> = Vec::new();
    for source in sources {
        for (start, _) in occurrences(source, "class:") {
            let Some(tag) = quoted_anchor(source, start + "class:".len(), false) else {
                continue;
            };
            if tag != "stat-num" {
                continue;
            }
            // Python's pattern required `class: "stat-num", "<value>"`, so the
            // value is the first string literal after the comma.
            let Some(comma) = source.get(start..).and_then(|s| s.find(',')) else {
                continue;
            };
            let Some(value) = quoted_anchor(source, start + comma + 1, false) else {
                continue;
            };
            let literal = value.trim();
            if !literal.is_empty() && literal.chars().all(|c| c.is_ascii_digit()) {
                errors.push(format!(
                    "stat-num: hardcoded literal '{literal}' found; use a metrics::* constant instead"
                ));
            }
        }
    }
    if errors.is_empty() {
        Ok("stat-num hygiene all live metrics".to_string())
    } else {
        Err(errors)
    }
}

/// Byte offsets of every occurrence of `needle`, with the remainder of the
/// source so callers can scan forward from the match.
fn occurrences(source: &str, needle: &str) -> Vec<(usize, usize)> {
    let mut found = Vec::new();
    let mut from = 0usize;
    while let Some(rel) = source.get(from..).and_then(|s| s.find(needle)) {
        let at = from + rel;
        found.push((at, at + needle.len()));
        from = at + needle.len();
    }
    found
}

/// ABI prefixes that make an identifier on the API page a claim about the
/// exported C surface. Anything matching one of these must exist in a generated
/// header, otherwise the page documents a function nobody can link.
const ABI_PREFIXES: &[&str] = &[
    "world_",
    "rigid_body_",
    "collider_",
    "joint_",
    "query_",
    "soft_body_",
    "space_",
    "cosmos_",
    "last_error_",
    "error_code_",
    "batch_",
    "sensor_",
    "terrain_",
    "voxel_",
    "scene_",
    "debug_recording_",
    "abi_",
];

/// Every identifier that appears immediately before a `(` in `source`.
///
/// Headers are ASCII, so a byte scan is sufficient and stays linear.
fn identifiers_before_paren(source: &str) -> BTreeSet<String> {
    let mut out = BTreeSet::new();
    let bytes = source.as_bytes();
    for (i, byte) in bytes.iter().enumerate() {
        if *byte != b'(' {
            continue;
        }
        let mut start = i;
        while start > 0 && (bytes[start - 1].is_ascii_alphanumeric() || bytes[start - 1] == b'_') {
            start -= 1;
        }
        if start == i {
            continue;
        }
        let name = &source[start..i];
        if name.starts_with(|c: char| c.is_ascii_alphabetic() || c == '_') {
            out.insert(name.to_string());
        }
    }
    out
}

/// **API example symbols** — every ABI-looking identifier on the API page must
/// exist as an exported function in one of the generated headers.
///
/// The page used to document `rigid_body_translation_out` (the real name is
/// `rigid_body_get_translation_out`) and `struct Vec3 { double x, y, z; }` while
/// cbindgen emits a `typedef`. A reader copy-pasting the example got a compile
/// error, and nothing in the build noticed because the page is only ever
/// rendered, never compiled against the header.
fn api_example_symbols(root: &Path) -> Result<String, Vec<String>> {
    let page = root.join(PAGES_DIR).join("api.rs");
    let source = std::fs::read_to_string(&page)
        .map_err(|e| vec![format!("read {}: {e}", page.display())])?;

    let mut exported = BTreeSet::new();
    for header in [
        "crates/mps-core/include/rigid_body.h",
        "crates/mps-cosmos/include/cosmos.h",
    ] {
        let text = std::fs::read_to_string(root.join(header))
            .map_err(|e| vec![format!("read {header}: {e}")])?;
        exported.extend(identifiers_before_paren(&text));
    }

    let mut claims = 0usize;
    let mut missing = Vec::new();
    // Only identifiers used as a call (`name(`) are a claim about the ABI: the
    // bare prefixes themselves appear in the page as table labels.
    for name in identifiers_before_paren(&source) {
        if !ABI_PREFIXES.iter().any(|p| name.starts_with(p)) {
            continue;
        }
        claims += 1;
        if !exported.contains(&name) {
            missing.push(name);
        }
    }

    if missing.is_empty() {
        Ok(format!(
            "api example symbols {claims} referenced, all exported"
        ))
    } else {
        Err(missing
            .into_iter()
            .map(|name| {
                format!(
                    "api.rs documents `{name}`, which no generated header exports — \
                     use the real symbol name or drop the claim"
                )
            })
            .collect())
    }
}

/// Collect characters matching `keep` starting at `from`.
fn scan_while(source: &str, from: usize, keep: fn(char) -> bool) -> String {
    let mut out = String::new();
    for c in source
        .chars()
        .skip(source.char_indices().take_while(|(i, _)| *i < from).count())
    {
        if keep(c) {
            out.push(c);
        } else {
            break;
        }
    }
    out
}

fn join(items: Vec<&String>) -> String {
    items
        .into_iter()
        .map(String::as_str)
        .collect::<Vec<_>>()
        .join(", ")
}
