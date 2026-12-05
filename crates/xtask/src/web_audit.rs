//! `xtask web-audit` — the mps-web documentation guards.
//!
//! These checks used to live in `crates/mps-web/scripts/web_audit.py`, which
//! made the single acceptance gate depend on a Python interpreter that the Rust
//! toolchain does not provide. They are ported here so the gate is one toolchain
//! and one exit code.
//!
//! The checks, in the order the report lists them:
//!
//! 1. **i18n key parity** — every key in `en.ftl` must exist in `zh-CN.ftl` and
//!    vice versa. A key present on one side only silently falls back to the
//!    other language (or to the key name) at render time.
//! 2. **anchor integrity** — every `#…` href referenced from a page must resolve
//!    to an `id: "…"` defined by some page. A dead in-page anchor is invisible in
//!    a green build; it only shows up when a reader clicks.
//! 3. **navigation reachability** — the sidebar `NAV` table in `layouts/mod.rs` is
//!    the only entry point to every page. Both halves of each entry are checked:
//!    the anchor must exist, and the Fluent label key must exist in both locales.
//!    `NAV` is a `const` of string tuples, so no `t!("…")` scan can ever see it.
//! 4. **duplicate ids** — an `id` defined twice makes `getElementById` and the
//!    `#anchor` scroll resolve to whichever node the browser happens to keep, so
//!    the sidebar highlight and the on-this-page rail disagree with what the
//!    reader sees.
//! 5. **stat-num hygiene** — every `class: "stat-num"` / `class: "num"` must
//!    render a `metrics::*` constant, never a hardcoded literal. This is what
//!    keeps the published counts in step with the generated `metrics.rs`; the
//!    same failure mode is why the markdown docs carried stale totals for months.
//! 6. **API example symbols** — every ABI-looking identifier on any page must
//!    exist as an export in a generated header (or in the `mps-ffm` probe
//!    cdylib, which ships no header of its own). Several pages documented
//!    functions that never existed, and nothing compiled the examples.
//! 7. **unused Fluent keys** — a key no page can ever request is dead weight
//!    that makes the parity check look like coverage.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

/// Directory holding the Fluent translation files.
const I18N_DIR: &str = "crates/mps-web/src/i18n/locales";
/// Directory holding the page builders; one `.rs` file per page.
const PAGES_DIR: &str = "crates/mps-web/src/pages";
/// Directory holding the site shell (sidebar `NAV` table, client runtime).
const LAYOUTS_DIR: &str = "crates/mps-web/src/layouts";
/// The two locales that must stay symmetric.
const LOCALES: [&str; 2] = ["en.ftl", "zh-CN.ftl"];
/// Generated headers that define the published C ABI.
const HEADERS: [&str; 2] = [
    "crates/mps-core/include/rigid_body.h",
    "crates/mps-cosmos/include/cosmos.h",
];
/// The FFM probe cdylib. It publishes no header, so its `extern "C"` entries are
/// read from the source; `ffm.rs` documents them verbatim.
const FFM_LIB: &str = "crates/mps-ffm/src/lib.rs";

/// Run every guard and return one report line per passing check.
///
/// Returns `Err` with every failure in one message: a reader should not have to
/// re-run the audit once per broken key to see the whole list.
pub(crate) fn run(root: &Path) -> Result<String, String> {
    let sources = site_sources(root)?;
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
    match navigation_reachability(root, &sources) {
        Ok(note) => notes.push(note),
        Err(mut e) => errors.append(&mut e),
    }
    match duplicate_ids(&sources) {
        Ok(note) => notes.push(note),
        Err(mut e) => errors.append(&mut e),
    }
    match stat_num_hygiene(&sources) {
        Ok(note) => notes.push(note),
        Err(mut e) => errors.append(&mut e),
    }
    match api_example_symbols(root, &sources) {
        Ok(note) => notes.push(note),
        Err(mut e) => errors.append(&mut e),
    }
    match unused_fluent_keys(root, &sources) {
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

/// One site source with the repo-relative path it was read from, so every guard
/// can report `crates/mps-web/src/pages/api.rs:30` instead of a byte offset.
#[derive(Debug, Clone)]
struct Source {
    /// Repo-relative path with `/` separators.
    path: String,
    /// Full file contents.
    text: String,
}

impl Source {
    /// `path:line` for a byte offset into `text`.
    fn whence(&self, at: usize) -> String {
        let line = self.text[..at].matches('\n').count() + 1;
        format!("{}:{}", self.path, line)
    }
}

/// Every site source that can contribute an `id`, an `href` or a `t!` key:
/// the page builders plus the shell that wraps them.
fn site_sources(root: &Path) -> Result<Vec<Source>, String> {
    let mut paths: Vec<std::path::PathBuf> = Vec::new();
    for dir in [PAGES_DIR, LAYOUTS_DIR] {
        let full = root.join(dir);
        let entries =
            std::fs::read_dir(&full).map_err(|e| format!("read {}: {e}", full.display()))?;
        paths.extend(
            entries
                .filter_map(|entry| entry.ok().map(|e| e.path()))
                .filter(|p| p.is_file() && p.extension().and_then(|e| e.to_str()) == Some("rs")),
        );
    }
    paths.sort();
    if paths.is_empty() {
        return Err(format!(
            "no site sources under {PAGES_DIR} / {LAYOUTS_DIR} — the audit would pass while checking nothing"
        ));
    }
    let mut sources = Vec::with_capacity(paths.len());
    for path in paths {
        let text =
            std::fs::read_to_string(&path).map_err(|e| format!("read {}: {e}", path.display()))?;
        let rel = path
            .strip_prefix(root)
            .unwrap_or(&path)
            .to_string_lossy()
            .replace('\\', "/");
        sources.push(Source { path: rel, text });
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

/// `id: "…"` definitions and `#…` references across every site source.
///
/// Both halves are scanned literally. A reference that is not a plain
/// `href: "#…"` literal (the NAV loop's `href: "#{anchor}"`, or a client-side
/// `'#' + id`) cannot be resolved statically, so it is skipped rather than
/// guessed at — those anchors are covered by `navigation_reachability`.
fn anchor_integrity(sources: &[Source]) -> Result<String, Vec<String>> {
    let mut defined: BTreeSet<String> = BTreeSet::new();
    let mut referenced: BTreeSet<String> = BTreeSet::new();

    for source in sources {
        for (start, _) in occurrences(&source.text, "id:") {
            let Some(anchor) = quoted_anchor(&source.text, start + 3) else {
                continue;
            };
            defined.insert(anchor);
        }
        for (start, _) in occurrences(&source.text, "href:") {
            let Some(anchor) = quoted_anchor(&source.text, start + "href:".len()) else {
                continue;
            };
            let Some(bare) = anchor.strip_prefix('#') else {
                continue;
            };
            // `href: "#{anchor}"` is the NAV loop's interpolation, resolved by
            // `navigation_reachability` against the `const NAV` table instead.
            if bare.contains('{') {
                continue;
            }
            referenced.insert(bare.to_string());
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
            "anchors: referenced #anchor with no matching id: {}",
            missing.join(", ")
        )])
    }
}

/// The sidebar `NAV` table: every `(anchor, fluent key)` pair must be usable.
///
/// `NAV` is a `const` of string tuples iterated by `Sidebar`, so neither the
/// anchor nor the key ever appears as a literal in a `t!("…")` call or an
/// `href: "#…"` — the two older checks cannot see it. A stale entry here is the
/// worst kind of rot: the navigation is the only way to reach a page, so a dead
/// anchor silently hides the page and a dead key renders the raw key name.
fn navigation_reachability(root: &Path, sources: &[Source]) -> Result<String, Vec<String>> {
    let layout = sources
        .iter()
        .find(|source| source.text.contains("const NAV:"))
        .ok_or_else(|| {
            vec![format!(
                "nav: no source declares `const NAV:` under {LAYOUTS_DIR}"
            )]
        })?;

    // The table ends at the first `];` after the declaration.
    let start = layout.text.find("const NAV:").unwrap_or(0);
    let end = layout.text[start..]
        .find("];")
        .map(|rel| start + rel)
        .unwrap_or(layout.text.len());
    let table = &layout.text[start..end];

    // Group keys are the first string of each group tuple: `"nav-group-…", &[`.
    // An entry is `("sec-…", "nav-…")`, so the label key is the literal that
    // immediately follows a `sec-` anchor — taking it from the literal list
    // avoids re-deriving an offset past the closing quote and the comma.
    let literals = string_literals(table);
    let mut group_keys: Vec<String> = Vec::new();
    let mut entries: Vec<(String, String)> = Vec::new();
    for (index, (_, first)) in literals.iter().enumerate() {
        if first.starts_with("nav-group-") {
            group_keys.push(first.clone());
            continue;
        }
        if !first.starts_with("sec-") {
            continue;
        }
        let Some((_, key)) = literals.get(index + 1) else {
            continue;
        };
        entries.push((first.clone(), key.clone()));
    }

    if entries.is_empty() {
        return Err(vec![
            "nav: parsed zero `(anchor, key)` pairs from `const NAV:` — the table \
             shape changed and the reachability check is now blind"
                .to_string(),
        ]);
    }

    let mut errors: Vec<String> = Vec::new();
    let mut defined: BTreeSet<String> = BTreeSet::new();
    for source in sources {
        for (start, _) in occurrences(&source.text, "id:") {
            if let Some(anchor) = quoted_anchor(&source.text, start + 3) {
                defined.insert(anchor);
            }
        }
    }

    let en = fluent_keys(&root.join(I18N_DIR).join(LOCALES[0]))
        .map_err(|e| vec![format!("nav: {e}")])?;
    let zh = fluent_keys(&root.join(I18N_DIR).join(LOCALES[1]))
        .map_err(|e| vec![format!("nav: {e}")])?;

    let mut seen_anchors: BTreeSet<String> = BTreeSet::new();
    for (anchor, key) in &entries {
        if !defined.contains(anchor) {
            errors.push(format!(
                "nav: sidebar links `#{anchor}` but no page defines `id: \"{anchor}\"`"
            ));
        }
        if !seen_anchors.insert(anchor.clone()) {
            errors.push(format!(
                "nav: sidebar links `#{anchor}` twice — the second link is unreachable"
            ));
        }
        for (locale, keys) in [("en.ftl", &en), ("zh-CN.ftl", &zh)] {
            if !keys.contains(key) {
                errors.push(format!(
                    "nav: sidebar label `{key}` for `#{anchor}` is missing from {locale}"
                ));
            }
        }
    }
    for group in &group_keys {
        for (locale, keys) in [("en.ftl", &en), ("zh-CN.ftl", &zh)] {
            if !keys.contains(group) {
                errors.push(format!(
                    "nav: group label `{group}` is missing from {locale}"
                ));
            }
        }
    }

    // Every page must be reachable from the sidebar; a page the navigation
    // forgot is invisible to a reader who never scrolls.
    let reachable: BTreeSet<&String> = entries.iter().map(|(anchor, _)| anchor).collect();
    let orphans: Vec<String> = defined
        .iter()
        .filter(|id| id.starts_with("sec-") && !reachable.contains(id))
        .cloned()
        .collect();
    if !orphans.is_empty() {
        errors.push(format!(
            "nav: sections defined but absent from the sidebar (unreachable): {}",
            orphans.join(", ")
        ));
    }

    if errors.is_empty() {
        Ok(format!(
            "nav {} links / {} groups, all reachable and translated",
            entries.len(),
            group_keys.len()
        ))
    } else {
        Err(errors)
    }
}

/// Every `id:` literal must be unique across the whole document.
///
/// The site is one SSR document, so a duplicate id makes `getElementById` and
/// the `#anchor` scroll resolve to whichever node the browser keeps. The scroll
/// spy and the on-this-page rail then highlight a different element than the one
/// the reader jumped to.
fn duplicate_ids(sources: &[Source]) -> Result<String, Vec<String>> {
    let mut owners: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for source in sources {
        for (start, _) in occurrences(&source.text, "id:") {
            let Some(anchor) = quoted_anchor(&source.text, start + 3) else {
                continue;
            };
            owners.entry(anchor).or_default().push(source.whence(start));
        }
    }

    let mut errors: Vec<String> = Vec::new();
    let mut total = 0usize;
    for (id, sites) in &owners {
        total += 1;
        if sites.len() > 1 {
            errors.push(format!(
                "ids: `{id}` is defined {} times — {}",
                sites.len(),
                sites.join(", ")
            ));
        }
    }

    if errors.is_empty() {
        Ok(format!("ids {total} defined, all unique"))
    } else {
        Err(errors)
    }
}

/// Read the string literal that must follow `at`.
///
/// Only the literal form is accepted: `id: "sec-foo"`. Anything else (a
/// constant, a formatted string, a `{expr}` interpolation) cannot be resolved
/// statically and is skipped rather than guessed at.
fn quoted_anchor(source: &str, at: usize) -> Option<String> {
    let rest = source.get(at..)?;
    let after_space = rest.trim_start();
    let literal = after_space.strip_prefix('"')?;
    let end = literal.find('"')?;
    Some(literal[..end].to_string())
}

/// Every plain `"…"` literal in `source`, as `(offset of the opening quote,
/// value)`.
///
/// Two hazards make a naive `"` scan wrong, and both occur in the site sources:
///
/// * Scanning for `"` alone reports each literal twice — once at its opening
///   quote and once at its closing quote, where `quoted_anchor` reads whatever
///   follows. This walks past the closing quote instead, so a caller sees one
///   entry per literal.
/// * A raw string (`r#"…"#`, used for the SVG and C snippets in
///   `debug_replay.rs`) contains unbalanced `"` characters. Skipping raw
///   strings as a unit keeps their contents from shifting the pairing of every
///   literal that follows.
fn string_literals(source: &str) -> Vec<(usize, String)> {
    let mut out = Vec::new();
    let bytes = source.as_bytes();
    let mut at = 0usize;
    while at < bytes.len() {
        // A `//` comment runs to the end of the line. Comments talk about raw
        // strings by name (`// r##"..."##: the string contains fill="#..."`),
        // so scanning them would open a raw string that never closes.
        if bytes[at] == b'/' && bytes.get(at + 1) == Some(&b'/') {
            while at < bytes.len() && bytes[at] != b'\n' {
                at += 1;
            }
            continue;
        }
        // `r`, `r#`, `r##` … followed by `"` opens a raw string — but only when
        // the `r` starts a token. An `r` that merely ends an identifier (the
        // tail of `color`, a `str` suffix) must not be read as a raw-string
        // prefix, or the scan would swallow the rest of the file.
        if bytes[at] == b'r' && !is_ident_byte(at.checked_sub(1).map(|i| bytes[i])) {
            let mut hashes = 0usize;
            let mut probe = at + 1;
            while probe < bytes.len() && bytes[probe] == b'#' {
                hashes += 1;
                probe += 1;
            }
            if probe < bytes.len() && bytes[probe] == b'"' {
                let mut terminator = vec![b'"'];
                terminator.extend(std::iter::repeat_n(b'#', hashes));
                let body = probe + 1;
                // A missing terminator means the `r` was not a raw-string prefix
                // after all: keep scanning the rest of the file as ordinary code
                // rather than discarding it.
                if let Some(rel) = find_subslice(&bytes[body..], &terminator) {
                    at = body + rel + terminator.len();
                    continue;
                }
            }
        }
        if bytes[at] != b'"' {
            at += 1;
            continue;
        }
        // An escaped quote inside a normal literal does not end it.
        let mut end = at + 1;
        let mut value = String::new();
        while end < bytes.len() && bytes[end] != b'"' {
            if bytes[end] == b'\\' && end + 1 < bytes.len() {
                value.push(bytes[end + 1] as char);
                end += 2;
                continue;
            }
            value.push(bytes[end] as char);
            end += 1;
        }
        if end >= bytes.len() {
            break;
        }
        out.push((at, value));
        at = end + 1;
    }
    out
}

/// Byte offset of the first occurrence of `needle` in `haystack`.
fn find_subslice(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    if needle.is_empty() || needle.len() > haystack.len() {
        return None;
    }
    haystack
        .windows(needle.len())
        .position(|window| window == needle)
}

/// Whether `byte` can be part of a Rust identifier, so an `r` preceded by one
/// is a name rather than a raw-string prefix.
fn is_ident_byte(byte: Option<u8>) -> bool {
    matches!(byte, Some(b) if b.is_ascii_alphanumeric() || b == b'_')
}

/// Every rendered number on a metric card must come from `metrics::*`.
///
/// Two classes carry a published count: `stat-num` (the soft-body stat strip)
/// and `num` (the metric cards on the home and changelog pages). Both must
/// interpolate a generated constant. A literal here is the exact failure mode
/// that let `home.rs` publish "300+" while the formula crate held a different
/// number, and it is invisible until someone re-counts by hand.
fn stat_num_hygiene(sources: &[Source]) -> Result<String, Vec<String>> {
    let mut errors: Vec<String> = Vec::new();
    let mut checked = 0usize;
    for source in sources {
        for (start, _) in occurrences(&source.text, "class:") {
            let Some(tag) = quoted_anchor(&source.text, start + "class:".len()) else {
                continue;
            };
            if tag != "stat-num" && tag != "num" {
                continue;
            }
            checked += 1;
            // The value is whatever the attribute list renders next: either a
            // `metrics::*` constant in braces or a bare string literal.
            let rest = &source.text[start..];
            let Some(comma) = rest.find(',') else {
                continue;
            };
            let tail = &rest[comma + 1..];
            if let Some(literal) = quoted_anchor(tail, 0) {
                let value = literal.trim();
                // Any digit makes it a hand-written figure, whether it is
                // `2027`, `300+` or `1e6`; a unit label is still a literal.
                if value.chars().any(|c| c.is_ascii_digit()) {
                    errors.push(format!(
                        "stat-num: {} renders hardcoded '{value}'; use a metrics::* constant instead",
                        source.whence(start)
                    ));
                }
            }
        }
    }
    if errors.is_empty() {
        Ok(format!(
            "stat-num hygiene {checked} metric values, all live metrics"
        ))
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

/// **API example symbols** — every ABI-looking identifier on any page must
/// exist as an exported function.
///
/// The exported set comes from the two generated headers plus the `mps-ffm`
/// probe cdylib. The probe publishes no header of its own, so its `extern "C"`
/// entries are read from the source; `ffm.rs` quotes them verbatim, which is
/// exactly the pair this check keeps honest.
///
/// The API page used to document `rigid_body_translation_out` (the real name is
/// `rigid_body_get_translation_out`); `force_queue.rs` documented a
/// `rigid_body_create_dynamic` that never existed; `batch.rs` documented the
/// private `PhysicsWorld::batch_add_colliders` instead of the C entry point. A
/// reader copy-pasting any of those got a compile error, and nothing in the
/// build noticed because the pages are only ever rendered, never compiled
/// against the header.
fn api_example_symbols(root: &Path, sources: &[Source]) -> Result<String, Vec<String>> {
    let mut exported = BTreeSet::new();
    for header in HEADERS {
        let text = std::fs::read_to_string(root.join(header))
            .map_err(|e| vec![format!("read {header}: {e}")])?;
        exported.extend(identifiers_before_paren(&text));
    }
    let ffm = std::fs::read_to_string(root.join(FFM_LIB))
        .map_err(|e| vec![format!("read {FFM_LIB}: {e}")])?;
    exported.extend(identifiers_before_paren(&ffm));

    let mut claims = 0usize;
    let mut missing: Vec<String> = Vec::new();
    // Only identifiers used as a call (`name(`) are a claim about the ABI: the
    // bare prefixes themselves appear in the pages as table labels.
    for source in sources {
        for name in identifiers_before_paren(&source.text) {
            if !ABI_PREFIXES.iter().any(|p| name.starts_with(p)) {
                continue;
            }
            claims += 1;
            if !exported.contains(&name) {
                missing.push(format!(
                    "{} documents `{name}`, which no header and no `extern \"C\"` \
                     entry exports — use the real symbol name or drop the claim",
                    source.path
                ));
            }
        }
    }

    if missing.is_empty() {
        Ok(format!(
            "api example symbols {claims} referenced, all exported"
        ))
    } else {
        Err(missing)
    }
}

/// **Unused Fluent keys** — a key no page can ever request is dead weight.
///
/// Parity alone cannot see this: a key present in both locales passes while
/// rendering nothing. Three call shapes request a key, and all three are
/// collected here: a `t!("…")` literal, the `const NAV` tuples in
/// `layouts/mod.rs`, and a string literal that a loop variable later feeds to
/// `t!`. Anything else is unreachable and must go.
fn unused_fluent_keys(root: &Path, sources: &[Source]) -> Result<String, Vec<String>> {
    let en = fluent_keys(&root.join(I18N_DIR).join(LOCALES[0]))
        .map_err(|e| vec![format!("unused-keys: {e}")])?;
    let zh = fluent_keys(&root.join(I18N_DIR).join(LOCALES[1]))
        .map_err(|e| vec![format!("unused-keys: {e}")])?;

    let mut used: BTreeSet<String> = BTreeSet::new();
    for source in sources {
        // Every string literal in a site source is a candidate: `t!("…")`
        // literals, `NAV` tuple entries and loop-fed keys all appear as one,
        // and a literal that matches no defined key is simply not counted.
        for (_, literal) in string_literals(&source.text) {
            used.insert(literal);
        }
    }

    let mut errors: Vec<String> = Vec::new();
    let mut live = 0usize;
    for key in &en {
        if used.contains(key) {
            live += 1;
        } else {
            errors.push(format!(
                "unused-keys: `{key}` is defined in both locales but no page can request it"
            ));
        }
    }
    // zh-CN may not define anything en does not; parity already enforces that,
    // so counting the en side is enough to report a stable figure.
    debug_assert!(zh.len() == en.len());

    if errors.is_empty() {
        Ok(format!(
            "unused keys none ({live} live / {} defined)",
            en.len()
        ))
    } else {
        Err(errors)
    }
}

fn join(items: Vec<&String>) -> String {
    items
        .into_iter()
        .map(String::as_str)
        .collect::<Vec<_>>()
        .join(", ")
}
