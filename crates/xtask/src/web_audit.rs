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
//! 7. **variable-key resolution** — a `t!(ident)` call is invisible to every
//!    literal scan, so the key it requests was unchecked. Two binding tables
//!    are resolved statically (`pages/quickstart.rs`'s `steps` array and the
//!    shell's `const NAV`); every other call site must pass a string literal.
//! 8. **placeholder bindings** — every `$x` a message consumes must be
//!    supplied by the call site, and every named argument must be consumed by
//!    the message, in **both** locales. A renamed or dropped parameter renders
//!    the raw `{$x}` to the reader and nothing else notices.
//! 9. **unused Fluent keys** — a key no page can ever request is dead weight
//!    that makes the parity check look like coverage. The used set is the real
//!    `t!`/`NAV`/resolved-variable references only: counting every string
//!    literal as a use (the first version) let any literal-looking string mark
//!    a key live.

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
    match variable_key_resolution(root, &sources) {
        Ok(note) => notes.push(note),
        Err(mut e) => errors.append(&mut e),
    }
    match placeholder_bindings(root, &sources) {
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
    let table = nav_table(&layout.text).ok_or_else(|| {
        vec![format!(
            "nav: `const NAV:` in {} has no closing `];`",
            layout.path
        )]
    })?;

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
/// rendering nothing. The used set is the set of keys the pages can *actually*
/// request, and nothing else:
///
/// * the string-literal argument of a `t!(…)` call,
/// * the `(anchor, label key)` / group tuples of the shell's `const NAV`, which
///   are iterated and so never appear in a `t!("…")` literal, and
/// * the variables those tables bind (`t!(title_key)`, `t!(key)`), resolved by
///   [`variable_key_resolution`].
///
/// An earlier version counted **every string literal** in a site source as a
/// use, on the theory that a literal matching no defined key is harmless. That
/// reasoning is exactly backwards: it made the check blind to any key that only
/// a non-`t!` literal happened to spell out, so a key no page can render passed
/// as "live". Class names, `id:` values, `href:` anchors and format strings are
/// not requests and are not counted.
fn unused_fluent_keys(root: &Path, sources: &[Source]) -> Result<String, Vec<String>> {
    let en = fluent_keys(&root.join(I18N_DIR).join(LOCALES[0]))
        .map_err(|e| vec![format!("unused-keys: {e}")])?;
    let zh = fluent_keys(&root.join(I18N_DIR).join(LOCALES[1]))
        .map_err(|e| vec![format!("unused-keys: {e}")])?;

    let used = requested_keys(sources);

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

/// The `const NAV:` table text: from its declaration to the first `];`.
///
/// `None` when the shell does not declare the table or the declaration is
/// unterminated — both are navigation_reachability's business to report.
fn nav_table(text: &str) -> Option<&str> {
    let start = text.find("const NAV:")?;
    let end = text[start..].find("];").map(|rel| start + rel)?;
    Some(&text[start..end])
}

/// The `[ … ]` initializer of a `const`/`let` array named `name`.
///
/// The name must start and end a token, so `steps` inside `title_keys` or
/// `steps_count` is not the array.
fn array_slice<'a>(text: &'a str, name: &str) -> Option<&'a str> {
    let bytes = text.as_bytes();
    let mut from = 0usize;
    while let Some(rel) = text[from..].find(name) {
        let at = from + rel;
        let after = at + name.len();
        let starts_token = !is_ident_byte(at.checked_sub(1).map(|i| bytes[i]));
        let ends_token = !is_ident_byte(bytes.get(after).copied());
        if starts_token && ends_token {
            let open = text[at..].find('[')? + at;
            let close = text[open..].find(']')? + open;
            return Some(&text[open + 1..close]);
        }
        from = after;
    }
    None
}

/// One `t!(…)` call site in a site source.
#[derive(Debug)]
struct CallSite {
    /// `path:line` of the macro, so a report names the exact site.
    at: String,
    /// The key, when the first argument is a string literal.
    key: Option<String>,
    /// The variable name, when it is not.
    variable: Option<String>,
    /// The `name:` of every named argument after the key, in source order.
    named: Vec<String>,
}

/// The key argument of a `t!` call: either a string literal or a variable.
enum KeyArgument {
    Literal(String),
    Variable(String),
}

/// Parse the first segment of a `t!` argument list as the key argument.
///
/// `None` for a shape that is neither (a `format!(…)` key, a concatenated
/// literal, a method call): such a site cannot be resolved statically and the
/// variable-key check reports it rather than guessing.
fn key_argument(segment: &str) -> Option<KeyArgument> {
    let trimmed = segment.trim();
    if let Some(rest) = trimmed.strip_prefix('"') {
        let end = rest.find('"')?;
        return Some(KeyArgument::Literal(rest[..end].to_string()));
    }
    let name: String = trimmed
        .chars()
        .take_while(|c| c.is_ascii_alphanumeric() || *c == '_')
        .collect();
    if name.is_empty() || name.len() != trimmed.len() {
        return None;
    }
    Some(KeyArgument::Variable(name))
}

/// Offset of the `name:` separator of a macro argument, i.e. the first `:`
/// outside nested brackets and string literals. `::` path separators do not
/// count, so `modules: crate::metrics::COUNT` parses as one named argument.
fn argument_separator(segment: &str) -> Option<usize> {
    let bytes = segment.as_bytes();
    let mut depth = 0usize;
    let mut at = 0usize;
    while at < bytes.len() {
        match bytes[at] {
            b'(' | b'[' | b'{' => depth += 1,
            b')' | b']' | b'}' => depth = depth.saturating_sub(1),
            b'"' => {
                at += 1;
                while at < bytes.len() && bytes[at] != b'"' {
                    if bytes[at] == b'\\' {
                        at += 1;
                    }
                    at += 1;
                }
            }
            b':' if depth == 0 && bytes.get(at + 1) != Some(&b':') => return Some(at),
            _ => {}
        }
        at += 1;
    }
    None
}

/// The `name` of a named argument segment, or `None` for a positional one.
fn named_argument(segment: &str) -> Option<String> {
    let colon = argument_separator(segment)?;
    let name = segment[..colon].trim();
    if name.is_empty() || !name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_') {
        return None;
    }
    Some(name.to_string())
}

/// A macro argument list split at its top-level commas.
fn split_arguments(body: &str) -> Vec<&str> {
    let bytes = body.as_bytes();
    let mut out = Vec::new();
    let mut depth = 0usize;
    let mut start = 0usize;
    let mut at = 0usize;
    while at < bytes.len() {
        match bytes[at] {
            b'(' | b'[' | b'{' => depth += 1,
            b')' | b']' | b'}' => depth = depth.saturating_sub(1),
            b'"' => {
                at += 1;
                while at < bytes.len() && bytes[at] != b'"' {
                    if bytes[at] == b'\\' {
                        at += 1;
                    }
                    at += 1;
                }
            }
            b',' if depth == 0 => {
                out.push(&body[start..at]);
                start = at + 1;
            }
            _ => {}
        }
        at += 1;
    }
    out.push(&body[start..]);
    out
}

/// Every `t!(…)` call in `source`, as `(offset of the `t!`, argument text)`.
///
/// `t!` must start a token: the `t!(` inside `assert!(…)`, `format!(…)` or a
/// comment is the tail of another name and is not a call site. Comments, plain
/// string literals and raw strings are skipped as units, so a `t!` mentioned in
/// prose does not register and their contents cannot desynchronize the scan.
fn t_calls(source: &str) -> Vec<(usize, &str)> {
    let bytes = source.as_bytes();
    let mut out = Vec::new();
    let mut at = 0usize;
    while at < bytes.len() {
        if bytes[at] == b'/' && bytes.get(at + 1) == Some(&b'/') {
            while at < bytes.len() && bytes[at] != b'\n' {
                at += 1;
            }
            continue;
        }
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
                if let Some(rel) = find_subslice(&bytes[probe + 1..], &terminator) {
                    at = probe + 1 + rel + terminator.len();
                    continue;
                }
            }
        }
        if bytes[at] == b'"' {
            at += 1;
            while at < bytes.len() && bytes[at] != b'"' {
                if bytes[at] == b'\\' {
                    at += 1;
                }
                at += 1;
            }
            at += 1;
            continue;
        }
        if bytes[at] == b't'
            && bytes.get(at + 1) == Some(&b'!')
            && bytes.get(at + 2) == Some(&b'(')
            && !is_ident_byte(at.checked_sub(1).map(|i| bytes[i]))
        {
            let body_start = at + 3;
            let mut depth = 1usize;
            let mut i = body_start;
            while i < bytes.len() && depth > 0 {
                match bytes[i] {
                    b'(' | b'[' | b'{' => depth += 1,
                    b')' | b']' | b'}' => depth -= 1,
                    b'"' => {
                        i += 1;
                        while i < bytes.len() && bytes[i] != b'"' {
                            if bytes[i] == b'\\' {
                                i += 1;
                            }
                            i += 1;
                        }
                    }
                    _ => {}
                }
                i += 1;
            }
            if depth == 0 {
                out.push((at, &source[body_start..i - 1]));
            }
            at = i;
            continue;
        }
        at += 1;
    }
    out
}

/// Every `t!(…)` call site in one source, key argument and named arguments.
fn call_sites(source: &Source) -> Vec<CallSite> {
    let mut out = Vec::new();
    for (at, body) in t_calls(&source.text) {
        let segments = split_arguments(body);
        let (key, variable) = match segments.first().and_then(|s| key_argument(s)) {
            Some(KeyArgument::Literal(k)) => (Some(k), None),
            Some(KeyArgument::Variable(v)) => (None, Some(v)),
            None => (None, None),
        };
        let named = segments
            .iter()
            .skip(1)
            .filter_map(|segment| named_argument(segment))
            .collect();
        out.push(CallSite {
            at: source.whence(at),
            key,
            variable,
            named,
        });
    }
    out
}

/// The table that binds a variable key to its locale keys.
#[derive(Debug, Clone, Copy)]
enum VariableKeyTable {
    /// `pages/quickstart.rs`'s `steps` array: `(number, title, desc)` triples.
    QuickstartTitle,
    QuickstartDesc,
    /// `layouts/mod.rs`'s `const NAV`: group labels and per-section labels.
    NavGroup,
    NavEntry,
}

/// Every `t!(variable)` site the audit can resolve, as (file, variable, table).
///
/// A variable key is invisible to a literal scan, so it is permitted only where
/// a table in the same file binds it, and only for these four pairs: the
/// quickstart `steps` array and the sidebar `NAV` table. Any other site must
/// pass a string literal — a key assembled at runtime cannot be checked
/// against the catalogs at all.
const VARIABLE_KEY_SITES: &[(&str, &str, VariableKeyTable)] = &[
    (
        "pages/quickstart.rs",
        "title_key",
        VariableKeyTable::QuickstartTitle,
    ),
    (
        "pages/quickstart.rs",
        "desc_key",
        VariableKeyTable::QuickstartDesc,
    ),
    ("layouts/mod.rs", "group_key", VariableKeyTable::NavGroup),
    ("layouts/mod.rs", "key", VariableKeyTable::NavEntry),
];

/// The table that binds `variable` in `source`, if the site is a known one.
fn variable_key_table_for(source: &Source, variable: &str) -> Option<VariableKeyTable> {
    VARIABLE_KEY_SITES
        .iter()
        .find(|(file, name, _)| source.path.ends_with(file) && *name == variable)
        .map(|(_, _, table)| *table)
}

/// The locale keys a variable-key site requests.
///
/// `Err` when the binding table itself cannot be read (missing, or a shape the
/// audit does not know): that is a red audit, not a silent skip, because a
/// changed table shape means the check is now blind.
fn resolve_variable_keys(table: VariableKeyTable, source: &Source) -> Result<Vec<String>, String> {
    match table {
        VariableKeyTable::QuickstartTitle | VariableKeyTable::QuickstartDesc => {
            let slice = array_slice(&source.text, "steps")
                .ok_or_else(|| "no `steps` array in the same file".to_string())?;
            let literals: Vec<String> = string_literals(slice)
                .into_iter()
                .map(|(_, value)| value)
                .collect();
            // The array holds `(step number, title key, desc key)` triples; a
            // length that is not a multiple of three means the shape changed
            // and any key pairing would be a guess.
            if !literals.len().is_multiple_of(3) {
                return Err(format!(
                    "the `steps` array holds {} string literals, not a multiple of 3",
                    literals.len()
                ));
            }
            let offset = match table {
                VariableKeyTable::QuickstartTitle => 1,
                _ => 2,
            };
            Ok(literals
                .into_iter()
                .skip(offset)
                .step_by(3)
                .collect::<Vec<_>>())
        }
        VariableKeyTable::NavGroup | VariableKeyTable::NavEntry => {
            let table_text = nav_table(&source.text)
                .ok_or_else(|| "no `const NAV:` table in the same file".to_string())?;
            let literals = string_literals(table_text);
            match table {
                VariableKeyTable::NavGroup => Ok(literals
                    .into_iter()
                    .map(|(_, value)| value)
                    .filter(|key| key.starts_with("nav-group-"))
                    .collect()),
                VariableKeyTable::NavEntry => {
                    let mut keys = Vec::new();
                    for (index, (_, first)) in literals.iter().enumerate() {
                        if first.starts_with("sec-")
                            && let Some((_, key)) = literals.get(index + 1)
                        {
                            keys.push(key.clone());
                        }
                    }
                    Ok(keys)
                }
                _ => unreachable!("the NAV variants are handled above"),
            }
        }
    }
}

/// Every key a page can actually request.
///
/// The three shapes that reach `t!`: a string-literal argument, a `const NAV`
/// tuple entry, and a variable bound by a table [`resolve_variable_keys`]
/// understands. Anything else — a class name, an `id`, an `href` — is not a
/// request and must not count as one.
fn requested_keys(sources: &[Source]) -> BTreeSet<String> {
    let mut used = BTreeSet::new();
    for source in sources {
        for site in call_sites(source) {
            if let Some(key) = site.key {
                used.insert(key);
            }
            if let Some(variable) = site.variable
                && let Some(table) = variable_key_table_for(source, &variable)
                && let Ok(keys) = resolve_variable_keys(table, source)
            {
                used.extend(keys);
            }
        }
        if let Some(table) = nav_table(&source.text) {
            used.extend(
                string_literals(table)
                    .into_iter()
                    .map(|(_, value)| value)
                    .filter(|value| !value.is_empty()),
            );
        }
    }
    used
}

/// **Variable-key resolution** — a `t!(ident)` call is invisible to every
/// literal scan, so the keys it requested were checked by nothing: a typo in
/// the quickstart `steps` array rendered the raw key name and every guard
/// stayed green. Each site is resolved against its binding table, and the
/// resolved keys must exist in both catalogs.
///
/// A site that is not one of the four known pairs fails loudly: the resolver
/// must be extended deliberately, not bypassed.
fn variable_key_resolution(root: &Path, sources: &[Source]) -> Result<String, Vec<String>> {
    let en = fluent_keys(&root.join(I18N_DIR).join(LOCALES[0]))
        .map_err(|e| vec![format!("var-keys: {e}")])?;
    let zh = fluent_keys(&root.join(I18N_DIR).join(LOCALES[1]))
        .map_err(|e| vec![format!("var-keys: {e}")])?;

    let mut errors: Vec<String> = Vec::new();
    let mut sites = 0usize;
    let mut keys = 0usize;
    for source in sources {
        for site in call_sites(source) {
            let Some(variable) = site.variable.as_deref() else {
                continue;
            };
            sites += 1;
            let Some(table) = variable_key_table_for(source, variable) else {
                errors.push(format!(
                    "var-keys: {} passes `{variable}` as the key; use a string literal, \
                     or register the binding table in `VARIABLE_KEY_SITES`",
                    site.at
                ));
                continue;
            };
            match resolve_variable_keys(table, source) {
                Err(why) => errors.push(format!(
                    "var-keys: {} passes `{variable}`, but its binding table cannot be read: {why}",
                    site.at
                )),
                Ok(resolved) if resolved.is_empty() => errors.push(format!(
                    "var-keys: {} passes `{variable}`, but the table resolves to no keys",
                    site.at
                )),
                Ok(resolved) => {
                    keys += resolved.len();
                    for key in &resolved {
                        for (locale, defined) in [("en.ftl", &en), ("zh-CN.ftl", &zh)] {
                            if !defined.contains(key) {
                                errors.push(format!(
                                    "var-keys: `{key}` (resolved for `t!({variable})` at {}) \
                                     is missing from {locale}",
                                    site.at
                                ));
                            }
                        }
                    }
                }
            }
        }
    }

    if errors.is_empty() {
        Ok(format!(
            "var-keys {sites} variable sites / {keys} keys resolved, all defined"
        ))
    } else {
        Err(errors)
    }
}

/// One Fluent message per key: the value of a `key = …` line plus its indented
/// continuation lines. A blank line or the next column-0 key ends the message,
/// which is what keeps a multi-line diagram message attached to its key.
fn fluent_messages(path: &Path) -> Result<BTreeMap<String, BTreeSet<String>>, String> {
    let text =
        std::fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    let mut out: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    let mut current: Option<(String, String)> = None;
    for raw in text.lines() {
        let line = raw.strip_suffix('\r').unwrap_or(raw);
        let continues = line.starts_with(' ') || line.starts_with('\t');
        if continues {
            if let Some((_, value)) = current.as_mut() {
                value.push(' ');
                value.push_str(line.trim());
            }
            continue;
        }
        if let Some((key, value)) = current.take() {
            out.insert(key, placeholders(&value));
        }
        if line.trim().is_empty() || line.trim_start().starts_with('#') {
            continue;
        }
        let Some(eq) = line.find('=') else {
            continue;
        };
        let key = line[..eq].trim_end().to_string();
        if key.is_empty()
            || !key
                .chars()
                .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
        {
            continue;
        }
        current = Some((key, line[eq + 1..].to_string()));
    }
    if let Some((key, value)) = current.take() {
        out.insert(key, placeholders(&value));
    }
    Ok(out)
}

/// The `$name` placeables a message value consumes.
fn placeholders(value: &str) -> BTreeSet<String> {
    let bytes = value.as_bytes();
    let mut out = BTreeSet::new();
    let mut at = 0usize;
    while at < bytes.len() {
        if bytes[at] != b'$' {
            at += 1;
            continue;
        }
        let mut end = at + 1;
        while end < bytes.len() && (bytes[end].is_ascii_alphanumeric() || bytes[end] == b'_') {
            end += 1;
        }
        if end > at + 1 && (bytes[at + 1].is_ascii_alphabetic() || bytes[at + 1] == b'_') {
            out.insert(value[at + 1..end].to_string());
        }
        at = end;
    }
    out
}

/// **Placeholder bindings** — every `$x` a message consumes must be supplied by
/// the call site, and every named argument must be consumed by the message, in
/// both locales.
///
/// A missing parameter renders the raw `{$x}` to the reader; an extra one is a
/// variable the page stopped using after a translation edit. Both directions
/// are silent at compile time because the pages are only ever rendered, never
/// type-checked against the catalogs.
///
/// A variable-key site is checked as a family: its arguments are the union of
/// what the bound keys consume (the quickstart step descriptions are one call
/// over five messages, only one of which interpolates `$tests`), while every
/// key's own placeables must still be supplied.
fn placeholder_bindings(root: &Path, sources: &[Source]) -> Result<String, Vec<String>> {
    let mut locales: Vec<(&str, BTreeMap<String, BTreeSet<String>>)> = Vec::new();
    for locale in LOCALES {
        let path = root.join(I18N_DIR).join(locale);
        let messages = fluent_messages(&path).map_err(|e| vec![format!("placeholders: {e}")])?;
        locales.push((locale, messages));
    }

    let mut errors: Vec<String> = Vec::new();
    let mut bound = 0usize;
    for source in sources {
        for site in call_sites(source) {
            let keys: Vec<String> = match (&site.key, site.variable.as_deref()) {
                (Some(key), _) => vec![key.clone()],
                (None, Some(variable)) => match variable_key_table_for(source, variable) {
                    Some(table) => resolve_variable_keys(table, source).unwrap_or_default(),
                    None => Vec::new(),
                },
                (None, None) => Vec::new(),
            };
            // A site this check cannot resolve is `variable_key_resolution`'s
            // business; reporting it here as well would only duplicate noise.
            if keys.is_empty() {
                continue;
            }
            bound += 1;
            for (locale, messages) in &locales {
                for key in &keys {
                    // A key missing from this catalog is the parity and
                    // var-keys checks' failure; there is no message to compare.
                    let Some(consumed) = messages.get(key) else {
                        continue;
                    };
                    for want in consumed {
                        if !site.named.iter().any(|given| given == want) {
                            errors.push(format!(
                                "placeholders: `{key}` in {locale} consumes `${want}`, but {} \
                                 does not pass it",
                                site.at
                            ));
                        }
                    }
                }
                for given in &site.named {
                    let consumed = keys
                        .iter()
                        .any(|key| messages.get(key).is_some_and(|set| set.contains(given)));
                    if !consumed {
                        errors.push(format!(
                            "placeholders: {} passes `{given}`, but no {locale} message of \
                             `{}` consumes it",
                            site.at,
                            keys.join("` / `")
                        ));
                    }
                }
            }
        }
    }

    if errors.is_empty() {
        Ok(format!(
            "placeholder bindings {bound} call sites match both catalogs"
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
