//! mps-web audit regression coverage. Kept in mps-test so source crates have no inline tests.
//!
//! `xtask web-audit` is the acceptance gate for the documentation site, but it is a
//! binary crate: nothing in `mps-test` can call it, so a guard that silently stops
//! matching (a rename, a changed table shape, a widened pattern) is invisible until a
//! human reads the report. These tests pin the invariants the audit depends on, from
//! the outside, using the same files the audit reads.
//!
//! The checks that matter and cannot be observed any other way:
//!
//! - the raw-string / comment hazards in `string_literals`, which made 35 live
//!   `replay-*` keys look unused until they were handled;
//! - the `const NAV` table, whose entries never appear as a `t!("…")` literal or an
//!   `href: "#…"` literal, so the two older checks cannot see them at all;
//! - the metric-card literals, which the site used to publish a hand-written
//!   "300+" for.

#[cfg(test)]
mod tests {
    use std::collections::{BTreeMap, BTreeSet};
    use std::fs;
    use std::path::{Path, PathBuf};

    const PAGES_DIR: &str = "pages";
    const LAYOUTS_DIR: &str = "layouts";
    const LOCALES: [&str; 2] = ["en.ftl", "zh-CN.ftl"];
    const HEADERS: [&str; 2] = [
        "mps-core/include/rigid_body.h",
        "mps-cosmos/include/cosmos.h",
    ];
    const FFM_LIB: &str = "mps-ffm/src/lib.rs";

    /// ABI prefixes that make a call-shaped identifier a claim about the C surface.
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

    fn web_src() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../mps-web/src")
    }

    fn crates_root() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .expect("crate root has a parent (crates/)")
            .to_path_buf()
    }

    fn collect_rs_files(dir: &Path, out: &mut Vec<PathBuf>) {
        let Ok(entries) = fs::read_dir(dir) else {
            return;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            if path.is_dir() {
                collect_rs_files(&path, out);
            } else if path.extension().is_some_and(|e| e == "rs") {
                out.push(path);
            }
        }
    }

    /// One site source: the pages plus the shell that wraps them.
    struct Source {
        path: String,
        text: String,
    }

    fn site_sources() -> Vec<Source> {
        let root = web_src();
        let mut files = Vec::new();
        for dir in [PAGES_DIR, LAYOUTS_DIR] {
            collect_rs_files(&root.join(dir), &mut files);
        }
        files.sort();
        files
            .into_iter()
            .map(|path| {
                let rel = path
                    .strip_prefix(&root)
                    .unwrap_or(&path)
                    .to_string_lossy()
                    .replace('\\', "/");
                Source {
                    path: rel,
                    text: fs::read_to_string(&path).expect("site source is readable"),
                }
            })
            .collect()
    }

    /// Every plain `"…"` literal, with raw strings and `//` comments skipped.
    ///
    /// This mirrors `xtask`'s `string_literals` because that is exactly where the
    /// audit went blind: `debug_replay.rs` documents a raw string inside a comment
    /// (`// r##"..."##: the string contains fill="#..."`), and reading it as a real
    /// raw-string opener shifted the quote pairing for the rest of the file, so 35
    /// keys that `t!("replay-…")` really requests were reported unused.
    fn string_literals(source: &str) -> Vec<String> {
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
                    let body = probe + 1;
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
            out.push(value);
            at = end + 1;
        }
        out
    }

    fn find_subslice(haystack: &[u8], needle: &[u8]) -> Option<usize> {
        if needle.is_empty() || needle.len() > haystack.len() {
            return None;
        }
        haystack
            .windows(needle.len())
            .position(|window| window == needle)
    }

    fn is_ident_byte(byte: Option<u8>) -> bool {
        matches!(byte, Some(b) if b.is_ascii_alphanumeric() || b == b'_')
    }

    /// The string literal that must follow `needle`, if it is a plain literal.
    fn literal_after(source: &str, from: usize) -> Option<String> {
        let rest = source.get(from..)?;
        let literal = rest.trim_start().strip_prefix('"')?;
        let end = literal.find('"')?;
        Some(literal[..end].to_string())
    }

    fn fluent_keys(path: &Path) -> BTreeSet<String> {
        let text =
            fs::read_to_string(path).unwrap_or_else(|e| panic!("read {}: {e}", path.display()));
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
            if !key.is_empty()
                && key
                    .chars()
                    .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
            {
                keys.insert(key.to_string());
            }
        }
        keys
    }

    fn locale_keys() -> [BTreeSet<String>; 2] {
        let root = web_src().join("i18n/locales");
        [
            fluent_keys(&root.join(LOCALES[0])),
            fluent_keys(&root.join(LOCALES[1])),
        ]
    }

    /// Every `id: "…"` defined anywhere in the site.
    fn defined_ids(sources: &[Source]) -> BTreeMap<String, Vec<String>> {
        let mut owners: BTreeMap<String, Vec<String>> = BTreeMap::new();
        for source in sources {
            let mut from = 0usize;
            while let Some(rel) = source.text[from..].find("id:") {
                let at = from + rel;
                from = at + 3;
                let Some(anchor) = literal_after(&source.text, at + 3) else {
                    continue;
                };
                let line = source.text[..at].matches('\n').count() + 1;
                owners
                    .entry(anchor)
                    .or_default()
                    .push(format!("{}:{}", source.path, line));
            }
        }
        owners
    }

    /// Every identifier that appears immediately before a `(`.
    fn identifiers_before_paren(source: &str) -> BTreeSet<String> {
        let mut out = BTreeSet::new();
        let bytes = source.as_bytes();
        for (i, byte) in bytes.iter().enumerate() {
            if *byte != b'(' {
                continue;
            }
            let mut start = i;
            while start > 0
                && (bytes[start - 1].is_ascii_alphanumeric() || bytes[start - 1] == b'_')
            {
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

    /// A raw string written inside a comment must not open one.
    ///
    /// This is the exact hazard that hid 35 live keys. `debug_replay.rs` explains
    /// its own raw-string choice in a comment, and that comment contains the
    /// literal text `r##"..."##`. Reading it as code desynchronizes every quote
    /// after it, so the test pins both directions: the comment is skipped, and a
    /// real raw string is still consumed whole.
    #[test]
    fn comment_mentions_of_raw_strings_do_not_open_one() {
        let sample = "\
            // r##\"...\"##: the string contains fill=\"#...\", and \"# would terminate r#\"...\"#.\n\
            let a = t!(\"replay-tag\");\n\
            let b = r#\"<svg xmlns=\"x\">\"#;\n\
            let c = t!(\"replay-title\");\n";
        let literals = string_literals(sample);
        assert!(
            literals.contains(&"replay-tag".to_string()),
            "a literal after a comment that mentions a raw string must still parse: {literals:?}"
        );
        assert!(
            literals.contains(&"replay-title".to_string()),
            "a literal after a real raw string must still parse: {literals:?}"
        );
        assert!(
            !literals.iter().any(|l| l.contains("<svg")),
            "the body of a raw string is not a set of literals: {literals:?}"
        );
    }

    /// An `r` that merely ends an identifier is not a raw-string prefix.
    #[test]
    fn identifier_tail_r_is_not_a_raw_string_prefix() {
        // `Err` ends in `r`, and `Err("…")` would otherwise open an `r"` raw
        // string that never closes, discarding the rest of the file.
        let sample = "return Err(\"truncated frame header\");\nlet k = t!(\"after-err\");\n";
        let literals = string_literals(sample);
        assert!(
            literals.contains(&"after-err".to_string()),
            "a literal after `Err(\"…\")` must still parse: {literals:?}"
        );
    }

    /// Every `replay-*` key the debug-replay page requests is live.
    ///
    /// The audit reported all 35 as unused while the page really did call
    /// `t!("replay-…")`; this pins the page against the locale catalogs directly.
    #[test]
    fn debug_replay_keys_are_defined_and_requested() {
        let source = site_sources()
            .into_iter()
            .find(|s| s.path == "pages/debug_replay.rs")
            .expect("the debug replay page exists");
        let requested: BTreeSet<String> = string_literals(&source.text)
            .into_iter()
            .filter(|l| l.starts_with("replay-"))
            .collect();
        assert!(
            requested.len() >= 30,
            "expected the debug-replay page to request its own keys, found {}",
            requested.len()
        );
        for (locale, keys) in LOCALES.iter().zip(locale_keys()) {
            let missing: Vec<&String> = requested.iter().filter(|k| !keys.contains(*k)).collect();
            assert!(
                missing.is_empty(),
                "{locale} is missing debug-replay keys the page requests: {missing:?}"
            );
        }
    }

    /// The sidebar `NAV` table reaches every section and every label exists.
    ///
    /// `NAV` is a `const` of string tuples iterated by `Sidebar`, so neither half of
    /// an entry ever appears as a `t!("…")` or `href: "#…"` literal. A stale anchor
    /// hides a page; a stale key renders the raw key name in the sidebar.
    #[test]
    fn sidebar_nav_reaches_every_section() {
        let sources = site_sources();
        let layout = sources
            .iter()
            .find(|s| s.text.contains("const NAV:"))
            .expect("the shell declares the NAV table");
        let start = layout.text.find("const NAV:").unwrap_or(0);
        let end = layout.text[start..]
            .find("];")
            .map(|rel| start + rel)
            .unwrap_or(layout.text.len());
        let table = &layout.text[start..end];

        let literals = string_literals(table);
        let mut groups: Vec<String> = Vec::new();
        let mut entries: Vec<(String, String)> = Vec::new();
        for (index, literal) in literals.iter().enumerate() {
            if literal.starts_with("nav-group-") {
                groups.push(literal.clone());
                continue;
            }
            if !literal.starts_with("sec-") {
                continue;
            }
            let key = literals
                .get(index + 1)
                .expect("a `sec-` anchor is followed by its label key");
            entries.push((literal.clone(), key.clone()));
        }

        assert!(
            entries.len() >= 25,
            "the NAV table shape changed: parsed only {} entries",
            entries.len()
        );
        assert!(!groups.is_empty(), "the NAV table declares group labels");

        let defined = defined_ids(&sources);
        let locales = locale_keys();
        for (anchor, key) in &entries {
            assert!(
                defined.contains_key(anchor),
                "sidebar links `#{anchor}` but no page defines `id: \"{anchor}\"`"
            );
            for (locale, keys) in LOCALES.iter().zip(&locales) {
                assert!(
                    keys.contains(key),
                    "{locale} is missing sidebar label `{key}` for `#{anchor}`"
                );
            }
        }
        for group in &groups {
            for (locale, keys) in LOCALES.iter().zip(&locales) {
                assert!(
                    keys.contains(group),
                    "{locale} is missing group label `{group}`"
                );
            }
        }

        // A page the navigation forgot is invisible to a reader who never scrolls.
        let reachable: BTreeSet<&String> = entries.iter().map(|(anchor, _)| anchor).collect();
        let orphans: Vec<&String> = defined
            .keys()
            .filter(|id| id.starts_with("sec-") && !reachable.contains(id))
            .collect();
        assert!(
            orphans.is_empty(),
            "sections exist but the sidebar never links them: {orphans:?}"
        );
    }

    /// No two elements share an `id`.
    ///
    /// The site is one SSR document, so a duplicate makes `getElementById` and the
    /// `#anchor` scroll resolve to whichever node the browser keeps; the scroll spy
    /// then highlights a different element than the reader jumped to.
    #[test]
    fn no_duplicate_ids_in_the_document() {
        let owners = defined_ids(&site_sources());
        assert!(
            owners.len() >= 40,
            "expected the site to define its section ids, found {}",
            owners.len()
        );
        let duplicates: Vec<String> = owners
            .iter()
            .filter(|(_, sites)| sites.len() > 1)
            .map(|(id, sites)| format!("{id} at {}", sites.join(", ")))
            .collect();
        assert!(duplicates.is_empty(), "duplicate ids: {duplicates:?}");
    }

    /// Every `href: "#…"` literal resolves to a defined id.
    #[test]
    fn every_static_anchor_resolves() {
        let sources = site_sources();
        let defined = defined_ids(&sources);
        let mut dangling: Vec<String> = Vec::new();
        for source in &sources {
            let mut from = 0usize;
            while let Some(rel) = source.text[from..].find("href:") {
                let at = from + rel;
                from = at + "href:".len();
                let Some(anchor) = literal_after(&source.text, at + "href:".len()) else {
                    continue;
                };
                let Some(bare) = anchor.strip_prefix('#') else {
                    continue;
                };
                // `href: "#{anchor}"` is the NAV loop's interpolation.
                if bare.contains('{') {
                    continue;
                }
                if !defined.contains_key(bare) {
                    dangling.push(format!("{} -> #{bare}", source.path));
                }
            }
        }
        assert!(dangling.is_empty(), "dangling anchors: {dangling:?}");
    }

    /// Every metric card renders a generated constant, never a literal.
    ///
    /// The home page published a hand-written "300+" for the formula function count
    /// while the crate held a different number; the same drift is what kept stale
    /// totals in the markdown docs for months.
    #[test]
    fn metric_cards_render_generated_constants() {
        let mut checked = 0usize;
        let mut offenders: Vec<String> = Vec::new();
        for source in site_sources() {
            let mut from = 0usize;
            while let Some(rel) = source.text[from..].find("class:") {
                let at = from + rel;
                from = at + "class:".len();
                let Some(tag) = literal_after(&source.text, at + "class:".len()) else {
                    continue;
                };
                if tag != "num" && tag != "stat-num" {
                    continue;
                }
                checked += 1;
                let rest = &source.text[at..];
                let Some(comma) = rest.find(',') else {
                    continue;
                };
                if let Some(literal) = literal_after(&rest[comma + 1..], 0)
                    && literal.chars().any(|c| c.is_ascii_digit())
                {
                    offenders.push(format!("{} renders '{literal}'", source.path));
                }
            }
        }
        assert!(
            checked >= 8,
            "expected the metric cards to be found, checked only {checked}"
        );
        assert!(
            offenders.is_empty(),
            "metric cards render hardcoded numbers instead of metrics::*: {offenders:?}"
        );
    }

    /// `metrics.rs` exposes a constant for every figure the metric cards show.
    ///
    /// `FORMULA_FN_COUNT` was added for exactly this: the home page had no constant
    /// to render, so it invented one.
    #[test]
    fn generated_metrics_cover_the_published_figures() {
        let metrics = fs::read_to_string(web_src().join("metrics.rs"))
            .expect("metrics.rs is generated and readable");
        for constant in [
            "TEST_COUNT",
            "JNI_METHOD_COUNT",
            "CORE_FFI_COUNT",
            "FORMULA_MODULE_COUNT",
            "FORMULA_FN_COUNT",
            "CELESTIAL_COUNT",
        ] {
            assert!(
                metrics.contains(&format!("pub const {constant}:")),
                "metrics.rs does not define {constant}; re-run `cargo run -p xtask -- dump-metrics`"
            );
        }
    }

    /// Every ABI-looking call in a page example exists in a header or the probe.
    ///
    /// The pages documented `rigid_body_create_dynamic` (never existed) and the
    /// private `PhysicsWorld::batch_add_colliders` instead of the C entry point. A
    /// reader copy-pasting either got a compile error, and nothing compiled the
    /// examples because the pages are only rendered, never built against a header.
    #[test]
    fn every_abi_symbol_in_a_page_example_exists() {
        let root = crates_root();
        let mut exported = BTreeSet::new();
        for header in HEADERS {
            let text = fs::read_to_string(root.join(header))
                .unwrap_or_else(|e| panic!("read {header}: {e}"));
            exported.extend(identifiers_before_paren(&text));
        }
        let ffm = fs::read_to_string(root.join(FFM_LIB))
            .unwrap_or_else(|e| panic!("read {FFM_LIB}: {e}"));
        exported.extend(identifiers_before_paren(&ffm));

        let mut missing: Vec<String> = Vec::new();
        let mut claims = 0usize;
        for source in site_sources() {
            for name in identifiers_before_paren(&source.text) {
                if !ABI_PREFIXES.iter().any(|p| name.starts_with(p)) {
                    continue;
                }
                claims += 1;
                if !exported.contains(&name) {
                    missing.push(format!("{} documents `{name}`", source.path));
                }
            }
        }
        assert!(
            claims >= 20,
            "expected page examples to name ABI symbols, found {claims}"
        );
        assert!(
            missing.is_empty(),
            "pages document symbols nothing exports: {missing:?}"
        );
    }

    /// No Fluent key is defined that no page can request.
    ///
    /// Parity cannot see this: a key present in both locales passes while rendering
    /// nothing. The audit removed 46 such keys; this pins the result so a new one
    /// cannot be added back unnoticed.
    #[test]
    fn no_unused_fluent_keys() {
        let mut used: BTreeSet<String> = BTreeSet::new();
        for source in site_sources() {
            used.extend(string_literals(&source.text));
        }
        let locales = locale_keys();
        for (locale, keys) in LOCALES.iter().zip(&locales) {
            assert!(!keys.is_empty(), "{locale} defines no keys");
            let unused: Vec<&String> = keys.iter().filter(|k| !used.contains(*k)).collect();
            assert!(
                unused.is_empty(),
                "{locale} defines keys no page can request: {unused:?}"
            );
        }
    }

    /// The two locales stay symmetric.
    #[test]
    fn locales_stay_symmetric() {
        let [en, zh] = locale_keys();
        let missing_zh: Vec<&String> = en.difference(&zh).collect();
        let missing_en: Vec<&String> = zh.difference(&en).collect();
        assert!(missing_zh.is_empty(), "zh-CN is missing: {missing_zh:?}");
        assert!(missing_en.is_empty(), "en is missing: {missing_en:?}");
    }
}
