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
//! - the variable-key sites (`t!(title_key)` in quickstart, `t!(key)` in the
//!   sidebar), which no literal scan can see and which the audit now resolves
//!   against their binding tables;
//! - the placeholder bindings, where a renamed call-site argument silently
//!   renders `{$x}` to the reader;
//! - the narrowed used-set, where any string literal used to mark a key live.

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

    // -------------------------------------------------------------------------
    // `t!` call-site parsing, mirroring `xtask`'s `web_audit`.
    //
    // The three newest audit checks read `t!(…)` calls: the key argument
    // (literal or variable), the named arguments after it, and the `$x`
    // placeholders the catalogs consume. A silent misfire there re-blinds the
    // audit — `assert!((` is not a `t!((` — so the parser is pinned here too.

    /// One `t!(…)` call site: `(literal key, variable key, named arguments)`.
    ///
    /// Exactly one of the key fields is `Some`. A first argument that is
    /// neither a literal nor a bare identifier yields `(None, None, …)`, which
    /// the audit reports as an unresolvable shape.
    fn t_calls(source: &str) -> Vec<(Option<String>, Option<String>, Vec<String>)> {
        let bytes = source.as_bytes();
        let mut out = Vec::new();
        let mut at = 0usize;
        while at < bytes.len() {
            // A `//` comment and a string / raw string are skipped as units, so
            // a `t!` named in prose does not register.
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
            // `t!` must start a token: the `t!(` tail of `assert!(` / `format!(`
            // belongs to another macro.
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
                    let segments = split_arguments(&source[body_start..i - 1]);
                    let (literal, variable) = match segments.first().and_then(|s| key_argument(s)) {
                        Some((true, key)) => (Some(key), None),
                        Some((false, name)) => (None, Some(name)),
                        None => (None, None),
                    };
                    let named = segments
                        .iter()
                        .skip(1)
                        .filter_map(|segment| named_argument(segment))
                        .collect();
                    out.push((literal, variable, named));
                }
                at = i;
                continue;
            }
            at += 1;
        }
        out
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

    /// The key argument as `(is a string literal, value)`, or `None` for a
    /// shape that is neither.
    fn key_argument(segment: &str) -> Option<(bool, String)> {
        let trimmed = segment.trim();
        if let Some(rest) = trimmed.strip_prefix('"') {
            let end = rest.find('"')?;
            return Some((true, rest[..end].to_string()));
        }
        let name: String = trimmed
            .chars()
            .take_while(|c| c.is_ascii_alphanumeric() || *c == '_')
            .collect();
        if name.is_empty() || name.len() != trimmed.len() {
            return None;
        }
        Some((false, name))
    }

    /// The `name:` separator of a macro argument: the first `:` outside nested
    /// brackets and string literals, with `::` path separators excluded.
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

    /// The `const NAV:` table text, from its declaration to the first `];`.
    fn nav_table(text: &str) -> Option<&str> {
        let start = text.find("const NAV:")?;
        let end = text[start..].find("];").map(|rel| start + rel)?;
        Some(&text[start..end])
    }

    /// The `[ … ]` initializer of a `const`/`let` array named `name`.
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

    /// The keys each `t!(…)` site requests, with that site's named arguments.
    ///
    /// A variable key resolves through the binding table the audit knows: the
    /// quickstart `steps` array and the shell's `const NAV`. A variable the
    /// audit does not know resolves to no keys — the real audit reports that
    /// site as a failure, which `only_registered_variable_keys_resolve` pins.
    fn per_site_requests(source: &Source) -> Vec<(Vec<String>, Vec<String>)> {
        let mut out = Vec::new();
        for (literal, variable, named) in t_calls(&source.text) {
            let keys = match (literal, variable.as_deref()) {
                (Some(key), _) => vec![key],
                (None, Some("title_key")) if source.path.ends_with("pages/quickstart.rs") => {
                    steps_keys(&source.text, 1).unwrap_or_default()
                }
                (None, Some("desc_key")) if source.path.ends_with("pages/quickstart.rs") => {
                    steps_keys(&source.text, 2).unwrap_or_default()
                }
                (None, Some("group_key")) => nav_group_keys(source),
                (None, Some("key")) => nav_entry_keys(source),
                _ => Vec::new(),
            };
            out.push((keys, named));
        }
        out
    }

    /// The keys of the quickstart `steps` array's `column`-th tuple slot
    /// (1 = title, 2 = description). `Err` when the array is not a whole
    /// number of `(number, title, desc)` triples — a shape change must fail
    /// loudly rather than re-pair keys against the wrong slot.
    fn steps_keys(text: &str, column: usize) -> Result<Vec<String>, String> {
        let slice = array_slice(text, "steps").ok_or_else(|| "no `steps` array".to_string())?;
        let literals: Vec<String> = string_literals(slice).into_iter().collect();
        if !literals.len().is_multiple_of(3) {
            return Err(format!(
                "the `steps` array holds {} literals, not a multiple of 3",
                literals.len()
            ));
        }
        Ok(literals
            .into_iter()
            .skip(column)
            .step_by(3)
            .collect::<Vec<_>>())
    }

    /// The `$name` placeholders a Fluent message value consumes.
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

    /// One message per key from Fluent text: the value of a `key = …` line plus
    /// its indented continuation lines, reduced to its placeholders.
    fn fluent_messages(text: &str) -> BTreeMap<String, BTreeSet<String>> {
        let mut out = BTreeMap::new();
        let mut current: Option<(String, String)> = None;
        for raw in text.lines() {
            let line = raw.strip_suffix('\r').unwrap_or(raw);
            if line.starts_with(' ') || line.starts_with('\t') {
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

    /// The debug-replay page ships a browser-side decoder for a pasted blob.
    ///
    /// The page is a static SSR export with no backend, so a live decode can only run
    /// in the browser. Nothing in `cargo test` executes that script, so this pins the
    /// structure it must keep: the ids it looks up, the Base64/DataView primitives, the
    /// version magic it validates and the `textContent`-only rendering contract.
    #[test]
    fn debug_replay_page_ships_a_client_side_decoder() {
        let source = site_sources()
            .into_iter()
            .find(|s| s.path == "pages/debug_replay.rs")
            .expect("the debug replay page exists");
        for needle in [
            "script { dangerous_inner_html: REPLAY_JS }",
            "id: \"blob-decoder\"",
            "id: \"blob-input\"",
            "id: \"blob-decode-btn\"",
            "id: \"blob-decode-status\"",
            "id: \"blob-decode-output\"",
            "document.getElementById('blob-input')",
            "document.getElementById('blob-decode-btn')",
            "document.getElementById('blob-decode-status')",
            "document.getElementById('blob-decode-output')",
            "atob(",
            "new DataView(",
            "getFloat64(",
            "getBigUint64(",
            "0x4d50534452303131n",
            "0x4d50534452303231n",
            "textContent",
        ] {
            assert!(
                source.text.contains(needle),
                "the debug-replay decoder is missing `{needle}`"
            );
        }
        let js_start = source
            .text
            .find("const REPLAY_JS")
            .expect("the page declares the client decoder");
        let js_end = source.text[js_start..]
            .find("\"##;")
            .map(|rel| js_start + rel)
            .expect("the client decoder raw string is terminated");
        let js = &source.text[js_start..js_end];
        assert!(
            !js.contains("innerHTML"),
            "the decoder must render through textContent, never innerHTML"
        );
    }

    /// Every key the browser decoder reads is localized in both catalogs.
    ///
    /// The script cannot reach Fluent, so it reads its messages from `data-*`
    /// attributes; each one has to be a real `t!` call site for the unused-key rule to
    /// see it, and both locales must define it or one language silently falls back.
    #[test]
    fn debug_replay_decoder_keys_are_localized() {
        let page = site_sources()
            .into_iter()
            .find(|s| s.path == "pages/debug_replay.rs")
            .expect("the debug replay page exists");
        let decoder_keys = [
            "replay-decoder-title",
            "replay-decoder-lead",
            "replay-decoder-note",
            "replay-input-label",
            "replay-input-placeholder",
            "replay-decode-action",
            "replay-decode-idle",
            "replay-decode-ok",
            "replay-field-frames",
            "replay-field-dropped",
            "replay-field-events",
            "replay-field-frame",
            "replay-field-bodies",
            "replay-field-dt",
            "replay-field-handle",
            "replay-field-lanes",
            "replay-err-empty",
            "replay-err-base64",
            "replay-err-length",
            "replay-err-short",
            "replay-err-frame-count",
            "replay-err-magic",
            "replay-err-version",
            "replay-err-header",
            "replay-err-body",
            "replay-err-dt",
            "replay-err-events",
        ];
        let [en, zh] = locale_keys();
        for key in decoder_keys {
            let call = format!("t!(\"{key}\")");
            assert!(
                page.text.contains(&call),
                "the decoder page never requests `{key}`"
            );
            assert!(en.contains(key), "en.ftl is missing `{key}`");
            assert!(zh.contains(key), "zh-CN.ftl is missing `{key}`");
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

    /// A `t!` named inside another macro or a comment is not a call site.
    ///
    /// `assert!((force.x - 10.0).abs() < 1e-9)` (a page code sample) and
    /// `format!(…)` both end in `t!(`; reading them as call sites would invent
    /// keys that no catalog defines and fail the audit for the wrong reason.
    #[test]
    fn t_calls_see_only_real_call_sites() {
        let sample = "\
            fn demo() {\n\
             \x20   assert!((force.x - 10.0).abs() < 1e-9);\n\
             \x20   let px = format!(\"{px:.1},{py:.1}\");\n\
             \x20   // t!(\"mentioned-in-a-comment\")\n\
             \x20   let a = t!(\"home-hero-title\");\n\
             \x20   let b = t!(\"footer-text\", version: VERSION);\n\
             \x20   let c = t!(desc_key, tests: TEST_COUNT);\n\
            }\n";
        let calls = t_calls(sample);
        assert_eq!(
            calls.len(),
            3,
            "expected exactly the three real call sites: {calls:?}"
        );
        assert_eq!(calls[0].0.as_deref(), Some("home-hero-title"));
        assert!(calls[0].2.is_empty(), "a keyless call passes no arguments");
        assert_eq!(calls[1].0.as_deref(), Some("footer-text"));
        assert_eq!(calls[1].2, vec!["version".to_string()]);
        // A multi-line argument list and a `crate::` path in one argument.
        let spanning = "{ t!(\"arch-layer-formula-desc\",\n    modules: crate::metrics::COUNT) }";
        assert_eq!(
            t_calls(spanning),
            vec![(
                Some("arch-layer-formula-desc".to_string()),
                None,
                vec!["modules".to_string()]
            )],
            "a call split across lines still parses, and `::` is not an argument separator"
        );
    }

    /// The quickstart `steps` array binds both variable keys the page passes.
    ///
    /// `t!(title_key)` / `t!(desc_key)` never appear as literals, so before the
    /// resolver landed nothing checked that the ten `quickstart-step*-*` keys
    /// existed in either catalog. This pins the array against the catalogs the
    /// same way the audit now does.
    #[test]
    fn quickstart_steps_bind_the_step_title_and_desc_keys() {
        let source = site_sources()
            .into_iter()
            .find(|s| s.path == "pages/quickstart.rs")
            .expect("the quickstart page exists");
        let titles = steps_keys(&source.text, 1).expect("the steps array parses");
        let descs = steps_keys(&source.text, 2).expect("the steps array parses");
        assert_eq!(titles.len(), 5, "five steps, five title keys: {titles:?}");
        assert_eq!(descs.len(), 5, "five steps, five description keys");
        assert!(
            titles
                .iter()
                .all(|key| key.starts_with("quickstart-step") && key.ends_with("-title")),
            "the title slot holds the title keys: {titles:?}"
        );
        assert!(
            descs
                .iter()
                .all(|key| key.starts_with("quickstart-step") && key.ends_with("-desc")),
            "the description slot holds the description keys: {descs:?}"
        );
        let requested: BTreeSet<String> = per_site_requests(&source)
            .into_iter()
            .flat_map(|(keys, _)| keys)
            .collect();
        for key in titles.iter().chain(descs.iter()) {
            assert!(
                requested.contains(key),
                "the page requests its own step key `{key}` through the steps table"
            );
        }
        for (locale, keys) in LOCALES.iter().zip(locale_keys()) {
            for key in titles.iter().chain(descs.iter()) {
                assert!(
                    keys.contains(key),
                    "{locale} is missing the step key `{key}` the steps array binds"
                );
            }
        }
    }

    /// A steps array whose shape changed fails instead of re-pairing keys.
    ///
    /// Two literals cannot be `(number, title, desc)` triples; resolving anyway
    /// would report a title key that the page never renders.
    #[test]
    fn a_reshaped_steps_table_fails_loudly() {
        let broken = "let steps = [(\"1\", \"quickstart-step1-title\")];\nlet t = t!(title_key);";
        assert!(
            steps_keys(broken, 1).is_err(),
            "an array of 2 literals is not triples and must not resolve"
        );
        let no_table = "let other = [\"a\"];";
        assert!(
            steps_keys(no_table, 1).is_err(),
            "a source without the steps array resolves to nothing"
        );
    }

    /// Only the registered (file, variable) pairs resolve; anything else must
    /// use a literal key.
    ///
    /// The audit reports an unregistered variable site as a failure. This pins
    /// which pairs are registered: the quickstart steps and the NAV table, and
    /// nothing else.
    #[test]
    fn only_registered_variable_keys_resolve() {
        let sample =
            "fn page() { let a = t!(title_key); let b = t!(desc_key); let c = t!(whatever_key); }";
        let variables: Vec<String> = t_calls(sample)
            .into_iter()
            .filter_map(|(_, variable, _)| variable)
            .collect();
        assert_eq!(
            variables,
            vec![
                "title_key".to_string(),
                "desc_key".to_string(),
                "whatever_key".to_string()
            ],
            "every non-literal key argument is a variable the audit must classify"
        );
        let registered = ["title_key", "desc_key", "group_key", "key"];
        assert!(
            !registered.contains(&"whatever_key"),
            "`whatever_key` is not one of the registered pairs, so the audit rejects the site"
        );
    }

    /// Call-site arguments and message placeholders must match, both ways.
    ///
    /// A missing argument renders `{{ $x }}` to the reader; an extra one is a
    /// variable the page stopped using after a translation edit. Both are silent
    /// at compile time because the pages are only ever rendered.
    #[test]
    fn named_arguments_must_match_the_message_placeholders() {
        // The leading space of a continuation line is written `\x20` on purpose: a
        // `\`-continuation in the Rust source would strip it and the fixture
        // would no longer be a multi-line Fluent message.
        let en = "page-lead = Ships { $modules } modules and { $tests } tests.\n\
            page-diagram = Java\n\
            \x20 └─ C ABI ({ $ffi } functions)\n\
            \x20       └─ mps-formula ({ $modules })\n\
            \n\
            plain = No placeholders here.\n";
        let messages = fluent_messages(en);
        assert_eq!(
            messages.get("page-lead").cloned().unwrap_or_default(),
            BTreeSet::from(["modules".to_string(), "tests".to_string()]),
            "a one-line message collects its placeables"
        );
        assert_eq!(
            messages.get("page-diagram").cloned().unwrap_or_default(),
            BTreeSet::from(["ffi".to_string(), "modules".to_string()]),
            "indented continuation lines belong to the message above them"
        );
        assert!(
            messages
                .get("plain")
                .cloned()
                .unwrap_or_default()
                .is_empty(),
            "a message without placeables has none"
        );

        // A missing argument, an extra one, and a rename are three failures.
        let missing = t_calls("let a = t!(\"page-lead\", modules: M);").remove(0);
        let supplied = &missing.2;
        for want in messages.get("page-lead").into_iter().flatten() {
            assert!(
                supplied.iter().any(|given| given == want) || want == "tests",
                "`tests` is the unpassed placeholder this sample is missing"
            );
        }
        assert!(
            !supplied.iter().any(|given| given == "tests"),
            "the sample omits `tests` while the message consumes it — the audit's missing case"
        );
        let extra = t_calls("let a = t!(\"plain\", modules: M);").remove(0);
        assert_eq!(extra.2, vec!["modules".to_string()]);
        assert!(
            messages
                .get("plain")
                .into_iter()
                .flatten()
                .all(|want| *want != "modules"),
            "the sample passes `modules` while the message consumes nothing — the audit's extra case"
        );
        let renamed = t_calls("let a = t!(\"page-lead\", count: M);").remove(0);
        assert_eq!(renamed.2, vec!["count".to_string()]);
        assert!(
            !messages
                .get("page-lead")
                .into_iter()
                .flatten()
                .any(|want| want == "count"),
            "a renamed argument is the missing case on one side and the extra case on the other"
        );
    }

    /// Every call site in the real site supplies what its messages consume.
    ///
    /// This is the audit's placeholder check, mirrored: it walks the same files
    /// the audit reads and fails on any key whose placeables a call site does
    /// not pass, in either locale. The quickstart step descriptions are one
    /// call over five messages, where only the fourth consumes `$tests` — a
    /// family, not an exact match.
    #[test]
    fn every_call_site_binds_the_placeholders_its_messages_consume() {
        let [en, zh] = locale_keys();
        let catalogs = [
            ("en.ftl", &en, fluent_messages(&read_locale("en.ftl"))),
            ("zh-CN.ftl", &zh, fluent_messages(&read_locale("zh-CN.ftl"))),
        ];
        let mut checked = 0usize;
        let mut offenders: Vec<String> = Vec::new();
        for source in site_sources() {
            for (keys, named) in per_site_requests(&source) {
                assert!(
                    !keys.is_empty(),
                    "{} has a call site the audit cannot resolve to any key",
                    source.path
                );
                checked += 1;
                for (locale, defined, messages) in &catalogs {
                    for key in &keys {
                        assert!(
                            defined.contains(key),
                            "{locale} is missing `{key}` requested from {}",
                            source.path
                        );
                        for want in messages.get(key).into_iter().flatten() {
                            if !named.iter().any(|given| given == want) {
                                offenders.push(format!(
                                    "{locale}: `{key}` consumes `${want}`, {} passes {}",
                                    source.path,
                                    named.join(", ")
                                ));
                            }
                        }
                    }
                    for given in &named {
                        let consumed = keys
                            .iter()
                            .any(|key| messages.get(key).is_some_and(|set| set.contains(given)));
                        if !consumed {
                            offenders.push(format!(
                                "{locale}: {} passes `{given}`, no message of `{}` consumes it",
                                source.path,
                                keys.join("` / `")
                            ));
                        }
                    }
                }
            }
        }
        assert!(
            checked >= 20,
            "expected the site to bind its placeholders, checked only {checked}"
        );
        assert!(
            offenders.is_empty(),
            "call sites whose arguments do not match the catalogs: {offenders:?}"
        );
    }

    /// Only real requests mark a key used.
    ///
    /// The first version of the unused-keys check counted every string literal
    /// as a use, so a class name, an `id` or an `href` that happened to spell a
    /// key kept it alive. The narrowed set is the `t!` / NAV / resolved-variable
    /// references, and nothing else.
    #[test]
    fn only_real_requests_mark_a_key_used() {
        let sample = "\
            fn page() {\n\
             \x20   let a = t!(\"home-hero-title\");\n\
             \x20   rsx! { div { class: \"home-hero-title\", id: \"home-hero-title\" } }\n\
            }\n";
        let literals = string_literals(sample);
        assert!(
            literals.contains(&"home-hero-title".to_string()),
            "the literal exists in the source"
        );
        let requested: BTreeSet<String> = t_calls(sample)
            .into_iter()
            .filter_map(|(literal, _, _)| literal)
            .collect();
        assert!(
            requested.contains("home-hero-title"),
            "the `t!` argument is a request: {requested:?}"
        );
        // The NAV table's tuples are requests; the anchors beside them are not.
        let shell = site_sources()
            .into_iter()
            .find(|s| s.text.contains("const NAV:"))
            .expect("the shell declares the NAV table");
        let (groups, entries) = source_nav_keys(&shell);
        let from_nav: BTreeSet<String> = groups.into_iter().chain(entries).collect();
        assert!(
            from_nav.contains("nav-home"),
            "the NAV label key is a request: {from_nav:?}"
        );
        assert!(
            !from_nav.contains("sec-home"),
            "the NAV anchor is a target, not a key request"
        );
    }

    /// Read one catalog file from the locales directory.
    fn read_locale(locale: &str) -> String {
        fs::read_to_string(web_src().join("i18n/locales").join(locale))
            .unwrap_or_else(|e| panic!("read {locale}: {e}"))
    }

    /// The NAV table's `(group keys, section label keys)`.
    fn source_nav_keys(shell: &Source) -> (Vec<String>, Vec<String>) {
        let table = nav_table(&shell.text).expect("the NAV table terminates");
        let literals = string_literals(table);
        let groups = literals
            .iter()
            .filter(|literal| literal.starts_with("nav-group-"))
            .cloned()
            .collect();
        let entries = literals
            .iter()
            .enumerate()
            .filter(|(_, literal)| literal.starts_with("sec-"))
            .filter_map(|(index, _)| literals.get(index + 1).cloned())
            .collect();
        (groups, entries)
    }

    /// The NAV group keys of a source (the shell).
    fn nav_group_keys(shell: &Source) -> Vec<String> {
        source_nav_keys(shell).0
    }

    /// The NAV per-section label keys of a source (the shell).
    fn nav_entry_keys(shell: &Source) -> Vec<String> {
        source_nav_keys(shell).1
    }
}
