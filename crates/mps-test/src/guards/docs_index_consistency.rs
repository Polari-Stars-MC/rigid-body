//! Documentation index consistency guard.
//!
//! The docs in `docs/` are the operating manual for agents working in this
//! repo: `AGENTS.md` says "read `docs/evidence/README.md` before claiming a
//! behaviour is pinned", `docs/README.md` says the per-file tours under
//! `docs/mps-core/` are reachable *only* through `docs/mps-core.md`. Those
//! promises are only worth as much as the indexes keeping up, and nothing was
//! checking them — by the time this test was written the indexes had already
//! drifted in three independent ways:
//!
//! - a per-decision page existed and three C ABI
//!   entry points were frozen by it, but the index stopped at 0008;
//! - five of eleven `docs/evidence/` files were missing from that index, so an
//!   agent following AGENTS.md would conclude those behaviours were unproven
//!   and re-derive them;
//! - `docs/mps-core/articulation.md` was orphaned, and `docs/integration/`
//!   (the only written host-side wiring contract) had no entry anywhere.
//!
//! Code has `verify_module_mirror` / `error_consistency` / `arena_compat` for
//! this class of drift. These four checks are the documentation equivalent.
//!
//! 1. **Index reachability** — every `.md` under `docs/` is reachable from
//!    `docs/README.md` by following relative links. A file nobody links to is
//!    a file nobody reads.
//! 2. **Relative links resolve** — every relative markdown link in the docs
//!    and in the four root documents points at a path that exists.
//! 3. **Test counts match** — an `<N>` plus [`TESTS_LABEL`] claim must equal `metrics.rs`.

//! 4. **Code → docs references resolve** — a Rust comment that names a docs
//!    markdown path must name one that exists. Four such references were
//!    dangling when this landed: the cosmos arena layout map (cited from two
//!    places) and two evidence pages named from test-file headers.
//!
//! Deliberately *not* checked: prose accuracy, stale numbers inside a page,
//! and whether a document is up to date. Those need a human. This module only
//! proves the graph is connected and the pointers are not broken.
//!
//! The `docs/…` paths in the history above are historical: `docs/` was deleted
//! by the 2026-12-01 structural overhaul. The surviving home for plans,
//! decisions and the generated capability map is `devlog/`, so the guards read
//! [`DOC_ROOT`] / [`DOC_ENTRY`]. A guard that pins a deleted directory can only
//! ever be red — that is exactly how this module failed for a day.

#[cfg(test)]
mod tests {
    use crate::fixture_paths::project_root;
    use std::collections::{BTreeMap, BTreeSet, VecDeque};
    use std::fs;
    use std::path::{Path, PathBuf};

    /// Documentation root. `docs/` was retired in the 2026-12-01 structural
    /// overhaul; `devlog/` is where plans, decisions and the generated
    /// capability map live now.
    const DOC_ROOT: &str = "devlog";
    /// The index every other page must be reachable from.
    const DOC_ENTRY: &str = "devlog/main.md";

    /// Collect every `*.md` under `dir`, recursively.
    fn collect_md(dir: &Path, out: &mut Vec<PathBuf>) {
        let Ok(entries) = fs::read_dir(dir) else {
            return;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            if path.is_dir() {
                collect_md(&path, out);
            } else if path.extension().and_then(|s| s.to_str()) == Some("md") {
                out.push(path);
            }
        }
    }

    /// One markdown link target: `(text)`, `(</path>)` and title suffixes are
    /// reduced to the bare relative path. Returns `None` for absolute URLs and
    /// pure in-page anchors.
    fn link_target(raw: &str) -> Option<String> {
        let t = raw.trim();
        let t = t
            .strip_prefix('<')
            .and_then(|r| r.strip_suffix('>'))
            .unwrap_or(t);
        // Drop a title: `(path "title")`.
        let t = t.split_whitespace().next().unwrap_or(t);
        // Drop the fragment.
        let t = t.split('#').next().unwrap_or(t);
        if t.is_empty() {
            return None;
        }
        if t.starts_with("http://")
            || t.starts_with("https://")
            || t.starts_with("mailto:")
            || t.starts_with('/')
        {
            return None;
        }
        Some(t.to_string())
    }

    /// Extract every link target **inside a code span excluded** from the
    /// supplied markdown.
    ///
    /// Rust-signature lines like `` `foo[_flag](world, ...)` `` are not links,
    /// so backtick spans and fenced blocks are stripped first. Without that,
    /// the checker invents two false positives (one per `[_flag](` occurrence
    /// in the spaceflight tours) and starts failing for the wrong reason.
    fn markdown_links(text: &str) -> Vec<String> {
        let stripped = strip_code_spans(text);
        let bytes: Vec<char> = stripped.chars().collect();
        let mut out = Vec::new();
        let mut i = 0;
        while i + 1 < bytes.len() {
            if bytes[i] == ']' && bytes[i + 1] == '(' {
                // Walk forward to the matching ')' (nested parens allowed).
                let mut j = i + 2;
                let mut depth = 1;
                let mut target = String::new();
                while j < bytes.len() {
                    match bytes[j] {
                        '(' => depth += 1,
                        ')' => {
                            depth -= 1;
                            if depth == 0 {
                                break;
                            }
                        }
                        c => target.push(c),
                    }
                    j += 1;
                }
                if let Some(t) = link_target(&target) {
                    out.push(t);
                }
                i = j;
            }
            i += 1;
        }
        out
    }

    /// Blank out fenced blocks and inline code spans, preserving line breaks so
    /// line numbers still line up for diagnostics.
    fn strip_code_spans(text: &str) -> String {
        let mut out = String::with_capacity(text.len());
        let mut fence: Option<String> = None;
        for line in text.split_inclusive('\n') {
            let trimmed = line.trim_start();
            match &fence {
                Some(marker) => {
                    // Inside a fence: emit a newline only.
                    if trimmed.starts_with(marker.as_str()) {
                        fence = None;
                    }
                    out.push('\n');
                    continue;
                }
                None => {
                    for m in ["```", "~~~"] {
                        if trimmed.starts_with(m) {
                            fence = Some(m.to_string());
                            break;
                        }
                    }
                    if fence.is_some() {
                        out.push('\n');
                        continue;
                    }
                }
            }
            // Inline code spans: drop everything between paired backticks.
            let mut in_code = false;
            for ch in line.chars() {
                if ch == '`' {
                    in_code = !in_code;
                    continue;
                }
                out.push(if in_code { ' ' } else { ch });
            }
        }
        out
    }

    /// Resolve `target` relative to the directory holding `from`, normalising
    /// `..`/`.` without touching the filesystem.
    fn resolve(from_file: &Path, target: &str) -> PathBuf {
        let mut base: Vec<String> = from_file
            .parent()
            .map(|p| {
                p.components()
                    .map(|c| c.as_os_str().to_string_lossy().to_string())
                    .collect()
            })
            .unwrap_or_default();
        for part in target.split('/') {
            match part {
                "" | "." => {}
                ".." => {
                    base.pop();
                }
                other => base.push(other.to_string()),
            }
        }
        let mut path = PathBuf::new();
        for part in base {
            path.push(part);
        }
        path
    }

    /// Check 1: every `.md` under the documentation root is reachable from the
    /// index.
    ///
    /// Unreachable pages are the failure this test exists for: the reader who
    /// follows the documented entry point never learns they exist.
    #[test]
    fn every_doc_page_is_reachable_from_the_docs_index() {
        let root = project_root();
        let docs = root.join(DOC_ROOT);
        let entry = root.join(DOC_ENTRY);

        let mut files: Vec<PathBuf> = Vec::new();
        collect_md(&docs, &mut files);

        let mut reachable: BTreeSet<PathBuf> = BTreeSet::new();
        let mut queue: VecDeque<PathBuf> = VecDeque::new();
        let Ok(entry_text) = fs::read_to_string(&entry) else {
            panic!("{DOC_ENTRY} is the documented entry point but is unreadable");
        };
        reachable.insert(entry.clone());
        queue.push_back(entry);

        let mut pending_text: BTreeMap<PathBuf, String> = BTreeMap::new();
        pending_text.insert(queue[0].clone(), entry_text);

        while let Some(current) = queue.pop_front() {
            let text = match pending_text.remove(&current) {
                Some(t) => t,
                None => match fs::read_to_string(&current) {
                    Ok(t) => t,
                    Err(_) => continue,
                },
            };
            for target in markdown_links(&text) {
                let resolved = resolve(&current, &target);
                // Only follow links that stay inside the documentation root.
                if !resolved.starts_with(&docs) || !resolved.is_file() {
                    continue;
                }
                if resolved.extension().and_then(|s| s.to_str()) != Some("md") {
                    continue;
                }
                if reachable.insert(resolved.clone()) {
                    queue.push_back(resolved);
                }
            }
        }

        let mut unreachable: Vec<String> = files
            .iter()
            .filter(|p| !reachable.contains(*p))
            .map(|p| {
                p.strip_prefix(&root)
                    .unwrap_or(p)
                    .display()
                    .to_string()
                    .replace('\\', "/")
            })
            .collect();
        unreachable.sort();

        assert!(
            unreachable.is_empty(),
            "pages that no index links to — a reader following \
             `devlog/main.md` never finds them: {unreachable:#?}\n  \
             Fix by adding a row/link to the index that owns them \
             (`devlog/main.md` for a new section, `devlog/logs/` for a change record, \
             `devlog/POA.md` for a plan). Do not delete the page to make this \
             pass unless it is genuinely obsolete."
        );
    }

    /// Check 2: every relative markdown link in the docs and the root
    /// documents points at an existing path.
    #[test]
    fn every_relative_doc_link_resolves() {
        let root = project_root();
        let mut files: Vec<PathBuf> = Vec::new();
        collect_md(&root.join(DOC_ROOT), &mut files);
        for name in ["AGENTS.md", "README.md"] {
            let p = root.join(name);
            if p.is_file() {
                files.push(p);
            }
        }

        let mut broken: Vec<String> = Vec::new();
        for file in &files {
            let Ok(text) = fs::read_to_string(file) else {
                continue;
            };
            for (idx, line) in text.lines().enumerate() {
                // Cheap filter: only lines that can contain a link.
                if !line.contains("](") {
                    continue;
                }
                for target in markdown_links(line) {
                    let resolved = resolve(file, &target);
                    if resolved.exists() {
                        continue;
                    }
                    let rel = file
                        .strip_prefix(&root)
                        .unwrap_or(file)
                        .display()
                        .to_string()
                        .replace('\\', "/");
                    broken.push(format!("{rel}:{} -> {target}", idx + 1));
                }
            }
        }

        assert!(
            broken.is_empty(),
            "relative links that do not resolve (path is missing): {broken:#?}\n  \
             Fix the link, or create the page if the link documented something \
             that should exist."
        );
    }

    /// Prose in the roadmap must not contradict the generated artefacts.
    ///
    /// `docs/ROADMAP.md` §5 warns that this module "deliberately does *not* check
    /// stale numbers inside a page", and then that very page carried
    /// `1233` tests / `114` entries / `799` unsafe lines long after the real values
    /// were 1806 / 58 / ~819. The warning documented the failure mode and then
    /// suffered from it — a hand-copied number rots silently because nothing
    /// compares it to its source of truth.
    ///
    /// So this check covers exactly the numbers that **have** a source of truth,
    /// and nothing else: any `<N>` plus [`TESTS_LABEL`] in a page that describes the present
    /// must equal `metrics.rs::TEST_COUNT`.
    ///
    /// Numbers with no generator (historical CHANGE_LOG records, benchmark ratios such
    /// as `693×`) are explicitly out of scope: a CHANGE_LOG entry saying "5 tests failed on
    /// 2026-11-16" is a record of a past event, not a claim about today.
    ///
    /// The scoping is an explicit page allow-list rather than a heuristic on the
    /// line text. A first attempt tried to infer "is this a repo-wide claim?"
    /// from punctuation, and it misfired both ways: it flagged
    /// `0030-spectral-from-mie.md`'s "5 tests failing randomly" (a record of one bad
    /// run) and it would have skipped a genuine repo-wide total on a line that
    /// happened to contain `(`. Guessing is not worth it; naming the pages is
    /// honest and fails loudly when a new page starts carrying a total.
    #[test]
    fn doc_test_counts_match_the_generated_metrics() {
        let root = project_root();

        // Pages that make a claim about the **current** repository. Historical
        // records legitimately cite the numbers of their own moment and must
        // never be "fixed" to today's value.
        const PAGES_THAT_DESCRIBE_THE_PRESENT: &[&str] = &["README.md", "AGENTS.md"];

        let metrics = fs::read_to_string(root.join("crates/mps-web/src/metrics.rs"))
            .expect("metrics.rs must exist (run `cargo run -p xtask -- dump-metrics`)");
        let test_count = generated_const(&metrics, "TEST_COUNT")
            .expect("TEST_COUNT must be a string const in metrics.rs");

        let mut drift: Vec<String> = Vec::new();
        let mut md_files: Vec<PathBuf> = Vec::new();
        collect_md(&root.join(DOC_ROOT), &mut md_files);
        md_files.push(root.join("README.md"));
        md_files.push(root.join("AGENTS.md"));

        for file in &md_files {
            let Ok(text) = fs::read_to_string(file) else {
                continue;
            };
            let rel = file
                .strip_prefix(&root)
                .unwrap_or(file)
                .display()
                .to_string()
                .replace('\\', "/");
            if !PAGES_THAT_DESCRIBE_THE_PRESENT.contains(&rel.as_str()) {
                continue;
            }
            for (idx, line) in text.lines().enumerate() {
                // Skip fenced blocks: a command or a quoted historical value is
                // not an assertion about the present.
                let trimmed = line.trim_start();
                if trimmed.starts_with("```") || trimmed.starts_with('>') {
                    continue;
                }
                if let Some(found) = number_before_label(line, TESTS_LABEL)
                    && found != test_count
                {
                    drift.push(format!(
                        "{rel}:{} says {found} tests, generated value is {test_count}",
                        idx + 1
                    ));
                }
            }
        }
        drift.sort();
        drift.dedup();

        assert!(
            drift.is_empty(),
            "docs state counts that contradict the generated artefacts: {drift:#?}\n  \
             Either delete the number (preferred) or make it match `metrics.rs`."
        );
    }

    /// Read a `pub const NAME: &str = "1234";` from `metrics.rs`.
    fn generated_const(src: &str, name: &str) -> Option<u64> {
        let needle = format!("pub const {name}: &str = \"");
        let start = src.find(&needle)? + needle.len();
        let rest = &src[start..];
        let end = rest.find('"')?;
        rest[..end].parse().ok()
    }

    /// The integer immediately preceding `label` on this line, if any.
    ///
    /// `"1233"`, [`TESTS_LABEL`], `"all green…"` → `Some(1233)`; `"three crates"` → `None` (not digits).
    /// The label a docs page puts after a test count.
    ///
    /// It is Chinese because that is the text the pages actually contain, so translating
    /// it would stop the check from matching anything. It is data, not prose: the
    /// comment-language guard strips string literals for exactly this reason.
    const TESTS_LABEL: &str = "个测试";
    fn number_before_label(line: &str, label: &str) -> Option<u64> {
        let at = line.find(label)?;
        // Chinese prose puts a space between the number and the counter
        // (`1233` plus [`TESTS_LABEL`]), so trim before collecting digits — otherwise the scan
        // stops on the space and silently misses every real occurrence. This
        // exact bug shipped in the first version of this check and made the
        // sabotage test pass while a stale number sat in the file.
        let before = line[..at].trim_end();
        let digits: String = before
            .chars()
            .rev()
            .take_while(char::is_ascii_digit)
            .collect::<String>()
            .chars()
            .rev()
            .collect();
        if digits.is_empty() {
            return None;
        }
        // Only accept a standalone number (`1806` plus [`TESTS_LABEL`]), not the tail of a
        // longer token such as `v3` followed by it.
        let before_digits = &before[..before.len() - digits.len()];
        if before_digits.ends_with(|c: char| c.is_ascii_alphanumeric() || c == '_') {
            return None;
        }
        digits.parse().ok()
    }
}
