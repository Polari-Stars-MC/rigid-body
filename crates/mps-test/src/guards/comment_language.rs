//! Comment-language ratchet for the English-only rule (AGENTS.md §3).
//!
//! The rule is met: no comment under `crates/` carries CJK text any more, and this
//! guard holds that at zero rather than freezing a historical amount.
//!
//! What is left under `crates/` is **data**, not prose, and the distinction is the
//! whole point of this file. Chinese survives in exactly four kinds of place:
//!
//! * `mps-formula`'s `name_zh` display names — the Chinese name of a discipline is
//!   a value the crate publishes, not a comment about it;
//! * `mps-cosmos`'s default body and domain names (`galaxy.rs`, `solar_system.rs`) —
//!   what a world calls its own contents;
//! * `mps-test`'s assertions on both, plus the Chinese "tests" label the docs guard
//!   searches for in markdown (translating it would break the guard);
//! * `mps-web`'s language switcher labels, which are visible UI text.
//!
//! So the scan strips string literals before looking for CJK: a line counts as a
//! **comment** violation only if CJK survives outside string literals, and
//! [`BASELINE`] holds every path at zero. A second count reports CJK that lives
//! inside string literals and is bounded by [`DATA_BASELINE`], so adding a Chinese
//! display name is a deliberate decision that shows up in review instead of slipping
//! in silently.
//!
//! Counting rule: one line counts once if it contains a character in
//! `\u{4e00}..=\u{9fff}`. Punctuation-only CJK is out of scope on purpose — it never
//! carries meaning.
//!
//! The two generated C headers are included because their doc comments come from
//! Rust doc comments: a Chinese `///` on a `pub extern "C"` function would end up in
//! the public C header, which is the most visible place of all.

#[cfg(test)]
mod tests {
    use std::fs;
    use std::path::{Path, PathBuf};

    /// Upper bound of CJK-bearing **comment or code** lines per scanned path.
    ///
    /// Every one of these is zero: the English-only rule is met, and a change that
    /// adds a Chinese comment fails here instead of raising a bound.
    const BASELINE: &[(&str, usize)] = &[
        ("crates/mps-core/src", 0),
        ("crates/mps-cosmos/src", 0),
        ("crates/mps-arena/src", 0),
        ("crates/mps-mode-abi/src", 0),
        ("crates/mps-unsafe/src", 0),
        ("crates/mps-formula/src", 0),
        ("crates/mps-jni/src", 0),
        ("crates/mps-ffm/src", 0),
        ("crates/mps-test/src", 0),
        ("crates/mps-web/src", 0),
        ("crates/mps-bindgen-macro/src", 0),
        ("crates/xtask/src", 0),
        ("crates/mps-core/include/rigid_body.h", 0),
        ("crates/mps-cosmos/include/cosmos.h", 0),
        ("crates/mps-unsafe/include/mps_unsafe.h", 0),
    ];

    /// Upper bound of CJK-bearing **string-literal** lines per scanned path,
    /// measured 2026-12-09.
    ///
    /// These are data: display names, default names, the docs guard's pattern and
    /// the language switcher. They are allowed, but they may not grow without
    /// someone deciding to add a Chinese value on purpose.
    const DATA_BASELINE: &[(&str, usize)] = &[
        ("crates/mps-core/src", 0),
        ("crates/mps-cosmos/src", 6),
        ("crates/mps-arena/src", 0),
        ("crates/mps-mode-abi/src", 0),
        ("crates/mps-unsafe/src", 0),
        ("crates/mps-formula/src", 11),
        ("crates/mps-jni/src", 0),
        ("crates/mps-ffm/src", 0),
        ("crates/mps-test/src", 9),
        ("crates/mps-web/src", 2),
        ("crates/mps-bindgen-macro/src", 0),
        ("crates/xtask/src", 0),
        ("crates/mps-core/include/rigid_body.h", 0),
        ("crates/mps-cosmos/include/cosmos.h", 0),
        ("crates/mps-unsafe/include/mps_unsafe.h", 0),
    ];

    fn workspace_root() -> PathBuf {
        // `CARGO_MANIFEST_DIR` is `crates/mps-test`.
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .expect("crates/")
            .parent()
            .expect("workspace root")
            .to_path_buf()
    }

    fn has_cjk(text: &str) -> bool {
        text.chars().any(|c| ('\u{4e00}'..='\u{9fff}').contains(&c))
    }

    /// Remove string literals from one line, so the CJK left is prose and not data.
    ///
    /// This is a line-local approximation: it tracks `"` with backslash escapes and
    /// drops everything between the quotes. A `"` inside a `//` comment would make it
    /// drop the rest of that comment, and a raw string (`r#"…"#`) is not special-cased
    /// — neither occurs in `crates/`, and the failure mode is a *smaller* count, not a
    /// false accusation.
    fn strip_string_literals(line: &str) -> String {
        let mut out = String::with_capacity(line.len());
        let mut in_string = false;
        let mut escaped = false;
        for c in line.chars() {
            if in_string {
                if escaped {
                    escaped = false;
                } else if c == '\\' {
                    escaped = true;
                } else if c == '"' {
                    in_string = false;
                }
                continue;
            }
            if c == '"' {
                in_string = true;
                continue;
            }
            out.push(c);
        }
        out
    }

    /// `(prose lines carrying CJK, data lines carrying CJK)` for one file.
    fn count_cjk_lines_in_file(path: &Path) -> (usize, usize) {
        let Ok(content) = fs::read_to_string(path) else {
            return (0, 0);
        };
        let mut prose = 0;
        let mut data = 0;
        for line in content.lines() {
            if !has_cjk(line) {
                continue;
            }
            if has_cjk(&strip_string_literals(line)) {
                prose += 1;
            } else {
                data += 1;
            }
        }
        (prose, data)
    }

    fn count_cjk_lines(path: &Path) -> (usize, usize) {
        if path.is_file() {
            return count_cjk_lines_in_file(path);
        }
        let mut total = (0, 0);
        let mut stack = vec![path.to_path_buf()];
        while let Some(dir) = stack.pop() {
            let Ok(entries) = fs::read_dir(&dir) else {
                continue;
            };
            for entry in entries.flatten() {
                let p = entry.path();
                if p.is_dir() {
                    stack.push(p);
                } else if p.extension().and_then(|s| s.to_str()) == Some("rs") {
                    let (prose, data) = count_cjk_lines_in_file(&p);
                    total.0 += prose;
                    total.1 += data;
                }
            }
        }
        total
    }

    #[test]
    fn cjk_comment_count_does_not_grow() {
        let root = workspace_root();
        let mut failures = Vec::new();
        let mut report = String::from("cjk lines (prose / baseline, data / baseline):\n");

        for ((rel, baseline), (_, data_baseline)) in BASELINE.iter().zip(DATA_BASELINE) {
            let path = root.join(rel);
            let (prose, data) = count_cjk_lines(&path);
            let prose_mark = if prose > *baseline { "OVER" } else { "ok" };
            let data_mark = if data > *data_baseline { "OVER" } else { "ok" };
            report.push_str(&format!(
                "  {prose_mark:<4}{data_mark:<4} {prose:>4} / {baseline:<4} {data:>4} / {data_baseline:<4} {rel}\n"
            ));
            if prose > *baseline {
                failures.push(format!(
                    "{rel}: {prose} CJK lines outside string literals, baseline {baseline} — \
                     translate the new comment instead of raising the bound"
                ));
            }
            if data > *data_baseline {
                failures.push(format!(
                    "{rel}: {data} CJK lines inside string literals, baseline {data_baseline} — \
                     a Chinese value is allowed (display name, default name, pattern, UI label) \
                     but it has to be a decision: add the line here with the reason"
                ));
            }
        }

        assert!(
            failures.is_empty(),
            "AGENTS.md requires English-only comments.\n{}\n{}",
            report,
            failures.join("\n")
        );
        // Keep the live numbers visible: a change that translates or adds a value
        // copies them into the two baselines in the same commit.
        println!("{report}");
    }
}
