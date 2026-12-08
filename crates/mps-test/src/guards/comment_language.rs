//! Comment-language ratchet for the English-only rule (AGENTS.md §3).
//!
//! The rule is not met yet: roughly 12k lines under `crates/` plus ~1k lines in
//! the two generated headers still carry CJK text. Translating them in one
//! behaviour-neutral sweep would be unreviewable, so this guard freezes the
//! current amount instead:
//!
//! * every scanned path has an upper bound in [`BASELINE`];
//! * the test fails when a path grows past its bound, so new Chinese comments
//!   cannot land;
//! * when a change removes CJK lines, lower the matching `BASELINE` entry in
//!   the same commit (the test prints the live numbers to copy).
//!
//! Counting rule: one line counts once if it contains a character in
//! `U+4E00..=U+9FFF`. That is the same rule the 2026-12-03 audit used, so the
//! numbers are comparable. Punctuation-only CJK lines are out of scope on
//! purpose — they never carry meaning.
//!
//! The two generated C headers are included because their doc comments come
//! from Rust doc comments: a Chinese `///` on a `pub extern "C"` function ends
//! up in the public C header, which is the most visible place of all.

#[cfg(test)]
mod tests {
    use std::fs;
    use std::path::{Path, PathBuf};

    /// Upper bound of CJK-bearing lines per scanned path, measured 2026-12-03.
    ///
    /// A change may lower a number; raising one requires translating the code
    /// instead of bumping the bound.
    const BASELINE: &[(&str, usize)] = &[
        ("crates/mps-core/src", 0),
        ("crates/mps-cosmos/src", 6),
        ("crates/mps-arena/src", 0),
        ("crates/mps-mode-abi/src", 0),
        ("crates/mps-unsafe/src", 0),
        ("crates/mps-formula/src", 11),
        ("crates/mps-jni/src", 0),
        ("crates/mps-ffm/src", 0),
        ("crates/mps-test/src", 17),
        ("crates/mps-web/src", 3),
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

    fn count_cjk_lines_in_file(path: &Path) -> usize {
        let Ok(content) = fs::read_to_string(path) else {
            return 0;
        };
        content
            .lines()
            .filter(|line| line.chars().any(|c| ('\u{4e00}'..='\u{9fff}').contains(&c)))
            .count()
    }

    fn count_cjk_lines(path: &Path) -> usize {
        if path.is_file() {
            return count_cjk_lines_in_file(path);
        }
        let mut total = 0;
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
                    total += count_cjk_lines_in_file(&p);
                }
            }
        }
        total
    }

    #[test]
    fn cjk_comment_count_does_not_grow() {
        let root = workspace_root();
        let mut failures = Vec::new();
        let mut report = String::from("cjk lines (actual / baseline):\n");

        for &(rel, baseline) in BASELINE {
            let path = root.join(rel);
            let actual = count_cjk_lines(&path);
            let mark = if actual > baseline { "OVER" } else { "ok" };
            report.push_str(&format!("  {mark:<4} {actual:>5} / {baseline:<5} {rel}\n"));
            if actual > baseline {
                failures.push(format!(
                    "{rel}: {actual} CJK lines, baseline {baseline} — translate the new lines \
                     instead of raising the bound"
                ));
            }
        }

        assert!(
            failures.is_empty(),
            "AGENTS.md requires English-only comments.\n{}\n{}",
            report,
            failures.join("\n")
        );
        // Keep the live numbers visible: agents lowering a count copy them into
        // `BASELINE` in the same change.
        println!("{report}");
    }
}
