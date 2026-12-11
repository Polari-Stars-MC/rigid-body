//! Comment-language ratchet for the English-only rule (AGENTS.md §3).
//!
//! The rule is met: no comment under `crates/` carries CJK text any more, and this
//! guard holds that at zero rather than freezing a historical amount.
//!
//! What is left under `crates/` is **data**, not prose, and the distinction is the
//! whole point of this file. Chinese survives in exactly three kinds of place:
//!
//! * `mps-formula`'s `name_zh` display names — the Chinese name of a discipline is
//!   a value the crate publishes, not a comment about it;
//! * `mps-test`'s assertions on those display names, plus the Chinese "tests" label
//!   the docs guard searches for in markdown (translating it would break the guard);
//! * `mps-web`'s language switcher labels, which are visible UI text.
//!
//! `mps-cosmos` used to be the fourth kind: its default frame names (`galaxy.rs`,
//! `solar_system.rs`) were Chinese. They are English constants now — a frame name
//! reaches host logs, world archives and recording streams, so it must be
//! language-neutral — and its `data` bound followed them down to zero.
//!
//! One place is *pending*, not allowed forever: the Java smoke fixtures under
//! `crates/mps-test/java/` still carry Chinese comments. They are baselined per
//! file as a **declining ratchet**: a bound is today's line count, translating a
//! batch of a fixture lowers it in the same commit, and any *new* Chinese line
//! still fails the guard.
//!
//! So the scan strips string literals before looking for CJK: a line counts as a
//! **comment** violation only if CJK survives outside string literals, and every
//! entry in [`BASELINE`] holds its prose side at zero apart from that documented
//! ratchet. The `data` field of the same entry bounds CJK that lives inside
//! string literals, so adding a Chinese display name is a deliberate decision
//! that shows up in review instead of slipping in silently.
//!
//! Counting rule: one line counts once if it contains a character in
//! `\u{4e00}..=\u{9fff}`. Punctuation-only CJK is out of scope on purpose — it never
//! carries meaning.
//!
//! Scope: every source file under `crates/`, whatever the language — `.rs`,
//! `.toml`, `.java`, `.kt`, `.cpp`, `.c` and `.h`. That is why each crate is one
//! entry (`crates/<crate>`) instead of only its `src/`: a Chinese comment in a
//! `Cargo.toml`, a `cbindgen.toml`, a `build.rs`, the `mps-cann` C kernels or a
//! Java fixture used to be invisible to this guard, and now it is not. The
//! generated C headers stay covered by the same walk: their doc comments come
//! from Rust doc comments, and a Chinese `///` on a `pub extern "C"` function
//! would end up in the public C header, which is the most visible place of all.
//! (They do carry non-ASCII typography — em dashes, `×`, `α` — but that is
//! English prose around math, so the ideograph range keeps them silent.)
//!
//! File entries (`crates/mps-test/java/**`) are counted on their own and are
//! skipped while their crate's walk runs, so no line is counted twice; a *new*
//! file with no entry of its own lands in its crate's bound, which is zero.

#[cfg(test)]
mod tests {
    use std::collections::HashSet;
    use std::fs;
    use std::path::{Path, PathBuf};

    /// Source-file extensions the scan understands: every language under
    /// `crates/` is covered and nothing else (markdown, locales, assets).
    const SOURCE_EXTENSIONS: &[&str] = &["rs", "toml", "java", "kt", "cpp", "c", "h"];

    /// One scanned path with its two CJK bounds.
    struct Baseline {
        /// Path relative to the workspace root: a whole crate or a single file.
        path: &'static str,
        /// Upper bound of CJK lines outside string literals: comments, prose.
        prose: usize,
        /// Upper bound of CJK lines inside string literals: data, values.
        data: usize,
    }

    /// Bounds of both CJK counts, per scanned path.
    ///
    /// `prose` is zero everywhere: the English-only rule is met, and a change
    /// that adds a Chinese comment fails here instead of raising a bound. The
    /// only exception is the `crates/mps-test/java/**` block, the declining
    /// ratchet described in the module docs.
    ///
    /// `data` is zero except where Chinese is a published value: display names,
    /// default names, the docs guard's pattern, the language switcher. Those are
    /// allowed, but they may not grow without someone deciding to add a Chinese
    /// value on purpose.
    const BASELINE: &[Baseline] = &[
        // One entry per crate: manifest, build script, cbindgen config,
        // generated header and every source file underneath it.
        Baseline {
            path: "crates/mps-arena",
            prose: 0,
            data: 0,
        },
        Baseline {
            path: "crates/mps-bindgen-macro",
            prose: 0,
            data: 0,
        },
        Baseline {
            path: "crates/mps-build-common",
            prose: 0,
            data: 0,
        },
        Baseline {
            path: "crates/mps-cann",
            prose: 0,
            data: 0,
        },
        Baseline {
            path: "crates/mps-core",
            prose: 0,
            data: 0,
        },
        // The default frame names moved from Chinese to English constants (`galaxy.rs`:
        // `LOCAL_GROUP_NAME` / `MILKY_WAY_NAME` / `ORION_ARM_NAME` / `sector_name`), so the
        // bound dropped from 6 to 0 with them - a frame name reaches host logs, world
        // archives and recording streams and must be language-neutral.
        Baseline {
            path: "crates/mps-cosmos",
            prose: 0,
            data: 0,
        },
        Baseline {
            path: "crates/mps-cuda",
            prose: 0,
            data: 0,
        },
        Baseline {
            path: "crates/mps-ffm",
            prose: 0,
            data: 0,
        },
        Baseline {
            path: "crates/mps-formula",
            prose: 0,
            data: 11,
        },
        Baseline {
            path: "crates/mps-gpu",
            prose: 0,
            data: 0,
        },
        Baseline {
            path: "crates/mps-gpu-abi",
            prose: 0,
            data: 0,
        },
        Baseline {
            path: "crates/mps-jni",
            prose: 0,
            data: 0,
        },
        Baseline {
            path: "crates/mps-mode-abi",
            prose: 0,
            data: 0,
        },
        Baseline {
            path: "crates/mps-opencl",
            prose: 0,
            data: 0,
        },
        // The java block below is listed file by file and is skipped during this
        // walk, so the 9 data lines here are `src/`'s own.
        Baseline {
            path: "crates/mps-test",
            prose: 0,
            data: 9,
        },
        Baseline {
            path: "crates/mps-unsafe",
            prose: 0,
            data: 0,
        },
        Baseline {
            path: "crates/mps-web",
            prose: 0,
            data: 2,
        },
        Baseline {
            path: "crates/mps-wgpu",
            prose: 0,
            data: 0,
        },
        Baseline {
            path: "crates/xtask",
            prose: 0,
            data: 0,
        },
        // The README row-label needles the s204 guard searches README.md with:
        // published data (the Chinese labels themselves), not prose, exactly like
        // the docs guard's Chinese "tests" label four bullets above.
        Baseline {
            path: "crates/mps-test/src/guards/readme_metrics.rs",
            prose: 0,
            data: 6,
        },
        // Declining ratchet (module docs): the Chinese comments of the JNI smoke
        // fixtures, translated in batches. A bound only ever goes down, and any
        // line added on top of it fails the guard.
        Baseline {
            path: "crates/mps-test/java/baker-cache/org/polaris2023/mps/MPSNative.java",
            prose: 5,
            data: 0,
        },
        Baseline {
            path: "crates/mps-test/java/baker-cache/org/polaris2023/mps/MPSTest.java",
            prose: 25,
            data: 0,
        },
        Baseline {
            path: "crates/mps-test/java/collision-mode/org/polaris2023/mps/MPSNative.java",
            prose: 6,
            data: 0,
        },
        Baseline {
            path: "crates/mps-test/java/collision-mode/org/polaris2023/mps/MPSTest.java",
            prose: 2,
            data: 0,
        },
        Baseline {
            path: "crates/mps-test/java/cosmos-arena-read/org/polaris2023/mps/MPSNative.java",
            prose: 0,
            data: 0,
        },
        Baseline {
            path: "crates/mps-test/java/cosmos-arena-read/org/polaris2023/mps/MPSTest.java",
            prose: 0,
            data: 0,
        },
        Baseline {
            path: "crates/mps-test/java/cosmos-floating-origin/org/polaris2023/mps/MPSNative.java",
            prose: 9,
            data: 0,
        },
        Baseline {
            path: "crates/mps-test/java/cosmos-floating-origin/org/polaris2023/mps/MPSTest.java",
            prose: 9,
            data: 0,
        },
        Baseline {
            path: "crates/mps-test/java/cosmos-reference-frame/org/polaris2023/mps/MPSNative.java",
            prose: 72,
            data: 0,
        },
        Baseline {
            path: "crates/mps-test/java/cosmos-reference-frame/org/polaris2023/mps/MPSTest.java",
            prose: 120,
            data: 11,
        },
        Baseline {
            path: "crates/mps-test/java/debug-recording/org/polaris2023/mps/MPSNative.java",
            prose: 4,
            data: 0,
        },
        Baseline {
            path: "crates/mps-test/java/debug-recording/org/polaris2023/mps/MPSTest.java",
            prose: 5,
            data: 0,
        },
        Baseline {
            path: "crates/mps-test/java/fluid-pipeline/org/polaris2023/mps/MPSNative.java",
            prose: 0,
            data: 0,
        },
        Baseline {
            path: "crates/mps-test/java/fluid-pipeline/org/polaris2023/mps/MPSTest.java",
            prose: 0,
            data: 0,
        },
        Baseline {
            path: "crates/mps-test/java/recording-events/org/polaris2023/mps/MPSNative.java",
            prose: 5,
            data: 0,
        },
        Baseline {
            path: "crates/mps-test/java/recording-events/org/polaris2023/mps/MPSTest.java",
            prose: 14,
            data: 0,
        },
        Baseline {
            path: "crates/mps-test/java/replay-viewer/ReplayViewer.java",
            prose: 11,
            data: 0,
        },
        Baseline {
            path: "crates/mps-test/java/soft-pipeline/org/polaris2023/mps/MPSNative.java",
            prose: 0,
            data: 0,
        },
        Baseline {
            path: "crates/mps-test/java/soft-pipeline/org/polaris2023/mps/MPSTest.java",
            prose: 0,
            data: 0,
        },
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

    /// `(prose, data)` for one entry, walking directories when it is one.
    ///
    /// `listed_files` holds the entry paths that are files: each is counted by
    /// its own entry, so a directory walk skips them instead of counting the
    /// same line twice. A file with no entry of its own is counted by its
    /// crate's walk, where the bound is zero.
    fn count_cjk_lines(path: &Path, listed_files: &HashSet<PathBuf>) -> (usize, usize) {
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
                } else if p
                    .extension()
                    .and_then(|s| s.to_str())
                    .is_some_and(|ext| SOURCE_EXTENSIONS.contains(&ext))
                {
                    if listed_files.contains(&p) {
                        continue;
                    }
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
        let listed_files: HashSet<PathBuf> = BASELINE
            .iter()
            .map(|entry| root.join(entry.path))
            .filter(|path| path.is_file())
            .collect();
        let mut failures = Vec::new();
        let mut report = String::from("cjk lines (prose / baseline, data / baseline):\n");

        for entry in BASELINE {
            let rel = entry.path;
            let prose_bound = entry.prose;
            let data_bound = entry.data;
            let path = root.join(rel);
            if !path.exists() {
                failures.push(format!(
                    "{rel}: no such file or directory — fix the entry, a typo would silently scan nothing"
                ));
                continue;
            }
            let (prose, data) = count_cjk_lines(&path, &listed_files);
            let prose_mark = if prose > prose_bound { "OVER" } else { "ok" };
            let data_mark = if data > data_bound { "OVER" } else { "ok" };
            report.push_str(&format!(
                "  {prose_mark:<4}{data_mark:<4} {prose:>4} / {prose_bound:<4} {data:>4} / {data_bound:<4} {rel}\n"
            ));
            if prose > prose_bound {
                failures.push(format!(
                    "{rel}: {prose} CJK lines outside string literals, baseline {prose_bound} — \
                     translate the new comment instead of raising the bound"
                ));
            }
            if data > data_bound {
                failures.push(format!(
                    "{rel}: {data} CJK lines inside string literals, baseline {data_bound} — \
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
        // copies them into the bounds in the same commit.
        println!("{report}");
    }
}
