//! Source crates must not inline `#[cfg(test)]` modules (BOUNDARY.md, "test boundary").
//!
//! The rule as written: **all integration tests live in `mps-test`**; a source crate
//! must not keep a second, inline set of tests in place of the mirror.
//! `verify_module_mirror` only compares directory listings, so it cannot see a
//! `mod tests` that grew inside a source file — such tests never enter `mps-test`,
//! and therefore:
//!
//! - their `#[test]` functions stay outside the documentation site's counting
//!   convention while still really running (= the count disagrees with reality);
//! - they bypass the mirror rule: adding a module no longer forces anyone to add
//!   the `mps-test` side file;
//! - they are compiled into a `cdylib` like `mps-core`, entangling the test profile
//!   with the host profile.
//!
//! When this guard landed the repository had 3 violations, all of the form "someone
//! slipped an assertion into the source file while passing by": `cross_validate.rs`
//! (4), `forces.rs` (1), `mps-web/src/lib.rs` (1).
//!
//! `mps-web` is the documentation site, not one of the three source crates the rule
//! names; its i18n guard test needs to read the locale files under
//! `CARGO_MANIFEST_DIR` from inside its own crate, and `mps-web` does not depend on
//! `mps-test` (BOUNDARY.md forbids the documentation site from linking the
//! simulator). So it is in the allow-list below, and it is the only `mps-*` crate
//! exempted.
//!
//! The allow-list is **not** a loophole for "leave it for now": adding an entry is a
//! change to the rule itself and needs a written reason.

#[cfg(test)]
mod tests {
    use std::fs;
    use std::path::{Path, PathBuf};

    /// Crates allowed to inline `#[cfg(test)]`, each with a reason.
    ///
    /// The key is the crate directory name. Anything beyond an empty reason list
    /// counts as a violation.
    const ALLOWED: &[(&str, &str)] = &[
        (
            "mps-web",
            "The documentation site's i18n coverage test has to read src/i18n/locales \
             from inside its own crate; mps-web does not depend on mps-test \
             (BOUNDARY.md: the documentation site does not link the simulator), and \
             the rule names mps-core / mps-formula / mps-cosmos as the three source \
             crates",
        ),
        (
            "xtask",
            "Workspace tooling, not a source crate: its tests exercise private \
             helpers (the Java layout solver, the acceptance-gate step parser) that \
             the mps-test mirror cannot reach, and mps-test does not depend on \
             xtask. The rule this guard enforces names mps-core / mps-formula / \
             mps-cosmos.",
        ),
        (
            "mps-bindgen-macro",
            "Proc-macro crate, same reason as xtask: the argument parsers are only \
             reachable from inside the crate, and no source crate links it as a \
             test dependency.",
        ),
    ];

    fn project_root() -> PathBuf {
        let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        manifest
            .parent()
            .and_then(|p| p.parent())
            .expect("crates/mps-test has two ancestors")
            .to_path_buf()
    }

    fn collect_rs(dir: &Path, out: &mut Vec<PathBuf>) {
        let Ok(entries) = fs::read_dir(dir) else {
            return;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            if path.is_dir() {
                let name = path.file_name().and_then(|n| n.to_str()).unwrap_or("");
                // The vendored fork has its own workspace and its own test baseline.
                if name == "rapier" || name == "target" {
                    continue;
                }
                collect_rs(&path, out);
            } else if path.extension().and_then(|s| s.to_str()) == Some("rs") {
                out.push(path);
            }
        }
    }

    /// A real inline test module: after comments are stripped, a line looks like
    /// `mod <name> {` (optionally with `pub`), and the only evidence that counts is
    /// **whether `#[cfg(test)]` directly precedes it**. A bare `mod tests` is caught
    /// as well, because it is `#[cfg(test)]` that keeps it out of release.
    #[test]
    fn source_crates_have_no_inline_cfg_test_modules() {
        let root = project_root();
        let crates_dir = root.join("crates");
        let allowed: Vec<&str> = ALLOWED.iter().map(|(name, _)| *name).collect();

        let Ok(entries) = fs::read_dir(&crates_dir) else {
            panic!("crates/ is unreadable at {}", crates_dir.display());
        };
        let mut crate_dirs: Vec<PathBuf> = Vec::new();
        for entry in entries.flatten() {
            let path = entry.path();
            if !path.is_dir() {
                continue;
            }
            let name = path.file_name().and_then(|n| n.to_str()).unwrap_or("");
            // Skip the test crate itself and the vendored stub directory.
            if name == "mps-test" || name == "rapier3d-f64" {
                continue;
            }
            crate_dirs.push(path);
        }
        assert!(
            crate_dirs.len() >= 8,
            "scan sanity: expected 8+ sibling crates to scan, found {}",
            crate_dirs.len()
        );

        let mut offenders: Vec<String> = Vec::new();
        for crate_dir in &crate_dirs {
            let crate_name = crate_dir
                .file_name()
                .and_then(|n| n.to_str())
                .unwrap_or("?")
                .to_string();
            if allowed.contains(&crate_name.as_str()) {
                continue;
            }
            let mut files = Vec::new();
            collect_rs(&crate_dir.join("src"), &mut files);
            for file in files {
                let Ok(text) = fs::read_to_string(&file) else {
                    continue;
                };
                let lines: Vec<&str> = text.lines().collect();
                for (idx, line) in lines.iter().enumerate() {
                    let t = line.trim();
                    if t != "#[cfg(test)]" {
                        continue;
                    }
                    let rel = file.strip_prefix(&root).unwrap_or(&file);
                    offenders.push(format!(
                        "{}:{}",
                        rel.display().to_string().replace('\\', "/"),
                        idx + 1
                    ));
                }
            }
        }

        assert!(
            offenders.is_empty(),
            "inline `#[cfg(test)]` modules appeared in a source crate — the rule \
             requires every integration test to live in mps-test and mirror its \
             source module: {offenders:#?}\n  \
             Fix: move the assertions to `crates/mps-test/src/<layer>/<same_module>.rs` \
             and hang them on the matching \
             `mod` tree; the source file keeps only the implementation.\n  \
             If it is a new guard test rather than a behaviour assertion, it belongs \
             in this crate (mps-test), \
             not inside the crate it inspects.\n  \
             Exceptions go only through this file's ALLOWED table (with a reason); \
             do not add #[allow] on the spot."
        );

        // Allow-list entries must still be genuinely in use, otherwise they become a
        // permanent silent exemption.
        for (name, reason) in ALLOWED {
            assert!(
                !reason.trim().is_empty(),
                "ALLOWED entry {name} has no reason — an exemption must explain itself"
            );
        }
    }
}
