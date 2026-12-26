//! Module-mirror CI guard for mps-test against mps-formula, mps-arena,
//! mps-unsafe, mps-core and mps-cosmos.
//!
//! **The rule this guard pins**: whenever a `mpd-core::rapier::*` submodule is
//! added or renamed, the corresponding `mpd-test/src/rapier/<name>.rs` file
//! must be kept in lockstep (with its `pub mod` line in `src/lib.rs`); likewise
//! for cosmos. Until this module existed the rule was a manual convention
//! only — a developer who deleted `core/rapier/foo.rs` but left `mod foo;`
//! dangling got an inscrutable *compile* failure, and a developer who added a
//! new core submodule without a test file got *silent missed coverage*. This
//! module turns that convention into a CI-visible assertion.
//!
//! The rule it enforces, computed by directory listing only (no parsing),
//! is one comparison per test folder:
//!
//! ```text
//! formula/ == files(mps-formula/src) - names also in mps-core/src/rapier
//! arena/   == files(mps-arena/src)   - {lib.rs} + test-only extras
//! unsafe_/ == files(mps-unsafe/src)  - {lib.rs}
//! rapier/  == files(mps-core/src/rapier) + test-only extras
//! cosmos/  == files(mps-cosmos/src) - {ffi} + test-only extras
//! gpu/     == every module of the dispatcher `mps-gpu` has a mirror file
//!             gpu/<name>.rs whose source references mps-gpu/src/<name>.rs.
//!             Tests with no single production module are listed as extras.
//!             `mps-vulkan` and `mps-cann` are the device backends; their
//!             modules are private to a `cdylib` and are covered by the contract tests inside
//!             `crates/mps-test/src/gpu/` itself (see the GPU test below).
//! ```
//!
//! For arena the rule is the plain 1:1 mirror of `crates/mps-arena/src/` minus
//! the crate root:
//!
//! ```text
//! let test_arena = files("mps-test/src/arena/")
//! let arena_src  = files("mps-arena/src/")
//! let extra_ok   = {}  // no test-only adapters expected
//! assert!(test_arena == arena_src - {lib.rs})
//! ```
//!
//! `mps-arena` is the shared-arena protocol crate both arena implementations
//! build on, so its mirror is what pins the wire format itself (header offsets,
//! command numbering, ring behaviour, segment arithmetic) instead of pinning one
//! implementation of it.
//!
//! For cosmos the rule is simpler (1:1 mirror of `crates/mpd-cosmos/src/`
//! minus `lib.rs`/`ffi.rs`):
//!
//! ```text
//! let test_cosmos = files("mpd-test/src/cosmos/")
//! let cosmos_src  = files("mpd-cosmos/src/")
//! let extra_ok    = {}  // no test-only adapters expected
//! assert!(test_cosmos == cosmos_src - {lib.rs, ffi.rs})
//! ```
//!
//! # §N1 enhancement: shape parity check
//!
//! The previous round's §3 split `core/rapier/spaceflight.rs` into `spaceflight/` with 8 sub-
//! files; the formula side happened to keep a pure-formula file named `spaceflight.rs`, so
//! the union set above still contained `spaceflight.rs`, and the 1746-line single-file mirror on the test side
//! passed by "name collision" - a false negative. `list_entries` now lists both the file name and a **directory-shape marker**
//! (`(name, is_dir)`), and `mirror_shape_matches` additionally checks: when core splits a name into
//! a `<name>/` directory, the mirror side may contain the corresponding file in either of these two forms:
//!   (a) a `<name>/` directory (the synchronized split of §N1 option A, recommended);
//!   (b) a `<name>.rs` file (the mirror is not split - a transition state, but CI warns about it).
//! The reverse is **forbidden**, however: the mirror is a directory while core is still a single file - meaning the mirror
//! drifted ahead of core and the split exists only in the mirror.

#[cfg(test)]
mod tests {
    use crate::fixture_paths::{collect_rs_files_into, sibling_crate_dir as sibling_crate_src};
    use std::collections::BTreeMap;
    use std::fs;
    use std::path::PathBuf;

    /// A directory entry: `(name, is_dir)`. The name is the basename of a
    /// `.rs` file (with `.rs` stripped for module-name comparison) or a
    /// subdirectory name. `mod.rs`/`lib.rs` are NOT included by this helper;
    /// callers handle them separately.
    fn list_entries(dir: PathBuf) -> BTreeMap<String, bool> {
        let mut out = BTreeMap::new();
        let Ok(entries) = fs::read_dir(&dir) else {
            return out;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            let Some(name) = path.file_name().and_then(|n| n.to_str()) else {
                continue;
            };
            // Skip module/crate roots — they are structural and tested elsewhere.
            if name == "mod.rs" || name == "lib.rs" {
                continue;
            }
            if path.is_dir() {
                // Subdirectory → a Rust module declared as `pub mod <name>;`
                // in the parent `mod.rs`. Its content lives in
                // `<name>/mod.rs` (or `<name>/<anything>.rs`).
                out.insert(name.to_string(), true);
            } else if let Some(stripped) = name.strip_suffix(".rs") {
                // `.rs` file → a Rust module declared as `pub mod <name>;`
                // in the parent `mod.rs`. The file is `<name>.rs`.
                out.insert(stripped.to_string(), false);
            }
            // Non-`.rs` files (e.g. README) are ignored.
        }
        out
    }

    /// Compare one test folder against one production source directory.
    ///
    /// `extras` are test-only files with no production counterpart and
    /// `skip` are production names that need no mirror (data files pulled in
    /// with `include!`, or names whose tests live in another folder). The
    /// shape rule (§N1) is the same as before: a production directory may be
    /// mirrored by a single test file (a transition state, reported on
    /// stderr), but a test directory mirroring a single production file means
    /// the mirror drifted ahead of production and fails.
    fn check_mirror(test_dir: &str, prod_dir: &str, extras: &[&str], skip: &[&str]) {
        check_mirror_against_prod(test_dir, &[prod_dir], extras, skip);
    }

    /// Compare one test folder against one or more production source
    /// directories by module name only.
    ///
    /// This name-only comparison is for the crates whose mirror folder has a
    /// single production source directory. The GPU stack uses
    /// `check_gpu_mirror` instead, which verifies every backend's module
    /// separately and requires the mirror to reference that backend's source.
    fn check_mirror_against_prod(
        test_dir: &str,
        prod_dirs: &[&str],
        extras: &[&str],
        skip: &[&str],
    ) {
        let test = list_entries(sibling_crate_src(test_dir));
        let mut prod = BTreeMap::new();
        for prod_dir in prod_dirs {
            prod.extend(list_entries(sibling_crate_src(prod_dir)));
        }
        let prod_label = prod_dirs.join(" + ");
        let extras: std::collections::BTreeSet<&str> = extras.iter().copied().collect();
        let skip: std::collections::BTreeSet<&str> = skip.iter().copied().collect();

        let missing: Vec<&String> = prod
            .keys()
            .filter(|n| !skip.contains(n.as_str()) && !test.contains_key(*n))
            .collect();
        let orphans: Vec<&String> = test
            .keys()
            .filter(|n| !prod.contains_key(*n) && !extras.contains(n.as_str()))
            .collect();
        let stale_extras: Vec<&&str> = extras
            .iter()
            .filter(|n| !test.contains_key(**n) || prod.contains_key(**n))
            .collect();
        let mut shape_hard = Vec::new();
        let mut shape_soft = Vec::new();
        for (name, test_is_dir) in &test {
            match (prod.get(name), test_is_dir) {
                (Some(false), true) => shape_hard.push(name),
                (Some(true), false) => shape_soft.push(name),
                _ => {}
            }
        }

        assert!(
            missing.is_empty()
                && orphans.is_empty()
                && stale_extras.is_empty()
                && shape_hard.is_empty(),
            "{test_dir} does not mirror {prod_label}:\n  \
             missing test modules (production has them, the mirror does not): {missing:?}\n  \
             orphan test modules (no production counterpart and not listed as an extra): {orphans:?}\n  \
             stale extras (listed as test-only but absent, or now mirrored by production): {stale_extras:?}\n  \
             shape mismatch (test has <name>/ but production has only <name>.rs): {shape_hard:?}\n\n  \
             When a production submodule is added, removed or renamed, update the mirror \
             file and its `pub mod` line in lib.rs. Do not silence this test."
        );
        if !shape_soft.is_empty() {
            eprintln!(
                "{test_dir}: single-file mirrors for production directories {shape_soft:?}; \
                 consider splitting them to match (option A of the shape rule documented in \
                 this module's header)."
            );
        }
    }

    /// Read the source of a test mirror: one `<name>.rs` file or every `.rs`
    /// file under a `<name>/` directory.
    fn mirror_source(test_root: &std::path::Path, name: &str, is_dir: bool) -> String {
        let path = if is_dir {
            test_root.join(name)
        } else {
            test_root.join(format!("{name}.rs"))
        };
        let mut files = Vec::new();
        if is_dir {
            collect_rs_files_into(&path, &mut files);
        } else {
            files.push(path);
        }
        files
            .iter()
            .filter_map(|file| fs::read_to_string(file).ok())
            .collect::<Vec<_>>()
            .join("\n")
    }

    /// Compare the GPU test folder against every backend's module set.
    ///
    /// Unlike the name-only mirror check, this requires a mirror for each
    /// backend's module and requires the mirror source to mention that
    /// backend's source path. It also rejects a module name whose shape is a
    /// file in one backend and a directory in another.
    fn check_gpu_mirror(test_dir: &str, prod_dirs: &[&str], extras: &[&str]) {
        let test_root = sibling_crate_src(test_dir);
        let test = list_entries(test_root.clone());
        let mut prod: BTreeMap<String, Vec<(&str, bool)>> = BTreeMap::new();
        for prod_dir in prod_dirs {
            for (name, is_dir) in list_entries(sibling_crate_src(prod_dir)) {
                prod.entry(name).or_default().push((prod_dir, is_dir));
            }
        }
        let extras: std::collections::BTreeSet<&str> = extras.iter().copied().collect();

        let missing: Vec<&String> = prod
            .keys()
            .filter(|name| !test.contains_key(*name))
            .collect();
        let orphans: Vec<&String> = test
            .keys()
            .filter(|name| !prod.contains_key(*name) && !extras.contains(name.as_str()))
            .collect();
        let stale_extras: Vec<&&str> = extras
            .iter()
            .filter(|name| !test.contains_key(**name) || prod.contains_key(**name))
            .collect();

        let mut shape_conflicts = Vec::new();
        let mut shape_hard = Vec::new();
        let mut shape_soft = Vec::new();
        let mut unreferenced = Vec::new();
        for (name, entries) in &prod {
            let has_file = entries.iter().any(|(_, is_dir)| !*is_dir);
            let has_dir = entries.iter().any(|(_, is_dir)| *is_dir);
            if has_file && has_dir {
                let backends: Vec<&str> = entries.iter().map(|(dir, _)| *dir).collect();
                shape_conflicts.push(format!(
                    "{name}: file/directory shape differs across backends {backends:?}"
                ));
            }
            let Some(&test_is_dir) = test.get(name) else {
                continue;
            };
            if test_is_dir && has_file {
                shape_hard.push(name);
            }
            if !test_is_dir && has_dir {
                shape_soft.push(name);
            }
            let body = mirror_source(&test_root, name, test_is_dir);
            for (prod_dir, prod_is_dir) in entries {
                let marker = if *prod_is_dir {
                    format!("{prod_dir}/{name}/")
                } else {
                    format!("{prod_dir}/{name}.rs")
                };
                if !body.contains(&marker) {
                    unreferenced.push(format!("gpu/{name} must reference `{marker}`"));
                }
            }
        }

        assert!(
            missing.is_empty()
                && orphans.is_empty()
                && stale_extras.is_empty()
                && shape_conflicts.is_empty()
                && shape_hard.is_empty()
                && unreferenced.is_empty(),
            "{test_dir} does not mirror every GPU backend module:\n  \
             missing test modules (a backend has them, the mirror does not): {missing:?}\n  \
             orphan test modules (no production counterpart and not listed as an extra): {orphans:?}\n  \
             stale extras (listed as test-only but absent, or now mirrored by production): {stale_extras:?}\n  \
             cross-backend shape conflicts (same module is a file for one backend and a directory for another): {shape_conflicts:?}\n  \
             shape mismatch (test has <name>/ but a production backend has only <name>.rs): {shape_hard:?}\n  \
             unreferenced mirrors (the mirror does not name that backend's source path): {unreferenced:?}\n\n  \
             When a backend submodule is added, removed or renamed, update its mirror and \
             reference that backend's source path. Do not silence this test."
        );
        if !shape_soft.is_empty() {
            eprintln!(
                "{test_dir}: single-file mirrors for production directories {shape_soft:?}; \
                 consider splitting them to match (option A of the shape rule documented in \
                 this module's header)."
            );
        }
    }

    /// `mps-test/src/formula/` mirrors `mps-formula/src/`.
    ///
    /// Names that `mps-core::rapier` also defines (`disasters`, `error`, `ffi`,
    /// `fluid`, `molecular`, `spaceflight`, `trajectory`, `volcano`) are mirrored
    /// once, under `rapier/`, because those tests exercise the core C entries.
    #[test]
    fn formula_folder_mirrors_formula_src() {
        let core_names = list_entries(sibling_crate_src("mps-core/src/rapier"));
        let mut skip: Vec<&str> = core_names.keys().map(String::as_str).collect();
        // The JPL/NASA value table that `ephemeris.rs` pulls in with `include!`;
        // it is not a module and is covered by the `ephemeris` mirror.
        skip.push("solar_system_data");
        check_mirror("mps-test/src/formula", "mps-formula/src", &[], &skip);
    }

    /// `mps-test/src/molecular/` mirrors `mps-molecular/src/` (1:1, minus the crate
    /// root). The adapter module is covered by its own mirror file, so a new
    /// molecular module cannot land without a test home.
    #[test]
    fn molecular_folder_mirrors_molecular_src() {
        check_mirror("mps-test/src/molecular", "mps-molecular/src", &[], &[]);
    }

    /// `mps-test/src/arena/` mirrors `mps-arena/src/` (1:1, minus the crate
    /// root).
    ///
    /// No names are skipped and no test-only extras exist: one file per
    /// protocol module, so a new wire-format module cannot land untested.
    #[test]
    fn arena_submodules_mirror_arena_src() {
        check_mirror("mps-test/src/arena", "mps-arena/src", &[], &[]);
    }

    /// `mps-test/src/mode_abi/` mirrors `mps-mode-abi/src/` (1:1, minus the
    /// crate root).
    ///
    /// `mps-mode-abi` is a single-file crate — the access-mode bundle contract —
    /// so its mirror has no module to pair with and carries the tests itself.
    /// `contract` is the one test-only module: it pins the descriptor check and
    /// then asks both optional libraries (`mps-arena`, `mps-unsafe`) for the
    /// descriptor they publish, which is the half of the handshake no crate can
    /// test about itself. The folder exists so that a second module in the
    /// contract crate gets a mirror file instead of slipping in untested.
    #[test]
    fn mode_abi_submodules_mirror_mode_abi_src() {
        // Test-only: the contract crate is one `lib.rs`, so every mirror module
        // here is an extra rather than a counterpart.
        const EXTRAS: &[&str] = &["contract"];
        check_mirror("mps-test/src/mode_abi", "mps-mode-abi/src", EXTRAS, &[]);
    }

    /// `mps-test/src/unsafe_/` mirrors `mps-unsafe/src/` (1:1, minus the crate
    /// root).
    ///
    /// The crate has two modules with content — `layout` (the metadata tables)
    /// and `abi` (the C entries) — and both are mirrored: the tables are pinned
    /// against `mps-arena` and against the two payload crates' real writers, and
    /// the entries are pinned against the tables. A module added to the crate
    /// without a mirror file here would be a surface nobody checks, which is the
    /// whole reason this crate has a mirror at all.
    #[test]
    fn unsafe_submodules_mirror_unsafe_src() {
        check_mirror("mps-test/src/unsafe_", "mps-unsafe/src", &[], &[]);
    }

    /// `mps-test/src/rapier/` mirrors `mps-core/src/rapier/`.
    #[test]
    fn rapier_folder_mirrors_core_rapier() {
        // Test-only files with no single production module to mirror:
        //   force_queue             mirrors the nested `rapier::ffi::force_queue`
        //   force_queue_integration end-to-end arena / force-queue wiring
        //   performance_matrix      `#[ignore]`d step benchmark
        //   sleep_wake              hole-induced wake-up and stability envelope
        //   record_replay           bit-exact record / replay gate
        //   friction_restitution_energy, granular_repose  real-physics validation
        //   ffi_finiteness          table-driven sweep across 86 C entry points
        //   conservation_laws       momentum / energy assertions over the C ABI
        //   analytic_reference      analytic comparisons spanning two modules
        //   error_consistency       ERR_* codes identical in formula and core
        //   precision_ladder        f64 / i128 / exact-rational comparison
        const EXTRAS: &[&str] = &[
            "force_queue",
            "force_queue_integration",
            "performance_matrix",
            "sleep_wake",
            "record_replay",
            "friction_restitution_energy",
            "granular_repose",
            "ffi_finiteness",
            "conservation_laws",
            "analytic_reference",
            "error_consistency",
            "precision_ladder",
        ];
        check_mirror("mps-test/src/rapier", "mps-core/src/rapier", EXTRAS, &[]);
    }

    /// cosmos submodules: `mpd-test::cosmos::*` mirrors `mpd-cosmos/src/*.rs`
    /// modulo the structural `lib.rs` / `ffi.rs`. No test-only extras are
    /// expected today.
    #[test]
    fn cosmos_submodules_mirror_cosmos_src() {
        let test_cosmos = list_entries(sibling_crate_src("mps-test/src/cosmos"));
        let cosmos_src = list_entries(sibling_crate_src("mps-cosmos/src"));

        // cosmos/src/lib.rs and cosmos/src/ffi.rs are structural/FFI-only and
        // NOT mirrored into mps-test/src/cosmos/. lib.rs is already filtered
        // out by list_entries; ffi must be explicitly excluded below.
        let missing_in_test: std::collections::BTreeSet<String> = cosmos_src
            .keys()
            .filter(|n| *n != "ffi" && !test_cosmos.contains_key(*n))
            .cloned()
            .collect();
        // Test-only cosmos files (with no corresponding cosmos source submodule):
        //   drift_matrix            — the test matrix for the A1 numeric-drift evidence (test evidence only)
        //   long_orbit              — C1 long-term orbit benchmark (table in evidence/numeric-drift.md)
        //   convergence             — A2 convergence sweep + adaptive fix evidence
        //   celestial_rotation      — C3 surface equilibrium of a rotating body (evidence/convergence.md)
        //   central_body_switch     — C2 central_body switch SOI contract (evidence/convergence.md)
        //   cross_world             — E2 two-world consistency spot check
        //   drag_terminal_velocity  — real-physics validation: atmospheric terminal velocity
        //   hohmann_transfer_validation — real-physics validation: closed-loop Hohmann transfer
        //   precision_at_scale      — a **cross-module** precision acceptance check of the hierarchical coordinate system:
        //                             it involves the frame graph (`frames`), in-frame positioning in the source (`world`) and
        //                             the integrator; there is no single cosmos source module to mirror. It is
        //                             the holistic property "trajectories are bit-identical at 4.2 light-years", not a unit test of one
        //                             module - same category as drift_matrix / long_orbit.
        let test_only_extras: std::collections::BTreeSet<&str> = [
            "drift_matrix",
            "long_orbit",
            "convergence",
            "celestial_rotation",
            "central_body_switch",
            "cross_world",
            "drag_terminal_velocity",
            "hohmann_transfer_validation",
            "precision_at_scale",
            // C ABI parameter application contract: gravity_scale / lock / damping / step_n.
            "abi_contract",
            // Command-protocol parity guard: it compares the mps-cosmos command
            // table against mps-core's, so it mirrors a *cross-crate* contract
            // rather than one cosmos source module.
            "arena_protocol_parity",
            // End-to-end three-stage launch-to-orbit ascent: it drives `world`
            // (staging as new-world + state transfer), `gravity`, `perturbation`
            // (drag) and `arena` (thrust commands) together, so there is no single
            // cosmos source module to mirror — same category as `drift_matrix`.
            "rocket",
        ]
        .into_iter()
        .collect();
        let orphans_in_test: std::collections::BTreeSet<String> = test_cosmos
            .keys()
            .filter(|n| !cosmos_src.contains_key(*n) && !test_only_extras.contains(n.as_str()))
            .cloned()
            .collect();

        // §N1 morphology alignment (cosmos side, same rules as rapier above)
        let shape_mismatch_hard: Vec<String> = test_cosmos
            .iter()
            .filter(|(name, is_dir)| cosmos_src.get(*name).copied() == Some(false) && **is_dir)
            .map(|(n, _)| n.clone())
            .collect();

        if !missing_in_test.is_empty()
            || !orphans_in_test.is_empty()
            || !shape_mismatch_hard.is_empty()
        {
            panic!(
                "cosmos mirror drift detected:\n  \
                 missing test modules (cosmos src has submodule but test has no mirror): \
                 {missing_in_test:?}\n  \
                 orphan test modules (test has them but cosmos src does not define them): \
                 {orphans_in_test:?}\n  \
                 shape mismatch (test has <name>/ but cosmos src only has <name>.rs): \
                 {shape_mismatch_hard:?}\n"
            );
        }
    }

    /// `mps-test/src/gpu/` mirrors the modules of the loadable GPU stack.
    ///
    /// `mps-gpu` (the dispatcher) has one module with a production counterpart,
    /// `backend`, and its mirror reads that source as text: the crate is
    /// `cdylib`-only, so its search order and symbol table cannot be called from
    /// this test binary.
    ///
    /// `mps-vulkan` is the only backend, and its mirror requirement is carried by
    /// this folder as a whole: its modules (`lib`, `device`, `fluid`, `kernels`)
    /// are private to a `cdylib`, and every contract point the host depends on is
    /// pinned through `mps-gpu-abi` by the tests below instead of by a per-file
    /// copy of the Vulkan internals. The extras are therefore:
    ///
    ///   abi_contract    the version-2 `mps-gpu-abi` numbers the backend must agree on
    ///   device          the host's API/class/precision mapping over those numbers
    ///   device_parity   end-to-end host -> dispatcher -> device -> host parity
    ///   emu64           `mps-emu64`, the f64-on-three-f32-limbs reference the
    ///                   Ascend kernels transliterate: a sibling crate of the
    ///                   stack, not a module of `mps-gpu`
    ///   loader_contract the host-side loader and registration entries
    #[test]
    fn gpu_submodules_mirror_the_gpu_crates() {
        const EXTRAS: &[&str] = &[
            "abi_contract",
            "device",
            "device_parity",
            "emu64",
            "loader_contract",
        ];
        check_gpu_mirror("mps-test/src/gpu", &["mps-gpu/src"], EXTRAS);
    }

    /// Every `*.rs` under `crates/mps-test/src` must be reachable from the
    /// module tree.
    ///
    /// The mirror check above only compares *file names*. A file that exists
    /// but is never declared (`pub mod x;`) therefore passes it while never
    /// being compiled and never running its tests — which is exactly how
    /// `rapier/compat.rs` (16 tests) and `cosmos/flight/` (13 tests) went dead
    /// while still inflating the published `TEST_COUNT`.
    ///
    /// Files whose name starts with `_` are treated as scratch and skipped.
    #[test]
    fn every_test_file_is_wired_into_the_module_tree() {
        let src_root = sibling_crate_src("mps-test/src");
        let mut files: Vec<PathBuf> = Vec::new();
        collect_rs_files_into(&src_root, &mut files);

        let sources: Vec<(String, String)> = files
            .iter()
            .filter_map(|p| {
                fs::read_to_string(p)
                    .ok()
                    .map(|c| (p.display().to_string(), c))
            })
            .collect();

        let mut unwired: Vec<String> = Vec::new();
        for path in &files {
            let Ok(rel) = path.strip_prefix(&src_root) else {
                continue;
            };
            let file_name = rel.file_name().and_then(|n| n.to_str()).unwrap_or("");
            let stem = if file_name == "mod.rs" {
                rel.parent()
                    .and_then(|p| p.file_name())
                    .and_then(|n| n.to_str())
                    .unwrap_or("")
                    .to_string()
            } else {
                rel.file_stem()
                    .and_then(|n| n.to_str())
                    .unwrap_or("")
                    .to_string()
            };
            if stem.is_empty() || stem == "lib" || stem.starts_with('_') {
                continue;
            }
            // Wire-up detection must match a *real* module declaration, not a
            // substring: `body.contains("mod x;")` also matches a comment line
            // ("// mod x; removed") or a suffix collision ("mod x_old;" does
            // not, but "mod x;" inside "/// mod x;" does). Parse per line and
            // require the declaration token at line start (after optional
            // `pub`), and the statement terminated by `;`.
            let needle_line = |body: &str| {
                body.lines().any(|line| {
                    let t = line.trim_start();
                    let t = t.strip_prefix("pub ").unwrap_or(t);
                    let t = t.strip_prefix("mod ").unwrap_or(t);
                    let t = t.trim_end();
                    t == format!("{stem};")
                })
            };
            if !sources.iter().any(|(_, body)| needle_line(body)) {
                unwired.push(rel.display().to_string());
            }
        }
        unwired.sort();

        assert!(
            unwired.is_empty(),
            "test files exist but are never declared with `mod <name>;` — they are \
             not compiled and their tests never run: {unwired:?}\n  \
             Fix by adding the `pub mod` line to the enclosing module, or delete the \
             file. Do not silence this test."
        );
    }
}
