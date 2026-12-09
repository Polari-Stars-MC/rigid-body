//! Manifest of the access-mode probe (`mps::modes`).
//!
//! The probe's job is to answer "which optional mode libraries did this
//! deployment ship?" without ever guessing, so the three things worth pinning
//! are:
//!
//! * **the file names.** Both spellings (`mps-arena.dll` and `mps_arena.dll`) and
//!   the platform suffix, because a hand-curated deployment and a `cargo` output
//!   directory differ exactly there. A name this test cannot produce is a mode
//!   the probe will never find;
//! * **the empty answer.** A directory with no candidate file must report
//!   [`MODE_STATE_ABSENT`] and must not panic, because "no mode library" is the
//!   ordinary case: `mps` alone is a complete deployment;
//! * **the mask.** `modesEnabled()` answers with `1 << mode`, so a bit outside the
//!   known mode ids would make a Java host think a mode exists that no code can
//!   serve.
//!
//! The probe's *positive* path needs a real `.dll` next to the host library, so it
//! is exercised by building the two `cdylib`s and checking their export tables
//! (`dumpbin /exports` / `nm -D`), not from here: a test that shipped its own fake
//! mode library would be testing its own fixture.

#[cfg(test)]
mod tests {
    use mps::modes::{
        ENV_MODE_PATH, MODE_STATE_ABSENT, MODE_STATE_OK, MODE_STATE_REFUSED, RESOLUTION_FOUND,
        RESOLUTION_LOAD_FAILED, RESOLUTION_NOT_COMPILED, RESOLUTION_NOT_FOUND, RESOLUTION_REFUSED,
        RESOLUTION_SYMBOL_MISSING, RESOLUTION_UNKNOWN_MODE, candidate_file_names, mode_file_names,
        probe_directory, report,
    };
    use mps_mode_abi::{MODE_ARENA, MODE_UNSAFE, MODES};
    use std::path::Path;

    /// The suffix a shared library has on this platform.
    fn platform_suffix() -> &'static str {
        if cfg!(target_os = "windows") {
            ".dll"
        } else if cfg!(target_os = "macos") || cfg!(target_os = "ios") {
            ".dylib"
        } else {
            ".so"
        }
    }

    #[test]
    fn candidate_names_carry_both_spellings_and_the_platform_suffix() {
        let names = candidate_file_names("mps-arena");
        let suffix = platform_suffix();
        let prefix = if cfg!(target_os = "windows") {
            ""
        } else {
            "lib"
        };

        assert_eq!(names[0], format!("{prefix}mps-arena{suffix}"));
        assert_eq!(names[1], format!("{prefix}mps_arena{suffix}"));
        assert_ne!(
            names[0], names[1],
            "the two spellings must differ, or the second probe is dead code"
        );
        assert_eq!(
            names[1],
            names[0].replace('-', "_"),
            "the second spelling is the first one with the hyphen replaced"
        );
        assert!(names[0].ends_with(suffix) && names[1].ends_with(suffix));

        // A stem without a hyphen has one name, not two different ones: the
        // underscore rule must not invent a second spelling for a plain stem.
        let plain = candidate_file_names("mps");
        assert_eq!(plain[0], plain[1]);
    }

    #[test]
    fn each_known_mode_has_both_spellings_and_unknown_ids_have_none() {
        for mode in MODES {
            let names = mode_file_names(mode).expect("every mode id in MODES has a file name");
            assert!(
                names[0].contains("mps-"),
                "a mode library is named after the bundle: {names:?}"
            );
            assert_eq!(names[1], names[0].replace('-', "_"));
        }
        assert_ne!(
            mode_file_names(MODE_ARENA),
            mode_file_names(MODE_UNSAFE),
            "the two modes are two different files"
        );
        // A mode id this build does not know is named by nobody, and the probe
        // says so instead of searching for a file that cannot exist.
        assert_eq!(mode_file_names(0), None);
        assert_eq!(mode_file_names(3), None);
        assert_eq!(mode_file_names(u32::MAX), None);
    }

    #[test]
    fn a_directory_without_the_library_is_absent_and_does_not_panic() {
        let missing = Path::new("this-directory-does-not-exist").join("nor-this-one");
        let entry = probe_directory(MODE_ARENA, &missing);
        assert_eq!(entry.state, MODE_STATE_ABSENT);
        assert_eq!(entry.resolution, RESOLUTION_NOT_FOUND);
        assert_eq!(entry.contract_version, 0, "nothing was loaded");
        assert_eq!(entry.path, None, "no candidate file was ever seen");
        assert!(!entry.is_ok());

        // The same answer for a mode id the host does not define: unknown is not a
        // load failure, and it must not be reported as one.
        let unknown = probe_directory(0, &missing);
        assert_eq!(unknown.state, MODE_STATE_ABSENT);
        assert_eq!(unknown.resolution, RESOLUTION_UNKNOWN_MODE);
    }

    #[test]
    fn the_report_searches_the_host_directory_and_then_the_environment() {
        let report = report();
        // Every known mode has exactly one entry, in the contract's order.
        let modes: Vec<u32> = report.entries().iter().map(|entry| entry.mode).collect();
        assert_eq!(modes, MODES);
        // The order of the search path is the deployment contract: the host
        // library's own directory first, then `MPS_MODE_PATH` in order.
        if let Some(host) = report.host_dir() {
            assert_eq!(
                report.search_dirs().first(),
                Some(&host.to_path_buf()),
                "the host library's directory is searched first"
            );
        }
        // The report never claims a state outside the three the Java surface
        // understands, and never claims a resolution outside its own table.
        for entry in report.entries() {
            assert!(
                [MODE_STATE_ABSENT, MODE_STATE_OK, MODE_STATE_REFUSED].contains(&entry.state),
                "mode {} reported unknown state {}",
                entry.mode,
                entry.state
            );
            assert!(
                [
                    RESOLUTION_FOUND,
                    RESOLUTION_NOT_FOUND,
                    RESOLUTION_LOAD_FAILED,
                    RESOLUTION_SYMBOL_MISSING,
                    RESOLUTION_REFUSED,
                    RESOLUTION_UNKNOWN_MODE,
                    RESOLUTION_NOT_COMPILED,
                    mps::modes::RESOLUTION_HOST_DIR_UNKNOWN,
                ]
                .contains(&entry.resolution),
                "mode {} reported unknown resolution {}",
                entry.mode,
                entry.resolution
            );
        }
        assert!(!ENV_MODE_PATH.is_empty());
        // Keep the live answer visible: `cargo test -p mps-test -- --nocapture`
        // shows which directory the probe resolved and what it found, which is the
        // whole diagnosis when a deployment reports no mode. The line is also how
        // the end-to-end check is read: point `MPS_MODE_PATH` at a directory that
        // holds the two built `cdylib`s and both entries turn to `state: 1`.
        println!(
            "mode report: host_dir={:?} search_dirs={:?} entries={:?} mask={:#b}",
            report.host_dir(),
            report.search_dirs(),
            report.entries(),
            report.enabled_mask()
        );
    }

    #[test]
    fn the_enabled_mask_has_no_bit_outside_the_known_modes() {
        let report = report();
        let known = report
            .entries()
            .iter()
            .fold(0i32, |mask, entry| mask | (1i32 << entry.mode));
        let enabled = report.enabled_mask();
        assert_eq!(
            enabled & !known,
            0,
            "a set bit would name a mode no entry describes: {enabled:#b}"
        );

        // The mask is the OR of exactly the OK entries, not of every entry.
        let from_states = report.entries().iter().fold(0i32, |mask, entry| {
            if entry.is_ok() {
                mask | (1i32 << entry.mode)
            } else {
                mask
            }
        });
        assert_eq!(enabled, from_states);

        // A mode that is not OK has no contract version, and the two accessors
        // agree about it: this is the pair a host calls before it trusts either.
        for mode in MODES {
            let ok = mps::modes::available(mode);
            let version = report.contract_version(mode);
            assert_eq!(
                ok,
                enabled & (1i32 << mode) != 0,
                "available({mode}) and the mask must agree"
            );
            if !ok {
                assert_eq!(version, 0, "an unavailable mode reports no version");
            }
        }
    }

    #[test]
    fn availability_needs_the_build_and_the_deployment() {
        // Availability is two facts ANDed: the implementation is compiled into
        // this host (`mps-core`'s `arena_compiled`, never a second `cfg` test)
        // and the deployment shipped a library the probe accepted. A stripped
        // host plus a present `mps_arena.dll` must not advertise the mode, so
        // the build half is reported on its own as well.
        let report = report();
        for entry in report.entries() {
            assert_eq!(
                entry.compiled,
                mps::modes::compiled(entry.mode),
                "mode {}: the per-entry flag and the accessor must agree",
                entry.mode
            );
            assert_eq!(
                entry.compiled,
                report.compiled(entry.mode),
                "mode {}: the report accessor and the entry must agree",
                entry.mode
            );
            if !entry.compiled {
                // Cannot be served by this build, whatever was shipped.
                assert!(!entry.is_ok(), "mode {} is not compiled in", entry.mode);
                assert_ne!(
                    entry.resolution, RESOLUTION_FOUND,
                    "mode {} reported a successful resolution without the code behind it",
                    entry.mode
                );
            }
        }

        // Both bundle modes are two ways to read the same arena, so the build
        // half is one answer for both, and it is `mps-core`'s answer.
        assert_eq!(
            mps::modes::compiled(MODE_ARENA),
            mps::modes::compiled(MODE_UNSAFE)
        );
        assert_eq!(
            mps::modes::compiled(MODE_ARENA),
            mps_core::rapier::world::arena_compiled(),
            "the probe must not keep its own opinion about the build"
        );

        // A mode id the contract does not define has no implementation, and an
        // entry the report does not have reports no build fact either.
        for unknown in [0, 3, u32::MAX] {
            assert!(!mps::modes::compiled(unknown));
            assert!(!report.compiled(unknown));
        }
    }

    #[test]
    fn an_unknown_mode_is_never_available() {
        assert!(!mps::modes::available(0));
        assert!(!mps::modes::available(3));
        assert!(!mps::modes::available(u32::MAX));
        assert_eq!(report().contract_version(0), 0);
        assert_eq!(
            report().contract_version(3),
            0,
            "reserved ids have no version"
        );
    }
}
