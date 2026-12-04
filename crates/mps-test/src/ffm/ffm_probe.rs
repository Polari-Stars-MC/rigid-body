//! Contract guard for the `mps_ffm` ABI probe library — a regression check against
//! "the formula layer's JNI/FFM compatibility silently stops working".
//!
//! Background: the error slot behind the formula layer's ~200 pure-formula C entry
//! points (thread-local, implemented in `mps_formula::error`) could previously be read
//! only through mps-core's cdylib `last_error_*` symbols. Once the mps-ffm probe
//! library statically links the same mps-core/mps-formula, `last_error_*` appears in
//! the mps-ffm cdylib export table automatically via rlib re-export — nobody ever
//! declared that contract explicitly, so if mps-core changes its export surface or
//! mps-ffm swaps a dependency, the formula layer's error channel silently "goes
//! dead" (the host calls a formula function and can no longer read the error code).
//!
//! Three things are pinned here:
//! 1. The constants and function behaviour of the probe library's rlib surface
//!    (abi_version ≥ 2, the jni/ffm capability bits);
//! 2. The formula error-slot round trip: write an error through the probe path, read
//!    it back through the same path, and the code and message agree;
//! 3. The health-check probe `abi_formula_ffi_healthcheck` returns ERR_OK.
//!
//! The DLL export table itself is covered by the CI Java smoke run (load mps_ffm.dll,
//! then look the symbols up reflectively); this file locks down what can be locked
//! from the Rust side.

#[cfg(test)]
mod tests {
    // mps-ffm is also an rlib: link its public surface directly.
    use mps_core::rapier::error::{ERR_OK, clear_error, last_error_code, set_error};

    #[test]
    fn probe_abi_version_is_at_least_2() {
        // ABI v2 is the version that introduced the formula_ffi probe and the
        // health check. Lowering the version breaks host-side detection and must go
        // through CHANGE_LOG. The const assert catches it at compile time.
        const _: () = assert!(mps_ffm::ABI_VERSION >= 2, "ABI_VERSION regressed below v2");
    }

    #[test]
    fn probe_capability_flags_are_stable() {
        assert_eq!(mps_ffm::abi_version(), mps_ffm::ABI_VERSION);
        // FFM channel: this library is a pure extern "C" surface, always available.
        assert_eq!(mps_ffm::abi_supports_ffm().0, 1);
        // Formula-layer probe coverage: always available from v2 on.
        assert_eq!(mps_ffm::abi_supports_formula_ffi().0, 1);
        // JNI channel: the probe library carries no Java_* symbols, so it is
        // explicitly FALSE — the host should load mps-jni rather than discover this
        // through a failed loadLibrary.
        assert_eq!(mps_ffm::abi_supports_jni().0, 0);
    }

    #[test]
    fn formula_error_slot_roundtrip_through_probe_path() {
        // Write an error through the formula C entry the probe library exposes
        // (wo_wavenumber) and read it back through the same path. This mirrors the
        // FFM host's full call sequence: clear → call the formula → read the code.
        clear_error();
        let period = mps_formula::wave_optics::wo_wavenumber(-5.0);
        assert!(period.is_nan(), "invalid wavelength → NaN sentinel");
        assert_eq!(
            last_error_code(),
            2,
            "ERR_INVALID_ARGUMENT visible through the shared slot"
        );
        // A valid call clears the slot.
        let good = mps_formula::wave_optics::wo_wavenumber(2.0);
        assert!((good - std::f64::consts::PI).abs() < 1e-12, "2π/2 = π");
        assert_eq!(last_error_code(), ERR_OK, "success clears the slot");
        clear_error();
    }

    #[test]
    fn healthcheck_probe_returns_ok() {
        // Probe self-check: invalid input → NaN + ERR_INVALID_ARGUMENT, valid input
        // → a determined value + ERR_OK. Any broken link (the error slot
        // disconnected, a formula entry re-signed) makes it return non-zero.
        assert_eq!(
            mps_ffm::abi_formula_ffi_healthcheck(),
            ERR_OK,
            "formula FFI healthcheck must pass"
        );
    }

    #[test]
    fn error_slot_note_is_non_empty_c_string() {
        let note = mps_ffm::abi_error_slot_note();
        assert!(!note.is_null());
        let text = unsafe { std::ffi::CStr::from_ptr(note) }
            .to_string_lossy()
            .into_owned();
        assert!(
            text.contains("thread-local"),
            "slot note must explain the per-cdylib isolation: {text}"
        );
        // Belt and braces: set_error still works (this test process's slot comes
        // from the mps-core rlib).
        set_error(4, "capacity probe");
        assert_eq!(last_error_code(), 4);
        clear_error();
    }
}
