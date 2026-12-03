//! Mirror tests for `mps_formula::constants`.
//!
//! The module exists so that no other file in the workspace writes a physical
//! constant as a literal. That only holds if the values themselves are right, so
//! this file pins them against CODATA 2018 and, more importantly, pins the
//! *derived* constants to their definitions: a mistyped derived value would
//! otherwise drift from its source without any other test noticing.

#[cfg(test)]
mod tests {
    use mps_formula::constants as k;

    /// CODATA 2018 exact values (the 2019 SI redefinition fixed these by
    /// definition, so they have no uncertainty and must not be "improved").
    #[test]
    fn codata_exact_constants_match_defining_values() {
        assert_eq!(k::C, 299_792_458.0, "speed of light is exact since 1983");
        assert_eq!(k::H_PLANCK, 6.626_070_15e-34, "Planck constant, SI 2019");
        assert_eq!(k::K_B, 1.380_649e-23, "Boltzmann constant, SI 2019");
        assert_eq!(k::G0, 9.806_65, "standard gravity");
    }

    /// Derived constants must be *computed* from their definition, so this is an
    /// identity rather than a tolerance check: if someone ever hardcodes one of
    /// them, the identity is what catches the drift.
    #[test]
    fn derived_constants_equal_their_definitions() {
        assert_eq!(k::C2, k::C * k::C);
        assert_eq!(k::H_BAR, k::H_PLANCK / std::f64::consts::TAU);
        assert_eq!(k::LY, k::C * k::JULIAN_YEAR);
        assert_eq!(
            k::PARSEC,
            k::AU * 648_000.0 / std::f64::consts::PI,
            "parsec is the distance at which 1 AU subtends 1 arcsecond"
        );
    }

    /// Order-of-magnitude anchors. These are deliberately loose: they catch a
    /// wrong exponent (the mistake literals actually make) without pinning a
    /// digit that a future CODATA release may legitimately move.
    #[test]
    fn constants_have_physical_magnitudes() {
        assert!((k::G - 6.674e-11).abs() < 1e-14, "G ≈ 6.674e-11");
        assert!(
            (k::SIGMA_SB - 5.670_374_419e-8).abs() < 1e-15,
            "Stefan-Boltzmann"
        );
        assert!((k::EPS_0 - 8.854e-12).abs() < 1e-15, "vacuum permittivity");
        assert!(
            (k::MU_0 - 1.256_637_062_12e-6).abs() < 1e-15,
            "CODATA 2018 µ₀"
        );
        assert!((k::AU - 1.495_978_707e11).abs() < 1.0, "astronomical unit");
        assert!((k::LY - 9.460_730_472e15).abs() < 1.0e9, "light year");
        assert!((k::PARSEC - 3.085_677_581e16).abs() < 1.0e9, "parsec");
    }
}
