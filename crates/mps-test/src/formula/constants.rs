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

    /// The constants consolidated out of inline literals: each must still be the
    /// CODATA-2018 / SI-2019 value, and `K_COULOMB` must be the *derived*
    /// `1/(4πε₀)` rather than a stale copy of it.
    #[test]
    fn consolidated_constants_match_their_defining_values() {
        assert_eq!(k::K_COULOMB, 1.0 / (4.0 * std::f64::consts::PI * k::EPS_0));
        // CODATA 2018: k_e = 8.987 551 792 3e9 N·m²·C⁻².
        assert!(
            (k::K_COULOMB - 8.987_551_792_3e9).abs() / 8.987_551_792_3e9 < 1.0e-11,
            "k_e={}",
            k::K_COULOMB
        );
        assert_eq!(k::M_ELECTRON, 9.109_383_701_5e-31, "CODATA 2018 m_e");
        assert_eq!(k::M_PROTON, 1.672_621_923_69e-27, "CODATA 2018 m_p");
        assert_eq!(k::R_GAS, 8.314_462_618, "molar gas constant, exact");
        assert_eq!(k::N_A, 6.022_140_76e23, "Avogadro constant, exact");
        assert_eq!(k::M_SUN, 1.988_47e30, "solar mass");
        assert_eq!(k::L_SUN, 3.828e26, "IAU 2015 nominal solar luminosity");
    }

    /// No module may reintroduce its own copy of a consolidated constant: the
    /// public re-exported names must *be* the constant, not a second literal.
    #[test]
    fn module_level_constants_are_the_shared_ones() {
        use mps_formula::plasma::ELECTRON_MASS;
        use mps_formula::scientists::arthur_eddington::formulas::PROTON_MASS;

        assert_eq!(ELECTRON_MASS, k::M_ELECTRON);
        assert_eq!(PROTON_MASS, k::M_PROTON);
    }

    /// The second parsec definition that `scientists::albert_einstein`
    /// carried as its own literal (removed in POA s220 in favour of
    /// `constants::PARSEC`) must have agreed with the single source to the
    /// last bit: if it had not, every comoving distance that module computed
    /// would have been quietly off by that factor.
    #[test]
    fn removed_einstein_parsec_literal_agreed_with_the_single_source() {
        let einstein_literal = 3.085_677_581_491_367e16_f64;
        let one_ulp = f64::from_bits(k::PARSEC.to_bits() + 1) - k::PARSEC;
        assert!(
            (einstein_literal - k::PARSEC).abs() <= one_ulp,
            "einstein literal {einstein_literal:e} vs constants::PARSEC {:e}",
            k::PARSEC
        );
    }
}
