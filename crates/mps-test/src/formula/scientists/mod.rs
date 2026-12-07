//! Mirror test for the scientist catalog module (one subfile per scientist + aggregate API).
#[cfg(test)]
mod tests {
    use mps_formula::disciplines::discipline_by_id;
    use mps_formula::scientists::*;

    #[test]
    fn each_scientist_file_registered_and_populated() {
        assert!(scientist_count() > 0);
        assert_eq!(SCIENTIST_ISAAC_NEWTON.id, "isaac_newton");
        assert_eq!(SCIENTIST_GALILEO_GALILEI.id, "galileo_galilei");
        assert_eq!(
            SCIENTIST_WILLIAM_ROWAN_HAMILTON.id,
            "william_rowan_hamilton"
        );
        assert_eq!(SCIENTIST_JOSEPH_LOUIS_LAGRANGE.id, "joseph_louis_lagrange");
        assert_eq!(SCIENTIST_LEONHARD_EULER.id, "leonhard_euler");
        assert_eq!(SCIENTIST_CLAUDE_LOUIS_NAVIER.id, "claude_louis_navier");
        assert_eq!(SCIENTIST_GEORGE_STOKES.id, "george_stokes");
        assert_eq!(SCIENTIST_DANIEL_BERNOULLI.id, "daniel_bernoulli");
        assert_eq!(SCIENTIST_OSBORNE_REYNOLDS.id, "osborne_reynolds");
        assert_eq!(SCIENTIST_ERNST_MACH.id, "ernst_mach");
        assert_eq!(SCIENTIST_ARCHIMEDES.id, "archimedes");
        assert_eq!(SCIENTIST_JAMES_CLERK_MAXWELL.id, "james_clerk_maxwell");
        assert_eq!(SCIENTIST_MICHAEL_FARADAY.id, "michael_faraday");
        assert_eq!(SCIENTIST_ANDRE_MARIE_AMPERE.id, "andre_marie_ampere");
        assert_eq!(
            SCIENTIST_CHARLES_AUGUSTIN_DE_COULOMB.id,
            "charles_augustin_de_coulomb"
        );
        assert_eq!(SCIENTIST_GEORG_OHM.id, "georg_ohm");
        assert_eq!(SCIENTIST_HEINRICH_HERTZ.id, "heinrich_hertz");
        assert_eq!(SCIENTIST_HANS_CHRISTIAN_ORSTED.id, "hans_christian_orsted");
        assert_eq!(SCIENTIST_CARL_FRIEDRICH_GAUSS.id, "carl_friedrich_gauss");
        assert_eq!(SCIENTIST_BERNHARD_RIEMANN.id, "bernhard_riemann");
        assert_eq!(SCIENTIST_JOSEPH_FOURIER.id, "joseph_fourier");
        assert_eq!(SCIENTIST_HENRI_POINCARE.id, "henri_poincare");
        assert_eq!(SCIENTIST_PIERRE_SIMON_LAPLACE.id, "pierre_simon_laplace");
        assert_eq!(SCIENTIST_JOHANNES_KEPLER.id, "johannes_kepler");
        assert_eq!(SCIENTIST_ALBERT_EINSTEIN.id, "albert_einstein");
        assert_eq!(SCIENTIST_MAX_PLANCK.id, "max_planck");
        assert_eq!(SCIENTIST_NIELS_BOHR.id, "niels_bohr");
        assert_eq!(SCIENTIST_WERNER_HEISENBERG.id, "werner_heisenberg");
        assert_eq!(SCIENTIST_ERWIN_SCHRODINGER.id, "erwin_schrodinger");
        assert_eq!(SCIENTIST_WOLFGANG_PAULI.id, "wolfgang_pauli");
        assert_eq!(SCIENTIST_SATYENDRA_NATH_BOSE.id, "satyendra_nath_bose");
        assert_eq!(SCIENTIST_ENRICO_FERMI.id, "enrico_fermi");
        assert_eq!(SCIENTIST_PAUL_DIRAC.id, "paul_dirac");
        assert_eq!(SCIENTIST_RICHARD_FEYNMAN.id, "richard_feynman");
        assert_eq!(SCIENTIST_LUDWIG_BOLTZMANN.id, "ludwig_boltzmann");
        assert_eq!(SCIENTIST_RUDOLF_CLAUSIUS.id, "rudolf_clausius");
        assert_eq!(SCIENTIST_SADI_CARNOT.id, "sadi_carnot");
        assert_eq!(SCIENTIST_LORD_KELVIN.id, "lord_kelvin");
        assert_eq!(SCIENTIST_JAMES_WATT.id, "james_watt");
        assert_eq!(SCIENTIST_LEV_LANDAU.id, "lev_landau");
        assert_eq!(SCIENTIST_ERNEST_RUTHERFORD.id, "ernest_rutherford");
        assert_eq!(SCIENTIST_MARIE_CURIE.id, "marie_curie");
        assert_eq!(SCIENTIST_AUGUSTIN_FRESNEL.id, "augustin_fresnel");
        assert_eq!(SCIENTIST_CHRISTIAAN_HUYGENS.id, "christiaan_huygens");
        assert_eq!(SCIENTIST_THOMAS_YOUNG.id, "thomas_young");
        assert_eq!(SCIENTIST_ALEKSANDR_LYAPUNOV.id, "aleksandr_lyapunov");
        assert_eq!(SCIENTIST_EDWARD_LORENZ.id, "edward_lorenz");
        assert_eq!(SCIENTIST_MITCHELL_FEIGENBAUM.id, "mitchell_feigenbaum");
        assert_eq!(SCIENTIST_ERNST_CHLADNI.id, "ernst_chladni");
        assert_eq!(SCIENTIST_LORD_RAYLEIGH.id, "lord_rayleigh");
        assert_eq!(SCIENTIST_LUDWIG_PRANDTL.id, "ludwig_prandtl");
        assert_eq!(SCIENTIST_THEODORE_VON_KARMAN.id, "theodore_von_karman");
        assert_eq!(
            SCIENTIST_JEAN_LE_ROND_DALEMBERT.id,
            "jean_le_rond_dalembert"
        );
        assert_eq!(SCIENTIST_HENDRIK_LORENTZ.id, "hendrik_lorentz");
        assert_eq!(SCIENTIST_GOTTFRIED_LEIBNIZ.id, "gottfried_leibniz");
        assert_eq!(SCIENTIST_LOUIS_DE_BROGLIE.id, "louis_de_broglie");
        assert_eq!(SCIENTIST_MAX_BORN.id, "max_born");
        assert_eq!(SCIENTIST_JAMES_CHADWICK.id, "james_chadwick");
        assert_eq!(SCIENTIST_HIDEKI_YUKAWA.id, "hideki_yukawa");
        assert_eq!(SCIENTIST_KARL_SCHWARZSCHILD.id, "karl_schwarzschild");
        assert_eq!(SCIENTIST_EDWIN_HUBBLE.id, "edwin_hubble");
        assert_eq!(SCIENTIST_ARTHUR_EDDINGTON.id, "arthur_eddington");
    }

    #[test]
    fn newton_has_gravitation_and_laws() {
        let n = scientist_by_id("isaac_newton").expect("Newton cataloged");
        assert_eq!(n.field_id, "mechanics");
        assert!(n.contribution.contains("universal gravitation"));
        use mps_formula::scientists::isaac_newton::formulas::*;
        // `G` is a `const`, so this is a compile-time property of the catalog
        // rather than something to check per test run (clippy:
        // `assertions_on_constants`). Value pinned to the CODATA-2018 figure.
        const {
            assert!(G > 0.0);
            assert!((G - 6.67430e-11).abs() < 1.0e-16);
        }
    }

    #[test]
    fn maxwell_lists_em_formulas() {
        let m = scientist_by_id("james_clerk_maxwell").expect("Maxwell cataloged");
        assert_eq!(m.field_id, "electromagnetism");
        use mps_formula::scientists::james_clerk_maxwell::formulas::*;
        let _ = (poynting_vector, biot_savart_element);
    }

    #[test]
    fn every_scientist_field_id_maps_to_a_discipline() {
        let orphan: Vec<&str> = SCIENTISTS
            .iter()
            .filter(|s| discipline_by_id(s.field_id).is_none())
            .map(|s| s.field_id)
            .collect();
        assert!(orphan.is_empty(), "orphan field_ids: {orphan:?}");
    }

    #[test]
    fn rejects_empty_and_unknown_id() {
        assert!(scientist_by_id("").is_none());
        assert!(scientist_by_id("nobody_xyz").is_none());
    }

    #[test]
    fn electromagnetism_field_has_faraday_and_maxwell() {
        let em = scientists_by_field("electromagnetism");
        let ids: Vec<&str> = em.iter().map(|s| s.id).collect();
        assert!(ids.contains(&"michael_faraday"));
        assert!(ids.contains(&"james_clerk_maxwell"));
    }
}

/// Per-formula regressions for the scientist catalogue that no other mirror covers.
#[cfg(test)]
mod scientist_formulas {
    /// `debye_heat_capacity_low_t` must use `k_B` (per atom), not the gas
    /// constant `R` (per mole). The two differ by `N_A ≈ 6.022e23`, so this
    /// hand-computed value is a 23-order-of-magnitude discriminator.
    #[test]
    fn debye_low_t_heat_capacity_uses_boltzmann_not_the_gas_constant() {
        use mps_formula::scientists::peter_debye::formulas::debye_heat_capacity_low_t;

        // C_V = (12π⁴/5)·N·k_B·(T/θ_D)³ with N = 1 atom, T = 10 K, θ_D = 428 K:
        //   12π⁴/5 = 233.7818184816058, (T/θ_D)³ = 1.2754654326419561e-05
        //   C_V = 233.7818184816058 · 1.380649e-23 · 1.2754654326419561e-05
        //       = 4.1168278621751766e-26 J/K
        let c = debye_heat_capacity_low_t(10.0, 428.0, 1.0).expect("valid Debye args");
        let want = 4.116_827_862_175_176_6e-26;
        assert!(
            (c - want).abs() / want < 1.0e-12,
            "C_V={c:e} want {want:e} (an R-based value would be ~6e23 times larger)"
        );
        // Linear in the atom count, cubic in T/θ_D.
        let c4 = debye_heat_capacity_low_t(10.0, 428.0, 4.0).unwrap();
        assert!((c4 / c - 4.0).abs() < 1.0e-12);
        let c20 = debye_heat_capacity_low_t(20.0, 428.0, 1.0).unwrap();
        assert!((c20 / c - 8.0).abs() < 1.0e-12, "T³ law: {}", c20 / c);
        // Domain rejections.
        assert!(debye_heat_capacity_low_t(0.0, 428.0, 1.0).is_none());
        assert!(debye_heat_capacity_low_t(10.0, 0.0, 1.0).is_none());
        assert!(debye_heat_capacity_low_t(10.0, 428.0, 0.0).is_none());
    }

    /// A Rayleigh quotient is defined for any symmetric matrix; a
    /// negative-definite Hessian (negative curvature in every direction, as for
    /// a concave potential) is a legitimate input, not an invalid one.
    #[test]
    fn rayleigh_quotient_accepts_a_negative_definite_matrix() {
        use mps_formula::scientists::lord_rayleigh::formulas::rayleigh_quotient;

        // A = [[-4, 1], [1, -3]], x = (1, 2):
        //   xᵀAx = -4·1 + 2·1·1·2 - 3·4 = -12,  xᵀx = 5  → λ = -2.4
        let lambda = rayleigh_quotient(-4.0, 1.0, -3.0, 1.0, 2.0).expect("negative definite");
        assert!((lambda + 2.4).abs() < 1.0e-15, "lambda={lambda}");
        // The quotient is bounded by the spectrum.
        let (lo, hi) = ((-7.0 - 5.0_f64.sqrt()) / 2.0, (-7.0 + 5.0_f64.sqrt()) / 2.0);
        assert!(lambda > lo && lambda < hi, "outside the spectrum");

        // Indefinite and positive-definite matrices keep working.
        assert_eq!(
            rayleigh_quotient(2.0, 0.0, 3.0, 1.0, 0.0).unwrap(),
            2.0,
            "x is an eigenvector of a diagonal A"
        );
        assert!((rayleigh_quotient(1.0, 2.0, -1.0, 1.0, 1.0).unwrap() - 2.0).abs() < 1.0e-15);

        // Only finiteness (and x ≠ 0) is enforced.
        assert!(rayleigh_quotient(f64::NAN, 0.0, 1.0, 1.0, 1.0).is_none());
        assert!(rayleigh_quotient(1.0, 0.0, f64::INFINITY, 1.0, 1.0).is_none());
        assert!(rayleigh_quotient(1.0, 0.0, 1.0, 0.0, 0.0).is_none());
    }

    /// `einstein_heat_capacity` takes an **atom count**, so it must scale with
    /// Boltzmann's constant. A `R`-based implementation reports the *molar*
    /// heat capacity under an atom-count name, off by `N_A`, and it still looks
    /// right everywhere except in the absolute scale - which the usual
    /// shape-only assertions never check. This pins that scale.
    #[test]
    fn einstein_heat_capacity_scales_with_boltzmann_not_the_gas_constant() {
        use mps_formula::constants::{K_B, N_A, R_GAS};
        use mps_formula::scientists::albert_einstein::formulas::einstein_heat_capacity;

        // One atom at T = θ_E: C_V = 3 k_B · e / (e - 1)² ≈ 2.762 k_B.
        let factor = std::f64::consts::E / (std::f64::consts::E - 1.0).powi(2);
        let expected = 3.0 * K_B * factor;
        let one_atom = einstein_heat_capacity(300.0, 300.0, 1.0).expect("valid input");
        assert!(
            (one_atom - expected).abs() / expected < 1.0e-12,
            "one_atom={one_atom} expected={expected}"
        );
        // The molar value is N_A times larger; an R-based implementation lands
        // on that one instead, so assert the relation explicitly. `R = N_A k_B`
        // holds only to the digits CODATA publishes (~1e-9), which is why this
        // tolerance is looser than the one above - the difference this test has
        // to catch is a factor of N_A, not a digit.
        let molar = 3.0 * R_GAS * factor;
        assert!(
            (one_atom * N_A - molar).abs() / molar < 1.0e-8,
            "the returned value must be the atom-scale one"
        );
        assert!(
            one_atom < 1.0e-20,
            "a single atom's C_V cannot be molar-scale: {one_atom}"
        );

        // Linear in the atom count.
        let four_atoms = einstein_heat_capacity(300.0, 300.0, 4.0).expect("valid input");
        assert!((four_atoms / one_atom - 4.0).abs() < 1.0e-12);

        // Dulong-Petit limit: x = θ_E/T = 0.01 ⇒ C_V → 3 N k_B.
        let hot = einstein_heat_capacity(30_000.0, 300.0, 1.0).expect("valid input");
        let ratio = hot / (3.0 * K_B);
        assert!((ratio - 1.0).abs() < 1.0e-4, "Dulong-Petit limit: {ratio}");

        // Domain rejections.
        assert!(einstein_heat_capacity(0.0, 300.0, 1.0).is_none());
        assert!(einstein_heat_capacity(300.0, 0.0, 1.0).is_none());
        assert!(einstein_heat_capacity(300.0, 300.0, 0.0).is_none());
        assert!(einstein_heat_capacity(f64::NAN, 300.0, 1.0).is_none());
    }
}
