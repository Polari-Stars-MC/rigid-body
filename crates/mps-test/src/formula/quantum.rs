#[cfg(test)]
mod tests {
    use mps_formula::error::{ERR_INVALID_ARGUMENT, ERR_OK, error_code};
    use mps_formula::ffi::*;
    use mps_formula::quantum::*;

    #[test]
    fn wave_probability_and_normalization_work() {
        let wave = QuantumWaveFunction {
            amplitude_real: 3.0,
            amplitude_imag: 4.0,
        };
        assert_eq!(quantum_wave_probability_density(wave), 25.0);

        let mut normalized = QuantumWaveFunction::default();
        assert_eq!(quantum_wave_normalize(wave, &mut normalized), Bool::TRUE);
        assert!((quantum_wave_probability_density(normalized) - 1.0).abs() < 1.0e-12);
    }

    #[test]
    fn wave_probability_density_rejects_an_unrepresentable_result() {
        let wave = QuantumWaveFunction {
            amplitude_real: 1.0e308,
            amplitude_imag: 1.0e308,
        };
        assert!(quantum_wave_probability_density(wave).is_nan());
        assert_eq!(error_code(), ERR_INVALID_ARGUMENT);

        // A later ordinary call must leave the thread-local error slot clean.
        assert_eq!(
            quantum_wave_probability_density(QuantumWaveFunction {
                amplitude_real: 3.0,
                amplitude_imag: 4.0,
            }),
            25.0
        );
        assert_eq!(error_code(), ERR_OK);
    }

    #[test]
    fn wave_normalization_scales_extreme_finite_amplitudes() {
        let mut normalized = QuantumWaveFunction::default();
        let huge = QuantumWaveFunction {
            amplitude_real: 1.0e308,
            amplitude_imag: 1.0e308,
        };
        assert_eq!(quantum_wave_normalize(huge, &mut normalized), Bool::TRUE);
        assert!(normalized.amplitude_real.is_finite());
        assert!(normalized.amplitude_imag.is_finite());
        assert!((normalized.amplitude_real - std::f64::consts::FRAC_1_SQRT_2).abs() < 1.0e-15);
        assert!((normalized.amplitude_imag - std::f64::consts::FRAC_1_SQRT_2).abs() < 1.0e-15);
        assert!((quantum_wave_probability_density(normalized) - 1.0).abs() < 1.0e-15);

        let tiny = QuantumWaveFunction {
            amplitude_real: 1.0e-300,
            amplitude_imag: 0.0,
        };
        assert_eq!(quantum_wave_normalize(tiny, &mut normalized), Bool::TRUE);
        assert_eq!(normalized.amplitude_real, 1.0);
        assert_eq!(normalized.amplitude_imag, 0.0);
        assert_eq!(error_code(), ERR_OK);
    }

    #[test]
    fn wave_zero_norm_has_zero_density_but_cannot_be_normalized() {
        let zero = QuantumWaveFunction::default();
        assert_eq!(quantum_wave_probability_density(zero), 0.0);
        assert_eq!(error_code(), ERR_OK);

        let mut output = QuantumWaveFunction {
            amplitude_real: 7.0,
            amplitude_imag: 8.0,
        };
        assert_eq!(quantum_wave_normalize(zero, &mut output), Bool::FALSE);
        assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(output.amplitude_real, 7.0);
        assert_eq!(output.amplitude_imag, 8.0);
    }

    #[test]
    fn tunneling_probability_uses_wkb_decay() {
        let barrier = QuantumBarrier {
            particle_energy: 1.0,
            barrier_potential: 5.0,
            barrier_width: 0.5,
            particle_mass: 1.0,
            reduced_planck: 1.0,
        };
        let mut report = QuantumTunnelingReport::default();
        assert_eq!(
            quantum_rectangular_barrier_tunneling(barrier, &mut report),
            Bool::TRUE
        );
        assert!(report.decay_constant > 0.0);
        assert!(report.transmission_coefficient > 0.0);
        assert!(report.transmission_coefficient < 1.0);
        assert!(
            (report.transmission_coefficient - quantum_wkb_transmission(2.0_f64.sqrt(), 1.0)).abs()
                < 1.0e-12
        );
    }

    #[test]
    fn zero_point_energy_is_half_hbar_omega() {
        assert_eq!(quantum_zero_point_energy(4.0, 2.0), 4.0);

        let mut report = QuantumOscillatorReport::default();
        assert_eq!(
            quantum_harmonic_oscillator_report(4.0, 2.0, &mut report),
            Bool::TRUE
        );
        assert_eq!(report.zero_point_energy, 4.0);
        assert_eq!(report.first_excited_energy, 12.0);
        assert_eq!(report.level_spacing, 8.0);
    }

    #[test]
    fn photoelectric_threshold_and_kinetic() {
        // Work function of sodium ~ 3.04 eV = 4.87e-19 J → f0 = W/h ≈ 7.35e14 Hz.
        let w = 4.866e-19;
        let f0 = photoelectric_threshold(w).unwrap();
        assert!((f0 - 7.347e14).abs() / 7.347e14 < 1.0e-3, "f0={f0}");
        // Photon at 1e15 Hz: K = h·f − W > 0.
        let k = photoelectric_max_kinetic(1.0e15, w).unwrap();
        assert!(k > 0.0);
        // Below threshold: K clamps to 0.
        let k_low = photoelectric_max_kinetic(1.0e14, w).unwrap();
        assert_eq!(k_low, 0.0);
        assert!(photoelectric_max_kinetic(-1.0, w).is_none());
        assert!(photoelectric_threshold(-1.0).is_none());
    }

    #[test]
    fn compton_shift_matches_canonical() {
        // Classical electron Compton wavelength h/(m_e c) = 2.4263e-12 m,
        // so backscatter (θ=π) gives Δλ = 2·h/(m_e c) = 4.8526e-12 m.
        let dlambda_back = compton_wavelength_shift(std::f64::consts::PI).unwrap();
        assert!(
            (dlambda_back - 4.8526e-12).abs() / 4.8526e-12 < 1.0e-3,
            "{dlambda_back}"
        );
        // Forward scatter (θ=0) → zero shift.
        assert!(compton_wavelength_shift(0.0).unwrap().abs() < 1.0e-15);
        // λ' = λ + Δλ.
        let lambda1 = 1.0e-11;
        let lp = compton_scattered_wavelength(lambda1, std::f64::consts::PI).unwrap();
        assert!((lp - (lambda1 + dlambda_back)).abs() < 1.0e-20);
    }

    #[test]
    fn heisenberg_uncertainty_uses_the_actual_lower_bound() {
        assert_eq!(heisenberg_uncertainty_satisfied(0.0, 0.0), Some(false));
        assert_eq!(
            heisenberg_uncertainty_satisfied(1.0e-20, 1.0e-20),
            Some(false)
        );

        let minimum = minimum_uncertainty_product();
        assert_eq!(heisenberg_uncertainty_satisfied(minimum, 1.0), Some(true));
        assert_eq!(heisenberg_uncertainty_satisfied(1.0, 1.0), Some(true));
        assert_eq!(heisenberg_uncertainty_satisfied(-1.0, 1.0), None);
        assert_eq!(heisenberg_uncertainty_satisfied(f64::NAN, 1.0), None);
    }

    #[test]
    fn rabi_oscillation_returns_probability() {
        // On resonance (δ=0) at t = π/Ω: P = sin²(π/2) = 1.
        let om = 1.0e9;
        let p = rabi_oscillation_probability(om, 0.0, std::f64::consts::PI / om).unwrap();
        assert!((p - 1.0).abs() < 1.0e-12, "p={p}");
        // At t=0: P=0.
        assert!(rabi_oscillation_probability(om, 0.0, 0.0).unwrap().abs() < 1.0e-15);
        // Off-resonance peak is suppressed: 0 < P < 1.
        let p_off = rabi_oscillation_probability(om, om, std::f64::consts::FRAC_PI_2 / om).unwrap();
        assert!(p_off > 0.0 && p_off < 1.0, "p_off={p_off}");
    }

    #[test]
    fn landau_level_ground_magnetic() {
        // E_n = (n + ½)·(q·B/m)·ħ. Two copies of this formula exist (the topical
        // `quantum` module and the `max_planck` scientist catalogue); naming the
        // path explicitly removes the ambiguity. ħ comes from the crate's single
        // source so the assertion does not depend on how many digits a literal
        // happened to be typed with.
        use mps_formula::constants::H_BAR;
        use mps_formula::quantum::landau_level;

        let b = 1.0;
        let e = 1.602_176_634e-19;
        let m = 9.109_383_701_5e-31;

        let spacing = (e * b / m) * H_BAR; // ħ·ω_c: one full Landau spacing
        let e0 = landau_level(0, b, e, m).unwrap();
        assert!((e0 - 0.5 * spacing).abs() / spacing < 1.0e-12, "e0={e0:e}");

        // n = 1 sits exactly one spacing above n = 0.
        let e1 = landau_level(1, b, e, m).unwrap();
        assert!(
            (e1 - e0 - spacing).abs() / spacing < 1.0e-12,
            "e1={e1:e}, e0={e0:e}"
        );

        assert!(landau_level(-1, b, e, m).is_none());
    }

    #[test]
    fn einstein_a_coefficient_positive_and_scales() {
        // For a fixed dipole, A ∝ ω³ → doubling frequency multiplies A by 8.
        let d = 1.0e-29;
        let a1 = einstein_a_coefficient(1.0e14, d).unwrap();
        let a2 = einstein_a_coefficient(2.0e14, d).unwrap();
        assert!(a1 > 0.0);
        assert!((a2 / a1 - 8.0).abs() / 8.0 < 1.0e-6, "ratio={}", a2 / a1);
        assert!(einstein_a_coefficient(-1.0e14, d).is_none());
    }

    #[test]
    fn clebsch_gordan_triangle_rule() {
        // j1=1, j2=1 → j3 must satisfy 0 ≤ j3 ≤ 2; with m1=1, m2=1, m3=2 allowed.
        assert_eq!(
            clebsch_gordan_allowed(1.0, 1.0, 2.0, 1.0, 1.0, 2.0).unwrap(),
            1.0
        );
        // m1+m2 ≠ m3 → forbidden.
        assert_eq!(
            clebsch_gordan_allowed(1.0, 1.0, 2.0, 1.0, 1.0, 1.0).unwrap(),
            0.0
        );
        // Outside triangle: j3=2.5 > j1+j2 → forbidden.
        assert_eq!(
            clebsch_gordan_allowed(1.0, 1.0, 2.5, 1.0, 1.0, 2.0).unwrap(),
            0.0
        );
    }

    #[test]
    fn pauli_matrices_act_as_matrix_vector_products() {
        // sigma_x = [[0, 1], [1, 0]], sigma_y = [[0, -i], [i, 0]],
        // sigma_z = [[1, 0], [0, -1]] applied to the real spinor (2, 3).
        // Components come back as (re, im) where the entry is complex.
        assert_eq!(pauli_sigma_x((2.0, 3.0)), ((3.0, 0.0), (2.0, 0.0)));
        assert_eq!(pauli_sigma_y((2.0, 3.0)), ((0.0, -3.0), (0.0, 2.0)));
        assert_eq!(pauli_sigma_z((2.0, 3.0)), (2.0, -3.0));
        // The regression: sigma_x used to ignore its argument and return the
        // matrix itself.
        assert_ne!(pauli_sigma_x((2.0, 3.0)), ((0.0, 1.0), (1.0, 0.0)));
    }

    #[test]
    fn spin_orbit_energy_reproduces_the_hydrogen_2p_splitting() {
        // E_SO = (Z·α)²·E_n/(2n)·[j(j+1)-l(l+1)-3/4]/[l(l+½)(l+1)], with
        // α = 1/137.036 and E_2 = -13.605693/4 eV. For 2p (n=2, l=1) the
        // bracket is -2 (j=1/2) and +1 (j=3/2) over a denominator of 3:
        //   E(2p₃/₂) = -1.5094199411525508e-05 eV
        //   E(2p₁/₂) = +3.0188398823051017e-05 eV
        //   ΔE       = -4.5282598234576525e-05 eV  (≈ 10.95 GHz)
        // The old code divided by `n` instead of `(2n)`, i.e. it reported
        // exactly twice every one of these numbers.
        let e32 = spin_orbit_energy(2.0, 1.0, 1.5, 1.0).unwrap();
        let e12 = spin_orbit_energy(2.0, 1.0, 0.5, 1.0).unwrap();
        assert!(
            (e32 - (-1.509_419_941_152_550_8e-5)).abs() / 1.509_419_941_152_550_8e-5 < 1.0e-9,
            "E(2p3/2)={e32:e}"
        );
        assert!(
            (e12 - 3.018_839_882_305_101_7e-5).abs() / 3.018_839_882_305_101_7e-5 < 1.0e-9,
            "E(2p1/2)={e12:e}"
        );
        let splitting = e32 - e12;
        assert!(
            (splitting - (-4.528_259_823_457_652_5e-5)).abs() / 4.528_259_823_457_652_5e-5 < 1.0e-9,
            "splitting={splitting:e}"
        );
        // The j = ½ and j = 3/2 numerators (-2 and +1) fix the ratio at -2,
        // independent of n, l and Z.
        assert!((e12 / e32 + 2.0).abs() < 1.0e-15, "ratio={}", e12 / e32);
        // l = 0 has no spin-orbit term (denominator l(l+½)(l+1) = 0).
        assert!(spin_orbit_energy(2.0, 0.0, 0.5, 1.0).is_none());
    }
}
