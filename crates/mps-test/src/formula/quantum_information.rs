#[cfg(test)]
mod tests {
    use mps_formula::quantum_information::*;
    use std::f64::consts::{FRAC_1_SQRT_2, SQRT_2};

    #[test]
    fn concurrence_separates_bell_and_product_states() {
        let bell = concurrence_pure_two_qubit(
            (FRAC_1_SQRT_2, 0.0),
            (0.0, 0.0),
            (0.0, 0.0),
            (FRAC_1_SQRT_2, 0.0),
        )
        .expect("normalized Bell state");
        assert!((bell - 1.0).abs() < 1.0e-12);

        let product = concurrence_pure_two_qubit((1.0, 0.0), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0))
            .expect("normalized product state");
        assert!(product.abs() < 1.0e-12);

        assert!(
            concurrence_pure_two_qubit((0.0, 0.0), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0)).is_none()
        );
    }

    #[test]
    fn x_state_concurrence_matches_the_bell_state() {
        let value = concurrence_x_state(0.5, 0.0, 0.0, 0.5, 0.5, 0.0).expect("valid X state");
        assert!((value - 1.0).abs() < 1.0e-12);
        assert!(concurrence_x_state(0.5, 0.0, 0.0, 0.5, 0.6, 0.0).is_none());
    }

    #[test]
    fn chsh_reaches_tsirelson_for_ideal_correlations() {
        let value =
            bell_chsh_parameter(FRAC_1_SQRT_2, -FRAC_1_SQRT_2, FRAC_1_SQRT_2, FRAC_1_SQRT_2)
                .expect("valid correlations");
        assert!((value - 2.0 * SQRT_2).abs() < 1.0e-12);
        assert!((tsirelson_bound() - 2.0 * SQRT_2).abs() < 1.0e-12);
        assert!((bell_visibility_threshold() - FRAC_1_SQRT_2).abs() < 1.0e-12);
        assert!(bell_chsh_parameter(1.1, 0.0, 0.0, 0.0).is_none());
    }

    #[test]
    fn pure_state_fidelity_is_one_for_identical_states() {
        let state = [(FRAC_1_SQRT_2, 0.0), (0.0, FRAC_1_SQRT_2)];
        let fidelity = pure_state_fidelity(state, state).expect("normalized state");
        assert!((fidelity - 1.0).abs() < 1.0e-12);
        let orthogonal = pure_state_fidelity([(1.0, 0.0), (0.0, 0.0)], [(0.0, 0.0), (1.0, 0.0)])
            .expect("normalized states");
        assert!(orthogonal.abs() < 1.0e-12);
    }

    #[test]
    fn quantum_fisher_information_and_cramer_rao_bounds_work() {
        assert!((quantum_fisher_information_pure(0.25).unwrap() - 1.0).abs() < 1.0e-12);
        assert!(
            (quantum_fisher_information_qubit_phase(1.0, 0.0, 0.0).unwrap() - 1.0).abs() < 1.0e-12
        );
        assert!(
            (quantum_fisher_information_qubit_phase(0.5, 0.0, 0.0).unwrap() - 0.25).abs() < 1.0e-12
        );
        assert!((quantum_fisher_information_qubit_phase(0.0, 0.0, 1.0).unwrap()).abs() < 1.0e-12);
        assert!(quantum_fisher_information_qubit_phase(2.0, 0.0, 0.0).is_none());
        assert!((cramer_rao_standard_deviation(4.0, 100).unwrap() - 0.05).abs() < 1.0e-12);
        assert!(cramer_rao_standard_deviation(4.0, 0).is_none());
    }

    #[test]
    fn lindblad_rates_reduce_population_and_coherence() {
        let dephasing = lindblad_dephasing_coherence(1.0, 2.0, 1.0).unwrap();
        assert!((dephasing - (-2.0_f64).exp()).abs() < 1.0e-12);
        let population = lindblad_amplitude_damping_excited_population(1.0, 2.0, 1.0).unwrap();
        assert!((population - (-2.0_f64).exp()).abs() < 1.0e-12);
        let coherence = lindblad_amplitude_damping_coherence(1.0, 2.0, 1.0).unwrap();
        assert!((coherence - (-1.0_f64).exp()).abs() < 1.0e-12);
        assert!(lindblad_amplitude_damping_excited_population(1.1, 2.0, 1.0).is_none());
    }

    #[test]
    fn entropy_and_entanglement_entropy_are_consistent() {
        assert!((binary_entropy(0.5).unwrap() - 1.0).abs() < 1.0e-12);
        assert_eq!(binary_entropy(0.0).unwrap(), 0.0);
        assert_eq!(binary_entropy(1.0).unwrap(), 0.0);
        assert!((entanglement_entropy_from_concurrence(1.0).unwrap() - 1.0).abs() < 1.0e-12);
        assert_eq!(entanglement_entropy_from_concurrence(0.0).unwrap(), 0.0);
    }
}
