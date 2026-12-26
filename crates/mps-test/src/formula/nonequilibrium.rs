#[cfg(test)]
mod tests {
    use mps_formula::constants::K_B;
    use mps_formula::nonequilibrium::*;

    #[test]
    fn jarzynski_equality_holds_for_a_constant_work_protocol() {
        let free_energy = jarzynski_free_energy(&[2.0, 2.0], 0.5).expect("valid sample");
        assert!((free_energy - 2.0).abs() < 1.0e-12);
        assert!((dissipated_work(2.5, 2.0).unwrap() - 0.5).abs() < 1.0e-12);
        assert!(jarzynski_free_energy(&[], 0.5).is_none());
        assert!(jarzynski_free_energy(&[1.0], 0.0).is_none());
    }

    #[test]
    fn crooks_ratio_follows_the_work_relation() {
        let log_ratio = crooks_log_ratio(1.0, 0.5, 2.0).expect("valid work");
        assert!((log_ratio - 1.0).abs() < 1.0e-12);
        let ratio = crooks_ratio(1.0, 0.5, 2.0).expect("valid work");
        assert!((ratio - 1.0_f64.exp()).abs() < 1.0e-12);
        assert!(crooks_log_ratio(1.0, 0.5, -1.0).is_none());
    }

    #[test]
    fn landauer_and_kramers_scales_are_positive() {
        let erasure = landauer_erasure_work(300.0, 1.0).expect("valid temperature");
        let expected = K_B * 300.0 * std::f64::consts::LN_2;
        assert!((erasure - expected).abs() < 1.0e-24);

        let zero_barrier = kramers_escape_rate(1.0e12, 0.0, 300.0).expect("valid barrier");
        assert!((zero_barrier - 1.0e12).abs() < 1.0);
        let finite_barrier = kramers_escape_rate(1.0e12, 1.0e-21, 300.0).expect("valid barrier");
        assert!(finite_barrier < zero_barrier);
        assert!(kramers_escape_rate(1.0e12, -1.0, 300.0).is_none());
    }

    #[test]
    fn diffusion_and_entropy_production_relations_work() {
        assert!((ornstein_uhlenbeck_variance(2.0, 4.0).unwrap() - 0.5).abs() < 1.0e-12);
        let mobility = einstein_mobility(2.0, 300.0).expect("valid diffusion");
        let expected = 2.0 / (K_B * 300.0);
        assert!((mobility - expected).abs() < 1.0e-18);

        let production = entropy_production_rate(1.0, 300.0, 400.0).expect("valid baths");
        let expected = 1.0 / 300.0 - 1.0 / 400.0;
        assert!((production - expected).abs() < 1.0e-15);
        assert!(entropy_production_rate(1.0, 400.0, 300.0).is_none());
        assert!(ornstein_uhlenbeck_variance(-1.0, 1.0).is_none());
    }
}
