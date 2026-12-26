#[cfg(test)]
mod tests {
    use mps_formula::cell_mechanics::*;

    #[test]
    fn laplace_and_micropipette_tensions_are_consistent() {
        let pressure = laplace_spherical_pressure(0.5e-3, 10e-6).expect("valid sphere");
        assert!((pressure - 100.0).abs() < 1.0e-9);
        let tension = spherical_cortical_tension(pressure, 10e-6).expect("valid sphere");
        assert!((tension - 0.5e-3).abs() < 1.0e-15);

        let pipette = micropipette_cortical_tension(100.0, 3e-6, 10e-6).expect("valid geometry");
        assert!((pipette - 2.142857142857143e-4).abs() < 1.0e-15);
        assert!(micropipette_cortical_tension(100.0, 10e-6, 10e-6).is_none());
    }

    #[test]
    fn hertz_contact_uses_the_reduced_modulus() {
        let reduced = reduced_modulus(1000.0, 0.5).expect("valid elastic constants");
        assert!((reduced - 1333.3333333333333).abs() < 1.0e-9);
        let force = hertz_contact_force(reduced, 10e-6, 1e-6).expect("valid indentation");
        assert!((force - 5.6218269514104506e-9).abs() < 1.0e-18);
        assert!(reduced_modulus(1000.0, 1.0).is_none());
    }

    #[test]
    fn power_law_moduli_have_the_right_phase() {
        let storage = power_law_storage_modulus(100.0, 0.2, 1.0, 1.0).expect("valid rheology");
        let loss = power_law_loss_modulus(100.0, 0.2, 1.0, 1.0).expect("valid rheology");
        assert!((storage - 95.10565162951535).abs() < 1.0e-10);
        assert!((loss - 30.901699437494738).abs() < 1.0e-10);
        assert!(power_law_storage_modulus(100.0, 0.0, 1.0, 1.0).is_none());
    }

    #[test]
    fn persistent_random_walk_matches_the_short_and_long_time_limits() {
        let speed = 1.0e-6 / 60.0;
        let persistence = 600.0;
        let diffusion = persistent_random_walk_diffusion_coefficient(speed, persistence, 2)
            .expect("valid random walk");
        assert!((diffusion - 8.333333333333334e-14).abs() < 1.0e-26);
        assert!((persistence_length(speed, persistence).unwrap() - 1.0e-5).abs() < 1.0e-15);

        let msd = persistent_random_walk_msd(speed, persistence, persistence).expect("valid time");
        assert!((msd - 7.357588823428848e-11).abs() < 1.0e-22);
        assert_eq!(
            persistent_random_walk_msd(speed, persistence, 0.0).unwrap(),
            0.0
        );
    }

    #[test]
    fn cell_cycle_growth_and_population_are_exponential() {
        let rate = cell_cycle_growth_rate(24.0).expect("valid doubling time");
        assert!((rate - std::f64::consts::LN_2 / 24.0).abs() < 1.0e-12);
        let population = cell_cycle_population(1.0, 24.0, 48.0).expect("valid growth");
        assert!((population - 4.0).abs() < 1.0e-12);
        assert!(cell_cycle_population(1.0, 0.0, 24.0).is_none());
    }
}
