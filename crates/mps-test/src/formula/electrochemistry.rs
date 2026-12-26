#[cfg(test)]
mod tests {
    use mps_formula::electrochemistry::*;

    #[test]
    fn butler_volmer_and_tafel_are_consistent() {
        let current =
            butler_volmer_current_density(1.0, 0.1, 0.5, 1.0, 298.15).expect("valid kinetics");
        assert!((current - 6.858407791740224).abs() < 1.0e-9);
        assert_eq!(
            butler_volmer_current_density(1.0, 0.0, 0.5, 1.0, 298.15).unwrap(),
            0.0
        );
        let overpotential = tafel_overpotential(10.0, 1.0, 0.5, 1.0, 298.15).expect("valid Tafel");
        assert!((overpotential - 0.118318699367384).abs() < 1.0e-12);
    }

    #[test]
    fn diffusion_currents_match_the_closed_forms() {
        let limited =
            diffusion_limited_current_density(1.0, 1.0e-9, 1.0, 1.0e-3).expect("valid diffusion");
        assert!((limited - 0.09648533212331002).abs() < 1.0e-12);
        let cottrell = cottrell_current_density(1.0, 1.0e-9, 1.0, 1.0).expect("valid Cottrell");
        assert!((cottrell - 1.7214180789620708).abs() < 1.0e-12);
        let peak = randles_sevcik_peak_current(1.0, 1.0e-4, 1.0e-9, 1.0, 0.01, 298.15)
            .expect("valid Randles-Sevcik");
        assert!((peak - 8.495409771151232e-5).abs() < 1.0e-15);
    }

    #[test]
    fn warburg_and_double_layer_scales_work() {
        let sigma =
            warburg_coefficient(1.0, 1.0e-4, 1.0e-9, 1.0, 1.0, 298.15).expect("valid Warburg");
        assert!(sigma > 0.0);
        assert!((warburg_impedance_magnitude(1.0, 4.0).unwrap() - 0.5).abs() < 1.0e-12);
        assert!(
            (double_layer_capacitance(2.0e-11, 1.0e-4, 1.0e-9).unwrap() - 2.0e-6).abs() < 1.0e-18
        );
    }

    #[test]
    fn battery_state_and_peukert_relations_work() {
        assert!((battery_soc(5.0, 10.0).unwrap() - 0.5).abs() < 1.0e-12);
        assert!((battery_remaining_capacity_ah(10.0, 0.5).unwrap() - 5.0).abs() < 1.0e-12);
        let time = battery_peukert_time(10.0, 2.0, 1.0, 1.2).expect("valid Peukert");
        assert!((time - 4.352752816480621).abs() < 1.0e-12);
        assert!((battery_energy_wh(10.0, 12.0).unwrap() - 120.0).abs() < 1.0e-12);
        assert!((battery_heat_generation(2.0, 12.0, 11.8).unwrap() - 0.4).abs() < 1.0e-12);
        assert!((battery_joule_heat(2.0, 0.1).unwrap() - 0.4).abs() < 1.0e-12);
        assert!((battery_c_rate(-2.0, 10.0).unwrap() - 0.2).abs() < 1.0e-12);
        assert!((battery_charge_time(10.0, 2.0, 0.9).unwrap() - 5.555555555555555).abs() < 1.0e-12);
    }
}
