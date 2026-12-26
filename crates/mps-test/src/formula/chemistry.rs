#[cfg(test)]
mod tests {
    use mps_formula::chemistry::*;
    use mps_formula::constants::{FARADAY, N_A};
    use std::f64::consts::LN_2;

    #[test]
    fn mole_conversions_and_solution_units_work() {
        assert!((moles_from_mass(18.0, 18.0).unwrap() - 1.0).abs() < 1.0e-12);
        assert!((mass_from_moles(2.0, 18.0).unwrap() - 36.0).abs() < 1.0e-12);
        assert!((molar_mass_from_mass_and_moles(36.0, 2.0).unwrap() - 18.0).abs() < 1.0e-12);
        assert!((number_of_particles(1.0).unwrap() - N_A).abs() < 1.0e8);
        assert!((molarity(0.5, 2.0).unwrap() - 0.25).abs() < 1.0e-12);
        assert!((moles_from_molarity(0.25, 2.0).unwrap() - 0.5).abs() < 1.0e-12);
        assert!((dilution_concentration(0.25, 0.1, 2.0).unwrap() - 0.0125).abs() < 1.0e-12);
        assert!((mole_fraction(0.2, 1.0).unwrap() - 0.2).abs() < 1.0e-12);
        assert!((molality(0.5, 0.5).unwrap() - 1.0).abs() < 1.0e-12);
        assert!((mass_percent(5.0, 100.0).unwrap() - 5.0).abs() < 1.0e-12);
        assert!((percent_yield(7.0, 10.0).unwrap() - 70.0).abs() < 1.0e-12);
    }

    #[test]
    fn gas_and_colligative_relations_work() {
        assert!(
            (gas_density(0.044, 101325.0, 300.0).unwrap() - 1.7873674683228937).abs() < 1.0e-12
        );
        assert!(
            (molar_volume_ideal_gas(300.0, 101325.0).unwrap() - 0.0246172098238342).abs() < 1.0e-15
        );
        assert!((dalton_partial_pressure(0.2, 1.0e5).unwrap() - 2.0e4).abs() < 1.0e-9);
        assert!((graham_effusion_rate_ratio(2.0, 32.0).unwrap() - 4.0).abs() < 1.0e-12);
        assert!((raoult_vapor_pressure(0.5, 1000.0).unwrap() - 500.0).abs() < 1.0e-12);
        assert!((henry_law_concentration(2.0e-5, 1.0e5).unwrap() - 2.0).abs() < 1.0e-12);
        assert!((osmotic_pressure(0.1, 300.0, 1.0).unwrap() - 249433.87854).abs() < 1.0e-3);
        assert!((boiling_point_elevation(0.512, 1.0).unwrap() - 0.512).abs() < 1.0e-12);
        assert!((freezing_point_depression(1.86, 1.0).unwrap() - 1.86).abs() < 1.0e-12);
    }

    #[test]
    fn equilibrium_acid_base_and_solubility_relations_work() {
        assert!((equilibrium_constant_from_gibbs(0.0, 300.0).unwrap() - 1.0).abs() < 1.0e-12);
        assert!((gibbs_standard_from_equilibrium(1.0, 300.0).unwrap()).abs() < 1.0e-12);
        assert!((reaction_gibbs(0.0, 1.0, 300.0).unwrap()).abs() < 1.0e-12);
        assert!((van_t_hoff_equilibrium(1.0, 0.0, 300.0, 400.0).unwrap() - 1.0).abs() < 1.0e-12);

        assert!((ph_from_hydrogen_concentration(1.0e-3).unwrap() - 3.0).abs() < 1.0e-12);
        assert!((hydrogen_concentration_from_ph(3.0).unwrap() - 1.0e-3).abs() < 1.0e-15);
        assert!((poh_from_hydroxide_concentration(1.0e-3).unwrap() - 3.0).abs() < 1.0e-12);
        assert!((pka_from_ka(1.0e-5).unwrap() - 5.0).abs() < 1.0e-12);
        assert!((ka_from_pka(5.0).unwrap() - 1.0e-5).abs() < 1.0e-16);
        assert!((henderson_hasselbalch(5.0, 10.0, 1.0).unwrap() - 6.0).abs() < 1.0e-12);
        assert!((solubility_from_ksp_1_1(4.0e-10).unwrap() - 2.0e-5).abs() < 1.0e-18);
        assert!((ksp_from_solubility_1_1(2.0e-5).unwrap() - 4.0e-10).abs() < 1.0e-18);
    }

    #[test]
    fn reaction_orders_half_lives_and_surface_polymer_relations_work() {
        assert!((zero_order_concentration(1.0, 1.0, 0.5).unwrap() - 0.5).abs() < 1.0e-12);
        assert!((zero_order_half_life(1.0, 1.0).unwrap() - 0.5).abs() < 1.0e-12);
        assert!((first_order_concentration(1.0, LN_2, 1.0).unwrap() - 0.5).abs() < 1.0e-12);
        assert!((first_order_half_life(LN_2).unwrap() - 1.0).abs() < 1.0e-12);
        assert!((second_order_concentration(1.0, 1.0, 1.0).unwrap() - 0.5).abs() < 1.0e-12);
        assert!((second_order_half_life(1.0, 1.0).unwrap() - 1.0).abs() < 1.0e-12);

        assert!((langmuir_coverage(1.0, 1.0).unwrap() - 0.5).abs() < 1.0e-12);
        assert!((degree_of_polymerization(1000.0, 100.0).unwrap() - 10.0).abs() < 1.0e-12);
        assert!((carothers_number_average(0.9).unwrap() - 10.0).abs() < 1.0e-12);
    }

    #[test]
    fn electrochemistry_and_thermochemistry_relations_work() {
        assert!((FARADAY - 96485.33212331001).abs() < 1.0e-6);
        assert!((nernst_potential(1.0, 1.0, 1.0, 298.15).unwrap() - 1.0).abs() < 1.0e-12);
        assert!((cell_potential_from_gibbs(-FARADAY, 1.0).unwrap() - 1.0).abs() < 1.0e-12);
        assert!((gibbs_from_cell_potential(1.0, 1.0).unwrap() + FARADAY).abs() < 1.0e-9);
        let mass = faraday_mass_deposited(1.0, FARADAY, 0.0635, 2.0).unwrap();
        assert!((mass - 0.03175).abs() < 1.0e-12);

        assert!((gibbs_free_energy(-100.0, 300.0, -0.1).unwrap() + 70.0).abs() < 1.0e-12);
        assert!((calorimetry_heat(2.0, 4.18, 10.0).unwrap() - 83.6).abs() < 1.0e-12);
    }
}
