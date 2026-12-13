#[cfg(test)]
mod tests {
    use mps_formula::ffi::*;
    use mps_formula::scientists::ludwig_boltzmann::formulas as boltzmann;
    use mps_formula::thermodynamics as formula_thermodynamics;
    use mps_formula::thermodynamics::*;

    fn material() -> MaterialProperties {
        MaterialProperties {
            density: 7850.0,
            friction: 0.5,
            restitution: 0.1,
            youngs_modulus: 200.0e9,
            poisson_ratio: 0.3,
            thermal_expansion: 12.0e-6,
        }
    }

    #[test]
    fn thermal_formulas_work() {
        let mut conduction = HeatConductionReport::default();
        assert_eq!(
            thermal_fourier_conduction(400.0, 300.0, 10.0, 2.0, 0.5, &mut conduction),
            Bool::TRUE
        );
        assert_eq!(conduction.heat_rate, 4000.0);

        let mut phase = PhaseChangeReport::default();
        assert_eq!(
            thermal_phase_change(290.0, 300.0, 2.0, 10.0, 100.0, 300.0, &mut phase),
            Bool::TRUE
        );
        assert_eq!(phase.final_temperature, 300.0);
        assert!((phase.phase_fraction_delta - 0.5).abs() < 1.0e-12);

        let mut radiation = ThermalRadiationReport::default();
        assert_eq!(
            thermal_stefan_boltzmann_radiation(400.0, 300.0, 0.8, 2.0, &mut radiation),
            Bool::TRUE
        );
        assert!(radiation.net_power > 0.0);

        let mut stress = ThermalStressReport::default();
        assert_eq!(
            thermal_stress_from_expansion(material(), 0.0, 100.0, &mut stress),
            Bool::TRUE
        );
        assert!(stress.stress < 0.0);
    }

    #[test]
    fn maxwell_relation_requires_an_equation_of_state() {
        assert!(formula_thermodynamics::maxwell_relation_1(300.0, 1.0, 1.0, 1.0).is_none());
        assert!(boltzmann::maxwell_relation_1(300.0, 1.0, 1.0, 1.0).is_none());
    }

    /// `V = nRT/P` is singular at `P = 0`: the old guard only rejected negative
    /// pressures, so a zero pressure returned `Some(inf)` through an entry point
    /// whose contract is "TRUE means a usable number".
    #[test]
    fn ideal_gas_volume_rejects_zero_and_keeps_results_finite() {
        assert!(ideal_gas_volume(0.0, 1.0, 300.0).is_none(), "P = 0 → inf");
        assert!(ideal_gas_volume(-1.0, 1.0, 300.0).is_none(), "negative P");
        assert!(ideal_gas_volume(f64::NAN, 1.0, 300.0).is_none());
        assert!(ideal_gas_volume(f64::INFINITY, 1.0, 300.0).is_none());
        // An overflow to `inf` (huge T, denormal P) is rejected as well.
        assert!(ideal_gas_volume(1.0e-300, 1.0e300, 1.0e300).is_none());

        // Valid input still round-trips through the pressure form.
        let p = ideal_gas_pressure(0.024, 1.0, 300.0).unwrap();
        let v = ideal_gas_volume(p, 1.0, 300.0).unwrap();
        assert!((v - 0.024).abs() < 1.0e-15, "v={v}");
        // Small but strictly positive pressure is a real, finite answer.
        let big = ideal_gas_volume(1.0e-6, 1.0, 300.0).unwrap();
        assert!(big.is_finite() && big > 0.0, "big={big:e}");
    }

    #[test]
    fn fem_heat_diffusion_moves_heat_between_nodes() {
        let nodes = [
            FemHeatNode {
                temperature: 400.0,
                heat_capacity: 10.0,
                heat_source: 0.0,
            },
            FemHeatNode {
                temperature: 300.0,
                heat_capacity: 10.0,
                heat_source: 0.0,
            },
        ];
        let edges = [FemHeatEdge {
            node_a: 0,
            node_b: 1,
            conductance: 2.0,
        }];
        let mut temperatures = [0.0; 2];
        let mut report = FemHeatDiffusionReport::default();
        assert_eq!(
            thermal_fem_diffusion_step(
                nodes.as_ptr(),
                nodes.len() as u32,
                edges.as_ptr(),
                edges.len() as u32,
                0.1,
                temperatures.as_mut_ptr(),
                temperatures.len() as u32,
                &mut report,
            ),
            Bool::TRUE
        );
        assert!(temperatures[0] < 400.0);
        assert!(temperatures[1] > 300.0);
        assert_eq!(report.edge_count, 1);
    }

    /// Phase change in both directions: melting from below and freezing from
    /// above must mirror each other and account for every joule supplied.
    #[test]
    fn phase_change_melts_and_freezes_symmetrically() {
        let (mass, specific, latent, phase) = (2.0, 10.0, 100.0, 273.15);
        let capacity = mass * specific; // 20 J/K
        let latent_total = mass * latent; // 200 J
        // 5 K of sensible heat, then half of the latent heat.
        let heat = 5.0 * capacity + 0.5 * latent_total; // 200 J

        let mut hot = PhaseChangeReport::default();
        assert_eq!(
            thermal_phase_change(phase - 5.0, phase, mass, specific, latent, heat, &mut hot),
            Bool::TRUE
        );
        let mut cold = PhaseChangeReport::default();
        assert_eq!(
            thermal_phase_change(phase + 5.0, phase, mass, specific, latent, -heat, &mut cold),
            Bool::TRUE
        );

        assert!((hot.final_temperature - phase).abs() < 1.0e-12);
        assert!((cold.final_temperature - phase).abs() < 1.0e-12);
        assert!(
            (hot.phase_fraction_delta - 0.5).abs() < 1.0e-12,
            "melt fraction {}",
            hot.phase_fraction_delta
        );
        assert!(
            (cold.phase_fraction_delta + 0.5).abs() < 1.0e-12,
            "freeze fraction {}",
            cold.phase_fraction_delta
        );
        assert_eq!(hot.phase_changed, Bool::TRUE);
        assert_eq!(cold.phase_changed, Bool::TRUE);
        // The old implementation sent every negative `heat_input` down the
        // pure-sensible path, so freezing reported no latent heat at all.
        assert!((hot.latent_heat_used - 0.5 * latent_total).abs() < 1.0e-12);
        assert!((cold.latent_heat_used + 0.5 * latent_total).abs() < 1.0e-12);
        // Signed bookkeeping: absorbed = sensible + latent, and the two
        // directions are exact mirrors.
        for (report, sign) in [(&hot, 1.0), (&cold, -1.0)] {
            assert!(
                (report.sensible_heat + report.latent_heat_used - sign * heat).abs() < 1.0e-12,
                "sensible {} + latent {} != {sign} * {heat}",
                report.sensible_heat,
                report.latent_heat_used
            );
        }
        assert!((hot.sensible_heat + cold.sensible_heat).abs() < 1.0e-12);
        assert!((hot.latent_heat_used + cold.latent_heat_used).abs() < 1.0e-12);
    }

    /// Heat left over after the phase change completes must heat or cool the
    /// new phase instead of disappearing from the report.
    #[test]
    fn phase_change_overshoot_heats_and_cools_the_new_phase() {
        let (mass, specific, latent, phase) = (2.0, 10.0, 100.0, 273.15);
        let capacity = mass * specific;
        let latent_total = mass * latent;
        // Reach the phase point, melt completely, then raise the liquid by 2 K.
        let heat = 5.0 * capacity + latent_total + 2.0 * capacity;

        let mut melt = PhaseChangeReport::default();
        assert_eq!(
            thermal_phase_change(phase - 5.0, phase, mass, specific, latent, heat, &mut melt),
            Bool::TRUE
        );
        assert!((melt.final_temperature - (phase + 2.0)).abs() < 1.0e-9);
        assert_eq!(melt.phase_fraction_delta, 1.0);
        assert!((melt.latent_heat_used - latent_total).abs() < 1.0e-9);
        assert!((melt.sensible_heat - (heat - latent_total)).abs() < 1.0e-9);
        assert!((melt.sensible_heat + melt.latent_heat_used - heat).abs() < 1.0e-9);

        // Mirror: cool to the phase point, freeze, then chill the solid by 2 K.
        let mut freeze = PhaseChangeReport::default();
        assert_eq!(
            thermal_phase_change(
                phase + 5.0,
                phase,
                mass,
                specific,
                latent,
                -heat,
                &mut freeze
            ),
            Bool::TRUE
        );
        assert!((freeze.final_temperature - (phase - 2.0)).abs() < 1.0e-9);
        assert_eq!(freeze.phase_fraction_delta, -1.0);
        assert!((freeze.latent_heat_used + latent_total).abs() < 1.0e-9);
        assert!((freeze.sensible_heat - (-(heat - latent_total))).abs() < 1.0e-9);
        assert!((freeze.sensible_heat + freeze.latent_heat_used + heat).abs() < 1.0e-9);
    }

    /// "At the phase point" is a temperature-relative band, so a state one ulp
    /// away must still exchange latent heat instead of a purely sensible bump.
    #[test]
    fn phase_change_uses_a_temperature_scaled_phase_point_band() {
        let (mass, specific, latent, phase) = (2.0, 10.0, 100.0, 273.15);
        // Move by about one ulp of 273.15 K (~5.7e-14 K). The old absolute
        // `f64::EPSILON` (2.2e-16) test classified this as far from the point.
        let above = phase * (1.0 + f64::EPSILON);
        let below = phase * (1.0 - f64::EPSILON);
        assert!(above > phase && below < phase);

        let mut melt = PhaseChangeReport::default();
        assert_eq!(
            thermal_phase_change(above, phase, mass, specific, latent, 50.0, &mut melt),
            Bool::TRUE
        );
        assert_eq!(melt.final_temperature, phase);
        assert!((melt.phase_fraction_delta - 0.25).abs() < 1.0e-12);
        assert!((melt.latent_heat_used - 50.0).abs() < 1.0e-12);
        assert!(melt.sensible_heat.abs() < 1.0e-12);

        let mut freeze = PhaseChangeReport::default();
        assert_eq!(
            thermal_phase_change(below, phase, mass, specific, latent, -50.0, &mut freeze),
            Bool::TRUE
        );
        assert_eq!(freeze.final_temperature, phase);
        assert!((freeze.phase_fraction_delta + 0.25).abs() < 1.0e-12);
        assert!((freeze.latent_heat_used + 50.0).abs() < 1.0e-12);
        assert!(freeze.sensible_heat.abs() < 1.0e-12);
    }
}
