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
}
