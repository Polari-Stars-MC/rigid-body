#[cfg(test)]
mod tests {
    use mps_formula::circuit::*;
    use std::f64::consts::E;

    #[test]
    fn ohm_series_parallel_and_dividers_work() {
        assert!((ohms_law_voltage(6.0, 2.0).unwrap() - 12.0).abs() < 1.0e-12);
        assert!((ohms_law_current(12.0, 2.0).unwrap() - 6.0).abs() < 1.0e-12);
        assert!((ohms_law_resistance(12.0, 6.0).unwrap() - 2.0).abs() < 1.0e-12);
        assert!((series_resistance(&[1.0, 2.0, 3.0]).unwrap() - 6.0).abs() < 1.0e-12);
        assert!((parallel_resistance(&[2.0, 2.0]).unwrap() - 1.0).abs() < 1.0e-12);
        assert!((voltage_divider(12.0, 1.0, 2.0).unwrap() - 8.0).abs() < 1.0e-12);
        assert!((battery_terminal_voltage(12.0, 0.5, 2.0).unwrap() - 11.0).abs() < 1.0e-12);
        assert!(
            (wheatstone_bridge_voltage(12.0, 1.0, 1.0, 1.0, 2.0).unwrap() + 2.0).abs() < 1.0e-12
        );
    }

    #[test]
    fn capacitor_and_inductor_combinations_and_energies_work() {
        let series_c = series_capacitance(&[1.0e-6, 2.0e-6]).unwrap();
        assert!((series_c - 2.0e-6 / 3.0).abs() < 1.0e-18);
        assert!((parallel_capacitance(&[1.0e-6, 2.0e-6]).unwrap() - 3.0e-6).abs() < 1.0e-18);
        assert!((series_inductance(&[1.0e-3, 2.0e-3]).unwrap() - 3.0e-3).abs() < 1.0e-18);
        assert!((parallel_inductance(&[1.0e-3, 2.0e-3]).unwrap() - 2.0e-3 / 3.0).abs() < 1.0e-18);
        assert!((capacitor_energy(1.0e-3, 10.0).unwrap() - 0.05).abs() < 1.0e-12);
        assert!((inductor_energy(1.0e-3, 2.0).unwrap() - 0.002).abs() < 1.0e-12);
    }

    #[test]
    fn rc_rl_and_rlc_transients_match_the_time_constants() {
        assert!(
            (rc_charge_voltage(10.0, 1.0e3, 1.0e-6, 1.0e-3).unwrap() - 10.0 * (1.0 - 1.0 / E))
                .abs()
                < 1.0e-12
        );
        assert!(
            (rc_discharge_voltage(10.0, 1.0e3, 1.0e-6, 1.0e-3).unwrap() - 10.0 / E).abs() < 1.0e-12
        );
        assert!(
            (rl_current_rise(10.0, 1.0, 1.0, 1.0).unwrap() - 10.0 * (1.0 - 1.0 / E)).abs()
                < 1.0e-12
        );
        assert!(
            (rlc_resonant_frequency(1.0e-3, 1.0e-6).unwrap() - 5032.921210448703).abs() < 1.0e-9
        );
        assert!(
            (rlc_damping_ratio(2.0, 1.0e-3, 1.0e-6).unwrap() - 0.03162277660168379).abs() < 1.0e-12
        );
        assert!(rlc_resonant_frequency(0.0, 1.0e-6).is_none());
    }

    #[test]
    fn dc_motor_armature_step_and_mechanical_balance_work() {
        let current = dc_motor_current_step(0.0, 12.0, 1.0, 0.5, 0.01, 0.0, 0.1).unwrap();
        assert!((current - 2.175230963064218).abs() < 1.0e-12);
        let torque = dc_motor_torque(0.01, current).unwrap();
        assert!((torque - 0.021752309630642182).abs() < 1.0e-12);
        let acceleration = dc_motor_angular_acceleration(0.01, 2.0, 0.0, 0.001, 0.0, 0.01).unwrap();
        assert!((acceleration - 2.0).abs() < 1.0e-12);
        assert!(dc_motor_current_step(0.0, 12.0, 0.0, 0.5, 0.01, 0.0, 0.1).is_none());
    }

    #[test]
    fn empty_or_negative_networks_are_rejected() {
        assert!(series_resistance(&[]).is_none());
        assert!(parallel_resistance(&[1.0, -1.0]).is_none());
        assert!(series_capacitance(&[1.0e-6, 0.0]).is_none());
        assert!(voltage_divider(12.0, 0.0, 0.0).is_none());
        assert!(wheatstone_bridge_voltage(12.0, 1.0, 1.0, 1.0, -1.0).is_none());
    }

    #[test]
    fn modified_nodal_analysis_solves_a_resistor_divider() {
        let voltages = solve_dc_network(
            3,
            &[
                Resistor {
                    from: 1,
                    to: 2,
                    resistance: 1000.0,
                },
                Resistor {
                    from: 2,
                    to: 0,
                    resistance: 1000.0,
                },
            ],
            &[VoltageSource {
                from: 1,
                to: 0,
                voltage: 10.0,
            }],
            &[],
        )
        .expect("solvable network");
        assert_eq!(voltages[0], 0.0);
        assert!((voltages[1] - 10.0).abs() < 1.0e-12);
        assert!((voltages[2] - 5.0).abs() < 1.0e-12);

        let injection = solve_dc_network(
            2,
            &[Resistor {
                from: 1,
                to: 0,
                resistance: 2.0,
            }],
            &[],
            &[CurrentSource {
                from: 0,
                to: 1,
                current: 1.0,
            }],
        )
        .expect("solvable current source");
        assert!((injection[1] - 2.0).abs() < 1.0e-12);
    }
}
