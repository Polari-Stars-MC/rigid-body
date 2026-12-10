//! Numeric-domain contract tests for the pure formula layer and its FFI adapters.

#[cfg(test)]
mod tests {
    use mps_formula::domain::{self, FormulaError};
    use mps_formula::error::{ERR_NULL_POINTER, ERR_OK, error_code, set_error};
    use mps_formula::ffi::Vec3;
    use mps_formula::ffi::{Bool, HeatConductionReport};
    use mps_formula::fluid::{bernoulli_pressure_checked, bernoulli_report_checked};
    use mps_formula::spaceflight::{
        ballistic_coefficient_checked, disembark_velocity, kepler_period_checked,
        semi_major_axis_decay_rate_checked, tsiolkovsky_delta_v_checked,
    };
    use mps_formula::thermodynamics::{fourier_conduction_checked, thermal_fourier_conduction};

    fn reject_nonfinite<const N: usize>(
        valid: [f64; N],
        eval: impl Fn([f64; N]) -> Result<f64, FormulaError>,
    ) {
        assert!(eval(valid).unwrap().is_finite());
        for index in 0..N {
            for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                let mut args = valid;
                args[index] = value;
                assert!(
                    matches!(eval(args), Err(FormulaError::NonFiniteInput { .. })),
                    "index {index}, value {value}"
                );
            }
        }
    }

    #[test]
    fn disembark_velocity_is_rigid_body_velocity_at_the_seat() {
        let linear = Vec3 {
            x: 3.0,
            y: -1.0,
            z: 2.0,
        };
        let seat = Vec3 {
            x: 1.0,
            y: 0.0,
            z: 0.0,
        };
        let stopped = disembark_velocity(
            linear,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            seat,
        )
        .unwrap();
        assert_eq!(stopped.x, linear.x);
        assert_eq!(stopped.y, linear.y);
        assert_eq!(stopped.z, linear.z);

        // Right-handed cross product: j × i = -k, so a +y spin at a +x seat
        // adds speed along -z with magnitude |ω| × 1 m.
        let spin = 4.0;
        let carried = disembark_velocity(
            linear,
            Vec3 {
                x: 0.0,
                y: spin,
                z: 0.0,
            },
            seat,
        )
        .unwrap();
        assert_eq!(carried.x, linear.x);
        assert_eq!(carried.y, linear.y);
        assert_eq!(carried.z, linear.z - spin);
        assert_eq!((carried.z - linear.z).abs(), spin.abs());

        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(
                disembark_velocity(
                    Vec3 {
                        x: bad,
                        y: 0.0,
                        z: 0.0
                    },
                    Vec3::default(),
                    seat,
                )
                .is_none()
            );
        }
    }

    #[test]
    fn checked_formulas_reject_nonfinite_in_every_parameter() {
        reject_nonfinite([1.0, 2.0, 3.0], |[m, cd, a]| {
            ballistic_coefficient_checked(m, cd, a)
        });
        reject_nonfinite([3.986e14, 7e6], |[mu, a]| kepler_period_checked(mu, a));
        reject_nonfinite([300.0, 9.81, 1000.0, 500.0], |[isp, g, m0, mf]| {
            tsiolkovsky_delta_v_checked(isp, g, m0, mf)
        });
        reject_nonfinite(
            [7e6, 1e-12, 2.0, 10.0, 1000.0, 3.986e14],
            |[a, rho, cd, area, m, mu]| semi_major_axis_decay_rate_checked(a, rho, cd, area, m, mu),
        );
        reject_nonfinite([100000.0, 1000.0, 10.0, 9.81, 2.0], |[p, rho, v, g, h]| {
            bernoulli_pressure_checked(p, rho, v, g, h)
        });
        reject_nonfinite([100000.0, 1000.0, 10.0, 9.81, 2.0], |[p, rho, v, g, h]| {
            bernoulli_report_checked(p, rho, v, g, h).map(|v| v.total_head)
        });
        reject_nonfinite([400.0, 300.0, 10.0, 2.0, 0.5], |[hot, cold, k, area, d]| {
            fourier_conduction_checked(hot, cold, k, area, d).map(|v| v.heat_rate)
        });
    }

    #[test]
    fn elementary_domains_reject_singularities_and_overflow() {
        assert_eq!(domain::sqrt(0.0), Ok(0.0));
        assert_eq!(domain::sqrt(4.0), Ok(2.0));
        assert!(matches!(
            domain::sqrt(-1.0),
            Err(FormulaError::OutOfDomain { .. })
        ));
        assert_eq!(domain::ln(1.0), Ok(0.0));
        for x in [-1.0, 0.0, -0.0] {
            assert!(matches!(
                domain::ln(x),
                Err(FormulaError::OutOfDomain { .. })
            ));
        }
        for x in [0.0, -0.0] {
            assert_eq!(domain::divide(1.0, x), Err(FormulaError::DivisionByZero));
        }
        assert!(matches!(
            domain::divide(f64::MAX, f64::MIN_POSITIVE),
            Err(FormulaError::NonFiniteResult { .. })
        ));
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(domain::sqrt(value).is_err());
            assert!(domain::ln(value).is_err());
            assert!(domain::divide(value, 1.0).is_err());
            assert!(domain::divide(1.0, value).is_err());
        }
    }

    #[test]
    fn physical_domains_distinguish_zero_limits_from_invalid_inputs() {
        for mass in [-1.0, 0.0, -0.0] {
            assert!(ballistic_coefficient_checked(mass, 1.0, 1.0).is_err());
            assert!(tsiolkovsky_delta_v_checked(300.0, 9.81, 1000.0, mass).is_err());
        }
        assert!(tsiolkovsky_delta_v_checked(300.0, 9.81, 1.0, 2.0).is_err());
        assert_eq!(
            tsiolkovsky_delta_v_checked(f64::MAX, f64::MAX, 1.0, 1.0),
            Ok(0.0)
        );
        assert!(
            semi_major_axis_decay_rate_checked(7e6, -1.0, 2.0, 10.0, 1000.0, 3.986e14).is_err()
        );
        assert_eq!(
            semi_major_axis_decay_rate_checked(7e6, 0.0, 2.0, 10.0, 1000.0, 3.986e14),
            Ok(0.0)
        );
        assert!(bernoulli_pressure_checked(1.0, -1.0, 1.0, 1.0, 1.0).is_err());
        assert_eq!(
            bernoulli_pressure_checked(10.0, 2.0, 1.0, 0.0, 1.0),
            Ok(9.0)
        );
        for gravity in [0.0, -0.0] {
            assert!(matches!(
                bernoulli_report_checked(10.0, 2.0, 1.0, gravity, 1.0),
                Err(FormulaError::DivisionByZero)
            ));
        }
    }

    #[test]
    fn finite_inputs_cannot_silently_produce_nonfinite_success() {
        assert!(matches!(
            kepler_period_checked(1.0, f64::MAX),
            Err(FormulaError::NonFiniteResult { .. })
        ));
        assert!(ballistic_coefficient_checked(1.0, f64::MIN_POSITIVE, f64::MIN_POSITIVE).is_err());
        assert!(tsiolkovsky_delta_v_checked(f64::MAX, 10.0, 2.0, 1.0).is_err());
        assert!(bernoulli_pressure_checked(0.0, f64::MAX, f64::MAX, 1.0, 1.0).is_err());
        assert!(fourier_conduction_checked(f64::MAX, -f64::MAX, 1.0, 1.0, 1.0).is_err());
        assert!(mps_formula::spaceflight::kepler_period(1.0, f64::MAX).is_none());
    }

    #[test]
    fn documented_insulator_limit_is_the_only_infinite_conduction_output() {
        for (k, area) in [(0.0, 2.0), (10.0, 0.0), (0.0, 0.0)] {
            let report = fourier_conduction_checked(400.0, 300.0, k, area, 0.5).unwrap();
            assert_eq!(report.thermal_resistance, f64::INFINITY);
            assert_eq!(report.heat_rate, 0.0);
            assert!(report.heat_flux.is_finite());
            let mut out = HeatConductionReport::default();
            assert_eq!(
                thermal_fourier_conduction(400.0, 300.0, k, area, 0.5, &mut out),
                Bool::TRUE
            );
            assert_eq!(error_code(), ERR_OK);
            assert_eq!(out.thermal_resistance, f64::INFINITY);
        }
    }

    #[test]
    fn pure_api_leaves_ffi_error_slot_untouched() {
        set_error(ERR_NULL_POINTER, "existing error");
        assert_eq!(ballistic_coefficient_checked(10.0, 2.0, 5.0), Ok(1.0));
        assert!(ballistic_coefficient_checked(-1.0, 2.0, 5.0).is_err());
        assert_eq!(error_code(), ERR_NULL_POINTER);
        let error = domain::positive(-1.0, "mass").unwrap_err();
        assert_eq!(error.to_string(), "mass must be positive");
    }

    // ---- E1: checked-formula coverage ratchet ----
    //
    // Every new `*_checked` formula must have at least one happy-path
    // assertion and one domain-rejection assertion in domain.rs. The gate (`every_checked_formula_is_covered`)
    // source-scans the total number of `pub fn *_checked`, and a ratchet constant pins the covered count,
    // so adding a formula without tests turns red - more reliable than remembering to add them.

    /// Coverage ratchet: this file must directly call at least this many distinct checked formulas.
    /// Raising rule: after wiring a new formula into `checked_formulas_full_coverage` below,
    /// bump it by 1 at the same time; lowering it is forbidden.
    const CHECKED_COVERAGE_RATCHET: usize = 20;

    #[test]
    fn checked_coverage_ratchet_counts_every_checked_formula() {
        use mps_formula::gravitational_models::spherical_harmonics_acceleration_checked;
        use mps_formula::spaceflight::debris::radiation_absorbed_dose_checked;
        use mps_formula::spaceflight::thermal::{
            heat_pipe_thermal_resistance_checked, radiator_power_checked,
            reentry_peak_g_load_checked, single_phase_loop_heat_transfer_checked,
            sutton_graves_heat_rate_checked, thermal_balance_checked,
        };
        use mps_formula::spaceflight::{
            bi_elliptic_transfer_delta_v_checked, combined_maneuver_delta_v_checked,
            hohmann_transfer_checked,
        };

        // The 7 already covered ones (earlier tests each also have a happy path) are named function by function here,
        // so the claim "this formula is tested elsewhere" is a compile-time-visible reference rather than a comment.
        let _ = ballistic_coefficient_checked;
        let _ = kepler_period_checked;
        let _ = tsiolkovsky_delta_v_checked;
        let _ = semi_major_axis_decay_rate_checked;
        let _ = bernoulli_pressure_checked;
        let _ = bernoulli_report_checked;
        let _ = fourier_conduction_checked;

        // The 11 newly added ones: one happy path + one domain rejection each.
        // hohmann
        let h = hohmann_transfer_checked(3.986e14, 7e6, 4.2e7).unwrap();
        assert!(h.delta_v1 > 0.0 && h.delta_v2 > 0.0);
        assert!(hohmann_transfer_checked(1.0, -1.0, 2.0).is_err());
        // bi-elliptic
        let (dv1, dv2, _, _) =
            bi_elliptic_transfer_delta_v_checked(3.986e14, 7e6, 4.2e7, 8e7).unwrap();
        assert!(dv1 > 0.0 && dv2 > 0.0);
        assert!(bi_elliptic_transfer_delta_v_checked(1.0, -1.0, 2.0, 3.0).is_err());
        // combined
        let (cdv1, _, _) = combined_maneuver_delta_v_checked(3.986e14, 7e6, 4.2e7, 0.1).unwrap();
        assert!(cdv1 > 0.0);
        assert!(combined_maneuver_delta_v_checked(1.0, -1.0, 2.0, 0.1).is_err());
        // radiation dose
        assert!(radiation_absorbed_dose_checked(10.0, 2.0, 1.0).unwrap() > 0.0);
        assert!(radiation_absorbed_dose_checked(10.0, -1.0, 1.0).is_err());
        // heat pipe
        let hp = heat_pipe_thermal_resistance_checked(0.1, 0.2, 0.3, 0.4).unwrap();
        assert!(hp > 0.0);
        assert!(heat_pipe_thermal_resistance_checked(f64::NAN, 0.2, 0.3, 0.4).is_err());
        // radiator power
        let rp = radiator_power_checked(2.0, 0.9, 300.0, 3.0, 500.0).unwrap();
        assert!(rp.net_power.is_finite());
        assert!(radiator_power_checked(-1.0, 0.9, 300.0, 3.0, 500.0).is_err());
        // reentry peak g
        assert!(reentry_peak_g_load_checked(0.5, 7800.0, 2.0, 8500.0).unwrap() > 0.0);
        assert!(reentry_peak_g_load_checked(-0.5, 7800.0, 2.0, 8500.0).is_err());
        // single-phase loop
        let lp = single_phase_loop_heat_transfer_checked(0.5, 4180.0, 300.0, 1000.0).unwrap();
        assert!(lp.outlet_temperature > 300.0);
        assert!(single_phase_loop_heat_transfer_checked(-0.5, 4180.0, 300.0, 1000.0).is_err());
        // sutton-graves
        assert!(sutton_graves_heat_rate_checked(1e-4, 7800.0, 0.5, 1.7415e-4).unwrap() >= 0.0);
        assert!(sutton_graves_heat_rate_checked(f64::NAN, 7800.0, 0.5, 1.7415e-4).is_err());
        // thermal balance
        let tb = thermal_balance_checked(500.0, 100.0, 2.0, 0.9).unwrap();
        assert!(tb.equilibrium_temperature.is_finite());
        assert!(thermal_balance_checked(f64::INFINITY, 100.0, 2.0, 0.9).is_err());
        // spherical harmonics: non-finite position → NonFiniteInput (body parameters use the built-in Earth).
        use mps_formula::celestial_data::EARTH;
        use mps_formula::ffi::Vec3;
        // specific orbital energy and Keplerian elements: a circular LEO state
        // has negative energy and e ≈ 0; a zero radius has neither.
        use mps_formula::integrators::{keplerian_elements_checked, specific_energy_checked};
        let gm = 3.986e14;
        let r = Vec3 {
            x: 7e6,
            y: 0.0,
            z: 0.0,
        };
        let v = Vec3 {
            x: 0.0,
            y: (gm / 7e6_f64).sqrt(),
            z: 0.0,
        };
        assert!(specific_energy_checked(r, v, gm).unwrap() < 0.0);
        assert!(specific_energy_checked(Vec3::default(), v, gm).is_none());
        let elements = keplerian_elements_checked(r, v, gm).unwrap();
        assert!((elements.semi_major_axis - 7e6).abs() < 1.0);
        assert!(elements.eccentricity < 1e-9);
        assert!(keplerian_elements_checked(Vec3::default(), v, gm).is_none());
        assert!(
            spherical_harmonics_acceleration_checked(
                Vec3 {
                    x: f64::NAN,
                    y: 0.0,
                    z: 7e6
                },
                &EARTH,
                2
            )
            .is_err()
        );
        let acc = spherical_harmonics_acceleration_checked(
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 7e6,
            },
            &EARTH,
            2,
        )
        .unwrap();
        assert!(acc.x.is_finite() && acc.y.is_finite() && acc.z.is_finite());
    }

    /// Earth-Moon mass ratio. L4 of the circular restricted three-body problem
    /// is an equilibrium, so a particle at rest there has zero acceleration.
    const CR3BP_MU: f64 = 0.01215;

    fn cr3bp_l4(mu: f64) -> Vec3 {
        use mps_formula::spaceflight::debris::lagrange_equilateral_coords;
        let (x, y, _, _) = lagrange_equilateral_coords(mu).expect("finite mu");
        Vec3 { x, y, z: 0.0 }
    }

    #[test]
    fn cr3bp_l4_at_rest_has_near_zero_acceleration() {
        use mps_formula::spaceflight::debris::cr3bp_acceleration;
        let accel =
            cr3bp_acceleration(cr3bp_l4(CR3BP_MU), Vec3::default(), CR3BP_MU).expect("in domain");
        let tol = 1e-12;
        assert!(
            accel.x.abs() < tol && accel.y.abs() < tol && accel.z.abs() < tol,
            "L4 acceleration {accel:?} exceeds {tol}"
        );
    }

    #[test]
    fn cr3bp_y_velocity_adds_coriolis_to_x_acceleration() {
        use mps_formula::spaceflight::debris::cr3bp_acceleration;
        let position = cr3bp_l4(CR3BP_MU);
        let rest = cr3bp_acceleration(position, Vec3::default(), CR3BP_MU).expect("rest");
        let vy = 0.25;
        let moving = cr3bp_acceleration(
            position,
            Vec3 {
                x: 0.0,
                y: vy,
                z: 0.0,
            },
            CR3BP_MU,
        )
        .expect("moving");
        let delta = moving.x - rest.x;
        assert!(
            (delta - 2.0 * vy).abs() < 1e-12,
            "Coriolis increment {delta} is not 2*vy"
        );
    }

    #[test]
    fn blast_impulse_scaled_follows_hopkinson_cranz() {
        use mps_formula::disasters::blast_impulse_scaled;

        // 1 kg TNT at 1 m with I_ref = 1 Pa·s is the reference impulse itself.
        let reference = blast_impulse_scaled(1.0, 1.0, 1.0).expect("reference");
        assert!((reference - 1.0).abs() < 1.0e-12);

        // Impulse decays as 1/r, so doubling the range halves the impulse.
        let doubled_range = blast_impulse_scaled(1.0, 2.0, 1.0).expect("doubled range");
        assert!((doubled_range - 0.5).abs() < 1.0e-12);

        // W^(1/3): 8 kg at the same range is twice the reference (8^(1/3) = 2).
        let eight_kg = blast_impulse_scaled(8.0, 1.0, 1.0).expect("8 kg");
        assert!((eight_kg - 2.0).abs() < 1.0e-12);

        assert!(blast_impulse_scaled(0.0, 1.0, 1.0).is_none());
        assert!(blast_impulse_scaled(-1.0, 1.0, 1.0).is_none());
        assert!(blast_impulse_scaled(1.0, 0.0, 1.0).is_none());
        assert!(blast_impulse_scaled(1.0, -1.0, 1.0).is_none());
        assert!(blast_impulse_scaled(1.0, 1.0, -1.0).is_none());
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(blast_impulse_scaled(bad, 1.0, 1.0).is_none());
            assert!(blast_impulse_scaled(1.0, bad, 1.0).is_none());
            assert!(blast_impulse_scaled(1.0, 1.0, bad).is_none());
        }
        // Zero reference impulse is a valid non-negative input.
        assert_eq!(blast_impulse_scaled(1.0, 1.0, 0.0), Some(0.0));
    }

    #[test]
    fn cr3bp_jacobi_constant_at_rest_on_l4_is_finite() {
        use mps_formula::spaceflight::debris::cr3bp_jacobi_constant;
        let value = cr3bp_jacobi_constant(cr3bp_l4(CR3BP_MU), Vec3::default(), CR3BP_MU)
            .expect("Jacobi is defined on L4");
        assert!(value.is_finite());
    }

    /// Isothermal single-orifice leak. Density is frozen at the step start and
    /// the oxygen mass fraction is not updated by the outflow itself.
    #[test]
    fn cabin_leak_zero_pressure_difference_has_no_flow() {
        use mps_formula::spaceflight::debris::cabin_leak_step;
        let (pressure, oxygen, mass_out) =
            cabin_leak_step(2.0, 101_325.0, 101_325.0, 0.23, 1.0e-4, 0.05, 293.15)
                .expect("equal pressures are in domain");
        assert_eq!(mass_out, 0.0);
        assert_eq!(pressure, 101_325.0);
        assert_eq!(oxygen, 101_325.0 * 0.23);
    }

    #[test]
    fn cabin_leak_positive_difference_drops_pressure_and_keeps_mass_fraction() {
        use mps_formula::spaceflight::debris::cabin_leak_step;
        let pressure_in = 101_325.0;
        let fraction = 0.21;
        let (pressure, oxygen, mass_out) =
            cabin_leak_step(2.0, pressure_in, 0.0, fraction, 1.0e-4, 0.05, 293.15)
                .expect("positive difference is in domain");
        assert!(mass_out > 0.0);
        assert!(pressure < pressure_in);
        assert!(pressure > 0.0);
        assert!(
            (oxygen - pressure * fraction).abs() <= 1e-9 * pressure,
            "oxygen partial {oxygen} is not new total pressure times mass fraction"
        );
    }

    #[test]
    fn cabin_leak_zero_orifice_area_is_unchanged() {
        use mps_formula::spaceflight::debris::cabin_leak_step;
        let (pressure, oxygen, mass_out) =
            cabin_leak_step(2.0, 80_000.0, 0.0, 0.21, 0.0, 1.0, 293.15)
                .expect("zero area is in domain");
        assert_eq!(mass_out, 0.0);
        assert_eq!(pressure, 80_000.0);
        assert_eq!(oxygen, 80_000.0 * 0.21);
    }

    /// Gate: the source count of `pub fn *_checked` must not exceed the ratchet (new ones must come with tests),
    /// nor fall below it (when a formula is deleted the ratchet must be lowered too, preventing inflated coverage).
    #[test]
    fn every_checked_formula_is_covered_by_domain_tests() {
        let checked_count = count_checked_formulas();
        assert_eq!(
            checked_count, CHECKED_COVERAGE_RATCHET,
            "checked formula count {checked_count} ≠ ratchet {CHECKED_COVERAGE_RATCHET}: \
             a new `*_checked` formula must be wired into a coverage test in domain.rs before raising the ratchet; \
             deleting a formula means lowering it. Lowering the ratchet to skip coverage is forbidden."
        );
    }

    /// Counts `pub fn *_checked` definitions in mps-formula sources (recursive per-file read,
    /// test-crate only, no build script).
    fn count_checked_formulas() -> usize {
        let manifest = env!("CARGO_MANIFEST_DIR");
        let formula_root = std::path::Path::new(manifest)
            .parent()
            .unwrap()
            .join("mps-formula/src");
        let mut count = 0usize;
        let mut stack = vec![formula_root];
        while let Some(dir) = stack.pop() {
            for entry in std::fs::read_dir(&dir).expect("read formula src") {
                let entry = entry.expect("dir entry");
                let path = entry.path();
                if path.is_dir() {
                    stack.push(path);
                } else if path.extension().and_then(|e| e.to_str()) == Some("rs") {
                    let text = std::fs::read_to_string(&path).expect("read rs");
                    let mut rest = text.as_str();
                    while let Some(i) = rest.find("pub fn ") {
                        rest = &rest[i + "pub fn ".len()..];
                        let name: &str = rest
                            .split(|c: char| !c.is_alphanumeric() && c != '_')
                            .next()
                            .unwrap_or("");
                        if name.ends_with("_checked") {
                            count += 1;
                        }
                    }
                }
            }
        }
        count
    }
}
