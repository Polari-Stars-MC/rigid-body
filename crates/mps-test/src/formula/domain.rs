//! Numeric-domain contract tests for the pure formula layer and its FFI adapters.

#[cfg(test)]
mod tests {
    use mps_formula::domain::{self, FormulaError};
    use mps_formula::error::{ERR_NULL_POINTER, ERR_OK, error_code, set_error};
    use mps_formula::ffi::Vec3;
    use mps_formula::ffi::{Bool, HeatConductionReport};
    use mps_formula::fluid::{bernoulli_pressure_checked, bernoulli_report_checked};
    use mps_formula::spaceflight::{
        ballistic_coefficient_checked, burn_shifts_center, disembark_velocity,
        kepler_period_checked, semi_major_axis_decay_rate_checked, tank_center_of_mass,
        tsiolkovsky_delta_v_checked,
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

    /// Propellant burn shifts the composite center along the tank axis.
    ///
    /// The free surface is assumed to fall parallel to itself, so the
    /// propellant center moves linearly from the full-tank center toward the
    /// dry center. This is a simplification, not an arbitrary tank shape, and
    /// the result is a position only: it does not rewrite a rigid-body inertia
    /// tensor.
    #[test]
    fn tank_center_of_mass_moves_from_dry_to_full_weighted_center() {
        let dry = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let full = Vec3 {
            x: 0.0,
            y: 4.0,
            z: 0.0,
        };
        let dry_mass = 100.0;
        let propellant_mass = 100.0;

        let empty = tank_center_of_mass(dry_mass, dry, propellant_mass, full, 0.0).unwrap();
        assert_eq!(empty.x, dry.x);
        assert_eq!(empty.y, dry.y);
        assert_eq!(empty.z, dry.z);

        // Full tank: propellant center stays at `full`, so the composite is
        // the ordinary mass-weighted center. Equal masses put it halfway.
        let filled = tank_center_of_mass(dry_mass, dry, propellant_mass, full, 1.0).unwrap();
        assert_eq!(filled.x, 0.0);
        assert_eq!(filled.y, 2.0);
        assert_eq!(filled.z, 0.0);

        // Half full: current propellant mass is 50 and its center has moved
        // halfway toward the dry center (y = 2). Weighted center is
        // (100 * 0 + 50 * 2) / 150 = 2/3, strictly between empty and full.
        let half = tank_center_of_mass(dry_mass, dry, propellant_mass, full, 0.5).unwrap();
        assert_eq!(half.x, 0.0);
        assert!((half.y - (2.0 / 3.0)).abs() < 1e-12);
        assert_eq!(half.z, 0.0);
        assert!(half.y > empty.y && half.y < filled.y);

        assert!(tank_center_of_mass(dry_mass, dry, propellant_mass, full, -0.1).is_none());
        assert!(tank_center_of_mass(dry_mass, dry, propellant_mass, full, 1.1).is_none());
        assert!(tank_center_of_mass(-1.0, dry, propellant_mass, full, 1.0).is_none());
        assert!(tank_center_of_mass(dry_mass, dry, -1.0, full, 1.0).is_none());
        assert!(tank_center_of_mass(0.0, dry, propellant_mass, full, 0.0).is_none());
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(tank_center_of_mass(bad, dry, propellant_mass, full, 1.0).is_none());
            assert!(tank_center_of_mass(dry_mass, dry, propellant_mass, full, bad).is_none());
        }
    }

    /// A finite burn consumes propellant and shifts the composite center toward
    /// the dry center. The result is the remaining propellant mass and a
    /// position only: it does not rewrite a rigid body.
    #[test]
    fn burn_shifts_center_moves_toward_dry_center_as_propellant_is_consumed() {
        let dry = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let full = Vec3 {
            x: 0.0,
            y: 4.0,
            z: 0.0,
        };
        let dry_mass = 100.0;
        let propellant_mass = 100.0;

        let full_center = tank_center_of_mass(dry_mass, dry, propellant_mass, full, 1.0).unwrap();
        let (remaining_half, half_center) =
            burn_shifts_center(dry_mass, dry, propellant_mass, full, propellant_mass * 0.5)
                .unwrap();
        assert_eq!(remaining_half, propellant_mass * 0.5);
        let half_from_tank =
            tank_center_of_mass(dry_mass, dry, propellant_mass, full, 0.5).unwrap();
        assert_eq!(half_center.x, half_from_tank.x);
        assert_eq!(half_center.y, half_from_tank.y);
        assert_eq!(half_center.z, half_from_tank.z);
        // Half consumed sits closer to the dry center than the full tank.
        assert!(half_center.y.abs() < full_center.y.abs());

        let (remaining_empty, empty_center) =
            burn_shifts_center(dry_mass, dry, propellant_mass, full, propellant_mass).unwrap();
        assert_eq!(remaining_empty, 0.0);
        assert_eq!(empty_center.x, dry.x);
        assert_eq!(empty_center.y, dry.y);
        assert_eq!(empty_center.z, dry.z);

        assert!(burn_shifts_center(dry_mass, dry, propellant_mass, full, -0.1).is_none());
        assert!(
            burn_shifts_center(dry_mass, dry, propellant_mass, full, propellant_mass + 1.0)
                .is_none()
        );
        assert!(burn_shifts_center(-1.0, dry, propellant_mass, full, 0.0).is_none());
        assert!(burn_shifts_center(0.0, dry, 0.0, full, 0.0).is_none());
    }

    /// Dropping the lower stage leaves only the upper stage's dry mass plus
    /// its propellant. The lower dry mass is checked, not added, and the
    /// ledger carries no separation velocity.
    #[test]
    fn stage_mass_after_separation_drops_lower_dry_mass() {
        use mps_formula::spaceflight::stage_mass_after_separation;

        let upper = stage_mass_after_separation(100.0, 20.0, 500.0).unwrap();
        assert_eq!(upper, 120.0);

        assert!(stage_mass_after_separation(100.0, 20.0, -1.0).is_none());
        assert!(stage_mass_after_separation(-1.0, 20.0, 500.0).is_none());
        assert!(stage_mass_after_separation(100.0, -1.0, 500.0).is_none());
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(stage_mass_after_separation(bad, 20.0, 500.0).is_none());
            assert!(stage_mass_after_separation(100.0, bad, 500.0).is_none());
            assert!(stage_mass_after_separation(100.0, 20.0, bad).is_none());
        }
    }

    /// A separation impulse changes the upper stage's speed by impulse / mass.
    ///
    /// The result is a scalar speed increment with no direction. It does not
    /// spawn a rigid body. The equal-and-opposite lower-stage change is not
    /// returned, because that stage's mass is not a parameter.
    #[test]
    fn separation_delta_v_is_impulse_over_upper_mass() {
        use mps_formula::spaceflight::separation_delta_v;

        let delta_v = separation_delta_v(1000.0, 500.0).unwrap();
        assert_eq!(delta_v, 2.0);

        assert_eq!(separation_delta_v(0.0, 500.0), Some(0.0));
        assert!(separation_delta_v(1000.0, 0.0).is_none());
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

    /// One-dimensional steady nozzle pressure term. Not wired into `rocket_burn_step`.
    #[test]
    fn nozzle_exit_velocity_follows_back_pressure() {
        use mps_formula::spaceflight::propulsion::nozzle_exit_velocity;

        let ve = 3_000.0;
        let pe = 40_000.0;
        let area = 0.5;
        let flow = 10.0;

        let vacuum = nozzle_exit_velocity(ve, pe, 0.0, area, flow).expect("vacuum");
        let sea = nozzle_exit_velocity(ve, pe, 101_325.0, area, flow).expect("sea level");
        assert!(
            vacuum > sea,
            "vacuum {vacuum} should exceed sea level {sea}"
        );

        let matched = nozzle_exit_velocity(ve, pe, pe, area, flow).expect("matched");
        assert_eq!(matched, ve);

        // Over-expanded, but the pressure term does not reverse the exhaust.
        let over = nozzle_exit_velocity(ve, pe, pe + 20_000.0, area, flow).expect("over-expanded");
        assert!(over < ve);
        assert!(over >= 0.0);

        // A larger adverse pressure still cannot drive the result negative.
        let stalled = nozzle_exit_velocity(ve, 0.0, 1.0e8, area, flow).expect("clamped");
        assert_eq!(stalled, 0.0);

        assert!(nozzle_exit_velocity(ve, pe, 0.0, area, 0.0).is_none());
        assert!(nozzle_exit_velocity(ve, pe, 0.0, area, -1.0).is_none());
        assert!(nozzle_exit_velocity(ve, pe, 0.0, -0.1, flow).is_none());
        assert_eq!(nozzle_exit_velocity(ve, 0.0, 0.0, 0.0, flow), Some(ve));
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(nozzle_exit_velocity(bad, pe, 0.0, area, flow).is_none());
            assert!(nozzle_exit_velocity(ve, bad, 0.0, area, flow).is_none());
            assert!(nozzle_exit_velocity(ve, pe, bad, area, flow).is_none());
            assert!(nozzle_exit_velocity(ve, pe, 0.0, bad, flow).is_none());
            assert!(nozzle_exit_velocity(ve, pe, 0.0, area, bad).is_none());
        }
    }

    #[test]
    fn cr3bp_jacobi_constant_at_rest_on_l4_is_finite() {
        use mps_formula::spaceflight::debris::cr3bp_jacobi_constant;
        let value = cr3bp_jacobi_constant(cr3bp_l4(CR3BP_MU), Vec3::default(), CR3BP_MU)
            .expect("Jacobi is defined on L4");
        assert!(value.is_finite());
    }

    /// Two equal, opposite thrusters on a symmetric moment arm cancel force and
    /// leave a pure couple. Right-handed: `i × j = +k`, so `j × i = -k`.
    #[test]
    fn rcs_pair_cancels_force_and_couples_about_the_expected_axis() {
        use mps_formula::spaceflight::rotation::rcs_force_and_torque;

        let thrust = 10.0;
        let arm = 2.0;
        let (force, torque) = rcs_force_and_torque(
            &[
                Vec3 {
                    x: arm,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: -arm,
                    y: 0.0,
                    z: 0.0,
                },
            ],
            &[
                Vec3 {
                    x: 0.0,
                    y: 1.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 0.0,
                    y: -1.0,
                    z: 0.0,
                },
            ],
            &[thrust, thrust],
        )
        .expect("symmetric pair is in domain");
        assert_eq!(force.x, 0.0);
        assert_eq!(force.y, 0.0);
        assert_eq!(force.z, 0.0);
        // (+arm * i) × (thrust * j) = +arm*thrust * k, and
        // (-arm * i) × (-thrust * j) = +arm*thrust * k. The couple is +z
        // with magnitude 2 * arm * thrust. It is not -k: j × i = -k.
        assert_eq!(torque.x, 0.0);
        assert_eq!(torque.y, 0.0);
        assert_eq!(torque.z, 2.0 * arm * thrust);

        // A single +y thruster at +x: force equals the thrust along +y, and
        // |r × F| = arm * thrust along +z (i × j = +k).
        let (one_force, one_torque) = rcs_force_and_torque(
            &[Vec3 {
                x: arm,
                y: 0.0,
                z: 0.0,
            }],
            &[Vec3 {
                x: 0.0,
                y: 2.0,
                z: 0.0,
            }],
            &[thrust],
        )
        .expect("one thruster is in domain");
        assert_eq!(one_force.x, 0.0);
        assert_eq!(one_force.y, thrust);
        assert_eq!(one_force.z, 0.0);
        assert_eq!(one_torque.x, 0.0);
        assert_eq!(one_torque.y, 0.0);
        assert_eq!(one_torque.z, arm * thrust);
        assert_eq!(one_torque.z.abs(), arm * thrust);

        let (zero_force, zero_torque) = rcs_force_and_torque(
            &[Vec3 {
                x: arm,
                y: 0.0,
                z: 0.0,
            }],
            &[Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            }],
            &[0.0],
        )
        .expect("zero thrust is in domain");
        assert_eq!((zero_force.x, zero_force.y, zero_force.z), (0.0, 0.0, 0.0));
        assert_eq!(
            (zero_torque.x, zero_torque.y, zero_torque.z),
            (0.0, 0.0, 0.0)
        );

        assert!(rcs_force_and_torque(&[], &[Vec3::default()], &[]).is_none());
        assert!(
            rcs_force_and_torque(
                &[Vec3::default()],
                &[Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                }],
                &[thrust],
            )
            .is_none()
        );
        assert!(
            rcs_force_and_torque(
                &[Vec3::default()],
                &[Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                }],
                &[-thrust],
            )
            .is_none()
        );
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(
                rcs_force_and_torque(
                    &[Vec3 {
                        x: bad,
                        y: 0.0,
                        z: 0.0,
                    }],
                    &[Vec3 {
                        x: 1.0,
                        y: 0.0,
                        z: 0.0,
                    }],
                    &[thrust],
                )
                .is_none()
            );
            assert!(
                rcs_force_and_torque(
                    &[Vec3::default()],
                    &[Vec3 {
                        x: bad,
                        y: 1.0,
                        z: 0.0,
                    }],
                    &[thrust],
                )
                .is_none()
            );
            assert!(
                rcs_force_and_torque(
                    &[Vec3::default()],
                    &[Vec3 {
                        x: 1.0,
                        y: 0.0,
                        z: 0.0,
                    }],
                    &[bad],
                )
                .is_none()
            );
        }
    }

    /// Propellant-aware RCS step. With a full tank the resultant matches
    /// `rcs_force_and_torque` and the mass drops by `sum(thrust) * dt / (Isp * g0)`.
    /// An empty tank scales every thrust to zero, so force and torque are zero.
    #[test]
    fn rcs_propellant_step_full_tank_matches_force_and_empty_tank_is_zero() {
        use mps_formula::spaceflight::rotation::{rcs_force_and_torque, rcs_propellant_step};

        let positions = [Vec3 {
            x: 2.0,
            y: 0.0,
            z: 0.0,
        }];
        let directions = [Vec3 {
            x: 0.0,
            y: 1.0,
            z: 0.0,
        }];
        let thrusts = [10.0];
        let specific_impulse = 220.0;
        let dt = 0.5;
        let propellant = 5.0;
        let (ideal_force, ideal_torque) =
            rcs_force_and_torque(&positions, &directions, &thrusts).expect("thruster is in domain");
        let (force, torque, remaining) = rcs_propellant_step(
            &positions,
            &directions,
            &thrusts,
            specific_impulse,
            propellant,
            dt,
        )
        .expect("full tank is in domain");
        assert_eq!(
            (force.x, force.y, force.z),
            (ideal_force.x, ideal_force.y, ideal_force.z)
        );
        assert_eq!(
            (torque.x, torque.y, torque.z),
            (ideal_torque.x, ideal_torque.y, ideal_torque.z)
        );
        let consumed = thrusts[0] / (specific_impulse * 9.80665) * dt;
        assert!(consumed < propellant);
        assert!((remaining - (propellant - consumed)).abs() <= 1e-12);

        let (empty_force, empty_torque, empty_remaining) =
            rcs_propellant_step(&positions, &directions, &thrusts, specific_impulse, 0.0, dt)
                .expect("empty tank is in domain");
        assert_eq!(
            (empty_force.x, empty_force.y, empty_force.z),
            (0.0, 0.0, 0.0)
        );
        assert_eq!(
            (empty_torque.x, empty_torque.y, empty_torque.z),
            (0.0, 0.0, 0.0)
        );
        assert_eq!(empty_remaining, 0.0);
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

    /// Explicit Euler step of the slosh pendulum. A hanging pendulum at rest with
    /// no lateral acceleration has a zero derivative, so one step stays at rest.
    /// The step does not write a force back onto a rigid body.
    #[test]
    fn slosh_pendulum_step_rest_stays_at_rest() {
        use mps_formula::spaceflight::dynamics::slosh_pendulum_step;
        let (angle, rate) = slosh_pendulum_step(0.0, 0.0, 1.0, 0.0, 0.0, 9.81, 0.01)
            .expect("resting pendulum is in domain");
        assert_eq!(angle, 0.0);
        assert_eq!(rate, 0.0);
        assert!(slosh_pendulum_step(0.0, 0.0, 1.0, 0.0, 0.0, 9.81, 0.0).is_none());
    }

    /// One frozen Sutton-Graves step. Energy is `q * area * dt` in joules and
    /// is not written onto a rigid body. There is no heat capacity, ablation,
    /// or radiative cooling in the step.
    #[test]
    fn reentry_heat_step_is_flux_times_area_times_dt() {
        use mps_formula::spaceflight::thermal::{reentry_heat_step, sutton_graves_heat_rate};

        let density = 1.0e-4;
        let speed = 7800.0;
        let nose_radius = 0.5;
        let area = 1.2;
        let dt = 0.05;
        // Same Earth coefficient the step passes to `sutton_graves_heat_rate`.
        let planet_k = 1.83e-4;
        let heat_rate = sutton_graves_heat_rate(density, speed, nose_radius, planet_k)
            .expect("sample stagnation heat rate");
        let energy =
            reentry_heat_step(density, speed, nose_radius, dt, area).expect("sample heat step");
        assert_eq!(energy, heat_rate * area * dt);

        assert!(reentry_heat_step(density, speed, nose_radius, 0.0, area).is_none());
    }

    #[test]
    fn solar_panel_power_is_zero_when_the_sun_is_occulted() {
        use mps_formula::spaceflight::propulsion::{solar_panel_power, solar_panel_power_occulted};

        let flux = 1361.0;
        let area = 2.0;
        let efficiency = 0.3;
        let angle = 0.0;
        let degradation = 1.0;

        assert_eq!(
            solar_panel_power_occulted(flux, area, efficiency, angle, degradation, false),
            Some(0.0)
        );

        let direct = solar_panel_power(flux, area, efficiency, angle, degradation)
            .expect("illuminated panel is in domain")
            .electrical_power;
        assert_eq!(
            solar_panel_power_occulted(flux, area, efficiency, angle, degradation, true),
            Some(direct)
        );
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

    /// Jet power is `P = T * v_e / (2 * efficiency)`. Ample power returns the
    /// requested thrust; power that covers only half of that jet power returns
    /// `T_max`. Efficiency outside `(0, 1]` is out of domain.
    #[test]
    fn hall_thrust_is_limited_by_available_electric_power() {
        use mps_formula::spaceflight::propulsion::hall_thrust_limited;

        let mass_flow = 0.5;
        let exhaust_speed = 4.0;
        let efficiency = 0.5;
        let requested = mass_flow * exhaust_speed;

        assert_eq!(
            hall_thrust_limited(mass_flow, exhaust_speed, 16.0, efficiency),
            Some(requested)
        );

        let half_power = 4.0;
        let max_thrust = 2.0 * efficiency * half_power / exhaust_speed;
        assert_eq!(
            hall_thrust_limited(mass_flow, exhaust_speed, half_power, efficiency),
            Some(max_thrust)
        );

        assert!(hall_thrust_limited(mass_flow, exhaust_speed, 16.0, 0.0).is_none());
    }

    /// Lumped heat capacity after one frozen Sutton-Graves step. The temperature
    /// rise is the step energy divided by heat capacity. There is no ablation,
    /// no radiative cooling, and the heat is not written onto a rigid body.
    #[test]
    fn reentry_temperature_step_rises_by_energy_over_heat_capacity() {
        use mps_formula::spaceflight::thermal::{reentry_heat_step, reentry_temperature_step};

        let density = 1.0e-4;
        let speed = 7800.0;
        let nose_radius = 0.5;
        let area = 1.2;
        let dt = 0.05;
        let heat_capacity = 500.0;
        // Zero is finite, so it stays in domain, and adding it does not round
        // the rise. `(T + dE) - T` is then bitwise-equal to `dE`.
        let temperature = 0.0;
        let energy =
            reentry_heat_step(density, speed, nose_radius, dt, area).expect("sample heat step");
        let next = reentry_temperature_step(
            density,
            speed,
            nose_radius,
            dt,
            area,
            heat_capacity,
            temperature,
        )
        .expect("sample temperature step");
        assert_eq!(next - temperature, energy / heat_capacity);
        assert!(
            reentry_temperature_step(density, speed, nose_radius, dt, area, 0.0, temperature,)
                .is_none()
        );
    }

    /// Each distance keeps its own `1/r` impulse. The results are not shares
    /// of one total. A non-positive distance rejects the whole set.
    #[test]
    fn blast_impulse_shares_scales_each_distance() {
        use mps_formula::disasters::blast_impulse_shares;

        let shares = blast_impulse_shares(1.0, &[1.0, 2.0], 1.0).expect("two distances");
        assert_eq!(shares.len(), 2);
        assert!((shares[0] - 1.0).abs() < 1.0e-12);
        assert!((shares[1] - 0.5).abs() < 1.0e-12);

        assert!(blast_impulse_shares(1.0, &[1.0, 0.0], 1.0).is_none());
    }

    /// Restoring torque of a slosh pendulum about its hang point. Zero angle has
    /// zero moment arm. For a small angle, `sin(angle)` is approximately `angle`,
    /// so the torque is approximately `m * g * l * angle`. The value is not
    /// written onto a rigid body and does not advance the pendulum state.
    #[test]
    fn slosh_torque_is_mass_gravity_length_sine() {
        use mps_formula::spaceflight::dynamics::slosh_torque;

        let mass = 2.0;
        let length = 1.5;
        let gravity = 9.81;
        assert_eq!(slosh_torque(mass, length, 0.0, gravity), Some(0.0));

        let angle = 1.0e-4;
        let torque = slosh_torque(mass, length, angle, gravity).expect("small angle is in domain");
        let approx = mass * gravity * length * angle;
        assert!((torque - approx).abs() / approx < 1.0e-8);

        assert!(slosh_torque(-1.0, length, angle, gravity).is_none());
    }

    /// Inside the A-ring mid-slab the Sun is hard-occulted, so panel power is
    /// zero. Inward of the inner edge the point is outside the ring volume, so
    /// power matches an unocculted panel. This is the flat ring volume, not a
    /// Sun-direction projection.
    #[test]
    fn solar_panel_power_in_ring_is_zero_inside_the_slab() {
        use mps_formula::spaceflight::propulsion::{
            solar_panel_power_in_ring, solar_panel_power_occulted,
        };

        let flux = 1361.0;
        let area = 2.0;
        let efficiency = 0.3;
        let angle = 0.0;
        let degradation = 1.0;

        // 1.0e8 m sits between the inner edge 6.69e7 m and the outer edge
        // 1.4018e8 m; height 0 is inside the slab.
        assert_eq!(
            solar_panel_power_in_ring(flux, area, efficiency, angle, degradation, 1.0e8, 0.0),
            Some(0.0)
        );

        assert_eq!(
            solar_panel_power_in_ring(flux, area, efficiency, angle, degradation, 1.0e6, 0.0),
            solar_panel_power_occulted(flux, area, efficiency, angle, degradation, true)
        );
    }

    /// One lumped re-entry state step. The temperature matches
    /// `reentry_temperature_step` and the mass is bitwise unchanged. There is
    /// no ablation, and the heat is not written onto a rigid body.
    #[test]
    fn reentry_state_step_keeps_mass_and_matches_temperature_step() {
        use mps_formula::spaceflight::thermal::{reentry_state_step, reentry_temperature_step};

        let density = 1.0e-4;
        let speed = 7800.0;
        let nose_radius = 0.5;
        let area = 1.2;
        let dt = 0.05;
        let heat_capacity = 500.0;
        let temperature = 0.0;
        let mass = 1200.0;

        let (next_temperature, next_mass) = reentry_state_step(
            density,
            speed,
            nose_radius,
            dt,
            area,
            heat_capacity,
            temperature,
            mass,
        )
        .expect("sample state step");
        assert_eq!(next_mass, mass);
        assert_eq!(
            next_temperature,
            reentry_temperature_step(
                density,
                speed,
                nose_radius,
                dt,
                area,
                heat_capacity,
                temperature,
            )
            .expect("sample temperature step")
        );
        assert!(
            reentry_state_step(
                density,
                speed,
                nose_radius,
                dt,
                area,
                heat_capacity,
                temperature,
                0.0,
            )
            .is_none()
        );
    }

    /// One principal-axis angular-velocity kick from slosh torque. The result
    /// equals `slosh_torque / inertia * dt`. It is not written onto a rigid body
    /// and does not advance the pendulum angle. A non-positive step is rejected.
    #[test]
    fn slosh_angular_kick_is_torque_over_inertia_times_dt() {
        use mps_formula::spaceflight::dynamics::{slosh_angular_kick, slosh_torque};

        let mass = 2.0;
        let length = 1.5;
        let angle = 0.2;
        let gravity = 9.81;
        let inertia = 4.0;
        let dt = 0.05;

        let torque = slosh_torque(mass, length, angle, gravity).expect("nonzero torque");
        assert!(torque.abs() > 0.0);
        assert_eq!(
            slosh_angular_kick(mass, length, angle, gravity, inertia, dt),
            Some(torque / inertia * dt)
        );
        assert!(slosh_angular_kick(mass, length, angle, gravity, inertia, 0.0).is_none());
    }

    /// Separation impulse split into opposite velocity increments.
    ///
    /// Impulse 1000 N·s, upper mass 500 kg, lower mass 250 kg, axis (0, 2, 0).
    /// The upper increment is +y with magnitude 2 m/s. The lower increment is
    /// -y with magnitude 4 m/s. Momentum magnitudes match and the directions
    /// are opposite. The pair does not spawn a rigid body.
    #[test]
    fn separation_velocity_pair_splits_impulse_along_the_axis() {
        use mps_formula::spaceflight::separation_velocity_pair;

        let axis = Vec3 {
            x: 0.0,
            y: 2.0,
            z: 0.0,
        };
        let (upper, lower) =
            separation_velocity_pair(1000.0, 500.0, 250.0, axis).expect("pair is in domain");
        assert_eq!((upper.x, upper.y, upper.z), (0.0, 2.0, 0.0));
        assert_eq!((lower.x, lower.y, lower.z), (0.0, -4.0, 0.0));
        assert!((upper.y.abs() - 2.0).abs() < 1.0e-12);
        assert!((lower.y.abs() - 4.0).abs() < 1.0e-12);

        let upper_momentum = 500.0 * upper.y;
        let lower_momentum = 250.0 * lower.y;
        assert!((upper_momentum + lower_momentum).abs() < 1.0e-9);

        assert!(
            separation_velocity_pair(
                1000.0,
                500.0,
                250.0,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
            )
            .is_none()
        );
        assert!(separation_velocity_pair(1000.0, 0.0, 250.0, axis).is_none());
        assert!(separation_velocity_pair(1000.0, 500.0, 0.0, axis).is_none());
        assert!(separation_velocity_pair(-1.0, 500.0, 250.0, axis).is_none());
    }

    /// Moving the center of mass without an external force leaves the
    /// center-of-mass velocity bitwise unchanged. Exhaust that changes speed
    /// belongs to the burn step, not to the center shift.
    #[test]
    fn center_shift_keeps_velocity_copies_finite_velocity_and_rejects_nan() {
        use mps_formula::spaceflight::center_shift_keeps_velocity;

        let velocity = Vec3 {
            x: 1.0,
            y: -2.0,
            z: 3.5,
        };
        let kept = center_shift_keeps_velocity(velocity).expect("finite velocity is in domain");
        assert_eq!(kept.x, velocity.x);
        assert_eq!(kept.y, velocity.y);
        assert_eq!(kept.z, velocity.z);

        assert!(
            center_shift_keeps_velocity(Vec3 {
                x: f64::NAN,
                y: -2.0,
                z: 3.5,
            })
            .is_none()
        );
    }

    /// Principal-axis RCS kick. `Δω_x = 2 / 4 * 0.5 = 0.25`. A zero inertia
    /// component is out of domain. The kick is not applied to a rigid body.
    #[test]
    fn rcs_angular_kick_principal_axis_scales_torque_by_dt_over_inertia() {
        use mps_formula::spaceflight::rotation::rcs_angular_kick;

        let kick = rcs_angular_kick(
            Vec3 {
                x: 2.0,
                y: 0.0,
                z: 0.0,
            },
            Vec3 {
                x: 4.0,
                y: 1.0,
                z: 1.0,
            },
            0.5,
        )
        .expect("positive inertia is in domain");
        assert_eq!((kick.x, kick.y, kick.z), (0.25, 0.0, 0.0));
        assert!(
            rcs_angular_kick(
                Vec3 {
                    x: 2.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 0.0,
                    y: 1.0,
                    z: 1.0,
                },
                0.5,
            )
            .is_none()
        );
    }

    /// Contact-point blast impulse becomes that body's scalar speed change,
    /// `impulse / mass`. The direction is the caller's contact normal. Zero
    /// mass is rejected. The value is not written onto a rigid body.
    #[test]
    fn blast_delta_v_is_impulse_over_mass() {
        use mps_formula::disasters::blast_delta_v;

        assert_eq!(blast_delta_v(10.0, 2.0), Some(5.0));
        assert!(blast_delta_v(10.0, 0.0).is_none());
    }

    /// Hard occultation counts the illuminated area as zero. This is not a
    /// projection along the Sun direction, and it does not modify the panel's
    /// true area. A negative area stays `None` and is not rewritten to zero.
    #[test]
    fn illuminated_area_in_ring_is_zero_inside_the_slab() {
        use mps_formula::spaceflight::propulsion::illuminated_area_in_ring;

        // 1.0e8 m sits between the inner edge 6.69e7 m and the outer edge
        // 1.4018e8 m; height 0 is inside the slab. 1.0e6 m is inward of the
        // inner edge, so the point is outside the ring volume.
        assert_eq!(illuminated_area_in_ring(4.0, 1.0e8, 0.0), Some(0.0));
        assert_eq!(illuminated_area_in_ring(4.0, 1.0e6, 0.0), Some(4.0));
        assert!(illuminated_area_in_ring(-4.0, 1.0e8, 0.0).is_none());
    }

    /// The sun-vs-orbit-plane angle saturates instead of returning NaN.
    ///
    /// The two direction vectors are only approximately unit, so a sun
    /// direction parallel to the orbit normal and written one ulp long dots
    /// to a hair above 1; the unclamped `acos` used to return `Some(NaN)`.
    #[test]
    fn eclipse_duration_angle_saturates_instead_of_returning_nan() {
        use mps_formula::spaceflight::debris::eclipse_duration_circular;

        let semi_major_axis = 7.0e6;
        let mu = 3.986e14;
        let planet_radius = 6.378e6;

        let sun_one_ulp_long = Vec3 {
            x: 1.000_000_000_000_000_2,
            y: 0.0,
            z: 0.0,
        };
        let orbit_normal = Vec3 {
            x: 1.0,
            y: 0.0,
            z: 0.0,
        };
        let duration = eclipse_duration_circular(
            semi_major_axis,
            mu,
            planet_radius,
            sun_one_ulp_long,
            orbit_normal,
        );
        assert!(
            duration.map_or(true, |d| d.is_finite()),
            "duration={duration:?}"
        );

        // The ordinary perpendicular geometry is the full-eclipse case and
        // still produces a positive, finite duration.
        let sun_perp = Vec3 {
            x: 1.0,
            y: 0.0,
            z: 0.0,
        };
        let normal_perp = Vec3 {
            x: 0.0,
            y: 1.0,
            z: 0.0,
        };
        let full =
            eclipse_duration_circular(semi_major_axis, mu, planet_radius, sun_perp, normal_perp)
                .expect("perpendicular geometry is the full-eclipse case");
        assert!(full.is_finite() && full > 0.0, "full={full}");
    }
}
