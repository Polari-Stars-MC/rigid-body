#[cfg(test)]
mod tests {
    use mps_core::rapier::error::{
        ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_OK, last_error_code,
    };
    use mps_core::rapier::ffi::*;
    use mps_core::rapier::spaceflight::*;

    #[test]
    fn kepler_period_round_trips_semi_major_axis() {
        let mu = 3.986_004_418e14;
        let a = 7_000_000.0;
        let period = space_kepler_period(mu, a);
        let round_trip = space_kepler_semi_major_axis(mu, period);
        assert!((round_trip - a).abs() < 1.0e-6);
    }

    #[test]
    fn walker_delta_layout_phases_planes_by_f() {
        use mps_formula::spaceflight::walker_delta_layout;

        // GPS Block II "24/3/2": s = 8 sats/plane, RAAN spacing 120°,
        // in-plane spacing 45°, per-plane phasing f·360°/t = 30°.
        // idx=17 → plane 2, pos 1 → RAAN=240°, M = 45° + 2·30° = 105°.
        let (raan, m) = walker_delta_layout(24, 3, 2, 17).unwrap();
        assert!((raan - 240.0).abs() < 1.0e-9, "raan={raan}");
        assert!((m - 105.0).abs() < 1.0e-9, "m={m}");

        // f must change the *relative* geometry between planes: with f=0 the
        // same idx sits at M=45°, with f=1 at M=75° (per-plane offset 15°
        // × plane index 2).
        let (_, m_f0) = walker_delta_layout(24, 3, 0, 17).unwrap();
        let (_, m_f1) = walker_delta_layout(24, 3, 1, 17).unwrap();
        assert!((m_f0 - 45.0).abs() < 1.0e-9, "m_f0={m_f0}");
        assert!((m_f1 - 75.0).abs() < 1.0e-9, "m_f1={m_f1}");

        // First satellite of each plane: pos=0, so M is pure phasing.
        let (_, m_plane1) = walker_delta_layout(24, 3, 2, 8).unwrap();
        assert!((m_plane1 - 30.0).abs() < 1.0e-9, "m_plane1={m_plane1}");

        // Constraint violations.
        assert!(walker_delta_layout(0, 3, 0, 0).is_none());
        assert!(walker_delta_layout(24, 0, 0, 0).is_none());
        assert!(walker_delta_layout(24, 3, 3, 0).is_none()); // f >= p
        assert!(walker_delta_layout(24, 3, 0, 24).is_none()); // idx >= t
        assert!(walker_delta_layout(24, 5, 0, 0).is_none()); // p does not divide t
        assert!(walker_delta_layout(24, 30, 0, 0).is_none()); // p > t
    }

    #[test]
    fn sun_synchronous_inclination_600km_is_about_97_8_deg() {
        use mps_formula::spaceflight::sun_synchronous_inclination;

        // Earth, 600 km LEO, one-rev-per-year RAAN precession ⇒ i ≈ 97.8°.
        let i = sun_synchronous_inclination(6378.0, 600.0, 3.986_004_418e5, 1.991e-7).unwrap();
        assert!((i - 97.79).abs() < 0.05, "i={i}");
        // NaN / invalid inputs must be rejected, not returned as Some(NaN).
        assert!(sun_synchronous_inclination(f64::NAN, 600.0, 3.986e5, 1.991e-7).is_none());
        assert!(sun_synchronous_inclination(6378.0, f64::NAN, 3.986e5, 1.991e-7).is_none());
        assert!(sun_synchronous_inclination(6378.0, 600.0, f64::NAN, 1.991e-7).is_none());
        assert!(sun_synchronous_inclination(6378.0, 600.0, 3.986e5, f64::NAN).is_none());
        assert!(sun_synchronous_inclination(6378.0, 600.0, 3.986e5, 0.0).is_none());
        // Rate too large for J2 at this altitude → no real inclination.
        assert!(sun_synchronous_inclination(6378.0, 600.0, 3.986e5, 1.0).is_none());
    }

    #[test]
    fn molniya_critical_elements_are_the_design_point() {
        use mps_formula::spaceflight::molniya_critical_elements;

        let (inclination_deg, arg_perigee_deg) = molniya_critical_elements();
        assert!((inclination_deg - 63.4).abs() < 1.0e-12);
        assert!((arg_perigee_deg - 270.0).abs() < 1.0e-12);
    }

    #[test]
    fn orbital_elements_convert_to_state_and_back() {
        let elements = OrbitalElements {
            semi_major_axis: 7_000_000.0,
            eccentricity: 0.01,
            inclination: 0.3,
            raan: 0.4,
            argument_of_periapsis: 0.5,
            true_anomaly: 0.6,
        };
        let mut state = StateVector::default();
        assert_eq!(
            space_elements_to_state(elements, 3.986_004_418e14, &mut state),
            Bool::TRUE
        );
        let mut out = OrbitalElements::default();
        assert_eq!(
            space_state_to_elements(state, 3.986_004_418e14, &mut out),
            Bool::TRUE
        );
        assert!((out.semi_major_axis - elements.semi_major_axis).abs() < 1.0e-6);
        assert!((out.eccentricity - elements.eccentricity).abs() < 1.0e-10);
    }

    #[test]
    fn engineering_formulas_return_expected_signs() {
        let mut j2 = Vec3::default();
        assert_eq!(
            space_j2_acceleration(
                Vec3 {
                    x: 7_000_000.0,
                    y: 0.0,
                    z: 0.0,
                },
                3.986_004_418e14,
                6_378_137.0,
                1.082_626_68e-3,
                &mut j2,
            ),
            Bool::TRUE
        );
        assert!(j2.x < 0.0);

        let mut cw = CwDerivative::default();
        assert_eq!(
            space_cw_derivative(
                CwState {
                    position: Vec3 {
                        x: 10.0,
                        y: 0.0,
                        z: 0.0,
                    },
                    velocity: Vec3::default(),
                },
                0.001,
                &mut cw,
            ),
            Bool::TRUE
        );
        assert!(cw.acceleration.x > 0.0);
    }

    #[test]
    fn transfer_and_link_formulas_work() {
        let dv = space_tsiolkovsky_delta_v(300.0, 9.80665, 500.0, 300.0);
        assert!(dv > 0.0);

        let mut hohmann = HohmannTransfer::default();
        assert_eq!(
            space_hohmann_transfer(3.986_004_418e14, 7_000_000.0, 42_164_000.0, &mut hohmann),
            Bool::TRUE
        );
        assert!(hohmann.total_delta_v > 0.0);
        assert!(hohmann.transfer_time > 0.0);

        let mut link = FriisLink::default();
        assert_eq!(
            space_friis_link(10.0, 2.0, 2.0, 0.03, 1_000.0, 1.0, &mut link),
            Bool::TRUE
        );
        assert!(link.received_power > 0.0);
    }

    #[test]
    fn estimation_and_attitude_formulas_work() {
        let mut q = Quat::default();
        assert_eq!(
            space_triad_attitude(
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 0.0,
                    y: 1.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 0.0,
                    y: 1.0,
                    z: 0.0,
                },
                &mut q,
            ),
            Bool::TRUE
        );
        assert!(q.w > 0.99);

        let gain = space_ekf_gain_scalar(4.0, 1.0, 1.0);
        assert!((gain - 0.8).abs() < 1.0e-12);
        let mut update = ScalarKalman::default();
        assert_eq!(
            space_ekf_update_scalar(10.0, 4.0, 12.0, 10.0, gain, 1.0, &mut update),
            Bool::TRUE
        );
        assert!(update.value > 10.0);
    }

    #[test]
    fn environment_and_vehicle_formulas_work() {
        let density = space_atmospheric_density_scale_height(1.225, 7200.0, 0.0, 7200.0);
        assert!(density > 0.0 && density < 1.225);

        let mut battery = BatteryEquivalentCircuit::default();
        assert_eq!(
            space_battery_equivalent_circuit(
                4.0,
                2.0,
                0.05,
                0.1,
                10.0,
                100.0,
                3600.0,
                &mut battery
            ),
            Bool::TRUE
        );
        assert!(battery.terminal_voltage < 4.0);

        let mut thruster = HallThrusterPerformance::default();
        assert_eq!(
            space_hall_thruster_performance(1.0e-5, 15_000.0, 1_500.0, 9.80665, &mut thruster),
            Bool::TRUE
        );
        assert!(thruster.thrust > 0.0);
    }

    #[test]
    fn guidance_environment_and_control_formulas_work() {
        let mut command = Vec3::default();
        assert_eq!(
            space_artificial_potential_guidance(
                Vec3::default(),
                Vec3 {
                    x: 10.0,
                    y: 0.0,
                    z: 0.0
                },
                Vec3 {
                    x: -10.0,
                    y: 0.0,
                    z: 0.0
                },
                1.0,
                1.0,
                5.0,
                &mut command,
            ),
            Bool::TRUE
        );
        assert!(command.x > 0.0);

        let mut radiator = RadiatorPower::default();
        assert_eq!(
            space_radiator_power(2.0, 0.8, 300.0, 3.0, 100.0, &mut radiator),
            Bool::TRUE
        );
        assert!(radiator.emitted_power > 0.0);

        let mut airlock = AirlockDepressurization::default();
        assert_eq!(
            space_airlock_depressurization(101_325.0, 0.0, 10.0, 1.0, 1.0, &mut airlock),
            Bool::TRUE
        );
        assert!(airlock.pressure < 101_325.0);
    }

    #[test]
    fn space_formulas_apply_to_rapier_body() {
        let world = mps_core::rapier::world::world_create(Vec3::default());
        let builder = mps_core::rapier::rigid_body::rigid_body_builder_create(
            mps_core::rapier::ffi::BodyStatus::Dynamic as u32,
        );
        mps_core::rapier::rigid_body::rigid_body_builder_set_translation(
            builder,
            Vec3 {
                x: 7_000_000.0,
                y: 0.0,
                z: 0.0,
            },
        );
        mps_core::rapier::rigid_body::rigid_body_builder_set_linvel(
            builder,
            Vec3 {
                x: 7_500.0,
                y: 0.0,
                z: 0.0,
            },
        );
        mps_core::rapier::rigid_body::rigid_body_builder_set_additional_mass(builder, 1.0);
        let body = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
        let handle = mps_core::rapier::rigid_body::world_insert_rigid_body(world, body);

        let mut j2 = Vec3::default();
        assert_eq!(
            space_apply_j2_force_to_body(
                world,
                handle,
                3.986_004_418e14,
                6_378_137.0,
                1.082_626_68e-3,
                1.0,
                Bool::TRUE,
                &mut j2,
            ),
            Bool::TRUE
        );
        assert!(j2.x < 0.0);

        let mut drag = Vec3::default();
        assert_eq!(
            space_apply_atmospheric_drag_to_body(
                world,
                handle,
                Vec3::default(),
                1.0e-12,
                2.2,
                1.0,
                1.0,
                Bool::TRUE,
                &mut drag,
            ),
            Bool::TRUE
        );
        assert!(drag.x < 0.0);

        let mut srp = Vec3::default();
        assert_eq!(
            space_apply_solar_radiation_pressure_to_body(
                world,
                handle,
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                1361.0,
                1.2,
                2.0,
                1.0,
                Bool::TRUE,
                &mut srp,
            ),
            Bool::TRUE
        );
        assert!(srp.x > 0.0);

        let mut gravity_gradient = Vec3::default();
        assert_eq!(
            space_apply_gravity_gradient_torque_to_body(
                world,
                handle,
                Vec3 {
                    x: 1.0,
                    y: 2.0,
                    z: 3.0,
                },
                3.986_004_418e14,
                Bool::TRUE,
                &mut gravity_gradient,
            ),
            Bool::TRUE
        );

        let mut magnetic_dipole = Vec3::default();
        assert_eq!(
            space_apply_magnetic_torquer_to_body(
                world,
                handle,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 1.0,
                },
                Vec3 {
                    x: 1.0e-5,
                    y: 0.0,
                    z: 0.0,
                },
                10.0,
                Bool::TRUE,
                &mut magnetic_dipole,
            ),
            Bool::TRUE
        );
        assert!(magnetic_dipole.y.abs() > 0.0);

        let mut exchange = CmgExchange::default();
        assert_eq!(
            space_apply_cmg_torque_to_body(
                world,
                handle,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 1.0,
                },
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                0.5,
                Bool::TRUE,
                &mut exchange,
            ),
            Bool::TRUE
        );
        assert!(exchange.body_torque.y.abs() > 0.0);

        mps_core::rapier::world::world_step(world, 1.0 / 60.0);
        let velocity = mps_core::rapier::rigid_body::rigid_body_get_linvel(world, handle);
        assert!(velocity.x.is_finite());
        mps_core::rapier::world::world_destroy(world);
    }

    #[test]
    fn attitude_kinematics_formulas_work() {
        let mut derivative = QuaternionDerivative::default();
        assert_eq!(
            space_quaternion_derivative(
                Quat {
                    i: 0.0,
                    j: 0.0,
                    k: 0.0,
                    w: 1.0,
                },
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                &mut derivative,
            ),
            Bool::TRUE
        );
        assert!((derivative.i_dot - 0.5).abs() < 1.0e-12);
        assert!(derivative.j_dot.abs() < 1.0e-12);
        assert!(derivative.w_dot.abs() < 1.0e-12);

        let mut euler = RigidBodyEulerDerivative::default();
        assert_eq!(
            space_rigid_body_euler_derivative(
                Vec3 {
                    x: 1.0,
                    y: 2.0,
                    z: 3.0,
                },
                Vec3::default(),
                Vec3 {
                    x: 1.0,
                    y: 2.0,
                    z: 3.0,
                },
                &mut euler,
            ),
            Bool::TRUE
        );
        assert!((euler.angular_acceleration.x - 1.0).abs() < 1.0e-12);
        assert!((euler.angular_acceleration.z - 1.0).abs() < 1.0e-12);

        let mut exchange = CmgExchange::default();
        assert_eq!(
            space_cmg_exchange(
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 1.0,
                },
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                0.5,
                &mut exchange,
            ),
            Bool::TRUE
        );
        assert!((exchange.wheel_momentum_dot.y - 0.5).abs() < 1.0e-12);
        assert!((exchange.body_torque.y + 0.5).abs() < 1.0e-12);
    }

    #[test]
    fn manipulator_formulas_work() {
        let mut transform = DhTransform::default();
        assert_eq!(
            space_dh_transform(0.0, 0.5, 1.0, 0.0, &mut transform),
            Bool::TRUE
        );
        assert!((transform.m00 - 1.0).abs() < 1.0e-12);
        assert!((transform.m03 - 1.0).abs() < 1.0e-12);
        assert!((transform.m23 - 0.5).abs() < 1.0e-12);
        assert!((transform.m33 - 1.0).abs() < 1.0e-12);

        let first = space_arm_first_joint_inverse(1.0, 1.0);
        assert!((first - std::f64::consts::FRAC_PI_4).abs() < 1.0e-12);

        let elbow_up = space_arm_third_joint_angle(1.0, 0.0, 1.0, 1.0, Bool::TRUE);
        assert!(elbow_up > 0.0);
        let elbow_down = space_arm_third_joint_angle(1.0, 0.0, 1.0, 1.0, Bool::FALSE);
        assert!((elbow_up + elbow_down).abs() < 1.0e-12);

        let mut dynamics = ManipulatorDynamics::default();
        assert_eq!(
            space_manipulator_dynamics_diag(
                Vec3 {
                    x: 1.0,
                    y: 1.0,
                    z: 1.0,
                },
                Vec3 {
                    x: 1.0,
                    y: 2.0,
                    z: 3.0,
                },
                Vec3::default(),
                Vec3::default(),
                &mut dynamics,
            ),
            Bool::TRUE
        );
        assert!((dynamics.torque.x - 1.0).abs() < 1.0e-12);
        assert!((dynamics.torque.z - 3.0).abs() < 1.0e-12);
    }

    #[test]
    fn power_thermal_and_life_support_formulas_work() {
        let mut panel = SolarPanelPower::default();
        assert_eq!(
            space_solar_panel_power(1361.0, 2.0, 0.3, 0.0, 1.0, &mut panel),
            Bool::TRUE
        );
        assert!((panel.incident_power - 2722.0).abs() < 1.0e-9);
        assert!((panel.electrical_power - 816.6).abs() < 1.0e-9);

        let mut thermal = ThermalBalance::default();
        assert_eq!(
            space_thermal_balance(100.0, 0.0, 1.0, 1.0, &mut thermal),
            Bool::TRUE
        );
        assert!((thermal.net_power - 100.0).abs() < 1.0e-12);
        assert!(thermal.equilibrium_temperature > 200.0);
        assert!(thermal.equilibrium_temperature < 210.0);

        let mut co2 = Co2MassBalance::default();
        assert_eq!(
            space_co2_mass_balance(1.0, 0.1, 0.05, 0.0, 10.0, 10.0, &mut co2),
            Bool::TRUE
        );
        assert!((co2.mass_rate - 0.05).abs() < 1.0e-12);
        assert!((co2.next_mass - 1.5).abs() < 1.0e-12);

        let resistance = space_heat_pipe_thermal_resistance(0.1, 0.01, 0.1, 0.02);
        assert!((resistance - 0.23).abs() < 1.0e-12);

        let mut loop_heat = FluidLoopHeatTransfer::default();
        assert_eq!(
            space_single_phase_loop_heat_transfer(0.1, 4186.0, 293.0, 418.6, &mut loop_heat),
            Bool::TRUE
        );
        assert!((loop_heat.outlet_temperature - 294.0).abs() < 1.0e-9);

        let mut sabatier = ChemicalReactionRate::default();
        assert_eq!(
            space_sabatier_methane_rate(1.0, 8.0, 0.5, &mut sabatier),
            Bool::TRUE
        );
        assert!((sabatier.reactant_rate - 0.5).abs() < 1.0e-12);
        assert!((sabatier.product_rate - 0.5).abs() < 1.0e-12);

        let mut oxygen = ChemicalReactionRate::default();
        assert_eq!(
            space_spe_oxygen_rate(10.0, 2.0, 0.9, &mut oxygen),
            Bool::TRUE
        );
        assert!(oxygen.product_rate > 0.0);
        assert!(oxygen.reactant_rate > oxygen.product_rate);
    }

    #[test]
    fn navigation_and_sensor_formulas_work() {
        let mut observation = GnssObservation::default();
        assert_eq!(
            space_gnss_pseudorange(
                Vec3::default(),
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 20_200_000.0,
                },
                0.0,
                0.0,
                0.0,
                0.0,
                &mut observation,
            ),
            Bool::TRUE
        );
        assert!((observation.geometric_range - 20_200_000.0).abs() < 1.0e-6);
        assert!((observation.value - observation.geometric_range).abs() < 1.0e-6);

        let phase = space_gnss_double_difference_carrier_phase(100.0, 90.0, 95.0, 85.0, 0.19, 2.0);
        assert!((phase - 2.0).abs() < 1.0e-12);

        let mut radar = RadarMeasurement::default();
        assert_eq!(
            space_radar_range_rate(
                Vec3::default(),
                Vec3 {
                    x: 100.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3::default(),
                Vec3 {
                    x: 10.0,
                    y: 0.0,
                    z: 0.0,
                },
                &mut radar,
            ),
            Bool::TRUE
        );
        assert!((radar.range - 100.0).abs() < 1.0e-12);
        assert!((radar.range_rate - 10.0).abs() < 1.0e-12);

        assert!(space_sagnac_phase_rate(1.0, 0.01, 1.55e-6) > 0.0);

        let mut prediction = ScalarKalman::default();
        assert_eq!(
            space_ekf_predict_scalar(10.0, 4.0, 1.0, 1.0, 0.1, &mut prediction),
            Bool::TRUE
        );
        assert!((prediction.value - 11.0).abs() < 1.0e-12);
        assert!((prediction.covariance - 4.1).abs() < 1.0e-12);

        let mut attitude = LeastSquaresAttitude::default();
        assert_eq!(
            space_least_squares_attitude_two_vector(
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 0.0,
                    y: 1.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 0.0,
                    y: 1.0,
                    z: 0.0,
                },
                &mut attitude,
            ),
            Bool::TRUE
        );
        assert!(attitude.attitude.w > 0.99);
        assert!(attitude.rms_error.abs() < 1.0e-12);
    }

    #[test]
    fn orbit_environment_and_debris_formulas_work() {
        let decay = space_semi_major_axis_decay_rate(
            7_000_000.0,
            1.0e-12,
            2.2,
            1.0,
            500.0,
            3.986_004_418e14,
        );
        assert!(decay < 0.0);

        let mut rates = Sgp4SecularRates::default();
        assert_eq!(
            space_sgp4_j2_secular_rates(
                7_000_000.0,
                0.01,
                0.5,
                0.001,
                6_378_137.0,
                1.082_626_68e-3,
                &mut rates,
            ),
            Bool::TRUE
        );
        assert!(rates.raan_dot < 0.0);
        assert!(rates.mean_motion_dot.abs() < 1.0e-12);

        let mut variational = VariationalState::default();
        assert_eq!(
            space_variational_two_body(
                Vec3 {
                    x: 7_000_000.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 0.0,
                    y: 7_500.0,
                    z: 0.0,
                },
                3.986_004_418e14,
                &mut variational,
            ),
            Bool::TRUE
        );
        assert!((variational.position_dot.y - 7_500.0).abs() < 1.0e-9);
        assert!(variational.velocity_dot.x < 0.0);

        let mut collision = CollisionProbability::default();
        assert_eq!(
            space_debris_collision_probability(0.0, 10.0, 100.0, 1000.0, &mut collision),
            Bool::TRUE
        );
        assert!(collision.probability > 0.0 && collision.probability <= 1.0);
        assert!(collision.combined_sigma > 0.0);

        let mut erosion = AtomicOxygenErosion::default();
        assert_eq!(
            space_atomic_oxygen_erosion(1.0e20, 3.0e-24, 1.0, 1000.0, &mut erosion),
            Bool::TRUE
        );
        assert!((erosion.volume_loss - 3.0e-4).abs() < 1.0e-16);
        assert!((erosion.mass_loss - 0.3).abs() < 1.0e-12);

        let diameter =
            space_whipple_critical_projectile_diameter(0.001, 2700.0, 7800.0, 7_000.0, 0.1);
        assert!(diameter > 0.0);

        let dose = space_radiation_absorbed_dose(10.0, 2.0, 1.0);
        assert!((dose - 5.0).abs() < 1.0e-12);

        let balance = space_surface_charging_current_balance(1.0, 1.0, 1.0, 3.0, 1.0);
        assert!((balance - 1.0).abs() < 1.0e-12);
    }

    #[test]
    fn guidance_structures_and_docking_formulas_work() {
        let lambert = space_lambert_time_elliptic(3.986_004_418e14, 10_000_000.0, 1.0, 0.5, 0);
        assert!(lambert.is_finite() && lambert > 0.0);

        let frequency = space_structural_natural_frequency(10_000.0, 100.0, 1.0);
        assert!((frequency - 10.0 / std::f64::consts::TAU).abs() < 1.0e-12);

        let mut contact = ContactForceModel::default();
        assert_eq!(
            space_contact_force_hunt_crossley(0.01, 0.5, 1000.0, 10.0, 1.5, &mut contact),
            Bool::TRUE
        );
        assert!((contact.normal_force - 1.0).abs() < 1.0e-12);
        assert!(contact.total_force > contact.normal_force);

        let mut mode = FlexibleModeDerivative::default();
        assert_eq!(
            space_flexible_mode_derivative(1.0, 0.0, 2.0, 0.1, 0.0, 1.0, &mut mode),
            Bool::TRUE
        );
        assert!(mode.displacement_dot.abs() < 1.0e-12);
        assert!((mode.velocity_dot + 4.0).abs() < 1.0e-12);

        let mut slosh = SloshPendulumDerivative::default();
        assert_eq!(
            space_slosh_pendulum_derivative(0.1, 0.0, 1.0, 0.0, 0.0, 9.81, &mut slosh),
            Bool::TRUE
        );
        assert!(slosh.angle_dot.abs() < 1.0e-12);
        assert!(slosh.angular_rate_dot < 0.0);

        let mut properties = MassProperties::default();
        assert_eq!(
            space_mass_properties_two_body(
                1.0,
                Vec3 {
                    x: -1.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3::default(),
                1.0,
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3::default(),
                &mut properties,
            ),
            Bool::TRUE
        );
        assert!(properties.center_of_mass.x.abs() < 1.0e-12);
        assert!(properties.inertia_diag.x.abs() < 1.0e-12);
        assert!((properties.inertia_diag.y - 2.0).abs() < 1.0e-12);
        assert!((properties.inertia_diag.z - 2.0).abs() < 1.0e-12);

        let energy = space_docking_buffer_energy(0.1, 100.0, 0.05, 0.5);
        assert!((energy - 1.0).abs() < 1.0e-12);

        let mut profile = BangOffBangProfile::default();
        assert_eq!(
            space_bang_off_bang_profile(0.1, 1.0, 1.0, &mut profile),
            Bool::TRUE
        );
        assert!(profile.coast_time.abs() < 1.0e-12);
        assert!((profile.total_time - 2.0 * 0.1_f64.sqrt()).abs() < 1.0e-12);

        let command = space_docking_glideslope_command(100.0, 0.01, 5.0);
        assert!((command + 1.0).abs() < 1.0e-12);

        let torque = space_solar_array_pd_torque(0.1, 0.05, 1.0, 2.0);
        assert!((torque - 0.2).abs() < 1.0e-12);

        let mut inverse = CmgRobustInverse::default();
        assert_eq!(
            space_cmg_robust_pseudoinverse_diag(
                Vec3 {
                    x: 1.0,
                    y: 1.0,
                    z: 1.0,
                },
                Vec3 {
                    x: 1.0,
                    y: 2.0,
                    z: 3.0,
                },
                0.1,
                &mut inverse,
            ),
            Bool::TRUE
        );
        assert!((inverse.gimbal_rates.x - 1.0 / 1.01).abs() < 1.0e-12);
        assert!((inverse.damping - 0.1).abs() < 1.0e-12);

        let wavelength = space_friis_wavelength_from_frequency(10.0e9);
        assert!((wavelength - 0.029_979_245_8).abs() < 1.0e-12);
    }

    #[test]
    fn pure_acceleration_and_torque_wrappers_work() {
        let mut drag = Vec3::default();
        assert_eq!(
            space_atmospheric_drag_acceleration(
                Vec3 {
                    x: 7_500.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3::default(),
                1.0e-12,
                2.2,
                1.0,
                1.0,
                &mut drag,
            ),
            Bool::TRUE
        );
        assert!(drag.x < 0.0);

        let mut srp = Vec3::default();
        assert_eq!(
            space_solar_radiation_pressure_acceleration(
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                1361.0,
                1.2,
                2.0,
                1.0,
                &mut srp,
            ),
            Bool::TRUE
        );
        assert!(srp.x > 0.0);

        let arm = 7_000_000.0 / 2.0_f64.sqrt();
        let mut gravity_gradient = Vec3::default();
        assert_eq!(
            space_gravity_gradient_torque(
                Vec3 {
                    x: arm,
                    y: arm,
                    z: 0.0,
                },
                Vec3 {
                    x: 1.0,
                    y: 2.0,
                    z: 3.0,
                },
                3.986_004_418e14,
                &mut gravity_gradient,
            ),
            Bool::TRUE
        );
        assert!(gravity_gradient.z > 0.0);

        let mut dipole = Vec3::default();
        assert_eq!(
            space_magnetic_torquer_dipole(
                Vec3 {
                    x: 0.0,
                    y: 1.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 1.0e-5,
                },
                10.0,
                &mut dipole,
            ),
            Bool::TRUE
        );
        // The unconstrained dipole would be huge, so it must clamp to max_dipole.
        let magnitude = (dipole.x * dipole.x + dipole.y * dipole.y + dipole.z * dipole.z).sqrt();
        assert!((magnitude - 10.0).abs() < 1.0e-9);
    }

    #[test]
    fn apply_flag_variants_match_bool_wrappers() {
        let world = mps_core::rapier::world::world_create(Vec3::default());
        let builder = mps_core::rapier::rigid_body::rigid_body_builder_create(
            mps_core::rapier::ffi::BodyStatus::Dynamic as u32,
        );
        mps_core::rapier::rigid_body::rigid_body_builder_set_translation(
            builder,
            Vec3 {
                x: 7_000_000.0,
                y: 0.0,
                z: 0.0,
            },
        );
        mps_core::rapier::rigid_body::rigid_body_builder_set_additional_mass(builder, 1.0);
        let body = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
        let handle = mps_core::rapier::rigid_body::world_insert_rigid_body(world, body);

        let mut out = Vec3::default();
        assert_eq!(
            space_apply_j2_force_to_body_flag(
                world,
                handle,
                3.986_004_418e14,
                6_378_137.0,
                1.082_626_68e-3,
                1.0,
                Bool::TRUE,
                &mut out,
            ),
            1
        );

        let mut exchange = CmgExchange::default();
        assert_eq!(
            space_apply_cmg_torque_to_body_flag(
                world,
                handle,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 1.0,
                },
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                0.5,
                Bool::TRUE,
                &mut exchange,
            ),
            1
        );

        assert_eq!(
            space_apply_atmospheric_drag_to_body_flag(
                world,
                handle,
                Vec3::default(),
                1.0e-12,
                2.2,
                1.0,
                1.0,
                Bool::TRUE,
                &mut out,
            ),
            1
        );

        assert_eq!(
            space_apply_solar_radiation_pressure_to_body_flag(
                world,
                handle,
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                1361.0,
                1.2,
                2.0,
                1.0,
                Bool::TRUE,
                &mut out,
            ),
            1
        );

        assert_eq!(
            space_apply_gravity_gradient_torque_to_body_flag(
                world,
                handle,
                Vec3 {
                    x: 1.0,
                    y: 2.0,
                    z: 3.0,
                },
                3.986_004_418e14,
                Bool::TRUE,
                &mut out,
            ),
            1
        );

        assert_eq!(
            space_apply_magnetic_torquer_to_body_flag(
                world,
                handle,
                Vec3 {
                    x: 0.0,
                    y: 1.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 1.0e-5,
                },
                10.0,
                Bool::TRUE,
                &mut out,
            ),
            1
        );

        // A null world must fail through the flag path as well.
        assert_eq!(
            space_apply_j2_force_to_body_flag(
                std::ptr::null_mut(),
                handle,
                3.986_004_418e14,
                6_378_137.0,
                1.082_626_68e-3,
                1.0,
                Bool::TRUE,
                &mut out,
            ),
            0
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);

        mps_core::rapier::world::world_destroy(world);
    }

    #[test]
    fn invalid_orbit_and_attitude_inputs_report_invalid_argument() {
        let mut state = StateVector::default();
        assert_eq!(
            space_elements_to_state(
                OrbitalElements {
                    semi_major_axis: 7_000_000.0,
                    eccentricity: 1.5,
                    inclination: 0.0,
                    raan: 0.0,
                    argument_of_periapsis: 0.0,
                    true_anomaly: 0.0,
                },
                3.986_004_418e14,
                &mut state,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut elements = OrbitalElements::default();
        assert_eq!(
            space_state_to_elements(StateVector::default(), 3.986_004_418e14, &mut elements),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut vec_out = Vec3::default();
        assert_eq!(
            space_j2_acceleration(
                Vec3::default(),
                3.986_004_418e14,
                6_378_137.0,
                1.082_626_68e-3,
                &mut vec_out,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut derivative = QuaternionDerivative::default();
        assert_eq!(
            space_quaternion_derivative(
                Quat {
                    i: 0.0,
                    j: 0.0,
                    k: 0.0,
                    w: 1.0,
                },
                Vec3 {
                    x: f64::NAN,
                    y: 0.0,
                    z: 0.0,
                },
                &mut derivative,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut euler = RigidBodyEulerDerivative::default();
        assert_eq!(
            space_rigid_body_euler_derivative(
                Vec3::default(),
                Vec3::default(),
                Vec3::default(),
                &mut euler,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut exchange = CmgExchange::default();
        assert_eq!(
            space_cmg_exchange(
                Vec3::default(),
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                0.5,
                &mut exchange,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut cw = CwDerivative::default();
        assert_eq!(
            space_cw_derivative(
                CwState {
                    position: Vec3::default(),
                    velocity: Vec3::default(),
                },
                f64::NAN,
                &mut cw,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        // Parallel TRIAD vectors cannot form a basis.
        let mut attitude = Quat::default();
        assert_eq!(
            space_triad_attitude(
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 2.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 0.0,
                    y: 1.0,
                    z: 0.0,
                },
                &mut attitude,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut least_squares = LeastSquaresAttitude::default();
        assert_eq!(
            space_least_squares_attitude_two_vector(
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 2.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 0.0,
                    y: 1.0,
                    z: 0.0,
                },
                &mut least_squares,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut kalman = ScalarKalman::default();
        assert_eq!(
            space_ekf_predict_scalar(10.0, -1.0, 1.0, 1.0, 0.1, &mut kalman),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert_eq!(
            space_ekf_update_scalar(10.0, 4.0, f64::NAN, 10.0, 0.8, 1.0, &mut kalman),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut variational = VariationalState::default();
        assert_eq!(
            space_variational_two_body(
                Vec3::default(),
                Vec3::default(),
                3.986_004_418e14,
                &mut variational,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut rates = Sgp4SecularRates::default();
        assert_eq!(
            space_sgp4_j2_secular_rates(
                7_000_000.0,
                1.5,
                0.5,
                0.001,
                6_378_137.0,
                1.082_626_68e-3,
                &mut rates,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut hohmann = HohmannTransfer::default();
        assert_eq!(
            space_hohmann_transfer(3.986_004_418e14, 0.0, 42_164_000.0, &mut hohmann),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut profile = BangOffBangProfile::default();
        assert_eq!(
            space_bang_off_bang_profile(0.1, 0.0, 1.0, &mut profile),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert_eq!(
            space_magnetic_torquer_dipole(
                Vec3 {
                    x: 0.0,
                    y: 1.0,
                    z: 0.0,
                },
                Vec3::default(),
                10.0,
                &mut vec_out,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut inverse = CmgRobustInverse::default();
        assert_eq!(
            space_cmg_robust_pseudoinverse_diag(
                Vec3 {
                    x: 1.0,
                    y: 1.0,
                    z: 1.0,
                },
                Vec3 {
                    x: 1.0,
                    y: 2.0,
                    z: 3.0,
                },
                -0.1,
                &mut inverse,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert_eq!(
            space_gravity_gradient_torque(
                Vec3::default(),
                Vec3 {
                    x: 1.0,
                    y: 2.0,
                    z: 3.0,
                },
                3.986_004_418e14,
                &mut vec_out,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    }

    #[test]
    fn invalid_vehicle_and_environment_inputs_report_invalid_argument() {
        let mut transform = DhTransform::default();
        assert_eq!(
            space_dh_transform(f64::NAN, 0.5, 1.0, 0.0, &mut transform),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut dynamics = ManipulatorDynamics::default();
        assert_eq!(
            space_manipulator_dynamics_diag(
                Vec3 {
                    x: 1.0,
                    y: f64::NAN,
                    z: 1.0,
                },
                Vec3::default(),
                Vec3::default(),
                Vec3::default(),
                &mut dynamics,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut panel = SolarPanelPower::default();
        assert_eq!(
            space_solar_panel_power(1361.0, 2.0, -0.1, 0.0, 1.0, &mut panel),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut thermal = ThermalBalance::default();
        assert_eq!(
            space_thermal_balance(100.0, 0.0, 0.0, 1.0, &mut thermal),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut co2 = Co2MassBalance::default();
        assert_eq!(
            space_co2_mass_balance(1.0, 0.1, 0.05, 0.0, 0.0, 10.0, &mut co2),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut link = FriisLink::default();
        assert_eq!(
            space_friis_link(10.0, 2.0, 2.0, 0.03, 0.0, 1.0, &mut link),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut vec_out = Vec3::default();
        assert_eq!(
            space_atmospheric_drag_acceleration(
                Vec3 {
                    x: 7_500.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3::default(),
                1.0e-12,
                2.2,
                1.0,
                0.0,
                &mut vec_out,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut observation = GnssObservation::default();
        assert_eq!(
            space_gnss_pseudorange(
                Vec3 {
                    x: f64::NAN,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 20_200_000.0,
                },
                0.0,
                0.0,
                0.0,
                0.0,
                &mut observation,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut contact = ContactForceModel::default();
        assert_eq!(
            space_contact_force_hunt_crossley(0.01, 0.5, 1000.0, 10.0, 0.0, &mut contact),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut battery = BatteryEquivalentCircuit::default();
        assert_eq!(
            space_battery_equivalent_circuit(4.0, 2.0, 0.05, 0.1, 10.0, 0.0, 3600.0, &mut battery,),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut thruster = HallThrusterPerformance::default();
        assert_eq!(
            space_hall_thruster_performance(1.0e-5, 15_000.0, 0.0, 9.80665, &mut thruster),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert_eq!(
            space_artificial_potential_guidance(
                Vec3::default(),
                Vec3 {
                    x: 10.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: -10.0,
                    y: 0.0,
                    z: 0.0,
                },
                1.0,
                1.0,
                0.0,
                &mut vec_out,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut collision = CollisionProbability::default();
        assert_eq!(
            space_debris_collision_probability(0.0, 10.0, 0.0, 1000.0, &mut collision),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut erosion = AtomicOxygenErosion::default();
        assert_eq!(
            space_atomic_oxygen_erosion(-1.0, 3.0e-24, 1.0, 1000.0, &mut erosion),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut mode = FlexibleModeDerivative::default();
        assert_eq!(
            space_flexible_mode_derivative(1.0, 0.0, 2.0, 0.1, 0.0, 0.0, &mut mode),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut slosh = SloshPendulumDerivative::default();
        assert_eq!(
            space_slosh_pendulum_derivative(0.1, 0.0, 0.0, 0.0, 0.0, 9.81, &mut slosh),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut loop_heat = FluidLoopHeatTransfer::default();
        assert_eq!(
            space_single_phase_loop_heat_transfer(0.0, 4186.0, 293.0, 418.6, &mut loop_heat),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut radar = RadarMeasurement::default();
        assert_eq!(
            space_radar_range_rate(
                Vec3::default(),
                Vec3::default(),
                Vec3::default(),
                Vec3::default(),
                &mut radar,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut properties = MassProperties::default();
        assert_eq!(
            space_mass_properties_two_body(
                0.0,
                Vec3::default(),
                Vec3::default(),
                0.0,
                Vec3::default(),
                Vec3::default(),
                &mut properties,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert_eq!(
            space_solar_radiation_pressure_acceleration(
                Vec3::default(),
                1361.0,
                1.2,
                2.0,
                1.0,
                &mut vec_out,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut rate = ChemicalReactionRate::default();
        assert_eq!(
            space_sabatier_methane_rate(1.0, 8.0, 1.5, &mut rate),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert_eq!(
            space_spe_oxygen_rate(10.0, 0.0, 0.9, &mut rate),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut radiator = RadiatorPower::default();
        assert_eq!(
            space_radiator_power(-1.0, 0.8, 300.0, 3.0, 100.0, &mut radiator),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let mut airlock = AirlockDepressurization::default();
        assert_eq!(
            space_airlock_depressurization(101_325.0, 0.0, 0.0, 1.0, 1.0, &mut airlock),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    }

    #[test]
    fn invalid_scalar_inputs_return_nan_and_report_invalid_argument() {
        assert!(space_kepler_period(0.0, 7_000_000.0).is_nan());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert!(space_kepler_semi_major_axis(3.986_004_418e14, 0.0).is_nan());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert!(space_lambert_time_elliptic(0.0, 10_000_000.0, 1.0, 0.5, 0).is_nan());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert!(space_arm_first_joint_inverse(0.0, 0.0).is_nan());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        // Geometrically unreachable target for the given link lengths.
        assert!(space_arm_third_joint_angle(10.0, 0.0, 1.0, 1.0, Bool::TRUE).is_nan());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert!(space_friis_wavelength_from_frequency(0.0).is_nan());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert!(space_tsiolkovsky_delta_v(300.0, 9.80665, 300.0, 500.0).is_nan());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert!(space_atmospheric_density_scale_height(1.225, 100.0, 0.0, 0.0).is_nan());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert!(space_ekf_gain_scalar(0.0, 1.0, 0.0).is_nan());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert!(
            space_gnss_double_difference_carrier_phase(100.0, 90.0, 95.0, 85.0, 0.0, 2.0).is_nan()
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert!(space_structural_natural_frequency(10_000.0, 0.0, 1.0).is_nan());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert!(space_radiation_absorbed_dose(10.0, 0.0, 1.0).is_nan());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert!(
            space_semi_major_axis_decay_rate(
                7_000_000.0,
                1.0e-12,
                2.2,
                1.0,
                0.0,
                3.986_004_418e14,
            )
            .is_nan()
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert!(space_heat_pipe_thermal_resistance(f64::NAN, 0.1, 0.1, 0.1).is_nan());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert!(space_docking_buffer_energy(0.1, 100.0, 0.0, 0.5).is_nan());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert!(space_docking_glideslope_command(100.0, 0.01, -1.0).is_nan());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert!(space_sagnac_phase_rate(1.0, 0.01, 0.0).is_nan());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert!(space_solar_array_pd_torque(f64::NAN, 0.0, 1.0, 2.0).is_nan());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert!(
            space_whipple_critical_projectile_diameter(0.001, 2700.0, 7800.0, 0.0, 0.1).is_nan()
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert!(space_surface_charging_current_balance(f64::NAN, 1.0, 1.0, 1.0, 1.0).is_nan());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        // A successful call resets the error slot.
        assert!(space_kepler_period(3.986_004_418e14, 7_000_000.0) > 0.0);
        assert_eq!(last_error_code(), ERR_OK);
    }

    #[test]
    fn null_output_pointers_report_invalid_argument() {
        assert_eq!(
            space_hohmann_transfer(
                3.986_004_418e14,
                7_000_000.0,
                42_164_000.0,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert_eq!(
            space_quaternion_derivative(
                Quat {
                    i: 0.0,
                    j: 0.0,
                    k: 0.0,
                    w: 1.0,
                },
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert_eq!(
            space_friis_link(10.0, 2.0, 2.0, 0.03, 1_000.0, 1.0, std::ptr::null_mut()),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    }

    #[test]
    fn apply_wrappers_validate_world_body_and_mass() {
        let world = mps_core::rapier::world::world_create(Vec3::default());
        let builder = mps_core::rapier::rigid_body::rigid_body_builder_create(
            mps_core::rapier::ffi::BodyStatus::Dynamic as u32,
        );
        mps_core::rapier::rigid_body::rigid_body_builder_set_translation(
            builder,
            Vec3 {
                x: 7_000_000.0,
                y: 0.0,
                z: 0.0,
            },
        );
        mps_core::rapier::rigid_body::rigid_body_builder_set_additional_mass(builder, 1.0);
        let body = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
        let handle = mps_core::rapier::rigid_body::world_insert_rigid_body(world, body);

        let mut out = Vec3::default();

        // Null world -> ERR_NULL_POINTER.
        assert_eq!(
            space_apply_atmospheric_drag_to_body(
                std::ptr::null_mut(),
                handle,
                Vec3::default(),
                1.0e-12,
                2.2,
                1.0,
                1.0,
                Bool::TRUE,
                &mut out,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);

        // Unknown body handle -> ERR_NOT_FOUND.
        let mut exchange = CmgExchange::default();
        assert_eq!(
            space_apply_cmg_torque_to_body(
                world,
                u64::MAX,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 1.0,
                },
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                0.5,
                Bool::TRUE,
                &mut exchange,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);

        // Non-positive mass is rejected before the world lookup.
        assert_eq!(
            space_apply_j2_force_to_body(
                std::ptr::null_mut(),
                handle,
                3.986_004_418e14,
                6_378_137.0,
                1.082_626_68e-3,
                0.0,
                Bool::TRUE,
                &mut out,
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        // A null output pointer is tolerated by apply wrappers.
        assert_eq!(
            space_apply_solar_radiation_pressure_to_body(
                world,
                handle,
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                1361.0,
                1.2,
                2.0,
                1.0,
                Bool::TRUE,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        assert_eq!(last_error_code(), ERR_OK);

        mps_core::rapier::world::world_destroy(world);
    }

    /// `_checked` formula migration gate: for valid input the checked variants and the `Option` wrappers agree
    /// **bit for bit**; domain violations return a `FormulaError` carrying the parameter name instead of a blanket `None`.
    #[test]
    fn checked_formula_variants_match_option_wrappers_and_report_domains() {
        use mps_formula::FormulaError;
        use mps_formula::spaceflight::debris::{
            radiation_absorbed_dose, radiation_absorbed_dose_checked,
        };
        use mps_formula::spaceflight::kepler::{
            bi_elliptic_transfer_delta_v, bi_elliptic_transfer_delta_v_checked,
            combined_maneuver_delta_v, combined_maneuver_delta_v_checked, hohmann_transfer,
            hohmann_transfer_checked,
        };
        use mps_formula::spaceflight::thermal::{
            heat_pipe_thermal_resistance, heat_pipe_thermal_resistance_checked, radiator_power,
            radiator_power_checked, reentry_peak_g_load, reentry_peak_g_load_checked,
            single_phase_loop_heat_transfer, single_phase_loop_heat_transfer_checked,
            sutton_graves_heat_rate, sutton_graves_heat_rate_checked, thermal_balance,
            thermal_balance_checked,
        };

        let mu = 3.986_004_418e14;

        // --- Valid input: checked and Option wrappers agree bit for bit ---
        let (dv1, dv2) = {
            let h = hohmann_transfer(mu, 7.0e6, 4.2164e7).unwrap();
            let hc = hohmann_transfer_checked(mu, 7.0e6, 4.2164e7).unwrap();
            assert_eq!(hc.delta_v1, h.delta_v1);
            assert_eq!(hc.delta_v2, h.delta_v2);
            assert_eq!(hc.total_delta_v, h.total_delta_v);
            assert_eq!(hc.transfer_time, h.transfer_time);
            (h.delta_v1, h.delta_v2)
        };
        assert!(dv1 > 0.0 && dv2 > 0.0, "raising orbit: both burns prograde");

        let be = bi_elliptic_transfer_delta_v(mu, 7.0e6, 4.2164e7, 8.0e7).unwrap();
        let bec = bi_elliptic_transfer_delta_v_checked(mu, 7.0e6, 4.2164e7, 8.0e7).unwrap();
        assert_eq!((be.0, be.1, be.2, be.3), bec);

        let cm = combined_maneuver_delta_v(mu, 7.0e6, 4.2164e7, 0.1).unwrap();
        let cmc = combined_maneuver_delta_v_checked(mu, 7.0e6, 4.2164e7, 0.1).unwrap();
        assert_eq!(cm, cmc);

        let hp = heat_pipe_thermal_resistance(0.1, 0.2, 0.3, 0.05).unwrap();
        assert_eq!(
            hp,
            heat_pipe_thermal_resistance_checked(0.1, 0.2, 0.3, 0.05).unwrap()
        );

        let rp = radiator_power(2.0, 0.85, 300.0, 3.0, 50.0).unwrap();
        let rpc = radiator_power_checked(2.0, 0.85, 300.0, 3.0, 50.0).unwrap();
        assert_eq!(rp.emitted_power, rpc.emitted_power);
        assert_eq!(rp.net_power, rpc.net_power);

        let gl = reentry_peak_g_load(100.0, 7800.0, -0.05, 8500.0).unwrap();
        assert_eq!(
            gl,
            reentry_peak_g_load_checked(100.0, 7800.0, -0.05, 8500.0).unwrap()
        );

        let lp = single_phase_loop_heat_transfer(0.5, 4180.0, 293.0, 1000.0).unwrap();
        let lpc = single_phase_loop_heat_transfer_checked(0.5, 4180.0, 293.0, 1000.0).unwrap();
        assert_eq!(lp.heat_rate, lpc.heat_rate);
        assert_eq!(lp.outlet_temperature, lpc.outlet_temperature);

        let sg = sutton_graves_heat_rate(1e-4, 7800.0, 0.5, 1.83e-4).unwrap();
        assert_eq!(
            sg,
            sutton_graves_heat_rate_checked(1e-4, 7800.0, 0.5, 1.83e-4).unwrap()
        );

        let tb = thermal_balance(800.0, 100.0, 4.0, 0.9).unwrap();
        let tbc = thermal_balance_checked(800.0, 100.0, 4.0, 0.9).unwrap();
        assert_eq!(tb.net_power, tbc.net_power);
        assert_eq!(tb.equilibrium_temperature, tbc.equilibrium_temperature);

        let dose = radiation_absorbed_dose_checked(10.0, 2.0, 1.0).unwrap();
        assert_eq!(dose, 5.0);

        // --- Domain violations: the error carries the parameter name (not a blanket None) ---
        // Hohmann: non-positive radius.
        match hohmann_transfer_checked(mu, 0.0, 4.2164e7) {
            Err(FormulaError::OutOfDomain { parameter, .. }) => {
                assert_eq!(parameter, "radius1");
            }
            other => panic!("expected OutOfDomain(radius1), got {other:?}"),
        }
        // Bi-elliptic: mu is not finite.
        assert!(matches!(
            bi_elliptic_transfer_delta_v_checked(f64::NAN, 1.0, 1.0, 1.0),
            Err(FormulaError::NonFiniteInput { parameter: "mu" })
        ));
        // Combined manoeuvre: negative inclination change.
        assert!(matches!(
            combined_maneuver_delta_v_checked(mu, 7.0e6, 4.2164e7, -0.1),
            Err(FormulaError::OutOfDomain {
                parameter: "inclination_change",
                ..
            })
        ));
        // Reentry g-load: near-grazing incidence angle (sin gamma < EPS).
        assert!(matches!(
            reentry_peak_g_load_checked(100.0, 7800.0, 1e-15, 8500.0),
            Err(FormulaError::OutOfDomain {
                parameter: "entry_angle",
                ..
            })
        ));
        // Absorbed dose: non-positive mass.
        assert!(matches!(
            radiation_absorbed_dose_checked(10.0, 0.0, 1.0),
            Err(FormulaError::OutOfDomain {
                parameter: "mass_kg",
                ..
            })
        ));
        // The Option wrappers still return None for these inputs (behaviour unchanged).
        assert!(hohmann_transfer(mu, 0.0, 4.2164e7).is_none());
        assert!(radiation_absorbed_dose(10.0, 0.0, 1.0).is_none());
    }

    /// Spherical-harmonic checked gate: inside the body (|r| < 1 m) it reports an error instead of silently returning a zero vector;
    /// at orbital altitude it matches the original function bit for bit.
    #[test]
    fn spherical_harmonics_checked_exposes_interior_silence() {
        use mps_formula::FormulaError;
        use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
        use mps_formula::ffi::Vec3;
        use mps_formula::gravitational_models::{
            spherical_harmonics_acceleration, spherical_harmonics_acceleration_checked,
        };

        let earth = get_celestial_body(CelestialBodyId::Earth);

        // Orbital altitude: bit-for-bit identical to the original function.
        let p = Vec3 {
            x: 7.0e6,
            y: 0.0,
            z: 0.0,
        };
        let a = spherical_harmonics_acceleration(p, earth, 2);
        let ac = spherical_harmonics_acceleration_checked(p, earth, 2).unwrap();
        assert_eq!(a.x, ac.x);
        assert_eq!(a.y, ac.y);
        assert_eq!(a.z, ac.z);

        // Inside the body: checked reports OutOfDomain, the original still silently returns zero (behaviour unchanged).
        let inside = Vec3 {
            x: 0.1,
            y: 0.0,
            z: 0.0,
        };
        match spherical_harmonics_acceleration_checked(inside, earth, 2) {
            Err(FormulaError::OutOfDomain { parameter, .. }) => {
                assert!(parameter.starts_with("position"), "{parameter}");
            }
            other => panic!("expected OutOfDomain for interior point, got {other:?}"),
        }
        assert_eq!(spherical_harmonics_acceleration(inside, earth, 2).x, 0.0);
        assert_eq!(spherical_harmonics_acceleration(inside, earth, 2).y, 0.0);
        assert_eq!(spherical_harmonics_acceleration(inside, earth, 2).z, 0.0);
    }
}

/// The pure-formula zonal-harmonic accelerations of `mps_formula::spaceflight::perturbation`.
///
/// `j3_acceleration` used to carry an extra `Re/r` factor and polynomials that
/// did not match the gradient of `U3 = -mu*J3*Re^3*r^-4*P3(z/r)`, while the J2
/// and J4 terms in the same file did. The first test pins the corrected J3
/// components against hand-computed values at two geometries; the second
/// verifies the convention itself by comparing all three functions against a
/// central-difference gradient of their own potentials, so a sign or shape slip
/// in any of them fails here.
#[cfg(test)]
mod zonal_harmonics {
    use mps_formula::ffi::Vec3;
    use mps_formula::spaceflight::perturbation::{
        j2_acceleration, j2_j3_j4_acceleration, j3_acceleration, j4_acceleration,
    };

    /// Earth-approximate values used by the hand-computed references below.
    const MU: f64 = 3.986_004_418e14;
    const RE: f64 = 6_378_137.0;
    const J3: f64 = -2.532e-6;

    fn rel(got: f64, want: f64) -> f64 {
        (got - want).abs() / want.abs().max(1.0e-30)
    }

    #[test]
    fn j3_acceleration_matches_hand_computed_reference() {
        let r = 6_778_000.0_f64;

        // s = z/r = 0.5: x = r·√3/2, y = 0, z = r/2.
        // factor = 0.5·J3·mu·Re³/r⁵ = -9.1526148945958642e-06
        // a_x = factor·(x/r)·s·(35s²-15) = factor·(√3/2)·0.5·(-6.25) = 2.4769990655549533e-05
        // a_z = factor·(3 - 30s² + 35s⁴)  = factor·(-2.3125)          = 2.1165421943752936e-05
        let a = j3_acceleration(
            Vec3 {
                x: r * 0.866_025_403_784_438_6,
                y: 0.0,
                z: r * 0.5,
            },
            MU,
            RE,
            J3,
        )
        .expect("valid J3 geometry");
        assert!(
            rel(a.x, 2.476_999_065_554_953_3e-5) < 1.0e-9,
            "ax={:e}",
            a.x
        );
        assert!(a.y.abs() < 1.0e-20, "ay={:e}", a.y);
        assert!(
            rel(a.z, 2.116_542_194_375_293_6e-5) < 1.0e-9,
            "az={:e}",
            a.z
        );

        // s = 0 (equatorial point): the horizontal components vanish and
        // a_z = 3·factor = -2.7457844683787594e-05. A negative (southward) pull
        // is the physical answer for Earth's negative J3 at the equator.
        let b = j3_acceleration(
            Vec3 {
                x: r,
                y: 0.0,
                z: 0.0,
            },
            MU,
            RE,
            J3,
        )
        .expect("valid J3 geometry");
        assert!(b.x.abs() < 1.0e-20, "bx={:e}", b.x);
        assert!(b.y.abs() < 1.0e-20, "by={:e}", b.y);
        assert!(
            rel(b.z, -2.745_784_468_378_759_4e-5) < 1.0e-9,
            "bz={:e}",
            b.z
        );
        assert!(b.z < 0.0, "Earth's negative J3 must pull southward");
    }

    /// `a = grad(U)` with `U = mu/r - mu·Σ J_n·Re^n·P_n(s)/r^(n+1)`:
    /// the convention `j2_acceleration` and `j4_acceleration` already used.
    /// If any of the three terms disagrees in sign or shape, the finite
    /// difference below fails.
    #[test]
    fn zonal_harmonic_accelerations_are_the_gradient_of_their_potential() {
        fn p2(s: f64) -> f64 {
            (3.0 * s * s - 1.0) / 2.0
        }
        fn p3(s: f64) -> f64 {
            (5.0 * s * s * s - 3.0 * s) / 2.0
        }
        fn p4(s: f64) -> f64 {
            (35.0 * s * s * s * s - 30.0 * s * s + 3.0) / 8.0
        }
        // The perturbation only: the central `-mu/r` term is not modelled by
        // these three functions.
        fn potential(p: Vec3, j2: f64, j3: f64, j4: f64) -> f64 {
            let r = (p.x * p.x + p.y * p.y + p.z * p.z).sqrt();
            let s = p.z / r;
            -MU * j2 * RE.powi(2) * p2(s) / r.powi(3)
                - MU * j3 * RE.powi(3) * p3(s) / r.powi(4)
                - MU * j4 * RE.powi(4) * p4(s) / r.powi(5)
        }
        let point = Vec3 {
            x: 4_100_000.0,
            y: -2_300_000.0,
            z: 4_600_000.0,
        };
        let (j2, j3, j4) = (1.082_626_68e-3, -2.532e-6, -1.619_897e-6);
        let h = 1.0;
        let grad = |axis: usize| {
            let mut plus = point;
            let mut minus = point;
            match axis {
                0 => {
                    plus.x += h;
                    minus.x -= h;
                }
                1 => {
                    plus.y += h;
                    minus.y -= h;
                }
                _ => {
                    plus.z += h;
                    minus.z -= h;
                }
            }
            (potential(plus, j2, j3, j4) - potential(minus, j2, j3, j4)) / (2.0 * h)
        };
        let numeric = [grad(0), grad(1), grad(2)];

        // Sum of the single-term gradients, each computed with only its own J.
        let only = |j2: f64, j3: f64, j4: f64| {
            let mut acc = Vec3::default();
            let mut add = |v: Vec3| {
                acc.x += v.x;
                acc.y += v.y;
                acc.z += v.z;
            };
            if j2 != 0.0 {
                add(j2_acceleration(point, MU, RE, j2).unwrap());
            }
            if j3 != 0.0 {
                add(j3_acceleration(point, MU, RE, j3).unwrap());
            }
            if j4 != 0.0 {
                add(j4_acceleration(point, MU, RE, j4).unwrap());
            }
            acc
        };
        let total = j2_j3_j4_acceleration(point, MU, RE, j2, j3, j4).unwrap();
        let parts = only(j2, j3, j4);
        assert_eq!(total.x, parts.x);
        assert_eq!(total.y, parts.y);
        assert_eq!(total.z, parts.z);

        // Central differences of the summed potential against the summed formula.
        let scale = numeric[0].abs().max(numeric[1].abs()).max(numeric[2].abs());
        for (k, want) in numeric.iter().enumerate() {
            let got = [total.x, total.y, total.z][k];
            assert!(
                (got - want).abs() / scale < 1.0e-6,
                "component {k}: formula {got:e} vs grad(U) {want:e}"
            );
        }
    }

    #[test]
    fn j2_j3_j4_acceleration_is_the_exact_sum_of_its_parts() {
        let point = Vec3 {
            x: 5_000_000.0,
            y: -1_200_000.0,
            z: 3_400_000.0,
        };
        let (j2, j3, j4) = (1.082_626_68e-3, -2.532e-6, -1.619_897e-6);
        let a2 = j2_acceleration(point, MU, RE, j2).unwrap();
        let a3 = j3_acceleration(point, MU, RE, j3).unwrap();
        let a4 = j4_acceleration(point, MU, RE, j4).unwrap();
        let sum = j2_j3_j4_acceleration(point, MU, RE, j2, j3, j4).unwrap();
        assert_eq!(sum.x, a2.x + a3.x + a4.x);
        assert_eq!(sum.y, a2.y + a3.y + a4.y);
        assert_eq!(sum.z, a2.z + a3.z + a4.z);

        // J3 must be a real contributor, not a silently zeroed term.
        assert!(a3.z.abs() > 1.0e-7, "a3.z={:e}", a3.z);
    }
}

/// FFI side of the numeric-domain contract: core C entries report a formula
/// domain rejection through the error slot without writing output. Moved here
/// from the formula-side `domain` mirror so that mirror depends on
/// `mps_formula` only.
#[cfg(test)]
mod domain_ffi {
    use mps_formula::error::{
        ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, ERR_OK, clear_error, error_code,
    };
    use mps_formula::ffi::{Bool, HeatConductionReport};
    use mps_formula::thermodynamics::thermal_fourier_conduction;

    #[test]
    fn ffi_reports_domain_failures_without_writing_and_clears_on_success() {
        use mps_core::rapier::fluid::fluid_bernoulli_pressure;
        use mps_core::rapier::spaceflight::{space_kepler_period, space_tsiolkovsky_delta_v};
        let mut out = HeatConductionReport {
            heat_rate: 123.0,
            ..Default::default()
        };
        clear_error();
        assert_eq!(
            thermal_fourier_conduction(400.0, 300.0, 1.0, 1.0, 0.0, &mut out),
            Bool::FALSE
        );
        assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(out.heat_rate, 123.0);
        assert_eq!(
            thermal_fourier_conduction(400.0, 300.0, 1.0, 1.0, 1.0, std::ptr::null_mut()),
            Bool::FALSE
        );
        assert_eq!(error_code(), ERR_NULL_POINTER);
        assert!(space_kepler_period(1.0, f64::MAX).is_nan());
        assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
        assert!(space_tsiolkovsky_delta_v(300.0, 9.81, 1000.0, 0.0).is_nan());
        assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
        assert!(fluid_bernoulli_pressure(1.0, -1.0, 1.0, 1.0, 1.0).is_nan());
        assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
        assert!((space_kepler_period(1.0, 1.0) - std::f64::consts::TAU).abs() < 1e-14);
        assert_eq!(error_code(), ERR_OK);
    }
}

/// The US Standard Atmosphere 1976 model of
/// `mps_formula::spaceflight::perturbation` and the C entry that exposes it.
///
/// The engine used to have exactly one atmosphere, the single exponential
/// `rho = rho0*exp(-h/H0)`. That model is 3x too thick at 50 km, 17x too thick at
/// 100 km and numerically dead above 300 km (7.4e-11 kg/m^3 at 200 km), so the
/// maximum-dynamic-pressure drag loss was over-estimated and orbital drag was
/// simply absent. The terrestrial profile is now the real standard atmosphere;
/// these two tests pin it against the values the standard publishes, pin the
/// qualitative contract (monotone, finite, non-negative, domain rejections), and
/// pin the C export to the Rust function bit for bit.
///
/// The exponential model itself is *not* removed - it is still the model for
/// every non-terrestrial body - and it is still pinned, but as a function, in
/// `launch_ledger::exponential_atmosphere_matches_its_scale_height_and_stays_physical`.
#[cfg(test)]
mod standard_atmosphere {
    use mps_core::rapier::error::{
        ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, ERR_OK, clear_error, last_error_code,
    };
    use mps_core::rapier::ffi::Bool;
    use mps_core::rapier::spaceflight::space_standard_atmosphere_density;
    use mps_formula::spaceflight::perturbation::standard_atmosphere_density;

    /// Earth radius the US76 barometric layers are defined on (m). Needed here
    /// because of the altitude convention, see [`PUBLISHED_LAYER_BASES`].
    const R0: f64 = 6_356_766.0;

    /// The US76 **analytic layer bases**, `(geopotential altitude km, published
    /// density kg/m^3, tolerance)`.
    ///
    /// The standard defines its eight layers on *geopotential* altitude `H`, and
    /// the densities it publishes for the bases 0/11/20/32/47/51/71 km are the
    /// barometric values at exactly those `H`. The engine's function consumes
    /// *geometric* altitude, so each base has to be converted with the same
    /// `h = R0*H/(R0-H)` the model uses before comparing (11 km -> 11 019 m,
    /// 71 km -> 71 802 m). Comparing the published numbers against the raw
    /// geometric altitude instead is a **convention** error worth 0.24 % at
    /// 11 km and 12 % at 71 km (both printed below), which is not a model error
    /// and must not be mistaken for one.
    const PUBLISHED_LAYER_BASES: [(f64, f64, f64); 7] = [
        (0.0, 1.225_0, 0.01),
        (11.0, 0.363_92, 0.01),
        (20.0, 0.088_035, 0.01),
        (32.0, 0.013_225, 0.01),
        (47.0, 1.4275e-3, 0.01),
        (51.0, 8.6169e-4, 0.01),
        (71.0, 6.4211e-5, 0.01),
    ];

    /// The US76 **tabulated upper region**, `(geometric altitude km, published
    /// density kg/m^3, tolerance)`, which the standard publishes against
    /// geometric altitude already.
    ///
    /// A 5 % band is what log-linear interpolation between the 10-100 km spaced
    /// table entries can honestly hold; the tabulated points themselves come back
    /// to better than 0.005 % (the 86 km point deviates by 0.0027 %, the seam
    /// anchor of `standard_atmosphere_density`).
    const PUBLISHED_UPPER_TABLE: [(f64, f64, f64); 5] = [
        (86.0, 6.958e-6, 0.01),
        (100.0, 5.604e-7, 0.05),
        (200.0, 2.541e-10, 0.05),
        (400.0, 4.628e-12, 0.05),
        (1_000.0, 3.561e-15, 0.05),
    ];

    /// Geometric altitude (km) at a given geopotential altitude (km): the
    /// conversion `h = R0*H/(R0 - H)` the model itself performs.
    fn geometric_km(geopotential_km: f64) -> f64 {
        let h = geopotential_km * 1_000.0;
        R0 * h / (R0 - h) / 1_000.0
    }

    /// Relative error against `want`, floored so a zero reference cannot turn
    /// the ratio into a NaN.
    fn rel(got: f64, want: f64) -> f64 {
        (got - want).abs() / want.abs().max(1.0e-30)
    }

    #[test]
    fn standard_atmosphere_matches_the_published_table() {
        let mut previous = f64::INFINITY;
        // Layer bases: published per geopotential altitude, sampled at the
        // geometric altitude the model's own conversion maps them to.
        for (geopotential_km, published, tolerance) in PUBLISHED_LAYER_BASES {
            let altitude_km = geometric_km(geopotential_km);
            let altitude = altitude_km * 1_000.0;
            let density =
                standard_atmosphere_density(altitude).expect("a valid standard-atmosphere input");
            let error = rel(density, published);
            println!(
                "[us76] H' = {geopotential_km:>6.1} km (h = {altitude_km:>7.1} km geometric): rho \
                 = {density:.9e} kg/m3, published {published:.9e} kg/m3 (error {:.4} %)",
                error * 100.0
            );
            assert!(
                error < tolerance,
                "{geopotential_km} km geopotential ({altitude_km:.1} km geometric): density \
                 {density:.9e} kg/m3 is off the published {published:.9e} kg/m3 by {:.4} % (limit \
                 {:.1} %)",
                error * 100.0,
                tolerance * 100.0
            );
            assert!(
                density < previous,
                "{geopotential_km} km: density {density:.9e} did not decrease (previous \
                 {previous:.9e})"
            );
            previous = density;

            // What the convention would cost if it were ignored: the published
            // value read against the raw geometric altitude of the same number.
            let naive = rel(
                standard_atmosphere_density(geopotential_km * 1_000.0).expect("in range"),
                published,
            );
            println!(
                "[us76]   same value against the raw geometric {geopotential_km:>5.1} km: \
                 {:.4} % (altitude convention, not a model error)",
                naive * 100.0
            );
        }
        // Upper region: the standard tabulates these against geometric altitude.
        for (altitude_km, published, tolerance) in PUBLISHED_UPPER_TABLE {
            let altitude = altitude_km * 1_000.0;
            let density =
                standard_atmosphere_density(altitude).expect("a valid standard-atmosphere input");
            let error = rel(density, published);
            println!(
                "[us76] h = {altitude_km:>7.1} km: rho = {density:.9e} kg/m3, published \
                 {published:.9e} kg/m3 (error {:.4} %)",
                error * 100.0
            );
            assert!(
                error < tolerance,
                "{altitude_km} km: density {density:.9e} kg/m3 is off the published \
                 {published:.9e} kg/m3 by {:.4} % (limit {:.1} %)",
                error * 100.0,
                tolerance * 100.0
            );
            assert!(
                density < previous,
                "{altitude_km} km: density {density:.9e} did not decrease (previous {previous:.9e})"
            );
            previous = density;
        }

        // The old exponential, for the record: the whole point of the change.
        let exponential = |altitude: f64| 1.225 * (-altitude / 8_500.0).exp();
        for km in [0.0_f64, 50.0, 100.0, 200.0] {
            println!(
                "[us76] h = {km:>5.0} km: exponential {:.9e} kg/m3 -> standard {:.9e} kg/m3",
                exponential(km * 1_000.0),
                standard_atmosphere_density(km * 1_000.0).expect("valid")
            );
        }
    }

    #[test]
    fn standard_atmosphere_is_monotone_and_finite() {
        // 20 000 samples over [-5 km, 2000 km], i.e. 100 m apart: dense enough
        // that a step or a seam in the profile cannot hide between samples.
        const SAMPLES: usize = 20_000;
        let floor = -5_000.0;
        let ceiling = 2_000_000.0;
        let mut previous = f64::INFINITY;
        let mut lowest = f64::INFINITY;
        for index in 0..SAMPLES {
            let fraction = index as f64 / (SAMPLES - 1) as f64;
            let altitude = floor + (ceiling - floor) * fraction;
            let density = standard_atmosphere_density(altitude)
                .unwrap_or_else(|| panic!("{altitude} m must be a valid input"));
            assert!(
                density.is_finite() && density >= 0.0,
                "{altitude} m: density {density:e} is not physical"
            );
            assert!(
                density <= previous,
                "{altitude} m: density {density:e} rose above the density below it ({previous:e})"
            );
            previous = density;
            lowest = lowest.min(density);
        }
        println!(
            "[us76] 20 000 samples over [-5 km, 2000 km]: monotone non-increasing, all finite, \
             lowest density {lowest:e} kg/m3"
        );
        // The profile must actually span the standard's range, not sit at zero.
        assert!(
            lowest > 0.0 && lowest < 1.0e-18,
            "the ceiling density {lowest:e} kg/m3 must stay positive and tiny"
        );
        assert!(
            standard_atmosphere_density(0.0).expect("sea level") > 1.0,
            "sea-level density must be ~1.225 kg/m3"
        );

        // Domain rejections: non-finite input and the sub -5 km range.
        for altitude in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -5_000.1, -1.0e6] {
            assert!(
                standard_atmosphere_density(altitude).is_none(),
                "{altitude} m must be rejected"
            );
        }
        assert!(
            standard_atmosphere_density(-5_000.0).is_some(),
            "the documented floor itself must be accepted"
        );

        // The C entry must agree with the Rust function bit for bit.
        clear_error();
        let mut out = 0.0_f64;
        assert_eq!(
            space_standard_atmosphere_density(f64::NAN, &mut out),
            Bool::FALSE,
            "a NaN altitude must be rejected by the C entry"
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(out, 0.0, "a rejected call must not write the output");
        assert_eq!(
            space_standard_atmosphere_density(-5_000.5, &mut out),
            Bool::FALSE,
            "an altitude below the model floor must be rejected by the C entry"
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(
            space_standard_atmosphere_density(0.0, std::ptr::null_mut()),
            Bool::FALSE,
            "a null output pointer must be rejected"
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);

        for index in 0..20 {
            let altitude = -5_000.0 + 100_000.0 * index as f64;
            let expected = standard_atmosphere_density(altitude).expect("valid altitude");
            let mut out = f64::NAN;
            assert_eq!(
                space_standard_atmosphere_density(altitude, &mut out),
                Bool::TRUE,
                "{altitude} m must be accepted by the C entry"
            );
            assert_eq!(
                last_error_code(),
                ERR_OK,
                "an accepted call must leave the error slot clean"
            );
            assert_eq!(
                out.to_bits(),
                expected.to_bits(),
                "the C entry and the Rust function must agree bit for bit at {altitude} m"
            );
        }
        println!(
            "[us76] space_standard_atmosphere_density matches the Rust function on 20 altitudes"
        );
    }
}

/// Solar-activity (F10.7) density correction: one function, one C export.
///
/// `solar_activity_density_correction(base, f107, f107_ref, alpha)` is
/// `base * exp(alpha * (f107 - f107_ref))`, and the drag path in `mps-cosmos`
/// reached it through nothing at all before this test existed - a high-flux day
/// and a quiet day produced the same decay. What is pinned here is the arithmetic
/// contract a caller can build on:
///
/// 1. **the C export and the Rust function are one thing**: over a grid of base
///    densities, fluxes and alphas they agree bit for bit (a re-derivation in the
///    FFI layer would drift on the last ulp and nobody would notice);
/// 2. **`f107 == f107_ref` (and `alpha == 0`) is exactly the base density**: bit
///    for bit, not "within a tolerance" - that is what makes the modulation safe
///    to leave switched on;
/// 3. **the documented default alpha reproduces the 400 km response**:
///    `SOLAR_ACTIVITY_ALPHA_PER_SFU` against a 70 -> 200 sfu swing gives
///    `exp(alpha*130) = 10.4`, inside the 5..20 band an order-of-magnitude
///    behaviour needs to be in, to 1e-12 of the formula;
/// 4. **NaN is rejected by both paths**, with the error slot set and the output
///    pointer untouched, so a non-finite flux can never reach a trajectory.
#[cfg(test)]
mod solar_activity {
    use mps_core::rapier::error::{
        ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, ERR_OK, clear_error, last_error_code,
    };
    use mps_core::rapier::ffi::Bool;
    use mps_core::rapier::spaceflight::space_solar_activity_density_correction;
    use mps_formula::spaceflight::perturbation::{
        SOLAR_ACTIVITY_ALPHA_PER_SFU, SOLAR_ACTIVITY_QUIET_F107, solar_activity_density_correction,
    };

    /// The US76 density at 400 km (kg/m^3): the altitude the default alpha is
    /// calibrated at, so the numbers below are the ones a real LEO satellite sees.
    const DENSITY_AT_400_KM: f64 = 4.628e-12;

    /// Call the C export and map it to the `Option` shape of the Rust function, so
    /// the two can be compared as values rather than through `Bool` bookkeeping.
    fn via_c(base: f64, f107: f64, f107_ref: f64, alpha: f64) -> Option<f64> {
        let mut out = f64::NAN;
        match space_solar_activity_density_correction(base, f107, f107_ref, alpha, &mut out) {
            Bool::TRUE => Some(out),
            _ => None,
        }
    }

    #[test]
    fn solar_activity_correction_scales_density_as_documented() {
        // 1. The C export and the pure function agree bit for bit.
        let mut compared = 0;
        for base in [0.0_f64, 1.0e-15, DENSITY_AT_400_KM, 2.541e-10, 1.225] {
            for f107 in [70.0_f64, 120.0, 200.0, 250.0] {
                for alpha in [0.0_f64, SOLAR_ACTIVITY_ALPHA_PER_SFU, 0.05] {
                    let expected = solar_activity_density_correction(
                        base,
                        f107,
                        SOLAR_ACTIVITY_QUIET_F107,
                        alpha,
                    )
                    .expect("finite, non-negative input");
                    clear_error();
                    let got = via_c(base, f107, SOLAR_ACTIVITY_QUIET_F107, alpha)
                        .expect("the C entry must accept the same input");
                    assert_eq!(
                        last_error_code(),
                        ERR_OK,
                        "an accepted call must leave the error slot clean"
                    );
                    assert_eq!(
                        got.to_bits(),
                        expected.to_bits(),
                        "C export {got:e} vs Rust {expected:e} at base={base:e}, f107={f107}, \
                         alpha={alpha}"
                    );
                    compared += 1;
                }
            }
        }

        // 2. A zero flux swing (and alpha == 0) is exactly the base density.
        for base in [0.0_f64, DENSITY_AT_400_KM, 2.541e-10, 1.225] {
            let no_swing =
                solar_activity_density_correction(base, 150.0, 150.0, SOLAR_ACTIVITY_ALPHA_PER_SFU)
                    .expect("valid input");
            assert_eq!(
                no_swing.to_bits(),
                base.to_bits(),
                "f107 == f107_ref must return the base density exactly, got {no_swing:e} for \
                 {base:e}"
            );
            let zero_alpha =
                solar_activity_density_correction(base, 250.0, 70.0, 0.0).expect("valid input");
            assert_eq!(
                zero_alpha.to_bits(),
                base.to_bits(),
                "alpha == 0 must be a no-op, got {zero_alpha:e} for {base:e}"
            );
            assert_eq!(
                via_c(base, 250.0, 70.0, 0.0)
                    .expect("valid input")
                    .to_bits(),
                base.to_bits(),
                "the C entry must agree that alpha == 0 is a no-op"
            );
        }

        // 3. The documented default alpha: 70 -> 200 sfu multiplies the 400 km
        // density by exp(alpha*130), which has to be an order of magnitude (the
        // point of the whole exercise) and inside a physically sane band.
        let factor = via_c(
            DENSITY_AT_400_KM,
            200.0,
            SOLAR_ACTIVITY_QUIET_F107,
            SOLAR_ACTIVITY_ALPHA_PER_SFU,
        )
        .expect("valid input")
            / DENSITY_AT_400_KM;
        let expected_factor = (SOLAR_ACTIVITY_ALPHA_PER_SFU * 130.0).exp();
        assert!(
            (factor - expected_factor).abs() <= 1.0e-12 * expected_factor,
            "the 70 -> 200 sfu factor must be exp(alpha*130) = {expected_factor:.12}, got \
             {factor:.12}"
        );
        assert!(
            (5.0..20.0).contains(&factor),
            "a quiet -> active swing must be a ~10x density change at 400 km, got {factor:.6}x"
        );
        println!(
            "[solar] 70 -> 200 sfu: 400 km density x{factor:.6} (exp({SOLAR_ACTIVITY_ALPHA_PER_SFU}\
             *130) = {expected_factor:.6}), {compared} C/Rust grid points agree bit for bit"
        );

        // 4. NaN is rejected by both paths, and the output is not written.
        let mut out = -1.0_f64;
        clear_error();
        assert_eq!(
            space_solar_activity_density_correction(f64::NAN, 200.0, 70.0, 0.018, &mut out),
            Bool::FALSE,
            "a NaN base density must be rejected"
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(out, -1.0, "a rejected call must leave the output untouched");

        for (bad_f107, bad_ref, bad_alpha) in [
            (f64::NAN, 70.0_f64, 0.018_f64),
            (200.0, f64::NAN, 0.018),
            (200.0, 70.0, f64::NAN),
            (f64::INFINITY, 70.0, 0.018),
        ] {
            clear_error();
            assert_eq!(
                space_solar_activity_density_correction(
                    DENSITY_AT_400_KM,
                    bad_f107,
                    bad_ref,
                    bad_alpha,
                    &mut out
                ),
                Bool::FALSE,
                "non-finite ({bad_f107}, {bad_ref}, {bad_alpha}) must be rejected"
            );
            assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
            assert_eq!(out, -1.0);
            assert!(
                solar_activity_density_correction(DENSITY_AT_400_KM, bad_f107, bad_ref, bad_alpha)
                    .is_none(),
                "the Rust function must reject the same input"
            );
        }

        // A negative base density is not a density; and a null out pointer is
        // caller error, reported as such instead of being written through.
        clear_error();
        assert_eq!(
            space_solar_activity_density_correction(-1.0, 200.0, 70.0, 0.018, &mut out),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        clear_error();
        assert_eq!(
            space_solar_activity_density_correction(
                DENSITY_AT_400_KM,
                200.0,
                70.0,
                0.018,
                std::ptr::null_mut()
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        println!("[solar] NaN / Inf / negative / null-out are rejected with the error slot set");
    }
}

/// Independent, unit-level physics ledger behind the launch-to-orbit story.
/// The three-stage launch simulation (`cosmos::rocket`) reports its own numbers;
/// the four tests below re-derive the same quantities from first principles
/// instead of trusting that path — RK4 integration of the variable-mass point,
/// the gravity-loss integral at two pitch angles, the exponential-atmosphere
/// model together with the Earth row that feeds it, and a pure-arithmetic stage
/// ledger. The point is that every number the README quotes is then pinned by at
/// least two independent code paths. Verification only: nothing here changes
/// behaviour, and a disagreement is reported by failing, never papered over.
#[cfg(test)]
mod launch_ledger {
    use mps_core::rapier::error::{ERR_OK, last_error_code};
    use mps_formula::spaceflight::tsiolkovsky_delta_v_checked;

    /// Standard gravity that converts specific impulse into exhaust velocity.
    /// The hand-integrators and the formula layer must agree on it, otherwise a
    /// comparison would drift for a reason unrelated to what is being pinned.
    const G0: f64 = 9.806_65;

    /// Sea-level density of the US Standard Atmosphere 1976 (kg/m³): the value
    /// the Earth row carries and the anchor the engine's standard profile is
    /// scaled against.
    const STANDARD_ATMOSPHERE_SEA_LEVEL: f64 = 1.225;

    /// Relative error against `want`, floored so a zero reference cannot turn
    /// the ratio into a NaN.
    fn rel(got: f64, want: f64) -> f64 {
        (got - want).abs() / want.abs().max(1.0e-30)
    }

    /// Pins the rocket equation against an integrated constant-thrust burn.
    ///
    /// With a constant thrust `T`, a constant mass flow `mdot = T/(Isp*g0)` and
    /// neither gravity nor drag, `dv/dt = T/m(t)` must integrate over the whole
    /// burn to exactly `Isp*g0*ln(m0/mf)`. RK4 knows nothing about logarithms,
    /// so a mismatch here would implicate the formula layer, not the
    /// integrator. The same value is then read back through the published C
    /// export `space_tsiolkovsky_delta_v`, which pins the ABI to the formula
    /// layer bit for bit — a README number that both paths agree on cannot be a
    /// slip in either one.
    #[test]
    fn tsiolkovsky_matches_an_integrated_constant_thrust_burn() {
        // Saturn-V S-IC-class stage: liftoff mass, propellant load, thrust, Isp.
        const M0: f64 = 2_907_000.0;
        const PROPELLANT: f64 = 2_150_000.0;
        const THRUST: f64 = 34_500_000.0;
        const ISP: f64 = 263.0;

        let mf = M0 - PROPELLANT;
        let exhaust_velocity = ISP * G0;
        let mass_flow = THRUST / exhaust_velocity; // mdot = T / (Isp*g0)
        let burn_time = PROPELLANT / mass_flow;

        // Hand integration of the variable-mass point in vacuum:
        //   dv/dt = T/m,  dm/dt = -mdot.
        // RK4 at dt = 1 ms, plus one shortened step so the burn ends exactly at
        // (burn_time, mf) instead of over-shooting it.
        const DT: f64 = 1.0e-3;
        let full_steps = (burn_time / DT).floor() as u64;
        let tail = burn_time - full_steps as f64 * DT;
        let mut velocity = 0.0_f64;
        let mut mass = M0;
        for step in 0..=full_steps {
            let h = if step == full_steps { tail } else { DT };
            if h <= 0.0 {
                continue;
            }
            // `m' = -mdot` is constant, so every RK4 stage shares that slope and
            // only the velocity stages differ.
            let k1 = THRUST / mass;
            let k2 = THRUST / (mass - 0.5 * h * mass_flow);
            let k3 = k2;
            let k4 = THRUST / (mass - h * mass_flow);
            velocity += h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
            mass -= h * mass_flow;
        }
        assert!(
            rel(mass, mf) < 1.0e-9,
            "integrated final mass {mass:.9} vs mf {mf:.9}"
        );

        let ideal =
            tsiolkovsky_delta_v_checked(ISP, G0, M0, mf).expect("S-IC-class stage is in domain");
        let relative_error = rel(velocity, ideal);
        assert!(
            relative_error < 1.0e-9,
            "integrated {velocity:.12} vs rocket equation {ideal:.12} (rel {relative_error:e})"
        );

        // The published C entry point must return the very same number.
        let through_abi =
            mps_core::rapier::spaceflight::kepler::space_tsiolkovsky_delta_v(ISP, G0, M0, mf);
        assert_eq!(
            through_abi, ideal,
            "space_tsiolkovsky_delta_v disagrees with the formula layer"
        );
        assert_eq!(last_error_code(), ERR_OK);

        println!("[tsiolkovsky] m0 = {M0:.0} kg, propellant = {PROPELLANT:.0} kg, mf = {mf:.0} kg");
        println!(
            "[tsiolkovsky] T = {THRUST:.0} N, Isp = {ISP:.0} s, ve = {exhaust_velocity:.9} m/s"
        );
        println!("[tsiolkovsky] mdot = {mass_flow:.9} kg/s, burn time = {burn_time:.9} s");
        println!("[tsiolkovsky] RK4 integrated dv = {velocity:.9} m/s");
        println!("[tsiolkovsky] Isp*g0*ln(m0/mf) = {ideal:.9} m/s (rel err {relative_error:.3e})");
        println!("[tsiolkovsky] C ABI space_tsiolkovsky_delta_v = {through_abi:.9} m/s");
    }

    /// Pins gravity loss to the integral of gravity along the thrust axis.
    ///
    /// With the thrust vector held at a fixed angle `theta` from the local
    /// vertical in a uniform field `g`, the velocity the burn actually buys
    /// along that (non-rotating) axis is `dv_ideal - g*t*cos(theta)`.
    /// Equivalently — the "sin pitch" form the test name refers to — the loss is
    /// `g*t*sin(elevation)` when the elevation is measured from the local
    /// horizontal, so a vertical burn (`theta = 0`) pays the full `g*t` and a
    /// 60°-from-vertical burn pays exactly half of it. Two angles are checked so
    /// the trigonometric dependence is actually exercised, not just the
    /// degenerate vertical case.
    #[test]
    fn gravity_loss_is_integral_of_g_sin_pitch() {
        const M0: f64 = 400_000.0;
        const THRUST: f64 = 6_000_000.0;
        const ISP: f64 = 421.0;
        const BURN_TIME: f64 = 100.0;
        const G: f64 = 9.806_65;

        let exhaust_velocity = ISP * G0;
        let mass_flow = THRUST / exhaust_velocity;
        let mf = M0 - mass_flow * BURN_TIME;
        let ideal = tsiolkovsky_delta_v_checked(ISP, G0, M0, mf).expect("burn is in domain");
        let gravity_loss_vertical = G * BURN_TIME;
        println!(
            "[gravity] m0 = {M0:.0} kg, mf = {mf:.6} kg, T = {THRUST:.0} N, Isp = {ISP:.0} s, \
             t = {BURN_TIME:.1} s"
        );
        println!("[gravity] dv_ideal = {ideal:.9} m/s, g*t = {gravity_loss_vertical:.9} m/s");

        // theta is measured from the local vertical: 0 = straight up.
        for theta_deg in [0.0_f64, 60.0] {
            let theta = theta_deg.to_radians();
            let (sin_theta, cos_theta) = theta.sin_cos();

            // Mass-varying 1-D-plus-vertical burn:
            //   dvz/dt = T*cos(theta)/m - g,  dvx/dt = T*sin(theta)/m,
            //   dm/dt  = -mdot.
            const STEPS: u64 = 100_000;
            let h = BURN_TIME / STEPS as f64;
            let mut vz = 0.0_f64;
            let mut vx = 0.0_f64;
            let mut m = M0;
            for _ in 0..STEPS {
                let k1z = THRUST * cos_theta / m - G;
                let k1x = THRUST * sin_theta / m;
                let m2 = m - 0.5 * h * mass_flow;
                let k2z = THRUST * cos_theta / m2 - G;
                let k2x = THRUST * sin_theta / m2;
                let m3 = m - h * mass_flow;
                let k4z = THRUST * cos_theta / m3 - G;
                let k4x = THRUST * sin_theta / m3;
                vz += h / 6.0 * (k1z + 4.0 * k2z + k4z);
                vx += h / 6.0 * (k1x + 4.0 * k2x + k4x);
                m = m3;
            }

            // Velocity gained along the fixed thrust axis (the projection is
            // exact: d/dt(v . u) = T/m - g*cos(theta) for a constant u).
            let achieved = vz * cos_theta + vx * sin_theta;
            let measured_loss = ideal - achieved;
            let expected_loss = G * BURN_TIME * cos_theta;
            assert!(
                rel(measured_loss, expected_loss) < 1.0e-6,
                "theta={theta_deg}: loss {measured_loss:.9} vs g*t*cos(theta) \
                 {expected_loss:.9} m/s"
            );
            assert!(
                rel(achieved, ideal - expected_loss) < 1.0e-6,
                "theta={theta_deg}: achieved {achieved:.9} vs dv_ideal - g*t*cos(theta) \
                 {:.9} m/s",
                ideal - expected_loss
            );
            // Whatever the pitch, the orthogonal speed component carries no
            // gravity loss: it is exactly `dv_ideal*sin(theta)`.
            assert!(
                rel(vx, ideal * sin_theta) < 1.0e-6,
                "theta={theta_deg}: downrange speed {vx:.9} vs dv_ideal*sin(theta) {:.9} m/s",
                ideal * sin_theta
            );

            if theta_deg == 0.0 {
                // Pure vertical: the classic result, the loss is the full g*t.
                assert!(
                    rel(measured_loss, gravity_loss_vertical) < 1.0e-6,
                    "vertical burn must lose the full g*t: {measured_loss:.9} vs \
                     {gravity_loss_vertical:.9} m/s"
                );
                assert!(vx.abs() < 1.0e-9, "vertical burn must not drift sideways");
            }

            println!(
                "[gravity] theta = {theta_deg:>4.1} deg: dv_ideal = {ideal:.9} m/s, \
                 loss = {measured_loss:.9} m/s (g*t*cos(theta) = {expected_loss:.9}), \
                 achieved = {achieved:.9} m/s, downrange = {vx:.9} m/s, vz = {vz:.9} m/s"
            );
        }
    }

    /// Pins the exponential atmosphere model **in isolation**, and the Earth row
    /// that feeds the engine's terrestrial path.
    ///
    /// `atmospheric_density_scale_height` is the single-layer exponential,
    /// `rho(h) = rho0*exp(-(h - h0)/H)`, kept unchanged for every non-terrestrial
    /// body, so one scale height of altitude must divide the density by exactly
    /// `e`; the Earth row must carry the standard sea-level density
    /// (1.225 kg/m³, within a factor of two is the check) and a non-zero scale
    /// height, otherwise a body's density collapses to 0 and every drag number in
    /// the simulation becomes a no-op.
    ///
    /// The engine's **Earth** path is no longer this function: Earth now goes
    /// through the US Standard Atmosphere 1976 profile
    /// (`standard_atmosphere_density`, pinned against the published table in
    /// `super::standard_atmosphere`), so this test no longer claims the two
    /// layers are the same function at Earth altitudes. It splits what used to be
    /// one claim into the two it conflated: the exponential is checked against
    /// itself (its own e-folding and monotonicity), the standard model against
    /// the standard's sea-level density and monotonicity, and the cosmos wrappers
    /// are checked to be *exactly* the model each altitude range is supposed to
    /// use - `atmosphere_density_at` (exponential) bit for bit against the
    /// formula layer, `atmosphere_density_at_model` (Earth) bit for bit against
    /// the standard profile. No coverage was dropped.
    #[test]
    fn exponential_atmosphere_matches_its_scale_height_and_stays_physical() {
        use mps_formula::celestial_data::{
            CelestialBodyId, EARTH_SCALE_HEIGHT, EARTH_SURFACE_DENSITY, get_celestial_body,
        };
        use mps_formula::spaceflight::perturbation::{
            atmospheric_density_scale_height, standard_atmosphere_density,
        };

        let earth = get_celestial_body(CelestialBodyId::Earth);
        // The Earth row must actually carry an atmosphere, or drag is dead code.
        assert_eq!(earth.scale_height, EARTH_SCALE_HEIGHT);
        assert_eq!(earth.surface_density, EARTH_SURFACE_DENSITY);
        assert!(earth.scale_height > 0.0, "Earth must have a scale height");
        assert!(
            earth.surface_density > 0.0,
            "Earth must have a surface density"
        );

        let rho = |altitude: f64| {
            atmospheric_density_scale_height(
                earth.surface_density,
                altitude,
                0.0, // reference height = the surface
                earth.scale_height,
            )
            .expect("valid density parameters")
        };

        let sea_level = rho(0.0);
        let standard_sea_level = STANDARD_ATMOSPHERE_SEA_LEVEL;
        let sea_level_ratio = sea_level / standard_sea_level;
        assert!(
            (0.5..=2.0).contains(&sea_level_ratio),
            "sea-level density {sea_level:.9} kg/m3 is not within a factor of 2 of \
             {standard_sea_level} kg/m3"
        );

        // Strictly decreasing, finite and non-negative all the way to 1000 km.
        let mut previous = f64::INFINITY;
        for km in 0..=1_000 {
            let density = rho(km as f64 * 1_000.0);
            assert!(
                density.is_finite() && density >= 0.0,
                "{km} km: density {density:e} is not physical"
            );
            assert!(
                density < previous,
                "{km} km: density {density:e} did not decrease (previous {previous:e})"
            );
            previous = density;
        }

        // One scale height of altitude divides the density by e (within 1%).
        let one_scale_height_above = rho(earth.scale_height);
        let e_fold = sea_level / one_scale_height_above;
        assert!(
            rel(e_fold, std::f64::consts::E) < 0.01,
            "one scale height ({:.3} m) divides the density by {e_fold:.9}, not e",
            earth.scale_height
        );

        println!(
            "[atmosphere] Earth surface_density = {:.9} kg/m3, scale_height = {:.3} m",
            earth.surface_density, earth.scale_height
        );
        println!(
            "[atmosphere] exponential rho(0) = {sea_level:.12e} kg/m3 (ratio to 1.225 = \
             {sea_level_ratio:.9})"
        );
        println!("[atmosphere] exponential rho(one scale height) = {one_scale_height_above:.12e}");
        println!(
            "[atmosphere] sea level / one scale height = {e_fold:.9} (e = {:.9})",
            std::f64::consts::E
        );

        // ── The other model: the US76 profile the engine now uses for Earth. ──
        // Same row, same altitudes: the standard's own sea-level density is the
        // row's `surface_density` to machine precision (1.225 kg/m³ is the US76
        // sea-level value), which is what makes the scale factor in
        // `atmosphere_density_at_model` exactly 1.0 for the shipped Earth data.
        let us76_sea_level = standard_atmosphere_density(0.0).expect("sea level is in range");
        assert!(
            rel(us76_sea_level, earth.surface_density) < 1.0e-6,
            "the US76 sea-level density {us76_sea_level:.12e} kg/m3 must be the Earth row's \
             {} kg/m3 (101325 Pa / (287.053 * 288.15 K) lands 4.4e-7 below the rounded 1.225)",
            earth.surface_density
        );
        let mut previous_standard = f64::INFINITY;
        for km in 0..=1_000 {
            let density = standard_atmosphere_density(km as f64 * 1_000.0).expect("in range");
            assert!(
                density.is_finite() && density >= 0.0,
                "{km} km: standard density {density:e} is not physical"
            );
            assert!(
                density < previous_standard,
                "{km} km: standard density {density:e} did not decrease (previous \
                 {previous_standard:e})"
            );
            previous_standard = density;
        }
        for km in [
            0.0_f64, 11.0, 20.0, 32.0, 47.0, 71.0, 86.0, 100.0, 200.0, 400.0, 1_000.0,
        ] {
            let altitude = km * 1_000.0;
            println!(
                "[atmosphere] rho({km:>6.0} km): exponential {:.6e} -> US76 {:.6e} kg/m3",
                rho(altitude),
                standard_atmosphere_density(altitude).expect("in range")
            );
        }

        #[cfg(feature = "cosmos")]
        {
            use mps_cosmos::perturbation::{atmosphere_density_at, atmosphere_density_at_model};

            // The exponential path is still reachable and still this exact
            // function of this exact row (bit for bit).
            assert_eq!(
                atmosphere_density_at(earth, 0.0),
                sea_level,
                "mps_cosmos::perturbation::atmosphere_density_at disagrees with the formula layer"
            );
            for km in [0.0_f64, 8.5, 50.0, 200.0, 400.0, 1_000.0] {
                let altitude = km * 1_000.0;
                assert_eq!(
                    atmosphere_density_at(earth, altitude),
                    rho(altitude),
                    "the cosmos exponential wrapper disagrees at {km} km"
                );
            }
            // The engine path: Earth's density is the standard profile, unscaled
            // because the row's sea-level density is the US76 one.
            for km in [0.0_f64, 8.5, 50.0, 100.0, 200.0, 400.0, 1_000.0] {
                let altitude = km * 1_000.0;
                assert_eq!(
                    atmosphere_density_at_model(earth, altitude),
                    standard_atmosphere_density(altitude).expect("in range"),
                    "Earth's model density disagrees with the US76 profile at {km} km"
                );
            }
            // A body with no atmosphere must report zero from both paths, not a
            // fake density.
            let moon = get_celestial_body(CelestialBodyId::Moon);
            assert_eq!(atmosphere_density_at(moon, 0.0), 0.0);
            assert_eq!(atmosphere_density_at_model(moon, 0.0), 0.0);
            println!(
                "[atmosphere] atmosphere_density_at == exponential and \
                 atmosphere_density_at_model(Earth) == US76: 0..1000 km"
            );
        }
    }

    /// Pure-arithmetic delta-v ledger for the three-stage vehicle the launch
    /// simulation flies.
    ///
    /// No integration: three closed-form stage delta-v values, their sum, and a
    /// comparison against the idealised 200 km LEO requirement
    /// (`v_circ - v_surface_rotation`) plus a documented loss allowance. Every
    /// intermediate number is printed because a README table quotes them. The
    /// stage-1 sea-level TWR is pinned to the range a launcher can actually lift
    /// off with, which is the one figure that cannot be read off the rocket
    /// equation at all.
    #[test]
    fn delta_v_budget_of_a_three_stage_launcher_closes() {
        use mps_formula::celestial_data::{EARTH_EQ_RADIUS, EARTH_GM, EARTH_ROTATION_RATE};

        // (dry mass, propellant, specific impulse) — kg, kg, s.
        const STAGES: [(f64, f64, f64); 3] = [
            (130_000.0, 2_150_000.0, 263.0),
            (40_000.0, 450_000.0, 421.0),
            (12_000.0, 105_000.0, 421.0),
        ];
        const PAYLOAD: f64 = 100_000.0;
        // First-stage sea-level thrust (N): the S-IC-class figure the whole
        // ledger series is built around.
        const STAGE1_THRUST: f64 = 34_500_000.0;
        // Documented loss allowance for a 200 km LEO ascent: gravity, drag and
        // steering. 1.5 km/s is the conventional budget for a launcher whose
        // target is a ~200 km circular orbit.
        const LOSS_ALLOWANCE: f64 = 1_500.0;

        let mut above = PAYLOAD;
        let mut stage_m0 = [0.0_f64; 3];
        let mut stage_mf = [0.0_f64; 3];
        let mut stage_delta_v = [0.0_f64; 3];
        for index in (0..STAGES.len()).rev() {
            let (dry, propellant, isp) = STAGES[index];
            let m0 = dry + propellant + above;
            let mf = dry + above; // the stage's propellant is gone, its dry mass stays
            let delta_v = tsiolkovsky_delta_v_checked(isp, G0, m0, mf)
                .expect("stage masses are a valid burn");
            // Independent re-derivation of the same arithmetic (plain ln, no
            // engine path), so a typo in the mass bookkeeping above shows up.
            let reference = isp * G0 * (m0 / mf).ln();
            assert!(
                rel(delta_v, reference) < 1.0e-12,
                "stage {}: {delta_v:.12} vs {reference:.12}",
                index + 1
            );
            assert!(delta_v.is_finite() && delta_v > 0.0);
            stage_m0[index] = m0;
            stage_mf[index] = mf;
            stage_delta_v[index] = delta_v;
            above = m0;
        }

        let total_delta_v: f64 = stage_delta_v.iter().sum();
        assert!(
            rel(
                total_delta_v,
                stage_delta_v[0] + stage_delta_v[1] + stage_delta_v[2]
            ) < 1.0e-15,
            "the total must be the plain sum of the stages"
        );

        // Idealised 200 km circular LEO requirement, launched eastward from the
        // equator so the rotation rate helps.
        let radius_leo = EARTH_EQ_RADIUS + 200_000.0;
        let v_circular = (EARTH_GM / radius_leo).sqrt();
        let v_rotation = EARTH_ROTATION_RATE * EARTH_EQ_RADIUS;
        let requirement_ideal = v_circular - v_rotation;
        let requirement_with_losses = requirement_ideal + LOSS_ALLOWANCE;
        assert!(
            total_delta_v > requirement_with_losses,
            "budget {total_delta_v:.6} m/s must clear {requirement_with_losses:.6} m/s"
        );
        let margin = total_delta_v - requirement_with_losses;
        assert!(margin > 0.0, "the budget must close with a positive margin");

        // The stage-1 delta-v read back through the C export must agree too.
        let stage1_through_abi = mps_core::rapier::spaceflight::kepler::space_tsiolkovsky_delta_v(
            STAGES[0].2,
            G0,
            stage_m0[0],
            stage_mf[0],
        );
        assert_eq!(stage1_through_abi, stage_delta_v[0]);

        let liftoff_mass = stage_m0[0];
        let liftoff_twr = STAGE1_THRUST / (liftoff_mass * G0);
        assert!(
            (1.1..1.4).contains(&liftoff_twr),
            "liftoff TWR {liftoff_twr:.6} outside the launchable range 1.1..1.4"
        );

        for index in 0..STAGES.len() {
            let (dry, propellant, isp) = STAGES[index];
            println!(
                "[budget] stage {}: dry {dry:.0} kg, propellant {propellant:.0} kg, Isp {isp:.0} s, \
                 m0 {:.0} kg, mf {:.0} kg, dv {:.6} m/s",
                index + 1,
                stage_m0[index],
                stage_mf[index],
                stage_delta_v[index]
            );
        }
        println!("[budget] payload {PAYLOAD:.0} kg, liftoff mass {liftoff_mass:.0} kg");
        println!("[budget] total delta-v = {total_delta_v:.6} m/s");
        println!(
            "[budget] v_circ(200 km) = {v_circular:.6} m/s, surface rotation = {v_rotation:.6} m/s, \
             ideal requirement = {requirement_ideal:.6} m/s"
        );
        println!(
            "[budget] requirement + {LOSS_ALLOWANCE:.0} m/s losses = \
             {requirement_with_losses:.6} m/s, margin = {margin:.6} m/s"
        );
        println!(
            "[budget] stage-1 liftoff TWR = {liftoff_twr:.9} (T = {STAGE1_THRUST:.0} N over \
             {liftoff_mass:.0} kg)"
        );
    }
}

/// The three engineering planet atmospheres of
/// `mps_formula::spaceflight` (`Mars`, `Titan`, `Jupiter`) beside the Earth
/// standard, and the `AtmosphereModel` selector that names them.
///
/// The Earth model is a **standard**: a document fixes its numbers, and the
/// selector's `Earth` variant is that same function (`standard_atmosphere_density`,
/// bit for bit). The other three are **engineering approximations** - barometric
/// fits anchored on the published state at each planet's own datum - and the code
/// and these tests treat them as such: every row's datum, composition and source
/// is asserted to be stated, and every number checked here is traced to the source
/// the row names (NASA NSSDCA fact sheets for Mars and Jupiter; Titan's published
/// surface state). No test below claims a fit is a standard.
#[cfg(test)]
mod planet_atmospheres {
    use mps_formula::spaceflight::{
        AtmosphereModel, JUPITER_ATMOSPHERE, MARS_ATMOSPHERE, PlanetAtmosphere, TITAN_ATMOSPHERE,
        standard_atmosphere_density,
    };

    /// Relative error against `want`, floored so a zero reference cannot turn the
    /// ratio into a NaN.
    fn rel(got: f64, want: f64) -> f64 {
        (got - want).abs() / want.abs().max(1.0e-30)
    }

    /// Isothermal scale height of a one-layer planet row (m): `R*T/g`.
    fn isothermal_scale_height(profile: &PlanetAtmosphere, temperature_k: f64) -> f64 {
        profile.specific_gas_constant * temperature_k / profile.gravity_m_s2
    }

    #[test]
    fn planet_datums_match_their_documented_reference() {
        // ── Earth: the US76 sea-level density. The barometric evaluation
        // 101 325 Pa / (287.053 * 288.15 K) lands at 1.224 999 5, so the published
        // 1.225 is 4.4e-7 away: a 1e-6 band is exactly the rounding, nothing more.
        let earth = AtmosphereModel::Earth;
        let earth_datum = earth.density(0.0).expect("sea level is inside the model");
        assert!(
            rel(earth_datum, 1.225) < 1.0e-6,
            "US76 sea level {earth_datum:.12} kg/m3 vs the published 1.225 (rounding only)"
        );
        assert_eq!(
            earth.datum_density_kg_m3(),
            1.225,
            "the Earth row's scaling anchor must stay the US76 sea-level density"
        );

        // ── Mars: the fact sheet's "~0.016 +/- 0.006 kg/m^3" surface density. The
        // model's datum is the ideal-gas state of the fact sheet's own (6.36 mbar,
        // 214 K, mean molar mass 43.49), 0.01555 kg/m^3 - 2.9 % below the quoted
        // ~0.016, which is quoted to one significant figure over a 40 % scatter. A
        // 5 % band is therefore the honest tolerance: tighter than the source's own
        // precision, looser than the derivation.
        let mars_datum = AtmosphereModel::Mars
            .density(0.0)
            .expect("the Mars datum is inside the model");
        assert!(
            rel(mars_datum, 0.016) < 0.05,
            "Mars datum {mars_datum:.9} kg/m3 vs the fact sheet's ~0.016 +/- 0.006 (2.9 % off)"
        );
        assert_eq!(
            mars_datum.to_bits(),
            MARS_ATMOSPHERE.datum_density_kg_m3.to_bits(),
            "the Mars density at 0 m must be the row's datum density"
        );
        // The same four numbers must reproduce the fact sheet's own 11.0 km scale
        // height - this is the cross-check that makes the row a fit to the source
        // rather than a curve of its own.
        let mars_h = isothermal_scale_height(&MARS_ATMOSPHERE, 214.0);
        assert!(
            rel(mars_h, 11_000.0) < 0.01,
            "Mars scale height {mars_h:.3} m vs the fact sheet's 11.0 km (0.3 % off)"
        );

        // ── Titan: no surface density is quoted in the row's source, so the
        // reference is the ideal-gas state of the documented datum (150 kPa, 94 K);
        // the model must reproduce that exactly, land in the 5.0..5.6 kg/m^3 band
        // the documented composition (27.30 kg/kmol) allows, and give a scale height
        // inside the 15-50 km range published for Titan.
        let titan_datum = AtmosphereModel::Titan
            .density(0.0)
            .expect("the Titan datum is the model's floor");
        assert!(
            rel(
                titan_datum,
                150_000.0 / (TITAN_ATMOSPHERE.specific_gas_constant * 94.0)
            ) < 1.0e-15,
            "Titan datum {titan_datum:.9} kg/m3 must be 150 kPa / (R * 94 K)"
        );
        assert!(
            (5.0..5.6).contains(&titan_datum),
            "Titan datum {titan_datum:.6} kg/m3 is outside the 5.0..5.6 band the documented \
             composition allows"
        );
        let titan_h = isothermal_scale_height(&TITAN_ATMOSPHERE, 94.0);
        assert!(
            (15_000.0..50_000.0).contains(&titan_h),
            "Titan scale height {titan_h:.3} m is outside the published 15-50 km range"
        );

        // ── Jupiter: the fact sheet's 0.16 kg/m^3 at the 1-bar level. The model's
        // datum is 1 bar / (3745.25 J/(kg*K) * 165 K) = 0.16182, 1.1 % above the
        // rounded 0.16 -> a 2 % band; and the same numbers must give the fact
        // sheet's 27 km scale height (the 23.12 m/s^2 equatorial gravity is what
        // makes that 27 km, not the 25.92 mean).
        let jupiter_datum = AtmosphereModel::Jupiter
            .density(0.0)
            .expect("the 1-bar level is inside the model");
        assert!(
            rel(jupiter_datum, 0.16) < 0.02,
            "Jupiter datum {jupiter_datum:.9} kg/m3 vs the fact sheet's 0.16 at 1 bar (1.1 % off)"
        );
        let jupiter_h = isothermal_scale_height(&JUPITER_ATMOSPHERE, 165.0);
        assert!(
            rel(jupiter_h, 27_000.0) < 0.02,
            "Jupiter scale height {jupiter_h:.3} m vs the fact sheet's 27 km (1.0 % off)"
        );

        for (model, datum, composition, source) in AtmosphereModel::ALL
            .map(|model| (model, model.datum(), model.composition(), model.source()))
        {
            println!(
                "[planets] {model:?}: datum = {datum}; composition = {composition}; source = \
                 {source}"
            );
            assert!(
                !datum.is_empty() && !composition.is_empty() && !source.is_empty(),
                "{model:?} must document its datum, composition and source"
            );
        }
        println!(
            "[planets] datum densities: Earth {:.9}, Mars {mars_datum:.9}, Titan {titan_datum:.9}, \
             Jupiter {jupiter_datum:.9} kg/m3",
            earth.datum_density_kg_m3()
        );
    }

    /// **Earth is bit-identical through the new selector.**
    ///
    /// `AtmosphereModel::Earth` is not a re-implementation of the standard: it *is*
    /// `standard_atmosphere_density`, so the two must agree in every f64 bit, at
    /// every altitude, including the out-of-range `None` below the standard's
    /// -5 km floor. 2001 samples from -5 km to 2000 km (the fitted range plus the
    /// documented 1000-2000 km extrapolation), compared with `f64::to_bits`.
    #[test]
    fn earth_variant_is_bit_identical_to_the_standard_atmosphere() {
        let mut compared = 0_u32;
        for step in 0..=2_000 {
            let altitude = -5_000.0 + 2_005_000.0 * step as f64 / 2_000.0;
            match (
                AtmosphereModel::Earth.density(altitude),
                standard_atmosphere_density(altitude),
            ) {
                (Some(selected), Some(standard)) => {
                    assert_eq!(
                        selected.to_bits(),
                        standard.to_bits(),
                        "the Earth variant must be the standard atmosphere bit for bit at \
                         {altitude} m ({selected:e} vs {standard:e} kg/m3)"
                    );
                    compared += 1;
                }
                (None, None) => {}
                (selected, standard) => panic!(
                    "the Earth variant and the standard disagree on validity at {altitude} m: \
                     {selected:?} vs {standard:?}"
                ),
            }
        }
        assert!(
            compared > 2_000,
            "the sweep must compare inside the standard's range, got {compared}"
        );

        // The domain behaviour is the standard's own, unchanged.
        assert!(AtmosphereModel::Earth.density(-5_000.0).is_some());
        assert_eq!(
            AtmosphereModel::Earth.density(-5_000.1),
            None,
            "below the standard's floor the Earth variant must reject, exactly as US76 does"
        );
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                AtmosphereModel::Earth.density(bad),
                None,
                "a non-finite altitude must be rejected, got a value at {bad}"
            );
        }
        println!(
            "[planets] Earth variant: {compared} altitudes bit-identical to \
             standard_atmosphere_density (-5 km .. 2000 km)"
        );
    }

    /// **Every model decays monotonically and is continuous at its handovers.**
    ///
    /// A drag model that steps at a layer base or at the point where its
    /// extrapolation starts hands the integrator a force discontinuity, so: each
    /// model is sampled 20 001 times from below its floor to 1000 km above its
    /// ceiling and must be finite, non-negative and non-increasing, and the
    /// relative jump across every handover - each layer base and the ceiling where
    /// the top scale height takes over - must stay under 1e-8.
    ///
    /// Each handover is straddled by 1e-6 m, not by 1 m: a density profile has a
    /// *slope* (`d rho/dh = -rho/H`, 1.2e-4 per metre at Earth's sea level), so any
    /// finite straddle carries the gradient as well as any step - at 1 m the
    /// gradient alone is 1.9e-4 and the test would be measuring the model, not the
    /// seam. 1e-6 m leaves the gradient at ~1e-10 and lets the seam show.
    ///
    /// 1e-8 is then chosen against the one handover that is not exact by
    /// construction: Jupiter's datum seam, where the lower layer's base pressure is
    /// the rounded barometric continuation of the (1 bar, 165 K) datum state and
    /// therefore carries a 2.2e-11 relative residual. Everything else is continuous
    /// to rounding: the layer chain integrates the same state across a base, and
    /// the above-ceiling continuation is the same exponential evaluated at the
    /// ceiling (relative jump exactly 0).
    #[test]
    fn planet_models_are_monotone_and_continuous_at_their_handovers() {
        const SAMPLES: usize = 20_001;
        // Below the floor of a model that clamps, the density is constant, so the
        // sweep has to start below the floor to exercise the clamp.
        const BELOW_FLOOR: f64 = 200_000.0;
        const ABOVE_CEILING: f64 = 1_000_000.0;

        for model in AtmosphereModel::ALL {
            let (floor, ceiling) = model.valid_altitude_range_m();
            let low = if model == AtmosphereModel::Earth {
                floor
            } else {
                floor - BELOW_FLOOR
            };
            let high = ceiling + ABOVE_CEILING;

            let mut previous = f64::INFINITY;
            for index in 0..SAMPLES {
                let altitude = low + (high - low) * index as f64 / (SAMPLES - 1) as f64;
                let density = model
                    .density(altitude)
                    .unwrap_or_else(|| panic!("{model:?}: {altitude} m must be a valid input"));
                assert!(
                    density.is_finite() && density >= 0.0,
                    "{model:?}: the density at {altitude} m ({density:e}) is not physical"
                );
                assert!(
                    density <= previous,
                    "{model:?}: the density rose from {previous:e} to {density:e} at {altitude} m"
                );
                previous = density;
            }

            // Handovers: every layer base inside the fitted range, plus the ceiling.
            let handovers: Vec<f64> = match model.profile() {
                Some(profile) => profile
                    .layers
                    .iter()
                    .map(|layer| layer.base_geopotential_altitude_m)
                    .chain(std::iter::once(profile.ceiling_altitude_m))
                    .collect(),
                // US76: the geopotential layer bases converted to the geometric
                // altitude the function consumes, plus the 86 km seam where the
                // tabulated upper region takes over.
                None => vec![
                    0.0, 11_019.068, 20_063.124, 32_161.903, 47_350.092, 51_412.480, 72_622.295,
                    // The geometric altitude of the 84 852 m geopotential ceiling: the seam
                    // where the tabulated upper region takes over.
                    85_999.953,
                ],
            };
            let mut widest: (f64, f64) = (0.0, 0.0);
            for handover in handovers {
                let below = model
                    .density(handover - 1.0e-6)
                    .unwrap_or_else(|| panic!("{model:?}: {handover} m must be valid"));
                let above = model
                    .density(handover + 1.0e-6)
                    .unwrap_or_else(|| panic!("{model:?}: {handover} m must be valid"));
                let jump = rel(above, below);
                if jump > widest.0 {
                    widest = (jump, handover);
                }
                assert!(
                    jump < 1.0e-8,
                    "{model:?}: the density jumps by {jump:e} across the {handover} m handover \
                     ({below:e} -> {above:e} kg/m3)"
                );
            }
            println!(
                "[planets] {model:?}: {SAMPLES} samples over [{low:.0}, {high:.0}] m monotone, \
                 widest handover jump {:e} at {:.0} m",
                widest.0, widest.1
            );
        }
    }

    /// **Jupiter's datum is the 1-bar level, not a surface.**
    ///
    /// The altitude zero is a pressure level, so the model must answer on both
    /// sides of it and say which is which:
    /// * at the datum: the fact sheet's 0.16 kg/m^3 (1.1 % model error);
    /// * above it: thinner, down to the 50 km ceiling and the documented
    ///   exponential continuation above that;
    /// * below it: **denser**, following the published troposphere down to the
    ///   10-bar level 90 km below (0.78 kg/m^3) and clamped there, because below
    ///   the 10-bar level hydrogen is supercritical and the barometric form has no
    ///   meaning;
    /// * the datum seam is continuous (the lower layer's base pressure is the
    ///   barometric continuation of the datum state).
    #[test]
    fn jupiter_datum_is_the_one_bar_level_not_a_surface() {
        let jupiter = AtmosphereModel::Jupiter;
        let (floor, ceiling) = jupiter.valid_altitude_range_m();
        assert_eq!((floor, ceiling), (-90_000.0, 50_000.0));

        let datum = jupiter.density(0.0).expect("the datum is inside the model");
        assert!(
            rel(datum, 0.16) < 0.02,
            "the 1-bar density {datum:.9} kg/m3 must be the fact sheet's 0.16 (1.1 % off)"
        );

        // Above the datum: thinner, and still positive at the ceiling.
        let mut previous = datum;
        for km in [0.1_f64, 1.0, 10.0, 25.0, 50.0] {
            let density = jupiter
                .density(km * 1_000.0)
                .expect("inside the fitted range");
            assert!(
                density < previous && density > 0.0,
                "above the 1-bar level the density must fall: {km} km gives {density:e} after \
                 {previous:e} kg/m3"
            );
            previous = density;
        }

        // Below the datum: denser, monotonically, down to the 10-bar level.
        let mut previous = datum;
        for km in [-0.1_f64, -1.0, -10.0, -50.0, -90.0] {
            let density = jupiter
                .density(km * 1_000.0)
                .expect("inside the fitted range");
            assert!(
                density > previous,
                "below the 1-bar level the density must rise: {km} km gives {density:e} after \
                 {previous:e} kg/m3"
            );
            previous = density;
        }
        let ten_bar = jupiter
            .density(floor)
            .expect("the 10-bar level is the model's floor");
        assert!(
            rel(
                ten_bar,
                992_793.884_4 / (JUPITER_ATMOSPHERE.specific_gas_constant * 340.0)
            ) < 1.0e-12,
            "the floor density {ten_bar:.9} kg/m3 must be the layer's own (9.928 bar, 340 K) state"
        );
        assert!(
            (4.0..6.0).contains(&(ten_bar / datum)),
            "the 10-bar level must be about 4.8x the datum density, got {:.3}x",
            ten_bar / datum
        );

        // Clamped below the floor, not extrapolated: a density that kept growing
        // with depth would put a 1000 km-deep query at absurd values.
        assert_eq!(
            jupiter.density(floor - 1.0).map(f64::to_bits),
            jupiter.density(floor).map(f64::to_bits),
            "the model must clamp at its floor (the 10-bar level), not extrapolate below it"
        );
        assert_eq!(
            jupiter.density(-1.0e6).map(f64::to_bits),
            jupiter.density(floor).map(f64::to_bits),
            "1 000 km below the 1-bar level must be the clamped floor value"
        );

        // Above the ceiling: the top scale height continues (an extrapolation, not
        // a clamp), so the density keeps falling.
        let at_ceiling = jupiter.density(ceiling).expect("the ceiling is valid");
        let above_ceiling = jupiter
            .density(ceiling + 100_000.0)
            .expect("the extrapolation is valid");
        assert!(
            above_ceiling < at_ceiling && above_ceiling > 0.0,
            "above the ceiling the density must keep falling: {above_ceiling:e} vs \
             {at_ceiling:e} kg/m3"
        );
        let h = isothermal_scale_height(&JUPITER_ATMOSPHERE, 165.0);
        assert!(
            rel(above_ceiling / at_ceiling, (-100_000.0 / h).exp()) < 1.0e-9,
            "the above-ceiling continuation must be exp(-dh / {h:.3} m): {:.9} vs {:.9}",
            above_ceiling / at_ceiling,
            (-100_000.0 / h).exp()
        );

        // The datum seam: continuous, with the documented 2.2e-11 residual.
        let below = jupiter.density(-1.0e-6).expect("valid");
        let above = jupiter.density(1.0e-6).expect("valid");
        assert!(
            rel(above, below) < 1.0e-9,
            "the datum seam must be continuous: {below:e} vs {above:e} kg/m3"
        );

        // The published accuracy cross-check: 50 km above the datum the model and
        // the fact sheet's (0.1 bar, 112 K) state differ by 4.6 % in density.
        let tropopause = jupiter.density(50_000.0).expect("valid");
        let implied = 10_000.0 / (JUPITER_ATMOSPHERE.specific_gas_constant * 112.0);
        println!(
            "[planets] Jupiter: datum {datum:.6} kg/m3, 10-bar floor {ten_bar:.6}, 50 km \
             {tropopause:.6} vs the published (0.1 bar, 112 K) {implied:.6} kg/m3 ({:.2} %)",
            (tropopause / implied - 1.0) * 100.0
        );
        assert!(
            rel(tropopause, implied) < 0.10,
            "the isothermal fit must stay within 10 % of the published 0.1-bar density, got \
             {:.2} %",
            (tropopause / implied - 1.0) * 100.0
        );

        assert_eq!(jupiter.density(f64::NAN), None);
    }

    /// **Out-of-range altitudes: clamped below the floor, extrapolated above the
    /// ceiling, rejected when they are not altitudes at all.**
    ///
    /// The three engineering models clamp at their floor (a vehicle at or below a
    /// planet's datum must still feel air, and Jupiter's floor is the published
    /// 10-bar level) and continue the top scale height above their ceiling. Earth,
    /// a published standard, keeps its own behaviour: it *rejects* below -5 km
    /// (`None`, which the engine turns into no drag) and extrapolates above
    /// 1000 km. Both policies are pinned here so a later edit cannot silently swap
    /// one for the other.
    #[test]
    fn out_of_range_altitudes_follow_the_documented_policy() {
        // Mars: clamped at its -10 km floor (deep enough for Hellas Planitia).
        assert_eq!(
            AtmosphereModel::Mars.density(-10_000.0).map(f64::to_bits),
            AtmosphereModel::Mars.density(-500_000.0).map(f64::to_bits),
            "Mars must clamp at its floor"
        );
        assert!(
            AtmosphereModel::Mars.density(-9_000.0).expect("valid")
                < AtmosphereModel::Mars.density(-10_000.0).expect("valid"),
            "Mars must still get denser towards its floor"
        );

        // Titan: clamped at its surface.
        assert_eq!(
            AtmosphereModel::Titan.density(-1.0).map(f64::to_bits),
            AtmosphereModel::Titan.density(-1.0e5).map(f64::to_bits),
            "Titan has no terrain below its surface, so the surface value is clamped"
        );
        assert_eq!(
            AtmosphereModel::Titan.density(0.0).map(f64::to_bits),
            AtmosphereModel::Titan.density(-1.0e5).map(f64::to_bits),
        );

        // Above every ceiling the top scale height continues, exponentially.
        for model in [
            AtmosphereModel::Mars,
            AtmosphereModel::Titan,
            AtmosphereModel::Jupiter,
        ] {
            let (_, ceiling) = model.valid_altitude_range_m();
            let at_ceiling = model.density(ceiling).expect("valid");
            let above = model
                .density(ceiling + 1_000_000.0)
                .expect("the extrapolation is finite");
            assert!(
                above < at_ceiling && above > 0.0,
                "{model:?} must extrapolate above its ceiling, got {above:e} vs {at_ceiling:e}"
            );
        }

        // Earth: rejects below its floor (unchanged), extrapolates above its
        // 1000 km table.
        assert_eq!(AtmosphereModel::Earth.density(-5_000.1), None);
        assert!(
            AtmosphereModel::Earth.density(-5_000.0).is_some(),
            "the standard's floor itself is still valid"
        );
        assert!(
            AtmosphereModel::Earth
                .density(2_000_000.0)
                .expect("the extrapolation is finite")
                > 0.0
        );

        // A non-finite altitude is never an altitude.
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            for model in AtmosphereModel::ALL {
                assert_eq!(
                    model.density(bad),
                    None,
                    "{model:?} must reject the non-finite altitude {bad}"
                );
            }
        }
        println!(
            "[planets] out-of-range: planet models clamp at the floor and extrapolate above the \
             ceiling; Earth rejects below -5 km (None) and extrapolates above 1000 km"
        );
    }

    /// The selector's plumbing: the four names, the honesty labels, and the
    /// profile accessors.
    ///
    /// Earth must keep saying it is the published standard; the other three must
    /// say, in the string the host can read, that they are **not** a published
    /// table. That is the honesty rule made checkable rather than a promise in a
    /// comment.
    #[test]
    fn atmosphere_models_name_their_planet_and_admit_what_they_are() {
        assert_eq!(AtmosphereModel::ALL.len(), 4);
        for model in AtmosphereModel::ALL {
            let (floor, ceiling) = model.valid_altitude_range_m();
            assert!(
                floor < ceiling,
                "{model:?} must have a non-empty fitted range, got [{floor}, {ceiling}] m"
            );
            assert!(
                model.datum_density_kg_m3() > 0.0,
                "{model:?} must have a positive datum density"
            );
        }
        assert_eq!(
            AtmosphereModel::from_body_name("Earth"),
            Some(AtmosphereModel::Earth)
        );
        assert_eq!(
            AtmosphereModel::from_body_name("Mars"),
            Some(AtmosphereModel::Mars)
        );
        assert_eq!(
            AtmosphereModel::from_body_name("Titan"),
            Some(AtmosphereModel::Titan)
        );
        assert_eq!(
            AtmosphereModel::from_body_name("Jupiter"),
            Some(AtmosphereModel::Jupiter)
        );
        for none in ["Venus", "Testia", "", "mars", "MOON"] {
            assert_eq!(
                AtmosphereModel::from_body_name(none),
                None,
                "{none:?} must keep the exponential fallback, not silently select a planet"
            );
        }

        assert!(
            AtmosphereModel::Earth
                .source()
                .contains("Standard Atmosphere 1976"),
            "Earth must be documented as the US76 standard"
        );
        assert!(
            AtmosphereModel::Earth.profile().is_none(),
            "Earth is the standard atmosphere, not a PlanetAtmosphere fit"
        );
        for model in [
            AtmosphereModel::Mars,
            AtmosphereModel::Titan,
            AtmosphereModel::Jupiter,
        ] {
            assert!(
                model.profile().is_some(),
                "{model:?} must be backed by a PlanetAtmosphere row"
            );
            assert!(
                model.source().contains("not a published table"),
                "{model:?} is an engineering fit and must say so in its source string, got {:?}",
                model.source()
            );
            assert!(
                !model.datum().is_empty() && !model.composition().is_empty(),
                "{model:?} must document its datum and composition"
            );
        }
        assert!(
            AtmosphereModel::Jupiter.datum().contains("1-bar"),
            "Jupiter's datum must be documented as the 1-bar level, got {:?}",
            AtmosphereModel::Jupiter.datum()
        );
        assert!(
            AtmosphereModel::Mars.datum().contains("surface")
                && AtmosphereModel::Titan.datum().contains("surface"),
            "Mars and Titan are referenced to a surface"
        );

        // The three rows are genuinely different models, not one row renamed.
        let datums: Vec<u64> = [
            AtmosphereModel::Mars,
            AtmosphereModel::Titan,
            AtmosphereModel::Jupiter,
        ]
        .iter()
        .map(|model| model.datum_density_kg_m3().to_bits())
        .collect();
        assert!(
            datums[0] != datums[1] && datums[1] != datums[2] && datums[0] != datums[2],
            "the three planet rows must be distinct"
        );
        println!(
            "[planets] selector: 4 models, 4 names, Earth = US76, the other three labelled \
             engineering approximations (not a published table)"
        );
    }
}

/// **The tabulated-tail format.** A tail is a `&'static [TailPoint]` on a
/// `PlanetAtmosphere` (plus the hand-over altitude), and `&[]` is a first-class
/// "no table transcribed" state. These tests pin the four things that make the
/// format trustworthy without any planetary data being present:
///
/// * the interpolation is log-linear and shared with the US76 upper table, so
///   one implementation serves Earth and a future planet tail;
/// * it is continuous at the hand-over and continues the last segment's log
///   slope above the top point (an extrapolation, documented as such);
/// * the three shipped rows, whose tails are empty, reproduce the pre-tail
///   analytic fit bit for bit (`f64::to_bits` over a sweep);
/// * a malformed table is rejected - by a `const` assertion for the rows this
///   crate ships, and by a `None` answer for a table assembled by hand.
#[cfg(test)]
mod tabulated_tail {
    use mps_formula::spaceflight::{
        AtmosphereLayer, AtmosphereModel, JUPITER_ATMOSPHERE, MARS_ATMOSPHERE, PlanetAtmosphere,
        TITAN_ATMOSPHERE, TailPoint, tail_is_well_formed,
    };

    #[test]
    fn atmosphere_reference_intervals_distinguish_extrapolation() {
        for (model, expected) in [
            (AtmosphereModel::Earth, (-5_000.0, 1_000_000.0)),
            (AtmosphereModel::Mars, (-10_000.0, 100_000.0)),
            (AtmosphereModel::Titan, (0.0, 100_000.0)),
            (AtmosphereModel::Jupiter, (-90_000.0, 50_000.0)),
        ] {
            assert_eq!(model.density_reference_range_m(), expected);
            assert!(model.density_is_within_reference_range(expected.0));
            assert!(model.density_is_within_reference_range(expected.1));
            assert!(!model.density_is_within_reference_range(expected.0 - 1.0));
            assert!(!model.density_is_within_reference_range(expected.1 + 1.0));
            assert!(!model.density_is_within_reference_range(f64::NAN));
            assert!(!model.density_is_within_reference_range(f64::INFINITY));
        }
    }

    /// Relative error against `want`, floored so a zero reference cannot turn the
    /// ratio into a NaN.
    fn rel(got: f64, want: f64) -> f64 {
        (got - want).abs() / want.abs().max(1.0e-30)
    }

    /// A one-layer isothermal row whose scale height is exactly 10 000 m:
    /// `R = 300 J/(kg*K)`, `T = 200 K`, `g = 6 m/s^2`, so
    /// `H = R*T/g = 10 000 m` and `rho(h) = 1.0 * exp(-h / 10 000)` with the
    /// datum density `60 000/(300*200) = 1.0` exactly. Clean numbers are the
    /// point: they let the expectations below be exact rather than fitted.
    const SYNTHETIC_LAYERS: [AtmosphereLayer; 1] = [AtmosphereLayer {
        base_geopotential_altitude_m: 0.0,
        base_temperature_k: 200.0,
        lapse_rate_k_per_m: 0.0,
        base_pressure_pa: 60_000.0,
    }];

    /// A two-point tail used only to prove the interpolation form: the densities
    /// are arbitrary but positive, and the hand-over is the first point.
    const INTERPOLATION_TAIL: [TailPoint; 2] = [
        TailPoint {
            altitude_m: 10_000.0,
            density_kg_m3: 1.0e-3,
        },
        TailPoint {
            altitude_m: 20_000.0,
            density_kg_m3: 1.0e-5,
        },
    ];

    /// A tail anchored on the analytic profile at the hand-over: the first point
    /// is `exp(-1)` (the layer's value at 10 km), the second `exp(-3)`, so the
    /// last segment's log slope is exactly `-2` per 10 km and the continuation
    /// above 20 km has a closed form the test can name (`exp(-5)`, `exp(-7)`).
    const CONTINUATION_TAIL: [TailPoint; 2] = [
        TailPoint {
            altitude_m: 10_000.0,
            density_kg_m3: 0.367_879_441_171_442_33,
        },
        TailPoint {
            altitude_m: 20_000.0,
            density_kg_m3: 0.049_787_068_367_103_63,
        },
    ];

    /// The interpolation fixture: the table governs above its 10 km hand-over.
    const SYNTHETIC_INTERPOLATION: PlanetAtmosphere = PlanetAtmosphere {
        specific_gas_constant: 300.0,
        gravity_m_s2: 6.0,
        datum_density_kg_m3: 1.0,
        floor_altitude_m: 0.0,
        ceiling_altitude_m: 10_000.0,
        layers: &SYNTHETIC_LAYERS,
        tail: &INTERPOLATION_TAIL,
        tail_handover_altitude_m: 10_000.0,
    };

    /// The continuity fixture: same row, a tail that starts on the analytic value.
    const SYNTHETIC_CONTINUATION: PlanetAtmosphere = PlanetAtmosphere {
        tail: &CONTINUATION_TAIL,
        ..SYNTHETIC_INTERPOLATION
    };

    /// **Between two points the interpolant is `rho0*(rho1/rho0)^t`.**
    ///
    /// `t` is the *linear* altitude fraction, because an exponential atmosphere
    /// has `ln rho` linear in altitude - that is what "log-linear" means here,
    /// and it is what the US76 upper table has always done. The geometric mean
    /// *density* therefore sits at the arithmetic mean *altitude* (a power law in
    /// altitude would put it at the geometric mean altitude instead; that form is
    /// deliberately not used, and the standard's table would not tolerate it).
    /// The closed form is checked at a quarter, a half and three quarters of the
    /// segment, and the hand-over region is shown to still be analytic below the
    /// first point.
    #[test]
    fn synthetic_tail_interpolates_log_linearly_between_the_points() {
        let row = &SYNTHETIC_INTERPOLATION;
        let (first_altitude, first_density) = (10_000.0_f64, 1.0e-3_f64);
        let (top_altitude, top_density) = (20_000.0_f64, 1.0e-5_f64);
        let ratio = top_density / first_density;

        for fraction in [0.25_f64, 0.5, 0.75] {
            let altitude = first_altitude + (top_altitude - first_altitude) * fraction;
            let got = row
                .density(altitude)
                .unwrap_or_else(|| panic!("{altitude} m must be inside the table"));
            let want = first_density * ratio.powf(fraction);
            assert!(
                rel(got, want) < 1.0e-15,
                "log-linear interpolation at {altitude} m: {got:e} vs {want:e} kg/m3"
            );
        }

        // The geometric mean density at the arithmetic mean altitude: the
        // property that makes log interpolation the correct form for an
        // exponential profile.
        let midpoint = row.density(15_000.0).expect("the midpoint is inside");
        let geometric_mean = (first_density * top_density).sqrt();
        assert!(
            rel(midpoint, geometric_mean) < 1.0e-15,
            "the midpoint density {midpoint:e} must be the geometric mean \
             {geometric_mean:e} of {first_density:e} and {top_density:e}"
        );

        // Below the first point the analytic layers still govern: the layer is
        // isothermal with H = 10 000 m, so rho(5 km) = exp(-0.5) without the tail.
        let below = row.density(5_000.0).expect("inside the fit");
        assert!(
            rel(below, (-0.5_f64).exp()) < 1.0e-12,
            "below the first tail point the layer chain must answer: {below:e} vs {:e}",
            (-0.5_f64).exp()
        );

        // A table-backed row says so, and exposes its points.
        assert!(row.tail_is_present());
        assert_eq!(row.tabulated_tail().map(<[TailPoint]>::len), Some(2));
        println!(
            "[tails] synthetic log-linear interpolation: midpoint {midpoint:e} = sqrt({first_density:e} \
             * {top_density:e}) at 15 km, quarter points within 1e-15 relative"
        );
    }

    /// **The hand-over is continuous, and the last segment's slope continues.**
    ///
    /// The tail's first point is the analytic value at the 10 km hand-over, so
    /// the seam must not step: the relative jump across it must stay inside the
    /// stated bound (`1e-9`; the analytic value is a literal of `exp(-1)` and the
    /// table re-evaluates it, so the residual is rounding, not modelling). Above
    /// the top point the last segment's log slope continues, which for this table
    /// is `exp(-2)` per 10 km: `exp(-5)` one segment above the top, `exp(-7)` two.
    #[test]
    fn synthetic_tail_handover_is_continuous_and_the_last_slope_continues() {
        const BOUND: f64 = 1.0e-9;
        let row = &SYNTHETIC_CONTINUATION;

        // The hand-over: analytic below, table above, 1e-6 m apart.
        let below = row
            .density(10_000.0 - 1.0e-6)
            .expect("the hand-over is valid");
        let above = row
            .density(10_000.0 + 1.0e-6)
            .expect("the hand-over is valid");
        assert!(
            rel(above, below) < BOUND,
            "the hand-over must be continuous to {BOUND:e}: {below:e} -> {above:e} kg/m3 \
             ({:.3e} relative)",
            rel(above, below)
        );
        assert!(
            above > 0.0 && below > 0.0,
            "both sides of the hand-over must be strictly positive: {below:e} / {above:e}"
        );

        // Above the last point: the last segment's log slope continues.
        let first_density = 0.367_879_441_171_442_33_f64;
        let top = row.density(20_000.0).expect("the top point is inside");
        let one_segment = row.density(30_000.0).expect("the continuation is finite");
        let two_segments = row.density(40_000.0).expect("the continuation is finite");
        let segment_ratio = top / first_density;
        assert!(
            rel(one_segment, first_density * segment_ratio.powi(2)) < 1.0e-12,
            "one segment above the top: {one_segment:e} vs {:.9e} kg/m3",
            first_density * segment_ratio.powi(2)
        );
        assert!(
            rel(two_segments, first_density * segment_ratio.powi(3)) < 1.0e-12,
            "two segments above the top: {two_segments:e} vs {:.9e} kg/m3",
            first_density * segment_ratio.powi(3)
        );

        // An exponential continuation has a constant log slope per segment.
        let slope = |altitude: f64| row.density(altitude).expect("finite").ln();
        let first_step = slope(30_000.0) - slope(20_000.0);
        let second_step = slope(40_000.0) - slope(30_000.0);
        assert!(
            (first_step - second_step).abs() < 1.0e-12,
            "the continued log slope must be constant: {first_step:e} vs {second_step:e} per 10 km"
        );
        println!(
            "[tails] synthetic hand-over: {below:e} -> {above:e} kg/m3 (relative {:.3e}), above-top \
             slope {first_step:.9} per 10 km held over two segments",
            rel(above, below)
        );
    }

    /// The no-tail algorithm exactly as it stood before the tail format existed:
    /// clamp at the floor, the barometric layer chain inside the fitted range, the
    /// top layer's scale height continued above the ceiling.
    ///
    /// Written out in the test on purpose. It is the baseline the empty-tail rows
    /// must keep reproducing, so a change to the shared code path that alters the
    /// no-tail answer by one bit fails here; comparing the new code against
    /// itself would prove nothing.
    fn analytic_density_without_tail(profile: &PlanetAtmosphere, altitude_m: f64) -> Option<f64> {
        if !altitude_m.is_finite() {
            return None;
        }
        let altitude_m = altitude_m.max(profile.floor_altitude_m);
        let mut layer = profile.layers[0];
        for candidate in &profile.layers[1..] {
            if altitude_m < candidate.base_geopotential_altitude_m {
                break;
            }
            layer = *candidate;
        }
        let barometric = |layer: AtmosphereLayer, altitude_m: f64| -> f64 {
            let height_above_base = altitude_m - layer.base_geopotential_altitude_m;
            let temperature =
                layer.base_temperature_k + layer.lapse_rate_k_per_m * height_above_base;
            let pressure = if layer.lapse_rate_k_per_m != 0.0 {
                let exponent = profile.gravity_m_s2
                    / (profile.specific_gas_constant * layer.lapse_rate_k_per_m);
                layer.base_pressure_pa * (layer.base_temperature_k / temperature).powf(exponent)
            } else {
                layer.base_pressure_pa
                    * (-profile.gravity_m_s2 * height_above_base
                        / (profile.specific_gas_constant * layer.base_temperature_k))
                        .exp()
            };
            pressure / (profile.specific_gas_constant * temperature)
        };
        let density = if altitude_m <= profile.ceiling_altitude_m {
            barometric(layer, altitude_m)
        } else {
            let ceiling_density = barometric(layer, profile.ceiling_altitude_m);
            let ceiling_temperature = layer.base_temperature_k
                + layer.lapse_rate_k_per_m
                    * (profile.ceiling_altitude_m - layer.base_geopotential_altitude_m);
            let scale_height =
                profile.specific_gas_constant * ceiling_temperature / profile.gravity_m_s2;
            ceiling_density * (-(altitude_m - profile.ceiling_altitude_m) / scale_height).exp()
        };
        if density.is_finite() && density >= 0.0 {
            Some(density)
        } else {
            None
        }
    }

    /// **`tail: &[]` changes nothing, bit for bit.**
    ///
    /// The three engineering rows keep their empty tails, and every density they
    /// answer over a sweep from 200 km below the floor to 1000 km above the
    /// ceiling must be `f64::to_bits`-identical to the pre-tail analytic
    /// algorithm above, including the exact floor and ceiling seams. The
    /// presence queries must agree: empty means "not table-backed".
    #[test]
    fn three_planets_keep_their_empty_tails_bit_for_bit() {
        const SAMPLES: usize = 4_000;
        const BELOW_FLOOR: f64 = 200_000.0;
        const ABOVE_CEILING: f64 = 1_000_000.0;
        let mut compared = 0_u32;
        for model in [
            AtmosphereModel::Mars,
            AtmosphereModel::Titan,
            AtmosphereModel::Jupiter,
        ] {
            let profile = model
                .profile()
                .unwrap_or_else(|| panic!("{model:?} must be backed by a row"));
            assert!(
                profile.tail.is_empty() && !profile.tail_is_present(),
                "{model:?} must keep its empty tail: this round is the format, not the data"
            );
            assert!(
                model.tabulated_tail().is_none(),
                "{model:?} must report no table"
            );

            let (floor, ceiling) = model.valid_altitude_range_m();
            let low = floor - BELOW_FLOOR;
            let high = ceiling + ABOVE_CEILING;
            let mut altitudes: Vec<f64> = (0..=SAMPLES)
                .map(|step| low + (high - low) * step as f64 / SAMPLES as f64)
                .collect();
            // The seams have to be sampled exactly as well: a sweep that lands
            // near them cannot prove the branch chose the same expression.
            altitudes.extend([floor, ceiling, ceiling + 1.0e-6, floor - 1.0e-6]);
            for altitude in altitudes {
                let got = model.density(altitude).map(f64::to_bits);
                let want = analytic_density_without_tail(profile, altitude).map(f64::to_bits);
                assert_eq!(
                    got,
                    want,
                    "{model:?}: the empty-tail density at {altitude} m must be bit-identical to \
                     the pre-tail analytic fit ({:?} vs {:?})",
                    model.density(altitude),
                    analytic_density_without_tail(profile, altitude)
                );
                compared += 1;
            }
            for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                assert_eq!(
                    model.density(bad),
                    None,
                    "{model:?} must keep rejecting the non-finite altitude {bad}"
                );
            }
        }
        println!(
            "[tails] empty tails: {compared} densities over the three planet rows bit-identical to \
             the pre-tail analytic fit"
        );
    }

    /// **A malformed table is rejected, not interpolated.**
    ///
    /// The shipped rows are checked by `const` assertions in `mps-formula` (the
    /// same `tail_is_well_formed` predicate this test calls), so a bad table
    /// cannot be compiled in there. A `PlanetAtmosphere` assembled by hand at run
    /// time cannot be const-checked, so the query refuses the whole row with
    /// `None` instead - the analytic region included, because a row whose table
    /// is garbage must not be half-served.
    #[test]
    fn malformed_tail_is_rejected_instead_of_interpolated() {
        const UNSORTED: [TailPoint; 2] = [
            TailPoint {
                altitude_m: 20_000.0,
                density_kg_m3: 1.0e-3,
            },
            TailPoint {
                altitude_m: 10_000.0,
                density_kg_m3: 1.0e-4,
            },
        ];
        const EQUAL_ALTITUDES: [TailPoint; 2] = [
            TailPoint {
                altitude_m: 10_000.0,
                density_kg_m3: 1.0e-3,
            },
            TailPoint {
                altitude_m: 10_000.0,
                density_kg_m3: 1.0e-4,
            },
        ];
        const NEGATIVE_DENSITY: [TailPoint; 2] = [
            TailPoint {
                altitude_m: 10_000.0,
                density_kg_m3: -1.0e-3,
            },
            TailPoint {
                altitude_m: 20_000.0,
                density_kg_m3: 1.0e-4,
            },
        ];
        const NAN_ALTITUDE: [TailPoint; 2] = [
            TailPoint {
                altitude_m: f64::NAN,
                density_kg_m3: 1.0e-3,
            },
            TailPoint {
                altitude_m: 20_000.0,
                density_kg_m3: 1.0e-4,
            },
        ];

        for (name, tail) in [
            ("unsorted", &UNSORTED[..]),
            ("equal altitudes", &EQUAL_ALTITUDES[..]),
            ("negative density", &NEGATIVE_DENSITY[..]),
            ("NaN altitude", &NAN_ALTITUDE[..]),
        ] {
            assert!(
                !tail_is_well_formed(tail, 10_000.0),
                "a {name} table must be rejected by the validator"
            );
            let row = PlanetAtmosphere {
                tail,
                ..SYNTHETIC_INTERPOLATION
            };
            for altitude in [1_000.0_f64, 15_000.0, 500_000.0] {
                assert_eq!(
                    row.density(altitude),
                    None,
                    "a {name} table must refuse the row at {altitude} m, not interpolate it"
                );
            }
        }

        // A hand-over above the first point would leave the first point dead.
        assert!(
            !tail_is_well_formed(&INTERPOLATION_TAIL, 10_000.0 + 1.0),
            "a hand-over above the first point must be rejected"
        );
        // A single point has no segment and no slope, so it is not a table.
        assert!(
            !tail_is_well_formed(&INTERPOLATION_TAIL[..1], 10_000.0),
            "a one-point tail must be rejected"
        );

        // The shipped tables pass the same predicate (as `const` assertions do).
        assert!(tail_is_well_formed(&INTERPOLATION_TAIL, 10_000.0));
        assert!(tail_is_well_formed(&CONTINUATION_TAIL, 10_000.0));
        for (name, tail, handover) in [
            (
                "Mars",
                MARS_ATMOSPHERE.tail,
                MARS_ATMOSPHERE.tail_handover_altitude_m,
            ),
            (
                "Titan",
                TITAN_ATMOSPHERE.tail,
                TITAN_ATMOSPHERE.tail_handover_altitude_m,
            ),
            (
                "Jupiter",
                JUPITER_ATMOSPHERE.tail,
                JUPITER_ATMOSPHERE.tail_handover_altitude_m,
            ),
            (
                "Earth",
                AtmosphereModel::Earth
                    .tabulated_tail()
                    .expect("Earth is table-backed"),
                86_000.0,
            ),
        ] {
            assert!(
                tail_is_well_formed(tail, handover),
                "the shipped {name} table must pass the format check"
            );
        }
        println!(
            "[tails] malformed tables (unsorted, equal altitudes, negative density, NaN altitude, \
             hand-over above the first point, one point) are refused; all four shipped tables pass \
             the same predicate"
        );
    }

    /// **`tail_is_present()` and `source()` tell the same story.**
    ///
    /// Earth is table-backed; the three engineering rows are not, and each says
    /// so in the string a host can read, naming the source that would fill it.
    /// The parity assertion is the guard: a tail added without a `source()`
    /// update (or the reverse) fails here.
    #[test]
    fn tail_presence_and_source_agree_about_the_tables() {
        assert!(
            AtmosphereModel::Earth.tail_is_present(),
            "Earth is backed by the US76 upper table"
        );
        assert_eq!(
            AtmosphereModel::Earth
                .tabulated_tail()
                .map(<[TailPoint]>::len),
            Some(12),
            "Earth's tail is the 12-point US76 upper table"
        );

        for model in [
            AtmosphereModel::Mars,
            AtmosphereModel::Titan,
            AtmosphereModel::Jupiter,
        ] {
            assert!(
                !model.tail_is_present(),
                "{model:?} has no transcribed table yet"
            );
            assert!(
                model.tabulated_tail().is_none(),
                "{model:?} must not hand out a table it does not have"
            );
            assert!(
                model.source().contains("not a published table"),
                "{model:?} is a fit and must keep saying so: {:?}",
                model.source()
            );
            assert!(
                model.source().contains("tabulated tail: none transcribed"),
                "{model:?} must state its empty tail: {:?}",
                model.source()
            );
        }

        // Each row names the acceptable source for its table.
        assert!(
            AtmosphereModel::Mars.source().contains("Mars-GRAM"),
            "Mars must name Mars-GRAM (or a Mars standard-atmosphere table): {:?}",
            AtmosphereModel::Mars.source()
        );
        assert!(
            AtmosphereModel::Titan.source().contains("HASI"),
            "Titan must name the HASI entry profile: {:?}",
            AtmosphereModel::Titan.source()
        );
        assert!(
            AtmosphereModel::Jupiter
                .source()
                .contains("1-bar-referenced"),
            "Jupiter must name a 1-bar-referenced profile: {:?}",
            AtmosphereModel::Jupiter.source()
        );

        // The Titan warning is not softened by the format existing.
        assert!(
            AtmosphereModel::Titan
                .source()
                .contains("orders of magnitude"),
            "Titan must keep the >200 km warning: {:?}",
            AtmosphereModel::Titan.source()
        );
        assert!(
            !AtmosphereModel::Titan.tail_is_present(),
            "the warning and the missing table are the same fact"
        );

        // Parity: presence and the string cannot drift apart.
        for model in AtmosphereModel::ALL {
            assert_eq!(
                model.source().contains("tabulated tail: none transcribed"),
                !model.tail_is_present(),
                "{model:?}: the source string and the tail state disagree"
            );
        }
        println!(
            "[tails] presence/source: Earth = US76 table (12 points), Mars/Titan/Jupiter = empty \
             tails, each naming Mars-GRAM / HASI / 1-bar-referenced GRC respectively"
        );
    }
}

/// Independent cross-check of the Mars model against the **NASA Glenn Mars
/// Atmosphere Model** (`www.grc.nasa.gov`, Beginner's Guide, "Mars Atmosphere
/// Model"), scraped from the published page on 2026-12-09.
///
/// That page states its provenance and its curve fits verbatim, and they are
/// transcribed here unchanged:
///
/// * the model was "developed from measurements of the Martian atmosphere made by
///   the Mars Global Surveyor in April 1996";
/// * below 7000 m: `T[degC] = -31 - 0.000998 * h`, `p[kPa] = 0.699 * exp(-0.00009 * h)`;
/// * at and above 7000 m: `T[degC] = -23.4 - 0.00222 * h`, same pressure law;
/// * in both zones `rho = p / (0.1921 * (T + 273.1))`, with `p` in kPa.
///
/// This is used as a **cross-check, not as data**: the crate's `MARS_ATMOSPHERE`
/// row stays the fit it is, and this test only asserts that the two independent
/// published descriptions of the same planet do not disagree by more than the
/// scatter the sources themselves carry. It would catch a gross error (a wrong
/// gas constant, a swapped altitude unit, a missing factor of 1000) that the
/// self-consistency tests cannot, because those compare the row with itself.
///
/// The band is 6 %: the two disagree by 3.5 % at the surface purely because GRC
/// anchors its pressure at 0.699 kPa while the fact sheet anchors the density near
/// 0.016 kg/m^3, and the agreement tightens to well under 1 % by 7 km.
#[test]
fn the_mars_model_agrees_with_the_published_nasa_grc_curve_fit() {
    use mps_formula::spaceflight::AtmosphereModel;

    /// `rho` in kg/m^3 from the GRC two-zone fit, altitude in metres.
    fn grc_mars_density(altitude_m: f64) -> f64 {
        let t_celsius = if altitude_m < 7_000.0 {
            -31.0 - 0.000998 * altitude_m
        } else {
            -23.4 - 0.00222 * altitude_m
        };
        let p_kpa = 0.699 * (-0.000_09 * altitude_m).exp();
        p_kpa / (0.1921 * (t_celsius + 273.1))
    }

    let mut worst = 0.0_f64;
    let mut worst_at = 0.0_f64;
    for step in 0..=28 {
        let altitude_m = step as f64 * 250.0;
        let ours = AtmosphereModel::Mars
            .density(altitude_m)
            .expect("the Mars model covers the lower atmosphere");
        let theirs = grc_mars_density(altitude_m);
        let deviation = (ours - theirs).abs() / theirs;
        if deviation > worst {
            worst = deviation;
            worst_at = altitude_m;
        }
    }
    assert!(
        worst < 0.06,
        "the Mars model and the NASA GRC curve fit disagree by {:.2} % at {:.0} m; \
         two published descriptions of one planet should not diverge that far, so \
         one of the two is mis-transcribed",
        worst * 100.0,
        worst_at
    );

    // The fit's own pressure law is a sanity anchor: 0.699 kPa at the surface is
    // the GRC page's number, and the crate's datum is a different published value,
    // so they must be close but need not be equal.
    let ours_at_surface = AtmosphereModel::Mars
        .density(0.0)
        .expect("inside the model");
    assert!(
        (ours_at_surface - grc_mars_density(0.0)).abs() / grc_mars_density(0.0) < 0.05,
        "the two surface densities should be within the scatter of their sources"
    );
}

/// Lambert's universal-variable solver. It lives in `mps-formula` and has no C
/// entry, so these tests call it directly. `spaceflight` is mirrored once,
/// under `rapier/`, which is why they are here rather than in `formula/`.
#[cfg(test)]
mod lambert {
    use mps_formula::ffi::Vec3;
    use mps_formula::spaceflight::lambert_universal_variable;

    fn v3(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3 { x, y, z }
    }

    fn quarter() -> (Vec3, Vec3, f64, f64) {
        (
            v3(1.0, 0.0, 0.0),
            v3(0.0, 1.0, 0.0),
            std::f64::consts::FRAC_PI_2,
            1.0,
        )
    }

    fn assert_near(got: Vec3, x: f64, y: f64, z: f64) {
        let tol = 1.0e-5;
        assert!(
            (got.x - x).abs() < tol && (got.y - y).abs() < tol && (got.z - z).abs() < tol,
            "got ({}, {}, {}), expected ({x}, {y}, {z})",
            got.x,
            got.y,
            got.z
        );
    }

    #[test]
    fn quarter_circle_prograde_matches_circular_velocity() {
        let (r1, r2, delta_t, mu) = quarter();
        let solved = lambert_universal_variable(r1, r2, delta_t, mu, true);
        // The previous update returned Some after 50 steps even when it had
        // not matched the flight time. This transfer must actually converge.
        assert!(
            solved.is_some(),
            "quarter-circle transfer must converge to Some"
        );
        let (v1, v2) = solved.unwrap();
        assert_near(v1, 0.0, 1.0, 0.0);
        assert_near(v2, -1.0, 0.0, 0.0);
    }

    #[test]
    fn long_arc_retrograde_departs_opposite_the_short_way() {
        let (r1, r2, delta_t, mu) = quarter();
        let (v_short, _) =
            lambert_universal_variable(r1, r2, delta_t, mu, true).expect("short way");
        let long_dt = 3.0 * std::f64::consts::FRAC_PI_2;
        let (v_long, _) = lambert_universal_variable(r1, r2, long_dt, mu, false)
            .expect("long-arc transfer must converge");
        assert!(
            v_long.y < 0.0,
            "long-arc departure should point toward -y, got {}",
            v_long.y
        );
        let dot = v_short.x * v_long.x + v_short.y * v_long.y + v_short.z * v_long.z;
        assert!(
            dot < 0.0,
            "short and long departure velocities, dot = {dot}"
        );
    }

    #[test]
    fn invalid_inputs_return_none() {
        let (r1, r2, delta_t, mu) = quarter();
        assert!(lambert_universal_variable(r1, r2, f64::NAN, mu, true).is_none());
        assert!(lambert_universal_variable(r1, r2, delta_t, -1.0, true).is_none());
        assert!(lambert_universal_variable(v3(0.0, 0.0, 0.0), r2, delta_t, mu, true).is_none());
    }

    #[test]
    fn converged_velocity_components_are_finite() {
        let (r1, r2, delta_t, mu) = quarter();
        let (v1, v2) = lambert_universal_variable(r1, r2, delta_t, mu, true)
            .expect("quarter-circle transfer must converge");
        for component in [v1.x, v1.y, v1.z, v2.x, v2.y, v2.z] {
            assert!(
                component.is_finite(),
                "non-finite velocity component {component}"
            );
        }
    }
}
