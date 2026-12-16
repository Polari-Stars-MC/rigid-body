#[cfg(test)]
mod tests {
    use mps_formula::control_theory::*;
    use mps_formula::ffi::*;

    #[test]
    fn pid_step_updates_integral_and_output() {
        let mut state = PidState::default();
        let mut report = PidReport::default();
        assert_eq!(
            control_pid_step(
                1.0,
                0.25,
                0.1,
                PidGains {
                    kp: 2.0,
                    ki: 0.5,
                    kd: 0.1,
                    output_min: -10.0,
                    output_max: 10.0,
                    integral_min: -1.0,
                    integral_max: 1.0,
                },
                &mut state,
                &mut report,
            ),
            Bool::TRUE
        );
        assert!(report.output > 0.0);
        assert!(state.integral > 0.0);
    }

    #[test]
    fn state_space_step_works() {
        let a = [1.0, 0.1, 0.0, 1.0];
        let b = [0.0, 0.1];
        let c = [1.0, 0.0];
        let d = [0.0];
        let x = [0.0, 1.0];
        let u = [2.0];
        let mut next = [0.0; 2];
        let mut y = [0.0; 1];
        let mut report = StateSpaceReport::default();
        assert_eq!(
            control_state_space_step(
                a.as_ptr(),
                b.as_ptr(),
                c.as_ptr(),
                d.as_ptr(),
                x.as_ptr(),
                u.as_ptr(),
                2,
                1,
                1,
                next.as_mut_ptr(),
                y.as_mut_ptr(),
                2,
                1,
                &mut report,
            ),
            Bool::TRUE
        );
        assert_eq!(next[0], 0.1);
        assert_eq!(next[1], 1.2);
        assert_eq!(y[0], 0.0);
    }

    #[test]
    fn mpc_reduces_cost_for_integrator() {
        let a = [1.0];
        let b = [1.0];
        let q = [1.0];
        let r = [0.1];
        let x0 = [2.0];
        let target = [0.0];
        let mut control = [0.0];
        let mut report = MpcReport::default();
        assert_eq!(
            control_mpc_solve_box_qp(
                a.as_ptr(),
                b.as_ptr(),
                q.as_ptr(),
                r.as_ptr(),
                x0.as_ptr(),
                target.as_ptr(),
                MpcConfig {
                    state_count: 1,
                    input_count: 1,
                    horizon: 4,
                    dt: 1.0,
                    control_min: -1.0,
                    control_max: 1.0,
                    gradient_iterations: 30,
                    step_size: 0.05,
                },
                control.as_mut_ptr(),
                1,
                &mut report,
            ),
            Bool::TRUE
        );
        assert!(control[0] < 0.0);
        assert!(report.final_cost < report.initial_cost);
    }

    #[test]
    fn frequency_response_solves_coupled_state_space_system() {
        let a = [0.0, 1.0, -1.0, 0.0];
        let b = [0.0, 1.0];
        let c = [1.0, 0.0];

        let magnitude = transfer_function_magnitude(&a, &b, &c, 0.0, 0.0, 2).unwrap();
        let (re, im) = nyquist_point(&a, &b, &c, 0.0, 0.0, 2).unwrap();
        let gain_db = bode_gain_db(&a, &b, &c, 0.0, 0.0, 2).unwrap();

        assert!((magnitude - 1.0).abs() < 1.0e-12);
        assert!((re - 1.0).abs() < 1.0e-12);
        assert!(im.abs() < 1.0e-12);
        assert!(gain_db.abs() < 1.0e-12);
    }

    #[test]
    fn frequency_response_matches_diagonal_system() {
        let a = [-1.0, 0.0, 0.0, -2.0];
        let b = [1.0, 1.0];
        let c = [2.0, 3.0];
        let d = 0.5;
        let omega = 0.5;
        let expected_re: f64 = d + 2.0 / 1.25 + 6.0 / 4.25;
        let expected_im = -1.0 / 1.25 - 1.5 / 4.25;
        let expected_magnitude = expected_re.hypot(expected_im);

        let magnitude = transfer_function_magnitude(&a, &b, &c, d, omega, 2).unwrap();
        let (re, im) = nyquist_point(&a, &b, &c, d, omega, 2).unwrap();
        let gain_db = bode_gain_db(&a, &b, &c, d, omega, 2).unwrap();

        assert!((magnitude - expected_magnitude).abs() < 1.0e-12);
        assert!((re - expected_re).abs() < 1.0e-12);
        assert!((im - expected_im).abs() < 1.0e-12);
        assert!((gain_db - 20.0 * expected_magnitude.log10()).abs() < 1.0e-12);
    }

    #[test]
    fn frequency_response_preserves_subnormal_pivot_division() {
        let u = f64::from_bits(1);

        // Common scaling preserves u / (2u + iu) = 1 / (2 + i).
        let point = nyquist_point(&[-2.0 * u], &[u], &[1.0], 0.0, u, 1);

        assert_eq!(point, Some((0.4, -0.2)));
    }

    #[test]
    fn frequency_response_rejects_singular_resolvent() {
        let a = [1.0, 2.0, 2.0, 4.0];
        let b = [1.0, 0.0];
        let c = [1.0, 0.0];

        assert_eq!(transfer_function_magnitude(&a, &b, &c, 0.0, 0.0, 2), None);
        assert_eq!(nyquist_point(&a, &b, &c, 0.0, 0.0, 2), None);
        assert_eq!(bode_gain_db(&a, &b, &c, 0.0, 0.0, 2), None);
    }

    #[test]
    fn frequency_response_rejects_non_finite_inputs() {
        let rejects = |a: &[f64], b: &[f64], c: &[f64], d: f64, omega: f64| {
            assert_eq!(transfer_function_magnitude(a, b, c, d, omega, 1), None);
            assert_eq!(nyquist_point(a, b, c, d, omega, 1), None);
            assert_eq!(bode_gain_db(a, b, c, d, omega, 1), None);
        };

        rejects(&[f64::NAN], &[1.0], &[1.0], 0.0, 1.0);
        rejects(&[-1.0], &[f64::INFINITY], &[1.0], 0.0, 1.0);
        rejects(&[-1.0], &[1.0], &[f64::NEG_INFINITY], 0.0, 1.0);
        rejects(&[-1.0], &[1.0], &[1.0], f64::NAN, 1.0);
        rejects(&[-1.0], &[1.0], &[1.0], 0.0, f64::INFINITY);
    }
}
