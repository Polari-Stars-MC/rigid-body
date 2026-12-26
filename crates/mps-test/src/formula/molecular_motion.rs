#[cfg(test)]
mod tests {
    use mps_formula::molecular_motion::*;

    #[test]
    fn diffusion_scales_follow_stokes_einstein_and_msd() {
        let diffusion =
            stokes_einstein_diffusion(300.0, 1.0e-3, 1.0e-9).expect("valid water and molecule");
        assert!((diffusion - 2.197371130248822e-10).abs() < 1.0e-22);
        let rotational =
            rotational_diffusion(300.0, 1.0e-3, 1.0e-9).expect("valid water and molecule");
        assert!((rotational - 164802834.76866162).abs() < 1.0e-2);
        let msd = mean_squared_displacement(diffusion, 1.0, 3).expect("valid time");
        assert!((msd - 1.3184226781492932e-9).abs() < 1.0e-21);
    }

    #[test]
    fn enzyme_and_activated_rates_have_the_expected_limits() {
        let michaelis = michaelis_menten_rate(1.0e-6, 1.0e-4, 1.0e-4).expect("valid substrate");
        assert!((michaelis - 5.0e-7).abs() < 1.0e-15);
        let arrhenius = arrhenius_rate(1.0e13, 50.0e3, 300.0).expect("valid barrier");
        assert!((arrhenius - 19696.844050928685).abs() < 1.0e-6);
        let eyring = eyring_rate(300.0, 50.0e3).expect("valid barrier");
        assert!((eyring - 12312.46912262345).abs() < 1.0e-6);
        assert!(arrhenius_rate(1.0e13, 50.0e3, 0.0).is_none());
    }

    #[test]
    fn motor_force_velocity_and_run_length_are_linear() {
        let velocity = motor_force_velocity(1.0e-6, 7.0e-12, 3.0e-12).expect("valid load");
        assert!((velocity - 5.714285714285714e-7).abs() < 1.0e-16);
        assert_eq!(motor_force_velocity(1.0e-6, 7.0e-12, 7.0e-12).unwrap(), 0.0);
        let run = motor_run_length(velocity, 1.0).expect("valid time");
        assert!((run - 5.714285714285714e-7).abs() < 1.0e-16);
    }

    #[test]
    fn wormlike_chain_and_rouse_scales_are_finite() {
        let force = wormlike_chain_force(0.5e-6, 1.0e-6, 50.0e-9, 300.0).expect("valid extension");
        assert!((force - 1.03548675e-13).abs() < 1.0e-17);
        assert!(wormlike_chain_force(1.0e-6, 1.0e-6, 50.0e-9, 300.0).is_none());

        let tau =
            rouse_relaxation_time(300.0, 1.0e-3, 1.0e-9, 100, 1.0e-9).expect("valid Rouse chain");
        assert!((tau - 1.5370060803954791e-6).abs() < 1.0e-15);
        let diffusion = rouse_diffusion(300.0, 1.0e-3, 1.0e-9, 100).expect("valid Rouse chain");
        assert!((diffusion - 2.1973711302488223e-12).abs() < 1.0e-24);
    }
}
