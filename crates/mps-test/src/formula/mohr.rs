#[cfg(test)]
mod tests {
    use mps_formula::mohr::*;
    use std::f64::consts::{FRAC_PI_4, PI};

    #[test]
    fn mohr_circle_gives_principal_stresses_and_shear() {
        let center = mohr_circle_center(100.0, 50.0).expect("valid stress");
        assert!((center - 75.0).abs() < 1.0e-12);
        let radius = mohr_circle_radius(100.0, 50.0, 25.0).expect("valid stress");
        assert!((radius - 35.35533905932738).abs() < 1.0e-12);
        let (major, minor) = mohr_principal_stresses(100.0, 50.0, 25.0).expect("valid stress");
        assert!((major - 110.35533905932738).abs() < 1.0e-12);
        assert!((minor - 39.64466094067262).abs() < 1.0e-12);
        let shear = mohr_max_in_plane_shear(100.0, 50.0, 25.0).expect("valid stress");
        assert!((shear - radius).abs() < 1.0e-12);
    }

    #[test]
    fn stress_transformation_recovers_the_original_axes_and_principal_angle() {
        let original = mohr_stress_state(100.0, 50.0, 25.0, 0.0).expect("valid stress");
        assert!((original.0 - 100.0).abs() < 1.0e-12);
        assert!((original.1 - 25.0).abs() < 1.0e-12);
        let rotated = mohr_stress_state(100.0, 50.0, 25.0, FRAC_PI_4).expect("valid stress");
        assert!((rotated.0 - 100.0).abs() < 1.0e-12);
        assert!((rotated.1 + 25.0).abs() < 1.0e-12);
        let angle = mohr_principal_angle(100.0, 50.0, 25.0).expect("valid stress");
        assert!((angle - PI / 8.0).abs() < 1.0e-12);
    }

    #[test]
    fn mohr_coulomb_strength_and_principal_relation_match() {
        let phi = PI / 6.0;
        let strength = mohr_coulomb_shear_strength(10.0, phi, 50.0).expect("valid envelope");
        assert!((strength - 38.86751345948129).abs() < 1.0e-12);
        let unconfined =
            mohr_coulomb_unconfined_compressive_strength(10.0, phi).expect("valid envelope");
        assert!((unconfined - 34.64101615137755).abs() < 1.0e-12);
        let major = mohr_coulomb_major_principal(0.0, 10.0, phi).expect("valid envelope");
        assert!((major - unconfined).abs() < 1.0e-12);
    }

    #[test]
    fn area_moment_theorems_integrate_moment_diagrams() {
        let moments = [1.0, 0.5, 0.0];
        let slope = mohr_slope_change(&moments, 0.5, 1.0).expect("valid diagram");
        assert!((slope - 0.5).abs() < 1.0e-12);
        let deviation = mohr_tangential_deviation(&moments, 0.5, 1.0).expect("valid diagram");
        assert!((deviation - 0.375).abs() < 1.0e-12);
        assert!(mohr_slope_change(&[1.0], 0.5, 1.0).is_none());
        assert!(mohr_tangential_deviation(&[1.0, 0.0], 0.0, 1.0).is_none());
    }
}
