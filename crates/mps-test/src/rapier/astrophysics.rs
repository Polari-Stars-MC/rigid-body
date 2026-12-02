#[cfg(test)]
mod tests {
    use mps_core::rapier::astrophysics::*;
    use mps_core::rapier::celestial_data::CelestialBody;
    use mps_core::rapier::ffi::*;
    use mps_core::rapier::gravitational_models::spherical_harmonics_acceleration;

    fn params() -> NBodySolverParams {
        NBodySolverParams {
            gravitational_constant: 1.0,
            softening: 0.0,
            opening_angle: 0.5,
            multipole_order: 0,
        }
    }

    #[test]
    fn nbody_checked_buffers_reject_misalignment_without_writing() {
        use mps_formula::astrophysics::*;
        use mps_formula::error::{ERR_INVALID_ARGUMENT, error_code};
        for solver in [
            astro_nbody_direct_accelerations,
            astro_nbody_barnes_hut_accelerations,
        ] {
            let storage = [0_u64; 16];
            let particles = unsafe { storage.as_ptr().cast::<u8>().add(1) }.cast::<NBodyParticle>();
            let mut out = [Vec3 {
                x: 12.0,
                y: 13.0,
                z: 14.0,
            }];
            assert_eq!(
                solver(
                    particles,
                    1,
                    params(),
                    out.as_mut_ptr(),
                    1,
                    std::ptr::null_mut()
                ),
                Bool::FALSE
            );
            assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
            assert_eq!((out[0].x, out[0].y, out[0].z), (12.0, 13.0, 14.0));
        }
    }

    #[test]
    fn nbody_bare_rejects_short_output_before_reading_input() {
        use mps_formula::error::{ERR_CAPACITY, error_code};
        let mut out = [Vec3 {
            x: 12.0,
            y: 13.0,
            z: 14.0,
        }];
        unsafe {
            mps_formula::astrophysics::astro_nbody_direct_accelerations_bare(
                std::ptr::null(),
                2,
                1.0,
                out.as_mut_ptr(),
                1,
            );
        }
        assert_eq!(error_code(), ERR_CAPACITY);
        assert_eq!((out[0].x, out[0].y, out[0].z), (12.0, 13.0, 14.0));
    }

    #[test]
    fn barnes_hut_preserves_three_dimensional_separation() {
        use mps_formula::astrophysics::astro_nbody_barnes_hut_accelerations;
        let particles = [
            NBodyParticle {
                position: Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                velocity: Vec3::default(),
                mass: 1.0,
            },
            NBodyParticle {
                position: Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 10.0,
                },
                velocity: Vec3::default(),
                mass: 2.0,
            },
        ];
        let mut out = [Vec3::default(); 2];
        assert_eq!(
            astro_nbody_barnes_hut_accelerations(
                particles.as_ptr(),
                particles.len() as u32,
                params(),
                out.as_mut_ptr(),
                out.len() as u32,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        assert!(out[0].z > 0.0, "lower particle must accelerate toward +z");
        assert!(out[1].z < 0.0, "upper particle must accelerate toward -z");
    }

    #[test]
    fn spherical_harmonics_keeps_monopole_with_zero_coefficients() {
        let body = CelestialBody {
            name: "harmonic test",
            gm: 8.0,
            equatorial_radius: 1.0,
            flattening: 0.0,
            rotation_rate: 0.0,
            j2: 0.0,
            j3: 0.0,
            j4: 0.0,
            j5: 0.0,
            j6: 0.0,
            max_degree: 2,
            c_coeffs: &[0.0],
            s_coeffs: &[0.0],
            ref_radius: 1.0,
            surface_density: 0.0,
            scale_height: 0.0,
            solar_pressure_constant: 0.0,
        };
        let acceleration = spherical_harmonics_acceleration(
            Vec3 {
                x: 4.0,
                y: 0.0,
                z: 0.0,
            },
            &body,
            2,
        );
        assert!((acceleration.x + 0.5).abs() < 1.0e-12);
        assert!(acceleration.y.abs() < 1.0e-12);
        assert!(acceleration.z.abs() < 1.0e-12);
    }

    #[test]
    fn direct_nbody_accelerates_toward_mass() {
        let particles = [
            NBodyParticle {
                position: Vec3::default(),
                velocity: Vec3::default(),
                mass: 1.0,
            },
            NBodyParticle {
                position: Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                velocity: Vec3::default(),
                mass: 2.0,
            },
        ];
        let mut out = [Vec3::default(); 2];
        let mut report = NBodyForceReport::default();
        assert_eq!(
            astro_nbody_direct_accelerations(
                particles.as_ptr(),
                particles.len() as u32,
                params(),
                out.as_mut_ptr(),
                out.len() as u32,
                &mut report,
            ),
            Bool::TRUE
        );
        assert!(out[0].x > 0.0);
        assert!(out[1].x < 0.0);
        assert!(report.potential_energy < 0.0);
    }

    #[test]
    fn roche_and_resonance_reports_work() {
        let mut roche = RocheLimitReport::default();
        assert_eq!(
            astro_roche_limit(1.0, 5.0, 1.0, 2.0, &mut roche),
            Bool::TRUE
        );
        assert!(roche.fluid_roche_limit > roche.rigid_roche_limit);
        assert_eq!(roche.inside_fluid_limit, Bool::TRUE);

        let mut resonance = OrbitalResonanceReport::default();
        assert_eq!(
            astro_orbital_resonance_detect(1.0, 2.01, 8, 0.01, &mut resonance),
            Bool::TRUE
        );
        assert_eq!(resonance.ratio_numerator, 2);
        assert_eq!(resonance.ratio_denominator, 1);
        assert_eq!(resonance.resonant, Bool::TRUE);
    }

    #[test]
    fn relativistic_correction_is_finite() {
        let mut report = RelativisticOrbitReport::default();
        assert_eq!(
            astro_relativistic_orbit_correction(
                Vec3 {
                    x: 1.0e7,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 0.0,
                    y: 1.0e4,
                    z: 0.0,
                },
                1.0e30,
                6.67430e-11,
                &mut report,
            ),
            Bool::TRUE
        );
        assert!(report.schwarzschild_radius > 0.0);
        assert!(report.correction_acceleration.x.is_finite());
    }
}
