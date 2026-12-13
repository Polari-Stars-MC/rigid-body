#[cfg(test)]
mod tests {
    use mps_formula::astrophysics::*;
    use mps_formula::celestial_data::CelestialBody;
    use mps_formula::ffi::*;
    use mps_formula::gravitational_models::spherical_harmonics_acceleration;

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
    fn nbody_bare_rejects_non_finite_gravitational_constant() {
        use mps_formula::astrophysics::astro_nbody_direct_accelerations_bare;
        use mps_formula::error::{ERR_INVALID_ARGUMENT, error_code};
        let particles = [
            NBodyParticle {
                position: Vec3::default(),
                velocity: Vec3::default(),
                mass: 1.0,
            },
            NBodyParticle {
                position: Vec3 {
                    x: 4.0,
                    y: 0.0,
                    z: 0.0,
                },
                velocity: Vec3::default(),
                mass: 1.0,
            },
        ];
        for gravitational_constant in [f64::NAN, f64::INFINITY, 0.0, -1.0] {
            let mut out = [Vec3 {
                x: 7.0,
                y: 8.0,
                z: 9.0,
            }; 2];
            unsafe {
                astro_nbody_direct_accelerations_bare(
                    particles.as_ptr(),
                    particles.len() as u32,
                    gravitational_constant,
                    out.as_mut_ptr(),
                    out.len() as u32,
                );
            }
            assert_eq!(
                error_code(),
                ERR_INVALID_ARGUMENT,
                "gravitational constant {gravitational_constant} must be rejected"
            );
            for lane in out {
                assert_eq!((lane.x, lane.y, lane.z), (7.0, 8.0, 9.0));
            }
        }
    }

    #[test]
    fn nbody_bare_rejects_invalid_particle() {
        use mps_formula::astrophysics::astro_nbody_direct_accelerations_bare;
        use mps_formula::error::{ERR_INVALID_ARGUMENT, error_code};
        let valid = NBodyParticle {
            position: Vec3 {
                x: 6.0,
                y: 0.0,
                z: 0.0,
            },
            velocity: Vec3::default(),
            mass: 1.0,
        };
        let mut broken = valid;
        broken.position.x = f64::NAN;
        let cases = [
            broken,
            NBodyParticle {
                velocity: Vec3 {
                    x: 0.0,
                    y: f64::INFINITY,
                    z: 0.0,
                },
                ..valid
            },
            NBodyParticle {
                mass: -1.0,
                ..valid
            },
            NBodyParticle {
                mass: f64::NAN,
                ..valid
            },
        ];
        for particle in cases {
            let particles = [valid, particle];
            let mut out = [Vec3 {
                x: 7.0,
                y: 8.0,
                z: 9.0,
            }; 2];
            unsafe {
                astro_nbody_direct_accelerations_bare(
                    particles.as_ptr(),
                    particles.len() as u32,
                    1.0,
                    out.as_mut_ptr(),
                    out.len() as u32,
                );
            }
            assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
            for lane in out {
                assert_eq!((lane.x, lane.y, lane.z), (7.0, 8.0, 9.0));
            }
        }
    }

    #[test]
    fn nbody_bare_rejects_coincident_particles() {
        use mps_formula::astrophysics::astro_nbody_direct_accelerations_bare;
        use mps_formula::error::{ERR_INVALID_ARGUMENT, error_code};
        // Exactly coincident massive bodies: a = G·m/r³ has no value, so the
        // old silent inf/NaN must become an explicit rejection.
        let particles = [
            NBodyParticle {
                position: Vec3::default(),
                velocity: Vec3::default(),
                mass: 1.0,
            },
            NBodyParticle {
                position: Vec3::default(),
                velocity: Vec3::default(),
                mass: 2.0,
            },
        ];
        let mut out = [Vec3 {
            x: 7.0,
            y: 8.0,
            z: 9.0,
        }; 2];
        unsafe {
            astro_nbody_direct_accelerations_bare(
                particles.as_ptr(),
                particles.len() as u32,
                1.0,
                out.as_mut_ptr(),
                out.len() as u32,
            );
        }
        assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
        for lane in out {
            assert_eq!((lane.x, lane.y, lane.z), (7.0, 8.0, 9.0));
        }
    }

    #[test]
    fn nbody_bare_rejects_separation_within_one_ulp() {
        use mps_formula::astrophysics::astro_nbody_direct_accelerations_bare;
        use mps_formula::error::{ERR_INVALID_ARGUMENT, error_code};
        // r² = (1e-200)² underflows to zero, so r³ is zero even though the
        // positions differ; the pair must be rejected, not turned into inf.
        let particles = [
            NBodyParticle {
                position: Vec3::default(),
                velocity: Vec3::default(),
                mass: 1.0,
            },
            NBodyParticle {
                position: Vec3 {
                    x: 1.0e-200,
                    y: 0.0,
                    z: 0.0,
                },
                velocity: Vec3::default(),
                mass: 1.0,
            },
        ];
        let mut out = [Vec3 {
            x: 7.0,
            y: 8.0,
            z: 9.0,
        }; 2];
        unsafe {
            astro_nbody_direct_accelerations_bare(
                particles.as_ptr(),
                particles.len() as u32,
                1.0,
                out.as_mut_ptr(),
                out.len() as u32,
            );
        }
        assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
        for lane in out {
            assert_eq!((lane.x, lane.y, lane.z), (7.0, 8.0, 9.0));
        }
    }

    #[test]
    fn nbody_bare_skips_massless_sources_at_coincident_positions() {
        use mps_formula::astrophysics::astro_nbody_direct_accelerations_bare;
        use mps_formula::error::{ERR_OK, error_code};
        // Two coincident massless bodies plus one massive body: the massless
        // pair is a legal overlap (zero force), and the massive body feels
        // nothing back from it.
        let particles = [
            NBodyParticle {
                position: Vec3::default(),
                velocity: Vec3::default(),
                mass: 0.0,
            },
            NBodyParticle {
                position: Vec3::default(),
                velocity: Vec3::default(),
                mass: 0.0,
            },
            NBodyParticle {
                position: Vec3 {
                    x: 10.0,
                    y: 0.0,
                    z: 0.0,
                },
                velocity: Vec3::default(),
                mass: 5.0,
            },
        ];
        let mut out = [Vec3::default(); 3];
        unsafe {
            astro_nbody_direct_accelerations_bare(
                particles.as_ptr(),
                particles.len() as u32,
                1.0,
                out.as_mut_ptr(),
                out.len() as u32,
            );
        }
        assert_eq!(error_code(), ERR_OK);
        assert!((out[0].x - 0.05).abs() < 1.0e-15);
        assert_eq!(out[0].y, 0.0);
        assert_eq!(out[0].z, 0.0);
        assert_eq!(out[0].x.to_bits(), out[1].x.to_bits());
        assert_eq!((out[2].x, out[2].y, out[2].z), (0.0, 0.0, 0.0));
    }

    #[test]
    fn nbody_bare_matches_direct_path_bit_for_bit() {
        use mps_formula::astrophysics::astro_nbody_direct_accelerations_bare;
        use mps_formula::error::{ERR_OK, error_code};
        let particles = [
            NBodyParticle {
                position: Vec3::default(),
                velocity: Vec3::default(),
                mass: 1.0,
            },
            NBodyParticle {
                position: Vec3 {
                    x: 3.0,
                    y: 0.0,
                    z: 0.0,
                },
                velocity: Vec3::default(),
                mass: 2.0,
            },
            NBodyParticle {
                position: Vec3 {
                    x: 0.0,
                    y: 5.0,
                    z: 0.0,
                },
                velocity: Vec3::default(),
                mass: 0.5,
            },
            NBodyParticle {
                position: Vec3 {
                    x: -4.0,
                    y: -6.0,
                    z: 2.0,
                },
                velocity: Vec3::default(),
                mass: 3.0,
            },
        ];
        let mut bare_out = [Vec3::default(); 4];
        unsafe {
            astro_nbody_direct_accelerations_bare(
                particles.as_ptr(),
                particles.len() as u32,
                1.0,
                bare_out.as_mut_ptr(),
                bare_out.len() as u32,
            );
        }
        assert_eq!(error_code(), ERR_OK);
        let mut direct_out = [Vec3::default(); 4];
        assert_eq!(
            astro_nbody_direct_accelerations(
                particles.as_ptr(),
                particles.len() as u32,
                params(),
                direct_out.as_mut_ptr(),
                direct_out.len() as u32,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        // Validation added on top of the same ascending-j summation must not
        // move a single bit on legal input.
        for index in 0..particles.len() {
            assert_eq!(bare_out[index].x.to_bits(), direct_out[index].x.to_bits());
            assert_eq!(bare_out[index].y.to_bits(), direct_out[index].y.to_bits());
            assert_eq!(bare_out[index].z.to_bits(), direct_out[index].z.to_bits());
        }
    }

    #[test]
    fn nbody_bare_rejects_count_above_maximum() {
        use mps_formula::astrophysics::astro_nbody_direct_accelerations_bare;
        use mps_formula::error::{ERR_CAPACITY, error_code};
        // 100_001 > MAX_NBODY_PARTICLES (100_000, the cap every sibling entry
        // enforces). The one-element input buffer is never read.
        let one = NBodyParticle {
            position: Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            velocity: Vec3::default(),
            mass: 1.0,
        };
        let mut out = [Vec3 {
            x: 7.0,
            y: 8.0,
            z: 9.0,
        }];
        unsafe {
            astro_nbody_direct_accelerations_bare(
                &one as *const NBodyParticle,
                100_001,
                1.0,
                out.as_mut_ptr(),
                100_001,
            );
        }
        assert_eq!(error_code(), ERR_CAPACITY);
        assert_eq!((out[0].x, out[0].y, out[0].z), (7.0, 8.0, 9.0));
    }

    #[test]
    fn nbody_direct_momentum_transfer_balances() {
        let particles = [
            NBodyParticle {
                position: Vec3::default(),
                velocity: Vec3::default(),
                mass: 2.0,
            },
            NBodyParticle {
                position: Vec3 {
                    x: 5.0,
                    y: 0.0,
                    z: 0.0,
                },
                velocity: Vec3::default(),
                mass: 3.0,
            },
            NBodyParticle {
                position: Vec3 {
                    x: 0.0,
                    y: 7.0,
                    z: 0.0,
                },
                velocity: Vec3::default(),
                mass: 1.0,
            },
            NBodyParticle {
                position: Vec3 {
                    x: 2.0,
                    y: 3.0,
                    z: 9.0,
                },
                velocity: Vec3::default(),
                mass: 4.0,
            },
        ];
        let mut out = [Vec3::default(); 4];
        assert_eq!(
            astro_nbody_direct_accelerations(
                particles.as_ptr(),
                particles.len() as u32,
                params(),
                out.as_mut_ptr(),
                out.len() as u32,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        // Newton's third law: the pairwise terms are equal and opposite, so
        // Σ mᵢ·aᵢ vanishes (up to independent rounding of the G·m products).
        let mut sum = Vec3::default();
        let mut weight = 0.0;
        for (index, acceleration) in out.iter().enumerate() {
            let mass = particles[index].mass;
            sum.x += mass * acceleration.x;
            sum.y += mass * acceleration.y;
            sum.z += mass * acceleration.z;
            weight += mass
                * (acceleration.x * acceleration.x
                    + acceleration.y * acceleration.y
                    + acceleration.z * acceleration.z)
                    .sqrt();
        }
        let residual = (sum.x * sum.x + sum.y * sum.y + sum.z * sum.z).sqrt();
        assert!(
            residual <= 1.0e-12 * weight,
            "momentum leak {residual} against weight {weight}"
        );
    }

    #[test]
    fn nbody_barnes_hut_matches_direct_on_small_system() {
        let particles = [
            NBodyParticle {
                position: Vec3::default(),
                velocity: Vec3::default(),
                mass: 1.0,
            },
            NBodyParticle {
                position: Vec3 {
                    x: 13.0,
                    y: -7.0,
                    z: 4.0,
                },
                velocity: Vec3::default(),
                mass: 2.5,
            },
            NBodyParticle {
                position: Vec3 {
                    x: -21.0,
                    y: 18.0,
                    z: -9.0,
                },
                velocity: Vec3::default(),
                mass: 0.5,
            },
            NBodyParticle {
                position: Vec3 {
                    x: 33.0,
                    y: 41.0,
                    z: -12.0,
                },
                velocity: Vec3::default(),
                mass: 3.0,
            },
            NBodyParticle {
                position: Vec3 {
                    x: -47.0,
                    y: -13.0,
                    z: 25.0,
                },
                velocity: Vec3::default(),
                mass: 1.5,
            },
            NBodyParticle {
                position: Vec3 {
                    x: 8.0,
                    y: 62.0,
                    z: 51.0,
                },
                velocity: Vec3::default(),
                mass: 4.0,
            },
        ];
        let mut tight = params();
        tight.opening_angle = 1.0e-4;
        let mut direct_out = [Vec3::default(); 6];
        assert_eq!(
            astro_nbody_direct_accelerations(
                particles.as_ptr(),
                particles.len() as u32,
                tight,
                direct_out.as_mut_ptr(),
                direct_out.len() as u32,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        let mut tree_out = [Vec3::default(); 6];
        assert_eq!(
            astro_nbody_barnes_hut_accelerations(
                particles.as_ptr(),
                particles.len() as u32,
                tight,
                tree_out.as_mut_ptr(),
                tree_out.len() as u32,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        let scale = |v: &Vec3| (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
        for index in 0..particles.len() {
            let floor = scale(&direct_out[index]).max(scale(&tree_out[index]));
            let tolerance = 1.0e-6 * floor.max(1.0e-9);
            assert!(
                (tree_out[index].x - direct_out[index].x).abs() <= tolerance
                    && (tree_out[index].y - direct_out[index].y).abs() <= tolerance
                    && (tree_out[index].z - direct_out[index].z).abs() <= tolerance,
                "body {index}: tree {:?} vs direct {:?}",
                tree_out[index],
                direct_out[index]
            );
        }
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

    /// A pair 1 nm apart has a finite, huge Newtonian term: the old
    /// `r^2 <= 1e-12` softening floor silently returned zero gravity instead.
    #[test]
    fn softened_pair_at_nanometre_separation_still_pulls() {
        let particles = [
            NBodyParticle {
                position: Vec3::default(),
                velocity: Vec3::default(),
                mass: 1.0,
            },
            NBodyParticle {
                position: Vec3 {
                    x: 1.0e-9,
                    y: 0.0,
                    z: 0.0,
                },
                velocity: Vec3::default(),
                mass: 2.0,
            },
        ];
        let mut out = [Vec3::default(); 2];
        assert_eq!(
            astro_nbody_direct_accelerations(
                particles.as_ptr(),
                particles.len() as u32,
                params(),
                out.as_mut_ptr(),
                out.len() as u32,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        // G = 1 here, so body 0 feels 2 / (1e-9)^2 = 2e18 towards +x.
        assert!(out[0].x > 0.0, "gravity must not be silently zeroed");
        assert!(
            (out[0].x - 2.0e18).abs() <= 2.0e18 * 1.0e-12,
            "a={:e}",
            out[0].x
        );
        assert_eq!(out[0].y, 0.0);
        assert_eq!(out[0].z, 0.0);
        // Body 1 feels 1 / (1e-9)^2 = 1e18 towards -x.
        assert!(
            (out[1].x + 1.0e18).abs() <= 1.0e18 * 1.0e-12,
            "a={:e}",
            out[1].x
        );
    }

    /// Coincident particles at zero softening are the only non-value; they must
    /// contribute exactly zero rather than inf/NaN (the exact-zero test is on
    /// r^2 itself, not on an absolute length).
    #[test]
    fn softened_coincident_particles_contribute_exactly_zero() {
        let particles = [
            NBodyParticle {
                position: Vec3::default(),
                velocity: Vec3::default(),
                mass: 1.0,
            },
            NBodyParticle {
                position: Vec3::default(),
                velocity: Vec3::default(),
                mass: 1.0,
            },
        ];
        let mut out = [Vec3::default(); 2];
        assert_eq!(
            astro_nbody_direct_accelerations(
                particles.as_ptr(),
                particles.len() as u32,
                params(),
                out.as_mut_ptr(),
                out.len() as u32,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        for lane in out {
            assert_eq!((lane.x, lane.y, lane.z), (0.0, 0.0, 0.0));
        }
    }
}
