#[cfg(test)]
mod tests {
    use mps_formula::ffi::GridField;
    use mps_formula::ffi::*;
    use mps_formula::plasma::*;

    #[test]
    fn debye_length_positive() {
        let d = pl_debye_length(1e20, 1e4);
        assert!(d.is_finite() && d > 0.0);
        // For a typical fusion plasma: n_e = 10²⁰, T_e = 10⁴ K
        // λ_D ≈ √(ε₀ kT / n e²) ≈ 7e-6 m
        assert!(d > 1e-7 && d < 1e-4);
    }

    #[test]
    fn plasma_frequency_positive() {
        let f = pl_plasma_frequency(1e20);
        assert!(f.is_finite() && f > 0.0);
        // ω_pe ≈ √(10²⁰ * e² / ε₀ m_e) ≈ 5.6e11 rad/s
        assert!(f > 1e10 && f < 1e13);
    }

    #[test]
    fn plasma_params_self_consistent() {
        let mut params = PlasmaParamsReport::default();
        assert_eq!(
            pl_plasma_params(1e20, 1e4, 1e20, 1.672e-27, 1.0, &mut params),
            Bool::TRUE
        );
        assert!(params.debye_length > 0.0);
        assert!(params.plasma_frequency > 0.0);
        assert!(params.ion_plasma_frequency > 0.0);
        // ω_pi should be much smaller than ω_pe
        assert!(params.ion_plasma_frequency < params.plasma_frequency);
        assert!(params.debye_sphere_count > 0.0);
        assert!(params.thermal_velocity > 0.0);
    }

    #[test]
    fn boris_push_conserves_energy_in_b_field() {
        // Pure B-field: kinetic energy should be conserved
        let particle = PicParticle {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            vx: 1e6,
            vy: 0.0,
            vz: 0.0,
            charge: -ELECTRON_CHARGE,
            mass: ELECTRON_MASS,
            weight: 1.0,
        };
        let field = GridField {
            ex: 0.0,
            ey: 0.0,
            ez: 0.0,
            bx: 0.0,
            by: 0.0,
            bz: 1.0, // 1 T along z
        };
        let params = BorisPusherParams {
            dt: 1e-11,
            charge_to_mass_ratio: -ELECTRON_CHARGE / ELECTRON_MASS,
        };

        let mut next = PicParticle::default();
        let ke_initial = 0.5 * ELECTRON_MASS * 1e12;

        let mut ke_min = f64::MAX;
        let mut ke_max = 0.0_f64;

        let mut p = particle;
        for _ in 0..100 {
            assert_eq!(pl_boris_push(p, field, params, &mut next), Bool::TRUE);
            let ke =
                0.5 * ELECTRON_MASS * (next.vx * next.vx + next.vy * next.vy + next.vz * next.vz);
            if ke < ke_min {
                ke_min = ke;
            }
            if ke > ke_max {
                ke_max = ke;
            }
            p = next;
        }
        // Energy should be conserved to within 1% over 100 gyro-steps
        let drift = (ke_max - ke_min) / ke_initial;
        assert!(drift < 0.01, "energy drift {drift} > 1%");
    }

    #[test]
    fn boris_push_accelerates_in_e_field() {
        const E_FIELD: f64 = 1e5; // 100 kV/m
        const DT: f64 = 1e-9;
        const STEPS: u32 = 10;

        let particle = PicParticle {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            vx: 0.0,
            vy: 0.0,
            vz: 0.0,
            charge: -ELECTRON_CHARGE,
            mass: ELECTRON_MASS,
            weight: 1.0,
        };
        let field = GridField {
            ex: E_FIELD,
            ey: 0.0,
            ez: 0.0,
            bx: 0.0,
            by: 0.0,
            bz: 0.0,
        };
        let params = BorisPusherParams {
            dt: DT,
            charge_to_mass_ratio: -ELECTRON_CHARGE / ELECTRON_MASS,
        };

        let mut p = particle;
        for _ in 0..STEPS {
            let mut next = PicParticle::default();
            assert_eq!(pl_boris_push(p, field, params, &mut next), Bool::TRUE);
            p = next;
        }
        // After N steps in constant E-field: v = qE/m * N*dt
        let expected_v = -ELECTRON_CHARGE / ELECTRON_MASS * E_FIELD * DT * (STEPS as f64);
        assert!(
            (p.vx - expected_v).abs() / expected_v.abs() < 0.01,
            "velocity should be ≈{expected_v}, got {}",
            p.vx
        );
    }

    #[test]
    fn interpolate_field_trilinear() {
        let mut grid = [GridField::default(); 27]; // 3×3×3
        // Set a uniform E-field in the x-direction
        for cell in grid.iter_mut() {
            cell.ex = 1.0;
        }
        let mut out = GridField::default();
        assert_eq!(
            pl_interpolate_field(
                grid.as_ptr(),
                3,
                3,
                3,
                1.0,
                0.0,
                0.0,
                0.0,
                0.5,
                0.5,
                0.5,
                &mut out,
            ),
            Bool::TRUE
        );
        assert!((out.ex - 1.0).abs() < 1e-12);
    }

    #[test]
    fn deposit_particle_charge_conserved() {
        let particle = PicParticle {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            vx: 1e5,
            vy: 0.0,
            vz: 0.0,
            charge: ELECTRON_CHARGE,
            mass: ELECTRON_MASS,
            weight: 1e10,
        };
        let mut density = ChargeDensityCell::default();
        assert_eq!(
            pl_deposit_particle(particle, 1e-3, 1e-9, &mut density),
            Bool::TRUE
        );
        // Total charge in cell: q*w = e * 1e10
        let total_charge = density.rho * 1e-9; // rho * V_cell
        assert!((total_charge - ELECTRON_CHARGE * 1e10).abs() / (ELECTRON_CHARGE * 1e10) < 1e-10);
    }

    #[test]
    fn vlasov_moments_single_particle() {
        // Single particle has zero temperature in its own bulk frame
        let particle = PicParticle {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            vx: 1e5,
            vy: 2e5,
            vz: -1e5,
            charge: ELECTRON_CHARGE,
            mass: ELECTRON_MASS,
            weight: 1.0,
        };
        let mut moments = VlasovMomentReport::default();
        assert_eq!(pl_vlasov_moments(&particle, 1, &mut moments), Bool::TRUE);
        assert!((moments.density - 1.0).abs() < 1e-12);
        assert!((moments.ux - 1e5).abs() < 1.0);
        assert!((moments.uy - 2e5).abs() < 1.0);
        assert!((moments.uz + 1e5).abs() < 1.0);
        // For a single particle, T = 0 (no thermal spread around bulk)
        assert!(moments.temperature == 0.0 || moments.temperature.abs() < 1e-20);

        // With multiple particles having different velocities, T > 0
        let particles = [
            PicParticle {
                vx: 1e5,
                vy: 0.0,
                vz: 0.0,
                ..particle
            },
            PicParticle {
                vx: -1e5,
                vy: 0.0,
                vz: 0.0,
                ..particle
            },
        ];
        let mut moments2 = VlasovMomentReport::default();
        assert_eq!(
            pl_vlasov_moments(particles.as_ptr(), 2, &mut moments2),
            Bool::TRUE
        );
        assert!(
            moments2.temperature > 0.0,
            "temperature should be positive for thermal spread"
        );
        // Bulk velocity should be zero (symmetric)
        assert!(moments2.ux.abs() < 1.0);
    }

    #[test]
    fn poisson_solve_1d_linear_potential() {
        // Uniform charge density → parabolic potential
        let n = 10u32;
        let rho = vec![1.0; n as usize];
        let mut phi = vec![0.0_f64; n as usize];
        let mut e = vec![0.0_f64; n as usize];

        assert_eq!(
            pl_poisson_solve_1d(rho.as_ptr(), n, 0.1, phi.as_mut_ptr(), e.as_mut_ptr()),
            Bool::TRUE
        );
        // φ should be symmetric (parabolic) with maximum at the centre
        assert!(phi[0] == 0.0);
        assert!(phi[n as usize - 1] == 0.0);
        for val in phi.iter().take(n as usize - 1).skip(1) {
            assert!(*val > 0.0, "potential should be positive inside");
        }
        // E-field should be anti-symmetric
        assert!((e[0] + e[n as usize - 1]).abs() < 1e-10 || e[0] * e[n as usize - 1] < 0.0);
    }

    #[test]
    fn find_xpoint_detects_null() {
        // Create a 2D hyperbolic null: Bx = y, By = x
        let nx = 10u32;
        let ny = 10u32;
        let cell = 1.0;
        let mut bx = vec![0.0_f64; (nx * ny) as usize];
        let mut by = vec![0.0_f64; (nx * ny) as usize];

        for iy in 0..ny {
            for ix in 0..nx {
                let idx = (iy * nx + ix) as usize;
                let x = (ix as f64) - (nx as f64 / 2.0);
                let y = (iy as f64) - (ny as f64 / 2.0);
                bx[idx] = y;
                by[idx] = x;
            }
        }

        let mut xpoint = MagneticXPoint::default();
        assert_eq!(
            pl_find_xpoint(
                bx.as_ptr(),
                by.as_ptr(),
                nx,
                ny,
                cell,
                -(nx as f64 / 2.0),
                -(ny as f64 / 2.0),
                1.0,
                &mut xpoint,
            ),
            Bool::TRUE
        );
        assert_eq!(xpoint.valid, Bool::TRUE);
    }

    #[test]
    fn sweet_parker_and_petschek_rates() {
        let s = 1e8;
        let r_sp = pl_sweet_parker_rate(s);
        assert!(r_sp.is_finite() && r_sp > 0.0);
        // Sweet–Parker: R = 1/√S = 1e-4
        assert!((r_sp - 1e-4).abs() < 1e-6);

        let r_pet = pl_petschek_rate(s);
        assert!(r_pet.is_finite() && r_pet > 0.0);
        // Petschek: R ≈ π / (4 ln S) ≈ 0.043
        assert!(r_pet > r_sp);
    }

    #[test]
    fn alfven_speed_finite() {
        let v = pl_alfven_speed(1.0, 1e20, 1.672e-27);
        assert!(v.is_finite() && v > 0.0);
        // v_A ≈ 69 km/s for B=1T, n=10²⁰, m_i=proton
        assert!(v > 1e3 && v < 1e7, "v_A = {v} should be ~2.2e6");
    }

    #[test]
    fn pic_step_report_generates_stats() {
        let particles = [PicParticle {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            vx: 1e5,
            vy: 0.0,
            vz: 0.0,
            charge: ELECTRON_CHARGE,
            mass: ELECTRON_MASS,
            weight: 1.0,
        }];
        let cells = [GridField {
            ex: 1e4,
            ey: 0.0,
            ez: 0.0,
            bx: 1.0,
            by: 0.0,
            bz: 0.0,
        }];
        let mut report = PicStepReport::default();
        assert_eq!(
            pl_pic_step_report(particles.as_ptr(), 1, cells.as_ptr(), 1, &mut report,),
            Bool::TRUE
        );
        assert_eq!(report.particle_count, 1);
        assert!(report.total_kinetic_energy > 0.0);
        assert!(report.max_electric_field > 0.0);
        assert!(report.total_field_energy > 0.0);
    }

    #[test]
    fn null_pointer_rejected() {
        let p = PicParticle::default();
        let f = GridField::default();
        let bp = BorisPusherParams::default();
        assert_eq!(pl_boris_push(p, f, bp, std::ptr::null_mut()), Bool::FALSE);
    }

    fn valid_particle() -> PicParticle {
        PicParticle {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            vx: 1.0e5,
            vy: 0.0,
            vz: 0.0,
            charge: ELECTRON_CHARGE,
            mass: ELECTRON_MASS,
            weight: 1.0,
        }
    }

    #[test]
    fn scalar_entries_reject_nan_inf_and_non_positive() {
        for (n, t) in [
            (f64::NAN, 1.0e4),
            (1.0e20, f64::NAN),
            (f64::INFINITY, 1.0e4),
            (1.0e20, f64::NEG_INFINITY),
            (0.0, 1.0e4),
            (-1.0, 1.0e4),
            (1.0e20, 0.0),
            (1.0e20, -10.0),
        ] {
            assert!(pl_debye_length(n, t).is_nan(), "debye n={n} t={t}");
        }
        for n in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 0.0, -1.0] {
            assert!(pl_plasma_frequency(n).is_nan(), "omega n={n}");
            assert!(pl_alfven_speed(1.0, n, 1.67e-27).is_nan(), "alfven n={n}");
        }
        assert!(pl_alfven_speed(-0.1, 1.0e20, 1.67e-27).is_nan());
        assert!(pl_alfven_speed(1.0, 1.0e20, 0.0).is_nan());
        assert!(pl_alfven_speed(1.0, 1.0e20, f64::NAN).is_nan());
        // Zero field is a legal non-negative input and must stay finite.
        assert_eq!(pl_alfven_speed(0.0, 1.0e20, 1.67e-27), 0.0);

        for s in [f64::NAN, f64::INFINITY, 0.0, -2.0] {
            assert!(pl_sweet_parker_rate(s).is_nan(), "sp s={s}");
        }
        // Petschek needs S > 1 so the logarithm stays positive.
        for s in [f64::NAN, f64::INFINITY, 1.0, 0.5, -3.0] {
            assert!(pl_petschek_rate(s).is_nan(), "pet s={s}");
        }
        assert!(pl_petschek_rate(1.0 + 1.0e-9).is_finite());

        for (l, v, eta) in [
            (0.0, 1.0, 1.0),
            (1.0, 0.0, 1.0),
            (1.0, 1.0, 0.0),
            (f64::NAN, 1.0, 1.0),
            (1.0, f64::INFINITY, 1.0),
            (1.0, 1.0, f64::NEG_INFINITY),
            (-1.0, 1.0, 1.0),
        ] {
            assert!(
                pl_lundquist_number(l, v, eta).is_nan(),
                "S l={l} v={v} eta={eta}"
            );
        }
    }

    #[test]
    fn plasma_params_reject_bad_scalars_and_null() {
        let mut out = PlasmaParamsReport::default();
        assert_eq!(
            pl_plasma_params(f64::NAN, 1.0e4, 0.0, 0.0, 0.0, &mut out),
            Bool::FALSE
        );
        assert_eq!(
            pl_plasma_params(1.0e20, f64::INFINITY, 0.0, 0.0, 0.0, &mut out),
            Bool::FALSE
        );
        assert_eq!(
            pl_plasma_params(0.0, 1.0e4, 0.0, 0.0, 0.0, &mut out),
            Bool::FALSE
        );
        assert_eq!(
            pl_plasma_params(-1.0, 1.0e4, 0.0, 0.0, 0.0, &mut out),
            Bool::FALSE
        );
        assert_eq!(
            pl_plasma_params(1.0e20, -1.0, 0.0, 0.0, 0.0, &mut out),
            Bool::FALSE
        );
        // Ions present but mass or charge state illegal.
        assert_eq!(
            pl_plasma_params(1.0e20, 1.0e4, 1.0e20, 0.0, 1.0, &mut out),
            Bool::FALSE
        );
        assert_eq!(
            pl_plasma_params(1.0e20, 1.0e4, 1.0e20, f64::NAN, 1.0, &mut out),
            Bool::FALSE
        );
        assert_eq!(
            pl_plasma_params(1.0e20, 1.0e4, 1.0e20, 1.67e-27, -1.0, &mut out),
            Bool::FALSE
        );
        assert_eq!(
            pl_plasma_params(1.0e20, 1.0e4, f64::NAN, 1.67e-27, 1.0, &mut out),
            Bool::FALSE
        );
        assert_eq!(
            pl_plasma_params(1.0e20, 1.0e4, -1.0, 1.67e-27, 1.0, &mut out),
            Bool::FALSE
        );
        assert_eq!(
            pl_plasma_params(1.0e20, 1.0e4, 1.0e20, 1.67e-27, 1.0, std::ptr::null_mut(),),
            Bool::FALSE
        );
    }

    #[test]
    fn pure_helpers_reject_nan_inf_and_sign_errors() {
        for (n, t, b) in [
            (f64::NAN, 1.0, 1.0),
            (1.0, f64::INFINITY, 1.0),
            (1.0, 1.0, f64::NAN),
            (-1.0, 1.0, 1.0),
            (1.0, -1.0, 1.0),
            (1.0, 1.0, 0.0),
            (1.0, 1.0, -0.1),
        ] {
            assert!(plasma_beta(n, t, b).is_none(), "beta n={n} t={t} b={b}");
        }
        let beta = plasma_beta(1.0e20, 1.0e4, 1.0).unwrap();
        assert!(beta.is_finite() && beta > 0.0);

        assert!(gyrofrequency(f64::NAN, 1.0, ELECTRON_MASS).is_none());
        assert!(gyrofrequency(ELECTRON_CHARGE, -1.0, ELECTRON_MASS).is_none());
        assert!(gyrofrequency(ELECTRON_CHARGE, f64::INFINITY, ELECTRON_MASS).is_none());
        assert!(gyrofrequency(ELECTRON_CHARGE, 1.0, 0.0).is_none());
        assert!(gyrofrequency(ELECTRON_CHARGE, 1.0, f64::NAN).is_none());
        let omega = gyrofrequency(-ELECTRON_CHARGE, 1.0, ELECTRON_MASS).unwrap();
        assert!(omega < 0.0 && omega.is_finite());

        assert!(larmor_radius(0.0, 1.0, ELECTRON_CHARGE, 1.0).is_none());
        assert!(larmor_radius(ELECTRON_MASS, -1.0, ELECTRON_CHARGE, 1.0).is_none());
        assert!(larmor_radius(ELECTRON_MASS, 1.0, 0.0, 1.0).is_none());
        assert!(larmor_radius(ELECTRON_MASS, 1.0, ELECTRON_CHARGE, 0.0).is_none());
        assert!(larmor_radius(ELECTRON_MASS, f64::NAN, ELECTRON_CHARGE, 1.0).is_none());
        assert!(larmor_radius(ELECTRON_MASS, 1.0, f64::INFINITY, 1.0).is_none());
        let rl = larmor_radius(ELECTRON_MASS, 1.0e6, -ELECTRON_CHARGE, 1.0).unwrap();
        assert!(rl.is_finite() && rl > 0.0);

        assert!(mhd_wave_speeds(-1.0, 1.0, 0.0).is_none());
        assert!(mhd_wave_speeds(1.0, f64::NAN, 0.0).is_none());
        assert!(mhd_wave_speeds(f64::INFINITY, 1.0, 0.0).is_none());
        assert!(mhd_wave_speeds(1.0, 1.0, f64::NAN).is_none());
        let (slow, alfven, fast) = mhd_wave_speeds(1.0, 2.0, 0.3).unwrap();
        assert!(slow.is_finite() && alfven.is_finite() && fast.is_finite());
        assert!(fast + 1.0e-12 >= alfven && alfven + 1.0e-12 >= slow);

        assert!(safety_factor(0.0, 1.0, 1.0, 1.0).is_none());
        assert!(safety_factor(1.0, -1.0, 1.0, 1.0).is_none());
        assert!(safety_factor(1.0, 1.0, f64::NAN, 1.0).is_none());
        assert!(safety_factor(1.0, 1.0, 1.0, f64::INFINITY).is_none());
        let q = safety_factor(1.0, 5.0, 3.0, 0.5).unwrap();
        assert!((q - (1.0 * 5.0) / (3.0 * 0.5)).abs() < 1.0e-12);

        assert!(landau_damping_rate(0.0, 1.0, 1.0).is_none());
        assert!(landau_damping_rate(1.0, -1.0, 1.0).is_none());
        assert!(landau_damping_rate(1.0, 1.0, f64::NAN).is_none());
        assert!(landau_damping_rate(f64::INFINITY, 1.0, 1.0).is_none());
        let gamma = landau_damping_rate(1.0, 1.0, 1.0).unwrap();
        assert!(gamma.is_finite() && gamma < 0.0);

        assert!(mirror_ratio(0.0, 1.0).is_none());
        assert!(mirror_ratio(f64::NAN, 1.0).is_none());
        assert!(mirror_ratio(2.0, f64::INFINITY).is_none());
        assert!(mirror_ratio(-1.0, 1.0).is_none());
        assert!((mirror_ratio(4.0, 1.0).unwrap() - 4.0).abs() < 1.0e-15);

        // Loss cone needs B_min <= B_max and both strictly positive.
        assert!(mirror_loss_cone_angle(1.0, 2.0).is_none());
        assert!(mirror_loss_cone_angle(0.0, 0.0).is_none());
        assert!(mirror_loss_cone_angle(f64::NAN, 1.0).is_none());
        assert!(mirror_loss_cone_angle(2.0, f64::NEG_INFINITY).is_none());
        let theta = mirror_loss_cone_angle(4.0, 1.0).unwrap();
        assert!((theta - 0.5_f64.asin()).abs() < 1.0e-12);
    }

    #[test]
    fn boris_rejects_non_finite_particle_and_step() {
        let field = GridField::default();
        let params = BorisPusherParams {
            dt: 1.0e-12,
            charge_to_mass_ratio: -ELECTRON_CHARGE / ELECTRON_MASS,
        };
        let mut out = PicParticle::default();
        for mutate in [
            |p: &mut PicParticle| p.x = f64::NAN,
            |p: &mut PicParticle| p.vy = f64::INFINITY,
            |p: &mut PicParticle| p.charge = f64::NAN,
            |p: &mut PicParticle| p.mass = 0.0,
            |p: &mut PicParticle| p.mass = -ELECTRON_MASS,
            |p: &mut PicParticle| p.weight = 0.0,
            |p: &mut PicParticle| p.weight = f64::NEG_INFINITY,
            |p: &mut PicParticle| p.z = f64::NEG_INFINITY,
        ] {
            let mut p = valid_particle();
            mutate(&mut p);
            assert_eq!(pl_boris_push(p, field, params, &mut out), Bool::FALSE);
        }
        let p = valid_particle();
        for dt in [0.0, -1.0e-15, f64::NAN, f64::INFINITY] {
            let bad = BorisPusherParams { dt, ..params };
            assert_eq!(pl_boris_push(p, field, bad, &mut out), Bool::FALSE);
        }
        let bad = BorisPusherParams {
            charge_to_mass_ratio: f64::NAN,
            ..params
        };
        assert_eq!(pl_boris_push(p, field, bad, &mut out), Bool::FALSE);
        let bad = BorisPusherParams {
            charge_to_mass_ratio: f64::INFINITY,
            ..params
        };
        assert_eq!(pl_boris_push(p, field, bad, &mut out), Bool::FALSE);
    }

    #[test]
    fn interpolate_rejects_bad_grid_and_overflowing_shape() {
        let mut grid = [GridField::default(); 8];
        let mut out = GridField::default();
        assert_eq!(
            pl_interpolate_field(
                std::ptr::null(),
                2,
                2,
                2,
                1.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                &mut out,
            ),
            Bool::FALSE
        );
        assert_eq!(
            pl_interpolate_field(
                grid.as_ptr(),
                1,
                2,
                2,
                1.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                &mut out,
            ),
            Bool::FALSE
        );
        assert_eq!(
            pl_interpolate_field(
                grid.as_ptr(),
                2,
                2,
                2,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                &mut out,
            ),
            Bool::FALSE
        );
        assert_eq!(
            pl_interpolate_field(
                grid.as_ptr(),
                2,
                2,
                2,
                f64::NAN,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                &mut out,
            ),
            Bool::FALSE
        );
        assert_eq!(
            pl_interpolate_field(
                grid.as_ptr(),
                2,
                2,
                2,
                1.0,
                f64::INFINITY,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                &mut out,
            ),
            Bool::FALSE
        );
        assert_eq!(
            pl_interpolate_field(
                grid.as_ptr(),
                2,
                2,
                2,
                1.0,
                0.0,
                0.0,
                0.0,
                f64::NAN,
                0.0,
                0.0,
                &mut out,
            ),
            Bool::FALSE
        );
        // nx * ny * nz does not fit in usize: the product guard must fail
        // before any slice is formed. The pointer is non-null but never read.
        let huge = u32::MAX;
        assert_eq!(
            pl_interpolate_field(
                grid.as_mut_ptr(),
                huge,
                huge,
                huge,
                1.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                &mut out,
            ),
            Bool::FALSE
        );
    }

    #[test]
    fn deposit_and_moments_reject_bad_particles() {
        let mut density = ChargeDensityCell::default();
        let mut p = valid_particle();
        p.mass = f64::NAN;
        assert_eq!(
            pl_deposit_particle(p, 1.0e-3, 1.0e-9, &mut density),
            Bool::FALSE
        );
        p = valid_particle();
        assert_eq!(pl_deposit_particle(p, 0.0, 1.0, &mut density), Bool::FALSE);
        assert_eq!(
            pl_deposit_particle(p, 1.0, f64::INFINITY, &mut density),
            Bool::FALSE
        );
        assert_eq!(pl_deposit_particle(p, -1.0, 1.0, &mut density), Bool::FALSE);
        assert_eq!(
            pl_deposit_particle(valid_particle(), 1.0, 1.0, std::ptr::null_mut()),
            Bool::FALSE
        );

        let mut moments = VlasovMomentReport::default();
        assert_eq!(
            pl_vlasov_moments(std::ptr::null(), 1, &mut moments),
            Bool::FALSE
        );
        assert_eq!(
            pl_vlasov_moments(&valid_particle(), 0, &mut moments),
            Bool::FALSE
        );
        // Every particle is skipped, so the total weight is zero.
        let dead = PicParticle {
            weight: 0.0,
            ..valid_particle()
        };
        assert_eq!(pl_vlasov_moments(&dead, 1, &mut moments), Bool::FALSE);
        let poisoned = [valid_particle(), dead];
        // The valid particle still carries weight, so the call succeeds and
        // ignores the illegal sibling instead of poisoning the moments.
        assert_eq!(
            pl_vlasov_moments(poisoned.as_ptr(), 2, &mut moments),
            Bool::TRUE
        );
        assert!((moments.density - 1.0).abs() < 1.0e-12);
    }

    #[test]
    fn poisson_rejects_short_grids_and_bad_spacing() {
        let rho = [1.0_f64; 4];
        let mut phi = [0.0_f64; 4];
        let mut e = [0.0_f64; 4];
        assert_eq!(
            pl_poisson_solve_1d(std::ptr::null(), 4, 0.1, phi.as_mut_ptr(), e.as_mut_ptr()),
            Bool::FALSE
        );
        assert_eq!(
            pl_poisson_solve_1d(rho.as_ptr(), 2, 0.1, phi.as_mut_ptr(), e.as_mut_ptr()),
            Bool::FALSE
        );
        assert_eq!(
            pl_poisson_solve_1d(rho.as_ptr(), 4, 0.0, phi.as_mut_ptr(), e.as_mut_ptr()),
            Bool::FALSE
        );
        assert_eq!(
            pl_poisson_solve_1d(rho.as_ptr(), 4, f64::NAN, phi.as_mut_ptr(), e.as_mut_ptr()),
            Bool::FALSE
        );
        assert_eq!(
            pl_poisson_solve_1d(
                rho.as_ptr(),
                4,
                f64::NEG_INFINITY,
                phi.as_mut_ptr(),
                e.as_mut_ptr()
            ),
            Bool::FALSE
        );
        assert_eq!(
            pl_poisson_solve_1d(rho.as_ptr(), 4, 0.1, std::ptr::null_mut(), e.as_mut_ptr()),
            Bool::FALSE
        );
    }

    #[test]
    fn xpoint_rejects_bad_grid_and_reports_no_null() {
        let bx = [0.0_f64; 9];
        let by = [1.0_f64; 9];
        let mut out = MagneticXPoint::default();
        assert_eq!(
            pl_find_xpoint(
                std::ptr::null(),
                by.as_ptr(),
                3,
                3,
                1.0,
                0.0,
                0.0,
                1.0,
                &mut out,
            ),
            Bool::FALSE
        );
        assert_eq!(
            pl_find_xpoint(bx.as_ptr(), by.as_ptr(), 2, 3, 1.0, 0.0, 0.0, 1.0, &mut out,),
            Bool::FALSE
        );
        assert_eq!(
            pl_find_xpoint(bx.as_ptr(), by.as_ptr(), 3, 3, 0.0, 0.0, 0.0, 1.0, &mut out,),
            Bool::FALSE
        );
        assert_eq!(
            pl_find_xpoint(
                bx.as_ptr(),
                by.as_ptr(),
                3,
                3,
                f64::NAN,
                0.0,
                0.0,
                1.0,
                &mut out,
            ),
            Bool::FALSE
        );
        assert_eq!(
            pl_find_xpoint(
                bx.as_ptr(),
                by.as_ptr(),
                3,
                3,
                1.0,
                f64::INFINITY,
                0.0,
                1.0,
                &mut out,
            ),
            Bool::FALSE
        );
        assert_eq!(
            pl_find_xpoint(
                bx.as_ptr(),
                by.as_ptr(),
                3,
                3,
                1.0,
                0.0,
                0.0,
                -1.0,
                &mut out,
            ),
            Bool::FALSE
        );
        assert_eq!(
            pl_find_xpoint(
                bx.as_ptr(),
                by.as_ptr(),
                3,
                3,
                1.0,
                0.0,
                0.0,
                f64::NAN,
                &mut out,
            ),
            Bool::FALSE
        );
        // Uniform non-zero By never crosses a null: the call still succeeds
        // and marks the report invalid.
        assert_eq!(
            pl_find_xpoint(
                bx.as_ptr(),
                by.as_ptr(),
                3,
                3,
                1.0,
                0.0,
                0.0,
                1.0e-6,
                &mut out,
            ),
            Bool::TRUE
        );
        assert_eq!(out.valid, Bool::FALSE);
        // Dimension product overflow is rejected before the grids are read.
        assert_eq!(
            pl_find_xpoint(
                bx.as_ptr(),
                by.as_ptr(),
                u32::MAX,
                u32::MAX,
                1.0,
                0.0,
                0.0,
                1.0,
                &mut out,
            ),
            Bool::FALSE
        );
    }

    #[test]
    fn pic_step_report_rejects_empty_and_null() {
        let p = valid_particle();
        let cell = GridField::default();
        let mut report = PicStepReport::default();
        assert_eq!(
            pl_pic_step_report(std::ptr::null(), 1, &cell, 1, &mut report),
            Bool::FALSE
        );
        assert_eq!(
            pl_pic_step_report(&p, 1, std::ptr::null(), 1, &mut report),
            Bool::FALSE
        );
        assert_eq!(
            pl_pic_step_report(&p, 0, &cell, 1, &mut report),
            Bool::FALSE
        );
        assert_eq!(
            pl_pic_step_report(&p, 1, &cell, 0, &mut report),
            Bool::FALSE
        );
        // A non-finite particle is skipped, not fatal: kinetic energy stays 0.
        let dead = PicParticle {
            vx: f64::NAN,
            ..valid_particle()
        };
        assert_eq!(
            pl_pic_step_report(&dead, 1, &cell, 1, &mut report),
            Bool::TRUE
        );
        assert_eq!(report.total_kinetic_energy, 0.0);
        assert_eq!(report.particle_count, 1);
    }
}
