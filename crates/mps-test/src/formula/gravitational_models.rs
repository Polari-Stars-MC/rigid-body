#[cfg(test)]
mod tests {
    use mps_formula::celestial_data::{CelestialBody, G};
    use mps_formula::disciplines::mechanics::spherical_harmonics_acceleration as disciplines_sh_accel;
    use mps_formula::ffi::*;
    use mps_formula::gravitational_models::*;

    #[test]
    fn legendre_p00_is_one() {
        let p = normalized_legendre(0.0, 0);
        assert!((p[0] - 1.0).abs() < 1e-15);
    }

    #[test]
    fn legendre_p20_sin_zero_is_correct() {
        // P̄₂₀ at sin φ = 0 (equator) should be √(5)/2 × P₂₀
        // P₂₀ = (3 sin²φ - 1)/2, at sin φ=0 → -1/2
        // P̄₂₀ = √5 × (-1/2) = -√5/2 ≈ -1.118
        let p = normalized_legendre(0.0, 4);
        // n=2,m=0 index: 2*3/2 + 0 = 3
        let idx = 2 * 3 / 2;
        let expected = -0.5 * 5.0_f64.sqrt();
        assert!(
            (p[idx] - expected).abs() < 1e-10,
            "P20 at equator: got {}, expected {}",
            p[idx],
            expected
        );
    }

    #[test]
    fn point_mass_recovered_when_no_coeffs() {
        let body = CelestialBody {
            name: "test",
            gm: 1.0,
            equatorial_radius: 1.0,
            flattening: 0.0,
            rotation_rate: 0.0,
            j2: 0.0,
            j3: 0.0,
            j4: 0.0,
            j5: 0.0,
            j6: 0.0,
            max_degree: 0,
            c_coeffs: &[],
            s_coeffs: &[],
            ref_radius: 1.0,
            surface_density: 0.0,
            scale_height: 0.0,
            solar_pressure_constant: 0.0,
        };

        let pos = Vec3 {
            x: 10.0,
            y: 0.0,
            z: 0.0,
        };
        let accel = spherical_harmonics_acceleration(pos, &body, 8);
        // Point mass: a = -GM/r² in radial direction
        let expected = -1.0 / 100.0; // GM=1, r=10, r²=100
        assert!((accel.x - expected).abs() < 1e-12);
        assert!(accel.y.abs() < 1e-12);
        assert!(accel.z.abs() < 1e-12);
    }

    #[test]
    fn earth_j2_dominates_leo_orbit() {
        use mps_formula::celestial_data::{EARTH_EQ_RADIUS as re, EARTH_GM as gm, EARTH_J2 as j2};

        // Mid-latitude LEO with all three components nonzero and r = 7000 km.
        let pos = Vec3 {
            x: 3.0e6,
            y: -2.0e6,
            z: 6.0e6,
        };
        let accel_with_j2 = zonal_harmonics_acceleration(pos, gm, re, &[j2]);
        let accel_pm = zonal_harmonics_acceleration(pos, gm, re, &[]);

        // Difference between J2 and pure point-mass should be small but nonzero
        let diff = ((accel_with_j2.x - accel_pm.x).powi(2)
            + (accel_with_j2.y - accel_pm.y).powi(2)
            + (accel_with_j2.z - accel_pm.z).powi(2))
        .sqrt();
        let central_mag = (accel_pm.x.powi(2) + accel_pm.y.powi(2) + accel_pm.z.powi(2)).sqrt();
        let ratio = diff / central_mag;
        assert!(ratio > 1e-6, "J2 perturbation should be nonzero");
        assert!(
            ratio < 0.01,
            "J2 perturbation ratio {} should be <1%",
            ratio
        );

        let check = |case: &str, actual: Vec3, expected: [f64; 3]| {
            for (axis, value, target) in [
                ("x", actual.x, expected[0]),
                ("y", actual.y, expected[1]),
                ("z", actual.z, expected[2]),
            ] {
                assert!(
                    (value - target).abs() < 1e-12,
                    "{case} {axis}: got {value}, expected {target}"
                );
            }
        };
        let r = 7.0e6_f64;
        let central = -gm / r.powi(3);
        let k = 1.5 * gm * j2 * re.powi(2) / r.powi(5);
        let latitude_term = 5.0 * (pos.z / r).powi(2);
        let horizontal = central + k * (latitude_term - 1.0);
        let vertical = central + k * (latitude_term - 3.0);
        check(
            "mid-latitude J2",
            accel_with_j2,
            [horizontal * pos.x, horizontal * pos.y, vertical * pos.z],
        );

        for z in [r, -r] {
            let pole = Vec3 { x: 0.0, y: 0.0, z };
            check(
                "polar J2",
                zonal_harmonics_acceleration(pole, gm, re, &[j2]),
                [0.0, 0.0, (central + 2.0 * k) * z],
            );
        }

        // P3(0) = 0 and P3'(0) = -3/2, so J3 contributes only along z.
        let j3 = mps_formula::celestial_data::EARTH_J3;
        let equator = Vec3 {
            x: r,
            y: 0.0,
            z: 0.0,
        };
        check(
            "equatorial J3",
            zonal_harmonics_acceleration(equator, gm, re, &[0.0, j3]),
            [central * r, 0.0, 1.5 * gm * j3 * re.powi(3) / r.powi(5)],
        );
    }

    #[test]
    fn spherical_harmonics_degree_two_matches_zonal_j2_reference() {
        let gm = 3.986004418e14_f64;
        let radius = 6.378137e6_f64;
        let j2 = 1.08262668e-3_f64;
        // With the normalized P20 convention used by this implementation,
        // C20 = -J2 / sqrt(5). No other coefficients are present.
        let body = CelestialBody {
            name: "degree-two reference",
            gm,
            equatorial_radius: radius,
            flattening: 0.0,
            rotation_rate: 0.0,
            j2,
            j3: 0.0,
            j4: 0.0,
            j5: 0.0,
            j6: 0.0,
            max_degree: 2,
            c_coeffs: &[-0.000_484_165_371_736, 0.0, 0.0],
            s_coeffs: &[0.0; 3],
            ref_radius: radius,
            surface_density: 0.0,
            scale_height: 0.0,
            solar_pressure_constant: 0.0,
        };
        for p in [
            Vec3 {
                x: 2.5 * radius,
                y: 0.0,
                z: 0.0,
            },
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: -3.0 * radius,
            },
            Vec3 {
                x: 3.0 * radius,
                y: -2.0 * radius,
                z: 4.0 * radius,
            },
        ] {
            let sh = spherical_harmonics_acceleration(p, &body, 2);
            let zonal = zonal_harmonics_acceleration(p, gm, radius, &[j2]);
            for (axis, actual, expected) in [
                ("x", sh.x, zonal.x),
                ("y", sh.y, zonal.y),
                ("z", sh.z, zonal.z),
            ] {
                let relative = (actual - expected).abs()
                    / expected.abs().max(gm / p.x.hypot(p.y).hypot(p.z).powi(2));
                assert!(
                    relative < 2e-12,
                    "{axis}: SH={actual}, J2 reference={expected}, relative={relative}"
                );
            }
        }
    }

    #[test]
    fn ellipsoid_reduces_to_point_mass_at_large_distance() {
        // Test Carlson RF integral directly (doesn't depend on NR)
        let rf = carlson_rf(1.0, 1.0, 1.0);
        assert!((rf - 1.0).abs() < 1e-10, "RF(1,1,1) should be 1");

        // Test ellipsoid at equator where NR is robust
        let body = &mps_formula::celestial_data::EARTH;
        let pos_near = Vec3 {
            x: body.equatorial_radius * 2.0,
            y: 0.0,
            z: 0.0,
        };
        let accel_ellip = ellipsoid_gravity(pos_near, body);
        // At equator, ~ GM/r²
        let r = pos_near.x;
        let accel_pm_near = body.gm / (r * r);
        let error_near = (accel_ellip.x.abs() - accel_pm_near).abs() / accel_pm_near;
        assert!(
            error_near < 0.05,
            "Ellipsoid at 2*Re: error {} should be <5%",
            error_near
        );
    }

    #[test]
    fn quadrupole_from_j2_is_traceless() {
        let q = quadrupole_from_j2(1.0, 1.0, 0.001);
        let a = 0.001 / G;
        assert_eq!(q, [a, 0.0, 0.0, 0.0, a, 0.0, 0.0, 0.0, -2.0 * a]);
        let trace = q[0] + q[4] + q[8];
        assert!(trace.abs() < 1e-15, "Quadrupole tensor must be traceless");
    }

    #[test]
    fn quadrupole_from_j2_matches_zonal_componentwise() {
        let cases = [
            (3.986004418e14, 6.378137e6, 1.08262668e-3, 7.0e6),
            (1.25e12, 1.8e5, 2.5e-3, 4.5e5),
        ];

        for (gm, equatorial_radius, j2, radius) in cases {
            let q = quadrupole_from_j2(gm, equatorial_radius, j2);
            let positions = [
                (
                    "equator",
                    Vec3 {
                        x: radius,
                        y: 0.0,
                        z: 0.0,
                    },
                ),
                (
                    "pole",
                    Vec3 {
                        x: 0.0,
                        y: 0.0,
                        z: -radius,
                    },
                ),
                (
                    "mixed",
                    Vec3 {
                        x: 3.0 * radius / 7.0,
                        y: -2.0 * radius / 7.0,
                        z: 6.0 * radius / 7.0,
                    },
                ),
            ];

            for (direction, position) in positions {
                let actual = quadrupole_tensor_acceleration(position, gm, &q);
                let expected = zonal_harmonics_acceleration(position, gm, equatorial_radius, &[j2]);
                let tolerance = 2e-12 * gm / radius.powi(2);
                for (axis, value, target) in [
                    ("x", actual.x, expected.x),
                    ("y", actual.y, expected.y),
                    ("z", actual.z, expected.z),
                ] {
                    assert!(
                        (value - target).abs() <= tolerance,
                        "gm={gm}, radius={radius}, {direction} {axis}: quadrupole={value}, zonal={target}, tolerance={tolerance}"
                    );
                }
            }
        }
    }

    #[test]
    fn quadrupole_acceleration_matches_finite_difference_potential_gradient() {
        let gm = 3.986004418e14;
        let equatorial_radius = 6.378137e6;
        let j2 = 1.08262668e-3;
        let q = quadrupole_from_j2(gm, equatorial_radius, j2);
        let position = Vec3 {
            x: 3.0e6,
            y: -2.0e6,
            z: 6.0e6,
        };
        let potential = |p: Vec3| {
            let r2 = p.x * p.x + p.y * p.y + p.z * p.z;
            let radius = r2.sqrt();
            let qr = [
                q[0] * p.x + q[1] * p.y + q[2] * p.z,
                q[3] * p.x + q[4] * p.y + q[5] * p.z,
                q[6] * p.x + q[7] * p.y + q[8] * p.z,
            ];
            let r_q_r = p.x * qr[0] + p.y * qr[1] + p.z * qr[2];
            -gm / radius - 0.5 * G * r_q_r / (r2 * r2 * radius)
        };
        let actual = quadrupole_tensor_acceleration(position, gm, &q);
        let step = 70.0;

        for (axis, value) in [("x", actual.x), ("y", actual.y), ("z", actual.z)] {
            let mut plus = position;
            let mut minus = position;
            match axis {
                "x" => {
                    plus.x += step;
                    minus.x -= step;
                }
                "y" => {
                    plus.y += step;
                    minus.y -= step;
                }
                _ => {
                    plus.z += step;
                    minus.z -= step;
                }
            }
            let expected = -(potential(plus) - potential(minus)) / (2.0 * step);
            let tolerance = 2e-8 * gm / 7.0e6_f64.powi(2);
            assert!(
                (value - expected).abs() <= tolerance,
                "{axis}: analytic={value}, finite difference={expected}, tolerance={tolerance}"
            );
        }
    }

    #[test]
    fn disciplines_reexport_matches_canonical_bitwise() {
        // POA s201: the isaac_newton copy of spherical_harmonics_acceleration
        // dropped the monopole term. It now forwards to the canonical
        // implementation, so the disciplines re-export and the canonical path
        // must be bit-identical for the same instrumented body.
        let body = CelestialBody {
            name: "disciplines parity",
            gm: 3.986004418e14,
            equatorial_radius: 6.378137e6,
            flattening: 0.0,
            rotation_rate: 0.0,
            j2: 0.0,
            j3: 0.0,
            j4: 0.0,
            j5: 0.0,
            j6: 0.0,
            max_degree: 4,
            c_coeffs: &[-4.8416541e-4, -1.9e-6, 2.4e-6, 1.6e-6],
            s_coeffs: &[1.4e-6, 7.0e-7, -2.0e-7, 3.0e-7],
            ref_radius: 6.378137e6,
            surface_density: 0.0,
            scale_height: 0.0,
            solar_pressure_constant: 0.0,
        };
        // POA s220 moved the "inside the body" guard from an absolute 1 m to the
        // body's own surface, so the probe point has to stay outside the
        // surface (|r| = 8.9e6 m > 6.378e6 m) for the parity check to
        // compare two real evaluations instead of two zero vectors.
        let pos = Vec3 {
            x: 6.75e6,
            y: -3.15e6,
            z: 4.95e6,
        };
        let via_disciplines = disciplines_sh_accel(pos, &body, 4);
        let via_canonical = spherical_harmonics_acceleration(pos, &body, 4);
        assert_eq!(
            via_disciplines.x.to_bits(),
            via_canonical.x.to_bits(),
            "x component must be bit-identical"
        );
        assert_eq!(
            via_disciplines.y.to_bits(),
            via_canonical.y.to_bits(),
            "y component must be bit-identical"
        );
        assert_eq!(
            via_disciplines.z.to_bits(),
            via_canonical.z.to_bits(),
            "z component must be bit-identical"
        );
    }
}
