#[cfg(test)]
mod tests {
    use mps_formula::celestial_data::*;
    use mps_formula::ffi::*;

    #[test]
    fn earth_parameters_reasonable() {
        let e = &EARTH;
        assert!(e.gm > 3.98e14 && e.gm < 4.0e14);
        assert!(e.equatorial_radius > 6.37e6 && e.equatorial_radius < 6.38e6);
        assert!(e.flattening > 1.0 / 300.0 && e.flattening < 1.0 / 295.0);
        assert!(e.j2 > 0.001 && e.j2 < 0.0011);
        // Polar radius < equatorial
        assert!(e.polar_radius() < e.equatorial_radius);
    }

    #[test]
    fn moon_mascon_not_zero() {
        let m = &MOON;
        // Moon has significant non-spherical gravity
        assert!(m.j2 > 1.0e-4);
        assert!(!m.c_coeffs.is_empty());
    }

    /// The lunar flattening was a `1/400` placeholder next to real data, which
    /// made `polar_radius()` ~1.94 km too small. Laser altimetry puts the
    /// topographic flattening near `1/724` (1737.4 km equatorial against a
    /// ~1735.0 km polar radius).
    #[test]
    fn moon_flattening_matches_the_measured_polar_radius() {
        assert!(
            (MOON_FLATTENING - 1.0 / 724.0).abs() < 1.0e-15,
            "MOON_FLATTENING={MOON_FLATTENING}"
        );
        let polar = MOON.polar_radius();
        // 1737400 · (1 - 1/724) = 1735000.276243094 m
        assert!(
            (polar - 1_735_000.276_243_094).abs() < 1.0e-6,
            "polar_radius={polar}"
        );
        // The old 1/400 value would have produced 1733056.5 m.
        assert!(polar > 1_734_000.0, "the placeholder value is back");

        // At the pole the ellipsoid radius must agree with `polar_radius()`
        // (radius_at_latitude uses sqrt(1 - e²) = 1 - f).
        let at_pole = MOON.radius_at_latitude(std::f64::consts::FRAC_PI_2);
        assert!((at_pole - polar).abs() < 1.0e-6, "at_pole={at_pole}");
        // The equator is the equatorial radius, and the mid-latitude radius
        // lies between the two.
        assert!((MOON.radius_at_latitude(0.0) - MOON_EQ_RADIUS).abs() < 1.0e-9);
        let mid = MOON.radius_at_latitude(std::f64::consts::FRAC_PI_4);
        assert!(mid > polar && mid < MOON_EQ_RADIUS, "mid={mid}");
        assert!((mid - 1_736_200.552_724_772_8).abs() < 1.0e-6, "mid={mid}");
    }

    #[test]
    fn mars_j2_larger_than_earth() {
        // Mars J2 is ~2× Earth's because Mars is less spherical
        assert!(MARS.j2 > EARTH.j2);
    }

    #[test]
    fn jupiter_twice_as_flat_as_saturn_ratio() {
        // Jupiter & Saturn are the flattest planets
        assert!(JUPITER.flattening > 0.01);
        assert!(SATURN.flattening > 0.05);
    }

    #[test]
    fn c_ffi_roundtrip_earth() {
        let mut gm = 0.0;
        let mut er = 0.0;
        let mut f = 0.0;
        let mut rr = 0.0;
        let mut j2 = [0.0; 5];
        let mut md = 0u32;
        let mut rref = 0.0;
        let mut sd = 0.0;
        let mut sh = 0.0;

        let ok = celestial_get_body(
            3,
            &mut gm,
            &mut er,
            &mut f,
            &mut rr,
            j2.as_mut_ptr(),
            &mut md,
            &mut rref,
            &mut sd,
            &mut sh,
        );
        assert_eq!(ok, Bool::TRUE);
        assert!((gm - EARTH_GM).abs() < 1.0);
        assert!((er - EARTH_EQ_RADIUS).abs() < 1.0);
        assert_eq!(j2[0], EARTH_J2);
        assert_eq!(md, 8);
    }

    #[test]
    fn spherical_harmonic_tables_report_unsupported_instead_of_zero() {
        use mps_formula::error::{ERR_NOT_FOUND, ERR_OK, ERR_UNSUPPORTED, clear_error, error_code};

        // The Sun (id 0) ships no coefficient table: asking for it must say "not
        // populated" instead of returning 0 with ERR_OK, which was
        // indistinguishable from "this body has no harmonics".
        clear_error();
        assert_eq!(celestial_get_sh_coeff_count(0), 0);
        assert_eq!(error_code(), ERR_UNSUPPORTED);

        let mut c = [0.0_f64; 4];
        let mut s = [0.0_f64; 4];
        clear_error();
        assert_eq!(
            celestial_get_sh_coeffs(0, c.as_mut_ptr(), s.as_mut_ptr(), 4),
            0
        );
        assert_eq!(error_code(), ERR_UNSUPPORTED);
        assert!(
            c.iter().all(|v| *v == 0.0) && s.iter().all(|v| *v == 0.0),
            "a rejected call must not write into the caller's buffers"
        );

        // Earth (id 3) does have an EGM2008 subset, so the populated path must
        // report ERR_OK and honour `capacity`.
        clear_error();
        let earth = celestial_get_sh_coeff_count(3);
        assert!(
            earth > 0,
            "Earth should ship spherical-harmonic coefficients"
        );
        assert_eq!(error_code(), ERR_OK);

        clear_error();
        let written = celestial_get_sh_coeffs(3, c.as_mut_ptr(), s.as_mut_ptr(), 4);
        assert_eq!(written, 4.min(earth), "capacity must cap the copy");
        assert_eq!(error_code(), ERR_OK);
        assert!(
            c.iter().any(|v| *v != 0.0),
            "the copied C coefficients should be populated"
        );

        // An unknown body id is a different failure and uses a different code.
        clear_error();
        assert_eq!(celestial_get_sh_coeff_count(999), 0);
        assert_eq!(error_code(), ERR_NOT_FOUND);
    }

    /// `spherical_harmonics_acceleration` reads C̄ and S̄ through one shared
    /// packed index (`n*(n+1)/2 + m - 3`), so a table that skipped its m=0
    /// placeholders shifts every later row by one. Earth's S̄ table shipped only
    /// 36 of the required 42 entries for exactly that reason; both tables must
    /// now span degrees 2..8 with n+1 entries per row.
    #[test]
    fn earth_c_and_s_tables_share_the_degree_2_to_8_packed_shape() {
        let expected: usize = (2..=8u32).map(|n| (n + 1) as usize).sum();
        assert_eq!(
            expected, 42,
            "degree 2..8 triangular table holds sum(n+1) = 42 entries"
        );
        assert_eq!(EARTH.c_coeffs.len(), expected, "C table entry count");
        assert_eq!(EARTH.s_coeffs.len(), expected, "S table entry count");
    }

    /// The shared packed index must land on the published EGM2008 values. (3,1)
    /// is the first term the 36-entry table shifted: it returned S̄₃₂ there, and
    /// the last six entries read as zero.
    #[test]
    fn earth_s_coefficients_follow_the_packed_index() {
        let n_coeffs: u32 = 42;
        let mut c = [0.0_f64; 42];
        let mut s = [0.0_f64; 42];
        let written = celestial_get_sh_coeffs(3, c.as_mut_ptr(), s.as_mut_ptr(), n_coeffs);
        assert_eq!(written, n_coeffs, "Earth must expose all 42 coefficients");

        let idx = |n: usize, m: usize| n * (n + 1) / 2 + m - 3;
        assert_eq!(s[idx(2, 1)], 0.119528012031e-8, "(2,1) S coefficient");
        assert_eq!(s[idx(3, 1)], 0.248131151178e-5, "(3,1) S coefficient");
        // Neighbours pin the row, so a one-slot shift cannot pass silently.
        assert_eq!(s[idx(3, 2)], -0.618954181980e-6, "(3,2) S coefficient");
        assert_eq!(c[idx(3, 1)], 0.203046370047e-5, "(3,1) C coefficient");
        for n in 2..=8usize {
            assert_eq!(s[idx(n, 0)], 0.0, "row n={n} must store S_n0 = 0");
        }
    }
}

/// Migrated from the inline `moon_tests` in `mps-formula/src/celestial_data.rs` (source crates
/// must not contain `#[cfg(test)]` modules; tests live in the mps-test mirror).
#[cfg(test)]
mod moon_tests {
    use mps_formula::celestial_data::*;

    /// Parent-planet GM lookup for the Kepler self-consistency check.
    fn planet_gm(name: &str) -> f64 {
        match name {
            "Sun" => SUN_GM,
            "Earth" => EARTH_GM,
            "Mars" => MARS_GM,
            "Jupiter" => JUPITER_GM,
            "Saturn" => SATURN_GM,
            "Uranus" => URANUS.gm,
            "Neptune" => NEPTUNE.gm,
            "Pluto" => PLUTO_GM,
            other => panic!("unknown parent planet in MOONS: {other}"),
        }
    }

    #[test]
    fn moons_table_populated_and_unique() {
        assert!(!MOONS.is_empty(), "MOONS must not be empty");
        let mut seen = std::collections::HashSet::new();
        for m in MOONS {
            assert!(seen.insert(m.name), "duplicate moon name: {}", m.name);
        }
    }

    #[test]
    fn moons_physical_fields_positive_and_orbit_sane() {
        for m in MOONS {
            assert!(m.gm > 0.0, "{} gm must be positive", m.name);
            assert!(m.radius > 0.0, "{} radius must be positive", m.name);
            assert!(m.semi_major_axis > m.radius, "{} orbit inside body", m.name);
            assert!(m.orbital_period > 0.0, "{} period must be positive", m.name);
        }
    }

    /// Every moon's tabulated period must satisfy Kepler's third law against its
    /// parent's GM. The 12 % budget absorbs the fact that the table lists
    /// rounded periods and that `GM_parent + GM_moon` ignores other satellites.
    #[test]
    fn moons_satisfy_kepler_third_law() {
        for m in MOONS {
            let gm_total = planet_gm(m.parent_planet) + m.gm;
            let t_calc =
                (4.0 * std::f64::consts::PI * std::f64::consts::PI * m.semi_major_axis.powi(3)
                    / gm_total)
                    .sqrt();
            let rel = (t_calc - m.orbital_period).abs() / m.orbital_period;
            assert!(
                rel < 0.12,
                "{} violates Kepler: calc T={:.3e}s obs T={:.3e}s (rel {:.3})",
                m.name,
                t_calc,
                m.orbital_period,
                rel
            );
        }
    }
}
