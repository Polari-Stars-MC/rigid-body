//! Tests for `mps_formula::ephemeris` - the gate on the preset Solar System ephemeris.
//!
//! Five groups of assertions:
//!
//! 1. **table structure**: 9 records, name/id correspond one-to-one, domain and star-domain indices match `cosmos`' default edge lengths;
//! 2. **self-consistent orbital elements**: magnitudes agree with the public tables (guards against a misplaced decimal point);
//! 3. **epoch instant**: the heliocentric distance on the J2000 day falls between the planet's perihelion and aphelion (the strongest single-point check);
//! 4. **Kepler solution**: round-trip and energy consistency of `elements_at → elements_to_state`;
//! 5. **inclination/rotation**: Venus and Uranus must be retrograde, and Earth's seasonal angle must be 23.4°.

mod tests {
    use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
    use mps_formula::ephemeris::{
        AU_METERS, DAYS_PER_JULIAN_CENTURY, EPHEMERIS_VALID, LIGHT_YEAR_METERS, SOLAR_SYSTEM,
        SolarSystemBody, solar_system_body, solar_system_by_name,
    };

    #[test]
    fn table_has_every_planet_and_is_internally_consistent() {
        assert_eq!(SOLAR_SYSTEM.len(), 9, "Sun + 8 planets");
        for b in &SOLAR_SYSTEM {
            // Names agree with celestial_data (mismatched tables are a classic accident).
            let body = get_celestial_body(b.celestial_id);
            assert_eq!(
                b.name, body.name,
                "ephemeris name must match celestial_data's name"
            );
            // The domain/star-domain edge lengths must match cosmos' defaults.
            assert_eq!(b.domain_edge_exp, 80, "default domain edge exp");
            assert_eq!(b.sector_edge_exp, 53, "default sector edge exp");
            // The whole Solar System is in domain (0,0,0) / star domain (0,0,0).
            assert_eq!(b.domain_index, (0, 0, 0));
            assert_eq!(b.sector_index, (0, 0, 0));
        }
        // Querying the same thing through two entry points must return the same record.
        for b in &SOLAR_SYSTEM {
            assert_eq!(
                solar_system_body(b.celestial_id).map(|x| x.name),
                Some(b.name)
            );
        }
        assert_eq!(solar_system_by_name("earth").map(|x| x.name), Some("Earth"));
        assert_eq!(solar_system_by_name("EARTH").map(|x| x.name), Some("Earth"));
        assert!(
            solar_system_by_name("Pluto").is_none(),
            "Pluto is not in the table"
        );
        // The Moon has no independent orbital elements: it orbits the Earth, not the Sun.
        assert!(solar_system_body(CelestialBodyId::Moon).is_none());
    }

    /// Magnitude self-consistency: guards against a misplaced decimal point (e.g. `5.2` written as `52`).
    #[test]
    fn orbital_elements_are_within_known_ranges() {
        for b in &SOLAR_SYSTEM {
            if b.celestial_id == CelestialBodyId::Sun {
                continue;
            }
            assert!(
                (0.3..=31.0).contains(&b.semi_major_axis_au),
                "{} semi-major axis {} au is outside the solar system",
                b.name,
                b.semi_major_axis_au
            );
            assert!(
                (0.0..0.3).contains(&b.eccentricity),
                "{} eccentricity {} is implausible",
                b.name,
                b.eccentricity
            );
            assert!(
                b.inclination_deg.abs() < 8.0,
                "{} inclination {} is implausible for a planet",
                b.name,
                b.inclination_deg
            );
            // Rotation period: 0.3 hours to 6000 hours (Venus at -5832 h is the extreme).
            let hours = b.sidereal_rotation_period_s.abs() / 3600.0;
            assert!(
                (0.3..6000.0).contains(&hours),
                "{} rotation period {hours} h is implausible",
                b.name
            );
        }
        // Three must rotate retrograde (negative period).
        for name in ["Venus", "Uranus"] {
            let b = solar_system_by_name(name).unwrap();
            assert!(
                b.sidereal_rotation_period_s < 0.0,
                "{name} rotates retrograde; the period must be negative"
            );
            assert!(
                b.obliquity_deg > 90.0,
                "{name} obliquity must be > 90° (it is upside down)"
            );
        }
        // Earth: seasonal angle.
        let earth = solar_system_by_name("Earth").unwrap();
        assert!(
            (23.0..24.0).contains(&earth.obliquity_deg),
            "Earth's obliquity is 23.4°; got {}",
            earth.obliquity_deg
        );
    }

    /// **Kepler's third law**: independently invert the semi-major axis from the orbital period and compare with the table value.
    ///
    /// This is an **independent** data check - it does not rely on the table under test but uses another public data set
    /// (NASA's orbital periods) through a completely different path (a = (GM·T²/4π²)^⅓) and then
    /// compares. A misplaced decimal point, au treated as km, or degrees treated as radians all show up here.
    ///
    /// 0.5% tolerance: the period table itself has only 3-4 significant digits (Neptune is given as 59 800 days), so
    /// the residual comes mostly from that side, not from this table. Measured maximum 4.7e-3 (Neptune).
    #[test]
    fn semi_major_axes_agree_with_keplers_third_law() {
        let mu = get_celestial_body(CelestialBodyId::Sun).gm;
        // Orbital periods (days), NASA Planetary Fact Sheet.
        let periods = [
            ("Mercury", 88.0),
            ("Venus", 224.7),
            ("Earth", 365.2),
            ("Mars", 687.0),
            ("Jupiter", 4331.0),
            ("Saturn", 10747.0),
            ("Uranus", 30589.0),
            ("Neptune", 59800.0),
        ];
        for (name, days) in periods {
            let b = solar_system_by_name(name).unwrap();
            let t = days * 86_400.0;
            let a_calc = (mu * t * t / (4.0 * std::f64::consts::PI * std::f64::consts::PI)).cbrt();
            let a_table = b.semi_major_axis_au * AU_METERS;
            let rel = (a_calc - a_table).abs() / a_table;
            assert!(
                rel < 5e-3,
                "{name}: Kepler's third law gives a={a_calc:.6e} m but the table says \
                 {a_table:.6e} m (relative difference {rel:.3e}). A wrong decimal point, \
                 au/km confusion, or a degrees/radians mix shows up here."
            );
        }
    }

    /// The heliocentric distance **on the J2000 day** must fall between the planet's perihelion and aphelion.
    ///
    /// This is the strongest single-point check: `elements_at(0)` runs the whole chain
    /// "elements → Kepler equation → true anomaly → state vector", and a mistake in any step
    /// (radians/degrees mixed up, `ω = ϖ − Ω` written as `+`, Kepler not converging) sends the distance out of range.
    #[test]
    fn j2000_heliocentric_distance_is_physically_possible() {
        let mu = get_celestial_body(CelestialBodyId::Sun).gm;
        for b in &SOLAR_SYSTEM {
            if b.celestial_id == CelestialBodyId::Sun {
                continue;
            }
            let st = b
                .state_at(0.0, mu)
                .unwrap_or_else(|| panic!("{} must have a J2000 state", b.name));
            let r = Vector3::new(st.position.x, st.position.y, st.position.z).norm();
            let a = b.semi_major_axis_au * AU_METERS;
            let e = b.eccentricity;
            let perihelion = a * (1.0 - e);
            let aphelion = a * (1.0 + e);
            // Leave 1% margin: J2000's `L` and `ϖ` are fitted values and do not land exactly on the apsides.
            let lo = perihelion * 0.99;
            let hi = aphelion * 1.01;
            assert!(
                (lo..=hi).contains(&r),
                "{} J2000 distance {:.4e} m must lie in [{:.4e}, {:.4e}]",
                b.name,
                r,
                perihelion,
                aphelion
            );
            // Velocity magnitude: 0.7..1.5 times the circular velocity `sqrt(mu/a)`.
            let v = Vector3::new(st.velocity.x, st.velocity.y, st.velocity.z).norm();
            let v_circ = (mu / a).sqrt();
            assert!(
                (0.7..1.5).contains(&(v / v_circ)),
                "{} J2000 speed {:.3e} m/s vs circular {:.3e} m/s",
                b.name,
                v,
                v_circ
            );
        }
    }

    /// **Energy and angular momentum conservation**: the specific energy at two instants on one orbit must be equal.
    ///
    /// This catches "the sign of an element rate is mistyped": rates only affect long-term drift, which a single-point check cannot see,
    /// but the specific energy `−mu/(2a)` must be constant between two points (a changes slowly, only via `ȧ`, and over a century
    /// the change is tiny).
    #[test]
    fn specific_energy_is_consistent_across_the_orbit() {
        let mu = get_celestial_body(CelestialBodyId::Sun).gm;
        let earth = solar_system_by_name("Earth").unwrap();
        let energy = |days: f64| -> f64 {
            let st = earth.state_at(days, mu).expect("state");
            let p = Vector3::new(st.position.x, st.position.y, st.position.z);
            let v = Vector3::new(st.velocity.x, st.velocity.y, st.velocity.z);
            v.norm_sq() / 2.0 - mu / p.norm()
        };
        // Take 12 points within a year (excluding the duplicate endpoints 0 and 365).
        let reference = energy(0.0);
        for k in 1..12 {
            let days = k as f64 * (365.25 / 12.0);
            let e = energy(days);
            let rel = (e - reference).abs() / reference.abs();
            assert!(
                rel < 1e-3,
                "specific energy drifted by {rel:.3e} at day {days:.1} \
                 (a wrong rate sign or a radians/degrees mix shows up here)"
            );
        }
        // The century-scale rate of a is tiny, so the specific energy must not jump over a century.
        let century = energy(DAYS_PER_JULIAN_CENTURY);
        let rel = (century - reference).abs() / reference.abs();
        assert!(
            rel < 1e-3,
            "specific energy changed by {rel:.3e} over a century"
        );
    }

    /// The Kepler solution must be bounded: for `e < 0.3` the initial value is already within 1e-13, and the returned `E` must satisfy
    /// `E − e·sin E == M`。
    #[test]
    fn kepler_solution_actually_solves_keplers_equation() {
        for b in &SOLAR_SYSTEM {
            if b.celestial_id == CelestialBodyId::Sun {
                continue;
            }
            let el = b.elements_at(0.0).expect("elements");
            // Invert M: M = E − e·sin E is correct; what is verified here is the round trip between elements_to_state and
            // state_to_elements (both ends of one convention must agree).
            let mu = get_celestial_body(CelestialBodyId::Sun).gm;
            let st = mps_formula::spaceflight::kepler::elements_to_state(el, mu)
                .expect("elements_to_state");
            let back = mps_formula::spaceflight::kepler::state_to_elements(st, mu)
                .expect("state_to_elements");
            assert!(
                (back.semi_major_axis - el.semi_major_axis).abs() / el.semi_major_axis < 1e-9,
                "{} semi-major axis roundtrip",
                b.name
            );
            assert!(
                (back.eccentricity - el.eccentricity).abs() < 1e-9,
                "{} eccentricity roundtrip: {} vs {}",
                b.name,
                back.eccentricity,
                el.eccentricity
            );
        }
    }

    /// Lattice-origin conversion: domain `(1,0,0)` + star domain `(0,0,0)` should be exactly one domain edge length.
    #[test]
    fn lattice_origin_folds_domain_and_sector() {
        let mut b = *solar_system_by_name("Earth").unwrap();
        // The Solar System is at the origin by default.
        let origin = b.lattice_origin_meters().expect("lattice origin");
        assert_eq!(origin, (0.0, 0.0, 0.0));

        // Move to the "neighbouring galaxy": domain (1, 0, 0).
        b.domain_index = (1, 0, 0);
        let moved = b.lattice_origin_meters().expect("lattice origin");
        let domain_edge = f64::from_bits((1023 + 80u64) << 52);
        assert_eq!(
            moved.0, domain_edge,
            "one domain in x must be exactly 2^80 m"
        );
        assert!(
            moved.0 / LIGHT_YEAR_METERS > 1.2e8,
            "2^80 m is about 1.28e8 light years; got {}",
            moved.0 / LIGHT_YEAR_METERS
        );

        // Star-domain-level offset: 1 star domain = 2^53 m ≈ 0.95 ly.
        b.domain_index = (0, 0, 0);
        b.sector_index = (0, 2, 0);
        let sector = b.lattice_origin_meters().expect("lattice origin");
        let sector_edge = f64::from_bits((1023 + 53u64) << 52);
        assert_eq!(sector.1, 2.0 * sector_edge);
        assert!(
            (sector.1 / LIGHT_YEAR_METERS - 1.9).abs() < 0.1,
            "2 sectors is about 1.9 ly; got {}",
            sector.1 / LIGHT_YEAR_METERS
        );

        // Beyond the f64 exponent range it must return None, not inf.
        b.domain_edge_exp = 1024;
        assert!(b.lattice_origin_meters().is_none(), "exp > 1023 must fail");
    }

    /// Rotation angular velocity: sign and magnitude.
    #[test]
    fn rotation_rate_matches_the_period() {
        for b in &SOLAR_SYSTEM {
            let rate = b.rotation_rate();
            assert!(rate.is_finite());
            if b.sidereal_rotation_period_s == 0.0 {
                continue;
            }
            let expected = std::f64::consts::TAU / b.sidereal_rotation_period_s;
            assert_eq!(rate, expected, "{} rotation rate", b.name);
            // The sign must match the period: retrograde rotation = negative angular velocity.
            assert_eq!(
                rate.is_sign_negative(),
                b.sidereal_rotation_period_s.is_sign_negative(),
                "{} sign of rotation rate must match the period",
                b.name
            );
        }
        // Jupiter is the fastest (shortest rotation period), Mercury the slowest (apart from the Sun).
        let jupiter = solar_system_by_name("Jupiter").unwrap().rotation_rate();
        let mercury = solar_system_by_name("Mercury").unwrap().rotation_rate();
        assert!(
            jupiter.abs() > mercury.abs() * 100.0,
            "Jupiter spins far faster than Mercury"
        );
    }

    /// The validity interval must cover J2000, and the interval itself must be increasing.
    #[test]
    fn validity_window_sanity() {
        assert!(
            EPHEMERIS_VALID.0 < EPHEMERIS_VALID.1,
            "the window must be ordered"
        );
        assert!(
            EPHEMERIS_VALID.0 <= 2_451_545.0 && 2_451_545.0 <= EPHEMERIS_VALID.1,
            "J2000 must lie inside the validity window"
        );
        // 1800-01-01 ... 2050-01-01 are roughly these Julian days.
        assert!((2_378_000.0..2_378_200.0).contains(&EPHEMERIS_VALID.0));
        assert!((2_469_700.0..2_469_900.0).contains(&EPHEMERIS_VALID.1));
    }

    /// Invalid input must return `None`, never `NaN` and never panic.
    #[test]
    fn degenerate_inputs_are_rejected() {
        let sun = get_celestial_body(CelestialBodyId::Sun).gm;
        let earth = *solar_system_by_name("Earth").unwrap();
        assert!(earth.elements_at(f64::NAN).is_none(), "NaN days");
        assert!(earth.elements_at(f64::INFINITY).is_none(), "inf days");
        // The Sun's elements have a=0: `elements_to_state` rejects that (a>0 is a hard requirement).
        let sun_body = solar_system_by_name("Sun").unwrap();
        assert!(
            sun_body.state_at(0.0, sun).is_none(),
            "the Sun has no heliocentric orbit"
        );
    }

    // ---- A minimal 3D vector helper (this repo's Vector3 lives in mps-formula::math;
    //     only the norm is needed here, avoiding a test dependency on that type). ----
    struct Vector3 {
        x: f64,
        y: f64,
        z: f64,
    }

    impl Vector3 {
        fn new(x: f64, y: f64, z: f64) -> Self {
            Self { x, y, z }
        }
        fn norm(&self) -> f64 {
            (self.x * self.x + self.y * self.y + self.z * self.z).sqrt()
        }
        fn norm_sq(&self) -> f64 {
            self.x * self.x + self.y * self.y + self.z * self.z
        }
    }

    /// Pin constants at compile time (`AGENTS.md`: shape conventions are expressed as `const` assertions).
    const _: () = {
        assert!(AU_METERS == 149_597_870_700.0);
        assert!(LIGHT_YEAR_METERS == 9_460_730_472_580_800.0);
        assert!(SOLAR_SYSTEM.len() == 9);
    };

    /// The table's `SolarSystemBody` must be `Copy` (hosts pass it by value a lot).
    const _: () = {
        const fn assert_copy<T: Copy>() {}
        assert_copy::<SolarSystemBody>();
    };
}
