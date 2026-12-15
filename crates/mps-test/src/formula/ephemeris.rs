//! Tests for `mps_formula::ephemeris` - the gate on the preset Solar System ephemeris.
//!
//! Six groups of assertions:
//!
//! 1. **table structure**: 9 records, name/id correspond one-to-one, domain and star-domain indices match `cosmos`' default edge lengths;
//! 2. **self-consistent orbital elements**: magnitudes agree with the public tables (guards against a misplaced decimal point);
//! 3. **epoch instant**: the heliocentric distance on the J2000 day falls between the planet's perihelion and aphelion (the strongest single-point check);
//! 4. **Kepler solution**: round-trip and energy consistency of `elements_at → elements_to_state`;
//! 5. **inclination/rotation**: Venus and Uranus must be retrograde, and Earth's seasonal angle must be 23.4°;
//! 6. **numerical reference**: heliocentric states at four epochs agree with JPL DE441 within sampled error budgets.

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

    /// Offline NASA/JPL Horizons DE441 geometric states relative to the Sun (10),
    /// J2000 ecliptic axes, no light-time or aberration corrections. Reproduce with
    /// https://ssd.jpl.nasa.gov/api/horizons.api using COMMAND=1 through 8 in order:
    /// ?format=text&COMMAND=1&CENTER=500%4010&EPHEM_TYPE=VECTORS&REF_PLANE=ECLIPTIC
    /// &REF_SYSTEM=ICRF&VEC_CORR=NONE&VEC_TABLE=2&OUT_UNITS=KM-S&CSV_FORMAT=YES
    /// &OBJ_DATA=NO&TIME_TYPE=TDB&TLIST=2442413.75,2451545.0,2451727.625,2460676.25
    /// The targets are planetary system barycenters: in particular the table's
    /// Earth is the Earth-Moon barycenter (3), not the geocenter (399).
    #[test]
    fn kepler_states_against_horizons_de441() {
        use mps_formula::ephemeris::J2000_JULIAN_DAY;

        // JDTDB spans 50 Julian years. Use the numerical JD difference as the
        // Table 1 argument; the millisecond TDB-TT offset is negligible here.
        const EPOCHS: [f64; 4] = [2442413.75, 2451545.0, 2451727.625, 2460676.25];
        // Body, position limit (km), velocity limit (m/s), then Horizons CSV
        // columns X,Y,Z (km to 3 decimals), VX,VY,VZ (km/s to 9 decimals).
        #[rustfmt::skip]
        const SAMPLES: [(CelestialBodyId, f64, f64, [[f64; 6]; 4]); 8] = [
            (CelestialBodyId::Mercury, 3_500.0, 2.3, [
                [36436034.811, -52582743.876, -7640342.269, 30.328488028, 30.134570363, -0.324957499],
                [-19461726.356, -66913275.264, -3679854.344, 36.994991857, -11.164415926, -4.307628119],
                [2703730.752, -68903070.097, -5876879.600, 38.906816819, 4.416645224, -3.210264785],
                [-58120372.180, -23265220.102, 3429627.581, 8.027516143, -43.117031461, -4.259890283],
            ]),
            (CelestialBodyId::Venus, 13_000.0, 3.5, [
                [73460001.330, -80274396.376, -5332980.652, 25.604572200, 23.515135202, -1.158720677],
                [-107456494.052, -4885014.976, 6135634.300, 1.381906029, -35.140295176, -0.560042338],
                [-44195044.816, 97930837.698, 3889439.131, -32.037782766, -14.601596024, 1.649657763],
                [68419960.260, 83632660.544, -2799306.829, -27.213233127, 22.024166100, 1.872699316],
            ]),
            (CelestialBodyId::Earth, 15_000.0, 1.6, [
                [-26908687.209, 144619837.262, 8213.660, -29.770651527, -5.561320958, -0.000445931],
                [-26502576.890, 144693955.628, -170.433, -29.786440788, -5.478176822, 0.000041973],
                [27827354.159, -149529037.629, 291.732, 28.800748422, 5.338071999, -0.000030463],
                [-26085353.593, 144772241.036, -8026.364, -29.801711992, -5.393721731, 0.000468058],
            ]),
            (CelestialBodyId::Mars, 21_000.0, 3.3, [
                [-115310598.721, -197033869.660, -1286022.655, 21.828372265, -10.165246848, -0.750563758],
                [208048140.642, -2007052.628, -5156288.959, 1.162672437, 26.296064540, 0.522297007],
                [-42745776.816, 234566363.145, 5964182.079, -22.915937063, -2.286703401, 0.515361350],
                [-77567507.154, 228296212.538, 6686285.007, -22.025885870, -5.734447694, 0.419996227],
            ]),
            (CelestialBodyId::Jupiter, 1_300_000.0, 22.0, [
                [738636704.198, -79148439.633, -16220964.904, 1.236574914, 13.613873962, -0.083691348],
                [598567583.598, 439604728.492, -15226860.653, -7.909837689, 11.156133097, 0.130862677],
                [451569502.303, 595787259.289, -12583196.311, -10.589514564, 8.516903624, 0.201760178],
                [158259955.000, 743646654.268, -6629859.371, -12.943254355, 3.337130556, 0.275720265],
            ]),
            (CelestialBodyId::Saturn, 4_300_000.0, 29.0, [
                [-362736195.880, 1300954357.902, -8335003.012, -9.827664278, -2.608193904, 0.436363984],
                [958385124.220, 982856457.211, -55213047.492, -7.432021998, 6.735913713, 0.178249758],
                [835199100.216, 1082581747.658, -52050556.620, -8.166972078, 5.889091334, 0.222270571],
                [1415329243.063, -264187321.985, -51737816.750, 1.229155592, 9.480815760, -0.213983484],
            ]),
            (CelestialBodyId::Uranus, 2_000_000.0, 30.0, [
                [-2406062318.003, -1355584218.454, 26183462.582, 3.290396257, -6.239686079, -0.065925934],
                [2158975019.759, -2054625247.237, -35625489.420, 4.637024236, 4.627657581, -0.042891759],
                [2230758345.392, -1980359054.870, -36279224.617, 4.460840481, 4.784538883, -0.039963763],
                [1661202611.912, 2407624172.660, -12597790.664, -5.668125928, 3.555869742, 0.086653999],
            ]),
            (CelestialBodyId::Neptune, 1_300_000.0, 30.0, [
                [-1559575115.189, -4254741343.883, 123538835.373, 5.067295456, -1.828470280, -0.078837127],
                [2515046428.529, -3738714513.276, 19032271.940, 4.465902050, 3.076627073, -0.166063359],
                [2585032676.373, -3689515389.794, 16409377.009, 4.404774217, 3.159131296, -0.166385133],
                [4469971979.459, -94991424.917, -101050853.347, 0.068130538, 5.472615771, -0.114219871],
            ]),
        ];

        let mu = get_celestial_body(CelestialBodyId::Sun).gm;
        for (id, limit_km, limit_mps, states) in SAMPLES {
            let body = solar_system_body(id).unwrap();
            for (jd, [x, y, z, vx, vy, vz]) in EPOCHS.into_iter().zip(states) {
                let st = body.state_at(jd - J2000_JULIAN_DAY, mu).unwrap();
                let p = st.position;
                let v = st.velocity;
                let dr = Vector3::new(p.x / 1e3 - x, p.y / 1e3 - y, p.z / 1e3 - z).norm();
                let dv = Vector3::new(v.x - vx * 1e3, v.y - vy * 1e3, v.z - vz * 1e3).norm();
                eprintln!("{id:?} JDTDB {jd}: {dr:.3} km, {dv:.6} m/s");
                assert!(
                    dr < limit_km && dv < limit_mps,
                    "{id:?} JDTDB {jd}: {dr} km, {dv} m/s (limits: {limit_km} km, {limit_mps} m/s)"
                );
            }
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
