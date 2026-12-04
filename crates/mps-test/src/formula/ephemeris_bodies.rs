//! Tests for `mps_formula::ephemeris_bodies` - the gate on the moon and dwarf-planet preset data.
//!
//! Four groups of assertions:
//!
//! 1. **Kepler's third law** checks every moon orbit (this is the criterion that caught 6 mistyped periods);
//! 2. the sign of **retrograde bodies** (Triton) is consistent with the inclination;
//! 3. **tidal locking**: a moon's rotation period should equal its orbital period;
//! 4. the orbital and rotational magnitudes of **dwarf planets** are reasonable.

mod tests {
    use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
    use mps_formula::ephemeris_bodies::{
        DWARF_PLANETS, ORBITERS, dwarf_planet_by_name, orbiter_by_name, orbiters_of,
    };

    /// `GM` of the parent body.
    fn parent_gm(name: &str) -> Option<f64> {
        Some(match name {
            "Earth" => get_celestial_body(CelestialBodyId::Earth).gm,
            "Mars" => get_celestial_body(CelestialBodyId::Mars).gm,
            "Jupiter" => get_celestial_body(CelestialBodyId::Jupiter).gm,
            "Saturn" => get_celestial_body(CelestialBodyId::Saturn).gm,
            "Uranus" => get_celestial_body(CelestialBodyId::Uranus).gm,
            "Neptune" => get_celestial_body(CelestialBodyId::Neptune).gm,
            // Pluto is not in `CelestialBodyId`, so use the JPL SBDB GM.
            "Pluto" => 8.71e11,
            _ => return None,
        })
    }

    /// **Kepler's third law**: `a³ = GM·T²/4π²`.
    ///
    /// During development this criterion caught 6 moons with mistyped periods (deviation ~15.7%, and the same constant,
    /// showing it had been copied wholesale from elsewhere). Looking only at "the period is tens of thousands of seconds" cannot find it.
    ///
    /// 1% tolerance: the table values are averages (eccentricity makes the instantaneous period oscillate around the mean),
    /// and `a` and `T` come from different sources with their own rounding.
    #[test]
    fn satellite_orbits_satisfy_keplers_third_law() {
        let mut checked = 0;
        for m in ORBITERS {
            let Some(gm) = parent_gm(m.parent_name) else {
                continue;
            };
            let t = m.period();
            let a_calc = (gm * t * t / (4.0 * std::f64::consts::PI * std::f64::consts::PI)).cbrt();
            let rel = (a_calc - m.semi_major_axis).abs() / m.semi_major_axis;
            // Moon of a binary system (Charon orbits the Pluto-Charon barycentre, not Pluto's centre)
            // so the "orbits the parent's centre" formula is necessarily off by a few percent. Allowed, but noted.
            let tol = if m.name == "Charon" { 0.05 } else { 0.01 };
            assert!(
                rel < tol,
                "{}: Kepler's third law gives a={a_calc:.4e} m but the table says \
                 {:.4e} m (relative difference {rel:.3e}). A wrong orbital period or a \
                 wrong parent GM shows up here.",
                m.name,
                m.semi_major_axis
            );
            checked += 1;
        }
        assert_eq!(
            checked,
            ORBITERS.len(),
            "every orbiter must have a known parent"
        );
    }

    /// Retrograde bodies: Triton is the only large retrograde moon in the Solar System.
    #[test]
    fn retrograde_bodies_are_flagged_consistently() {
        let triton = orbiter_by_name("Triton").expect("Triton");
        assert!(
            triton.retrograde(),
            "Triton orbits retrograde; its period must be negative"
        );
        assert!(
            triton.orbital_inclination_deg > 90.0,
            "Triton's inclination (156.885°) is > 90°, consistent with retrograde; got {}",
            triton.orbital_inclination_deg
        );
        assert!(
            triton.sidereal_rotation_period_s < 0.0,
            "Triton is tidally locked AND retrograde, so its spin period is negative too"
        );
        assert!(
            triton.rotation_rate() < 0.0,
            "a negative period must give a negative angular velocity"
        );

        // No other moon is retrograde.
        for m in ORBITERS.iter().filter(|m| m.name != "Triton") {
            assert!(
                !m.retrograde(),
                "{} has a negative orbital period but is not a known retrograde moon",
                m.name
            );
        }
    }

    /// Tidal locking: rotation period == orbital period (signs agree too).
    ///
    /// The exceptions are Nereid (non-synchronous rotation) and Iapetus (partially locked).
    #[test]
    fn tidally_locked_moons_rotate_once_per_orbit() {
        const EXCEPTIONS: &[&str] = &["Nereid", "Iapetus"];
        for m in ORBITERS {
            if EXCEPTIONS.contains(&m.name) {
                continue;
            }
            assert_eq!(
                m.sidereal_rotation_period_s.to_bits(),
                m.orbital_period.to_bits(),
                "{} is tidally locked: its spin period must equal its orbital period",
                m.name
            );
        }
        // Nereid really is non-synchronous (an independent fact, not a transcription slip).
        let nereid = orbiter_by_name("Nereid").unwrap();
        assert_ne!(
            nereid.sidereal_rotation_period_s.to_bits(),
            nereid.orbital_period.to_bits(),
            "Nereid is not tidally locked"
        );
    }

    /// Name lookup and parent-child relations.
    #[test]
    fn name_lookup_and_parentage() {
        assert_eq!(orbiter_by_name("titan").map(|m| m.name), Some("Titan"));
        assert!(orbiter_by_name("Nibiru").is_none());

        let jupiters: Vec<&str> = orbiters_of("Jupiter").map(|m| m.name).collect();
        assert!(jupiters.contains(&"Io"));
        assert!(jupiters.contains(&"Europa"));
        assert!(jupiters.contains(&"Ganymede"));
        assert!(jupiters.contains(&"Callisto"));
        assert_eq!(jupiters.len(), 4, "the four Galilean satellites");

        let saturns: Vec<&str> = orbiters_of("Saturn").map(|m| m.name).collect();
        assert!(saturns.contains(&"Titan"));
        assert!(saturns.contains(&"Enceladus"));
        assert!(saturns.len() >= 6, "the principal Saturnian moons");

        // Every moon's parent must be a known name (guards against typos).
        for m in ORBITERS {
            assert!(
                parent_gm(m.parent_name).is_some(),
                "{} has an unknown parent {:?}",
                m.name,
                m.parent_name
            );
        }
    }

    /// Dwarf planets / asteroids: magnitudes and self-consistency.
    #[test]
    fn dwarf_planets_are_physically_plausible() {
        let sun = get_celestial_body(CelestialBodyId::Sun).gm;
        assert_eq!(DWARF_PLANETS.len(), 6);

        // Ceres is a main-belt body: semi-major axis ~2.77 au.
        let ceres = dwarf_planet_by_name("Ceres").expect("Ceres");
        let au = 1.495_978_707e11;
        assert!(
            (ceres.semi_major_axis / au - 2.77).abs() < 0.05,
            "Ceres orbits at 2.77 au; got {}",
            ceres.semi_major_axis / au
        );
        // Kepler's third law applies here too (`orbital_period` is around the Sun).
        let a_calc = (sun * ceres.orbital_period * ceres.orbital_period
            / (4.0 * std::f64::consts::PI * std::f64::consts::PI))
            .cbrt();
        let rel = (a_calc - ceres.semi_major_axis).abs() / ceres.semi_major_axis;
        assert!(rel < 0.01, "Ceres: Kepler's third law mismatch {rel:.3e}");

        // Pluto: 119.5° inclination + retrograde rotation (tidally locked with Charon).
        let pluto = dwarf_planet_by_name("Pluto").expect("Pluto");
        assert!(pluto.obliquity_deg > 90.0, "Pluto is nearly upside down");
        assert!(
            pluto.sidereal_rotation_period_s < 0.0,
            "Pluto's spin period is negative, consistent with its 119.5° tilt"
        );

        // Every dwarf planet's rotation period must be finite and non-zero.
        for d in DWARF_PLANETS {
            assert!(d.rotation_rate().is_finite(), "{}", d.name);
            assert_ne!(d.rotation_rate(), 0.0, "{}", d.name);
            assert!(d.gm > 0.0 && d.radius > 0.0, "{}", d.name);
            assert_eq!(
                d.sector_index,
                (0, 0, 0),
                "{} is in the solar sector",
                d.name
            );
            assert_eq!(d.sector_edge_exp, 53, "{}", d.name);
        }
        assert!(dwarf_planet_by_name("Vesta").is_some());
        assert!(dwarf_planet_by_name("Eris").is_some());
        assert!(dwarf_planet_by_name("Nibiru").is_none());
    }

    /// Circular-orbit velocity helper: `v = sqrt(GM/a)`.
    #[test]
    fn circular_speed_helper_sanity() {
        let moon = orbiter_by_name("Moon").unwrap();
        let earth_gm = get_celestial_body(CelestialBodyId::Earth).gm;
        let v = moon.circular_speed_around(earth_gm).expect("speed");
        // The Moon's orbital velocity is ~1.022 km/s.
        assert!(
            (v - 1022.0).abs() < 10.0,
            "the Moon's orbital speed is ~1.022 km/s; got {v:.1} m/s"
        );
        // A body's own GM cannot be used as the parent GM (that is a 1/81 relation, a 9x velocity difference).
        assert!(moon.circular_speed_around(0.0).is_none());
        assert!(moon.circular_speed_around(-1.0).is_none());

        // Dwarf planets use the solar GM.
        let sun = get_celestial_body(CelestialBodyId::Sun).gm;
        let v_ceres = dwarf_planet_by_name("Ceres")
            .unwrap()
            .mean_speed(sun)
            .unwrap();
        // Ceres' orbital velocity is ~17.9 km/s.
        assert!(
            (v_ceres - 17_900.0).abs() < 500.0,
            "Ceres' orbital speed is ~17.9 km/s; got {:.0} m/s",
            v_ceres
        );
    }

    /// Pin the table shape at compile time.
    const _: () = {
        assert!(ORBITERS.len() == 22);
        assert!(DWARF_PLANETS.len() == 6);
    };
}
