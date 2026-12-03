//! Tests for `mps_formula::stellar_bodies` - the gate on stellar gravity sources.
//!
//! Five groups of assertions:
//!
//! 1. **GM conversion** agrees with the independent formula `M·M☉·G` (the two paths cross-check each other);
//! 2. **surface gravity `GM/R²`** falls in the physical range for stars (the strongest overall check);
//! 3. **radius** scales with the solar radius and has the right magnitude;
//! 4. **J2..J6 are all 0** and the spherical harmonics are empty ("not measured" rather than "measured as 0");
//! 5. **the query entry points** align with the catalog order.

mod tests {
    use mps_formula::celestial_data::{CelestialBodyId, SUN_EQ_RADIUS, SUN_GM, get_celestial_body};
    use mps_formula::galaxy_data::NEARBY_STARS;
    use mps_formula::stellar_bodies::{
        body_from_star, rotation_rate_from_period_days, stellar_bodies, stellar_body,
        stellar_body_at,
    };

    /// Solar mass (kg), IAU nominal value.
    const SOLAR_MASS_KG: f64 = 1.988_92e30;
    /// Newtonian gravitational constant (CODATA 2018).
    const G: f64 = 6.674_30e-11;

    /// `GM = mass_solar × SUN_GM` must agree with `M × G`.
    ///
    /// The two paths use **different constants** (`SUN_GM` is an observed value, `M☉`/`G` are defined values);
    /// their residual reflects the historical version of the solar-mass calibration, about 2.6e-4. A tolerance of 1e-3 is enough
    /// to catch magnitude errors like "using `mass_solar` as if it were kg".
    #[test]
    fn gm_matches_the_independent_mass_times_g_path() {
        for s in NEARBY_STARS {
            let b = body_from_star(s);
            let direct = s.mass_solar * SOLAR_MASS_KG * G;
            let rel = (b.gm - direct).abs() / direct;
            assert!(
                rel < 1e-3,
                "{}: GM={:.6e} vs M·G={:.6e} (rel {rel:.2e}). \
                 Treating mass_solar as kilograms, or mixing up M☉ and M_earth, shows up here.",
                s.name,
                b.gm,
                direct
            );
        }
    }

    /// **Surface gravity `g = GM/R²`** must fall in the physical range for stars.
    ///
    /// This is the strongest single-point check on the whole table: it simultaneously constrains `GM`, `R` and "this is a star".
    /// Physical magnitudes:
    ///
    /// | Type | g (m/s²) |
    /// | --- | --- |
    /// | Red dwarf (type M) | 1000–2500 |
    /// | Solar-like (type G) | 200–300 |
    /// | Subgiant/giant | 1–100 |
    /// | Supergiant | < 1 |
    ///
    /// The range is `0.1..=3000`: wide enough to admit supergiants, narrow enough to catch errors like "radius used as mass".
    #[test]
    fn surface_gravity_is_within_the_stellar_range() {
        for b in stellar_bodies() {
            assert!(b.equatorial_radius > 0.0, "{}: zero radius", b.name);
            let g = b.gm / (b.equatorial_radius * b.equatorial_radius);
            assert!(
                (0.1..=3000.0).contains(&g),
                "{}: surface gravity {g:.3} m/s² is outside the stellar range (0.1–3000)",
                b.name
            );
        }
        // Spot check: the Sun's g is 274 m/s²; solar-like stars should be at the same magnitude.
        let sun_g = SUN_GM / (SUN_EQ_RADIUS * SUN_EQ_RADIUS);
        assert!(
            (250.0..=300.0).contains(&sun_g),
            "the Sun's surface gravity is 274 m/s²; got {sun_g:.1}"
        );
        let alpha_cen_a = stellar_body("Alpha Centauri A").expect("Alpha Cen A");
        let g = alpha_cen_a.gm / (alpha_cen_a.equatorial_radius * alpha_cen_a.equatorial_radius);
        assert!(
            (150.0..=300.0).contains(&g),
            "Alpha Centauri A is a G2V star very much like the Sun; got g={g:.1} m/s²"
        );
        // Red dwarfs have higher gravity than the Sun (much smaller radius).
        let proxima = stellar_body("Proxima Centauri").expect("Proxima");
        let g_red = proxima.gm / (proxima.equatorial_radius * proxima.equatorial_radius);
        assert!(
            g_red > 5.0 * sun_g,
            "M dwarfs have much higher surface gravity than the Sun; got {g_red:.0} vs {sun_g:.0}"
        );
    }

    /// Radii scale with the solar radius and have the right magnitude.
    #[test]
    fn radii_scale_with_the_solar_radius() {
        for (b, s) in stellar_bodies().iter().zip(NEARBY_STARS.iter()) {
            let want = s.radius_solar * SUN_EQ_RADIUS;
            assert_eq!(
                b.equatorial_radius.to_bits(),
                want.to_bits(),
                "{}: radius must be radius_solar × SUN_EQ_RADIUS",
                b.name
            );
            assert_eq!(b.ref_radius.to_bits(), want.to_bits(), "{}", b.name);
        }
        // The solar radius itself is 6.957e8 m.
        assert!(
            (6.9e8..=7.0e8).contains(&SUN_EQ_RADIUS),
            "the solar radius is 6.957e8 m; got {SUN_EQ_RADIUS:.4e}"
        );
        // A giant (Arcturus) should have a radius far larger than the Sun.
        let arcturus = stellar_body("Arcturus").expect("Arcturus");
        assert!(
            arcturus.equatorial_radius > 20.0 * SUN_EQ_RADIUS,
            "Arcturus is a giant (~25 R☉); got {:.1} R☉",
            arcturus.equatorial_radius / SUN_EQ_RADIUS
        );
    }

    /// J2..J6 and the spherical harmonics being all 0 = **not measured**, not "measured as 0".
    ///
    /// This is deliberate: inventing a J2 for a star would turn "stellar oblateness" into fake precision. When real measurements
    /// arrive, change `body_from_star` and this line goes red - that is exactly its purpose.
    #[test]
    fn higher_moments_are_explicitly_zero() {
        for b in stellar_bodies() {
            assert_eq!(b.j2, 0.0, "{}: J2 must be 0 (unmeasured)", b.name);
            assert_eq!(b.j3, 0.0, "{}", b.name);
            assert_eq!(b.j4, 0.0, "{}", b.name);
            assert_eq!(b.j5, 0.0, "{}", b.name);
            assert_eq!(b.j6, 0.0, "{}", b.name);
            assert_eq!(b.max_degree, 0, "{}: no spherical harmonics", b.name);
            assert!(b.c_coeffs.is_empty(), "{}", b.name);
            assert!(b.s_coeffs.is_empty(), "{}", b.name);
            // Stars have no atmosphere/radiation-pressure parameters.
            assert_eq!(b.surface_density, 0.0, "{}", b.name);
            assert_eq!(b.scale_height, 0.0, "{}", b.name);
            assert_eq!(b.solar_pressure_constant, 0.0, "{}", b.name);
            assert_eq!(b.flattening, 0.0, "{}", b.name);
        }
    }

    /// Rotation angular velocity: consistent with the period; invalid input returns 0 instead of NaN.
    #[test]
    fn rotation_rates_are_finite_and_consistent() {
        for (b, s) in stellar_bodies().iter().zip(NEARBY_STARS.iter()) {
            assert!(
                b.rotation_rate.is_finite(),
                "{}: rotation rate must be finite",
                b.name
            );
            assert!(
                b.rotation_rate > 0.0,
                "{}: all catalogued stars rotate",
                b.name
            );
            let want = std::f64::consts::TAU / (s.rotation_period_days * 86_400.0);
            assert!(
                (b.rotation_rate - want).abs() / want < 1e-12,
                "{}: rotation rate {:.6e} vs 2π/T {:.6e}",
                b.name,
                b.rotation_rate,
                want
            );
        }
        // Invalid period → 0 (not NaN).
        assert_eq!(rotation_rate_from_period_days(0.0), 0.0);
        assert_eq!(rotation_rate_from_period_days(-1.0), 0.0);
        assert_eq!(rotation_rate_from_period_days(f64::NAN), 0.0);
        assert_eq!(rotation_rate_from_period_days(f64::INFINITY), 0.0);
        assert!(rotation_rate_from_period_days(1.0) > 0.0);
    }

    /// Query entry points: case-insensitive names, indices aligned with the catalog, unknown returns `None`.
    #[test]
    fn lookup_is_consistent_with_the_catalogue() {
        assert_eq!(stellar_bodies().len(), NEARBY_STARS.len());
        for (i, s) in NEARBY_STARS.iter().enumerate() {
            let b = stellar_body_at(i).expect("by index");
            assert_eq!(b.name, s.name, "index {i} must align with NEARBY_STARS");
            let by_name = stellar_body(s.name).expect("by name");
            assert_eq!(by_name.name, s.name, "by-name and by-index must agree");
        }
        assert_eq!(
            stellar_body("sirius").map(|b| b.name),
            Some("Sirius"),
            "case-insensitive"
        );
        assert!(stellar_body("Betelgeuse").is_none());
        assert!(stellar_body_at(NEARBY_STARS.len()).is_none());

        // **No clash** with Solar System bodies: planets' GM goes through `CelestialBodyId`, stars go through here.
        let sun = get_celestial_body(CelestialBodyId::Sun);
        assert_eq!(sun.gm, SUN_GM);
        // The table should not contain an entry named "Sun" (the Sun is not a "nearby star"; it is the origin).
        assert!(
            stellar_body("Sun").is_none(),
            "the Sun is not in the catalogue"
        );
    }

    /// The GM-to-Sun ratio must equal the mass multiple (avoiding mixing up "G" and "SUN_GM").
    #[test]
    fn gm_ratios_equal_mass_ratios() {
        for (b, s) in stellar_bodies().iter().zip(NEARBY_STARS.iter()) {
            let ratio = b.gm / SUN_GM;
            let rel = (ratio - s.mass_solar).abs() / s.mass_solar;
            assert!(
                rel < 1e-12,
                "{}: GM/GM☉={ratio} must equal mass_solar={} exactly (same constant on both sides)",
                b.name,
                s.mass_solar
            );
        }
    }
}
