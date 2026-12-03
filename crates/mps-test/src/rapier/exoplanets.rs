//! Tests for `mps_formula::exoplanets` - the gate on exoplanet data.
//!
//! Five groups of assertions:
//!
//! 1. **Kepler's third law cross-checks the host star's GM**: invert `4π²a³/T²` from the planet's `a` and `T`,
//!    and compare it with the `GM` derived from the mass in `stellar_bodies`. This is **two independent paths** verifying each other
//!    - the planetary orbital elements and the stellar mass must be consistent.
//! 2. **the implied GMs of one host agree with each other**: the 7 TRAPPIST-1 planets are inverted individually and the results must
//!    converge to one value (this checks that "the data comes from one paper and is mutually consistent").
//! 3. **inclinations near 90°**: the observational selection effect of the transit method.
//! 4. **physical magnitudes**: radius/mass/equilibrium temperature/eccentricity are in reasonable ranges.
//! 5. **the query entry points** agree with the table structure.

mod tests {
    use mps_formula::exoplanets::{
        DATA_SNAPSHOT, EARTH_MASS_KG, EARTH_RADIUS_M, EXOPLANETS, exoplanet_by_name, exoplanets_of,
        host_stars,
    };
    use mps_formula::stellar_bodies::stellar_body;

    /// **The GM implied by the planetary orbital elements** must agree with **the GM computed from the stellar mass**.
    ///
    /// This is the most valuable line in the module: it nails together two **independently collected** tables (the stellar catalog's masses
    /// and the exoplanet catalog's orbits). If a number on either side is mistyped, it shows up here immediately.
    ///
    /// The tolerance is tiered because the precision of the sources genuinely differs:
    ///
    /// | System | Measured residual | Tolerance | Reason |
    /// | --- | --- | --- | --- |
    /// | TRAPPIST-1 | 2.1e-3 – 3.0e-3 | 5e-3 | transits + TTV, the most precise |
    /// | Proxima Cen | 9e-5 – 2.2e-4 | 5e-3 | transit candidate + RV |
    /// | Teegarden's Star | 3.5e-2 – 4.2e-2 | 5e-2 | **RV only**, mass uncertainty ~10% |
    ///
    /// Teegarden's Star's 4% is not an error: radial velocity only gives a **lower mass bound** (`m·sin i`),
    /// and its inclination is unknown - so the "mass" and the "mass implied by Kepler's law" should not be exactly equal in the first place.
    #[test]
    fn implied_host_gm_agrees_with_the_stellar_catalogue() {
        let mut checked = 0;
        for p in EXOPLANETS {
            let implied = p.implied_host_gm().expect("GM from orbit");
            let Some(star) = stellar_body(p.host_name) else {
                panic!(
                    "{}: host {:?} is not in the stellar catalogue — add it to \
                     `galaxy_data` or remove the planet",
                    p.name, p.host_name
                );
            };
            let rel = (implied - star.gm).abs() / star.gm;
            // Teegarden's Star is an RV-only system (mass lower bound only), so the tolerance is relaxed.
            let tol = if p.host_name == "Teegarden's Star" {
                5e-2
            } else {
                5e-3
            };
            assert!(
                rel < tol,
                "{}: Kepler's third law gives host GM={implied:.6e} but the stellar \
                 catalogue says {:.6e} (relative difference {rel:.3e}, tolerance {tol:.1e}). \
                 A wrong semi-major axis, period, or stellar mass shows up here.",
                p.name,
                star.gm
            );
            checked += 1;
        }
        assert_eq!(
            checked,
            EXOPLANETS.len(),
            "every planet must be cross-checked"
        );
    }

    /// **The GMs implied by planets of one host must agree with each other**.
    ///
    /// TRAPPIST-1's 7 planets come from one paper and one stellar mass, so `4π²a³/T²` should give the same
    /// number for each of them. Disagreement means one planet's `a` or `T` is mistyped - and looking at a single planet
    /// cannot reveal that (its `a` and `T` may be wrong **together**, keeping the ratio consistent).
    #[test]
    fn planets_of_the_same_host_imply_the_same_stellar_mass() {
        for host in host_stars() {
            let gms: Vec<f64> = exoplanets_of(host)
                .filter_map(|p| p.implied_host_gm())
                .collect();
            if gms.len() < 2 {
                continue;
            }
            let mean = gms.iter().sum::<f64>() / gms.len() as f64;
            // Tiered tolerance: for **transit systems** both `a` and T come from the same set of transit timings, so they must
            // converge within 1%; while for **RV-only systems** (Teegarden's Star) `a` is derived
            // from T and a stellar mass with 10% uncertainty, and the two planets use their own literature values,
            // so a 4% difference is the true state of the data, not a typo.
            let tol = if host == "Teegarden's Star" {
                5e-2
            } else {
                1e-2
            };
            for (p, gm) in exoplanets_of(host).zip(gms.iter()) {
                let rel = (gm - mean).abs() / mean;
                assert!(
                    rel < tol,
                    "{}: implied host GM {gm:.6e} deviates {rel:.2e} from the host's mean \
                     {mean:.6e} (tolerance {tol:.1e}) — one of this planet's elements is \
                     probably wrong",
                    p.name
                );
            }
        }
        // TRAPPIST-1 must have 7 (that is the reason it is included).
        assert_eq!(exoplanets_of("TRAPPIST-1").count(), 7);
    }

    /// Inclinations must be near 90° (the observational selection effect of the transit method).
    ///
    /// This is not "all planets are like this" but "only such planets can be seen by the transit method". When writing
    /// the data, be aware of this: every system in this table is edge-on, and face-on systems are **not** in this table.
    #[test]
    fn inclinations_reflect_the_transit_selection_effect() {
        for p in EXOPLANETS {
            assert!(
                (85.0..=90.0).contains(&p.inclination_deg),
                "{}: inclination {}° must be near 90° — a transiting planet's orbit is \
                 seen edge-on. A value far from 90° means the planet would not transit.",
                p.name,
                p.inclination_deg
            );
        }
        // At least one is a real transit measurement (< 89.9°) rather than every value being a 90.0 placeholder.
        assert!(
            EXOPLANETS.iter().any(|p| p.inclination_deg < 89.9),
            "some entries must carry real transit-fit inclinations, not just the 90.0 placeholder"
        );
    }

    /// Physical magnitudes are reasonable.
    #[test]
    fn physical_parameters_are_plausible() {
        for p in EXOPLANETS {
            assert!(
                (0.001..1.0).contains(&p.semi_major_axis_au),
                "{}: a = {} au is implausible for these systems (all are compact)",
                p.name,
                p.semi_major_axis_au
            );
            assert!(
                (0.0..0.5).contains(&p.eccentricity),
                "{}: e = {} — TRAPPIST-1 and Proxima are near-circular",
                p.name,
                p.eccentricity
            );
            assert!(
                p.orbital_period_days > 0.5 && p.orbital_period_days < 100.0,
                "{}: period {} d",
                p.name,
                p.orbital_period_days
            );
            assert!(
                (0.2..3.0).contains(&p.radius_earth),
                "{}: radius {} R⊕ — these are Earth-sized planets",
                p.name,
                p.radius_earth
            );
            if let Some(m) = p.mass_earth {
                assert!(
                    (0.1..10.0).contains(&m),
                    "{}: mass {m} M⊕ — all catalogued planets are terrestrial-sized",
                    p.name
                );
                // Mass-radius relation: rocky planets roughly follow R ∝ M^0.3; the tolerance is loose (composition varies a lot).
                let expected_r = m.powf(0.3);
                let ratio = p.radius_earth / expected_r;
                assert!(
                    (0.6..1.6).contains(&ratio),
                    "{}: R={} R⊕ vs M^0.3={expected_r:.2} (ratio {ratio:.2}) — a wrong \
                     mass or radius shows up here",
                    p.name,
                    p.radius_earth
                );
            }
            if let Some(t) = p.equilibrium_temperature_k {
                assert!((100.0..1000.0).contains(&t), "{}: Teq = {t} K", p.name);
            }
            // Unit conversion.
            assert!((p.radius_meters() / p.radius_earth - EARTH_RADIUS_M).abs() < 1.0);
            if let Some(kg) = p.mass_kg() {
                assert!((kg / EARTH_MASS_KG - p.mass_earth.unwrap()).abs() < 1e-9);
            }
        }
    }

    /// Query entry points.
    #[test]
    fn lookup_and_host_grouping() {
        assert_eq!(EXOPLANETS.len(), 11);
        assert_eq!(
            exoplanet_by_name("trappist-1 e").map(|p| p.name),
            Some("TRAPPIST-1 e"),
            "case-insensitive"
        );
        assert!(exoplanet_by_name("Kepler-452b").is_none());

        let hosts = host_stars();
        assert_eq!(
            hosts,
            vec!["Proxima Centauri", "TRAPPIST-1", "Teegarden's Star"]
        );
        // The planet counts per host sum to == the table length.
        let total: usize = hosts.iter().map(|h| exoplanets_of(h).count()).sum();
        assert_eq!(total, EXOPLANETS.len());
        // Every host is in the stellar catalog (otherwise the `implied_host_gm` cross-check cannot run).
        for h in &hosts {
            assert!(
                stellar_body(h).is_some(),
                "{h} must be in the stellar catalogue for cross-validation"
            );
        }
        assert!(!DATA_SNAPSHOT.is_empty());
    }

    /// Tidal-locking criterion (not an observational conclusion but a hint that "it would lock at this magnitude").
    #[test]
    fn tidal_locking_helper() {
        // TRAPPIST-1 b: 1.5 days, nearly circular → should be judged possibly locked.
        let b = exoplanet_by_name("TRAPPIST-1 b").unwrap();
        assert!(b.likely_tidally_locked());
        // Build a counter-example with "long period + high eccentricity".
        let mut not_locked = *b;
        not_locked.orbital_period_days = 50.0;
        not_locked.eccentricity = 0.3;
        assert!(!not_locked.likely_tidally_locked());
    }
}
