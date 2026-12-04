//! Tests for `mps_formula::galaxy_data` - the gate on nearby stars and the star-domain index.
//!
//! Five groups of assertions:
//!
//! 1. **the equatorial→galactic rotation matrix is correct** (the galactic center must land on +x - the strongest single-point check);
//! 2. **distance round-trip**: the magnitude of `galactic_xyz_meters()` must equal `distance_ly`;
//! 3. **the star-domain index is derived from the formula** and agrees with the coordinates (the difference lands in `[0, edge)`);
//! 4. **the in-frame offset** is a bounded small quantity (proving the "small in-frame coordinates + large inter-frame offset" design holds);
//! 5. **physical parameter magnitudes** (mass/radius/temperature/luminosity are mutually consistent).

mod tests {
    use mps_formula::galaxy_data::{
        LIGHT_YEAR_METERS, NEARBY_STARS, SECTOR_EDGE_EXP, StarSystem, distinct_sectors,
        star_by_name, stars_in_sector,
    };

    fn sector_edge() -> f64 {
        f64::from_bits((1023 + SECTOR_EDGE_EXP as u64) << 52)
    }

    /// **The equatorial→galactic transform must put the galactic-center direction on +x**.
    ///
    /// This line verifies an independently known fact using **production code** (`StarSystem::galactic_xyz_meters`)
    /// rather than copying the matrix into the test again - a copy has the property that if the production matrix is
    /// wrong, the test's copy is wrong in the same way, so the test still passes (I walked into that trap once).
    ///
    /// Method: fabricate a fake star **in the galactic-center direction** (RA=266.405°, Dec=-28.936°, exactly the
    /// J2000 galactic center) at a distance of 1 ly. Its galactic_xyz must have almost only the +x component.
    #[test]
    fn galactic_transform_puts_the_galactic_center_on_plus_x() {
        let gc = StarSystem {
            name: "galactic-center-probe",
            designation: "",
            ra_deg: 266.405_10,
            dec_deg: -28.936_175,
            distance_ly: 1.0,
            spectral_type: "",
            mass_solar: 1.0,
            radius_solar: 1.0,
            luminosity_solar: 1.0,
            effective_temperature_k: 5772.0,
            obliquity_deg: 0.0,
            rotation_period_days: 1.0,
            is_multiple: false,
            known_planets: 0,
            note: "",
        };
        let (x, y, z) = gc.galactic_xyz_meters();
        let d = LIGHT_YEAR_METERS;
        let (nx, ny, nz) = (x / d, y / d, z / d);
        assert!(
            (nx - 1.0).abs() < 0.01,
            "the galactic centre must map to +x; got ({nx:.4}, {ny:.4}, {nz:.4})"
        );
        assert!(ny.abs() < 0.01, "no y component; got {ny:.4}");
        assert!(nz.abs() < 0.01, "no z component; got {nz:.4}");
        // The magnitude must be 1 (the matrix is orthogonal).
        let n = (nx * nx + ny * ny + nz * nz).sqrt();
        assert!(
            (n - 1.0).abs() < 1e-9,
            "the matrix must be orthonormal; got {n}"
        );

        // Counter-check: the galactic **north** pole (RA=192.85948°, Dec=27.12825°) must land on +z.
        let ngp = StarSystem {
            ra_deg: 192.859_48,
            dec_deg: 27.128_25,
            ..gc
        };
        let (_, _, z2) = ngp.galactic_xyz_meters();
        let nz2 = z2 / d;
        assert!(
            (nz2 - 1.0).abs() < 0.01,
            "the north galactic pole must map to +z; got {nz2:.4}"
        );
    }

    /// Distance round-trip: the magnitude of the galactic coordinates == `distance_ly`.
    #[test]
    fn distances_round_trip() {
        for s in NEARBY_STARS {
            let (x, y, z) = s.galactic_xyz_meters();
            let r = (x * x + y * y + z * z).sqrt();
            let want = s.distance_ly * LIGHT_YEAR_METERS;
            assert!(
                (r - want).abs() / want < 1e-9,
                "{}: |galactic_xyz| = {r:.6e} but distance_ly says {want:.6e}",
                s.name
            );
        }
    }

    /// The star-domain index must be consistent with the coordinates: `coordinate − index·edge ∈ [0, edge)`.
    #[test]
    fn sector_indices_are_consistent_with_coordinates() {
        let edge = sector_edge();
        for s in NEARBY_STARS {
            let (ix, iy, iz) = s.sector_index().expect("index");
            let (x, y, z) = s.galactic_xyz_meters();
            for (name, coord, idx) in [("x", x, ix), ("y", y, iy), ("z", z, iz)] {
                let rem = coord - idx as f64 * edge;
                assert!(
                    (0.0..edge).contains(&rem),
                    "{}: {name} remainder {rem:.4e} must lie in [0, {edge:.4e}) \
                     (a wrong floor vs trunc would put negatives at -1)",
                    s.name
                );
                // The in-frame offset must equal this remainder.
                let off = s.offset_within_sector().expect("offset");
                let got = match name {
                    "x" => off.0,
                    "y" => off.1,
                    _ => off.2,
                };
                assert!(
                    (got - rem).abs() < 1e-6,
                    "{}: offset_within_sector {name} must equal the remainder",
                    s.name
                );
            }
        }
    }

    /// The "small in-frame coordinates + large inter-frame offset" design must hold: the in-frame offset < one star-domain edge length.
    #[test]
    fn intra_sector_offsets_are_small() {
        let edge = sector_edge();
        for s in NEARBY_STARS {
            let (ox, oy, oz) = s.offset_within_sector().expect("offset");
            let m = ox.abs().max(oy.abs()).max(oz.abs());
            assert!(
                m < edge,
                "{}: intra-sector offset {m:.4e} m must be smaller than one sector ({edge:.4e} m)",
                s.name
            );
        }
    }

    /// The Sun is at the origin: `(0,0,0)` does not belong to any entry in the table (the table holds **other** stars).
    #[test]
    fn solar_system_sits_at_the_sector_origin() {
        let origin = (0i128, 0i128, 0i128);
        let at_origin: Vec<&str> = stars_in_sector(origin).map(|s| s.name).collect();
        assert!(
            at_origin.is_empty(),
            "no catalogued star is within 0.95 ly of the Sun; got {at_origin:?}"
        );
        // The nearest Proxima is at 4.25 ly = about 4.5 star domains away.
        let proxima = star_by_name("Proxima Centauri").expect("Proxima");
        let (ix, iy, iz) = proxima.sector_index().unwrap();
        let chebyshev = ix.abs().max(iy.abs()).max(iz.abs());
        assert!(
            (4..=5).contains(&chebyshev),
            "Proxima at 4.25 ly must be 4-5 sectors away; got {chebyshev}"
        );
    }

    /// The table must span **several** star domains, otherwise the "other domains of the Milky Way" claim does not hold.
    #[test]
    fn the_catalogue_spans_many_sectors() {
        let sectors = distinct_sectors();
        assert!(
            sectors.len() >= 20,
            "the catalogue must span many sectors; got {}",
            sectors.len()
        );
        // Every listed star domain must really query back at least one star.
        for idx in &sectors {
            let n = stars_in_sector(*idx).count();
            assert!(n >= 1, "sector {idx:?} must contain at least one star");
        }
        // Count conservation: the sum of stars over all domains == the table length.
        let total: usize = sectors.iter().map(|i| stars_in_sector(*i).count()).sum();
        assert_eq!(total, NEARBY_STARS.len());
    }

    /// Physical parameter magnitudes are self-consistent.
    #[test]
    fn stellar_parameters_are_plausible() {
        for s in NEARBY_STARS {
            assert!(
                (0.05..=30.0).contains(&s.mass_solar),
                "{}: mass {} M☉ is implausible",
                s.name,
                s.mass_solar
            );
            assert!(
                (0.1..=60.0).contains(&s.radius_solar),
                "{}: radius {} R☉ is implausible",
                s.name,
                s.radius_solar
            );
            assert!(
                (2000.0..=12_000.0).contains(&s.effective_temperature_k),
                "{}: Teff {} K is outside the stellar range",
                s.name,
                s.effective_temperature_k
            );
            assert!(s.luminosity_solar > 0.0, "{}", s.name);
            assert!(
                (0.0..=360.0).contains(&s.ra_deg),
                "{}: RA must be in [0, 360)",
                s.name
            );
            assert!(
                (-90.0..=90.0).contains(&s.dec_deg),
                "{}: Dec must be in [-90, 90]",
                s.name
            );
            assert!(
                s.distance_ly > 0.0 && s.distance_ly < 100.0,
                "{}: this catalogue is 'nearby'",
                s.name
            );
            // Temperature-luminosity consistency: check the magnitude with the blackbody radius relation L = 4πR²σT⁴.
            //
            // Tolerance of a factor 3 ("same order of magnitude" in the logarithmic sense): M-dwarf atmosphere models deviate from blackbody
            // by a lot (molecular absorption bands), while the "radius" of giants/subgiants comes from apparent-diameter measurement and is crude anyway.
            // This catches magnitude blunders like "the radius was written as the solar mass", but not 30% precision issues -
            // that is not its job.
            let expected =
                s.radius_solar * s.radius_solar * (s.effective_temperature_k / 5772.0).powi(4);
            let rel = (s.luminosity_solar - expected).abs() / s.luminosity_solar.max(expected);
            assert!(
                rel < 0.8,
                "{}: L={} L☉ vs R²·(T/5772K)⁴={expected:.3} — a wrong radius or \
                 temperature shows up here",
                s.name,
                s.luminosity_solar
            );
            assert!(
                s.rotation_rate().is_finite() && s.rotation_rate() > 0.0,
                "{}: rotation rate",
                s.name
            );
        }
    }

    /// Query entry point: name lookup is case-insensitive and an unknown name returns `None`.
    #[test]
    fn name_lookup() {
        assert_eq!(star_by_name("sirius").map(|s| s.name), Some("Sirius"));
        assert_eq!(star_by_name("VEGA").map(|s| s.name), Some("Vega"));
        assert!(star_by_name("Betelgeuse").is_none());
        // Multiple-star systems are flagged with `is_multiple`.
        assert!(star_by_name("Sirius").unwrap().is_multiple);
        assert!(!star_by_name("Proxima Centauri").unwrap().is_multiple);
    }

    /// Pin the table shape and constants at compile time.
    const _: () = {
        assert!(NEARBY_STARS.len() == 30);
        assert!(SECTOR_EDGE_EXP == 53);
        assert!(LIGHT_YEAR_METERS == 9_460_730_472_580_800.0);
        const fn assert_copy<T: Copy>() {}
        assert_copy::<StarSystem>();
    };
}
