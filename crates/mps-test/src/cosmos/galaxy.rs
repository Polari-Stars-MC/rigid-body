//! `mps_cosmos::galaxy` tests -- guarding frame-tree construction for other star systems from a star catalogue.
//!
//! Five assertion groups:
//!
//! 1. **Sector deduplication**: several stars in the same sector share **one** `Sector` frame (not one each);
//! 2. **Correct levels**: `Galaxy -> Sector -> Star`, and a star is a **sibling** of the sector, not a grandchild;
//! 3. **In-frame offsets are small**: a star origin is an "offset inside the sector", not an absolute coordinate;
//! 4. **Reuse the Milky Way**: passing an existing galaxy frame creates no second one;
//! 5. **No planets**: `known_planets` in the catalogue is only a number, and the frame tree has no `Planet` child frame.

mod tests {
    use crate::cosmos_fixtures::world;
    use mps_cosmos::frames::FrameLevel;
    use mps_cosmos::galaxy::{StellarFrames, build_nearby_stars};
    use mps_cosmos::solar_system::build_solar_system;
    use mps_cosmos::world::CosmosWorld;
    use mps_formula::galaxy_data::{NEARBY_STARS, distinct_sectors, star_by_name};
    use rapier3d::prelude::Vector;

    #[test]
    fn builds_one_sector_per_distinct_index() {
        let mut w = world();
        let f: StellarFrames = build_nearby_stars(&mut w, None).expect("build");

        let expected = distinct_sectors();
        assert_eq!(
            f.sectors.len(),
            expected.len(),
            "one Sector frame per distinct index, not one per star"
        );
        // Every sector must be an index -> frame mapping, and the key set must match `distinct_sectors`.
        for idx in &expected {
            assert!(f.sectors.contains_key(idx), "sector {idx:?} missing");
        }

        // The total number of stars equals the catalogue length (each one got a frame).
        assert_eq!(f.stars.len(), NEARBY_STARS.len());
        // The star frames are pairwise distinct (several stars were not crammed into one frame).
        let mut ids: Vec<_> = f.stars.iter().map(|(_, id)| id.index()).collect();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), f.stars.len(), "every star has its own frame");
    }

    #[test]
    fn hierarchy_is_galaxy_sector_star() {
        let mut w = world();
        let f = build_nearby_stars(&mut w, None).expect("build");
        let g = w.frames().graph();

        assert_eq!(g.frame(f.galaxy).unwrap().level(), Some(FrameLevel::Galaxy));
        for sector in f.sectors.values() {
            assert_eq!(g.frame(*sector).unwrap().level(), Some(FrameLevel::Sector));
            assert_eq!(
                g.frame(*sector).unwrap().parent(),
                Some(f.galaxy),
                "sectors hang off the galaxy"
            );
        }
        for (name, star) in &f.stars {
            assert_eq!(
                g.frame(*star).unwrap().level(),
                Some(FrameLevel::StellarSystem),
                "{name}"
            );
            let parent = g.frame(*star).unwrap().parent().expect("parent");
            assert_eq!(
                g.frame(parent).unwrap().level(),
                Some(FrameLevel::Sector),
                "{name} must hang off a Sector, not off the Galaxy directly"
            );
            // The star name is set.
            assert_eq!(g.frame(*star).unwrap().name(), Some(*name));
        }
    }

    /// Two stars in the same sector must be **siblings** (same parent).
    #[test]
    fn stars_in_the_same_sector_are_siblings() {
        let mut w = world();
        let f = build_nearby_stars(&mut w, None).expect("build");
        let g = w.frames().graph();

        // Proxima and Alpha Centauri A are both in `(3,-4,-1)` (measured from `galaxy_data`).
        let proxima = f.star("Proxima Centauri").expect("Proxima");
        let alpha = f.star("Alpha Centauri A").expect("Alpha Cen A");
        assert_eq!(
            g.frame(proxima).unwrap().parent(),
            g.frame(alpha).unwrap().parent(),
            "the two nearest systems share sector (3,-4,-1)"
        );
        // But they are not the same frame.
        assert_ne!(proxima, alpha);

        // The other way round: Vega and Proxima are far apart, so their sectors must differ.
        let vega = f.star("Vega").expect("Vega");
        assert_ne!(
            g.frame(vega).unwrap().parent(),
            g.frame(proxima).unwrap().parent(),
            "Vega (25 ly) and Proxima (4.2 ly) are in different sectors"
        );
    }

    /// The in-frame offset must be **small** (< one sector edge), not an absolute galactic coordinate.
    ///
    /// This pins the core of the layering design: in-frame coordinates stay small (`f64` precision) and inter-frame offsets carry the big numbers.
    /// If the implementation mistakenly used `galactic_xyz_meters()` as the offset, the offset would be of order 1e17 m.
    #[test]
    fn star_origins_are_intra_sector_offsets() {
        let mut w = world();
        let f = build_nearby_stars(&mut w, None).expect("build");
        let g = w.frames().graph();
        let edge = f64::from_bits((1023 + 53u64) << 52); // 2^53 m ≈ 0.95 ly

        for (name, star) in &f.stars {
            let (x, y, z) = g.frame(*star).unwrap().origin().xyz();
            let m = x.abs().max(y.abs()).max(z.abs());
            assert!(
                m < edge,
                "{name}: intra-sector offset {m:.4e} m must be < one sector ({edge:.4e} m). \
                 Using the absolute galactic position here would blow this up by orders of magnitude."
            );
            // Nor should it be negative (`offset_within_sector` is a non-negative remainder).
            assert!(
                x >= 0.0 && y >= 0.0 && z >= 0.0,
                "{name}: offsets are remainders"
            );
        }
    }

    /// Passing an existing galaxy frame -> reuse it, do not create a second one.
    #[test]
    fn reuses_an_existing_galaxy_frame() {
        let mut w = world();
        // Build the solar system first (it brings its own Universe -> Domain -> Galaxy -> Sector -> Star).
        let solar = build_solar_system(&mut w, 0.0).expect("solar");
        let before = w.frames().graph().len();

        let f = build_nearby_stars(&mut w, Some(solar.galaxy)).expect("build");

        assert_eq!(
            f.galaxy, solar.galaxy,
            "the caller's galaxy frame must be reused"
        );
        let g = w.frames().graph();
        // The galaxy's child frames = the solar-system sector + the catalogue's sectors.
        let child_sectors = g
            .ids()
            .filter(|id| g.frame(*id).and_then(|x| x.parent()) == Some(solar.galaxy))
            .filter(|id| g.frame(*id).and_then(|x| x.level()) == Some(FrameLevel::Sector))
            .count();
        assert_eq!(
            child_sectors,
            1 + f.sectors.len(),
            "the solar sector plus every catalogued sector"
        );
        // The frame count really grew (the old ones were not cleared).
        assert!(w.frames().graph().len() > before);
        // The solar system's own sun frame is still there.
        assert_eq!(
            g.frame(solar.sun).unwrap().name(),
            Some("Sun"),
            "the existing solar system must be untouched"
        );
    }

    /// No `Planet` frame is created: the catalogue has only a `known_planets` count, no orbital elements.
    ///
    /// This is a **deliberate negative assertion**: if someone later "helpfully" generated a pile of planets from `known_planets`,
    /// those planets' orbits would be made up -- better to have none.
    #[test]
    fn no_planet_frames_are_invented() {
        let mut w = world();
        let f = build_nearby_stars(&mut w, None).expect("build");
        let g = w.frames().graph();
        let planets = g
            .ids()
            .filter(|id| g.frame(*id).and_then(|x| x.level()) == Some(FrameLevel::Planet))
            .count();
        assert_eq!(
            planets, 0,
            "the star catalogue has no orbital elements, so no Planet frames may appear"
        );

        // But the catalogue really does contain stars with planets (otherwise this test would be empty).
        assert!(
            NEARBY_STARS.iter().any(|s| s.known_planets > 0),
            "sanity: some catalogued stars are known to host planets"
        );
        let _ = f;
    }

    /// Name lookup + an unknown name.
    #[test]
    fn name_lookup() {
        let mut w = world();
        let f = build_nearby_stars(&mut w, None).expect("build");
        assert!(f.star("sirius").is_some(), "case-insensitive");
        assert!(f.star("Betelgeuse").is_none());
        // Every name resolves back to its own frame.
        for (name, id) in &f.stars {
            assert_eq!(f.star(name), Some(*id), "{name}");
        }
    }

    /// A sector frame's name is an **index description** (one sector, many stars, so a star name cannot be used).
    #[test]
    fn sector_names_describe_the_index_not_a_star() {
        let mut w = world();
        let f = build_nearby_stars(&mut w, None).expect("build");
        let g = w.frames().graph();
        for (idx, sector) in &f.sectors {
            let name = g.frame(*sector).unwrap().name().expect("sector name");
            // The name is the shared formatter's output verbatim: `Sector (x, y, z)` (English, ASCII -
            // it reaches host logs, archives and recording streams).
            assert_eq!(
                name,
                mps_cosmos::galaxy::sector_name(*idx),
                "sector name must come from the shared formatter; got {name:?}"
            );
            assert!(
                name.contains("Sector"),
                "sector name must describe the region; got {name:?}"
            );
            assert!(
                name.contains(&idx.0.to_string()),
                "sector name must include the index; got {name:?} for {idx:?}"
            );
            // It must not be the name of some star (a sector holds several stars).
            assert!(
                star_by_name(name).is_none(),
                "a sector must not be named after a star; got {name:?}"
            );
        }
    }

    /// The self-built skeleton (Universe -> Domain -> Galaxy) carries the shared English constants,
    /// and every default frame name in the catalogue build is ASCII.
    #[test]
    fn self_built_skeleton_names_are_the_english_constants() {
        use mps_cosmos::galaxy::{LOCAL_GROUP_NAME, MILKY_WAY_NAME};
        let mut w = world();
        let f = build_nearby_stars(&mut w, None).expect("build");
        let g = w.frames().graph();
        let domain = g
            .frame(f.galaxy)
            .unwrap()
            .parent()
            .expect("galaxy hangs off a domain");
        assert_eq!(g.frame(f.galaxy).unwrap().name(), Some(MILKY_WAY_NAME));
        assert_eq!(g.frame(domain).unwrap().name(), Some(LOCAL_GROUP_NAME));
        // Every name this module writes is ASCII English: catalogue names are ASCII already, and
        // the skeleton names must be too.
        for id in g.ids() {
            if let Some(name) = g.frame(id).unwrap().name() {
                assert!(name.is_ascii(), "frame name must be ASCII, got {name:?}");
            }
        }
    }
    /// **Multi-star systems really run**: after registering gravity sources, a ship inside Proxima's frame feels gravity.
    ///
    /// # Why the comparison must be **differential**
    ///
    /// The first version of this test only asserted "the velocity changed". That was **fake green**: the star frame carries its own rotation
    /// (`angular_velocity`), and the centrifugal pseudo-force at 1 AU is `omega^2*r ~ 0.116 m/s^2`,
    /// **160x larger** than the real gravity `GM/r^2 ~ 7.24e-4 m/s^2`. So "the velocity changed" was almost
    /// entirely the centrifugal force, and the test passed whether or not the gravity source was wired in -- measured: with `position` filled
    /// as a root-frame coordinate (gravity zero), this still stayed green.
    ///
    /// Changed to **subtract two worlds**: one with the star source, one without, everything else identical. The centrifugal force is the
    /// same on both sides, so the difference is the pure gravity term.
    #[test]
    fn stellar_gravity_actually_pulls() {
        use mps_cosmos::bodies::satellite_builder;
        use mps_cosmos::galaxy::register_nearest_stellar_gravity;
        use mps_cosmos::offset::Position;

        const R: f64 = 1.495_978_707e11; // 1 AU
        const STEPS: usize = 200;
        const DT: f64 = 1.0;

        // Build a world with "the Proxima frame + a body at 1 AU"; `with_gravity` decides whether the source is attached.
        let build = |with_gravity: bool| -> (CosmosWorld, rapier3d::prelude::RigidBodyHandle) {
            let mut w = world();
            let f = build_nearby_stars(&mut w, None).expect("build");
            if with_gravity {
                assert_eq!(
                    register_nearest_stellar_gravity(&mut w, &f, 1),
                    1,
                    "one star registered"
                );
            }
            let proxima = f.star("Proxima Centauri").expect("Proxima");
            let h = w.insert_body(satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 1.0));
            w.assign_frame_local(h, proxima, Position::new(R, 0.0, 0.0))
                .expect("assign");
            (w, h)
        };

        let (mut with_g, h_g) = build(true);
        let (mut without_g, h_n) = build(false);

        let p0 = with_g.frames().state(h_g).expect("state").position().xyz();
        for _ in 0..STEPS {
            with_g.step(DT);
            without_g.step(DT);
        }
        let p_g = with_g.frames().state(h_g).expect("state").position().xyz();
        let p_n = without_g
            .frames()
            .state(h_n)
            .expect("state")
            .position()
            .xyz();

        // The displacement difference = the pure gravity contribution. The direction must point at the star (-x), magnitude about 0.5*(GM/r^2)*t^2.
        let dx = (p_g.0 - p0.0) - (p_n.0 - p0.0);
        let gm = mps_formula::stellar_bodies::stellar_body("Proxima Centauri")
            .expect("body")
            .gm;
        let a_grav = gm / (R * R);
        let t = STEPS as f64 * DT;
        let expected = -0.5 * a_grav * t * t; // acceleration toward -x
        println!("gravitational dx = {dx:.4e} m, expected ≈ {expected:.4e} m");

        assert!(
            dx < 0.0,
            "gravity must pull the body TOWARDS Proxima (-x); got dx={dx:.4e} m. \
             A positive value means the source is on the wrong side or missing."
        );
        let rel = (dx - expected).abs() / expected.abs();
        assert!(
            rel < 0.05,
            "the gravitational displacement must be about ½·(GM/r²)·t² = {expected:.4e} m; \
             got {dx:.4e} m (relative difference {rel:.3e}). This is the term that \
             disappears when the source's `position` is set to a root-frame coordinate \
             instead of frame-local zero."
        );

        // It also pins the circular speed (a time-independent criterion confirming GM was used correctly).
        let v_circular = (gm / R).sqrt();
        assert!(
            (10_300.0..=10_500.0).contains(&v_circular),
            "circular speed at 1 AU from Proxima must be ~10 408 m/s (GM={gm:.4e} = 0.1221 M☉); \
             got {v_circular:.1}. Earth's 29 785 m/s uses the SUN's GM, not this star's."
        );
    }
    /// All 29 are registered, and **without duplicates** (one source each).
    #[test]
    fn registering_all_stars_adds_one_source_each() {
        use mps_cosmos::galaxy::register_stellar_gravity;
        let mut w = world();
        let f = build_nearby_stars(&mut w, None).expect("build");
        let before = w.celestials().len();
        let n = register_stellar_gravity(&mut w, &f);
        assert_eq!(n, NEARBY_STARS.len(), "one gravity source per star");
        assert_eq!(w.celestials().len(), before + n);
        // Each carries the correct frame, and `position` is an **in-frame coordinate** -- a star sits at the origin of
        // its own frame, so it must be `Vector::ZERO`.
        //
        // This pins a trap that was really hit (by me): the field docs say "world coordinates",
        // but `localize_celestials_for` takes `src.position` directly as an **in-frame** coordinate when "source frame == probe frame".
        // Filling in root-frame coordinates (4e16 m) puts the gravity source that far away and zeroes the gravity
        // -- **with no error at all** (measured: the 200-step displacement was bit-identical to "no gravity source whatsoever").
        for (name, star_frame) in &f.stars {
            let found = w
                .celestials()
                .iter()
                .any(|c| c.frame == Some(*star_frame) && c.position == Vector::ZERO);
            assert!(
                found,
                "{name}: the gravity source must sit at its frame's ORIGIN \
                 (position == Vector::ZERO): when `frame` is set the position is read as \
                 frame-local. Root-frame coordinates here would silently place the source \
                 light-years away and zero out gravity."
            );
        }
        // The star really is far from the origin in the root frame -- proving the assertion above is not "everything is at the origin".
        let far = f
            .stars
            .iter()
            .filter_map(|(_, fr)| w.frames().graph().origin_in_root(*fr).ok())
            .filter(|o| o.to_vector() != Vector::ZERO)
            .count();
        assert!(
            far > 0,
            "the catalogued stars must really be away from the world origin in root coordinates"
        );
    }
}
