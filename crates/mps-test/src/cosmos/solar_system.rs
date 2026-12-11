//! `mps_cosmos::solar_system` tests -- guarding solar-system construction from the built-in ephemeris.
//!
//! Five assertion groups:
//!
//! 1. **Correct levels**: Universe -> Domain -> Galaxy -> Sector -> Star -> Planet, with the right rank at each level;
//! 2. **Origins come from the ephemeris**: a planet frame's offset equals the J2000 heliocentric position (not 0, and not "spread around a circle");
//! 3. **Obliquity reaches the pose**: Earth's 23.4 deg and Uranus' 97.8 deg can be recovered from the frame pose;
//! 4. **Angular velocity reaches omega**: the sign matches the star's rotation period (Venus and Uranus are negative);
//! 5. **Time can advance**: when `days` changes the planet origins move with it and agree with an independently computed orbit.

mod tests {
    use crate::cosmos_fixtures::world;
    use mps_cosmos::frames::FrameLevel;
    use mps_cosmos::galaxy::{LOCAL_GROUP_NAME, MILKY_WAY_NAME, ORION_ARM_NAME};
    use mps_cosmos::solar_system::{SolarSystemFrames, build_solar_system, heliocentric_position};
    use mps_cosmos::world::CosmosWorld;
    use mps_formula::celestial_data::CelestialBodyId;
    use mps_formula::ephemeris::{AU_METERS, solar_system_body};

    /// Recover the obliquity (degrees) from a frame's pose quaternion. For a rotation about x, `y=z=0`.
    fn obliquity_from(w: &CosmosWorld, frame: mps_cosmos::frames::FrameId) -> f64 {
        let q = w.frames().graph().frame(frame).unwrap().rotation();
        // q = (sin(θ/2), 0, 0, cos(θ/2))
        2.0 * q.x.atan2(q.w).to_degrees()
    }

    #[test]
    fn build_creates_the_full_hierarchy_with_levels() {
        let mut w = world();
        let f: SolarSystemFrames = build_solar_system(&mut w, 0.0).expect("build");

        let g = w.frames().graph();
        assert_eq!(
            g.frame(f.universe).unwrap().level(),
            Some(FrameLevel::Universe)
        );
        assert_eq!(g.frame(f.domain).unwrap().level(), Some(FrameLevel::Domain));
        assert_eq!(g.frame(f.galaxy).unwrap().level(), Some(FrameLevel::Galaxy));
        assert_eq!(g.frame(f.sector).unwrap().level(), Some(FrameLevel::Sector));
        assert_eq!(
            g.frame(f.sun).unwrap().level(),
            Some(FrameLevel::StellarSystem)
        );
        assert_eq!(f.planets.len(), 8, "8 planets, the Sun is not a planet");

        // Topology: each level's parent must be the level above it.
        assert_eq!(g.frame(f.domain).unwrap().parent(), Some(f.universe));
        assert_eq!(g.frame(f.galaxy).unwrap().parent(), Some(f.domain));
        assert_eq!(g.frame(f.sector).unwrap().parent(), Some(f.galaxy));
        assert_eq!(g.frame(f.sun).unwrap().parent(), Some(f.sector));
        for (_, p) in &f.planets {
            assert_eq!(g.frame(*p).unwrap().parent(), Some(f.sun));
            assert_eq!(g.frame(*p).unwrap().level(), Some(FrameLevel::Planet));
        }

        // The names are set too (otherwise host logs would be all ids).
        assert_eq!(g.frame(f.sun).unwrap().name(), Some("Sun"));
        assert_eq!(
            g.frame(f.planet(CelestialBodyId::Mars).unwrap())
                .unwrap()
                .name(),
            Some("Mars")
        );
        // The skeleton names are the shared **English constants** from `mps_cosmos::galaxy`:
        // a frame name reaches host logs, world archives and recording streams, so it must be
        // language-neutral (AGENTS.md English-only rule; `FrameLevel::name` is ASCII for the same reason).
        assert_eq!(g.frame(f.domain).unwrap().name(), Some(LOCAL_GROUP_NAME));
        assert_eq!(g.frame(f.galaxy).unwrap().name(), Some(MILKY_WAY_NAME));
        assert_eq!(g.frame(f.sector).unwrap().name(), Some(ORION_ARM_NAME));
        for frame in [f.domain, f.galaxy, f.sector, f.sun] {
            let name = g.frame(frame).unwrap().name().expect("named frame");
            assert!(
                name.is_ascii(),
                "frame names must be ASCII English, got {name:?}"
            );
        }

        // The domain/sector metadata must really be attached (not just the frames created).
        let entry = g.frame(f.domain).unwrap().domain_entry().expect("domain");
        assert_eq!(entry.edge_exp(), 80);
        assert_eq!(
            g.frame(f.sector).unwrap().sector().map(|(_, e)| e),
            Some(53)
        );
    }

    /// A planet origin must equal the J2000 heliocentric position from the ephemeris.
    #[test]
    fn planet_origins_come_from_the_ephemeris() {
        let mut w = world();
        let f = build_solar_system(&mut w, 0.0).expect("build");
        for (id, frame) in &f.planets {
            let body = solar_system_body(*id).expect("in table");
            let want = heliocentric_position(body, 0.0).expect("state");
            let origin = w.frames().graph().frame(*frame).unwrap().origin();
            let (x, y, z) = origin.xyz();
            // `Offset` stores f64 pairs, so compare by relative error here.
            let scale = want.length().max(1.0);
            assert!(
                (x - want.x).abs() / scale < 1e-12,
                "{id:?} x: {x} vs {}",
                want.x
            );
            assert!((y - want.y).abs() / scale < 1e-12, "{id:?} y");
            assert!((z - want.z).abs() / scale < 1e-12, "{id:?} z");
            // Distance sanity: a planet cannot sit at the Sun's centre nor beyond 1e15 m.
            assert!(
                (want.length() / AU_METERS) > 0.3 && (want.length() / AU_METERS) < 31.0,
                "{id:?} is {} au from the Sun",
                want.length() / AU_METERS
            );
        }
    }

    /// The obliquity must reach the pose, and it must be the **obliquity**, not the orbital inclination.
    #[test]
    fn obliquity_reaches_the_frame_rotation() {
        let mut w = world();
        let f = build_solar_system(&mut w, 0.0).expect("build");

        // Earth 23.4 deg: the seasonal angle.
        let earth = f.planet(CelestialBodyId::Earth).unwrap();
        let got = obliquity_from(&w, earth).abs();
        assert!(
            (got - 23.4).abs() < 0.2,
            "Earth's axial tilt must be 23.4°, got {got}"
        );

        // Uranus 97.8 deg: it rotates on its side. This catches "used the orbital inclination instead of the spin-axis tilt" --
        // Uranus' orbital inclination is 0.77 deg, two orders of magnitude off.
        let uranus = f.planet(CelestialBodyId::Uranus).unwrap();
        let got = obliquity_from(&w, uranus).abs();
        assert!(
            (got - 97.8).abs() < 0.2,
            "Uranus' axial tilt must be 97.8°, got {got} (its ORBITAL inclination is 0.77°; \
             confusing the two is the classic mistake)"
        );

        // Mercury 0.034 deg: almost zero, but not unset (the quaternion w ~ 1).
        let mercury = f.planet(CelestialBodyId::Mercury).unwrap();
        assert!(obliquity_from(&w, mercury).abs() < 0.1);
    }

    /// The angular velocity must equal the star's rotation rate, with a sign consistent with the period.
    #[test]
    fn spin_reaches_the_frame_angular_velocity() {
        let mut w = world();
        let f = build_solar_system(&mut w, 0.0).expect("build");
        let g = w.frames().graph();

        for (id, frame) in &f.planets {
            let body = solar_system_body(*id).unwrap();
            let omega = g.frame(*frame).unwrap().angular_velocity();
            assert_eq!(
                omega.x, 0.0,
                "{id:?}: the spin axis is z (after the tilt), not x"
            );
            assert_eq!(omega.y, 0.0, "{id:?}");
            assert!(
                (omega.z - body.rotation_rate()).abs() < 1e-15,
                "{id:?}: omega.z {} must equal the sidereal rate {}",
                omega.z,
                body.rotation_rate()
            );
        }

        // Retrograde rotation: Venus and Uranus must be negative.
        for id in [CelestialBodyId::Venus, CelestialBodyId::Uranus] {
            let frame = f.planet(id).unwrap();
            assert!(
                g.frame(frame).unwrap().angular_velocity().z < 0.0,
                "{id:?} rotates retrograde; omega.z must be negative"
            );
        }
        // The Sun rotates too.
        assert!(g.frame(f.sun).unwrap().angular_velocity().z > 0.0);
    }

    /// Advancing time: the origins move with it and agree with an independent computation.
    #[test]
    fn advancing_time_moves_the_planets() {
        let mut a = world();
        let fa = build_solar_system(&mut a, 0.0).expect("build at J2000");
        let mut b = world();
        // Half a year later.
        let fb = build_solar_system(&mut b, 182.625).expect("build half a year later");

        let earth_a = fa.planet(CelestialBodyId::Earth).unwrap();
        let earth_b = fb.planet(CelestialBodyId::Earth).unwrap();
        let (ax, ay, az) = a.frames().graph().frame(earth_a).unwrap().origin().xyz();
        let (bx, by, bz) = b.frames().graph().frame(earth_b).unwrap().origin().xyz();

        let moved = ((ax - bx).powi(2) + (ay - by).powi(2) + (az - bz).powi(2)).sqrt();
        // After half a year the Earth should be on the other side of its orbit: the displacement is about one diameter, 2 au.
        assert!(
            (moved / AU_METERS - 2.0).abs() < 0.15,
            "Earth must move about 2 au in half a year; got {} au",
            moved / AU_METERS
        );

        // Independent recheck: it matches the position the ephemeris computes itself.
        let want =
            heliocentric_position(solar_system_body(CelestialBodyId::Earth).unwrap(), 182.625)
                .unwrap();
        assert!((bx - want.x).abs() / AU_METERS < 1e-9);
    }

    /// The world really runs: after construction `step` does not panic and every frame state is self-consistent.
    #[test]
    fn the_built_world_can_step() {
        let mut w = world();
        let f = build_solar_system(&mut w, 0.0).expect("build");
        // Attach a celestial source so gravity really exists.
        let mut cel = mps_cosmos::gravity::CelestialSource::new(
            mps_formula::celestial_data::get_celestial_body(CelestialBodyId::Sun),
            0,
        );
        cel.frame = Some(f.sun);
        w.add_celestial(cel);

        for _ in 0..10 {
            w.step(1.0);
        }
        // The timestamp advanced.
        assert!(w.timestamp() > 0, "the world clock must advance");
        // The frame graph is still self-consistent.
        assert_eq!(
            w.frames().graph().frame(f.sun).unwrap().level(),
            Some(FrameLevel::StellarSystem)
        );
    }

    /// Append semantics: building again on an existing world keeps both frame trees side by side instead of overwriting.
    #[test]
    fn building_twice_appends_instead_of_replacing() {
        let mut w = world();
        let first = build_solar_system(&mut w, 0.0).expect("build #1");
        let count_after_first = w.frames().graph().len();
        let second = build_solar_system(&mut w, 0.0).expect("build #2");
        assert_eq!(
            w.frames().graph().len(),
            count_after_first * 2,
            "both trees must be present"
        );
        assert_ne!(
            first.universe, second.universe,
            "the roots are distinct frames"
        );
    }
}
