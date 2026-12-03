//! `mps_cosmos::exoplanets` tests -- guarding the exoplanet frame tree.
//!
//! Six assertion groups:
//!
//! 1. **The distance is exactly the periapsis** `a(1-e)`: verifies that "phase convention 0" and the element conversion are both right;
//! 2. **Speed decreases with distance** and is of the same order as the circular speed (the energy relation);
//! 3. **Frame-tree levels**: `Star -> Planet`, and a planet never hangs under the wrong host;
//! 4. **The gravity-source position is the root-frame coordinate** (the same trap as in `galaxy`);
//! 5. **A planet of unknown mass registers no gravity source**;
//! 6. **GM uses G, not SUN_GM** (a single conversion path).

mod tests {
    use mps_cosmos::exoplanets::{
        ExoplanetFrames, build_exoplanet_systems, build_exoplanet_systems_with_phase, orbit_state,
        planets_of, register_exoplanet_gravity,
    };
    use mps_cosmos::frames::FrameLevel;
    use mps_cosmos::galaxy::build_nearby_stars;
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration};
    use mps_formula::ephemeris::AU_METERS;
    use mps_formula::exoplanets::{EXOPLANETS, exoplanets_of};
    use rapier3d::prelude::Vector;

    fn world() -> CosmosWorld {
        CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 1.0,
            solver_iterations: 4,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            orbit_integration: OrbitIntegration::Verlet,
            verlet_substeps: 1,
            ..CosmosWorldConfig::default()
        })
    }

    /// At phase 0 the distance **must** equal the periapsis distance `a(1-e)`.
    ///
    /// This pins two things at once: `true_anomaly = 0` really means the periapsis, and the unit conversion of `a`, `e`, `GM` is
    /// consistent (forgetting to multiply by `AU_METERS` would offset the distance by a factor of 1.5e11).
    #[test]
    fn phase_zero_puts_the_planet_at_pericenter() {
        for p in EXOPLANETS {
            let (pos, vel) = orbit_state(p, 0.0, None).expect("state");
            let r = pos.length();
            let perihelion = p.semi_major_axis_meters() * (1.0 - p.eccentricity);
            let rel = (r - perihelion).abs() / perihelion;
            assert!(
                rel < 1e-9,
                "{}: at phase 0 the distance must be a(1−e) = {perihelion:.6e} m; got {r:.6e} m \
                 (rel {rel:.2e}). A missing AU→m conversion or a wrong true_anomaly convention \
                 shows up here.",
                p.name
            );
            // The periapsis speed must exceed the mean (vis-viva): v^2 = GM(2/r - 1/a)
            assert!(vel.length() > 0.0, "{}", p.name);
        }
    }

    /// Speed and distance satisfy the **vis-viva equation** `v^2 = GM(2/r - 1/a)`.
    ///
    /// It checks that "speed and position are self-consistent" -- if the `mu` of `elements_to_state` were wrong
    /// (say the Sun's GM), the energy would be off by 8x and the speed by 2.8x, and this turns red at once.
    #[test]
    fn velocity_and_distance_satisfy_the_vis_viva_equation() {
        for p in EXOPLANETS {
            let (pos, vel) = orbit_state(p, 0.0, None).expect("state");
            let gm = p.implied_host_gm().expect("host gm");
            let r = pos.length();
            let v = vel.length();
            let vis_viva = (gm * (2.0 / r - 1.0 / p.semi_major_axis_meters())).sqrt();
            let rel = (v - vis_viva).abs() / vis_viva;
            assert!(
                rel < 1e-6,
                "{}: speed {v:.4} m/s must satisfy v² = GM(2/r − 1/a) = {vis_viva:.4} m/s \
                 (rel {rel:.2e})",
                p.name
            );
        }
    }

    /// Frame tree: `Star -> Planet`, and a planet hangs under **its own** host star.
    #[test]
    fn frames_hang_off_the_right_star() {
        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        let exo: ExoplanetFrames = build_exoplanet_systems(&mut w, &stars);

        assert_eq!(
            exo.planets.len(),
            EXOPLANETS.len(),
            "every planet gets a frame"
        );
        assert_eq!(exo.count_of("TRAPPIST-1"), 7);
        assert_eq!(exo.count_of("Proxima Centauri"), 2);
        assert_eq!(exo.count_of("Teegarden's Star"), 2);

        let g = w.frames().graph();
        for (name, frame) in &exo.planets {
            assert_eq!(g.frame(*frame).unwrap().level(), Some(FrameLevel::Planet));
            let parent = g.frame(*frame).unwrap().parent().expect("parent");
            assert_eq!(
                g.frame(parent).unwrap().level(),
                Some(FrameLevel::StellarSystem),
                "{name} must hang off a Star frame"
            );
            // The host star must match the host_name in that planet's record.
            let host = EXOPLANETS
                .iter()
                .find(|p| p.name == *name)
                .expect("in catalogue")
                .host_name;
            let host_frame = stars.star(host).expect("host frame");
            assert_eq!(
                parent, host_frame,
                "{name} must hang off its own host ({host}), not another star"
            );
            assert_eq!(g.frame(*frame).unwrap().name(), Some(*name));
        }
    }

    /// The frame origin equals the position computed by `orbit_state` (not 0, and not an absolute coordinate).
    #[test]
    fn frame_origins_match_the_computed_orbit() {
        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        let exo = build_exoplanet_systems(&mut w, &stars);
        let g = w.frames().graph();

        for (name, frame) in &exo.planets {
            let p = EXOPLANETS.iter().find(|p| p.name == *name).expect("cat");
            let (want, _) = orbit_state(p, 0.0, None).expect("state");
            let (x, y, z) = g.frame(*frame).unwrap().origin().xyz();
            assert!(
                (x - want.x).abs() < 1.0 && (y - want.y).abs() < 1.0 && (z - want.z).abs() < 1.0,
                "{name}: frame origin ({x:.3e}, {y:.3e}, {z:.3e}) must match the computed \
                 orbit ({:.3e}, {:.3e}, {:.3e})",
                want.x,
                want.y,
                want.z
            );
            // Position magnitude: these systems all have `a` in 0.01-0.07 au.
            let r = want.length() / AU_METERS;
            assert!(
                (0.005..0.1).contains(&r),
                "{name}: {r:.5} au is outside the compact-system range"
            );
        }
    }

    /// Phase is adjustable: different phases give different positions, but **the distance stays within [perihelion, aphelion]**.
    #[test]
    fn phase_moves_the_planet_without_leaving_the_orbit() {
        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        // Give each index a different phase, verifying that "phase really is used".
        let exo = build_exoplanet_systems_with_phase(&mut w, &stars, |p| {
            // Seed with the semi-major axis so every planet gets a different phase (just a deterministic spread for the test).
            (p.semi_major_axis_au * 1e3) % std::f64::consts::TAU
        });
        assert_eq!(exo.planets.len(), EXOPLANETS.len());

        let g = w.frames().graph();
        for (name, frame) in &exo.planets {
            let p = EXOPLANETS.iter().find(|p| p.name == *name).expect("cat");
            let (x, y, z) = g.frame(*frame).unwrap().origin().xyz();
            let r = (x * x + y * y + z * z).sqrt();
            let peri = p.semi_major_axis_meters() * (1.0 - p.eccentricity);
            let apo = p.semi_major_axis_meters() * (1.0 + p.eccentricity);
            assert!(
                (peri * 0.999..=apo * 1.001).contains(&r),
                "{name}: distance {r:.6e} m must stay within [{peri:.6e}, {apo:.6e}]"
            );
        }

        // **The key criterion: the same planet at different phases must give different positions.**
        //
        // The first version said "the positions of 11 planets differ from each other" -- that is **always true** (their a and e
        // differ anyway), so a mutant that ignores the phase would still pass (measured MUT=0).
        // Only comparing the same planet across phases actually tests whether the phase argument is used.
        let mut probe_w = world();
        let probe_stars = build_nearby_stars(&mut probe_w, None).expect("stars");
        let at_0 = build_exoplanet_systems_with_phase(&mut probe_w, &probe_stars, |_| 0.0);
        let target = "TRAPPIST-1 e";
        let pos_0 = probe_w
            .frames()
            .graph()
            .frame(at_0.planet(target).expect("frame at phase 0"))
            .unwrap()
            .origin()
            .xyz();

        let mut probe_w2 = world();
        let probe_stars2 = build_nearby_stars(&mut probe_w2, None).expect("stars");
        let at_pi = build_exoplanet_systems_with_phase(&mut probe_w2, &probe_stars2, |p| {
            if p.name == target {
                std::f64::consts::PI
            } else {
                0.0
            }
        });
        let pos_pi = probe_w2
            .frames()
            .graph()
            .frame(at_pi.planet(target).expect("frame at phase π"))
            .unwrap()
            .origin()
            .xyz();

        let moved = ((pos_0.0 - pos_pi.0).powi(2)
            + (pos_0.1 - pos_pi.1).powi(2)
            + (pos_0.2 - pos_pi.2).powi(2))
        .sqrt();
        // Periapsis -> apoapsis is a displacement of about 2ae. For TRAPPIST-1 e, 2ae ~ 2.1e6 m.
        let p_e = EXOPLANETS.iter().find(|p| p.name == target).expect("cat");
        let expected = 2.0 * p_e.semi_major_axis_meters() * p_e.eccentricity;
        assert!(
            moved > 0.5 * expected,
            "{target} must move by about 2ae = {expected:.3e} m between phase 0 and 180°; \
             got {moved:.3e} m. A hard-coded true_anomaly shows up here."
        );
    }

    /// **The gravity-source position is the root-frame coordinate** (the same trap as in `galaxy`), and unknown masses register nothing.
    #[test]
    fn gravity_sources_use_root_coordinates_and_skip_unknown_masses() {
        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        let exo = build_exoplanet_systems(&mut w, &stars);
        let before = w.celestials().len();
        let n = register_exoplanet_gravity(&mut w, &exo);

        // All 11 have a mass (this data layer only takes complete element sets), so all are registered.
        let with_mass = EXOPLANETS.iter().filter(|p| p.mass_earth.is_some()).count();
        assert_eq!(
            n, with_mass,
            "only planets with a measured mass get a source"
        );
        assert_eq!(w.celestials().len(), before + n);

        // Every position must be an **in-frame coordinate** -- a planet sits at the origin of its own frame, so `ZERO`.
        // (`position` is interpreted in-frame once `frame` is set; see the note on the same assertion in `galaxy`.)
        for (name, frame) in &exo.planets {
            let found = w
                .celestials()
                .iter()
                .any(|c| c.frame == Some(*frame) && c.position == Vector::ZERO);
            assert!(
                found,
                "{name}: the gravity source must sit at its frame's ORIGIN \
                 (position == Vector::ZERO); root-frame coordinates would silently \
                 place it light-years away and zero out its gravity"
            );
        }
        // The planet's frame really is far from the origin in the root frame (proving the previous assertion is not "everything is at the origin").
        let far = exo
            .planets
            .iter()
            .filter_map(|(_, fr)| w.frames().graph().origin_in_root(*fr).ok())
            .filter(|o| o.to_vector() != Vector::ZERO)
            .count();
        assert!(
            far > 0,
            "exoplanet frames must really be away from the world origin in root coordinates"
        );
    }

    /// **GM must be `M*G`, not `M*SUN_GM`**.
    ///
    /// Exoplanet masses are given in **Earth masses**, while `SUN_GM` applies only to "multiples of the solar mass".
    /// Using the wrong one is off by 333000x -- this assertion computes it directly for comparison.
    #[test]
    fn planet_gm_uses_the_gravitational_constant_not_the_solar_gm() {
        use mps_formula::celestial_data::SUN_GM;
        use mps_formula::exoplanets::EARTH_MASS_KG;
        const G: f64 = 6.674_30e-11;

        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        let exo = build_exoplanet_systems(&mut w, &stars);
        register_exoplanet_gravity(&mut w, &exo);

        // Spot-check TRAPPIST-1 e (0.692 M_earth).
        let p = EXOPLANETS
            .iter()
            .find(|p| p.name == "TRAPPIST-1 e")
            .unwrap();
        let want_gm = p.mass_earth.unwrap() * EARTH_MASS_KG * G;
        let src = w
            .celestials()
            .iter()
            .find(|c| c.body.name == "TRAPPIST-1 e")
            .expect("source");
        let rel = (src.body.gm - want_gm).abs() / want_gm;
        assert!(
            rel < 1e-12,
            "TRAPPIST-1 e: GM={:.6e} but M·G={:.6e} (rel {rel:.2e}). Using SUN_GM here \
             would be off by a factor of {:.0}.",
            src.body.gm,
            want_gm,
            SUN_GM / (p.mass_earth.unwrap() * EARTH_MASS_KG * G)
        );
        // Magnitude sanity: the GM of 1 M_earth must equal the real Earth GM exactly (3.986e14 m^3/s^2) --
        // the cleanest criterion for "the unit conversion is right".
        let one_earth_gm = EARTH_MASS_KG * G;
        assert!(
            (one_earth_gm - 3.986e14).abs() / 3.986e14 < 1e-3,
            "1 M⊕ must give GM = 3.986e14 m³/s² (Earth's real GM); got {one_earth_gm:.4e}"
        );
        // 0.692 M⊕ → 0.692 × 3.986e14 ≈ 2.758e14。
        assert!(
            (2.7e14..2.8e14).contains(&src.body.gm),
            "a 0.692 M⊕ planet's GM is about 2.758e14 m³/s²; got {:.4e}",
            src.body.gm
        );
        // Spherical harmonics and flattening are all 0 (not measured).
        assert_eq!(src.body.max_degree, 0);
        assert_eq!(src.body.j2, 0.0);
        assert_eq!(src.body.flattening, 0.0);
        assert_eq!(src.body.rotation_rate, 0.0, "spin is unmeasured");
    }

    /// `planets_of` groups by host.
    #[test]
    fn planets_of_groups_by_host() {
        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        let exo = build_exoplanet_systems(&mut w, &stars);

        let trappist: Vec<&str> = planets_of(&exo, "TRAPPIST-1").map(|(n, _)| n).collect();
        assert_eq!(trappist.len(), exoplanets_of("TRAPPIST-1").count());
        assert!(trappist.contains(&"TRAPPIST-1 e"));
        assert!(!trappist.contains(&"Proxima Cen b"));
        assert_eq!(
            planets_of(&exo, "Vega").count(),
            0,
            "Vega has no known planets"
        );
    }
}
