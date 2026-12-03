//! Test mirror for `mps_cosmos::star_system` (mirrors `crates/mps-cosmos/src/star_system.rs`).
//!
//! The properties under test are the ones the frame model states but cannot enforce by
//! itself: the system frame sits on the mass-weighted barycentre, and a planet's *origin*
//! is what distinguishes an S-type from a P-type orbit.

#[cfg(test)]
mod tests {
    use mps_cosmos::frames::{FrameGraph, FrameId, FrameLevel};
    use mps_cosmos::star_system::{PlanetClass, StarSpec, StarSystem, StarSystemError};

    const MU: f64 = 1.327_124_400_18e20; // solar gravitational parameter

    fn galaxy() -> (FrameGraph, FrameId) {
        let mut g = FrameGraph::new();
        let galaxy = g.add_root_leveled(FrameLevel::Galaxy);
        (g, galaxy)
    }

    fn offset_x(g: &FrameGraph, id: FrameId) -> f64 {
        g.origin_in_root(id).expect("frame exists").xyz().0
    }

    /// Equal masses on opposite sides of the barycentre leave it at the parent origin, and
    /// the stellar-system frame is created **on** it rather than beside it.
    #[test]
    fn two_equal_stars_balance_on_the_barycentre() {
        let (mut g, galaxy) = galaxy();
        let a = 1.0e11;
        let mut first = StarSpec::circular(1.989e30, a);
        first.phase_rad = 0.0;
        let mut second = StarSpec::circular(1.989e30, a);
        second.phase_rad = std::f64::consts::PI;

        let system = StarSystem::build(&mut g, galaxy, MU, &[first, second]).expect("valid system");

        assert_eq!(
            g.frame(system.barycenter()).unwrap().level(),
            Some(FrameLevel::Barycenter)
        );
        assert_eq!(
            g.frame(system.system()).unwrap().level(),
            Some(FrameLevel::StellarSystem)
        );
        // Equal masses, opposite phases: the barycentre is the parent origin.
        assert!(
            system.barycenter_position().xyz().0.abs() < 1.0,
            "got {}",
            system.barycenter_position().xyz().0
        );
        // And the system frame adds no offset of its own, which is the precision property.
        assert_eq!(
            g.frame(system.system()).unwrap().origin().xyz(),
            (0.0, 0.0, 0.0),
            "the stellar system must sit on the barycentre (origin_local = 0)"
        );
        // The stars are anchors in that frame, on opposite sides.
        let stars = system.stars();
        assert_eq!(stars.len(), 2);
        assert!(
            (stars[0].local().xyz().0 - a).abs() < 10.0,
            "got {:e}",
            stars[0].local().xyz().0
        );
        assert!(
            (stars[1].local().xyz().0 + a).abs() < 10.0,
            "got {:e}",
            stars[1].local().xyz().0
        );
    }

    /// A heavier star pulls the barycentre towards itself: that is the whole reason the
    /// position is mass-weighted rather than a plain mean.
    #[test]
    fn barycenter_moves_towards_the_heavier_star() {
        let (mut g, galaxy) = galaxy();
        let a = 1.0e11;
        let heavy = StarSpec::circular(3.0e30, a);
        let mut light = StarSpec::circular(1.0e30, a);
        light.phase_rad = std::f64::consts::PI;

        let system = StarSystem::build(&mut g, galaxy, MU, &[heavy, light]).expect("valid system");
        // Heavy at +a (weight 0.75), light at -a (weight 0.25): mean = 0.5a.
        let expected = 0.5 * a;
        assert!(
            (system.barycenter_position().xyz().0 - expected).abs() < 10.0,
            "got {:e}, expected {expected:e}",
            system.barycenter_position().xyz().0
        );
        // The heavy star is then only 0.5a from the barycentre, the light one 1.5a.
        assert!((system.stars()[0].local().xyz().0 - 0.5 * a).abs() < 10.0);
        assert!((system.stars()[1].local().xyz().0 + 1.5 * a).abs() < 10.0);
    }

    /// A single star has no relative orbit: it sits on the barycentre however its elements
    /// are written, and the system frame is again a zero offset.
    #[test]
    fn single_star_system_sits_on_the_star() {
        let (mut g, galaxy) = galaxy();
        // Deliberately non-zero axis: with one star it must be ignored, not rejected.
        let star = StarSpec::circular(1.989e30, 1.0e11);
        let system = StarSystem::build(&mut g, galaxy, MU, &[star]).expect("valid system");
        assert_eq!(system.stars().len(), 1);
        assert_eq!(system.stars()[0].local().xyz(), (0.0, 0.0, 0.0));
        assert_eq!(system.barycenter_position().xyz(), (0.0, 0.0, 0.0));
        assert_eq!(
            g.frame(system.system()).unwrap().origin().xyz(),
            (0.0, 0.0, 0.0)
        );
    }

    /// S-type and P-type planets hang from the *same* frame and differ only in their origin.
    #[test]
    fn planet_class_decides_the_frame_origin() {
        let (mut g, galaxy) = galaxy();
        let a = 1.0e11;
        let mut first = StarSpec::circular(1.989e30, a);
        first.phase_rad = 0.0;
        let mut second = StarSpec::circular(1.989e30, a);
        second.phase_rad = std::f64::consts::PI;
        let system = StarSystem::build(&mut g, galaxy, MU, &[first, second]).expect("valid system");

        let s_type =
            StarSystem::attach_planet(&mut g, &system, PlanetClass::SingleStar { star: 0 })
                .expect("S-type planet");
        let p_type =
            StarSystem::attach_planet(&mut g, &system, PlanetClass::Barycenter).expect("P-type");

        assert_eq!(
            g.frame(s_type).unwrap().parent(),
            Some(system.system()),
            "an S-type planet hangs from the stellar system, not from a star frame"
        );
        assert_eq!(g.frame(p_type).unwrap().parent(), Some(system.system()));

        // The provenance difference is the origin.
        let star = system.stars()[0].local().xyz();
        assert_eq!(g.frame(s_type).unwrap().origin().xyz(), star);
        assert_eq!(g.frame(p_type).unwrap().origin().xyz(), (0.0, 0.0, 0.0));

        // Even though both are planets at level 6, they describe different orbits: the
        // S-type planet's frame is 1e11 m from the barycentre, the P-type planet's is on it.
        assert!((offset_x(&g, s_type) - star.0).abs() < 10.0);
    }

    /// A barycentre is an anchor inside a galaxy, so the graph refuses a smaller parent - and
    /// the star-system builder surfaces that refusal instead of working around it.
    #[test]
    fn barycenter_rejects_a_non_galaxy_parent() {
        let mut g = FrameGraph::new();
        let universe = g.add_root_leveled(FrameLevel::Universe);
        let err = StarSystem::build(&mut g, universe, MU, &[StarSpec::centred(1.989e30)])
            .expect_err("a barycentre cannot hang from the universe");
        match err {
            StarSystemError::Frame(_) => {}
            other => panic!("expected a frame error, got {other:?}"),
        }
    }

    /// Descriptions that cannot mean anything are rejected before any frame is created.
    #[test]
    fn invalid_star_descriptions_are_rejected() {
        let (mut g, galaxy) = galaxy();
        assert_eq!(
            StarSystem::build(&mut g, galaxy, MU, &[]).unwrap_err(),
            StarSystemError::NoStars
        );
        assert_eq!(
            StarSystem::build(&mut g, galaxy, MU, &[StarSpec::circular(0.0, 1.0)]).unwrap_err(),
            StarSystemError::InvalidStar
        );
        let mut escape = StarSpec::circular(1.0e30, 1.0e11);
        escape.eccentricity = 1.0;
        assert_eq!(
            StarSystem::build(&mut g, galaxy, MU, &[escape]).unwrap_err(),
            StarSystemError::InvalidEccentricity
        );
        // `centred` is the degenerate single-star form and stays legal.
        assert!(StarSystem::build(&mut g, galaxy, MU, &[StarSpec::centred(1.989e30)]).is_ok());
    }
}
