//! Test mirror for `mps_cosmos::belt` (mirrors `crates/mps-cosmos/src/belt.rs`).
//!
//! The point of these tests is the property the module exists for: a belt is a
//! *description*, and every body in it is derived, so the same index must give the same
//! particle on every run and nothing may be stored per body.

#[cfg(test)]
mod tests {
    use mps_cosmos::belt::{BeltError, BeltSpec, CometOrbit};
    use mps_cosmos::frames::{Anchored, FrameGraph};
    use mps_cosmos::offset::Position;
    use mps_formula::ffi::OrbitalElements;

    /// A plausible main-belt description: 2.1-3.3 AU, e up to 0.2, i up to 0.3 rad.
    fn spec(parent: mps_cosmos::frames::FrameId) -> BeltSpec {
        BeltSpec::new(
            parent,
            1.327_124_400_18e20,          // solar GM [m^3/s^2]
            (3.1e11, 4.9e11),             // semi-major axis range [m]
            (0.0, 0.2),                   // eccentricity
            (0.0, 0.3),                   // inclination [rad]
            (0.0, std::f64::consts::TAU), // phase
            (100.0, 50_000.0),            // body radius [m]
            1_000_000,                    // nominal population
            0xC0FF_EE00_1234_5678,        // seed
        )
        .expect("valid belt description")
    }

    fn graph() -> (FrameGraph, mps_cosmos::frames::FrameId) {
        let mut g = FrameGraph::new();
        let root = g.add_root();
        (g, root)
    }

    /// The same index must produce the same particle, bit for bit.
    #[test]
    fn belt_particle_is_deterministic() {
        let (_g, root) = graph();
        let b = spec(root);
        for index in [0u64, 1, 7, 12_345, 999_999] {
            let first = b.particle(index);
            let again = b.particle(index);
            assert_eq!(
                first.anchored.local().xyz().0.to_bits(),
                again.anchored.local().xyz().0.to_bits()
            );
            assert_eq!(first.radius_m.to_bits(), again.radius_m.to_bits());
            assert_eq!(first.anchored.frame(), root);
        }

        // Different indices are different bodies (a hash collision here would mean the
        // mixer is broken, not that the test is unlucky).
        assert_ne!(
            b.particle(1).anchored.local().xyz(),
            b.particle(2).anchored.local().xyz()
        );
    }

    /// The derived particle stays inside the family the description declares.
    #[test]
    fn belt_particle_stays_inside_the_declared_family() {
        let (_g, root) = graph();
        let b = spec(root);
        // Perihelion/aphelion bounds over the whole family: a in [3.1e11, 4.9e11],
        // e in [0, 0.2].
        let min_r = 3.1e11 * (1.0 - 0.2);
        let max_r = 4.9e11 * (1.0 + 0.2);
        for index in 0..500u64 {
            let p = b.particle(index);
            let r = p.anchored.local().to_vector().length();
            assert!(
                r >= min_r * 0.999 && r <= max_r * 1.001,
                "index {index}: r = {r:e} outside [{min_r:e}, {max_r:e}]"
            );
            assert!(
                (100.0..=50_000.0).contains(&p.radius_m),
                "index {index}: radius {} outside the declared range",
                p.radius_m
            );
        }
    }

    /// A description that cannot mean anything is rejected at construction time.
    #[test]
    fn belt_description_is_validated() {
        let (_g, root) = graph();
        assert_eq!(
            BeltSpec::new(
                root,
                0.0,
                (1.0, 2.0),
                (0.0, 0.1),
                (0.0, 0.1),
                (0.0, 1.0),
                (1.0, 2.0),
                10,
                1
            )
            .unwrap_err(),
            BeltError::InvalidMu
        );
        assert_eq!(
            BeltSpec::new(
                root,
                1.0,
                (1.0, 2.0),
                (0.0, 0.1),
                (0.0, 0.1),
                (0.0, 1.0),
                (1.0, 2.0),
                0,
                1
            )
            .unwrap_err(),
            BeltError::EmptyBelt
        );
        // Reversed range.
        assert_eq!(
            BeltSpec::new(
                root,
                1.0,
                (2.0, 1.0),
                (0.0, 0.1),
                (0.0, 0.1),
                (0.0, 1.0),
                (1.0, 2.0),
                10,
                1
            )
            .unwrap_err(),
            BeltError::InvalidRange
        );
        // Escape eccentricity: e >= 1 is not an orbit.
        assert_eq!(
            BeltSpec::new(
                root,
                1.0,
                (1.0, 2.0),
                (0.0, 1.0),
                (0.0, 0.1),
                (0.0, 1.0),
                (1.0, 2.0),
                10,
                1
            )
            .unwrap_err(),
            BeltError::InvalidRange
        );
    }

    /// A near-field query in the wrong frame is an error, not an empty list: an empty list
    /// would hide a unit mix-up.
    #[test]
    fn belt_query_refuses_a_foreign_frame() {
        let (mut g, root) = graph();
        let other = g.add_root();
        let b = spec(root);
        assert_eq!(
            b.particles_near(Anchored::new(other, Position::ORIGIN), 1.0e9, 16)
                .unwrap_err(),
            BeltError::ForeignFrame
        );
        // In its own frame it is a no-op when nothing lands inside the radius: the region
        // is tiny compared with the belt.
        let hits = b
            .particles_near(Anchored::new(root, Position::ORIGIN), 1.0e9, 64)
            .unwrap();
        assert!(hits.len() <= 64, "the budget is a hard cap");
    }

    /// A comet is an orbit, so the same anomaly must give the same position, and the
    /// stored anomaly must agree with `state()`.
    #[test]
    fn comet_position_follows_its_elements() {
        let (mut g, root) = graph();
        let _ = g.add_sector(
            root,
            mps_cosmos::sector::SectorLattice::new(53).unwrap(),
            mps_cosmos::sector::SectorIndex::ORIGIN,
        );
        let elements = OrbitalElements {
            semi_major_axis: 3.0e12,
            eccentricity: 0.7,
            inclination: 0.9,
            raan: 1.0,
            argument_of_periapsis: 2.0,
            true_anomaly: 0.5,
        };
        let comet = CometOrbit {
            parent: root,
            elements,
            mu: 1.327_124_400_18e20,
        };
        let state = comet.state().expect("valid elements");
        let at = comet.anchored_at(0.5).expect("valid anomaly");
        assert_eq!(at.frame(), root);
        assert_eq!(at.local().xyz().0, state.position.x);
        assert_eq!(at.local().xyz().1, state.position.y);
        assert_eq!(at.local().xyz().2, state.position.z);

        // Perihelion is closer than aphelion, as the elements say.
        let peri = comet.anchored_at(0.0).expect("perihelion");
        let apo = comet.anchored_at(std::f64::consts::PI).expect("aphelion");
        assert!(
            peri.local().to_vector().length() < apo.local().to_vector().length(),
            "e = 0.7 must put perihelion inside aphelion"
        );
    }
}
