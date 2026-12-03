//! Test mirror for `mps_cosmos::body_role` (mirrors `crates/mps-cosmos/src/body_role.rs`).
//!
//! The properties under test are the ones the design rests on: a declaration is never rejected
//! because a frame disagrees, a contradiction is *reported*, and a looked-up class cannot belong
//! to a body that was removed.

#[cfg(test)]
mod tests {
    use mps_cosmos::body_role::BodyClass;
    use mps_cosmos::frames::{FrameGraph, FrameId, FrameLevel};
    use mps_cosmos::star_system::{PlanetClass, StarSpec, StarSystem};

    fn galaxy() -> (FrameGraph, FrameId) {
        let mut g = FrameGraph::new();
        let galaxy = g.add_root_leveled(FrameLevel::Galaxy);
        (g, galaxy)
    }

    /// A planet declared on a planet frame agrees; the same declaration on a galaxy frame is
    /// reported as a contradiction. The class itself is never changed by the check.
    #[test]
    fn contradiction_is_reported_not_enforced() {
        let class = BodyClass::Planet {
            system: FrameId::from_index(7),
            class: PlanetClass::Barycenter,
        };
        assert!(
            !class.contradicts_frame_level(Some(FrameLevel::Planet)),
            "a planet on a planet frame is consistent"
        );
        assert!(
            class.contradicts_frame_level(Some(FrameLevel::Galaxy)),
            "a planet on a galaxy frame is a contradiction worth reporting"
        );
        assert!(
            !class.contradicts_frame_level(None),
            "a frame with no declared level cannot disagree"
        );
    }

    /// Every variant names a frame, and that frame is what diagnostics resolve.
    #[test]
    fn every_class_names_a_primary_frame() {
        let frame = FrameId::from_index(3);
        let classes = [
            BodyClass::Star { system: frame },
            BodyClass::Planet {
                system: frame,
                class: PlanetClass::Barycenter,
            },
            BodyClass::Planet {
                system: frame,
                class: PlanetClass::SingleStar { star: 1 },
            },
            BodyClass::Satellite { primary: frame },
            BodyClass::Comet { system: frame },
            BodyClass::Asteroid { system: frame },
        ];
        for class in classes {
            assert_eq!(class.primary_frame(), frame);
        }
    }

    /// A star is consistent with the two levels that carry one; a satellite only with a satellite
    /// frame. This pins the table so a new level cannot silently become "compatible with anything".
    #[test]
    fn class_compatibility_table_is_pinned() {
        let star = BodyClass::Star {
            system: FrameId::from_index(1),
        };
        assert!(!star.contradicts_frame_level(Some(FrameLevel::StellarSystem)));
        assert!(!star.contradicts_frame_level(Some(FrameLevel::Barycenter)));
        assert!(star.contradicts_frame_level(Some(FrameLevel::Planet)));

        let satellite = BodyClass::Satellite {
            primary: FrameId::from_index(1),
        };
        assert!(!satellite.contradicts_frame_level(Some(FrameLevel::Satellite)));
        assert!(satellite.contradicts_frame_level(Some(FrameLevel::Planet)));

        // A comet or a belt fragment lives in the frame its orbit is expressed in, so the coarse
        // frames are all acceptable and only a satellite frame is not.
        let comet = BodyClass::Comet {
            system: FrameId::from_index(1),
        };
        assert!(!comet.contradicts_frame_level(Some(FrameLevel::Sector)));
        assert!(!comet.contradicts_frame_level(Some(FrameLevel::StellarSystem)));
        assert!(comet.contradicts_frame_level(Some(FrameLevel::Satellite)));
    }

    /// The class does not depend on the frame existing: a host may classify a body before it
    /// builds the frame the class names.
    #[test]
    fn a_class_may_name_a_frame_that_does_not_exist_yet() {
        let (mut g, galaxy) = galaxy();
        let system = StarSystem::build(
            &mut g,
            galaxy,
            1.327_124_400_18e20,
            &[StarSpec::centred(1.989e30)],
        )
        .expect("valid system");
        // A class naming a frame id that was never created is still a legal declaration; the
        // value is the host's statement, and resolving it is a separate question.
        let class = BodyClass::Planet {
            system: FrameId::from_index(999),
            class: PlanetClass::Barycenter,
        };
        assert_ne!(class.primary_frame(), system.system());
        assert!(g.frame(class.primary_frame()).is_none());
    }
}
