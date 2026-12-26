#[cfg(test)]
mod tests {
    use mps_core::rapier::chem_vessel::*;

    #[test]
    fn catalogue_exposes_common_vessels_and_capacities() {
        assert!(vessel_count() >= 12);
        let beaker = vessel_by_id("beaker_250").expect("beaker template");
        assert_eq!(beaker.kind, VesselKind::Beaker);
        assert_eq!(beaker.nominal_capacity_ml, 250.0);
        assert_eq!(beaker.material, VesselMaterial::BorosilicateGlass);
        assert!((vessel_capacity_m3(beaker).unwrap() - 250.0e-6).abs() < 1.0e-15);
        assert_eq!(vessels_by_kind(VesselKind::Beaker).len(), 2);
        assert!(vessel_by_id("missing").is_none());
    }

    #[test]
    fn profiles_are_ordered_and_fit_the_nominal_height() {
        for vessel in COMMON_VESSELS {
            assert!(vessel.profile.len() >= 2);
            assert_eq!(vessel.profile[0].height_m, 0.0);
            assert!(vessel.profile.last().unwrap().height_m <= vessel.height_m);
            let mut previous = -1.0;
            for point in vessel.profile {
                assert!(point.height_m > previous);
                assert!(point.outer_radius_m > vessel.wall_thickness_m);
                previous = point.height_m;
            }
        }
    }

    #[test]
    fn compound_shape_has_a_bottom_and_wall_boxes() {
        let beaker = vessel_by_id("beaker_250").expect("beaker template");
        let shape = vessel_compound_shape(beaker, 8).expect("beaker collider");
        let compound = shape.as_compound().expect("compound shape");
        assert_eq!(compound.shapes().len(), 1 + 8);

        let flask = vessel_by_id("erlenmeyer_250").expect("flask template");
        let shape = vessel_compound_shape(flask, 8).expect("flask collider");
        let compound = shape.as_compound().expect("compound shape");
        assert_eq!(compound.shapes().len(), 1 + 4 * 8);
    }

    #[test]
    fn invalid_segment_counts_are_rejected() {
        let beaker = vessel_by_id("beaker_250").expect("beaker template");
        assert!(vessel_compound_shape(beaker, 3).is_none());
        assert!(vessel_compound_shape(beaker, 129).is_none());
    }
}
