//! Unit tests for the pure Voronoi pre-fracture math (`mps-formula::voronoi`):
//! cell geometry, volume/centroid correctness, fragment box-fitting, and
//! input validation.

#[cfg(test)]
mod tests {
    use mps_formula::ffi::{FractureFragmentDesc, Vec3};
    use mps_formula::voronoi::{MAX_VORONOI_SEEDS, voronoi_cell, voronoi_fragments_from_seeds};

    fn v3(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3 { x, y, z }
    }

    fn unit_box() -> (Vec3, Vec3) {
        (v3(-1.0, -1.0, -1.0), v3(1.0, 1.0, 1.0))
    }

    fn template() -> FractureFragmentDesc {
        FractureFragmentDesc {
            local_center: Vec3::default(),
            half_extents: Vec3::default(),
            initial_velocity: Vec3::default(),
            density: 1000.0,
            friction: 0.5,
            restitution: 0.1,
        }
    }

    #[test]
    fn single_seed_cell_equals_aabb() {
        let (lo, hi) = unit_box();
        let cell = voronoi_cell(v3(0.0, 0.0, 0.0), &[], lo, hi).unwrap();
        assert_eq!(cell.vertices.len(), 8);
        assert!((cell.volume - 8.0).abs() < 1.0e-9);
        assert!(cell.centroid.x.abs() < 1.0e-9);
        assert!(cell.centroid.y.abs() < 1.0e-9);
        assert!(cell.centroid.z.abs() < 1.0e-9);
    }

    #[test]
    fn two_seeds_split_volume_evenly() {
        let (lo, hi) = unit_box();
        let center = v3(-0.5, 0.0, 0.0);
        let neighbors = [v3(0.5, 0.0, 0.0)];
        let cell = voronoi_cell(center, &neighbors, lo, hi).unwrap();
        // The bisector plane is x = 0, so the cell is [-1,0]×[-1,1]² (volume 4).
        assert!((cell.volume - 4.0).abs() < 1.0e-9);
        assert!((cell.centroid.x - (-0.5)).abs() < 1.0e-9);
        // Every vertex lies on the x <= 0 side.
        assert!(cell.vertices.iter().all(|v| v.x <= 1.0e-9));
    }

    #[test]
    fn four_seeds_cells_fill_box() {
        let (lo, hi) = unit_box();
        let seeds = [
            v3(-0.5, 0.0, -0.5),
            v3(0.5, 0.0, -0.5),
            v3(-0.5, 0.0, 0.5),
            v3(0.5, 0.0, 0.5),
        ];
        let mut total = 0.0;
        for (index, seed) in seeds.iter().copied().enumerate() {
            let neighbors: Vec<Vec3> = seeds
                .iter()
                .copied()
                .enumerate()
                .filter_map(|(j, s)| if j != index { Some(s) } else { None })
                .collect();
            let cell = voronoi_cell(seed, &neighbors, lo, hi).unwrap();
            // A symmetric 2x2 quad grid quarters the box.
            assert!((cell.volume - 2.0).abs() < 1.0e-9);
            total += cell.volume;
        }
        assert!((total - 8.0).abs() < 1.0e-9);
    }

    #[test]
    fn fragments_match_cells_and_template() {
        let (lo, hi) = unit_box();
        let seeds = [v3(-0.5, 0.0, 0.0), v3(0.5, 0.0, 0.0)];
        let frags = voronoi_fragments_from_seeds(lo, hi, &seeds, template(), 0.0).unwrap();
        assert_eq!(frags.len(), 2);
        // First fragment box-fits the [-1,0]×[-1,1]² cell.
        assert!((frags[0].local_center.x - (-0.5)).abs() < 1.0e-9);
        assert!((frags[0].half_extents.x - 0.5).abs() < 1.0e-9);
        assert!((frags[0].half_extents.y - 1.0).abs() < 1.0e-9);
        // Template fields pass through.
        assert!((frags[0].density - 1000.0).abs() < 1.0e-12);
        assert!((frags[0].friction - 0.5).abs() < 1.0e-12);
        assert!((frags[0].restitution - 0.1).abs() < 1.0e-12);
        assert!(frags[0].initial_velocity.x == 0.0);
    }

    #[test]
    fn shrink_reduces_half_extents() {
        let (lo, hi) = unit_box();
        let seeds = [v3(-0.5, 0.0, 0.0), v3(0.5, 0.0, 0.0)];
        let frags = voronoi_fragments_from_seeds(lo, hi, &seeds, template(), 0.1).unwrap();
        // half 0.5 → 0.5 * (1 - 2*0.1) = 0.4
        assert!((frags[0].half_extents.x - 0.4).abs() < 1.0e-9);
        assert!((frags[0].half_extents.y - 0.8).abs() < 1.0e-9);
    }

    #[test]
    fn duplicate_seeds_are_merged() {
        let (lo, hi) = unit_box();
        let seeds = [v3(-0.5, 0.0, 0.0), v3(-0.5, 0.0, 0.0), v3(0.5, 0.0, 0.0)];
        let frags = voronoi_fragments_from_seeds(lo, hi, &seeds, template(), 0.0).unwrap();
        assert_eq!(frags.len(), 2);
    }

    #[test]
    fn invalid_inputs_rejected() {
        let (lo, hi) = unit_box();
        let seeds = [v3(-0.5, 0.0, 0.0), v3(0.5, 0.0, 0.0)];
        // No seeds.
        assert!(voronoi_fragments_from_seeds(lo, hi, &[], template(), 0.0).is_none());
        // Inverted / flat AABB.
        assert!(voronoi_fragments_from_seeds(hi, lo, &seeds, template(), 0.0).is_none());
        assert!(
            voronoi_fragments_from_seeds(
                v3(-1.0, 0.0, -1.0),
                v3(1.0, 0.0, 1.0),
                &seeds,
                template(),
                0.0
            )
            .is_none()
        );
        // Out-of-range shrink.
        assert!(voronoi_fragments_from_seeds(lo, hi, &seeds, template(), 0.5).is_none());
        assert!(voronoi_fragments_from_seeds(lo, hi, &seeds, template(), -0.1).is_none());
        assert!(voronoi_fragments_from_seeds(lo, hi, &seeds, template(), f64::NAN).is_none());
        // Non-finite seed.
        assert!(
            voronoi_fragments_from_seeds(
                lo,
                hi,
                &[v3(0.0, 0.0, 0.0), v3(f64::NAN, 0.0, 0.0)],
                template(),
                0.0
            )
            .is_none()
        );
        // Invalid cell input (flat box, non-finite).
        assert!(
            voronoi_cell(
                v3(0.0, 0.0, 0.0),
                &[],
                v3(-1.0, 0.0, -1.0),
                v3(1.0, 0.0, 1.0)
            )
            .is_none()
        );
        assert!(voronoi_cell(v3(f64::INFINITY, 0.0, 0.0), &[], lo, hi).is_none());
    }

    #[test]
    fn seed_count_cap_enforced() {
        let (lo, hi) = unit_box();
        let seeds: Vec<Vec3> = (0..=MAX_VORONOI_SEEDS)
            .map(|i| v3(-1.0 + 2.0 * i as f64 / MAX_VORONOI_SEEDS as f64, 0.0, 0.0))
            .collect();
        assert_eq!(seeds.len(), MAX_VORONOI_SEEDS + 1);
        assert!(voronoi_fragments_from_seeds(lo, hi, &seeds, template(), 0.0).is_none());
        // Exactly at the cap is accepted (degenerate slivers get skipped, but
        // a subset of cells remains valid).
        let seeds = &seeds[..MAX_VORONOI_SEEDS];
        let frags = voronoi_fragments_from_seeds(lo, hi, seeds, template(), 0.0).unwrap();
        assert!(!frags.is_empty());
    }

    #[test]
    fn aabb_and_seed_non_finite_values_are_rejected() {
        let (lo, hi) = unit_box();
        let seeds = [v3(-0.5, 0.0, 0.0), v3(0.5, 0.0, 0.0)];
        assert!(voronoi_cell(v3(f64::NAN, 0.0, 0.0), &[], lo, hi).is_none());
        assert!(voronoi_cell(v3(0.0, 0.0, 0.0), &[], v3(f64::NAN, -1.0, -1.0), hi).is_none());
        assert!(voronoi_cell(v3(0.0, 0.0, 0.0), &[], lo, v3(1.0, f64::INFINITY, 1.0)).is_none());
        assert!(
            voronoi_cell(v3(0.0, 0.0, 0.0), &[], lo, v3(1.0, 1.0, f64::NEG_INFINITY)).is_none()
        );
        // A zero-thickness box on any axis is not a volume.
        assert!(
            voronoi_cell(
                v3(0.0, 0.0, 0.0),
                &[],
                v3(-1.0, -1.0, 0.0),
                v3(1.0, 1.0, 0.0)
            )
            .is_none()
        );
        // Touching bounds (min == max) are rejected on every axis.
        assert!(
            voronoi_cell(
                v3(0.0, 0.0, 0.0),
                &[],
                v3(0.0, -1.0, -1.0),
                v3(0.0, 1.0, 1.0)
            )
            .is_none()
        );

        assert!(
            voronoi_fragments_from_seeds(
                v3(f64::INFINITY, -1.0, -1.0),
                hi,
                &seeds,
                template(),
                0.0
            )
            .is_none()
        );
        assert!(
            voronoi_fragments_from_seeds(lo, v3(1.0, f64::NAN, 1.0), &seeds, template(), 0.0)
                .is_none()
        );
        assert!(
            voronoi_fragments_from_seeds(
                lo,
                hi,
                &[v3(0.0, f64::NEG_INFINITY, 0.0)],
                template(),
                0.0
            )
            .is_none()
        );
        assert!(voronoi_fragments_from_seeds(lo, hi, &seeds, template(), f64::INFINITY).is_none());
        assert!(
            voronoi_fragments_from_seeds(lo, hi, &seeds, template(), f64::NEG_INFINITY).is_none()
        );
    }

    #[test]
    fn coincident_neighbor_does_not_poison_the_cell() {
        let (lo, hi) = unit_box();
        // A neighbor sitting on the seed has no bisector; the cell is the box.
        let cell = voronoi_cell(v3(0.0, 0.0, 0.0), &[v3(0.0, 0.0, 0.0)], lo, hi).unwrap();
        assert!((cell.volume - 8.0).abs() < 1.0e-8);
        assert!(cell.vertices.iter().all(|v| v.x.is_finite()));
    }

    #[test]
    fn seed_outside_the_box_still_yields_a_finite_cell() {
        let (lo, hi) = unit_box();
        let cell = voronoi_cell(v3(5.0, 0.0, 0.0), &[v3(-5.0, 0.0, 0.0)], lo, hi).unwrap();
        assert!(cell.volume.is_finite() && cell.volume > 0.0);
        assert!(cell.centroid.x.is_finite());
        // The bisector is x = 0, so the outside seed owns the +x half.
        assert!(cell.vertices.iter().all(|v| v.x >= -1.0e-8));
    }

    #[test]
    fn many_neighbors_prune_without_panicking() {
        let (lo, hi) = unit_box();
        // Past EXACT_NEIGHBOR_LIMIT (48) the cell switches to a pruned plane set.
        let neighbors: Vec<Vec3> = (0..64)
            .map(|i| {
                let a = (i as f64) * 0.17;
                v3(0.2 * a.cos(), 0.2 * a.sin(), 0.05 * ((i % 5) as f64 - 2.0))
            })
            .collect();
        let cell = voronoi_cell(v3(0.0, 0.0, 0.0), &neighbors, lo, hi);
        if let Some(cell) = cell {
            assert!(cell.volume.is_finite() && cell.volume > 0.0);
            assert!(cell.volume < 8.0 + 1.0e-6);
            assert!(
                cell.vertices
                    .iter()
                    .all(|v| v.x.is_finite() && v.y.is_finite())
            );
        }
    }

    #[test]
    fn all_duplicate_seeds_collapse_to_one_fragment() {
        let (lo, hi) = unit_box();
        let seeds = [v3(0.1, 0.0, 0.0); 8];
        let frags = voronoi_fragments_from_seeds(lo, hi, &seeds, template(), 0.0).unwrap();
        assert_eq!(frags.len(), 1);
        assert!((frags[0].half_extents.x - 1.0).abs() < 1.0e-8);
        assert!((frags[0].half_extents.y - 1.0).abs() < 1.0e-8);
        assert!((frags[0].half_extents.z - 1.0).abs() < 1.0e-8);
    }

    #[test]
    fn shrink_just_below_half_stays_positive() {
        let (lo, hi) = unit_box();
        let seeds = [v3(0.0, 0.0, 0.0)];
        let frags = voronoi_fragments_from_seeds(lo, hi, &seeds, template(), 0.499).unwrap();
        assert!(frags[0].half_extents.x > 0.0);
        assert!(frags[0].half_extents.x < 0.01);
        // 0.5 is the open end of the legal range.
        assert!(voronoi_fragments_from_seeds(lo, hi, &seeds, template(), 0.5).is_none());
    }

    #[test]
    fn huge_but_finite_box_does_not_panic() {
        let lo = v3(-1.0e150, -1.0e150, -1.0e150);
        let hi = v3(1.0e150, 1.0e150, 1.0e150);
        // Volume is (2e150)^3, so the centroid weights overflow to NaN and the
        // cell is still returned. The contract under test is "no panic", not
        // a finite centroid — callers must not feed a domain this large.
        let cell = voronoi_cell(v3(0.0, 0.0, 0.0), &[], lo, hi);
        assert!(cell.is_some());
    }
}
