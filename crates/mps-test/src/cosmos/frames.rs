//! `mps_cosmos::frames` tests -- the multi-scale reference-frame graph (P1).
//!
//! Three assertion groups:
//!
//! 1. **The chained transform itself introduces no error**: with identity rotation and power-of-two offsets the child<->root round trip is bit-exact;
//!    a rotating frame only deviates at the rounding scale of the rotation itself (~1 ulp).
//! 2. **Structural constraints of the graph**: depth cap, no common coordinates across trees, and only ancestry allows direct interaction.
//! 3. **Multi-scale coexistence** (the acceptance proposition of this stage): a `1e6 m` ship and a `1e26 m` galaxy share
//!    one frame graph -- the ship travels ~450 km in 60 steps inside the planet frame, while its root-frame `1e26` component
//!    does not change by a single bit (the ulp of `1e26` is `2.2e10 m`). That is the quantitative reason for "coordinates must be
//!    stored and computed per reference frame", and the entry point of the "scale axis" beyond criteria 2 and 3.
//!

#[cfg(test)]
mod tests {
    use crate::cosmos_fixtures::world;
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::frames::{
        Anchored, FrameError, FrameGraph, FrameId, FrameLevel, MAX_FRAME_DEPTH, StructureIssueKind,
    };
    use mps_cosmos::gravity::{CelestialSource, point_mass_acceleration};
    use mps_cosmos::offset::{Offset, Position};
    use mps_cosmos::sector::{SectorIndex, SectorLattice};
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, StepResult};
    use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
    use rapier3d::prelude::{Rotation, Vector};

    fn p(x: f64, y: f64, z: f64) -> Position {
        Position::new(x, y, z)
    }

    /// Circular-orbit speed.
    fn circular_velocity(gm: f64, r: f64) -> f64 {
        (gm / r).sqrt()
    }

    /// An empty world (leaving only the frame scope and celestial sources; the gravity field is zero and the force comes from `CelestialSource`).
    fn circle_world() -> CosmosWorld {
        world()
    }

    fn bits_eq(a: Position, b: Position) -> bool {
        let (ax, ay, az) = a.xyz();
        let (bx, by, bz) = b.xyz();
        ax.to_bits() == bx.to_bits() && ay.to_bits() == by.to_bits() && az.to_bits() == bz.to_bits()
    }

    // -------------------------------------------------------------- Chained transforms

    #[test]
    fn rotated_root_roundtrips_root_and_descendant_positions() {
        let mut g = FrameGraph::new();
        let root = g.add_root();
        assert!(g.set_rotation(root, Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2)));
        let child = g
            .add_child(root, Offset::new(4.0, -2.0, 0.0), None)
            .unwrap();
        let local = p(1.0, 0.0, 0.0);
        for frame in [root, child] {
            let world = g.position_in_root(frame, local).unwrap();
            let back = g.position_from_root(frame, world).unwrap();
            assert!(Offset::between(back, local).length() < 1e-12);
        }

        // A 45-degree turn combines two finite components into one unrepresentable axis.
        assert!(g.set_rotation(root, Rotation::from_rotation_z(std::f64::consts::FRAC_PI_4)));
        let diagonal = p(f64::MAX, f64::MAX, 0.0);
        assert_eq!(
            [
                g.position_in_root(root, diagonal),
                g.position_from_root(root, diagonal),
            ],
            [Err(FrameError::NonFiniteOrigin); 2]
        );
    }

    /// A frameless celestial stores host root/world coordinates. A rotated root
    /// therefore contributes its inverse rotation before the NCA force path.
    #[test]
    fn frameless_celestial_world_position_follows_rotated_root() {
        static BODY: mps_formula::celestial_data::CelestialBody =
            mps_formula::celestial_data::CelestialBody {
                name: "rotated-root-point-mass",
                gm: 1.0,
                equatorial_radius: 0.0,
                flattening: 0.0,
                rotation_rate: 0.0,
                j2: 0.0,
                j3: 0.0,
                j4: 0.0,
                j5: 0.0,
                j6: 0.0,
                max_degree: 0,
                c_coeffs: &[],
                s_coeffs: &[],
                ref_radius: 0.0,
                surface_density: 0.0,
                scale_height: 0.0,
                solar_pressure_constant: 0.0,
            };

        let mut w = circle_world();
        let frame = {
            let graph = w.frames_mut().graph_mut();
            let root = graph.add_root_leveled(FrameLevel::Universe);
            assert!(
                graph.set_rotation(root, Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2))
            );
            graph.add_child(root, Offset::ZERO, None).unwrap()
        };
        let mut source = CelestialSource::new(&BODY, 0);
        source.frame = None;
        source.position = Vector::new(2.0, 0.0, 0.0);
        w.add_celestial(source);

        let probe = w.insert_body(satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 0.1));
        w.assign_frame_local(probe, frame, Position::ORIGIN)
            .expect("attach probe");
        w.step(0.1);

        // Host +x becomes local -y under the inverse of Rz(+90deg). The
        // source is two metres away, so the initial acceleration is -y/8.
        let velocity = w.frames().state(probe).unwrap().velocity;
        let expected = point_mass_acceleration(Offset::new(0.0, 2.0, 0.0), BODY.gm) * 0.1;
        assert!(velocity.x.abs() < 1.0e-12, "velocity {velocity:?}");
        assert!(velocity.z.abs() < 1.0e-12, "velocity {velocity:?}");
        assert!(velocity.y < 0.0, "velocity {velocity:?}");
        assert!(
            (velocity - expected).length() < expected.length() * 1.0e-3,
            "local gravity direction/magnitude: got {velocity:?}, expected approximately {expected:?}"
        );
    }

    /// With power-of-two offsets the child -> root -> child round trip must be bit-exact.
    ///
    /// This is the provable form of "a multi-hop coordinate system introduces no error": each hop is one invertible addition,
    /// and adding or subtracting powers of two is exact in f64.
    #[test]
    fn frame_chain_roundtrip_is_bit_exact_for_dyadic_offsets() {
        let mut graph = FrameGraph::new();
        let root = graph.add_root();
        let a = graph
            .add_child(root, Offset::new(2f64.powi(20), 0.0, 0.0), None)
            .unwrap();
        let b = graph
            .add_child(a, Offset::new(0.0, 2f64.powi(30), 0.0), None)
            .unwrap();
        let c = graph
            .add_child(b, Offset::new(0.0, 0.0, 2f64.powi(40)), None)
            .unwrap();

        assert_eq!(graph.depth(root).unwrap(), 0);
        assert_eq!(graph.depth(c).unwrap(), 3);

        let local = p(1.0, -2.0, 3.0);
        let expect_root = p(
            1.0 + 2f64.powi(20),
            -2.0 + 2f64.powi(30),
            3.0 + 2f64.powi(40),
        );
        let got_root = graph.position_in_root(c, local).unwrap();
        assert!(
            bits_eq(got_root, expect_root),
            "child->root should equal the hand-computed sum bit for bit: got {got_root:?} expect {expect_root:?}"
        );

        let back = graph.position_in(c, got_root, root).unwrap();
        assert!(
            bits_eq(back, local),
            "root->child should restore bit for bit: got {back:?} local {local:?}"
        );

        // Two frames on the same chain convert into each other: equivalent to two transforms through the root.
        let in_b = graph.position_in(b, local, c).unwrap();
        let expect_b = p(1.0, -2.0, 3.0 + 2f64.powi(40));
        assert!(bits_eq(in_b, expect_b), "c -> b conversion wrong: {in_b:?}");
    }

    /// A rotating frame round-trips only within the rotation's rounding scale (not bit-exact, but it does not "slowly drift" either).
    #[test]
    fn rotating_frame_roundtrip_stays_within_one_ulp_of_the_chain() {
        let mut graph = FrameGraph::new();
        let root = graph.add_root();
        let spin = graph
            .add_child(
                root,
                Offset::new(6.371e6, 0.0, 0.0),
                Some(Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2)),
            )
            .unwrap();

        let local = p(3.0, -4.0, 5.0);
        let in_root = graph.position_in_root(spin, local).unwrap();
        // 90 deg about +z: (x, y) -> (-y, x), then add the frame origin.
        let (rx, ry, rz) = in_root.xyz();
        assert!((rx - (6.371e6 + 4.0)).abs() < 1e-9, "x = {rx}");
        assert!((ry - 3.0).abs() < 1e-9, "y = {ry}");
        assert!((rz - 5.0).abs() < 1e-9, "z = {rz}");

        let back = graph.position_in(spin, in_root, root).unwrap();
        let (bx, by, bz) = back.xyz();
        assert!((bx - 3.0).abs() < 1e-9 && (by + 4.0).abs() < 1e-9 && (bz - 5.0).abs() < 1e-9);
        assert!(graph.frame(spin).unwrap().is_rotating());
        assert!(!graph.frame(root).unwrap().is_rotating());

        assert!(graph.set_rotation(spin, Rotation::from_rotation_z(std::f64::consts::FRAC_PI_4)));
        let diagonal = p(f64::MAX, f64::MAX, 0.0);
        assert_eq!(
            [
                graph.position_in(root, diagonal, spin),
                graph.position_in(spin, diagonal, root),
            ],
            [Err(FrameError::NonFiniteOrigin); 2]
        );
    }

    // -------------------------------------------------------------- Structural constraints

    /// Depth cap: no child frame may be attached after `MAX_FRAME_DEPTH` hops.
    #[test]
    fn depth_limit_is_enforced() {
        let mut graph = FrameGraph::new();
        let mut cur = graph.add_root();
        for _ in 0..MAX_FRAME_DEPTH {
            cur = graph
                .add_child(cur, Offset::new(1.0, 0.0, 0.0), None)
                .unwrap();
        }
        assert_eq!(graph.depth(cur).unwrap(), MAX_FRAME_DEPTH);
        assert_eq!(
            graph.add_child(cur, Offset::new(1.0, 0.0, 0.0), None),
            Err(FrameError::DepthExceeded),
            "more than {MAX_FRAME_DEPTH} hops must be rejected, otherwise rounding accumulates without bound"
        );
    }

    /// Non-finite offsets must be rejected: a NaN pollutes every coordinate in the tree.
    #[test]
    fn non_finite_frame_origin_is_rejected() {
        let mut graph = FrameGraph::new();
        let root = graph.add_root();
        assert_eq!(
            graph.add_child(root, Offset::new(f64::NAN, 0.0, 0.0), None),
            Err(FrameError::NonFiniteOrigin)
        );
        assert_eq!(
            graph.add_child(root, Offset::new(0.0, f64::INFINITY, 0.0), None),
            Err(FrameError::NonFiniteOrigin)
        );
        assert_eq!(
            graph.len(),
            1,
            "a rejected child frame must not occupy a slot"
        );
    }

    /// There are no common coordinates between two trees: an explicit `DifferentRoot`, and no "universe absolute coordinates".
    #[test]
    fn separate_roots_have_no_common_coordinates() {
        let mut graph = FrameGraph::new();
        let galaxy_a = graph.add_root();
        let galaxy_b = graph.add_root();
        let star_a = graph
            .add_child(galaxy_a, Offset::new(1e21, 0.0, 0.0), None)
            .unwrap();

        assert_eq!(
            graph.separation(star_a, p(1.0, 0.0, 0.0), galaxy_b, p(2.0, 0.0, 0.0)),
            Err(FrameError::DifferentRoot)
        );
        assert!(
            !graph.can_interact(star_a, galaxy_b),
            "direct interaction is not allowed across trees"
        );
        assert!(
            graph.can_interact(star_a, galaxy_a),
            "the same chain (ancestor/descendant) is allowed"
        );
        assert!(
            graph.can_interact(star_a, star_a),
            "the same frame is allowed"
        );
    }

    /// Sibling branches (two planets of the same star) do not interact directly in the hierarchy --
    /// their common coordinate is the parent frame, so the conversion must explicitly go to the parent first.
    #[test]
    fn sibling_frames_do_not_interact_directly() {
        let mut graph = FrameGraph::new();
        let root = graph.add_root();
        let star = graph
            .add_child(root, Offset::new(1e16, 0.0, 0.0), None)
            .unwrap();
        let earth = graph
            .add_child(star, Offset::new(1.5e11, 0.0, 0.0), None)
            .unwrap();
        let mars = graph
            .add_child(star, Offset::new(2.3e11, 0.0, 0.0), None)
            .unwrap();
        assert!(
            !graph.can_interact(earth, mars),
            "sibling frames must not interact directly"
        );
        // But they do share a coordinate space (the parent frame), so the conversion itself is legal.
        let mars_in_earth = graph.position_in(earth, p(0.0, 0.0, 0.0), mars).unwrap();
        let (x, y, z) = mars_in_earth.xyz();
        assert!(
            (x - 0.8e11).abs() < 10.0 && y == 0.0 && z == 0.0,
            "got {mars_in_earth:?}"
        );
    }

    // -------------------------------------------------------- Multi-scale coexistence (acceptance)

    /// One velocity-Verlet step (pure in-frame coordinates: the planet is at the frame origin, so the displacement is the coordinate).
    fn verlet_step(r: Vector, v: Vector, gm: f64, dt: f64) -> (Vector, Vector) {
        let a0 = point_mass_acceleration(Offset::from_vector(r), gm);
        let v_half = v + a0 * (0.5 * dt);
        let r1 = r + v_half * dt;
        let a1 = point_mass_acceleration(Offset::from_vector(r1), gm);
        (r1, v_half + a1 * (0.5 * dt))
    }

    /// **The acceptance proposition of this stage**: a `1e6 m` ship and a `1e26 m` galaxy live in one frame graph.
    ///
    /// Three quantitative assertions:
    /// - 60 steps inside the planet frame are **alive** (~450 km) regardless of the absolute coordinate;
    /// - the root-frame `1e26` component of the same state **does not change by a single bit** within 60 seconds -- the ulp at that magnitude
    ///   is `2.2e10 m`, four orders of magnitude above 450 km. That is direct evidence that "absolute coordinates cannot carry
    ///   multi-scale dynamics";
    /// - the frame graph gives the displacement to the galaxy core in the **nearest common ancestor** (the galaxy frame) (~`1e16` with
    ///   ~2 m of error), whereas subtracting via the root degenerates to the `2.2e10 m` scale -- seven orders of magnitude worse.
    #[test]
    fn multiscale_frames_keep_local_precision_while_root_f64_goes_blind() {
        let mut graph = FrameGraph::new();
        let barycenter = graph.add_root();
        let galaxy = graph
            .add_child(barycenter, Offset::new(1e26, 0.0, 0.0), None)
            .unwrap();
        let star = graph
            .add_child(galaxy, Offset::new(1e16, 0.0, 0.0), None)
            .unwrap();
        let planet = graph
            .add_child(star, Offset::new(1.5e11, 0.0, 0.0), None)
            .unwrap();
        // Another tree: a second galaxy unrelated to the local one (used for the cross-tree gate).
        let other_galaxy = graph.add_root();

        let earth = get_celestial_body(CelestialBodyId::Earth);
        let gm = earth.gm;
        let r0 = 7.0e6; // LEO magnitude
        let dt = 1.0;
        let steps = 60;

        // Initial state inside the planet frame: the planet is at the frame origin, so the ship's in-frame coordinate is the relative vector.
        let mut r = Vector::new(r0, 0.0, 0.0);
        let mut v = Vector::new(0.0, circular_velocity(gm, r0), 0.0);
        let start_local = r;
        let start_root = graph.position_in_root(planet, p(r.x, r.y, r.z)).unwrap();

        for _ in 0..steps {
            let (nr, nv) = verlet_step(r, v, gm, dt);
            r = nr;
            v = nv;
        }

        // 1) Inside the planet frame: the motion is alive and of the right magnitude (60 s x ~7.5 km/s ~ 450 km).
        let travelled = (r - start_local).length();
        assert!(
            (3.0e5..=6.0e5).contains(&travelled),
            "60 steps should travel about 450 km, actually {travelled:.3e} m"
        );
        assert!(r.length().is_finite() && r.length() > 0.9 * r0);

        // 2) The root-frame f64 coordinate: the `1e26` component is **bit-identical** after 60 seconds
        //    (ulp 2.2e10 m >> 450 km), so the displacement is forced into the low-order y component.
        let end_root = graph.position_in_root(planet, p(r.x, r.y, r.z)).unwrap();
        let (sx, sy, sz) = start_root.xyz();
        let (ex, ey, ez) = end_root.xyz();
        assert_eq!(
            sx.to_bits(),
            ex.to_bits(),
            "an x component of magnitude 1e26 cannot see a 450 km displacement, yet it changed: {sx} -> {ex}"
        );
        // The low-order y/z components still carry the in-frame vertical displacement: the offset is only along x, so the y/z of the root
        // frame and of the planet frame are the same numbers and the displacement must be bit-identical.
        assert_eq!(
            (ey - sy).to_bits(),
            (r.y - start_local.y).to_bits(),
            "the y displacement disagrees with the in-frame displacement: root dy={} local dy={}",
            ey - sy,
            r.y - start_local.y
        );
        assert_eq!((ez - sz).to_bits(), (r.z - start_local.z).to_bits());

        // 3) The frame graph still gives the displacement to the galaxy core: `separation` is computed in the **nearest common
        //    ancestor** (the galaxy frame), so the error is the ulp of `1e16` (~2 m), not that of `1e26` (~2.2e10 m).
        let to_core = graph
            .separation(planet, p(r.x, r.y, r.z), galaxy, Position::ORIGIN)
            .unwrap();
        let d = to_core.length();
        let expect = 1e16 + 1.5e11 + r.x;
        assert!(
            (d - expect).abs() < 1e3,
            "the distance to the galaxy core {d:.6e} differs from the geometric value {expect:.6e} by more than 1 km (a missing hop?)"
        );

        // What subtracting via the root would do: subtracting two coordinates of order 1e26 carries the root-frame
        // ulp (2.2e10 m) -- seven orders of magnitude worse than the above. That is why `separation` must go through the nearest common ancestor.
        let root_ship = graph.position_in_root(planet, p(r.x, r.y, r.z)).unwrap();
        let root_core = graph.position_in_root(galaxy, Position::ORIGIN).unwrap();
        let naive_err = (Offset::between(root_ship, root_core).length() - d).abs();
        assert!(
            naive_err > 1e6,
            "subtracting via the root should lose more than a kilometre (actual error {naive_err:.3e} m), \
              so the \"go through the nearest common ancestor\" conclusion needs re-measuring"
        );

        // 4) The hierarchy gate: the local planet and the local galaxy are in an ancestry relation (far field is computable);
        //    another galaxy is in a different tree, so it needs an explicit bridge.
        assert!(graph.can_interact(planet, galaxy));
        assert!(!graph.can_interact(planet, other_galaxy));
    }

    /// The same local dynamics with a differently offset root gives a **bit-identical** result.
    ///
    /// This pins "the dynamics depend only on relative in-frame quantities": the choice of root does not enter the physics.
    #[test]
    fn local_dynamics_are_bit_identical_under_different_root_offsets() {
        let mut a = FrameGraph::new();
        let root_a = a.add_root();
        let planet_a = a
            .add_child(root_a, Offset::new(1e26, 3.0e25, -2.0e25), None)
            .unwrap();

        let mut b = FrameGraph::new();
        let root_b = b.add_root();
        let planet_b = b
            .add_child(
                root_b,
                Offset::new(1e26 + 2f64.powi(40), 3.0e25, -2.0e25),
                None,
            )
            .unwrap();

        let gm = 3.986_004_4e14;
        let dt = 1.0;
        let mut ra = Vector::new(7.0e6, 0.0, 0.0);
        let mut va = Vector::new(0.0, 7.5e3, 0.0);
        let mut rb = ra;
        let mut vb = va;
        for _ in 0..30 {
            (ra, va) = verlet_step(ra, va, gm, dt);
            (rb, vb) = verlet_step(rb, vb, gm, dt);
        }
        assert_eq!(ra.x.to_bits(), rb.x.to_bits());
        assert_eq!(va.y.to_bits(), vb.y.to_bits());

        // But the "ship's root-frame position" computed by each tree must differ -- different roots mean
        // different absolute coordinates, which is exactly why absolute coordinates are unfit to carry physics.
        let sa = a.position_in_root(planet_a, p(ra.x, ra.y, ra.z)).unwrap();
        let sb = b.position_in_root(planet_b, p(rb.x, rb.y, rb.z)).unwrap();
        assert!(
            !bits_eq(sa, sb),
            "the absolute coordinates should differ after changing the root"
        );
    }

    // ======================================================================
    // Standard hierarchy principle
    //
    // "galaxy -> sector -> multi-star calibration point -> star -> planet -> moon" is the coordinate skeleton of cosmos.
    // This group pins **the principle itself**, not some function: monotone levels, a depth budget, multi-star calibration,
    // NCA instead of routing through the root, and comet re-attachment across frames.
    // ======================================================================

    /// Build one complete standard chain and return `(graph, the ids of each level)`.
    fn standard_chain() -> (FrameGraph, Vec<FrameId>) {
        let mut g = FrameGraph::new();
        let universe = g.add_root_leveled(FrameLevel::Universe);
        //   the "universe domain" level inserted: supercluster scale (1e24 m).
        let domain = g
            .add_child_leveled(
                universe,
                Offset::new(1e24, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Domain,
            )
            .unwrap();
        let galaxy = g
            .add_child_leveled(
                domain,
                Offset::new(1e26, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Galaxy,
            )
            .unwrap();
        let sector = g
            .add_child_leveled(
                galaxy,
                Offset::new(1e22, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Sector,
            )
            .unwrap();
        let bary = g
            .add_child_leveled(
                sector,
                Offset::new(1e19, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Barycenter,
            )
            .unwrap();
        let star = g
            .add_child_leveled(
                bary,
                Offset::new(1e17, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::StellarSystem,
            )
            .unwrap();
        let planet = g
            .add_child_leveled(
                star,
                Offset::new(1.5e11, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Planet,
            )
            .unwrap();
        let satellite = g
            .add_child_leveled(
                planet,
                Offset::new(7.0e6, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Satellite,
            )
            .unwrap();
        (
            g,
            vec![
                universe, domain, galaxy, sector, bary, star, planet, satellite,
            ],
        )
    }

    // ---------------------------------------------------- Levels must be monotone

    #[test]
    fn level_order_is_enforced() {
        let mut g = FrameGraph::new();
        let planet = g.add_root_leveled(FrameLevel::Planet);
        // A moon is a child of a planet -> allowed.
        assert!(
            g.add_child_leveled(
                planet,
                Offset::new(7e6, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Satellite
            )
            .is_ok()
        );
        // A galaxy hanging under a planet -> reversed order, rejected.
        assert_eq!(
            g.add_child_leveled(
                planet,
                Offset::new(1.0, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Galaxy
            ),
            Err(FrameError::LevelOutOfOrder {
                parent: FrameLevel::Planet,
                child: FrameLevel::Galaxy,
            })
        );
        // The same level is not allowed either (it must be **strictly** deeper).
        let sat = FrameId::from_index(1);
        assert_eq!(
            g.add_child_leveled(
                sat,
                Offset::new(1.0, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Satellite
            ),
            Err(FrameError::LevelOutOfOrder {
                parent: FrameLevel::Satellite,
                child: FrameLevel::Satellite,
            })
        );
        // Skipping levels is allowed: only the order is validated, not step-by-step adjacency.
        let galaxy = g.add_root_leveled(FrameLevel::Galaxy);
        assert!(
            g.add_child_leveled(
                galaxy,
                Offset::new(1e20, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Planet
            )
            .is_ok(),
            "skipping levels is allowed: only the order is enforced"
        );
    }

    // ---------------------------------------------------- Satellite: the finest level has a constructor

    /// The finest level (`Satellite`) gets its own entry point, and **only a planet** may carry
    /// it: the generic ordering rule would have allowed `Universe -> Satellite` and
    /// `Galaxy -> Satellite`, and the graph would only be reported later by `validate_structure`.
    #[test]
    fn satellite_requires_a_planet_parent() {
        let mut g = FrameGraph::new();
        let universe = g.add_root_leveled(FrameLevel::Universe);
        let galaxy = g
            .add_child_leveled(
                universe,
                Offset::new(1.0e26, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Galaxy,
            )
            .unwrap();
        assert!(
            FrameLevel::Galaxy.can_parent(FrameLevel::Satellite),
            "sanity: only the level-ordering rule would have let this through"
        );

        // Galaxy / universe / stellar system are not planets: refused before a frame is allocated.
        assert_eq!(
            g.add_satellite(galaxy, "Moon", Offset::new(3.844e8, 0.0, 0.0)),
            Err(FrameError::LevelOutOfOrder {
                parent: FrameLevel::Galaxy,
                child: FrameLevel::Satellite,
            })
        );
        assert_eq!(
            g.add_satellite(universe, "Moon", Offset::new(3.844e8, 0.0, 0.0)),
            Err(FrameError::LevelOutOfOrder {
                parent: FrameLevel::Universe,
                child: FrameLevel::Satellite,
            })
        );
        let star = g
            .add_child_leveled(
                galaxy,
                Offset::new(1.0e17, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::StellarSystem,
            )
            .unwrap();
        assert_eq!(
            g.add_satellite(star, "Moon", Offset::new(3.844e8, 0.0, 0.0)),
            Err(FrameError::LevelOutOfOrder {
                parent: FrameLevel::StellarSystem,
                child: FrameLevel::Satellite,
            })
        );
        assert_eq!(
            g.len(),
            3,
            "a rejected satellite must not allocate a frame (the graph would keep an unusable slot)"
        );

        // The legal path: planet -> satellite. The level, the name, the parent and the origin are
        // all recorded on the frame.
        let planet = g
            .add_child_leveled(
                star,
                Offset::new(1.5e11, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Planet,
            )
            .unwrap();
        let moon = g
            .add_satellite(planet, "Moon", Offset::new(3.844e8, 0.0, 0.0))
            .expect("a planet is the documented parent of a satellite");
        let f = g.frame(moon).unwrap();
        assert_eq!(f.level(), Some(FrameLevel::Satellite));
        assert_eq!(f.parent(), Some(planet));
        assert_eq!(f.name(), Some("Moon"));
        assert_eq!(f.origin().xyz().0.to_bits(), 3.844e8f64.to_bits());
        assert_eq!(g.depth(moon).unwrap(), 4, "universe..satellite frame depth");

        // An empty name means "unnamed", exactly like `set_name` (one archive representation).
        let unnamed = g.add_satellite(planet, "", Offset::ZERO).unwrap();
        assert_eq!(g.frame(unnamed).unwrap().name(), None);

        // The same-level case is refused too: a satellite frame is the leaf of the chain.
        assert_eq!(
            g.add_satellite(moon, "Tiny Moon", Offset::ZERO),
            Err(FrameError::LevelOutOfOrder {
                parent: FrameLevel::Satellite,
                child: FrameLevel::Satellite,
            })
        );
        // A forged handle is "no such parent", not a level error.
        assert_eq!(
            g.add_satellite(FrameId::from_index(999), "Ghost", Offset::ZERO),
            Err(FrameError::UnknownParent)
        );
    }

    /// Old frames that declare no level are not validated (there is no information to validate, and rejecting them would break compatibility).
    #[test]
    fn unlevelled_frames_are_not_validated() {
        let mut g = FrameGraph::new();
        let root = g.add_root();
        assert!(g.frame(root).unwrap().level().is_none());
        assert!(
            g.add_child_leveled(
                root,
                Offset::new(1.0, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Galaxy
            )
            .is_ok(),
            "an unlevelled parent has nothing to validate against"
        );
    }

    // ---------------------------------------------------- The satellite constructor at the C ABI

    /// `cosmos_frame_add_satellite` (ABI 8) is the C shape of `add_satellite`: a **planet** parent
    /// yields a frame that carries the declared level, the name and the offset the caller passed,
    /// and the new id arrives through the `out` pointer with `1` as the verdict.
    ///
    /// The wire contract pinned here is the one a C or Java host codes against: the id is 1-based
    /// (the same encoding every other frame entry returns), the name crosses as UTF-8 **bytes**
    /// (the same shape `cosmos_frame_set_name` already uses), and the offset is measured in the
    /// **planet** frame - the in-frame coordinate is the authoritative one, so no root-frame
    /// subtraction is involved anywhere.
    #[test]
    fn ffi_add_satellite_creates_a_named_frame_under_a_planet() {
        use mps_cosmos::ffi::{
            cosmos_frame_add_child_leveled, cosmos_frame_add_root, cosmos_frame_add_satellite,
            cosmos_frame_level, cosmos_frame_name_len, cosmos_frame_name_out,
            cosmos_world_frame_count,
        };

        let mut w = mps_cosmos::ffi::CosmosWorldGuard::new(world());

        // The shortest chain that declares the levels the rule talks about: an unannotated root
        // (the compatibility path for old graphs, which carries no level to compare against)
        // -> a Galaxy -> a Planet.
        let root = cosmos_frame_add_root(w.as_mut_ptr());
        let galaxy = cosmos_frame_add_child_leveled(w.as_mut_ptr(), root, 1.0e26, 0.0, 0.0, 2);
        let planet = cosmos_frame_add_child_leveled(w.as_mut_ptr(), galaxy, 1.0e16, 0.0, 0.0, 6);
        assert_eq!(
            (root, galaxy, planet),
            (1, 2, 3),
            "the chain builds in order"
        );
        assert_eq!(cosmos_world_frame_count(w.as_ptr()), 3);

        let mut out = 0u64;
        let status = cosmos_frame_add_satellite(
            w.as_mut_ptr(),
            u64::from(planet),
            b"Moon".as_ptr(),
            b"Moon".len() as u32,
            3.844e8,
            0.0,
            0.0,
            &mut out,
        );
        assert_eq!(status, 1, "a planet parent must create a satellite frame");
        assert_eq!(
            out, 4,
            "out receives the 1-based frame id, not the 0-based index"
        );
        assert_eq!(cosmos_world_frame_count(w.as_ptr()), 4);
        assert_eq!(
            cosmos_frame_level(w.as_ptr(), out as u32),
            7,
            "the new frame declares the satellite rank"
        );

        // The name that crossed the ABI as bytes comes back byte for byte.
        let len = cosmos_frame_name_len(w.as_ptr(), out as u32);
        assert_eq!(len, 4, "the four bytes of \"Moon\" were stored");
        let mut buf = vec![0u8; len as usize];
        assert_eq!(
            cosmos_frame_name_out(w.as_ptr(), out as u32, buf.as_mut_ptr(), len as u32),
            len
        );
        assert_eq!(buf, b"Moon");

        // The frame graph's own view: parent, level, name and the in-frame offset.
        let id = FrameId::from_index((out - 1) as u32);
        let graph = w.frames().graph();
        let frame = graph.frame(id).expect("the new frame exists");
        assert_eq!(frame.parent(), Some(FrameId::from_index(planet - 1)));
        assert_eq!(frame.level(), Some(FrameLevel::Satellite));
        assert_eq!(frame.name(), Some("Moon"));
        assert_eq!(
            frame.origin().xyz().0.to_bits(),
            3.844e8f64.to_bits(),
            "the offset is stored exactly as given (it is the planet-frame distance)"
        );

        // The satellite is the leaf of the chain: hanging anything under it exceeds the budget.
        assert_eq!(
            graph.depth(id),
            Ok(3),
            "root -> galaxy -> planet -> satellite"
        );
    }

    /// Every rejection of `cosmos_frame_add_satellite` is `0` plus a reason in the thread's error
    /// slot, and **`out` is never written**: with the verdict and the id in different channels, a
    /// stale `out` value must not be mistaken for a frame this call created.
    ///
    /// The specific `COSMOS_FRAME_*` code has nowhere else to go (the return value is the 0/1
    /// verdict), so it travels in the error slot - which is what lets a host tell "the parent is
    /// not a planet" (1009) from "there is no such frame" (1001).
    #[test]
    fn ffi_add_satellite_refuses_without_writing_out() {
        use mps_cosmos::ffi::{
            COSMOS_FRAME_LEVEL_OUT_OF_ORDER, COSMOS_FRAME_UNKNOWN_FRAME,
            cosmos_frame_add_child_leveled, cosmos_frame_add_root, cosmos_frame_add_satellite,
            cosmos_world_frame_count,
        };
        use mps_formula::error::{ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, error_code};
        use std::ptr;

        let mut w = mps_cosmos::ffi::CosmosWorldGuard::new(world());
        let root = cosmos_frame_add_root(w.as_mut_ptr());
        let galaxy = cosmos_frame_add_child_leveled(w.as_mut_ptr(), root, 1.0e26, 0.0, 0.0, 2);
        let planet = cosmos_frame_add_child_leveled(w.as_mut_ptr(), galaxy, 1.0e16, 0.0, 0.0, 6);
        let before = cosmos_world_frame_count(w.as_ptr());

        // A parent that declares another level: a satellite orbits a planet, not a galaxy.
        let mut out = u64::MAX;
        assert_eq!(
            cosmos_frame_add_satellite(
                w.as_mut_ptr(),
                u64::from(galaxy),
                b"Moon".as_ptr(),
                4,
                3.844e8,
                0.0,
                0.0,
                &mut out,
            ),
            0,
            "a galaxy cannot carry a satellite"
        );
        assert_eq!(
            error_code(),
            COSMOS_FRAME_LEVEL_OUT_OF_ORDER,
            "the refusal must name the level rule"
        );
        assert_eq!(out, u64::MAX, "a rejected call must not write out");

        // The same-level case: a satellite frame is the leaf, so "a moon of a moon" is the same
        // code rather than a depth error.
        let mut moon = 0u64;
        assert_eq!(
            cosmos_frame_add_satellite(
                w.as_mut_ptr(),
                u64::from(planet),
                b"Moon".as_ptr(),
                4,
                3.844e8,
                0.0,
                0.0,
                &mut moon,
            ),
            1
        );
        let mut out = u64::MAX;
        assert_eq!(
            cosmos_frame_add_satellite(
                w.as_mut_ptr(),
                moon,
                b"Tiny".as_ptr(),
                4,
                1.0e4,
                0.0,
                0.0,
                &mut out,
            ),
            0,
            "a satellite under a satellite is refused"
        );
        assert_eq!(error_code(), COSMOS_FRAME_LEVEL_OUT_OF_ORDER);

        // A forged handle and a handle wider than the frame table are both "no such parent";
        // neither is truncated into a real frame id.
        for parent in [9999u64, u64::MAX] {
            let mut out = u64::MAX;
            assert_eq!(
                cosmos_frame_add_satellite(
                    w.as_mut_ptr(),
                    parent,
                    b"Ghost".as_ptr(),
                    5,
                    1.0,
                    0.0,
                    0.0,
                    &mut out,
                ),
                0,
                "parent {parent} does not exist"
            );
            assert_eq!(error_code(), COSMOS_FRAME_UNKNOWN_FRAME);
            assert_eq!(out, u64::MAX);
        }

        // A non-finite offset is refused before anything is allocated.
        for bad in [f64::NAN, f64::INFINITY] {
            let mut out = u64::MAX;
            assert_eq!(
                cosmos_frame_add_satellite(
                    w.as_mut_ptr(),
                    u64::from(planet),
                    b"Bad".as_ptr(),
                    3,
                    bad,
                    0.0,
                    0.0,
                    &mut out,
                ),
                0,
                "offset {bad} is not a number"
            );
            assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
            assert_eq!(out, u64::MAX);
        }

        // A name that is not valid UTF-8 cannot become a frame name, so it is refused instead of
        // being stored as mojibake.
        let mut out = u64::MAX;
        assert_eq!(
            cosmos_frame_add_satellite(
                w.as_mut_ptr(),
                u64::from(planet),
                0xFFu8.to_le_bytes().as_ptr(),
                1,
                1.0,
                0.0,
                0.0,
                &mut out,
            ),
            0,
            "invalid UTF-8 must be refused"
        );
        assert_eq!(error_code(), ERR_INVALID_ARGUMENT);

        // A null `out` is a caller bug, not "I do not want the id": the id has no other carrier.
        assert_eq!(
            cosmos_frame_add_satellite(
                w.as_mut_ptr(),
                u64::from(planet),
                b"Moon".as_ptr(),
                4,
                1.0,
                0.0,
                0.0,
                ptr::null_mut(),
            ),
            0
        );
        assert_eq!(error_code(), ERR_NULL_POINTER);

        // Every refusal above must leave the graph untouched: the one satellite created in the
        // middle of this test is the only frame that was added.
        assert_eq!(
            cosmos_world_frame_count(w.as_ptr()),
            before + 1,
            "a refused satellite must not allocate a frame"
        );

        // A null world reports the null pointer and never touches `out`.
        let mut out = u64::MAX;
        assert_eq!(
            cosmos_frame_add_satellite(
                ptr::null_mut(),
                u64::from(planet),
                b"Moon".as_ptr(),
                4,
                1.0,
                0.0,
                0.0,
                &mut out,
            ),
            0
        );
        assert_eq!(error_code(), ERR_NULL_POINTER);
        assert_eq!(out, u64::MAX);
    }

    // ---------------------------------------------------- Depth budget

    #[test]
    fn full_chain_fits_the_depth_budget() {
        let (g, ids) = standard_chain();
        assert_eq!(ids.len(), 8, "universe..satellite is 8 frames");
        assert_eq!(
            g.depth(ids[7]).unwrap(),
            7,
            "satellite sits at depth 7 — the budget is exactly this chain"
        );
        assert_eq!(MAX_FRAME_DEPTH, 7, "budget must match the documented chain");
        let expect = [
            FrameLevel::Universe,
            FrameLevel::Domain,
            FrameLevel::Galaxy,
            FrameLevel::Sector,
            FrameLevel::Barycenter,
            FrameLevel::StellarSystem,
            FrameLevel::Planet,
            FrameLevel::Satellite,
        ];
        for (id, want) in ids.iter().zip(expect.iter()) {
            assert_eq!(g.frame(*id).unwrap().level(), Some(*want));
        }
    }

    #[test]
    fn exceeding_the_budget_is_rejected() {
        let (mut g, ids) = standard_chain();
        assert_eq!(
            g.add_child(ids[7], Offset::new(1.0, 0.0, 0.0), None),
            Err(FrameError::DepthExceeded),
            "one level past the satellite is already out of budget"
        );
    }

    /// The parent-chain walks still answer on the **deepest legal chain**: the standard chain sits
    /// exactly at the cap, so a depth guard tripping at `>=` instead of `>` would reject every real
    /// scene. This pins the boundary from the other side of the test above.
    #[test]
    fn walks_at_the_depth_cap_succeed() {
        let (g, ids) = standard_chain();
        let deepest = ids[7];
        assert_eq!(g.depth(deepest).unwrap(), MAX_FRAME_DEPTH);
        assert_eq!(
            g.root_of(deepest).unwrap(),
            ids[0],
            "the deepest legal frame still finds its root"
        );
        assert!(g.is_ancestor(ids[0], deepest));
        assert!(
            !g.is_ancestor(deepest, ids[0]),
            "ancestry is directional, not reflexive"
        );
        assert!(g.position_in_root(deepest, p(1.0, 2.0, 3.0)).is_ok());
        assert!(g.rotation_in_root(deepest).is_ok());
        // The accumulated root-frame view is still produced (and dominated by the galaxy hop):
        // the guard rejects only chains past the budget, never the one exactly at it.
        let root_view = g.origin_in_root(deepest).expect("root view at the cap");
        let (rx, ry, rz) = root_view.xyz();
        assert!(
            (1e26..1.0001e27).contains(&rx),
            "the root view sums the chain, dominated by the galaxy: got {rx:.6e}"
        );
        assert_eq!(ry, 0.0);
        assert_eq!(rz, 0.0);
        // The four walks that used to have no hop cap carry the same boundary: the
        // deepest legal chain must still answer, so a guard tripping at `>=` instead
        // of `>` would reject every standard scene here too.
        assert_eq!(
            g.check_single_level_rotation(deepest).unwrap(),
            Vector::ZERO,
            "no ancestor of the standard chain rotates"
        );
        assert!(
            g.position_in(ids[0], p(1.0, 2.0, 3.0), deepest).is_ok(),
            "the lift walk covers the whole chain exactly at the cap"
        );
        assert!(
            g.position_from_root(deepest, p(1.0, 2.0, 3.0)).is_ok(),
            "the drop walk covers the whole chain exactly at the cap"
        );
        // `separation` drives the sector-lattice walk up the same chain; this chain
        // carries no lattice parameters, which is a normal outcome, not an error.
        // The coordinates are far enough apart for the root-scale subtraction to stay
        // resolvable, so a `DepthExceeded` would be the guard misfiring at the cap.
        assert!(
            g.separation(ids[0], Position::ORIGIN, deepest, p(1e15, 0.0, 0.0))
                .is_ok(),
            "the sector walk still terminates on the deepest legal chain"
        );
    }

    // ------------------------------------------------ Multi-star calibration point

    /// Two stars orbiting a common barycenter: the calibration-point origin = the mass-weighted barycenter (computed in **parent-frame** coordinates).
    #[test]
    fn barycenter_is_the_mass_weighted_centroid() {
        let mut g = FrameGraph::new();
        let sector = g.add_root_leveled(FrameLevel::Sector);
        let bary = g
            .add_child_leveled(
                sector,
                Offset::ZERO,
                None,
                Vector::ZERO,
                FrameLevel::Barycenter,
            )
            .unwrap();

        // Equal-mass binary: separation 2e11, barycenter at the midpoint.
        assert!(
            g.set_barycenter(
                bary,
                &[
                    (Vector::new(0.0, 0.0, 0.0), 1.0e30),
                    (Vector::new(2.0e11, 0.0, 0.0), 1.0e30)
                ]
            ),
            "equal masses → midpoint"
        );
        assert_eq!(g.frame(bary).unwrap().origin().xyz().0, 1.0e11);

        // 3:1 mass ratio: the barycenter leans toward the heavy star, 1/4 of the separation away from it.
        assert!(g.set_barycenter(
            bary,
            &[
                (Vector::new(0.0, 0.0, 0.0), 3.0e30),
                (Vector::new(2.0e11, 0.0, 0.0), 1.0e30)
            ]
        ));
        assert_eq!(
            g.frame(bary).unwrap().origin().xyz().0,
            0.5e11,
            "(3·0 + 1·2e11) / 4 = 5e10"
        );

        // The star frames hang under the calibration point: they are siblings, so who orbits whom need not be answered.
        let star_a = g
            .add_child_leveled(
                bary,
                Offset::ZERO,
                None,
                Vector::ZERO,
                FrameLevel::StellarSystem,
            )
            .unwrap();
        let star_b = g
            .add_child_leveled(
                bary,
                Offset::new(2.0e11, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::StellarSystem,
            )
            .unwrap();
        let sep = g
            .separation(star_a, Position::ORIGIN, star_b, Position::ORIGIN)
            .unwrap();
        assert_eq!(sep.xyz().0.abs(), 2.0e11);
    }

    #[test]
    fn barycenter_rejects_degenerate_input() {
        let mut g = FrameGraph::new();
        let root = g.add_root_leveled(FrameLevel::Sector);
        assert!(!g.set_barycenter(root, &[]), "empty member list");
        assert!(
            !g.set_barycenter(root, &[(Vector::new(0.0, 0.0, 0.0), 0.0)]),
            "zero total mass"
        );
        assert!(
            !g.set_barycenter(root, &[(Vector::new(f64::NAN, 0.0, 0.0), 1.0)]),
            "non-finite member position"
        );
        assert!(
            !g.set_barycenter(FrameId::from_index(99), &[(Vector::ZERO, 1.0)]),
            "unknown frame"
        );
    }

    // ------------------------------------- Five-level chain: NCA vs via the root (the core)

    /// **This is the numerical evidence for the whole hierarchy principle.**
    ///
    /// A probe in the moon frame must feel the **star's** gravity: 1 AU apart (`1.5e11 m`), while the whole chain hangs at
    /// `1e26 m`.
    ///
    /// - Locating via the root: two coordinates of order `1e26` are subtracted, ulp `1.6e10 m` -> a relative error around 10%.
    /// - Locating via the NCA: the subtraction happens at the star level (`1e17` scale), so the error is negligible.
    #[test]
    fn nca_beats_root_by_orders_of_magnitude_on_a_five_level_chain() {
        let (g, ids) = standard_chain();
        let (satellite, star) = (ids[7], ids[5]);

        let probe = Position::ORIGIN;
        let star_pos = Position::ORIGIN;
        // The moon's offset from the star = planet offset + moon offset (added level by level) -> `1.5e11 + 7e6`.
        // Writing it as a subtraction would be off by `2x7e6`; that constant is itself the alignment check.
        let truth = 1.5e11 + 7.0e6;

        // (a) NCA: the nearest-common-ancestor interpretation.
        let d_nca = g.separation(satellite, probe, star, star_pos).unwrap();
        let err_nca = (d_nca.xyz().0.abs() - truth).abs();

        // (b) Via the root: subtracting two root-frame coordinates (what happens without the NCA).
        let to_root = |f: FrameId, q: Position| g.position_in_root(f, q).unwrap();
        let a = to_root(satellite, probe).to_vector();
        let b = to_root(star, star_pos).to_vector();
        let err_root = ((a - b).length() - truth).abs();

        assert!(
            err_nca <= 1.0e3,
            "NCA must resolve a 1e11 m separation to sub-km, got {err_nca:.3e} m"
        );
        assert!(
            err_root > 1.0e8,
            "root arithmetic must visibly fail here (why NCA exists), got {err_root:.3e} m"
        );
        assert!(
            err_root / err_nca.max(1.0) > 1.0e5,
            "NCA should beat root by >=5 orders: nca={err_nca:.3e} root={err_root:.3e}"
        );
    }

    /// End to end: a body orbiting a planet inside the five-level chain keeps its trajectory **in-frame** alive for 60 steps.
    #[test]
    fn five_level_chain_supports_live_dynamics() {
        let gm = get_celestial_body(CelestialBodyId::Earth).gm;
        let mut w = circle_world();
        let planet = {
            let mut g = FrameGraph::new();
            let universe = g.add_root_leveled(FrameLevel::Universe);
            let galaxy = g
                .add_child_leveled(
                    universe,
                    Offset::new(1e26, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Galaxy,
                )
                .unwrap();
            let sector = g
                .add_child_leveled(
                    galaxy,
                    Offset::new(1e22, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Sector,
                )
                .unwrap();
            let star = g
                .add_child_leveled(
                    sector,
                    Offset::new(1e19, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::StellarSystem,
                )
                .unwrap();
            let planet = g
                .add_child_leveled(
                    star,
                    Offset::new(1.5e11, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Planet,
                )
                .unwrap();
            *w.frames_mut().graph_mut() = g;
            planet
        };

        let mut b = satellite_builder(
            1000.0,
            Vector::ZERO,
            Vector::new(0.0, circular_velocity(gm, 7.0e6), 0.0),
            0.1,
        );
        b = b.gravity_scale(0.0);
        let ship = w.insert_body(b);

        // The planet source **declares that it lives in the planet frame**: force evaluation therefore goes through the NCA
        // and the offset is computed at the planet level, small throughout.
        let mut src = CelestialSource::new(
            get_celestial_body(CelestialBodyId::Earth),
            get_celestial_body(CelestialBodyId::Earth).max_degree,
        );
        src.position = Vector::ZERO;
        src.frame = Some(planet);
        w.add_celestial(src);

        w.assign_frame_local(ship, planet, Position::new(7.0e6, 0.0, 0.0))
            .expect("assign into planet frame");

        let start = w.frames().state(ship).unwrap().position();
        for _ in 0..60 {
            assert!(matches!(w.step(1.0), StepResult::Stepped(_)));
        }
        let end = w.frames().state(ship).unwrap().position();
        let travelled = (end - start).length();
        assert!(
            (3.0e5..=6.0e5).contains(&travelled),
            "frame-local motion must be alive on a 5-level chain, got {travelled:.3e} m"
        );
    }

    // ------------------------------------------ Comet capture / escape

    /// A comet is **captured** from the star system by a planet: re-attaching across frames preserves the inertial position and only changes the coordinate description.
    #[test]
    fn comet_capture_preserves_inertial_state() {
        let mut w = circle_world();
        let (star, planet) = {
            let mut g = FrameGraph::new();
            let root = g.add_root_leveled(FrameLevel::StellarSystem);
            let planet = g
                .add_child_leveled(
                    root,
                    Offset::new(1.5e11, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Planet,
                )
                .unwrap();
            *w.frames_mut().graph_mut() = g;
            (root, planet)
        };

        let mut b = satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 0.1);
        b = b.gravity_scale(0.0);
        let comet = w.insert_body(b);
        // Heliocentric coordinate: 1e7 m from the planet (inside the Hill sphere).
        let helio_x = 1.5e11 + 1.0e7;
        w.assign_frame_local(comet, star, Position::new(helio_x, 0.0, 0.0))
            .expect("heliocentric");
        let v_helio = Vector::new(0.0, 30.0e3, 0.0);
        w.frames_mut().set_velocity(comet, v_helio);

        let before = w.frames().state(comet).unwrap();
        let before_in_root = w
            .frames()
            .graph()
            .position_in_root(star, before.position())
            .unwrap();

        assert!(
            w.reparent_frame(comet, planet).is_ok(),
            "capture must succeed"
        );
        let after = w.frames().state(comet).unwrap();
        assert_eq!(after.frame(), planet, "comet now belongs to the planet");
        assert_eq!(
            after.position().xyz().0,
            1.0e7,
            "captured coordinate must be planet-relative, got {:.6e}",
            after.position().xyz().0
        );
        // The inertial position is unchanged (both levels are static frames -> the basis change is exact).
        let after_in_root = w
            .frames()
            .graph()
            .position_in_root(planet, after.position())
            .unwrap();
        assert_eq!(
            after_in_root.to_vector().x.to_bits(),
            before_in_root.to_vector().x.to_bits(),
            "capture must not move the comet in inertial space"
        );
        assert_eq!(
            after.velocity.y, v_helio.y,
            "no rotation → velocity basis change is identity"
        );

        // After capture it can keep integrating inside the planet frame (that is the operational meaning of "captured").
        let mut src = CelestialSource::new(
            get_celestial_body(CelestialBodyId::Earth),
            get_celestial_body(CelestialBodyId::Earth).max_degree,
        );
        src.position = Vector::ZERO;
        src.frame = Some(planet);
        w.add_celestial(src);
        let start = w.frames().state(comet).unwrap().position();
        for _ in 0..30 {
            assert!(matches!(w.step(1.0), StepResult::Stepped(_)));
        }
        let end = w.frames().state(comet).unwrap().position();
        assert!(
            (end - start).length() > 1.0,
            "captured comet must keep integrating in the new frame"
        );
    }

    /// Escape is the reverse call of the same entry point; crossing roots must be rejected and **not half-applied**.
    #[test]
    fn comet_escape_is_the_inverse_of_capture() {
        let mut w = circle_world();
        let (star, planet) = {
            let mut g = FrameGraph::new();
            let root = g.add_root_leveled(FrameLevel::StellarSystem);
            let planet = g
                .add_child_leveled(
                    root,
                    Offset::new(1.5e11, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Planet,
                )
                .unwrap();
            *w.frames_mut().graph_mut() = g;
            (root, planet)
        };
        let mut b = satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 0.1);
        b = b.gravity_scale(0.0);
        let comet = w.insert_body(b);
        w.assign_frame_local(comet, planet, Position::new(1.0e7, 0.0, 0.0))
            .unwrap();

        assert!(w.reparent_frame(comet, star).is_ok(), "escape must succeed");
        let st = w.frames().state(comet).unwrap();
        assert_eq!(st.frame(), star);
        assert_eq!(
            st.position().xyz().0,
            1.5e11 + 1.0e7,
            "escaping restores heliocentric coordinates"
        );

        // Escaping to a different root -> rejected, and the state is unchanged.
        let other = w
            .frames_mut()
            .graph_mut()
            .add_root_leveled(FrameLevel::StellarSystem);
        let before = w.frames().state(comet).unwrap();
        assert!(
            w.reparent_frame(comet, other).is_err(),
            "different root must be rejected"
        );
        assert_eq!(
            w.frames().state(comet).unwrap(),
            before,
            "a rejected capture must not partially write"
        );
    }

    // ------------------------------------------ n-body sources must carry frames too

    /// Cross-frame **n-body mutual gravity**: the probe is in the planet frame and the gravity source is a rigid body living in the **star frame**.
    ///
    /// This gives both counter-evidence and positive evidence:
    ///
    /// - The root-frame interpretation (the source uses its cached `translation` view, the probe uses the frame origin) on a 5-level chain turns the
    ///   `1.5e11 m` separation into single-digit significant figures -> the acceleration magnitude is completely wrong.
    /// - The NCA interpretation (the source descends from its own frame into the probe's) gives the correct `GM/r^2`.
    ///
    /// The scenario deliberately places the source at the planet's position (`GM/r^2 ~ 8.14 m/s^2` at `r = 7e6 m`), so
    /// "is the magnitude right" is obvious at a glance.
    #[test]
    fn nbody_gravity_crosses_frames_via_nca() {
        let gm_earth = get_celestial_body(CelestialBodyId::Earth).gm;
        let mut w = circle_world();
        let planet = {
            let mut g = FrameGraph::new();
            let universe = g.add_root_leveled(FrameLevel::Universe);
            let galaxy = g
                .add_child_leveled(
                    universe,
                    Offset::new(1e26, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Galaxy,
                )
                .unwrap();
            let sector = g
                .add_child_leveled(
                    galaxy,
                    Offset::new(1e22, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Sector,
                )
                .unwrap();
            let star = g
                .add_child_leveled(
                    sector,
                    Offset::new(1e19, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::StellarSystem,
                )
                .unwrap();
            let planet = g
                .add_child_leveled(
                    star,
                    Offset::new(1.5e11, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Planet,
                )
                .unwrap();
            *w.frames_mut().graph_mut() = g;
            (star, planet)
        };
        let (star, planet) = planet;

        // Source: a fixed body living in the **star frame**, at the coordinate where the planet is (1.5e11 in the star frame).
        let mass = gm_earth / 6.674e-11;
        let mut src_b = mps_cosmos::bodies::fixed_body_builder(Vector::ZERO);
        src_b = src_b.gravity_scale(0.0);
        let src = w.insert_body(src_b);
        w.assign_frame_local(src, star, Position::new(1.5e11, 0.0, 0.0))
            .unwrap();
        w.add_n_body(src, mass);
        w.frames_mut().set_velocity(src, Vector::ZERO);

        // Probe: 7000 km from the planet in the planet frame.
        let mut pb = satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 0.1);
        pb = pb.gravity_scale(0.0);
        let probe = w.insert_body(pb);
        w.assign_frame_local(probe, planet, Position::new(7.0e6, 0.0, 0.0))
            .unwrap();

        // One step: read back the in-frame velocity increment (the source is at +x and the probe at +x -> the acceleration points toward -x).
        w.step(1.0);
        let st = w.frames().state(probe).unwrap();
        let expected = gm_earth / (7.0e6 * 7.0e6); // ≈ 8.14 m/s²
        let mag = st.velocity.length();
        assert!(
            (mag / expected - 1.0).abs() < 0.05,
            "n-body magnitude must match GM/r² ≈ {expected:.3} m/s², got {mag:.3e} \
             (root-based localization would be off by orders of magnitude here)"
        );
        assert!(
            st.velocity.x < 0.0,
            "gravity must pull the probe toward the source (−x), got vx = {:.3e}",
            st.velocity.x
        );

        // Counter-evidence: subtract the two **root-frame cached views** (the old interpretation). The ulp at `1e26` is `1.6e10 m`,
        // so a `7e6` separation is less than one ulp -- under the root-frame interpretation it **collapses entirely to 0**, not
        // "is slightly off". That is exactly why a source must carry its frame: the displacement is simply not represented at all, not a precision issue.
        let graph = w.frames().graph();
        let probe_root = graph.position_in_root(planet, st.position()).unwrap();
        let src_root = graph
            .position_in_root(star, Position::new(1.5e11, 0.0, 0.0))
            .unwrap();
        let root_gap = (src_root - probe_root).length();
        assert!(
            root_gap < 1.0e3,
            "root-based gap must collapse to ~0 (7e6 is far below one ulp at 1e26), got {root_gap:.3e} m"
        );
    }

    /// An n-body source without a frame still goes through the root-frame interpretation -- **no regression**, but not an exact path either.
    ///
    /// This pins "the default path changes nothing": with an unframed source the behaviour matches the pre-change behaviour, so this change does
    /// not silently alter the host's numbers.
    #[test]
    fn unframed_nbody_source_keeps_the_root_path() {
        let gm_earth = get_celestial_body(CelestialBodyId::Earth).gm;
        let mut w = circle_world();
        let planet = {
            let mut g = FrameGraph::new();
            let root = g.add_root_leveled(FrameLevel::StellarSystem);
            let planet = g
                .add_child_leveled(
                    root,
                    Offset::new(1.5e11, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Planet,
                )
                .unwrap();
            *w.frames_mut().graph_mut() = g;
            planet
        };

        // The source carries no frame: its root-frame coordinate is at the planet (1.5e11).
        let mass = gm_earth / 6.674e-11;
        let mut src_b = mps_cosmos::bodies::fixed_body_builder(Vector::new(1.5e11, 0.0, 0.0));
        src_b = src_b.gravity_scale(0.0);
        let src = w.insert_body(src_b);
        w.add_n_body(src, mass);

        let mut pb = satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 0.1);
        pb = pb.gravity_scale(0.0);
        let probe = w.insert_body(pb);
        w.assign_frame_local(probe, planet, Position::new(7.0e6, 0.0, 0.0))
            .unwrap();

        w.step(1.0);
        let st = w.frames().state(probe).unwrap();
        let expected = gm_earth / (7.0e6 * 7.0e6);
        assert!(
            (st.velocity.length() / expected - 1.0).abs() < 0.05,
            "an unframed source still produces the right magnitude: got {:.3e}, want {expected:.3e}",
            st.velocity.length()
        );
    }

    // ------------------------------------------ A sector is an i64 uniform lattice

    /// A sector frame's origin **must** be computed from the lattice: `add_sector` does not accept a free offset.
    ///
    /// This pins "the uniform lattice cannot be bypassed": once an arbitrary origin were allowed, the exactness of `index x edge`
    /// and of "adjacent spacing identically equals the edge length" would both stop holding.
    #[test]
    fn sector_frames_derive_origin_from_the_lattice() {
        let lattice = SectorLattice::new(53).unwrap();
        let mut g = FrameGraph::new();
        let galaxy = g.add_root_leveled(FrameLevel::Galaxy);

        let idx = SectorIndex::new(3, -2, 7);
        let sector = g.add_sector(galaxy, lattice, idx).unwrap();
        let f = g.frame(sector).unwrap();
        assert_eq!(f.level(), Some(FrameLevel::Sector));
        assert_eq!(f.sector(), Some((idx, 53)));
        // Origin = index x 2^53, bit-exact.
        assert_eq!(
            f.origin().xyz().0.to_bits(),
            (3.0 * lattice.edge()).to_bits()
        );
        assert_eq!(
            f.origin().xyz().1.to_bits(),
            (-2.0 * lattice.edge()).to_bits()
        );

        // Level: a sector under a galaxy is legal; under a planet it is not.
        let planet = {
            let star = g
                .add_child_leveled(
                    galaxy,
                    Offset::new(1e17, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::StellarSystem,
                )
                .unwrap();
            g.add_child_leveled(
                star,
                Offset::new(1.5e11, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Planet,
            )
            .unwrap()
        };
        assert_eq!(
            g.add_sector(planet, lattice, SectorIndex::ORIGIN),
            Err(FrameError::LevelOutOfOrder {
                parent: FrameLevel::Planet,
                child: FrameLevel::Sector,
            })
        );

        // Out-of-range indices are rejected (the origin is no longer exact).
        assert_eq!(
            g.add_sector(
                galaxy,
                lattice,
                SectorIndex::new(mps_cosmos::sector::MAX_SECTOR_INDEX + 1, 0, 0)
            ),
            Err(FrameError::SectorIndexOutOfRange)
        );
    }

    /// `add_sector` accepts **only a galaxy** as its parent: every other declared level is rejected at creation.
    ///
    /// The generic level rule allows any strictly deeper child, so `Universe -> Sector` and `Domain -> Sector` used to
    /// be built here and only later reported by `validate_structure` as `SectorOutsideGalaxy`. The constructor now
    /// applies the validator's rule at the moment the caller can still be told: a sector's integer index is measured
    /// from a galaxy origin, so without a galaxy the index attributes space to nothing.
    #[test]
    fn sector_requires_a_galaxy_parent() {
        let lattice = SectorLattice::new(53).unwrap();
        let mut g = FrameGraph::new();
        let universe = g.add_root_leveled(FrameLevel::Universe);
        assert!(
            FrameLevel::Universe.can_parent(FrameLevel::Sector),
            "sanity: the generic level rule is exactly what let `Universe -> Sector` through before"
        );

        assert_eq!(
            g.add_sector(universe, lattice, SectorIndex::ORIGIN),
            Err(FrameError::LevelOutOfOrder {
                parent: FrameLevel::Universe,
                child: FrameLevel::Sector,
            }),
            "a universe-rooted sector has no galaxy origin to measure its index from"
        );
        assert_eq!(
            g.len(),
            1,
            "a rejected sector must not allocate a frame (the graph would keep an unusable slot)"
        );

        let domain = g
            .add_child_leveled(
                universe,
                Offset::ZERO,
                None,
                Vector::ZERO,
                FrameLevel::Domain,
            )
            .unwrap();
        assert_eq!(
            g.add_sector(domain, lattice, SectorIndex::ORIGIN),
            Err(FrameError::LevelOutOfOrder {
                parent: FrameLevel::Domain,
                child: FrameLevel::Sector,
            }),
            "a domain is not a galaxy either: only Galaxy may carry a sector lattice"
        );

        // The legal path: galaxy -> sector, and the graph it builds reports no structural issue.
        let galaxy = g
            .add_child_leveled(
                domain,
                Offset::new(1.0e21, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Galaxy,
            )
            .unwrap();
        let index = SectorIndex::new(1, 0, 0);
        let sector = g.add_sector(galaxy, lattice, index).unwrap();
        assert_eq!(g.frame(sector).unwrap().level(), Some(FrameLevel::Sector));
        assert_eq!(g.frame(sector).unwrap().sector(), Some((index, 53)));
        assert!(
            g.validate_structure()
                .iter()
                .all(|issue| issue.kind != StructureIssueKind::SectorOutsideGalaxy),
            "a sector built through the accepted path must not be reported as outside a galaxy"
        );
    }

    /// `sector_of` agrees with lattice attribution: querying a galactic coordinate as an index gives the same index as the frame table.
    #[test]
    fn sector_of_matches_the_lattice_assignment() {
        let lattice = SectorLattice::new(53).unwrap();
        let mut g = FrameGraph::new();
        let galaxy = g.add_root_leveled(FrameLevel::Galaxy);
        // No sector frame yet -> attribution is not defined.
        assert!(
            g.sector_of(Position::ORIGIN).is_none(),
            "no lattice in the graph yet → no sector assignment"
        );

        let idx = SectorIndex::new(11, -4, 2);
        g.add_sector(galaxy, lattice, idx).unwrap();
        // A point **inside** that sector should map back to the same index. Local-coordinate semantics are `[0, edge)` --
        // using a negative number would fall into the neighbouring sector (correct behaviour, not a bug).
        let inside = lattice
            .to_galaxy(Position::new(1.0e13, 2.0e12, 3.0e12), idx)
            .unwrap();
        assert_eq!(g.sector_of(inside), Some(idx));

        // The galaxy origin falls in sector 0 (the lattice tiles all of space uniformly, negative half-axis included).
        assert_eq!(g.sector_of(Position::ORIGIN), Some(SectorIndex::ORIGIN));
        assert_eq!(
            g.sector_of(Position::new(-1.0, -1.0, -1.0)),
            Some(SectorIndex::new(-1, -1, -1))
        );
    }

    /// Cross-sector separation goes through the **integer lattice**, so a far galaxy origin
    /// cancels in the integers instead of being added and subtracted in f64.
    ///
    /// At `1e21 m` one f64 ulp is `~2.2e5 m`: the naive root-frame route loses hundreds of
    /// kilometres, which is why it is asserted here as well - it is the behaviour this test
    /// exists to replace, not an accident.
    #[test]
    fn sector_separation_is_exact_across_a_far_galaxy() {
        let lattice = SectorLattice::new(53).unwrap();
        let edge = lattice.edge();
        let mut g = FrameGraph::new();
        let domain = g.add_root_leveled(FrameLevel::Domain);
        // A galaxy a full 1e21 m away from the domain origin.
        let galaxy = g
            .add_child_leveled(
                domain,
                Offset::new(1.0e21, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Galaxy,
            )
            .unwrap();
        let a = g
            .add_sector(galaxy, lattice, SectorIndex::new(0, 0, 0))
            .unwrap();
        let b = g
            .add_sector(galaxy, lattice, SectorIndex::new(1, 0, 0))
            .unwrap();

        // a sits 1234 m past the origin of sector 0, b on the origin of sector 1.
        let sep = g
            .separation(a, Position::new(1_234.0, 0.0, 0.0), b, Position::ORIGIN)
            .unwrap();
        let expected = 1_234.0 - edge;
        assert!(
            (sep.xyz().0 - expected).abs() < 2.0,
            "lattice separation must keep metre detail: got {}, expected {expected}",
            sep.xyz().0
        );

        // The route through the root cannot: it adds 1e21 to both sides first.
        let pa = g
            .position_in_root(a, Position::new(1_234.0, 0.0, 0.0))
            .unwrap();
        let pb = g.position_in_root(b, Position::ORIGIN).unwrap();
        let naive = pa.xyz().0 - pb.xyz().0;
        assert!(
            (naive - expected).abs() > 1_000.0,
            "the root-frame route is expected to lose kilometres, got error {}",
            (naive - expected).abs()
        );
    }

    /// A separation the chain cannot resolve is an **error**, not a plausible number.
    ///
    /// Two points one kilometre apart under a galaxy at `1e21 m` round to the same f64, so the
    /// honest answer is "cannot resolve"; the previous implementation returned `0`.
    #[test]
    fn separation_reports_precision_exhaustion_instead_of_zero() {
        let mut g = FrameGraph::new();
        let domain = g.add_root_leveled(FrameLevel::Domain);
        let galaxy = g
            .add_child_leveled(
                domain,
                Offset::new(1.0e21, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Galaxy,
            )
            .unwrap();
        // Two star frames hanging directly off the galaxy (level skipping is allowed), so
        // neither side reaches a sector and the lattice fast path does not apply.
        let a = g
            .add_child_leveled(
                galaxy,
                Offset::new(1.0e21, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::StellarSystem,
            )
            .unwrap();
        let b = g
            .add_child_leveled(
                galaxy,
                Offset::new(1.0e21, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::StellarSystem,
            )
            .unwrap();

        // 1 km apart in truth, 0 m apart once rounded into the galaxy frame.
        let err = g
            .separation(a, Position::new(1_000.0, 0.0, 0.0), b, Position::ORIGIN)
            .expect_err("a 1 km separation at 1e21 m is not representable");
        match err {
            FrameError::PrecisionExhausted { ulp_m, .. } => {
                assert!(
                    ulp_m > 1_000,
                    "reported ulp {ulp_m} m should exceed the 1 km asked for"
                );
            }
            other => panic!("expected PrecisionExhausted, got {other:?}"),
        }

        // A pair that *is* resolvable at that scale still gets a number: the gate is the
        // ratio to the answer, not the absolute scale. At 1e21 m one ulp is 2.2e5 m, so a
        // 2e9 m separation has ~4 significant digits left.
        let far = g
            .separation(a, Position::ORIGIN, b, Position::new(-2.0e9, 0.0, 0.0))
            .unwrap();
        assert!(
            (far.xyz().0 - 2.0e9).abs() < 1.0e6,
            "got {} for a 2e9 m separation",
            far.xyz().0
        );

        let local = Position::new(1_000.0, 0.0, 0.0);
        let at = Anchored::new(a, local);
        assert!(matches!(
            g.separation_of(at, Anchored::new(b, Position::ORIGIN)),
            Err(FrameError::PrecisionExhausted { .. })
        ));

        // Equal sibling origins cancel before the local kilometre is added.
        assert_eq!(g.position_in(b, local, a).unwrap().xyz(), local.xyz());
        let in_b = g.to_frame(at, b).unwrap();
        assert_eq!(in_b.frame(), b);
        assert_eq!(in_b.local().xyz(), local.xyz());
        let back = g.to_frame(in_b, a).unwrap();
        assert_eq!(back.frame(), a);
        assert_eq!(back.local().xyz(), local.xyz());
    }

    /// Conversion between adjacent sectors is bit-exact: `position_in` does one add/subtract only.
    #[test]
    fn adjacent_sector_conversion_is_bit_exact() {
        let lattice = SectorLattice::new(53).unwrap();
        let mut g = FrameGraph::new();
        let galaxy = g.add_root_leveled(FrameLevel::Galaxy);
        let a = g
            .add_sector(galaxy, lattice, SectorIndex::new(0, 0, 0))
            .unwrap();
        let b = g
            .add_sector(galaxy, lattice, SectorIndex::new(1, 0, 0))
            .unwrap();

        // A point near the right boundary of sector A should land near the left boundary when converted into sector B.
        let edge = lattice.edge();
        let near_edge = Position::new(edge - 1.0e9, 0.0, 0.0);
        let in_b = g.position_in(b, near_edge, a).unwrap();
        assert!(
            in_b.xyz().0 < 0.0 && (in_b.xyz().0 + 1.0e9).abs() < 1.0,
            "crossing the boundary subtracts exactly one edge, got {:.6e}",
            in_b.xyz().0
        );
        // The round trip is bit-exact.
        let back = g.position_in(a, in_b, b).unwrap();
        assert_eq!(back.xyz().0.to_bits(), near_edge.xyz().0.to_bits());
        assert_eq!(back.xyz().1.to_bits(), near_edge.xyz().1.to_bits());
        assert_eq!(back.xyz().2.to_bits(), near_edge.xyz().2.to_bits());
    }

    #[test]
    fn domain_boundary_preserves_exact_gap_in_both_directions() {
        use mps_cosmos::domain::{DomainIndex, DomainLattice};

        let lattice = DomainLattice::default_domain();
        let edge = lattice.edge();
        let gap = 2.0f64.powi(28);
        let mut g = FrameGraph::new();
        let universe = g.add_root_leveled(FrameLevel::Universe);
        let left = g
            .add_domain(universe, lattice, DomainIndex::origin())
            .unwrap();
        let right = g
            .add_domain(universe, lattice, DomainIndex::new(1, 0, 0))
            .unwrap();
        let source = Position::new(edge - gap, 0.0, 0.0);

        assert_eq!(
            g.separation(left, source, right, Position::ORIGIN)
                .unwrap()
                .xyz()
                .0
                .to_bits(),
            (-gap).to_bits()
        );
        assert_eq!(
            g.separation(right, Position::ORIGIN, left, source)
                .unwrap()
                .xyz()
                .0
                .to_bits(),
            gap.to_bits()
        );

        let in_right = g.position_in(right, source, left).unwrap();
        assert_eq!(in_right.xyz().0.to_bits(), (-gap).to_bits());
        let back = g.position_in(left, in_right, right).unwrap();
        assert_eq!(back.xyz(), source.xyz());

        // Descendant origins participate in the same compensated residual;
        // they must not be lifted into the universe-scale f64 coordinates.
        let child = g.add_child(left, Offset::new(gap, 0.0, 0.0), None).unwrap();
        let child_local = Position::new(edge - 2.0 * gap, 0.0, 0.0);
        assert_eq!(
            g.separation(child, child_local, right, Position::ORIGIN)
                .unwrap()
                .xyz()
                .0
                .to_bits(),
            (-gap).to_bits()
        );
        assert_eq!(
            g.position_in(right, child_local, child)
                .unwrap()
                .xyz()
                .0
                .to_bits(),
            (-gap).to_bits()
        );
    }

    #[test]
    fn domain_lattice_uses_index_delta_not_approximate_origins() {
        use mps_cosmos::domain::{DomainIndex, DomainLattice};
        use num_bigint::BigInt;
        use num_traits::One;

        let lattice = DomainLattice::default_domain();
        let edge = lattice.edge();
        let gap = 2.0f64.powi(28);
        let big = BigInt::one() << 60u32;
        let mut g = FrameGraph::new();
        let universe = g.add_root_leveled(FrameLevel::Universe);
        let left = g
            .add_domain(universe, lattice, DomainIndex::new(big.clone(), 0, 0))
            .unwrap();
        let right = g
            .add_domain(
                universe,
                lattice,
                DomainIndex::new(big + BigInt::one(), 0, 0),
            )
            .unwrap();
        assert_eq!(
            g.frame(left).unwrap().origin(),
            g.frame(right).unwrap().origin(),
            "the adjacent indices intentionally share one rounded f64 origin"
        );

        let source = Position::new(edge - gap, 0.0, 0.0);
        assert_eq!(
            g.separation(left, source, right, Position::ORIGIN)
                .unwrap()
                .xyz()
                .0
                .to_bits(),
            (-gap).to_bits()
        );
        assert_eq!(
            g.separation(right, Position::ORIGIN, left, source)
                .unwrap()
                .xyz()
                .0
                .to_bits(),
            gap.to_bits()
        );
        let in_right = g.position_in(right, source, left).unwrap();
        assert_eq!(in_right.xyz().0.to_bits(), (-gap).to_bits());
        assert_eq!(
            g.position_in(left, in_right, right).unwrap().xyz(),
            source.xyz()
        );

        // An inexact scaled delta must use the ordered transforms instead.
        // Cancel the large origin at one endpoint so the expected edge is not
        // rounded away by the assertion's own f64 arithmetic.
        let minus_one = g
            .add_domain(universe, lattice, DomainIndex::new(-1, 0, 0))
            .unwrap();
        let right_local = Position::new(-g.frame(right).unwrap().origin().xyz().0, 0.0, 0.0);
        assert_eq!(
            g.separation(right, right_local, minus_one, Position::ORIGIN)
                .unwrap()
                .xyz()
                .0
                .to_bits(),
            edge.to_bits()
        );
        assert_eq!(
            g.position_in(minus_one, right_local, right)
                .unwrap()
                .xyz()
                .0
                .to_bits(),
            edge.to_bits()
        );

        // Origin edits are residual corrections to the exact lattice, not a
        // reason to replace the index delta with the stored origin difference.
        let origin_shift = 2.0f64.powi(88);
        let right_origin = g.frame(right).unwrap().origin().to_vector();
        assert!(g.set_origin(
            right,
            Offset::from_vector(right_origin + Vector::new(origin_shift, 0.0, 0.0))
        ));
        let shifted = edge + origin_shift;
        assert_eq!(
            g.separation(left, Position::ORIGIN, right, Position::ORIGIN)
                .unwrap()
                .xyz()
                .0
                .to_bits(),
            (-shifted).to_bits()
        );
        assert_eq!(
            g.separation(right, Position::ORIGIN, left, Position::ORIGIN)
                .unwrap()
                .xyz()
                .0
                .to_bits(),
            shifted.to_bits()
        );
        assert_eq!(
            g.position_in(right, Position::ORIGIN, left)
                .unwrap()
                .xyz()
                .0
                .to_bits(),
            (-shifted).to_bits()
        );
    }

    #[test]
    fn domain_lattice_applies_origin_offsets_and_residuals_in_both_directions() {
        use mps_cosmos::domain::{DomainIndex, DomainLattice};

        let lattice = DomainLattice::new(10).unwrap();
        let mut g = FrameGraph::new();
        let universe = g.add_root_leveled(FrameLevel::Universe);
        let left = g
            .add_domain(universe, lattice, DomainIndex::new(-1, 0, 0))
            .unwrap();
        let right = g
            .add_domain(universe, lattice, DomainIndex::new(2, 0, 0))
            .unwrap();
        let left_child = g
            .add_child(left, Offset::new(3.0, -5.0, 7.0), None)
            .unwrap();
        let right_child = g
            .add_child(right, Offset::new(11.0, -13.0, 17.0), None)
            .unwrap();

        let left_origin = g.frame(left).unwrap().origin().to_vector();
        let right_origin = g.frame(right).unwrap().origin().to_vector();
        assert!(g.set_origin(
            left,
            Offset::from_vector(left_origin + Vector::new(19.0, -23.0, 29.0))
        ));
        assert!(g.set_origin(
            right,
            Offset::from_vector(right_origin + Vector::new(31.0, -37.0, 41.0))
        ));

        let a = Position::new(43.0, -47.0, 53.0);
        let b = Position::new(59.0, -61.0, 67.0);
        // (-1 - 2) * 1024 + (left child - right child)
        // + (left origin edit - right origin edit) + (a - b).
        let expected = Vector::new(-3108.0, 36.0, -36.0);
        assert_eq!(
            g.separation(left_child, a, right_child, b)
                .unwrap()
                .to_vector(),
            expected
        );
        assert_eq!(
            g.separation(right_child, b, left_child, a)
                .unwrap()
                .to_vector(),
            -expected
        );

        let in_right = g.position_in(right_child, a, left_child).unwrap();
        assert_eq!(in_right.xyz(), (-3049.0, -25.0, 31.0));
        assert_eq!(
            g.position_in(left_child, in_right, right_child)
                .unwrap()
                .xyz(),
            a.xyz()
        );
    }

    #[test]
    fn domain_lattice_falls_back_for_rotation() {
        use mps_cosmos::domain::{DomainIndex, DomainLattice};

        let lattice = DomainLattice::new(10).unwrap();
        let mut g = FrameGraph::new();
        let universe = g.add_root_leveled(FrameLevel::Universe);
        let left = g
            .add_domain(universe, lattice, DomainIndex::origin())
            .unwrap();
        let right = g
            .add_domain(universe, lattice, DomainIndex::new(1, 0, 0))
            .unwrap();
        assert!(g.set_rotation(left, Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2)));

        let a = Position::new(1.0, 2.0, 3.0);
        let b = Position::new(4.0, 5.0, 6.0);
        let separated = g.separation(left, a, right, b).unwrap().to_vector();
        assert_eq!(separated.x, -1030.0);
        assert!((separated.y + 4.0).abs() < 1.0e-12);
        assert_eq!(separated.z, -3.0);
        let in_right = g.position_in(right, a, left).unwrap();
        assert!((in_right.to_vector() - Vector::new(-1026.0, 1.0, 3.0)).length() < 1.0e-12);
        let back = g.position_in(left, in_right, right).unwrap();
        assert!((back.to_vector() - a.to_vector()).length() < 1.0e-12);
    }

    #[test]
    fn domain_lattice_product_overflow_falls_back_to_ordered_transforms() {
        use mps_cosmos::domain::{DomainIndex, DomainLattice};
        use num_bigint::BigInt;
        use num_traits::{One, ToPrimitive};

        let lattice = DomainLattice::new(770).unwrap();
        let unit = BigInt::one() << 252u32;
        let mut g = FrameGraph::new();
        let universe = g.add_root_leveled(FrameLevel::Universe);
        let a = g
            .add_domain(universe, lattice, DomainIndex::new(unit.clone() * 3, 0, 0))
            .unwrap();
        let b = g
            .add_domain(universe, lattice, DomainIndex::new(-unit, 0, 0))
            .unwrap();

        let dx = BigInt::one() << 254u32;
        assert!(dx.to_f64().unwrap().is_finite());
        assert!((dx.to_f64().unwrap() * lattice.edge()).is_infinite());
        let a_origin = g.frame(a).unwrap().origin().to_vector();
        let b_origin = g.frame(b).unwrap().origin().to_vector();
        assert!(
            [a_origin.x, a_origin.y, a_origin.z]
                .into_iter()
                .all(f64::is_finite)
        );
        assert!(
            [b_origin.x, b_origin.y, b_origin.z]
                .into_iter()
                .all(f64::is_finite)
        );

        // Each endpoint is exactly the universe origin. The unscaled index
        // delta is exact, but its edge product is not; only the fallback can
        // cancel the two finite origin/local pairs without forming infinity.
        let a_local = Position::from_vector(-a_origin);
        let b_local = Position::from_vector(-b_origin);
        assert_eq!(g.separation(a, a_local, b, b_local).unwrap(), Offset::ZERO);
        assert_eq!(
            g.position_in(b, a_local, a).unwrap(),
            Position::from_vector(-b_origin)
        );
        assert_eq!(
            g.position_in(a, b_local, b).unwrap(),
            Position::from_vector(-a_origin)
        );
    }

    #[test]
    fn domain_lattice_accumulator_overflow_falls_back_to_nca() {
        use mps_cosmos::domain::{DomainIndex, DomainLattice};

        let lattice = DomainLattice::new(1023).unwrap();
        let edge = lattice.edge();
        let mut g = FrameGraph::new();
        let universe = g.add_root_leveled(FrameLevel::Universe);
        let a = g
            .add_domain(universe, lattice, DomainIndex::origin())
            .unwrap();
        let b = g
            .add_domain(universe, lattice, DomainIndex::new(1, 0, 0))
            .unwrap();
        let child = g
            .add_child(a, Offset::new(-f64::MAX, 0.0, 0.0), None)
            .unwrap();
        let a_local = Position::new(f64::MAX, 0.0, 0.0);
        let b_local = Position::new(-edge, 0.0, 0.0);

        // The finite -edge lattice and the negative descendant origin overflow
        // when added in that order. The ordered transform first cancels each
        // origin/local pair, so both endpoints are exactly the universe origin.
        assert!((-edge - f64::MAX).is_infinite());
        assert_eq!(
            g.separation(child, a_local, b, b_local).unwrap(),
            Offset::ZERO
        );
        assert_eq!(
            g.separation(b, b_local, child, a_local).unwrap(),
            Offset::ZERO
        );
        assert_eq!(
            g.position_in(b, a_local, child).unwrap().xyz().0.to_bits(),
            (-edge).to_bits()
        );
    }

    /// `translate_all` takes effect **exactly once per chain**: a frame at depth `d` must not shift by `d x offset`.
    ///
    /// `origin` is the displacement **relative to the parent frame**, and `origin_in_root` adds up the whole chain (**excluding the root frame**).
    /// So "add the offset to every level" shifts a frame at depth `d` by `d x offset` -- that was a real bug,
    /// measured as a depth-4 frame off by `-4e9` instead of `-1e9`.
    ///
    /// Fix: add it only to the **direct children of the root frame**, so the chain sum changes by exactly one `offset`.
    #[test]
    fn translate_all_shifts_each_chain_by_exactly_once() {
        let mut g = FrameGraph::new();
        let root = g.add_root();
        // Build a depth-4 chain: root -> a -> b -> c -> d
        let a = g.add_child(root, Offset::new(1.0, 0.0, 0.0), None).unwrap();
        let b = g.add_child(a, Offset::new(2.0, 0.0, 0.0), None).unwrap();
        let c = g.add_child(b, Offset::new(4.0, 0.0, 0.0), None).unwrap();
        let d = g.add_child(c, Offset::new(8.0, 0.0, 0.0), None).unwrap();

        let depth = g.depth(d).expect("depth");
        assert_eq!(depth, 4, "root → a → b → c → d");

        let before: Vec<f64> = [a, b, c, d]
            .iter()
            .map(|id| g.origin_in_root(*id).unwrap().xyz().0)
            .collect();
        let offset = Offset::new(100.0, 0.0, 0.0);
        g.translate_all(offset);
        let after: Vec<f64> = [a, b, c, d]
            .iter()
            .map(|id| g.origin_in_root(*id).unwrap().xyz().0)
            .collect();

        for (i, (b0, a0)) in before.iter().zip(after.iter()).enumerate() {
            let moved = a0 - b0;
            assert!(
                (moved - 100.0).abs() < 1e-9,
                "frame {i}: root origin must shift by exactly one offset (100), got {moved}. \
                 Shifting every frame's origin makes it depth × offset."
            );
        }
        // The root frame's own origin is meaningless (`origin_in_root` excludes the root frame) and must not be used as an anchor.
        assert_eq!(
            g.origin_in_root(root).unwrap().xyz().0,
            0.0,
            "the root frame IS the origin; its own offset field is never applied"
        );
    }

    // ------------------------------------------ Anchored (frame-tagged coordinates)

    /// `Anchored` refuses to subtract across frames, and only the same frame gives an `Offset`.
    #[test]
    fn anchored_offset_requires_the_same_frame() {
        let mut g = FrameGraph::new();
        let galaxy = g.add_root_leveled(FrameLevel::Galaxy);
        let a = g
            .add_child_leveled(
                galaxy,
                Offset::new(1.0e9, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::StellarSystem,
            )
            .unwrap();
        let b = g
            .add_child_leveled(
                galaxy,
                Offset::new(3.0e9, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::StellarSystem,
            )
            .unwrap();

        let pa = Anchored::new(a, Position::new(10.0, 0.0, 0.0));
        let pb = Anchored::new(a, Position::new(4.0, 0.0, 0.0));
        let across = Anchored::new(b, Position::new(4.0, 0.0, 0.0));

        assert_eq!(
            pa.offset_within_frame(pb).unwrap().xyz().0,
            6.0,
            "same frame: a plain f64 subtraction"
        );
        assert!(
            pa.offset_within_frame(across).is_none(),
            "different frames must not subtract directly"
        );

        // Finite endpoints can still overflow when subtracted in the same frame.
        let max = Position::new(f64::MAX, 0.0, 0.0);
        let min = Position::new(-f64::MAX, 0.0, 0.0);
        assert_eq!(
            g.separation(a, max, a, Position::ORIGIN).unwrap().xyz(),
            (f64::MAX, 0.0, 0.0)
        );
        assert_eq!(
            g.separation(a, max, a, min),
            Err(FrameError::NonFiniteOrigin)
        );

        // Crossing frames goes through the graph, which knows the ancestor chain.
        let sep = g.separation_of(pa, across).unwrap();
        // a is at +1e9, b at +3e9, so a - b = -2e9, plus both locals.
        assert!(
            (sep.xyz().0 - (-2.0e9 + 6.0)).abs() < 1.0,
            "got {}",
            sep.xyz().0
        );
    }

    #[test]
    fn sector_boundary_keeps_fractional_gap_in_both_directions() {
        let mut g = FrameGraph::new();
        let galaxy = g.add_root_leveled(FrameLevel::Galaxy);
        let lattice = SectorLattice::new(53).unwrap();
        let left = g
            .add_sector(galaxy, lattice, SectorIndex::new(2, 0, 0))
            .unwrap();
        let right = g
            .add_sector(galaxy, lattice, SectorIndex::new(3, 0, 0))
            .unwrap();
        let a = p(lattice.edge() - 1.0, 0.0, 0.0);
        let b = p(0.25, 0.0, 0.0);
        assert_eq!(g.separation(right, b, left, a).unwrap().xyz().0, 1.25);
        assert_eq!(g.separation(left, a, right, b).unwrap().xyz().0, -1.25);
        let in_right = g.position_in(right, a, left).unwrap();
        assert_eq!(in_right.xyz().0, -1.0);
        assert_eq!(g.position_in(left, in_right, right).unwrap().xyz(), a.xyz());
        let child = g
            .add_child(left, Offset::new(lattice.edge() - 1.0, 0.0, 0.0), None)
            .unwrap();
        assert_eq!(g.position_in(right, b, child).unwrap().xyz().0, -0.75);
    }

    #[test]
    fn sector_boundary_preserves_identity_descendant_and_shifted_origin() {
        let mut g = FrameGraph::new();
        let galaxy = g.add_root_leveled(FrameLevel::Galaxy);
        let lattice = SectorLattice::new(53).unwrap();
        let left = g
            .add_sector(galaxy, lattice, SectorIndex::new(2, 0, 0))
            .unwrap();
        let right = g
            .add_sector(galaxy, lattice, SectorIndex::new(3, 0, 0))
            .unwrap();
        let child = g
            .add_child(left, Offset::ZERO, Some(Rotation::IDENTITY))
            .unwrap();
        let a = p(lattice.edge() - 1.0, 0.0, 0.0);
        assert_eq!(g.position_in(right, a, child).unwrap().xyz().0, -1.0);
        assert!(g.set_origin(right, Offset::new(3.0 * lattice.edge() + 4.0, 0.0, 0.0)));
        assert_eq!(g.position_in(right, a, child).unwrap().xyz().0, -5.0);
        let probe = g
            .add_child(right, Offset::new(0.25, 0.0, 0.0), None)
            .unwrap();
        assert_eq!(
            g.separation(probe, Position::ORIGIN, child, a)
                .unwrap()
                .xyz()
                .0,
            5.25
        );
        assert_eq!(g.position_in(probe, a, child).unwrap().xyz().0, -5.25);
    }

    #[test]
    fn sector_queries_follow_edited_origin() {
        let mut g = FrameGraph::new();
        let galaxy = g.add_root_leveled(FrameLevel::Galaxy);
        let lattice = SectorLattice::new(10).unwrap();
        let left = g.add_sector(galaxy, lattice, SectorIndex::ORIGIN).unwrap();
        let right = g
            .add_sector(galaxy, lattice, SectorIndex::new(1, 0, 0))
            .unwrap();
        assert!(g.set_origin(right, Offset::new(1025.0, 0.0, 0.0)));
        let zero = Position::ORIGIN;
        assert_eq!(g.position_in(left, zero, right).unwrap().xyz().0, 1025.0);
        assert_eq!(
            g.separation(right, zero, left, zero).unwrap().xyz().0,
            1025.0
        );
    }

    /// `separation_of` is exactly the tuple API with the frames glued on.
    #[test]
    fn anchored_separation_matches_the_tuple_api() {
        let mut g = FrameGraph::new();
        let root = g.add_root_leveled(FrameLevel::Galaxy);
        let sector_lattice = SectorLattice::new(53).unwrap();
        let s0 = g
            .add_sector(root, sector_lattice, SectorIndex::ORIGIN)
            .unwrap();
        let s1 = g
            .add_sector(root, sector_lattice, SectorIndex::new(1, 0, 0))
            .unwrap();

        let a = Anchored::new(s0, Position::new(123.0, -4.0, 7.0));
        let b = Anchored::new(s1, Position::new(-8.0, 0.5, 1.0));
        let tagged = g.separation_of(a, b).unwrap();
        let tuple = g
            .separation(a.frame(), a.local(), b.frame(), b.local())
            .unwrap();
        assert_eq!(
            tagged.xyz(),
            tuple.xyz(),
            "the two APIs must agree bit for bit"
        );
    }

    /// `to_frame` retags the value, and `lift_to` stops at the requested ancestor.
    #[test]
    fn anchored_to_frame_retags_the_value() {
        let mut g = FrameGraph::new();
        let root = g.add_root_leveled(FrameLevel::Galaxy);
        let star = g
            .add_child_leveled(
                root,
                Offset::new(2.0e11, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::StellarSystem,
            )
            .unwrap();
        let planet = g
            .add_child_leveled(
                star,
                Offset::new(1.5e11, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Planet,
            )
            .unwrap();

        let at = Anchored::new(planet, Position::new(1_000.0, 0.0, 0.0));
        let in_star = g.to_frame(at, star).unwrap();
        assert_eq!(in_star.frame(), star, "the tag follows the target");
        assert!(
            (in_star.local().xyz().0 - (1.5e11 + 1_000.0)).abs() < 1.0,
            "got {}",
            in_star.local().xyz().0
        );

        let in_galaxy = g.lift_to(at, root).unwrap();
        assert_eq!(in_galaxy.frame(), root);
        assert!(
            (in_galaxy.local().xyz().0 - (3.5e11 + 1_000.0)).abs() < 1.0,
            "got {}",
            in_galaxy.local().xyz().0
        );

        // Lifting to a non-ancestor is not a lift: the graph refuses it.
        assert!(
            g.lift_to(Anchored::new(star, Position::ORIGIN), planet)
                .is_err()
        );
    }

    // ------------------------------------------ Level 5 is the stellar system

    /// Level 5 models the **stellar system**, and the old `Star` name is an alias of it.
    ///
    /// An individual star is an anchor point inside that frame, not a frame of its own:
    /// S-type planets hang from the system with their origin on the star, P-type planets
    /// hang from the same frame with `origin_local ≈ 0`.
    #[test]
    fn level_five_is_the_stellar_system() {
        assert_eq!(FrameLevel::StellarSystem.rank(), 5);
        assert_eq!(
            FrameLevel::Star,
            FrameLevel::StellarSystem,
            "the historical name must alias the same ordinal"
        );
        assert_eq!(
            mps_cosmos::ffi::COSMOS_LEVEL_STELLAR_SYSTEM,
            mps_cosmos::ffi::COSMOS_LEVEL_STAR,
            "the C ABI keeps both names on the same number"
        );
        assert_eq!(mps_cosmos::ffi::COSMOS_LEVEL_STELLAR_SYSTEM, 5);
    }

    /// A multi-star barycentre is an anchor inside a galaxy, not a top-level object.
    #[test]
    fn barycenter_must_hang_from_a_galaxy_or_sector() {
        let mut g = FrameGraph::new();
        let universe = g.add_root_leveled(FrameLevel::Universe);
        let galaxy = g
            .add_child_leveled(
                universe,
                Offset::new(0.0, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Galaxy,
            )
            .unwrap();

        // Directly under the universe: rejected.
        let err = g
            .add_child_leveled(
                universe,
                Offset::new(1.0, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Barycenter,
            )
            .expect_err("a barycentre cannot hang from the universe");
        assert!(matches!(
            err,
            FrameError::LevelOutOfOrder {
                child: FrameLevel::Barycenter,
                ..
            }
        ));

        // Under a galaxy: allowed, and a stellar system may then hang from it with
        // `origin_local ≈ 0`, which is what keeps f64 precision for the planets.
        let bary = g
            .add_child_leveled(
                galaxy,
                Offset::new(1.0e17, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Barycenter,
            )
            .unwrap();
        let system = g
            .add_child_leveled(
                bary,
                Offset::new(0.0, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::StellarSystem,
            )
            .unwrap();
        assert_eq!(
            g.frame(system).unwrap().level(),
            Some(FrameLevel::StellarSystem)
        );
        assert_eq!(
            g.frame(system).unwrap().origin().xyz(),
            (0.0, 0.0, 0.0),
            "the stellar system sits on the barycentre (origin_local = 0)"
        );
    }

    // ------------------------------------------ Nearest common ancestor

    /// The `O(d)` nearest-common-ancestor walk must agree with the obvious `O(d^2)`
    /// definition on **every** pair, including pairs in different trees.
    ///
    /// The fast version exists because this call sits under every cross-frame query, and
    /// the cheap way to write it ("first ancestor of `a` that is an ancestor of `b`") costs
    /// a full chain walk per candidate. Replacing it is only safe if the answers are
    /// identical, which is what this pins down.
    #[test]
    fn nearest_common_ancestor_matches_the_definition() {
        fn brute_force(g: &FrameGraph, a: FrameId, b: FrameId) -> Option<FrameId> {
            let mut chain = Vec::new();
            let mut cur = Some(a);
            while let Some(id) = cur {
                chain.push(id);
                cur = g.frame(id).and_then(|f| f.parent());
            }
            let mut cur = Some(b);
            while let Some(id) = cur {
                if chain.contains(&id) {
                    return Some(id);
                }
                cur = g.frame(id).and_then(|f| f.parent());
            }
            None
        }

        // A tree with three depths, two branches and a second root.
        let mut g = FrameGraph::new();
        let universe = g.add_root_leveled(FrameLevel::Universe);
        let galaxy = g
            .add_child_leveled(
                universe,
                Offset::new(0.0, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Galaxy,
            )
            .unwrap();
        let bary = g
            .add_child_leveled(
                galaxy,
                Offset::new(1.0e17, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Barycenter,
            )
            .unwrap();
        let system = g
            .add_child_leveled(
                bary,
                Offset::new(0.0, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::StellarSystem,
            )
            .unwrap();
        let planet = g
            .add_child_leveled(
                system,
                Offset::new(1.5e11, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Planet,
            )
            .unwrap();
        let moon = g
            .add_child_leveled(
                planet,
                Offset::new(4.0e8, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Satellite,
            )
            .unwrap();
        // A sibling branch of the same galaxy.
        let other_system = g
            .add_child_leveled(
                bary,
                Offset::new(1.0e15, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::StellarSystem,
            )
            .unwrap();
        // A second, unrelated tree.
        let lonely = g.add_root_leveled(FrameLevel::Galaxy);

        let ids: Vec<FrameId> = g.ids().collect();
        assert!(ids.len() >= 8, "the fixture must have several frames");
        for &a in &ids {
            for &b in &ids {
                assert_eq!(
                    g.nearest_common_ancestor(a, b),
                    brute_force(&g, a, b),
                    "NCA mismatch for {a:?} and {b:?}"
                );
            }
        }

        // Spot-checks that the fixture is what the test thinks it is.
        assert_eq!(g.nearest_common_ancestor(moon, planet), Some(planet));
        assert_eq!(g.nearest_common_ancestor(moon, other_system), Some(bary));
        assert_eq!(g.nearest_common_ancestor(moon, lonely), None);
        assert_eq!(g.nearest_common_ancestor(moon, moon), Some(moon));
    }

    // ------------------------------------------ Structural validation

    /// A graph built through [`StarSystem`](mps_cosmos::star_system::StarSystem) is clean:
    /// the barycentre has its system, and the system sits on it.
    #[test]
    fn validate_structure_accepts_a_built_star_system() {
        use mps_cosmos::star_system::{StarSpec, StarSystem};
        let mut g = FrameGraph::new();
        let galaxy = g.add_root_leveled(FrameLevel::Galaxy);
        let _system = StarSystem::build(
            &mut g,
            galaxy,
            1.327_124_400_18e20,
            &[StarSpec::centred(1.989e30)],
        )
        .expect("valid system");

        assert_eq!(
            g.validate_structure(),
            Vec::new(),
            "a system built by the builder must report no issues"
        );
    }

    /// A barycentre with nothing hanging from it anchors nothing: the check reports it, and
    /// reports it against the barycentre's own id so a diagnostic can point at it.
    #[test]
    fn validate_structure_reports_a_dangling_barycenter() {
        let mut g = FrameGraph::new();
        let galaxy = g.add_root_leveled(FrameLevel::Galaxy);
        let bary = g
            .add_child_leveled(
                galaxy,
                Offset::new(1.0e17, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Barycenter,
            )
            .unwrap();

        let issues = g.validate_structure();
        assert_eq!(issues.len(), 1, "got {issues:?}");
        assert_eq!(issues[0].frame, bary);
        assert_eq!(
            issues[0].kind,
            StructureIssueKind::BarycenterWithoutStellarSystem
        );

        // Adding the system clears it - the check is about the whole graph, not a snapshot.
        g.add_child_leveled(
            bary,
            Offset::ZERO,
            None,
            Vector::ZERO,
            FrameLevel::StellarSystem,
        )
        .unwrap();
        assert_eq!(g.validate_structure(), Vec::new());
    }

    /// A stellar system that does not sit on its barycentre throws away the precision the
    /// level exists for; the report says by how much.
    #[test]
    fn validate_structure_reports_a_stellar_system_off_the_barycenter() {
        let mut g = FrameGraph::new();
        let galaxy = g.add_root_leveled(FrameLevel::Galaxy);
        let bary = g
            .add_child_leveled(
                galaxy,
                Offset::new(1.0e17, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Barycenter,
            )
            .unwrap();
        // 1e9 m of needless offset at the scale where the grid is still metres.
        g.add_child_leveled(
            bary,
            Offset::new(1.0e9, 0.0, 0.0),
            None,
            Vector::ZERO,
            FrameLevel::StellarSystem,
        )
        .unwrap();

        let issues = g.validate_structure();
        assert_eq!(issues.len(), 1, "got {issues:?}");
        match issues[0].kind {
            StructureIssueKind::StellarSystemNotOnBarycenter { offset_m } => {
                assert!((offset_m - 1.0e9).abs() < 1.0, "got {offset_m:e}");
            }
            other => panic!("expected StellarSystemNotOnBarycenter, got {other:?}"),
        }
    }

    /// A sector is a block of a galaxy lattice, so anywhere else its integer index is
    /// meaningless. The constructor allows the pair (only the ordering is checked there), so
    /// this is exactly what the validator is for.
    #[test]
    fn validate_structure_reports_a_sector_outside_a_galaxy() {
        let mut g = FrameGraph::new();
        let universe = g.add_root_leveled(FrameLevel::Universe);
        let stray = g
            .add_child_leveled(
                universe,
                Offset::new(1.0, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Sector,
            )
            .unwrap();

        let issues = g.validate_structure();
        assert_eq!(issues.len(), 1, "got {issues:?}");
        assert_eq!(issues[0].frame, stray);
        assert_eq!(issues[0].kind, StructureIssueKind::SectorOutsideGalaxy);
    }

    /// A satellite belongs on a planet. `add_satellite` applies that rule at construction, so the
    /// validator is what reports graphs produced another way (an archive, a replay, the generic
    /// `add_child_leveled`, or a satellite root).
    #[test]
    fn validate_structure_reports_a_satellite_outside_a_planet() {
        // The accepted path: planet -> satellite is clean.
        let mut g = FrameGraph::new();
        let planet = g.add_root_leveled(FrameLevel::Planet);
        g.add_satellite(planet, "Moon", Offset::new(3.844e8, 0.0, 0.0))
            .unwrap();
        assert_eq!(
            g.validate_structure(),
            Vec::new(),
            "a satellite hanging from a planet is the definition of the level"
        );

        // A satellite **root** is representable but meaningless.
        let mut rooted = FrameGraph::new();
        let stray_root = rooted.add_root_leveled(FrameLevel::Satellite);
        let issues = rooted.validate_structure();
        assert_eq!(issues.len(), 1, "got {issues:?}");
        assert_eq!(issues[0].frame, stray_root);
        assert_eq!(issues[0].kind, StructureIssueKind::SatelliteOutsidePlanet);

        // The generic constructor still allows a galaxy parent (it only checks the ordering);
        // the validator is the one that names the problem, against the satellite's own id.
        let mut k = FrameGraph::new();
        let galaxy = k.add_root_leveled(FrameLevel::Galaxy);
        let stray = k
            .add_child_leveled(
                galaxy,
                Offset::new(1.0, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Satellite,
            )
            .unwrap();
        let issues = k.validate_structure();
        assert_eq!(issues.len(), 1, "got {issues:?}");
        assert_eq!(issues[0].frame, stray);
        assert_eq!(issues[0].kind, StructureIssueKind::SatelliteOutsidePlanet);
    }

    // ------------------------------------------ Declared body classes (v7)

    /// A class is the host's statement: it survives a frame that disagrees, and the mismatch is
    /// reported instead of silently overriding either side.
    #[test]
    fn body_class_is_authoritative_and_contradictions_are_reported() {
        use mps_cosmos::body_role::BodyClass;
        use mps_cosmos::star_system::PlanetClass;

        let mut w = CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            ..Default::default()
        });
        let galaxy = w
            .frames_mut()
            .graph_mut()
            .add_root_leveled(FrameLevel::Galaxy);
        let planet_frame = w
            .frames_mut()
            .graph_mut()
            .add_child_leveled(
                galaxy,
                Offset::new(1.0e11, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Planet,
            )
            .unwrap();

        let mut b = satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 0.1);
        b = b.gravity_scale(0.0);
        let body = w.insert_body(b);
        w.assign_frame_local(body, planet_frame, Position::ORIGIN)
            .expect("attach to the planet frame");

        // Classified correctly: no contradiction.
        let class = BodyClass::Planet {
            system: galaxy,
            class: PlanetClass::Barycenter,
        };
        w.set_body_class(body, class).expect("body exists");
        assert_eq!(w.body_class(body), Some(class));
        assert!(
            w.contradicting_body_classes().is_empty(),
            "a planet on a planet frame is consistent"
        );

        // The same body attached to the galaxy frame contradicts, and the declaration is kept
        // unchanged: the check reports, it does not repair.
        w.assign_frame_local(body, galaxy, Position::ORIGIN)
            .expect("attach to the galaxy frame");
        assert_eq!(
            w.body_class(body),
            Some(class),
            "the declaration must not be overwritten by the frame"
        );
        let reported = w.contradicting_body_classes();
        assert_eq!(reported.len(), 1);
        assert_eq!(reported[0].0, body);
        assert_eq!(reported[0].1, class);

        // Clearing is explicit and separate from detaching the frame.
        w.clear_body_class(body);
        assert_eq!(w.body_class(body), None);
        assert!(w.contradicting_body_classes().is_empty());
    }
}
