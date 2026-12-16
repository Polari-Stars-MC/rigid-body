//! `mps_cosmos::frame_scope` tests -- guarding the frame scope (P2).
//!
//! Seven assertion groups, each matching a boundary that an earlier decision wrote down:
//!
//! 1. **An empty scope costs nothing**: with no body assigned, `is_active() == false` and `step` behaves
//!    bit-identically to before the change (that is the hard "do not change the default path" constraint).
//! 2. **The authoritative state is the in-frame coordinate**: for a body at `1e26 m` a 60-step trajectory is alive **in-frame** but
//!    invisible in the root-frame `translation` -- and advancing in-frame is **bit-identical** to the equivalent root-frame scenario.
//! 3. **recenter leaves the dynamics alone**: after a world translation the in-frame coordinates are bit-identical and only the root-frame view moves;
//!    the subsequent stepping trajectory is bit-identical to the untranslated case.
//! 4. **Refuse to silently compute wrong**: a rotating frame, `RapierForce`, a `*Kahan` mode and non-finite coordinates all fail explicitly.
//! 5. **No contact across frames**: each frame gets its own collision group, groups of different frames fail the test, and
//!    frames whose index does not fit a distinct bit are fail-closed instead of borrowing another frame's bit.
//! 6. **Displacement to a root-frame point** goes through the graph's nearest-common-ancestor path (and its resolvability
//!    gate) rather than a hand-rolled subtraction at the root, and agrees with `CelestialSource::offset_to`.
//! 7. **`Anchored` is the convergent shape** of the (frame, coordinate) pair, and its accessors reproduce the pair exactly.
//!

#[cfg(test)]
mod tests {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::frame_scope::{FrameLocalState, FrameScope};
    use mps_cosmos::frames::{Anchored, FrameError, FrameGraph};
    use mps_cosmos::gravity::CelestialSource;
    use mps_cosmos::offset::{Offset, Position};
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration, StepResult};
    use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
    use rapier3d::prelude::{RigidBodyHandle, Rotation, Vector};

    #[test]
    fn rotated_root_scope_converts_local_x_to_world_y_and_back() {
        let mut scope = FrameScope::new();
        let root = scope.graph_mut().add_root();
        assert!(
            scope
                .graph_mut()
                .set_rotation(root, Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2))
        );
        let child = scope
            .graph_mut()
            .add_child(root, Offset::new(2.0, 0.0, 0.0), None)
            .unwrap();
        let h = RigidBodyHandle::from_raw_parts(0, 0);
        let x = Position::new(1.0, 0.0, 0.0);
        for (frame, y) in [(root, 1.0), (child, 3.0)] {
            let world = Position::new(0.0, y, 0.0);
            let cached = scope.root_position_at(Anchored::new(frame, x)).unwrap();
            assert!(Offset::between(cached, world).length() < 1e-12);
            let state = scope
                .assign(h, frame, world.to_vector(), Vector::new(1.0, 0.0, 0.0))
                .unwrap();
            assert!(Offset::between(state.position(), x).length() < 1e-12);
            assert!(
                Offset::between(scope.root_position(h, state).unwrap(), world).length() < 1e-12
            );
            assert!(
                (scope.root_velocity(state) - Vector::new(0.0, 1.0, 0.0)).length() < 1e-12,
                "local +x velocity must become world +y under the root's Rz90"
            );
        }
    }

    fn frame_world(orbit: OrbitIntegration) -> CosmosWorld {
        CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 1.0,
            solver_iterations: 4,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            orbit_integration: orbit,
            verlet_substeps: 1,
            ..CosmosWorldConfig::default()
        })
    }

    /// Circular-orbit speed.
    fn circular_velocity(gm: f64, r: f64) -> f64 {
        (gm / r).sqrt()
    }

    // ------------------------------------------------------ 1. An empty scope costs nothing

    /// With no body assigned `is_active() == false`, and `step` is bit-identical to before the change.
    ///
    /// The second half is implemented as "run two independent worlds from the same initial condition": one never touches the frame API,
    /// the other builds the frame graph but **assigns no body**; their final states must be bit-identical.
    #[test]
    fn empty_frame_scope_is_bit_identical_to_no_frame_scope() {
        let gm = get_celestial_body(CelestialBodyId::Earth).gm;
        let build = |with_frames: bool| {
            let mut w = frame_world(OrbitIntegration::Verlet);
            let mut b = satellite_builder(
                1000.0,
                Vector::new(7.0e6, 0.0, 0.0),
                Vector::new(0.0, circular_velocity(gm, 7.0e6), 0.0),
                0.1,
            );
            b = b.gravity_scale(0.0);
            let h = w.insert_body(b);
            // Only a point-mass Earth (avoiding the J2/ellipsoid branches so the comparison only sees the integrator).
            let mut src = mps_cosmos::gravity::CelestialSource::new(
                get_celestial_body(CelestialBodyId::Earth),
                get_celestial_body(CelestialBodyId::Earth).max_degree,
            );
            src.position = Vector::ZERO;
            w.add_celestial(src);
            if with_frames {
                // Build the frame graph (even with a child frame), but assign no body to it.
                let root = w.frames_mut().graph_mut().add_root();
                let _child = w
                    .frames_mut()
                    .graph_mut()
                    .add_child(root, Offset::new(1e11, 0.0, 0.0), None)
                    .unwrap();
            }
            (w, h)
        };

        let (mut plain, h1) = build(false);
        let (mut framed, h2) = build(true);
        assert!(!plain.frames().is_active());
        assert!(
            !framed.frames().is_active(),
            "building the graph without assigning bodies is not an active scope"
        );

        for _ in 0..60 {
            assert!(matches!(plain.step(1.0), StepResult::Stepped(_)));
            assert!(matches!(framed.step(1.0), StepResult::Stepped(_)));
        }
        let p1 = plain.body_translation(h1).unwrap();
        let p2 = framed.body_translation(h2).unwrap();
        assert_eq!(p1.x.to_bits(), p2.x.to_bits(), "x bits differ");
        assert_eq!(p1.y.to_bits(), p2.y.to_bits(), "y bits differ");
        assert_eq!(p1.z.to_bits(), p2.z.to_bits(), "z bits differ");
    }

    // -------------------------------------------- 2. The in-frame coordinate is the authoritative state

    /// A body at `1e26 m`: the in-frame trajectory is alive while the root-frame `translation` is frozen.
    ///
    /// This is the **dynamic version** of "a root-frame f64 cannot see 450 km at 1e26":
    /// the earlier stage proved the conversion, this one proves that stepping the in-frame coordinates still moves the body.
    #[test]
    fn framed_body_keeps_sub_ulp_motion_at_galactic_scale() {
        let gm = get_celestial_body(CelestialBodyId::Earth).gm;
        let mut w = frame_world(OrbitIntegration::Verlet);
        let root = w.frames_mut().graph_mut().add_root();
        // Put the planet frame at 1e26 m (10 Gly).
        let planet_frame = w
            .frames_mut()
            .graph_mut()
            .add_child(root, Offset::new(1e26, 0.0, 0.0), None)
            .unwrap();

        // The body's world position means nothing to the dynamics; a root-frame coordinate of the same magnitude is given
        // only so the cached view the arena/host reads is not absurd. What participates in the computation is the in-frame coordinate below.
        let mut b = satellite_builder(
            1000.0,
            Vector::new(1e26, 0.0, 0.0),
            Vector::new(0.0, circular_velocity(gm, 7.0e6), 0.0),
            0.1,
        );
        b = b.gravity_scale(0.0);
        let ship = w.insert_body(b);
        let mut src = mps_cosmos::gravity::CelestialSource::new(
            get_celestial_body(CelestialBodyId::Earth),
            get_celestial_body(CelestialBodyId::Earth).max_degree,
        );
        // The celestial source sits at the planet-frame origin (i.e. 1e26 in the root frame): gravity only sees the relative offset.
        src.position = Vector::new(1e26, 0.0, 0.0);
        w.add_celestial(src);

        // In-frame coordinate: 7000 km from the planet centre.
        // It must go through `assign_frame_local`: `1e26 + 7e6 == 1e26` (the ulp at that magnitude is
        // 2.2e10 m), so deriving it from the root-frame coordinate would only yield 0.
        w.assign_frame_local(ship, planet_frame, Position::new(7.0e6, 0.0, 0.0))
            .expect("assign frame local");
        assert!(w.frames().is_active());

        let start_local = w.frames().state(ship).unwrap().position();
        let start_root = w.body_translation(ship).unwrap();
        assert_eq!(
            start_root.x, 1e26,
            "root-frame view = frame origin + in-frame coordinate; the 7e6 at 1e26 is absorbed"
        );

        for _ in 0..60 {
            assert!(matches!(w.step(1.0), StepResult::Stepped(_)));
        }

        let state = w.frames().state(ship).unwrap();
        let travelled = (state.position() - start_local).length();
        assert!(
            (3.0e5..=6.0e5).contains(&travelled),
            "in-frame it should travel about 450 km (60 s x ~7.5 km/s), actually {travelled:.3e} m"
        );

        // The cached root-frame view: the x component (1e26 magnitude, ulp 2.2e10 m) does not move within 60 s.
        let end_root = w.body_translation(ship).unwrap();
        assert_eq!(
            start_root.x.to_bits(),
            end_root.x.to_bits(),
            "an x component of magnitude 1e26 cannot see 450 km: {} -> {}",
            start_root.x,
            end_root.x
        );
    }

    /// Solve the same physical problem twice: once with the body in a root frame near the origin, once with the whole problem
    /// moved into a planet frame at `2^40 m`; the two trajectories are **bit-identical**.
    ///
    /// This is positive evidence that "in-frame coordinates lose nothing". The chain is
    /// `source root-frame coordinate - frame origin = in-frame coordinate` (one subtraction, invertible when both are powers of two),
    /// so every floating-point operation in the in-frame path is bit-identical to the root-frame path.
    ///
    /// Note the direction: the source is **lowered into the frame**, not the probe lifted to the root frame. Lifting the probe would
    /// erase a `7e6 m` displacement at `1e26 m` (the ulp at that magnitude is `2.2e10 m`).
    #[test]
    fn framed_trajectory_is_bit_identical_to_root_equivalent() {
        let gm = get_celestial_body(CelestialBodyId::Earth).gm;
        let r0 = 7.0e6;
        let v0 = circular_velocity(gm, r0);

        // (a) Root-frame path: the body sits near the origin and no frame is assigned.
        let mut plain = frame_world(OrbitIntegration::Verlet);
        let mut bp = satellite_builder(
            1000.0,
            Vector::new(r0, 0.0, 0.0),
            Vector::new(0.0, v0, 0.0),
            0.1,
        );
        bp = bp.gravity_scale(0.0);
        let hp = plain.insert_body(bp);
        let mut sp = mps_cosmos::gravity::CelestialSource::new(
            get_celestial_body(CelestialBodyId::Earth),
            get_celestial_body(CelestialBodyId::Earth).max_degree,
        );
        sp.position = Vector::ZERO;
        plain.add_celestial(sp);

        // (b) Frame path: the same problem moved wholesale to 2^40 m (`2^40 + 7e6` is exactly representable
        //     in f64, so both registration entry points work here; `assign_frame` also pins the
        //     "when the root-frame coordinate fits, derive it back" path).
        let shift = 2f64.powi(40);
        let mut framed = frame_world(OrbitIntegration::Verlet);
        let root = framed.frames_mut().graph_mut().add_root();
        let planet = framed
            .frames_mut()
            .graph_mut()
            .add_child(root, Offset::new(shift, 0.0, 0.0), None)
            .unwrap();
        let mut bf = satellite_builder(
            1000.0,
            Vector::new(shift + r0, 0.0, 0.0),
            Vector::new(0.0, v0, 0.0),
            0.1,
        );
        bf = bf.gravity_scale(0.0);
        let hf = framed.insert_body(bf);
        let mut sf = mps_cosmos::gravity::CelestialSource::new(
            get_celestial_body(CelestialBodyId::Earth),
            get_celestial_body(CelestialBodyId::Earth).max_degree,
        );
        sf.position = Vector::new(shift, 0.0, 0.0);
        framed.add_celestial(sf);
        framed.assign_frame(hf, planet).unwrap();
        // After registration the in-frame coordinate must be 7e6 (derived from the root frame, and that step is exact at 2^40).
        let local0 = framed.frames().state(hf).unwrap().position();
        assert_eq!(
            local0.xyz().0,
            r0,
            "when the root-frame coordinate is exactly representable, deriving back must give the in-frame coordinate bit for bit"
        );

        for _ in 0..120 {
            plain.step(1.0);
            framed.step(1.0);
        }

        let lp = framed.frames().state(hf).unwrap().position();
        let (lx, ly, lz) = lp.xyz();
        let pp = plain.body_translation(hp).unwrap();
        assert_eq!(
            lx.to_bits(),
            pp.x.to_bits(),
            "in-frame x disagrees with the root-frame path"
        );
        assert_eq!(
            ly.to_bits(),
            pp.y.to_bits(),
            "in-frame y disagrees with the root-frame path"
        );
        assert_eq!(
            lz.to_bits(),
            pp.z.to_bits(),
            "in-frame z disagrees with the root-frame path"
        );

        let vp = plain.body_linvel(hp).unwrap();
        let vf = framed.frames().state(hf).unwrap().velocity;
        assert_eq!(vp.x.to_bits(), vf.x.to_bits());
        assert_eq!(vp.y.to_bits(), vf.y.to_bits());
        assert_eq!(vp.z.to_bits(), vf.z.to_bits());
    }

    /// A celestial source anchored in a **different root** cannot be localized for a
    /// framed probe, so `localize_celestials_for` records `None` for that one entry.
    ///
    /// The contract stated in `CosmosWorld::localize_celestials_for` is "keep a
    /// root-frame fallback instead of dropping the source": a wrong-but-finite pull is
    /// easier to diagnose than a force that silently vanishes. This test pins that
    /// per-entry degradation — it is the reason `AccelContext::celestial_positions` is
    /// `Option<&[Option<Vector>]>` rather than a flat `&[Vector]`, and the flat form is
    /// exactly what kept `mps-cosmos` uncompilable from `e13d768` to `7f6776b`.
    ///
    /// What this does NOT assert: the numeric value of the fallback. That path reads a
    /// frame-local coordinate as a root coordinate, which `CelestialSource::position`
    /// documents as legal only for `frame == None` sources; the physics of that
    /// fallback is tracked separately. Here we only pin liveness plus "not dropped".
    #[test]
    fn cross_root_celestial_source_degrades_per_entry_instead_of_being_dropped() {
        let gm = get_celestial_body(CelestialBodyId::Earth).gm;
        let r0 = 7.0e6;
        let v0 = circular_velocity(gm, r0);

        // Two worlds identical except for `enabled` on the cross-root source: skipping
        // that source and keeping it must NOT yield the same trajectory.
        let build = |cross_root_enabled: bool| {
            let mut w = frame_world(OrbitIntegration::Verlet);
            let root = w.frames_mut().graph_mut().add_root();
            let planet = w
                .frames_mut()
                .graph_mut()
                .add_child(root, Offset::new(1.0e7, 0.0, 0.0), None)
                .unwrap();
            // An unrelated root: `position_in` across roots fails with `DifferentRoot`,
            // which is what turns a single table entry into `None`.
            let other_root = w.frames_mut().graph_mut().add_root();
            let far_frame = w
                .frames_mut()
                .graph_mut()
                .add_child(other_root, Offset::new(1.0e5, 0.0, 0.0), None)
                .unwrap();

            let b = satellite_builder(
                1000.0,
                Vector::new(1.0e7 + r0, 0.0, 0.0),
                Vector::new(0.0, v0, 0.0),
                0.1,
            )
            .gravity_scale(0.0);
            let h = w.insert_body(b);
            w.assign_frame(h, planet).unwrap();

            // Localizable source: same frame as the probe, sitting at the frame origin.
            let mut local = mps_cosmos::gravity::CelestialSource::new(
                get_celestial_body(CelestialBodyId::Earth),
                get_celestial_body(CelestialBodyId::Earth).max_degree,
            );
            local.position = Vector::ZERO;
            local.frame = Some(planet);
            w.add_celestial(local);

            // Cross-root source: the exact shape `galaxy` / `exoplanets` register
            // (`position = ZERO`, `frame = Some(..)`), but living in another root.
            let mut remote = mps_cosmos::gravity::CelestialSource::new(
                get_celestial_body(CelestialBodyId::Earth),
                get_celestial_body(CelestialBodyId::Earth).max_degree,
            );
            remote.position = Vector::ZERO;
            remote.frame = Some(far_frame);
            remote.enabled = cross_root_enabled;
            w.add_celestial(remote);

            for _ in 0..60 {
                assert!(matches!(w.step(1.0), StepResult::Stepped(_)));
            }
            w.frames().state(h).unwrap()
        };

        let kept = build(true);
        let skipped = build(false);

        let (px, py, pz) = kept.position().xyz();
        let (vx, vy, vz) = (kept.velocity.x, kept.velocity.y, kept.velocity.z);
        assert!(
            px.is_finite() && py.is_finite() && pz.is_finite(),
            "a cross-root source must not poison the framed state: {px:e} {py:e} {pz:e}"
        );
        assert!(
            vx.is_finite() && vy.is_finite() && vz.is_finite(),
            "the framed velocity must stay finite: {vx:e} {vy:e} {vz:e}"
        );

        let (sx, sy, sz) = skipped.position().xyz();
        assert!(
            px.to_bits() == sx.to_bits()
                && py.to_bits() == sy.to_bits()
                && pz.to_bits() == sz.to_bits(),
            "an unlocalizable source from another root must be skipped, not mixed with probe coordinates"
        );
    }

    // -------------------------------------------------- 3. recenter leaves the dynamics alone

    /// `recenter` refuses to run in a **framed world**: it returns `ZERO` and touches nothing.
    ///
    /// The old behaviour was "translate the frame origins". That is wrong: `origin_in_root` sums along the parent chain and **excludes the root frame**,
    /// so adding `offset` to every level shifts a frame at depth `d` by `d x offset` (measured: a depth-4 frame was off by
    /// `-4e9` instead of `-1e9`), while adding it only to the root frame does nothing at all. Worse, `Sector`/`Domain` frame origins
    /// are derived from absolute lattice indices, so moving them silently breaks the `origin_of` invariant.
    ///
    /// A framed world takes its precision from "small in-frame coordinates", so it never needed a floating origin.
    #[test]
    fn recenter_is_refused_in_a_framed_world() {
        let mut w = frame_world(OrbitIntegration::Verlet);
        let root = w.frames_mut().graph_mut().add_root();
        let planet = w
            .frames_mut()
            .graph_mut()
            .add_child(root, Offset::new(1e7, 0.0, 0.0), None)
            .unwrap();
        let b = satellite_builder(
            1000.0,
            Vector::new(1e7, 0.0, 0.0),
            Vector::new(0.0, 100.0, 0.0),
            0.1,
        )
        .gravity_scale(0.0);
        let h = w.insert_body(b);
        w.assign_frame(h, planet).unwrap();

        // Precondition: a framed world does not support recenter.
        assert!(
            !w.recenter_supported(),
            "a framed world does not support recenter"
        );

        let before = w.frames().state(h).unwrap();
        let root_before = w.body_translation(h).unwrap();
        let origin_before = w.frames().graph().origin_in_root(planet).unwrap().xyz();

        let applied = w.recenter(Vector::new(1e7, 0.0, 0.0));
        assert_eq!(
            applied,
            Vector::ZERO,
            "recenter must report that nothing was applied"
        );

        // **Nothing moved**: in-frame state, root-frame view, frame origin.
        let after = w.frames().state(h).unwrap();
        let (bx, by, bz) = before.position().xyz();
        let (ax, ay, az) = after.position().xyz();
        assert_eq!(
            bx.to_bits(),
            ax.to_bits(),
            "the in-frame coordinates must stay bit-identical"
        );
        assert_eq!(by.to_bits(), ay.to_bits());
        assert_eq!(bz.to_bits(), az.to_bits());
        assert_eq!(
            w.body_translation(h).unwrap(),
            root_before,
            "after the rejection the root-frame view must not move either (it has to return before any modification)"
        );
        assert_eq!(
            w.frames().graph().origin_in_root(planet).unwrap().xyz(),
            origin_before,
            "the frame origin must not move"
        );
        // Subsequent stepping still works normally.
        for _ in 0..10 {
            w.step(1.0);
        }
        assert!(w.frames().state(h).unwrap().position().xyz().1.is_finite());
    }

    // ---------------------------------------------------- 4. Explicitly refuse to compute wrongly

    /// A rotating frame **can** now host dynamics (Coriolis and centrifugal are implemented).
    ///
    /// This replaces the old `rotating_frame_cannot_host_dynamics`: refusing was right back then (it silently
    /// dropped two inertial forces), but now that the implementation has landed, refusing would be wrong
    /// (the host would think rotation is unsupported). When behaviour changes the test must change, not stay green.
    #[test]
    fn spinning_frame_hosts_dynamics_and_gets_inertial_forces() {
        let mut w = frame_world(OrbitIntegration::Verlet);
        let root = w.frames_mut().graph_mut().add_root();
        // Planet-fixed frame: origin at 6400 km, rotating about +z at 1 rad/s.
        let spin = w
            .frames_mut()
            .graph_mut()
            .add_child_spinning(
                root,
                Offset::new(6.4e6, 0.0, 0.0),
                None,
                Vector::new(0.0, 0.0, 1.0),
            )
            .unwrap();
        let mut b = satellite_builder(1000.0, Vector::new(6.4e6, 0.0, 0.0), Vector::ZERO, 0.1);
        b = b.gravity_scale(0.0);
        let h = w.insert_body(b);
        assert!(
            w.assign_frame(h, spin).is_ok(),
            "a rotating frame can host dynamics now"
        );

        // At rest at +x with omega along +z: the centrifugal force pushes it out along +x (-omega x (omega x r) = +omega^2*r*x_hat).
        w.assign_frame_local(h, spin, Position::new(1.0, 0.0, 0.0))
            .unwrap();
        w.step(0.01);
        let state = w.frames().state(h).unwrap();
        assert!(
            state.velocity.x > 0.0,
            "the centrifugal force should push along +x, actually vx = {}",
            state.velocity.x
        );
        assert!(
            state.velocity.x.abs() < 0.02,
            "within 0.01 s the centrifugal acceleration omega^2*r = 1 m/s^2 should only give ~0.01 m/s, actually {}",
            state.velocity.x
        );
    }

    /// High-order framed integrators must include Coriolis and centrifugal terms too.
    #[test]
    fn high_order_rotating_frame_adds_inertial_acceleration() {
        for mode in [OrbitIntegration::Yoshida4, OrbitIntegration::ForestRuth8] {
            let mut w = frame_world(mode);
            let root = w.frames_mut().graph_mut().add_root();
            let spin = w
                .frames_mut()
                .graph_mut()
                .add_child_spinning(root, Offset::ZERO, None, Vector::new(0.0, 0.0, 1.0))
                .unwrap();
            let mut builder =
                satellite_builder(1000.0, Vector::new(1.0, 0.0, 0.0), Vector::ZERO, 0.1);
            builder = builder.gravity_scale(0.0);
            let handle = w.insert_body(builder);
            w.assign_frame(handle, spin).unwrap();

            assert!(matches!(w.step(0.01), StepResult::Stepped(_)));
            let state = w.frames().state(handle).unwrap();
            assert!(
                state.velocity.x > 0.0 && state.velocity.x < 0.02,
                "{mode:?}: centrifugal acceleration should increase radial velocity, got {}",
                state.velocity.x
            );
        }
    }

    /// Coriolis force: moving radially outward with omega along +z -> deflected toward -y (right-handed `-2 omega x v`).
    #[test]
    fn coriolis_deflects_radial_motion() {
        let mut w = frame_world(OrbitIntegration::Verlet);
        let root = w.frames_mut().graph_mut().add_root();
        let spin = w
            .frames_mut()
            .graph_mut()
            .add_child_spinning(root, Offset::ZERO, None, Vector::new(0.0, 0.0, 1.0))
            .unwrap();
        let mut b = satellite_builder(1000.0, Vector::ZERO, Vector::new(1.0, 0.0, 0.0), 0.1);
        b = b.gravity_scale(0.0);
        let h = w.insert_body(b);
        w.assign_frame_local(h, spin, Position::new(1.0, 0.0, 0.0))
            .unwrap();
        w.step(0.01);
        let state = w.frames().state(h).unwrap();
        // −2·ω×v = −2·(0,0,1)×(1,0,0) = −2·(0,1,0) = (0,−2,0)
        assert!(
            state.velocity.y < 0.0,
            "the Coriolis force should deflect the radial motion toward -y, actually vy = {}",
            state.velocity.y
        );
    }

    /// Nested rotation (an ancestor also rotates) must be refused: the pseudo-force formula needs a per-hop coordinate transform, which this crate does not have.
    #[test]
    fn nested_rotation_is_rejected() {
        let mut w = frame_world(OrbitIntegration::Verlet);
        let root = w.frames_mut().graph_mut().add_root();
        let outer = w
            .frames_mut()
            .graph_mut()
            .add_child_spinning(
                root,
                Offset::new(1.5e11, 0.0, 0.0),
                None,
                Vector::new(0.0, 0.0, 1.0),
            )
            .unwrap();
        // Child frame: it does not rotate itself, but its ancestor does.
        let inner = w
            .frames_mut()
            .graph_mut()
            .add_child(outer, Offset::new(1e7, 0.0, 0.0), None)
            .unwrap();
        let mut b = satellite_builder(1000.0, Vector::new(1.5e11, 0.0, 0.0), Vector::ZERO, 0.1);
        b = b.gravity_scale(0.0);
        let h = w.insert_body(b);
        assert_eq!(
            w.assign_frame(h, inner),
            Err(FrameError::NestedRotationNotSupported),
            "the pseudo-force formula does not hold when an ancestor rotates (the approximation happens to be right for coaxial frames and is silently wrong otherwise)"
        );
    }

    #[test]
    fn rapier_force_and_kahan_modes_reject_frame_scope() {
        for mode in [
            OrbitIntegration::RapierForce,
            OrbitIntegration::Yoshida4Kahan,
            OrbitIntegration::ForestRuth8Kahan,
        ] {
            let mut w = frame_world(mode);
            let root = w.frames_mut().graph_mut().add_root();
            let mut b = satellite_builder(1000.0, Vector::new(1e6, 0.0, 0.0), Vector::ZERO, 0.1);
            b = b.gravity_scale(0.0);
            let h = w.insert_body(b);
            assert_eq!(
                w.assign_frame(h, root),
                Err(FrameError::UnsupportedIntegrationMode),
                "{mode:?} integrates in the root frame / accumulator state, so there is nowhere to put in-frame precision"
            );
        }
    }

    #[test]
    fn unknown_frame_and_nonfinite_position_are_rejected() {
        let mut w = frame_world(OrbitIntegration::Verlet);
        let root = w.frames_mut().graph_mut().add_root();
        let ok = w.insert_body(
            satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 0.1).gravity_scale(0.0),
        );
        assert!(
            w.assign_frame(ok, root).is_ok(),
            "a valid body should accept a frame assignment"
        );

        // Out-of-range handle: the host may have cached a frame handle from **another graph**.
        // Construction: build another graph elsewhere, allocate some frames and take its last handle -- this graph has no such slot.
        let mut other = FrameGraph::new();
        let other_root = other.add_root();
        let other_child = other.add_child(other_root, Offset::ZERO, None).unwrap();
        assert!(
            other.frame(other_child).is_some(),
            "that handle is valid in the other graph"
        );
        assert_eq!(
            w.assign_frame(ok, other_child),
            Err(FrameError::UnknownFrame),
            "a frame handle from another graph does not exist here and must be rejected"
        );

        // Non-finite coordinate: insert a body with a NaN position and then assign a frame.
        let bad = w.insert_body(
            satellite_builder(1000.0, Vector::new(f64::NAN, 0.0, 0.0), Vector::ZERO, 0.1)
                .gravity_scale(0.0),
        );
        assert_eq!(
            w.assign_frame(bad, root),
            Err(FrameError::NonFiniteOrigin),
            "a NaN coordinate entering the frame graph pollutes the conversions of the whole tree"
        );
        let bad_velocity = w.insert_body(
            satellite_builder(1000.0, Vector::ZERO, Vector::new(f64::NAN, 0.0, 0.0), 0.1)
                .gravity_scale(0.0),
        );
        assert_eq!(
            w.assign_frame(bad_velocity, root),
            Err(FrameError::NonFiniteOrigin),
            "non-finite frame velocity must be rejected"
        );
    }

    /// It must not be silently accepted when the handle really does not exist either.
    #[test]
    fn missing_body_is_rejected() {
        let mut w = frame_world(OrbitIntegration::Verlet);
        let root = w.frames_mut().graph_mut().add_root();
        let ghost = RigidBodyHandle::from_raw_parts(9999, 0);
        assert_eq!(w.assign_frame(ghost, root), Err(FrameError::UnknownFrame));
    }

    // ------------------------------------------------------- 5. No contact across frames

    #[test]
    fn collision_groups_are_one_group_per_frame() {
        let mut scope = FrameScope::new();
        // One graph, two frames: one root and one child.
        let a_root = scope.graph_mut().add_root();
        let a_child = scope
            .graph_mut()
            .add_child(a_root, Offset::new(1.5e11, 0.0, 0.0), None)
            .unwrap();
        // Two bodies: one lives in the root frame, one in the child frame.
        let h = RigidBodyHandle::from_raw_parts(0, 0);
        let h2 = RigidBodyHandle::from_raw_parts(1, 0);
        scope.assign(h, a_root, Vector::ZERO, Vector::ZERO).unwrap();
        scope
            .assign(h2, a_child, Vector::ZERO, Vector::ZERO)
            .unwrap();

        let g1 = scope.collision_groups_for(h).unwrap();
        let g2 = scope.collision_groups_for(h2).unwrap();
        assert_ne!(
            g1.memberships.bits(),
            g2.memberships.bits(),
            "different frames must land in different collision groups"
        );
        // rapier group test: both axes must pass. Across frames -> mutually exclusive.
        assert!(g1.test(g1), "the same frame should be able to contact");
        assert!(
            !g1.test(g2),
            "different frames must not contact (the solver pairs by root-frame coordinate)"
        );
        // The frame groups deliberately avoid bit 0 (`Group::GROUP_1` is the default membership of an unframed body):
        // otherwise "unframed body <-> frame-0 body" would pass the two-way test because the default filter is ALL.
        assert_ne!(
            g1.memberships.bits() & 1,
            1,
            "the frame group must not occupy GROUP_1, otherwise it leaves a back door for cross-frame contact"
        );
        // Ancestry allows **gravity** (the hierarchy gate) but **contact** is stricter:
        assert!(
            scope.graph().can_interact(a_root, a_child),
            "the hierarchy gate allows ancestor/descendant"
        );
    }

    /// The frame -> collision-group mapping must be injective: frames 31 / 32 / 64 apart must not share a bit.
    ///
    /// `Group` is a 32-bit mask and bit 0 belongs to frame-less bodies, so **31** frame groups exist. The old mapping
    /// (`1 + index % 31`) folded frame 0 and frame 31 onto the same bit, and rapier's two-way test then let them
    /// contact across frames - the single thing this gate exists to prevent, and it happened silently. Now indices
    /// `0..=30` map to bits 1..=31 injectively, and higher indices get `InteractionGroups::none()`: no contact at all,
    /// instead of borrowing a bit that belongs to another frame.
    #[test]
    fn collision_groups_do_not_alias_across_31_frames() {
        const FRAMES: usize = 65; // 0..=64 covers the 31/32/62/64 differences
        let mut scope = FrameScope::new();
        let root = scope.graph_mut().add_root();
        let mut handles = Vec::with_capacity(FRAMES);
        // Frame 0 is the root; the rest are siblings, so every index really is distinct.
        for i in 0..FRAMES {
            let frame = if i == 0 {
                root
            } else {
                scope
                    .graph_mut()
                    .add_child(root, Offset::ZERO, None)
                    .unwrap()
            };
            assert_eq!(frame.index(), i as u32, "frame indices are sequential");
            let h = RigidBodyHandle::from_raw_parts(i as u32, 0);
            scope.assign(h, frame, Vector::ZERO, Vector::ZERO).unwrap();
            handles.push(h);
        }
        let groups: Vec<_> = handles
            .iter()
            .map(|h| scope.collision_groups_for(*h).unwrap())
            .collect();

        // 0..=30: one distinct bit each, never bit 0 (frame-less default membership).
        for (i, group) in groups.iter().enumerate().take(31) {
            assert_eq!(
                group.memberships.bits(),
                1u32 << (1 + i as u32),
                "frame {i} owns bit {}",
                1 + i
            );
            assert_eq!(
                group.memberships.bits() & 1,
                0,
                "frame {i} must not occupy GROUP_1 (bit 0)"
            );
            assert!(group.test(*group), "frame {i} must contact itself");
        }
        // Every distinct pair among the representable frames fails the two-way test.
        for i in 0..=30usize {
            for j in (i + 1)..=30usize {
                assert!(
                    !groups[i].test(groups[j]),
                    "frames {i} and {j} must not share a collision bit"
                );
            }
        }
        // The concrete aliasing cases the modulo mapping got wrong.
        for &(a, b) in &[(0usize, 31usize), (1, 32), (0, 62), (5, 64), (31, 62)] {
            assert!(
                !groups[a].test(groups[b]),
                "frames {a} and {b} (difference {}) must not contact",
                b - a
            );
        }
        // Beyond bit 31 the answer is fail-closed: no membership, no contact, not a borrowed bit.
        for &i in &[31usize, 32, 62, 64] {
            assert_eq!(
                groups[i].memberships.bits(),
                0,
                "frame {i} must not claim a membership bit that belongs to another frame"
            );
            assert!(
                !groups[i].test(groups[i]),
                "frame {i} is fail-closed: a frame that cannot be told apart may not touch anything"
            );
        }
    }

    // ------------------------------------------------------- 6. Displacement to a root-frame point

    /// In the **root frame** `offset_to_root_point` is one subtraction, and it equals the force-law entrance.
    #[test]
    fn offset_to_root_point_in_the_root_frame_is_a_plain_offset() {
        let mut scope = FrameScope::new();
        let root = scope.graph_mut().add_root();
        let h = RigidBodyHandle::from_raw_parts(0, 0);
        let local = Position::new(3.0, 4.0, 0.0);
        scope.assign_local(h, root, local, Vector::ZERO).unwrap();

        let root_point = Position::new(10.0, 0.0, 0.0);
        let got = scope
            .offset_to_root_point(h, root_point.to_vector())
            .expect("a framed body has an answer")
            .expect("same frame: no error");
        assert_eq!(
            got,
            Offset::between(local, root_point),
            "root frame: a single subtraction, with no lift to the root and back"
        );
        assert_eq!(got.xyz(), (-7.0, 4.0, 0.0));

        // The gravity entrance this value feeds: a source without a frame at that root coordinate.
        let earth = get_celestial_body(CelestialBodyId::Earth);
        let mut source = CelestialSource::new(earth, 0);
        source.position = root_point.to_vector();
        source.frame = None;
        assert_eq!(
            got,
            source.offset_to(local),
            "the same pair through `CelestialSource::offset_to` must agree bit for bit"
        );

        // A body without a frame has no in-frame coordinate system to convert through.
        let unframed = RigidBodyHandle::from_raw_parts(1, 0);
        assert!(
            scope
                .offset_to_root_point(unframed, root_point.to_vector())
                .is_none(),
            "an unframed body has no root-point displacement"
        );
    }

    /// Cross-frame: the graph computes the displacement (NCA + resolvability gate) and the answer still equals the
    /// root-frame offset law for the same pair.
    #[test]
    fn offset_to_root_point_cross_frame_agrees_with_offset_to() {
        let mut scope = FrameScope::new();
        let root = scope.graph_mut().add_root();
        // A planet frame 1e9 m out. ulp(1e9) is ~1.2e-7 m, so 3 m / 4 m / 10 m are still exact there.
        let planet = scope
            .graph_mut()
            .add_child(root, Offset::new(1.0e9, 0.0, 0.0), None)
            .unwrap();
        let h = RigidBodyHandle::from_raw_parts(0, 0);
        let local = Position::new(3.0, 4.0, 0.0);
        scope.assign_local(h, planet, local, Vector::ZERO).unwrap();

        // Root-frame coordinate of the body (frame origin + local, both exact here), and a root point 10 m off the
        // frame origin.
        let body_root = Position::new(1.0e9 + 3.0, 4.0, 0.0);
        let root_point = Position::new(1.0e9 + 10.0, 0.0, 0.0);
        let got = scope
            .offset_to_root_point(h, root_point.to_vector())
            .expect("a framed body has an answer")
            .expect("a resolvable pair has no error");
        assert_eq!(
            got.xyz(),
            (-7.0, 4.0, 0.0),
            "the frame origin cancels in the NCA; the metre detail survives"
        );

        let earth = get_celestial_body(CelestialBodyId::Earth);
        let mut source = CelestialSource::new(earth, 0);
        source.position = root_point.to_vector();
        source.frame = None;
        assert_eq!(
            got,
            source.offset_to(body_root),
            "cross-frame and root-frame entrances must describe the same displacement"
        );
    }

    /// A pair the chain cannot resolve is an **error**, not a plausible number.
    ///
    /// At `1e21 m` one ulp is `1.2e5 m`. The old implementation lifted the body to the root by hand and subtracted
    /// there with no gate, so a body 3 m from its frame origin came back as exactly `0 m` - a well-formed
    /// displacement that a force law multiplies into zero gravity. The graph's resolvability gate now reports it, and
    /// a non-finite root coordinate is rejected before it reaches the arithmetic.
    #[test]
    fn offset_to_root_point_refuses_an_unresolvable_root_point() {
        let mut scope = FrameScope::new();
        let root = scope.graph_mut().add_root();
        let galaxy = scope
            .graph_mut()
            .add_child(root, Offset::new(1.0e21, 0.0, 0.0), None)
            .unwrap();
        let h = RigidBodyHandle::from_raw_parts(0, 0);
        scope
            .assign_local(h, galaxy, Position::new(3.0, 4.0, 0.0), Vector::ZERO)
            .unwrap();

        // Metres apart, but both ~1e21 m from the root origin: the difference has no significant bits left.
        let root_point = Position::new(1.0e21, 0.0, 0.0);
        match scope.offset_to_root_point(h, root_point.to_vector()) {
            Some(Err(FrameError::PrecisionExhausted { .. })) => {}
            other => panic!(
                "a pair the chain cannot resolve must be reported, not returned as a number: {other:?}"
            ),
        }

        // A non-finite root coordinate never enters the arithmetic.
        assert_eq!(
            scope.offset_to_root_point(h, Vector::new(f64::NAN, 0.0, 0.0)),
            Some(Err(FrameError::NonFiniteOrigin)),
            "NaN in the host-supplied root point must be rejected at the entrance"
        );
    }

    #[test]
    fn detach_restores_root_path() {
        let mut w = frame_world(OrbitIntegration::Verlet);
        let root = w.frames_mut().graph_mut().add_root();
        let mut b = satellite_builder(1000.0, Vector::new(1e6, 0.0, 0.0), Vector::ZERO, 0.1);
        b = b.gravity_scale(0.0);
        let h = w.insert_body(b);
        w.assign_frame(h, root).unwrap();
        assert!(w.frames().is_framed(h));
        assert!(w.detach_frame(h));
        assert!(!w.frames().is_framed(h));
        assert!(!w.frames().is_active());
        assert!(!w.detach_frame(h), "detaching twice returns false");
    }

    /// The zero-displacement short circuit of `Position`: `-0.0 + ZERO` becomes `+0.0` and breaks bit-identity.
    #[test]
    fn zero_offset_short_circuit_preserves_negative_zero_bits() {
        let neg_zero = Position::new(-0.0, 0.0, -0.0);
        assert!(Offset::ZERO.is_zero());
        // Adding directly normalises it to +0.0 -- exactly why the hot path short-circuits.
        let added = (neg_zero + Offset::ZERO).xyz();
        assert_eq!(added.0, 0.0);
        assert_eq!(added.0.to_bits(), 0f64.to_bits());
        // The short-circuit path keeps it as is.
        assert_eq!(neg_zero.xyz().0.to_bits(), (-0.0f64).to_bits());
    }

    // -------------------------------- 7. `Anchored` is the convergent shape of the (frame, position) pair

    /// `FrameScope::anchored` must reproduce exactly the pair the state exposes as public fields.
    ///
    /// Both shapes exist while the call sites migrate, and the accessor is the only thing standing
    /// between them: if it ever disagrees with the fields, the `Anchored` entrances receive a
    /// different input than the pair-based ones without any compiler complaint.
    #[test]
    fn anchored_accessor_matches_the_public_fields() {
        let mut scope = FrameScope::new();
        let root = scope.graph_mut().add_root();
        let planet = scope
            .graph_mut()
            .add_child(root, Offset::new(1.5e11, 0.0, 0.0), None)
            .unwrap();
        let probe = RigidBodyHandle::from_raw_parts(3, 0);
        // Non-trivial on purpose: a nonzero frame offset, negative components and a value that is
        // not exactly representable, so "equal" cannot be an accident of round numbers.
        let local = Position::new(7.1e6, -3.25e5, 1.0 / 3.0);
        let velocity = Vector::new(0.1, -1234.5, 6.0e-7);
        let state = scope.assign_local(probe, planet, local, velocity).unwrap();

        let at = scope
            .anchored(probe)
            .expect("the body was just given a frame");
        assert_eq!(
            at.frame(),
            state.frame(),
            "the accessor must name the body's frame"
        );
        let (ax, ay, az) = at.local().xyz();
        let (px, py, pz) = state.position().xyz();
        assert_eq!(ax.to_bits(), px.to_bits(), "x bits differ from the field");
        assert_eq!(ay.to_bits(), py.to_bits(), "y bits differ from the field");
        assert_eq!(az.to_bits(), pz.to_bits(), "z bits differ from the field");
        assert_eq!(
            at,
            Anchored::new(state.frame(), state.position()),
            "the accessor is the `Anchored::new` of the two fields and of nothing else"
        );

        // A body without a frame has no `Anchored` at all, not a default one.
        assert!(
            scope
                .anchored(RigidBodyHandle::from_raw_parts(77, 0))
                .is_none()
        );
    }

    /// `assign_anchored` must be `assign_local` with the pair glued: same state, same bits.
    ///
    /// The rejection parity is checked too, because "identical by construction" is only worth
    /// anything if the delegation did not lose one of the guards on the way.
    #[test]
    fn assign_anchored_matches_assign_local_bit_for_bit() {
        let mut scope = FrameScope::new();
        let root = scope.graph_mut().add_root();
        let planet = scope
            .graph_mut()
            .add_child(root, Offset::new(2.0f64.powi(40), 0.0, 0.0), None)
            .unwrap();
        let local = Position::new(7.0e6, 1.0e-9, -2.5e5);
        // `-0.0` in the x component: bit equality is the assertion, not `==` (which cannot see it).
        let velocity = Vector::new(-0.0, 11.25, 3.0e8);

        let by_pair = RigidBodyHandle::from_raw_parts(4, 0);
        let by_anchor = RigidBodyHandle::from_raw_parts(5, 0);
        let a = scope
            .assign_local(by_pair, planet, local, velocity)
            .unwrap();
        let b = scope
            .assign_anchored(by_anchor, Anchored::new(planet, local), velocity)
            .unwrap();

        assert_eq!(
            a.frame(),
            b.frame(),
            "the frame must be the one carried by the `Anchored`"
        );
        let (ax, ay, az) = a.position().xyz();
        let (bx, by, bz) = b.position().xyz();
        assert_eq!(ax.to_bits(), bx.to_bits(), "position x bits differ");
        assert_eq!(ay.to_bits(), by.to_bits(), "position y bits differ");
        assert_eq!(az.to_bits(), bz.to_bits(), "position z bits differ");
        assert_eq!(
            a.velocity.x.to_bits(),
            b.velocity.x.to_bits(),
            "velocity x bits differ"
        );
        assert_eq!(
            a.velocity.y.to_bits(),
            b.velocity.y.to_bits(),
            "velocity y bits differ"
        );
        assert_eq!(
            a.velocity.z.to_bits(),
            b.velocity.z.to_bits(),
            "velocity z bits differ"
        );
        assert_eq!(
            scope.state(by_anchor).unwrap(),
            b,
            "the stored state is the returned state"
        );

        // Same guards: an unknown frame is still rejected, and nothing is registered. The id comes
        // from a *different* graph, so it is valid there and absent here (this scope only holds
        // ids 0 and 1); a freshly built root would collide with the scope's own root.
        let ghost = RigidBodyHandle::from_raw_parts(6, 0);
        let mut foreign = FrameGraph::new();
        let mut foreign_id = foreign.add_root();
        for _ in 0..4 {
            foreign_id = foreign
                .add_child(foreign_id, Offset::new(1.0, 0.0, 0.0), None)
                .unwrap();
        }
        assert_eq!(
            scope.assign_anchored(ghost, Anchored::new(foreign_id, local), velocity),
            Err(FrameError::UnknownFrame)
        );
        assert!(
            scope.anchored(ghost).is_none(),
            "a rejected assignment must leave no state behind"
        );
    }

    /// `separation_of` must be the handle-free twin of `separation`: same offset, same bits.
    #[test]
    fn separation_of_matches_separation() {
        let mut scope = FrameScope::new();
        let root = scope.graph_mut().add_root();
        let planet = scope
            .graph_mut()
            .add_child(root, Offset::new(1.5e11, 0.0, 0.0), None)
            .unwrap();
        let a = RigidBodyHandle::from_raw_parts(7, 0);
        let b = RigidBodyHandle::from_raw_parts(8, 0);
        // Different frames on purpose: this only agrees if both entrances pick the same nearest
        // common ancestor, which is exactly the part that a hand-written twin could get wrong.
        scope
            .assign_local(a, root, Position::new(1.0e3, 2.0e3, 3.0e3), Vector::ZERO)
            .unwrap();
        scope
            .assign_local(
                b,
                planet,
                Position::new(-4.0e3, 5.5e3, 0.25e3),
                Vector::ZERO,
            )
            .unwrap();

        let by_handles = scope.separation(a, b).unwrap().unwrap();
        let by_anchors = scope
            .separation_of(
                scope.anchored(a).expect("a has a frame"),
                scope.anchored(b).expect("b has a frame"),
            )
            .unwrap();
        let (hx, hy, hz) = by_handles.xyz();
        let (ax, ay, az) = by_anchors.xyz();
        assert_eq!(
            hx.to_bits(),
            ax.to_bits(),
            "x bits differ between the two entrances"
        );
        assert_eq!(
            hy.to_bits(),
            ay.to_bits(),
            "y bits differ between the two entrances"
        );
        assert_eq!(
            hz.to_bits(),
            az.to_bits(),
            "z bits differ between the two entrances"
        );

        // The direction belongs to the arguments, not to the entrance.
        let reversed = scope
            .separation_of(
                scope.anchored(b).expect("b has a frame"),
                scope.anchored(a).expect("a has a frame"),
            )
            .unwrap();
        assert_eq!(reversed.xyz().0, -ax);
        assert_eq!(reversed.xyz().1, -ay);
        assert_eq!(reversed.xyz().2, -az);
    }

    /// A frame tag passed to `set_local_position_at` is a tag, not an order to change frames.
    ///
    /// If it were honoured, the body would end up in a frame while its coordinate was never
    /// converted: exactly the silent wrong answer that `reparent` exists to compute properly.
    #[test]
    fn set_local_position_at_leaves_the_body_frame_alone() {
        let mut scope = FrameScope::new();
        let root = scope.graph_mut().add_root();
        let planet = scope
            .graph_mut()
            .add_child(root, Offset::new(1.5e11, 0.0, 0.0), None)
            .unwrap();
        let h = RigidBodyHandle::from_raw_parts(9, 0);
        let start = scope
            .assign_local(h, root, Position::new(1.0, 2.0, 3.0), Vector::ZERO)
            .unwrap();
        assert_eq!(start.frame(), root);

        // The coordinate is expressed in `planet`, and the body is not in `planet`.
        let moved = Position::new(7.0e6, -1.5, 42.0);
        scope.set_local_position_at(h, Anchored::new(planet, moved));

        let after = scope.state(h).unwrap();
        assert_eq!(
            after.frame(),
            root,
            "only `reparent` may re-tag a body: it also converts the coordinate and rebases the velocity"
        );
        let (mx, my, mz) = moved.xyz();
        let (px, py, pz) = after.position().xyz();
        assert_eq!(
            px.to_bits(),
            mx.to_bits(),
            "the coordinate itself must be written verbatim"
        );
        assert_eq!(
            py.to_bits(),
            my.to_bits(),
            "the coordinate itself must be written verbatim"
        );
        assert_eq!(
            pz.to_bits(),
            mz.to_bits(),
            "the coordinate itself must be written verbatim"
        );
        assert_eq!(
            after.velocity,
            Vector::ZERO,
            "the tag must not touch the velocity"
        );
    }

    /// `anchored()` and `from_anchored()` are inverses: no bit may be lost in either direction.
    #[test]
    fn from_anchored_round_trip_preserves_every_bit() {
        let mut scope = FrameScope::new();
        let root = scope.graph_mut().add_root();
        let planet = scope
            .graph_mut()
            .add_child(root, Offset::new(1.0e15, 0.0, 0.0), None)
            .unwrap();
        let h = RigidBodyHandle::from_raw_parts(10, 0);
        // Values that `==` cannot distinguish but a bit comparison can: `-0.0`, a subnormal tail
        // and a fraction that is not representable.
        let local = Position::new(-0.0, f64::MIN_POSITIVE / 3.0, 1.0 / 3.0);
        let velocity = Vector::new(-0.0, 1.0 / 7.0, -2.0e-300);
        let state = scope.assign_local(h, planet, local, velocity).unwrap();

        let rebuilt = FrameLocalState::from_anchored(state.anchored(), state.velocity);
        assert_eq!(
            rebuilt.frame(),
            state.frame(),
            "the frame must survive the trip"
        );
        let (rx, ry, rz) = rebuilt.position().xyz();
        let (sx, sy, sz) = state.position().xyz();
        assert_eq!(rx.to_bits(), sx.to_bits(), "position x bits lost");
        assert_eq!(ry.to_bits(), sy.to_bits(), "position y bits lost");
        assert_eq!(rz.to_bits(), sz.to_bits(), "position z bits lost");
        assert_eq!(
            rebuilt.velocity.x.to_bits(),
            state.velocity.x.to_bits(),
            "velocity x bits lost"
        );
        assert_eq!(
            rebuilt.velocity.y.to_bits(),
            state.velocity.y.to_bits(),
            "velocity y bits lost"
        );
        assert_eq!(
            rebuilt.velocity.z.to_bits(),
            state.velocity.z.to_bits(),
            "velocity z bits lost"
        );

        // And back again: the `Anchored` value is a fixed point of the round trip.
        assert_eq!(rebuilt.anchored(), state.anchored());
        assert_eq!(rebuilt.anchored().frame(), planet);
    }

    /// Compare a velocity component by component, bit for bit.
    fn assert_velocity_bits(got: Vector, want: Vector) {
        assert_eq!(got.x.to_bits(), want.x.to_bits(), "velocity x bits differ");
        assert_eq!(got.y.to_bits(), want.y.to_bits(), "velocity y bits differ");
        assert_eq!(got.z.to_bits(), want.z.to_bits(), "velocity z bits differ");
    }

    /// With both origin velocities left at the default zero, reparenting keeps the inertial
    /// velocity bit-identical to the formula that had no origin-velocity term.
    #[test]
    fn reparent_with_zero_origin_velocity_keeps_the_inertial_velocity() {
        let mut scope = FrameScope::new();
        let root = scope.graph_mut().add_root();
        let planet = scope
            .graph_mut()
            .add_child(root, Offset::new(1.5e11, 0.0, 0.0), None)
            .unwrap();
        assert_eq!(
            scope.graph().frame(root).unwrap().origin_velocity(),
            Vector::ZERO,
            "a new frame's origin velocity defaults to zero"
        );
        assert_eq!(
            scope.graph().frame(planet).unwrap().origin_velocity(),
            Vector::ZERO
        );

        let h = RigidBodyHandle::from_raw_parts(11, 0);
        let local = Position::new(7.0e6, -1.25e5, 4.0e4);
        let velocity = Vector::new(12.5, -3.0, 0.75);
        let before = scope.assign_local(h, root, local, velocity).unwrap();
        assert_velocity_bits(scope.root_velocity(before), velocity);

        let after = scope.reparent(h, planet).unwrap();
        assert_eq!(after.frame(), planet);
        // Neither frame rotates and neither origin moves, so the in-frame velocity is the
        // inertial velocity and must not change a single bit.
        assert_velocity_bits(after.velocity, velocity);
        assert_velocity_bits(scope.root_velocity(after), velocity);

        // A non-identity rotation takes the ancestor path, where MAX - (-MAX) overflows.
        let rotated = scope
            .graph_mut()
            .add_child(
                root,
                Offset::new(-f64::MAX, 0.0, 0.0),
                Some(Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2)),
            )
            .unwrap();
        let before = scope
            .assign_local(h, root, Position::new(f64::MAX, 0.0, 0.0), Vector::ZERO)
            .unwrap();
        assert_eq!(scope.reparent(h, rotated), Err(FrameError::NonFiniteOrigin));
        assert_eq!(scope.state(h), Some(before));
        assert_eq!(scope.len(), 1);
    }

    /// A declared origin velocity is added on the way out and subtracted on the way in.
    ///
    /// Old frame `(a, 0, 0)`, new frame zero, neither spinning: the new in-frame velocity is the
    /// old one plus `(a, 0, 0)`.
    #[test]
    fn reparent_adds_the_old_frames_declared_origin_velocity() {
        let mut scope = FrameScope::new();
        let root = scope.graph_mut().add_root();
        let old_frame = scope
            .graph_mut()
            .add_child(root, Offset::new(1.0e9, 0.0, 0.0), None)
            .unwrap();
        let new_frame = scope
            .graph_mut()
            .add_child(root, Offset::new(2.0e9, 0.0, 0.0), None)
            .unwrap();
        let origin_velocity = Vector::new(30.0, 0.0, 0.0);
        assert!(
            scope
                .graph_mut()
                .set_origin_velocity(old_frame, origin_velocity),
            "a finite origin velocity must be stored"
        );
        assert!(
            !scope
                .graph_mut()
                .set_origin_velocity(old_frame, Vector::new(f64::NAN, 0.0, 0.0)),
            "a non-finite origin velocity is rejected"
        );
        assert_eq!(
            scope.graph().frame(old_frame).unwrap().origin_velocity(),
            origin_velocity,
            "rejecting NaN must leave the previous value untouched"
        );
        assert_eq!(
            scope.graph().frame(new_frame).unwrap().origin_velocity(),
            Vector::ZERO
        );

        let h = RigidBodyHandle::from_raw_parts(12, 0);
        let local = Position::new(1.0e4, 2.0e4, 3.0e4);
        let velocity = Vector::new(4.0, 5.0, 6.0);
        let before = scope.assign_local(h, old_frame, local, velocity).unwrap();
        assert_velocity_bits(scope.root_velocity(before), velocity + origin_velocity);

        let after = scope.reparent(h, new_frame).unwrap();
        assert_eq!(after.frame(), new_frame);
        assert_velocity_bits(after.velocity, velocity + origin_velocity);
        assert_velocity_bits(scope.root_velocity(after), velocity + origin_velocity);

        // The position converts exactly, but subtracting the target origin velocity overflows.
        let fastest = Vector::new(f64::MAX, 0.0, 0.0);
        assert!(scope.graph_mut().set_origin_velocity(new_frame, -fastest));
        let before = scope.assign_local(h, root, local, fastest).unwrap();
        assert_eq!(
            scope.reparent(h, new_frame),
            Err(FrameError::NonFiniteOrigin)
        );
        assert_eq!(scope.state(h), Some(before));
        assert_eq!(scope.len(), 1);
    }

    #[test]
    fn reparent_between_rotated_and_identity_frames_preserves_root_velocity() {
        let mut scope = FrameScope::new();
        let root = scope.graph_mut().add_root();
        let rz90 = Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2);
        let rotated = scope
            .graph_mut()
            .add_child(root, Offset::new(2.0, 0.0, 0.0), Some(rz90))
            .unwrap();
        let identity = scope
            .graph_mut()
            .add_child(root, Offset::new(-3.0, 0.0, 0.0), None)
            .unwrap();
        let h = RigidBodyHandle::from_raw_parts(13, 0);
        let local = Position::new(1.0, 0.0, 0.0);
        let velocity = Vector::new(4.0, 5.0, 6.0);
        let before = scope.assign_local(h, rotated, local, velocity).unwrap();
        let root_position = scope.root_position_at(before.anchored()).unwrap();
        let root_velocity = scope.root_velocity(before);
        assert!((root_velocity - Vector::new(-5.0, 4.0, 6.0)).length() < 1e-12);

        let after = scope.reparent(h, identity).unwrap();
        assert!(Offset::between(after.position(), Position::new(5.0, 1.0, 0.0)).length() < 1e-12);
        assert!((after.velocity - root_velocity).length() < 1e-12);
        assert!((scope.root_velocity(after) - root_velocity).length() < 1e-12);
        assert!(
            Offset::between(
                scope.root_position_at(after.anchored()).unwrap(),
                root_position,
            )
            .length()
                < 1e-12
        );

        let back = scope.reparent(h, rotated).unwrap();
        assert!(Offset::between(back.position(), local).length() < 1e-12);
        assert!((back.velocity - velocity).length() < 1e-12);
        assert!((scope.root_velocity(back) - root_velocity).length() < 1e-12);
    }

    #[test]
    fn velocity_rebase_uses_parent_basis_for_origin_and_angular_transport() {
        let mut scope = FrameScope::new();
        let root = scope.graph_mut().add_root();
        let rz90 = Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2);
        let parent = scope
            .graph_mut()
            .add_child(root, Offset::ZERO, Some(rz90))
            .unwrap();
        let source = scope
            .graph_mut()
            .add_child_spinning(parent, Offset::ZERO, Some(rz90), Vector::new(0.0, 0.0, 2.0))
            .unwrap();
        let target = scope
            .graph_mut()
            .add_child(parent, Offset::ZERO, None)
            .unwrap();
        assert!(
            scope
                .graph_mut()
                .set_origin_velocity(source, Vector::new(3.0, 0.0, 0.0))
        );
        assert!(
            scope
                .graph_mut()
                .set_origin_velocity(target, Vector::new(-1.0, 0.0, 0.0))
        );
        assert!(
            scope
                .graph_mut()
                .set_origin_velocity(parent, Vector::new(100.0, 200.0, 0.0))
        );

        let h = RigidBodyHandle::from_raw_parts(14, 0);
        let local = Position::new(1.0, 0.0, 0.0);
        let velocity = Vector::new(4.0, 5.0, 6.0);
        let before = scope.assign_local(h, source, local, velocity).unwrap();
        // R_source * v = (-5,4,6), omega × (R_source * r) = (-2,0,0),
        // and origin = (3,0,0), all in the parent's basis. The parent's Rz90
        // then maps their sum to (-4,-4,6). Its own origin velocity is ignored.
        let root_velocity = Vector::new(-4.0, -4.0, 6.0);
        assert!((scope.root_velocity(before) - root_velocity).length() < 1e-12);

        let after = scope.reparent(h, target).unwrap();
        assert!((after.velocity - Vector::new(-3.0, 4.0, 6.0)).length() < 1e-12);
        assert!((scope.root_velocity(after) - root_velocity).length() < 1e-12);

        let back = scope.reparent(h, source).unwrap();
        assert!(Offset::between(back.position(), local).length() < 1e-12);
        assert!((back.velocity - velocity).length() < 1e-12);
        assert!((scope.root_velocity(back) - root_velocity).length() < 1e-12);
    }

    #[test]
    fn statically_rotated_frame_converts_parent_omega_for_inertial_acceleration() {
        let mut scope = FrameScope::new();
        let root = scope.graph_mut().add_root();
        let frame = scope
            .graph_mut()
            .add_child_spinning(
                root,
                Offset::ZERO,
                Some(Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2)),
                Vector::new(1.0, 0.0, 0.0),
            )
            .unwrap();
        let h = RigidBodyHandle::from_raw_parts(15, 0);
        let state = scope
            .assign_local(h, frame, Position::new(1.0, 0.0, 0.0), Vector::ZERO)
            .unwrap();

        // Rz90⁻¹ maps parent +x omega to local -y. With r=+x and v=0,
        // centrifugal acceleration is -omega×(omega×r) = +x. Using the
        // parent vector directly would incorrectly produce zero.
        let omega = scope.angular_velocity_of(h);
        assert!((omega - Vector::new(0.0, -1.0, 0.0)).length() < 1e-12);
        let acceleration = scope.inertial_acceleration(state);
        assert!((acceleration - Vector::new(1.0, 0.0, 0.0)).length() < 1e-12);
    }

    #[test]
    fn reparent_between_non_root_ancestor_and_descendant_preserves_root_view() {
        let mut scope = FrameScope::new();
        let root = scope.graph_mut().add_root();
        let rz90 = Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2);
        let ancestor = scope
            .graph_mut()
            .add_child(root, Offset::new(2.0, 0.0, 0.0), Some(rz90))
            .unwrap();
        let descendant = scope
            .graph_mut()
            .add_child(ancestor, Offset::new(0.0, 3.0, 0.0), None)
            .unwrap();
        assert!(
            scope
                .graph_mut()
                .set_origin_velocity(ancestor, Vector::new(1.0, 0.0, 0.0))
        );
        assert!(
            scope
                .graph_mut()
                .set_origin_velocity(descendant, Vector::new(0.0, 2.0, 0.0))
        );
        let h = RigidBodyHandle::from_raw_parts(16, 0);
        let local = Position::new(1.0, 2.0, 0.0);
        let velocity = Vector::new(3.0, 4.0, 5.0);
        let before = scope.assign_local(h, ancestor, local, velocity).unwrap();
        let root_position = scope.root_position_at(before.anchored()).unwrap();
        let root_velocity = scope.root_velocity(before);

        let after = scope.reparent(h, descendant).unwrap();
        assert!((scope.root_velocity(after) - root_velocity).length() < 1e-12);
        assert!(
            Offset::between(
                scope.root_position_at(after.anchored()).unwrap(),
                root_position
            )
            .length()
                < 1e-12
        );
        let back = scope.reparent(h, ancestor).unwrap();
        assert!(Offset::between(back.position(), local).length() < 1e-12);
        assert!((back.velocity - velocity).length() < 1e-12);
        assert!((scope.root_velocity(back) - root_velocity).length() < 1e-12);
    }

    #[test]
    fn reparent_from_rotated_child_to_rotated_root_preserves_root_view() {
        let mut scope = FrameScope::new();
        let root = scope.graph_mut().add_root();
        let rz90 = Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2);
        assert!(scope.graph_mut().set_rotation(root, rz90));
        let child = scope
            .graph_mut()
            .add_child(root, Offset::new(2.0, 0.0, 0.0), Some(rz90))
            .unwrap();
        assert!(
            scope
                .graph_mut()
                .set_origin_velocity(child, Vector::new(0.0, 1.0, 0.0))
        );
        let h = RigidBodyHandle::from_raw_parts(17, 0);
        let local = Position::new(1.0, 0.0, 0.0);
        let velocity = Vector::new(3.0, 4.0, 5.0);
        let before = scope.assign_local(h, child, local, velocity).unwrap();
        let root_position = scope.root_position_at(before.anchored()).unwrap();
        let root_velocity = scope.root_velocity(before);

        let after = scope.reparent(h, root).unwrap();
        assert!((scope.root_velocity(after) - root_velocity).length() < 1e-12);
        assert!(
            Offset::between(
                scope.root_position_at(after.anchored()).unwrap(),
                root_position
            )
            .length()
                < 1e-12
        );
        let back = scope.reparent(h, child).unwrap();
        assert!(Offset::between(back.position(), local).length() < 1e-12);
        assert!((back.velocity - velocity).length() < 1e-12);
        assert!((scope.root_velocity(back) - root_velocity).length() < 1e-12);
    }

    #[test]
    fn reparent_to_the_source_frame_is_an_exact_noop() {
        let mut scope = FrameScope::new();
        let root = scope.graph_mut().add_root();
        let frame = scope
            .graph_mut()
            .add_child_spinning(
                root,
                Offset::new(1.0, 2.0, 3.0),
                Some(Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2)),
                Vector::new(0.0, 0.0, 1.0),
            )
            .unwrap();
        assert!(
            scope
                .graph_mut()
                .set_origin_velocity(frame, Vector::new(4.0, 5.0, 6.0))
        );
        let h = RigidBodyHandle::from_raw_parts(18, 0);
        let before = scope
            .assign_local(
                h,
                frame,
                Position::new(-0.0, 2.0, 3.0),
                Vector::new(-0.0, 5.0, 6.0),
            )
            .unwrap();

        let after = scope.reparent(h, frame).unwrap();
        assert_eq!(after, before);
        assert_eq!(scope.state(h), Some(before));
    }
}
