//! `mps_cosmos::gravity` tests -- migrated from `crates/mps-cosmos/src/gravity.rs`.

#[cfg(test)]
use mps_cosmos::gravity::{
    CelestialSource, MassPoint, NBodySource, celestial_acceleration, n_body_acceleration,
    point_mass_acceleration,
};
#[cfg(test)]
use mps_cosmos::offset::{Offset, Position};
#[cfg(test)]
use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
#[cfg(test)]
use rapier3d::prelude::{RigidBodyHandle, Rotation, Vector};

#[test]
fn earth_surface_gravity_is_about_9_8() {
    let earth = get_celestial_body(CelestialBodyId::Earth);
    let source = CelestialSource::new(earth, earth.max_degree);
    // On the equatorial surface along +x
    let pos = Position::new(earth.equatorial_radius, 0.0, 0.0);
    let a = celestial_acceleration(source.offset_to(pos), &source);
    // Surface gravity is about GM/R^2 ~ 9.8 m/s^2; the ellipsoid/J2 model cuts it at the equator
    // by roughly ~0.2% (centrifugal + flattening effects), hence the 1% tolerance.
    let g = a.length();
    let expected = earth.gm / (earth.equatorial_radius * earth.equatorial_radius);
    assert!(
        (g - expected).abs() / expected < 0.01,
        "equatorial surface gravity {g} expected about {expected} (1% tolerance)"
    );
}

#[test]
fn point_mass_falls_off_as_inverse_square() {
    let gm = 1.0;
    let a1 = point_mass_acceleration(Offset::new(1.0, 0.0, 0.0), gm).length();
    let a2 = point_mass_acceleration(Offset::new(2.0, 0.0, 0.0), gm).length();
    assert!((a1 / a2 - 4.0).abs() < 1e-12); // double the distance -> a quarter of the gravity
}

#[test]
fn n_body_excludes_self_and_points_toward_source() {
    let handle_self = RigidBodyHandle::from_raw_parts(u32::MAX, u32::MAX);
    let handle_other = RigidBodyHandle::from_raw_parts(1, 0);
    let sources = vec![
        NBodySource::monopole(handle_self, 1.0),
        NBodySource::monopole(handle_other, 1.0),
    ];
    let pos = Position::ORIGIN;
    let acc = n_body_acceleration(
        pos,
        &sources,
        handle_self,
        |h| {
            if h == handle_other {
                Position::new(1.0, 0.0, 0.0)
            } else {
                Position::ORIGIN
            }
        },
        |_| Rotation::IDENTITY,
        0.0,
    );
    // Only the other body contributes, direction +x, magnitude GM/1^2 = 1
    assert!((acc.x - 1.0).abs() < 1e-12);
    assert!(acc.y.abs() < 1e-12 && acc.z.abs() < 1e-12);
}

/// Near-field Plummer softening replaces the old 1 m hard cutoff **for the point-mass / celestial laws**: below r < 1 m
/// the acceleration is finite and decays monotonically to 0 with distance (no longer jumping to zero); for r >= 1 m the
/// branch matches the old formula.
///
/// The n-body entrance is deliberately **not** softened: it keeps the engine's `dist_sq < 1 -> skip` rule, because two
/// answers for one force law is exactly the divergence this test used to pin in place. See
/// `n_body_matches_the_engine_path_bit_for_bit` for the equality proof against the engine.
#[test]
fn near_field_uses_plummer_softening_instead_of_hard_cutoff() {
    let gm = 1.0;

    // r < 1 m: finite and decaying as r -> 0 (the region where the old implementation returned 0).
    let a_05 = point_mass_acceleration(Offset::new(0.5, 0.0, 0.0), gm).length();
    let a_02 = point_mass_acceleration(Offset::new(0.2, 0.0, 0.0), gm).length();
    assert!(a_05 > 0.0 && a_05.is_finite(), "0.5 m no longer zeroed");
    assert!(a_02 > 0.0 && a_02.is_finite(), "0.2 m no longer zeroed");
    assert!(a_02 < a_05, "monotonically decays toward origin (Plummer)");

    // Plummer closed-form check: a(r) = gm*r/(r^2+eps^2)^{3/2} with eps = 1.
    let expected_05 = gm * 0.5 / (0.25_f64 + 1.0).powf(1.5);
    assert!(
        (a_05 - expected_05).abs() < 1e-12,
        "Plummer closed form at r=0.5"
    );

    // r = 1 m sits exactly on the boundary: it takes the original formula branch ((1^2)^{3/2}=1 -> a = gm).
    let a_1 = point_mass_acceleration(Offset::new(1.0, 0.0, 0.0), gm).length();
    assert!(
        (a_1 - gm).abs() < 1e-12,
        "r=1 keeps the original inverse-square value"
    );

    // r >= 1: the original formula is bit-identical (honouring "the original method unchanged").
    let a_4 = point_mass_acceleration(Offset::new(4.0, 0.0, 0.0), gm).length();
    assert!((a_4 - gm / 16.0).abs() < 1e-12, "far field unchanged");

    // The n-body path keeps the engine's hard cutoff instead: a source closer than 1 m contributes **nothing**
    // (`dist_sq < 1 -> skip`), exactly like `integrator::total_acceleration`. The old softened branch here made the
    // standalone entrance disagree with the world step on the same scene.
    let handle_other = RigidBodyHandle::from_raw_parts(1, 0);
    let sources = vec![NBodySource::monopole(handle_other, gm)];
    let acc = n_body_acceleration(
        Position::new(0.5, 0.0, 0.0),
        &sources,
        RigidBodyHandle::from_raw_parts(u32::MAX, u32::MAX),
        // The source barycenter is at the origin (body 0.5 m, dist < 1 m takes the engine's cutoff).
        |_| Position::ORIGIN,
        |_| Rotation::IDENTITY,
        0.0,
    );
    assert_eq!(
        acc,
        Vector::ZERO,
        "n_body keeps the engine's `dist_sq < 1` cutoff; it must not soften on its own any more"
    );
}

/// The standalone `n_body_acceleration` must return **the same value** as the engine's own n-body segment.
///
/// The world step evaluates mutual attraction in `integrator::total_acceleration`, so the standalone entrance is a
/// second copy of the same force law - and it used to disagree: it applied Plummer softening on the near field while
/// the engine skipped `dist_sq < 1` outright. One scene, two accelerations, no error anywhere. The copy now follows
/// the engine's rule, and this test compares the two on exactly the inputs where the divergence lived:
///
/// - a monopole at `0.5 m` (inside the cutoff: both must return zero) and one at exactly `1 m` (on the boundary, and
///   therefore **kept** by both, because the rule is `dist_sq < 1.0`, not `<=`);
/// - the same geometry with `softening_sq = 4`, where the *softened* squared distance is above the cutoff, so the
///   close source is kept - the softening is added before the test, on both sides;
/// - an irregular source whose near-field point sum contains a point `0.5 m` from the probe (inside the cutoff) next
///   to one `2 m` away (kept).
///
/// The comparison is `assert_eq!`, i.e. tolerance zero: with an empty celestial table and no perturbation config,
/// `total_acceleration` *is* the n-body left fold in source order.
#[test]
fn n_body_matches_the_engine_path_bit_for_bit() {
    use mps_cosmos::integrator::{AccelContext, total_acceleration};
    use mps_cosmos::world::RelativisticCorrection;

    /// The engine context around the n-body segment and nothing else: no celestial sources, no perturbation config,
    /// serial main path (`nb_parallel` / `ff_simd` off), so `total_acceleration` returns the n-body sum alone.
    fn engine_context<'a>(
        sources: &'a [NBodySource],
        positions: &'a [Vector],
        rotations: &'a [Rotation],
        pos_gm: &'a [(Vector, f64)],
        softening_sq: f64,
        has_irregular_sources: bool,
    ) -> AccelContext<'a> {
        AccelContext {
            celestials: &[],
            n_body_sources: sources,
            source_positions: positions,
            source_rotations: rotations,
            source_pos_gm: pos_gm,
            softening_sq,
            central_body: None,
            sun_position: Vector::ZERO,
            relativistic: RelativisticCorrection::None,
            has_irregular_sources,
            nb_parallel: false,
            ff_simd: false,
            frame_origin: Offset::ZERO,
            frame_angular_velocity: Vector::ZERO,
            celestial_positions: None,
            frame_positions: None,
            space_weather: None,
            atmosphere_model: None,
        }
    }

    /// The standalone entrance's position / rotation tables are indexed by arena index, exactly like the engine's.
    fn compare(
        sources: &[NBodySource],
        positions: &[Vector],
        rotations: &[Rotation],
        pos_gm: &[(Vector, f64)],
        softening_sq: f64,
        has_irregular_sources: bool,
        label: &str,
    ) {
        let probe_handle = RigidBodyHandle::from_raw_parts(u32::MAX, 0);
        let probe = Position::ORIGIN;
        let ctx = engine_context(
            sources,
            positions,
            rotations,
            pos_gm,
            softening_sq,
            has_irregular_sources,
        );
        let engine = total_acceleration(probe, Vector::ZERO, 1000.0, probe_handle, &ctx, None);
        let standalone = n_body_acceleration(
            probe,
            sources,
            probe_handle,
            |h| Position::from_vector(positions[h.into_raw_parts().0 as usize]),
            |h| rotations[h.into_raw_parts().0 as usize],
            softening_sq,
        );
        assert_eq!(
            standalone, engine,
            "{label} (softening_sq={softening_sq}): the standalone entrance and the engine must \
             produce the same acceleration, standalone={standalone:?} engine={engine:?}"
        );
    }

    // --- monopoles: distances on both sides of the engine's cutoff -------------------------------
    let offsets = [0.5_f64, 1.0, 3.0, 7.0];
    for &softening_sq in &[0.0_f64, 4.0] {
        let mut sources = Vec::new();
        let mut positions = vec![Vector::ZERO; 16];
        let rotations = vec![Rotation::IDENTITY; 16];
        let mut pos_gm = Vec::new();
        for (i, &r) in offsets.iter().enumerate() {
            let handle = RigidBodyHandle::from_raw_parts(10 + i as u32, 0);
            let p = Vector::new(r, 0.0, 0.0);
            positions[10 + i] = p;
            let gm = 1.0e12 + i as f64;
            sources.push(NBodySource::monopole(handle, gm));
            pos_gm.push((p, gm));
        }
        compare(
            &sources,
            &positions,
            &rotations,
            &pos_gm,
            softening_sq,
            false,
            "monopoles at 0.5 / 1 / 3 / 7 m",
        );
        // The 0.5 m source really is dropped when nothing softens the distance (otherwise the case above would
        // compare two non-zero sums and prove nothing about the cutoff).
        if softening_sq == 0.0 {
            let mut only_close = sources.clone();
            only_close.retain(|s| s.gm == 1.0e12);
            let acc = n_body_acceleration(
                Position::ORIGIN,
                &only_close,
                RigidBodyHandle::from_raw_parts(u32::MAX, 0),
                |_| Position::new(0.5, 0.0, 0.0),
                |_| Rotation::IDENTITY,
                0.0,
            );
            assert_eq!(
                acc,
                Vector::ZERO,
                "a source inside the cutoff must contribute nothing"
            );
        }
    }

    // --- an irregular source: the same cutoff applies to each point of the near-field sum --------
    let src_handle = RigidBodyHandle::from_raw_parts(20, 0);
    for &softening_sq in &[0.0_f64, 4.0] {
        let sources = vec![NBodySource::irregular(
            src_handle,
            1.0e12,
            vec![
                // World (0.5, 0, 0): 0.5 m from the probe, inside the cutoff.
                MassPoint {
                    local_offset: Vector::new(-1.5, 0.0, 0.0),
                    gm: 5.0e11,
                },
                // World (2, 0, 0): 2 m from the probe, kept.
                MassPoint {
                    local_offset: Vector::ZERO,
                    gm: 5.0e11,
                },
            ],
            100.0, // bounding radius -> near-field threshold 800 m, so the point sum fires
        )];
        let mut positions = vec![Vector::ZERO; 32];
        positions[20] = Vector::new(2.0, 0.0, 0.0);
        let rotations = vec![Rotation::IDENTITY; 32];
        let pos_gm = vec![(Vector::new(2.0, 0.0, 0.0), 1.0e12)];
        compare(
            &sources,
            &positions,
            &rotations,
            &pos_gm,
            softening_sq,
            true,
            "irregular near-field points at 0.5 / 2 m",
        );
    }
}

#[test]
fn gravity_model_transition_baseline_measurements() {
    let earth = get_celestial_body(CelestialBodyId::Earth);
    let source = CelestialSource::new(earth, earth.max_degree);
    for seam in [2.0_f64, 10.0, 100.0] {
        let r = seam * earth.equatorial_radius;
        let sample = |radius: f64| celestial_acceleration(Offset::new(radius, 0.0, 0.0), &source);
        let eps = r * 1.0e-7;
        let left = sample(r - eps);
        let at = sample(r);
        let right = sample(r + eps);
        let jump = (right - left).length() / at.length();
        let grad_left = ((at - left) / eps).length();
        let grad_right = ((right - at) / eps).length();
        println!(
            "seam {seam}R acceleration_relative_span={jump:.6e} grad_left={grad_left:.6e} grad_right={grad_right:.6e} left={left:?} at={at:?} right={right:?}"
        );
        assert!(left.x.is_finite() && at.x.is_finite() && right.x.is_finite());
    }
}

#[test]
fn celestial_spherical_harmonics_is_inertial_gravity_at_ten_radii() {
    let earth = get_celestial_body(CelestialBodyId::Earth);
    let source = CelestialSource::new(earth, earth.max_degree);
    let seam = 10.0 * earth.equatorial_radius;
    let radius = seam * (1.0 - 1.0e-7);
    let pos = mps_formula::ffi::Vec3 {
        x: radius,
        y: 0.0,
        z: 0.0,
    };
    let actual = celestial_acceleration(Offset::new(radius, 0.0, 0.0), &source);
    let raw = mps_formula::gravitational_models::spherical_harmonics_acceleration(
        pos,
        earth,
        earth.max_degree,
    );
    let centrifugal = earth.centrifugal_acceleration(pos);
    let expected = Vector::new(
        raw.x - centrifugal.x,
        raw.y - centrifugal.y,
        raw.z - centrifugal.z,
    );

    assert!(
        actual.x < 0.0,
        "the inertial gravity field must point inward below 10R, got {actual:?}"
    );
    assert_eq!(
        actual, expected,
        "the celestial force path must remove the formula helper's rotating-frame centrifugal term"
    );

    let at_seam = celestial_acceleration(Offset::new(seam, 0.0, 0.0), &source);
    assert!(
        at_seam.x < 0.0,
        "the zonal field at 10R must also point inward, got {at_seam:?}"
    );
}

#[test]
fn irregular_near_far_transition_measurement() {
    let handle = RigidBodyHandle::from_raw_parts(1, 0);
    let source = NBodySource::irregular(
        handle,
        1.0e12,
        vec![
            MassPoint {
                local_offset: Vector::new(-50.0, 0.0, 0.0),
                gm: 5.0e11,
            },
            MassPoint {
                local_offset: Vector::new(50.0, 0.0, 0.0),
                gm: 5.0e11,
            },
        ],
        100.0,
    );
    let threshold = source.near_field_threshold();
    let evaluate = |r: f64| {
        n_body_acceleration(
            Position::new(r, 0.0, 0.0),
            std::slice::from_ref(&source),
            RigidBodyHandle::from_raw_parts(u32::MAX, u32::MAX),
            |_| Position::ORIGIN,
            |_| Rotation::IDENTITY,
            0.0,
        )
    };
    let eps = threshold * 1.0e-7;
    let left = evaluate(threshold - eps);
    let at = evaluate(threshold);
    let right = evaluate(threshold + eps);
    let span = (right - left).length() / at.length();
    let grad_left = ((at - left) / eps).length();
    let grad_right = ((right - at) / eps).length();
    println!(
        "irregular threshold={threshold} relative_span={span:.6e} grad_left={grad_left:.6e} grad_right={grad_right:.6e} left={left:?} at={at:?} right={right:?}"
    );
    assert!(left.x.is_finite() && at.x.is_finite() && right.x.is_finite());
}

/// The **interpretation** of `CelestialSource::position`: when `frame` is `None` it is a root-frame coordinate,
/// when it is `Some` it is an **in-frame** coordinate.
///
/// This guards two things:
///
/// 1. `celestial_root_position` converts correctly through the frame graph (the only correct root-frame entry point);
/// 2. `recenter` does **not** touch the `position` of framed sources -- it only moves the root-frame view, and the in-frame state stays bit-identical.
///    Before the fix `recenter` added the offset to every source indiscriminately, so the `position` of all 30 star sources went from
///    `ZERO` to `-1e9`, the gravity was then computed wrongly and nothing reported an error.
mod source_position_semantics {
    use mps_cosmos::galaxy::{build_nearby_stars, register_stellar_gravity};
    use rapier3d::prelude::Vector;

    use crate::cosmos_fixtures::world;

    /// The `position` of a framed source is an in-frame coordinate; only `celestial_root_position` gives the root-frame position.
    #[test]
    fn framed_source_position_is_frame_local_and_root_position_converts() {
        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        register_stellar_gravity(&mut w, &stars);

        let mut off_origin = 0;
        for (i, src) in w.celestials().iter().enumerate() {
            // Framed source: position must be the in-frame ZERO (the star sits at the origin of its own frame).
            assert!(src.frame.is_some(), "stellar sources declare their frame");
            assert_eq!(
                src.position,
                Vector::ZERO,
                "{}: a framed source's position is FRAME-LOCAL; a star sits at its own origin",
                src.body.name
            );
            // The converted root-frame position must really be light-year scale (not the origin).
            let root = w
                .celestial_root_position(i)
                .expect("root position must be computable");
            assert_eq!(
                root,
                w.frames()
                    .graph()
                    .origin_in_root(src.frame.unwrap())
                    .unwrap()
                    .to_vector(),
                "{}: root position must be the frame origin plus the local offset",
                src.body.name
            );
            if root != Vector::ZERO {
                off_origin += 1;
            }
        }
        assert!(
            off_origin > 0,
            "sanity: the catalogued stars are light-years from the world origin"
        );
        // Out of bounds returns None.
        assert!(w.celestial_root_position(w.celestials().len()).is_none());
    }

    /// In a framed world `recenter` **rejects the whole call**: everything stays bit-identical.
    ///
    /// This replaces the old `recenter_leaves_framed_sources_alone_but_moves_root_sources`.
    /// The old version asserted "framed sources stay, frameless sources translate", which was local correctness
    /// under the premise that recenter runs in a framed world; now the whole call is rejected, so the premise is gone.
    ///
    /// Why reject the whole call instead of "translate only frameless sources": that would change the rigid-body `translation`
    /// and the frameless sources while leaving the frame origins and framed sources alone -- the world would be cut in half, which is far worse than a rejection.
    #[test]
    fn recenter_is_refused_when_frames_exist() {
        use mps_cosmos::gravity::CelestialSource;
        use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};

        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        register_stellar_gravity(&mut w, &stars);
        let mut root_src = CelestialSource::new(get_celestial_body(CelestialBodyId::Earth), 0);
        root_src.position = Vector::new(1.0e10, 0.0, 0.0);
        root_src.frame = None;
        let _ = w.add_celestial(root_src);

        assert!(
            !w.recenter_supported(),
            "a framed world does not support recenter"
        );
        let before: Vec<Vector> = w.celestials().iter().map(|c| c.position).collect();
        let applied = w.recenter(Vector::new(1.0e9, 0.0, 0.0));
        assert_eq!(
            applied,
            Vector::ZERO,
            "recenter must report that nothing was applied"
        );
        let after: Vec<Vector> = w.celestials().iter().map(|c| c.position).collect();
        assert_eq!(before.len(), after.len());
        for (i, (a, b)) in before.iter().zip(after.iter()).enumerate() {
            assert_eq!(
                (a.x.to_bits(), a.y.to_bits(), a.z.to_bits()),
                (b.x.to_bits(), b.y.to_bits(), b.z.to_bits()),
                "source {i}: a refused recenter must not touch ANY source \
                 ({a:?} became {b:?})"
            );
        }
    }

    /// In a **flat world** (no frame graph) `recenter` keeps its old behaviour: every source translates with it.
    #[test]
    fn recenter_still_works_in_a_flat_world() {
        use mps_cosmos::gravity::CelestialSource;
        use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};

        let mut w = world(); // build no frames
        assert!(w.recenter_supported(), "a flat world supports recenter");

        let mut src = CelestialSource::new(get_celestial_body(CelestialBodyId::Earth), 0);
        src.position = Vector::new(1.0e10, 0.0, 0.0);
        src.frame = None;
        let index = w.add_celestial(src);

        let before = w.celestials()[index].position;
        let pivot = Vector::new(1.0e9, 0.0, 0.0);
        let applied = w.recenter(pivot);
        assert_eq!(applied, -pivot, "the applied offset is -pivot");
        assert_eq!(
            w.celestials()[index].position,
            before + applied,
            "a flat world's root-coordinate source must move with the origin shift"
        );
    }
    /// The rejection must be **atomic**: even a depth-4 frame origin stays bit-identical.
    ///
    /// This pins two things at once:
    ///
    /// 1. `recenter` returns **before modifying anything** (it does not half-apply and only then notice it should have rejected);
    /// 2. it also records a real bug `translate_all` once had: it added `offset` to the frame origin of **every** level,
    ///    while `origin_in_root` sums along the chain and excludes the root, so a frame at depth `d` shifted
    ///    by `d x offset`. Measured: after `recenter(1e9)` a depth-4 frame was off by `-4e9` instead of `-1e9`.
    ///    Now `recenter` refuses to run, so the property is guarded directly by
    ///    `frame_hierarchy::translate_all_shifts_each_chain_by_exactly_once`.
    #[test]
    fn refused_recenter_does_not_partially_mutate_frames() {
        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        register_stellar_gravity(&mut w, &stars);
        let proxima = stars.star("Proxima Centauri").expect("Proxima");
        assert_eq!(
            w.frames().graph().depth(proxima).expect("depth"),
            4,
            "Proxima sits Universe → Domain → Galaxy → Sector → Star (depth 4)"
        );

        let before = w.frames().graph().origin_in_root(proxima).unwrap().xyz();
        assert_eq!(w.recenter(Vector::new(1.0e9, 0.0, 0.0)), Vector::ZERO);
        let after = w.frames().graph().origin_in_root(proxima).unwrap().xyz();
        assert_eq!(
            (before.0.to_bits(), before.1.to_bits(), before.2.to_bits()),
            (after.0.to_bits(), after.1.to_bits(), after.2.to_bits()),
            "a depth-4 frame's root origin must be bit-identical after a refused recenter"
        );
        // The sector frame and the lattice index still agree (the origin was not moved).
        let (idx, sid) = stars
            .sectors
            .iter()
            .next()
            .map(|(i, f)| (*i, *f))
            .expect("a sector");
        let lattice = mps_cosmos::sector::SectorLattice::new(53).expect("lattice");
        let expected = lattice
            .origin_of(mps_cosmos::sector::SectorIndex::new(idx.0, idx.1, idx.2))
            .expect("origin");
        let got = w.frames().graph().origin_in_root(sid).unwrap();
        assert_eq!(
            got.xyz().0.to_bits(),
            expected.xyz().0.to_bits(),
            "a Sector frame's origin must stay equal to the lattice origin"
        );
    }
}
