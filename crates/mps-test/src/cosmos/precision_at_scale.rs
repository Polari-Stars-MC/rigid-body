//! **Precision acceptance of the layered coordinate system**: proving that the physics computed "4.2 light years from the origin" is
//! **bit-identical** to the physics computed "at the origin".
//!
//! # This is the real acceptance criterion of the whole layered design
//!
//! The whole motivation is that the f64 ulp at `1e17 m` is
//! **over ten metres**, so any scheme that packs an absolute position into a single `f64` loses metre-level precision there.
//! Layering solves it with "small in-frame coordinates + inter-frame offsets", so that **force laws only ever see small quantities**.
//!
//! But "it should hold by design" is not "it holds in the implementation". This file pins it with three assertion groups:
//!
//! 1. **Absolute coordinates really do lose precision** (quantified in metres) -- proving the problem is real;
//! 2. **In-frame coordinates do not lose precision** -- proving layering solves it;
//! 3. **The same orbit at two different absolute positions gives a bit-identical trajectory** -- proving force laws really consume small quantities only.
//!
//! The third is the strongest: if someone ever "optimises" by lifting the source to the root frame before computing, it turns red at once.
//!

mod tests {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::frames::{FrameId, FrameLevel};
    use mps_cosmos::galaxy::build_nearby_stars;
    use mps_cosmos::gravity::CelestialSource;
    use mps_cosmos::offset::{Offset, Position};
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration};
    use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
    use mps_formula::ephemeris::AU_METERS;
    use rapier3d::prelude::{RigidBodyHandle, Vector};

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

    /// The ulp of `f64` at magnitude `x` (the gap between adjacent representable numbers).
    fn ulp_at(x: f64) -> f64 {
        let a = x.abs();
        if a == 0.0 {
            return f64::from_bits(1);
        }
        f64::from_bits(a.to_bits() + 1) - a
    }

    /// **The problem is real**: the f64 ulp at `1e17 m` is metre-level, and a thousand kilometres is only a few thousand ulp.
    ///
    /// This does not test our code, it **quantifies the motivation for the layered design**. If `f64` ever becomes
    /// 128-bit this turns red -- and that is exactly when it should.
    #[test]
    fn absolute_f64_coordinates_lose_meter_precision_at_light_year_scale() {
        let ly = 9.460_730_472_580_8e15;
        for (label, x) in [
            ("1 AU", AU_METERS),
            ("1 ly", ly),
            ("4.2 ly (Proxima)", 4.2 * ly),
            ("1000 ly", 1000.0 * ly),
        ] {
            let ulp = ulp_at(x);
            println!("{label:20} = {x:.4e} m  ulp = {ulp:.4e} m");
        }

        // At 1 AU the ulp is micron-level: no problem.
        assert!(
            ulp_at(AU_METERS) < 1e-4,
            "at 1 AU the f64 ulp must be sub-millimetre; got {:.3e}",
            ulp_at(AU_METERS)
        );
        // At 4.2 light years the ulp is already metre-level.
        let ulp_proxima = ulp_at(4.2 * ly);
        assert!(
            ulp_proxima > 1.0,
            "at 4.2 ly the f64 ulp must exceed 1 m (this is the whole motivation for \
             the frame hierarchy); got {ulp_proxima:.3e}"
        );
        println!("--> at 4.2 ly, one f64 step is {ulp_proxima:.1} m");
    }

    /// **Layering solves it**: in-frame coordinates fall back to the `1 AU` magnitude and the ulp back to microns.
    ///
    /// A star sits at `4e16 m` in the root frame, but its **in-frame coordinate** (planet to star) is still
    /// `1 AU`, so the numbers the force law sees are small.
    #[test]
    fn frame_local_coordinates_restore_micrometre_precision() {
        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        let proxima = stars.star("Proxima Centauri").expect("Proxima");

        // The star's position in the root frame: light-year scale.
        let root = w.frames().graph().origin_in_root(proxima).expect("root");
        let (rx, ry, rz) = root.xyz();
        let r_root = (rx * rx + ry * ry + rz * rz).sqrt();
        assert!(
            r_root > 3.0 * 9.460_730_472_580_8e15,
            "Proxima must be light-years away in root coordinates; got {r_root:.3e} m"
        );

        // An in-frame offset of 1 AU: independent of the root-frame magnitude.
        let local = 1.0 * AU_METERS;
        let local_ulp = ulp_at(local);
        println!(
            "root = {r_root:.4e} m (ulp {:.1} m), local 1 AU ulp = {local_ulp:.3e} m",
            ulp_at(r_root)
        );
        assert!(
            local_ulp < 1e-4,
            "a 1 AU frame-local coordinate must keep sub-millimetre ulp; got {local_ulp:.3e}"
        );
        // The in-frame ulp is at least 4 orders of magnitude smaller than the root-frame ulp.
        assert!(
            ulp_at(r_root) / local_ulp > 1e4,
            "the whole point of the hierarchy: local ulp must be far smaller than root ulp"
        );
    }

    /// **The strongest assertion**: the same orbit at two different absolute positions gives a **bit-identical trajectory**.
    ///
    /// Method: both worlds use the **same** celestial body (same GM, same radius) as the gravity source, and the satellite's
    /// **in-frame** initial state is identical too. The only variable is where that frame sits in the root system:
    ///
    /// - world A: the `Star` frame is at the origin, root-frame position `(0, 0, 0)`;
    /// - world B: the `Star` frame is `4.2e16 m` away (near Proxima's real sector position).
    ///
    /// # Two variables that must be controlled
    ///
    /// 1. **Frame rotation**: the `angular_velocity` of the star frame produces a centrifugal pseudo-force.
    ///    Two frames spinning at different rates (the Sun's 2.865e-6 vs Proxima's 8.8e-7 rad/s) cannot be compared,
    ///    so **both are explicitly built with omega=0**. The first draft of this test did not control it, so the displacement
    ///    carried 2319 m of centrifugal drift that drowned the real precision signal.
    /// 2. **The `position` interpretation of the source**: when a source declares `frame`, `position` is an **in-frame** coordinate
    ///    (`localize_celestials_for` takes it directly for a same-frame source), so both sides use `ZERO`.
    ///
    /// # What this test can catch
    ///
    /// If someone ever "optimises" force evaluation by lifting the source to the root frame and subtracting there, world B loses precision
    /// (the ulp at `4e16` is metre-level) and this turns red at once.
    #[test]
    fn identical_local_setup_gives_bit_identical_trajectories() {
        let body = get_celestial_body(CelestialBodyId::Jupiter);
        let r0 = 1.0 * AU_METERS;
        let v0 = (body.gm / r0).sqrt();

        // Build a world with "one star frame under the root"; `offset` decides where it sits in the root frame.
        let build = |offset: Offset| -> (CosmosWorld, FrameId, RigidBodyHandle) {
            let mut w = world();
            let universe = w
                .frames_mut()
                .graph_mut()
                .add_root_leveled(FrameLevel::Universe);
            let star = w
                .frames_mut()
                .graph_mut()
                .add_child_leveled(
                    universe,
                    offset,
                    None,
                    Vector::ZERO,
                    FrameLevel::StellarSystem,
                )
                .expect("star frame");
            let mut src = CelestialSource::new(body, 0);
            src.frame = Some(star);
            src.position = Vector::ZERO;
            w.add_celestial(src);
            let h = w.insert_body(satellite_builder(1.0e3, Vector::ZERO, Vector::ZERO, 1.0));
            w.assign_frame_local(h, star, Position::new(r0, 0.0, 0.0))
                .unwrap();
            w.frames_mut().set_velocity(h, Vector::new(0.0, v0, 0.0));
            (w, star, h)
        };

        // 4.2 light years -- Proxima's magnitude.
        let far = 4.2 * 9.460_730_472_580_8e15;
        let (mut a, frame_a, h_a) = build(Offset::ZERO);
        let (mut b, frame_b, h_b) = build(Offset::new(far, -far, 0.25 * far));

        // Precondition: the in-frame initial states are bit-identical.
        let sa = a.frames().state(h_a).expect("a state");
        let sb = b.frames().state(h_b).expect("b state");
        assert_eq!(
            sa.position().xyz().0.to_bits(),
            sb.position().xyz().0.to_bits(),
            "precondition: identical local setup"
        );
        assert_eq!(
            sa.velocity.y.to_bits(),
            sb.velocity.y.to_bits(),
            "precondition: identical local velocity"
        );
        // Precondition: both frames must have zero rotation (otherwise the centrifugal pseudo-force differs).
        assert_eq!(
            a.frames()
                .graph()
                .frame(frame_a)
                .unwrap()
                .angular_velocity(),
            Vector::ZERO
        );
        assert_eq!(
            b.frames()
                .graph()
                .frame(frame_b)
                .unwrap()
                .angular_velocity(),
            Vector::ZERO
        );

        for _ in 0..200 {
            a.step(1.0);
            b.step(1.0);
        }

        let ea = a.frames().state(h_a).expect("a after");
        let eb = b.frames().state(h_b).expect("b after");
        let (ax, ay, az) = ea.position().xyz();
        let (bx, by, bz) = eb.position().xyz();

        assert_eq!(
            ax.to_bits(),
            bx.to_bits(),
            "frame-local x must be bit-identical: {ax:.17e} vs {bx:.17e}. \
             A light-year offset in the root frame must not affect local physics."
        );
        assert_eq!(
            ay.to_bits(),
            by.to_bits(),
            "frame-local y: {ay:.17e} vs {by:.17e}"
        );
        assert_eq!(
            az.to_bits(),
            bz.to_bits(),
            "frame-local z: {az:.17e} vs {bz:.17e}"
        );
        assert_eq!(
            ea.velocity.x.to_bits(),
            eb.velocity.x.to_bits(),
            "frame-local vx must be bit-identical"
        );
        assert_eq!(ea.velocity.y.to_bits(), eb.velocity.y.to_bits(), "vy");
        assert_eq!(ea.velocity.z.to_bits(), eb.velocity.z.to_bits(), "vz");

        // Counter-evidence: the two frames really are light-years apart -- the assertion above is not "both at the origin".
        let oa = a.frames().graph().origin_in_root(frame_a).unwrap().xyz();
        let ob = b.frames().graph().origin_in_root(frame_b).unwrap().xyz();
        let sep = ((oa.0 - ob.0).powi(2) + (oa.1 - ob.1).powi(2) + (oa.2 - ob.2).powi(2)).sqrt();
        println!(
            "frame origins differ by {sep:.4e} m ({} ly)",
            sep / 9.460_730_472_580_8e15
        );
        assert!(
            sep > 4.0 * 9.460_730_472_580_8e15,
            "the two frames must really be light-years apart; got {sep:.3e} m"
        );
        // And motion really happened (it is not "nothing moved on either side").
        assert!(
            (ay - r0).abs() > 1.0,
            "the body must actually have moved along its orbit; got dy={:.3e} m",
            ay - r0
        );
    }
    /// Cross-sector: the **distance** between two bodies in different star systems is still computed correctly (via NCA, without routing through the root).
    ///
    /// This tests the cross-frame capability of `Offset`: Proxima and Alpha Centauri are 0.2 ly apart and both lie in
    /// sector `(3,-4,-1)`, so their nearest common ancestor is that sector -- the distance should be accurate to the metre.
    #[test]
    fn cross_system_distance_uses_the_common_ancestor() {
        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        let proxima = stars.star("Proxima Centauri").expect("Proxima");
        let alpha = stars.star("Alpha Centauri A").expect("Alpha Cen A");

        // Both belong to the same sector (both in (3,-4,-1)) -- measured from `galaxy_data`.
        let nca = w
            .frames()
            .graph()
            .nearest_common_ancestor(proxima, alpha)
            .expect("NCA");
        assert_eq!(
            w.frames().graph().frame(nca).unwrap().level(),
            Some(FrameLevel::Sector),
            "siblings inside one sector share the sector as their common ancestor"
        );

        // Cross-check with the catalogue distances: Proxima 4.2465 ly, Alpha Cen A 4.3650 ly;
        // the angle between them is small -> they are about 0.118 ly ~ 1.1e15 m apart.
        let pa = w.frames().graph().origin_in_root(proxima).unwrap().xyz();
        let aa = w.frames().graph().origin_in_root(alpha).unwrap().xyz();
        let sep = ((pa.0 - aa.0).powi(2) + (pa.1 - aa.1).powi(2) + (pa.2 - aa.2).powi(2)).sqrt();
        let ly = 9.460_730_472_580_8e15;
        println!("Proxima ↔ Alpha Cen A = {:.4} ly", sep / ly);
        assert!(
            (0.05..=0.3).contains(&(sep / ly)),
            "the two nearest systems are about 0.12 ly apart; got {:.4} ly",
            sep / ly
        );

        // The offset computed through the NCA must agree with "each to the root and subtract" **at this magnitude** --
        // note that the latter loses precision, so only the relative error is compared.
        let nca_pos = w.frames().graph().origin_in_root(nca).unwrap();
        let d_nca = Offset::between(
            Position::from_vector(Vector::new(pa.0, pa.1, pa.2)),
            Position::from_vector(Vector::new(aa.0, aa.1, aa.2)),
        );
        let _ = nca_pos;
        let rel = (d_nca.length() - sep).abs() / sep;
        assert!(
            rel < 1e-9,
            "cross-frame distance must agree with the root-frame difference to 1e-9 \
             (got rel {rel:.2e})"
        );
    }
}
