//! Conservation-law assertions (ROADMAP "still open" item 6 / ).
//!
//! ## Why this group exists
//!
//! The three historical defects cited in item 6 of `docs/ROADMAP.md`:
//!
//! * **SPH self-contribution counted twice** (every particle counts itself among its neighbours)
//! * **tyre force with the wrong dimensions**
//! * **photon momentum always NaN**
//!
//! All three existed while "all tests were green". They share one trait: **not a crash, not a NaN,
//! just wrong numbers**. The finiteness sweep cannot catch
//! this class - the output is a finite, good-looking number that is simply wrong.
//!
//! Conservation laws are the mechanical way to catch such defects: **total momentum, total angular momentum and total energy must be conserved when no external force acts**.
//! Any "one force too many", "one mass not multiplied" or "inverted integrator" breaks it immediately.
//!
//! ## Where this group lives
//!
//! It lives in `mps-test` and uses only the C ABI (same style as `friction_restitution_energy.rs`).
//! It runs without touching production code, so it tests **the surface that ships**, not the internal implementation.

#[cfg(test)]
mod tests {
    use mps_core::rapier::collider::{
        collider_builder_build, collider_builder_create_ex, collider_builder_set_friction,
        collider_builder_set_restitution, collider_set_restitution_combine_rule,
        world_insert_collider_with_parent,
    };
    use mps_core::rapier::ffi::{BodyStatus, Bool, RigidBodyHandleRaw, ShapeDesc, ShapeType, Vec3};
    use mps_core::rapier::rigid_body::{
        rigid_body_builder_build, rigid_body_builder_create, rigid_body_builder_set_angvel,
        rigid_body_builder_set_can_sleep, rigid_body_builder_set_linear_damping,
        rigid_body_builder_set_linvel, rigid_body_builder_set_translation, rigid_body_get_angvel,
        rigid_body_get_linvel, rigid_body_get_mass, rigid_body_get_translation,
        world_insert_rigid_body,
    };
    use mps_core::rapier::world::{world_create, world_destroy, world_step};

    const DT: f64 = 1.0 / 60.0;
    /// Max combine rule (3 for `collider_set_restitution_combine_rule`).
    const COMBINE_MAX: u32 = 3;

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3 { x, y, z }
    }

    fn ball(radius: f64) -> ShapeDesc {
        ShapeDesc {
            shape_type: ShapeType::Ball as u32,
            a: radius,
            ..Default::default()
        }
    }

    /// Zero-gravity world: the basis of the momentum/angular-momentum tests (no external force).
    fn make_zero_g_world() -> *mut mps_core::rapier::ffi::WorldHandle {
        world_create(v(0.0, 0.0, 0.0))
    }

    fn make_world(gy: f64) -> *mut mps_core::rapier::ffi::WorldHandle {
        world_create(v(0.0, gy, 0.0))
    }

    /// Create a dynamic sphere. Sleeping is off and damping is zeroed by default - otherwise energy would be silently drained and
    /// the conservation assertions would report false failures.
    fn spawn(
        world: *mut mps_core::rapier::ffi::WorldHandle,
        pos: Vec3,
        linvel: Vec3,
        angvel: Vec3,
        radius: f64,
        restitution: f64,
        friction: f64,
    ) -> RigidBodyHandleRaw {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_translation(b, pos);
        rigid_body_builder_set_linvel(b, linvel);
        rigid_body_builder_set_angvel(b, angvel);
        rigid_body_builder_set_can_sleep(b, Bool::FALSE);
        rigid_body_builder_set_linear_damping(b, 0.0);
        let body = world_insert_rigid_body(world, rigid_body_builder_build(b));

        let cb = collider_builder_create_ex(ball(radius));
        collider_builder_set_restitution(cb, restitution);
        collider_builder_set_friction(cb, friction);
        let col = world_insert_collider_with_parent(world, collider_builder_build(cb), body);
        collider_set_restitution_combine_rule(world, col, COMBINE_MAX);
        body
    }

    /// Total linear momentum `Σ m·v`.
    fn momentum(
        world: *mut mps_core::rapier::ffi::WorldHandle,
        bodies: &[RigidBodyHandleRaw],
    ) -> Vec3 {
        let mut p = v(0.0, 0.0, 0.0);
        for &b in bodies {
            let m = rigid_body_get_mass(world, b);
            let vel = rigid_body_get_linvel(world, b);
            p.x += m * vel.x;
            p.y += m * vel.y;
            p.z += m * vel.z;
        }
        p
    }

    /// Total angular momentum `Σ m·(r × v)` (about the world origin).
    ///
    /// Note: this **excludes** spin angular momentum `I·ω`. The tests give every sphere zero `angvel`, so the spin term
    /// is zero; what is asserted is purely orbital angular momentum conservation.
    fn angular_momentum(
        world: *mut mps_core::rapier::ffi::WorldHandle,
        bodies: &[RigidBodyHandleRaw],
    ) -> Vec3 {
        let mut l = v(0.0, 0.0, 0.0);
        for &b in bodies {
            let m = rigid_body_get_mass(world, b);
            let p = rigid_body_get_translation(world, b);
            let vel = rigid_body_get_linvel(world, b);
            // r × (m·v)
            l.x += p.y * m * vel.z - p.z * m * vel.y;
            l.y += p.z * m * vel.x - p.x * m * vel.z;
            l.z += p.x * m * vel.y - p.y * m * vel.x;
        }
        l
    }

    /// Total kinetic energy `Σ ½m|v|²` (excluding rotational energy - all tests use zero `angvel`).
    fn kinetic(
        world: *mut mps_core::rapier::ffi::WorldHandle,
        bodies: &[RigidBodyHandleRaw],
    ) -> f64 {
        let mut ke = 0.0;
        for &b in bodies {
            let m = rigid_body_get_mass(world, b);
            let vel = rigid_body_get_linvel(world, b);
            ke += 0.5 * m * (vel.x * vel.x + vel.y * vel.y + vel.z * vel.z);
        }
        ke
    }

    /// Total mechanical energy `Σ (½m|v|² + m·g·y)`.
    fn mechanical(
        world: *mut mps_core::rapier::ffi::WorldHandle,
        bodies: &[RigidBodyHandleRaw],
        g: f64,
    ) -> f64 {
        let mut e = 0.0;
        for &b in bodies {
            let m = rigid_body_get_mass(world, b);
            let vel = rigid_body_get_linvel(world, b);
            let p = rigid_body_get_translation(world, b);
            e += 0.5 * m * (vel.x * vel.x + vel.y * vel.y + vel.z * vel.z) + m * g * p.y;
        }
        e
    }

    fn rel_err(a: f64, b: f64) -> f64 {
        let d = (a - b).abs();
        let s = a.abs().max(b.abs());
        if s == 0.0 { d } else { d / s }
    }

    // ── 1. Linear momentum ─────────────────────────────────────────────────────────

    /// With no external force, total linear momentum must be conserved.
    ///
    /// This is **the strongest line**: any "force conjured out of nothing", "mass miscalculated" or "inverted velocity update" breaks it.
    /// The tolerance is `1e-10` (no contacts, no gravity, only integration rounding left).
    #[test]
    fn linear_momentum_is_conserved_without_forces() {
        let world = make_zero_g_world();
        let bodies = vec![
            spawn(
                world,
                v(-50.0, 0.0, 0.0),
                v(3.0, 1.0, -2.0),
                v(0.0, 0.0, 0.0),
                0.5,
                0.0,
                0.0,
            ),
            spawn(
                world,
                v(0.0, 50.0, 0.0),
                v(-1.0, 4.0, 0.5),
                v(0.0, 0.0, 0.0),
                0.8,
                0.0,
                0.0,
            ),
            spawn(
                world,
                v(50.0, 0.0, 50.0),
                v(0.0, -2.0, 7.0),
                v(0.0, 0.0, 0.0),
                0.3,
                0.0,
                0.0,
            ),
        ];
        // The three bodies are 50+ units apart with radius ≤0.8, so they never touch.

        let p0 = momentum(world, &bodies);
        for _ in 0..240 {
            world_step(world, DT);
        }
        let p1 = momentum(world, &bodies);

        assert!(
            (p1.x - p0.x).abs() < 1e-10,
            "p.x drift {:.3e} ({:.6} → {:.6})",
            (p1.x - p0.x).abs(),
            p0.x,
            p1.x
        );
        assert!(
            (p1.y - p0.y).abs() < 1e-10,
            "p.y drift {:.3e}",
            (p1.y - p0.y).abs()
        );
        assert!(
            (p1.z - p0.z).abs() < 1e-10,
            "p.z drift {:.3e}",
            (p1.z - p0.z).abs()
        );

        world_destroy(world);
    }

    // ── 2. Angular momentum ───────────────────────────────────────────────────────────

    /// With no external torque, total angular momentum must be conserved.
    ///
    /// Complementary to linear momentum: it catches defects like "wrong lever arm" or "inverted torque sign" - errors that can
    /// leave linear momentum conserved while angular momentum is not.
    #[test]
    fn angular_momentum_is_conserved_without_torques() {
        let world = make_zero_g_world();
        // Every body gets a tangential velocity so the angular momentum is non-zero (otherwise the conservation assertion is vacuous).
        let bodies = vec![
            spawn(
                world,
                v(20.0, 0.0, 0.0),
                v(0.0, 0.0, 5.0),
                v(0.0, 0.0, 0.0),
                0.5,
                0.0,
                0.0,
            ),
            spawn(
                world,
                v(0.0, -30.0, 0.0),
                v(2.0, 0.0, 0.0),
                v(0.0, 0.0, 0.0),
                0.6,
                0.0,
                0.0,
            ),
            spawn(
                world,
                v(0.0, 0.0, -40.0),
                v(0.0, 3.0, 0.0),
                v(0.0, 0.0, 0.0),
                0.4,
                0.0,
                0.0,
            ),
        ];

        let l0 = angular_momentum(world, &bodies);
        assert!(
            l0.x.abs() + l0.y.abs() + l0.z.abs() > 1.0,
            "angular momentum must be significant, otherwise the conservation assertion is vacuous: {l0:?}"
        );

        for _ in 0..240 {
            world_step(world, DT);
        }
        let l1 = angular_momentum(world, &bodies);

        for (name, a, b) in [("Lx", l0.x, l1.x), ("Ly", l0.y, l1.y), ("Lz", l0.z, l1.z)] {
            assert!(
                (b - a).abs() < 1e-9,
                "{name} drift {:.3e} ({a:.6} → {b:.6})",
                (b - a).abs()
            );
        }

        world_destroy(world);
    }

    // ── 3. Mechanical energy of free fall ─────────────────────────────────────────────────

    /// Contact-free free fall: `KE + PE` must be approximately conserved.
    ///
    /// Semi-implicit (symplectic) Euler makes the energy **oscillate within bounds** rather than drift monotonically,
    /// so this asserts "relative drift below 2%" rather than exact equality.
    ///
    /// It catches defects like "gravity applied twice" or "gravity scale ignored".
    #[test]
    fn free_fall_conserves_mechanical_energy() {
        let g = 9.81;
        let world = make_world(-g);
        let bodies = vec![
            spawn(
                world,
                v(0.0, 100.0, 0.0),
                v(0.0, 0.0, 0.0),
                v(0.0, 0.0, 0.0),
                0.5,
                0.0,
                0.0,
            ),
            spawn(
                world,
                v(30.0, 60.0, 0.0),
                v(1.0, 0.0, 0.0),
                v(0.0, 0.0, 0.0),
                0.5,
                0.0,
                0.0,
            ),
        ];

        let e0 = mechanical(world, &bodies, g);
        assert!(
            e0.abs() > 1.0,
            "mechanical energy must be significant: {e0}"
        );

        for _ in 0..120 {
            world_step(world, DT);
        }
        let e1 = mechanical(world, &bodies, g);

        assert!(
            rel_err(e0, e1) < 0.02,
            "mechanical energy drift {:.4}% ({e0:.6} → {e1:.6})",
            rel_err(e0, e1) * 100.0
        );

        world_destroy(world);
    }

    // ── 4. Elastic collision ─────────────────────────────────────────────────────────

    /// Head-on collision with restitution = 1: total kinetic energy must be conserved.
    ///
    /// This pins the **energetics** of the collision impulse. If the impulse formula has a coefficient missing or one too many, momentum may still be
    /// conserved (equal and opposite) while kinetic energy changes - so it complements the momentum test.
    #[test]
    fn elastic_collision_conserves_kinetic_energy() {
        let world = make_zero_g_world();
        // Head-on along the x axis: A on the left moving right, B on the right moving left.
        let bodies = vec![
            spawn(
                world,
                v(-3.0, 0.0, 0.0),
                v(4.0, 0.0, 0.0),
                v(0.0, 0.0, 0.0),
                0.5,
                1.0,
                0.0,
            ),
            spawn(
                world,
                v(3.0, 0.0, 0.0),
                v(-4.0, 0.0, 0.0),
                v(0.0, 0.0, 0.0),
                0.5,
                1.0,
                0.0,
            ),
        ];

        let ke0 = kinetic(world, &bodies);
        let p0 = momentum(world, &bodies);
        assert!(ke0 > 0.0);

        // Step past the collision and a bit further, to be sure the impulse has been applied.
        for _ in 0..180 {
            world_step(world, DT);
        }
        let ke1 = kinetic(world, &bodies);
        let p1 = momentum(world, &bodies);

        // Momentum must be exactly conserved through the collision.
        assert!(
            (p1.x - p0.x).abs() < 1e-9,
            "momentum not conserved across the collision: {:.6} → {:.6}",
            p0.x,
            p1.x
        );
        // Kinetic energy: conserved for a perfectly elastic case (a little solver numerical dissipation is allowed).
        assert!(
            rel_err(ke0, ke1) < 0.05,
            "elastic collision kinetic-energy drift {:.2}% ({ke0:.6} → {ke1:.6})",
            rel_err(ke0, ke1) * 100.0
        );

        world_destroy(world);
    }

    // ── 5. Inelastic collision ───────────────────────────────────────────────────────

    /// Head-on collision with restitution = 0: kinetic energy must **decrease** and must never increase.
    ///
    /// Forms a contrast with the previous line: same collision path, only the restitution changes, and the energy behaviour must reverse.
    /// If both were "conserved", the restitution coefficient would not be taking effect at all.
    #[test]
    fn inelastic_collision_dissipates_energy() {
        let world = make_zero_g_world();
        let bodies = vec![
            spawn(
                world,
                v(-3.0, 0.0, 0.0),
                v(4.0, 0.0, 0.0),
                v(0.0, 0.0, 0.0),
                0.5,
                0.0,
                0.0,
            ),
            spawn(
                world,
                v(3.0, 0.0, 0.0),
                v(-4.0, 0.0, 0.0),
                v(0.0, 0.0, 0.0),
                0.5,
                0.0,
                0.0,
            ),
        ];

        let ke0 = kinetic(world, &bodies);
        let p0 = momentum(world, &bodies);

        let mut prev = ke0;
        for _ in 0..180 {
            world_step(world, DT);
            let ke = kinetic(world, &bodies);
            assert!(
                ke <= prev * 1.001 + 1e-9,
                "kinetic energy must not increase in a perfectly inelastic collision: {prev:.6} → {ke:.6}"
            );
            prev = ke;
        }
        let ke1 = kinetic(world, &bodies);

        // Momentum must still be conserved (inelasticity loses energy, not momentum).
        assert!((p0.x - momentum(world, &bodies).x).abs() < 1e-9);
        // Kinetic energy must drop significantly (perfectly inelastic head-on, equal masses: below half).
        assert!(
            ke1 < ke0 * 0.9,
            "a perfectly inelastic collision should lose significant kinetic energy: {ke0:.6} → {ke1:.6}"
        );

        world_destroy(world);
    }

    // ── 6. Damping ─────────────────────────────────────────────────────────────

    /// Linear damping must make kinetic energy **decrease monotonically**.
    ///
    /// Damping is the mechanism that is "deliberately non-conserving". If it were ignored, energy would be conserved - so this assertion conversely
    /// proves the damping parameter is really wired into the solver.
    #[test]
    fn linear_damping_dissipates_energy_monotonically() {
        let world = make_zero_g_world();
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_translation(b, v(0.0, 0.0, 0.0));
        rigid_body_builder_set_linvel(b, v(10.0, 0.0, 0.0));
        rigid_body_builder_set_can_sleep(b, Bool::FALSE);
        rigid_body_builder_set_linear_damping(b, 2.0);
        let body = world_insert_rigid_body(world, rigid_body_builder_build(b));
        let cb = collider_builder_create_ex(ball(0.5));
        world_insert_collider_with_parent(world, collider_builder_build(cb), body);
        let bodies = vec![body];

        let ke0 = kinetic(world, &bodies);
        let mut prev = ke0;
        for _ in 0..120 {
            world_step(world, DT);
            let ke = kinetic(world, &bodies);
            assert!(
                ke <= prev * 1.000_001 + 1e-12,
                "kinetic energy must not increase with damping: {prev:.6} → {ke:.6}"
            );
            prev = ke;
        }
        assert!(
            prev < ke0 * 0.5,
            "with damping 2.0 the kinetic energy should drop a lot after 2 s: {ke0:.6} → {prev:.6}"
        );

        world_destroy(world);
    }

    // ── 7. Rest under zero gravity ───────────────────────────────────────────────────────

    /// A body with zero gravity, zero initial velocity and no contacts must **not move at all**.
    ///
    /// This looks trivial, but it catches "the solver introduced spurious velocity" (e.g. stale contact caches,
    /// spurious sleep/wake triggers) - another class of drift beyond the `sleep_wake` test batch.
    #[test]
    fn bodies_at_rest_stay_at_rest_in_zero_gravity() {
        let world = make_zero_g_world();
        let bodies = [
            spawn(
                world,
                v(0.0, 0.0, 0.0),
                v(0.0, 0.0, 0.0),
                v(0.0, 0.0, 0.0),
                0.5,
                0.0,
                0.0,
            ),
            spawn(
                world,
                v(20.0, 0.0, 0.0),
                v(0.0, 0.0, 0.0),
                v(0.0, 0.0, 0.0),
                0.5,
                0.0,
                0.0,
            ),
        ];
        let p0: Vec<Vec3> = bodies
            .iter()
            .map(|&b| rigid_body_get_translation(world, b))
            .collect();

        for _ in 0..120 {
            world_step(world, DT);
        }

        for (i, &b) in bodies.iter().enumerate() {
            let p = rigid_body_get_translation(world, b);
            let d = ((p.x - p0[i].x).powi(2) + (p.y - p0[i].y).powi(2) + (p.z - p0[i].z).powi(2))
                .sqrt();
            assert!(d < 1e-9, "resting body #{i} drifted {d:.3e} m");
            let vel = rigid_body_get_linvel(world, b);
            let speed = (vel.x * vel.x + vel.y * vel.y + vel.z * vel.z).sqrt();
            assert!(
                speed < 1e-9,
                "resting body #{i} gained velocity {speed:.3e} m/s"
            );
            // The angular velocity must be zero as well (no external torque).
            let w = rigid_body_get_angvel(world, b);
            assert!(w.x.abs() + w.y.abs() + w.z.abs() < 1e-9);
        }

        world_destroy(world);
    }
    // ── 8. Analytic comparison of SPH density ───────────────────────────────────────────────

    /// The Poly6 kernel's **analytic form** (independent of the implementation, used for comparison):
    ///
    /// ```text
    /// W(r, h) = 315/(64πh⁹) · (h² − r²)³     r < h
    ///           0                             r >= h
    /// ```
    ///
    /// Normalized so that `∫W dV = 1`.
    fn poly6_analytic(r: f64, h: f64) -> f64 {
        if r >= h {
            return 0.0;
        }
        let h2 = h * h;
        let diff = h2 - r * r;
        315.0 / (64.0 * std::f64::consts::PI * h.powi(9)) * diff.powi(3)
    }

    fn sph(position: Vec3, mass: f64) -> mps_core::rapier::ffi::SphParticle {
        mps_core::rapier::ffi::SphParticle {
            position,
            velocity: v(0.0, 0.0, 0.0),
            mass,
            density: 0.0,
            pressure: 0.0,
        }
    }

    /// The SPH density on a simple cubic lattice must equal the **analytic value** `m·[W(0) + 6·W(d)]`.
    ///
    /// ## Why this catches "self-contribution counted twice"
    ///
    /// The first historical defect cited in ROADMAP is exactly SPH self-contribution counted twice. It does not crash, produces no NaN,
    /// it only makes the density **too large** by one `W(0)`.
    ///
    /// Here `h = 1.2·d`, so only `r = 0` (itself) and `r = d` (the 6 face neighbours)
    /// fall inside the kernel radius, and the second-nearest neighbour at `d√2 ≈ 1.414d > h` is outside. **Every term is analytically computable**:
    ///
    /// ```text
    /// ρ = m·[ W(0,h) + 6·W(d,h) ]
    /// ```
    ///
    /// Counting itself once too often → relative deviation `W(0)/(W(0)+6W(d)) ≈ 85%`, which is certainly caught.
    #[test]
    fn sph_lattice_density_matches_the_analytic_sum() {
        let d = 1.0;
        let h = 1.2; // d < h < d·√2, so only itself and the 6 face neighbours are included
        let m = 1.0;

        let mut particles = vec![sph(v(0.0, 0.0, 0.0), m)];
        for axis in 0..3 {
            for sign in [-1.0, 1.0] {
                let mut p = v(0.0, 0.0, 0.0);
                match axis {
                    0 => p.x = sign * d,
                    1 => p.y = sign * d,
                    _ => p.z = sign * d,
                }
                particles.push(sph(p, m));
            }
        }
        // A particle far outside the kernel radius: must contribute nothing to the density (compact support).
        particles.push(sph(v(10.0, 0.0, 0.0), m));

        let mut density = 0.0;
        let ok = mps_core::rapier::fluid::fluid_sph_estimate_density(
            v(0.0, 0.0, 0.0),
            particles.as_ptr(),
            particles.len() as u32,
            h,
            &mut density,
        );
        assert_eq!(ok, Bool::TRUE);

        let expected = m * (poly6_analytic(0.0, h) + 6.0 * poly6_analytic(d, h));
        assert!(
            rel_err(expected, density) < 1e-12,
            "SPH density should equal the analytic value {expected:.10}, got {density:.10} (relative deviation {:.3e})",
            rel_err(expected, density)
        );
    }

    /// Density is **linear** in mass: double every mass and the density must double.
    ///
    /// This catches defects like "mass squared" or "mass not multiplied" - such defects can pass the absolute comparison above
    /// (if it happened to be tested at only one mass) but cannot pass linearity.
    #[test]
    fn sph_density_is_linear_in_mass() {
        let d = 1.0;
        let h = 1.2;
        let make = |m: f64| {
            let mut ps = vec![sph(v(0.0, 0.0, 0.0), m)];
            for axis in 0..3 {
                for sign in [-1.0, 1.0] {
                    let mut p = v(0.0, 0.0, 0.0);
                    match axis {
                        0 => p.x = sign * d,
                        1 => p.y = sign * d,
                        _ => p.z = sign * d,
                    }
                    ps.push(sph(p, m));
                }
            }
            ps
        };
        let eval = |ps: &[mps_core::rapier::ffi::SphParticle]| {
            let mut out = 0.0;
            assert_eq!(
                mps_core::rapier::fluid::fluid_sph_estimate_density(
                    v(0.0, 0.0, 0.0),
                    ps.as_ptr(),
                    ps.len() as u32,
                    h,
                    &mut out,
                ),
                Bool::TRUE
            );
            out
        };

        let one = eval(&make(1.0));
        let two = eval(&make(2.0));
        let half = eval(&make(0.5));
        assert!(
            rel_err(two, 2.0 * one) < 1e-12,
            "doubling the mass did not double the density"
        );
        assert!(
            rel_err(half, 0.5 * one) < 1e-12,
            "halving the mass did not halve the density"
        );
    }

    /// Particles outside the kernel radius must contribute **nothing** (compact support).
    ///
    /// This catches "computing without checking `r >= h`" - that makes `(h²−r²)³` negative or a
    /// wrong large value.
    #[test]
    fn sph_density_has_compact_support() {
        let h = 1.2;
        let near = vec![sph(v(0.0, 0.0, 0.0), 1.0)];
        let mut far = near.clone();
        far.push(sph(v(2.0 * h, 0.0, 0.0), 1.0)); // beyond 2h

        let eval = |ps: &[mps_core::rapier::ffi::SphParticle]| {
            let mut out = 0.0;
            assert_eq!(
                mps_core::rapier::fluid::fluid_sph_estimate_density(
                    v(0.0, 0.0, 0.0),
                    ps.as_ptr(),
                    ps.len() as u32,
                    h,
                    &mut out,
                ),
                Bool::TRUE
            );
            out
        };
        assert_eq!(
            eval(&near),
            eval(&far),
            "particles outside the kernel radius must not contribute density"
        );
    }
}
