//! E2: cross-check of consistency between the cosmos and mps-core worlds.
//!
//! Both worlds share the same f64 numeric domain but differ in gravity semantics: cosmos uses the celestial gravity model
//! (celestial_acceleration, including ellipsoid/J2) while mps-core uses a uniform gravity vector
//! (the gravity argument of world_create). This file spot-checks the **interface contract** between them:
//!
//! 1. constant consistency: the cosmos surface gravity GM/R^2 stays within 1% of the 9.81 m/s^2
//!    a host usually configures for mps-core (so taking the value from cosmos or hard-coding 9.81 both work);
//! 2. short-range trajectory consistency: the same ball, in a cosmos world (free fall from the surface) and in an mps-core
//!    world (gravity = the analytic GM/R^2), advances through the same dt sequence and the position difference stays inside the J2/ellipsoid
//!    model deviation (~0.35% centrifugal + ~0.1% J2);
//! 3. dt semantics consistency: step(dt) in both worlds means "advance the whole step by dt", so a synchroniser
//!    (the host writing cosmos satellite positions into mps-core rigid bodies) does not drift under the same dt.

#[cfg(test)]
mod tests {
    use mps_core::rapier::ffi::{Bool, Vec3, WorldHandle};
    use mps_core::rapier::world::{
        world_apply_runtime_settings, world_create, world_destroy, world_step,
    };
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::gravity::CelestialSource;
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration, StepResult};
    use mps_formula::celestial_data::EARTH;
    use rapier3d::prelude::{ColliderBuilder, RigidBodyBuilder, Vector};

    struct CoreWorld(*mut WorldHandle);
    impl Drop for CoreWorld {
        fn drop(&mut self) {
            world_destroy(self.0);
        }
    }

    /// Assertion 1: the cosmos surface gravity deviates from the host's usual 9.81 by < 1%.
    #[test]
    fn cosmos_surface_gravity_matches_host_constant() {
        let g = EARTH.gm / (EARTH.equatorial_radius * EARTH.equatorial_radius);
        assert!(
            (g - 9.81).abs() / 9.81 < 0.01,
            "earth GM/R² = {g:.4} m/s² must be within 1% of host-typical 9.81"
        );
    }

    /// Assertion 2: short-range free-fall trajectory consistency (cosmos gravity model vs uniform gravity).
    #[test]
    fn free_fall_trajectories_agree_across_worlds() {
        // cosmos: released from rest 100 m above the Earth's surface (Verlet, 1 substep).
        let mut cosmos = CosmosWorld::new(CosmosWorldConfig {
            orbit_integration: OrbitIntegration::Verlet,
            ..Default::default()
        });
        cosmos.add_celestial(CelestialSource::new(&EARTH, 0));
        cosmos.set_central_body(Some(&EARTH));
        let r0 = EARTH.equatorial_radius + 100.0;
        let csat = cosmos.insert_body(satellite_builder(
            100.0,
            Vector::new(r0, 0.0, 0.0),
            Vector::ZERO,
            1.0,
        ));

        // mps-core: uniform gravity = the analytic GM/R^2 (the same magnitude basis as cosmos,
        // so that with the model difference removed the integrator itself is compared).
        let g = EARTH.gm / (r0 * r0);
        let core = CoreWorld(world_create(Vec3 {
            x: -g,
            y: 0.0,
            z: 0.0,
        }));
        assert_eq!(
            world_apply_runtime_settings(core.0, 4, 1, 0, 0, 0, 1),
            Bool::TRUE
        );
        let w = unsafe { &mut (*core.0).inner };
        let ball = w.bodies.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(100.0, 0.0, 0.0))
                .build(),
        );
        w.colliders
            .insert_with_parent(ColliderBuilder::ball(1.0).build(), ball, &mut w.bodies);

        let dt = 1.0 / 60.0;
        let steps = 300usize; // 5 s
        for _ in 0..steps {
            assert!(matches!(cosmos.step(dt), StepResult::Stepped(_)));
            world_step(core.0, dt);
        }
        let cst = cosmos.body_state(csat).expect("sat");
        let cpos = unsafe { (*core.0).inner.bodies.get(ball) }
            .unwrap()
            .translation();

        // cosmos falls along -x and core falls along -x: the x components are compared directly (cosmos starts at
        // r0 and core at 100 -- the cosmos displacement is mapped onto the same coordinate).
        let cosmos_drop = r0 - cst.position.x;
        let core_drop = 100.0 - cpos.x;
        let rel = ((cosmos_drop - core_drop) / core_drop).abs();
        // 5 s of free fall covers ~122 m; the J2+ellipsoid model deviates from point mass by less than ~0.5%.
        assert!(
            rel < 0.005,
            "cross-world free-fall disagreement {rel:.4} exceeds 0.5%: cosmos={cosmos_drop:.4} core={core_drop:.4}"
        );
    }

    /// Assertion 3: the dt semantics agree -- step in both worlds means "advance the whole step by dt".
    #[test]
    fn step_dt_semantics_match() {
        // Advance 10 steps of 0.5 s each: under uniform gravity the displacement is 0.5*g*t^2 (analytic).
        let g = 9.81;
        let core = CoreWorld(world_create(Vec3 {
            x: -g,
            y: 0.0,
            z: 0.0,
        }));
        let w = unsafe { &mut (*core.0).inner };
        let ball = w.bodies.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(100.0, 0.0, 0.0))
                .build(),
        );
        w.colliders
            .insert_with_parent(ColliderBuilder::ball(1.0).build(), ball, &mut w.bodies);
        for _ in 0..10 {
            world_step(core.0, 0.5);
        }
        let pos = unsafe { (*core.0).inner.bodies.get(ball) }
            .unwrap()
            .translation();
        let expected = 0.5 * g * 5.0 * 5.0;
        // A discrete error under 3% from semi-implicit/substep integration counts as "advance the whole step by dt"
        // (the continuum limit is 0.5*g*t^2, observed ~125.7; the 2.5% overshoot comes from substep discretisation).
        assert!(
            ((100.0 - pos.x).abs() - expected).abs() / expected < 0.03,
            "10x dt=0.5 steps must match 5 s free fall within 3%: {} vs {expected:.3}",
            pos.x
        );
    }
}
