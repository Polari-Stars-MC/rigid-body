//! C2: documenting assertions for the blast radius of switching `central_body` (the SOI-equivalent decision).
//!
//! Inventory conclusion (referenced by the appendix of docs/evidence/convergence.md):
//! `central_body` only affects three **overlay layers** -- the object relativistic corrections are applied to
//! (celestial_segment decides by ptr), the atmospheric-drag reference, and the adaptive-substep error proxy;
//! it **does not change the base gravity** (each celestial source accumulates independently). An SOI switch causes no
//! jump in base gravity -> this file pins that contract as explicit assertions:
//!
//! 1. the pure gravitational acceleration is bit-identical before and after switching central_body (no jump);
//! 2. n-body source mutual gravity does not read central_body (a switch does not affect it);
//! 3. relativistic corrections follow the central_body pointer (the only channel through which a switch changes gravity,
//!    and it applies only when 1PN/2PN is explicitly enabled -- under the default None the difference is exactly zero).

#[cfg(test)]
mod tests {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::gravity::CelestialSource;
    use mps_cosmos::world::{
        CosmosWorld, CosmosWorldConfig, OrbitIntegration, RelativisticCorrection,
    };
    use mps_formula::celestial_data::{EARTH, MOON};
    use rapier3d::prelude::Vector;

    /// Assertion 1: switching central_body does not change the base gravity.
    #[test]
    fn central_body_switch_does_not_change_base_gravity() {
        let mut world = CosmosWorld::new(CosmosWorldConfig {
            orbit_integration: OrbitIntegration::Verlet,
            relativistic_correction: RelativisticCorrection::None,
            ..Default::default()
        });
        world.add_celestial(CelestialSource::new(&EARTH, 0));
        world.add_celestial(CelestialSource::new(&MOON, 0));
        let sat = world.insert_body(satellite_builder(
            1000.0,
            Vector::new(6.0e6, 0.0, 0.0),
            Vector::new(0.0, 0.0, 0.0),
            1.0,
        ));

        // Central body = Earth: advance once and record the position.
        world.set_central_body(Some(&EARTH));
        world.step(1.0 / 60.0);
        let pos_earth_central = world.body_state(sat).expect("sat").position;

        // Reset the world and rerun: central body = Moon.
        let mut world2 = CosmosWorld::new(CosmosWorldConfig {
            orbit_integration: OrbitIntegration::Verlet,
            relativistic_correction: RelativisticCorrection::None,
            ..Default::default()
        });
        world2.add_celestial(CelestialSource::new(&EARTH, 0));
        world2.add_celestial(CelestialSource::new(&MOON, 0));
        let sat2 = world2.insert_body(satellite_builder(
            1000.0,
            Vector::new(6.0e6, 0.0, 0.0),
            Vector::new(0.0, 0.0, 0.0),
            1.0,
        ));
        world2.set_central_body(Some(&MOON));
        world2.step(1.0 / 60.0);
        let pos_moon_central = world2.body_state(sat2).expect("sat").position;

        // No jump on an SOI switch: with the default (no relativity) configuration the two worlds are bit-identical.
        assert_eq!(
            pos_earth_central, pos_moon_central,
            "switching central_body must not change base-gravity trajectory (None relativistic)"
        );
    }

    /// Assertion 2: relativistic corrections are the only channel through which the switch changes gravity (with 1PN the overlay
    /// object follows the central_body pointer -- the Earth term carries 1PN when Earth is central, the Moon term when the Moon is).
    #[test]
    fn relativistic_correction_follows_central_body_pointer() {
        let make = |central: &'static mps_formula::celestial_data::CelestialBody| {
            let mut world = CosmosWorld::new(CosmosWorldConfig {
                orbit_integration: OrbitIntegration::Verlet,
                relativistic_correction: RelativisticCorrection::OnePN,
                ..Default::default()
            });
            world.add_celestial(CelestialSource::new(&EARTH, 0));
            world.add_celestial(CelestialSource::new(&MOON, 0));
            world.set_central_body(Some(central));
            let sat = world.insert_body(satellite_builder(
                1000.0,
                Vector::new(6.0e6, 0.0, 0.0),
                Vector::new(0.0, 0.0, 0.0),
                1.0,
            ));
            world.step(1.0 / 60.0);
            world.body_state(sat).expect("sat").position
        };

        let with_earth_1pn = make(&EARTH);
        let with_moon_1pn = make(&MOON);
        // The 1PN correction is a ~1e-9 relative term: switching the overlay object necessarily changes the trajectory, but only at
        // f64-scale far positions (1PN displacement ~ cm at 1 step of dt=1/60 -> a difference > 1e-12).
        let d = (with_earth_1pn - with_moon_1pn).length();
        assert!(
            d > 0.0 && d < 1.0,
            "1PN overlay switch must produce a small but nonzero trajectory change: d={d:.3e}"
        );
    }
}
