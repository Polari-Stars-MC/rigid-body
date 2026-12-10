//! `mps_cosmos::body_reentry` tests.
//!
//! One frozen re-entry temperature step on a live rigid body. There is no
//! ablation, so the mass stays bitwise equal to the mass before the call.
//! The returned temperature matches a direct `reentry_temperature_step`.

#[cfg(test)]
use mps_cosmos::bodies::satellite_builder;
#[cfg(test)]
use mps_cosmos::body_reentry::reentry_temperature;
#[cfg(test)]
use mps_cosmos::{CosmosWorld, CosmosWorldConfig, Vector};
#[cfg(test)]
use mps_formula::spaceflight::thermal::reentry_temperature_step;

#[test]
fn reentry_temperature_keeps_mass_bits_and_matches_temperature_step() {
    let density = 1.0e-4;
    let speed = 7800.0;
    let nose_radius = 0.5;
    let dt = 0.05;
    let area = 1.2;
    let heat_capacity = 500.0;
    let temperature = 0.0;
    let mass = 500.0;

    let mut world = CosmosWorld::new(CosmosWorldConfig::default());
    let handle = world.insert_body(satellite_builder(mass, Vector::ZERO, Vector::ZERO, 1.0));
    let before = world.body_mass(handle).expect("inserted body");
    assert_eq!(before.to_bits(), mass.to_bits());

    let next = reentry_temperature(
        &world,
        handle,
        density,
        speed,
        nose_radius,
        dt,
        area,
        heat_capacity,
        temperature,
    )
    .expect("sample re-entry temperature");

    let after = world.body_mass(handle).expect("body still exists");
    assert_eq!(after.to_bits(), before.to_bits());
    assert_eq!(
        next,
        reentry_temperature_step(
            density,
            speed,
            nose_radius,
            dt,
            area,
            heat_capacity,
            temperature,
        )
        .expect("direct temperature step")
    );
}
