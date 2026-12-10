//! `mps_cosmos::orbit` tests -- migrated from `crates/mps-cosmos/src/orbit.rs`.

#[cfg(test)]
use mps_cosmos::orbit::{
    BodyState, angular_momentum_of, elements_of, energy_of, hohmann_departure_velocity,
};
#[cfg(test)]
use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
#[cfg(test)]
use mps_formula::spaceflight::{elements_to_state, hohmann_transfer, kepler_period};
#[cfg(test)]
use rapier3d::prelude::Vector;

#[test]
fn elements_round_trip_with_central_body() {
    let earth = get_celestial_body(CelestialBodyId::Earth);
    let gm = earth.gm;
    let elements = mps_formula::ffi::OrbitalElements {
        semi_major_axis: 7_000_000.0,
        eccentricity: 0.05,
        inclination: 0.3,
        raan: 0.4,
        argument_of_periapsis: 0.5,
        true_anomaly: 0.6,
    };
    let state_ffi = elements_to_state(elements, gm).expect("convert elements");
    let state = BodyState::new(
        Vector::new(
            state_ffi.position.x,
            state_ffi.position.y,
            state_ffi.position.z,
        ),
        Vector::new(
            state_ffi.velocity.x,
            state_ffi.velocity.y,
            state_ffi.velocity.z,
        ),
    );
    let out = elements_of(state, gm).expect("recover elements");
    assert!((out.semi_major_axis - elements.semi_major_axis).abs() < 1.0);
    assert!((out.eccentricity - elements.eccentricity).abs() < 1e-9);
}

#[test]
fn circular_orbit_energy_and_period() {
    let earth = get_celestial_body(CelestialBodyId::Earth);
    let gm = earth.gm;
    let r = 7_000_000.0;
    let v = (gm / r).sqrt(); // circular-orbit speed
    let state = BodyState::new(Vector::new(r, 0.0, 0.0), Vector::new(0.0, v, 0.0));
    let e = energy_of(state, gm);
    let expected_e = -gm / (2.0 * r); // specific orbital energy of a circular orbit
    assert!((e - expected_e).abs() / expected_e.abs() < 1e-9);
    let h = angular_momentum_of(state);
    // angular momentum magnitude = r * v
    assert!((h.length() - r * v).abs() / (r * v) < 1e-9);
    // consistent with Kepler's third law
    let expected_period = kepler_period(gm, r).expect("period");
    let measured_period = 2.0 * std::f64::consts::PI * r / v;
    assert!((measured_period - expected_period).abs() / expected_period < 1e-9);
}

#[test]
fn hohmann_leo_to_geo_departure_matches_formula() {
    // Classic Earth LEO (400 km) to GEO radii. GM is the test's own constant.
    let mu = 3.986004418e14;
    let r1 = 6_771_000.0;
    let r2 = 42_164_000.0;
    let transfer = hohmann_transfer(mu, r1, r2).expect("hohmann");
    let circular = (mu / r1).sqrt();
    let velocity = Vector::new(0.0, circular, 0.0);

    let next = hohmann_departure_velocity(mu, r1, r2, velocity).expect("departure");
    let expected = velocity + velocity.normalize() * transfer.delta_v1;
    assert!((next - expected).length() < 1e-6);
    assert!((next.length() - (circular + transfer.delta_v1)).abs() < 1e-6);

    assert!(hohmann_departure_velocity(mu, r1, r2, Vector::new(0.0, 0.0, 0.0)).is_none());

    use mps_cosmos::ffi::cosmos_hohmann_departure_velocity;
    use mps_formula::error::{ERR_INVALID_ARGUMENT, ERR_OK, clear_error, error_code};
    use mps_formula::ffi::Vec3;

    let mut out = Vec3::default();
    clear_error();
    let status = cosmos_hohmann_departure_velocity(
        mu,
        r1,
        r2,
        Vec3 {
            x: 0.0,
            y: circular,
            z: 0.0,
        },
        &mut out,
    );
    assert_eq!(status, ERR_OK);
    assert_eq!(error_code(), ERR_OK);
    assert!((out.y - next.y).abs() < 1e-6);
    assert!(out.x.abs() < 1e-6 && out.z.abs() < 1e-6);

    let stale = out;
    clear_error();
    let failed = cosmos_hohmann_departure_velocity(
        mu,
        r1,
        r2,
        Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        },
        &mut out,
    );
    assert_eq!(failed, ERR_INVALID_ARGUMENT);
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
    assert_eq!(out.x, stale.x);
    assert_eq!(out.y, stale.y);
    assert_eq!(out.z, stale.z);
}
