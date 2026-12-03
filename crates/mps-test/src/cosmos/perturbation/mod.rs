//! `mps_cosmos::perturbation` tests -- migrated from `crates/mps-cosmos/src/perturbation.rs`.

#[cfg(test)]
use mps_cosmos::perturbation::{
    atmosphere_density_at, atmospheric_drag_force, eclipse_attenuation, solar_pressure_force,
    tidal_torque,
};
#[cfg(test)]
use mps_formula::celestial_data::{AU, CelestialBodyId, SUN_EQ_RADIUS, get_celestial_body};
#[cfg(test)]
use rapier3d::prelude::Vector;

#[test]
fn drag_opposes_velocity_and_scales_with_speed_squared() {
    let v = Vector::new(7800.0, 0.0, 0.0); // typical low-orbit speed
    let f1 = atmospheric_drag_force(v, Vector::ZERO, 1e-12, 2.2, 10.0, 1000.0)
        .expect("valid drag input");
    // The drag direction should oppose the velocity
    assert!(f1.x < 0.0);
    // double the velocity -> four times the drag
    let f2 = atmospheric_drag_force(2.0 * v, Vector::ZERO, 1e-12, 2.2, 10.0, 1000.0)
        .expect("valid drag input");
    assert!((f2.x / f1.x - 4.0).abs() < 1e-9);
}

#[test]
fn earth_atmosphere_density_decays_with_altitude() {
    let earth = get_celestial_body(CelestialBodyId::Earth);
    let rho0 = atmosphere_density_at(earth, 0.0);
    let rho1 = atmosphere_density_at(earth, earth.scale_height);
    assert!(rho0 > 0.0);
    assert!((rho0 / rho1 - std::f64::consts::E).abs() < 1e-9); // one scale height up -> 1/e
}

#[test]
fn solar_pressure_falls_off_inverse_square_at_au() {
    let sun_dir = Vector::new(-1.0, 0.0, 0.0); // pointing at the sun
    let f_at_au = solar_pressure_force(Vector::new(AU, 0.0, 0.0), sun_dir, 1.0, 1.0, AU);
    let f_at_2au = solar_pressure_force(Vector::new(2.0 * AU, 0.0, 0.0), sun_dir, 1.0, 1.0, AU);
    assert!((f_at_au.length() / f_at_2au.length() - 4.0).abs() < 1e-9);
    // The direction points along +x (away from the sun is the positive SRP direction, -sun_dir = +x)
    assert!(f_at_au.x > 0.0);
}

/// Eclipse attenuation pure function: the occluder is at the origin and the sun on the +x axis. A lit body on the axis behind the occluder -> umbra factor 0.
#[test]
fn eclipse_umbra_factor_is_zero() {
    let occ_r = 6.371e6; // Earth radius
    let sun_r = SUN_EQ_RADIUS; // ~6.957e8
    let d_sun = 1.496e11; // 1 AU
    let sun_pos = Vector::new(d_sun, 0.0, 0.0);
    // The lit body is on the axis 1e8 m directly behind the occluder (origin): axial x>0 and lateral d_perp ~ 0 -> umbra.
    let pos = Vector::new(-1.0e8, 0.0, 0.0);
    let att = eclipse_attenuation(pos, sun_pos, occ_r, sun_r);
    assert!((att - 0.0).abs() < 1e-12, "umbra att={att}");
}

/// Inside the penumbra: the lateral offset lies between the umbra edge and the penumbra edge -> factor in (0,1).
#[test]
fn eclipse_penumbra_factor_between_zero_and_one() {
    let occ_r = 6.371e6;
    let sun_r = SUN_EQ_RADIUS;
    let d_sun = 1.496e11;
    let sun_pos = Vector::new(d_sun, 0.0, 0.0);
    let x = 1.0e9; // 1e9 m behind the occluder (still near the axis, far short of the umbra tip at ~1.4e9)
    let r_umbra = occ_r + (occ_r - sun_r) * x / d_sun;
    let r_pen = occ_r + (occ_r + sun_r) * x / d_sun;
    let d_perp = 0.5 * (r_umbra + r_pen); // the middle of the penumbra
    let pos = Vector::new(-x, d_perp, 0.0);
    let att = eclipse_attenuation(pos, sun_pos, occ_r, sun_r);
    assert!(att > 0.0 && att < 1.0, "penumbra att={att} (want 0<att<1)");
    // Lateral offset out to the penumbra edge (just at first contact) -> the factor approaches 1.
    let pos_out = Vector::new(-x, r_pen * 1.001, 0.0);
    let att_out = eclipse_attenuation(pos_out, sun_pos, occ_r, sun_r);
    assert!(
        (att_out - 1.0).abs() < 1e-9,
        "outside penumbra att={att_out}"
    );
}

/// No occlusion / defaults: the lit body is on the same side as the sun (x<=0) -> factor 1; a zero-radius occluder -> factor 1.
#[test]
fn eclipse_no_occlusion_factor_is_one() {
    let sun_pos = Vector::new(1.496e11, 0.0, 0.0);
    // The lit body is between the sun and the occluder (axial x<=0) -> no shadow.
    let pos_between = Vector::new(0.5e11, 1.0e7, 0.0);
    assert!(
        (eclipse_attenuation(pos_between, sun_pos, 6.371e6, SUN_EQ_RADIUS) - 1.0).abs() < 1e-12
    );
    // Zero-radius occluder -> degenerate return of 1.
    let pos_behind = Vector::new(-1.0e8, 0.0, 0.0);
    assert!((eclipse_attenuation(pos_behind, sun_pos, 0.0, SUN_EQ_RADIUS) - 1.0).abs() < 1e-12);
}

/// Hut (1981) equilibrium-tide torque formula check: the direction is along the orbital normal and the sign (n - omega_parallel) drives spin synchronisation.
#[test]
fn tidal_torque_drives_spin_toward_synchronous() {
    let earth = get_celestial_body(CelestialBodyId::Earth);
    let gm = earth.gm;
    let a = 7.0e6_f64; // low-Earth circular orbit radius
    // Circular orbit: position +x, velocity +y (counter-clockwise, normal +z).
    let pos = Vector::new(a, 0.0, 0.0);
    let v = (gm / a).sqrt();
    let vel = Vector::new(0.0, v, 0.0);
    let n = (gm / a.powi(3)).sqrt();
    let k2 = 0.299_f64;
    let q = 12.0_f64;
    let r_sat = 1.0e3_f64; // 1 km satellite

    // Subsynchronous: the spin along +z is only half of n -> the torque should be along +z (accelerating toward synchronisation).
    let spin_slow = Vector::new(0.0, 0.0, 0.5 * n);
    let tau_slow = tidal_torque(
        pos,
        vel,
        spin_slow,
        gm,
        earth.equatorial_radius,
        r_sat,
        k2,
        q,
    );
    assert!(
        tau_slow.z > 0.0,
        "sub-synchronous torque must speed up spin, got {:?}",
        tau_slow
    );
    assert!(
        tau_slow.x.abs() < 1e-12 && tau_slow.y.abs() < 1e-12,
        "torque axial only"
    );

    // Supersynchronous: spin = 2n -> the torque should be along -z (decelerating).
    let spin_fast = Vector::new(0.0, 0.0, 2.0 * n);
    let tau_fast = tidal_torque(
        pos,
        vel,
        spin_fast,
        gm,
        earth.equatorial_radius,
        r_sat,
        k2,
        q,
    );
    assert!(
        tau_fast.z < 0.0,
        "super-synchronous torque must slow spin, got {:?}",
        tau_fast
    );

    // Synchronous: spin = n -> the torque is zero (equilibrium-tide locking).
    let spin_sync = Vector::new(0.0, 0.0, n);
    let tau_sync = tidal_torque(
        pos,
        vel,
        spin_sync,
        gm,
        earth.equatorial_radius,
        r_sat,
        k2,
        q,
    );
    let tau_sync_mag =
        (tau_sync.x * tau_sync.x + tau_sync.y * tau_sync.y + tau_sync.z * tau_sync.z).sqrt();
    assert!(
        tau_sync_mag < 1e-12,
        "synchronous → zero torque, got {:?}",
        tau_sync
    );

    // Strength scaling: R^5; double the radius -> 32x the torque.
    let tau_r1 = tidal_torque(
        pos,
        vel,
        spin_slow,
        gm,
        earth.equatorial_radius,
        r_sat,
        k2,
        q,
    );
    let tau_r2 = tidal_torque(
        pos,
        vel,
        spin_slow,
        gm,
        earth.equatorial_radius,
        2.0 * r_sat,
        k2,
        q,
    );
    assert!(
        (tau_r2.z / tau_r1.z - 32.0).abs() < 1e-9,
        "R^5 scaling, got {}",
        tau_r2.z / tau_r1.z
    );

    // Invalid input -> zero.
    assert_eq!(
        tidal_torque(pos, vel, spin_slow, gm, earth.equatorial_radius, 0.0, k2, q),
        Vector::ZERO
    );
    assert_eq!(
        tidal_torque(
            pos,
            vel,
            spin_slow,
            gm,
            earth.equatorial_radius,
            r_sat,
            k2,
            0.0
        ),
        Vector::ZERO
    );
}
