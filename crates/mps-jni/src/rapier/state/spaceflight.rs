//! `rapier` / `state` / `spaceflight`: 9 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(double spaceKeplerPeriod(double mu, double semi_major_axis) { sf::space_kepler_period(mu, semi_major_axis) });

jni!(double spaceKeplerSemiMajorAxis(double mu, double period) { sf::space_kepler_semi_major_axis(mu, period) });

jni!(boolean spaceHohmannTransfer(double mu, double radius1, double radius2, long out_transfer) {
    sf::space_hohmann_transfer(mu, radius1, radius2, pm::<HohmannTransfer>(out_transfer)).0 as jbyte
});

jni!(boolean spaceAtmosphericDragAcceleration(double vx, double vy, double vz, double avx, double avy, double avz, double density, double drag_coefficient, double area, double mass, long out_acceleration) {
    sf::space_atmospheric_drag_acceleration(v3(vx, vy, vz), v3(avx, avy, avz), density, drag_coefficient, area, mass, pm::<Vec3>(out_acceleration)).0 as jbyte
});

jni!(boolean spaceTriadAttitude(double b1x, double b1y, double b1z, double b2x, double b2y, double b2z, double r1x, double r1y, double r1z, double r2x, double r2y, double r2z, long out_attitude) {
    sf::space_triad_attitude(v3(b1x, b1y, b1z), v3(b2x, b2y, b2z), v3(r1x, r1y, r1z), v3(r2x, r2y, r2z), pm::<Quat>(out_attitude)).0 as jbyte
});

jni!(boolean spaceQuaternionDerivative(double qi, double qj, double qk, double qw, double wx, double wy, double wz, long out_derivative) {
    sf::space_quaternion_derivative(qt(qi, qj, qk, qw), v3(wx, wy, wz), pm::<QuaternionDerivative>(out_derivative)).0 as jbyte
});

jni!(double spaceEkfGainScalar(double covariance, double measurement_jacobian, double measurement_noise) {
    sf::space_ekf_gain_scalar(covariance, measurement_jacobian, measurement_noise)
});

// Exponential scale-height density. The four doubles are exactly the C ABI's
// arguments; a rejected input comes back as the C function's NaN, not as the
// JNI double default.
jni!(double spaceAtmosphericDensityAtAltitude(double reference_density, double altitude, double reference_altitude, double scale_height) {
    sf::space_atmospheric_density_scale_height(reference_density, altitude, reference_altitude, scale_height)
});

// Spherically symmetric inverse-square gravity at geometric altitude.
// The formula stays in `gravity_at_altitude`; a rejected input comes back as
// NaN, the same failure value the other f64 entries in this file return.
jni!(double spaceGravityAtAltitude(double surface_gravity, double radius, double altitude) {
    match mps_formula::spaceflight::gravity_at_altitude(surface_gravity, radius, altitude) {
        Some(gravity) => gravity,
        None => f64::NAN,
    }
});
