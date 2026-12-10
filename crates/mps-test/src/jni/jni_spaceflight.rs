//! JNI surface: the exponential atmosphere-density query.
//!
//! `spaceAtmosphericDensityAtAltitude` forwards the four doubles straight to
//! `space_atmospheric_density_scale_height`. These tests pin the three answers a
//! Java caller depends on: sea level is the reference density, climbing reduces
//! it, and a non-finite altitude comes back as the C function's `NaN`.

fn test_env() -> ljni::JNIEnv<'static> {
    // SAFETY: the entry ignores `_env`; the pointer is never dereferenced.
    unsafe { ljni::JNIEnv::from_raw(std::ptr::NonNull::dangling().as_ptr()).unwrap() }
}

fn class() -> ljni::sys::jclass {
    std::ptr::null_mut()
}

/// Sea-level reference density (kg/m^3) and scale height (m).
const REFERENCE_DENSITY: f64 = 1.225;
const SCALE_HEIGHT: f64 = 7_200.0;

fn density_at(altitude: f64) -> f64 {
    mps::spaceAtmosphericDensityAtAltitude(
        test_env(),
        class(),
        REFERENCE_DENSITY,
        altitude,
        0.0,
        SCALE_HEIGHT,
    )
}

#[test]
fn altitude_zero_returns_the_surface_density() {
    let density = density_at(0.0);
    assert_eq!(
        density.to_bits(),
        REFERENCE_DENSITY.to_bits(),
        "altitude 0 must be the reference density, got {density}"
    );
}

#[test]
fn density_falls_as_altitude_rises() {
    let surface = density_at(0.0);
    let one_scale = density_at(SCALE_HEIGHT);
    let two_scales = density_at(2.0 * SCALE_HEIGHT);

    assert!(
        one_scale < surface,
        "one scale height must be thinner than the surface: {one_scale} vs {surface}"
    );
    assert!(
        two_scales < one_scale,
        "two scale heights must be thinner still: {two_scales} vs {one_scale}"
    );
    assert!(one_scale > 0.0 && two_scales > 0.0);
}

#[test]
fn a_non_finite_altitude_returns_the_failure_value() {
    let density = density_at(f64::NAN);
    assert!(
        density.is_nan(),
        "a non-finite altitude must come back as NaN, got {density}"
    );
}
