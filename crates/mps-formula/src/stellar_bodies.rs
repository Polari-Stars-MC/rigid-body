//! Turn **nearby stars** into gravity sources: convert the catalogue's physical parameters into a static `CelestialBody` table.
//!
//! # Why `CelestialBodyId` cannot simply be used
//!
//! `CelestialBodyId` is a **closed enum** (10 solar-system bodies) that 179 code sites `match` on.
//! Adding 29 stars would ripple into every one of those `match`es, and the vast majority have no
//! business knowing about Proxima Centauri.
//!
//! So a separate `&'static CelestialBody` table plus a by-name lookup entry point
//! ([`stellar_body`]) is opened here. `CelestialSource` only requires a `&'static CelestialBody`, so
//! once you have one the star can serve as a gravity source.
//!
//! # How GM is computed
//!
//! The catalogue gives **solar-mass multiples**, whereas gravity needs `GM` (m³/s²). Conversion:
//!
//! ```text
//! GM = mass_solar × SUN_GM
//! ```
//!
//! `SUN_GM` is used rather than "mass × G" so that **the whole conversion has a single source of
//! constants** and cannot become internally inconsistent with the solar system because of a
//! different version of `G` — Proxima's gravity and the sun's gravity must be measured with the same
//! ruler.
//!
//! # Radius and J2
//!
//! The radius is `radius_solar × SUN_EQ_RADIUS`. **J2 is always 0**: the rotational flattening of
//! the vast majority of stars has never been measured, and inventing a J2 would turn "stellar
//! flattening" into a fake number that looks precise. `0` means "treat it as a point mass" — an
//! **honest** default, not laziness.
//!
//! # Why `OnceLock` instead of a `static` array literal
//!
//! `CelestialBody` is not `Copy` (it holds `&'static [f64]`, which could be `Copy`, but the data
//! layer is already settled), so a `const fn` returning an array and then assigning element by
//! element does not compile. `OnceLock` constructs the table once on first lookup and is an ordinary
//! reference afterwards — the most suitable shape for globally read-only data such as a "gravity
//! source table".

use crate::celestial_data::{CelestialBody, SUN_EQ_RADIUS, SUN_GM};
use crate::galaxy_data::{NEARBY_STARS, StarSystem};
use std::sync::OnceLock;

/// The whole stellar gravity-source table (constructed on first lookup).
static STELLAR_BODIES: OnceLock<Vec<CelestialBody>> = OnceLock::new();

/// Convert one catalogue record into a gravity source.
///
/// It is public so callers can reuse the same unit conversion for stars **not** in the catalogue
/// (the host's own data, say), instead of each implementing `mass_solar × SUN_GM` again.
pub fn body_from_star(s: &StarSystem) -> CelestialBody {
    let radius = s.radius_solar * SUN_EQ_RADIUS;
    CelestialBody {
        name: s.name,
        // Mass multiple × solar GM: the whole conversion has a single source of constants.
        gm: s.mass_solar * SUN_GM,
        equatorial_radius: radius,
        // Flattening unmeasured. 0 = treat as a sphere (not "measured to be 0").
        flattening: 0.0,
        rotation_rate: rotation_rate_from_period_days(s.rotation_period_days),
        // J2..J6 are all 0: the rotational flattening of most stars is unmeasured, and inventing one would be fake precision.
        j2: 0.0,
        j3: 0.0,
        j4: 0.0,
        j5: 0.0,
        j6: 0.0,
        // No spherical harmonics: stellar multipole moments would need dedicated photometry.
        max_degree: 0,
        c_coeffs: &[],
        s_coeffs: &[],
        ref_radius: radius,
        // Stars have no such thing as an "atmosphere scale height".
        surface_density: 0.0,
        scale_height: 0.0,
        // A star does not receive its own radiation pressure.
        solar_pressure_constant: 0.0,
    }
}

/// Rotation period (days) → angular velocity (rad/s). Invalid input returns `0` (not `NaN`).
pub fn rotation_rate_from_period_days(period_days: f64) -> f64 {
    // !(x > 0.0) rather than x <= 0.0: both comparisons are false for NaN, so only the former also
    // rejects a "NaN period" (the latter lets NaN through). clippy finds it hard to read, but that is
    // **deliberate** here — switching to partial_cmp would take three lines to achieve the same thing.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    if !(period_days > 0.0) || !period_days.is_finite() {
        return 0.0;
    }
    std::f64::consts::TAU / (period_days * 86_400.0)
}

fn table() -> &'static Vec<CelestialBody> {
    STELLAR_BODIES.get_or_init(|| NEARBY_STARS.iter().map(body_from_star).collect())
}

/// Look up a stellar gravity source by name (case-insensitive). `None` = not in the catalogue.
pub fn stellar_body(name: &str) -> Option<&'static CelestialBody> {
    table().iter().find(|b| b.name.eq_ignore_ascii_case(name))
}

/// Look up by catalogue index (same order as [`NEARBY_STARS`]).
pub fn stellar_body_at(index: usize) -> Option<&'static CelestialBody> {
    table().get(index)
}

/// The whole table (same order as [`NEARBY_STARS`]).
pub fn stellar_bodies() -> &'static [CelestialBody] {
    table().as_slice()
}

/// Compile-time check: the sun's GM and radius are positive (the basis of the conversion).
const _: () = {
    assert!(SUN_GM > 0.0);
    assert!(SUN_EQ_RADIUS > 0.0);
};
