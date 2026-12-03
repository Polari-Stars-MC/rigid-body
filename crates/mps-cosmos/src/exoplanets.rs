//! Build planet frames **inside star systems** from the built-in exoplanet data.
//!
//! # Why this layer is needed
//!
//! `mps_formula::exoplanets` is pure data (11 planets, 3 systems). Turning them into something in the world needs
//! `Planet` frames. Same division of labour as `galaxy.rs`: the data lives in `mps-formula`, the frames in
//! `mps-cosmos`.
//!
//! # Three kinds of quantity this documentation has to keep apart
//!
//! Building a frame needs a 3-D position, while the observations only give three orbital elements. So "measured" and
//! "conventional" have to be written apart clearly, otherwise a convention turns into what others believe is a measurement:
//!
//! | quantity | status | source |
//! | --- | --- | --- |
//! | semi-major axis `a` | **measured** | transit period + stellar mass (inverted from `4π²a³/T²`) |
//! | eccentricity `e` | **measured** (transit systems) / estimated (RV systems) | transit timing / RV fit |
//! | inclination `i` | **measured** - but relative to the **line of sight**, not to some reference plane | transit depth and duration |
//! | longitude of ascending node `Ω` | **not measured** | the transit method is insensitive to `Ω` (symmetry) |
//! | argument of periapsis `ω` | **not measured** | as above |
//! | true anomaly `ν` | **not measured** | needs an epoch and a phase, which this data layer does not have |
//!
//! So [`orbit_state`] takes `Ω`, `ω` and `ν` to be **0** throughout, which is a **convention**, not data.
//!
//! # What this convention means (and what it does not)
//!
//! Taking `Ω = ω = ν = 0` means:
//!
//! - **correct**: each planet's distance to its star, `a(1−e)` (periapsis) - that is computed from the formulae, not invented;
//! - **correct**: the inclination of the orbital plane relative to the line of sight - that is a measured value;
//! - **conventional**: the **azimuth** of the orbital plane about the line of sight (`Ω`), and the planet's **position** on its orbit (`ν`).
//!
//! Consequence: every planet starts at **periapsis** with the same azimuth about the line of sight - in the frame tree they line up
//! "on the same side, facing inwards". That is not a physical fact, it is the direct consequence of having no phase data.
//! When different phases are wanted, supply them with [`build_exoplanet_systems_with_phase`].
//!
//! # What it does not do
//!
//! - **No moons**: not a single exoplanet moon has been confirmed so far.
//! - **No atmosphere or climate**: `equilibrium_temperature_k` is the equilibrium temperature, not the surface temperature.
//! - **`mass_earth: None` is not treated as 0**: a planet with unknown mass gets **no gravity source**
//!   (registering a zero-mass source is the same as none, while registering a guessed value would silently change the dynamics).

use crate::frames::{FrameId, FrameLevel};
use crate::offset::Offset;
use crate::world::CosmosWorld;
use mps_formula::exoplanets::{EXOPLANETS, Exoplanet, exoplanets_of};
use mps_formula::ffi::OrbitalElements;
use mps_formula::spaceflight::kepler::elements_to_state;
use rapier3d::prelude::Vector;
use std::collections::BTreeMap;

/// The exoplanet frames that were built.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ExoplanetFrames {
    /// Planet name -> `Planet` frame.
    pub planets: Vec<(&'static str, FrameId)>,
    /// Host star name -> its planet count (to check that they were all built).
    pub per_host: BTreeMap<&'static str, usize>,
}

impl ExoplanetFrames {
    /// Look up a frame by planet name.
    pub fn planet(&self, name: &str) -> Option<FrameId> {
        self.planets
            .iter()
            .find(|(n, _)| n.eq_ignore_ascii_case(name))
            .map(|(_, f)| *f)
    }

    /// Number of planets of a star.
    pub fn count_of(&self, host: &str) -> usize {
        self.per_host
            .iter()
            .find(|(h, _)| h.eq_ignore_ascii_case(host))
            .map_or(0, |(_, n)| *n)
    }
}

/// The **star-centred state vector** of an exoplanet at a given phase (m, m/s).
///
/// `phase_rad` is the true anomaly (radians). `Ω` and `ω` are always 0 - see "three kinds of quantity" in the module docs.
///
/// `host_gm` is the host star's `GM`; passing `None` uses the value implied by the planet's elements ([`Exoplanet::implied_host_gm`]),
/// in which case the velocity is self-consistent with the distance but is **not** an independent measurement.
pub fn orbit_state(
    planet: &Exoplanet,
    phase_rad: f64,
    host_gm: Option<f64>,
) -> Option<(Vector, Vector)> {
    let mu = host_gm.or_else(|| planet.implied_host_gm())?;
    let elements = OrbitalElements {
        semi_major_axis: planet.semi_major_axis_meters(),
        eccentricity: planet.eccentricity,
        inclination: planet.inclination_deg.to_radians(),
        // **Convention**: not measured, taken as 0.
        raan: 0.0,
        argument_of_periapsis: 0.0,
        true_anomaly: phase_rad,
    };
    let st = elements_to_state(elements, mu)?;
    Some((
        Vector::new(st.position.x, st.position.y, st.position.z),
        Vector::new(st.velocity.x, st.velocity.y, st.velocity.z),
    ))
}

/// Build the whole exoplanet table into `world` (all of them starting at periapsis).
///
/// `stars` is the return value of [`crate::galaxy::build_nearby_stars`]; this module only hangs frames under star frames that **exist
/// inside it**. Entries whose host star cannot be found are skipped (and the gap shows up in the return value).
///
/// Append semantics: the world is not cleared.
pub fn build_exoplanet_systems(
    world: &mut CosmosWorld,
    stars: &crate::galaxy::StellarFrames,
) -> ExoplanetFrames {
    build_exoplanet_systems_with_phase(world, stars, |_| 0.0)
}

/// As above, but each planet's **true anomaly** is given by `phase` (radians).
///
/// Phase is a **not measured** quantity (see the module docs). Use this when the planets should be spread over different orbital positions -
/// note that this is only "picking one of several equivalent options", not data.
pub fn build_exoplanet_systems_with_phase(
    world: &mut CosmosWorld,
    stars: &crate::galaxy::StellarFrames,
    phase: impl Fn(&Exoplanet) -> f64,
) -> ExoplanetFrames {
    let mut planets: Vec<(&'static str, FrameId)> = Vec::with_capacity(EXOPLANETS.len());
    let mut per_host: BTreeMap<&'static str, usize> = BTreeMap::new();

    for p in EXOPLANETS {
        // The host star frame has to exist - otherwise the planet would be hung in the wrong coordinate system.
        let Some(star_frame) = stars.star(p.host_name) else {
            continue;
        };
        let Some((pos, _vel)) = orbit_state(p, phase(p), None) else {
            // Degenerate elements: skip rather than insert an origin. A planet sitting at the stellar centre would make gravity evaluate to 1/0.
            continue;
        };
        let frame = world.frames_mut().graph_mut().add_child_leveled(
            star_frame,
            Offset::from_vector(pos),
            // Planetary obliquity is **not measured** (the obliquity of only a handful of exoplanets has been determined so far,
            // and this data layer has no such field) -> identity quaternion.
            None,
            // The rotation rate is likewise unmeasured -> 0.
            Vector::ZERO,
            FrameLevel::Planet,
        );
        let Ok(frame) = frame else {
            continue;
        };
        world.frames_mut().graph_mut().set_name(frame, Some(p.name));
        planets.push((p.name, frame));
        *per_host.entry(p.host_name).or_insert(0) += 1;
    }

    ExoplanetFrames { planets, per_host }
}

/// Register exoplanets as **gravity sources** (those with an unknown `mass_earth` are skipped).
///
/// Returns how many were registered.
///
/// # Why an unknown mass is skipped
///
/// Registering a zero-mass source is the same as registering nothing (`GM=0` produces zero acceleration), while registering a **guessed**
/// mass would silently change the dynamics of the whole system - the latter is far worse than the former. `mass_earth` is an
/// `Option<f64>` precisely so that this decision can be made here.
///
/// # How mass becomes `GM`
///
/// `GM = M · G`, where `M = mass_earth × M⊕`. `G` must be used here (not `SUN_GM`):
/// a planetary mass is given in **Earth masses**, while `SUN_GM` only holds on the "solar-mass multiple -> GM" path
/// (see below). Getting it wrong makes GM 333 000 times too large, or 1/333 000 of it.
pub fn register_exoplanet_gravity(world: &mut CosmosWorld, frames: &ExoplanetFrames) -> usize {
    use crate::gravity::CelestialSource;

    // A planet's `CelestialBody` needs `&'static`, so one static table is built per planet.
    // Cached with `OnceLock`: constructed only on the first call.
    let bodies = planet_bodies();

    let mut registered = 0;
    for (name, frame) in &frames.planets {
        let Some(body) = bodies.iter().find(|b| b.name.eq_ignore_ascii_case(name)) else {
            continue;
        };
        let mut source = CelestialSource::new(body, 0);
        // `position` is an **in-frame coordinate** (when the source declares a `frame`). A planet sits at its own frame's origin.
        //
        // Filling in root-frame coordinates is wrong: `localize_celestials_for` takes
        // `src.position` for a same-frame source and treats it as an in-frame coordinate - the gravity source then ends up 1e17 m away, gravity drops to zero
        // without any error. See the comment in `galaxy::register_stellar_gravity` for details.
        source.position = Vector::ZERO;
        source.frame = Some(*frame);
        world.add_celestial(source);
        registered += 1;
    }
    registered
}

/// The `CelestialBody` table for planets (those with an unknown `mass_earth` are not in it).
pub fn planet_bodies() -> &'static Vec<mps_formula::celestial_data::CelestialBody> {
    use std::sync::OnceLock;
    static BODIES: OnceLock<Vec<mps_formula::celestial_data::CelestialBody>> = OnceLock::new();
    BODIES.get_or_init(|| {
        EXOPLANETS
            .iter()
            .filter_map(|p| {
                let mass_kg = p.mass_kg()?;
                let radius = p.radius_meters();
                Some(mps_formula::celestial_data::CelestialBody {
                    name: p.name,
                    // Planet mass × G (**not** SUN_GM: the mass is given in Earth masses).
                    gm: mass_kg * GRAVITATIONAL_CONSTANT,
                    equatorial_radius: radius,
                    // The flattening and multipole moments of exoplanets are all unmeasured -> treated as a sphere / point mass.
                    flattening: 0.0,
                    rotation_rate: 0.0,
                    j2: 0.0,
                    j3: 0.0,
                    j4: 0.0,
                    j5: 0.0,
                    j6: 0.0,
                    max_degree: 0,
                    c_coeffs: &[],
                    s_coeffs: &[],
                    ref_radius: radius,
                    surface_density: 0.0,
                    scale_height: 0.0,
                    solar_pressure_constant: 0.0,
                })
            })
            .collect()
    })
}

/// Newtonian gravitational constant (CODATA 2018).
///
/// This must be used here rather than `SUN_GM`: exoplanet masses are given in **Earth masses**, and converting to `GM`
/// can only go through `M·G`. `SUN_GM` only applies on the "solar-mass multiple" path (see
/// `mps_formula::stellar_bodies`).
const GRAVITATIONAL_CONSTANT: f64 = 6.674_30e-11;

/// All built planet frames of a given star.
pub fn planets_of<'a>(
    frames: &'a ExoplanetFrames,
    host: &str,
) -> impl Iterator<Item = (&'static str, FrameId)> + 'a {
    let names: Vec<&'static str> = exoplanets_of(host).map(|p| p.name).collect();
    frames
        .planets
        .iter()
        .filter(move |(n, _)| names.contains(n))
        .map(|(n, f)| (*n, *f))
}
/// Look up a planet's `CelestialBody` by name (case-insensitive). `None` = not in the table.
///
/// The world snapshot needs it: the archive stores **names** rather than table indices, so that reordering `EXOPLANETS`
/// cannot make an old archive silently point at a different planet.
pub fn planet_body(name: &str) -> Option<&'static mps_formula::celestial_data::CelestialBody> {
    planet_bodies()
        .iter()
        .find(|b| b.name.eq_ignore_ascii_case(name))
}
