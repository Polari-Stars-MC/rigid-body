//! Parameterised belts and comets: orbit families, never per-particle coordinates.
//!
//! A belt holds millions of bodies and no host can store a position for each of them.
//! Nothing here does: a [`BeltSpec`] is a *distribution* (semi-major axis, eccentricity,
//! inclination, phase, population, seed), and a concrete particle is derived on demand
//! from `(seed, index)` by a hash. Two consequences worth stating up front:
//!
//! - **The same index always yields the same particle**, on every machine and in every
//!   run, because the only inputs are integers fed through a fixed mixer. That is what
//!   lets a belt be saved as a handful of numbers and still replay bit for bit.
//! - **There is no spatial index.** [`BeltSpec::particles_near`] answers a near-field query
//!   by sampling candidate indices and keeping the hits, so its cost is the caller's
//!   `budget`, not the population. What it returns is an unbiased *sample* of the bodies
//!   in the region, not an enumeration; a caller that needs every body inside a radius
//!   must build a spatial index over the index space, which is a project of its own.
//!
//! # Why not a frame per belt
//!
//! The hierarchy is fixed at eight levels and a belt is not one of them. A belt is
//! *content* inside the frame it declares as its [`parent`](BeltSpec::parent), which is
//! why every particle is reported as an [`Anchored`] in that frame rather than as a frame
//! of its own.

use crate::frames::{Anchored, FrameId};
use crate::offset::{Offset, Position};
use mps_formula::ffi::{OrbitalElements, StateVector};
use mps_formula::spaceflight::kepler::elements_to_state;
use std::collections::HashSet;

/// Hard cap on the candidate budget of one near-field query.
///
/// The budget arrives from the C ABI as a `u32` and every candidate costs one full particle
/// derivation plus one offset subtraction, so an uncapped request is a request that never
/// returns: `0xFFFF_FFFF` candidates is ~4.3e9 derivations. 65536 draws is already a few
/// milliseconds, far above the few hundred any caller asks for, and it keeps the per-query
/// allocation (`HashSet` + result vector) bounded.
pub const MPS_COSMOS_MAX_NEAR_BUDGET: usize = 65_536;

/// Why a belt description was rejected.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BeltError {
    /// A range has `lo > hi`, or a value in it is not finite.
    InvalidRange,
    /// `mu <= 0`: an orbit needs a positive gravitational parameter.
    InvalidMu,
    /// `count == 0`: a belt with no bodies cannot be sampled.
    EmptyBelt,
    /// A query arrived in a frame other than the belt's parent.
    ///
    /// Returning an empty list would hide a unit mix-up, so it is an error.
    ForeignFrame,
}

/// One generated belt body: a coordinate in the belt's parent frame, never stored.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BeltParticle {
    /// Position in the belt's parent frame.
    pub anchored: Anchored,
    /// Radius [m]. Derived too - all bodies have one, but the distribution is part of the
    /// description rather than an array.
    pub radius_m: f64,
}

/// A belt described by an orbit family.
#[derive(Clone, Debug)]
pub struct BeltSpec {
    parent: FrameId,
    mu: f64,
    semi_major_axis_m: (f64, f64),
    eccentricity: (f64, f64),
    inclination_rad: (f64, f64),
    phase_rad: (f64, f64),
    radius_m: (f64, f64),
    count: u64,
    seed: u64,
    /// How many near-field queries this description has answered.
    ///
    /// [`BeltSpec::particles_near`] mixes it into the candidate seed so that a repeated query
    /// samples a *different* slice of the belt instead of returning the same bodies forever
    /// (the doc of that method promises exactly this). It is deliberately **not** part of the
    /// belt's identity: the seed is what a saved description keeps, while this is call history.
    query_counter: std::cell::Cell<u64>,
}

impl BeltSpec {
    /// Builds a validated description. Every range is inclusive and must be ordered.
    ///
    /// `seed` is the only thing that makes two belts with identical parameters differ, and
    /// it is what a save file has to keep: everything else is derived from it.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        parent: FrameId,
        mu: f64,
        semi_major_axis_m: (f64, f64),
        eccentricity: (f64, f64),
        inclination_rad: (f64, f64),
        phase_rad: (f64, f64),
        radius_m: (f64, f64),
        count: u64,
        seed: u64,
    ) -> Result<Self, BeltError> {
        if !mu.is_finite() || mu <= 0.0 {
            return Err(BeltError::InvalidMu);
        }
        for (lo, hi) in [
            semi_major_axis_m,
            eccentricity,
            inclination_rad,
            phase_rad,
            radius_m,
        ] {
            if !lo.is_finite() || !hi.is_finite() || lo > hi {
                return Err(BeltError::InvalidRange);
            }
        }
        // A negative semi-major axis or an eccentricity >= 1 (parabolic/escape) would make
        // the elements meaningless rather than merely unusual.
        if semi_major_axis_m.0 < 0.0 || eccentricity.1 >= 1.0 {
            return Err(BeltError::InvalidRange);
        }
        if count == 0 {
            return Err(BeltError::EmptyBelt);
        }
        Ok(Self {
            parent,
            mu,
            semi_major_axis_m,
            eccentricity,
            inclination_rad,
            phase_rad,
            radius_m,
            count,
            seed,
            query_counter: std::cell::Cell::new(0),
        })
    }

    /// The frame the belt lives in.
    pub fn parent(&self) -> FrameId {
        self.parent
    }

    /// Nominal population. Used to scale how many candidates a near-field query draws,
    /// never to iterate: no code path walks `0..count`.
    pub fn count(&self) -> u64 {
        self.count
    }

    /// The `index`-th body, derived.
    ///
    /// Total function: every `index < count` produces the same particle every time. Indices
    /// past `count` are still well defined (the mixer does not care), which keeps sampling
    /// code simple; callers that need the nominal population should check [`Self::count`].
    pub fn particle(&self, index: u64) -> BeltParticle {
        let mut h = mix(self.seed ^ mix(index));
        let next = |h: &mut u64| {
            *h = mix(*h);
            *h
        };
        let u = |h: &mut u64| (next(h) >> 11) as f64 * (1.0 / (1u64 << 53) as f64);

        let a = lerp(self.semi_major_axis_m, u(&mut h));
        let e = lerp(self.eccentricity, u(&mut h));
        let i = lerp(self.inclination_rad, u(&mut h));
        let raan = std::f64::consts::TAU * u(&mut h);
        let argp = std::f64::consts::TAU * u(&mut h);
        let phase = lerp(self.phase_rad, u(&mut h));
        let radius = lerp(self.radius_m, u(&mut h));

        let elements = OrbitalElements {
            semi_major_axis: a,
            eccentricity: e,
            inclination: i,
            raan,
            argument_of_periapsis: argp,
            true_anomaly: phase,
        };
        // `elements_to_state` only refuses degenerate inputs; every value here is inside a
        // range that `new` validated, so the fallback is the parent origin rather than a
        // panic (a belt with one bad particle must not take the world down).
        let local = elements_to_state(elements, self.mu)
            .map(|s| Position::new(s.position.x, s.position.y, s.position.z))
            .unwrap_or(Position::ORIGIN);
        BeltParticle {
            anchored: Anchored::new(self.parent, local),
            radius_m: radius,
        }
    }

    /// Deterministic near-field sample: `budget` candidates, those that land inside
    /// `radius_m` of `at`.
    ///
    /// This is a **sample**, not an enumeration: the returned count scatters around
    /// `budget × (volume fraction of the region)`. That is what makes it usable for a belt
    /// of arbitrary size, and it is why the caller passes a budget instead of a size. The
    /// candidate indices are drawn from `(seed, query counter)` where the counter advances
    /// per call, so two calls with the same arguments agree on the region but not on the
    /// exact sample - callers that need stability must cache the result.
    ///
    /// Three bounds the caller cannot control from the outside: the budget is clamped to
    /// [`MPS_COSMOS_MAX_NEAR_BUDGET`] and to the population, and an index is drawn **at most once** per
    /// call, so the result holds distinct bodies (the old loop let `% count` repeat an index and
    /// then reported that one body twice).
    pub fn particles_near(
        &self,
        at: Anchored,
        radius_m: f64,
        budget: usize,
    ) -> Result<Vec<BeltParticle>, BeltError> {
        if at.frame() != self.parent {
            return Err(BeltError::ForeignFrame);
        }
        if !(radius_m.is_finite() && radius_m > 0.0) || budget == 0 {
            return Ok(Vec::new());
        }
        // The budget reaches this method unchanged from the C ABI (`budget: u32`), so a host
        // that passes `0xFFFF_FFFF` asks for 4.3e9 particle derivations - a call that never
        // returns. Clamp it, and clamp it again to the population: a distinct sample cannot
        // hold more bodies than the belt has.
        let budget = budget
            .min(MPS_COSMOS_MAX_NEAR_BUDGET)
            .min(usize::try_from(self.count).unwrap_or(usize::MAX));
        let centre = at.local();
        let mut out = Vec::new();
        // The seed really is `(seed, query counter)` as documented: the counter advances per
        // call, so a repeated query explores a different slice instead of returning the same
        // bodies forever.
        let query = self.query_counter.get();
        self.query_counter.set(query.wrapping_add(1));
        let mut h = mix(mix(self.seed ^ query) ^ (budget as u64).rotate_left(32));
        let mut drawn: HashSet<u64> = HashSet::with_capacity(budget.min(1024));
        for _ in 0..budget {
            let index = mix(next(&mut h)) % self.count;
            if !drawn.insert(index) {
                // The ring wrapped onto an index already sampled in this call. Skipping it is
                // what keeps the result free of duplicates; the draw is simply wasted, which
                // the "count scatters around budget × fraction" contract already allows.
                continue;
            }
            let particle = self.particle(index);
            let d = Offset::between(centre, particle.anchored.local()).length();
            if d.is_finite() && d <= radius_m {
                out.push(particle);
            }
        }
        Ok(out)
    }
}

/// One comet: an orbit plus a frame, not a coordinate.
///
/// A comet is a single body, so unlike a belt it could be stored as one position - but its
/// position is a function of time along a very eccentric orbit, and evaluating it is cheaper
/// than integrating it. Keeping the elements keeps the perihelion passage exact.
#[derive(Clone, Copy, Debug)]
pub struct CometOrbit {
    /// The frame the elements are expressed in.
    pub parent: FrameId,
    /// Osculating elements (the true anomaly is the epoch value).
    pub elements: OrbitalElements,
    /// Gravitational parameter of the central body [m^3/s^2].
    pub mu: f64,
}

impl CometOrbit {
    /// Position and velocity at the stored true anomaly.
    pub fn state(&self) -> Option<StateVector> {
        if !self.mu.is_finite() || self.mu <= 0.0 {
            return None;
        }
        elements_to_state(self.elements, self.mu)
    }

    /// Position at an arbitrary true anomaly, tagged with the comet's frame.
    pub fn anchored_at(&self, true_anomaly: f64) -> Option<Anchored> {
        let mut elements = self.elements;
        elements.true_anomaly = true_anomaly;
        let state = if true_anomaly.to_bits() == self.elements.true_anomaly.to_bits() {
            self.state()?
        } else {
            if !self.mu.is_finite() || self.mu <= 0.0 {
                return None;
            }
            elements_to_state(elements, self.mu)?
        };
        Some(Anchored::new(
            self.parent,
            Position::new(state.position.x, state.position.y, state.position.z),
        ))
    }
}

/// A splitmix64 step: the whole determinism story of this module rests on it being a fixed,
/// platform-independent integer function.
#[inline]
fn mix(x: u64) -> u64 {
    let mut z = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

#[inline]
fn next(h: &mut u64) -> u64 {
    *h = mix(*h);
    *h
}

#[inline]
fn lerp(range: (f64, f64), u: f64) -> f64 {
    range.0 + (range.1 - range.0) * u
}
