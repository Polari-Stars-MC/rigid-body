//! Level enum and depth budget.
//!
//! The enum here is **numeric** (`0..=7`, mapped one-to-one onto the C ABI's `COSMOS_LEVEL_*`),
//! and what each level is, how large it is and what constrains it lives in the same-named file under [`super::hierarchy`].
//! The split exists because the responsibilities differ: this file fixes the **numbering** (the ABI depends on it, so it cannot move)
//! while `hierarchy/` describes the **meaning**, which changes as understanding improves.
//!

use super::hierarchy;

/// The standard hierarchy: descend this chain one scale at a time.
///
/// ```text
/// Universe -> Domain -> Galaxy -> Sector -> Barycenter -> Star -> Planet -> Satellite
/// ```
///
/// # Why this enum exists
///
/// A depth cap is just a number; it does not stop anyone from hanging a satellite frame directly under the universe root. Such a graph is
/// numerically legal (coordinates still convert), but it **loses the geometric meaning**: cross-scale conversion bypasses
/// the common ancestor it should go through, which brings the old "subtracting two `1e26` values" problem straight back. Levels make that mistake get rejected at
/// [`super::FrameGraph::add_child_leveled`] time instead of waiting until some trajectory has quietly
/// drifted off before anyone notices.
///
/// Validation has exactly one rule: **the child level must be strictly deeper than the parent's**. Skipping levels is allowed (a planet hung directly under
/// a star), inverting them is not (a satellite as the parent of a planet). A few levels add a **parent rule** on top of the ordering, because "deeper" alone
/// does not give the level its meaning: a barycentre is an anchor inside a galaxy or sector, a sector block only exists inside a galaxy
/// ([`super::FrameGraph::add_sector`]), and a satellite only orbits a planet ([`super::FrameGraph::add_satellite`]). Those rules are enforced by the
/// constructors and reported by [`super::FrameGraph::validate_structure`].
///
/// Multiple stars use [`FrameLevel::Barycenter`] as the anchor point: the common barycentre of two or more stars becomes one
/// reference point with each star frame beneath it. That way "is star A orbiting star B or the other way round" never has to be answered -
/// both are anchored to the same point.
///
/// The meaning of each level is documented in its own file under [`hierarchy`].
///
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
pub enum FrameLevel {
    /// Universe (the top of the inertial reference).
    Universe = 0,
    /// **Domain**: one block of the universe, identified by a BigInt lattice index.
    Domain = 1,
    /// Galaxy.
    Galaxy = 2,
    /// Sector (one block inside a galaxy).
    Sector = 3,
    /// **Multi-star barycentre**: the common centre of mass of several stars, with the star frames beneath it.
    Barycenter = 4,
    /// **Stellar system**: the anchor a star system's coordinates hang from.
    ///
    /// Its origin is meant to sit on the barycentre of the star(s) it contains, so
    /// `origin_local` is ~0 and the f64 grid is spent on the planets, not on the
    /// distance from the galaxy (see [`super::hierarchy::star`] for the scale and the
    /// reason the diagnostic name stays `"star"`).
    ///
    /// An individual star is **not** a frame at this level: it is an anchor point plus
    /// orbital elements inside the system. A planet orbiting one star (S-type) hangs from
    /// this frame with its origin at that star; a planet orbiting the barycentre (P-type)
    /// hangs from the same frame with `origin_local ≈ 0`. Two frame levels cannot express
    /// "star" and "system" separately without adding a ninth level, and the chain is fixed.
    StellarSystem = 5,
    /// Planet.
    Planet = 6,
    /// Satellite.
    Satellite = 7,
}

impl FrameLevel {
    /// The old name of [`Self::StellarSystem`], kept so existing callers keep compiling.
    ///
    /// Level 5 models the **stellar system**, not a single star, and the two cannot be
    /// separate levels without making the chain nine deep. Use [`Self::StellarSystem`] in
    /// new code.
    #[allow(non_upper_case_globals)]
    pub const Star: Self = Self::StellarSystem;

    /// Level ordinal (larger is finer). Validation only ever compares ordinals.
    #[inline]
    pub fn rank(self) -> u8 {
        self as u8
    }

    /// Rebuild from the ordinal (returns `None` when out of range).
    #[inline]
    pub fn from_rank(rank: u8) -> Option<Self> {
        Some(match rank {
            0 => Self::Universe,
            1 => Self::Domain,
            2 => Self::Galaxy,
            3 => Self::Sector,
            4 => Self::Barycenter,
            5 => Self::StellarSystem,
            6 => Self::Planet,
            7 => Self::Satellite,
            _ => return None,
        })
    }

    /// Whether `self` may be the parent of `child`: the child level must be strictly deeper.
    #[inline]
    pub fn can_parent(self, child: Self) -> bool {
        child.rank() > self.rank()
    }

    /// The level's **table entry** (name, typical scale, whether it must be a lattice block).
    ///
    /// One-to-one with the enum; a compile-time assertion in `hierarchy::LEVELS` pins that down.
    #[inline]
    pub fn info(self) -> &'static hierarchy::LevelInfo {
        // The index is always inside `0..LEVELS.len()`: the enum has 8 variants and the table has exactly 8 entries,
        // and the const assertion in `hierarchy` requires rank == index for every entry.
        &hierarchy::LEVELS[self.rank() as usize]
    }

    /// Fixed-width name of the level (`"universe"`, `"galaxy"`, ...). Used by diagnostics, logs and recordings.
    ///
    /// ASCII rather than a localised string on purpose: it ends up in logs and in recording/replay reconciliation output,
    /// which has to be comparable across hosts.
    #[inline]
    pub fn name(self) -> &'static str {
        self.info().name
    }
}

/// **Depth budget** of a frame chain.
///
/// Derived from the length of the level table (`LEVELS.len() - 1`) instead of hand-writing `6` - a hand-written number eventually
/// drifts away from the table below, and "is the depth enough for the standard chain" is exactly why that table exists.
///
/// No slack is added: a deeper chain should use analytic propagation instead of stacking more coordinate systems.
///
/// # Depth itself no longer costs precision, but the **root-frame view** does
///
/// Depth does not directly erode the dynamics: force evaluation goes through the **least common ancestor** (the same measure as [`super::FrameGraph::separation`]),
/// and each level only adds and subtracts at its own scale. What really degrades with depth is
/// [`super::FrameGraph::origin_in_root`] / [`super::FrameGraph::position_in_root`]
/// this **cached view**: it accumulates along the chain, every addition rounds at the current magnitude, and after 6 levels the root-frame error
/// can reach several ulp (about `1e11 m` at `1e26`).
///
/// So the rule is hard: **the root-frame view is for the host to look at, it never enters force evaluation**. The day someone uses
/// `translation` to compute gravity, the depth is wrong; this is also the reason
/// in-frame coordinates are defined as the authoritative value.
///
pub const MAX_FRAME_DEPTH: u32 = (hierarchy::LEVELS.len() - 1) as u32;

/// The depth budget is ABI-visible (it is `add_child`'s rejection threshold), so changing it breaks compatibility.
///
/// v3 inserted the "domain" level and raised the budget from `6` to `7` - that was a **breaking**
/// change, so `mps-ffm::ABI_VERSION` was bumped at the same time.
///
const _: () = assert!(MAX_FRAME_DEPTH == 7);
