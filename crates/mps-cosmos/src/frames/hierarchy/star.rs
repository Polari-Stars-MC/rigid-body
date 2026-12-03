//! Stellar system - level `5`.
//!
//! # What it is
//!
//! The frame a **star system's** coordinates hang from ([`super::super::FrameLevel::StellarSystem`];
//! the enum keeps `Star` as an alias because that was the name in every recording and archive
//! written so far).
//!
//! An individual star is **not** a frame at this level: it is an anchor point plus orbital
//! elements inside the system. Splitting "star" and "system" would need a ninth level, and the
//! chain is fixed at eight, so the two are expressed by the *origin* of this frame instead:
//!
//! | planet type | parent frame | `origin_local` | meaning |
//! | --- | --- | --- | --- |
//! | S-type (circumbinary companion of one star) | this frame for that star | on the star | the planet orbits one star |
//! | P-type (circumbinary) | this frame at the barycentre | `≈ 0` | the planet orbits the common centre |
//!
//! The frame above is the [barycentre](super::barycenter) of the several stars, so a system's
//! origin is meant to sit on it (`origin_local ≈ 0`): the f64 grid is then spent on the planets
//! rather than on the distance to the galaxy.
//!
//! The frame is also the **carrier of a gravity centre**: a celestial source (`CelestialSource`)
//! can declare which frame it belongs to, so a "planet orbits star" force is evaluated at this
//! frame's scale instead of in the galaxy frame (`1e21 m`). The two differ by ten orders of
//! magnitude, and so does the error.
//!
//! # Scale
//!
//! `1e9`-`1e12 m` (stellar radius up to interstellar distance). At this scale the ulp is about
//! `1e-7`-`1e-4 m`, which is entirely sufficient for planetary orbits (`1e11 m` with velocity
//! changes of order `1e-3 m/s`).
//!
//! # Why the diagnostic name stays `"star"`
//!
//! [`LevelInfo::name`] ends up in recordings, replay reconciliation output and archive
//! diagnostics, which have to stay comparable across hosts and versions. Renaming the string
//! would make every existing recording unreadable for no gain, so the wire name stays `"star"`
//! while the type and the C ABI (`COSMOS_LEVEL_STELLAR_SYSTEM`) say what it means.

use super::LevelInfo;

/// Table entry for this level.
pub const INFO: LevelInfo = LevelInfo {
    rank: 5,
    name: "star",
    scale_m: 1.0e11,
    lattice_backed: false,
};
