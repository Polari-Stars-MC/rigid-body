//! Celestial gravity and n-body mutual attraction.
//!
//! `celestial_acceleration` reproduces the adaptive celestial-gravity model branches of the old `mps-core`
//! (<2R ellipsoid, <10R spherical harmonics, <100R J2–J6 zonal harmonics, >100R point mass), but as an independent implementation it
//! calls `mps_formula::gravitational_models` directly and does not depend on `mps-core`.
//! The original `CelestialGravityForceLaw` was removed from `mps-core` together with
//! `world_register_celestial_gravity` - celestial gravity is now handled
//! by this crate's `CosmosWorld::add_celestial`.
//!
//! `n_body_acceleration` implements classical n-body mutual attraction with the engine's near-field rule (a hard
//! `dist_sq < 1` cutoff, identical to `integrator::total_acceleration`), so the standalone entrance and the step
//! cannot disagree.
//!
//! # Only relative quantities are accepted ( P0)
//!
//! None of this module's acceleration entry points **accepts an absolute coordinate**: the point-mass and celestial force laws take
//! an [`Offset`] (the difference of two coordinates), and the n-body per-source sum takes a probe [`Position`] and forms each
//! source's relative displacement internally with `Offset::between`. Previously the "relative position vector" was hidden in the function
//! body's first line and nothing asked the caller what it passed; now the type asks.
//!
//! This changes no value: `Offset::between(a, b)` is bit-identical to `a - b`, and the displacement type is a
//! `#[repr(transparent)]` `Vector`. The gate test
//! `no_absolute_position_in_force_laws`(`mps-test/src/cosmos/offset.rs`).
//!

use crate::offset::{Offset, Position};
use mps_formula::celestial_data::{CelestialBody, G};
use mps_formula::ffi::Vec3;
use mps_formula::gravitational_models::{
    ellipsoid_gravity, spherical_harmonics_acceleration, zonal_harmonics_acceleration,
};
use rapier3d::prelude::{RigidBodyHandle, Rotation, Vector};

/// A celestial gravity source registered in the world.
///
/// Hard cap: the zonal expansion has at most five terms J2..J6, so they fit on the stack, avoiding a `vec!` per body per source per substep.
/// Since P1.11 it is used in `CelestialSource::new` as the pre-filter buffer length.
pub const MAX_ZONAL: usize = 5;

/// `max_sh_degree` limits the highest degree of the spherical-harmonic expansion; in practice it is also bounded by `body.max_degree`.
#[derive(Clone, Copy)]
pub struct CelestialSource {
    pub body: &'static CelestialBody,
    /// Coordinates of the body's centre of mass - **the meaning depends on [`Self::frame`]**:
    ///
    /// | `frame` | meaning of `position` | who translates it |
    /// | --- | --- | --- |
    /// | `None` | **root-frame** (world) coordinates | `recenter` translates it |
    /// | `Some(f)` | **in-frame** coordinates of `f` | `recenter` does **not** touch it |
    ///
    /// # Why this meaning has to be remembered
    ///
    /// The authoritative implementation is `localize_celestials_for` in [`crate::world`]:
    ///
    /// ```text
    /// Some(sf) if sf != probe_frame => position_in(...)   // cross-frame: go through the NCA
    /// Some(_)                        => src.position      // same frame: already in this system
    /// None                           => src.position - frame_origin
    /// ```
    ///
    /// In other words, **declaring a `frame` means in-frame coordinates**. A star or planet sits at its own frame's origin, hence
    /// `ZERO`; filling in root-frame coordinates (`4e16 m` scale) sends the source light years away, drops gravity to zero - **and raises no error**.
    ///
    /// The opposite trap exists too: [`Self::offset_to_localized`] interprets `position` in the **root frame**
    /// (it has no frame graph, so it cannot do an NCA). That path therefore only works for sources with `frame == None`.
    ///
    /// When root-frame coordinates are needed, use `CosmosWorld::celestial_root_position` - it converts through the frame graph correctly;
    /// do not treat `position` as root-frame coordinates yourself.
    pub position: Vector,
    /// The **frame this body is in**; `None` = the root frame.
    ///
    /// Together with [`Self::position`] it makes up the complete authoritative state of "which coordinate system the body is in and what its
    /// coordinates are". Cross-scale conversion therefore goes through the **nearest common ancestor** rather than around the root:
    /// subtracting two coordinates at `1e26` cancels every significant bit (the ulp is `1.6e10 m`), and the `1.5e11 m` distance
    /// between a star and a planet keeps only a few significant digits at that magnitude.
    ///
    /// Force evaluation itself still only takes an [`Offset`] (the layering is unchanged): this field is read only in
    /// the step "bring the source down into the probe's coordinate system", see
    /// [`crate::frame_replay`] and `CosmosWorld::advance_framed_bodies`.
    ///
    pub frame: Option<crate::frames::FrameId>,
    /// Highest degree of the spherical-harmonic model (bounded by `body.max_degree`).
    pub max_sh_degree: u32,
    /// Whether this body's gravity is enabled (disabled means its contribution is 0).
    pub enabled: bool,
    /// P1.11: the pre-filtered J2..J6 zonal coefficients (non-zero terms only), for the `10R..100R` branch of
    /// `celestial_acceleration` to take directly as `&zonal[..n]`, avoiding building a `[f64; 5]` plus a filter
    /// on every call. The original order of appearance of j2..j6 is preserved; `j_zonal_n` is the number of terms written.
    /// Most bodies have only j2 ≠ 0 -> `n=1, zonals=[j2, 0, 0, 0, 0]`.
    pub j_zonal_zonals: [f64; MAX_ZONAL],
    /// Effective length of the pre-filtered J coefficients (≤ MAX_ZONAL).
    pub j_zonal_n: u8,
}

impl CelestialSource {
    pub fn new(body: &'static CelestialBody, max_sh_degree: u32) -> Self {
        // P1.11: filter the zero terms out of the body's j2..j6 once and fill `j_zonal_zonals[..n]`.
        // The old `celestial_acceleration` did this on every call; it has moved down into construction time.
        let raw = [body.j2, body.j3, body.j4, body.j5, body.j6];
        let mut zonal = [0.0_f64; MAX_ZONAL];
        let mut n = 0u8;
        for j in raw.iter().copied() {
            if j != 0.0 {
                zonal[n as usize] = j;
                n += 1;
            }
        }
        Self {
            body,
            position: Vector::ZERO, // historical behaviour: celestial bodies are anchored at the world origin
            frame: None,            // default root frame, bit-identical to before the change
            max_sh_degree,
            enabled: true,
            j_zonal_zonals: zonal,
            j_zonal_n: n,
        }
    }

    /// Displacement of the probe relative to this body's centre of mass (from the source's centre towards the probe).
    ///
    /// This is the only [`Offset`] a force law takes; it never receives the probe's coordinates - so the invariance of floating-origin
    /// recentring (source and probe translated together) holds **structurally**: both are present, and after the subtraction only the
    /// relative quantity remains, see [ P0](../../../devlog/CHANGE_LOG.md).
    #[inline]
    pub fn offset_to(&self, probe: Position) -> Offset {
        Offset::between(probe, Position::from_vector(self.position))
    }

    /// Displacement "from the source's centre to the probe" when the probe is in this frame's coordinates.
    ///
    /// `frame_origin` is the origin of the probe's frame (its displacement in the root frame), and this method's source position is in
    /// root-frame coordinates, so the **source** is first brought into the frame and then subtracted: small quantities throughout.
    ///
    /// With a zero `frame_origin` it reduces to [`Self::offset_to`], bit-identical to before the change.
    ///
    /// The other direction (lifting the probe to the root frame and subtracting there) is wrong at large scales: `1e26 + 7e6 == 1e26`,
    /// and the displacement is wiped out to 0. See [`crate::frame_scope`] for the authoritative-coordinate rules.
    #[inline]
    pub fn offset_to_localized(&self, probe: Position, frame_origin: Offset) -> Offset {
        if frame_origin.is_zero() {
            return self.offset_to(probe);
        }
        let source_local = Position::from_vector(self.position) - frame_origin;
        Offset::between(probe, source_local)
    }

    /// **Already-localised source coordinates** in the probe's frame -> displacement (the NCA measure).
    ///
    /// The only difference from [`Self::offset_to_localized`] is **who did the localisation**: here the caller is assumed to have
    /// already computed `source_in_probe_frame` through the nearest common ancestor (rotating the orientation too when needed),
    /// and this method only performs one subtraction.
    ///
    /// Why not let [`Self::offset_to_localized`] walk the NCA itself: it has no access to the frame graph - force laws
    /// only take an [`Offset`]. Localisation is the **caller's** (the world's) responsibility, and force laws
    /// stay pure functions.
    ///
    #[inline]
    pub fn offset_to_prelocalized(&self, probe: Position, source_in_probe_frame: Vector) -> Offset {
        Offset::between(probe, Position::from_vector(source_in_probe_frame))
    }
}

/// Central-body displacement for drag, in the same coordinates as the gravity evaluation.
/// `Some(offset)` is returned for a resolvable source, while `None` means that a
/// registered matching source exists but cannot be localized for this probe.
/// When no matching source is registered, the historical probe-frame origin is
/// retained as `Some(offset)`. This distinction prevents a framed source from
/// being mistaken for a root-frame coordinate after a cross-root lookup fails.
pub(crate) fn central_offset(
    probe: Position,
    central: &CelestialBody,
    sources: &[CelestialSource],
    positions: Option<&[Option<Vector>]>,
    frame_origin: Offset,
) -> Option<Offset> {
    let Some((i, src)) = sources
        .iter()
        .enumerate()
        .find(|(_, s)| std::ptr::eq(s.body, central))
    else {
        return Some(Offset::between(probe, Position::ORIGIN));
    };
    if !src.enabled {
        return None;
    }
    match positions.and_then(|p| p.get(i)).copied().flatten() {
        Some(local) => Some(src.offset_to_prelocalized(probe, local)),
        None if src.frame.is_some() => None,
        None => Some(src.offset_to_localized(probe, frame_origin)),
    }
}

/// A point-mass source taking part in n-body mutual attraction.
///
/// Corresponds to one inserted rigid body in the scene (dynamic or fixed): `handle` points at its
/// entry in the `RigidBodySet`, and `gm = G·mass` is the **total gravitational parameter** - in the far field (|d| ≫ the source size)
/// the body can be treated as a single point mass at its centre of mass (Newton's shell theorem: the external field equals that of
/// the total mass concentrated at the centre of mass), so `gm` is at the same time the monopole strength of the fast path.
///
/// **Irregular mass distributions**: when a body is not a sphere (a potato planet, a bilobed asteroid, an oblate ellipsoid) the far-field monopole
/// cannot capture the asymmetric near-field pull. `points: Vec<MassPoint>` expresses an extended mass distribution with discrete point masses;
/// each point carries a body-local offset `local_offset` and its own gravitational parameter `gm`; the source rigid body's orientation
/// `body.rotation()` maps those local points into world coordinates, and for nearby points (|d| ≤ `near_field_factor ·
/// bounding_radius`) the field is accumulated as `a = G·Σ mᵢ·dᵢ/|dᵢ|³` instead of a single monopole.
///
/// With empty `points` it reduces to a pure monopole (exactly the historical behaviour, backward compatible); passing 0 for `bounding_radius`
/// disables the near-field branch (the monopole fast path always runs).
///
/// The near/far-field selection in `n_body_acceleration` and `CosmosWorld::apply_forces`/`total_acceleration` is documented under
/// `near_field_factor`; the body being pushed on is skipped through `exclude_handle`, avoiding
/// a self-attraction singularity.
#[derive(Clone)]
pub struct NBodySource {
    pub handle: RigidBodyHandle,
    /// The source's total gravitational parameter `gm = G·mass`. It is used as the single point mass in the far field
    /// (|d| > `near_field_factor·bounding_radius`) and whenever `points` is empty.
    pub gm: f64,
    /// The discrete point masses of an irregular mass distribution (body-local coordinates). Empty -> a pure monopole (backward compatible).
    /// The sum of the points' `gm` need not equal `gm` - the near field is self-consistent through the Σ and the far field through `gm`, and the two are
    /// only used together, "collapsed to one point", when `bounding_radius = 0` or `points` is empty.
    pub points: Vec<MassPoint>,
    /// Bounding-sphere radius of the point distribution (world metres). For |d| > `near_field_factor · bounding_radius`
    /// it switches back to the monopole fast path; at or below the threshold it sums the points. `0` disables the near-field branch.
    pub bounding_radius: f64,
    /// Near-field threshold factor (dimensionless); `0` means the module default `NEAR_FIELD_FACTOR` (=8).
    /// Larger pushes the point summation further out: more accurate but more work per body; smaller takes the fast path more often,
    /// which is cheaper for large scenes. It can be set per source (an irregular asteroid needs detail, other bodies take the default).
    pub near_field_factor: f64,
}

/// Body-local description of one discrete mass point.
///
/// `local_offset` is in the **source rigid body's body-local frame** (a spinning body's orientation carries it around with it);
/// `gm = G · point_mass` is that point's own gravitational parameter. In the near-field sum it is transformed by the source's orientation `rotation()`
/// into world coordinates and then summed with `1/r²`.
#[derive(Clone, Copy, Debug)]
pub struct MassPoint {
    /// Body-local offset (metres), relative to the source rigid body's centre of mass.
    pub local_offset: Vector,
    /// The gravitational parameter of this point, `G·mᵢ`.
    pub gm: f64,
}

/// Default near-field threshold factor: point summation runs for |d| ≤ 8·bounding_radius. 8 gives a monopole with ~1.5% error in r²,
/// which is enough for a typical thin-shell or flattened distribution to transition into the monopole.
pub const NEAR_FIELD_FACTOR: f64 = 8.0;

impl NBodySource {
    /// Build a **pure monopole** source (no discrete points), equivalent to the historical `NBodySource { handle, gm }`.
    /// Empty `points` and `bounding_radius=0` -> the monopole fast path always runs.
    pub fn monopole(handle: RigidBodyHandle, gm: f64) -> Self {
        Self {
            handle,
            gm,
            points: Vec::new(),
            bounding_radius: 0.0,
            near_field_factor: 0.0,
        }
    }

    /// Build an **irregular mass distribution** source: `total_mass` is the total mass (used for the far-field gm), `points`
    /// are the discrete mass points in body-local coordinates (each with its own `gm=G·mᵢ`), and `bounding_radius` is the bounding-sphere
    /// radius of those points.
    pub fn irregular(
        handle: RigidBodyHandle,
        total_gm: f64,
        points: Vec<MassPoint>,
        bounding_radius: f64,
    ) -> Self {
        Self {
            handle,
            gm: total_gm,
            points,
            bounding_radius,
            near_field_factor: 0.0, // 0 -> use the NEAR_FIELD_FACTOR default
        }
    }

    /// The near-field threshold in effect (metres): when `near_field_factor` is 0 it falls back to
    /// [`NEAR_FIELD_FACTOR`] and is then multiplied by `bounding_radius`. `bounding_radius=0` -> a threshold of 0, so
    /// the monopole path always runs.
    #[inline]
    pub fn near_field_threshold(&self) -> f64 {
        let factor = if self.near_field_factor > 0.0 {
            self.near_field_factor
        } else {
            NEAR_FIELD_FACTOR
        };
        factor * self.bounding_radius
    }
}

/// Adaptively select the best-matching gravity model and return the gravitational acceleration at the given relative displacement.
///
/// `delta` is the **probe's displacement relative to the body's centre of mass** (from the source's centre towards the probe), formed by the caller with
/// [`CelestialSource::offset_to`]. This function no longer takes the probe's absolute coordinates -
/// that is the type constraint of [ P0], and where floating-origin invariance lands.
///
/// Selection rule (following the old `mps-core` adaptive celestial-gravity branches):
///
/// | normalised height r/R_eq | flattening>0 and has SH | model used |
/// |---|---|---|
/// | <2   | flattening>0       | ellipsoid `ellipsoid_gravity` |
/// | 2–10 | max_sh≥2 and has SH coefficients | spherical harmonics `spherical_harmonics_acceleration` |
/// | 10–100 | any       | J2–J6 zonal harmonics `zonal_harmonics_acceleration` |
/// | >100 | any         | point mass + J2 |
///
/// [ P0]: ../../../devlog/CHANGE_LOG.md
#[inline]
pub fn celestial_acceleration(delta: Offset, source: &CelestialSource) -> Vector {
    if !source.enabled {
        return Vector::ZERO;
    }

    let d = delta.to_vector();
    let gm = source.body.gm;
    let r_eq = source.body.equatorial_radius;
    if r_eq <= 0.0 {
        // Degenerate body: point mass
        return point_mass_acceleration(delta, gm);
    }

    let r = d.length();
    if r < 1.0 {
        // Inside the body: switch to Plummer softening instead of silently returning zero. The old implementation returned
        // ZERO outright (a hard 1 m cutoff), so gameplay within 1 m of a planet's surface saw a discontinuity at the boundary:
        // ≈g at 1 m and =0 at 0.99 m. With softening the acceleration decays continuously, and its magnitude is still
        // held down by (r²+ε²)^{3/2}, so it cannot diverge.
        return point_mass_acceleration_softened(delta, gm);
    }

    let normalized_altitude = r / r_eq;
    let pos = Vec3 {
        x: d.x,
        y: d.y,
        z: d.z,
    };

    let ellipsoid_selected = normalized_altitude < 2.0 && source.body.flattening > 0.0;
    let harmonics_selected =
        normalized_altitude < 10.0 && source.max_sh_degree >= 2 && !source.body.c_coeffs.is_empty();
    let accel = if ellipsoid_selected {
        ellipsoid_gravity(pos, source.body)
    } else if harmonics_selected {
        spherical_harmonics_acceleration(pos, source.body, source.max_sh_degree)
    } else if normalized_altitude < 100.0 {
        // P1.11: the J2..J6 filter now reads `source.j_zonal_zonals[..j_zonal_n]` (precomputed in `new()`)
        // instead of rebuilding a `[f64; 5]` plus a filter on every call. FR8 does 15 acceleration
        // evaluations per substep × N bodies × N sources -> thousands of calls per step, so a few stack writes are saved.
        zonal_harmonics_acceleration(
            pos,
            gm,
            r_eq,
            &source.j_zonal_zonals[..source.j_zonal_n as usize],
        )
    } else {
        // >100R: point mass + J2. This branch uses only j2 (ignoring j3..j6) and does no heap allocation.
        // Note: `source.j_zonal_zonals[..]` cannot be used, because when j2=0 the pre-filtered array pushes the
        // later non-zero jn into the first slot (`new()` only filtered the "non-zero" order and kept the order of appearance of j2..j6);
        // this branch strictly wants "j2 or the empty set".
        let j2 = source.body.j2;
        let buf = [j2];
        let slice = if j2 != 0.0 { &buf[..] } else { &[][..] };
        zonal_harmonics_acceleration(pos, gm, r_eq, slice)
    };

    // The formula helpers for ellipsoid and spherical-harmonic gravity return
    // body-fixed effective acceleration and therefore include centrifugal
    // acceleration. This force law is inertial gravitational acceleration:
    // rotational pseudo-forces belong in the rotating-frame integrator terms,
    // not in a gravity model (and would grow without bound in the far field).
    // Zonal and point-mass branches already have this pure-gravity convention.
    let centrifugal = if ellipsoid_selected || harmonics_selected {
        source.body.centrifugal_acceleration(pos)
    } else {
        Vec3::default()
    };
    Vector::new(
        accel.x - centrifugal.x,
        accel.y - centrifugal.y,
        accel.z - centrifugal.z,
    )
}

/// Point-mass gravitational acceleration `a = -GM · r̂ / r²`.
///
/// For r² < `NEAR_FIELD_SOFTENING_SQ` (r < 1 m) the old implementation silently returned zero (a hard cutoff);
/// now Plummer softening is used, the acceleration transitions continuously without diverging, and there is no jump at the boundary. For r ≥ 1 m the
/// branch is bit-identical to the old implementation (honouring "the original method is unchanged"). For a custom ε use
/// [`point_mass_acceleration_with_softening`].
#[inline]
pub fn point_mass_acceleration(delta: Offset, gm: f64) -> Vector {
    let r2 = delta.length_squared();
    if r2 < 1.0 {
        return point_mass_acceleration_softened(delta, gm);
    }
    let r = r2.sqrt();
    -delta.to_vector() * (gm / (r2 * r))
}

/// Near-field Plummer softening ε² (in m²). The 1 m default matches the old hard-cutoff radius -
/// for r < ε the acceleration decays continuously (replacing the old "r<1 -> ZERO" jump), and for r ≥ ε the branch is
/// bit-identical to the original formula (honouring "the original method is unchanged").
///
/// A host needing a different scale (asteroid vs giant planet) can override this constant or use
/// [`point_mass_acceleration_with_softening`] to pass it explicitly; the default MC scene
/// only needs [`point_mass_acceleration`].
pub const NEAR_FIELD_SOFTENING_SQ: f64 = 1.0; // ε² = (1 m)²

/// Plummer-softened point-mass gravity: `a = -GM · d / (r² + ε²)^{3/2}` with ε = 1 m.
///
/// Only called in the region the old implementation cut off hard at r < 1 m: the acceleration decays continuously with distance (as r → 0,
/// a → 0, no singularity), and it meets the old cutoff boundary at r = 1 m (the old boundary value was ≈
/// full gravity; the softened value is slightly lower but continuous). ε = 1 m matches the old cutoff radius, which keeps
/// the original formula branch for r ≥ 1 m unchanged (honouring "the original method is unchanged").
#[inline]
pub fn point_mass_acceleration_softened(delta: Offset, gm: f64) -> Vector {
    point_mass_acceleration_with_softening(delta, gm, NEAR_FIELD_SOFTENING_SQ)
}

/// The explicit-ε² version: with `ε² <= 0` it reduces to the original inverse-square formula (the caller owns the singularity risk).
///
/// For hosts that need a non-default softening scale (gameplay on a giant planet's surface wants the softening effect reduced,
/// near-field work around a small moon wants a larger ε). The formula layer is purely input -> output and reads no world state.
#[inline]
pub fn point_mass_acceleration_with_softening(delta: Offset, gm: f64, softening_sq: f64) -> Vector {
    let r2 = delta.length_squared() + softening_sq;
    let r = r2.sqrt();
    -delta.to_vector() * (gm / (r2 * r))
}

/// Mutual gravitational acceleration at a point particle at `probe`, summed over all n-body sources.
///
/// `probe` is a [`Position`]: this function has to form a relative displacement **per source**, which makes it the only
/// acceleration entry point that takes a coordinate; internally every source forms its displacement with `Offset::between(r_j, probe)`
/// and only then computes `1/r²` - the force law itself still sees only relative quantities ([ P0]).
///
/// `exclude_handle` is skipped (usually the rigid body the point particle belongs to), avoiding a self-attraction singularity.
/// `softening_sq` is the squared Plummer scale added to the denominator (`r² + ε²`); 0 means no softening beyond the
/// near-field policy below.
///
/// `source_positions` / `source_rotations` are two snapshot tables indexed by arena index
/// (built together by `integrator::snapshot_source_positions` and `refresh_n_body_sources`), giving the source rigid bodies' centre-of-mass
/// coordinates (`Position`) and orientations respectively; the matching source snapshot is looked up by `RigidBodyHandle`.
/// The `Fn` closure shape is kept so the lookup inside is `O(1)` and the arguments are not passed around repeatedly.
///
/// **Irregular mass distributions are supported in place**: for a source carrying `points: Vec<MassPoint>`, at close range (within
/// `src.near_field_threshold()` of the centre) the field is summed as `a = Σ G·mᵢ·dᵢ/|dᵢ|³` (each point's world coordinate
/// = source centre + its `local_offset` rotated by the orientation); far away, or for a source without `points`, it reduces to a single-point
/// monopole (the same as the historical behaviour).
///
/// # Near-field policy: the engine's hard cutoff, not softening
///
/// A source (or an irregular point) whose **squared** distance, softening included, is below `1 m²` contributes
/// **nothing**: `dist_sq = |d|² + softening_sq; if dist_sq < 1.0 { skip }`. That is word for word the rule the engine
/// applies in [`crate::integrator::total_acceleration`] and in
/// [`crate::integrator::n_body_acceleration_reduce`] (both documented as bit-identical), and this function used to
/// disagree with them: it applied Plummer softening on its own, so the same scene produced a finite "surface" pull
/// here and zero acceleration in the world step. Two answers for one force law is the kind of divergence that never
/// surfaces until a trajectory is compared against a hand calculation, so the softening was removed here rather than
/// added there.
///
/// Note the asymmetry, which is deliberate and is not a second policy: [`point_mass_acceleration`] and
/// [`celestial_acceleration`] keep the Plummer branch, because **that is what the engine's celestial segment calls**
/// - softening inside a body is the engine's own behaviour there.
///
/// # Status
///
/// This is a standalone pure-function entrance, not a step of the engine: `CosmosWorld` evaluates mutual attraction
/// through [`crate::integrator::total_acceleration`] (which carries the SIMD and ordered-parallel routes, all kept
/// bit-identical to the serial fold). The two produce the **same bits** for the same inputs; the test
/// `n_body_matches_the_engine_path_bit_for_bit` pins that, so the remaining duplicate of the rule cannot drift.
///
/// [ P0]: ../../../devlog/CHANGE_LOG.md
#[inline]
pub fn n_body_acceleration(
    probe: Position,
    sources: &[NBodySource],
    exclude_handle: RigidBodyHandle,
    source_positions: impl Fn(RigidBodyHandle) -> Position,
    source_rotations: impl Fn(RigidBodyHandle) -> Rotation,
    softening_sq: f64,
) -> Vector {
    let mut acc = Vector::ZERO;
    for src in sources {
        if src.handle == exclude_handle || src.gm <= 0.0 {
            continue;
        }
        let r_j = source_positions(src.handle);
        let d = Offset::between(r_j, probe);
        // The engine's near-field rule: the **softened** squared distance decides, and below 1 m² the source is
        // skipped outright. `dist` then feeds both the irregular near-field test and the monopole term.
        let dist_sq = d.length_squared() + softening_sq;
        if dist_sq < 1.0 {
            continue;
        }
        let dist = dist_sq.sqrt();
        // Near-field irregular branch: when the distance to the source centre is ≤ near_field_threshold and the source has discrete points,
        // sum Σ G·mᵢ·dᵢ/|dᵢ|³ (capturing the directional pull of a non-spherical distribution).
        let near_threshold = src.near_field_threshold();
        if !src.points.is_empty() && near_threshold > 0.0 && dist <= near_threshold {
            let rot = source_rotations(src.handle);
            let mut acc_local = Vector::ZERO;
            for mp in &src.points {
                if mp.gm <= 0.0 {
                    continue;
                }
                // The point's world coordinate = source centre + orientation rotation × local offset
                let world = r_j + Offset::rotated(mp.local_offset, rot);
                let d_i = Offset::between(world, probe);
                // Each discrete point follows the same near-field rule as a whole source.
                let dist_sq_i = d_i.length_squared() + softening_sq;
                if dist_sq_i < 1.0 {
                    continue;
                }
                let dist_i = dist_sq_i.sqrt();
                acc_local += d_i.to_vector() * (mp.gm / (dist_sq_i * dist_i));
            }
            acc += acc_local;
        } else {
            // Far field, or no points: a single monopole `a = gm · d / dist³` (equivalent in the far field by Newton's shell theorem)
            acc += d.to_vector() * (src.gm / (dist_sq * dist));
        }
    }
    acc
}

/// Recover the gravitational parameter from a mass, `gm = G · mass` (consistent with `mps_formula::celestial_data::G`).
#[inline]
pub fn gm_from_mass(mass: f64) -> f64 {
    G * mass
}
