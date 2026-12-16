//! `CosmosWorld` - a space physics scene on top of `rapier3d-f64`.
//!
//! It mirrors the field layout of [`mps_core::rapier::world::PhysicsWorld`] but drops the C ABI /
//! shared arena / force-law registry / event hooks, keeping only the rapier backend a space simulation needs
//! plus:
//! - a set of registered celestial gravity sources ([`CelestialSource`])
//! - a set of point-mass sources taking part in n-body mutual attraction ([`NBodySource`])
//! - optional per-body configuration of the environmental perturbations (atmospheric drag, solar radiation pressure)
//!
//! The advance loop [`CosmosWorld::step`]: before each physics substep it accumulates, for every dynamic rigid body, the total **force** of
//! "celestial gravity + n-body mutual attraction + environmental perturbations" (acceleration × mass),
//! and then hands it to `PhysicsPipeline::step` to do rapier's usual integration / constraint solving.

use crate::arena::{
    CommandType, MPS_COSMOS_CMD_PROTOCOL_VERSION, QUAT_NORM_TOLERANCE, SharedArena,
};
use crate::error::{ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_UNSUPPORTED, set_error};
use crate::frame_scope::{FrameLocalState, FrameScope};
use crate::frames::{Anchored, FrameError, FrameId};
use crate::gravity::{CelestialSource, NBodySource, celestial_acceleration, gm_from_mass};
use crate::offset::{Offset, Position};
use crate::orbit::BodyState;
use crate::perturbation::{
    atmospheric_drag_force, dynamical_friction_force, solar_pressure_force,
    solar_wind_pressure_force,
};
use mps_formula::astrophysics::{hill_sphere_radius, roche_limit_report};
use mps_formula::celestial_data::{AU, CelestialBody, G, MOONS, Moon};
use mps_formula::ffi::RocheLimitReport;
use rapier3d::math::Pose;
use rapier3d::prelude::RigidBodyType;
use rapier3d::prelude::{
    BroadPhaseBvh, CCDSolver, ColliderHandle, ColliderSet, ImpulseJointSet, IntegrationParameters,
    IslandManager, MultibodyJointSet, NarrowPhase, PhysicsPipeline, RigidBody, RigidBodyBuilder,
    RigidBodyHandle, RigidBodySet, Rotation, Vector,
};
use rayon::prelude::*;

/// §6: a 64B cache-line aligned `(Vector, f64)` SOA table (`scratch_source_pos_gm`).
/// The hot path (all-monopole far field) reads only this contiguous table, and 64B alignment of the first element reduces the unaligned-load
/// penalty in large-M scenes. Zero bit-identical risk (only the allocation alignment changes, not the data).
///
/// `allocator_api` (a custom `Allocator`) is not stable yet, so aligned allocation is hand-written: it delegates to
/// `std::alloc`, raising any requested align to a multiple of 64; `reserve` growth uses the aligned allocation too.
/// Every element is `Copy` (`Vector` = `DVec3`, `f64`), so `Drop` needs no per-element destructor.
pub(crate) struct AlignedPosGm {
    ptr: std::ptr::NonNull<(Vector, f64)>,
    len: usize,
    cap: usize,
}

impl AlignedPosGm {
    pub(crate) fn new() -> Self {
        // Empty buffer: the ptr is a dangling placeholder (len=cap=0, never dereferenced); the first `reserve` allocates.
        Self {
            ptr: std::ptr::NonNull::dangling(),
            len: 0,
            cap: 0,
        }
    }

    /// Ensure the capacity is ≥ `len + additional`, growing geometrically with 64B alignment when it is not.
    pub(crate) fn reserve(&mut self, additional: usize) {
        let need = self.len + additional;
        if need <= self.cap {
            return;
        }
        let new_cap = (self.cap * 2).max(need).max(8);
        let new_layout = Self::layout(new_cap);
        let new_ptr = if self.cap == 0 {
            unsafe { std::alloc::alloc(new_layout) }
        } else {
            let old_layout = Self::layout(self.cap);
            unsafe {
                std::alloc::realloc(self.ptr.as_ptr() as *mut u8, old_layout, new_layout.size())
            }
        };
        if new_ptr.is_null() {
            std::alloc::handle_alloc_error(new_layout);
        }
        self.ptr = std::ptr::NonNull::new(new_ptr as *mut (Vector, f64)).unwrap();
        self.cap = new_layout.size() / std::mem::size_of::<(Vector, f64)>();
    }

    pub(crate) fn clear(&mut self) {
        self.len = 0;
    }

    pub(crate) fn push(&mut self, v: (Vector, f64)) {
        if self.len == self.cap {
            self.reserve(1);
        }
        unsafe { self.ptr.as_ptr().add(self.len).write(v) };
        self.len += 1;
    }

    pub(crate) fn as_slice(&self) -> &[(Vector, f64)] {
        unsafe { std::slice::from_raw_parts(self.ptr.as_ptr(), self.len) }
    }

    #[allow(dead_code)]
    pub(crate) fn len(&self) -> usize {
        self.len
    }

    /// Raise the layout of `len` elements to 64B alignment.
    fn layout(cap: usize) -> std::alloc::Layout {
        std::alloc::Layout::array::<(Vector, f64)>(cap)
            .expect("AlignedPosGm capacity overflow")
            .align_to(64)
            .expect("align_to(64) must succeed")
            .pad_to_align()
    }
}

impl std::fmt::Debug for AlignedPosGm {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AlignedPosGm")
            .field("len", &self.len)
            .field("cap", &self.cap)
            .finish()
    }
}

impl Drop for AlignedPosGm {
    fn drop(&mut self) {
        if self.cap == 0 {
            return;
        }
        let layout = Self::layout(self.cap);
        unsafe { std::alloc::dealloc(self.ptr.as_ptr() as *mut u8, layout) };
    }
}

/// The environmental perturbation configuration of one rigid body.
///
/// `PartialEq` is derived so a world archive can be compared after a round trip (the archive
/// stores every field, and "the same configuration" has to be checkable); it is a plain `==`
/// comparison, so a round trip that changed a bit pattern without changing the value would not be
/// caught by it - the archive test compares the scalars bit for bit for that reason.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PerturbationConfig {
    /// Atmospheric drag coefficient Cd.
    pub drag_coefficient: f64,
    /// Frontal cross-sectional area (m²).
    pub area: f64,
    /// Whether that body's atmospheric drag is applied. It needs `central_body` to be set in order to get a density.
    pub enable_drag: bool,
    /// Radiation-pressure coefficient Cr.
    pub reflectivity: f64,
    /// Illuminated cross-sectional area (m²).
    pub optical_area: f64,
    /// Whether solar radiation pressure is applied.
    pub enable_solar: bool,
    /// Solar-wind proton number density (n / m³), typically 5e6 (the quiescent solar wind at 1 AU).
    pub solar_wind_proton_density: f64,
    /// Solar-wind bulk velocity (m/s), typically 400-800.
    pub solar_wind_speed: f64,
    /// Effective frontal area towards the solar wind (m²).
    pub solar_wind_area: f64,
    /// Whether the solar-wind dynamic pressure is applied.
    pub enable_solar_wind: bool,
    /// Background medium density (kg/m³), for Chandrasekhar dynamical friction.
    pub friction_background_density: f64,
    /// Coulomb logarithm ln Λ, typically 2-10.
    pub friction_coulomb_log: f64,
    /// Whether dynamical friction is applied.
    pub enable_dynamical_friction: bool,
    /// Whether eclipse (shadow-cone) attenuation is applied to radiation pressure and the solar wind. The occluder is the localized
    /// `central_body` (radius `equatorial_radius`) and the light source is `sun_position`. Off by default -> the existing radiation-pressure /
    /// solar-wind output is bit-identical (satisfying the "original method unchanged" iron rule). When on, a spacecraft entering the central body's umbra
    /// sees the force decay to 0, with a geometric linear transition inside the penumbra. Pure geometry, it changes no non-eclipse behaviour.
    pub enable_eclipse: bool,
    /// Whether the Hut (1981) equilibrium-tide despinning torque is applied (tidal evolution: spin synchronisation). Off by default
    /// -> the existing output is bit-identical. Turning it on needs `central_body` as the tidal companion (with none it is silently skipped).
    pub enable_tidal: bool,
    /// Tidal Love number k2 (dimensionless): Earth 0.299, the Moon 0.024, Galilean moons 0.5+ typically.
    pub love_number_k2: f64,
    /// Tidal quality factor Q (dissipation): ocean tides on Earth 12, the solid Earth ~100+, the Moon ~30 typically.
    pub tidal_q: f64,
    /// Radius of the tidally deformed body (m), used by the `R⁵` scaling of the torque strength.
    pub tidal_radius: f64,
}

impl Default for PerturbationConfig {
    fn default() -> Self {
        Self {
            drag_coefficient: 2.2,
            area: 0.0,
            enable_drag: false,
            reflectivity: 1.3,
            optical_area: 0.0,
            enable_solar: false,
            solar_wind_proton_density: 0.0,
            solar_wind_speed: 0.0,
            solar_wind_area: 0.0,
            enable_solar_wind: false,
            friction_background_density: 0.0,
            friction_coulomb_log: 0.0,
            enable_dynamical_friction: false,
            enable_eclipse: false,
            enable_tidal: false,
            love_number_k2: 0.299,
            tidal_q: 12.0,
            tidal_radius: 0.0,
        }
    }
}

/// Upper bound on the number of catch-up steps.
///
/// A very long gap degenerates into large steps with lower accuracy: this path serves "catch up a few hours or days offline",
/// while genuine month- or year-spanning propagation should use an analytic model instead of grinding through every `dt`.
///
pub const MAX_CATCH_UP_STEPS: u32 = 4096;

/// Resolution of the timestamp: how many **microseconds** per second.
///
/// The timestamp is an `i64` rather than an f64: at `t ≈ 1e12 s` (about 30 000 years) the ulp of f64 is already
/// `1.2e-4 s`, and further out not even milliseconds are representable - while the timestamp is **part of the archive**, and once it loses precision
/// "how far behind is this domain" can never be worked out. An integer tick has no such problem.
///
/// Microseconds are the intersection of two constraints: `i64` microseconds span about ±292 000 years (enough on cosmic scales),
/// while nanoseconds span only ±292 years (a single galactic simulation can overflow that).
///
pub const TIME_MICROS_PER_SEC: i64 = 1_000_000;

/// Seconds (f64) -> timestamp ticks (`i64` microseconds), rounded and saturated.
///
/// `dt` is floating point anyway, so **this step** necessarily rounds once; but the timestamp itself accumulates as an integer,
/// so the error does not grow with time (≤ 0.5 µs per step, mutually independent, unlike floating-point accumulation drifting one way).
pub fn micros_from_seconds(seconds: f64) -> i64 {
    if !seconds.is_finite() {
        return 0;
    }
    let scaled = seconds * TIME_MICROS_PER_SEC as f64;
    if scaled >= i64::MAX as f64 {
        i64::MAX
    } else if scaled <= i64::MIN as f64 {
        i64::MIN
    } else {
        scaled.round() as i64
    }
}

/// Timestamp ticks (`i64` microseconds) -> seconds (f64). For physical computation only - do **not** store it back.
pub fn seconds_from_micros(micros: i64) -> f64 {
    micros as f64 / TIME_MICROS_PER_SEC as f64
}

/// The configuration of a space world.
#[derive(Clone, Debug)]
pub struct CosmosWorldConfig {
    /// Global acceleration anchor (usually ZERO: a space scene has no uniform gravity, gravity comes from the celestial sources).
    pub gravity: Vector,
    /// Integration step (seconds).
    pub dt: f64,
    /// Constraint-solver iteration count.
    pub solver_iterations: u32,
    /// CCD substeps.
    pub ccd_substeps: u32,
    /// Softening square term for n-body mutual attraction (m²), avoiding a 1/r² divergence when two bodies come arbitrarily close.
    ///
    /// The physical "hard cutoff" of gravity (the `dist_sq < 1.0` skip inside `integrator.rs`) only takes effect within
    /// 1 m, which never happens at real spacecraft separations; but in a close two-body encounter (formation
    /// flying, a docking approach) a `softening_sq = 0` would make 1/r² spike transiently in the numerics.
    /// The default `1e3` m² (a softening length of about 31.6 m) is imperceptible at kilometre-scale orbital separations and only caps
    /// the numerics at very close range. Setting it to `0.0` disables softening entirely (leaving only the 1 m hard cutoff).
    pub n_body_softening_sq: f64,
    /// The n-body central body (used by the environmental perturbations for the atmospheric density / Sun-direction reference).
    /// With `None`, no central-body-based environmental perturbation is applied.
    pub central_body: Option<&'static mps_formula::celestial_data::CelestialBody>,
    /// Orbital integration mode (a higher-order symplectic integrator by default, with long-arc phase error pressed down to O(dt⁴)).
    ///
    /// - [`OrbitIntegration::RapierForce`]: feeds the total force to rapier with `add_force`,
    ///   going through semi-implicit Euler. Simple, but the long-arc phase error is large (one LEO lap at a 1 s step drifts ~700 km).
    /// - [`OrbitIntegration::Verlet`]: celestial gravity + n-body mutual attraction are integrated explicitly with velocity-Verlet
    ///   and written straight back into `translation`/`linvel`; rapier only handles collision / constraints / orientation.
    ///   Second-order symplectic, long-arc phase error converging as dt², ~10⁻¹⁰ energy error per step. Drag and radiation pressure fold into
    ///   the acceleration function.
    /// - [`OrbitIntegration::Yoshida4`]: the Yoshida 4th-order symplectic integrator, a 3-stage composite leapfrog.
    ///   ~10⁻¹⁴ energy error per step with phase error converging as dt⁴. It costs 2 more acceleration evaluations per step than Verlet,
    ///   but gains two orders of magnitude of accuracy per step, and it is the default mode.
    /// - [`OrbitIntegration::ForestRuth8`]: the Forest-Ruth 8th-order symplectic integrator, a 15-stage composite of
    ///   McLachlan coefficients. ~10⁻¹⁶ energy error per step (approaching the f64 limit). Its compute cost is about
    ///   15 times Verlet's, which suits long-arc high-precision navigation.
    /// - [`OrbitIntegration::Yoshida4Kahan`] / [`ForestRuth8Kahan`]: on top of the corresponding higher-order
    ///   integrator they add Kahan-compensated accumulation of the position/velocity increments, lowering the rounding that builds up over a long arc
    ///   (thousands to tens of thousands of steps) from ~√N·ε to ~ε, raising long-arc closure accuracy by another 1-3 orders of magnitude.
    pub orbit_integration: OrbitIntegration,
    /// Internal substeps per whole step: one `step(dt)` performs `substeps` smaller integration steps of
    /// `dt/substeps` seconds each. More substeps means less phase error; 1 substep walks a whole step within `dt`
    /// (the stages inside the integrator are set by its own order and are not split further).
    /// It applies to every non-`RapierForce` mode.
    pub verlet_substeps: u32,
    /// Whether periapsis-adaptive substeps are enabled. When they are, a rigid body near the central body's periapsis
    /// (`r < 2·r_eq`) gets dynamically refined substeps from `mps_formula::integrators::adaptive_step_size` using a one-step error estimate × `adaptive_tolerance`;
    /// near apoapsis `verlet_substeps` still dominates. Off by default - imperceptible on near-circular orbits, and elliptic / transfer orbits save compute.
    ///
    pub adaptive_substeps: bool,
    /// Target single-step relative error of the adaptive substeps. Typically `1e-9`. Only effective with
    /// `adaptive_substeps = true`.
    pub adaptive_tolerance: f64,
    /// Relativistic post-Newtonian (1PN/2PN) corrections of the central body's gravity.
    ///
    /// On a low-Earth orbit the 1PN magnitude is ~10⁻⁹, imperceptible in most scenes; on high orbits or during a close solar periapsis pass
    /// the phase correction becomes clearly observable. Defaults to `None`.
    pub relativistic_correction: RelativisticCorrection,
}

/// Orbital integration mode.
///
/// The order and per-step energy error are typical magnitudes (one LEO lap), given as selection guidance; the actual accuracy still depends on
/// the substep count, the orbital eccentricity and the perturbation model. Every non-`RapierForce` mode bypasses rapier's force
/// laws; [`crate::integrator`] integrates explicitly and writes back `translation`/`linvel`, while rapier
/// only runs collision / constraints / orientation.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum OrbitIntegration {
    /// Takes rapier's `add_force` path with semi-implicit Euler. First order, ~10⁻⁵ per step.
    /// Only as a compatibility / reference path.
    RapierForce,
    /// Explicit velocity-Verlet (second-order symplectic leapfrog for conservative forces), ~10⁻¹⁰ per step.
    /// Dissipative/rotating-frame terms follow the separate stage policy documented in `integrator` and do not inherit this order claim.
    Verlet,
    /// Yoshida's 4th-order symplectic integrator for conservative forces (3-stage composite leapfrog), ~10⁻¹⁴ per step. The default.
    /// Velocity-dependent perturbations freeze the substep-start velocity and do not inherit the conservative order claim.
    #[default]
    Yoshida4,
    /// Forest-Ruth 8th-order symplectic integrator for conservative forces (15 McLachlan stages), ~10⁻¹⁶ per step.
    /// Velocity-dependent perturbations freeze the substep-start velocity and do not inherit the conservative order claim.
    ForestRuth8,
    /// Yoshida 4 plus Kahan-compensated long-arc position/velocity accumulation.
    Yoshida4Kahan,
    /// Forest-Ruth 8 plus Kahan-compensated long-arc position/velocity accumulation.
    ForestRuth8Kahan,
}

/// The relativistic post-Newtonian correction mode for the central body's gravity.
///
/// Added on top of the central gravity term of `total_acceleration`; the n-body and perturbation terms are not corrected
/// (many-body relativistic models are algorithmically complex and physically weak, and are out of cosmos's scope).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RelativisticCorrection {
    /// No relativistic correction (the default).
    #[default]
    None,
    /// 1PN first-order post-Newtonian correction (the dominant term for periapsis precession).
    OnePN,
    /// 2PN second-order post-Newtonian correction (for high-precision ephemerides in the solar system).
    TwoPN,
    /// The full 1PN + 2PN correction.
    Full,
}

impl Default for CosmosWorldConfig {
    fn default() -> Self {
        Self {
            gravity: Vector::ZERO,
            dt: 1.0 / 60.0,
            solver_iterations: 4,
            ccd_substeps: 4,
            n_body_softening_sq: 1e3,
            central_body: None,
            orbit_integration: OrbitIntegration::default(),
            verlet_substeps: 1,
            adaptive_substeps: false,
            adaptive_tolerance: 1e-9,
            relativistic_correction: RelativisticCorrection::default(),
        }
    }
}

/// One flight-controlled body's state, snapshotted around `pipeline.step` on the `RapierForce` path.
///
/// The controller owns a body's pose and velocities, but `pipeline.step` integrates **every**
/// awake dynamic body itself (its gravity plus its velocity), so a flown body would be advanced
/// twice: once by [`crate::flight::FlightController::step`] and once by rapier. The snapshot is
/// what `step_via_rapier_force` writes back after the pipeline ran, so the step ends with exactly
/// the controller's state.
///
/// `sleeping` travels with the state because rapier's own sleep path zeroes a body's velocities:
/// a body that fell asleep inside `pipeline.step` has to be woken (or re-slept) to end the step in
/// the state the controller left it in, not merely with the right numbers.
#[derive(Clone, Copy, Debug)]
struct FlightStateSnapshot {
    /// The flown body.
    handle: RigidBodyHandle,
    /// Pose (translation + rotation; `set_position` writes `next_position` as well).
    pose: Pose,
    /// Linear velocity (m/s).
    linvel: Vector,
    /// Angular velocity (rad/s).
    angvel: Vector,
    /// Whether the body was asleep before `pipeline.step` ran.
    sleeping: bool,
}

/// The space physics world. Every public API manages the internal `RigidBodySet` and friends itself.
///
/// `Clone` is hand-written (not derived) because `PhysicsPipeline` does not implement `Clone` - it is a
/// stateless working object (it rebuilds temporary structures inside every `step`), so cloning can simply restore it with `::new()`.
/// Use case: scene snapshots and rollback (undo in a simulator, parallel Monte Carlo worlds).
/// The cost is a deep copy of the whole body/collider set; very large scenes should consider `Arc`-sharing the read-only configuration.
pub struct CosmosWorld {
    pipeline: PhysicsPipeline,
    gravity: Vector,
    integration_parameters: IntegrationParameters,
    islands: IslandManager,
    broad_phase: BroadPhaseBvh,
    narrow_phase: NarrowPhase,
    bodies: RigidBodySet,
    colliders: ColliderSet,
    impulse_joints: ImpulseJointSet,
    multibody_joints: MultibodyJointSet,
    ccd_solver: CCDSolver,
    /// Upstream (rapier v0.36) soft-body set. mps-cosmos never creates soft
    /// bodies; `PhysicsPipeline::step` still takes a `SoftBodySet`, so this stays
    /// empty and exists only to satisfy the signature.
    upstream_soft_bodies: rapier3d::prelude::SoftBodySet,

    celestials: Vec<CelestialSource>,
    n_body_sources: Vec<NBodySource>,
    n_body_softening_sq: f64,
    central_body: Option<&'static mps_formula::celestial_data::CelestialBody>,

    /// Per-body environmental perturbation configuration, stored by the handle's arena index.
    perturbations: Vec<Option<PerturbationConfig>>,
    /// The Sun's position in the world (for the radiation-pressure direction), at the origin by default.
    sun_position: Vector,
    /// Orbital integration mode (see [`CosmosWorldConfig::orbit_integration`]).
    orbit_integration: OrbitIntegration,
    /// Verlet substep count.
    verlet_substeps: u32,
    /// Periapsis-adaptive substep switch.
    adaptive_substeps: bool,
    /// Adaptive-substep target error.
    adaptive_tolerance: f64,
    /// Relativistic correction mode.
    relativistic_correction: RelativisticCorrection,
    /// Per-body Kahan compensated accumulator state, stored by arena index. Used only in the `*Kahan` integration
    /// modes, holding `(position_accum, velocity_accum)`; in other modes it is lazily left empty.
    kahan_state: Vec<Option<(mps_formula::math::KahanVec3, mps_formula::math::KahanVec3)>>,

    /// Reusable working buffer of the explicit integrator path: it holds the dynamic body tuples for this substep,
    /// `(handle, pos, vel, mass, perturbation)`. Each substep does `clear()` + `extend()`,
    /// reusing one allocation across substeps and frames and removing the `Vec::with_capacity` churn per frame per substep.
    /// The gain is clear when the proportion of static / fixed rigid bodies is high and the dynamic body count is stable.
    scratch_tasks: Vec<(
        RigidBodyHandle,
        Vector,
        Vector,
        f64,
        Option<PerturbationConfig>,
    )>,
    /// Reusable buffer for `collect_dynamic_tasks`'s "list of dynamic body handles". Each substep does `clear()`
    /// followed by a `par_extend` into the same memory. The old implementation did `self.scratch_tasks = collected` every substep,
    /// reassigning a brand-new `Vec`, which caused several heap allocations per frame per substep and broke the A1/A2 "zero heap allocation
    /// in steady state" goal; now this buffer receives the handle list and `par_extend` moves it into `scratch_tasks`, so nothing is
    /// created or reassigned. It lives as long as `scratch_tasks` and its capacity settles with the working set.
    scratch_handles: Vec<RigidBodyHandle>,
    /// Reusable buffer for the n-body source position snapshot: `clear()` + write on demand each substep, reused across substeps.
    scratch_source_positions: Vec<Vector>,
    /// Reusable endpoint snapshot for the synchronous velocity-Verlet kick.
    scratch_endpoint_source_positions: Vec<Vector>,
    /// The compact SOA table (same order as `n_body_sources`): `(source world pose, gm)`. Only when
    /// `!has_irregular_sources` (all monopole) does the hot loop read it instead of looking up
    /// `source_positions[src_idx]` + `src.gm` per source, improving cache locality. The order is exactly that of
    /// `n_body_sources` -> the accumulation order is unchanged -> **numerically inert (bit-identical)**.
    /// With an irregular source present the table is unused and the hot loop takes `n_body_sources`'s original path.
    scratch_source_pos_gm: AlignedPosGm,
    /// Endpoint counterpart of `scratch_source_pos_gm`, retaining the same aligned hot-path layout.
    scratch_endpoint_source_pos_gm: AlignedPosGm,
    /// Reusable buffer for the n-body source orientation snapshot (written in step with `scratch_source_positions`): each substep
    /// refreshes it once, for transforming the near-field `points` of irregular mass distributions.
    /// `clear()` + write `body.rotation()` by arena index, so that the near-field branch of irregular mass distributions
    /// can map a point's `local_offset` into world coordinates.
    scratch_source_rotations: Vec<Rotation>,
    /// An **already localised** n-body source position table for in-frame probes (same length and
    /// indices as `scratch_source_positions`), lowered into the probe's frame through the nearest common ancestor.
    ///
    /// It is refreshed per probe only inside `advance_framed_bodies`; the root-frame path always reads
    /// `scratch_source_positions`. Keeping them apart is mandatory: a table in root-frame terms, on a 5-level chain,
    /// reduces a `1e11 m` separation to a single significant digit (see `prepare_frame_view`).
    ///
    scratch_source_positions_local: Vec<Vector>,
    /// The compact SOA table corresponding to [`Self::scratch_source_positions_local`] (same order as
    /// `n_body_sources`), used by the all-monopole hot path.
    scratch_source_pos_gm_local: AlignedPosGm,
    /// An **already localised** celestial source coordinate table for in-frame probes (same order as `celestials`).
    /// `None` means a different root, and the caller must skip that source.
    scratch_celestial_local: Vec<Option<Vector>>,
    /// Original endpoint coordinates for precise frame-aware force differences.
    scratch_celestial_force_positions: Vec<Option<crate::integrator::FramePosition>>,
    scratch_n_body_force_positions: Vec<Option<crate::integrator::FramePosition>>,
    /// The **already localised** Sun position for in-frame probes (used by the radiation-pressure perturbation).
    scratch_sun_local: Vector,
    /// On the explicit integration path the poses of colliders attached to rigid bodies have to be written back. Before P1.7 every step
    /// collected all colliders with a parent into a `Vec::new()` and discarded it - now it is reused across steps:
    /// `clear()` + push, removing the per-step heap allocation. The elements are `(collider_handle, world_pose)`.
    scratch_collider_updates: Vec<(ColliderHandle, Pose)>,
    /// Kahan accumulator snapshot buffer reused across substeps: it holds the per-body `(kp, kv)` (both `Copy`) that stage 3.5 of `explicit_substep`
    /// copies out of `kahan_state`. Each substep does `clear()` +
    /// rewrite, removing the `Vec::with_capacity` heap churn per substep (zero allocation in steady state).
    kahan_src_buf: Vec<Option<(mps_formula::math::KahanVec3, mps_formula::math::KahanVec3)>>,
    /// Parallel precomputation buffer reused across substeps: it holds each body's `(a0, higher-order advance, Kahan advance)` triple.
    /// `scratch_tasks.par_iter()` extends it in place through `Vec::par_extend` into the same memory,
    /// removing the `Vec::with_capacity` + `collect()` allocation of every substep.
    advance_buf: Vec<(
        Vector,
        Option<(Vector, Vector)>,
        Option<(
            Vector,
            Vector,
            mps_formula::math::KahanVec3,
            mps_formula::math::KahanVec3,
        )>,
    )>,
    /// Whether this world contains an "irregular mass distribution" n-body source (with `points` and
    /// `near_field_threshold > 0`). Only when such a source exists can the near-field O(P) branch of the hot-loop
    /// n-body mutual attraction fire. It is recomputed by `refresh_n_body_sources` every time (a pure read-only
    /// aggregation with no extra allocation). When `false`, `total_acceleration` skips the per-source
    /// `!src.points.is_empty() && near_threshold > 0.0` test (the common all-monopole path), an equivalent
    /// short-circuit - that branch could not fire when it is `false` anyway, so it is numerically inert.
    has_irregular_sources: bool,

    /// The optional shared-memory arena (a zero-copy Java->Rust command channel + a zero-copy Rust->Java
    /// state read-back). Created by `create_shared_arena` and living as long as the world; `step`
    /// drains the Java commands at the head and flushes the body slots at the tail. With `None` the arena path is not taken.
    shared_arena: Option<Box<crate::arena::SharedArena>>,
    /// Mapping from the arena index (`bodies` insertion ordinal) to this world's `RigidBodyHandle`.
    /// It is rebuilt incrementally only when `bodies.len()` changes (the insertion order is stable, so the mapping is stable).
    arena_idx_map: Vec<RigidBodyHandle>,
    /// `bodies.len()` at the last `arena_idx_map` rebuild, used to decide whether one is needed.
    arena_idx_map_body_count: usize,
    /// The per-arena-index command force (AddForce) drained in, stored by arena index.
    /// The explicit integrator path injects it as an extra acceleration (`command force / mass`) in `explicit_substep`;
    /// the RapierForce path re-applies it after every substep's `reset_forces` (see
    /// `step_via_rapier_force`), otherwise the command force would only act in the first substep. Cleared at the tail of every `step`.
    arena_cmd_forces: Vec<Option<Vector>>,
    /// The command torque (AddTorque) drained in, keyed the same as `arena_cmd_forces` (the rapier
    /// slot number). The RapierForce path re-applies it every substep; the explicit path does not integrate angular motion and does not consume it.
    /// Cleared at the tail of every `step`.
    arena_cmd_torques: Vec<Option<Vector>>,

    /// Per-body flight controllers (the `cosmos_flight_*` entries), stored by the handle's arena
    /// slot index — the same convention as `perturbations` and `kahan_state`, and for the same
    /// reason: Rapier's `Arena::remove` leaves a tombstone and reuses the slot number for the next
    /// body, so a controller must be cleared with the body or a new body in the reused slot would
    /// inherit the old one's rotor and pilot inputs.
    ///
    /// A controller is scene state, not configuration: `restore_world_in_place` clears it with the
    /// body set and then re-creates the controllers the archive carries (their **configuration**
    /// only - see [`crate::world_store::ArchivedFlightController`]), and `clone_shallow` drops it
    /// (it drops the bodies).
    flight_controllers: Vec<Option<crate::flight::controller::FlightController>>,

    /// Reusable snapshot of the bodies a flight controller owns, refilled around every
    /// `pipeline.step` on the `RapierForce` path (see [`Self::step_via_rapier_force`]).
    ///
    /// Rapier integrates every awake dynamic body inside `pipeline.step`, including the bodies the
    /// flight layer already advanced; the snapshot is the state written back afterwards. `clear()`
    /// + refill reuses one allocation across steps, so steady state allocates nothing.
    scratch_flight_snapshots: Vec<FlightStateSnapshot>,

    /// Mirror of the radio sub-world's transceiver table (written by the v9 archive).
    ///
    /// [`crate::radio::RadioWorld`] keeps its node table private and only exposes node **ids**,
    /// while the archive has to write the whole node (position / velocity / beam angles / gains /
    /// owner). This is the authoritative copy the three mutation entries
    /// ([`Self::radio_register_node`], [`Self::radio_set_nodes`], [`Self::radio_unregister_node`])
    /// keep in step with the sub-world, in the same order; `None` radio (or a fresh `RadioWorld`)
    /// means an empty table. It is cleared with the sub-world on restore.
    radio_nodes: Vec<crate::radio::RadioNode>,

    /// The optional interstellar radio propagation sub-world. Advanced automatically at the tail of `step` (reading this world's rigid-body positions directly).
    radio: Option<crate::radio::RadioWorld>,

    /// The optional solar-activity (F10.7) modulation of the atmospheric density
    /// every drag evaluation uses (see [`crate::perturbation::SpaceWeather`]).
    ///
    /// **Off by default** (`None`), and `None` means "the modulation is never
    /// evaluated", not "multiplied by 1.0": a world that never calls
    /// [`CosmosWorld::set_space_weather`] produces exactly the density, the drag
    /// force and the trajectory it produced before space weather existed. It is
    /// scene configuration (like the central body), so it is copied by
    /// `clone` / `clone_shallow`, but it is **cleared** by
    /// `restore_world_in_place`: a reused world slot must not inherit the
    /// previous world's Sun, and it is not part of the archive either.
    space_weather: Option<crate::perturbation::SpaceWeather>,

    /// The optional **planet override** for the atmospheric density every drag evaluation reads.
    ///
    /// `None` (the default) means "infer the planet from the central body's name", which is how
    /// every scene has always worked: an Earth central body flies the US Standard Atmosphere
    /// 1976, a Mars/Titan/Jupiter one flies that planet's engineering profile. `Some(model)`
    /// forces that profile regardless of the central body's name, which is what a scene whose
    /// central body is not named after its planet (a renamed row, a fictional world, a probe
    /// flying another planet's atmosphere) needs.
    ///
    /// Like [`CosmosWorld::space_weather`] it is scene configuration: `None` means the selector's
    /// inference is used, not "multiply by 1.0", so a world that never calls
    /// [`CosmosWorld::set_atmosphere_model`] produces bit-for-bit the density it produced before
    /// the setting existed. Both drag paths (the explicit integrators' perturbation term and the
    /// `RapierForce` injection) read this one slot through `AccelContext`, so they can never
    /// disagree. It is copied by `clone` / `clone_shallow`, cleared by `restore_world_in_place`
    /// (a reused slot must not inherit the previous scene's planet) and is not part of the
    /// archive.
    atmosphere_model: Option<mps_formula::spaceflight::AtmosphereModel>,
    /// Frame scopes:
    /// the frame graph plus every body's authoritative in-frame state. **Zero cost when empty** - while `is_active() == false`
    /// every hot path below takes the branch that is bit-identical to before the change.
    frames: FrameScope,
    /// The cosmos timestamp (seconds, the **simulation time** since some epoch; ). `step(dt)` advances it,
    /// it goes to disk with the domain archive, and reloading uses it to decide "how much has to be caught up".
    ///
    /// An f64 rather than an integer count: dt is an f64 anyway, and on long arcs an accumulated f64 and "step count × dt" diverge,
    /// while what an archive needs is **the same timeline as the world**.
    timestamp_micros: i64,
    /// Load / unload and state caching for domains. A domain rarely changes, so it is **frame-level**
    /// static data and never enters the per-body per-step hot path; only the arena flush looks up once whether
    /// "the body's domain is unloaded".
    ///
    domains: crate::domain_registry::DomainRegistry,
}

/// The diagnostic result of one `step`. Callers used to have to guess from `step`'s silent return
/// "why did it not advance"; now they can tell directly.
///
/// The FFI side (`ffi::cosmos_world_step`) packs this enum into one `i32`: `>0` = milliseconds advanced,
/// `-1` = substeps finished, `-2/-3/-4` = the three `Skipped` variants. **The panic fallback sentinel is `i32::MIN`**
/// (`ffi::STEP_PANIC_SENTINEL`) - it cannot be confused with any legal encoding (the old implementation reused
/// `-2`, so a panic was decoded by the ABI as `Skipped(NonFinite)` and silently swallowed).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StepResult {
    /// `dt` seconds advanced normally (on the RapierForce path that is the input dt; on the Verlet path it is
    /// the whole step dt, since the internal substeps handle themselves).
    Stepped(f64),
    /// Split into `n` smaller steps of `dt/n` seconds (on the RapierForce path this is used
    /// when `dt > MAX_STEP_DT`).
    Substepped { substeps: u32, sub_dt: f64 },
    /// `dt` is illegal (NaN / ≤0 / over the single-step cap) and the whole step was skipped.
    Skipped(StepSkipReason),
}

/// Why `step` was skipped.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StepSkipReason {
    /// `dt` is NaN or infinite.
    NonFinite,
    /// `dt <= 0`.
    NonPositive,
    /// `dt` exceeds the single-step safety cap (currently 10 s, so that a "frame" accidentally fed in as "one hour"
    /// cannot make the integration diverge). For a longer advance, call `step` in a loop.
    TooLarge,
}

/// The maximum dt a single step allows (seconds). Beyond it the RapierForce path splits into substeps to keep accuracy;
/// the Verlet path controls substeps with `verlet_substeps` and is not bound by this cap.
const MAX_STEP_DT: f64 = 10.0;

/// The structured receipt of [`CosmosWorld::auto_recenter_report`].
///
/// With `executed = false` the `offset` is ZERO, but `pivot_position` / `distance`
/// are still valid - the host can use them to diagnose "why did it not trigger this time" (the distance was too small / the pivot
/// was invalid, in which case pivot_position is ZERO and distance is 0). `pivot_handle` is
/// packed as `(index << 32 | generation)`, matching the JNI `long pivot` convention.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AutoRecenterReport {
    /// Whether a recentre (translating the whole world) really happened this time.
    pub executed: bool,
    /// The actual translation applied (ZERO when not executed). Every absolute coordinate += offset.
    pub offset: Vector,
    /// The pivot's packed handle (echoed back for log reconciliation).
    pub pivot_handle: u64,
    /// The pivot's position before triggering (world coordinates, the value **before** the recentre).
    pub pivot_position: Vector,
    /// The pivot's distance from the origin (the value **before** the recentre).
    pub distance: f64,
}

impl CosmosWorld {
    pub fn new(config: CosmosWorldConfig) -> Self {
        let integration_parameters = IntegrationParameters {
            dt: config.dt,
            num_solver_iterations: config.solver_iterations as usize,
            max_ccd_substeps: config.ccd_substeps as usize,
            ..IntegrationParameters::default()
        };
        Self {
            pipeline: PhysicsPipeline::new(),
            gravity: config.gravity,
            integration_parameters,
            islands: IslandManager::new(),
            broad_phase: BroadPhaseBvh::new(),
            narrow_phase: NarrowPhase::new(),
            bodies: RigidBodySet::new(),
            colliders: ColliderSet::new(),
            impulse_joints: ImpulseJointSet::new(),
            multibody_joints: MultibodyJointSet::new(),
            ccd_solver: CCDSolver::new(),
            upstream_soft_bodies: rapier3d::prelude::SoftBodySet::new(),
            celestials: Vec::new(),
            n_body_sources: Vec::new(),
            n_body_softening_sq: config.n_body_softening_sq,
            central_body: config.central_body,
            perturbations: Vec::new(),
            sun_position: Vector::ZERO,
            orbit_integration: config.orbit_integration,
            verlet_substeps: config.verlet_substeps.max(1),
            adaptive_substeps: config.adaptive_substeps,
            adaptive_tolerance: config.adaptive_tolerance,
            relativistic_correction: config.relativistic_correction,
            kahan_state: Vec::new(),
            scratch_tasks: Vec::new(),
            scratch_handles: Vec::new(),
            scratch_source_positions: Vec::new(),
            scratch_endpoint_source_positions: Vec::new(),
            scratch_source_pos_gm: AlignedPosGm::new(),
            scratch_endpoint_source_pos_gm: AlignedPosGm::new(),
            scratch_source_rotations: Vec::new(),
            scratch_source_positions_local: Vec::new(),
            scratch_source_pos_gm_local: AlignedPosGm::new(),
            scratch_celestial_local: Vec::new(),
            scratch_celestial_force_positions: Vec::new(),
            scratch_n_body_force_positions: Vec::new(),
            scratch_sun_local: Vector::ZERO,
            scratch_collider_updates: Vec::new(),
            kahan_src_buf: Vec::new(),
            advance_buf: Vec::new(),
            has_irregular_sources: false,
            shared_arena: None,
            arena_idx_map: Vec::new(),
            arena_idx_map_body_count: 0,
            arena_cmd_forces: Vec::new(),
            arena_cmd_torques: Vec::new(),
            flight_controllers: Vec::new(),
            scratch_flight_snapshots: Vec::new(),
            radio_nodes: Vec::new(),
            radio: None,
            space_weather: None,
            // The planet override is scene configuration as well, and a fresh world infers.
            atmosphere_model: None,
            frames: FrameScope::new(),
            timestamp_micros: 0,
            domains: crate::domain_registry::DomainRegistry::new(),
        }
    }

    /// P2.18 / M5: shallow clone — copies the *configuration and parameters*
    /// (gravity, integration params, softening, central body ref, sun
    /// position, orbit-integration mode, substep settings, relativistic
    /// correction, kahan flag) but drops all runtime mutable body state
    /// (bodies, colliders, joints, celestials, n_body_sources,
    /// perturbations, kahan_state, scratch buffers).
    ///
    /// Produces an "all-parameters-copied, fresh-empty-physics-scene"
    /// world, suitable for:
    ///   - Rolling a parallel branch for Monte Carlo study
    ///   - Spawning an "advance-the-future-N-steps" overlay while keeping
    ///     the current world untouched (the predicted branch holds its
    ///     own bodies you can later `insert_body` into).
    ///   - Avoiding the ~5–10 ms deep-copy of a 1000-body `RigidBodySet`
    ///     that the full `Clone` impl pays when the caller never needs
    ///     to retain existing body geometry.
    ///
    /// Pipeline / islands / broad-phase / narrow-phase / ccd-solver are
    /// reset via `::new()` (mirroring the `Clone` impl's stance — these
    /// are stateless work objects rebuilt each `step`).
    ///
    /// **Warning**: `celestials` / `n_body_sources` are *not* preserved —
    /// callers must re-`add_celestial` / `add_n_body` on the shallow copy
    /// if those are still wanted (they reference body handles that would
    /// dangle once the body set is reset to empty anyway).
    pub fn clone_shallow(&self) -> Self {
        Self {
            pipeline: PhysicsPipeline::new(),
            gravity: self.gravity,
            integration_parameters: self.integration_parameters,
            islands: IslandManager::new(),
            broad_phase: BroadPhaseBvh::new(),
            narrow_phase: NarrowPhase::new(),
            bodies: RigidBodySet::new(),
            colliders: ColliderSet::new(),
            impulse_joints: ImpulseJointSet::new(),
            multibody_joints: MultibodyJointSet::new(),
            ccd_solver: CCDSolver::new(),
            upstream_soft_bodies: rapier3d::prelude::SoftBodySet::new(),
            // celestials / n_body_sources intentionally dropped: see doc above.
            celestials: Vec::new(),
            n_body_sources: Vec::new(),
            n_body_softening_sq: self.n_body_softening_sq,
            central_body: self.central_body,
            perturbations: Vec::new(),
            sun_position: self.sun_position,
            orbit_integration: self.orbit_integration,
            verlet_substeps: self.verlet_substeps,
            adaptive_substeps: self.adaptive_substeps,
            adaptive_tolerance: self.adaptive_tolerance,
            relativistic_correction: self.relativistic_correction,
            kahan_state: Vec::new(),
            // scratch buffers always begin empty on a fresh world (P0.2 / P1.7).
            scratch_tasks: Vec::new(),
            scratch_handles: Vec::new(),
            scratch_source_positions: Vec::new(),
            scratch_endpoint_source_positions: Vec::new(),
            scratch_source_pos_gm: AlignedPosGm::new(),
            scratch_endpoint_source_pos_gm: AlignedPosGm::new(),
            scratch_source_rotations: Vec::new(),
            scratch_source_positions_local: Vec::new(),
            scratch_source_pos_gm_local: AlignedPosGm::new(),
            scratch_celestial_local: Vec::new(),
            scratch_celestial_force_positions: Vec::new(),
            scratch_n_body_force_positions: Vec::new(),
            scratch_sun_local: Vector::ZERO,
            scratch_collider_updates: Vec::new(),
            kahan_src_buf: Vec::new(),
            advance_buf: Vec::new(),
            has_irregular_sources: false,
            shared_arena: None,
            arena_idx_map: Vec::new(),
            arena_idx_map_body_count: 0,
            arena_cmd_forces: Vec::new(),
            arena_cmd_torques: Vec::new(),
            // Flight controllers are bound to rigid-body handles, and this clone
            // drops every rigid body (see the doc above), so it has none.
            flight_controllers: Vec::new(),
            scratch_flight_snapshots: Vec::new(),
            radio_nodes: Vec::new(),
            radio: None,
            // Space weather is a scene parameter (the Sun the scene was configured for), like the
            // central body and the Sun position copied above, so a shallow clone keeps it. The
            // planet override is the same kind of setting and travels with it.
            space_weather: self.space_weather,
            atmosphere_model: self.atmosphere_model,
            // Frame scopes are bound to rigid-body handles, while clone_shallow explicitly drops all rigid-body state -
            // keeping in-frame coordinates that point at non-existent bodies would only make the next frame read ghost state.
            frames: FrameScope::new(),
            timestamp_micros: 0,
            domains: crate::domain_registry::DomainRegistry::new(),
        }
    }

    /// Set the Sun's position (the direction reference for radiation pressure).
    pub fn set_sun_position(&mut self, pos: Vector) {
        self.sun_position = pos;
    }

    /// Create the shared-memory arena (the Java zero-copy command channel + state read-back).
    ///
    /// A world has at most one arena; if one exists it is kept as it is (returns `false`). The arena capacity
    /// must be >0 and no more than [`crate::arena::MPS_COSMOS_MAX_ARENA_BODIES`] /
    /// [`crate::arena::MPS_COSMOS_MAX_ARENA_COMMANDS`], and the total allocation must fit the segmented budget:
    /// at most [`crate::arena::MPS_COSMOS_ARENA_MAX_SEGMENTS`] segments of
    /// [`crate::arena::MPS_COSMOS_ARENA_SEGMENT_BYTES`] each (1 GiB x 1024 = 1 TiB; the old fixed 256 MiB
    /// ceiling no longer applies). A segmented arena raises the `MPS_COSMOS_ARENA_FLAG_SEGMENTED` header bit and
    /// must be mapped segment by segment. `step` will
    /// drain the commands Java writes automatically and flush the body slots at the tail for Java's zero-copy reads.
    ///
    /// Returns `true` when creation succeeded (`self.shared_arena` is now `Some`).
    pub fn create_shared_arena(&mut self, max_bodies: u32, max_commands: u32) -> bool {
        if self.shared_arena.is_some() {
            return false;
        }
        match crate::arena::SharedArena::new(max_bodies, max_commands) {
            Some(arena) => {
                self.shared_arena = Some(Box::new(arena));
                self.arena_idx_map.clear();
                self.arena_idx_map_body_count = 0;
                true
            }
            None => false,
        }
    }

    /// Destroy the shared arena (if any). With `None` it is a no-op.
    ///
    /// **Note for the Java side**: the `MemorySegment` mapping this arena has to be released / unmapped before destroying it,
    /// otherwise the memory is freed while the Java segment still points at it, which is a use-after-free.
    pub fn destroy_shared_arena(&mut self) {
        self.shared_arena = None;
    }

    /// Get the arena base address (0 when there is no arena). For the FFI `cosmos_world_get_shared_arena_address`.
    pub fn shared_arena_address(&self) -> u64 {
        self.shared_arena.as_ref().map_or(0, |a| a.address())
    }

    /// Get the total arena size in bytes (0 when there is no arena). For the FFI `cosmos_world_get_shared_arena_size`.
    pub fn shared_arena_size(&self) -> u64 {
        self.shared_arena.as_ref().map_or(0, |a| a.size() as u64)
    }

    /// Commands the arena drain rejected since the arena was created (0 when
    /// there is no arena). For the FFI
    /// `cosmos_world_get_shared_arena_rejected_commands`.
    pub fn shared_arena_rejected_commands(&self) -> u32 {
        self.shared_arena
            .as_ref()
            .map_or(0, |a| a.rejected_commands())
    }

    /// Number of physical segments the arena is split into (0 without an arena).
    /// For the FFI `cosmos_world_get_shared_arena_segment_count`.
    pub fn shared_arena_segment_count(&self) -> u32 {
        self.shared_arena.as_ref().map_or(0, |a| a.segment_count())
    }

    /// Address of arena segment `index` (0 without an arena / out of range).
    /// For the FFI `cosmos_world_get_shared_arena_segment_address`.
    pub fn shared_arena_segment_address(&self, index: u32) -> u64 {
        self.shared_arena
            .as_ref()
            .map_or(0, |a| a.segment_address(index))
    }

    /// Size in bytes of arena segment `index` (0 without an arena / out of
    /// range). For the FFI `cosmos_world_get_shared_arena_segment_size`.
    pub fn shared_arena_segment_size(&self, index: u32) -> u64 {
        self.shared_arena
            .as_ref()
            .map_or(0, |a| a.segment_size(index))
    }

    /// Logical arena offset segment `index` starts at (0 out of range). For the
    /// FFI `cosmos_world_get_shared_arena_segment_logical_start`.
    pub fn shared_arena_segment_logical_start(&self, index: u32) -> u64 {
        self.shared_arena
            .as_ref()
            .map_or(0, |a| a.segment_logical_start(index))
    }

    /// First body slot held by segment `index` (`u32::MAX` when none). For the
    /// FFI `cosmos_world_get_shared_arena_segment_body_base`.
    pub fn shared_arena_segment_body_base(&self, index: u32) -> u32 {
        self.shared_arena
            .as_ref()
            .map_or(u32::MAX, |a| a.segment_body_base(index))
    }

    /// Number of body slots segment `index` holds. For the FFI
    /// `cosmos_world_get_shared_arena_segment_body_capacity`.
    pub fn shared_arena_segment_body_capacity(&self, index: u32) -> u32 {
        self.shared_arena
            .as_ref()
            .map_or(0, |a| a.segment_body_capacity(index))
    }

    /// First body whose handle-map entry segment `index` holds (`u32::MAX` when
    /// none). For the FFI
    /// `cosmos_world_get_shared_arena_segment_handle_base`.
    pub fn shared_arena_segment_handle_base(&self, index: u32) -> u32 {
        self.shared_arena
            .as_ref()
            .map_or(u32::MAX, |a| a.segment_handle_base(index))
    }

    /// Number of handle-map entries segment `index` holds. For the FFI
    /// `cosmos_world_get_shared_arena_segment_handle_capacity`.
    pub fn shared_arena_segment_handle_capacity(&self, index: u32) -> u32 {
        self.shared_arena
            .as_ref()
            .map_or(0, |a| a.segment_handle_capacity(index))
    }

    /// Re-write the shared arena's body slots from the current body set.
    ///
    /// The single flush path: `step` calls it at its tail, and
    /// [`Self::remove_body`] calls it so the host sees a removal without waiting
    /// for a step. A no-op when there is no arena.
    ///
    /// The slot index is the body's position in the iteration order, and
    /// `mps_arena`'s `finish_body_flush` reclaims the slots a previous, longer
    /// flush filled but this one did not — so a shrinking body set compacts the
    /// slots and clears the tail instead of leaving a stale ("still alive") slot
    /// behind.
    fn flush_shared_arena(&self) {
        let Some(arena) = self.shared_arena.as_ref() else {
            return;
        };
        let frames = &self.frames;
        let domains = &self.domains;
        arena.flush_all_bodies_with_chunks(&self.bodies, &|handle| {
            Self::enclosing_chunk(frames, domains, handle)
        });
    }

    /// Drain the arena command ring (Java to Rust) and apply each command to its
    /// target body.  Called at the top of every `step` when an arena exists.
    ///
    /// The wire format is command protocol v3 (see [`crate::arena::CommandType`]),
    /// the same one mps-core speaks.  Every command is applied completely or
    /// rejected: an unknown kind, a dead body index, a non-finite argument, a
    /// non-unit quaternion or a negative damping writes an error code, skips that
    /// command and bumps the arena's rejected-command counter.  Nothing is
    /// silently approximated.
    fn drain_arena_commands(&mut self) {
        let arena = match &self.shared_arena {
            Some(a) => a,
            None => return,
        };
        if arena.pending_command_count() == 0 {
            return;
        }
        let commands = arena.drain_commands();

        // Protocol handshake.  A host that did not declare command protocol v3
        // gets its whole batch rejected: reading a v2 slot layout with v3 offsets
        // would invent forces and poses out of whatever bytes happen to be there.
        if arena.host_protocol() != MPS_COSMOS_CMD_PROTOCOL_VERSION {
            for _ in 0..commands.len() {
                arena.note_rejected_command();
            }
            set_error(
                ERR_UNSUPPORTED,
                "cosmos shared arena command protocol mismatch: the host must write its \
                 command-protocol version into header flags bits 16..32 \
                 (MPS_COSMOS_CMD_PROTOCOL_VERSION); the batch was not applied",
            );
            return;
        }

        // Rebuild the arena-index → handle map on every drain.
        //
        // Previously incremental, keyed off `bodies.len()`. Rapier's body set is
        // a slot arena: a remove-then-insert pair between two steps keeps the
        // length identical while changing which handle sits at which arena
        // index, so the reused map addressed the wrong bodies (and dead handles
        // made `bodies.get_mut` return `None`, dropping the command silently).
        // O(n), and only when the arena actually delivered commands.
        let n_bodies = self.bodies.len();
        self.arena_idx_map.clear();
        self.arena_idx_map.reserve(n_bodies);
        for (h, _) in self.bodies.iter() {
            self.arena_idx_map.push(h);
        }
        self.arena_idx_map_body_count = n_bodies;

        let mut first_rejection: Option<(u32, &'static str)> = None;
        for command in &commands {
            // The command ring is untrusted input written across processes, so
            // only the arguments the command actually consumes are validated. A
            // non-finite force / velocity / pose / damping, once injected, would
            // poison the integration state permanently and irrecoverably.
            let Some(kind) = command.kind() else {
                reject_command(
                    arena,
                    &mut first_rejection,
                    ERR_UNSUPPORTED,
                    "unknown cosmos arena command type; the command was not applied",
                );
                continue;
            };
            if command.args[..kind.arg_count()]
                .iter()
                .any(|value| !value.is_finite())
            {
                reject_command(
                    arena,
                    &mut first_rejection,
                    ERR_INVALID_ARGUMENT,
                    "cosmos arena command argument is not finite; the command was not applied",
                );
                continue;
            }
            let Some(&h) = self.arena_idx_map.get(command.body_index as usize) else {
                reject_command(
                    arena,
                    &mut first_rejection,
                    ERR_NOT_FOUND,
                    "cosmos arena command targets a body index that is not live; the command \
                     was not applied",
                );
                continue;
            };

            // Forces and torques are cached per body, keyed by the rapier slot id
            // (which is what the explicit integrator reads), instead of applied
            // once: the ring is drained once per frame while the frame may run
            // several substeps, each resetting the accumulators.
            match kind {
                CommandType::AddForce => {
                    cache_force(&mut self.arena_cmd_forces, h, vec3(command.vec_at(0)));
                    continue;
                }
                CommandType::AddTorque => {
                    cache_force(&mut self.arena_cmd_torques, h, vec3(command.vec_at(0)));
                    continue;
                }
                CommandType::AddForceAtPoint => {
                    let force = vec3(command.vec_at(0));
                    let point = vec3(command.vec_at(3));
                    // The torque about the centre of mass a point force implies.
                    // Both halves are cached, so the explicit path and the
                    // RapierForce path see the same wrench.
                    let lever = match self.bodies.get(h) {
                        Some(body) => point - (*body.position() * body.center_of_mass()),
                        None => {
                            reject_command(
                                arena,
                                &mut first_rejection,
                                ERR_NOT_FOUND,
                                "cosmos arena command targets a body that no longer exists; the \
                                 command was not applied",
                            );
                            continue;
                        }
                    };
                    cache_force(&mut self.arena_cmd_forces, h, force);
                    cache_force(&mut self.arena_cmd_torques, h, lever.cross(force));
                    continue;
                }
                _ => {}
            }

            // A framed body's Rapier values are only cached root views. Stage
            // the complete command first, then commit the authoritative local
            // state and that cache together. The unframed path below remains
            // the original direct Rapier operation, bit for bit.
            if self.frames.is_framed(h) {
                match kind {
                    CommandType::SetVelocity => {
                        if !Self::set_body_linvel_in_stores(
                            &mut self.bodies,
                            &mut self.frames,
                            h,
                            vec3(command.vec_at(0)),
                        ) {
                            reject_command(
                                arena,
                                &mut first_rejection,
                                ERR_INVALID_ARGUMENT,
                                "cosmos arena velocity cannot be represented in the body's frame; \
                                 the command was not applied",
                            );
                        }
                        continue;
                    }
                    CommandType::SetPose => {
                        let position = vec3(command.vec_at(0));
                        let quat = command.quat_at(3);
                        let Some(current_body) = self.bodies.get(h) else {
                            reject_command(
                                arena,
                                &mut first_rejection,
                                ERR_NOT_FOUND,
                                "cosmos arena command targets a body that no longer exists; the \
                                 command was not applied",
                            );
                            continue;
                        };
                        // All-zero quaternion = keep the current rotation, the
                        // protocol-v2 behaviour of `commandSetPose(index, x, y, z)`.
                        let rotation = if quat == [0.0; 4] {
                            *current_body.rotation()
                        } else {
                            match unit_quat(quat) {
                                Ok(rotation) => rotation,
                                Err(message) => {
                                    reject_command(
                                        arena,
                                        &mut first_rejection,
                                        ERR_INVALID_ARGUMENT,
                                        message,
                                    );
                                    continue;
                                }
                            }
                        };
                        if self.frames.is_frozen(h) {
                            reject_command(
                                arena,
                                &mut first_rejection,
                                ERR_INVALID_ARGUMENT,
                                "cosmos arena pose targets a frozen frame; the command was not \
                                 applied",
                            );
                            continue;
                        }
                        let Some(state) = self.frames.state(h) else {
                            reject_command(
                                arena,
                                &mut first_rejection,
                                ERR_NOT_FOUND,
                                "cosmos arena pose has no authoritative frame state; the command \
                                 was not applied",
                            );
                            continue;
                        };
                        let local = match self
                            .frames
                            .graph()
                            .position_from_root(state.frame(), Position::from_vector(position))
                        {
                            Ok(local) => local,
                            Err(_) => {
                                reject_command(
                                    arena,
                                    &mut first_rejection,
                                    ERR_INVALID_ARGUMENT,
                                    "cosmos arena position cannot be represented in the body's \
                                     frame; the command was not applied",
                                );
                                continue;
                            }
                        };
                        // Rapier's set_position leaves the world velocity
                        // unchanged. In a rotating frame that requires a new
                        // local velocity at the teleported radius, rather than
                        // retaining the old local vector and inventing an
                        // omega-cross-r world impulse. This also makes a later
                        // impulse in the same drain see the correct velocity.
                        let world_velocity = self.frames.root_velocity(state);
                        if !world_velocity.x.is_finite()
                            || !world_velocity.y.is_finite()
                            || !world_velocity.z.is_finite()
                        {
                            reject_command(
                                arena,
                                &mut first_rejection,
                                ERR_INVALID_ARGUMENT,
                                "cosmos arena pose cannot preserve a non-finite world velocity; \
                                 the command was not applied",
                            );
                            continue;
                        }
                        let relocated = FrameLocalState::from_anchored(
                            Anchored::new(state.frame(), local),
                            state.velocity,
                        );
                        let local_velocity = match self
                            .frames
                            .velocity_from_root(relocated, world_velocity)
                        {
                            Ok(velocity) => velocity,
                            Err(_) => {
                                reject_command(
                                    arena,
                                    &mut first_rejection,
                                    ERR_INVALID_ARGUMENT,
                                    "cosmos arena pose velocity cannot be represented at the new \
                                     local position; the command was not applied",
                                );
                                continue;
                            }
                        };

                        // No fallible operation follows these writes: the pose
                        // cannot be split between a new cache and an old local
                        // position when any validation above fails.
                        let Some(body) = self.bodies.get_mut(h) else {
                            reject_command(
                                arena,
                                &mut first_rejection,
                                ERR_NOT_FOUND,
                                "cosmos arena command targets a body that no longer exists; the \
                                 command was not applied",
                            );
                            continue;
                        };
                        body.set_position(Pose::from_parts(position, rotation), true);
                        body.set_linvel(world_velocity, true);
                        self.frames.set_local_position(h, local);
                        self.frames.set_velocity(h, local_velocity);
                        continue;
                    }
                    CommandType::ApplyImpulse => {
                        let impulse = vec3(command.vec_at(0));
                        // Domain unload freezes the body as Fixed, so this
                        // check must precede Rapier's non-dynamic no-op rule.
                        if self.frames.is_frozen(h) {
                            reject_command(
                                arena,
                                &mut first_rejection,
                                ERR_INVALID_ARGUMENT,
                                "cosmos arena impulse targets a frozen frame; the command was not \
                                 applied",
                            );
                            continue;
                        }
                        // Rapier owns the effective inverse mass and locked-axis
                        // rules. Apply the impulse to a clone so conversion or
                        // non-finite-result rejection cannot dirty either real
                        // store (including the body's wake state).
                        let new_velocity = {
                            let Some(body) = self.bodies.get(h) else {
                                reject_command(
                                    arena,
                                    &mut first_rejection,
                                    ERR_NOT_FOUND,
                                    "cosmos arena command targets a body that no longer exists; \
                                     the command was not applied",
                                );
                                continue;
                            };
                            if !body.is_dynamic() {
                                continue;
                            }
                            if impulse == Vector::ZERO {
                                // Rapier treats a zero impulse as a complete
                                // no-op, including its wake-up flag.
                                continue;
                            }
                            let mut staged = body.clone();
                            staged.apply_impulse(impulse, true);
                            staged.linvel()
                        };
                        if !Self::set_body_linvel_in_stores(
                            &mut self.bodies,
                            &mut self.frames,
                            h,
                            new_velocity,
                        ) {
                            reject_command(
                                arena,
                                &mut first_rejection,
                                ERR_INVALID_ARGUMENT,
                                "cosmos arena impulse result cannot be represented in the body's \
                             frame; the command was not applied",
                            );
                        } else {
                            // A non-zero impulse wakes a dynamic Rapier body
                            // even when every axis is locked and delta-v is zero.
                            self.bodies.get_mut(h).unwrap().wake_up(true);
                        }
                        continue;
                    }
                    _ => {}
                }
            }

            let Some(body) = self.bodies.get_mut(h) else {
                reject_command(
                    arena,
                    &mut first_rejection,
                    ERR_NOT_FOUND,
                    "cosmos arena command targets a body that no longer exists; the command \
                     was not applied",
                );
                continue;
            };

            match kind {
                // Handled above, before the body borrow.
                CommandType::AddForce | CommandType::AddTorque | CommandType::AddForceAtPoint => {}
                CommandType::SetVelocity => body.set_linvel(vec3(command.vec_at(0)), true),
                CommandType::SetPose => {
                    let position = vec3(command.vec_at(0));
                    let quat = command.quat_at(3);
                    // All-zero quaternion = keep the current rotation, the
                    // protocol-v2 behaviour of `commandSetPose(index, x, y, z)`.
                    let rotation = if quat == [0.0; 4] {
                        *body.rotation()
                    } else {
                        match unit_quat(quat) {
                            Ok(rotation) => rotation,
                            Err(message) => {
                                reject_command(
                                    arena,
                                    &mut first_rejection,
                                    ERR_INVALID_ARGUMENT,
                                    message,
                                );
                                continue;
                            }
                        }
                    };
                    body.set_position(Pose::from_parts(position, rotation), true);
                }
                CommandType::ApplyImpulse => body.apply_impulse(vec3(command.vec_at(0)), true),
                CommandType::ApplyTorqueImpulse => {
                    body.apply_torque_impulse(vec3(command.vec_at(0)), true)
                }
                CommandType::WakeUp => body.wake_up(true),
                CommandType::Sleep => body.sleep(),
                CommandType::SetRotation => match unit_quat(command.quat_at(0)) {
                    Ok(rotation) => body.set_rotation(rotation, true),
                    Err(message) => {
                        reject_command(arena, &mut first_rejection, ERR_INVALID_ARGUMENT, message);
                        continue;
                    }
                },
                CommandType::SetGravityScale => body.set_gravity_scale(command.args[0], true),
                CommandType::SetLinearDamping => {
                    if command.args[0] < 0.0 {
                        reject_command(
                            arena,
                            &mut first_rejection,
                            ERR_INVALID_ARGUMENT,
                            "linear damping must be >= 0; the command was not applied",
                        );
                        continue;
                    }
                    body.set_linear_damping(command.args[0]);
                }
                CommandType::SetAngularDamping => {
                    if command.args[0] < 0.0 {
                        reject_command(
                            arena,
                            &mut first_rejection,
                            ERR_INVALID_ARGUMENT,
                            "angular damping must be >= 0; the command was not applied",
                        );
                        continue;
                    }
                    body.set_angular_damping(command.args[0]);
                }
                CommandType::SetRotationAxisAngle => {
                    let axis_angle = vec3(command.vec_at(0));
                    let angle = axis_angle.length();
                    // A zero-length axis means "identity", not "leave it alone":
                    // ignoring it would keep an orientation nobody asked for.
                    let rotation = if angle > 1e-12 {
                        Rotation::from_axis_angle(axis_angle / angle, angle)
                    } else {
                        Rotation::from_xyzw(0.0, 0.0, 0.0, 1.0)
                    };
                    body.set_rotation(rotation, true);
                }
                CommandType::SetAngularVelocity => body.set_angvel(vec3(command.vec_at(0)), true),
                CommandType::ApplyImpulseAtPoint => body.apply_impulse_at_point(
                    vec3(command.vec_at(0)),
                    vec3(command.vec_at(3)),
                    true,
                ),
            }
        }

        if let Some((code, message)) = first_rejection {
            set_error(code, message);
        }
    }

    /// Set or change the n-body central body (used by the environmental perturbations: the atmospheric density / Sun-direction reference).
    /// Passing `None` clears it, after which no central-body-based atmospheric drag is applied.
    pub fn set_central_body(
        &mut self,
        body: Option<&'static mps_formula::celestial_data::CelestialBody>,
    ) {
        self.central_body = body;
    }

    /// Register a celestial gravity source. Returns its index for later removal / enable toggling.
    /// The centre-of-mass position of a celestial gravity source in the **root frame**.
    ///
    /// The meaning of [`crate::gravity::CelestialSource::position`] depends on `frame` (see that field's
    /// docs), so "root-frame coordinates" must be converted through the frame graph instead of reading the field directly. This is the single correct
    /// entrance.
    ///
    /// `None` = the index is out of range, or the source's frame does not exist / is unreachable in the frame graph (then there are no correct root-frame coordinates).
    pub fn celestial_root_position(&self, index: usize) -> Option<Vector> {
        let src = self.celestials.get(index)?;
        match src.frame {
            None => Some(src.position),
            Some(f) => self
                .frames
                .graph()
                .position_in_root(f, Position::from_vector(src.position))
                .ok()
                .map(|p| p.to_vector()),
        }
    }
    fn prepare_root_celestials(&mut self) {
        self.scratch_celestial_local.clear();
        for i in 0..self.celestials.len() {
            let pos = self.celestial_root_position(i);
            self.scratch_celestial_local.push(pos);
        }
        self.prepare_force_positions(None);
    }

    /// Snapshot original source endpoints for frame-aware gravity. Unlike the
    /// localized display/cache tables, these values retain the source frame and
    /// local coordinate so `FrameGraph::separation` can cancel lattice origins
    /// and translation residuals before producing the force `Offset`.
    fn prepare_force_positions(&mut self, probe_frame: Option<FrameId>) {
        self.scratch_celestial_force_positions.clear();
        self.scratch_celestial_force_positions
            .reserve(self.celestials.len());
        let graph = self.frames.graph();
        let probe_root = probe_frame.and_then(|frame| graph.root_of(frame).ok());
        for source in &self.celestials {
            let endpoint = match (source.frame, probe_frame, probe_root) {
                (Some(frame), _, _) => Some(crate::integrator::FramePosition {
                    frame: Some(frame),
                    position: Position::from_vector(source.position),
                }),
                // `frame = None` is a host root/world coordinate. Convert it to
                // the root frame's local coordinates before retaining the
                // endpoint, including the inverse of a rotated root's pose.
                (None, Some(_), Some(root)) => graph
                    .position_from_root(root, Position::from_vector(source.position))
                    .ok()
                    .map(|position| crate::integrator::FramePosition {
                        frame: Some(root),
                        position,
                    }),
                (None, Some(_), None) => None,
                (None, None, _) => Some(crate::integrator::FramePosition {
                    frame: None,
                    position: Position::from_vector(source.position),
                }),
            };
            self.scratch_celestial_force_positions.push(endpoint);
        }

        self.scratch_n_body_force_positions.clear();
        self.scratch_n_body_force_positions
            .reserve(self.n_body_sources.len());
        for source in &self.n_body_sources {
            let endpoint = if let Some(state) = self.frames.state(source.handle) {
                Some(crate::integrator::FramePosition {
                    frame: Some(state.frame()),
                    position: state.position(),
                })
            } else {
                let slot = source.handle.into_raw_parts().0 as usize;
                let root_position = self
                    .scratch_source_positions
                    .get(slot)
                    .copied()
                    .map(Position::from_vector);
                match (root_position, probe_frame, probe_root) {
                    (Some(position), Some(_), Some(root)) => graph
                        .position_from_root(root, position)
                        .ok()
                        .map(|position| crate::integrator::FramePosition {
                            frame: Some(root),
                            position,
                        }),
                    (Some(_), Some(_), None) => None,
                    (Some(position), None, _) => Some(crate::integrator::FramePosition {
                        frame: None,
                        position,
                    }),
                    (None, _, _) => None,
                }
            };
            self.scratch_n_body_force_positions.push(endpoint);
        }
    }

    fn frame_position_context(
        &self,
        probe_frame: Option<FrameId>,
    ) -> Option<crate::integrator::FramePositionContext<'_>> {
        let has_framed_source = self.celestials.iter().any(|source| source.frame.is_some())
            || self
                .n_body_sources
                .iter()
                .any(|source| self.frames.state(source.handle).is_some());
        if !self.frames.is_active() && !has_framed_source {
            return None;
        }
        Some(crate::integrator::FramePositionContext {
            graph: self.frames.graph(),
            probe_frame,
            celestial: &self.scratch_celestial_force_positions,
            n_body: &self.scratch_n_body_force_positions,
        })
    }
    pub fn add_celestial(&mut self, source: CelestialSource) -> usize {
        self.celestials.push(source);
        self.celestials.len() - 1
    }

    /// Register a natural-satellite (moon) gravity source, reusing the spherical-harmonic
    /// infrastructure of [`Self::add_celestial`]. A moon is loaded as a `Moon` point mass: `max_degree=0`, empty spherical-harmonic coefficients,
    /// `j2..j6=0` and no atmosphere / radiation pressure (moon-sized bodies need no high-order field). Returns the index.
    pub fn add_moon(&mut self, moon: &'static Moon) -> usize {
        let body = CelestialBody {
            name: moon.name,
            gm: moon.gm,
            equatorial_radius: moon.radius,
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
            ref_radius: moon.radius,
            surface_density: 0.0,
            scale_height: 0.0,
            solar_pressure_constant: 0.0,
        };
        self.add_celestial(CelestialSource::new(Box::leak(Box::new(body)), 0))
    }

    /// Register a moon by its index in the `MOONS` array. Out of range returns `None` (so the FFI can turn it into -1).
    pub fn add_moon_by_index(&mut self, index: i32) -> Option<usize> {
        let i = usize::try_from(index).ok()?;
        let moon = MOONS.get(i)?;
        Some(self.add_moon(moon))
    }

    /// Register an n-body mutual-attraction point source (with a mass in kg) as a **pure point mass** (monopole).
    /// Both the far and the near field are computed as `a = G·M·r̂ / r²`, exactly as before. If the rigid body is already inserted,
    /// [`Self::insert_body_as_gravity_source`] can also be called directly.
    ///
    /// `mass` must be **finite and positive**: `NaN` / `±Inf` / a non-positive mass yields an illegal `gm`,
    /// which would inject a non-finite acceleration into n-body mutual attraction and pollute the whole integration chain. An illegal mass is
    /// **silently rejected** (this method does not write the thread-local error slot; the FFI boundary `ffi::cosmos_world_add_n_body`
    /// takes care of `set_error(ERR_INVALID_ARGUMENT)` and returns 0).
    ///
    /// For an irregular distribution (a non-spherical body, a potato planet, a bilobed asteroid) use [`Self::add_n_body_irregular`]
    /// - it carries a set of discrete mass points to express an extended, non-spherically-symmetric mass distribution.
    pub fn add_n_body(&mut self, handle: RigidBodyHandle, mass: f64) {
        if !mass.is_finite() || mass <= 0.0 {
            return;
        }
        let gm = gm_from_mass(mass);
        self.n_body_sources.push(NBodySource::monopole(handle, gm));
    }

    /// Register an n-body mutual-attraction source with an **irregular mass distribution**:
    /// - `total_mass`: the source's total mass (kg), used by the far-field monopole fast path and for the ratio refresh of `gm`
    ///   when the rigid body's mass changes (see `refresh_n_body_sources`).
    /// - `points`: the discrete mass points in body-local coordinates (each with its own `gm=G·mᵢ` and `local_offset`).
    ///   Ideally the sum of the `gm`s equals `G·total_mass` (conservation), but the code does not insist on it - the near field is self-consistent through the Σ
    ///   and the far field through `gm`, and the two are only used together when `bounding_radius=0` or `points` is empty.
    /// - `bounding_radius`: the bounding-sphere radius of those `points` (world metres). Within
    ///   `NEAR_FIELD_FACTOR · bounding_radius` of the source centre the points are summed; further out it switches back to a monopole.
    ///
    /// When the rigid body's mass changes later (variable-mass scenes such as fuel burn), `refresh_n_body_sources` scales
    /// each point's `gm` (and the total `gm`) by `new body.mass / registered total_mass`, so the source's
    /// mutual attraction follows the current mass while the directional structure still comes from `points / local_offset`.
    pub fn add_n_body_irregular(
        &mut self,
        handle: RigidBodyHandle,
        total_mass: f64,
        points: Vec<crate::gravity::MassPoint>,
        bounding_radius: f64,
    ) {
        let total_gm = gm_from_mass(total_mass);
        self.n_body_sources.push(NBodySource::irregular(
            handle,
            total_gm,
            points,
            bounding_radius,
        ));
    }

    /// Set a rigid body's environmental perturbation configuration.
    ///
    /// The handle must point at a rigid body that **exists** in this world (as with the rest of this file's API); an invalid handle
    /// (forged / removed) returns at once with no modification - the old implementation did `resize(idx + 1)` on `perturbations`
    /// from an unvalidated slot id, so a forged u64 (a slot id of ~2³²) could trigger
    /// an allocation of hundreds of GB (P1).
    pub fn set_perturbation(&mut self, handle: RigidBodyHandle, cfg: PerturbationConfig) {
        if self.bodies.get(handle).is_none() {
            return;
        }
        let idx = handle.into_raw_parts().0 as usize;
        if idx >= self.perturbations.len() {
            self.perturbations.resize(idx + 1, None);
        }
        self.perturbations[idx] = Some(cfg);
    }

    /// Enable the optional solar-activity (F10.7) modulation of the atmospheric
    /// density used by every drag evaluation.
    ///
    /// - `f107`: today's F10.7 solar flux (sfu);
    /// - `f107_ref`: the reference flux the mean density model is tabulated at (sfu,
    ///   typically the quiet-Sun 70 sfu);
    /// - `alpha`: the density sensitivity in `1/sfu`
    ///   (`mps_formula::spaceflight::perturbation::SOLAR_ACTIVITY_ALPHA_PER_SFU`
    ///   is the documented default). `alpha == 0.0` is **legal** and means "no
    ///   modulation": the factor is exactly `1.0`, so a scene can keep the setting
    ///   wired while flying the mean profile.
    ///
    /// The two drag paths (the explicit integrators' perturbation term and the
    /// `RapierForce` force injection) read this one slot, so both are modulated
    /// together. Returns `false` and leaves the setting untouched when any
    /// argument is not finite, or when the resulting factor would not be a finite
    /// positive number - a NaN/Inf flux would otherwise be multiplied straight
    /// into the density and pollute the integration state. A world that never
    /// calls this stays at `None`, i.e. exactly the pre-space-weather numbers.
    pub fn set_space_weather(&mut self, f107: f64, f107_ref: f64, alpha: f64) -> bool {
        if !f107.is_finite() || !f107_ref.is_finite() || !alpha.is_finite() {
            return false;
        }
        // The correction must stay a finite, positive multiplier: `exp(alpha*df)` overflowing to
        // +Inf with a zero density would give NaN, and an underflow to 0 would silently open a
        // vacuum in the atmosphere. Reject the setting instead of poisoning a trajectory.
        let factor = (alpha * (f107 - f107_ref)).exp();
        if !factor.is_finite() || factor <= 0.0 {
            return false;
        }
        self.space_weather = Some(crate::perturbation::SpaceWeather {
            f107,
            f107_ref,
            alpha,
        });
        true
    }

    /// Switch the solar-activity density modulation back off (the default state:
    /// the drag path returns to the mean model, bit-for-bit as before the
    /// setting existed).
    pub fn clear_space_weather(&mut self) {
        self.space_weather = None;
    }

    /// The active solar-activity setting, or `None` when the modulation is off.
    /// This is the report accessor (there is no cost to reading it: the slot is a
    /// `Copy` triple).
    pub fn space_weather(&self) -> Option<crate::perturbation::SpaceWeather> {
        self.space_weather
    }

    /// Force one planet's atmosphere profile, whatever the central body is called.
    ///
    /// Every drag evaluation passes this slot to
    /// [`crate::perturbation::atmosphere_density_at_model_planet_with`] as the
    /// explicit planet, so both drag paths honour it: the `RapierForce` injection
    /// and the explicit integrators' perturbation term. Without it the profile is
    /// inferred from the central body's name
    /// ([`mps_formula::spaceflight::AtmosphereModel::from_body_name`]).
    ///
    /// What the override does **not** do is change the body row's anchor: the
    /// selected profile is still scaled by `central_body.surface_density /
    /// model.datum_density_kg_m3` when the row declares a density, so a host that
    /// also tuned the row keeps that intent, and a body with no declared
    /// atmosphere is still zeroed by... nothing - the model is used unscaled
    /// instead, exactly as the forced-planet selector documents.
    ///
    /// `None` restores the inference (see [`CosmosWorld::clear_atmosphere_model`]).
    /// Takes effect at the next step; it is not retroactive.
    pub fn set_atmosphere_model(
        &mut self,
        model: Option<mps_formula::spaceflight::AtmosphereModel>,
    ) {
        self.atmosphere_model = model;
    }

    /// Drop the planet override and go back to inferring the planet from the
    /// central body's name, i.e. the default state and the pre-existing
    /// behaviour, bit for bit.
    pub fn clear_atmosphere_model(&mut self) {
        self.atmosphere_model = None;
    }

    /// The forced planet, or `None` when the profile is inferred from the central
    /// body (`Copy`, so reading it costs nothing).
    pub fn atmosphere_model(&self) -> Option<mps_formula::spaceflight::AtmosphereModel> {
        self.atmosphere_model
    }

    /// The environment configuration this body flies with, or `None` when it has none.
    ///
    /// `pub(crate)` on purpose: the world archive is the only caller outside this
    /// module. Configuration is written through [`Self::set_perturbation`] and the
    /// C surface has no "read one body's drag coefficient" entry either - exposing
    /// one here would freeze a per-slot table's shape into the public API.
    pub(crate) fn perturbation_config(
        &self,
        handle: RigidBodyHandle,
    ) -> Option<PerturbationConfig> {
        self.perturbation_for(handle).copied()
    }

    /// Restore the solar-activity slot **verbatim** from a world archive.
    ///
    /// Not [`Self::set_space_weather`]: that one validates and returns `false`, and
    /// its caller would then have to drop the setting it just decoded - a silently
    /// lost configuration, which is the exact failure the archive section removes.
    /// `decode_world` applies the same acceptance rule to the stored triple and
    /// rejects the archive instead, so a value that reaches here is known-acceptable.
    pub(crate) fn restore_space_weather(
        &mut self,
        weather: Option<crate::perturbation::SpaceWeather>,
    ) {
        self.space_weather = weather;
    }

    /// Insert a configured rigid-body builder and return its handle.
    pub fn insert_body(&mut self, builder: RigidBodyBuilder) -> RigidBodyHandle {
        let mut rb = builder.build();
        // The rapier builder only stashes additional_mass_properties into
        // `additional_local_mprops`, and only `handle_user_changes_to_rigid_bodies` inside pipeline.step
        // merges them into `local_mprops` and computes effective_inv_mass from them.
        // If the caller needs the mass / the force magnitudes to be right before the step,
        // recompute once explicitly.
        rb.recompute_mass_properties_from_colliders(&self.colliders);
        self.bodies.insert(rb)
    }

    /// Insert a rigid body and register its mass as an n-body source (in one go).
    pub fn insert_body_as_gravity_source(
        &mut self,
        builder: RigidBodyBuilder,
        mass: f64,
    ) -> RigidBodyHandle {
        let handle = self.insert_body(builder);
        self.add_n_body(handle, mass);
        handle
    }

    /// **Remove** a rigid body from the world, taking every trace of it with it.
    ///
    /// This is the single per-body teardown of the crate: there is no other one
    /// to reuse (a domain unload deliberately *keeps* its bodies — it freezes them
    /// and caches their authoritative state, see [`Self::domain_unload`] — so the
    /// only existing "cut a body out of the world" code is the whole-world reset
    /// in `restore_world_in_place`, which is not per-body). What it does reuse are
    /// the two cleanup helpers that were written for exactly this purpose and had
    /// no callers before: [`FrameScope::forget`] (in-frame state, body class,
    /// framed-handle list) and [`crate::radio::RadioWorld::remove_reflector`].
    ///
    /// Returns `false` and changes nothing when the handle is not live (already
    /// removed, forged, or the `0` failure sentinel that decodes to `u64::MAX`).
    ///
    /// The teardown, in order:
    ///
    /// 1. **Rapier** — the body leaves the `RigidBodySet` together with any
    ///    collider attached to it. The slot is left as a tombstone, which Rapier
    ///    will hand to the next inserted body, so steps 5 and 6 clear every table
    ///    that is indexed by that slot.
    /// 2. **Frame scope** — the body's authoritative in-frame position / velocity,
    ///    its declared [`crate::body_role::BodyClass`] and its entry in the framed
    ///    handle list. Without this the next `advance_framed_bodies` would walk a
    ///    handle that no longer exists, and a body reusing the slot would inherit
    ///    "I am this planet's satellite".
    /// 3. **Gravity** — its n-body point-mass source is dropped, so it stops
    ///    accelerating every other body. (A *celestial* source carries no handle;
    ///    it is scene configuration and is left alone.) A removed source is not
    ///    re-added by anything: `refresh_n_body_sources` only refreshes the
    ///    sources that are still registered.
    /// 4. **Radio** — its reflector registration, so the radio sub-world cannot
    ///    outlive it.
    /// 5. **Flight controller** — a `cosmos_flight_*` controller bound to the body
    ///    would otherwise keep stepping a slot the next body will own.
    /// 6. **Per-slot tables** — `perturbations`, `kahan_state` and the two arena
    ///    command caches (keyed by slot id), cleared to `None`.
    /// 7. **Domain caches** — an unloaded domain still caches the frozen
    ///    authoritative state of the bodies that were inside it; the handle has to
    ///    leave that cache too, or `domain_load` would write the removed body's
    ///    state back into a reused slot.
    /// 8. **The shared arena** — the body slots are re-flushed immediately (not
    ///    deferred to the next `step`), so the host's zero-copy reader sees the
    ///    removal at once: the slots compact, the header body count drops, and the
    ///    slot that the removed body occupied is either rewritten with the body
    ///    that moved up into it or cleared to generation 0 (an empty slot). A
    ///    generation of 0 is exactly what the host reads as "no live body".
    ///
    /// It does **not** touch the timeline, the domain registry, any celestial
    /// source, or the world's configuration: removing one body is not a scene
    /// reset.
    pub fn remove_body(&mut self, handle: RigidBodyHandle) -> bool {
        if self.bodies.get(handle).is_none() {
            return false;
        }
        // 1. Rapier's own removal (tombstones the slot; keeps the handle's
        // generation from ever matching again, which is what makes a stale packed
        // handle a clean `body ... does not exist` instead of a reuse).
        let removed = self
            .bodies
            .remove(
                handle,
                &mut self.islands,
                &mut self.colliders,
                &mut self.impulse_joints,
                &mut self.multibody_joints,
                &mut self.upstream_soft_bodies,
                true,
            )
            .is_some();
        if !removed {
            return false;
        }
        let slot = handle.into_raw_parts().0 as usize;
        // 2. Frame scope: in-frame state, body class and the framed list.
        self.frames.forget(handle);
        // 3. Gravity: its point mass stops pulling on the rest of the world.
        self.n_body_sources.retain(|source| source.handle != handle);
        // 4. Radio: its reflector stops being a target.
        if let Some(radio) = self.radio.as_mut() {
            radio.remove_reflector(handle);
        }
        // 5. The flight controller bound to it (and anything else a later round
        // adds to the per-body side) lives at this slot.
        if let Some(entry) = self.flight_controllers.get_mut(slot) {
            *entry = None;
        }
        // 6. Per-slot tables that Rapier would otherwise let the next body inherit
        // through the reused slot number.
        if let Some(entry) = self.perturbations.get_mut(slot) {
            *entry = None;
        }
        if let Some(entry) = self.kahan_state.get_mut(slot) {
            *entry = None;
        }
        if let Some(entry) = self.arena_cmd_forces.get_mut(slot) {
            *entry = None;
        }
        if let Some(entry) = self.arena_cmd_torques.get_mut(slot) {
            *entry = None;
        }
        // 7. The frozen authoritative state of an unloaded domain.
        self.domains.forget_body(handle);
        // 8. Publish the removal to the shared arena now, not at the next step.
        self.flush_shared_arena();
        true
    }

    /// Get a rigid body's current position.
    pub fn body_translation(&self, handle: RigidBodyHandle) -> Option<Vector> {
        self.bodies.get(handle).map(|b| b.translation())
    }

    /// Get a rigid body's current orientation (a unit quaternion; `None` = unknown handle).
    ///
    /// The read-back counterpart of [`Self::body_translation`]: the orientation is part of the
    /// body's **pose**, and an anisotropic inertia makes it physically meaningful (J2 torque,
    /// illuminated area, pointing), so a caller that checks "did this step move the body" has to
    /// be able to read it. It is also what the flight-controller ownership test compares around a
    /// `RapierForce` step.
    pub fn body_rotation(&self, handle: RigidBodyHandle) -> Option<Rotation> {
        self.bodies.get(handle).map(|b| *b.rotation())
    }

    /// Get a rigid body's linear velocity.
    pub fn body_linvel(&self, handle: RigidBodyHandle) -> Option<Vector> {
        self.bodies.get(handle).map(|b| b.linvel())
    }

    /// Set a body's linear velocity (m/s, world axes) and wake it up.
    ///
    /// Returns `false` for an unknown handle, a non-finite velocity, or a body
    /// in a frozen/unloaded frame; every rejection leaves both velocity stores
    /// untouched. A body that has a frame scope is written
    /// through [`FrameScope::set_velocity`] as well: the in-frame velocity is
    /// authoritative and the rigid-body value is the cache. The world-axis input
    /// is first converted into that local basis, including endpoint transport.
    /// Fixed, kinematic-position-based, and soft-frame bodies retain Rapier's
    /// successful no-op semantics in both stores.
    pub fn set_body_linvel(&mut self, handle: RigidBodyHandle, linvel: Vector) -> bool {
        Self::set_body_linvel_in_stores(&mut self.bodies, &mut self.frames, handle, linvel)
    }

    /// Field-level implementation shared by the public setter and the arena
    /// drain, which still holds the shared arena borrow for rejection accounting.
    fn set_body_linvel_in_stores(
        bodies: &mut RigidBodySet,
        frames: &mut FrameScope,
        handle: RigidBodyHandle,
        linvel: Vector,
    ) -> bool {
        if !linvel.x.is_finite() || !linvel.y.is_finite() || !linvel.z.is_finite() {
            return false;
        }
        if bodies.get(handle).is_none() {
            return false;
        }
        if frames.is_frozen(handle) {
            return false;
        }
        let Some(body) = bodies.get(handle) else {
            return false;
        };
        if !matches!(
            body.body_type(),
            RigidBodyType::Dynamic | RigidBodyType::KinematicVelocityBased
        ) {
            // Match RigidBody::set_linvel exactly: Fixed,
            // KinematicPositionBased, and SoftFrame reject the cache write by
            // their type, so their authoritative local velocity must not move.
            return true;
        }
        let local = match frames.state(handle) {
            Some(state) => match frames.velocity_from_root(state, linvel) {
                Ok(velocity) => Some(velocity),
                Err(_) => return false,
            },
            None => None,
        };
        let Some(b) = bodies.get_mut(handle) else {
            return false;
        };
        b.set_linvel(linvel, true);
        if let Some(local) = local {
            frames.set_velocity(handle, local);
        }
        true
    }

    /// Read a body's angular velocity (rad/s, world axes; `None` = unknown handle).
    pub fn body_angvel(&self, handle: RigidBodyHandle) -> Option<Vector> {
        self.bodies.get(handle).map(|b| b.angvel())
    }

    /// Set a body's angular velocity (rad/s, world axes) and wake it up.
    ///
    /// This is the only way a host can give a body spin: the C ABI previously had
    /// no angular-velocity setter, and the arena command ring only carries forces.
    /// Returns `false` for an unknown handle or non-finite input (in which case the
    /// body is left untouched).
    pub fn set_body_angvel(&mut self, handle: RigidBodyHandle, angvel: Vector) -> bool {
        if !angvel.x.is_finite() || !angvel.y.is_finite() || !angvel.z.is_finite() {
            return false;
        }
        let Some(b) = self.bodies.get_mut(handle) else {
            return false;
        };
        b.set_angvel(angvel, true);
        true
    }

    /// Apply an instantaneous angular impulse (N·m·s) at the body's center of mass.
    ///
    /// Uses rapier's own `apply_torque_impulse`, i.e. `w += I^-1 * impulse` with the
    /// body's world-space inverse inertia, so the resulting spin matches what the
    /// pipeline would produce for the same impulse. Returns `false` for an unknown
    /// handle or non-finite input.
    pub fn apply_torque_impulse(&mut self, handle: RigidBodyHandle, torque: Vector) -> bool {
        if !torque.x.is_finite() || !torque.y.is_finite() || !torque.z.is_finite() {
            return false;
        }
        let Some(b) = self.bodies.get_mut(handle) else {
            return false;
        };
        b.apply_torque_impulse(torque, true);
        true
    }

    /// Get a rigid body's mass.
    pub fn body_mass(&self, handle: RigidBodyHandle) -> Option<f64> {
        self.bodies.get(handle).map(|b| b.mass())
    }

    /// Set a rigid body's total mass (`total_to_add` is the target mass in kg). Returns the previous mass
    /// (`body.mass()`) so tests / upper layers can build ratios. Only valid for existing bodies; a missing
    /// body returns `None`.
    ///
    /// The implementation goes through rapier's `set_additional_mass`, updating the mass distribution as a uniform block; the n-body
    /// sources' `gm` follow-up refresh happens in `refresh_n_body_sources` at the start of [`step`] / a Verlet substep,
    /// recomputing from `body.mass()`, so the next frame reflects the new mass automatically after calling this.
    pub fn set_body_mass(&mut self, handle: RigidBodyHandle, total_to_add: f64) -> Option<f64> {
        let b = self.bodies.get_mut(handle)?;
        let old = b.mass();
        // rapier 0.35: extra mass is reset through set_additional_mass; but `body.mass()` reads
        // `local_mprops` (composed from the colliders), and `additional_local_mprops` is by default only
        // composed in on the next step. So recompute is called once right here so that `body.mass()`
        // reflects it immediately (bodies without a collider take this path too: recompute folds additional
        // into local, keeping later reads consistent with the step path). On the anomaly path without a collider
        // recompute only moves additional into local and introduces no extra error.
        b.set_additional_mass(total_to_add, true);
        b.recompute_mass_properties_from_colliders(&self.colliders);
        Some(old)
    }

    /// Apply one finite burn and write both results onto the rigid body.
    ///
    /// The mass and the velocity increment come from
    /// [`crate::flight::dynamics::rocket_burn_step`]. The new mass goes through
    /// [`Self::set_body_mass`] and the new velocity through [`Self::set_body_linvel`],
    /// so a framed body keeps its authoritative in-frame velocity in step with the
    /// cached rigid-body velocity. Returns the new mass, or `None` when the handle
    /// is unknown or the burn inputs are rejected. A rejection writes nothing.
    pub fn apply_body_burn(
        &mut self,
        handle: RigidBodyHandle,
        dry_mass: f64,
        specific_impulse: f64,
        mass_flow: f64,
        direction: Vector,
        dt: f64,
    ) -> Option<f64> {
        let mass = self.body_mass(handle)?;
        let velocity = self.body_linvel(handle)?;
        let (new_mass, new_velocity) = crate::flight::dynamics::apply_burn_to_state(
            mass,
            velocity,
            dry_mass,
            specific_impulse,
            mass_flow,
            direction,
            dt,
        )?;
        self.set_body_mass(handle, new_mass)?;
        if !self.set_body_linvel(handle, new_velocity) {
            return None;
        }
        Some(new_mass)
    }

    /// Compute a "central body's Roche limit for it" report for a rigid body in this world. The Roche limit is the distance at which
    /// the tidal force on a satellite at the planet's surface equals the satellite's own gravity; inside it the satellite is torn apart.
    ///
    /// The primary's data is derived entirely from the central body registered by [`set_central_body`]: `equatorial_radius`
    /// is taken as the primary's radius, and `GM`/`G`/`((4/3)·π·R³)` gives the primary's mean density. The satellite's density cannot come from
    /// the `RigidBody` itself (it carries no such information) and **must come from the caller** (`secondary_density`,
    /// kg/m³, decided by your knowledge of the body's geometry and material model).
    ///
    /// The orbital distance is the magnitude from the rigid body's current position to the central body's centre of mass (the
    /// `position` of the first enabled `CelestialSource` whose body pointer matches, the world origin by default) - consistent with
    /// `celestial_acceleration`'s relative-vector convention (it follows the source's `position` after a floating-origin
    /// recentre).
    ///
    /// Returns `None` when:
    /// - `central_body` is not set, or its `equatorial_radius`/`gm` is non-positive / degenerate;
    /// - the rigid body does not exist;
    /// - `secondary_density` is not a finite positive number.
    ///
    /// **It does not change the advance** - it is a query only. If the physical effect of tidal pulling beyond the limit is wanted,
    /// add a force law separately; this function gives the upper layer the decision input "has the distance crossed the line".
    pub fn roche_limit_for(
        &self,
        handle: RigidBodyHandle,
        secondary_density: f64,
    ) -> Option<RocheLimitReport> {
        let central = self.central_body?;
        let body = self.bodies.get(handle)?;
        let primary_radius = central.equatorial_radius;
        if primary_radius <= 0.0 || central.gm <= 0.0 {
            return None;
        }
        if !secondary_density.is_finite() || secondary_density <= 0.0 {
            return None;
        }
        // The primary's mean density ρ = M / V = (GM/G) / ((4/3)·π·R³)
        let primary_mass = central.gm / G;
        let primary_density =
            primary_mass / ((4.0 / 3.0) * std::f64::consts::PI * primary_radius.powi(3));
        // Distance to the central body's centre of mass: take the matching celestial source's position (no longer the origin after a recentre);
        // with no matching source it falls back to the historical behaviour (the magnitude to the world origin).
        let orbital_distance = self
            .celestials
            .iter()
            .find(|s| s.enabled && std::ptr::eq(s.body, central))
            .map(|s| (body.translation() - s.position).length())
            .unwrap_or_else(|| body.translation().length());
        roche_limit_report(
            primary_radius,
            primary_density,
            secondary_density,
            orbital_distance,
        )
    }

    /// Compute the Hill sphere radius around this rigid body - the region its gravity dominates, the other criterion complementary
    /// to `roche_limit_for`: the Roche limit tells the distance at which "a satellite is torn apart by the primary's tides",
    /// while the Hill sphere tells the "range of dominant gravity outside the primary" (good for deciding whether a small satellite or spacecraft
    /// can orbit that body stably without being stripped away by the primary).
    ///
    /// `r_H ≈ a · (1 - e) · (m_sec / (3·m_pri))^(1/3)`.
    ///
    /// The primary's mass m_pri is recovered from `GM/G` of the body registered by `set_central_body`; the satellite's mass
    /// m_sec comes from the rigid body itself; the semi-major axis a and eccentricity e come from the caller - CosmosWorld
    /// propagates orbits directly and keeps no Keplerian elements, so they come from user space (e.g. from `body_state` via
    /// `mps_formula::spaceflight::state_to_elements`).
    ///
    /// Returns `None` when `central_body` is unset / the rigid body does not exist / `a` or `e` is illegal /
    /// `gm`≤0 / the rigid body's mass is ≤0.
    pub fn hill_radius_for(
        &self,
        handle: RigidBodyHandle,
        semi_major_axis: f64,
        eccentricity: f64,
    ) -> Option<f64> {
        let central = self.central_body?;
        let body = self.bodies.get(handle)?;
        let body_mass = body.mass();
        if central.gm <= 0.0 || body_mass <= 0.0 {
            return None;
        }
        let primary_mass = central.gm / G;
        hill_sphere_radius(primary_mass, body_mass, semi_major_axis, eccentricity)
    }

    /// Get the rigid body's full state slice (for orbit diagnostics).
    pub fn body_state(&self, handle: RigidBodyHandle) -> Option<BodyState> {
        self.bodies
            .get(handle)
            .map(|b| BodyState::new(b.translation(), b.linvel()))
    }

    /// The current number of dynamic rigid bodies.
    pub fn dynamic_body_count(&self) -> usize {
        self.bodies.iter().filter(|(_, b)| b.is_dynamic()).count()
    }

    /// The current number of rigid bodies of every type (dynamic, fixed and
    /// kinematic).
    ///
    /// [`Self::dynamic_body_count`] answers "how many are being integrated"; this
    /// one answers "how many are there", which is what a removal changes no matter
    /// what the body's type was (removing a fixed gravity-source body leaves the
    /// dynamic count untouched).
    pub fn body_count(&self) -> usize {
        self.bodies.len()
    }

    // -----------------------------------------------------------------------
    // Flight controllers (the Rust side of the `cosmos_flight_*` C entries)
    // -----------------------------------------------------------------------

    /// The slot index a handle occupies in the per-body tables (the same key
    /// `perturbations` and `kahan_state` use).
    fn body_slot(handle: RigidBodyHandle) -> usize {
        handle.into_raw_parts().0 as usize
    }

    /// Whether a flight controller is bound to `handle`, i.e. whether the flight
    /// layer owns that body's state for the current step.
    ///
    /// The table is keyed by the handle's arena slot ([`Self::body_slot`]), the key
    /// [`Self::flight_controller_exists`] uses. This associated form takes the
    /// table by slice so [`Self::collect_dynamic_tasks`] can read it inside the
    /// filter while the handle list is being rebuilt (no whole-`self` borrow).
    fn has_flight_controller(
        controllers: &[Option<crate::flight::controller::FlightController>],
        handle: RigidBodyHandle,
    ) -> bool {
        controllers
            .get(Self::body_slot(handle))
            .is_some_and(Option::is_some)
    }

    /// Attach a flight controller to `handle`, replacing any controller already
    /// there.
    ///
    /// Returns `false` — and stores nothing — when the body does not exist or the
    /// configuration is outside the flight model's domain
    /// ([`crate::flight::FlightConfig::valid`]); a controller that would silently
    /// produce no force on every step is worse than no controller.
    ///
    /// The controller survives until it is disposed, the body is removed
    /// ([`Self::remove_body`] disposes it), the world is restored from an archive,
    /// or the world is dropped. `clone` keeps it (the clone has the same handles),
    /// `clone_shallow` does not (it has no bodies).
    pub fn flight_controller_create(
        &mut self,
        handle: RigidBodyHandle,
        config: crate::flight::controller::FlightConfig,
    ) -> bool {
        if self.bodies.get(handle).is_none() {
            return false;
        }
        let Some(controller) = crate::flight::controller::FlightController::new(config) else {
            return false;
        };
        let slot = Self::body_slot(handle);
        if slot >= self.flight_controllers.len() {
            self.flight_controllers.resize_with(slot + 1, || None);
        }
        self.flight_controllers[slot] = Some(controller);
        true
    }

    /// Whether `handle` has a flight controller.
    pub fn flight_controller_exists(&self, handle: RigidBodyHandle) -> bool {
        Self::has_flight_controller(&self.flight_controllers, handle)
    }

    /// Detach and drop the flight controller of `handle`. `false` when it had
    /// none (an unknown handle included).
    pub fn flight_controller_dispose(&mut self, handle: RigidBodyHandle) -> bool {
        self.flight_controllers
            .get_mut(Self::body_slot(handle))
            .and_then(Option::take)
            .is_some()
    }

    /// Set the pilot controls of the controller bound to `handle`.
    ///
    /// Returns `false` when there is no controller or a channel is not finite
    /// (nothing is written in either case).
    pub fn flight_set_controls(
        &mut self,
        handle: RigidBodyHandle,
        controls: crate::flight::FlightControls,
    ) -> bool {
        self.flight_controllers
            .get_mut(Self::body_slot(handle))
            .and_then(Option::as_mut)
            .is_some_and(|controller| controller.set_controls(controls))
    }

    /// The pilot controls currently held by the controller bound to `handle`.
    pub fn flight_controls(
        &self,
        handle: RigidBodyHandle,
    ) -> Option<crate::flight::FlightControls> {
        self.flight_controllers
            .get(Self::body_slot(handle))?
            .as_ref()
            .map(|controller| controller.controls())
    }

    /// Evaluate the controller bound to `handle` at the body's **current** state
    /// without advancing it.
    ///
    /// `None` when the body has no controller, the handle is unknown, or the
    /// flight model refuses the state.
    pub fn flight_evaluate(
        &self,
        handle: RigidBodyHandle,
    ) -> Option<crate::flight::controller::FlightReport> {
        let controller = self
            .flight_controllers
            .get(Self::body_slot(handle))?
            .as_ref()?;
        let body = self.bodies.get(handle)?;
        controller.evaluate(body)
    }

    /// Advance the body flown by its controller `steps` times.
    ///
    /// Returns the report of the **last** step, or `None` when `steps == 0`, there
    /// is no controller, the handle is unknown, or the model refuses a step (the
    /// body is then left at the state of the last successful step). This is the
    /// only place the flight layer moves a body; [`Self::step`] does not call it,
    /// so a host decides whether a body is flown by the orbit integrator or by its
    /// controller. A body with a controller is therefore **excluded** from
    /// [`Self::step`]'s integrator (exactly like a framed body, and for the same
    /// reason): the controller already advanced its translation / velocity /
    /// attitude, and integrating the same body again would apply the world's
    /// gravity a second time on top of the flown state.
    ///
    /// That ownership holds on **both** integration paths. The explicit path drops
    /// the body from its task list ([`Self::collect_dynamic_tasks`]); the
    /// `RapierForce` path hands every dynamic body to `pipeline.step`, so
    /// [`Self::step_via_rapier_force`] additionally snapshots the flown bodies
    /// before the pipeline and writes the snapshot back afterwards. Either way one
    /// [`Self::step`] after [`Self::flight_step`] leaves the flown body exactly at
    /// the controller's result.
    pub fn flight_step(
        &mut self,
        handle: RigidBodyHandle,
        steps: u32,
    ) -> Option<crate::flight::controller::FlightReport> {
        // Disjoint field borrows: the controller table and the body set.
        let CosmosWorld {
            bodies,
            flight_controllers,
            ..
        } = self;
        let controller = flight_controllers
            .get_mut(Self::body_slot(handle))?
            .as_mut()?;
        let body = bodies.get_mut(handle)?;
        let mut report = None;
        for _ in 0..steps {
            report = Some(controller.step(body)?);
        }
        report
    }

    /// Solve a trim with the controller bound to `handle`.
    ///
    /// `None` when there is no controller for that body; the trim solver's own
    /// failure (`NonConverged` / `Infeasible` / `BadInputs`) is returned as the
    /// inner `Err`, not folded into "no controller".
    pub fn flight_trim(
        &self,
        handle: RigidBodyHandle,
        target: crate::flight::FlightTarget,
    ) -> Option<Result<crate::flight::TrimControls, crate::flight::TrimError>> {
        let controller = self
            .flight_controllers
            .get(Self::body_slot(handle))?
            .as_ref()?;
        Some(controller.trim(target))
    }

    /// Store a principal-inertia override (kg·m² on the body axes) on the
    /// controller bound to `handle`.
    ///
    /// Returns `false` when there is no controller for that body **or** the tensor
    /// is outside the domain a principal inertia has to satisfy (every component
    /// finite and strictly positive); nothing is written in either case. The
    /// caller distinguishes the two by
    /// [`Self::flight_controller_exists`], which is what the C entry does before it
    /// reports a status code.
    pub fn flight_set_principal_inertia(
        &mut self,
        handle: RigidBodyHandle,
        inertia: Vector,
    ) -> bool {
        self.flight_controllers
            .get_mut(Self::body_slot(handle))
            .and_then(Option::as_mut)
            .is_some_and(|controller| controller.set_principal_inertia(inertia))
    }

    /// Drop the principal-inertia override of the controller bound to `handle`,
    /// returning it to the airframe estimate.
    ///
    /// `false` only when the body has no controller; a controller without an
    /// override answers `true` (removing an absent override is a no-op, not a
    /// failure).
    pub fn flight_clear_principal_inertia(&mut self, handle: RigidBodyHandle) -> bool {
        let Some(controller) = self
            .flight_controllers
            .get_mut(Self::body_slot(handle))
            .and_then(Option::as_mut)
        else {
            return false;
        };
        controller.clear_principal_inertia();
        true
    }

    /// The principal inertia a trim of `handle`'s controller currently divides its
    /// angular residual by: the override when set, otherwise the thin-disc estimate
    /// built from the body's own mass and the configured main-rotor radius.
    ///
    /// `None` when there is no controller (or the handle names no live body), and
    /// `Some(None)` when there is one but neither an override nor an estimate is
    /// available — a zero-mass body (Rapier reports `0` for a fixed body) or a
    /// degenerate rotor radius. The C entry maps the two cases to two different
    /// status codes, which is why the shape is nested.
    pub fn flight_effective_principal_inertia(
        &self,
        handle: RigidBodyHandle,
    ) -> Option<Option<Vector>> {
        let controller = self
            .flight_controllers
            .get(Self::body_slot(handle))?
            .as_ref()?;
        let mass = self.body_mass(handle)?;
        Some(controller.effective_principal_inertia(mass))
    }

    /// Advance one step.
    ///
    /// The path is chosen by the `orbit_integration` configuration:
    /// - `RapierForce`: the total force is injected with `add_force` and rapier runs semi-implicit Euler internally.
    ///   When `dt > MAX_STEP_DT` it is split internally into several substeps of ≤ `MAX_STEP_DT`, with the force re-injected
    ///   in each substep, returning [`StepResult::Substepped`].
    /// - every other mode (`Verlet` / `Yoshida4` / `ForestRuth8` / `*Kahan`): celestial gravity +
    ///   n-body are integrated explicitly (symplectic) by [`crate::integrator`] and written back to translation/linvel, while rapier
    ///   only runs collision / constraints / orientation. The substep count comes from `verlet_substeps` (in adaptive mode it is additionally
    ///   refined by periapsis).
    ///
    /// Returns [`StepResult`], from which the caller can tell "why it did not advance".
    pub fn step(&mut self, dt: f64) -> StepResult {
        if !dt.is_finite() {
            return StepResult::Skipped(StepSkipReason::NonFinite);
        }
        if dt <= 0.0 {
            return StepResult::Skipped(StepSkipReason::NonPositive);
        }
        if dt > MAX_STEP_DT {
            return StepResult::Skipped(StepSkipReason::TooLarge);
        }

        // --- Arena: drain Java commands (Java→Rust zero-copy channel) ---
        // Before advancing the physics, apply the commands Java wrote into the command ring to the rigid bodies; after advancing, flush
        // the body slots for Java's zero-copy read-back (see the tail of this method).
        //
        // Note: the `RapierForce` path **must not** drain here. `step_via_rapier_force`
        // first calls `reset_forces` and then injects gravity, so any arena command that did `add_force` before the reset
        // would be zeroed, and the host would observe "all the forces in the command ring are lost, but
        // SetVelocity / ApplyImpulse still work". The RapierForce drain therefore lives
        // inside `step_via_rapier_force`, after the reset (see that function).
        let result = match self.orbit_integration {
            OrbitIntegration::RapierForce => {
                // The command ring is drained once (accumulating into arena_cmd_forces / arena_cmd_torques),
                // and then re-applied after the reset in every substep - see `step_via_rapier_force`.
                // Draining inside the substep loop is wrong: the ring is emptied in the first substep, later substeps get no
                // commands, and each substep's `reset_forces` wipes the previous substep's forces.
                self.drain_arena_commands();
                self.step_via_rapier_force(dt);
                StepResult::Stepped(dt)
            }
            OrbitIntegration::Verlet
            | OrbitIntegration::Yoshida4
            | OrbitIntegration::ForestRuth8
            | OrbitIntegration::Yoshida4Kahan
            | OrbitIntegration::ForestRuth8Kahan => {
                // The explicit integrator path accumulates the arena's AddForce into `arena_cmd_forces`,
                // which `explicit_substep` folds into an extra acceleration, so the drain has to happen first.
                self.drain_arena_commands();
                self.step_via_explicit(dt);
                StepResult::Stepped(dt)
            }
        };

        // The cosmos timestamp advances **only on a real advance**: the `Skipped` branches (non-finite / non-positive dt)
        // move no body, so time must not move either - otherwise "skipping a step" would consume time out of thin air.
        //
        // **But `Substepped` must advance it**: it walked a whole `dt` seconds (merely split into substeps internally),
        // so the timeline has to follow. Early versions recognised only `Stepped`, so in a RapierForce world with
        // "every step > MAX_STEP_DT" the clock never moved -> archives recorded a stale instant -> the domain gap was underestimated -> the catch-up was too short,
        // all with no error at all.
        if matches!(
            result,
            StepResult::Stepped(_) | StepResult::Substepped { .. }
        ) {
            self.timestamp_micros = self
                .timestamp_micros
                .saturating_add(micros_from_seconds(dt));
        }

        // --- Arena: flush body slots (Rust→Java zero-copy readback) ---
        //
        // Each body carries the **block it belongs to** (sector + domain): the
        // host's per-block load and unload wants "this piece of space", so what is
        // taken is the nearest **ancestor**, not the body's own frame. Both levels
        // are done in one walk of the parent chain (inside `flush_shared_arena`).
        self.flush_shared_arena();

        // The tail of every step clears the command force/torque accumulated during it (the command ring is SPSC, and one drain
        // only serves this step; the explicit path uses `arena_cmd_forces`, the RapierForce path uses both),
        // so nothing leaks into the next step.
        self.arena_cmd_forces.clear();
        self.arena_cmd_torques.clear();

        result
    }

    /// Radio propagation: collect the reflectors' latest positions -> advance one round.
    /// Called explicitly by Java after the celestial step (nodes / signals already submitted).
    /// The wavefront clock is this world's simulation timestamp, not the wall clock.
    pub fn radio_step(&mut self) {
        let Some(radio) = self.radio.as_mut() else {
            return;
        };

        // Take the reflector handles/radii out first, to avoid a borrow conflict with radio.step(&mut self) below
        let reflector_desc: Vec<(RigidBodyHandle, f64)> = radio
            .reflectors()
            .iter()
            .map(|r| (r.handle, r.radius))
            .collect();

        // Simulation time, not the wall clock: pause, speed-up and replay all share this timestamp.
        // `seconds_from_micros` is the single micros→seconds conversion; radio still counts milliseconds.
        let now_ms = (seconds_from_micros(self.timestamp_micros) * 1000.0).max(0.0) as u64;

        // Reflector positions: read this world's rigid bodies directly (f64, no copying from Java)
        let mut reflector_pos: Vec<crate::radio::ReflectorState> =
            Vec::with_capacity(reflector_desc.len());
        for (handle, radius) in reflector_desc {
            if let Some(pos) = self.bodies.get(handle).map(|b| b.translation()) {
                let (idx, generation) = handle.into_raw_parts();
                reflector_pos.push(crate::radio::ReflectorState {
                    handle_raw: ((idx as u64) << 32) | (generation as u64),
                    pos,
                    radius,
                });
            }
        }
        radio.step(&reflector_pos, now_ms);
    }

    // ==================== Radio sub-world operations ====================
    //
    // The three entries that mutate the transceiver table mirror every change into
    // `radio_nodes` as well (in the same order the sub-world keeps them), because the
    // v9 world archive has to write the whole node while `RadioWorld` only exposes
    // node ids. Entries that are ignored by a disabled sub-world ignore the mirror
    // too, so the two can never disagree.

    /// Enable the radio propagation sub-world (idempotent; a no-op when already enabled).
    pub fn enable_radio(&mut self) {
        if self.radio.is_none() {
            self.radio = Some(crate::radio::RadioWorld::new());
            // A freshly created sub-world has no transceivers, and neither may the
            // archive mirror: a previous world's node table must not leak into it.
            self.radio_nodes.clear();
        }
    }

    /// Whether radio is enabled.
    pub fn radio_enabled(&self) -> bool {
        self.radio.is_some()
    }

    /// Set the radio wave speed (m/s). Java calls it once after building the world; ignored when radio is not enabled.
    pub fn radio_set_wave_speed(&mut self, speed: f64) {
        if let Some(radio) = self.radio.as_mut() {
            radio.set_wave_speed(speed);
        }
    }

    /// The current wave speed (m/s); returns 0 when radio is not enabled.
    pub fn radio_wave_speed(&self) -> f64 {
        self.radio.as_ref().map_or(0.0, |radio| radio.wave_speed())
    }

    /// Register a reflecting body (a planet / star, ... by rigid-body handle + radius).
    /// Returns false when radio is not enabled yet or the handle is invalid.
    pub fn radio_add_reflector(&mut self, handle: RigidBodyHandle, radius: f64) -> bool {
        let Some(radio) = self.radio.as_mut() else {
            return false;
        };
        if self.bodies.get(handle).is_none() {
            return false;
        }
        radio.add_reflector(handle, radius);
        true
    }

    /// Remove a reflecting body.
    pub fn radio_remove_reflector(&mut self, handle: RigidBodyHandle) {
        if let Some(radio) = self.radio.as_mut() {
            radio.remove_reflector(handle);
        }
    }

    /// Submit a radio transceiver (register it, or overwrite by id).
    pub fn radio_register_node(&mut self, node: crate::radio::RadioNode) {
        if let Some(radio) = self.radio.as_mut() {
            // Same rule as `RadioWorld::register_node` (replace by id, else append), so the
            // archive mirror keeps the sub-world's order.
            match self.radio_nodes.iter_mut().find(|n| n.id == node.id) {
                Some(slot) => *slot = node.clone(),
                None => self.radio_nodes.push(node.clone()),
            }
            radio.register_node(node);
        }
    }

    /// Overwrite the whole transceiver table (Java sends every online node each tick).
    pub fn radio_set_nodes(&mut self, nodes: Vec<crate::radio::RadioNode>) {
        if let Some(radio) = self.radio.as_mut() {
            self.radio_nodes = nodes.clone();
            radio.set_nodes(nodes);
        }
    }

    /// Unregister a transceiver.
    pub fn radio_unregister_node(&mut self, id: u64) {
        if let Some(radio) = self.radio.as_mut() {
            self.radio_nodes.retain(|n| n.id != id);
            radio.unregister_node(id);
        }
    }

    /// Submit a signal (a transmission).
    pub fn radio_submit_signal(&mut self, signal: crate::radio::ActiveSignal) {
        if let Some(radio) = self.radio.as_mut() {
            radio.submit_signal(signal);
        }
    }

    /// Submit signals in a batch (a transmission list).
    pub fn radio_submit_signals(&mut self, signals: Vec<crate::radio::ActiveSignal>) {
        if let Some(radio) = self.radio.as_mut() {
            for signal in signals {
                radio.submit_signal(signal);
            }
        }
    }

    /// Take this round's propagation results (signal id, receiving node id, power, frequency shift).
    pub fn radio_take_results(&mut self) -> Vec<crate::radio::RadioResult> {
        self.radio
            .as_mut()
            .map(|r| r.take_results())
            .unwrap_or_default()
    }

    pub fn radio_take_results_limited(
        &mut self,
        capacity: usize,
    ) -> Vec<crate::radio::RadioResult> {
        self.radio
            .as_mut()
            .map(|r| r.take_results_limited(capacity))
            .unwrap_or_default()
    }

    pub fn radio_node_count(&self) -> usize {
        self.radio.as_ref().map_or(0, |r| r.node_count())
    }

    pub fn radio_reflector_count(&self) -> usize {
        self.radio.as_ref().map_or(0, |r| r.reflector_count())
    }

    /// Advance `n` steps of `dt` seconds each. Equivalent to looping `step(dt)`, but the validity check of `dt`
    /// happens once up front. Returns the aggregated diagnosis:
    /// - `Ok(())`: every step advanced normally.
    /// - `Err(reason)`: `dt` is illegal and the whole batch did not advance.
    pub fn step_n(&mut self, dt: f64, n: u32) -> Result<(), StepSkipReason> {
        if !dt.is_finite() {
            return Err(StepSkipReason::NonFinite);
        }
        if dt <= 0.0 {
            return Err(StepSkipReason::NonPositive);
        }
        if dt > MAX_STEP_DT {
            return Err(StepSkipReason::TooLarge);
        }
        for _ in 0..n {
            // With a legal dt, step never returns Skipped again, so each step's StepResult is discarded here.
            let _ = self.step(dt);
        }
        Ok(())
    }

    /// Get all n-body sources (read-only).
    pub fn n_body_sources(&self) -> &[NBodySource] {
        &self.n_body_sources
    }

    // ==================== Frame scopes ====================

    /// Frame scope (read-only): the frame graph plus every body's authoritative in-frame state.
    pub fn frames(&self) -> &FrameScope {
        &self.frames
    }

    /// Frame scope (mutable): adding frames, moving bodies across frames, changing frame origins.
    ///
    /// Changing in-frame state directly bypasses the integrator's cached-view synchronisation - **after any such change
    /// [`Self::sync_framed_root_views`] must be called**, otherwise `translation` (what the arena / queries / the host
    /// read) stays at the old value. This method is for tests and for the host building a scene; steady-state evolution goes through `step`.
    pub fn frames_mut(&mut self) -> &mut FrameScope {
        &mut self.frames
    }

    /// Register a rigid body under `frame`, using its **current root-frame coordinates** as the starting point (the body does not jump).
    ///
    /// When root-frame coordinates cannot hold the in-frame coordinates (`7e6 m` from the frame origin at `1e26 m` - the ulp at that magnitude is
    /// `2.2e10 m`) [`Self::assign_frame_local`] must be used instead: this entrance derives from the root frame,
    /// and in that case it yields 0. See [`FrameScope::assign`].
    ///
    /// Rejected cases (all of which would silently compute the wrong thing, hence the explicit failure):
    /// - a mode other than `Verlet`/`Yoshida4`/`ForestRuth8`: `RapierForce` integrates in
    ///   `translation` (the root frame) and `*Kahan` stores its accumulator state by root-frame slot number, so neither
    ///   has a place for in-frame precision;
    /// - the frame carries a non-identity orientation: the Coriolis / centrifugal terms are missing;
    /// - the frame does not exist / the root-frame coordinates are not finite / the handle does not exist.
    pub fn assign_frame(
        &mut self,
        handle: RigidBodyHandle,
        frame: FrameId,
    ) -> Result<(), FrameError> {
        self.check_frame_integration_mode()?;
        let Some(b) = self.bodies.get(handle) else {
            return Err(FrameError::UnknownFrame);
        };
        let (pos, vel) = (b.translation(), b.linvel());
        self.frames.assign(handle, frame, pos, vel)?;
        // Collision groups: no contacts across frames (see `FrameScope::collision_groups_for`).
        // cosmos creates no colliders today, so this iterates an empty set - the hook is in place.
        self.apply_frame_collision_groups();
        Ok(())
    }

    /// Register a rigid body under `frame` with the **in-frame coordinates supplied directly** (the correct entrance for multi-scale scenes).
    ///
    /// The only difference from [`Self::assign_frame`] is where the coordinates come from: nothing is derived from the root frame here, so
    /// it does not matter that the root-frame coordinates have already lost significant bits. The rejected cases are the same.
    pub fn assign_frame_local(
        &mut self,
        handle: RigidBodyHandle,
        frame: FrameId,
        local: Position,
    ) -> Result<(), FrameError> {
        self.check_frame_integration_mode()?;
        let Some(b) = self.bodies.get(handle) else {
            return Err(FrameError::UnknownFrame);
        };
        let vel = b.linvel();
        self.frames.assign_local(handle, frame, local, vel)?;
        self.apply_frame_collision_groups();
        // Sync the cached view at once so that the arena / queries read the correct root-frame coordinates.
        self.sync_framed_root_views();
        Ok(())
    }

    /// Declares **what a body is** (see [`crate::body_role::BodyClass`]).
    ///
    /// Independent of the frame, and deliberately not validated against it: a host may classify
    /// a body before attaching it to a frame or after, and the declaration stays authoritative
    /// either way. [`Self::contradicting_body_classes`] reports the mismatch when a caller wants
    /// to act on it. A body in an unloaded/frozen frame returns
    /// [`FrameError::UnknownFrame`] without changing the cached declaration.
    pub fn set_body_class(
        &mut self,
        handle: RigidBodyHandle,
        class: crate::body_role::BodyClass,
    ) -> Result<(), FrameError> {
        if self.bodies.get(handle).is_none() {
            return Err(FrameError::UnknownBody);
        }
        if self
            .frames
            .state(handle)
            .is_some_and(|state| self.frames.graph().frozen(state.frame()))
        {
            return Err(FrameError::UnknownFrame);
        }
        self.frames.set_class(handle, class);
        Ok(())
    }

    /// The declared class of a body, if the host declared one.
    pub fn body_class(&self, handle: RigidBodyHandle) -> Option<crate::body_role::BodyClass> {
        self.frames.class(handle)
    }

    /// Removes a body's declared class without touching its frame. The operation is ignored while
    /// the body's frame is frozen; use [`Self::set_body_class`] when the host needs a refusal
    /// result for an attempted metadata change.
    pub fn clear_body_class(&mut self, handle: RigidBodyHandle) {
        self.frames.clear_class(handle);
    }

    /// Bodies whose declared class disagrees with the level of the frame they hang from.
    ///
    /// A report, not a repair: the class stays authoritative, and this exists so a host can log
    /// or fail on its own terms instead of the mismatch staying invisible. Bodies with no frame,
    /// no class, or a frame without a level are not reported - there is nothing to contradict.
    pub fn contradicting_body_classes(
        &self,
    ) -> Vec<(RigidBodyHandle, crate::body_role::BodyClass)> {
        self.frames
            .framed_handles()
            .iter()
            .filter_map(|handle| {
                let class = self.frames.class(*handle)?;
                let state = self.frames.state(*handle)?;
                // `anchored()` keeps the frame glued to the coordinate: only the level of that one
                // frame is needed here, and there is no pair to mix up.
                let level = self
                    .frames
                    .graph()
                    .frame(state.anchored().frame())
                    .and_then(|f| f.level());
                class
                    .contradicts_frame_level(level)
                    .then_some((*handle, class))
            })
            .collect()
    }

    /// For replay only: register an in-frame body and **use the recorded in-frame velocity directly** (never read `b.linvel()`).
    ///
    /// [`Self::assign_frame_local`] reads the velocity from the rigid body - that is the root-frame cached view, which in a rotating frame
    /// differs from the in-frame velocity by `ω×r`. Replay must use the recorded value, otherwise every restore injects another error.
    pub fn replay_attach(
        &mut self,
        handle: RigidBodyHandle,
        frame: FrameId,
        local: Position,
        velocity: Vector,
    ) -> Result<(), FrameError> {
        self.check_frame_integration_mode()?;
        if self.bodies.get(handle).is_none() {
            return Err(FrameError::UnknownFrame);
        }
        self.frames.assign_local(handle, frame, local, velocity)?;
        self.apply_frame_collision_groups();
        self.sync_framed_root_views();
        Ok(())
    }

    /// **Re-parent an in-frame body across frames** (comet capture / escape, ).
    ///
    /// The scenario: a comet on a periodic orbit in a star system enters a planet's Hill sphere and is **captured** - it now belongs to
    /// the planet system and its authoritative coordinates become "coordinates relative to the planet". That is not just moving a position:
    ///
    /// 1. the coordinates have to convert through the **nearest common ancestor** (the common ancestor of the star and planet systems is the star, not
    ///    the root - going around the root would lose the whole `1.5e11 m` separation at `1e26`);
    /// 2. the velocity has to be rebased (a rotating frame's transport velocity `ω×r` differs on the two sides);
    /// 3. the `translation` cached view has to be rebuilt at once, otherwise the host still reads the old frame's projection.
    ///
    /// An escape is the reverse call (planet frame -> star frame), through the same entrance.
    ///
    /// Returns `Err` and **changes no state**: the body does not exist, the frame does not exist, different roots, nested rotation.
    /// A failed capture beats capturing into a wrong position - a wrong position silently spoils the whole subsequent trajectory.
    ///
    pub fn reparent_frame(
        &mut self,
        handle: RigidBodyHandle,
        new_frame: FrameId,
    ) -> Result<(), FrameError> {
        self.check_frame_integration_mode()?;
        // Do the full conversion inside `FrameScope` first (it changes no state on failure).
        self.frames.reparent(handle, new_frame)?;
        // The frame changed after the rebasing, so the collision groups follow it (one group per frame).
        self.apply_frame_collision_groups();
        // Rebuild the root-frame cached view at once: that is what the host / arena read.
        self.sync_framed_root_views();
        Ok(())
    }

    /// Lower the celestial sources into `probe_frame`'s coordinate system (the **nearest common ancestor** measure, ).
    ///
    /// Each entry is "that source's coordinates in the probe frame":
    ///
    /// - when the source declares a `frame` it goes through [`FrameGraph::position_in`] (the NCA, the shortest path); different
    ///   roots have no legal local coordinates and are marked `None` (the caller falls back to the root-frame measure instead of dropping the source);
    /// - when the source declares no frame it is a host root/world coordinate: first
    ///   [`FrameGraph::position_from_root`] converts it to root-local, then the existing NCA path lowers it to the probe.
    ///
    /// Going around the root is wrong: the ulp at `1e26` is `1.6e10 m`, and the star-planet `1.5e11 m` separation keeps only one
    /// significant digit at that magnitude, so the gravity direction comes out skewed. The NCA makes every subtraction happen at **this level's scale**
    /// rather than at the root.
    ///
    /// The returned length equals that of `self.celestials`; when a source cannot be computed (different roots), **the root-frame
    /// fallback is kept** instead of dropping the entry - dropping it would silently remove its gravity, which is harder to find than a skew.
    ///
    fn localize_celestials_for(&self, probe_frame: FrameId) -> Vec<Option<Vector>> {
        let graph = self.frames.graph();
        self.celestials
            .iter()
            .map(|src| match src.frame {
                // `Anchored` keeps the source's frame glued to its coordinate: the pair can no
                // longer be threaded through the wrong call.
                Some(sf) if sf != probe_frame => graph
                    .to_frame(
                        Anchored::new(sf, Position::from_vector(src.position)),
                        probe_frame,
                    )
                    .ok()
                    .map(|p| p.local().to_vector()),
                Some(_) => Some(src.position),
                None => graph
                    .root_of(probe_frame)
                    .and_then(|root| {
                        // Host/world coordinates are not root-local when the
                        // root carries a rotation. Undo that rotation before
                        // entering the ordinary NCA conversion.
                        graph
                            .position_from_root(root, Position::from_vector(src.position))
                            .and_then(|local| {
                                graph.to_frame(Anchored::new(root, local), probe_frame)
                            })
                    })
                    .ok()
                    .map(|p| p.local().to_vector()),
            })
            .collect()
    }

    /// Prepare an **already localised** source view for an in-frame probe:
    /// the celestial sources / n-body sources (position table + SOA table) / the Sun position, all lowered into `probe_frame`.
    ///
    /// # Why n-body needs this step too
    ///
    /// An n-body source's position used to come from `body.translation()` - the **root-frame cached view**. For a
    /// one-level chain that is fine (the conclusion of  §2), but on a five-level chain it is accumulated along the chain and
    /// carries `1e11 m`-scale rounding of its own: the star-planet `1.5e11 m` separation keeps only one significant digit,
    /// so the mutual-attraction direction comes out skewed.
    ///
    /// This method lowers by the source's **own declared frame** into the probe frame:
    ///
    /// | source case | measure |
    /// | --- | --- |
    /// | the source rigid body has a frame | `position_in` (nearest common ancestor, exact) |
    /// | the source rigid body has no frame | `position_from_root` (only the root is available; the source has no other coordinates) |
    ///
    /// The second row is a **known suboptimal path**, but it is not a regression: a source without a frame only ever has root-frame coordinates.
    /// The matching rule is written in : for cross-scale n-body, the source has to carry a frame.
    ///
    /// The orientation table (`scratch_source_rotations`) takes no part in the localisation - an orientation is a pure direction quantity, rebasing changes
    /// only the direction, not "which source", and the near field of irregular distributions uses relative quantities within one frame.
    ///
    /// Filling four tables in one pass instead of four separate graph queries: a graph query is an `O(depth)` chain walk, and recomputing per table would
    /// multiply the per-probe cost several times, while in-frame bodies usually number in single digits.
    ///
    fn prepare_frame_view(&mut self, probe_frame: FrameId) {
        // Celestial sources and the Sun first (read-only over `frames` + `celestials`).
        self.scratch_celestial_local = self.localize_celestials_for(probe_frame);
        self.prepare_force_positions(Some(probe_frame));

        let graph = self.frames.graph();
        // The Sun (radiation-pressure perturbation): likewise lowered into the probe frame. When no Sun is set the original value (zero) is kept,
        // and `add_perturbation_segment` does not read it without `enable_solar`.
        self.scratch_sun_local = if self.sun_position == Vector::ZERO {
            Vector::ZERO
        } else {
            graph
                .root_of(probe_frame)
                .and_then(|root| {
                    graph.to_frame(
                        Anchored::new(root, Position::from_vector(self.sun_position)),
                        probe_frame,
                    )
                })
                .map(|p| p.local().to_vector())
                .unwrap_or(Vector::new(f64::NAN, f64::NAN, f64::NAN))
        };

        // n-body sources: a table laid out by arena slot plus an SOA table in `n_body_sources` order.
        let buf_len = self.scratch_source_positions.len();
        self.scratch_source_positions_local.truncate(buf_len);
        if self.scratch_source_positions_local.len() < buf_len {
            self.scratch_source_positions_local
                .resize_with(buf_len, || Vector::ZERO);
        }
        self.scratch_source_pos_gm_local.clear();
        self.scratch_source_pos_gm_local
            .reserve(self.n_body_sources.len());

        for s in &self.n_body_sources {
            let idx = s.handle.into_raw_parts().0 as usize;
            // The source's authoritative position: in-frame coordinates when it has a frame, otherwise the root-frame cached view.
            let localized = match self.frames.state(s.handle) {
                Some(st) if st.frame() != probe_frame => graph
                    .to_frame(Anchored::new(st.frame(), st.position()), probe_frame)
                    .ok()
                    .map(|p| p.local().to_vector())
                    .unwrap_or(Vector::new(f64::NAN, f64::NAN, f64::NAN)),
                Some(st) => st.position().to_vector(),
                None => graph
                    .root_of(probe_frame)
                    .and_then(|root| {
                        graph.to_frame(
                            Anchored::new(
                                root,
                                Position::from_vector(self.scratch_source_positions[idx]),
                            ),
                            probe_frame,
                        )
                    })
                    .ok()
                    .map(|p| p.local().to_vector())
                    .unwrap_or(Vector::new(f64::NAN, f64::NAN, f64::NAN)),
            };
            if idx < self.scratch_source_positions_local.len() {
                self.scratch_source_positions_local[idx] = localized;
            }
            self.scratch_source_pos_gm_local.push((localized, s.gm));
        }
    }

    /// The **sector block an in-frame rigid body belongs to** (the nearest sector ancestor + its edge-length exponent).
    ///
    /// A sector is a block: every entity in one piece of space shares the same lattice index. A body may live in a
    /// planet frame (far deeper than a sector), so this walks the parent chain up to the **nearest** sector frame - that is the piece of
    /// space it is in. Not on any sector chain (or the body has no frame) returns `None`.
    ///
    /// Why not "the body's own frame": when the host loads/unloads by block and does per-block LOD, what it needs is "which
    /// block does this body belong to", while its coordinate system may be far deeper than a block. Mixing the two robs the concept of "block"
    /// of its meaning.
    ///
    pub fn enclosing_sector(
        frames: &crate::frame_scope::FrameScope,
        handle: RigidBodyHandle,
    ) -> Option<(crate::sector::SectorIndex, u32)> {
        let state = frames.state(handle)?;
        let graph = frames.graph();
        let mut cur = Some(state.frame());
        // The depth has a hard cap (MAX_FRAME_DEPTH), so the loop always terminates.
        while let Some(id) = cur {
            let f = graph.frame(id)?;
            if let Some(s) = f.sector() {
                return Some(s);
            }
            cur = f.parent();
        }
        None
    }

    /// Register a **domain** frame so that it comes under load/unload management.
    ///
    /// Frame creation (`add_domain`) and registration are separate because their responsibilities differ: the frame graph only cares about topology and coordinates,
    /// while the loaded state is a **host-side lifecycle** belonging to the world, not to the frame graph. The split also lets "tests that do not care about
    /// the domain lifecycle" avoid touching the registry.
    ///
    pub fn domain_register(&mut self, frame: FrameId) -> Result<(), FrameError> {
        let Some(f) = self.frames.graph().frame(frame) else {
            return Err(FrameError::UnknownFrame);
        };
        let Some((index, edge_exp)) = f.domain() else {
            return Err(FrameError::UnknownFrame);
        };
        let (index, edge_exp) = (index.clone(), edge_exp);
        self.domains.register(frame, index, edge_exp);
        self.refresh_unloaded_domain_locks()?;
        Ok(())
    }

    /// Whether that domain is loaded; `None` = never registered.
    pub fn domain_is_loaded(&self, frame: FrameId) -> Option<bool> {
        self.domains.is_loaded(frame)
    }

    /// Number of loaded / unloaded domains.
    pub fn domain_loaded_count(&self) -> usize {
        self.domains.loaded_count()
    }
    /// See [`Self::domain_loaded_count`].
    pub fn domain_unloaded_count(&self) -> usize {
        self.domains.unloaded_count()
    }

    /// The domain registry (read-only).
    pub fn domains(&self) -> &crate::domain_registry::DomainRegistry {
        &self.domains
    }

    /// The cosmos **timestamp**: simulation time in **microseconds**, advanced by [`Self::step`].
    ///
    /// Why an `i64` and not an f64: at `t ≈ 1e12 s` (about 30 000 years) the ulp of f64 is already
    /// `1.2e-4 s`, and further out not even milliseconds are accurate. The timestamp is **part of the archive**, and once it loses precision
    /// "how far behind is this domain" can never be worked out. An integer tick loses no resolution with the absolute instant.
    ///
    /// It is the **shared timeline of the whole world**: every loaded domain sits at this instant. When a domain is archived its tick
    /// is recorded, and reloading computes the gap from it, see [`Self::domain_restore_and_catch_up_from`].
    ///
    pub fn timestamp(&self) -> i64 {
        self.timestamp_micros
    }

    /// The timestamp converted to seconds (f64), for physical computation **only**.
    ///
    /// Do not store the result back into the timestamp: f64 seconds lose digits at large instants, an integer tick does not.
    pub fn time_seconds(&self) -> f64 {
        seconds_from_micros(self.timestamp_micros)
    }

    /// Set the timeline to a given tick (offline continuation / aligning the epoch after loading).
    ///
    /// It only changes the **time label** and touches no body or frame state - "set the clock to T" and "evolve the world to
    /// T" are two different things; for the latter see [`Self::domain_restore_and_catch_up_from`].
    ///
    /// Any `i64` is a legal instant (negatives included: before the epoch), so there is no rejection branch.
    ///
    pub fn set_timestamp(&mut self, micros: i64) {
        self.timestamp_micros = micros;
    }

    /// All frames in the domain subtree (the domain frame itself included).
    fn subtree_frames(&self, root: FrameId) -> Result<Vec<FrameId>, FrameError> {
        let graph = self.frames.graph();
        if graph.frame(root).is_none() {
            return Err(FrameError::UnknownFrame);
        }
        Ok(graph
            .ids()
            .filter(|id| graph.is_ancestor(root, *id))
            .collect())
    }

    /// **Unload** a domain: store the authoritative state in the cache and freeze the dynamic bodies inside it.
    ///
    /// Why freezing is mandatory: copying the state without freezing would let the bodies keep integrating while unloaded, and the cache would be stale at once;
    /// the next `load` would drag them back to an older instant - a silent "time reversal", more dangerous than not caching.
    ///
    /// When it is already unloaded it returns `Ok(())` (idempotent).
    ///
    pub fn domain_unload(&mut self, frame: FrameId) -> Result<(), FrameError> {
        match self.domains.is_loaded(frame) {
            None => return Err(FrameError::UnknownFrame),
            Some(false) => return Ok(()),
            Some(true) => {}
        }
        let ids = self.subtree_frames(frame)?;

        // 1. Frame state snapshot.
        let mut frames_snap = Vec::with_capacity(ids.len());
        for id in &ids {
            let Some(f) = self.frames.graph().frame(*id) else {
                return Err(FrameError::UnknownFrame);
            };
            frames_snap.push((*id, f.origin(), f.rotation(), f.angular_velocity()));
        }

        // 2. Snapshot of the authoritative state of the in-frame bodies in the domain, plus their body types.
        let mut bodies_snap = Vec::new();
        for h in self.frames.framed_handles().to_vec() {
            let Some(st) = self.frames.state(h) else {
                continue;
            };
            if !ids.contains(&st.frame()) {
                continue;
            }
            let Some(body) = self.bodies.get(h) else {
                continue;
            };
            bodies_snap.push((
                h,
                st.position(),
                st.velocity,
                body.angvel(),
                body.body_type(),
            ));
        }

        // 3. Freeze (switch to Fixed). This must come after the snapshot: the snapshot has to record the body type **before** freezing.
        //
        // **`KinematicPositionBased` must be frozen too**: its position is driven by the caller's
        // `next_kinematic_position`, and without freezing it keeps advancing during "unload", while
        // `domain_load` pulls the position back to the unload instant - a silent time reversal (the host's script
        // says "it reached here", the world says "no, it is still three hours ago", with no error at all).
        for (h, .., ty) in &bodies_snap {
            if matches!(
                ty,
                RigidBodyType::Dynamic
                    | RigidBodyType::KinematicVelocityBased
                    | RigidBodyType::KinematicPositionBased
            ) && let Some(b) = self.bodies.get_mut(*h)
            {
                b.set_body_type(RigidBodyType::Fixed, true);
            }
        }

        let Some(slot) = self.domains.slot_mut(frame) else {
            return Err(FrameError::UnknownFrame);
        };
        slot.cache = Some(crate::domain_registry::DomainCache {
            frames: frames_snap,
            bodies: bodies_snap,
        });
        self.refresh_unloaded_domain_locks()?;
        Ok(())
    }

    /// **Load** a domain: restore the frame state and the bodies' authoritative state from the cache, and restore the body types.
    ///
    /// When it is already loaded it returns `Ok(())` (idempotent).
    ///
    /// Restoring writes **in-frame** coordinates and velocities (the authoritative values), not the root-frame view - the latter
    /// is only a cache and loses bits once the chain is deep.
    ///
    pub fn domain_load(&mut self, frame: FrameId) -> Result<(), FrameError> {
        let Some(slot) = self.domains.slot(frame) else {
            return Err(FrameError::UnknownFrame);
        };
        let Some(cache) = slot.cache.clone() else {
            return Ok(());
        };
        if self.has_unloaded_domain_ancestor(frame) {
            return Err(FrameError::UnknownParent);
        }
        // Validate the entire cache before changing its frames, bodies, or registry
        // entry. This keeps an invalid or stale cache available for diagnosis/retry.
        if cache.frames.iter().any(|(id, origin, _, omega)| {
            self.frames.graph().frame(*id).is_none() || !origin.is_finite() || !omega.is_finite()
        }) || cache
            .bodies
            .iter()
            .any(|(handle, position, velocity, angular_velocity, _)| {
                self.bodies.get(*handle).is_none()
                    || !position.is_finite()
                    || !velocity.is_finite()
                    || !angular_velocity.is_finite()
            })
        {
            return Err(FrameError::UnknownFrame);
        }
        self.frames.graph_mut().set_subtree_frozen(frame, false)?;
        for (id, origin, rot, omega) in &cache.frames {
            let g = self.frames.graph_mut();
            if !g.set_origin(*id, *origin)
                || !g.set_rotation(*id, *rot)
                || !g.set_angular_velocity(*id, *omega)
            {
                let _ = g.set_subtree_frozen(frame, true);
                return Err(FrameError::UnknownFrame);
            }
        }
        for (h, pos, vel, angvel, ty) in &cache.bodies {
            self.frames.set_local_position(*h, *pos);
            self.frames.set_velocity(*h, *vel);
            if let Some(b) = self.bodies.get_mut(*h) {
                b.set_body_type(*ty, true);
                // Freezing clears Rapier's complete velocity state, so restore both
                // linear and angular velocity after restoring the body type.
                b.set_linvel(*vel, true);
                b.set_angvel(*angvel, true);
            }
        }
        let Some(slot) = self.domains.slot_mut(frame) else {
            return Err(FrameError::UnknownFrame);
        };
        slot.cache = None;
        self.refresh_unloaded_domain_locks()?;
        self.sync_framed_root_views();
        Ok(())
    }

    fn has_unloaded_domain_ancestor(&self, frame: FrameId) -> bool {
        let mut current = self.frames.graph().frame(frame).and_then(|f| f.parent());
        while let Some(id) = current {
            if self.domains.is_loaded(id) == Some(false) {
                return true;
            }
            current = self.frames.graph().frame(id).and_then(|f| f.parent());
        }
        false
    }

    fn refresh_unloaded_domain_locks(&mut self) -> Result<(), FrameError> {
        let all: Vec<_> = self.frames.graph().ids().collect();
        for id in all {
            self.frames.graph_mut().set_frozen(id, false)?;
        }
        let locked: Vec<_> = self
            .domains
            .entries()
            .filter(|slot| slot.cache.is_some())
            .map(|slot| slot.frame)
            .collect();
        for id in locked {
            self.frames.graph_mut().set_subtree_frozen(id, true)?;
        }
        Ok(())
    }

    /// **Unload and archive** a domain: first build and successfully write the archive, then follow
    /// [`Self::domain_unload`] to freeze + cache ( §7). If the write fails the domain stays loaded.
    ///
    /// An already-unloaded domain can be archived too (`domain_unload` is idempotent), so "unload -> archive" can be called repeatedly
    /// without losing the archive just because it was already unloaded.
    ///
    pub fn domain_archive(
        &mut self,
        frame: FrameId,
        store: &crate::domain_store::DomainStore,
    ) -> Result<crate::domain_store::ArchiveStats, crate::domain_store::StoreError> {
        let archive = self.prepare_archive(frame)?;
        let stats = store.save(&archive)?;
        self.domain_unload(frame)?;
        Ok(stats)
    }

    /// **Unload and archive to a given absolute file path** ( §7).
    ///
    /// The same as [`Self::domain_archive`], except the file name comes from the caller instead of being derived from the index.
    /// The path must be **absolute**: a relative path drifts with the host's working directory, see
    /// [`crate::domain_store::DomainStore::ensure_absolute`].
    ///
    pub fn domain_archive_to(
        &mut self,
        frame: FrameId,
        path: &std::path::Path,
    ) -> Result<crate::domain_store::ArchiveStats, crate::domain_store::StoreError> {
        use crate::domain_store::StoreError;
        // Validate the path before unloading: an illegal path must not leave the domain unloaded (that would be the "write failed but
        // the state already changed" halfway state, which is harder to recover from than a plain failure).
        crate::domain_store::DomainStore::ensure_absolute(path).map_err(StoreError::Io)?;
        let archive = self.prepare_archive(frame)?;
        let store = crate::domain_store::DomainStore::new(path.parent().unwrap_or(path));
        let stats = store.save_archive_to(path, &archive)?;
        self.domain_unload(frame)?;
        Ok(stats)
    }

    /// **Unload the domain in place** after the archive has been built and successfully written.
    ///
    /// Unloading freezes the domain's dynamic bodies to `Fixed`, so the archive has to capture the body types before that; and the write
    /// must also complete before the unload, so that a disk failure cannot leave the world already unloaded. This returns the archive and
    /// the write statistics, from which the caller chooses the target path.
    fn prepare_archive(
        &mut self,
        frame: FrameId,
    ) -> Result<crate::domain_store::DomainArchive, crate::domain_store::StoreError> {
        self.build_domain_archive(frame)
    }

    /// Capture the domain subtree as a **self-contained** archive (topology + levels + names + state + bodies).
    ///
    /// "Self-contained" means: given this structure, an **empty world** can rebuild the subtree as well
    /// (see [`Self::apply_domain_archive`]). So it has to carry the parent frame, the levels and the names - none of which
    /// can be derived from coordinates.
    ///
    /// Frames are in ascending id (a parent always appears before its child), which makes the bytes deterministic and the rebuild a single pass.
    pub fn build_domain_archive(
        &self,
        frame: FrameId,
    ) -> Result<crate::domain_store::DomainArchive, crate::domain_store::StoreError> {
        use crate::domain_store::{ArchivedBody, ArchivedFrame, DomainArchive, StoreError};
        let slot = self
            .domains
            .slot(frame)
            .ok_or(StoreError::Frame(FrameError::UnknownFrame))?;
        let (index, edge_exp) = (slot.index.clone(), slot.edge_exp);
        let ids = self.subtree_frames(frame)?;
        let in_subtree: std::collections::BTreeSet<FrameId> = ids.iter().copied().collect();

        let mut frames = Vec::with_capacity(ids.len());
        for id in &ids {
            let f = self
                .frames
                .graph()
                .frame(*id)
                .ok_or(StoreError::Frame(FrameError::UnknownFrame))?;
            frames.push(ArchivedFrame {
                id: *id,
                // If the parent is not in the subtree (the domain frame itself, or an orphan hanging on another tree), record `None`.
                parent: f.parent().filter(|p| in_subtree.contains(p)),
                level: f.level(),
                name: f.name().map(str::to_owned),
                origin: f.origin(),
                rotation: f.rotation(),
                omega: f.angular_velocity(),
                sector: f.sector(),
                // Archive-only: an exact anchor the caller attached, if any. The f64 origin above
                // stays authoritative for every computation.
                anchor: self.frames.graph().archive_anchor(*id).cloned(),
            });
        }

        let mut bodies = Vec::new();
        for h in self.frames.framed_handles().to_vec() {
            let Some(st) = self.frames.state(h) else {
                continue;
            };
            if !in_subtree.contains(&st.frame()) {
                continue;
            }
            let Some(b) = self.bodies.get(h) else {
                continue;
            };
            // **When an already-unloaded domain is archived again, the live body type is `Fixed`** (the previous unload froze it),
            // and that is a freeze, not the definition. Writing it straight into the archive would, from the second "unload -> archive" on,
            // store the whole domain's bodies as at rest, and after restoring they would never move again, with no error.
            //
            // The definition's ground truth is in `DomainCache` (it stores exactly the body type from **before** the unload) -
            // `build_world_archive` already does this, this path did not.
            //
            // The cached angular velocity matters for the same reason, and it is
            // the more insidious one: `set_body_type(Fixed)` clears `vels` as a
            // whole (linear *and* angular). Reading `angvel()` off the live body
            // would make the second "unload -> archive" write zero spin for the
            // entire domain, and after a restore nothing rotates any more. The
            // orbit shape hides it until torque coupling makes it impossible to
            // attribute.
            // Nested unloaded domains can appear in more than one cache: unloading the parent
            // snapshots the child's already-frozen body as `Fixed`, while the child's own cache
            // retains the actual pre-unload type and velocities. Prefer the deepest registered
            // cache containing this body so archiving either subtree does not mistake the outer
            // freeze snapshot for the body's definition.
            let cached = self
                .domains
                .entries()
                .filter_map(|slot| {
                    let depth = self.frames.graph().depth(slot.frame).ok()?;
                    let cache = slot.cache.as_ref()?;
                    let state = cache
                        .bodies
                        .iter()
                        .find(|(cached, ..)| *cached == h)
                        .map(|(_, _, _, angvel, ty)| (*angvel, *ty))?;
                    Some((depth, state))
                })
                .max_by_key(|(depth, _)| *depth)
                .map(|(_, state)| state);
            bodies.push(ArchivedBody {
                handle: h,
                frame: st.frame(),
                position: st.position(),
                velocity: st.velocity,
                angular_velocity: cached.map_or_else(|| b.angvel(), |(av, _)| av),
                body_type: cached.map_or_else(|| b.body_type(), |(_, ty)| ty),
                // Archive-only declaration (v7): straight from the class table, so saving and
                // restoring cannot invent a role the host never gave.
                class: self.frames.class(h),
            });
        }

        let name = self
            .frames
            .graph()
            .frame(frame)
            .and_then(|f| f.name().map(str::to_owned));
        Ok(DomainArchive {
            frame,
            timestamp: self.timestamp_micros,
            index,
            edge_exp,
            name,
            frames,
            bodies,
            // The encoder always writes the angular-velocity section, so this
            // archive itself never lost anything.
            angular_velocity_lost: false,
            // Not a decode: the anchors in `frames` are the ones this world holds, and the f64
            // origins were derived from them (not the other way round), so nothing is rounded here.
            anchor_rounding_m: 0.0,
            // Likewise: the encoder always writes the class section, so this archive cannot lose it.
            body_class_lost: false,
        })
    }

    /// **Read a domain back from its archive** and restore it: read the file, validate, write the cache, then
    /// [`Self::domain_load`] puts the state back into the simulation ( §7).
    ///
    /// Three checks, none optional:
    ///
    /// 1. the frame id in the archive must match the requested frame (so A's archive cannot be loaded into B);
    /// 2. every frame the archive references must **still be in the frame graph** - the archive stores state, not topology;
    /// 3. the checksum is [`crate::domain_store`]'s job (truncation and bit flips are reported as errors).
    ///
    pub fn domain_restore(
        &mut self,
        frame: FrameId,
        store: &crate::domain_store::DomainStore,
    ) -> Result<(), crate::domain_store::StoreError> {
        use crate::domain_store::StoreError;
        let (index, edge_exp) = {
            let slot = self
                .domains
                .slot(frame)
                .ok_or(StoreError::Frame(FrameError::UnknownFrame))?;
            (slot.index.clone(), slot.edge_exp)
        };
        let archive = store.load(&index, edge_exp)?;
        if archive.frame != frame {
            return Err(StoreError::Frame(FrameError::UnknownFrame));
        }
        self.apply_domain_archive(archive)
    }

    /// **Read an archive back from an absolute path and restore it**, and **report the time gap**.
    ///
    /// It does no catch-up: it only puts the state back at the archive instant and tells the caller "how far behind is this domain". A catch-up is
    /// the explicit next step ([`Self::domain_restore_and_catch_up_from`]), because it is
    /// **expensive** (it runs physics) and should not be hidden inside one "load the archive".
    ///
    pub fn domain_restore_from(
        &mut self,
        frame: FrameId,
        path: &std::path::Path,
    ) -> Result<crate::domain_store::DomainRestoreReport, crate::domain_store::StoreError> {
        use crate::domain_store::StoreError;
        crate::domain_store::DomainStore::ensure_absolute(path).map_err(StoreError::Io)?;
        let store = crate::domain_store::DomainStore::new(path.parent().unwrap_or(path));
        let archive = store.load_archive_from(path)?;
        if archive.frame != frame {
            return Err(StoreError::Frame(FrameError::UnknownFrame));
        }
        self.restore_and_report(archive, None)
    }

    /// **Load the archive + catch up to the world's now**.
    ///
    /// The domain was unloaded for Δt seconds, and on reload its bodies are still frozen at the unload instant. This entrance catches Δt up so that
    /// the systems in the domain return to "the same instant as the rest of the world".
    ///
    /// The catch-up is **running physics under control**: only the bodies in this domain take part in the integration, the rest are temporarily frozen to
    /// `Fixed`, and then Δt is advanced in steps of the world's `dt`. The catch-up consumes the **backlog** and does not advance the world
    /// clock (the clock is written back to its load-time value afterwards) - "catching up on history" and "running now" are two different things.
    ///
    pub fn domain_restore_and_catch_up_from(
        &mut self,
        frame: FrameId,
        path: &std::path::Path,
    ) -> Result<crate::domain_store::DomainRestoreReport, crate::domain_store::StoreError> {
        use crate::domain_store::StoreError;
        crate::domain_store::DomainStore::ensure_absolute(path).map_err(StoreError::Io)?;
        let store = crate::domain_store::DomainStore::new(path.parent().unwrap_or(path));
        let archive = store.load_archive_from(path)?;
        if archive.frame != frame {
            return Err(StoreError::Frame(FrameError::UnknownFrame));
        }
        self.restore_and_report(archive, Some(()))
    }

    /// Load the archive and (optionally) catch up. The catch-up runs when `catch_up` is `Some(())`.
    fn restore_and_report(
        &mut self,
        archive: crate::domain_store::DomainArchive,
        catch_up: Option<()>,
    ) -> Result<crate::domain_store::DomainRestoreReport, crate::domain_store::StoreError> {
        let archive_micros = archive.timestamp;
        let frame = archive.frame;
        // Must be read **before** `apply_domain_archive` consumes the archive: it
        // is what tells the host whether the restored spin came from the archive
        // or was flattened to the zero compatibility default.
        let angular_velocity_lost = archive.angular_velocity_lost;
        self.apply_domain_archive(archive)?;
        let world_micros = self.timestamp_micros;
        // Compute the gap with **integers**: both instants are i64, so subtracting them rounds nothing, and no precision is lost
        // to "subtracting large instants".
        let gap_micros = world_micros.saturating_sub(archive_micros);
        let mut outcome = crate::domain_store::CatchUpOutcome::none();
        // `caught_up` describes whether the domain is *current* after this call. With
        // no backlog there is nothing to do, so it starts true; a requested catch-up
        // can only lower it (see `domain_catch_up`, which refuses to report success
        // when every step was rejected).
        let mut caught_up = gap_micros <= 0;
        if catch_up.is_some() && gap_micros > 0 {
            outcome = self.domain_catch_up(frame, gap_micros)?;
            caught_up = outcome.caught_up;
        }
        Ok(crate::domain_store::DomainRestoreReport {
            archive_micros,
            world_micros,
            gap_micros,
            caught_up,
            catch_up_steps: outcome.steps,
            truncated: outcome.truncated,
            sub_dt: outcome.sub_dt,
            angular_velocity_lost,
        })
    }

    /// Advance a **loaded** domain forward by `gap_micros` (microseconds) from its current state, touching only its own bodies.
    ///
    /// Implementation: temporarily freeze the bodies outside the domain to `Fixed`, `step` in world-`dt` increments, restore the body types,
    /// and finally **write the world clock back** (the catch-up consumes the backlog and does not advance the timeline).
    ///
    /// Step cap [`MAX_CATCH_UP_STEPS`]: a very long gap degenerates into large steps with lower accuracy - this path
    /// is at "offline catch-up" magnitude, while genuine month- or year-spanning propagation should use an analytic model, not grind through every dt.
    ///
    pub fn domain_catch_up(
        &mut self,
        frame: FrameId,
        gap_micros: i64,
    ) -> Result<crate::domain_store::CatchUpOutcome, crate::domain_store::StoreError> {
        use crate::domain_store::StoreError;
        if gap_micros <= 0 {
            return Ok(crate::domain_store::CatchUpOutcome::none());
        }
        // The gap is converted to seconds **only here**: i64 -> f64 is exact (everything up to 2^53 µs is representable),
        // and the division happens once, so nothing accumulates.
        let gap = seconds_from_micros(gap_micros);
        let ids = self.subtree_frames(frame)?;
        let in_subtree: std::collections::BTreeSet<FrameId> = ids.into_iter().collect();
        // The bodies inside the domain that have to advance.
        let mut movers: std::collections::HashSet<RigidBodyHandle> =
            std::collections::HashSet::new();
        for h in self.frames.framed_handles().to_vec() {
            if let Some(st) = self.frames.state(h)
                && in_subtree.contains(&st.frame())
            {
                movers.insert(h);
            }
        }
        if movers.is_empty() {
            return Ok(crate::domain_store::CatchUpOutcome::none());
        }

        // Freeze everything else: otherwise "catch one domain up" would push the other domains along as a side effect.
        //
        // **The velocity has to be stored as well**: in `set_body_type(Fixed)` rapier directly does
        // `self.vels = RigidBodyVelocity::zero()`. Restoring only the body type would leave the ships / satellites outside the domain
        // (root-frame dynamic bodies) **permanently stalled after every catch-up** - they carry no frame,
        // no later path rebuilds the velocity - and gravity would re-accelerate them from 0 with a completely wrong orbit shape,
        // while `caught_up` still reports `true`.
        let all: Vec<RigidBodyHandle> = self.bodies.iter().map(|(h, _)| h).collect();
        let mut frozen: Vec<(RigidBodyHandle, RigidBodyType, Vector, Vector)> = Vec::new();
        for h in all {
            if movers.contains(&h) {
                continue;
            }
            let Some(b) = self.bodies.get(h) else {
                continue;
            };
            let ty = b.body_type();
            // As in `domain_unload`: kinematic-position-based bodies must be frozen too. A catch-up should advance only the domain's bodies - letting
            // a KPB body be dragged along by `next_kinematic_position` during the catch-up amounts to advancing "another domain's
            // time" as well.
            if matches!(
                ty,
                RigidBodyType::Dynamic
                    | RigidBodyType::KinematicVelocityBased
                    | RigidBodyType::KinematicPositionBased
            ) {
                frozen.push((h, ty, b.linvel(), b.angvel()));
            }
        }
        for (h, ..) in &frozen {
            if let Some(b) = self.bodies.get_mut(*h) {
                b.set_body_type(RigidBodyType::Fixed, true);
            }
        }

        // Stepped advance. The step count is the smaller of "finish at the world dt" and the cap.
        let base_dt = self.integration_parameters.dt;
        let base_dt = if base_dt.is_finite() && base_dt > 0.0 {
            base_dt
        } else {
            gap
        };
        let wanted = (gap / base_dt).ceil();
        // The truncation **has to be reported**: caught_up == true only says "steps were run", not "it caught up".
        // 33 days behind needs 2.8 million steps at a 1 s step, and clamped to 4096 steps sub_dt becomes several hundred seconds -
        // that is one coarse calculation with a large step. The host uses this to decide whether to keep catching up or accept the approximation.
        let truncated = wanted.is_finite() && wanted > MAX_CATCH_UP_STEPS as f64;
        let steps = if wanted.is_finite() && wanted >= 1.0 {
            (wanted as u64).min(MAX_CATCH_UP_STEPS as u64) as u32
        } else {
            1
        };
        let sub_dt = gap / steps as f64;
        let clock = self.timestamp_micros;
        // `step` rejects any `dt > MAX_STEP_DT` with `Skipped(TooLarge)`. When the
        // backlog is large enough that `sub_dt` lands above that ceiling, every one
        // of those calls is a no-op — so the loop must inspect the result instead of
        // trusting the step count. Reporting `caught_up = true` after zero effective
        // steps is worse than not trying: the host stops compensating.
        let mut caught_up = true;
        for _ in 0..steps {
            if let StepResult::Skipped(_) = self.step(sub_dt) {
                caught_up = false;
                break;
            }
        }
        // The catch-up consumes the backlog: the clock returns to the load-time instant (the domain now sits exactly there).
        // The **integer tick from load time** is assigned back directly instead of "subtracting the seconds walked", which would reintroduce
        // floating-point error and skew the catch-up's books.
        self.timestamp_micros = clock;

        // Unfreeze: restore the body type + the **velocity** together (see the comment above: `set_body_type(Fixed)`
        // zeroes the velocity, and not restoring it amounts to stopping these bodies forever).
        for (h, ty, linvel, angvel) in frozen {
            if let Some(b) = self.bodies.get_mut(h) {
                b.set_body_type(ty, true);
                b.set_linvel(linvel, true);
                b.set_angvel(angvel, true);
            }
        }
        let _ = StoreError::Frame; // keep an explicit reference to `StoreError` in scope
        Ok(crate::domain_store::CatchUpOutcome {
            steps,
            truncated,
            sub_dt,
            caught_up,
        })
    }

    /// Capture the whole world as a **self-contained** snapshot (config + frame graph + body definitions + gravity sources).
    ///
    /// The difference from [`Self::build_domain_archive`]: that one covers a single domain and **stores no body definitions**,
    /// so it can only be read back in the same process. This one also stores the body definitions (mass, principal inertia, body type, damping, `gravity_scale`),
    /// so that "save -> process exits -> a new process reads it back -> keep running" holds.
    ///
    /// Colliders are not stored (`mps-cosmos` never creates one), nor the radius (only the derived inertia is kept on a rigid body,
    /// so the radius cannot be read back; storing it would mean inverting `I = 2/5·m·r²`, which is numerically unstable for small `r`).
    ///
    /// Since v9 of the format the snapshot also carries the **configuration** of the flight
    /// controllers ([`Self::flight_controller_create`]) and the radio sub-world
    /// ([`Self::enable_radio`] plus its transceiver / reflector tables). What is *not* carried is
    /// their runtime state - a controller's pilot controls and step counter, the signals in flight
    /// and the wavefront clock - so a restored controller starts from the same configuration with
    /// zeroed controls. See [`crate::world_store::WorldArchive`]'s "Deliberately not stored" list.
    ///
    /// # Why this returns a `Result`
    ///
    /// Some sources cannot be expressed by the archive format: a
    /// host-constructed `CelestialBody` is in neither the solar-system table nor
    /// the stellar/exoplanet tables, so it has no stable identity to write. The
    /// old behaviour was to encode it as an illegal kind byte `0xFF`, which the
    /// decoder then always rejects — the save returned success and the file was
    /// **unreadable forever**. This function now refuses such a world up front, so
    /// the caller can report a real failure instead of producing a dead file.
    pub fn build_world_archive(
        &self,
    ) -> Result<crate::world_store::WorldArchive, crate::world_store::WorldStoreError> {
        use crate::world_store::{
            ArchivedBody, ArchivedCelestial, ArchivedFrame, ArchivedNBody, WorldArchive,
            WorldStoreError,
        };
        let graph = self.frames.graph();

        let mut ids: Vec<FrameId> = (0..graph.len() as u32)
            .map(FrameId::from_index)
            .filter(|id| graph.frame(*id).is_some())
            .collect();
        ids.sort_by_key(|id| id.index());
        let mut frames = Vec::with_capacity(ids.len());
        for id in ids {
            let Some(f) = graph.frame(id) else { continue };
            frames.push(ArchivedFrame {
                id,
                parent: f.parent(),
                level: f.level(),
                name: f.name().map(str::to_owned),
                origin: f.origin(),
                rotation: f.rotation(),
                omega: f.angular_velocity(),
                sector: f.sector(),
                domain: f.domain_entry().map(|e| (*e.encoded(), e.edge_exp())),
                // Archive-only exact anchor (v7 of the world format), same source as the domain
                // builder: the graph's anchor table, never the f64 origin, which is already stored
                // as `origin` above.
                anchor: graph.archive_anchor(id).cloned(),
            });
        }

        let mut bodies = Vec::with_capacity(self.bodies.len());
        for (handle, b) in self.bodies.iter() {
            let mprops = b.mass_properties();
            let local = &mprops.local_mprops;
            // **Check the cache first for unloaded domains**: `domain_unload` froze the domain's dynamic bodies to
            // `Fixed`. Reading the live body's `body_type` directly would store the "freeze" as the definition in the snapshot, and after a cold start
            // those bodies would be permanently at rest - with no error at all. The cache holds the body type and authoritative state from **before**
            // the unload, and that is the real definition (see the `DomainCache` docs).
            // The same body may appear in both an **ancestor domain's** and a **child domain's** cache (nested domains are reachable:
            // `set_domain` does not check levels - build a child frame with `add_child_spinning` and set a domain on it).
            // `find_map` taking the first match means **registration order** decides the winner, while the ancestor's copy of the
            // `body_type` may be a `Fixed` read after the child domain froze it -> that body stays at rest for ever.
            //
            // So the **most specific** domain is taken (the cache whose frame path to that body is the deepest); ties keep
            // registration order, so the behaviour is deterministic.
            let cached = {
                let graph = self.frames.graph();
                let mut best: Option<(u32, (Position, Vector, RigidBodyType))> = None;
                for f in self.domains.frames() {
                    if !self.domains.is_unloaded(f) {
                        continue;
                    }
                    let Some(cache) = self.domains.slot(f).and_then(|s| s.cache.as_ref()) else {
                        continue;
                    };
                    let Some((_, pos, vel, _angvel, ty)) =
                        cache.bodies.iter().find(|(h, ..)| *h == handle)
                    else {
                        continue;
                    };
                    let depth = graph.depth(f).unwrap_or(0);
                    if best.is_none_or(|(d, _)| depth > d) {
                        best = Some((depth, (*pos, *vel, *ty)));
                    }
                }
                best.map(|(_, v)| v)
            };
            let (frame, position, velocity) = match self.frames.state(handle) {
                Some(st) => (Some(st.frame()), st.position(), st.velocity),
                None => (None, Position::from_vector(b.translation()), b.linvel()),
            };
            let (position, velocity) = match cached {
                Some((pos, vel, _)) => (pos, vel),
                None => (position, velocity),
            };
            bodies.push(ArchivedBody {
                handle,
                body_type: cached.map_or_else(|| b.body_type(), |(.., ty)| ty),
                mass: local.mass(),
                principal_inertia: local.principal_inertia(),
                gravity_scale: b.gravity_scale(),
                linear_damping: b.linear_damping(),
                angular_damping: b.angular_damping(),
                local_com: local.local_com,
                frame,
                position,
                velocity,
                angular_velocity: b.angvel(),
                // The orientation is **state**, not definition: it changes with the integration, but it must be stored - otherwise
                // every restored body is "upright", and the inertia is anisotropic, so the J2 torque, the radiation-pressure
                // area and pointing all start from a wrong orientation, the trajectory slowly diverges and nothing reports an error.
                rotation: *b.rotation(),
                // Archive-only declaration (v7 of the world format): the host's statement about what
                // this body is. Never derived from the frame, because a body may hang from any frame.
                class: self.frames.class(handle),
            });
        }
        bodies.sort_by_key(|b| b.handle.into_raw_parts());

        let n_body = self
            .n_body_sources
            .iter()
            .map(|n| ArchivedNBody {
                handle: n.handle,
                gm: n.gm,
                points: n.points.iter().map(|p| (p.local_offset, p.gm)).collect(),
                bounding_radius: n.bounding_radius,
                near_field_factor: n.near_field_factor,
            })
            .collect();

        let mut celestials = Vec::with_capacity(self.celestials.len());
        for c in &self.celestials {
            // Identity resolution: solar-system bodies use `body_id`; stellar and
            // exoplanet bodies use kind + name. A body that neither static table
            // contains cannot be archived at all — refuse instead of writing a
            // record that decodes to a permanent error.
            let (body_id, body_kind, body_name) =
                match crate::world_store::celestial_identity(c.body) {
                    Some(crate::world_store::CelestialIdentity::Solar(id)) => (id, None, None),
                    Some(crate::world_store::CelestialIdentity::Named(kind, name)) => (
                        crate::world_store::CELESTIAL_ID_UNKNOWN,
                        Some(kind),
                        Some(name),
                    ),
                    None => return Err(WorldStoreError::UnnamedCelestial),
                };
            celestials.push(ArchivedCelestial {
                body_id,
                body_kind,
                body_name,
                position: c.position,
                frame: c.frame,
                max_sh_degree: c.max_sh_degree,
                enabled: c.enabled,
                j_zonal: c.j_zonal_zonals,
                j_zonal_n: c.j_zonal_n,
            });
        }

        // Central body identity (v6): the same `CelestialIdentity` as the source
        // table, so a nearby star or an exoplanet can be the central body. A bare
        // solar-system id could not express one.
        let central_body = match self.central_body {
            None => None,
            Some(body) => match crate::world_store::celestial_identity(body) {
                Some(identity) => Some(identity),
                None => return Err(WorldStoreError::UnnamedCelestial),
            },
        };

        Ok(WorldArchive {
            timestamp: self.timestamp_micros,
            dt: self.integration_parameters.dt,
            gravity: self.gravity,
            solver_iterations: self.integration_parameters.num_solver_iterations as u32,
            ccd_substeps: self.integration_parameters.max_ccd_substeps as u32,
            n_body_softening_sq: self.n_body_softening_sq,
            integrator: crate::world_store::integrator_code(self.orbit_integration),
            verlet_substeps: self.verlet_substeps,
            frames,
            bodies,
            n_body,
            celestials,
            // The registry itself is world state: losing it makes unloaded domains "disappear" after a cold start,
            // while they are stored in the snapshot with a frozen body type (the handling of `cached` above already repairs that,
            // but "which domains are unloaded" can only come from here).
            domains: self
                .domains
                .frames()
                .map(|frame| crate::world_store::ArchivedDomainSlot {
                    frame,
                    loaded: self.domains.is_loaded(frame).unwrap_or(true),
                })
                .collect(),
            // The arena is an output channel mapped by the host, not world state: only the capacity is recorded, and on restore an empty
            // one of the same shape is rebuilt. Copying the old contents over would show the host stale readings from the previous process.
            arena: self
                .shared_arena
                .as_ref()
                .map(|a| (a.max_bodies(), a.max_commands())),
            // Physical environment configuration (v4): each of these changes the force laws, and missing one skews things from the first step.
            sun_position: self.sun_position,
            central_body,
            adaptive_substeps: self.adaptive_substeps,
            adaptive_tolerance: self.adaptive_tolerance,
            relativistic_correction: crate::world_store::relativistic_code(
                self.relativistic_correction,
            ),
            // Not a decode: the anchors and classes above are the ones this world holds, so nothing
            // was rounded or lost while writing them out.
            anchor_rounding_m: 0.0,
            body_class_lost: false,
            // Environment configuration (v8): the per-body perturbation table plus the two
            // world-wide slots. Every one of them is an **input** of the acceleration, so a save
            // that dropped them produced a world that flew without drag, radiation pressure, solar
            // wind, friction, eclipse shading or tides - silently, from the first step.
            perturbations: self
                .bodies
                .iter()
                .filter_map(|(handle, _)| {
                    self.perturbation_config(handle)
                        .map(|config| crate::world_store::ArchivedPerturbation { handle, config })
                })
                .collect(),
            space_weather: self.space_weather,
            atmosphere_model: self.atmosphere_model,
            // Not a decode: this world holds exactly what is written above.
            environment_config_lost: false,
            // Flight controllers (v9): the **configuration** of every controller attached to a
            // live body. The runtime half (pilot controls, step counter) is deliberately not
            // written - those are per-process inputs, not scene configuration - so a restored
            // controller is re-created from a bit-for-bit identical `FlightConfig` and starts
            // with zeroed controls, exactly like one a host creates after `cosmos_world_create`.
            flight_controllers: self
                .bodies
                .iter()
                .filter_map(|(handle, _)| {
                    let controller = self
                        .flight_controllers
                        .get(Self::body_slot(handle))?
                        .as_ref()?;
                    Some(crate::world_store::ArchivedFlightController {
                        handle,
                        config: controller.config(),
                    })
                })
                .collect(),
            // Radio sub-world (v9): `Option::is_some` is the enabled flag, the node table is the
            // mirror `radio_register_node` / `radio_set_nodes` / `radio_unregister_node` keep (the
            // sub-world's own table is private), and the reflector table is the sub-world's public
            // one. Signals in flight and the wavefront clock are runtime state and are not written.
            radio: self
                .radio
                .as_ref()
                .map(|radio| crate::world_store::ArchivedRadio {
                    wave_speed: radio.wave_speed(),
                    nodes: self
                        .radio_nodes
                        .iter()
                        .map(crate::world_store::ArchivedRadioNode::from_node)
                        .collect(),
                    reflectors: radio
                        .reflectors()
                        .iter()
                        .map(|r| crate::world_store::ArchivedReflector {
                            handle: r.handle,
                            radius: r.radius,
                        })
                        .collect(),
                }),
            // Not a decode.
            flight_controllers_lost: false,
            radio_config_lost: false,
        })
    }

    /// **Cold start** from a snapshot: reset this world into the shape recorded in the snapshot.
    ///
    /// The difference from [`Self::apply_domain_archive`]: this one **first clears** the existing frame graph / bodies / gravity sources.
    /// "Loading an archive" means "become that world", not "merge that world in" - the latter, when handles
    /// collide, only produces a hybrid nobody can explain.
    ///
    /// What is not restored is listed in `WorldArchive`'s docs; bodies are rebuilt from `mass + principal_inertia`,
    /// so the mass properties are bit-identical and no radius is needed.
    pub fn restore_world(
        &mut self,
        archive: &crate::world_store::WorldArchive,
    ) -> Result<(), crate::world_store::WorldStoreError> {
        // **Atomicity**: do the whole rebuild on a clone and only swap it back into `self` on success.
        //
        // Rebuilding in place is the problem: any `?` halfway leaves the world half-built, while the FFI returns only
        // an error code. The caller believes the contract "rejected = untouched" while it actually holds another world that looks
        // legitimate but is half the old one - far harder to debug than a plain failure.
        //
        // The cost is one deep copy (`CosmosWorld` already implements `Clone` for snapshots / rollback).
        let mut staged = self.clone();
        staged.restore_world_in_place(archive)?;
        *self = staged;
        Ok(())
    }

    /// The **actual implementation** of loading an archive (in place). Only [`Self::restore_world`] should call it - that one provides
    /// the transaction semantics.
    fn restore_world_in_place(
        &mut self,
        archive: &crate::world_store::WorldArchive,
    ) -> Result<(), crate::world_store::WorldStoreError> {
        use crate::world_store::WorldStoreError;

        // --- config ---
        let Some(integrator) = crate::world_store::integrator_from_code(archive.integrator) else {
            return Err(WorldStoreError::UnknownIntegrator(archive.integrator));
        };
        self.orbit_integration = integrator;
        self.verlet_substeps = archive.verlet_substeps;
        self.n_body_softening_sq = archive.n_body_softening_sq;
        self.integration_parameters.dt = archive.dt;
        self.gravity = archive.gravity;
        self.integration_parameters.num_solver_iterations = archive.solver_iterations as usize;
        // `ccd_substeps` went into the archive, passed validation and got decoded - and then it was dropped. Without restoring it,
        // the CCD substep count returns to the "current world" value after a cold start (usually the default), and the penetration test in a
        // high-speed re-entry or a close encounter silently loosens.
        self.integration_parameters.max_ccd_substeps = archive.ccd_substeps as usize;
        // Physical environment (v4): Sun direction, central body, adaptive substeps, relativistic order - each of them
        // changes the force laws, and not restoring it means running the new world with the old "current world" values.
        self.sun_position = archive.sun_position;
        let Some(rel) = crate::world_store::relativistic_from_code(archive.relativistic_correction)
        else {
            return Err(WorldStoreError::UnknownRelativistic(
                archive.relativistic_correction,
            ));
        };
        self.relativistic_correction = rel;
        self.adaptive_substeps = archive.adaptive_substeps;
        self.adaptive_tolerance = archive.adaptive_tolerance;
        self.central_body = match &archive.central_body {
            Some(identity) => {
                // Resolve through the identity, not a bare id: a nearby star or an
                // exoplanet is a legal central body since v6, and an unresolvable
                // name must fail loudly instead of silently falling back to the Sun.
                let Some(body) = crate::world_store::celestial_by_identity(identity) else {
                    return Err(match identity {
                        crate::world_store::CelestialIdentity::Solar(id) => {
                            WorldStoreError::UnknownCelestial(*id)
                        }
                        crate::world_store::CelestialIdentity::Named(_, name) => {
                            WorldStoreError::UnknownCelestialName(name.clone())
                        }
                    });
                };
                Some(body)
            }
            None => None,
        };
        self.timestamp_micros = archive.timestamp;

        // --- clearing ---
        self.frames = crate::frame_scope::FrameScope::new();
        self.bodies = rapier3d::prelude::RigidBodySet::new();
        self.n_body_sources.clear();
        self.celestials.clear();
        // The domain registry has to be cleared too: `DomainRegistry::register` returns `false` outright for an existing frame
        // and **keeps the old cache**, so calling `domain_unload` afterwards on a domain with `loaded == false`
        // hits the `Some(false) => return Ok(())` early return - it neither freezes nor
        // refreshes. The result is "the registry says the domain is unloaded, but its bodies are dynamic and still integrating",
        // and the old cache holds **the previous world's** handles, so bodies with the same index in the new world inherit stale state.
        self.domains = crate::domain_registry::DomainRegistry::new();
        // The perturbation configuration stored by arena index does not belong to the new world either: without clearing it, body 3 inherits
        // the drag / radiation-pressure / tide configuration of body 3 from the previous world, while it is not the same satellite at all.
        self.perturbations.clear();
        // Flight controllers are bound to the previous world's handles for the
        // same reason (and the identical slot-reuse hazard): the restored body
        // set has the same indices but different bodies. Since v9 the archive
        // carries their **configuration**, so the controllers are re-created from
        // that section below (after the bodies exist); a v1..v8 archive has none,
        // and the host re-creates them exactly as it does after `cosmos_world_create`.
        self.flight_controllers.clear();
        // The radio sub-world is per-world state, not configuration: its node table, its active signals and its
        // reflector handles all belong to the **previous** world. Left in place, a reused slot inherits "my ship is
        // at this antenna id" from a world that no longer exists, and the very next `radio_step` validates those old
        // handles against the new body set (see `radio_step` above) - the reflectors silently drop out while the
        // nodes and signals keep propagating. Reset it to the state a freshly created world has (`None`, the same
        // value `CosmosWorld::new` and `clone_shallow` set); since v9 the archive's radio section re-enables it and
        // re-submits the archived node / reflector tables below, and a v1..v8 archive leaves it disabled exactly as
        // before. The archive mirror of the node table is cleared with it, so it can never describe a sub-world that
        // is no longer there.
        self.radio = None;
        self.radio_nodes.clear();
        // The Kahan accumulators are per-body numeric state, not configuration either. They are initialised lazily
        // on a body's first appearance (`explicit_substep` only fills a slot when it is `None`), so without clearing
        // them here a reused index starts from the previous world's compensated sum for a *different* body - a
        // silent, tiny, permanent drift with no error anywhere.
        self.kahan_state.clear();
        // Space weather belongs to the **previous** world's Sun as well. It is part of the archive
        // since v8, so this clear is what makes a reused slot correct when the archive has none (a
        // v7 file, or a world that never set it): without it, the slot kept the old scene's F10.7
        // and flew the new scene's drag through it - a silently wrong density and decay rate with
        // no error anywhere (the same class of bug the radio sub-world above had). The archived
        // value, when there is one, is written back after the bodies are rebuilt.
        self.space_weather = None;
        // The planet override belongs to the previous scene's central body in exactly the same way:
        // a reused slot that kept it would fly the new scene's drag through the old scene's
        // atmosphere - the wrong planet, silently. Also archived since v8, and also written back
        // after the bodies exist.
        self.atmosphere_model = None;

        // --- frame graph: ascending id (parent before child) ---
        for af in &archive.frames {
            let level = af.level;
            let id = match (af.parent, level) {
                (None, Some(lv)) => self.frames.graph_mut().add_root_leveled(lv),
                (None, None) => self.frames.graph_mut().add_root(),
                (Some(parent), Some(lv)) => self
                    .frames
                    .graph_mut()
                    .add_child_leveled(parent, af.origin, None, af.omega, lv)
                    .map_err(WorldStoreError::Frame)?,
                (Some(parent), None) => self
                    .frames
                    .graph_mut()
                    .add_child_spinning(parent, af.origin, None, af.omega)
                    .map_err(WorldStoreError::Frame)?,
            };
            if id != af.id {
                return Err(WorldStoreError::FrameIdMismatch {
                    expected: af.id.index(),
                    got: id.index(),
                });
            }
            let g = self.frames.graph_mut();
            g.set_origin(af.id, af.origin);
            g.set_rotation(af.id, af.rotation);
            g.set_angular_velocity(af.id, af.omega);
            // These two setters **reject** illegal values (`edge_exp > 1023`, an unrepresentable index) and return
            // false. Dropping the return value silently drops the identity: the world still builds and the dynamics still work, but
            // `Frame::sector()` / `Frame::domain()` become `None` and the host's per-block / per-domain load and unload
            // stop working - with no numeric error anywhere. So a rejection has to be treated as a failure here.
            //
            // (This is exactly the bug the first version of this module had: with a snapshot tampered to `edge_exp = 5000`,
            // `restore_world` returned `Ok` while the sector membership had vanished.)
            if let Some((idx, edge_exp)) = af.sector
                && !g.set_sector(af.id, idx, edge_exp)
            {
                return Err(WorldStoreError::Frame(
                    crate::frames::FrameError::SectorIndexOutOfRange,
                ));
            }
            if let Some((bytes, edge_exp)) = &af.domain {
                let index = crate::domain::DomainIndex::from_bytes(bytes);
                if !g.set_domain(af.id, index, *edge_exp) {
                    return Err(WorldStoreError::Frame(
                        crate::frames::FrameError::DomainIndexOutOfRange,
                    ));
                }
            }
            g.set_name(af.id, af.name.as_deref());
            // Archive-only exact anchor (v7 of the world format). Re-attached so a load -> save
            // round trip reproduces the same file instead of dropping the catalogue value, and so
            // the reported rounding on the next decode measures the same thing.
            if let Some(anchor) = &af.anchor {
                g.set_archive_anchor(af.id, anchor.clone())
                    .map_err(WorldStoreError::Frame)?;
            }
        }

        // --- bodies: rebuilt from mass + principal_inertia ---
        for ab in &archive.bodies {
            let mut builder = match ab.body_type {
                RigidBodyType::Dynamic => rapier3d::prelude::RigidBodyBuilder::dynamic(),
                RigidBodyType::Fixed => rapier3d::prelude::RigidBodyBuilder::fixed(),
                RigidBodyType::KinematicVelocityBased => {
                    rapier3d::prelude::RigidBodyBuilder::kinematic_velocity_based()
                }
                RigidBodyType::KinematicPositionBased => {
                    rapier3d::prelude::RigidBodyBuilder::kinematic_position_based()
                }
                // `SoftFrame` is not a body type a cosmos world produces; rejected rather than approximated.
                RigidBodyType::SoftFrame => {
                    return Err(WorldStoreError::UnsupportedBodyType);
                }
            };
            builder = builder
                .translation(Vector::ZERO)
                .additional_mass_properties(rapier3d::prelude::MassProperties::new(
                    ab.local_com,
                    ab.mass,
                    ab.principal_inertia,
                ))
                .gravity_scale(ab.gravity_scale)
                .linear_damping(ab.linear_damping)
                .angular_damping(ab.angular_damping)
                .linvel(ab.velocity)
                .angvel(ab.angular_velocity)
                // The orientation has to be rebuilt too: the builder defaults to the identity quaternion, and "upright" is not the
                // orientation from the archive. A body with anisotropic inertia and spin starting from a wrong orientation silently skews.
                //
                // **Use `pose`, not `rotation`**: `RigidBodyBuilder::rotation` takes an
                // axis-angle vector (`AngVector`), not a quaternion - feeding a quaternion in raises no error, it only
                // yields a completely different heading. Only `pose` accepts a `Pose` (with a quaternion).
                .pose(rapier3d::prelude::Pose::from_parts(
                    Vector::ZERO,
                    ab.rotation,
                ));
            let handle = self.insert_body(builder);
            if handle != ab.handle {
                return Err(WorldStoreError::HandleMismatch {
                    expected: ab.handle.into_raw_parts(),
                    got: handle.into_raw_parts(),
                });
            }
            match ab.frame {
                Some(frame) => {
                    // Archives are a trust boundary too: a framed body is valid
                    // only under the same modes accepted by replay_attach. The
                    // outer restore_world clone makes this rejection atomic.
                    self.check_frame_integration_mode()
                        .map_err(WorldStoreError::Frame)?;
                    self.frames
                        .assign_local(ab.handle, frame, ab.position, ab.velocity)
                        .map_err(WorldStoreError::Frame)?;
                }
                None => {
                    self.frames.detach(ab.handle);
                    if let Some(b) = self.bodies.get_mut(ab.handle) {
                        b.set_translation(ab.position.to_vector(), true);
                    }
                }
            }
            // The declared class is part of what the snapshot recorded (v7): restore it, so a later
            // save reproduces the same file and the host need not re-declare it after a cold start.
            if let Some(class) = ab.class {
                self.frames.set_class(ab.handle, class);
            }
        }

        // --- environment configuration (v8) ---
        //
        // After the bodies exist, because `set_perturbation` refuses an unknown handle: a record
        // that arrived before its body would be dropped without a word. `decode_world` already
        // refused a record for a body the archive does not contain, so nothing can be lost here.
        for p in &archive.perturbations {
            self.set_perturbation(p.handle, p.config);
        }
        // The two world-wide slots were reset to the freshly-created default in the clearing block
        // above; this is the archive's own value (which may be that same `None`).
        self.restore_space_weather(archive.space_weather);
        self.set_atmosphere_model(archive.atmosphere_model);

        // --- flight controllers (v9) ---
        //
        // After the bodies exist, because `flight_controller_create` refuses an unknown handle, and
        // through the **same validating entry** the host uses, so a restored controller cannot hold
        // a configuration the flight model would refuse: `decode_world` already rejected a
        // non-finite / out-of-domain `FlightConfig` and a handle outside the body table, which makes
        // this `false` unreachable for an archive that came through the decoder.
        for fc in &archive.flight_controllers {
            if !self.flight_controller_create(fc.handle, fc.config) {
                // A hand-built `WorldArchive` is the only way to get here. It is reported as the
                // frame graph's "this record names a body this world does not have" verdict
                // (`FrameError::UnknownBody`) because `WorldStoreError` has no dedicated variant and
                // adding one would change the C error mapping in `ffi.rs`, outside this change. The
                // alternative - dropping the record silently - is exactly the failure this section
                // was added to remove.
                return Err(WorldStoreError::Frame(
                    crate::frames::FrameError::UnknownBody,
                ));
            }
        }

        // --- radio sub-world (v9) ---
        //
        // Also after the bodies, because a reflector is a rigid-body handle: `radio_add_reflector`
        // refuses a handle that does not exist, and a dropped reflector would silently change what
        // a signal can bounce off. Signals in flight are not restored (runtime state), so the
        // sub-world starts with an empty signal list and a fresh wavefront clock.
        if let Some(radio) = &archive.radio {
            self.enable_radio();
            self.radio_set_wave_speed(radio.wave_speed);
            for node in &radio.nodes {
                self.radio_register_node(node.to_node());
            }
            for reflector in &radio.reflectors {
                if !self.radio_add_reflector(reflector.handle, reflector.radius) {
                    // Same reasoning as the controller branch above: a reflector for a body this
                    // archive does not contain is an archive that cannot be reproduced.
                    return Err(WorldStoreError::Frame(
                        crate::frames::FrameError::UnknownBody,
                    ));
                }
            }
        }

        // --- gravity sources ---
        for n in &archive.n_body {
            self.n_body_sources.push(crate::gravity::NBodySource {
                handle: n.handle,
                gm: n.gm,
                points: n
                    .points
                    .iter()
                    .map(|(offset, gm)| crate::gravity::MassPoint {
                        local_offset: *offset,
                        gm: *gm,
                    })
                    .collect(),
                bounding_radius: n.bounding_radius,
                near_field_factor: n.near_field_factor,
            });
        }

        // --- celestial sources ---
        for c in &archive.celestials {
            // Identity resolution: solar-system bodies go by `body_id`, stars / exoplanets by category + name.
            //
            // A name missing from the current table is an error rather than a guess: silently switching to another body would make an
            // archive quietly change its dynamics after an upgrade, which is far worse than a failed load.
            let identity = match (&c.body_kind, &c.body_name) {
                (Some(kind), Some(name)) => {
                    crate::world_store::CelestialIdentity::Named(*kind, name.clone())
                }
                _ => crate::world_store::CelestialIdentity::Solar(c.body_id),
            };
            let Some(body) = crate::world_store::celestial_by_identity(&identity) else {
                return Err(match &identity {
                    crate::world_store::CelestialIdentity::Solar(id) => {
                        WorldStoreError::UnknownCelestial(*id)
                    }
                    crate::world_store::CelestialIdentity::Named(_, name) => {
                        WorldStoreError::UnknownCelestialName(name.clone())
                    }
                });
            };
            let mut src = crate::gravity::CelestialSource::new(body, c.max_sh_degree);
            src.position = c.position;
            src.frame = c.frame;
            src.enabled = c.enabled;
            src.j_zonal_zonals = c.j_zonal;
            src.j_zonal_n = c.j_zonal_n;
            self.add_celestial(src);
        }

        // --- domain registry ---
        //
        // Registration has to come before setting the loaded state: `domain_unload` requires the frame to be registered. Domains with
        // `loaded == false` are frozen again, so that the "unloaded" state itself comes back to life - otherwise the bodies in those domains
        // are dynamic after the restore (their body types were repaired above) while the registry says "no such domain", the host's
        // per-domain load/unload gets `None`, and `domain_unloaded_count` drops to zero.
        for d in &archive.domains {
            self.domain_register(d.frame)
                .map_err(WorldStoreError::Frame)?;
        }
        for d in &archive.domains {
            if !d.loaded {
                self.domain_unload(d.frame)
                    .map_err(WorldStoreError::Frame)?;
            }
        }

        // --- shared arena (only an empty block, rebuilt by capacity) ---
        //
        // This comes last: create_shared_arena clears arena_idx_map, and restoring bodies above
        // may already have filled it. Building the arena first would make the mapping stale before the flush.
        self.destroy_shared_arena();
        if let Some((max_bodies, max_commands)) = archive.arena
            && !self.create_shared_arena(max_bodies, max_commands)
        {
            return Err(WorldStoreError::ArenaRejected {
                max_bodies,
                max_commands,
            });
        }

        self.sync_framed_root_views();
        Ok(())
    }

    /// Put an archive back under its already registered domain anchor (shared by
    /// `domain_restore` / `domain_restore_from`). Missing descendants are rebuilt;
    /// the anchor, its parent and its bodies must already exist.
    fn apply_domain_archive(
        &mut self,
        archive: crate::domain_store::DomainArchive,
    ) -> Result<(), crate::domain_store::StoreError> {
        use crate::domain::DomainEntry;
        use crate::domain_store::StoreError;

        // Validate the required anchor and lattice identity before making any
        // graph/body change. A domain archive is a subtree payload, not a world
        // constructor: the domain root and its parent are supplied by the host.
        let slot = self
            .domains
            .slot(archive.frame)
            .ok_or(StoreError::Frame(FrameError::UnknownFrame))?;
        if slot.index != archive.index || slot.edge_exp != archive.edge_exp {
            return Err(StoreError::Frame(FrameError::DomainIndexOutOfRange));
        }
        if self.has_unloaded_domain_ancestor(archive.frame) {
            return Err(StoreError::Frame(FrameError::UnknownParent));
        }

        let anchor = self
            .frames
            .graph()
            .frame(archive.frame)
            .ok_or(StoreError::Frame(FrameError::UnknownFrame))?;
        let expected_domain = DomainEntry::new(archive.index.clone(), archive.edge_exp)
            .ok_or(StoreError::Frame(FrameError::DomainIndexOutOfRange))?;
        if anchor.domain_entry() != Some(&expected_domain) {
            return Err(StoreError::Frame(FrameError::DomainIndexOutOfRange));
        }
        let root_record = archive
            .frames
            .iter()
            .find(|record| record.id == archive.frame)
            .ok_or(StoreError::Frame(FrameError::UnknownFrame))?;
        if root_record.parent.is_some() {
            return Err(StoreError::Frame(FrameError::UnknownParent));
        }

        // Apply and validate on clones first. Any stale handle, bad frame edge,
        // unsupported rotation or invalid metadata leaves the live world/cache
        // untouched.
        let mut candidate = self.frames.clone();
        candidate
            .graph_mut()
            .set_subtree_frozen(archive.frame, false)?;
        for record in &archive.frames {
            if !record.origin.is_finite() || !record.omega.is_finite() {
                return Err(StoreError::Frame(FrameError::NonFiniteOrigin));
            }
            if record.id != archive.frame && candidate.graph().frame(record.id).is_none() {
                let parent = record
                    .parent
                    .ok_or(StoreError::Frame(FrameError::UnknownParent))?;
                let rotation = (record.rotation != Rotation::IDENTITY).then_some(record.rotation);
                let new_id = match record.level {
                    Some(level) => candidate.graph_mut().add_child_leveled(
                        parent,
                        record.origin,
                        rotation,
                        record.omega,
                        level,
                    )?,
                    None => candidate.graph_mut().add_child_spinning(
                        parent,
                        record.origin,
                        rotation,
                        record.omega,
                    )?,
                };
                if new_id != record.id {
                    return Err(StoreError::Frame(FrameError::UnknownFrame));
                }
            } else if record.id != archive.frame {
                let existing = candidate
                    .graph()
                    .frame(record.id)
                    .ok_or(StoreError::Frame(FrameError::UnknownFrame))?;
                if existing.parent() != record.parent || existing.level() != record.level {
                    return Err(StoreError::Frame(FrameError::UnknownParent));
                }
            }
            let graph = candidate.graph_mut();
            if !graph.set_origin(record.id, record.origin)
                || !graph.set_rotation(record.id, record.rotation)
                || !graph.set_angular_velocity(record.id, record.omega)
            {
                return Err(StoreError::Frame(FrameError::UnknownFrame));
            }
            match record.sector {
                Some((index, edge_exp)) if graph.set_sector(record.id, index, edge_exp) => {}
                Some(_) => return Err(StoreError::Frame(FrameError::SectorIndexOutOfRange)),
                None if !graph.clear_sector(record.id) => {
                    return Err(StoreError::Frame(FrameError::UnknownFrame));
                }
                None => {}
            }
            match record.id == archive.frame {
                true => {
                    if !graph.set_domain(record.id, archive.index.clone(), archive.edge_exp) {
                        return Err(StoreError::Frame(FrameError::DomainIndexOutOfRange));
                    }
                }
                false if graph.clear_domain(record.id) => {}
                false => return Err(StoreError::Frame(FrameError::UnknownFrame)),
            }
            if !graph.set_name(record.id, record.name.as_deref()) {
                return Err(StoreError::Frame(FrameError::UnknownFrame));
            }
            graph.replace_archive_anchor(record.id, record.anchor.clone())?;
        }
        if !candidate.graph().validate_structure().is_empty() {
            return Err(StoreError::Frame(FrameError::UnknownFrame));
        }
        for body in &archive.bodies {
            if self.bodies.get(body.handle).is_none()
                || !body.position.is_finite()
                || !body.velocity.is_finite()
                || !body.angular_velocity.is_finite()
            {
                return Err(StoreError::Frame(FrameError::UnknownBody));
            }
            candidate.assign_local(body.handle, body.frame, body.position, body.velocity)?;
            match body.class {
                Some(class) => candidate.set_class(body.handle, class),
                None => candidate.clear_class(body.handle),
            }
        }

        self.frames = candidate;
        for body in &archive.bodies {
            let rigid_body = self
                .bodies
                .get_mut(body.handle)
                .expect("body handles were prevalidated before commit");
            rigid_body.set_body_type(body.body_type, true);
            rigid_body.set_linvel(body.velocity, true);
            rigid_body.set_angvel(body.angular_velocity, true);
        }
        self.domains
            .slot_mut(archive.frame)
            .expect("domain anchor was prevalidated before commit")
            .cache = None;
        self.sync_framed_root_views();
        Ok(())
    }

    /// The **two-level block an in-frame rigid body belongs to** (sector + domain), in one walk of the parent chain.
    ///
    /// The two levels **each take their nearest ancestor**: a body may hang under a planet frame, and its nearest
    /// sector ancestor and nearest domain ancestor are two frames at **different depths** of the same parent chain (the domain sits above the galaxy
    /// and the sector below it). So it cannot "stop at the first hit"; both have to be recorded, and it stops only when both are found.
    ///
    /// Both are produced in one traversal so that `flush_all_bodies` keeps a per-body cost of one pointer
    /// chase (≤ `MAX_FRAME_DEPTH` hops) instead of two separate walks.
    ///
    pub fn enclosing_chunk<'a>(
        frames: &'a crate::frame_scope::FrameScope,
        domains: &crate::domain_registry::DomainRegistry,
        handle: RigidBodyHandle,
    ) -> crate::arena::ChunkRef<'a> {
        let mut out = crate::arena::ChunkRef::EMPTY;
        let Some(state) = frames.state(handle) else {
            return out;
        };
        let graph = frames.graph();
        let mut cur = Some(state.frame());
        let mut domain_frame = None;
        while let Some(id) = cur {
            let Some(f) = graph.frame(id) else {
                break;
            };
            if out.sector.is_none()
                && let Some(s) = f.sector()
            {
                out.sector = Some(s);
            }
            if out.domain.is_none()
                && let Some(d) = f.domain_entry()
            {
                out.domain = Some(d);
                domain_frame = Some(id);
            }
            if out.sector.is_some() && out.domain.is_some() {
                break;
            }
            cur = f.parent();
        }
        // An unloaded domain is not uploaded: the host therefore reserves no arena mirror memory for it. An unregistered domain counts as "loaded"
        // - a missing registry entry must not make bodies vanish from the host's view.
        out.hidden = domain_frame.is_some_and(|id| domains.is_unloaded(id));
        out
    }

    /// **Export the current frame-scope state as recording runs**: `(scopes, attaches, domains)`.
    ///
    /// The frame table is in ascending id; `scope[0] = id + 1` (`0` is reserved for "none") and
    /// `scope[1] = parent_id + 1` (`0` = root). attach packs the handle with `f64::from_bits` and
    /// follows it with `frame_id + 1` and the **in-frame** coordinates / velocity.
    ///
    /// **All three runs, lengths and shapes alike, have to be fed together** to the recording side (`debug_recording_push_frame_*`).
    /// The domain run (v5) cannot be omitted: feeding only scope/attach makes the recorded frames lose their domain membership while the dynamics
    /// stay bit-identical - and that omission turns no numeric test red, it only breaks the host's per-domain load/unload.
    ///
    /// Returning a 3-tuple rather than a 2-tuple is deliberate: changing the signature when the domain run was added made every call site fail
    /// to compile once, instead of silently continuing with the old shape.
    pub fn encode_frame_recording(
        &self,
    ) -> (
        Vec<[f64; crate::frame_replay::SCOPE_SLOTS]>,
        Vec<[f64; crate::frame_replay::ATTACH_SLOTS]>,
        Vec<[f64; crate::frame_replay::DOMAIN_SLOTS]>,
    ) {
        use crate::frame_replay::{ATTACH_SLOTS, DOMAIN_SLOTS, SCOPE_SLOTS};
        let graph = self.frames.graph();
        let mut scopes = Vec::new();
        let mut domains = Vec::new();
        // The frame table in ascending id (a FrameId is an index, so it is naturally ordered; it is sorted explicitly in case that changes).
        let mut ids: Vec<FrameId> = (0..graph.len() as u32)
            .map(FrameId::from_index)
            .filter(|id| graph.frame(*id).is_some())
            .collect();
        ids.sort_by_key(|id| id.index());
        for id in ids {
            let Some(f) = graph.frame(id) else { continue };
            // **Parent-relative quantities** (`Frame`'s own representation), not `origin_in_root`.
            // Root-relative ones would have to be recomputed by multiplying/adding along the chain, and that is not bit-reversible (ulp is lost);
            // parent-relative ones are direct copies, which is what makes replay bit-exact.
            let origin = f.origin();
            let rotation = f.rotation();
            let omega = f.angular_velocity();
            let mut slot = [0.0f64; SCOPE_SLOTS];
            slot[0] = id.index() as f64 + 1.0;
            slot[1] = f.parent().map_or(0.0, |p| p.index() as f64 + 1.0);
            slot[2] = origin.xyz().0;
            slot[3] = origin.xyz().1;
            slot[4] = origin.xyz().2;
            slot[5] = rotation.x;
            slot[6] = rotation.y;
            slot[7] = rotation.z;
            slot[8] = rotation.w;
            slot[9] = omega.x;
            slot[10] = omega.y;
            slot[11] = omega.z;
            // Sector block metadata (v4, ): slot 12 is `edge_exp + 1`, with `0` = not a
            // block. The index is an i128, and within the exactness radius of 2^52 f64 is bit-exact, so this is lossless.
            if let Some((index, edge_exp)) = f.sector() {
                slot[12] = edge_exp as f64 + 1.0;
                slot[13] = index.x as f64;
                slot[14] = index.y as f64;
                slot[15] = index.z as f64;
            }
            scopes.push(slot);

            // The domain (v5, ) goes in a **separate run**: the index is 96 bytes and does not fit in the 16-slot
            // scope, and a 256-bit index can use neither `as f64` (the high bits are lost) nor
            // `f64::from_bits` (a negative two's complement starts with `0xFF` -> NaN). See
            // `frame_replay::domain_halves`.
            if let Some(entry) = f.domain_entry() {
                let mut dslot = [0.0f64; DOMAIN_SLOTS];
                dslot[0] = id.index() as f64 + 1.0;
                dslot[1] = entry.edge_exp() as f64 + 1.0;
                dslot[2] = 1.0;
                let halves = crate::frame_replay::domain_halves(entry.encoded());
                dslot[3..3 + halves.len()].copy_from_slice(&halves);
                domains.push(dslot);
            }
        }

        let mut attaches = Vec::new();
        for h in self.frames.framed_handles() {
            let Some(state) = self.frames.state(*h) else {
                continue;
            };
            // The handle uses the C ABI's packed encoding (with the `+1` offset), consistent with
            // how `frame_replay::decode_attach` reads it.
            let (idx, generation) = h.into_raw_parts();
            let packed = (((idx as u64) << 32) | generation as u64).wrapping_add(1);
            let (lx, ly, lz) = state.position().xyz();
            let mut slot = [0.0f64; ATTACH_SLOTS];
            slot[0] = f64::from_bits(packed);
            slot[1] = state.frame().index() as f64 + 1.0;
            slot[2] = lx;
            slot[3] = ly;
            slot[4] = lz;
            slot[5] = state.velocity.x;
            slot[6] = state.velocity.y;
            slot[7] = state.velocity.z;
            attaches.push(slot);
        }
        (scopes, attaches, domains)
    }

    /// A frame scope is only valid in the three modes where "position / velocity are advanced directly by the explicit integrator".
    fn check_frame_integration_mode(&self) -> Result<(), FrameError> {
        if matches!(
            self.orbit_integration,
            OrbitIntegration::Verlet | OrbitIntegration::Yoshida4 | OrbitIntegration::ForestRuth8
        ) {
            Ok(())
        } else {
            Err(FrameError::UnsupportedIntegrationMode)
        }
    }

    /// Remove a rigid body's frame scope (back to the old root-frame path).
    pub fn detach_frame(&mut self, handle: RigidBodyHandle) -> bool {
        let detached = self.frames.detach(handle).is_some();
        if detached {
            self.apply_frame_collision_groups();
        }
        detached
    }

    /// Convert every in-frame body's in-frame coordinates back to the root frame and write them into `translation` (cached-view sync).
    ///
    /// Called at the tail of `step` and after [`Self::recenter`]. In-frame coordinates are authoritative, and this is a
    /// **one-way** sync: in-frame -> root frame. The reverse direction (the host changing `translation`) is not supported - that would make
    /// in-frame coordinates second-class.
    pub fn sync_framed_root_views(&mut self) {
        if !self.frames.is_active() {
            return;
        }
        for handle in self.frames.framed_handles().to_vec() {
            let Some(state) = self.frames.state(handle) else {
                continue;
            };
            // The hot path: `root_position_at` takes the tagged coordinate, so the frame and the
            // position cannot drift apart between the read and the call.
            if let Ok(root) = self.frames.root_position_at(state.anchored())
                && let Some(b) = self.bodies.get_mut(handle)
            {
                b.set_translation(root.to_vector(), false);
            }
        }
    }

    /// Apply the boundary gate's verdict to the colliders' collision groups (one group per frame, interacting only within the same frame).
    ///
    /// A body with `None` (no frame) keeps its existing group - so in a world that does not use frame scopes
    /// the groups are bit-identical.
    fn apply_frame_collision_groups(&mut self) {
        let updates: Vec<(
            rapier3d::prelude::ColliderHandle,
            rapier3d::prelude::InteractionGroups,
        )> = self
            .colliders
            .iter()
            .filter_map(|(ch, co)| {
                let parent = co.parent()?;
                self.frames.collision_groups_for(parent).map(|g| (ch, g))
            })
            .collect();
        for (ch, groups) in updates {
            if let Some(co) = self.colliders.get_mut(ch) {
                co.set_collision_groups(groups);
            }
        }
    }

    /// For tests / diagnostics: whether this world contains an "irregular mass distribution" n-body source. It is
    /// recomputed by `refresh_n_body_sources` every time and is used to short-circuit the near-field
    /// branch decision of `total_acceleration` as a whole. Production paths do not depend on it; it exists for integration tests to verify the flag.
    pub fn has_irregular_sources(&self) -> bool {
        self.has_irregular_sources
    }

    /// Get all celestial gravity sources (read-only).
    pub fn celestials(&self) -> &[CelestialSource] {
        &self.celestials
    }

    /// Get the internal `RigidBodySet` (read-only) - for external diagnostics / snapshots (e.g.
    /// [`crate::integrator::snapshot_source_positions`] needs to walk the body positions).
    pub fn bodies(&self) -> &RigidBodySet {
        &self.bodies
    }

    /// For tests / diagnostics: get a body's Kahan accumulator state by arena index (`None` means the slot is not
    /// initialised and the default zero state is returned). Production paths do not depend on it; it exists for integration tests to compare accumulators.
    pub fn kahan_state_debug(
        &self,
        idx: usize,
    ) -> (mps_formula::math::KahanVec3, mps_formula::math::KahanVec3) {
        self.kahan_state.get(idx).and_then(|s| *s).unwrap_or((
            mps_formula::math::KahanVec3::default(),
            mps_formula::math::KahanVec3::default(),
        ))
    }

    /// Get the softening square term of n-body mutual attraction (m²).
    pub fn n_body_softening_sq(&self) -> f64 {
        self.n_body_softening_sq
    }

    /// Get the Sun position (the radiation-pressure reference).
    pub fn sun_position(&self) -> Vector {
        self.sun_position
    }

    /// Floating-origin recentring: translate the whole world by `-pivot` so that the reference point `pivot` (usually the main
    /// ship / player station position) returns to near the origin.
    ///
    /// # Why it is safe (physical invariance)
    ///
    /// Every force law in this world depends only on **relative** positions, and the types pin that down
    /// ( P0):
    /// - a celestial gravity source has world coordinates `CelestialSource::position` (anchored at the origin by default), and
    ///   [`CelestialSource::offset_to`] forms the [`Offset`] of `probe - source.position`;
    ///   when source and rigid body translate **together** the relative displacement is bit-identical;
    /// - n-body mutual attraction computes `Offset::between(r_j, probe)` per source - after subtracting the offset from both sides it is
    ///   bit-identical;
    /// - the environmental perturbations (atmosphere / radiation pressure / solar wind) depend only on relative quantities such as `probe - sun_position`,
    ///   which are unchanged once `sun_position` is translated along;
    /// - velocity, orientation and mass are unaffected by a translation.
    ///
    /// # The state it covers
    ///
    /// - every rigid body's `translation` (`next_position` is synced too, so that rapier's
    ///   `advance_to_final_positions` cannot overwrite it with the old large coordinates);
    /// - `sun_position`;
    /// - the Kahan long-arc accumulator (`*Kahan` integrator modes): the position accumulation baseline is reset to the translated
    ///   value and the compensation term is cleared - which is exactly the point of a recentre: drop the old compensation from the large coordinates
    ///   and rebuild the short-coordinate baseline from the new origin. The velocity accumulator is untouched (velocity is not translated).
    ///
    /// # When to call it
    ///
    /// Call it once the MC server's coordinates go beyond 1e7 m, or when rigid-body positions show obvious precision jitter (broad-phase
    /// bounding-box jitter, relative vectors cancelling). Use the main ship as the pivot and call it outside
    /// a `step` boundary (never in the middle of a step).
    ///
    /// Whether this world supports recentring (i.e. whether it has **no** frame graph).
    ///
    /// In a framed world [`Self::recenter`] returns `ZERO` and changes nothing. `ZERO` alone cannot be
    /// told apart from "the pivot was zero, so nothing happened", so this query is needed: the host should ask it
    /// before calling recentre rather than guessing from the return value.
    pub fn recenter_supported(&self) -> bool {
        self.frames.graph().is_empty()
    }
    /// # It **refuses to run** in a framed world
    ///
    /// When the frame graph is not empty this method **does nothing** and returns ZERO. Three reasons:
    ///
    /// 1. **It is not needed**: a framed world's precision comes from "small in-frame coordinates" (always of order 1 AU /
    ///    1e3 km), and the whole point of a floating origin is to avoid large coordinates, which the hierarchy already achieves.
    /// 2. **It is unsafe**: a Sector / Domain frame's origin is computed from an absolute lattice index
    ///    (FrameGraph::add_sector uses SectorLattice::origin_of). Moving it silently breaks
    ///    the invariant "frame origin == lattice origin", and the membership decisions of sector_of / domain_of
    ///    depend on it.
    /// 3. **It cannot be done**: origin_in_root is a sum along the parent chain that **excludes the root frame**, so "offset every frame's root
    ///    position by offset" has no consistent solution - adding it at every level gives d × offset (a frame at depth 4 measured
    ///    -4e9 when -1e9 was expected), and adding it to the root frame alone has no effect at all.
    ///
    /// The ZERO return is **detectable**: the caller learns "no translation happened" instead of assuming
    /// a recentre took place. (This is exactly "refuse rather than guess".)
    ///
    /// A flat world (no frame graph) behaves as before.
    ///
    /// # Returns
    ///
    /// The translation actually applied, offset = -pivot (every position += offset); ZERO = no translation.
    ///
    pub fn recenter(&mut self, pivot: Vector) -> Vector {
        // Reject a non-finite pivot: translating by NaN/Inf would poison the whole world with NaN.
        if !pivot.x.is_finite() || !pivot.y.is_finite() || !pivot.z.is_finite() {
            return Vector::ZERO;
        }
        if pivot == Vector::ZERO {
            return Vector::ZERO; // no-op: the Kahan state is left alone
        }
        // A framed world is refused: see the "three reasons" in the method docs. **It must return before any modification**,
        // otherwise the rigid-body translation and the Kahan baseline would be left half-changed.
        if !self.recenter_supported() {
            return Vector::ZERO;
        }
        let offset = -pivot;

        // 1. All rigid bodies: translation (`set_translation` syncs position and
        //    next_position together, so the explicit integrator path cannot be overwritten by rapier with the old large coordinates).
        for (_, b) in self.bodies.iter_mut() {
            b.set_translation(b.translation() + offset, false);
        }

        // 2. The Sun position (the direction reference for radiation pressure / solar wind) and the **frameless** celestial gravity sources translate along -
        //    gravity depends only on the relative vector `pos - source.position`, and translating both sides changes no physics.
        //
        //    **A framed source is not translated**: when `CelestialSource::position` declares a `frame` it is
        //    an **in-frame** coordinate (see `localize_celestials_for`), and the frame origin is defined by the frame graph and
        //    does not move with `recenter`. Adding the root-frame offset to it would move it from "the star's centre" out to
        //    beyond `|pivot|` - measured, all 30 stellar sources' `position` went from `ZERO` to
        //    `-1e9`, making the gravity outright wrong with no error reported.
        //
        //    This is the same rule as for rigid bodies: `recenter` moves only the **root-frame view**, while in-frame state is
        //    bit-identical (see `recenter_moves_frames_not_frame_local_state`).
        self.sun_position += offset;
        for src in &mut self.celestials {
            if src.frame.is_none() {
                src.position += offset;
            }
        }

        // 3. The Kahan position accumulation baseline: re-anchored to the new origin (the compensation is cleared, see the method docs).
        //    The buffer is indexed by rapier slot number, matching the key used by the writing side, `explicit_substep`.
        //    The velocity accumulator is not translated (velocity is translation-invariant); only the baseline is re-anchored (the value is unchanged ->
        //    equivalent to clearing the compensation once, with no numerical jump).
        for (kp, kv) in self.kahan_state.iter_mut().flatten() {
            let p = kp.value();
            kp.set_value(mps_formula::ffi::Vec3 {
                x: p.x + offset.x,
                y: p.y + offset.y,
                z: p.z + offset.z,
            });
            let v = kv.value();
            kv.set_value(v);
        }

        // 4. Frame scopes: in-frame coordinates are authoritative and **small**, so translating the world must not
        //    touch them; the translation has to land on the frame origins. That way recentre and frame scopes do not interfere:
        //    step 1 translates `translation` (the root-frame cached view) and step 4 translates the coordinate system
        //    by the same amount, so the root-frame coordinates projected from the in-frame ones in the next substep remain
        //    correct. The order does not matter - both steps only add or subtract `offset`.
        // Step 4 used to translate the frame origins here. Now **the whole recentre is refused in a framed world**
        // (see the start of the function), so that block no longer exists - the reasons are written in :
        //
        // A frame origin is anchored to an **absolute lattice index** (SectorLattice::origin_of /
        // DomainLattice::origin_of), and moving it makes the invariant "frame origin == lattice origin"
        // silently fail; and since origin_in_root sums along the chain, adding offset at every level makes a frame at depth d
        // shift by d × offset (a frame at depth 4 measured -4e9 when -1e9 was expected).
        //
        // A framed world's precision comes from "small in-frame coordinates", so it never needed a floating origin anyway.
        //

        offset
    }

    /// Automatic recentre: with the current position of `pivot` (usually the main ship) as reference, run [`Self::recenter`] only when it is
    /// more than `threshold` from the world origin.
    ///
    /// Returns `(whether it ran, offset)`: with `executed = false` the offset is ZERO and the
    /// world did not move. With `threshold <= 0`, or a pivot without a handle / with a non-finite position, it returns
    /// `(false, ZERO)` - the caller needs no pre-check.
    ///
    /// Typical wiring: call it once after each frame's step with a threshold of 1e7 m (f64 coordinate precision
    /// starts to strain beyond 1e7 m, see the `recenter` method docs).
    pub fn auto_recenter(&mut self, pivot: RigidBodyHandle, threshold: f64) -> (bool, Vector) {
        let report = self.auto_recenter_report(pivot, threshold);
        (report.executed, report.offset)
    }

    /// The structured-receipt version of [`Self::auto_recenter`]: besides `executed`/`offset` it
    /// also carries the pivot position, the distance from the origin at trigger time and the packed handle - so the host can sync offline
    /// player coordinates or log telemetry without looking the pivot up again.
    ///
    /// When it does not trigger, `offset` is ZERO while `pivot_position`/`distance` are still valid
    /// (for diagnosing "why did it not trigger"), and `pivot_handle` is echoed back as it came.
    pub fn auto_recenter_report(
        &mut self,
        pivot: RigidBodyHandle,
        threshold: f64,
    ) -> AutoRecenterReport {
        let mut report = AutoRecenterReport {
            executed: false,
            offset: Vector::ZERO,
            pivot_handle: {
                let (idx, generation) = pivot.into_raw_parts();
                ((idx as u64) << 32) | (generation as u64)
            },
            pivot_position: Vector::ZERO,
            distance: 0.0,
        };
        if !threshold.is_finite() || threshold <= 0.0 {
            return report;
        }
        let Some(p) = self.body_translation(pivot) else {
            return report;
        };
        if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
            return report;
        }
        report.pivot_position = p;
        report.distance = p.length();
        if report.distance <= threshold {
            return report;
        }
        report.offset = self.recenter(p);
        report.executed = true;
        report
    }

    /// Get the orbital integration mode (P2.18: the clone_shallow test needs to introspect it).
    pub fn orbit_integration(&self) -> OrbitIntegration {
        self.orbit_integration
    }

    /// Get the current central-body reference (P2.18: the clone_shallow test needs to introspect it).
    pub fn central_body(&self) -> Option<&'static mps_formula::celestial_data::CelestialBody> {
        self.central_body
    }

    /// The old path: force injection -> rapier advance.
    ///
    /// The semantics of command forces under substeps: the command ring is drained by `step` before the **first** call of the substep series
    /// (`drain_arena_commands` accumulates AddForce/AddTorque into `arena_cmd_forces` /
    /// `arena_cmd_torques`), and then every substep **re-applies** the cached force/torque after `reset_forces` and before
    /// `pipeline.step`. Otherwise the ring is empty after the first substep and the reset wipes the command force,
    /// silently truncating the command impulse to 1/N (MC time compression, `cosmosWorldStep(60.0)`, triggers exactly that).
    /// The cached force is treated as "this step's total impulse": applying the full amount every substep turns the force into a sequence of F/N·dt
    /// impulses whose total is still F·dt - equivalent to a single-step `add_force` with one dt.
    ///
    /// # Flight controllers own their bodies on this path too
    ///
    /// [`Self::collect_dynamic_tasks`] already keeps a controller-owned body out of the force
    /// injection (the controller applied the flight model's own gravity), but that is not enough
    /// here: `pipeline.step` integrates **every** awake dynamic body itself, so a flown body would
    /// still be moved by `v·dt` on top of the controller's advance. This function therefore
    /// snapshots each controller-owned body's pose / velocities before `pipeline.step` and writes
    /// them back afterwards - the controller is the only writer of a body it flies, exactly as the
    /// frame scope is for an in-frame body (which `assign_frame` refuses on this path).
    ///
    /// The write-back does not conflict with the surrounding bookkeeping:
    /// - the reset / command-force loop above runs on `scratch_tasks`, which excludes these bodies
    ///   (they never receive `add_force`), and it runs **before** the snapshot; the snapshot holds
    ///   the controller's state, which is what has to survive the step;
    /// - `pipeline.step`'s own `reset_forces` / `handle_user_changes` happen inside the call, so
    ///   the bodies' `user_force` is zeroed there and the write-back cannot resurrect it;
    /// - restoring the pose flags `RigidBodyChanges::POSITION`, so the colliders of a flown body
    ///   are re-synced to the restored pose on the next step instead of staying where rapier put
    ///   them.
    fn step_via_rapier_force(&mut self, dt: f64) {
        // Align integration_parameters.dt with this substep's actual dt; everything integrated inside
        // rapier.pipeline.step reads this value.
        self.integration_parameters.dt = dt;
        // 0. Clear the user_force accumulated in the previous round first. Rapier does not reset what
        //    add_force accumulated (see rapier's `reset_forces` docs).
        //
        //    P1.12 / L3: reuse `scratch_tasks`'s dynamic-body handle list for the reset, avoiding the
        //    per-substep `for b in self.bodies.iter_mut() { if b.is_dynamic() {...} }` that scanned
        //    all bodies (fixed/kinematic included) with an `is_dynamic()` filter. When
        //    `cosmosWorldStep(world, 5.0)` is split into N substeps (common in MC orbital compression),
        //    each substep drops from O(total_bodies) to O(dynamic_bodies) × `RigidBodySet::get_mut`
        //    (arena-idx O(1)). Only the dynamic bodies whose user_force `apply_forces` wrote are reset,
        //    since fixed / kinematic bodies never get `add_force` and need no reset.
        //
        //    Call order: `collect_dynamic_tasks` fills scratch_tasks with the dynamic bodies'
        //    `(handle, pos, vel, mass, p)`, and `inject_forces_from_collected_tasks`
        //    reuses the same scratch_tasks for the force injection and the reset.
        self.collect_dynamic_tasks();
        self.refresh_n_body_sources();
        for &(handle, _, _, _, _) in &self.scratch_tasks {
            // Arena command force/torque: `step` already drained them into
            // `arena_cmd_forces` / `arena_cmd_torques` before this substep series began (draining before the reset would zero them,
            // see that function's comment). Here the cached force is **re-applied** after each substep's reset - a command
            // force is treated as "a constant force F acting throughout this step", applied in full each substep, so the total impulse F·dt is exactly
            // equivalent to a single-step `add_force(F)` with one dt. The cache is looked up by rapier slot number (the same key as
            // the writing side, `drain_arena_commands`), and the handle uses the real generation, so removed bodies naturally miss.
            let key = handle.into_raw_parts().0 as usize;
            let cmd_f = self.arena_cmd_forces.get(key).copied().flatten();
            let cmd_t = self.arena_cmd_torques.get(key).copied().flatten();
            if let Some(b) = self.bodies.get_mut(handle) {
                b.reset_forces(false);
                b.reset_torques(false);
                if let Some(f) = cmd_f {
                    b.add_force(f, true);
                }
                if let Some(t) = cmd_t {
                    b.add_torque(t, true);
                }
            }
        }

        // 1. Compute and inject each body's total force (celestial gravity + n-body + environmental perturbations) - reusing the
        //    scratch_tasks collected above instead of calling collect/refresh again (L3: under substep splitting the
        //    old apply_forces ran collect twice per substep, so N=1000 satellites × 4 substeps ≈
        //    8000 repeated shallow scans per tick; now halved).
        self.inject_forces_from_collected_tasks(dt);

        // 1.5 Flight-owned bodies: snapshot the state their controllers produced. `pipeline.step`
        //     below integrates every awake dynamic body (its gravity plus its velocity), so without
        //     this write-back a flown body would be advanced a second time on top of what its
        //     controller already did. The snapshot is taken after the force injection (flown bodies
        //     never receive one, see `collect_dynamic_tasks`) and immediately before the pipeline.
        self.snapshot_flight_bodies();

        // 2. Rapier advance
        self.pipeline.step(
            self.gravity,
            &self.integration_parameters,
            &mut self.islands,
            &mut self.broad_phase,
            &mut self.narrow_phase,
            &mut self.bodies,
            &mut self.colliders,
            &mut self.impulse_joints,
            &mut self.multibody_joints,
            &mut self.upstream_soft_bodies,
            &mut self.ccd_solver,
            &(),
            &(),
        );

        // 2.5 Put every flown body back exactly where its controller left it: rapier integrated it
        //     above (gravity, damping, sleep bookkeeping), and none of that belongs to a body the
        //     flight layer owns.
        self.restore_flight_bodies();
    }

    /// Snapshot the state of every dynamic body that a flight controller owns.
    ///
    /// Reuses [`Self::scratch_flight_snapshots`] (`clear()` + push), so a steady scene allocates
    /// nothing. Bodies without a controller are not touched at all, which is what keeps the
    /// `RapierForce` path bit-identical to the pre-flight-controller behaviour for them.
    fn snapshot_flight_bodies(&mut self) {
        self.scratch_flight_snapshots.clear();
        if self.flight_controllers.is_empty() {
            return;
        }
        for (handle, body) in self.bodies.iter() {
            if !body.is_dynamic() || !Self::has_flight_controller(&self.flight_controllers, handle)
            {
                continue;
            }
            self.scratch_flight_snapshots.push(FlightStateSnapshot {
                handle,
                pose: *body.position(),
                linvel: body.linvel(),
                angvel: body.angvel(),
                sleeping: body.is_sleeping(),
            });
        }
    }

    /// Write the snapshots taken by [`Self::snapshot_flight_bodies`] back into the bodies.
    ///
    /// `set_position` writes `next_position` as well, so the next step cannot re-apply whatever
    /// pose `pipeline.step` had staged for the body. Velocities are written with `wake_up = false`
    /// and the sleep flag is then restored explicitly: waking is not "more active is better", it
    /// would reset a flown body's sleep timer, and `RigidBody::sleep` zeroes velocities - which is
    /// lossless here because a sleeping body is only ever stored with zero velocities.
    ///
    /// The user force / torque of a flown body is cleared as well. Rapier does not reset what
    /// `add_force` accumulated, and the reset loop in [`Self::step_via_rapier_force`] only covers
    /// the bodies in `scratch_tasks` - which excludes the flown ones on purpose. Left in place, a
    /// force a host added to a controller-owned body would be applied by `pipeline.step` and then
    /// discarded by this write-back, while the accumulator kept it and applied it again on every
    /// later step. The ownership rule is therefore "a flown body's forces are consumed, not
    /// stored": the flight model is the only thing that decides how it moves.
    fn restore_flight_bodies(&mut self) {
        for saved in &self.scratch_flight_snapshots {
            let Some(body) = self.bodies.get_mut(saved.handle) else {
                continue;
            };
            body.set_position(saved.pose, false);
            body.set_linvel(saved.linvel, false);
            body.set_angvel(saved.angvel, false);
            body.reset_forces(false);
            body.reset_torques(false);
            if body.is_sleeping() != saved.sleeping {
                if saved.sleeping {
                    body.sleep();
                } else {
                    body.wake_up(false);
                }
            }
        }
    }

    /// The explicit integrator path: the orbital integration is pulled out of rapier's force laws and [`crate::integrator`]
    /// advances (translation, linvel) with the symplectic integrator chosen by `orbit_integration`, while rapier still
    /// runs collision / constraints / orientation.
    ///
    /// For the same reason as `step_via_rapier_force`: at the end of rapier's `pipeline.step`,
    /// `advance_to_final_positions` **overwrites** `pos.position` with the `next_position` integrated by the solver,
    /// wiping out the translation the explicit integrator wrote back. To avoid that
    /// tampering, this path does not call `pipeline.step` but hand-writes a minimal advance:
    ///   1. the explicit integrator advances translation/linvel by dt (syncing `pos.next_position`).
    ///   2. colliders follow the rigid-body displacement (a no-op when there are no colliders).
    ///   3. the orientation is advanced separately by the body's own angular velocity, and the angular velocity is decayed by `angular_damping`
    ///      (see [`Self::integrate_body_attitude`]): since `pipeline.step` is not used,
    ///      this step has to be done here, otherwise the heading stays at its initial value for ever.
    ///
    /// Collision / joint constraint solving is not handled yet - a space scene inserts no collider by default and the constraints are empty;
    /// if docking constraints ever have to be handled on this path, a velocity-only constraint solve should be inserted here,
    /// so that advance_to_final_positions cannot overwrite the explicit positions.
    fn step_via_explicit(&mut self, dt: f64) {
        // Adaptive substeps (`adaptive_substeps=true`): the gravitational magnification near the central body's periapsis serves as
        // the error proxy. The docs promise (the CosmosWorldConfig docs + cosmos.h) "near periapsis
        // r < 2·r_eq the substeps are refined dynamically by adaptive_step_size × tolerance". Before,
        // the field was stored but never read - a dead configuration. It is now wired up with this model:
        //
        //   err ≈ base_err · (2·r_eq / r)²   (the squared gravitational magnification of the r < 2·r_eq range,
        //   base_err being that integrator's per-step energy error magnitude, from the same source as the documented numbers)
        //
        //   scale = adaptive_step_size(dt, err, tolerance, order) / dt
        //   substeps = ceil(verlet_substeps · scale), capped at 64 (so the error proxy cannot push the substep count
        //   to something infeasible as r → 0), with a floor of verlet_substeps.
        //
        // With no central body, or r ≥ 2·r_eq (apoapsis), it matches the previous behaviour exactly (scale=1 ->
        // substeps = verlet_substeps), so a near-circular orbit pays nothing extra.
        let substeps = if self.adaptive_substeps {
            self.adaptive_substep_count(dt)
        } else {
            self.verlet_substeps.max(1) as usize
        };
        let sub_dt = dt / substeps as f64;

        for _ in 0..substeps {
            self.explicit_substep(sub_dt);
        }

        self.sync_colliders_after_verlet();
    }

    /// The adaptive substep count: the error-proxy model of the periapsis refinement (see the `step_via_explicit` comment).
    /// The return value is always ≥ `verlet_substeps` and ≤ 64.
    /// pub (A2): the convergence tests / evidence need to observe "how many substeps a given tolerance produces",
    /// and so does host-side diagnosis; it changes no behaviour.
    pub fn adaptive_substep_count(&self, dt: f64) -> usize {
        const MAX_ADAPTIVE_SUBSTEPS: usize = 64;
        let base = self.verlet_substeps.max(1) as usize;
        let Some(central) = self.central_body else {
            return base;
        };
        // Take the smallest central distance over all dynamic bodies (the periapsis is set by the nearest one).
        let r_eq = central.equatorial_radius;
        if r_eq <= 0.0 || !r_eq.is_finite() {
            return base;
        }
        let mut r_min = f64::INFINITY;
        for (_, b) in self.bodies.iter() {
            if !b.is_dynamic() {
                continue;
            }
            let r = b.translation().length();
            if r < r_min {
                r_min = r;
            }
        }
        if !r_min.is_finite() || r_min >= 2.0 * r_eq {
            return base; // apoapsis / no dynamic body: no refinement
        }
        // The per-step energy error magnitude (from the same source as the `OrbitIntegration` docs) + the order.
        let (base_err, order) = match self.orbit_integration {
            OrbitIntegration::Verlet => (1e-10, 2),
            OrbitIntegration::Yoshida4 | OrbitIntegration::Yoshida4Kahan => (1e-14, 4),
            OrbitIntegration::ForestRuth8 | OrbitIntegration::ForestRuth8Kahan => (1e-16, 8),
            OrbitIntegration::RapierForce => return base, // does not take the explicit path
        };
        // Periapsis gravitational magnification: the error grows as (r_eq/r)² (an approximation for r ≥ r_eq; r < r_eq is already
        // inside the body, where `celestial_acceleration` truncates by itself - only 2·r_eq ≥ r > 0 matters here).
        let err = base_err * (2.0 * r_eq / r_min).powi(2);
        let tolerance = if self.adaptive_tolerance > 0.0 && self.adaptive_tolerance.is_finite() {
            self.adaptive_tolerance
        } else {
            return base;
        };
        let dt_next = mps_formula::integrators::adaptive_step_size(dt, err, tolerance, order);
        // The controller produces a "desired whole-step dt". When dt_next < dt (the error exceeds tolerance),
        // splitting implements it: substeps = base / scale (scale<1 -> more substeps); a scale>1
        // does not magnify (the whole step already meets the tolerance, so splitting more is pure waste). Multiplying
        // base by scale directly meant that when the error exceeded tolerance a scale<1 pushed the substeps back to base - the refinement did nothing.
        let scale = if dt > 0.0 { dt_next / dt } else { 1.0 };
        let scaled = if scale < 1.0 {
            (base as f64 / scale).ceil() as usize
        } else {
            base
        };
        scaled.clamp(base, MAX_ADAPTIVE_SUBSTEPS)
    }

    /// Collider sync after the Verlet path finishes:
    /// rapier's `ColliderSet` does not follow rigid bodies on its own when the pipeline was not run.
    /// For a collider "attached to a rigid body" (`parent` non-empty) its world pose =
    /// `parent_body.position * pos_wrt_parent`; that chain is recomputed and written back here.
    fn sync_colliders_after_verlet(&mut self) {
        // P1.7: reuse the `scratch_collider_updates` buffer across steps, avoiding the per-step heap
        // allocation of `Vec::new()` + `collect()`. The elements are `(collider_handle, world_pose)`, written back in one go after.
        self.scratch_collider_updates.clear();
        // Snapshot (collider_handle, parent_handle, offset) first and write back after, to avoid simultaneous borrows.
        for (h, co) in self.colliders.iter() {
            if let Some(ph) = co.parent()
                && let Some(b) = self.bodies.get(ph)
            {
                let offset = co.position_wrt_parent().copied();
                let world = b.position() * offset.unwrap_or_default();
                self.scratch_collider_updates.push((h, world));
            }
        }
        for (handle, world) in self.scratch_collider_updates.drain(..) {
            if let Some(co) = self.colliders.get_mut(handle) {
                co.set_position(world);
            }
        }
    }

    /// Advance one body's orientation and angular velocity by `dt`.
    ///
    /// The explicit integration path never calls `pipeline.step`, so rapier never
    /// runs its own `integrate_forces_and_velocities` for these bodies. This is the
    /// replacement for the rotational half of that step, with the same semantics:
    ///
    /// 1. Angular damping uses rapier's implicit form `w /= 1 + dt * damping`.
    /// 2. An optional torque (the arena command ring's `AddTorque`) contributes
    ///    `I^-1 * torque * dt`, where `I^-1` is the body's world-space inverse
    ///    inertia tensor — the same quantity rapier's `add_torque` uses.
    /// 3. The orientation advances by `exp(w * dt) * rot`. The multiplication order
    ///    (pre-multiply) matches rapier's `Pose::append_rotation`, which treats the
    ///    angular velocity as world-space.
    ///
    /// A body with zero angular velocity and no torque is left untouched, so runs
    /// without spin stay bit-identical to the pre-fix behaviour.
    fn integrate_body_attitude(body: &mut RigidBody, torque: Option<Vector>, dt: f64) {
        let mut angvel = body.angvel();
        let damping = body.angular_damping();
        if damping > 0.0 {
            angvel *= 1.0 / (1.0 + damping * dt);
        }
        if let Some(torque) = torque {
            let inv_inertia = body.mass_properties().effective_world_inv_inertia;
            angvel += inv_inertia * torque * dt;
        }
        if angvel != body.angvel() {
            body.set_angvel(angvel, false);
        }
        if angvel.length_squared() > 0.0 {
            let rot = *body.rotation();
            body.set_rotation(Rotation::from_scaled_axis(angvel * dt) * rot, false);
        }
    }

    /// One explicit-integrator substep: advance every dynamic rigid body by dt with the integrator chosen by `orbit_integration`.
    fn explicit_substep(&mut self, dt: f64) {
        // H. Stage timing breakdown (env-gated, zero cost by default).
        // Enabled only with the environment variable `COSMOS_PROFILE=1`; each substep accumulates four stage durations into a
        // thread_local accumulator and prints a header on the first `explicit_substep` call.
        // Without that variable the whole block is short-circuited by the `if` and stripped by the compiler, affecting no numeric result or
        // semantics (honouring "the original method unchanged").
        macro_rules! profile_phase {
            ($name:expr, $body:block) => {{
                // OnceLock caches the env verdict: `std::env::var` allocates and makes a syscall on
                // every call, while `COSMOS_PROFILE` never changes during the process lifetime.
                // After the first evaluation the hot path is one atomic load.
                static PROFILE_ENABLED: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
                if *PROFILE_ENABLED
                    .get_or_init(|| std::env::var("COSMOS_PROFILE").as_deref() == Ok("1"))
                {
                    let _t0 = std::time::Instant::now();
                    let _r = $body;
                    crate::__cosmos_profile_record($name, _t0.elapsed());
                    _r
                } else {
                    $body
                }
            }};
        }

        // 1. Collect the dynamic-body snapshot (handle, pos, vel, mass) into the reusable buffer and
        //    fill each body's perturbation. P0.2: shares one hot path with `apply_forces`, so that the
        //    two cannot drift apart into separate implementations (which once made the gravity computed by mps-cosmos
        //    disagree with the gravity the explicit integrator read).
        profile_phase!("collect", {
            self.collect_dynamic_tasks();
        });

        // 2. Write the n-body source centre-of-mass positions + orientations into the reusable buffers (an O(1) lookup by arena index).
        profile_phase!("refresh", {
            self.refresh_n_body_sources();
        });

        // Root-frame probes also need celestial coordinates converted from each source's declared frame.
        self.prepare_root_celestials();
        // Construct this view from disjoint fields rather than through
        // `frame_position_context(&self)`: the acceleration context lives across
        // the parallel write-back below, while the other world buffers are
        // mutably borrowed there.
        let frame_aware = self.frames.is_active()
            || self.celestials.iter().any(|source| source.frame.is_some())
            || self
                .n_body_sources
                .iter()
                .any(|source| self.frames.state(source.handle).is_some());
        let frame_positions = frame_aware.then(|| crate::integrator::FramePositionContext {
            graph: self.frames.graph(),
            probe_frame: None,
            celestial: &self.scratch_celestial_force_positions,
            n_body: &self.scratch_n_body_force_positions,
        });

        // 3. Build the AccelContext shared by this substep (including the relativistic-correction branch switch).
        let ctx = crate::integrator::AccelContext {
            celestials: &self.celestials,
            n_body_sources: &self.n_body_sources,
            source_positions: &self.scratch_source_positions,
            source_rotations: &self.scratch_source_rotations,
            source_pos_gm: self.scratch_source_pos_gm.as_slice(),
            softening_sq: self.n_body_softening_sq,
            central_body: self.central_body,
            sun_position: self.sun_position,
            relativistic: self.relativistic_correction,
            has_irregular_sources: self.has_irregular_sources,
            nb_parallel: !frame_aware
                && crate::integrator::nb_parallel_for_workload(
                    self.scratch_tasks.len(),
                    self.n_body_sources.len(),
                ),
            ff_simd: !frame_aware && crate::integrator::ff_simd_enabled(),
            // Root-frame probes (non-framed bodies): they carry no frame, so `frame_origin` is zero -> `lift` is the identity
            // and the result is bit-identical to before. Framed bodies take the separate `advance_framed_bodies` branch.
            frame_origin: Offset::ZERO,
            frame_angular_velocity: Vector::ZERO,
            // Root-frame probes still require source coordinates converted from their declared frame.
            celestial_positions: Some(&self.scratch_celestial_local),
            frame_positions,
            // The optional solar-activity modulation of the drag density: `None` (the default)
            // makes this path bit-identical to the pre-space-weather engine.
            space_weather: self.space_weather,
            // The optional planet override of the drag density; `None` infers the planet from the
            // central body's name, exactly as before the setting existed.
            atmosphere_model: self.atmosphere_model,
        };

        // 3.5 Precompute each body's initial acceleration `a0 = total_acceleration(pos, vel, ...)` in parallel.
        // A body's a0 reads only the frozen snapshot `ctx` + its own (pos,vel,mass,handle,pert) scalars,
        // and **no other body's mutable state** - so per-body parallel evaluation is bit-identical to serial (it adds,
        // subtracts and reorders no floating-point operation). This is the most expensive single evaluation of the O(N·M) n-body
        // mutual attraction (exactly once per body for Verlet; the higher-order integrators re-evaluate at offset positions internally, but the first
        // evaluation is a0 and the rest runs serially in the original order outside the parallel precomputation, so the numbers do not change). On one thread
        // `par_iter` degenerates to sequential with no extra cost; many-body scenes are spread over cores by rayon automatically.
        // `mode` has to be fixed before the parallel block (the closure uses it to pick the integrator + whether to skip ho).
        let mode = self.orbit_integration;
        let n_tasks = self.scratch_tasks.len();
        // 3.5 Precompute each body's "initial acceleration" and "higher-order advance" (+ the Kahan advance) in parallel.
        // A body's evaluation depends only on the frozen snapshot `ctx` + its own (pos,vel,mass,handle,pert)
        // scalars (+ a **copy** of the Kahan accumulator), and reads **no other body's mutable state** -
        // so per-body parallel evaluation is bit-identical to serial (no floating-point operation is added, removed or reordered).
        // The most expensive O(N·M) n-body evaluations (Verlet's a0, the higher-order integrators' first evaluation + the offset-position
        // re-evaluation) all happen in parallel here; on one thread `par_iter` degenerates to sequential with no extra
        // cost, and many-body scenes are spread over cores by rayon. The serial loop only does "write the precomputed results back into the
        // body / Kahan state". The per-body accumulator in Kahan mode: on first appearance it is initialised from the body's current
        // pos/vel, and afterwards each step's parallel advance produces a new state that is written back (see 3.5 + the write-back section).
        // First make sure `kahan_state` is long enough and this task's slot is initialised, then copy the accumulator out into
        // `self.kahan_src_buf` (a buffer reused across substeps, pure Copy) for the parallel advance.
        // Reused rather than recreated per substep: zero heap allocation in steady state.
        //
        // Indexing convention: `kahan_src_buf` is filled and read by **task ordinal** (the index into `scratch_tasks`) -
        // `scratch_tasks` holds only dynamic bodies, whereas the rapier slot id (`into_raw_parts().0`)
        // contains the holes fixed bodies leave behind, and the two must not be mixed. The parallel advance used to index this
        // buffer by slot id, so with fixed bodies present it read another body's Kahan accumulator (a numeric error), and a slot id
        // ≥ n_tasks panicked out of bounds (a P1 regression, see mps-test `cosmos/world.rs`)
        // `kahan_src_buf_is_indexed_by_task_position_with_fixed_bodies`).
        self.kahan_src_buf.clear();
        self.kahan_src_buf.reserve(n_tasks);
        for &(h, p, v, _m, _pt) in &self.scratch_tasks {
            let idx = h.into_raw_parts().0 as usize;
            if idx >= self.kahan_state.len() {
                self.kahan_state.resize(idx + 1, None);
            }
            let need_kahan = matches!(
                mode,
                OrbitIntegration::Yoshida4Kahan | OrbitIntegration::ForestRuth8Kahan
            );
            if need_kahan && self.kahan_state[idx].is_none() {
                self.kahan_state[idx] = Some((
                    mps_formula::math::KahanVec3::new(crate::integrator::ffi_vec3_pub(p)),
                    mps_formula::math::KahanVec3::new(crate::integrator::ffi_vec3_pub(v)),
                ));
            }
            self.kahan_src_buf
                .push(self.kahan_state.get(idx).and_then(|s| *s));
        }
        // Reuse `self.advance_buf`: `clear()` first (keeping the capacity), then `par_extend` to
        // append the precomputed results in place, avoiding the per-substep `Vec::with_capacity` + `collect()`
        // heap allocation. rayon's `unzip` only handles 2-tuples, so this collects into a 3-tuple vec by hand.
        self.advance_buf.clear();
        profile_phase!("advance", {
            if n_tasks > 0 {
                self.scratch_tasks
                    .par_iter()
                    .with_min_len(16)
                    // Enumerated by task ordinal: `kahan_src_buf` is in `scratch_tasks` order
                    // (see the filling section above), so task i reads `kahan_src_buf[i]`.
                    // With all-dynamic dense ids the task ordinal == the rapier slot id, matching the old
                    // behaviour bit for bit; with fixed bodies or holes the slot id is no longer a valid index.
                    .enumerate()
                    .map(|(i, &(h, pos, vel, mass, perturb))| {
                        let a0 = crate::integrator::total_acceleration(
                            Position::from_vector(pos),
                            vel,
                            mass,
                            h,
                            &ctx,
                            perturb.as_ref(),
                        );
                        // Verlet mode uses only a0; the higher-order / Kahan advances are computed on demand, avoiding a redundant
                        // extra `total_acceleration` evaluation (same inputs as a0, pure waste).
                        let (ho, kaho) = if matches!(mode, OrbitIntegration::Verlet) {
                            (None, None)
                        } else {
                            // The higher-order advance is a pure function: it freezes v0 and evaluates accelerations only on the snapshot, bit-identical
                            // to the serial inlined call.
                            let ho = crate::integrator::advance_highorder(
                                mode, pos, vel, mass, h, perturb, &ctx, dt,
                            );
                            // The Kahan advance is a pure function: it uses the copied accumulator and does not reset the cross-step compensation,
                            // bit-identical to the serial `explicit_highorder_kahan_step`.
                            // The index is the task ordinal i (not the slot id): `kahan_src_buf[i]`.
                            let kaho = self.kahan_src_buf[i].map(|(kp, kv)| {
                                crate::integrator::advance_highorder_kahan(
                                    mode, pos, vel, kp, kv, mass, h, perturb, &ctx, dt,
                                )
                            });
                            (Some(ho), kaho)
                        };
                        (a0, ho, kaho)
                    })
                    .collect_into_vec(&mut self.advance_buf);
            }
        });
        // Synchronous endpoint evaluation for the Verlet n-body system. The initial
        // acceleration uses the substep-start snapshot above. Predict every body's
        // drift from that snapshot, expose all predicted source positions together,
        // then evaluate the endpoint kicks against that shared state.
        //
        // Framed bodies use a separate coordinate authority and are advanced below;
        // until their staged update can share this endpoint table, keep their existing
        // frame-aware path intact.
        let sync_verlet_endpoints = mode == OrbitIntegration::Verlet && !frame_aware;
        if sync_verlet_endpoints && n_tasks > 0 {
            let mut endpoint_positions =
                std::mem::take(&mut self.scratch_endpoint_source_positions);
            endpoint_positions.clear();
            endpoint_positions.extend_from_slice(&self.scratch_source_positions);
            let mut endpoint_pos_gm = std::mem::replace(
                &mut self.scratch_endpoint_source_pos_gm,
                AlignedPosGm::new(),
            );
            endpoint_pos_gm.clear();
            for &(position, gm) in self.scratch_source_pos_gm.as_slice() {
                endpoint_pos_gm.push((position, gm));
            }
            for (i, &(handle, pos, vel, mass, _perturb)) in self.scratch_tasks.iter().enumerate() {
                let a0 = self.advance_buf[i].0;
                let v_half = vel + a0 * (0.5 * dt);
                let mut r1 = pos + v_half * dt;
                if mass > 0.0
                    && let Some(force) = self
                        .arena_cmd_forces
                        .get(handle.into_raw_parts().0 as usize)
                        .copied()
                        .flatten()
                {
                    r1 += (force / mass) * (0.5 * dt * dt);
                }
                let slot = handle.into_raw_parts().0 as usize;
                if slot < endpoint_positions.len() {
                    endpoint_positions[slot] = r1;
                }
            }
            endpoint_pos_gm.clear();
            for source in &self.n_body_sources {
                let slot = source.handle.into_raw_parts().0 as usize;
                let position = endpoint_positions
                    .get(slot)
                    .copied()
                    .unwrap_or(Vector::ZERO);
                endpoint_pos_gm.push((position, source.gm));
            }
            {
                let endpoint_ctx = crate::integrator::AccelContext {
                    source_positions: &endpoint_positions,
                    source_pos_gm: endpoint_pos_gm.as_slice(),
                    ..ctx
                };
                for (i, &(handle, pos, vel, mass, perturb)) in self.scratch_tasks.iter().enumerate()
                {
                    let a0 = self.advance_buf[i].0;
                    let v_half = vel + a0 * (0.5 * dt);
                    let r1 = pos + v_half * dt;
                    let r_eval = if mass > 0.0
                        && let Some(force) = self
                            .arena_cmd_forces
                            .get(handle.into_raw_parts().0 as usize)
                            .copied()
                            .flatten()
                    {
                        r1 + (force / mass) * (0.5 * dt * dt)
                    } else {
                        r1
                    };
                    let a1 = crate::integrator::total_acceleration(
                        Position::from_vector(r_eval),
                        v_half,
                        mass,
                        handle,
                        &endpoint_ctx,
                        perturb.as_ref(),
                    );
                    let v1 = v_half + a1 * (0.5 * dt);
                    self.advance_buf[i].1 = Some((r1, v1));
                }
            }
            self.scratch_endpoint_source_positions = endpoint_positions;
            self.scratch_endpoint_source_pos_gm = endpoint_pos_gm;
        }
        // B2: parallelise the write-back loop. Split `self`'s several mutable fields and
        // `par_iter` over `scratch_tasks` to write back bodies / Kahan state concurrently.
        //
        // Soundness (why the unsafe is sound): each task corresponds to one unique dynamic rigid body
        // `handle`, and `bodies.get_mut(handle)` writes only that body; `kahan_idx` is derived from the handle, so
        // `kahan_state[kahan_idx]` is that body's exclusive accumulator slot. The write slots of the two mutable fields
        // **never overlap** between tasks, so the concurrent write-back has no data race and no aliasing - and is
        // **bit-identical** to serial (a body's final state depends only on its own precomputed result; the cross-body order is irrelevant).
        // rayon's `for_each` requires `Fn`, which cannot re-borrow a captured `&mut` field on every call
        // inside the closure; here raw pointers make the "non-overlapping mutable borrows" explicit, equivalent to "one lock per body"
        // but with zero cost. kahan_state was pre-grown to the largest idx in 3.5, so assigning here is direct (a concurrent
        // resize would be the data race, and that is avoided). `&ctx` / `advance_buf` / `scratch_tasks` /
        // `arena_cmd_forces` are all shared read-only.
        profile_phase!("writeback", {
            {
                let CosmosWorld {
                    bodies,
                    kahan_state,
                    arena_cmd_forces,
                    arena_cmd_torques,
                    scratch_tasks,
                    advance_buf,
                    ..
                } = self;
                // Downgrade the two mutable fields to raw pointer addresses (usize, hence `Send`/`Sync`) and
                // re-borrow them as `&mut` on demand inside the closure. The slots do not overlap, so concurrent dereference writes are safe.
                let bodies_addr = bodies as *mut rapier3d::dynamics::RigidBodySet as usize;
                let kahan_addr = kahan_state
                    as *mut Vec<
                        Option<(mps_formula::math::KahanVec3, mps_formula::math::KahanVec3)>,
                    > as usize;
                scratch_tasks
                    .par_iter()
                    .enumerate()
                    .with_min_len(16)
                    .for_each(|(i, &(handle, _pos, _vel, mass, perturbation))| {
                        // SAFETY: see above. `bodies_addr`/`kahan_addr` are the addresses of `self` fields,
                        // `self` is not borrowed elsewhere while this closure runs, and every task writes a unique slot.
                        let bodies =
                            unsafe { &mut *(bodies_addr as *mut rapier3d::dynamics::RigidBodySet) };
                        let kahan_state = unsafe {
                            &mut *(kahan_addr
                                as *mut Vec<
                                    Option<(
                                        mps_formula::math::KahanVec3,
                                        mps_formula::math::KahanVec3,
                                    )>,
                                >)
                        };
                        let kahan_idx = handle.into_raw_parts().0 as usize;
                        // The higher-order / Kahan advances were precomputed in parallel (see 3.5); they are taken directly, avoiding
                        // duplicate serial evaluation.
                        let (a0, ho, kahan) = &advance_buf[i];

                        let body = match bodies.get_mut(handle) {
                            Some(b) => b,
                            None => return,
                        };

                        // Linear write-back per integrator.
                        match mode {
                            OrbitIntegration::Verlet => {
                                if !sync_verlet_endpoints {
                                    let a0 = *a0;
                                    crate::integrator::verlet_step(
                                        body,
                                        a0,
                                        &ctx,
                                        mass,
                                        handle,
                                        perturbation,
                                        dt,
                                    );
                                } else {
                                    let (r1, v1) =
                                        ho.expect("Verlet endpoint advance should be ready");
                                    if !r1.x.is_finite()
                                        || !r1.y.is_finite()
                                        || !r1.z.is_finite()
                                        || !v1.x.is_finite()
                                        || !v1.y.is_finite()
                                        || !v1.z.is_finite()
                                    {
                                        return;
                                    }
                                    body.set_translation(r1, false);
                                    body.set_linvel(v1, false);
                                }
                            }
                            OrbitIntegration::Yoshida4 | OrbitIntegration::ForestRuth8 => {
                                #[allow(clippy::clone_on_copy)]
                                let (r1, v1) = ho
                                    .expect("high-order precomputation should be ready")
                                    .clone();
                                if !r1.x.is_finite()
                                    || !r1.y.is_finite()
                                    || !r1.z.is_finite()
                                    || !v1.x.is_finite()
                                    || !v1.y.is_finite()
                                    || !v1.z.is_finite()
                                {
                                    return;
                                }
                                body.set_translation(r1, false);
                                body.set_linvel(v1, false);
                            }
                            OrbitIntegration::Yoshida4Kahan
                            | OrbitIntegration::ForestRuth8Kahan => {
                                #[allow(clippy::clone_on_copy)]
                                let (r1, v1, kp, kv) =
                                    kahan.expect("Kahan precomputation should be ready").clone();
                                if !r1.x.is_finite()
                                    || !r1.y.is_finite()
                                    || !r1.z.is_finite()
                                    || !v1.x.is_finite()
                                    || !v1.y.is_finite()
                                    || !v1.z.is_finite()
                                {
                                    return;
                                }
                                // Write the new Kahan state produced by the parallel advance back into the world cache.
                                kahan_state[kahan_idx] = Some((kp, kv));
                                body.set_translation(r1, false);
                                body.set_linvel(v1, false);
                            }
                            OrbitIntegration::RapierForce => {
                                unreachable!("RapierForce does not take the explicit path")
                            }
                        }

                        // Arena command force (`AddForce`, explicit path): a semi-implicit
                        // Euler correction layered on the integrator (F is treated as constant within this substep).
                        if mass > 0.0 {
                            let f = arena_cmd_forces.get(kahan_idx).copied().flatten();
                            if let Some(f) = f {
                                let a_cmd = f / mass;
                                let dv = a_cmd * dt;
                                let v_now = body.linvel();
                                body.set_linvel(v_now + dv, false);
                                let r_now = body.translation();
                                body.set_translation(r_now + a_cmd * (0.5 * dt * dt), false);
                            }
                        }

                        // Attitude (orientation) integration — the explicit path never
                        // calls `pipeline.step`, so nothing else advances the body's
                        // orientation. Without this, `rotation` stays at its initial
                        // value for the whole run, which silently disables angular
                        // damping and every torque (tidal, arena `AddTorque`, ...).
                        let torque = arena_cmd_torques.get(kahan_idx).copied().flatten();
                        Self::integrate_body_attitude(body, torque, dt);
                    });
            }
        });

        // 4. Frame-scoped bodies: advanced with the **authoritative in-frame coordinates**.
        //    This must come after the whole block above: that one used the root-frame cached view, and the two body sets do not overlap
        //    (`collect_dynamic_tasks` already excluded framed bodies).
        self.advance_framed_bodies(dt);
        // 5. The orientation of rotating frames advances: it walks the same timeline as the rigid bodies, so a replay reproducing the dt
        //    sequence lines up bit for bit. A static frame is a no-op.
        self.frames.graph_mut().advance_rotations(dt);
    }

    /// Advance all framed bodies by one step.
    ///
    /// The only difference from the root-frame path is **where the coordinates come from**: here the authoritative in-frame ones in `FrameScope`
    /// are used, the force-law entrance lifts the probe back to the root frame (`AccelContext::frame_origin`), and the acceleration computed
    /// is then used back in-frame - a translation does not change displacement vectors, so this step is exact, not approximate.
    ///
    /// The results are written in two places:
    /// 1. the in-frame coordinates / velocity (the authoritative values, `FrameScope`);
    /// 2. `translation`/`linvel` (the root-frame cached view, what the arena / queries / the host read).
    ///
    /// With `frames.is_active() == false` the whole block short-circuits and no numeric value changes.
    fn advance_framed_bodies(&mut self, dt: f64) {
        if !self.frames.is_active() {
            return;
        }
        let mode = self.orbit_integration;
        // Only the three modes that "do not use the Kahan accumulator" are supported (`assign_frame` already rejected
        // the others at registration; this is a second guard: an unsupported mode leaves everything alone instead of faking it with root-frame coordinates).
        let supported = matches!(
            mode,
            OrbitIntegration::Verlet | OrbitIntegration::Yoshida4 | OrbitIntegration::ForestRuth8
        );
        if !supported {
            return;
        }

        let handles: Vec<_> = self.frames.framed_handles().to_vec();
        if handles.is_empty() {
            return;
        }

        // First pass: read-only snapshot -> compute each body's new in-frame coordinates / velocity. Nothing is written.
        let mut updates: Vec<(RigidBodyHandle, FrameId, Position, Vector)> =
            Vec::with_capacity(handles.len());
        // `prepare_frame_view` localises four tables (celestial sources / n-body positions / n-body SOA / the Sun)
        // into the probe frame. It used to be called inside the per-body loop, so a frame holding N bodies rebuilt
        // the same four tables N times per step. It is a pure function of the probe frame (nothing mutates during
        // this read-only pass), so remembering which frame the tables currently hold and recomputing only when the
        // next body lives in a different frame is exactly the old result: one build per step for the common
        // single-frame case, and still one build per frame (never per body) when several frames are in play.
        let mut view_frame: Option<FrameId> = None;
        for h in handles {
            let Some(state) = self.frames.state(h) else {
                continue;
            };
            if !self.bodies.get(h).is_some_and(|b| b.is_dynamic()) {
                continue;
            }
            // A missing frame / non-finite values are skipped instead of being computed with the wrong coordinates.
            if self.frames.graph().origin_in_root(state.frame()).is_err() {
                continue;
            }
            // The fictitious forces consume local r/v, so convert the frame's
            // parent-basis angular velocity before building the local context.
            let omega = self.frames.local_angular_velocity(state.frame());
            let mass = self.bodies.get(h).map_or(0.0, |b| b.mass());
            let perturbation = self.perturbation_for(h).copied();
            // All read-only borrows of `self` end here, so the view can be rebuilt for the probe frame.
            //
            // **All four tables are localised in one go** (celestial sources / n-body positions / n-body SOA / the Sun),
            // so `frame_origin` can be zero: the sources are already in this frame's coordinates, and subtracting again would be
            // double localisation (two orders of magnitude wrong outright at `1e26`).
            //
            // Hoisted out of the per-body loop: see `view_frame` above (built once per frame, not once per body).
            if view_frame != Some(state.frame()) {
                self.prepare_frame_view(state.frame());
                view_frame = Some(state.frame());
            }
            let frame_positions = self.frame_position_context(Some(state.frame()));
            let ctx = crate::integrator::AccelContext {
                celestials: &self.celestials,
                n_body_sources: &self.n_body_sources,
                source_positions: &self.scratch_source_positions_local,
                source_rotations: &self.scratch_source_rotations,
                source_pos_gm: self.scratch_source_pos_gm_local.as_slice(),
                softening_sq: self.n_body_softening_sq,
                central_body: self.central_body,
                sun_position: self.scratch_sun_local,
                relativistic: self.relativistic_correction,
                has_irregular_sources: self.has_irregular_sources,
                nb_parallel: false,
                ff_simd: false,
                // The sources are already in this frame's coordinates (see above), so this must be zero.
                frame_origin: Offset::ZERO,
                frame_angular_velocity: omega,
                celestial_positions: Some(&self.scratch_celestial_local),
                frame_positions,
                // Same slot as the root-frame path above: one world setting, both integrators.
                space_weather: self.space_weather,
                atmosphere_model: self.atmosphere_model,
            };
            let a0 = crate::integrator::total_acceleration(
                state.position(),
                state.velocity,
                mass,
                h,
                &ctx,
                perturbation.as_ref(),
            );
            let (r1, v1) = match mode {
                OrbitIntegration::Verlet => crate::integrator::verlet_advance(
                    state.position(),
                    state.velocity,
                    a0,
                    mass,
                    h,
                    &ctx,
                    perturbation.as_ref(),
                    dt,
                ),
                OrbitIntegration::Yoshida4 | OrbitIntegration::ForestRuth8 => {
                    let (r, v) = crate::integrator::advance_highorder(
                        mode,
                        state.position().to_vector(),
                        state.velocity,
                        mass,
                        h,
                        perturbation,
                        &ctx,
                        dt,
                    );
                    (Position::from_vector(r), v)
                }
                OrbitIntegration::Yoshida4Kahan | OrbitIntegration::ForestRuth8Kahan => {
                    unreachable!("assign_frame already rejects *Kahan modes")
                }
                OrbitIntegration::RapierForce => {
                    unreachable!("assign_frame already rejects RapierForce")
                }
            };
            updates.push((h, state.frame(), r1, v1));
        }

        // Second pass: write back. The in-frame coordinates are authoritative; `translation`/`linvel` are their root-frame projection.
        //
        // `root_velocity` applies every static basis change, the endpoint's
        // parent-basis angular transport and origin velocity, and finally the
        // root orientation. Only the position is needed for `translation`.
        for (h, _frame, r1, v1) in updates {
            let slot = h.into_raw_parts().0 as usize;
            // Arena command force (`AddForce` / `AddForceAtPoint`), applied exactly like the root path
            // (`explicit_substep`): a semi-implicit Euler correction layered on top of the integrator, with `F`
            // treated as constant within this step. This path used to read only `arena_cmd_torques`, so an arena
            // force on an in-frame body was drained, cached and then never consumed - the body simply ignored it,
            // while the same body in the root frame accelerated.
            //
            // It is applied to the **in-frame** state, not to `translation` / `linvel`: those two are the cached
            // root-frame view, rebuilt from the in-frame values a few lines below, so a correction written there
            // would be overwritten at once and lost on the next step. A translation does not change a
            // displacement vector, so `a` is the same in both frames.
            let (mut r1, mut v1) = (r1, v1);
            let mass = self.bodies.get(h).map_or(0.0, |b| b.mass());
            if mass > 0.0
                && let Some(force) = self.arena_cmd_forces.get(slot).copied().flatten()
            {
                let a_cmd = force / mass;
                v1 += a_cmd * dt;
                r1 = Position::from_vector(r1.to_vector() + a_cmd * (0.5 * dt * dt));
            }

            if !r1.is_finite() || !v1.x.is_finite() || !v1.y.is_finite() || !v1.z.is_finite() {
                continue;
            }

            let Some(state) = self.frames.state(h) else {
                continue;
            };
            let frame = state.frame();
            let Ok(root) = self.frames.graph().position_in_root(frame, r1) else {
                continue;
            };
            let next = FrameLocalState::from_anchored(Anchored::new(frame, r1), v1);
            let v_root = self.frames.root_velocity(next);
            if !root.is_finite()
                || !v_root.x.is_finite()
                || !v_root.y.is_finite()
                || !v_root.z.is_finite()
            {
                continue;
            }

            self.frames.set_local_position(h, r1);
            self.frames.set_velocity(h, v1);
            let torque = self.arena_cmd_torques.get(slot).copied().flatten();
            if let Some(b) = self.bodies.get_mut(h) {
                b.set_translation(root.to_vector(), false);
                b.set_linvel(v_root, false);
                // A frame-scoped body's own angular velocity is frame-local (the framed
                // path never feeds it back into the root frame), so the attitude is
                // advanced in place. An arena `AddTorque` still applies: command slots
                // are keyed by body slot, not by frame.
                Self::integrate_body_attitude(b, torque, dt);
            }
        }
    }

    /// Collect the dynamic rigid-body snapshot `(handle, pos, vel, mass, perturbation)` into
    /// `scratch_tasks` (reused across frames, avoiding `vec!` allocations). At the same time the arena index is used to write
    /// each body's `perturbations` configuration in place into `task.4`, avoiding the conflict of a mutable borrow of
    /// `self.scratch_tasks` together with an immutable borrow of `self.perturbations`.
    ///
    /// Shared by [`Self::explicit_substep`] (the Verlet integrator) and [`Self::apply_forces`]
    /// (the RapierForce path).
    ///
    /// **§1 optimisation (removing the per-substep Vec reallocation)**: the old implementation did `self.scratch_tasks =
    /// collected` every substep, reassigning the reusable buffer to a brand-new `Vec`, which cost 2 heap allocations per frame per substep +
    /// 1 drop and broke the A1/A2 "zero heap allocation in steady state" goal outright. It now works as follows:
    /// - the `scratch_handles` reusable buffer collects the dynamic-body handles with `clear()` + `par_extend`;
    /// - the `scratch_tasks` reusable buffer does `clear()` (keeping the capacity) + `par_extend` to append the snapshot in place,
    ///   creating no temporary `Vec` and reassigning nothing. In steady state, once both buffers' capacities settle with the working set, there is no allocation at all.
    fn collect_dynamic_tasks(&mut self) {
        self.scratch_handles.clear();
        // The dynamic body count settles while the working set is built in the first frame and stops growing afterwards; reserve up front to avoid the
        // incremental growth that scattered pushes trigger.
        let n_dynamic_hint = self.bodies.len();
        self.scratch_handles.reserve(n_dynamic_hint);
        self.scratch_tasks.clear();
        self.scratch_tasks.reserve(n_dynamic_hint);
        // B1: each body's read-only snapshot goes into its own slot. Collect the dynamic-body handles serially first (cheap,
        // `RigidBodySet::iter` is available), then `par_extend` over the handles to take the translation/
        // linvel/mass snapshots in parallel (reading `bodies.get` is an `&self` shared read and `RigidBodySet` is
        // `Sync`, so it is safe across threads) - the genuinely expensive part of the snapshot is parallelised. The order is preserved by the handle collection,
        // each body writes only its own slot with no aliasing, and the result is bit-identical to serial (identical content, only the evaluation is concurrent).
        // Reuse `scratch_handles`: each substep does `clear()` + `extend` (a std iterator reuses the capacity and
        // only grows when it is too small, so no Vec is created per substep).
        self.scratch_handles.extend(
            self.bodies
                .iter()
                .filter(|(_, b)| b.is_dynamic())
                // Frame scopes: a framed body's authoritative coordinates live in `self.frames` and are
                // advanced separately by `advance_framed_bodies`; they must be excluded here, otherwise the same
                // body would be integrated twice (once with the root-frame cached view, once with the in-frame coordinates).
                // Without a frame `is_framed` is always false, so the result is bit-identical to before.
                .filter(|(h, _)| !self.frames.is_framed(*h))
                // Flight controllers: `FlightController::step` already advanced the body's
                // translation / velocity / attitude and applied its own gravity, so integrating
                // the same body here would apply the world's gravity a second time. The controller
                // is the only writer of a body it flies, exactly like the frame scope above.
                // Without a controller the table lookup misses, so the result is bit-identical
                // to before.
                .filter(|(h, _)| !Self::has_flight_controller(&self.flight_controllers, *h))
                .map(|(h, _)| h),
        );
        // Reuse `scratch_tasks`: `par_extend` in place (a rayon parallel iterator), creating no temporary
        // Vec and reassigning nothing.
        self.scratch_tasks
            .par_extend(self.scratch_handles.par_iter().map(|&h| {
                let b = self
                    .bodies
                    .get(h)
                    .expect("handle came from bodies.iter, so it must exist");
                (h, b.translation(), b.linvel(), b.mass(), None)
            }));
        // Fill each body's perturbation (Copy). First do a separate linear scan over perturbations (aligned with
        // scratch_tasks by arena index), then write in place into task.4, avoiding
        // the borrow conflict of "immutably borrowing self.perturbations inside an iter_mut borrow".
        for task in self.scratch_tasks.iter_mut() {
            let idx = task.0.into_raw_parts().0 as usize;
            let p = self
                .perturbations
                .get(idx)
                .and_then(|c| c.as_ref())
                .copied();
            task.4 = p;
        }
    }

    /// Write the n-body source centre-of-mass positions + orientations into the reusable buffers (an O(1) lookup by arena index).
    /// Each source's `gm` is also recomputed from `body.mass()`, and for an irregular source every
    /// `MassPoint.gm` is scaled in proportion (the geometry stays as it is, only the mass follows the rigid body).
    ///
    /// Shared by [`Self::explicit_substep`] (the Verlet integrator) and [`Self::apply_forces`]
    /// (the RapierForce path) - P0.2: the two used to be inlined separately, and a one-sided update drift showed up
    /// (the inlined version in explicit_substep skipped the empty-source fast path while the old apply_forces
    /// still used the empty-source `gm=0` branch, so under the RapierForce path a newly added source's gm did not
    /// follow its mass and the gravity disagreed with the explicit integrator).
    fn refresh_n_body_sources(&mut self) {
        // P2.15: avoid the previous `clear() + resize(n, ZERO/IDENTITY)` which
        // zeroed the entire buffer every frame. We instead:
        //   1. `truncate(buf_len)` — drops the tail when the arena shrank
        //      (drop happens in-place, no alloc; remaining slots retain last
        //      frame's values which are about to be overwritten below).
        //   2. `resize_with(buf_len, default)` — grows only when the arena
        //      grew (zeroes just the *new* tail, not the whole buffer).
        //   3. The `idx < scratch.len()` guard at the write site already covers
        //      removed-source slots — those slots keep their old value but the
        //      source's `gm` was just set to 0 in this same iteration, so the
        //      stale position data is never read (downstream `celestial_*` /
        //      `n_body_*` multiply by `gm`).
        // `buf_len` is the arena *slot extent* (max slot index + 1, see
        // `arena_slot_extent`), NOT `bodies.len()`: `Arena::remove` leaves a
        // tombstone, so after any removal a surviving body's slot index can be
        // >= `len()`, and the hot path reads these buffers with
        // `get_unchecked(src_idx)` — sizing to `len()` would be an OOB read.
        let buf_len = crate::integrator::arena_slot_extent(&self.bodies);
        // Sized by arena *capacity* (max slot + 1), not occupied `len()`: after a
        // body removal a surviving slot index can be >= `len()`, and the hot path
        // below reads these buffers with `get_unchecked(src_idx)`.
        self.scratch_source_positions.truncate(buf_len);
        if self.scratch_source_positions.len() < buf_len {
            self.scratch_source_positions
                .resize_with(buf_len, || Vector::ZERO);
        }
        self.scratch_source_rotations.truncate(buf_len);
        if self.scratch_source_rotations.len() < buf_len {
            self.scratch_source_rotations
                .resize_with(buf_len, || Rotation::IDENTITY);
        }
        // B1: the sources are fully independent (each writes its own idx slot and only reads bodies). Split into two parallel passes:
        //   Pass 1 - `par_iter_mut` refreshes each source's `gm` and the `points` scaling (splitting
        //     `self`'s mutable borrow: `bodies` is read-only + `n_body_sources` is writable, and they do not alias).
        //   Pass 2 - read each source rigid body's translation/rotation in parallel, collect `(idx,pos,rot)`,
        //     then write back into `scratch_source_*` serially (the idx is unique, the write is cheap, and it is bit-identical to serial).
        {
            let CosmosWorld {
                bodies,
                n_body_sources,
                ..
            } = self;
            n_body_sources.par_iter_mut().for_each(|s| {
                let Some(b) = bodies.get(s.handle) else {
                    // The source rigid body was removed: zero the gravity parameters (the point masses' gm included), keeping the position/orientation as a placeholder
                    s.gm = 0.0;
                    for mp in &mut s.points {
                        mp.gm = 0.0;
                    }
                    return;
                };
                // A fixed rigid body's `mass()` is always 0 (rapier's definition of a fixed body), so overwriting the gm registered at
                // registration time with it would zero the gravity of a "fixed body as the gravity source centre" (a star) -> planets feel no force and never orbit.
                // So gm is only refreshed when the rigid body really carries mass; otherwise the registered value is kept.
                let mass = b.mass();
                if mass <= 0.0 {
                    return;
                }
                let new_gm = gm_from_mass(mass);
                // An irregular source: scale every MassPoint.gm by the new mass / the original gm (the geometry stays
                // as it is, only the mass follows the rigid body).
                if !s.points.is_empty() && s.gm > 0.0 {
                    let scale = new_gm / s.gm;
                    if (scale - 1.0).abs() > 1e-12 {
                        for mp in &mut s.points {
                            mp.gm *= scale;
                        }
                    }
                }
                s.gm = new_gm;
            });
        }
        // Pass 2: take each source rigid body's world pose in parallel and write it serially into its own idx slot; at the same time build
        // the SOA table `scratch_source_pos_gm` (in `n_body_sources` order) for the all-monopole
        // hot path to read as one contiguous table (better cache locality). The idx is unique and the write is cheap.
        self.scratch_source_pos_gm.clear();
        self.scratch_source_pos_gm
            .reserve(self.n_body_sources.len());
        let snaps: Vec<(usize, Vector, Rotation, f64)> = self
            .n_body_sources
            .par_iter()
            .map(|s| {
                let idx = s.handle.into_raw_parts().0 as usize;
                match self.bodies.get(s.handle) {
                    // A removed source (gm already zeroed): a placeholder zero pose; downstream multiplies by gm=0 and does not read it, so it is equivalent.
                    None => (idx, Vector::ZERO, Rotation::IDENTITY, 0.0),
                    Some(b) => (idx, b.translation(), *b.rotation(), s.gm),
                }
            })
            .collect();
        for (idx, p, r, gm) in snaps {
            if idx < self.scratch_source_positions.len() {
                self.scratch_source_positions[idx] = p;
                self.scratch_source_rotations[idx] = r;
            }
            self.scratch_source_pos_gm.push((p, gm));
        }
        // Aggregate "is there an irregular mass distribution source": only a source with `points` and `near_field_threshold > 0`
        // counts. It is used for the whole-decision short-circuit of the near-field O(P) branch in `total_acceleration`
        // (numerically inert: that branch could not fire when it is false anyway). A pure read-only aggregation with no extra allocation.
        let has_irregular = self
            .n_body_sources
            .iter()
            .any(|s| !s.points.is_empty() && s.near_field_threshold() > 0.0 && s.gm > 0.0);
        self.has_irregular_sources = has_irregular;
    }

    /// Do one force injection based on the dynamic-body list already built in `scratch_tasks` + the
    /// `scratch_source_positions` / `scratch_source_rotations` snapshots. The caller **must** have called
    /// [`Self::collect_dynamic_tasks`] and [`Self::refresh_n_body_sources`] first, otherwise
    /// `scratch_tasks` is empty (first time) / stale (out of step with the body count).
    ///
    /// It does not reset user_force - the caller is responsible for reset_forces first (rapier does not clear what
    /// the previous round's `add_force` accumulated, see the rapier docs).
    ///
    /// P1.12 / L3: the force-injection body of the original `apply_forces`, kept as a separate method so that
    /// `step_via_rapier_force` can insert the "reset exactly the dynamic bodies listed in scratch_tasks"
    /// step between reset_forces and the force injection without calling collect_dynamic_tasks again.
    ///
    /// Multi-threading: the per-body total force reads only frozen snapshots (`scratch_tasks`, the source pose snapshots,
    /// `celestials` / `n_body_sources` / `central_body` / `sun_position`), and the write-back
    /// lands only in that body's own force / torque accumulator slots - so per-body parallelism (`with_min_len(16)`, the same as
    /// the advance / write-back sections of the explicit path) is **bit-identical** to serial: not one
    /// floating-point operation in a body's computation sequence changes, and the cross-body `add_force` write slots do not overlap and are order-independent. The one place that needs
    /// to read `bodies`, the tidal spin sampling, is moved up into the serial preparation section (tides are off by default, so in the common configuration
    /// that whole section degenerates into one `any()` decision).
    fn inject_forces_from_collected_tasks(&mut self, dt: f64) {
        let n_tasks = self.scratch_tasks.len();
        if n_tasks == 0 {
            return;
        }
        self.prepare_root_celestials();

        // Tides (Hut 1981) need each body's angular velocity. The parallel stage only does
        // `get_mut` write-backs on `bodies` (raw-pointer mode, see below), which cannot run concurrently with shared reads - so under "tides required"
        // the spin sampling is moved up into the serial preparation section. The bodies are only
        // really traversed when an enable_tidal perturbation exists; off by default -> this is one O(N) `any()` decision.
        let need_tidal = self.central_body.is_some()
            && self.scratch_tasks.iter().any(|(_, _, _, _, pt)| {
                pt.as_ref()
                    .is_some_and(|c| c.enable_tidal && c.tidal_radius > 0.0)
            });
        let tidal_spins: Vec<Vector> = if need_tidal {
            self.scratch_tasks
                .iter()
                .map(|&(handle, _, _, _, _)| {
                    self.bodies
                        .get(handle)
                        .map(|b| {
                            let av = b.angvel();
                            Vector::new(av.x, av.y, av.z)
                        })
                        .unwrap_or(Vector::ZERO)
                })
                .collect()
        } else {
            Vec::new()
        };

        {
            let CosmosWorld {
                celestials,
                scratch_celestial_local,
                scratch_celestial_force_positions,
                n_body_sources,
                scratch_n_body_force_positions,
                scratch_source_positions,
                scratch_source_rotations,
                n_body_softening_sq,
                central_body,
                sun_position,
                space_weather,
                atmosphere_model,
                bodies,
                scratch_tasks,
                frames,
                ..
            } = self;
            // Read-only fields become shared references / Copy scalars (safe to share across threads: the
            // advance section of the explicit path already shares `AccelContext` with rayon workers in the same shape).
            let celestials: &[crate::gravity::CelestialSource] = celestials;
            let celestial_positions: &[Option<Vector>] = scratch_celestial_local;
            let n_body_sources: &[crate::gravity::NBodySource] = n_body_sources;
            let frame_aware = frames.is_active()
                || celestials.iter().any(|source| source.frame.is_some())
                || n_body_sources
                    .iter()
                    .any(|source| frames.state(source.handle).is_some());
            let frame_positions = frame_aware.then(|| crate::integrator::FramePositionContext {
                graph: frames.graph(),
                probe_frame: None,
                celestial: scratch_celestial_force_positions,
                n_body: scratch_n_body_force_positions,
            });
            let scratch_source_positions: &[Vector] = scratch_source_positions;
            let scratch_source_rotations: &[Rotation] = scratch_source_rotations;
            let softening_sq = *n_body_softening_sq;
            let sun_position = *sun_position;
            let central_body = *central_body;
            // The world's optional solar-activity modulation of the drag density: the explicit
            // integrator path reads this same slot through `AccelContext::space_weather`, so the
            // two paths are always modulated together or (by default) not at all.
            let space_weather = *space_weather;
            // The optional planet override of the same density. `None` (the default) infers the
            // planet from the central body's name; the explicit integrator path reads this same
            // slot through `AccelContext::atmosphere_model`, so the two paths can never select
            // different atmospheres.
            let atmosphere_model = *atmosphere_model;
            // Downgrade the only mutable field to a raw pointer address (usize, hence `Send`/`Sync`) and
            // re-borrow it as `&mut` on demand inside the closure. The slots do not overlap, so concurrent dereference writes are safe.
            let bodies_addr = std::ptr::from_mut(&mut *bodies) as usize;
            scratch_tasks
                .par_iter()
                .enumerate()
                .with_min_len(16)
                .for_each(|(i, &(handle, pos, vel, mass, perturbation))| {
                    let mut total_force = Vector::ZERO;
                    // The body's coordinates are lowered only once here; every force law below receives a displacement
                    // ( P0).
                    let probe = Position::from_vector(pos);
                    // Tidal spin torque accumulation (Hut 1981), computed inside the perturbation block and applied below together with the force.
                    let mut tidal_torque_vec = Vector::ZERO;

                    // Celestial gravity: acceleration × mass. The relative displacement is formed here ( P0),
                    // and the force laws themselves receive only an `Offset`.
                    for (index, (src, &local)) in
                        celestials.iter().zip(celestial_positions).enumerate()
                    {
                        let delta = if let Some(frame_positions) = frame_positions {
                            let Some(endpoint) =
                                frame_positions.celestial.get(index).copied().flatten()
                            else {
                                continue;
                            };
                            let Some(delta) = frame_positions.offset_to_probe(probe, endpoint)
                            else {
                                continue;
                            };
                            delta
                        } else {
                            let Some(local) = local else { continue };
                            src.offset_to_prelocalized(probe, local)
                        };
                        let accel = celestial_acceleration(delta, src);
                        total_force += accel * mass;
                    }

                    // n-body mutual attraction: the source position/orientation is taken by direct slice indexing, skipping the empty-source fast path and closure virtual calls.
                    // Irregular mass distribution branch: in the near field (dist ≤ src.near_field_threshold()) with a source that has points,
                    // it sums Σ G·mᵢ·dᵢ/|dᵢ|³, using the source orientation to map local_offset into world coordinates - that is the physical
                    // path of the directional pull of a non-spherical body. Far field / no points -> a single monopole.
                    if !n_body_sources.is_empty() {
                        let exclude = handle.into_raw_parts().0 as usize;
                        let mut acc_nb = Vector::ZERO;
                        // The same optimisation as `integrator::total_acceleration`: the source snapshot is sized to `bodies.len()`,
                        // so the indices are always in bounds and `get_unchecked` removes the per-source per-body `Option` +
                        // `unwrap_or` branch; the near-field irregular branch (sources with `points`) is lifted out of the main monopole
                        // loop, so the main path no longer tests `!src.points.is_empty()`.
                        debug_assert!(scratch_source_positions.len() >= n_body_sources.len());
                        for (source_index, src) in n_body_sources.iter().enumerate() {
                            let src_idx = src.handle.into_raw_parts().0 as usize;
                            if src_idx == exclude || src.gm <= 0.0 {
                                continue;
                            }
                            let r_j = unsafe { *scratch_source_positions.get_unchecked(src_idx) };
                            let d = if let Some(frame_positions) = frame_positions {
                                let Some(endpoint) =
                                    frame_positions.n_body.get(source_index).copied().flatten()
                                else {
                                    continue;
                                };
                                let Some(probe_from_source) =
                                    frame_positions.offset_to_probe(probe, endpoint)
                                else {
                                    continue;
                                };
                                -probe_from_source
                            } else {
                                Offset::between(Position::from_vector(r_j), probe)
                            };
                            let dist_sq = d.length_squared() + softening_sq;
                            if dist_sq < 1.0 {
                                continue;
                            }
                            let dist = dist_sq.sqrt();
                            let near_threshold = src.near_field_threshold();
                            if !src.points.is_empty()
                                && near_threshold > 0.0
                                && dist <= near_threshold
                            {
                                let rot =
                                    unsafe { *scratch_source_rotations.get_unchecked(src_idx) };
                                for mp in &src.points {
                                    if mp.gm <= 0.0 {
                                        continue;
                                    }
                                    let point = Offset::rotated(mp.local_offset, rot);
                                    let d_i = d + point;
                                    let dist_sq_i = d_i.length_squared() + softening_sq;
                                    if dist_sq_i < 1.0 {
                                        continue;
                                    }
                                    let dist_i = dist_sq_i.sqrt();
                                    acc_nb += d_i.to_vector() * (mp.gm / (dist_sq_i * dist_i));
                                }
                            } else {
                                acc_nb += d.to_vector() * (src.gm / (dist_sq * dist));
                            }
                        }
                        total_force += acc_nb * mass;
                    }

                    // Environmental perturbations
                    if let Some(cfg) = perturbation {
                        if cfg.enable_drag
                            && let Some(central) = central_body
                            && let Some(relative) = crate::gravity::central_offset(
                                probe,
                                central,
                                celestials,
                                Some(celestial_positions),
                                Offset::ZERO,
                            )
                        {
                            let altitude = relative.length() - central.equatorial_radius;
                            let density =
                                crate::perturbation::atmosphere_density_at_model_planet_with(
                                    central,
                                    altitude,
                                    atmosphere_model,
                                    space_weather,
                                );
                            if density > 0.0 {
                                let atmosphere_vel =
                                    angular_velocity_of(central).cross3(relative.to_vector());
                                if let Some(f) = atmospheric_drag_force(
                                    vel,
                                    atmosphere_vel,
                                    density,
                                    cfg.drag_coefficient,
                                    cfg.area,
                                    mass,
                                ) {
                                    total_force += f;
                                }
                            }
                        }
                        let eclipse = if cfg.enable_eclipse
                            && ((cfg.enable_solar && cfg.optical_area > 0.0)
                                || (cfg.enable_solar_wind && cfg.solar_wind_area > 0.0))
                        {
                            central_body
                                .filter(|central| central.equatorial_radius > 0.0)
                                .and_then(|central| {
                                    crate::gravity::central_offset(
                                        probe,
                                        central,
                                        celestials,
                                        Some(celestial_positions),
                                        Offset::ZERO,
                                    )
                                    .map(|body_from_center| {
                                        let sun_from_center =
                                            body_from_center.to_vector() - (pos - sun_position);
                                        crate::perturbation::eclipse_attenuation(
                                            body_from_center.to_vector(),
                                            sun_from_center,
                                            central.equatorial_radius,
                                            mps_formula::celestial_data::SUN_EQ_RADIUS,
                                        )
                                    })
                                })
                        } else {
                            None
                        };
                        if cfg.enable_solar && cfg.optical_area > 0.0 {
                            let sun_to_body = pos - sun_position;
                            let r = sun_to_body.length();
                            let sun_dir = if r > 1e-9 {
                                -sun_to_body / r
                            } else {
                                Vector::ZERO
                            };
                            let mut f = solar_pressure_force(
                                sun_to_body,
                                sun_dir,
                                cfg.optical_area,
                                cfg.reflectivity,
                                AU,
                            );
                            // Eclipse (shadow-cone) attenuation is shared with solar wind and uses positions relative to the localized center;
                            // off by default -> the existing radiation-pressure output is unaffected (the original method unchanged).
                            if let Some(att) = eclipse {
                                f *= att;
                            }
                            total_force += f;
                        }
                        // Solar-wind dynamic pressure: it reuses the same "Sun -> object" geometric direction as radiation pressure.
                        if cfg.enable_solar_wind && cfg.solar_wind_area > 0.0 {
                            let sun_to_body = pos - sun_position;
                            if let Some(f) = solar_wind_pressure_force(
                                sun_to_body,
                                vel,
                                cfg.solar_wind_proton_density,
                                cfg.solar_wind_speed,
                                cfg.solar_wind_area,
                            ) {
                                let mut f = f;
                                // Eclipse (shadow-cone) attenuation shares the same center-relative geometry as radiation pressure.
                                if let Some(att) = eclipse {
                                    f *= att;
                                }
                                total_force += f;
                            }
                        }
                        // Chandrasekhar dynamical friction: the gravitational wake of the background medium, opposite to the velocity.
                        if cfg.enable_dynamical_friction
                            && cfg.friction_background_density > 0.0
                            && let Some(f) = dynamical_friction_force(
                                mass,
                                cfg.friction_background_density,
                                vel,
                                cfg.friction_coulomb_log,
                            )
                        {
                            total_force += f;
                        }
                        // The Hut (1981) equilibrium-tide despinning torque: off by default -> the existing output is bit-identical.
                        // It is computed only when enabled and central_body is set as the tidal companion; the torque is applied below, injected together with the force.
                        // The spin was sampled serially before the parallel stage (see `tidal_spins`).
                        if cfg.enable_tidal
                            && cfg.tidal_radius > 0.0
                            && let Some(central) = central_body
                        {
                            let spin = tidal_spins.get(i).copied().unwrap_or(Vector::ZERO);
                            tidal_torque_vec = crate::perturbation::tidal_torque(
                                pos,
                                vel,
                                spin,
                                central.gm,
                                central.equatorial_radius,
                                cfg.tidal_radius,
                                cfg.love_number_k2,
                                cfg.tidal_q,
                            );
                        }
                    }

                    if !total_force.x.is_finite()
                        || !total_force.y.is_finite()
                        || !total_force.z.is_finite()
                        || !tidal_torque_vec.x.is_finite()
                        || !tidal_torque_vec.y.is_finite()
                        || !tidal_torque_vec.z.is_finite()
                    {
                        return;
                    }

                    // SAFETY: see above. `bodies_addr` is the address of a `self` field, and while this closure runs
                    // `self`'s other fields are only shared-read; each task only `get_mut`s its own handle
                    // -> the write slots do not overlap at all.
                    let bodies =
                        unsafe { &mut *(bodies_addr as *mut rapier3d::dynamics::RigidBodySet) };
                    if let Some(body) = bodies.get_mut(handle) {
                        if total_force != Vector::ZERO {
                            body.add_force(total_force, true);
                        }
                        // Tidal torque (Hut 1981): apply_torque_impulse applies the angular impulse directly = torque × dt.
                        if tidal_torque_vec != Vector::ZERO {
                            body.apply_torque_impulse(tidal_torque_vec * dt, true);
                        }
                    }
                });
        }
    }

    #[allow(dead_code)]
    fn perturbation_for(&self, handle: RigidBodyHandle) -> Option<&PerturbationConfig> {
        let idx = handle.into_raw_parts().0 as usize;
        self.perturbations.get(idx).and_then(|c| c.as_ref())
    }
}

impl Clone for CosmosWorld {
    /// Deep-copy the whole physical state. `PhysicsPipeline` does not implement `Clone` - it is a stateless
    /// working object (it rebuilds its temporary structures inside every `step`), so cloning restores it with `::new()`.
    fn clone(&self) -> Self {
        // The radio sub-world (with Java-owned handles) is not copied by clone: the clone has no radio.
        Self {
            pipeline: PhysicsPipeline::new(),
            gravity: self.gravity,
            integration_parameters: self.integration_parameters,
            islands: self.islands.clone(),
            broad_phase: self.broad_phase.clone(),
            narrow_phase: self.narrow_phase.clone(),
            bodies: self.bodies.clone(),
            colliders: self.colliders.clone(),
            impulse_joints: self.impulse_joints.clone(),
            multibody_joints: self.multibody_joints.clone(),
            ccd_solver: self.ccd_solver.clone(),
            upstream_soft_bodies: self.upstream_soft_bodies.clone(),
            celestials: self.celestials.clone(),
            n_body_sources: self.n_body_sources.clone(),
            n_body_softening_sq: self.n_body_softening_sq,
            central_body: self.central_body,
            perturbations: self.perturbations.clone(),
            sun_position: self.sun_position,
            orbit_integration: self.orbit_integration,
            verlet_substeps: self.verlet_substeps,
            adaptive_substeps: self.adaptive_substeps,
            adaptive_tolerance: self.adaptive_tolerance,
            relativistic_correction: self.relativistic_correction,
            kahan_state: self.kahan_state.clone(),
            // Scratch buffers are per-frame working memory, so the clone starts empty (reuse begins from its first frame).
            scratch_tasks: Vec::new(),
            scratch_handles: Vec::new(),
            scratch_source_positions: Vec::new(),
            scratch_endpoint_source_positions: Vec::new(),
            scratch_source_pos_gm: AlignedPosGm::new(),
            scratch_endpoint_source_pos_gm: AlignedPosGm::new(),
            scratch_source_rotations: Vec::new(),
            scratch_source_positions_local: Vec::new(),
            scratch_source_pos_gm_local: AlignedPosGm::new(),
            scratch_celestial_local: Vec::new(),
            scratch_celestial_force_positions: Vec::new(),
            scratch_n_body_force_positions: Vec::new(),
            scratch_sun_local: Vector::ZERO,
            scratch_collider_updates: Vec::new(),
            kahan_src_buf: Vec::new(),
            advance_buf: Vec::new(),
            has_irregular_sources: false,
            shared_arena: None,
            arena_idx_map: Vec::new(),
            arena_idx_map_body_count: 0,
            arena_cmd_forces: Vec::new(),
            arena_cmd_torques: Vec::new(),
            // A deep copy is the *same* scene with the *same* handles, so its
            // controllers stay attached to the same bodies.
            flight_controllers: self.flight_controllers.clone(),
            // The snapshot buffer is per-step working memory, so the clone starts empty (like the
            // other scratch buffers above).
            scratch_flight_snapshots: Vec::new(),
            // `radio` is dropped below (it is per-process runtime state), so the archive mirror of
            // its node table is dropped with it.
            radio_nodes: Vec::new(),
            radio: None,
            // A deep copy is the *same* scene, so it keeps the Sun the scene was configured for
            // (space weather is a scene parameter, not per-body runtime state, unlike `radio`).
            space_weather: self.space_weather,
            atmosphere_model: self.atmosphere_model,
            // A deep copy keeps the frame graph and the in-frame state: the clone has an identical rigid-body set, so the in-frame coordinates
            // remain valid (unlike `clone_shallow`, where the bodies are dropped).
            frames: self.frames.clone(),
            timestamp_micros: self.timestamp_micros,
            // The domain registry is deep-copied together with its cache: a domain being unloaded must still be unloaded in the clone,
            // otherwise the clone would quietly start integrating the frozen bodies again.
            domains: self.domains.clone(),
        }
    }
}

/// Approximate the atmosphere's inertial-frame velocity `ω × r` from the body's spin rate and position.
/// A cross product is used here; `^` is also a cross-product alias in nalgebra, but an explicit implementation is clearer.
fn angular_velocity_of(body: &mps_formula::celestial_data::CelestialBody) -> Vector {
    // Simplification: assume the spin axis is along +z and the rate is rotation_rate.
    // A real model can be refined later; this is enough to give the direction of the equatorial atmosphere velocity.
    Vector::new(0.0, 0.0, body.rotation_rate)
}

// An explicit ω × r implementation, to avoid relying on the readability of nalgebra's `^` operator.
trait CrossR {
    fn cross3(self, other: Vector) -> Vector;
}
impl CrossR for Vector {
    fn cross3(self, o: Vector) -> Vector {
        Vector::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }
}

/// `a0..a2` of a drained arena command as a rapier vector.
fn vec3(value: [f64; 3]) -> Vector {
    Vector::new(value[0], value[1], value[2])
}

/// Decode an `(x, y, z, w)` quaternion from the command ring and require it to
/// be unit-length.
///
/// Normalising instead would silently accept the protocol-v2 axis-angle form of
/// command 8 and turn it into an unrelated orientation, so anything outside
/// [`QUAT_NORM_TOLERANCE`] is rejected.
fn unit_quat(value: [f64; 4]) -> Result<Rotation, &'static str> {
    let norm_sq =
        value[0] * value[0] + value[1] * value[1] + value[2] * value[2] + value[3] * value[3];
    if !norm_sq.is_finite() || (norm_sq.sqrt() - 1.0).abs() > QUAT_NORM_TOLERANCE {
        return Err(
            "cosmos arena quaternion must be unit-length (axis-angle vectors use command 13); \
             the command was not applied",
        );
    }
    Ok(Rotation::from_xyzw(value[0], value[1], value[2], value[3]))
}

/// Count one rejected arena command and remember the first rejection of the step.
///
/// The error slot carries one message, so only the first rejection names a
/// reason; the arena counter (and `cosmos_world_get_shared_arena_rejected_commands`)
/// covers the rest.
fn reject_command(
    arena: &SharedArena,
    first_rejection: &mut Option<(u32, &'static str)>,
    code: u32,
    message: &'static str,
) {
    arena.note_rejected_command();
    if first_rejection.is_none() {
        *first_rejection = Some((code, message));
    }
}

/// Accumulate one drained force or torque into a per-body cache.
///
/// Keyed by the rapier slot id (`handle.into_raw_parts().0`), which is what the
/// explicit integrator reads; keying it by the arena index made writer and
/// reader disagree as soon as a body had been removed.
fn cache_force(cache: &mut Vec<Option<Vector>>, handle: RigidBodyHandle, value: Vector) {
    let key = handle.into_raw_parts().0 as usize;
    if key >= cache.len() {
        cache.resize_with(key + 1, || None);
    }
    let existing = cache[key].unwrap_or(Vector::ZERO);
    cache[key] = Some(existing + value);
}
