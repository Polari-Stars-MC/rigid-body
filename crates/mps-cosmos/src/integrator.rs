//! The orbital integrator - it takes the advance driven by celestial gravity + n-body mutual attraction out of rapier's force-injection
//! path and integrates it independently with velocity-Verlet (leapfrog) substeps.
//!
//! ## Why it is separate
//!
//! rapier's `add_force` path is semi-implicit Euler (`v += a·dt` then `x += v·dt`),
//! which accumulates phase error over long arcs in a conservative field like orbital mechanics: one LEO lap at a 1 s step drifts hundreds of kilometres.
//! velocity-Verlet is a second-order symplectic integrator with bounded energy and phase error converging as `dt²`, which suits orbits.
//!
//! ## Division of labour with rapier
//!
//! - orbital integration (this module): position and linear velocity advance through explicit Verlet, bypassing rapier's force laws.
//! - rapier's `step`: only collision detection, constraint solving and orientation / angular-velocity integration. For that the bodies get
//!   `gravity_scale=0` and no `user_force` is injected; this module writes back directly before and after the step.
//!   `translation`/`linvel`.
//!
//! The conservative order above is not the order of a full perturbed system.
//! In Verlet, drag/radiation acceleration is evaluated at the substep start and
//! endpoint, with velocity-dependent terms using the half-step velocity; root,
//! unframed n-body endpoint forces see one shared drifted source snapshot. When
//! any source uses frame-local state, or for framed probes, source positions and
//! orientations remain frozen at the substep start. Yoshida/Forest-Ruth
//! reevaluate position-dependent acceleration at composition stages, but freeze
//! the original velocity for drag and Coriolis; centrifugal acceleration follows
//! each stage position. Consequently the advertised conservative-force order is
//! not an accuracy claim for dissipative or rotating-frame integrations.

use crate::frames::{FrameGraph, FrameId};
use crate::gravity::{CelestialSource, NBodySource, celestial_acceleration};
use crate::offset::{Offset, Position};
use rapier3d::prelude::{RigidBody, RigidBodyHandle, RigidBodySet, Rotation, Vector};
use rayon::prelude::*;

/// E (cache friendliness): a cross-platform-safe software prefetch "read-only" hint.
/// A pure run-time hint that **changes no number or semantics** (honouring "the original method is unchanged") - a prefetch only affects the CPU cache,
/// never the result and never the order of floating-point operations. Stable Rust has no cross-platform prefetch API:
/// on x86_64 the `core::arch` `_mm_prefetch(_, _MM_HINT_T0)` is used (this repository's main target platform);
/// on other architectures it compiles to a no-op. The call site already guarantees the pointer comes from an in-bounds `source_pos_gm`,
/// so the unsafe `_mm_prefetch` is sound.
#[inline(always)]
fn prefetch_source(ptr: *const (Vector, f64)) {
    #[cfg(target_arch = "x86_64")]
    unsafe {
        use std::arch::x86_64::_MM_HINT_T0;
        use std::arch::x86_64::_mm_prefetch;
        _mm_prefetch(ptr as *const i8, _MM_HINT_T0);
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        let _ = ptr;
    }
}

/// All the "environment context" needed to evaluate one body's acceleration - the shared read-only data among the former 11 parameters of
/// `total_acceleration` that is unrelated to the body being pushed, bundled so that inside a Verlet substep the
/// `accel_fn` closures of several bodies can share one copy by reference instead of cloning it per body.
///
/// `handle` / `mass` / `perturbation` are per-body and are still passed as function parameters,
/// never in the ctx. `source_positions` and `source_rotations` are the positions and orientations of the n-body sources, snapshotted once at
/// the start of the substep, unchanged within it and shared by all bodies. `relativistic` controls
/// the 1PN/2PN corrections of the central body's gravity.
#[derive(Clone, Copy)]
pub struct AccelContext<'a> {
    pub celestials: &'a [CelestialSource],
    pub n_body_sources: &'a [NBodySource],
    pub source_positions: &'a [Vector],
    pub source_rotations: &'a [Rotation],
    /// The compact SOA table (same order as `n_body_sources`, `(source world pose, gm)`). Only when
    /// `!has_irregular_sources` (all monopole) does the hot loop read it instead of looking up `source_positions[src_idx]` + `src.gm`
    /// per source, improving cache locality. The order is exactly that of
    /// `n_body_sources` -> the accumulation order is unchanged -> **numerically inert (bit-identical)**.
    pub source_pos_gm: &'a [(Vector, f64)],
    pub softening_sq: f64,
    pub central_body: Option<&'a mps_formula::celestial_data::CelestialBody>,
    pub sun_position: Vector,
    pub relativistic: crate::world::RelativisticCorrection,
    /// Whether any n-body source has an "irregular mass distribution" (with `points` and
    /// `near_field_threshold > 0`). When `false` the hot loop skips the near-field O(P) branch test
    /// for every source (the common all-monopole path); numerically inert - that branch could not fire
    /// when it is `false` anyway.
    pub has_irregular_sources: bool,
    /// Switch for the inner M parallel reduction of mutual attraction (route D). The production path evaluates it during the
    /// construction of `AccelContext` via the workload-based routing of [`nb_parallel_for_workload`] plus the `COSMOS_NB_PARALLEL`
    /// environment override (once per substep / per construction, instead of reading the env on every
    /// `total_acceleration` call). Routing only affects performance: the parallel reduction is bit-identical to the serial main path.
    pub nb_parallel: bool,
    /// Switch for the 4-way bit-identical SIMD far field (route F). **True by default since P1 (2026-08-20)**:
    /// not setting `COSMOS_FARFIELD_SIMD` takes the SIMD far field (bit-identical to the serial main path, proven by the lock-down
    /// tests) and speeds up every mode; setting `COSMOS_FARFIELD_SIMD=0` falls back to the serial main path (debugging).
    /// It is evaluated during `AccelContext` construction (see `ff_simd_enabled`).
    pub ff_simd: bool,
    /// Displacement of the probe's frame origin in the **root frame**.
    ///
    /// Defaults to `Offset::ZERO`: the probe coordinates are root-frame coordinates, bit-identical to before the change
    /// (the `is_zero` short-circuit performs no subtraction).
    ///
    /// When it is non-zero the probe is in **in-frame coordinates**, while the `celestial` / `n_body` sources and `sun_position`
    /// hold root-frame coordinates. Both have to land in the same coordinate system before subtracting, and there is only one right direction:
    /// **bring the sources down into the frame** (`localize`), never lift the probe to the root frame.
    ///
    /// Why the direction cannot be reversed - in a planet frame at `1e26 m` the probe is a small `7e6 m`; lifting it to the root frame
    /// gives `1e26 + 7e6 == 1e26` (the ulp at that magnitude is `2.2e10 m`), and subtracting the source position then gives 0
    /// so gravity simply disappears. Bringing the source down instead is `1e26 - 1e26 = 0` (the source sits at the frame origin) minus `7e6`,
    /// small quantities throughout. This is the same arithmetic reasoning as
    /// "go through the nearest common ancestor, not around the root".
    ///
    pub frame_origin: Offset,
    /// Angular velocity of the probe's frame (measured in the frame, rad/s). Zero = no rotation.
    ///
    /// When non-zero, [`Self::rotational_inertial`] yields the Coriolis + centrifugal terms - they are **fictitious forces**,
    /// added **after** the force laws' acceleration evaluation and never mixed into the `celestial_*` / `n_body_*` sequences.
    /// Mixing them in breaks the layering (the centrifugal term depends on the absolute `r`, while force laws only take displacements).
    ///
    /// See .
    pub frame_angular_velocity: Vector,
    /// Celestial sources' **localized coordinate table** (same order as `celestials`,
    /// expressed in the probe's frame).
    ///
    /// Outer `Option`: `Some` means the table exists, so [`celestial_segment`] uses it
    /// instead of `src.position` for the subtraction — the NCA convention, where the
    /// world side lowers every source into the probe's frame and the force law only
    /// performs one subtraction. `None` means "no table at all": the root-frame path
    /// through `frame_origin`, bit-identical to the pre-NCA behaviour.
    ///
    /// Inner `Option` (one entry per source): `None` marks a source that cannot be
    /// localized for this probe (typically a different root, where `position_in`
    /// returns `DifferentRoot`). Only that entry falls back to the root-frame path;
    /// the rest of the table stays usable. The table length always equals
    /// `celestials.len()`, and a short table degrades the same way.
    ///
    /// Why NCA is mandatory: at `1e26` the ulp is `1.6e10 m`, so a star-to-planet
    /// distance of `1.5e11 m` keeps only one significant digit when the subtraction is
    /// done around the root, and the gravitational direction comes out wrong.
    pub celestial_positions: Option<&'a [Option<Vector>]>,
    /// Frame-aware source positions, when at least one source or probe uses a frame.
    /// The source arrays are parallel to `celestials` and `n_body_sources`; `None` in
    /// an entry means its coordinate could not be represented in the probe's frame.
    /// Keeping the original frame-tagged endpoints lets this path form a relative
    /// displacement with `FrameGraph::separation` before rounding to one `f64` vector.
    pub frame_positions: Option<FramePositionContext<'a>>,
    /// The optional solar-activity (F10.7) modulation the drag term applies to the
    /// atmospheric density, see [`crate::perturbation::SpaceWeather`].
    ///
    /// `None` - the value every scene has until the host calls
    /// `CosmosWorld::set_space_weather` - makes the drag path bit-for-bit identical to
    /// the density the engine produced before space weather existed (the modulation is
    /// then never evaluated at all, not multiplied by 1.0). The `RapierForce` injection
    /// path reads the same world slot, so both paths are modulated together or not at all.
    pub space_weather: Option<crate::perturbation::SpaceWeather>,
    /// The optional **planet override** the drag term resolves its atmospheric
    /// profile from, see [`CosmosWorld::set_atmosphere_model`].
    ///
    /// `None` - the value every scene has until the host calls
    /// `CosmosWorld::set_atmosphere_model` - means "infer the planet from the
    /// central body's name", which is exactly the selector's own default and
    /// bit-for-bit the density the engine produced before the setting existed.
    /// Because the injection path reads the same world slot, both paths fly the
    /// same atmosphere whichever way the slot is set.
    ///
    /// [`CosmosWorld::set_atmosphere_model`]: crate::world::CosmosWorld::set_atmosphere_model
    pub atmosphere_model: Option<mps_formula::spaceflight::AtmosphereModel>,
}

/// One source coordinate in its authoritative coordinate system. `frame: None`
/// means the coordinate is in the host's root/world system.
#[derive(Clone, Copy, Debug)]
pub struct FramePosition {
    pub frame: Option<FrameId>,
    pub position: Position,
}

/// Frame data needed to form force displacements directly from their endpoints.
#[derive(Clone, Copy)]
pub struct FramePositionContext<'a> {
    pub graph: &'a FrameGraph,
    /// `None` means the probe coordinate is in the host root/world system.
    pub probe_frame: Option<FrameId>,
    pub celestial: &'a [Option<FramePosition>],
    pub n_body: &'a [Option<FramePosition>],
}

impl FramePositionContext<'_> {
    /// Displacement from a source to the probe, expressed in the probe's basis.
    pub fn offset_to_probe(&self, probe: Position, source: FramePosition) -> Option<Offset> {
        let graph = self.graph;
        match (self.probe_frame, source.frame) {
            (None, None) => Some(Offset::between(probe, source.position)),
            (Some(probe_frame), Some(source_frame)) => {
                // The pair query enforces the graph's precision budget and uses
                // the integer sector path where available. For the actual force
                // vector, localize only the source into the probe frame first;
                // this keeps ordinary translated frames on the same small-scale
                // arithmetic path as before while retaining sector residuals.
                let exact = graph
                    .separation(probe_frame, probe, source_frame, source.position)
                    .ok()?;
                let nca = graph.nearest_common_ancestor(probe_frame, source_frame)?;
                if Self::sector_on_path(graph, probe_frame, nca)?
                    || Self::sector_on_path(graph, source_frame, nca)?
                {
                    if nca == probe_frame {
                        return Some(exact);
                    }
                    let nca_rotation = graph.rotation_in_root(nca).ok()?;
                    let probe_rotation = graph.rotation_in_root(probe_frame).ok()?;
                    return Some(Offset::from_vector(
                        probe_rotation.inverse() * (nca_rotation * exact.to_vector()),
                    ));
                }
                let source_local = graph
                    .position_in(probe_frame, source.position, source_frame)
                    .ok()?;
                Some(Offset::between(probe, source_local))
            }
            (Some(probe_frame), None) => {
                let root = graph.root_of(probe_frame).ok()?;
                graph
                    .separation(probe_frame, probe, root, source.position)
                    .ok()?;
                let source_local = graph.position_in(probe_frame, source.position, root).ok()?;
                Some(Offset::between(probe, source_local))
            }
            (None, Some(source_frame)) => {
                // An unframed probe has no root tag. A framed source is
                // comparable to it only when the graph has one coordinate root;
                // with several roots there is no principled choice of origin.
                if graph.root_count() != 1 {
                    return None;
                }
                let root = graph.root_of(source_frame).ok()?;
                let probe_in_root_frame = graph.position_from_root(root, probe).ok()?;
                graph
                    .separation(root, probe_in_root_frame, source_frame, source.position)
                    .ok()?;
                let source_root = graph.position_in_root(source_frame, source.position).ok()?;
                Some(Offset::between(probe, source_root))
            }
        }
    }

    fn sector_on_path(graph: &FrameGraph, mut frame: FrameId, ancestor: FrameId) -> Option<bool> {
        while frame != ancestor {
            let current = graph.frame(frame)?;
            if current.sector().is_some() {
                return Some(true);
            }
            frame = current.parent()?;
        }
        Some(false)
    }

    /// Rotate a world-basis vector (such as an irregular source's body-local
    /// mass-point offset after applying the body's world rotation) into the probe basis.
    pub fn world_vector_to_probe(&self, vector: Vector) -> Option<Vector> {
        match self.probe_frame {
            Some(frame) => Some(self.graph.rotation_in_root(frame).ok()?.inverse() * vector),
            None => Some(vector),
        }
    }
}

impl AccelContext<'_> {
    /// Bring **root-frame** coordinates down into this frame (source coordinates are lowered into the probe's system with it).
    ///
    /// With a zero `frame_origin` it returns the input unchanged, bit-identical to before the change.
    #[inline]
    pub fn localize(&self, root_point: Position) -> Position {
        if self.frame_origin.is_zero() {
            root_point
        } else {
            root_point - self.frame_origin
        }
    }

    /// The `Vector` version of [`Self::localize`].
    #[inline]
    pub fn localize_vector(&self, root_point: Vector) -> Vector {
        self.localize(Position::from_vector(root_point)).to_vector()
    }

    /// The fictitious forces of a rotating frame (Coriolis + centrifugal). A non-rotating frame returns `Vector::ZERO`.
    ///
    /// The caller **adds** it on top of the result of [`total_acceleration`] - it never enters the force-law sequence.
    #[inline]
    pub fn rotational_inertial(&self, r_frame: Vector, v_frame: Vector) -> Vector {
        crate::frame_scope::rotational_inertial_acceleration(
            self.frame_angular_velocity,
            r_frame,
            v_frame,
        )
    }
}

/// Evaluation of the environment override for the inner M parallel reduction of mutual attraction (`COSMOS_NB_PARALLEL`, route D).
/// Called during `AccelContext` construction (once per substep) so that `total_acceleration` does not do a syscall-level
/// env::var on every call.
///
/// **Since P2 (2026-09) the default is workload-aware routing** (see [`nb_parallel_for_workload`]):
/// with `COSMOS_NB_PARALLEL` unset, whether the inner parallelism is enabled is decided by (N bodies, M sources);
/// `COSMOS_NB_PARALLEL=1` forces it on (debugging / benchmarks) and `=0` forces it off (debugging).
/// Routing only affects performance - the inner reduction is bit-identical to the serial main path (a strict left fold in source order),
/// so no routing combination changes a single value. Historically this switch was env-gated and off by default.
#[inline]
pub fn nb_parallel_for_workload(n_bodies: usize, n_sources: usize) -> bool {
    match std::env::var("COSMOS_NB_PARALLEL").as_deref() {
        Ok("1") => true,  // forced on (debugging / benchmarks)
        Ok("0") => false, // forced off (debugging)
        // Workload-aware default routing: the outer "parallel over bodies" (the advance stage's `with_min_len(16)`) does not
        // saturate the cores while N ≤ OUTER_SATURATION - so if M ≥ 8 there, the inner ordered M reduction tops up
        // the parallelism (plan §H CASE 1: a few massive bodies + a huge number of sources); when N is large the outer layer already occupies
        // the cores, and inner parallelism would only oversubscribe the rayon pool, so it stays serial.
        _ => n_sources >= NB_PARALLEL_MIN_SOURCES && n_bodies <= NB_PARALLEL_MAX_OUTER_BODIES,
    }
}

// Lower bound on the source count for the inner M parallel reduction (the same value as `M_PARALLEL_MIN` inside
// `n_body_acceleration_reduce`: below it the rayon start-up cost is not worth it). Kept private: a pure routing
// heuristic parameter that need not appear in the cbindgen-exported cosmos.h.
const NB_PARALLEL_MIN_SOURCES: usize = 8;
// Body count at which the outer per-body parallelism counts as saturated: above it the outer `par_iter` feeds the thread
// pool well enough and the inner M reduction is no longer enabled (avoiding nested-parallelism oversubscription).
const NB_PARALLEL_MAX_OUTER_BODIES: usize = 64;

/// One-time evaluation of the 4-way bit-identical SIMD far-field switch (route F). Evaluated at construction; the lock-down
/// tests construct two independent contexts (differing only in the `ff_simd` field) and compare them, instead of flipping the env midway.
///
/// **P1 (2026-08-20): the SIMD far field became the default path** - with `COSMOS_FARFIELD_SIMD` unset it is on by
/// default (bit-identical to the serial main path, proven by the lock-down tests) and directly speeds up every mode (all-monopole far field).
/// Only an explicit `COSMOS_FARFIELD_SIMD=0` falls back to the serial main path (for debugging). Historically
/// this switch was env-gated and off by default; it has been flipped to on by default.
#[inline]
pub fn ff_simd_enabled() -> bool {
    match std::env::var("COSMOS_FARFIELD_SIMD").as_deref() {
        Ok("0") => false, // explicit fallback to the serial main path (debugging)
        _ => true,        // SIMD on by default (unset, or set to "1")
    }
}

/// Orientation fallback for the near-field branch of irregular mass distributions: when a source rigid body was removed or the snapshot table does not cover an
/// arena index, this IDENTITY is used (equivalent, in that branch's near-field state, to the source not rotating).
pub const DEFAULT_ROT: Rotation = Rotation::IDENTITY;

/// Total acceleration of one body (celestial gravity + n-body + environmental perturbations); returns an acceleration (m/s²).
///
/// `probe` is a [`Position`]: the acceleration entrance takes a coordinate, but **every segment** forms a relative displacement
/// with `Offset::between` before computing a force ([ P0]). This is the only coordinate entrance of the acceleration
/// stage, and no path inside the function body feeds a coordinate to a force law.
///
/// One place converts "force" to "acceleration" uniformly: the drag / radiation-pressure `*_force` helpers return N, divided by `mass`.
/// Shared environment data goes through [`AccelContext`]; the per-body `handle` / `mass` / `perturbation`
/// are still passed by value or reference.
///
/// [ P0]: ../../../devlog/CHANGE_LOG.md
#[inline]
pub fn total_acceleration(
    probe: Position,
    velocity: Vector,
    mass: f64,
    handle: RigidBodyHandle,
    ctx: &AccelContext,
    perturbation: Option<&crate::world::PerturbationConfig>,
) -> Vector {
    let AccelContext {
        n_body_sources,
        source_positions,
        source_rotations,
        source_pos_gm,
        softening_sq,
        has_irregular_sources,
        ..
    } = *ctx;
    // Frame scopes: `probe` is in **the probe's own coordinate system**; the celestial / n-body
    // sources and the Sun's position are in root-frame coordinates, lowered into the same system by `celestial_segment` / `n_body_*` /
    // `add_perturbation_segment` with `ctx.localize`.
    // The direction cannot be reversed: lifting the probe to the root frame wipes the displacement out to 0 at large scales (see the `frame_origin` docs).
    let mut acc = celestial_segment(probe, velocity, ctx);

    // n-body mutual attraction (a function of position, skipping itself)
    // Factored into a `contrib(src_seq, src)` closure: one source's incremental contribution to `acc_nb`, completely independent of
    // the other sources (a pure function of position, with no cross-source floating-point work) - which is the key to route D (B3, inner M ordered
    // parallel reduction) being bit-identical: parallelism only computes "each source's contribution independently", while the reduction itself
    // is still a single left fold `((a+b)+c)+...` strictly in source order, so the result does not depend on rayon scheduling.
    if !n_body_sources.is_empty() {
        // D (B3) inner M parallel reduction / F (C2 revived, bit-identical SIMD):
        //   - D: `ctx.nb_parallel=true` -> compute each source's contribution in parallel, then a single-threaded left fold in source order
        //    (workload-aware default routing + env override, see `nb_parallel_for_workload`).
        //   - F: the 4-way SIMD far field, **on by default** (setting `COSMOS_FARFIELD_SIMD=0` falls back to serial,
        //     P1 2026-08-20) and bit-identical to the serial main path (proven by lock-down).
        // The two are independent and composable (both on gives outer parallelism with an inner SIMD loop); enabling one alone makes A/B comparison easy.
        let acc_nb = if ctx.nb_parallel && ctx.frame_positions.is_none() {
            n_body_acceleration_reduce(probe, handle, ctx)
        } else if ctx.ff_simd && ctx.frame_positions.is_none() {
            // F (C2 revived, bit-identical SIMD): pack each source's term 4 ways (scalar sqrt plus
            // lane-wise mul/div, then extract lane by lane in source order and left-fold), which is bit-identical to the per-source scalar loop
            // below.
            far_field_monopole_simd(probe, handle, ctx)
        } else {
            // The serial main path: bit-identical to the historical version.
            let mut acc_nb = Vector::ZERO;
            let mut seq = 0usize;
            for src in n_body_sources {
                // E (cache friendliness): software-prefetch the next source's SOA slot to hide main-memory latency.
                // A pure hint that changes no number or semantics (honouring "the original method is unchanged"). `prefetch_read_data` has no
                // cross-platform API in stable Rust, so x86_64's `_mm_prefetch` is used (this repository's main target
                // platform); on other architectures it compiles to a no-op. The same origin as A3 (same values, same order) -> numerically inert, bit-identical.
                if !has_irregular_sources && seq + 1 < source_pos_gm.len() {
                    let next: *const (Vector, f64) =
                        unsafe { source_pos_gm.get_unchecked(seq + 1) };
                    prefetch_source(next);
                }
                // Far-field monopole mutual attraction: scalar accumulation over the sources.
                //
                // Note: C1/C2 (per-body 3D + 4-way `f64x4` SIMD) was evaluated to reduce the number of `sqrt` calls on
                // this path. But micro-benchmarks showed that with AVX enabled in a local build
                // `wide::f64x4::sqrt` takes the `sqrt_m256d` path, which differs from the scalar `f64::sqrt`
                // (`sqrtsd`) by 1 ULP, violating the "original method unchanged / bit-identical" hard constraint. So the SIMD
                // far field was not adopted and the original scalar loop was kept (bit-identical to the historical version). See
                let (r_j, gm) = if !has_irregular_sources {
                    // A3: with all monopole, the compact SOA table `(pos, gm)` replaces the per-source lookup
                    // `source_positions[src_idx]` + `src.gm` for better cache locality; both give the same values
                    // and the accumulation order is unchanged -> numerically inert (bit-identical).
                    let (p, g) = unsafe { *source_pos_gm.get_unchecked(seq) };
                    (p, g)
                } else {
                    let src_idx = src.handle.into_raw_parts().0 as usize;
                    let p = unsafe { *source_positions.get_unchecked(src_idx) };
                    (p, src.gm)
                };
                let exclude = handle.into_raw_parts().0 as usize;
                if src.handle.into_raw_parts().0 as usize == exclude || gm <= 0.0 {
                    seq += 1;
                    continue;
                }
                // Frame scopes: the source is in root-frame coordinates while the probe may be in its own frame.
                // Lower the source, never lift the probe. A zero `frame_origin` short-circuits, bit-identically.
                let d = if let Some(frames) = ctx.frame_positions {
                    let Some(source) = frames.n_body.get(seq).copied().flatten() else {
                        seq += 1;
                        continue;
                    };
                    let Some(d) = frames.offset_to_probe(probe, source) else {
                        seq += 1;
                        continue;
                    };
                    -d
                } else {
                    let r_j = ctx.localize_vector(r_j);
                    Offset::between(Position::from_vector(r_j), probe)
                };
                let dist_sq = d.length_squared() + softening_sq;
                if dist_sq < 1.0 {
                    seq += 1;
                    continue;
                }
                let dist = dist_sq.sqrt();
                // The near-field irregular-mass-distribution branch (non-spherical bodies with `points`) is very rare, so it is pulled out of the main
                // mutual-attraction loop: the main path computes monopoles only, avoiding one `!src.points.is_empty()` + `near_field_threshold()`
                // test per source per body; sources with points get their own O(P) small loop
                // afterwards. The physical semantics are unchanged.
                // When `has_irregular_sources == false` (the common all-monopole path) the whole near-field test is
                // meaningless - an equivalent short-circuit that changes no value.
                let near_threshold = src.near_field_threshold();
                if has_irregular_sources
                    && !src.points.is_empty()
                    && near_threshold > 0.0
                    && dist <= near_threshold
                {
                    let rot = unsafe {
                        *source_rotations.get_unchecked(src.handle.into_raw_parts().0 as usize)
                    };
                    for mp in &src.points {
                        if mp.gm <= 0.0 {
                            continue;
                        }
                        let point = Offset::rotated(mp.local_offset, rot).to_vector();
                        let point = if let Some(frames) = ctx.frame_positions {
                            let Some(point) = frames.world_vector_to_probe(point) else {
                                continue;
                            };
                            point
                        } else {
                            point
                        };
                        let d_i = d + Offset::from_vector(point);
                        let dist_sq_i = d_i.length_squared() + softening_sq;
                        if dist_sq_i < 1.0 {
                            continue;
                        }
                        let dist_i = dist_sq_i.sqrt();
                        acc_nb += d_i.to_vector() * (mp.gm / (dist_sq_i * dist_i));
                    }
                } else {
                    acc_nb += d.to_vector() * (gm / (dist_sq * dist));
                }
                seq += 1;
            }
            acc_nb
        };
        acc += acc_nb;
    }

    // Environmental perturbations (drag depends on velocity, radiation pressure on position); force -> acceleration. Added term by term into `acc`
    // (no in-block pre-summing), keeping exactly the same accumulation sequence as the serial main path.
    add_perturbation_segment(&mut acc, probe, velocity, mass, ctx, perturbation);

    acc
}

/// The "celestial gravity segment" of `total_acceleration` (including the central body's post-Newtonian corrections).
///
/// Accumulated from `Vector::ZERO` term by term in source order - word-for-word identical to the celestial segment's addition sequence in
/// the historical serial version of `total_acceleration`. Extracted as its own segment function so that the parallel composition of `accel_routable`
/// can reorder it as "celestial segment -> one n-body sum -> perturbation segment" (bit-identical to serial).
#[inline]
fn celestial_segment(probe: Position, velocity: Vector, ctx: &AccelContext<'_>) -> Vector {
    let AccelContext {
        celestials,
        central_body,
        relativistic,
        ..
    } = *ctx;
    let mut acc = Vector::ZERO;
    // Celestial gravity (a pure function of position). An empty request is a common setup (only the central body), so early-exit;
    // the central body additionally gets the post-Newtonian corrections.
    if celestials.is_empty() {
        // No celestial sources: skip the whole loop, and even the relativistic corrections have nowhere to go.
    } else {
        let has_relativistic = !matches!(relativistic, crate::world::RelativisticCorrection::None);
        for (i, src) in celestials.iter().enumerate() {
            // Relative displacement is formed explicitly here: the force law only
            // receives an `Offset`, so the invariance under floating-origin recentering
            // does not rely on an implicit subtraction inside the force law.
            //
            // Frame scope: prefer the **localized** source coordinate (the world side
            // lowers it into the probe's frame through the nearest common ancestor, so
            // every subtraction happens at the local scale). A `None` entry means that
            // single source could not be localized and falls back to the root-frame
            // convention; a missing table does the same for every source.
            let d = if let Some(frames) = ctx.frame_positions {
                let Some(source) = frames.celestial.get(i).copied().flatten() else {
                    continue;
                };
                let Some(d) = frames.offset_to_probe(probe, source) else {
                    continue;
                };
                d
            } else {
                match ctx
                    .celestial_positions
                    .and_then(|t| t.get(i))
                    .copied()
                    .flatten()
                {
                    Some(local) => src.offset_to_prelocalized(probe, local),
                    None => src.offset_to_localized(probe, ctx.frame_origin),
                }
            };
            acc += celestial_acceleration(d, src);
            if has_relativistic
                && let Some(central) = central_body
                && std::ptr::eq(src.body as *const _, central as *const _)
            {
                // The post-Newtonian correction takes the same relative displacement the Newtonian term just used.
                // `d` points from the central body's centre toward the probe (`Offset::between(probe, source)`), which is
                // the position vector `post_newtonian_*` expects. Probe coordinates are that vector only when the central
                // body sits at the origin of the probe's frame; anywhere else they are the wrong argument.
                acc += relativistic_acceleration(d.to_vector(), velocity, central.gm, relativistic);
            }
        }
    }
    acc
}

/// The "environmental perturbation segment" of `total_acceleration`.
///
/// Force terms, in the same order as `world::inject_forces_from_collected_tasks`: atmospheric drag, solar radiation
/// pressure (optionally eclipse-attenuated), solar-wind dynamic pressure (optionally eclipse-attenuated), then
/// Chandrasekhar dynamical friction. Each one is divided by `mass` and added to the caller's `acc` **term by term** -
/// no prior in-block summing (f64 addition is not associative, and pre-summing would change the accumulation sequence
/// relative to the injection path).
///
/// The Hut (1981) tidal term is a **torque**, not a force. The injection path applies it with `apply_torque_impulse`
/// and never folds it into `total_force`, and the spin it needs (`RigidBody::angvel`, sampled into `tidal_spins`)
/// is not a field of [`AccelContext`]. This segment therefore does not invent a linear acceleration for it.
///
/// Extracted as its own segment function for the parallel composition of `accel_routable` to reuse: the serial main path's order is
/// "celestial term by term -> one n-body partial sum -> perturbations term by term", and the parallel composition
/// `celestial_segment + n_body_acceleration_reduce + add_perturbation_segment`
/// reproduces exactly the same sequence (`n_body_acceleration_reduce` is bit-identical to the serial n-body partial
/// sum), so with perturbations the two routes are bit-identical as well.
#[inline]
fn add_perturbation_segment(
    acc: &mut Vector,
    probe: Position,
    velocity: Vector,
    mass: f64,
    ctx: &AccelContext<'_>,
    perturbation: Option<&crate::world::PerturbationConfig>,
) {
    let AccelContext {
        central_body,
        sun_position,
        space_weather,
        atmosphere_model,
        ..
    } = *ctx;
    // Atmospheric height and co-rotation use the relative offset to the central body's centre;
    // the Sun direction is formed with an `Offset` as well.
    if let Some(cfg) = perturbation
        && mass > 0.0
    {
        if cfg.enable_drag
            && let Some(central) = central_body
            && let Some(relative) = crate::gravity::central_offset(
                probe,
                central,
                ctx.celestials,
                ctx.celestial_positions,
                ctx.frame_origin,
            )
        {
            let altitude = relative.length() - central.equatorial_radius;
            // The model-selecting density, the same call the RapierForce injection
            // path makes: the world's planet override when one is set, otherwise the
            // profile the central body's name selects (Earth flies the US Standard
            // Atmosphere 1976, every other body keeps the exponential), and both
            // apply the world's optional space-weather modulation (none unless the
            // host enabled it). The two paths *must* agree - the explicit
            // integrator and the force injection
            // are two implementations of one force law, and `cosmos::world::
            // rapier_force_parallel_inject_matches_analytic_reference` fails if they
            // ever drift apart.
            let density = crate::perturbation::atmosphere_density_at_model_planet_with(
                central,
                altitude,
                atmosphere_model,
                space_weather,
            );
            if density > 0.0 {
                let atmosphere_vel = angular_velocity_of(central).cross(relative.to_vector());
                if let Some(f) = crate::perturbation::atmospheric_drag_force(
                    velocity,
                    atmosphere_vel,
                    density,
                    cfg.drag_coefficient,
                    cfg.area,
                    mass,
                ) {
                    *acc += f / mass;
                }
            }
        }
        if cfg.enable_solar && cfg.optical_area > 0.0 {
            // Displacement from the Sun to the probe. The Sun's position is in root-frame coordinates while the probe may be in its own frame
            // -> lower the Sun. With a zero `frame_origin` this is bit-identical to before.
            let sun_local = ctx.localize_vector(sun_position);
            let sun_to_body = Offset::between(probe, Position::from_vector(sun_local));
            let r = sun_to_body.length();
            let sun_dir = if r > 1e-9 {
                -sun_to_body.to_vector() / r
            } else {
                Vector::ZERO
            };
            let mut f = crate::perturbation::solar_pressure_force(
                sun_to_body.to_vector(),
                sun_dir,
                cfg.optical_area,
                cfg.reflectivity,
                mps_formula::celestial_data::AU,
            );
            // Eclipse geometry is evaluated relative to the central body's centre, matching
            // the RapierForce injection path. It is opt-in, so the default radiation-pressure
            // arithmetic remains unchanged.
            if cfg.enable_eclipse
                && let Some(central) = central_body
                && central.equatorial_radius > 0.0
            {
                let att = explicit_eclipse_attenuation(probe, sun_local, central, ctx);
                f *= att;
            }
            *acc += f / mass;
        }
        // Solar-wind dynamic pressure. Same call and same eclipse multiply as the injection path.
        // `sun_to_body` is the localised Sun-to-probe displacement, matching the radiation-pressure
        // term above (root-frame subtraction when `frame_origin` is zero).
        if cfg.enable_solar_wind && cfg.solar_wind_area > 0.0 {
            let sun_local = ctx.localize_vector(sun_position);
            let sun_to_body = Offset::between(probe, Position::from_vector(sun_local));
            if let Some(f) = crate::perturbation::solar_wind_pressure_force(
                sun_to_body.to_vector(),
                velocity,
                cfg.solar_wind_proton_density,
                cfg.solar_wind_speed,
                cfg.solar_wind_area,
            ) {
                let mut f = f;
                if cfg.enable_eclipse
                    && let Some(central) = central_body
                    && central.equatorial_radius > 0.0
                {
                    let att = explicit_eclipse_attenuation(probe, sun_local, central, ctx);
                    f *= att;
                }
                *acc += f / mass;
            }
        }
        // Chandrasekhar dynamical friction. The formula returns a force (`m · a_df`), so this path
        // divides by mass exactly as it does for drag and radiation pressure.
        if cfg.enable_dynamical_friction
            && cfg.friction_background_density > 0.0
            && let Some(f) = crate::perturbation::dynamical_friction_force(
                mass,
                cfg.friction_background_density,
                velocity,
                cfg.friction_coulomb_log,
            )
        {
            *acc += f / mass;
        }
        // Hut (1981) tidal torque is intentionally not applied here. The injection path writes it
        // with `apply_torque_impulse(torque * dt)` and never adds it to the linear force; the spin
        // sample it needs is not available on `AccelContext` (only a scalar mass is). Turning the
        // torque into `torque / I` would require the rigid body's inertia tensor, which this
        // function does not have, so no fake linear acceleration is invented.
    }
}

/// Eclipse factor for the explicit integrator, with the probe and Sun expressed relative to the
/// registered central body's centre. An absent or unresolvable centre means no attenuation.
#[inline]
fn explicit_eclipse_attenuation(
    probe: Position,
    sun_local: Vector,
    central: &mps_formula::celestial_data::CelestialBody,
    ctx: &AccelContext<'_>,
) -> f64 {
    let Some((index, source)) = ctx
        .celestials
        .iter()
        .enumerate()
        .find(|(_, source)| std::ptr::eq(source.body, central))
    else {
        return 1.0;
    };
    if !source.enabled {
        return 1.0;
    }

    let center_to_probe = if let Some(frames) = ctx.frame_positions {
        let Some(endpoint) = frames.celestial.get(index).copied().flatten() else {
            return 1.0;
        };
        let Some(offset) = frames.offset_to_probe(probe, endpoint) else {
            return 1.0;
        };
        offset
    } else {
        let center_position = match ctx
            .celestial_positions
            .and_then(|positions| positions.get(index))
            .copied()
        {
            Some(Some(position)) => Position::from_vector(position),
            Some(None) => return 1.0,
            None if source.frame.is_none() => ctx.localize(Position::from_vector(source.position)),
            None => return 1.0,
        };
        Offset::between(probe, center_position)
    };

    // `sun_to_probe` points from the Sun to the probe. Subtracting it from the
    // centre-to-probe vector yields the Sun position relative to the centre.
    let sun_to_probe = Offset::between(probe, Position::from_vector(sun_local));
    let sun_from_center = center_to_probe - sun_to_probe;
    crate::perturbation::eclipse_attenuation(
        center_to_probe.to_vector(),
        sun_from_center.to_vector(),
        central.equatorial_radius,
        mps_formula::celestial_data::SUN_EQ_RADIUS,
    )
}

/// D (B3) - the "inner M ordered parallel reduction" of n-body mutual attraction.
///
/// The key correctness constraint (bit-identical, honouring "the original method is unchanged"): f64 addition is **not associative**,
/// so it must never be "accumulate within each thread's block, then merge the blocks" (that changes the floating-point summation order and breaks bit-identity).
/// The correct approach: parallelism is used **only to compute each source's contribution independently** (the `contrib` closure is a pure function of position
/// with no cross-source floating-point work, so parallel evaluation is bit-identical to per-source serial evaluation); afterwards one
/// **strict left fold in ascending source order** `((c0+c1)+c2)+...` is done (single-threaded, fixed order), and its result is
/// **completely independent of rayon scheduling and thread count**, and deterministically reproducible. The serial main path of `total_acceleration`
/// is exactly this left fold, so the two are bit-identical.
///
/// Performance: spread the hottest O(M) inner loop (one `total_acceleration` per body, O(N·M) overall) across cores -
/// when N is small and M enormous (a few massive bodies + a huge number of sources, see plan §H CASE 1) the original B2 "parallel over bodies"
/// lacks parallelism (N small), and this function adds "parallelism inside the per-body M loop", markedly lowering the advance stage's share.
///
/// Threshold: below `M_PARALLEL_MIN` (`8`) sources it degenerates to plain serial (rayon's start-up cost is not worth it).
/// An empty slice returns `Vector::ZERO` (the same as `total_acceleration`'s empty-source path).
pub fn n_body_acceleration_reduce(
    probe: Position,
    handle: RigidBodyHandle,
    ctx: &AccelContext,
) -> Vector {
    let AccelContext {
        n_body_sources,
        source_positions,
        source_rotations,
        source_pos_gm,
        softening_sq,
        has_irregular_sources,
        ..
    } = *ctx;
    if n_body_sources.is_empty() {
        return Vector::ZERO;
    }
    const M_PARALLEL_MIN: usize = 8;
    let exclude = handle.into_raw_parts().0 as usize;

    // One source's incremental contribution to the acceleration (word-for-word the same as the serial main path of `total_acceleration`,
    // guaranteeing identical values). Returns `Option<Vector>`: `None` means the source is excluded / has zero mass /
    // is too close (dist_sq<1) and takes no part - the serial path uses `continue`, here it is expressed as `None`,
    // which the fold skips, equivalent to "not adding" that source in the left fold (no effect on the sum).
    let contrib = |src: &NBodySource, seq: usize| -> Option<Vector> {
        let (r_j, gm) = if !has_irregular_sources {
            let (p, g) = unsafe { *source_pos_gm.get_unchecked(seq) };
            (p, g)
        } else {
            let src_idx = src.handle.into_raw_parts().0 as usize;
            let p = unsafe { *source_positions.get_unchecked(src_idx) };
            (p, src.gm)
        };
        if src.handle.into_raw_parts().0 as usize == exclude || gm <= 0.0 {
            return None;
        }
        // Frame scopes: the source is in root-frame coordinates -> lower it into the probe's frame (a zero `frame_origin`
        // short-circuits, bit-identically).
        let d = if let Some(frames) = ctx.frame_positions {
            let source = frames.n_body.get(seq).copied().flatten()?;
            -frames.offset_to_probe(probe, source)?
        } else {
            let r_j = ctx.localize_vector(r_j);
            Offset::between(Position::from_vector(r_j), probe)
        };
        let dist_sq = d.length_squared() + softening_sq;
        if dist_sq < 1.0 {
            return None;
        }
        let dist = dist_sq.sqrt();
        let near_threshold = src.near_field_threshold();
        if has_irregular_sources
            && !src.points.is_empty()
            && near_threshold > 0.0
            && dist <= near_threshold
        {
            let rot =
                unsafe { *source_rotations.get_unchecked(src.handle.into_raw_parts().0 as usize) };
            let mut acc = Vector::ZERO;
            for mp in &src.points {
                if mp.gm <= 0.0 {
                    continue;
                }
                let point = Offset::rotated(mp.local_offset, rot).to_vector();
                let point = if let Some(frames) = ctx.frame_positions {
                    frames.world_vector_to_probe(point)?
                } else {
                    point
                };
                let d_i = d + Offset::from_vector(point);
                let dist_sq_i = d_i.length_squared() + softening_sq;
                if dist_sq_i < 1.0 {
                    continue;
                }
                let dist_i = dist_sq_i.sqrt();
                acc += d_i.to_vector() * (mp.gm / (dist_sq_i * dist_i));
            }
            Some(acc)
        } else {
            Some(d.to_vector() * (gm / (dist_sq * dist)))
        }
    };

    if n_body_sources.len() < M_PARALLEL_MIN {
        let mut acc = Vector::ZERO;
        for (seq, src) in n_body_sources.iter().enumerate() {
            if let Some(c) = contrib(src, seq) {
                acc += c;
            }
        }
        acc
    } else {
        // Compute each source's contribution in parallel (no cross-source floating-point work -> bit-identical), then left-fold in source order single-threaded.
        let contributions: Vec<Option<Vector>> = n_body_sources
            .par_iter()
            .enumerate()
            .map(|(seq, src)| contrib(src, seq))
            .collect();
        contributions
            .into_iter()
            .flatten()
            .fold(Vector::ZERO, |acc, c| acc + c)
    }
}

/// F (the C2 revival route, **bit-identical** version): 4-way SIMD far-field monopole mutual attraction.
///
/// Key correctness points (honouring "the original method is unchanged"):
/// - `wide::f64x4`'s packed `mul`/`div`/`add` are **lane-wise** and bit-identical to the scalar ones;
///   only `wide::f64x4::sqrt` differs by 1 ULP under AVX (via `sqrt_m256d`), which is the root cause C2 was rejected back then.
///   So this function does **not** use `wide`'s sqrt and applies the **scalar `f64::sqrt`** to each lane (the very same
///   `dist_sq.sqrt()` as the serial main path) -> the ULP difference disappears.
/// - Once each source's term is computed it is extracted **lane by lane in source order** (`acc += lane0; acc += lane1; ...`) into a serial
///   left fold `((c0+c1)+c2)+c3`, with **no horizontal reduce at all** (f64 addition is not associative, and a
///   reduce would reorder the summation and break bit-identity). This is exactly the accumulation order of the serial main path.
/// - A near-field irregular source (`has_irregular_sources && !src.points.is_empty()`) cannot be packed 4 ways
///   (it needs an O(P) loop over points), so a 4-tuple containing one **falls back to scalar as a whole**; excluded sources /
///   `gm<=0` / `dist_sq<1` are zeroed with a lane mask (equal to a scalar `continue` adding 0, bit-identical).
///
/// Called by `total_acceleration` only when `COSMOS_FARFIELD_SIMD=1`; off by default (zero behaviour change).
/// Physics / ABI / output are bit-identical to the serial main path (strictly verified by lock-down tests).
#[allow(clippy::too_many_lines)]
pub fn far_field_monopole_simd(
    probe: Position,
    handle: RigidBodyHandle,
    ctx: &AccelContext,
) -> Vector {
    use wide::f64x4;
    let sources = ctx.n_body_sources;
    let n = sources.len();
    let softening_sq = ctx.softening_sq;
    // The SIMD channel needs a per-lane component subtraction `p_i - probe`, so the coordinate components are taken once here;
    // the scalar fallback branch still goes through `Offset::between` (that is the side where [ P0] bites).
    let probe_v = probe.to_vector();
    let exclude = handle.into_raw_parts().0 as usize;
    let simd_eligible = |s: &crate::gravity::NBodySource| {
        // A near-field irregular source (with points) has to take the scalar O(P) loop; everything else can be packed with SIMD.
        !ctx.has_irregular_sources || s.points.is_empty()
    };

    let mut acc = Vector::ZERO;
    let mut i = 0usize;
    while i < n {
        if i + 4 <= n
            && simd_eligible(&sources[i])
            && simd_eligible(&sources[i + 1])
            && simd_eligible(&sources[i + 2])
            && simd_eligible(&sources[i + 3])
        {
            // 4-way packing: positions come from the SOA table (the all-monopole fast path) and gm from the source.
            // Frame scopes: first lower all 4 sources into the probe's frame (`frame_origin`
            // of zero makes `localize_vector` return the input unchanged, bit-identically).
            let (p0, g0) = unsafe { *ctx.source_pos_gm.get_unchecked(i) };
            let (p1, g1) = unsafe { *ctx.source_pos_gm.get_unchecked(i + 1) };
            let (p2, g2) = unsafe { *ctx.source_pos_gm.get_unchecked(i + 2) };
            let (p3, g3) = unsafe { *ctx.source_pos_gm.get_unchecked(i + 3) };
            let p0 = ctx.localize_vector(p0);
            let p1 = ctx.localize_vector(p1);
            let p2 = ctx.localize_vector(p2);
            let p3 = ctx.localize_vector(p3);
            // dx/dy/dz packed (lane-wise, bit-identical)
            let dx = f64x4::new([
                p0.x - probe_v.x,
                p1.x - probe_v.x,
                p2.x - probe_v.x,
                p3.x - probe_v.x,
            ]);
            let dy = f64x4::new([
                p0.y - probe_v.y,
                p1.y - probe_v.y,
                p2.y - probe_v.y,
                p3.y - probe_v.y,
            ]);
            let dz = f64x4::new([
                p0.z - probe_v.z,
                p1.z - probe_v.z,
                p2.z - probe_v.z,
                p3.z - probe_v.z,
            ]);
            let dist_sq = dx * dx + dy * dy + dz * dz + f64x4::splat(softening_sq);
            let gm = f64x4::new([g0, g1, g2, g3]);
            // Scalar sqrt per lane (avoiding wide's AVX 1-ULP) -> bit-identical to the serial `dist_sq.sqrt()`.
            let dsq_arr = dist_sq.to_array();
            let dist = f64x4::new([
                dsq_arr[0].sqrt(),
                dsq_arr[1].sqrt(),
                dsq_arr[2].sqrt(),
                dsq_arr[3].sqrt(),
            ]);
            // Excluded / gm<=0 / dist_sq<1 -> that lane's term is set to 0 (equal to a scalar `continue` adding 0).
            let e0 = (sources[i].handle.into_raw_parts().0 as usize == exclude)
                || g0 <= 0.0
                || dsq_arr[0] < 1.0;
            let e1 = (sources[i + 1].handle.into_raw_parts().0 as usize == exclude)
                || g1 <= 0.0
                || dsq_arr[1] < 1.0;
            let e2 = (sources[i + 2].handle.into_raw_parts().0 as usize == exclude)
                || g2 <= 0.0
                || dsq_arr[2] < 1.0;
            let e3 = (sources[i + 3].handle.into_raw_parts().0 as usize == exclude)
                || g3 <= 0.0
                || dsq_arr[3] < 1.0;
            let zero_mask = f64x4::new([
                e0 as i64 as f64,
                e1 as i64 as f64,
                e2 as i64 as f64,
                e3 as i64 as f64,
            ]);
            // term = d * (gm / (dist_sq * dist)), per lane (packed mul/div is bit-identical).
            // Aligning with the serial main path: an excluded / gm<=0 / dsq<1.0 lane is a `continue` in the serial path
            // (adding 0). But SIMD computes `gm/(dist_sq*dist)` first and masks afterwards, so dsq==0 gives
            // Inf*0=NaN (the serial path never divides because of the early `continue`, so it is safe). Adding
            // +zero_mask (=1) to the denominator of a masked lane: for an unmasked lane `dist_sq*dist` is >=1>0 because dsq>=1, so denom
            // is unchanged and bit-identical; a masked lane gets a finite value and is then multiplied by (1-zero_mask)=0, bit-identical to the serial `continue`
            // adding 0. This is the real divide-by-zero bug of the SIMD path (the F lock-down used random points at small scales
            // and never hit dsq<1; B2's tight-shell layers with adjacent bodies less than 1 apart exposed it, and P1 enabling it by default made a hit certain).
            let factor = gm / (dist_sq * dist + zero_mask);
            let factor = factor * (f64x4::splat(1.0) - zero_mask); // a mask hit -> 0
            let tx = dx * factor;
            let ty = dy * factor;
            let tz = dz * factor;
            let tx = tx.to_array();
            let ty = ty.to_array();
            let tz = tz.to_array();
            // Left fold in source order: (s_i+s_{i+1})+s_{i+2})+s_{i+3}, with a full 3D (tx,ty,tz) per source.
            acc += Vector::new(tx[0], ty[0], tz[0]);
            acc += Vector::new(tx[1], ty[1], tz[1]);
            acc += Vector::new(tx[2], ty[2], tz[2]);
            acc += Vector::new(tx[3], ty[3], tz[3]);
            i += 4;
        } else {
            // Scalar fallback: per source it runs exactly the logic of the serial main path (including the near-field points loop).
            let src = &sources[i];
            let (r_j, gm) = if !ctx.has_irregular_sources {
                unsafe { *ctx.source_pos_gm.get_unchecked(i) }
            } else {
                let src_idx = src.handle.into_raw_parts().0 as usize;
                (
                    unsafe { *ctx.source_positions.get_unchecked(src_idx) },
                    src.gm,
                )
            };
            let s_exclude = src.handle.into_raw_parts().0 as usize == exclude;
            if s_exclude || gm <= 0.0 {
                i += 1;
                continue;
            }
            // Frame scopes: lower the source into the probe's frame. A zero displacement short-circuits, bit-identically.
            let r_j = ctx.localize_vector(r_j);
            let d = Offset::between(Position::from_vector(r_j), probe);
            let dsq = d.length_squared() + softening_sq;
            if dsq < 1.0 {
                i += 1;
                continue;
            }
            let dist = dsq.sqrt();
            let near_threshold = src.near_field_threshold();
            if ctx.has_irregular_sources
                && !src.points.is_empty()
                && near_threshold > 0.0
                && dist <= near_threshold
            {
                let rot = unsafe {
                    *ctx.source_rotations
                        .get_unchecked(src.handle.into_raw_parts().0 as usize)
                };
                for mp in &src.points {
                    if mp.gm <= 0.0 {
                        continue;
                    }
                    let world = Position::from_vector(r_j) + Offset::rotated(mp.local_offset, rot);
                    let di = Offset::between(world, probe);
                    let dsq_i = di.length_squared() + softening_sq;
                    if dsq_i < 1.0 {
                        continue;
                    }
                    let dist_i = dsq_i.sqrt();
                    acc += di.to_vector() * (mp.gm / (dsq_i * dist_i));
                }
            } else {
                acc += d.to_vector() * (gm / (dsq * dist));
            }
            i += 1;
        }
    }
    acc
}

/// The relativistic post-Newtonian correction acceleration of the central body's gravity.
///
/// The 1PN/2PN terms are added only for the `central_body`; n-body and perturbations get no correction. `gm` comes from the central
/// body. `None` mode returns zero. Every path goes through the ready-made implementation in `mps_formula::integrators`.
fn relativistic_acceleration(
    position: Vector,
    velocity: Vector,
    gm: f64,
    mode: crate::world::RelativisticCorrection,
) -> Vector {
    use crate::world::RelativisticCorrection as R;
    let pos = ffi_vec3(position);
    let vel = ffi_vec3(velocity);
    let pred = match mode {
        R::None => return Vector::ZERO,
        R::OnePN => mps_formula::integrators::post_newtonian_1pn(pos, vel, gm, 0.0),
        R::TwoPN => mps_formula::integrators::post_newtonian_2pn(pos, vel, gm),
        R::Full => mps_formula::integrators::post_newtonian_full(pos, vel, gm),
    };
    rapier_vec(pred)
}

/// Two-way conversion helper between `rapier3d::Vector` and `mps_formula::ffi::Vec3`.
#[inline]
pub fn ffi_vec3_pub(v: Vector) -> mps_formula::ffi::Vec3 {
    ffi_vec3(v)
}
#[inline]
fn ffi_vec3(v: Vector) -> mps_formula::ffi::Vec3 {
    mps_formula::ffi::Vec3 {
        x: v.x,
        y: v.y,
        z: v.z,
    }
}
#[inline]
fn rapier_vec(v: mps_formula::ffi::Vec3) -> Vector {
    Vector::new(v.x, v.y, v.z)
}

/// Route D (B3), env-gated: every `total_acceleration` call site goes through here.
///
/// By default (when `COSMOS_NB_PARALLEL` is not "1") it calls `total_acceleration`'s serial main path directly;
/// with `COSMOS_NB_PARALLEL=1` the n-body segment goes through `n_body_acceleration_reduce` instead
/// (compute each source's contribution independently + left-fold in source order, bit-identical to serial, only spreading the O(M) inner loop across cores).
/// The two paths are numerically equivalent, and the env switch makes A/B performance comparison easy; physics / ABI / output are unchanged.
#[inline]
pub(crate) fn accel_routable(
    probe: Position,
    velocity: Vector,
    mass: f64,
    handle: RigidBodyHandle,
    ctx: &AccelContext,
    perturbation: Option<&crate::world::PerturbationConfig>,
) -> Vector {
    if ctx.nb_parallel && ctx.frame_positions.is_none() {
        // The n-body segment uses the parallel reduction; the celestial / perturbation segments stay serial (they are a small share). The three segments are recomposed in
        // the composition order of the serial main path - "celestial segment (term by term) -> one n-body sum -> perturbation segment (term by term)"
        // - and are **bit-identical** to `total_acceleration` (`n_body_acceleration_reduce`
        // is bit-identical to the serial n-body partial sum, and `add_perturbation_segment` adds term by term into
        // `acc` with no in-block pre-summing).
        // Each segment lowers the sources into the probe's coordinate system; the probe itself does not move.
        let mut acc = celestial_segment(probe, velocity, ctx);
        acc += n_body_acceleration_reduce(probe, handle, ctx);
        add_perturbation_segment(&mut acc, probe, velocity, mass, ctx, perturbation);
        acc
    } else {
        total_acceleration(probe, velocity, mass, handle, ctx, perturbation)
    }
}

/// A pure one-step velocity-Verlet: given `(r0, v0, a0)` it returns `(r1, v1)` and touches no
/// `RigidBody`.
///
/// [`verlet_step`] and the frame-scope path (the in-frame integration of ) share this one formula,
/// which keeps the two paths bit-identical - the only difference is where `r0` comes from (`body.translation()` or
/// the authoritative in-frame coordinates).
///
#[inline]
pub fn verlet_advance(
    r0: Position,
    v0: Vector,
    a0: Vector,
    mass: f64,
    handle: RigidBodyHandle,
    ctx: &AccelContext,
    perturbation: Option<&crate::world::PerturbationConfig>,
    dt: f64,
) -> (Position, Vector) {
    // The fictitious forces (Coriolis + centrifugal) are evaluated from the in-frame position / velocity **at the start of the step** and treated as constant for the whole step - the same
    // order of accuracy as "drag evaluated with a frozen v0" (both treat a slowly varying term within a step as constant), and it stays deterministic.
    //
    // A non-rotating frame must **short-circuit entirely** (a zero `inertial` uses the original `a0` directly): `x + 0.0` turns
    // `-0.0` into `+0.0`, and one addition breaks bit-identity - the same reason as the zero short-circuit on `frame_origin`.
    let inertial = ctx.rotational_inertial(r0.to_vector(), v0);
    let spinning = inertial != Vector::ZERO;
    let a0 = if spinning { a0 + inertial } else { a0 };
    // half kick
    let v_half = v0 + a0 * (0.5 * dt);
    // full drift (the integration increment already is a displacement, so it goes through `Offset::from_vector`)
    let r1 = r0 + Offset::from_vector(v_half * dt);
    // new acceleration at r1 (the velocity is approximated by v_half when evaluating at the new position)
    let a1 = accel_routable(r1, v_half, mass, handle, ctx, perturbation);
    let a1 = if spinning { a1 + inertial } else { a1 };
    // half kick
    let v1 = v_half + a1 * (0.5 * dt);
    (r1, v1)
}

/// Run one velocity-Verlet step for a single dynamic rigid body.
///
/// `a0` is the acceleration at `r0` (the caller computes it from r0, avoiding a duplicate evaluation for every body).
/// `ctx` is the shared read-only environment unrelated to the body being pushed (celestial sources, n-body sources, the source position snapshot,
/// the softening square, the central body, the Sun's position), shared by all bodies - the closure captures it by reference,
/// so it is no longer cloned per body. `mass`/`handle`/`perturbation` are per-body and are carried into `accel_fn`
/// as owned closure values.
///
/// After advancing it writes straight back into the rapier body's `translation`/`linvel`, **without waking it**.
pub fn verlet_step(
    body: &mut RigidBody,
    a0: Vector,
    ctx: &AccelContext,
    mass: f64,
    handle: RigidBodyHandle,
    perturbation: Option<crate::world::PerturbationConfig>,
    dt: f64,
) {
    let r0 = Position::from_vector(body.translation());
    let v0 = body.linvel();

    let (r1, v1) = verlet_advance(r0, v0, a0, mass, handle, ctx, perturbation.as_ref(), dt);

    if !r1.is_finite() || !v1.x.is_finite() || !v1.y.is_finite() || !v1.z.is_finite() {
        return;
    }

    body.set_translation(r1.to_vector(), false);
    body.set_linvel(v1, false);
}

/// Build a position snapshot table from the n-body source handles, indexed by arena index.
///
/// Construction is `O(n)` and later n-body mutual-attraction lookups are `O(1)`, replacing the `O(n²)` of
/// `Vec<(handle,pos)> + find`.
///
/// Number of slots the snapshot buffers must cover: **max slot index + 1**, not
/// `bodies.len()`. Rapier's `Arena::remove` leaves a tombstone and reuses the
/// slot later, so `len()` is the *occupied* count while a surviving body's
/// `into_raw_parts().0` can be anywhere below the arena's *capacity* (max slot
/// ever allocated). Callers index these buffers with that raw slot via
/// `get_unchecked`, so sizing them to `len()` would be an out-of-bounds read
/// after any body removal.
pub(crate) fn arena_slot_extent(bodies: &RigidBodySet) -> usize {
    bodies
        .iter()
        .map(|(h, _)| h.into_raw_parts().0 as usize + 1)
        .max()
        .unwrap_or(0)
}

/// This is kept as the entry point for tests and external diagnostics; the hot path inside `CosmosWorld` now writes into a reusable buffer
/// (`scratch_source_positions`) directly and does not go through this function.
pub fn snapshot_source_positions(
    bodies: &RigidBodySet,
    n_body_sources: &[NBodySource],
) -> Vec<Vector> {
    let cap = arena_slot_extent(bodies);
    let mut positions = vec![Vector::ZERO; cap];
    for s in n_body_sources {
        let idx = s.handle.into_raw_parts().0 as usize;
        if idx < cap {
            positions[idx] = bodies
                .get(s.handle)
                .map(|b| b.translation())
                .unwrap_or(Vector::ZERO);
        }
    }
    positions
}

/// The angular-velocity vector of a celestial body's spin (assuming the rotation axis is along +z). The same meaning as the same-named logic in `world.rs`;
/// it lives here to avoid a circular dependency.
fn angular_velocity_of(body: &mps_formula::celestial_data::CelestialBody) -> Vector {
    Vector::new(0.0, 0.0, body.rotation_rate)
}

// ---------------------------------------------------------------------------
// Higher-order symplectic integrator wrappers (Yoshida4 / Forest-Ruth8 / their Kahan variants)
// ---------------------------------------------------------------------------

/// Build a purely positional acceleration closure, `Fn(mps_formula::ffi::Vec3) -> mps_formula::ffi::Vec3`,
/// for position-derivative symplectic integrators such as `mps_formula::integrators::yoshida4_step` /
/// `forest_ruth8_step`.
///
/// The velocity-dependent term (atmospheric drag) changes slowly within a step, so it is evaluated with **the `v0` frozen at closure-construction time**
/// as a "pseudo position dependence" - it changes slowly within a step and is accurate enough (the same order as the accuracy of the
/// `v_half` approximation in the Verlet path; the integrator's order dominates the error). This way the symplectic structure is preserved.
///
/// The closure `move`-captures a `ctx` reference plus the per-body `handle`/`mass`/`perturbation`/
/// `v0`, and every `(w·dt)` sub-stage evaluation takes its data from this one environment with no cloning.
fn accel_fn_positional<'a>(
    ctx: &'a AccelContext<'a>,
    handle: RigidBodyHandle,
    mass: f64,
    v0: Vector,
    perturbation: Option<crate::world::PerturbationConfig>,
) -> impl Fn(mps_formula::ffi::Vec3) -> mps_formula::ffi::Vec3 + 'a {
    move |p: mps_formula::ffi::Vec3| {
        let pos = Position::from_vector(rapier_vec(p));
        let mut a = accel_routable(pos, v0, mass, handle, ctx, perturbation.as_ref());
        // The positional high-order kernel freezes velocity at v0 for the whole
        // step, so the Coriolis term uses that same velocity while the centrifugal
        // term is reevaluated at each composition stage's position.
        a += ctx.rotational_inertial(pos.to_vector(), v0);
        ffi_vec3(a)
    }
}

/// A positional acceleration closure that reads the current `vel` dynamically - it holds `&mut vel` and, before each evaluation,
/// takes the current value as the input of the "velocity-dependent term". That way, once a higher-order integrator's sub-stages update the velocity,
/// the next stage's acceleration evaluation uses the updated velocity (re-evaluating drag stage by stage while keeping the symplectic structure).
/// For purely conservative gravity (no drag) it is equivalent to `accel_fn_positional`.
///
/// **Borrow limitation**: `run_highorder` also needs `&mut vel`, and the two cannot hold a mutable borrow at the same time.
/// So the dynamic-velocity path is not wired in yet (the function is kept so it can be refactored later with `Rc<RefCell<Vec3>>` and the like);
/// the current path uses the frozen-`v0` `accel_fn_positional`, which is lossless for purely conservative gravity.
#[allow(dead_code)]
fn accel_fn_positional_dyn<'a>(
    ctx: &'a AccelContext<'a>,
    handle: RigidBodyHandle,
    mass: f64,
    vel_ref: &'a mut mps_formula::ffi::Vec3,
    perturbation: Option<crate::world::PerturbationConfig>,
) -> impl Fn(mps_formula::ffi::Vec3) -> mps_formula::ffi::Vec3 + 'a {
    move |p: mps_formula::ffi::Vec3| {
        let pos = Position::from_vector(rapier_vec(p));
        let v_now = rapier_vec(*vel_ref);
        let a = accel_routable(pos, v_now, mass, handle, ctx, perturbation.as_ref());
        ffi_vec3(a)
    }
}

/// Dispatch one higher-order symplectic advance by `mode` (updating the position / velocity `Vec3` in place).
/// The dispatch is an inline match, avoiding the problem that `impl Fn` is not allowed in a function-pointer signature.
fn run_highorder(
    mode: crate::world::OrbitIntegration,
    pos: &mut mps_formula::ffi::Vec3,
    vel: &mut mps_formula::ffi::Vec3,
    dt: f64,
    accel_fn: impl Fn(mps_formula::ffi::Vec3) -> mps_formula::ffi::Vec3,
) {
    use mps_formula::integrators::{forest_ruth8_step, yoshida4_step};
    match mode {
        crate::world::OrbitIntegration::Yoshida4
        | crate::world::OrbitIntegration::Yoshida4Kahan => {
            yoshida4_step(pos, vel, dt, accel_fn);
        }
        crate::world::OrbitIntegration::ForestRuth8
        | crate::world::OrbitIntegration::ForestRuth8Kahan => {
            forest_ruth8_step(pos, vel, dt, accel_fn);
        }
        _ => unreachable!("run_highorder only accepts the Yoshida4 / ForestRuth8 families"),
    }
}

/// Pure-function version of one higher-order symplectic step: given the current (pos, vel) + per-body scalars + the frozen snapshot
/// `ctx`, it returns the advanced (new_pos, new_vel) and **writes no body or accumulator state**.
///
/// Bit-identical to the advance logic inlined in [`explicit_highorder_step`] - `accel_fn` still freezes
/// `v0` and does not update the velocity within the step (the velocity-dependent term uses v0, a pseudo position dependence). It is extracted as a pure function
/// so that `CosmosWorld::explicit_substep` can **precompute in parallel** each body's higher-order advance
/// (a body's advance depends only on the frozen snapshot + its own scalars, never on other bodies' mutable state),
/// and a serial loop then writes back; the values are exactly those of the serial inline call.
pub fn advance_highorder(
    mode: crate::world::OrbitIntegration,
    r0: Vector,
    v0: Vector,
    mass: f64,
    handle: RigidBodyHandle,
    perturbation: Option<crate::world::PerturbationConfig>,
    ctx: &AccelContext,
    dt: f64,
) -> (Vector, Vector) {
    let mut pos = ffi_vec3(r0);
    let mut vel = ffi_vec3(v0);
    let accel_fn = accel_fn_positional(ctx, handle, mass, v0, perturbation);
    run_highorder(mode, &mut pos, &mut vel, dt, accel_fn);
    (rapier_vec(pos), rapier_vec(vel))
}

/// Run one higher-order symplectic step (Yoshida4 or Forest-Ruth8) for a single dynamic rigid body.
///
/// The same convention as [`verlet_step`]: bypass rapier's force laws and write straight back to translation/linvel.
/// `mode` sets the order; `accel_fn` freezes `body.linvel()` as `v0` for this step and does not update the
/// velocity within it (drag is evaluated with `v0`, a pseudo position dependence).
pub fn explicit_highorder_step(
    body: &mut RigidBody,
    mass: f64,
    handle: RigidBodyHandle,
    perturbation: Option<crate::world::PerturbationConfig>,
    ctx: &AccelContext,
    dt: f64,
    mode: crate::world::OrbitIntegration,
) {
    let (r1, v1) = advance_highorder(
        mode,
        body.translation(),
        body.linvel(),
        mass,
        handle,
        perturbation,
        ctx,
        dt,
    );
    body.set_translation(r1, false);
    body.set_linvel(v1, false);
}

/// The higher-order symplectic integrator plus Kahan-compensated position/velocity accumulation variant.
///
/// `state` is the per-body `(pos_accum, vel_accum)` Kahan accumulator state, cached by the caller under
/// `world` per arena index. On entry the rapier body's current pose is synced into the accumulator state
/// (on the first call or after an external change), and on exit the compensated pose is written back to the rapier body.
///
/// The integrator's `v += a·dt` / `r += v·dt` are still plain `+=`; what is fed into the Kahan accumulator is
/// "the increment the integrator generated" - i.e. snapshot `(r0,v0)` before the step, get `(r1,v1)` from the integrator,
/// accumulate `Δr=r1-r0` and `Δv=v1-v0` with Kahan, then write back to the body. Numerically this approximates full Kahan
/// accumulation without breaking the symplectic structure.
/// Pure-function version of one higher-order symplectic + Kahan-compensated step: given the current body (r0,v0) and a **copied**
/// per-body Kahan accumulator state `(kahan_pos, kahan_vel)`, it returns the advanced
/// `(new_body_pos, new_body_vel, new_kahan_pos, new_kahan_vel)` and **writes no
/// body or accumulator state**.
///
/// Bit-identical to [`explicit_highorder_kahan_step`]: the drift detection, the `KahanVec3` cross-step
/// compensated accumulation (`add` adds on top of the existing compensation instead of resetting) and the write-back are copied over.
/// It is extracted as a pure function so that `CosmosWorld::explicit_substep` can **precompute in parallel** each body's
/// higher-order Kahan advance (a body reads only its own body + its own Kahan state + the frozen snapshot, nothing
/// from other bodies), and a serial loop then writes back `(r1,v1,new_kp,new_kv)`; the values equal the serial ones.
pub fn advance_highorder_kahan(
    mode: crate::world::OrbitIntegration,
    r0: Vector,
    v0: Vector,
    kahan_pos: mps_formula::math::KahanVec3,
    kahan_vel: mps_formula::math::KahanVec3,
    mass: f64,
    handle: RigidBodyHandle,
    perturbation: Option<crate::world::PerturbationConfig>,
    ctx: &AccelContext,
    dt: f64,
) -> (
    Vector,
    Vector,
    mps_formula::math::KahanVec3,
    mps_formula::math::KahanVec3,
) {
    let rapier_pos = ffi_vec3(r0);
    let rapier_vel = ffi_vec3(v0);
    // If the body and the accumulator state disagree (an external set_translation, say), the body wins and the state is reset.
    let pos_drift = (kahan_pos.value().x - rapier_pos.x).abs()
        + (kahan_pos.value().y - rapier_pos.y).abs()
        + (kahan_pos.value().z - rapier_pos.z).abs();
    let vel_drift = (kahan_vel.value().x - rapier_vel.x).abs()
        + (kahan_vel.value().y - rapier_vel.y).abs()
        + (kahan_vel.value().z - rapier_vel.z).abs();
    let (base_pos, base_vel, kp_base, kv_base) = if pos_drift > 1e-9 || vel_drift > 1e-12 {
        (
            rapier_pos,
            rapier_vel,
            mps_formula::math::KahanVec3::new(rapier_pos),
            mps_formula::math::KahanVec3::new(rapier_vel),
        )
    } else {
        // Hit: accumulate across steps carrying the existing compensation (never reset with new(value())).
        (kahan_pos.value(), kahan_vel.value(), kahan_pos, kahan_vel)
    };

    let (r1, v1) = advance_highorder(
        mode,
        rapier_vec(base_pos),
        rapier_vec(base_vel),
        mass,
        handle,
        perturbation,
        ctx,
        dt,
    );

    // The increment is fed to the Kahan accumulator (adding on top of the existing compensation), approximating full Kahan accumulation.
    let mut kp = kp_base;
    kp.add(ffi_vec3(r1 - rapier_vec(base_pos)));
    let mut kv = kv_base;
    kv.add(ffi_vec3(v1 - rapier_vec(base_vel)));
    (r1, v1, kp, kv)
}

/// The higher-order symplectic integrator plus Kahan-compensated position/velocity accumulation variant.
///
/// `state` is the per-body `(pos_accum, vel_accum)` Kahan accumulator state, cached by the caller under
/// `world` per arena index. On entry the rapier body's current pose is synced into the accumulator state
/// (on the first call or after an external change), and on exit the compensated pose is written back to the rapier body.
///
/// The integrator's `v += a·dt` / `r += v·dt` are still plain `+=`; what is fed into the Kahan accumulator is
/// "the increment the integrator generated" - i.e. snapshot `(r0,v0)` before the step, get `(r1,v1)` from the integrator,
/// accumulate `Δr=r1-r0` and `Δv=v1-v0` with Kahan, then write back to the body. Numerically this approximates full Kahan
/// accumulation without breaking the symplectic structure.
pub fn explicit_highorder_kahan_step(
    body: &mut RigidBody,
    state: &mut (mps_formula::math::KahanVec3, mps_formula::math::KahanVec3),
    mass: f64,
    handle: RigidBodyHandle,
    perturbation: Option<crate::world::PerturbationConfig>,
    ctx: &AccelContext,
    dt: f64,
    mode: crate::world::OrbitIntegration,
) {
    let (r1, v1, kp, kv) = advance_highorder_kahan(
        mode,
        body.translation(),
        body.linvel(),
        state.0,
        state.1,
        mass,
        handle,
        perturbation,
        ctx,
        dt,
    );
    state.0 = kp;
    state.1 = kv;
    body.set_translation(r1, false);
    body.set_linvel(v1, false);
}
