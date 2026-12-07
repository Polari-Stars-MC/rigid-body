//! Multi-threaded execution support for mps-core's per-frame work.
//!
//! ## Background — where the frame time goes
//!
//! rapier's `parallel` feature already runs the collision-detection and
//! solver stages of [`PhysicsPipeline::step`] on rayon's thread pool.
//! Everything mps-core does *around* that call was single-threaded: force-law
//! evaluation, terrain-gravity sampling (O(faces) or O(grid) **per body**),
//! O(n²) pairwise gravity, external-force application, and the snapshot
//! export that feeds the render loop. For scenes with many dynamic bodies or
//! a heavy terrain-gravity source those serial phases dominate the frame
//! budget.
//!
//! ## Design — two-phase per-body evaluation
//!
//! Every force law already follows the same shape:
//!
//! 1. a **fill** phase that reads body state (position / velocity / mass) and
//!    computes one force per body — read-only over `RigidBodySet`, and
//! 2. an **apply** phase that mutates bodies through `ForceFacade::add_force`
//!    — inherently serial, because the facade holds `&mut RigidBodySet`.
//!
//! The fill phase parallelizes cleanly: [`par_map_bodies`] maps a per-body
//! closure over the dynamic-body handles on the rayon pool while preserving
//! order, and the serial apply phase replays the results into the facade.
//! Order preservation makes the parallel output *bit-identical* to the serial
//! one for per-body laws (each body's force is produced by exactly one task
//! with an unchanged arithmetic sequence), so switching the threshold never
//! changes simulation results.
//!
//! The one law with cross-body coupling — Newtonian pairwise gravity — uses
//! [`pairwise_gravity_accumulate`]: bodies are split into fixed
//! [`GRAVITY_CHUNK`]-body chunks; every chunk pair computes its cross forces
//! into per-chunk-pair accumulators, and an ordered merge produces a
//! deterministic sum that is independent of thread count and scheduling
//! (it differs from the serial upper-triangle sum only by floating-point
//! reassociation, i.e. at the last ulp).
//!
//! ## Thresholds
//!
//! Parallel dispatch has fixed overhead (task scheduling, result buffers).
//! Below the per-call-site minimum body count — [`PAR_MIN_ITEMS`] by default —
//! everything runs on the calling thread, so small scenes keep the exact
//! serial behaviour and pay nothing.
//!
//! ## Thread pool
//!
//! All parallel sections run on rayon's global pool — the same pool rapier's
//! `parallel` feature uses. Force fills and `pipeline.step` never overlap in
//! time, so the shared pool cannot oversubscribe the machine. The pool size
//! defaults to all logical cores and can be configured (highest priority
//! first) via:
//!
//! 1. the [`parallel_set_thread_count`] FFI (only effective before the first
//!    parallel operation initialises the pool),
//! 2. `MPS_CORE_THREADS` (read once, same window),
//! 3. `RAYON_NUM_THREADS` (rayon's own env var, always honoured).
//!
//! [`PhysicsPipeline::step`]: rapier3d::pipeline::PhysicsPipeline::step

use rapier3d::math::Vector;
use rapier3d::prelude::{RigidBody, RigidBodyHandle, RigidBodySet};
use rayon::prelude::*;

use crate::rapier::error::{
    ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_UNSUPPORTED, clear_error, ffi_guard, set_error,
};
use crate::rapier::ffi::{
    Bool, Quat, RigidBodyHandleRaw, Vec3, isometry_from_parts, quat_finite, quat_from_rapier,
    unpack_rigid_body_handle, vec3_finite, vec3_from_rapier,
};

/// Default minimum number of bodies before a per-body fill switches from the
/// calling thread to the rayon pool. Per-body law math is tens of nanoseconds;
/// below this many bodies the scheduling overhead outweighs the parallel gain.
pub(crate) const PAR_MIN_ITEMS: usize = 128;

/// Bodies per chunk in the parallel pairwise-gravity decomposition. Fixed (not
/// derived from the pool width) so the summation order — and therefore the
/// bit-level result — is identical on every machine.
pub(crate) const GRAVITY_CHUNK: usize = 128;

/// Minimum body count before the O(n²) pairwise-gravity law switches from the
/// serial upper-triangle loop to the chunked parallel decomposition.
pub(crate) const GRAVITY_PAR_MIN_BODIES: usize = 256;

/// Minimum body count for terrain-gravity sampling. Per-body cost is the
/// heaviest of any law (O(faces) polyhedron / O(grid) DEM sums), so the
/// crossover is much lower than [`PAR_MIN_ITEMS`].
pub(crate) const TERRAIN_GRAVITY_MIN_ITEMS: usize = 32;

// ---------------------------------------------------------------------------
// Thread pool configuration
// ---------------------------------------------------------------------------

/// Read `MPS_CORE_THREADS` and size the global pool accordingly, exactly once.
/// Later calls are no-ops; `RAYON_NUM_THREADS` wins when both are set because
/// rayon consults it during its own lazy initialisation.
fn ensure_pool_configured() {
    static ONCE: std::sync::OnceLock<()> = std::sync::OnceLock::new();
    ONCE.get_or_init(|| {
        let Ok(raw) = std::env::var("MPS_CORE_THREADS") else {
            return;
        };
        if let Ok(n) = raw.trim().parse::<usize>()
            && n > 0
        {
            let _ = rayon::ThreadPoolBuilder::new()
                .num_threads(n)
                .build_global();
        }
    });
}

/// Number of worker threads in the global rayon pool (lazily created).
pub fn thread_count() -> u32 {
    ensure_pool_configured();
    rayon::current_num_threads() as u32
}

/// Try to (re)size the global rayon pool. Only succeeds before the pool has
/// been initialised (first parallel operation, `pipeline.step` with bodies, or
/// an earlier call); afterwards use `RAYON_NUM_THREADS` at process start.
pub fn set_thread_count(n: u32) -> bool {
    if n == 0 {
        return false;
    }
    rayon::ThreadPoolBuilder::new()
        .num_threads(n as usize)
        .build_global()
        .is_ok()
}

// ---------------------------------------------------------------------------
// Per-body parallel map — the two-phase fill helper
// ---------------------------------------------------------------------------

/// Map a per-body computation over `handles` on the rayon pool.
///
/// `compute` must be a pure read of body state: it receives the body handle
/// and a shared reference to the body, and its results are collected in
/// `handles` order. When the handle count is below `min_items` — or the pool
/// has a single worker — the map runs on the calling thread with the identical
/// closure, so results are bit-identical across the threshold.
///
/// Callers replay the returned values through `ForceFacade::add_force` (or
/// push them into a scratch buffer) on the calling thread.
///
/// A handle that no longer resolves is **skipped** rather than indexed: a stale
/// handle used to panic on `bodies[handle]` inside a step, which aborts the whole
/// frame (and, through `ffi_guard`, only surfaces as `ERR_INTERNAL`). Skipping
/// keeps the surviving results in `handles` order, so the replay stays
/// deterministic; the drop is reported once through the error slot. Every current
/// caller collects the handles by iterating `bodies`, so nothing is skipped in
/// practice.
pub(crate) fn par_map_bodies<R, F>(
    handles: &[RigidBodyHandle],
    bodies: &RigidBodySet,
    min_items: usize,
    compute: F,
) -> Vec<R>
where
    R: Send,
    F: Fn(RigidBodyHandle, &RigidBody) -> R + Sync,
{
    ensure_pool_configured();
    let mut live: Vec<RigidBodyHandle> = Vec::with_capacity(handles.len());
    let mut missing = 0usize;
    for &handle in handles {
        if bodies.get(handle).is_some() {
            live.push(handle);
        } else {
            missing += 1;
        }
    }
    if missing > 0 {
        set_error(
            ERR_NOT_FOUND,
            &format!(
                "per-body map: {missing} of {} handles are not in the body set and were skipped",
                handles.len()
            ),
        );
    }
    if live.len() < min_items.max(2) || rayon::current_num_threads() <= 1 {
        return live.iter().map(|&h| compute(h, &bodies[h])).collect();
    }
    live.par_iter().map(|&h| compute(h, &bodies[h])).collect()
}

// ---------------------------------------------------------------------------
// O(n²) pairwise gravity — chunked parallel accumulation
// ---------------------------------------------------------------------------

/// Per-chunk-pair accumulator: forces acting on chunk `a`'s bodies (and, for
/// cross-chunk pairs, the equal-and-opposite forces on chunk `b`'s bodies).
struct ChunkPairAccum {
    a: usize,
    b: usize,
    /// Intra-chunk sums when `a == b`, otherwise forces on `a` bodies from `b`.
    a_side: Vec<Vector>,
    /// Forces on `b` bodies from `a` (empty for intra-chunk pairs).
    b_side: Vec<Vector>,
}

#[inline]
fn gravity_pair(
    mi: f64,
    pi: Vector,
    mj: f64,
    pj: Vector,
    g: f64,
    min_dist: f64,
    max_dist_sq: f64,
) -> Option<Vector> {
    let offset = pj - pi;
    let dist_sq = offset.length_squared();
    if dist_sq > max_dist_sq {
        return None;
    }
    let dist = dist_sq.sqrt().max(min_dist);
    // F = G · mᵢ · mⱼ / r² · r̂ = G · mᵢ · mⱼ / r³ · r
    Some(offset * (g * mi * mj / (dist_sq * dist)))
}

/// Accumulate Newtonian pairwise gravity for `body_data`
/// (`(handle, mass, position)`, all with `mass > 0`) into one net force per
/// body, parallelised with Newton's third law (each pair evaluated once).
///
/// Bodies are split into fixed [`GRAVITY_CHUNK`]-body chunks. Every chunk pair
/// `(a, b)` with `a ≤ b` is processed by one rayon task that accumulates into
/// its own disjoint buffers; the merge afterwards walks the chunk pairs in a
/// fixed lexicographic order, so the summation sequence per body — and hence
/// the result — is fully deterministic and independent of the pool width.
///
/// Compared to the serial upper-triangle loop the per-body sums are
/// reassociated (different order of the same addends), so results agree only
/// to floating-point rounding; use the serial path (below
/// [`GRAVITY_PAR_MIN_BODIES`]) when bit-identity with the legacy loop matters.
pub(crate) fn pairwise_gravity_accumulate(
    body_data: &[(RigidBodyHandle, f64, Vector)],
    g: f64,
    min_dist: f64,
    max_dist_sq: f64,
) -> Vec<Vector> {
    let n = body_data.len();
    let n_chunks = n.div_ceil(GRAVITY_CHUNK);
    // Chunk pairs (a, b), a ≤ b, in lexicographic order — the merge relies on
    // this order for a deterministic summation sequence.
    let mut pairs = Vec::with_capacity(n_chunks * (n_chunks + 1) / 2);
    for a in 0..n_chunks {
        for b in a..n_chunks {
            pairs.push((a, b));
        }
    }

    let accums: Vec<ChunkPairAccum> = pairs
        .into_par_iter()
        .map(|(a, b)| {
            let a0 = a * GRAVITY_CHUNK;
            let a1 = ((a + 1) * GRAVITY_CHUNK).min(n);
            if a == b {
                // Intra-chunk: symmetric accumulation, both directions at once.
                let mut local = vec![Vector::ZERO; a1 - a0];
                for i in a0..a1 {
                    let (_, mi, pi) = body_data[i];
                    for j in (i + 1)..a1 {
                        let (_, mj, pj) = body_data[j];
                        if let Some(f_ij) = gravity_pair(mi, pi, mj, pj, g, min_dist, max_dist_sq) {
                            local[i - a0] += f_ij;
                            local[j - a0] -= f_ij;
                        }
                    }
                }
                ChunkPairAccum {
                    a,
                    b,
                    a_side: local,
                    b_side: Vec::new(),
                }
            } else {
                let b0 = b * GRAVITY_CHUNK;
                let b1 = ((b + 1) * GRAVITY_CHUNK).min(n);
                let mut on_a = vec![Vector::ZERO; a1 - a0];
                let mut on_b = vec![Vector::ZERO; b1 - b0];
                for i in a0..a1 {
                    let (_, mi, pi) = body_data[i];
                    for j in b0..b1 {
                        let (_, mj, pj) = body_data[j];
                        if let Some(f_ij) = gravity_pair(mi, pi, mj, pj, g, min_dist, max_dist_sq) {
                            on_a[i - a0] += f_ij;
                            on_b[j - b0] -= f_ij;
                        }
                    }
                }
                ChunkPairAccum {
                    a,
                    b,
                    a_side: on_a,
                    b_side: on_b,
                }
            }
        })
        .collect();

    // Deterministic ordered merge: each body's net force sums its chunk-pair
    // contributions in the fixed (a, b) order produced above.
    let mut net = vec![Vector::ZERO; n];
    for acc in &accums {
        let a0 = acc.a * GRAVITY_CHUNK;
        for (k, f) in acc.a_side.iter().enumerate() {
            net[a0 + k] += *f;
        }
        if acc.a != acc.b {
            let b0 = acc.b * GRAVITY_CHUNK;
            for (k, f) in acc.b_side.iter().enumerate() {
                net[b0 + k] += *f;
            }
        }
    }
    net
}

// ---------------------------------------------------------------------------
// Body pose snapshots (render-loop export)
// ---------------------------------------------------------------------------

/// 13-f64 snapshot of one body: pos3 + quat4 (+ linvel3 + angvel3 when
/// `with_velocity`); velocity lanes are zero otherwise.
fn body_snapshot13(body: &RigidBody, with_velocity: bool) -> [f64; 13] {
    let translation = vec3_from_rapier(body.translation());
    let rotation = quat_from_rapier(*body.rotation());
    let (linvel, angvel) = if with_velocity {
        (
            vec3_from_rapier(body.linvel()),
            vec3_from_rapier(body.angvel()),
        )
    } else {
        (Vec3::default(), Vec3::default())
    };
    [
        translation.x,
        translation.y,
        translation.z,
        rotation.i,
        rotation.j,
        rotation.k,
        rotation.w,
        linvel.x,
        linvel.y,
        linvel.z,
        angvel.x,
        angvel.y,
        angvel.z,
    ]
}

/// Compute pose (+ optional velocity) snapshots for `handles` in order,
/// parallelised above [`PAR_MIN_ITEMS`] handles. Read-only over the body set;
/// used by the `world_body_snapshot` / `world_dynamic_body_snapshot` FFI
/// export that runs every frame on the render thread.
pub(crate) fn body_pose_snapshots(
    handles: &[RigidBodyHandle],
    bodies: &RigidBodySet,
    with_velocity: bool,
) -> Vec<[f64; 13]> {
    par_map_bodies(handles, bodies, PAR_MIN_ITEMS, |_, body| {
        body_snapshot13(body, with_velocity)
    })
}

// ---------------------------------------------------------------------------
// Body pose streaming — the write-side counterpart of the snapshot export
// ---------------------------------------------------------------------------

/// Decode one 7-f64 pose record (`pos3 + quat4` — the lane layout
/// [`body_snapshot13`] exports, so a host may feed a snapshot straight back in),
/// rejecting non-finite translation or quaternion lanes.
///
/// A record that fails the finiteness check is skipped by [`write_body_poses`] on
/// purpose: a NaN pose written into a body propagates through the solver into its
/// whole island within one step, which is far worse than dropping the record.
#[inline]
pub(crate) fn read_pose(values: &[f64], index: usize) -> Option<(Vec3, Quat)> {
    let offset = index * 7;
    let translation = Vec3 {
        x: values[offset],
        y: values[offset + 1],
        z: values[offset + 2],
    };
    let rotation = Quat {
        i: values[offset + 3],
        j: values[offset + 4],
        k: values[offset + 5],
        w: values[offset + 6],
    };
    (vec3_finite(translation) && quat_finite(rotation)).then_some((translation, rotation))
}

/// Batch-write body poses (7 f64 per body: `pos3 + quat4`) — the write-side
/// counterpart of [`body_pose_snapshots`].
///
/// The observable semantics are exactly those of the serial
/// `world_update_body_poses` entry: an entry whose handle does not resolve, or
/// whose record holds a non-finite lane, is skipped; a duplicate handle is
/// counted once per entry and the **last valid** entry for that body wins; the
/// return value is the number of entries actually applied (duplicates included).
///
/// ## Why a duplicate handle makes the parallel path hazardous
///
/// A per-entry fan-out would let two tasks call `set_position` on the *same*
/// body concurrently. That is not only a lost update: the body arena would hand
/// out two `&mut RigidBody` aliasing the same memory, which is undefined
/// behaviour even though the payload is three f64 lanes. This writer therefore
/// **serialises duplicates instead of racing them**: a serial pre-pass collapses
/// every entry naming the same body to its last valid pose, so each body is
/// handed to exactly one task. The serial "last entry wins" rule is thus
/// preserved exactly rather than approximated.
///
/// ## Parallel / serial equivalence
///
/// Below [`PAR_MIN_ITEMS`] entries (or on a single worker) the writer runs the
/// plain serial loop on the calling thread. Above the threshold it runs in two
/// phases:
///
/// 1. **serial** — validate the records, resolve the packed handles against the
///    body set (a stale handle is skipped, never indexed), collapse duplicates to
///    the last valid record, and register each winning body in the modification
///    journal through [`RigidBodySet::get_mut`], the only public path that does
///    so. Registering here is what keeps the next step's pose → collider push
///    working, exactly as in the serial entry.
/// 2. **parallel** — the `set_position` calls run over
///    [`RigidBodySet::shards_mut`], one task per disjoint contiguous slot range,
///    so no two tasks can reach the same body. Shards carry the write alone and
///    deliberately skip journal bookkeeping (that already happened in phase 1).
///
/// Every body therefore receives exactly one `set_position` carrying exactly the
/// same value on both paths, so the resulting state is bit-identical for distinct
/// handles; duplicate handles converge on the same last-valid pose on both paths
/// as well. The only observable difference is the *order* in which bodies are
/// recorded in the modification journal (arena-slot order instead of input
/// order), which no consumer depends on.
///
/// The caller must own the world for the whole call; see the
/// `world_update_body_poses_behind` export.
pub(crate) fn write_body_poses(
    bodies: &mut RigidBodySet,
    handles: &[RigidBodyHandleRaw],
    values: &[f64],
    wake_up: bool,
) -> u32 {
    // The caller passes exactly `handles.len() * 7` lanes. Clamp instead of
    // indexing past the end so a short slice (defensive; not expected) can only
    // drop trailing entries, never panic.
    let n = handles.len().min(values.len() / 7);
    ensure_pool_configured();

    if n < PAR_MIN_ITEMS.max(2) || rayon::current_num_threads() <= 1 {
        let mut updated = 0u32;
        for (i, raw) in handles.iter().take(n).enumerate() {
            let Some((translation, rotation)) = read_pose(values, i) else {
                continue;
            };
            let handle = unpack_rigid_body_handle(*raw);
            if let Some(body) = bodies.get_mut(handle) {
                body.set_position(isometry_from_parts(translation, rotation), wake_up);
                updated += 1;
            }
        }
        return updated;
    }

    // Phase 1 (serial): validate, resolve, collapse duplicates, register the
    // journal entries. Keyed by arena slot so the winners come out sorted, which
    // is what lets phase 2 slice them per shard with two binary searches.
    let mut updated = 0u32;
    let mut winners: std::collections::BTreeMap<u32, (RigidBodyHandle, Vec3, Quat)> =
        std::collections::BTreeMap::new();
    for (i, raw) in handles.iter().take(n).enumerate() {
        let Some((translation, rotation)) = read_pose(values, i) else {
            continue;
        };
        let handle = unpack_rigid_body_handle(*raw);
        if bodies.get(handle).is_none() {
            continue;
        }
        updated += 1;
        // Same slot (hence same body) twice: the last valid entry overwrites the
        // earlier one, which is what "last valid entry wins" means.
        winners.insert(handle.into_raw_parts().0, (handle, translation, rotation));
    }
    if winners.is_empty() {
        return updated;
    }

    for (handle, _, _) in winners.values() {
        // Journal registration only; the write itself happens in phase 2.
        let _ = bodies.get_mut(*handle);
    }
    let slots: Vec<u32> = winners.keys().copied().collect();
    let entries: Vec<(RigidBodyHandle, Vec3, Quat)> = winners.into_values().collect();

    // Phase 2 (parallel): one task per disjoint slot range. `slots` is sorted, so
    // the winners owned by a shard are one contiguous run of `entries`.
    let shard_count = rayon::current_num_threads().clamp(1, 64);
    let shards = bodies.shards_mut(shard_count);
    shards.into_par_iter().for_each(|mut shard| {
        let range = shard.slot_range();
        let start = slots.partition_point(|&slot| (slot as usize) < range.start);
        let end = slots.partition_point(|&slot| (slot as usize) < range.end);
        for (handle, translation, rotation) in &entries[start..end] {
            // The shard re-checks the generation, so a body removed or replaced
            // between phase 1 and phase 2 is skipped instead of written blind.
            if let Some(body) = shard.get_mut(*handle) {
                body.set_position(isometry_from_parts(*translation, *rotation), wake_up);
            }
        }
    });
    updated
}

// ---------------------------------------------------------------------------
// FFI — thread pool introspection / configuration
// ---------------------------------------------------------------------------

/// Number of worker threads in the shared rayon pool used by mps-core's
/// parallel force fills, pairwise gravity, snapshot export, and rapier's own
/// parallel solver stages.
///
/// Defaults to the machine's logical core count; see the `parallel` module
/// docs for the configuration knobs.
#[unsafe(no_mangle)]
pub extern "C" fn parallel_thread_count() -> u32 {
    ffi_guard(0, thread_count)
}

/// Resize the shared rayon pool. Returns `true` on success; `false` when
/// `threads == 0` (`ERR_INVALID_ARGUMENT`) or the pool is already running
/// (`ERR_UNSUPPORTED` — set the count before the first parallel operation, or
/// via `RAYON_NUM_THREADS` at process start).
///
/// # Safety
///
/// No pointer parameters; safe to call from any thread.
#[unsafe(no_mangle)]
pub extern "C" fn parallel_set_thread_count(threads: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        ensure_pool_configured();
        if threads == 0 {
            set_error(ERR_INVALID_ARGUMENT, "thread count must be non-zero");
            return Bool::FALSE;
        }
        if set_thread_count(threads) {
            clear_error();
            Bool::TRUE
        } else {
            set_error(
                ERR_UNSUPPORTED,
                "global thread pool already initialised; configure before first use",
            );
            Bool::FALSE
        }
    })
}
