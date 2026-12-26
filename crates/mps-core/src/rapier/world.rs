use super::body_spatial_index::BodySpatialIndex;
use crate::rapier::soft_data::{SoftBodyId, SoftBodySet};
use rapier3d::prelude::fluid::FluidWorld;
use rapier3d::prelude::granular::GranularWorld;
use rapier3d::prelude::{
    ActiveHooks, BroadPhaseBvh, CCDSolver, ColliderHandle, ColliderSet, ImpulseJointSet,
    IntegrationParameters, IslandManager, MultibodyJointSet, NarrowPhase, PhysicsPipeline,
    RigidBodyHandle, RigidBodySet, Vector,
};
use std::sync::Arc;

#[cfg(feature = "relative-force")]
use dashmap::DashMap;

use crate::rapier::batch::MAX_BATCH_REQUESTS;
use crate::rapier::error::{
    ERR_CAPACITY, ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_UNSUPPORTED,
    clear_error, ffi_guard, set_error,
};
use crate::rapier::ffi::types::{destroy_world, world_mut, world_ref};
use crate::rapier::ffi::{
    Bool, ColliderHandleRaw, ColliderMemHandle, ForceAtPointRequest, InteractionGroupsDesc,
    JointBuilderHandle, MAX_OUTPUT_CAPACITY, Quat, RigidBodyHandleRaw, RigidBodyMemHandle, Vec3,
    WorldHandle, force_law_type_from_u32, isometry_from_parts, live_body_mut, pack_collider_handle,
    pack_impulse_joint_handle, pack_rigid_body_handle, quat_finite, unpack_collider_handle,
    unpack_rigid_body_handle, vec3_finite, vec3_to_rapier,
};
use crate::rapier::forces::{BodyForceLog, ForceFacade, ForceRegistry};
use crate::rapier::registry::IdRegistry;
use crate::rapier::schedule::{Access, Subsystem};
use crate::rapier::terrain_gravity::TerrainGravitySource;

const MAX_STEP_SECONDS: f64 = 1.0;

/// Default catch-up clamp of the s217 fixed-timestep accumulator: the most
/// fixed substeps one `world_step` call may run before the excess time is
/// dropped and counted. A host stepping at the fixed rate spends one substep
/// per call in steady state, so this only bounds a frame hitch, and the clamp
/// removes the excess from the accumulator instead of carrying it over: a
/// hitch cannot turn into a permanent catch-up backlog.
pub(crate) const DEFAULT_MAX_SUBSTEPS: u32 = 8;

/// Upper bound of `world_set_max_substeps`, matching the region
/// `step_interval` clamp: a host that wants more substeps per call than this
/// is asking for a deterministic stall, not a simulation.
pub(crate) const MAX_SUBSTEPS_LIMIT: u32 = 1024;

#[derive(Clone, Copy, PartialEq)]
pub(crate) struct WorldRegion {
    pub center: Vector,
    pub radius2: f64,
    pub active: bool,
    pub step_interval: u32,
    pub priority: i32,
}

fn apply_region_state(world: &mut PhysicsWorld, region: WorldRegion, dt: f64) -> u32 {
    let handles = world.region_handles(region.center, region.radius2.sqrt(), dt);
    let mut changed = 0;
    // s218: the selector reuses the world-owned scratch set instead of
    // building a fresh one per `world_set_region_active` call.
    let mut selected = std::mem::take(&mut world.region_selected);
    selected.clear();
    selected.extend(handles.iter().copied());
    if region.active {
        for pair in world.narrow_phase.contact_pairs() {
            let a = world.colliders.get(pair.collider1).and_then(|c| c.parent());
            let b = world.colliders.get(pair.collider2).and_then(|c| c.parent());
            if let (Some(a), Some(b)) = (a, b) {
                if selected.contains(&a) {
                    selected.insert(b);
                }
                if selected.contains(&b) {
                    selected.insert(a);
                }
            }
        }
    }
    for handle in selected.drain() {
        if let Some(body) = world.bodies.get_mut(handle) {
            if region.active && body.is_sleeping() {
                body.wake_up(true);
                changed += 1;
            } else if !region.active && !body.is_sleeping() {
                body.sleep();
                changed += 1;
            }
        }
    }
    world.region_selected = selected;
    changed
}

fn apply_region_states(world: &mut PhysicsWorld, regions: &[WorldRegion], dt: f64) {
    // s218: the membership table is a persistent field now, taken out for the
    // pass and put back afterwards, so a world with regions pays one
    // allocation at creation instead of one `HashMap` per step.
    let mut desired = std::mem::take(&mut world.region_desired);
    desired.clear();
    for region in regions {
        for handle in world.region_handles(region.center, region.radius2.sqrt(), dt) {
            let entry = desired.entry(handle).or_insert((i32::MIN, region.active));
            if region.priority >= entry.0 {
                *entry = (region.priority, region.active);
            }
        }
    }
    for (handle, (_, active)) in desired.drain() {
        if let Some(body) = world.bodies.get_mut(handle) {
            if active && body.is_sleeping() {
                body.wake_up(true);
            } else if !active && !body.is_sleeping() {
                body.sleep();
            }
        }
    }
    world.region_desired = desired;
}

/// The region spatial index plus the bookkeeping `world_step` keeps beside it
/// (s218). It lives behind the world's `body_spatial_index` mutex because the
/// query entry points reach it through `&PhysicsWorld`.
pub(crate) struct RegionIndexState {
    index: BodySpatialIndex,
    /// Mirror of `BodySpatialIndex`'s private journal cursor: the
    /// `spatial_changes()` length as of the last `sync`. Every `sync` call
    /// site lives in this file, so the two stay in lockstep; the mirror lets
    /// the end-of-step sweep name the exact increment `sync` is about to
    /// consume and skip those bodies instead of recomputing them.
    journal_cursor: usize,
    /// s218: the arena indices the end-of-step `sync` already refreshed this
    /// frame. The full-body sweep skips them, because their entries are
    /// current: recomputing them would only rebuild an equal value and bail
    /// out inside `update`, which was the wasted half of the old
    /// unconditional pass. Owned by the state so the job closure can fill it
    /// and the next step reuses the allocation.
    synced_indices: std::collections::HashSet<u32>,
}

impl RegionIndexState {
    fn new(bodies: &RigidBodySet, colliders: &ColliderSet) -> Self {
        let journal_cursor = bodies.spatial_changes().len();
        Self {
            index: BodySpatialIndex::new(bodies, colliders),
            journal_cursor,
            synced_indices: std::collections::HashSet::new(),
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) struct WorldRuntimeSettings {
    configured: bool,
    pub solver_iterations: usize,
    pub ccd_substeps: usize,
    pub collision_events: bool,
    pub contact_force_events: bool,
    pub enable_ccd: bool,
    pub enable_sleeping: bool,
}

impl Default for WorldRuntimeSettings {
    fn default() -> Self {
        Self {
            configured: false,
            solver_iterations: 4,
            ccd_substeps: 4,
            collision_events: false,
            contact_force_events: false,
            enable_ccd: false,
            enable_sleeping: true,
        }
    }
}

impl WorldRuntimeSettings {
    pub(crate) fn apply_body(&self, body: &mut rapier3d::dynamics::RigidBody) {
        if !self.configured {
            return;
        }
        body.enable_ccd(self.enable_ccd);
        if !self.enable_sleeping {
            body.activation_mut().normalized_linear_threshold = -1.0;
            body.activation_mut().angular_threshold = -1.0;
        }
    }
    pub(crate) fn apply_collider(&self, collider: &mut rapier3d::geometry::Collider) {
        if !self.configured {
            return;
        }
        let mut flags = collider.active_events();
        flags.set(
            rapier3d::prelude::ActiveEvents::COLLISION_EVENTS,
            self.collision_events,
        );
        flags.set(
            rapier3d::prelude::ActiveEvents::CONTACT_FORCE_EVENTS,
            self.contact_force_events,
        );
        collider.set_active_events(flags);
    }
}

/// Applies settings to the current world's bodies and colliders, preserving
/// unrelated event flags and custom sleeping thresholds. New objects retain
/// their builder settings; call again after inserting a batch to apply globally.
/// This explicit operation never runs an O(n) configuration pass inside step.
/// Binary arguments accept only 0/1. Disabling events does not erase queued events.
/// Disabling CCD sets effective CCD substeps to zero, including this fork's
/// automatic sweeps against fixed colliders. Re-enable with the desired substeps.
/// # Safety
/// The world must be live and exclusively accessible, including relative to step.
#[unsafe(no_mangle)]
pub extern "C" fn world_apply_runtime_settings(
    world: *mut WorldHandle,
    solver_iterations: u32,
    ccd_substeps: u32,
    collision_events: u32,
    contact_force_events: u32,
    enable_ccd: u32,
    enable_sleeping: u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if solver_iterations == 0
            || solver_iterations > 255
            || ccd_substeps > 255
            || [
                collision_events,
                contact_force_events,
                enable_ccd,
                enable_sleeping,
            ]
            .iter()
            .any(|v| *v > 1)
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid runtime settings");
            return Bool::FALSE;
        }
        let Some((_world_lock, w)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        w.inner.runtime_settings = WorldRuntimeSettings {
            configured: true,
            solver_iterations: solver_iterations as usize,
            ccd_substeps: ccd_substeps as usize,
            collision_events: collision_events != 0,
            contact_force_events: contact_force_events != 0,
            enable_ccd: enable_ccd != 0,
            enable_sleeping: enable_sleeping != 0,
        };
        w.inner.integration_parameters.num_solver_iterations =
            w.inner.runtime_settings.solver_iterations;
        w.inner.integration_parameters.max_ccd_substeps = if enable_ccd != 0 {
            w.inner.runtime_settings.ccd_substeps
        } else {
            0
        };
        for (_, body) in w.inner.bodies.iter_mut() {
            body.enable_ccd(enable_ccd != 0);
            let activation = body.activation_mut();
            if enable_sleeping == 0 {
                activation.normalized_linear_threshold = -1.0;
                activation.angular_threshold = -1.0;
                body.wake_up(true);
            } else {
                if activation.normalized_linear_threshold < 0.0 {
                    activation.normalized_linear_threshold =
                        rapier3d::prelude::RigidBodyActivation::default_normalized_linear_threshold(
                        );
                }
                if activation.angular_threshold < 0.0 {
                    activation.angular_threshold =
                        rapier3d::prelude::RigidBodyActivation::default_angular_threshold();
                }
            }
        }
        for (_, collider) in w.inner.colliders.iter_mut() {
            let mut flags = collider.active_events();
            flags.set(
                rapier3d::prelude::ActiveEvents::COLLISION_EVENTS,
                collision_events != 0,
            );
            flags.set(
                rapier3d::prelude::ActiveEvents::CONTACT_FORCE_EVENTS,
                contact_force_events != 0,
            );
            collider.set_active_events(flags);
        }
        clear_error();
        Bool::TRUE
    })
}

/// Preallocated working storage reused each frame to avoid per-step heap allocations.
pub(crate) struct FrameWorkBuffers {
    /// Per-body force log: indexed by handle index for O(1) access without hashing.
    /// Index = RigidBodyHandle::into_raw_parts().0 (arena index portion).
    /// Auto-expands when new bodies are inserted beyond current capacity.
    pub(crate) body_log: Vec<Option<BodyForceLog>>,
    /// Scratch buffer for Coulomb friction pairs (avoid per-frame Vec::new()).
    pub(crate) friction_work: Vec<(
        rapier3d::prelude::RigidBodyHandle,
        rapier3d::prelude::RigidBodyHandle,
        Vector,
    )>,
    /// Scratch buffer for legacy external force computation.
    pub(crate) pending_forces: smallvec::SmallVec<[crate::rapier::events::PendingForce; 128]>,
    /// Scratch buffer for arena command → handle mapping. Only a build with the
    /// `arena` feature has a command ring to drain, so the field does not exist
    /// without it.
    #[cfg(feature = "arena")]
    pub(crate) arena_idx_map: Vec<Option<rapier3d::prelude::RigidBodyHandle>>,
    /// Reusable `(handle, force)` accumulator shared across ForceLaw::apply() calls.
    /// Cleared before each law runs; avoids per-law-per-frame SmallVec::new().
    pub(crate) scratch_force_pairs:
        smallvec::SmallVec<[(rapier3d::prelude::RigidBodyHandle, Vector); 64]>,
    /// Secondary `(handle, force)` scratch (e.g. PulsarMagneticDipole fallback path).
    pub(crate) scratch_force_pairs_alt:
        smallvec::SmallVec<[(rapier3d::prelude::RigidBodyHandle, Vector); 64]>,
    /// Reusable `(handle, mass, position)` buffer for pairwise gravity pre-collection.
    /// Avoids per-frame SmallVec allocation in NewtonianGravityForceLaw::apply().
    pub(crate) scratch_body_data:
        smallvec::SmallVec<[(rapier3d::prelude::RigidBodyHandle, f64, Vector); 64]>,
    /// P1.8: Coulomb-hook sync tracking. When `true`, `world_step` walks every
    /// collider once: it sets the `MODIFY_SOLVER_CONTACTS` bit while the law is
    /// enabled and clears that bit while the law is disabled. The pass is then
    /// cleared and the collider count recorded, so the next pass only runs when
    /// that count changes (collider added/removed) or the Coulomb law is switched.
    ///
    /// s219: the registration/unregistration entries of the external
    /// pair-filter and contact-modification hooks set the same flag, so a
    /// capability switch is picked up by the next step exactly like a Coulomb
    /// law switch.
    pub(crate) coulomb_hook_dirty: bool,
    /// P1.8: `colliders.len()` as of the last completed Coulomb-hook sync, used at the
    /// step entry point to cheaply decide whether an insert/remove invalidated the hook state.
    pub(crate) coulomb_hook_last_collider_count: usize,
    /// s219: the `ActiveHooks` bits the last completed hook sync applied on
    /// behalf of the external pair-filter / contact-modification hooks and the
    /// internal Coulomb law. Keeping the requirement and this value in sync
    /// (see `step_frame`) is what makes registration a one-pass O(n) walk
    /// instead of a per-step scan, and what lets an unregistration clear
    /// exactly the bits it owns and nothing else.
    pub(crate) hooks_applied_bits: ActiveHooks,
    /// `bodies.len()` recorded at the last `arena_idx_map` rebuild. The map itself
    /// is rebuilt from `bodies.iter()` whenever the command ring is non-empty
    /// (`world_step`); this count is a diagnostic of that rebuild, not a skip key.
    /// A same-length remove-then-insert reuses Rapier slots, so equality of the
    /// count is not proof the handles are still valid.
    #[cfg(feature = "arena")]
    pub(crate) arena_idx_map_body_count: usize,
    /// s218: copy of the journal increment the user-force/torque clearing
    /// walks. `spatial_changes()` borrows the body set, so the loop cannot hold
    /// that slice while resolving each index mutably; the copy reuses one
    /// buffer instead of allocating per step.
    pub(crate) force_reset_indices: Vec<u32>,
}

impl Default for FrameWorkBuffers {
    fn default() -> Self {
        Self {
            body_log: Vec::with_capacity(256),
            friction_work: Vec::with_capacity(512),
            pending_forces: smallvec::SmallVec::new(),
            #[cfg(feature = "arena")]
            arena_idx_map: Vec::with_capacity(256),
            scratch_force_pairs: smallvec::SmallVec::new(),
            scratch_force_pairs_alt: smallvec::SmallVec::new(),
            scratch_body_data: smallvec::SmallVec::new(),
            coulomb_hook_dirty: true,
            coulomb_hook_last_collider_count: 0,
            hooks_applied_bits: ActiveHooks::empty(),
            #[cfg(feature = "arena")]
            arena_idx_map_body_count: 0,
            force_reset_indices: Vec::new(),
        }
    }
}

/// Bytes per rigid-body record in each bridge region.
pub const MPS_DOUBLE_BUFFER_BODY_RECORD_BYTES: u32 = 192;
/// Bytes per collider record in each bridge region.
pub const MPS_DOUBLE_BUFFER_COLLIDER_RECORD_BYTES: u32 = 176;
/// Bytes per joint record in each bridge region.
pub const MPS_DOUBLE_BUFFER_JOINT_RECORD_BYTES: u32 = 160;
/// Bytes of hot rigid-body data per body.
pub const MPS_DOUBLE_BUFFER_BODY_HOT_BYTES: u32 = 112;
/// Bytes of cold rigid-body data per body.
pub const MPS_DOUBLE_BUFFER_BODY_COLD_BYTES: u32 = 80;
/// Bytes of hot collider data per collider.
pub const MPS_DOUBLE_BUFFER_COLLIDER_HOT_BYTES: u32 = 64;
/// Bytes of cold collider data per collider.
pub const MPS_DOUBLE_BUFFER_COLLIDER_COLD_BYTES: u32 = 112;
/// Bytes of cold joint data per joint.
pub const MPS_DOUBLE_BUFFER_JOINT_COLD_BYTES: u32 = 160;
/// Minimum rigid-body record capacity.
pub const MPS_DOUBLE_BUFFER_MIN_BODIES: u32 = 8;
/// Minimum collider record capacity.
pub const MPS_DOUBLE_BUFFER_MIN_COLLIDERS: u32 = 8;
/// Minimum joint record capacity.
pub const MPS_DOUBLE_BUFFER_MIN_JOINTS: u32 = 4;
/// Bytes of the read-region header. All section offsets are relative to the
/// read-region base and include this header.
pub const MPS_DOUBLE_BUFFER_HEADER_BYTES: u32 = 128;
pub const MPS_DOUBLE_BUFFER_MAGIC: u32 = 0x4d505352;
pub const MPS_DOUBLE_BUFFER_VERSION: u32 = 1;
pub const MPS_DOUBLE_BUFFER_HEADER_MAGIC_OFFSET: u64 = 0;
pub const MPS_DOUBLE_BUFFER_HEADER_VERSION_OFFSET: u64 = 4;
pub const MPS_DOUBLE_BUFFER_HEADER_BYTES_OFFSET: u64 = 8;
pub const MPS_DOUBLE_BUFFER_HEADER_TOTAL_SIZE_OFFSET: u64 = 16;
pub const MPS_DOUBLE_BUFFER_HEADER_DATA_SIZE_OFFSET: u64 = 24;
pub const MPS_DOUBLE_BUFFER_HEADER_RING_SIZE_OFFSET: u64 = 32;
pub const MPS_DOUBLE_BUFFER_HEADER_BODY_CAPACITY_OFFSET: u64 = 40;
pub const MPS_DOUBLE_BUFFER_HEADER_BODY_COUNT_OFFSET: u64 = 12;
pub const MPS_DOUBLE_BUFFER_HEADER_COLLIDER_COUNT_OFFSET: u64 = 52;
pub const MPS_DOUBLE_BUFFER_HEADER_JOINT_COUNT_OFFSET: u64 = 124;
pub const MPS_DOUBLE_BUFFER_HEADER_COLLIDER_CAPACITY_OFFSET: u64 = 44;
pub const MPS_DOUBLE_BUFFER_HEADER_JOINT_CAPACITY_OFFSET: u64 = 48;
pub const MPS_DOUBLE_BUFFER_HEADER_BODY_HOT_OFFSET: u64 = 56;
pub const MPS_DOUBLE_BUFFER_HEADER_COLLIDER_HOT_OFFSET: u64 = 64;
pub const MPS_DOUBLE_BUFFER_HEADER_BODY_COLD_OFFSET: u64 = 72;
pub const MPS_DOUBLE_BUFFER_HEADER_COLLIDER_COLD_OFFSET: u64 = 80;
pub const MPS_DOUBLE_BUFFER_HEADER_JOINT_COLD_OFFSET: u64 = 88;
pub const MPS_DOUBLE_BUFFER_HEADER_RING_OFFSET: u64 = 96;
pub const MPS_DOUBLE_BUFFER_HEADER_BODY_HOT_BYTES_OFFSET: u64 = 104;
pub const MPS_DOUBLE_BUFFER_HEADER_COLLIDER_HOT_BYTES_OFFSET: u64 = 108;
pub const MPS_DOUBLE_BUFFER_HEADER_BODY_COLD_BYTES_OFFSET: u64 = 112;
pub const MPS_DOUBLE_BUFFER_HEADER_COLLIDER_COLD_BYTES_OFFSET: u64 = 116;
pub const MPS_DOUBLE_BUFFER_HEADER_JOINT_COLD_BYTES_OFFSET: u64 = 120;

const DOUBLE_BUFFER_BODY_RECORD: usize = MPS_DOUBLE_BUFFER_BODY_RECORD_BYTES as usize;
const DOUBLE_BUFFER_COLLIDER_RECORD: usize = MPS_DOUBLE_BUFFER_COLLIDER_RECORD_BYTES as usize;
const DOUBLE_BUFFER_JOINT_RECORD: usize = MPS_DOUBLE_BUFFER_JOINT_RECORD_BYTES as usize;
const DOUBLE_BUFFER_BODY_HOT: usize = MPS_DOUBLE_BUFFER_BODY_HOT_BYTES as usize;
const DOUBLE_BUFFER_BODY_COLD: usize = MPS_DOUBLE_BUFFER_BODY_COLD_BYTES as usize;
const DOUBLE_BUFFER_COLLIDER_HOT: usize = MPS_DOUBLE_BUFFER_COLLIDER_HOT_BYTES as usize;
const DOUBLE_BUFFER_COLLIDER_COLD: usize = MPS_DOUBLE_BUFFER_COLLIDER_COLD_BYTES as usize;
const DOUBLE_BUFFER_JOINT_COLD: usize = MPS_DOUBLE_BUFFER_JOINT_COLD_BYTES as usize;
const DOUBLE_BUFFER_MIN_BODIES: usize = MPS_DOUBLE_BUFFER_MIN_BODIES as usize;
const DOUBLE_BUFFER_MIN_COLLIDERS: usize = MPS_DOUBLE_BUFFER_MIN_COLLIDERS as usize;
const DOUBLE_BUFFER_MIN_JOINTS: usize = MPS_DOUBLE_BUFFER_MIN_JOINTS as usize;
const DOUBLE_BUFFER_HEADER: usize = MPS_DOUBLE_BUFFER_HEADER_BYTES as usize;
/// Command-ring slot size in the write region.
pub const MPS_COMMAND_SLOT_BYTES: u32 = 64;
/// Maximum number of command slots in the write region.
pub const MPS_COMMAND_CAPACITY: u32 = 4096;
/// Total command-ring bytes the write region must provide.
pub const MPS_COMMAND_RING_BYTES: u32 = MPS_COMMAND_SLOT_BYTES * MPS_COMMAND_CAPACITY;
/// Bytes of the command write-out region: one `u64` result per command slot.
pub const MPS_COMMAND_WRITE_OUT_SLOT_BYTES: u32 = 8;
/// Total bytes of the command write-out region.
pub const MPS_COMMAND_WRITE_OUT_BYTES: u32 =
    MPS_COMMAND_WRITE_OUT_SLOT_BYTES * MPS_COMMAND_CAPACITY;
const COMMAND_RING_BYTES: usize = MPS_COMMAND_RING_BYTES as usize;
const COMMAND_SLOT_BYTES: usize = MPS_COMMAND_SLOT_BYTES as usize;
const COMMAND_CAPACITY: usize = MPS_COMMAND_CAPACITY as usize;
const COMMAND_WRITE_OUT_SLOT_BYTES: usize = MPS_COMMAND_WRITE_OUT_SLOT_BYTES as usize;
const COMMAND_WRITE_OUT_BYTES: usize = MPS_COMMAND_WRITE_OUT_BYTES as usize;

const DOUBLE_BUFFER_MAX_BYTES: usize = 256 * 1024 * 1024;

#[inline]
unsafe fn db_write_u8(base: *mut u8, offset: usize, value: u8) {
    unsafe { base.add(offset).write_unaligned(value) };
}

#[inline]
unsafe fn db_write_u32(base: *mut u8, offset: usize, value: u32) {
    unsafe { base.add(offset).cast::<u32>().write_unaligned(value) };
}

#[inline]
unsafe fn db_write_u64(base: *mut u8, offset: usize, value: u64) {
    unsafe { base.add(offset).cast::<u64>().write_unaligned(value) };
}

#[inline]
unsafe fn db_write_f64(base: *mut u8, offset: usize, value: f64) {
    unsafe { base.add(offset).cast::<f64>().write_unaligned(value) };
}

#[inline]
unsafe fn db_write_u128(base: *mut u8, offset: usize, value: u128) {
    unsafe { base.add(offset).cast::<u128>().write_unaligned(value) };
}

/// Write one cold record, deriving its leading `updated` byte by comparing the
/// freshly built record against the bytes currently in the read region (the
/// leading byte itself is excluded), then copy it into place.
#[inline]
unsafe fn db_finish_cold_stack(out: *mut u8, offset: usize, cold: &mut [u8]) {
    let len = cold.len();
    let previous = unsafe { std::slice::from_raw_parts(out.add(offset), len) };
    let changed = previous[1..] != cold[1..];
    cold[0] = u8::from(changed);
    unsafe { std::ptr::copy_nonoverlapping(cold.as_ptr(), out.add(offset), len) };
}

/// Two fixed-size native regions owned by a world: the physics thread writes
/// into `read`; `write` is reserved for the Java command queue.
///
/// Each region is laid out as:
///
/// ```text
/// body hot records      body_capacity     * 112 B
/// collider hot records  collider_capacity *  64 B
/// body cold records     body_capacity     *  80 B
/// collider cold records collider_capacity * 112 B
/// joint cold records    joint_capacity    * 160 B
/// ring buffer           ring_size bytes
/// ```
pub(crate) struct WorldDoubleBuffer {
    read: *mut u8,
    write: *mut u8,
    write_out: *mut u8,
    body_capacity: usize,
    collider_capacity: usize,
    joint_capacity: usize,
    data_size: usize,
    ring_size: usize,
    read_size: usize,
    write_size: usize,
    write_out_size: usize,
}

impl WorldDoubleBuffer {
    const ALIGN: usize = 64;

    fn data_size_for(body: usize, collider: usize, joint: usize) -> usize {
        body * DOUBLE_BUFFER_BODY_RECORD
            + collider * DOUBLE_BUFFER_COLLIDER_RECORD
            + joint * DOUBLE_BUFFER_JOINT_RECORD
    }

    fn new(
        ring_size: usize,
        body_capacity: usize,
        collider_capacity: usize,
        joint_capacity: usize,
    ) -> Option<Self> {
        let data_size = Self::data_size_for(body_capacity, collider_capacity, joint_capacity);
        let read_size = data_size
            .checked_add(ring_size)?
            .checked_add(DOUBLE_BUFFER_HEADER)?;
        let write_size = COMMAND_RING_BYTES;
        let write_out_size = COMMAND_WRITE_OUT_BYTES;
        if read_size == 0
            || read_size > DOUBLE_BUFFER_MAX_BYTES
            || write_size > DOUBLE_BUFFER_MAX_BYTES
        {
            return None;
        }
        let read_layout = std::alloc::Layout::from_size_align(read_size, Self::ALIGN).ok()?;
        let write_layout = std::alloc::Layout::from_size_align(write_size, Self::ALIGN).ok()?;
        let write_out_layout =
            std::alloc::Layout::from_size_align(write_out_size, Self::ALIGN).ok()?;
        // SAFETY: nonzero layouts; both allocations are freed in `Drop`.
        let read = unsafe { std::alloc::alloc_zeroed(read_layout) };
        let write = unsafe { std::alloc::alloc_zeroed(write_layout) };
        let write_out = unsafe { std::alloc::alloc_zeroed(write_out_layout) };
        if read.is_null() || write.is_null() || write_out.is_null() {
            if !read.is_null() {
                unsafe { std::alloc::dealloc(read, read_layout) };
            }
            if !write.is_null() {
                unsafe { std::alloc::dealloc(write, write_layout) };
            }
            if !write_out.is_null() {
                unsafe { std::alloc::dealloc(write_out, write_out_layout) };
            }
            return None;
        }
        // Unresolved write-out slots use the -1 handle sentinel.
        unsafe { std::ptr::write_bytes(write_out, 0xFF, write_out_size) };
        Some(Self {
            read,
            write,
            write_out,
            body_capacity,
            collider_capacity,
            joint_capacity,
            data_size,
            ring_size,
            read_size,
            write_size,
            write_out_size,
        })
    }

    fn target_capacity(count: usize, minimum: usize) -> usize {
        count.max(minimum).next_power_of_two()
    }

    fn grow_capacity(count: usize, current: usize, minimum: usize) -> usize {
        count
            .max(minimum)
            .next_power_of_two()
            .max(current.saturating_mul(2))
            .max(minimum)
    }

    /// Resize both regions when add/remove changes the required record counts.
    /// Growing doubles (or jumps to the next power of two if one add needs
    /// more); shrinking halves when the target is at most half the current size.
    pub(crate) fn ensure_layout(&mut self, bodies: usize, colliders: usize, joints: usize) -> bool {
        let mut new_bodies = self.body_capacity;
        let mut new_colliders = self.collider_capacity;
        let mut new_joints = self.joint_capacity;

        let grow = bodies > new_bodies || colliders > new_colliders || joints > new_joints;
        if grow {
            if bodies > new_bodies {
                new_bodies = Self::grow_capacity(bodies, new_bodies, DOUBLE_BUFFER_MIN_BODIES);
            }
            if colliders > new_colliders {
                new_colliders =
                    Self::grow_capacity(colliders, new_colliders, DOUBLE_BUFFER_MIN_COLLIDERS);
            }
            if joints > new_joints {
                new_joints = Self::grow_capacity(joints, new_joints, DOUBLE_BUFFER_MIN_JOINTS);
            }
        } else {
            // Shrink by half while count is at most 1/4 capacity.
            while bodies <= new_bodies / 4 {
                let half = (new_bodies / 2).max(DOUBLE_BUFFER_MIN_BODIES);
                if half == new_bodies {
                    break;
                }
                new_bodies = half;
            }
            while colliders <= new_colliders / 4 {
                let half = (new_colliders / 2).max(DOUBLE_BUFFER_MIN_COLLIDERS);
                if half == new_colliders {
                    break;
                }
                new_colliders = half;
            }
            while joints <= new_joints / 4 {
                let half = (new_joints / 2).max(DOUBLE_BUFFER_MIN_JOINTS);
                if half == new_joints {
                    break;
                }
                new_joints = half;
            }
        }

        if new_bodies == self.body_capacity
            && new_colliders == self.collider_capacity
            && new_joints == self.joint_capacity
        {
            return false;
        }

        let new_data_size = Self::data_size_for(new_bodies, new_colliders, new_joints);
        let Some(new_read_size) = new_data_size
            .checked_add(self.ring_size)
            .and_then(|n| n.checked_add(DOUBLE_BUFFER_HEADER))
        else {
            return false;
        };
        let Ok(new_layout) = std::alloc::Layout::from_size_align(new_read_size, Self::ALIGN) else {
            return false;
        };
        // SAFETY: nonzero layout; only the read region is replaced.
        let new_read = unsafe { std::alloc::alloc_zeroed(new_layout) };
        if new_read.is_null() {
            return false;
        }
        let Ok(old_layout) = std::alloc::Layout::from_size_align(self.read_size, Self::ALIGN)
        else {
            unsafe { std::alloc::dealloc(new_read, new_layout) };
            return false;
        };
        unsafe { std::alloc::dealloc(self.read, old_layout) };
        self.read = new_read;
        self.body_capacity = new_bodies;
        self.collider_capacity = new_colliders;
        self.joint_capacity = new_joints;
        self.data_size = new_data_size;
        self.read_size = new_read_size;
        true
    }

    #[allow(dead_code)]
    pub(crate) fn size(&self) -> usize {
        self.read_size
    }

    pub(crate) fn write_size(&self) -> usize {
        self.write_size
    }

    pub(crate) fn write_out_address(&self) -> u64 {
        self.write_out as u64
    }

    #[allow(dead_code)]
    pub(crate) fn data_size(&self) -> usize {
        self.data_size
    }

    #[allow(dead_code)]
    pub(crate) fn ring_size(&self) -> usize {
        self.ring_size
    }

    #[allow(dead_code)]
    pub(crate) fn body_capacity(&self) -> usize {
        self.body_capacity
    }

    #[allow(dead_code)]
    pub(crate) fn collider_capacity(&self) -> usize {
        self.collider_capacity
    }

    #[allow(dead_code)]
    pub(crate) fn joint_capacity(&self) -> usize {
        self.joint_capacity
    }

    pub(crate) fn body_hot_offset(&self) -> usize {
        DOUBLE_BUFFER_HEADER
    }

    pub(crate) fn collider_hot_offset(&self) -> usize {
        self.body_hot_offset() + self.body_capacity * DOUBLE_BUFFER_BODY_HOT
    }

    pub(crate) fn body_cold_offset(&self) -> usize {
        self.collider_hot_offset() + self.collider_capacity * DOUBLE_BUFFER_COLLIDER_HOT
    }

    pub(crate) fn collider_cold_offset(&self) -> usize {
        self.body_cold_offset() + self.body_capacity * DOUBLE_BUFFER_BODY_COLD
    }

    pub(crate) fn joint_cold_offset(&self) -> usize {
        self.collider_cold_offset() + self.collider_capacity * DOUBLE_BUFFER_COLLIDER_COLD
    }

    pub(crate) fn ring_offset(&self) -> usize {
        DOUBLE_BUFFER_HEADER + self.data_size
    }

    pub(crate) fn read_address(&self) -> u64 {
        self.read as u64
    }

    pub(crate) fn write_address(&self) -> u64 {
        self.write as u64
    }

    /// Write one frame into the read region in place.
    ///
    /// Section order follows Rapier's collection order:
    ///
    /// ```text
    /// body hot | collider hot | body cold | collider cold | joint cold
    /// ```
    ///
    /// Cold records are built on the stack first so the old read-region bytes
    /// can still be compared to produce the leading updated flag.
    pub(crate) fn write_read_frame(
        &mut self,
        bodies: &RigidBodySet,
        colliders: &ColliderSet,
        impulse_joints: &ImpulseJointSet,
    ) {
        let out = self.read;
        let body_hot = self.body_hot_offset();
        let collider_hot = self.collider_hot_offset();
        let body_cold = self.body_cold_offset();
        let collider_cold = self.collider_cold_offset();
        let joint_cold = self.joint_cold_offset();

        unsafe {
            db_write_u32(out, 0, MPS_DOUBLE_BUFFER_MAGIC);
            db_write_u32(out, 4, MPS_DOUBLE_BUFFER_VERSION);
            db_write_u32(out, 8, MPS_DOUBLE_BUFFER_HEADER_BYTES);
            db_write_u32(out, 12, bodies.len().min(self.body_capacity) as u32);
            db_write_u64(out, 16, self.read_size as u64);
            db_write_u64(out, 24, self.data_size as u64);
            db_write_u64(out, 32, self.ring_size as u64);
            db_write_u32(out, 40, self.body_capacity as u32);
            db_write_u32(out, 44, self.collider_capacity as u32);
            db_write_u32(out, 48, self.joint_capacity as u32);
            db_write_u32(
                out,
                52,
                colliders.iter().count().min(self.collider_capacity) as u32,
            );
            db_write_u64(out, 56, body_hot as u64);
            db_write_u64(out, 64, collider_hot as u64);
            db_write_u64(out, 72, body_cold as u64);
            db_write_u64(out, 80, collider_cold as u64);
            db_write_u64(out, 88, joint_cold as u64);
            db_write_u64(out, 96, self.ring_offset() as u64);
            db_write_u32(out, 104, MPS_DOUBLE_BUFFER_BODY_HOT_BYTES);
            db_write_u32(out, 108, MPS_DOUBLE_BUFFER_COLLIDER_HOT_BYTES);
            db_write_u32(out, 112, MPS_DOUBLE_BUFFER_BODY_COLD_BYTES);
            db_write_u32(out, 116, MPS_DOUBLE_BUFFER_COLLIDER_COLD_BYTES);
            db_write_u32(out, 120, MPS_DOUBLE_BUFFER_JOINT_COLD_BYTES);
            db_write_u32(
                out,
                124,
                impulse_joints.iter().count().min(self.joint_capacity) as u32,
            );
        }

        for (i, (handle, body)) in bodies.iter().enumerate().take(self.body_capacity) {
            let base = unsafe { out.add(body_hot + i * DOUBLE_BUFFER_BODY_HOT) };
            let t = body.translation();
            let r = body.rotation();
            let lv = body.linvel();
            let av = body.angvel();
            unsafe {
                db_write_f64(base, 0, t.x);
                db_write_f64(base, 8, t.y);
                db_write_f64(base, 16, t.z);
                db_write_f64(base, 24, r.x);
                db_write_f64(base, 32, r.y);
                db_write_f64(base, 40, r.z);
                db_write_f64(base, 48, r.w);
                db_write_f64(base, 56, lv.x);
                db_write_f64(base, 64, lv.y);
                db_write_f64(base, 72, lv.z);
                db_write_f64(base, 80, av.x);
                db_write_f64(base, 88, av.y);
                db_write_f64(base, 96, av.z);
                db_write_u32(base, 104, body.body_type() as u32);
                let flags = (body.is_sleeping() as u32)
                    | ((body.is_enabled() as u32) << 1)
                    | ((body.is_ccd_active() as u32) << 2)
                    | ((body.is_moving() as u32) << 3);
                db_write_u32(base, 108, flags);
            }

            let offset = body_cold + i * DOUBLE_BUFFER_BODY_COLD;
            let mut cold = [0u8; DOUBLE_BUFFER_BODY_COLD];
            let c = cold.as_mut_ptr();
            let mass = body.mass();
            unsafe {
                db_write_u64(c, 8, pack_rigid_body_handle(handle));
                db_write_f64(c, 16, mass);
                db_write_f64(c, 24, if mass > 0.0 { 1.0 / mass } else { 0.0 });
                db_write_f64(c, 32, body.linear_damping());
                db_write_f64(c, 40, body.angular_damping());
                db_write_f64(c, 48, body.gravity_scale());
                db_write_u32(c, 56, body.locked_axes().bits() as u32);
                db_write_u8(c, 60, body.is_ccd_enabled() as u8);
                db_write_u8(c, 61, body.is_enabled() as u8);
                db_write_u128(c, 64, body.user_data);
                db_finish_cold_stack(out, offset, &mut cold);
            }
        }

        for (i, (handle, collider)) in colliders.iter().enumerate().take(self.collider_capacity) {
            let base = unsafe { out.add(collider_hot + i * DOUBLE_BUFFER_COLLIDER_HOT) };
            let t = collider.translation();
            let r = collider.rotation();
            unsafe {
                db_write_f64(base, 0, t.x);
                db_write_f64(base, 8, t.y);
                db_write_f64(base, 16, t.z);
                db_write_f64(base, 24, r.x);
                db_write_f64(base, 32, r.y);
                db_write_f64(base, 40, r.z);
                db_write_f64(base, 48, r.w);
                db_write_u64(base, 56, pack_collider_handle(handle));
            }

            let offset = collider_cold + i * DOUBLE_BUFFER_COLLIDER_COLD;
            let mut cold = [0u8; DOUBLE_BUFFER_COLLIDER_COLD];
            let c = cold.as_mut_ptr();
            let collision_groups = collider.collision_groups();
            let solver_groups = collider.solver_groups();
            unsafe {
                db_write_u64(c, 8, collider.parent().map_or(0, pack_rigid_body_handle));
                db_write_f64(c, 16, collider.friction());
                db_write_f64(c, 24, collider.restitution());
                db_write_f64(c, 32, collider.density());
                db_write_f64(c, 40, collider.mass());
                db_write_u64(
                    c,
                    48,
                    ((collision_groups.memberships.bits() as u64) << 32)
                        | collision_groups.filter.bits() as u64,
                );
                db_write_u64(
                    c,
                    56,
                    ((solver_groups.memberships.bits() as u64) << 32)
                        | solver_groups.filter.bits() as u64,
                );
                let flags = (collider.is_sensor() as u32) | ((collider.is_enabled() as u32) << 1);
                db_write_u32(c, 64, flags);
                db_write_u32(c, 68, collider.active_events().bits());
                db_write_u32(c, 72, collider.active_hooks().bits());
                db_write_u32(c, 76, collider.active_collision_types().bits() as u32);
                db_write_f64(c, 80, collider.contact_skin());
                db_write_f64(c, 88, collider.contact_force_event_threshold());
                db_write_u128(c, 96, collider.user_data);
                db_finish_cold_stack(out, offset, &mut cold);
            }
        }

        for (i, (handle, joint)) in impulse_joints.iter().enumerate().take(self.joint_capacity) {
            let offset = joint_cold + i * DOUBLE_BUFFER_JOINT_COLD;
            let anchor1 = joint.data.local_anchor1();
            let anchor2 = joint.data.local_anchor2();
            let axis1 = joint.data.local_axis1();
            let axis2 = joint.data.local_axis2();
            let mut cold = [0u8; DOUBLE_BUFFER_JOINT_COLD];
            let c = cold.as_mut_ptr();
            unsafe {
                db_write_u64(c, 8, pack_impulse_joint_handle(handle));
                db_write_u64(c, 16, pack_rigid_body_handle(joint.body1()));
                db_write_u64(c, 24, pack_rigid_body_handle(joint.body2()));
                db_write_f64(c, 32, anchor1.x);
                db_write_f64(c, 40, anchor1.y);
                db_write_f64(c, 48, anchor1.z);
                db_write_f64(c, 56, anchor2.x);
                db_write_f64(c, 64, anchor2.y);
                db_write_f64(c, 72, anchor2.z);
                db_write_f64(c, 80, axis1.x);
                db_write_f64(c, 88, axis1.y);
                db_write_f64(c, 96, axis1.z);
                db_write_f64(c, 104, axis2.x);
                db_write_f64(c, 112, axis2.y);
                db_write_f64(c, 120, axis2.z);
                db_write_u32(c, 128, joint.data.locked_axes.bits() as u32);
                let flags = (joint.data.is_enabled() as u32)
                    | ((joint.data.contacts_enabled() as u32) << 1);
                db_write_u32(c, 132, flags);
                db_finish_cold_stack(out, offset, &mut cold);
            }
        }
    }
}

// SAFETY: the regions are plain owned allocations; callers only receive their
// addresses and must obey the single-writer/single-reader contract.
unsafe impl Send for WorldDoubleBuffer {}
unsafe impl Sync for WorldDoubleBuffer {}

impl Drop for WorldDoubleBuffer {
    fn drop(&mut self) {
        let Ok(read_layout) = std::alloc::Layout::from_size_align(self.read_size, Self::ALIGN)
        else {
            return;
        };
        let Ok(write_layout) = std::alloc::Layout::from_size_align(self.write_size, Self::ALIGN)
        else {
            return;
        };
        let Ok(write_out_layout) =
            std::alloc::Layout::from_size_align(self.write_out_size, Self::ALIGN)
        else {
            return;
        };
        // SAFETY: all three pointers came from `alloc_zeroed` with these layouts.
        unsafe {
            std::alloc::dealloc(self.read, read_layout);
            std::alloc::dealloc(self.write, write_layout);
            std::alloc::dealloc(self.write_out, write_out_layout);
        }
    }
}

pub struct PhysicsWorld {
    body_spatial_index: parking_lot::Mutex<Option<RegionIndexState>>,
    pub(crate) regions: Vec<WorldRegion>,
    /// B1 per-body simulation domains: domain_id -> member rigid bodies. When a domain
    /// is set inactive every member is `set_enabled(false)` (withdrawn from the broad
    /// phase and the islands, then frozen; stronger than region sleep, because a disabled body
    /// joins no solve phase and its internal energy is not disturbed). `set_enabled(true)` restores it.
    pub(crate) simulation_domains:
        std::collections::HashMap<u32, std::collections::HashSet<RigidBodyHandle>>,
    /// Domains currently deactivated (the id set of inactive domains).
    pub(crate) inactive_domains: std::collections::HashSet<u32>,
    pub(crate) region_tick: u64,
    pub(crate) region_version: u64,
    pub(crate) region_order_version: u64,
    pub(crate) region_order: Vec<usize>,
    /// s218 region scratch, reused every step: the per-step membership table
    /// of `apply_region_states`, the single-region selector of
    /// `apply_region_state` and the per-step due list. Taken out for the pass
    /// and put back afterwards, so a world with regions performs no per-step
    /// heap allocation for them.
    pub(crate) region_desired: std::collections::HashMap<RigidBodyHandle, (i32, bool)>,
    pub(crate) region_selected: std::collections::HashSet<RigidBodyHandle>,
    pub(crate) region_due: Vec<WorldRegion>,
    pub(crate) runtime_settings: WorldRuntimeSettings,
    pub(crate) default_collision_mode: super::collision_mode::WorldCollisionMode,
    pub(crate) pipeline: PhysicsPipeline,
    pub(crate) gravity: Vector,
    pub(crate) integration_parameters: IntegrationParameters,
    /// s217 fixed-timestep accumulator. `None` (the default) is the published
    /// variable-step behaviour: one `world_step(dt)` advances exactly `dt`.
    /// `Some(fixed)` accumulates the host frames and advances the world in
    /// exact `fixed`-second substeps instead, so a rendering hitch changes the
    /// substep count rather than the step length.
    pub(crate) fixed_dt: Option<f64>,
    /// s217 catch-up clamp: the most fixed substeps one `world_step` call may
    /// run. Time beyond the clamp is dropped for real — it is removed from
    /// `step_accumulator` and counted in `dropped_fixed_steps` — instead of
    /// stalling the caller or being paid again on later calls.
    pub(crate) max_substeps: u32,
    /// s217 host time carried into the next `world_step` call: the remainder
    /// that did not fill a whole fixed substep, always in `[0, fixed_dt)`. Time
    /// the `max_substeps` clamp refuses is discarded rather than banked, so a
    /// dropped frame cannot leave a backlog behind. Always `0.0` while
    /// `fixed_dt` is `None`.
    pub(crate) step_accumulator: f64,
    /// s217 fixed substeps the `max_substeps` clamp discarded, in total. A
    /// substep is counted once, when its time is removed from the accumulator;
    /// because the time is gone, later calls cannot count it again. The only
    /// channel that reports the drops: `world_step` returns `()` and a drop is
    /// not an error, so nothing is written to the error slot.
    pub(crate) dropped_fixed_steps: u64,
    pub(crate) islands: IslandManager,
    pub(crate) broad_phase: BroadPhaseBvh,
    pub(crate) narrow_phase: NarrowPhase,
    pub bodies: RigidBodySet,
    pub colliders: ColliderSet,
    pub(crate) impulse_joints: ImpulseJointSet,
    pub(crate) multibody_joints: MultibodyJointSet,
    pub(crate) ccd_solver: CCDSolver,
    /// All soft bodies (deformable / point-mass + spring structures). Phase 0b
    /// wiring: stepped independently after the rigid-body pipeline each frame,
    /// mirroring the rapier `PhysicsWorld::soft_bodies` field. Particle gravity
    /// is applied inside `SoftBody::step`; bound particles route their spring
    /// forces into the rigid-body `force_containers` via `write_spring_forces`.
    pub soft_bodies: SoftBodySet,
    /// Upstream (rapier v0.36) soft-body set. This project's soft bodies live in
    /// `soft_bodies` (the fork's own `rapier3d::dynamics::soft_body_fork`
    /// system); upstream's `PhysicsPipeline::step`, `RigidBodySet::remove` and
    /// `ColliderSet::remove` still take a `SoftBodySet`, so this one stays empty
    /// and exists only to satisfy those signatures.
    pub(crate) upstream_soft_bodies: rapier3d::dynamics::SoftBodySet,
    /// Soft-body solver backend: the fork's own integrator (`Fork`, default) or
    /// rapier v0.36's official `SoftBody` (`Upstream`), which integrates soft
    /// bodies inside the pipeline with their deformable colliders. Selected with
    /// `soft_body_set_backend`; the C ABI is identical either way.
    pub(crate) soft_backend: crate::rapier::soft_upstream::SoftBodyBackend,
    /// Upstream-backend mirrors, keyed by the `SoftBodyId` slot index.
    pub(crate) soft_upstream_slots:
        std::collections::HashMap<u32, crate::rapier::soft_upstream::UpstreamSlot>,
    /// The soft-body pipeline configuration the host asked for (`soft_pipeline_*`).
    ///
    /// The live configuration lives inside `pipeline.soft_pipeline`; this copy is the
    /// durable one, so the budget gate can withhold the passes for a step and restore them
    /// afterwards without the host having to repeat the switches.
    pub(crate) soft_pipeline_config: rapier3d::dynamics::soft_pipeline::SoftPipelineConfig,
    /// Per-step budget of the soft-body pipeline (`soft_pipeline_set_budget`).
    pub(crate) soft_pipeline_budget: crate::rapier::soft_pipeline::SoftPipelineBudget,
    /// One-way GPU latch of `soft_pipeline_disable_gpu`: once set, nothing in this world
    /// touches a device again, and `soft_pipeline_set_gpu_mode(AUTO)` is refused.
    pub(crate) soft_gpu_world_disabled: bool,
    /// All SPH fluid bodies (particle clouds). Stepped independently after the
    /// rigid-body pipeline, mirroring `soft_bodies`.
    pub fluids: Vec<FluidWorld>,
    /// DEM granular bodies (Phase 36): particle clouds advanced independently
    /// after the rigid pipeline, mirroring `fluids`.
    pub granular_bodies: Vec<GranularWorld>,
    /// Phase 37: voxel-dig → grain spawn link. When set, digging a solid cell
    /// out of any voxel collider spawns one grain at the cell's world centre
    /// into the linked granular body (`id, grain_mass, grain_radius`).
    pub(crate) granular_dig_spawn: Option<(u32, f64, f64)>,
    /// Debug recording (Jolt-Viewer-style capture): `Some` while frames are
    /// retained; `debug_recording_*` FFI manages the lifecycle. Absent when
    /// not recording so the hot path pays nothing.
    pub(crate) debug_recording: Option<crate::rapier::debug_recording::RecordingBuffer>,
    /// Phase 38 (granular DEM ↔ rigid): per-body collision proxies, mirroring
    /// `fluid_proxies`. When enabled via `granular_enable_collision`, each
    /// particle is backed by a dynamic `RigidBody` (gravity_scale 0 — the DEM
    /// integrator applies gravity itself) + `Ball` collider. Poses sync into
    /// the proxies before the rigid step; the contacted poses are read back
    /// after it and before the DEM step, so collision response enters the
    /// cloud and the DEM integrator runs on the corrected particles.
    pub(crate) granular_proxies:
        std::collections::HashMap<u32, Vec<Option<rapier3d::prelude::RigidBodyHandle>>>,
    /// Phase 39: articulated chains (revolute-motor serial arms), keyed by
    /// articulation id. See `articulation.rs`.
    pub(crate) articulations: IdRegistry<crate::rapier::articulation::ArticulationBody>,
    /// Phase 2 (fluid SPH ↔ rigid): per-fluid collision proxies. When a fluid has
    /// collision coupling enabled (via `fluid_enable_collision`), each particle is
    /// backed by a dynamic `RigidBody` + `Ball` collider, parallel to
    /// `FluidWorld.particles`. The integration layer syncs particle poses into these
    /// proxies before the rigid step and reads the contacted poses back afterwards.
    /// Keyed by fluid id (its `Vec` index in `fluids`). Unlike soft-body proxies,
    /// fluid proxies keep the default (all-groups) collision filter so that fluid
    /// particles collide with each other (maintaining incompressibility) and with
    /// rigid terrain/entities.
    pub(crate) fluid_proxies:
        std::collections::HashMap<u32, Vec<Option<rapier3d::prelude::RigidBodyHandle>>>,
    /// One-way GPU latch of `world_disable_fluid_gpu`: once set, every fluid of
    /// this world stays on the CPU, including fluids created in `fluid_create`
    /// afterwards. `fluid_set_gpu_mode` refuses `AUTO` while it is set.
    pub(crate) fluid_gpu_world_disabled: bool,
    /// One-way per-fluid GPU latches of `fluid_disable_gpu`, keyed by fluid id
    /// (the index in `fluids`; ids are never reused because no entry removes a
    /// fluid).
    pub(crate) fluid_gpu_latched: std::collections::HashSet<u32>,
    /// Phase 3 (skinned soft body): skeleton bindings for linear-blend skinning.
    /// Keyed by soft-body id. Each entry maps a set of bone rigid bodies to
    /// per-particle weight bindings; `world_step` applies the skinning (driving
    /// particle positions from the live bone transforms) after the soft-body
    /// integration step.
    pub(crate) skin_bindings:
        std::collections::HashMap<u32, crate::rapier::soft_body::SkeletonBinding>,
    /// Character bodies (kinematic rigid body + `KinematicCharacterController`).
    /// Keyed by a stable id assigned at creation.
    pub(crate) character_bodies: IdRegistry<crate::rapier::character_body::CharacterBody>,
    /// Sensor trigger zones (sensor collider + overlap tracking). Keyed by a
    /// stable id assigned at creation.
    pub(crate) sensor_zones: IdRegistry<crate::rapier::sensor::SensorZone>,
    /// Ray-cast vehicle controllers. Keyed by a stable id assigned at
    /// creation.
    pub(crate) vehicle_controllers: IdRegistry<crate::rapier::vehicle::VehicleController>,
    /// Tire model controllers (Pacejka-style tire physics for vehicles).
    /// Keyed by a stable id assigned at creation.
    pub(crate) tire_models: IdRegistry<crate::rapier::tire_model::TireModel>,
    /// PD/PID servo bodies (dynamic rigid body + velocity-level servo
    /// controller). Keyed by a stable id assigned at creation.
    pub(crate) servo_bodies: IdRegistry<crate::rapier::servo_body::ServoBody>,
    /// DC-motor circuits coupled to rigid bodies.
    pub(crate) motor_circuits: IdRegistry<crate::rapier::circuit_motor::MotorCircuitEntity>,
    /// Fracture mesh bodies (composite rigid bodies that can fracture).
    /// Keyed by a stable id assigned at creation.
    pub(crate) fracture_mesh_bodies: IdRegistry<crate::rapier::fracture_mesh::FractureMeshBody>,
    /// Hair/fur systems (hair strands attached to rigid bodies). Keyed by a
    /// stable id assigned at creation.
    pub(crate) hair_systems: IdRegistry<crate::rapier::hair::HairSystem>,
    /// Rope knot/weaving systems (per-strand soft bodies with collision
    /// proxies). Keyed by a stable id assigned at creation.
    pub(crate) rope_knots: IdRegistry<crate::rapier::rope_knot::RopeKnotSystem>,
    /// Phase 5d: per-soft-body voxel→particle mapping so a dug-out voxel cell can
    /// be mapped back to the exact particle index to remove via `soft_body_voxel_dig`.
    /// Keyed by `SoftBodyId.0`; populated only by `soft_body_voxel_build`.
    pub(crate) voxel_soft_meta:
        std::collections::HashMap<u32, crate::rapier::soft_body::VoxelSoftMeta>,
    /// Phase 5f: per-soft-body collision proxies. When a soft body has collision
    /// coupling enabled (`SoftBody.collide == true`), each free particle is backed
    /// by a dynamic `RigidBody` + `Ball` collider (keyed by `SoftBodyId.0`, parallel
    /// to `SoftBody.particles`). The integration layer syncs particle forces/poses
    /// into these proxies before the rigid-body step and reads the contacted poses
    /// back afterwards. Pinned particles (inv_mass == 0) have no proxy (`None`).
    pub(crate) soft_body_proxies:
        std::collections::HashMap<u32, Vec<Option<rapier3d::prelude::RigidBodyHandle>>>,
    pub(crate) hooks: crate::rapier::events::CallbackPhysicsHooks,
    pub(crate) events: Arc<crate::rapier::events::CollectingEventHandler>,
    /// World query lock. Acquired (read) by the synchronous query entry points
    /// (`query.rs`/`controller.rs`/`joints.rs`) so a caller inspecting the world
    /// mid-frame does not race the `world_step` integration. Restored after a
    /// refactor dropped the field while leaving its (no-op) acquire sites in place.
    pub(crate) force_registry: ForceRegistry,
    /// Active terrain-gravity source (polyhedron / DEM / lunar-mascon), if any.
    /// Mirrors the registered `TerrainGravity` force law so the character
    /// controller can sample local gravity per-frame without re-parsing the law.
    pub(crate) terrain_gravity_source: Option<TerrainGravitySource>,
    /// Whether `world_step` clears every dynamic body's accumulated user force
    /// (`add_force` / `add_force_at_point`) once the step has integrated it into
    /// velocity. See [`world_set_clear_user_force_after_step`].
    pub(crate) clear_user_force_after_step: bool,
    /// Whether `world_step` clears every dynamic body's accumulated user torque
    /// once the step has integrated it into angular velocity. See
    /// [`world_set_clear_user_torque_after_step`].
    pub(crate) clear_user_torque_after_step: bool,
    /// Optional two-region bridge: native data is written into `read`;
    /// `write` is reserved for the Java command queue.
    pub(crate) double_buffer: Option<WorldDoubleBuffer>,
    /// Natural-disaster sources (typhoon / tornado / hailstorm) driving the
    /// `disaster_*` FFI. Keyed by a stable id assigned at creation.
    pub(crate) disasters: IdRegistry<crate::rapier::disasters::Disaster>,
    /// Volcanic-eruption sources driving the `volcano_*` FFI. Keyed by a
    /// stable id assigned at creation.
    pub(crate) volcanoes: IdRegistry<crate::rapier::volcano::Volcano>,
    /// Per-body thermal / melt state for the volcano module, keyed by the
    /// `RigidBodyHandleRaw`. Entries for removed bodies are pruned lazily.
    pub(crate) volcano_bodies:
        std::collections::HashMap<RigidBodyHandleRaw, crate::rapier::volcano::VolcanoBody>,
    /// Handles this world actually minted: rigid bodies and colliders, in their
    /// raw (ABI) encoding. The raw encoding carries no world identity, so a
    /// handle from a twin world decodes to the same slot; these registries are
    /// the authoritative membership test that the entity entry points consult
    /// before touching the arena. Over-registration is harmless (the arena still
    /// rejects the handle), but a missing entry would reject a valid handle, so
    /// every insert path registers. The removal paths unregister, and the
    /// sets are `pub` (like `bodies` / `colliders`) so the test mirror can
    /// assert that a removal really shrinks them.
    pub live_bodies: std::collections::HashSet<RigidBodyHandleRaw>,
    pub live_colliders: std::collections::HashSet<crate::rapier::ffi::ColliderHandleRaw>,
    /// Live impulse-joint handles, same purpose as the two sets above: a handle
    /// that came from another world must be rejected instead of silently
    /// addressing whatever occupies that slot here.
    pub live_joints: std::collections::HashSet<crate::rapier::ffi::ImpulseJointHandleRaw>,
    /// Live multibody-joint handles. Multibody joints live in their own rapier
    /// arena with their own index/generation space, so they need their own set:
    /// an impulse-joint handle must not be accepted here even when the packed
    /// numbers happen to collide.
    pub live_multibody_joints: std::collections::HashSet<rapier3d::prelude::MultibodyJointHandle>,
    /// This world's Minecraft terrain material table, if the host pushed one via
    /// `world_set_global_tables`. The process-global slot still exists for the
    /// published `set_global_tables` / `terrain_collider_builder_create` pair;
    /// this field is what makes two worlds independent.
    pub(crate) minecraft_tables: std::sync::Mutex<Option<crate::rapier::minecraft::MaterialTable>>,
    /// Last gravity cross-validation divergence pair count for this world.
    /// Previously a process-wide `static`, so two live worlds overwrote each
    /// other's diagnostic value; it now rides out of the force laws on the
    /// `ForceFacade` and is stored here once per `world_step`.
    pub(crate) divergence_count: std::sync::atomic::AtomicU64,
    /// This world's shared-memory arena, once `world_create_shared_arena` made
    /// one. Absent from a build without the `arena` feature: there is no
    /// implementation to hold, and every entry that would read it refuses.
    #[cfg(feature = "arena")]
    pub(crate) shared_arena: Option<Box<crate::rapier::shared_arena::SharedPhysicsArena>>,
    /// Per-collider voxel source grid for in-place voxel edits. Keyed by the
    /// `ColliderHandleRaw` returned at insert time; populated only for
    /// colliders built from a voxel builder. Empty for non-voxel colliders.
    pub(crate) voxel_grids: std::collections::HashMap<
        crate::rapier::ffi::ColliderHandleRaw,
        crate::rapier::voxel::VoxelCache,
    >,
    /// Persistent per-frame work buffers — cleared and reused each `world_step`.
    pub(crate) buffers: FrameWorkBuffers,
    /// Relative force feature: per-body enabled state and local attachment point.
    #[cfg(feature = "relative-force")]
    pub(crate) relative_force: DashMap<RigidBodyHandleRaw, (bool, Vec3)>,
}

impl PhysicsWorld {
    /// Resize the two bridge regions to the current body/collider/joint counts.
    /// Returns `true` when the regions were reallocated.
    pub(crate) fn ensure_double_buffer_layout(&mut self) -> bool {
        if self.double_buffer.is_none() {
            return false;
        }
        let bodies = self.bodies.len();
        let colliders = self.colliders.len();
        let joints = self.impulse_joints.len() + self.multibody_joints.iter().count();
        self.double_buffer
            .as_mut()
            .is_some_and(|buffer| buffer.ensure_layout(bodies, colliders, joints))
    }

    /// Write the current world state into the read region.
    pub(crate) fn refresh_double_buffer_read(&mut self) {
        if self.double_buffer.is_none() {
            return;
        }
        self.ensure_double_buffer_layout();
        let Some(buffer) = self.double_buffer.as_mut() else {
            return;
        };
        buffer.write_read_frame(&self.bodies, &self.colliders, &self.impulse_joints);
    }

    fn region_handles(&self, center: Vector, radius: f64, dt: f64) -> Vec<RigidBodyHandle> {
        let mut cache = self.body_spatial_index.lock();
        let state =
            cache.get_or_insert_with(|| RegionIndexState::new(&self.bodies, &self.colliders));
        state.index.sync(&self.bodies, &self.colliders, dt);
        // Keep the mirror cursor in lockstep with the index's private one so
        // the end-of-step sweep can name the increment a later `sync` will
        // consume (s218).
        state.journal_cursor = self.bodies.spatial_changes().len();
        state.index.query(center, radius, dt)
    }

    pub(crate) fn new(gravity: Vec3) -> Self {
        let integration_parameters = IntegrationParameters {
            dt: 1.0 / 60.0,
            num_solver_iterations: 4,
            max_ccd_substeps: 4,
            normalized_prediction_distance: 0.005,
            num_internal_stabilization_iterations: 4,
            normalized_max_corrective_velocity: 1.0,
            warmstart_coefficient: 0.5,
            ..IntegrationParameters::default()
        };

        let events = Arc::new(crate::rapier::events::CollectingEventHandler::default());
        Self {
            body_spatial_index: parking_lot::Mutex::new(None),
            regions: Vec::new(),
            simulation_domains: std::collections::HashMap::new(),
            inactive_domains: std::collections::HashSet::new(),
            region_tick: 0,
            region_version: 0,
            region_order_version: u64::MAX,
            region_order: Vec::new(),
            region_desired: std::collections::HashMap::new(),
            region_selected: std::collections::HashSet::new(),
            region_due: Vec::new(),
            runtime_settings: WorldRuntimeSettings::default(),
            default_collision_mode: super::collision_mode::WorldCollisionMode::Simple,
            pipeline: PhysicsPipeline::new(),
            gravity: vec3_to_rapier(gravity),
            integration_parameters,
            // s217 defaults: fixed stepping off, so a world that never calls
            // `world_set_fixed_step` keeps the historical variable-step
            // behaviour bit for bit.
            fixed_dt: None,
            max_substeps: DEFAULT_MAX_SUBSTEPS,
            step_accumulator: 0.0,
            dropped_fixed_steps: 0,
            islands: IslandManager::new(),
            broad_phase: BroadPhaseBvh::new(),
            narrow_phase: NarrowPhase::new(),
            bodies: {
                let mut bodies = RigidBodySet::new();
                bodies.enable_spatial_change_tracking();
                bodies
            },
            colliders: ColliderSet::new(),
            impulse_joints: ImpulseJointSet::new(),
            multibody_joints: MultibodyJointSet::new(),
            ccd_solver: CCDSolver::new(),
            soft_bodies: SoftBodySet::new(),
            upstream_soft_bodies: rapier3d::dynamics::SoftBodySet::new(),
            soft_backend: crate::rapier::soft_upstream::SoftBodyBackend::Upstream,
            soft_upstream_slots: std::collections::HashMap::new(),
            soft_pipeline_config: rapier3d::dynamics::soft_pipeline::SoftPipelineConfig::default(),
            soft_pipeline_budget: crate::rapier::soft_pipeline::SoftPipelineBudget::default(),
            soft_gpu_world_disabled: false,
            fluids: Vec::new(),
            granular_bodies: Vec::new(),
            granular_proxies: std::collections::HashMap::new(),
            articulations: IdRegistry::new(),
            granular_dig_spawn: None,
            debug_recording: None,
            fluid_proxies: std::collections::HashMap::new(),
            fluid_gpu_world_disabled: false,
            fluid_gpu_latched: std::collections::HashSet::new(),
            skin_bindings: std::collections::HashMap::new(),
            character_bodies: IdRegistry::new(),
            sensor_zones: IdRegistry::new(),
            vehicle_controllers: IdRegistry::new(),
            tire_models: IdRegistry::new(),
            hair_systems: IdRegistry::new(),
            rope_knots: IdRegistry::new(),
            servo_bodies: IdRegistry::new(),
            motor_circuits: IdRegistry::new(),
            fracture_mesh_bodies: IdRegistry::new(),
            voxel_soft_meta: std::collections::HashMap::new(),
            soft_body_proxies: std::collections::HashMap::new(),
            hooks: crate::rapier::events::CallbackPhysicsHooks::new(events.clone()),
            events,
            force_registry: ForceRegistry::new(),
            terrain_gravity_source: None,
            // Historical behaviour: a user force acts for exactly one step, a
            // user torque keeps acting until an explicit reset entry is called.
            clear_user_force_after_step: true,
            clear_user_torque_after_step: false,
            double_buffer: None,
            disasters: IdRegistry::new(),
            volcanoes: IdRegistry::new(),
            volcano_bodies: std::collections::HashMap::new(),
            live_bodies: std::collections::HashSet::new(),
            live_colliders: std::collections::HashSet::new(),
            live_joints: std::collections::HashSet::new(),
            live_multibody_joints: std::collections::HashSet::new(),
            minecraft_tables: std::sync::Mutex::new(None),
            divergence_count: std::sync::atomic::AtomicU64::new(0),
            #[cfg(feature = "arena")]
            shared_arena: None,
            voxel_grids: std::collections::HashMap::new(),
            buffers: FrameWorkBuffers::default(),
            #[cfg(feature = "relative-force")]
            relative_force: DashMap::new(),
        }
    }

    /// Enable or disable collision detection between two specific colliders,
    /// regardless of their collision groups, solver hooks, or whether they are
    /// connected by a joint.  Forwards to the narrow-phase's per-pair filter.
    pub(crate) fn set_collision_enabled(
        &mut self,
        c1: ColliderHandle,
        c2: ColliderHandle,
        enabled: bool,
    ) {
        if enabled {
            self.narrow_phase.enable_collision(c1, c2);
        } else {
            self.narrow_phase.disable_collision(c1, c2);
        }
    }
}

/// Create a new physics world.
///
/// Gravity must be finite: a non-finite component is rejected with
/// `ERR_INVALID_ARGUMENT` and null is returned, exactly like
/// `world_set_gravity` rejects it. Substituting zero gravity instead hid a
/// caller bug for the whole lifetime of the world — the result looked like a
/// valid world that simply never falls.
///
/// The returned pointer is owned by Rust; release it with `world_destroy`.
///
/// # Safety
/// No pointer arguments are dereferenced.  The returned pointer is owned by
/// Rust and must be released exactly once with `world_destroy`.
#[unsafe(no_mangle)]
pub extern "C" fn world_create(gravity: Vec3) -> *mut WorldHandle {
    ffi_guard(std::ptr::null_mut(), || {
        if !vec3_finite(gravity) {
            set_error(ERR_INVALID_ARGUMENT, "gravity must be finite");
            return std::ptr::null_mut();
        }

        // Install the GPU device factory once per process. Every world creation
        // passes here, which is the earliest point that is guaranteed to run before
        // the first step; without it a deployment that ships a GPU library but never
        // calls a gpu* entry would report a missing library it actually has.
        crate::rapier::gpu::ensure_installed();
        WorldHandle::create(PhysicsWorld::new(gravity))
    })
}

/// Destroy a physics world created by `world_create`.
///
/// A null pointer reports `ERR_NULL_POINTER` and does nothing. The handle is
/// checked against the live-world registry before anything is freed, so a second
/// `world_destroy` on the same pointer reports `ERR_INVALID_ARGUMENT` instead of
/// freeing an allocation twice.
///
/// # Safety
/// `world` must be a pointer returned by `world_create` (or null) and must not
/// be used again after this call.
#[unsafe(no_mangle)]
pub extern "C" fn world_destroy(world: *mut WorldHandle) {
    ffi_guard((), || unsafe { destroy_world(world) })
}

/// Advance the simulation by `delta_seconds`. Valid range is `(0, 1]`
/// (`MAX_STEP_SECONDS`); anything else is rejected with `ERR_INVALID_ARGUMENT`
/// and the world is left untouched.
///
/// `world_step` returns `()` so a rejected call cannot be reported through a
/// sentinel. The error slot is the only channel — it is written here so a host
/// that steps with a NaN / non-positive / too-large `dt` can tell that nothing
/// happened instead of silently losing a frame.
///
/// # Safety
/// `world` must be a valid pointer returned by `world_create` and not yet destroyed.
#[unsafe(no_mangle)]
pub extern "C" fn world_step(world: *mut WorldHandle, delta_seconds: f64) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return;
        };
        if !delta_seconds.is_finite() || delta_seconds <= 0.0 || delta_seconds > MAX_STEP_SECONDS {
            set_error(
                ERR_INVALID_ARGUMENT,
                "world_step: delta_seconds must be finite and in (0, 1]",
            );
            return;
        }

        // Thread-contract guard (see the `events` module docs): refuse to step
        // while an init-time event call holds the producer cache — stepping
        // would race its exclusive access. The Arc is cloned to a local so the
        // guard does not pin a borrow of `world` for the whole step body
        // (fracture-mesh auto-fracturing below needs `&mut WorldHandle`).
        let events = std::sync::Arc::clone(&world.inner.events);
        let Some(_step_guard) = events.step_guard() else {
            set_error(
                ERR_UNSUPPORTED,
                "world_step during event ring/callback init",
            );
            return;
        };

        // s217 fixed-timestep accumulator. The default (`fixed_dt == None`)
        // keeps the published behaviour bit for bit: one call runs one frame
        // of exactly `delta_seconds`. With a fixed `dt` the host frames are
        // banked and the world advances in exact `dt` substeps, so a frame
        // hitch changes the substep count instead of the step length.
        let (substeps, step_dt) = match world.inner.fixed_dt {
            None => (1u64, delta_seconds),
            Some(fixed) => {
                let banked = world.inner.step_accumulator + delta_seconds;
                // A decimal multiple such as 0.3 / 0.1 may land one ULP below
                // an integer. Only snap that boundary, never bias every quotient.
                let quotient = banked / fixed;
                let available = if quotient.next_up() == quotient.ceil() {
                    quotient.ceil()
                } else {
                    quotient.floor()
                };
                let clamp = world.inner.max_substeps.max(1) as f64;
                let run = available.min(clamp);
                // The remainder the clamp discarded is dropped for real: the
                // accumulator keeps only the fraction of one substep, so the
                // refused substeps are not carried into the next call. Banking
                // them (the old behaviour) counted the same time again on every
                // following frame and left a catch-up backlog that never
                // drained. `world_step` returns `()`, so the counter is the only
                // channel, and a drop is not an error - the error slot stays
                // untouched.
                let dropped = (available - run) as u64;
                world.inner.dropped_fixed_steps =
                    world.inner.dropped_fixed_steps.saturating_add(dropped);
                world.inner.step_accumulator = (banked - available * fixed).max(0.0);
                (run as u64, fixed)
            }
        };
        for _ in 0..substeps {
            step_frame(world, step_dt);
        }
    })
}

/// One full simulation frame of the world, at the timestep `dt` already
/// written into `integration_parameters.dt` by the caller.
///
/// `world_step` is the published entry point: it validates the host `dt`,
/// applies the s217 fixed-timestep accumulator and calls this once per fixed
/// substep (exactly once, with the host `dt`, while fixed stepping is off).
/// Everything a frame owns - the ingress drain, the region tick, the force
/// facade, the pipeline step, the soft/fluid/granular advance, the end-of-step
/// user-force cleanup and the end-of-step sinks - runs here, so two
/// `world_step(0.016)` calls and one `world_step(0.032)` call under
/// `fixed_dt = 0.016` execute the very same sequence of frames.
fn step_frame(world: &mut WorldHandle, dt: f64) {
    #[cfg(feature = "profiler")]
    let profile = std::env::var_os("MPS_STEP_PROFILE").is_some();
    #[cfg(feature = "profiler")]
    let profile_start = std::time::Instant::now();

    world.inner.integration_parameters.dt = dt;
    world.inner.region_tick = world.inner.region_tick.wrapping_add(1);
    let tick = world.inner.region_tick;

    // Drain the lock-free force/torque ingress before any force law reads
    // the accumulators. The entries that queued these commands never took
    // the gate, so this drain is the only place they touch the world.
    {
        let ingress = &world.ingress;
        let inner = &mut world.inner;
        ingress.drain_into_with_wake(ingress.published(), |kind, handle, value, wake_up| {
            crate::rapier::rigid_body::apply_ingress_command(inner, kind, handle, value, wake_up)
        });
    }

    if world.inner.region_order_version != world.inner.region_version {
        world.inner.region_order = (0..world.inner.regions.len()).collect();
        world
            .inner
            .region_order
            .sort_by_key(|&i| world.inner.regions[i].priority);
        world.inner.region_order_version = world.inner.region_version;
    }
    // s218: the due list reuses the world-owned scratch buffer instead of
    // collecting a fresh `Vec` every step.
    let mut due = std::mem::take(&mut world.inner.region_due);
    due.clear();
    due.extend(
        world
            .inner
            .region_order
            .iter()
            .filter_map(|&i| world.inner.regions.get(i).copied())
            .filter(|r| tick.is_multiple_of(r.step_interval as u64)),
    );
    apply_region_states(&mut world.inner, &due, dt);
    world.inner.region_due = due;

    // --- Arena: drain Java commands before applying forces ---
    // Java writes forces/set-poses/impulses via shared memory, Rust reads them here.
    // Without the `arena` feature no arena can exist (creation refuses), so
    // the drain and the buffers that feed it are compiled out entirely.
    #[cfg(feature = "arena")]
    if let Some(ref arena) = world.inner.shared_arena
        && arena.pending_command_count() != 0
    {
        // Rebuild the arena-index → handle map on every drain.
        //
        // This used to be incremental, keyed off `bodies.len()`: the
        // map was reused whenever the count was unchanged, on the
        // theory that "same count ⇒ same iteration order". That does
        // not hold. Rapier's body set is a slot arena, so a
        // remove-then-insert pair between two steps leaves the length
        // identical while shifting which handle sits at which arena
        // index. The stale map then pointed every command at a dead
        // handle, `bodies.get_mut` returned `None`, and the command
        // was dropped in silence — no error code, no log, just a
        // force that never arrived.
        //
        // Rebuilding is O(n) and only runs when the arena actually
        // delivered commands, so the steady-state cost is one push per
        // body per draining frame — negligible next to a physics step,
        // and correctness beats the micro-optimisation.
        let n_bodies = world.inner.bodies.len();
        {
            let idx = &mut world.inner.buffers.arena_idx_map;
            idx.clear();
            idx.reserve(n_bodies);
            for (h, _) in world.inner.bodies.iter() {
                idx.push(Some(h));
            }
        }
        world.inner.buffers.arena_idx_map_body_count = n_bodies;
        // Protocol v3: the arena validates the host's declared protocol,
        // applies every command completely or rejects it, and counts the
        // rejections (see `shared_arena::payload::apply_pending_commands`).
        arena.apply_pending_commands(&mut world.inner.bodies, &world.inner.buffers.arena_idx_map);
    }

    // --- Physics-hook setup (P1.8 Coulomb law + s219 external hooks) ---
    // Which `ActiveHooks` bits the registered hooks require on every collider:
    // rapier consults `filter_contact_pair`, `filter_intersection_pair` and
    // `modify_solver_contacts` only for pairs where at least one collider
    // carries the matching bit, so a registration must stamp the world. The
    // synchronization below keeps `hooks_applied_bits` equal to the
    // requirement: it adds the missing bits and drops the stale ones, and in
    // steady state collapses to O(1) (skipped while the requirement, the
    // collider count and the dirty flag are all unchanged). A rescan is
    // triggered by the first frame, a law-or-hook switch (the setters set
    // dirty) and a collider count change (insert/remove), so colliders
    // inserted while a hook is registered are covered too.
    //
    // Clearing must remove exactly the bits this sync applied and no others:
    // a host may have set hook bits of its own through the collider param
    // channel, and stomping those would change behaviour behind its back.
    // Leaving `MODIFY_SOLVER_CONTACTS` on after the Coulomb law is gone would
    // keep the solver-contact callback live for every collider with nothing
    // left to serve it, which the requirement-based clear prevents.
    let custom = world.inner.events.custom_physics();
    let coulomb_active = custom
        .coulomb_friction
        .is_some_and(|law| law.enabled.0 != 0);
    let required_hooks = world.inner.hooks.required_active_hooks(coulomb_active);
    if world.inner.buffers.coulomb_hook_dirty
        || world.inner.colliders.len() != world.inner.buffers.coulomb_hook_last_collider_count
        || required_hooks != world.inner.buffers.hooks_applied_bits
    {
        let stale = world
            .inner
            .buffers
            .hooks_applied_bits
            .difference(required_hooks);
        // A new collider may lack every required bit even when the global
        // requirement has stayed constant since the previous step.
        if !stale.is_empty() || !required_hooks.is_empty() {
            for (_, collider) in world.inner.colliders.iter_mut() {
                let mut hooks = collider.active_hooks();
                if !stale.is_empty() {
                    hooks = hooks.difference(stale);
                }
                collider.set_active_hooks(hooks.union(required_hooks));
            }
        }
        world.inner.buffers.hooks_applied_bits = required_hooks;
        world.inner.buffers.coulomb_hook_last_collider_count = world.inner.colliders.len();
        world.inner.buffers.coulomb_hook_dirty = false;
    }

    #[cfg(feature = "profiler")]
    let before_forces = profile_start.elapsed();
    // --- Force facade: the single entry-point for all force application ---
    // O1 fix: reuse persistent body_log (Vec-indexed by handle) instead of HashMap.
    // Take ownership of the buffers, use them, then put them back.
    let mut body_log = std::mem::take(&mut world.inner.buffers.body_log);
    let mut pending_forces = std::mem::take(&mut world.inner.buffers.pending_forces);
    let mut friction_work = std::mem::take(&mut world.inner.buffers.friction_work);
    let mut scratch_force_pairs = std::mem::take(&mut world.inner.buffers.scratch_force_pairs);
    let mut scratch_force_pairs_alt =
        std::mem::take(&mut world.inner.buffers.scratch_force_pairs_alt);
    let mut scratch_body_data = std::mem::take(&mut world.inner.buffers.scratch_body_data);
    // Seed the side-channel scalar from the world so a step in which no
    // cross-validation law runs keeps the last value instead of zeroing it.
    let previous_divergence = world
        .inner
        .divergence_count
        .load(std::sync::atomic::Ordering::Relaxed);
    let mut facade = ForceFacade::new(
        &mut world.inner.bodies,
        &mut world.inner.colliders,
        &world.inner.narrow_phase,
        world.inner.integration_parameters.dt,
        &mut body_log,
        &mut pending_forces,
        &mut friction_work,
        &mut scratch_force_pairs,
        &mut scratch_force_pairs_alt,
        &mut scratch_body_data,
    );

    facade.divergence_count = previous_divergence;
    // 1. Registered ForceLaw list (from new system)
    world.inner.force_registry.apply_all(&mut facade);

    // 2. Backward-compat: old unregistered external-force law setter path
    //   Work around borrowck by copying body handles/positions, then replaying forces through facade.
    crate::rapier::events::apply_custom_external_forces_with_facade(&custom, &mut facade);

    // 3. Backward-compat: old unregistered body-interaction path
    //   Same approach: compute forces first (immutable reads), then replay.
    crate::rapier::interaction::apply_body_interactions_with_facade(
        &world.inner.force_registry,
        &custom,
        &mut facade,
    );

    // 4. Drain the facade frame-log into a report and write it to events
    let force_report = facade.drain_report();
    world.inner.divergence_count.store(
        facade.divergence_count,
        std::sync::atomic::Ordering::Relaxed,
    );
    // P1+P5 fix: put drained buffers back for next frame reuse
    let empty_log = std::mem::take(facade.body_log);
    world.inner.buffers.body_log = empty_log;
    world.inner.buffers.pending_forces = std::mem::take(facade.pending_forces);
    world.inner.buffers.friction_work = std::mem::take(facade.friction_work);
    world.inner.buffers.scratch_force_pairs = std::mem::take(facade.scratch_force_pairs);
    world.inner.buffers.scratch_force_pairs_alt = std::mem::take(facade.scratch_force_pairs_alt);
    world.inner.buffers.scratch_body_data = std::mem::take(facade.scratch_body_data);
    if force_report
        .contributions
        .values()
        .any(|c| c.body_count > 0)
    {
        world
            .inner
            .events
            .set_last_custom_physics_report(force_report.to_legacy_report());
    }
    #[cfg(feature = "profiler")]
    let after_forces = profile_start.elapsed();

    // Upstream backend: mirror the authoritative data into a rapier `SoftBody`; pose and
    // external force advance the upstream body, the real solve happens in `pipeline.step` below, and `collect` writes back after the step.
    crate::rapier::soft_upstream::prepare(
        &mut world.inner.soft_bodies,
        &mut world.inner.upstream_soft_bodies,
        &mut world.inner.soft_upstream_slots,
        &mut world.inner.islands,
        &mut world.inner.bodies,
        &mut world.inner.colliders,
        &mut world.inner.impulse_joints,
        &mut world.inner.multibody_joints,
    );

    // Soft-body pipeline budget gate: the SoA gather, the edge stream, the strain
    // limiter and the cancellation pass are opt-in, and a scene larger than the
    // configured particle/edge budget must not pay for them. The gate measures the
    // authority data once per step and only touches the pipeline when the decision
    // changes; a world with no cap set is skipped entirely, so the default costs one
    // branch.
    if world.inner.soft_pipeline_budget.is_capped() {
        let gated = world
            .inner
            .soft_pipeline_budget
            .measure(&world.inner.soft_bodies);
        if gated != world.inner.soft_pipeline_budget.gated {
            let config = if gated {
                rapier3d::dynamics::soft_pipeline::SoftPipelineConfig::default()
            } else {
                world.inner.soft_pipeline_config
            };
            world.inner.pipeline.soft_pipeline.set_config(config);
            world.inner.soft_pipeline_budget.gated = gated;
        }
        if gated {
            world.inner.soft_pipeline_budget.skipped_steps = world
                .inner
                .soft_pipeline_budget
                .skipped_steps
                .saturating_add(1);
        }
    }

    // Phase 2 (fluid SPH ↔ rigid): sync each coupled fluid's particle poses into
    // its collision proxies *before* the rigid step, so the narrow-phase sees the
    // current particle positions/velocities and resolves contacts against terrain.
    for (fi, fluid) in world.inner.fluids.iter().enumerate() {
        #[allow(clippy::collapsible_if)]
        if let Some(proxies) = world.inner.fluid_proxies.get(&(fi as u32)) {
            for (pi, ph) in proxies.iter().enumerate() {
                if let (Some(h), Some(p)) = (ph, fluid.particles.get(pi)) {
                    // `get_mut_internal`: this is an internal pose sync, not a user
                    // change — it must not push the proxy into `modified_bodies` every
                    // step (next-step user-changes handling + CCD fixed-target cache
                    // invalidation). Wake-up comes from `set_translation(_, true)`
                    // below, not from the accessor.
                    if let Some(rb) = world.inner.bodies.get_mut_internal(*h) {
                        rb.set_translation(p.pos, true);
                        rb.set_linvel(p.vel, true);
                    }
                }
            }
        }
    }

    // Phase 38 (granular DEM ↔ rigid): sync each granular particle's pose
    // into its collision proxy before the rigid step, mirroring fluids.
    for (gi, proxies) in world.inner.granular_proxies.iter() {
        if let Some(g) = world.inner.granular_bodies.get(*gi as usize) {
            for (pi, ph) in proxies.iter().enumerate() {
                if let Some(p) = g.particles.get(pi)
                    && let Some(h) = ph
                    // `get_mut_internal`: internal pose sync, not a user change — see
                    // the fluid block above for why this must not touch
                    // `modified_bodies`. Wake-up comes from `set_translation(_, true)`.
                    && let Some(rb) = world.inner.bodies.get_mut_internal(*h)
                {
                    rb.set_translation(p.pos, true);
                    rb.set_linvel(p.vel, true);
                }
            }
        }
    }

    world.inner.pipeline.step(
        world.inner.gravity,
        &world.inner.integration_parameters,
        &mut world.inner.islands,
        &mut world.inner.broad_phase,
        &mut world.inner.narrow_phase,
        &mut world.inner.bodies,
        &mut world.inner.colliders,
        &mut world.inner.impulse_joints,
        &mut world.inner.multibody_joints,
        &mut world.inner.upstream_soft_bodies,
        &mut world.inner.ccd_solver,
        &world.inner.hooks,
        &*world.inner.events,
    );
    #[cfg(feature = "profiler")]
    let after_pipeline = profile_start.elapsed();

    // Upstream soft-body backend: the solve happens inside `pipeline.step`; here the
    // solution is written back into the authoritative data so the `soft_body_*` readers (particles/energy/volume) see this step.
    crate::rapier::soft_upstream::collect(
        &mut world.inner.soft_bodies,
        &world.inner.upstream_soft_bodies,
        &world.inner.soft_upstream_slots,
    );

    // Phase 5f: read the contacted proxy poses back into the soft-body particles
    // so collision response propagates into the soft body (free particles only;
    // `SoftBody::step` is a no-op for `collide` bodies).
    for (sid_u32, proxies) in &world.inner.soft_body_proxies {
        let sid = SoftBodyId(*sid_u32);
        let Some(soft) = world.inner.soft_bodies.get_mut(sid) else {
            continue;
        };
        if !soft.collide {
            continue;
        }
        for (i, p) in soft.particles.iter_mut().enumerate() {
            let Some(Some(rb_h)) = proxies.get(i) else {
                continue;
            };
            let Some(rb) = world.inner.bodies.get(*rb_h) else {
                continue;
            };
            #[allow(clippy::clone_on_copy)]
            {
                p.pos = rb.translation().clone();
                p.vel = rb.linvel().clone();
            }
        }
    }

    #[cfg(feature = "profiler")]
    if profile {
        eprintln!(
            "world_step profile: pre_force={before_forces:?}, forces={:?}, pipeline={:?}, post_pipeline={:?}, total={:?}",
            after_forces.saturating_sub(before_forces),
            after_pipeline.saturating_sub(after_forces),
            profile_start.elapsed().saturating_sub(after_pipeline),
            profile_start.elapsed(),
        );
    }

    // The bound particles follow the rigid body through the upstream soft body's own
    // attachment mechanism: `collect` already wrote the upstream solution back, so the fork's manual follow-up is gone.

    // Fracture mesh auto impact damage: accumulate this step's solver
    // contact impulses into every enabled fracture mesh body and
    // auto-fracture the ones past threshold. O(1) when none enabled.
    crate::rapier::fracture_mesh::accumulate_impact_damage(world);

    // Phase 0 (fluid SPH): advance every fluid particle cloud independently,
    // after the rigid-body pipeline. No rigid coupling yet.
    let dt = world.inner.integration_parameters.dt;
    for fluid in &mut world.inner.fluids {
        fluid.step(dt);
    }
    // Phase 2 (fluid SPH ↔ rigid): read the contacted proxy poses back into the
    // particles so collision response (against terrain/entities) propagates into
    // the fluid. Runs after `fluid.step` so the SPH integration happens first.
    // Ordering asymmetry with granular (next block) is intentional: fluid reads
    // back AFTER `fluid.step` — SPH integrates first and collision response
    // overwrites its result; granular reads back BEFORE `granular.step` — the DEM
    // integrator runs on top of the collision response.
    for (fi, fluid) in world.inner.fluids.iter_mut().enumerate() {
        #[allow(clippy::collapsible_if)]
        if let Some(proxies) = world.inner.fluid_proxies.get(&(fi as u32)) {
            for (pi, ph) in proxies.iter().enumerate() {
                if let Some(h) = ph {
                    if let Some(rb) = world.inner.bodies.get(*h) {
                        if let Some(p) = fluid.particles.get_mut(pi) {
                            p.pos = rb.translation();
                            p.vel = rb.linvel();
                        }
                    }
                }
            }
        }
    }

    // Phase 38 (granular DEM ↔ rigid): read the contacted proxy poses back
    // into the particles (collision response), then run the DEM integrator
    // on the corrected cloud — gravity + inter-particle repulsion apply on
    // top of the collision response, and nothing is overwritten.
    // Ordering asymmetry with fluid (previous block) is intentional: granular
    // reads back BEFORE `granular.step` — the DEM integrator runs on top of the
    // collision response; fluid reads back AFTER `fluid.step` — SPH integrates
    // first and collision response overwrites its result.
    for (gi, proxies) in world.inner.granular_proxies.iter() {
        if let Some(g) = world.inner.granular_bodies.get_mut(*gi as usize) {
            for (pi, ph) in proxies.iter().enumerate() {
                if let Some(p) = g.particles.get_mut(pi)
                    && let Some(h) = ph
                    && let Some(rb) = world.inner.bodies.get(*h)
                {
                    p.pos = rb.translation();
                    p.vel = rb.linvel();
                }
            }
        }
    }
    for granular in &mut world.inner.granular_bodies {
        granular.step(dt);
    }

    // 4b. Optional end-of-step cleanup of the accumulated user force/torque.
    //
    // Rapier's `add_force` / `add_torque` are *persistent*: the step does not
    // clear them (the vendored fork's `PhysicsPipeline::step` leaves the
    // accumulators alone), so a law's force, or a one-shot FFI force, keeps
    // acting on every subsequent frame until something resets it. This loop
    // is therefore the *only* place in the engine that clears them, which is
    // what makes the two `clear_user_*_after_step` switches effective; no
    // fork change is involved.
    //
    // Clearing happens after the step, once the value has already been
    // integrated into velocity: harmless for the frame just simulated, but it
    // stops an unregistered law (or a spent one-shot force) from acting
    // forever. Registered laws re-apply their force each frame inside
    // `apply_all` above, so they stay correct.
    //
    // Defaults reproduce the historical behaviour exactly: forces are cleared
    // (a force acts for one step unless the host opts out), torques are not
    // (they are only cleared by the explicit reset entries). The torque reset
    // is skipped by default, so the default path pays nothing for it.
    //
    // s218: the pass walks the journal increment instead of the whole arena.
    // Every path that puts a user force or torque on a body resolves the body
    // through a journaling accessor (`get_mut` / `iter_mut`: the `add_force`
    // FFI, the ingress drain, the arena command ring, the force facade, the
    // legacy external-force shim, air drag), and the journal is emptied at the
    // end of every step, so a body the increment does not name cannot have
    // picked up a user force or torque since the last clearing. `reset_forces`
    // and `reset_torques` are already no-ops on a zero accumulator, so the
    // state left behind is the same one the full walk produced, while an idle
    // world (nothing touched this frame) clears nothing at all.
    let clear_force_after_step = world.inner.clear_user_force_after_step;
    let clear_torque_after_step = world.inner.clear_user_torque_after_step;
    if clear_force_after_step || clear_torque_after_step {
        let mut indices = std::mem::take(&mut world.inner.buffers.force_reset_indices);
        indices.clear();
        indices.extend_from_slice(world.inner.bodies.spatial_changes());
        for index in indices.drain(..) {
            // Resolve the latest generation, exactly like the index `sync`
            // does: a removed-and-reinserted arena slot must name the body
            // that lives there now, not the one that was removed.
            if let Some((body, _handle)) = world.inner.bodies.get_unknown_gen_mut(index)
                && body.is_dynamic()
            {
                if clear_force_after_step {
                    body.reset_forces(false);
                }
                if clear_torque_after_step {
                    body.reset_torques(false);
                }
            }
        }
        world.inner.buffers.force_reset_indices = indices;
    }

    let dt = world.inner.integration_parameters.dt;
    let mut spatial = world.inner.body_spatial_index.get_mut().take();
    // The end-of-step sinks below are disjoint: the spatial-index rebuild
    // reads bodies/colliders and writes only the index, the arena flush
    // reads the same data and writes only the arena segment, and the mirror
    // publish writes only the mirror. Declaring that to the scheduler lets
    // the O(n log n) index rebuild overlap the O(n) flush instead of running
    // them back to back.
    let mut jobs: Vec<crate::rapier::schedule::Job<'_>> = Vec::with_capacity(3);
    if let Some(state) = spatial.as_mut() {
        let bodies = &world.inner.bodies;
        let colliders = &world.inner.colliders;
        jobs.push(crate::rapier::schedule::Job::new(
            Access::read_of(Subsystem::Bodies)
                .union(Access::read_of(Subsystem::Colliders))
                .union(Access::write_of(Subsystem::SpatialIndex)),
            move || {
                // s218: name the increment `sync` is about to consume before it
                // advances its cursor, so the full sweep can skip it. The sync
                // already refreshed exactly those bodies to their post-step
                // state; recomputing them would rebuild an equal entry and bail
                // out inside `update`, which is the wasted half of the old
                // unconditional pass. Bodies the solver integrated without a
                // host-side journal entry are NOT in the increment, so the
                // sweep still refreshes them.
                state.synced_indices.clear();
                let journal = bodies.spatial_changes();
                let from = state.journal_cursor.min(journal.len());
                state.synced_indices.extend(journal[from..].iter().copied());
                state.index.sync(bodies, colliders, dt);
                state.journal_cursor = bodies.spatial_changes().len();
                for (handle, body) in bodies.iter() {
                    if state.synced_indices.contains(&handle.into_raw_parts().0) {
                        continue;
                    }
                    state.index.update(handle, body, colliders, dt);
                }
                state.index.journal_cleared();
                state.journal_cursor = 0;
            },
        ));
    }
    {
        let mirror = &world.mirror;
        let bodies = &world.inner.bodies;
        jobs.push(crate::rapier::schedule::Job::new(
            Access::read_of(Subsystem::Bodies).union(Access::write_of(Subsystem::Mirror)),
            move || mirror.publish(bodies),
        ));
    }
    #[cfg(feature = "arena")]
    if let Some(arena) = world.inner.shared_arena.as_deref() {
        let bodies = &world.inner.bodies;
        let colliders = &world.inner.colliders;
        let joints = &world.inner.impulse_joints;
        jobs.push(crate::rapier::schedule::Job::new(
            Access::read_of(Subsystem::Bodies)
                .union(Access::read_of(Subsystem::Colliders))
                .union(Access::read_of(Subsystem::Joints))
                .union(Access::write_of(Subsystem::SharedArena)),
            move || {
                // One frame, one generation window: the counter goes odd
                // before the first slot write and even again after the last
                // one, so a host that reads it before and after its slot
                // reads can tell a whole frame from a mixture of two. The
                // per-slot seqlocks inside each flush stay exactly as they
                // are; this is the cross-slot contract on top of them.
                #[cfg(not(feature = "arena-library-publisher"))]
                {
                    arena.begin_frame();
                    arena.flush_all_bodies(bodies);
                    arena.flush_all_colliders(colliders);
                    arena.flush_all_joints(joints);
                    arena.end_frame();
                }
                // The delegate build: `mps-arena`'s record-driven publisher
                // writes the hot body slots (with the body count and its own
                // frame window) from the records this host fills, so the
                // publisher no longer has to be in the host binary. The
                // regions the contract does not carry yet — the body handle
                // map, the body cold records, the collider and the joint
                // records — stay here, in a second window opened right after
                // the library closed its own. A host reader that wants both
                // kinds of region must read them across the two windows; the
                // default build above keeps one window for everything.
                #[cfg(feature = "arena-library-publisher")]
                {
                    let status = arena.publish_body_slots_through_library(bodies);
                    if status != mps_mode_abi::publish::PUBLISH_OK {
                        // A segmented arena cannot be addressed by the v1
                        // contract, and a refused frame must not leave the
                        // slots from the previous step behind: the in-tree
                        // writer is still compiled in, so it takes over.
                        arena.begin_frame();
                        arena.flush_hot_body_slots(bodies);
                        arena.end_frame();
                    }
                    arena.begin_frame();
                    arena.flush_all_body_side_records(bodies);
                    arena.flush_all_colliders(colliders);
                    arena.flush_all_joints(joints);
                    arena.end_frame();
                }
            },
        ));
    }
    crate::rapier::schedule::run(jobs);
    world.inner.bodies.clear_spatial_changes();
    *world.inner.body_spatial_index.get_mut() = spatial;

    // 5. Flush shared arena body/collider state → Java zero-JNI read
    #[cfg(feature = "arena")]
    if let Some(ref arena) = world.inner.shared_arena {
        arena.flush_integration_params(
            world.inner.integration_parameters.dt,
            world.inner.integration_parameters.num_solver_iterations as u32,
            world.inner.integration_parameters.max_ccd_substeps as u32,
            &world.inner.gravity,
        );
        let legacy = &force_report.to_legacy_report();
        arena.flush_force_report(
            force_report.max_reynolds_number,
            &legacy.total_external_force,
            &legacy.total_drag_force,
            legacy.drag_body_count,
            legacy.external_force_body_count,
        );
        // Per-type breakdown (zero-JNI for Java to inspect)
        arena.flush_force_breakdown(&force_report);
        arena.flush_events_from_handler(&world.inner.events);
    }
}

/// Writes the latest Rapier stage timings in milliseconds:
/// update, broad phase, narrow phase, island construction, solver, CCD, total.
/// Returns the number of values written (7), or 0 on invalid arguments.
/// Timings are zero without the `profiler` feature. Event and hook callback
/// costs are included in their calling stages, not reported independently.
/// # Safety
/// `world` must be live and not concurrently stepped; `out_values` must point
/// to at least `capacity` writable `f64` values.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_pipeline_timings(
    world: *const WorldHandle,
    out_values: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if capacity < 7 || out_values.is_null() {
            set_error(
                ERR_CAPACITY,
                "pipeline timing output capacity must be at least 7",
            );
            return 0;
        }
        let Some(out) = (unsafe {
            crate::rapier::ffi::convert::checked_output_slice(out_values, capacity as usize)
        }) else {
            set_error(ERR_INVALID_ARGUMENT, "invalid pipeline timing output");
            return 0;
        };
        let c = &world.inner.pipeline.counters;
        out[..7].copy_from_slice(&[
            c.update_time_ms(),
            c.broad_phase_time_ms(),
            c.narrow_phase_time_ms(),
            c.island_construction_time_ms(),
            c.solver_time_ms(),
            c.ccd_time_ms(),
            c.step_time_ms(),
        ]);
        clear_error();
        7
    })
}

/// Invalidates the cached body spatial bounds after an in-place collider shape
/// or local-pose change. The next region query rebuilds bounds lazily.
#[unsafe(no_mangle)]
pub extern "C" fn world_invalidate_region_index(world: *mut WorldHandle) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        *world.inner.body_spatial_index.lock() = None;
        clear_error();
        Bool::TRUE
    })
}

pub(crate) fn invalidate_region_index(world: &mut PhysicsWorld) {
    *world.body_spatial_index.lock() = None;
}

#[allow(dead_code)]
pub(crate) fn refresh_region_body(world: &mut PhysicsWorld, handle: ColliderHandle) {
    let Some(parent) = world.colliders.get(handle).and_then(|c| c.parent()) else {
        return;
    };
    let Some(body) = world.bodies.get(parent) else {
        return;
    };
    let mut cache = world.body_spatial_index.lock();
    if let Some(state) = cache.as_mut() {
        state.index.update_snapshot(
            parent,
            body,
            &world.colliders,
            world.integration_parameters.dt,
        );
    }
}

impl PhysicsWorld {
    /// Why floating-origin recentering must be refused for this world, or
    /// `None` when it is safe.
    ///
    /// Only pure rigid-body worlds are supported. Soft bodies, SPH fluids and
    /// DEM granular bodies each own **independent absolute particle
    /// coordinates**; translating only the rigid bodies would leave them
    /// misaligned with the world, and would do so *silently*. A live debug
    /// recording stores absolute poses, so recentering mid-recording would make
    /// the replay disagree with the capture.
    ///
    /// Refusing is deliberate: a half-correct recenter is worse than none.
    pub fn recenter_blockers(&self) -> Option<&'static str> {
        if !self.soft_bodies.is_empty() {
            return Some("world contains soft bodies; floating origin is rigid-body only");
        }
        if !self.fluids.is_empty() {
            return Some("world contains SPH fluid bodies; floating origin is rigid-body only");
        }
        if !self.granular_bodies.is_empty() {
            return Some("world contains granular bodies; floating origin is rigid-body only");
        }
        if self.debug_recording.is_some() {
            return Some("debug recording is active; recentering would corrupt the replay");
        }
        None
    }

    /// Floating-origin recentering: translate every rigid pose by `-pivot`, so
    /// the world is re-anchored around `pivot`.
    ///
    /// Velocities, gravity and integration parameters are translation
    /// invariants and are left untouched. Colliders parented to a body derive
    /// their world pose from it, so only unattached colliders are translated
    /// separately. The body-centre BVH caches absolute centres and is
    /// invalidated so the next region query rebuilds it lazily.
    ///
    /// Returns the applied offset (`-pivot`). A non-finite or zero `pivot`
    /// returns `Vector::ZERO` and changes nothing.
    ///
    /// Callers must consult [`Self::recenter_blockers`] first.
    pub fn recenter(&mut self, pivot: Vector) -> Vector {
        if !pivot.x.is_finite() || !pivot.y.is_finite() || !pivot.z.is_finite() {
            return Vector::ZERO;
        }
        if pivot == Vector::ZERO {
            return Vector::ZERO;
        }
        let offset = -pivot;

        for (_, body) in self.bodies.iter_mut() {
            body.set_translation(body.translation() + offset, true);
        }
        // Only unattached colliders carry their own absolute pose; parented ones
        // follow the body they were just translated with.
        for (_, collider) in self.colliders.iter_mut() {
            if collider.parent().is_none() {
                collider.set_translation(collider.translation() + offset);
            }
        }

        *self.body_spatial_index.lock() = None;
        offset
    }
}

/// Automatic floating-origin recentering.
///
/// Re-anchors the world around `pivot`'s current position once it has drifted
/// more than `threshold` metres from the world origin. This is the fix for the
/// precision loss described in  §2: at large coordinates a 1 cm detail
/// falls below the `f64` ulp, and no amount of compensated arithmetic can
/// recover it — the pose has to be stored relative to a nearby origin.
///
/// Returns 1 when a recenter happened, writing the applied offset to
/// `out_offset` (3 adjacent `f64`); 0 when it did not. A 0 return with the
/// error slot populated (see `last_error_code`) means the request was rejected:
/// invalid threshold, dead pivot handle, or a world containing soft bodies /
/// fluids / granular bodies / an active recording.
///
/// # Safety
/// `world` must be null or a pointer from `world_create`; `out_offset` must be
/// null or point to 3 writable `f64`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn world_auto_recenter(
    world: *mut WorldHandle,
    pivot: u64,
    threshold: f64,
    out_offset: *mut Vec3,
) -> u8 {
    ffi_guard(0u8, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if !threshold.is_finite() || threshold <= 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "threshold must be finite and positive",
            );
            return 0;
        }
        let Some(body) = world.inner.bodies.get(unpack_rigid_body_handle(pivot)) else {
            set_error(ERR_NOT_FOUND, "pivot body handle is not live");
            return 0;
        };
        let position = body.translation();
        let distance_sq =
            position.x * position.x + position.y * position.y + position.z * position.z;
        if distance_sq <= threshold * threshold {
            clear_error();
            return 0;
        }
        if let Some(reason) = world.inner.recenter_blockers() {
            set_error(ERR_UNSUPPORTED, reason);
            return 0;
        }
        let offset = world.inner.recenter(position);
        if let Some(out) = unsafe { out_offset.as_mut() } {
            *out = Vec3 {
                x: offset.x,
                y: offset.y,
                z: offset.z,
            };
        }
        clear_error();
        1
    })
}

/// Enables or suspends dynamic bodies inside a spherical spatial region.
/// Suspended bodies are put to sleep and excluded from active islands until
/// they are re-enabled. Returns the number of affected bodies.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_region_active(
    world: *mut WorldHandle,
    center: Vec3,
    radius: f64,
    active: Bool,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        // Every other region mutator takes this lock (`world_set_region_priority`,
        // `world_set_region_step_interval`, `world_set_domain_active`,
        // `rigid_body_set_simulation_domain`) and the readers take it shared
        // (`world_get_region_body_count`). This entry mutates `regions`,
        // `region_version` and the per-body enabled/sleeping state, so skipping
        // the lock let it race `world_step` and concurrent region queries —
        // reproducing in the JNI fixture as an intermittent
        // STATUS_HEAP_CORRUPTION (0xC0000374) while four worker threads called
        // it alongside `worldStep`.
        //
        // Taken through a raw pointer (same trick as `world_step`) so the guard
        // does not hold a borrow of `world.inner`; `apply_region_state` needs
        // `&mut world.inner`.
        if !vec3_finite(center) || !radius.is_finite() || radius < 0.0 {
            set_error(ERR_INVALID_ARGUMENT, "invalid region");
            return 0;
        }
        let r2 = radius * radius;
        let center = vec3_to_rapier(center);
        let before = world.inner.regions.clone();
        if let Some(region) = world
            .inner
            .regions
            .iter_mut()
            .find(|r| r.center == center && r.radius2 == r2)
        {
            region.active = active == Bool::TRUE;
        } else {
            world.inner.regions.push(WorldRegion {
                center,
                radius2: r2,
                active: active == Bool::TRUE,
                step_interval: 1,
                priority: 0,
            });
        }
        let query_dt = world.inner.integration_parameters.dt;
        if world.inner.regions != before {
            world.inner.region_version = world.inner.region_version.wrapping_add(1);
        }
        let changed = apply_region_state(
            &mut world.inner,
            WorldRegion {
                center,
                radius2: r2,
                active: active == Bool::TRUE,
                step_interval: 1,
                priority: 0,
            },
            query_dt,
        );
        clear_error();
        changed
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn world_set_region_step_interval(
    world: *mut WorldHandle,
    center: Vec3,
    radius: f64,
    interval: u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !vec3_finite(center)
            || !radius.is_finite()
            || radius < 0.0
            || interval == 0
            || interval > 1024
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid region interval");
            return Bool::FALSE;
        }
        let c = vec3_to_rapier(center);
        let r2 = radius * radius;
        let before = world.inner.regions.clone();
        if let Some(region) = world
            .inner
            .regions
            .iter_mut()
            .find(|r| r.center == c && r.radius2 == r2)
        {
            region.step_interval = interval;
        } else {
            world.inner.regions.push(WorldRegion {
                center: c,
                radius2: r2,
                active: true,
                step_interval: interval,
                priority: 0,
            });
        }
        if world.inner.regions != before {
            world.inner.region_version = world.inner.region_version.wrapping_add(1);
        }
        clear_error();
        Bool::TRUE
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn world_wake_region(world: *mut WorldHandle, center: Vec3, radius: f64) -> u32 {
    world_set_region_active(world, center, radius, Bool::TRUE)
}

#[unsafe(no_mangle)]
pub extern "C" fn world_set_region_priority(
    world: *mut WorldHandle,
    center: Vec3,
    radius: f64,
    priority: i32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !vec3_finite(center) || !radius.is_finite() || radius < 0.0 {
            set_error(ERR_INVALID_ARGUMENT, "invalid region");
            return Bool::FALSE;
        }
        let c = vec3_to_rapier(center);
        let r2 = radius * radius;
        let before = world.inner.regions.clone();
        if let Some(region) = world
            .inner
            .regions
            .iter_mut()
            .find(|r| r.center == c && r.radius2 == r2)
        {
            region.priority = priority;
        } else {
            world.inner.regions.push(WorldRegion {
                center: c,
                radius2: r2,
                active: true,
                step_interval: 1,
                priority,
            });
        }
        if world.inner.regions != before {
            world.inner.region_version = world.inner.region_version.wrapping_add(1);
        }
        clear_error();
        Bool::TRUE
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn world_get_region_body_count(
    world: *const WorldHandle,
    center: Vec3,
    radius: f64,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if !vec3_finite(center) || !radius.is_finite() || radius < 0.0 {
            set_error(ERR_INVALID_ARGUMENT, "invalid region");
            return 0;
        }
        let count = world
            .inner
            .region_handles(
                vec3_to_rapier(center),
                radius,
                world.inner.integration_parameters.dt,
            )
            .len();
        clear_error();
        count as u32
    })
}

// ---- B1 per-body simulation domains ----
//
// Semantics (ADR under docs/adr/): a projectile or a distant structure that parks
// outside the simulation boundary is placed in an inactive domain by the host; its
// members are frozen by `set_enabled(false)` (withdrawn from the broad phase and
// islands, pose and velocity preserved) and restored by `set_enabled(true)`. This is
// stronger than region sleep: a disabled body joins no solve phase and cannot be
// woken. A region is a spatial predicate recomputed every step; a domain is an explicit member table the host owns, with zero per-step query cost.

/// Assigns a rigid body to a simulation domain (domain 0 = none/default; the call removes it from the current domain and re-activates it).
/// Membership takes effect on the switch: if the target domain is inactive, the body freezes at once.
///
/// # Safety
/// `world` must be a valid pointer returned by `world_create`.
#[unsafe(no_mangle)]
pub extern "C" fn rigid_body_set_simulation_domain(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    domain: u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let body = crate::rapier::ffi::convert::unpack_rigid_body_handle(handle);
        // Remove from the old domain.
        for members in world.inner.simulation_domains.values_mut() {
            members.remove(&body);
        }
        if domain == 0 {
            // No domain: make sure the body is active again.
            if let Some(b) = world.inner.bodies.get_mut(body) {
                b.set_enabled(true);
            }
            clear_error();
            return Bool::TRUE;
        }
        world
            .inner
            .simulation_domains
            .entry(domain)
            .or_default()
            .insert(body);
        // Membership takes effect in both directions: moving out of an inactive
        // domain into an enabled non-zero domain must thaw the body just as
        // returning it to domain 0 does.
        if let Some(b) = world.inner.bodies.get_mut(body) {
            b.set_enabled(!world.inner.inactive_domains.contains(&domain));
        }
        clear_error();
        Bool::TRUE
    })
}

/// Sets a domain's active state. Returns how many bodies actually flipped state.
///
/// # Safety
/// `world` must be a valid pointer returned by `world_create`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_domain_active(
    world: *mut WorldHandle,
    domain: u32,
    active: Bool,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if domain == 0 {
            set_error(ERR_INVALID_ARGUMENT, "domain 0 is reserved (no domain)");
            return 0;
        }
        let Some(existing) = world.inner.simulation_domains.get(&domain) else {
            set_error(ERR_NOT_FOUND, "unknown simulation domain");
            return 0;
        };
        // A slot can be reused with a new generation after a body is removed.
        // Purge handles that no longer resolve before applying the domain state.
        let live: std::collections::HashSet<_> = existing
            .iter()
            .copied()
            .filter(|handle| world.inner.bodies.get(*handle).is_some())
            .collect();
        if let Some(members) = world.inner.simulation_domains.get_mut(&domain) {
            members.retain(|handle| live.contains(handle));
        }
        let mut changed = 0u32;
        let activate = active == Bool::TRUE;
        for handle in live {
            if let Some(b) = world.inner.bodies.get_mut(handle)
                && activate != b.is_enabled()
            {
                b.set_enabled(activate);
                changed += 1;
            }
        }
        if activate {
            world.inner.inactive_domains.remove(&domain);
        } else {
            world.inner.inactive_domains.insert(domain);
        }
        clear_error();
        changed
    })
}

/// Member count of a domain (frozen members included). Returns -1 for an unknown domain.
///
/// # Safety
/// `world` must be a valid pointer returned by `world_create`.
#[unsafe(no_mangle)]
pub extern "C" fn world_domain_body_count(world: *const WorldHandle, domain: u32) -> i32 {
    ffi_guard(-1, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return -1;
        };
        match world.inner.simulation_domains.get(&domain) {
            Some(members) => {
                clear_error();
                members.len() as i32
            }
            None => {
                set_error(ERR_NOT_FOUND, "unknown simulation domain");
                -1
            }
        }
    })
}

/// Set integration parameters (dt, solver iterations, CCD substeps).
///
/// # Safety
/// `world` must be a valid pointer returned by `world_create` and not yet destroyed.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_integration_parameters(
    world: *mut WorldHandle,
    dt: f64,
    solver_iterations: u32,
    ccd_substeps: u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return crate::rapier::ffi::Bool::FALSE;
        };
        if !dt.is_finite()
            || dt <= 0.0
            || dt > MAX_STEP_SECONDS
            || solver_iterations == 0
            || solver_iterations > 255
            || ccd_substeps > 255
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid integration parameters");
            return crate::rapier::ffi::Bool::FALSE;
        }

        world.inner.integration_parameters.dt = dt;
        world.inner.integration_parameters.num_solver_iterations = solver_iterations as usize;
        world.inner.integration_parameters.max_ccd_substeps = ccd_substeps as usize;
        clear_error();
        crate::rapier::ffi::Bool::TRUE
    })
}

/// Read integration parameters into `out_values` (dt, iterations, CCD substeps).
///
/// See also `world_apply_runtime_settings` for body/collider feature switches.
///
/// # Safety
/// `world` must be a valid world pointer (or null); `out_values` must point to
/// writable memory for at least `capacity` f64 values.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_integration_parameters(
    world: *const WorldHandle,
    out_values: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if out_values.is_null() {
            set_error(ERR_NULL_POINTER, "integration parameter output is null");
            return 0;
        }
        if capacity < 3 {
            set_error(
                ERR_CAPACITY,
                "integration parameter output capacity must be at least 3",
            );
            return 0;
        }

        let out = unsafe { std::slice::from_raw_parts_mut(out_values, capacity as usize) };
        out[0] = world.inner.integration_parameters.dt;
        out[1] = world.inner.integration_parameters.num_solver_iterations as f64;
        out[2] = world.inner.integration_parameters.max_ccd_substeps as f64;
        clear_error();
        3
    })
}

/// Enable or disable fixed-timestep stepping, and set the substep length.
///
/// With `fixed_dt == 0.0` (the default) the world runs the published
/// variable-step behaviour: `world_step(dt)` advances exactly `dt`, one frame
/// per call, and the accumulator is reset to zero. With `fixed_dt` in
/// `(0, MAX_STEP_SECONDS]` every `world_step(dt)` banks the host frame time and
/// advances the world in exact `fixed_dt` substeps, so a frame hitch changes
/// the substep count instead of the step length — two `world_step(0.016)`
/// calls then run the very same frames as one `world_step(0.032)` call. The
/// leftover that fills no whole substep stays banked for the next call.
///
/// The substep count is clamped by [`world_set_max_substeps`]. The time the
/// clamp refuses is dropped: it is removed from the accumulator and counted by
/// [`world_get_dropped_fixed_steps`] instead of stalling the caller, so a frame
/// hitch does not leave a catch-up backlog behind. Dropping is not an error, so
/// the error slot is untouched. Only the fraction of a substep that was not
/// simulated is carried into the next call.
///
/// Switching the value resets the accumulator, so no time banked under the
/// previous rate leaks into the new one.
///
/// # Safety
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_fixed_step(world: *mut WorldHandle, fixed_dt: f64) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !fixed_dt.is_finite() || fixed_dt < 0.0 || fixed_dt > MAX_STEP_SECONDS {
            set_error(
                ERR_INVALID_ARGUMENT,
                "fixed_dt must be 0 (disabled) or finite and in (0, 1]",
            );
            return Bool::FALSE;
        }
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        world.inner.fixed_dt = if fixed_dt == 0.0 {
            None
        } else {
            Some(fixed_dt)
        };
        world.inner.step_accumulator = 0.0;
        clear_error();
        Bool::TRUE
    })
}

/// The active fixed substep length, or `0.0` while fixed stepping is off.
/// See [`world_set_fixed_step`].
///
/// # Safety
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_fixed_step(world: *const WorldHandle) -> f64 {
    ffi_guard(0.0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0.0;
        };
        world.inner.fixed_dt.unwrap_or(0.0)
    })
}

/// Set the catch-up clamp: the most fixed substeps one `world_step` call may
/// run. Valid range is `1..=MAX_SUBSTEPS_LIMIT`; anything else is rejected with
/// `ERR_INVALID_ARGUMENT`.
///
/// The clamp only matters while fixed stepping is on: a host that hands the
/// world more time than the clamp covers (a long stall, a backgrounded tab)
/// loses the excess as dropped substeps rather than freezing the caller in a
/// catch-up loop. The excess time is removed from the accumulator, so the drop
/// is permanent: the simulation falls behind real time by exactly the dropped
/// steps and the next call starts from a clean state. Only the clamp is
/// bounded — the accumulator always holds less than one substep.
///
/// # Safety
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_max_substeps(world: *mut WorldHandle, max_substeps: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if max_substeps == 0 || max_substeps > MAX_SUBSTEPS_LIMIT {
            set_error(ERR_INVALID_ARGUMENT, "max_substeps must be in 1..=1024");
            return Bool::FALSE;
        }
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        world.inner.max_substeps = max_substeps;
        clear_error();
        Bool::TRUE
    })
}

/// The current catch-up clamp. See [`world_set_max_substeps`].
///
/// # Safety
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_max_substeps(world: *const WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        world.inner.max_substeps
    })
}

/// Total fixed substeps the catch-up clamp has discarded, in the arena
/// rejected-command style: a saturated counter, never an error.
///
/// Every dropped substep is counted exactly once: the time is removed from the
/// accumulator, so it cannot be dropped (and counted) again on a later call. A
/// growing count is the signal to shrink the fixed `dt`, raise the clamp, or
/// stop handing the world more time per call than it can simulate — the
/// simulation is falling behind real time, and this is the only place that
/// says so (`world_step` returns `()`).
///
/// # Safety
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_dropped_fixed_steps(world: *const WorldHandle) -> u64 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        world.inner.dropped_fixed_steps
    })
}

/// Set the world gravity vector.  Non-finite input is ignored.
///
/// # Safety
/// `world` must be a valid pointer returned by `world_create` and not yet destroyed.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_gravity(world: *mut WorldHandle, gravity: Vec3) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return;
        };
        if !vec3_finite(gravity) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "world_set_gravity: gravity must be finite",
            );
            return;
        }

        world.inner.gravity = vec3_to_rapier(gravity);
    })
}

/// Get the world gravity vector.
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn world_get_gravity(world: *const WorldHandle) -> Vec3 {
    ffi_guard(Vec3::default(), || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            return Vec3::default();
        };

        crate::rapier::ffi::vec3_from_rapier(world.inner.gravity)
    })
}

/// Number of rigid bodies in the world (-1 on null world).
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn world_get_rigid_body_set_size(world: *const WorldHandle) -> i32 {
    ffi_guard(-1, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            return -1;
        };

        world.inner.bodies.len() as i32
    })
}

/// Number of colliders in the world (-1 on null world).
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn world_get_collider_set_size(world: *const WorldHandle) -> i32 {
    ffi_guard(-1, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            return -1;
        };

        world.inner.colliders.len() as i32
    })
}

/// Set contact solver parameters used by Rapier's contact pipeline.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_contact_parameters(world: *mut WorldHandle, internal_pgs: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return crate::rapier::ffi::Bool::FALSE;
        };
        if internal_pgs == 0 || internal_pgs > 255 {
            set_error(ERR_INVALID_ARGUMENT, "internal_pgs must be in 1..=255");
            return crate::rapier::ffi::Bool::FALSE;
        }
        world
            .inner
            .integration_parameters
            .num_internal_pgs_iterations = internal_pgs as usize;
        clear_error();
        crate::rapier::ffi::Bool::TRUE
    })
}

/// Apply the original rapier 0.22 contact style onto the fork: both dynamic and
/// static contacts share one natural frequency/damping ratio, warm-starts joints,
/// and uses the legacy normalized error/prediction distances.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_legacy_contact_style(
    world: *mut WorldHandle,
    natural_frequency: f64,
    damping_ratio: f64,
    warmstart_joints: Bool,
    allowed_linear_error: f64,
    prediction_distance: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return crate::rapier::ffi::Bool::FALSE;
        };
        if !natural_frequency.is_finite()
            || natural_frequency <= 0.0
            || !damping_ratio.is_finite()
            || damping_ratio < 0.0
            || !allowed_linear_error.is_finite()
            || allowed_linear_error <= 0.0
            || !prediction_distance.is_finite()
            || prediction_distance <= 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid legacy contact style");
            return crate::rapier::ffi::Bool::FALSE;
        }
        use rapier3d::dynamics::SpringCoefficients;
        let p = &mut world.inner.integration_parameters;
        p.contact_softness = SpringCoefficients::new(natural_frequency, damping_ratio);
        p.static_contact_softness = SpringCoefficients::new(natural_frequency, damping_ratio);
        p.warmstart_joints = warmstart_joints.0 != 0;
        p.normalized_allowed_linear_error = allowed_linear_error;
        p.normalized_prediction_distance = prediction_distance;
        clear_error();
        crate::rapier::ffi::Bool::TRUE
    })
}

/// Write the world gravity into `out_gravity`.
///
/// # Safety
/// `out_gravity` must point to a writable `Vec3` (or be null); `world` must be
/// a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn world_get_gravity_out(world: *const WorldHandle, out_gravity: *mut Vec3) {
    ffi_guard((), || {
        let Some(out_gravity) = (unsafe { out_gravity.as_mut() }) else {
            return;
        };

        *out_gravity = world_get_gravity(world);
    })
}

/// Count of dynamic bodies (for sizing a `world_dynamic_body_snapshot` call).
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn world_dynamic_body_snapshot_count(world: *const WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            return 0;
        };

        world
            .inner
            .bodies
            .iter()
            .filter(|(_, body)| body.is_dynamic())
            .count() as u32
    })
}

/// Snapshot dynamic body handles + poses (7 f64 per body: pos3 + quat4).
///
/// # Safety
/// `world` must be a valid world pointer (or null); `out_handles` must point to
/// writable memory for `capacity` handles and `out_values` for `capacity * 7`
/// f64 values.
#[unsafe(no_mangle)]
pub extern "C" fn world_dynamic_body_snapshot(
    world: *const WorldHandle,
    out_handles: *mut RigidBodyHandleRaw,
    out_values: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            return 0;
        };
        if out_handles.is_null()
            || out_values.is_null()
            || capacity == 0
            || capacity > MAX_OUTPUT_CAPACITY
        {
            return 0;
        }

        let capacity = capacity as usize;
        let Some(value_capacity) = capacity.checked_mul(7) else {
            return 0;
        };
        let handles_out = unsafe { std::slice::from_raw_parts_mut(out_handles, capacity) };
        let values = unsafe { std::slice::from_raw_parts_mut(out_values, value_capacity) };

        // Two-phase snapshot (see the `parallel` module docs): collect the
        // dynamic handles, compute each body's 7-lane pose in parallel above
        // `PAR_MIN_ITEMS` handles (read-only), then replay into the caller's
        // buffer in handle order — same output as the serial loop.
        let handles: Vec<RigidBodyHandle> = world
            .inner
            .bodies
            .iter()
            .filter(|(_, body)| body.is_dynamic())
            .take(capacity)
            .map(|(handle, _)| handle)
            .collect();
        let snaps =
            crate::rapier::parallel::body_pose_snapshots(&handles, &world.inner.bodies, false);

        let written = snaps.len();
        for (i, snap) in snaps.iter().enumerate() {
            handles_out[i] = pack_rigid_body_handle(handles[i]);
            values[i * 7..i * 7 + 7].copy_from_slice(&snap[..7]);
        }

        written as u32
    })
}

/// Count of all bodies (for sizing a `world_body_snapshot` call).
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn world_body_snapshot_count(world: *const WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            return 0;
        };

        world.inner.bodies.len().min(u32::MAX as usize) as u32
    })
}

/// Snapshot all body handles + poses + velocities (13 f64 per body:
/// pos3 + quat4 + linvel3 + angvel3).
///
/// # Safety
/// `world` must be a valid world pointer (or null); `out_handles` must point to
/// writable memory for `capacity` handles and `out_values` for `capacity * 13`
/// f64 values.
#[unsafe(no_mangle)]
pub extern "C" fn world_body_snapshot(
    world: *const WorldHandle,
    out_handles: *mut RigidBodyHandleRaw,
    out_values: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if out_handles.is_null()
            || out_values.is_null()
            || capacity == 0
            || capacity > MAX_OUTPUT_CAPACITY
        {
            set_error(ERR_CAPACITY, "invalid body snapshot output");
            return 0;
        }

        let capacity = capacity as usize;
        let Some(value_capacity) = capacity.checked_mul(13) else {
            set_error(ERR_CAPACITY, "body snapshot output capacity overflow");
            return 0;
        };
        let handles_out = unsafe { std::slice::from_raw_parts_mut(out_handles, capacity) };
        let values = unsafe { std::slice::from_raw_parts_mut(out_values, value_capacity) };

        // Two-phase snapshot (see the `parallel` module docs): parallel
        // per-body 13-lane computation above `PAR_MIN_ITEMS` handles, then a
        // serial replay into the caller's buffer in handle order.
        let handles: Vec<RigidBodyHandle> = world
            .inner
            .bodies
            .iter()
            .take(capacity)
            .map(|(handle, _)| handle)
            .collect();
        let snaps =
            crate::rapier::parallel::body_pose_snapshots(&handles, &world.inner.bodies, true);

        let written = snaps.len();
        for (i, snap) in snaps.iter().enumerate() {
            handles_out[i] = pack_rigid_body_handle(handles[i]);
            values[i * 13..i * 13 + 13].copy_from_slice(snap);
        }

        clear_error();
        written as u32
    })
}

/// Batch-update body poses (7 f64 per body: pos3 + quat4).  Returns the number
/// of bodies actually updated.
///
/// # Safety
/// `world` must be a valid pointer returned by `world_create`; `handles` and
/// `values` must point to readable arrays of `count` handles and `count * 7`
/// f64 values respectively.
#[unsafe(no_mangle)]
pub extern "C" fn world_update_body_poses(
    world: *mut WorldHandle,
    handles: *const RigidBodyHandleRaw,
    values: *const f64,
    count: u32,
    wake_up: crate::rapier::ffi::Bool,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if handles.is_null() || values.is_null() || count == 0 || count > MAX_OUTPUT_CAPACITY {
            set_error(ERR_CAPACITY, "invalid body pose input");
            return 0;
        }

        let count = count as usize;
        let Some(value_count) = count.checked_mul(7) else {
            set_error(ERR_CAPACITY, "body pose input capacity overflow");
            return 0;
        };
        let handles = unsafe { std::slice::from_raw_parts(handles, count) };
        let values = unsafe { std::slice::from_raw_parts(values, value_count) };
        let mut updated = 0u32;

        for (index, handle) in handles.iter().enumerate() {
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
            if !vec3_finite(translation) || !quat_finite(rotation) {
                continue;
            }
            if let Some(body) = world
                .inner
                .bodies
                .get_mut(unpack_rigid_body_handle(*handle))
            {
                body.set_position(isometry_from_parts(translation, rotation), wake_up.0 != 0);
                updated += 1;
            }
        }

        if updated == 0 {
            set_error(ERR_NOT_FOUND, "no body poses were updated");
        } else {
            clear_error();
        }
        updated
    })
}

/// Parallel variant of [`world_update_body_poses`] that fans the writes out over
/// the shared rayon pool instead of applying them one by one.
///
/// Input, validation, skip rules and return value are identical to
/// [`world_update_body_poses`]: 7 f64 per body (`pos3 + quat4`), entries whose
/// handle does not resolve or whose record holds a non-finite lane are skipped,
/// duplicate handles are counted once per entry with the last valid entry
/// winning, and the return value is the number of entries actually applied.
///
/// This entry deliberately takes **no lock of its own** (no per-body mutex, no
/// lock around the body set): after the world gate it performs a serial
/// validation/journal pass and then writes through disjoint body-arena shards on
/// rayon worker threads. The caller must therefore **own the world** for the
/// whole call and must not run it concurrently with `world_step` or any other
/// mutation — nothing inside the call serialises those writers against the
/// fan-out. It exists for host-side pose streaming of many bodies per frame; the
/// locked, strictly serial [`world_update_body_poses`] remains the default and
/// the safe one.
///
/// # Safety
///
/// `world` must be a valid pointer returned by `world_create`; `handles` and
/// `values` must point to readable arrays of `count` handles and `count * 7`
/// f64 values respectively. The caller must not step or otherwise mutate the
/// world concurrently with this call.
#[unsafe(no_mangle)]
pub extern "C" fn world_update_body_poses_behind(
    world: *mut WorldHandle,
    handles: *const RigidBodyHandleRaw,
    values: *const f64,
    count: u32,
    wake_up: Bool,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if handles.is_null() || values.is_null() || count == 0 || count > MAX_OUTPUT_CAPACITY {
            set_error(ERR_CAPACITY, "invalid body pose input");
            return 0;
        }

        let count = count as usize;
        let Some(value_count) = count.checked_mul(7) else {
            set_error(ERR_CAPACITY, "body pose input capacity overflow");
            return 0;
        };
        let handles = unsafe { std::slice::from_raw_parts(handles, count) };
        let values = unsafe { std::slice::from_raw_parts(values, value_count) };

        let updated = crate::rapier::parallel::write_body_poses(
            &mut world.inner.bodies,
            handles,
            values,
            wake_up.0 != 0,
        );

        if updated == 0 {
            set_error(ERR_NOT_FOUND, "no body poses were updated");
        } else {
            clear_error();
        }
        updated
    })
}

/// Batch-update body velocities (6 f64 per body: linvel3 + angvel3).  Returns
/// the number of bodies actually updated.
///
/// # Safety
/// `world` must be a valid pointer returned by `world_create`; `handles` and
/// `values` must point to readable arrays of `count` handles and `count * 6`
/// f64 values respectively.
#[unsafe(no_mangle)]
pub extern "C" fn world_update_body_velocities(
    world: *mut WorldHandle,
    handles: *const RigidBodyHandleRaw,
    values: *const f64,
    count: u32,
    wake_up: crate::rapier::ffi::Bool,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if handles.is_null() || values.is_null() || count == 0 || count > MAX_OUTPUT_CAPACITY {
            set_error(ERR_CAPACITY, "invalid body velocity input");
            return 0;
        }

        let count = count as usize;
        let Some(value_count) = count.checked_mul(6) else {
            set_error(ERR_CAPACITY, "body velocity input capacity overflow");
            return 0;
        };
        let handles = unsafe { std::slice::from_raw_parts(handles, count) };
        let values = unsafe { std::slice::from_raw_parts(values, value_count) };
        let mut updated = 0u32;

        for (index, handle) in handles.iter().enumerate() {
            let offset = index * 6;
            let linvel = Vec3 {
                x: values[offset],
                y: values[offset + 1],
                z: values[offset + 2],
            };
            let angvel = Vec3 {
                x: values[offset + 3],
                y: values[offset + 4],
                z: values[offset + 5],
            };
            if !vec3_finite(linvel) || !vec3_finite(angvel) {
                continue;
            }
            if let Some(body) = world
                .inner
                .bodies
                .get_mut(unpack_rigid_body_handle(*handle))
            {
                body.set_linvel(vec3_to_rapier(linvel), wake_up.0 != 0);
                body.set_angvel(vec3_to_rapier(angvel), wake_up.0 != 0);
                updated += 1;
            }
        }

        if updated == 0 {
            set_error(ERR_NOT_FOUND, "no body velocities were updated");
        } else {
            clear_error();
        }
        updated
    })
}

// ---------------------------------------------------------------------------
// ForceRegistry FFI — generic access for advanced callers
// ---------------------------------------------------------------------------

/// Opaque handle for a force law registered in the world's ForceRegistry.
/// Maps to `ForceLawHandle` in Rust.
pub type ForceLawHandleRaw = u64;

/// Number of force laws registered in the world's ForceRegistry.
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn world_get_force_registry_count(world: *const WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            return 0;
        };
        world.inner.force_registry.len() as u32
    })
}

/// Get count of registered force laws of a specific type.
/// `law_type` is the numeric discriminant of `ForceLawType`.
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn world_get_force_registry_typed_count(
    world: *const WorldHandle,
    law_type: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            return 0;
        };
        let law_type = match force_law_type_from_u32(law_type) {
            Some(lt) => lt,
            None => return 0,
        };
        world.inner.force_registry.find_by_type(law_type).len() as u32
    })
}

// ---------------------------------------------------------------------------
// Batched force-at-point ingress and the end-of-step clear policy
// ---------------------------------------------------------------------------

/// Apply one force-at-point per request to many bodies in a single call.
///
/// The semantics of each entry mirror
/// [`rigid_body_add_force_at_point`](crate::rapier::rigid_body::rigid_body_add_force_at_point):
/// the linear contribution is `force`, the torque contribution is
/// `(point - body.world_com) x force`.
///
/// Entries are skipped individually, never failing the whole call: a non-finite
/// `point` or `force`, or a `handle` that does not resolve to a body this world
/// minted, is dropped and the remaining entries are still applied. The return
/// value is the number of entries that reached a body.
///
/// A null `requests`, `count == 0`, or a `count` above `MAX_BATCH_REQUESTS` is
/// rejected with `ERR_CAPACITY` and returns 0, the same cap the other batch
/// entries use. When no entry was applicable the error slot reports
/// `ERR_NOT_FOUND`; otherwise it is cleared.
///
/// Like the other `rigid_body_add_*` entries this takes the world gate and must
/// be called from the thread that owns the world, outside `world_step`.
///
/// # Safety
/// `world` must be a live pointer returned by `world_create`; `requests` must
/// point to at least `count` readable [`ForceAtPointRequest`] values.
#[unsafe(no_mangle)]
pub extern "C" fn world_batch_add_forces_at_points(
    world: *mut WorldHandle,
    requests: *const ForceAtPointRequest,
    count: u32,
    wake_up: Bool,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if requests.is_null() || count == 0 || count as usize > MAX_BATCH_REQUESTS {
            set_error(ERR_CAPACITY, "invalid batch force input");
            return 0;
        }

        // SAFETY: `requests` is non-null and the caller guarantees `count`
        // readable entries; `count` is bounded by `MAX_BATCH_REQUESTS`.
        let requests = unsafe { std::slice::from_raw_parts(requests, count as usize) };
        let wake = wake_up.0 != 0;
        let mut applied = 0u32;
        for request in requests {
            if !vec3_finite(request.point) || !vec3_finite(request.force) {
                continue;
            }
            let Some(body) = live_body_mut(
                &mut world.inner.bodies,
                &world.inner.live_bodies,
                request.handle,
            ) else {
                continue;
            };
            body.add_force_at_point(
                vec3_to_rapier(request.force),
                vec3_to_rapier(request.point),
                wake,
            );
            applied += 1;
        }

        if applied == 0 {
            set_error(ERR_NOT_FOUND, "no batch force reached a body");
        } else {
            clear_error();
        }
        applied
    })
}

/// Enable or disable clearing every dynamic body's accumulated user force
/// (`add_force` / `add_force_at_point`) at the **end** of each `world_step`,
/// after the step has integrated it into velocity.
///
/// Default is `true`, which reproduces the historical behaviour: a force applied
/// between two steps acts for exactly one step and is cleared on the way out.
/// Setting it to `false` turns what the host used to get as a one-shot force
/// into a **persistent** one: it keeps acting on every later step until the
/// host resets it with `rigid_body_reset_force`, or a force law overwrites it.
///
/// Force defaults to cleared while torque defaults to *not* cleared because the
/// two reset entries have always differed: `world_step` has always dropped the
/// accumulated user force after integrating it, whereas nothing clears a user
/// torque implicitly, so a torque survives until `rigid_body_reset_torque` is
/// called. The asymmetry is preserved so that existing hosts see no behaviour
/// change; flip either flag to get the other semantics.
///
/// # Safety
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_clear_user_force_after_step(
    world: *mut WorldHandle,
    enabled: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        world.inner.clear_user_force_after_step = enabled.0 != 0;
        clear_error();
        Bool::TRUE
    })
}

/// Whether `world_step` clears the accumulated user force after stepping.
/// See [`world_set_clear_user_force_after_step`].
///
/// # Safety
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_clear_user_force_after_step(world: *const WorldHandle) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        Bool::from(world.inner.clear_user_force_after_step)
    })
}

/// Enable or disable clearing every dynamic body's accumulated user torque
/// (`add_torque`) at the **end** of each `world_step`, after the step has
/// integrated it into angular velocity.
///
/// Default is `false`, which reproduces the historical behaviour: a user torque
/// is only cleared by the explicit `rigid_body_reset_torque` entry, so it keeps
/// acting across steps. Set it to `true` to make a torque one-shot, matching how
/// [`world_set_clear_user_force_after_step`] already treats forces (see that
/// entry for why the two defaults differ).
///
/// # Safety
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_clear_user_torque_after_step(
    world: *mut WorldHandle,
    enabled: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        world.inner.clear_user_torque_after_step = enabled.0 != 0;
        clear_error();
        Bool::TRUE
    })
}

/// Whether `world_step` clears the accumulated user torque after stepping.
/// See [`world_set_clear_user_torque_after_step`].
///
/// # Safety
/// `world` must be a live pointer returned by `world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_clear_user_torque_after_step(world: *const WorldHandle) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        Bool::from(world.inner.clear_user_torque_after_step)
    })
}

/// Allocate the world's two native bridge regions (`read` and `write`).
///
/// The regions are zeroed, 64-byte aligned and owned by the world. Native data
/// is written into `read`; `write` is reserved for the Java command queue.
///
/// # Safety
///
/// `world` must be a valid pointer returned by `world_create`.
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_create(world: *mut WorldHandle, ring_bytes: u64) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Ok(ring_size) = usize::try_from(ring_bytes) else {
            set_error(ERR_CAPACITY, "ring size does not fit usize");
            return Bool::FALSE;
        };
        let body_capacity =
            WorldDoubleBuffer::target_capacity(world.inner.bodies.len(), DOUBLE_BUFFER_MIN_BODIES);
        let collider_capacity = WorldDoubleBuffer::target_capacity(
            world.inner.colliders.len(),
            DOUBLE_BUFFER_MIN_COLLIDERS,
        );
        let joint_capacity = WorldDoubleBuffer::target_capacity(
            world.inner.impulse_joints.len() + world.inner.multibody_joints.iter().count(),
            DOUBLE_BUFFER_MIN_JOINTS,
        );
        let Some(buffer) =
            WorldDoubleBuffer::new(ring_size, body_capacity, collider_capacity, joint_capacity)
        else {
            set_error(ERR_CAPACITY, "invalid double buffer size");
            return Bool::FALSE;
        };
        world.inner.double_buffer = Some(buffer);
        clear_error();
        Bool::TRUE
    })
}

/// Refresh the read region with one frame of world data and return its base
/// address, or 0 on failure. The returned pointer starts with the 128-byte
/// read header; all section offsets in the header are relative to it.
///
/// # Safety
///
/// `world` must be a valid pointer returned by `world_create`.
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_refresh_read(world: *mut WorldHandle) -> u64 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if world.inner.double_buffer.is_none() {
            set_error(ERR_INVALID_ARGUMENT, "double buffer was not created");
            return 0;
        }
        world.inner.refresh_double_buffer_read();
        clear_error();
        world
            .inner
            .double_buffer
            .as_ref()
            .map_or(0, WorldDoubleBuffer::read_address)
    })
}

/// Address of the writable command region.
///
/// # Safety
///
/// `world` must be a valid pointer returned by `world_create` (or null).
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_write_address(world: *const WorldHandle) -> u64 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            return 0;
        };
        world
            .inner
            .double_buffer
            .as_ref()
            .map_or(0, WorldDoubleBuffer::write_address)
    })
}

/// Address of the command write-out region: one `u64` result per slot.
///
/// # Safety
///
/// `world` must be a valid pointer returned by `world_create` (or null).
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_write_out_address(world: *const WorldHandle) -> u64 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            return 0;
        };
        world
            .inner
            .double_buffer
            .as_ref()
            .map_or(0, WorldDoubleBuffer::write_out_address)
    })
}

/// Bytes per command write-out slot.
#[unsafe(no_mangle)]
pub extern "C" fn world_command_write_out_slot_size() -> u32 {
    ffi_guard(0, || MPS_COMMAND_WRITE_OUT_SLOT_BYTES)
}

/// Bytes of the command write-out region.
#[unsafe(no_mangle)]
pub extern "C" fn world_command_write_out_bytes() -> u32 {
    ffi_guard(0, || MPS_COMMAND_WRITE_OUT_BYTES)
}

/// Bytes per command slot.
#[unsafe(no_mangle)]
pub extern "C" fn world_command_slot_size() -> u32 {
    ffi_guard(0, || MPS_COMMAND_SLOT_BYTES)
}

/// Maximum number of command slots in the write ring.
#[unsafe(no_mangle)]
pub extern "C" fn world_command_capacity() -> u32 {
    ffi_guard(0, || MPS_COMMAND_CAPACITY)
}

/// Bytes required by the command ring in the write region.
#[unsafe(no_mangle)]
pub extern "C" fn world_command_ring_bytes() -> u32 {
    ffi_guard(0, || MPS_COMMAND_RING_BYTES)
}

const CMD_WORLD_ADD_RIGID_BODY: u32 = 0;
const CMD_WORLD_ADD_COLLIDER_BODY: u32 = 1;
const CMD_WORLD_ADD_COLLIDER_WITH_PARENT: u32 = 2;
const CMD_WORLD_REMOVE_RIGID_BODY: u32 = 3;
const CMD_WORLD_REMOVE_COLLIDER_BODY: u32 = 4;
const CMD_WORLD_REMOVE_RIGID_BODY_AFTER_COPY: u32 = 5;
const CMD_WORLD_REMOVE_COLLIDER_BODY_AFTER_COPY: u32 = 6;
const CMD_WORLD_ADD_IMPULSE_JOINT: u32 = 7;
const CMD_WORLD_REMOVE_IMPULSE_JOINT: u32 = 8;
const CMD_WORLD_ADD_MULTIBODY_JOINT: u32 = 9;
const CMD_WORLD_REMOVE_MULTIBODY_JOINT: u32 = 10;
const CMD_WORLD_DESTROY: u32 = 11;
const CMD_WORLD_CLEAR_EVENTS: u32 = 12;
const CMD_MULTIBODY_JOINT_SET_MOTOR: u32 = 13;
const CMD_BODY_SET_STATUS: u32 = 14;
const CMD_BODY_SET_POSE: u32 = 15;
const CMD_BODY_SET_NEXT_KINEMATIC_POSITION: u32 = 16;
const CMD_BODY_SET_TRANSLATION: u32 = 17;
const CMD_BODY_SET_ROTATION: u32 = 18;
const CMD_BODY_SET_LINVEL: u32 = 19;
const CMD_BODY_SET_ANGVEL: u32 = 20;
const CMD_BODY_ADD_FORCE: u32 = 21;
const CMD_BODY_ADD_FORCE_AT_POINT: u32 = 22;
const CMD_BODY_RESET_FORCE: u32 = 23;
const CMD_BODY_ADD_TORQUE: u32 = 24;
const CMD_BODY_RESET_TORQUE: u32 = 25;
const CMD_BODY_APPLY_IMPULSE: u32 = 26;
const CMD_BODY_APPLY_TORQUE_IMPULSE: u32 = 27;
const CMD_BODY_SET_ENABLE_CCD: u32 = 28;
const CMD_BODY_SET_SLEEP: u32 = 29;
const CMD_BODY_SET_WAKE_UP: u32 = 30;
const CMD_COLLIDER_SET_TRANSLATION: u32 = 31;
const CMD_COLLIDER_SET_ROTATION: u32 = 32;
const CMD_COLLIDER_SET_POSE: u32 = 33;
const CMD_COLLIDER_SET_SENSOR: u32 = 34;
const CMD_COLLIDER_SET_FRICTION: u32 = 35;
const CMD_COLLIDER_SET_FRICTION_COMBINE_RULE: u32 = 36;
const CMD_COLLIDER_SET_RESTITUTION: u32 = 37;
const CMD_COLLIDER_SET_RESTITUTION_COMBINE_RULE: u32 = 38;
const CMD_COLLIDER_SET_COLLISION_GROUPS: u32 = 39;
const CMD_COLLIDER_SET_SOLVER_GROUPS: u32 = 40;
const CMD_COLLIDER_SET_ACTIVE_EVENTS: u32 = 41;
const CMD_COLLIDER_SET_ACTIVE_HOOKS: u32 = 42;
const CMD_COLLIDER_SET_CONTACT_FORCE_EVENT_THRESHOLD: u32 = 43;

#[inline]
#[allow(dead_code)]
unsafe fn cmd_u8(base: *const u8, off: usize) -> u8 {
    unsafe { base.add(off).read_unaligned() }
}
#[inline]
unsafe fn cmd_u32(base: *const u8, off: usize) -> u32 {
    unsafe { base.add(off).cast::<u32>().read_unaligned() }
}
#[inline]
unsafe fn cmd_u64(base: *const u8, off: usize) -> u64 {
    unsafe { base.add(off).cast::<u64>().read_unaligned() }
}
#[inline]
unsafe fn cmd_f64(base: *const u8, off: usize) -> f64 {
    unsafe { base.add(off).cast::<f64>().read_unaligned() }
}
#[inline]
unsafe fn cmd_vec3(base: *const u8, off: usize) -> Vec3 {
    Vec3 {
        x: unsafe { cmd_f64(base, off) },
        y: unsafe { cmd_f64(base, off + 8) },
        z: unsafe { cmd_f64(base, off + 16) },
    }
}
#[inline]
unsafe fn cmd_quat(base: *const u8, off: usize) -> Quat {
    Quat {
        i: unsafe { cmd_f64(base, off) },
        j: unsafe { cmd_f64(base, off + 8) },
        k: unsafe { cmd_f64(base, off + 16) },
        w: unsafe { cmd_f64(base, off + 24) },
    }
}
#[inline]
fn cmd_bool(value: bool) -> Bool {
    if value { Bool::TRUE } else { Bool::FALSE }
}

/// Resolve a write-out slot reference written by Java for a same-batch add.
#[inline]
unsafe fn out_slot_handle(write_out: *mut u8, slot: u32) -> u64 {
    if write_out.is_null() || slot as usize >= COMMAND_CAPACITY {
        return 0;
    }
    unsafe {
        write_out
            .add(slot as usize * COMMAND_WRITE_OUT_SLOT_BYTES)
            .cast::<u64>()
            .read_unaligned()
    }
}

/// Apply one serial command slot. `payload` points at slot + 4 (60 bytes).
unsafe fn apply_command(
    world: *mut WorldHandle,
    kind: u32,
    payload: *const u8,
    write_out: *mut u8,
) -> u64 {
    // Structural adds return the packed handle of the new object in the
    // write-out region; Java reads it after `world_read_commands`.
    match kind {
        CMD_WORLD_ADD_RIGID_BODY => unsafe {
            let ptr = cmd_u64(payload, 0) as *mut RigidBodyMemHandle;
            return crate::rapier::rigid_body::world_insert_rigid_body(world, ptr);
        },
        CMD_WORLD_ADD_COLLIDER_BODY => unsafe {
            let ptr = cmd_u64(payload, 0) as *mut ColliderMemHandle;
            return crate::rapier::collider::world_insert_collider(world, ptr);
        },
        CMD_WORLD_ADD_COLLIDER_WITH_PARENT => unsafe {
            let ptr = cmd_u64(payload, 0) as *mut ColliderMemHandle;
            let mut parent = cmd_u64(payload, 8);
            if parent == u64::MAX {
                parent = out_slot_handle(write_out, cmd_u32(payload, 16));
            }
            if parent == 0 {
                return 0;
            }
            return crate::rapier::collider::world_insert_collider_with_parent(world, ptr, parent);
        },
        CMD_WORLD_ADD_IMPULSE_JOINT => unsafe {
            let mut body1 = cmd_u64(payload, 8);
            if body1 == u64::MAX {
                body1 = out_slot_handle(write_out, cmd_u32(payload, 32));
            }
            let mut body2 = cmd_u64(payload, 16);
            if body2 == u64::MAX {
                body2 = out_slot_handle(write_out, cmd_u32(payload, 36));
            }
            if body1 == 0 || body2 == 0 {
                return 0;
            }
            let ptr = cmd_u64(payload, 24) as *mut JointBuilderHandle;
            return crate::rapier::joints::world_insert_impulse_joint(
                world,
                body1,
                body2,
                ptr,
                Bool::TRUE,
            );
        },
        CMD_WORLD_ADD_MULTIBODY_JOINT => unsafe {
            let mut body1 = cmd_u64(payload, 8);
            if body1 == u64::MAX {
                body1 = out_slot_handle(write_out, cmd_u32(payload, 32));
            }
            let mut body2 = cmd_u64(payload, 16);
            if body2 == u64::MAX {
                body2 = out_slot_handle(write_out, cmd_u32(payload, 36));
            }
            if body1 == 0 || body2 == 0 {
                return 0;
            }
            let ptr = cmd_u64(payload, 24) as *mut JointBuilderHandle;
            return crate::rapier::joints::world_insert_multibody_joint(
                world,
                body1,
                body2,
                ptr,
                Bool::TRUE,
            );
        },
        _ => {}
    }
    let wake = cmd_bool(match kind {
        CMD_BODY_SET_STATUS => (unsafe { cmd_u32(payload, 12) } != 0),
        CMD_BODY_SET_POSE => (unsafe { cmd_u32(payload, 56) } & 1 != 0),
        CMD_BODY_SET_TRANSLATION
        | CMD_BODY_SET_LINVEL
        | CMD_BODY_SET_ANGVEL
        | CMD_BODY_ADD_FORCE
        | CMD_BODY_ADD_TORQUE
        | CMD_BODY_APPLY_IMPULSE
        | CMD_BODY_APPLY_TORQUE_IMPULSE => (unsafe { cmd_u32(payload, 32) } != 0),
        CMD_BODY_SET_ROTATION => (unsafe { cmd_u32(payload, 40) } != 0),
        CMD_BODY_ADD_FORCE_AT_POINT => (unsafe { cmd_u32(payload, 56) } != 0),
        CMD_BODY_RESET_FORCE | CMD_BODY_RESET_TORQUE => (unsafe { cmd_u32(payload, 8) } != 0),
        _ => false,
    });
    let handle = unsafe { cmd_u64(payload, 0) };
    let ok = match kind {
        CMD_WORLD_REMOVE_RIGID_BODY | CMD_WORLD_REMOVE_RIGID_BODY_AFTER_COPY => unsafe {
            crate::rapier::rigid_body::world_remove_rigid_body(
                world,
                handle,
                cmd_bool(cmd_u32(payload, 8) != 0),
            )
            .0 != 0
        },
        CMD_WORLD_REMOVE_COLLIDER_BODY | CMD_WORLD_REMOVE_COLLIDER_BODY_AFTER_COPY => unsafe {
            crate::rapier::collider::world_remove_collider(
                world,
                handle,
                cmd_bool(cmd_u32(payload, 8) != 0),
            )
            .0 != 0
        },
        CMD_WORLD_REMOVE_IMPULSE_JOINT => unsafe {
            crate::rapier::joints::world_remove_impulse_joint(
                world,
                handle,
                cmd_bool(cmd_u32(payload, 8) != 0),
            )
            .0 != 0
        },
        CMD_WORLD_REMOVE_MULTIBODY_JOINT => unsafe {
            crate::rapier::joints::world_remove_multibody_joint(
                world,
                handle,
                cmd_bool(cmd_u32(payload, 8) != 0),
            )
            .0 != 0
        },
        CMD_WORLD_DESTROY => {
            set_error(
                ERR_UNSUPPORTED,
                "world destroy cannot run inside the command ring",
            );
            false
        }
        CMD_WORLD_CLEAR_EVENTS => {
            crate::rapier::events::world_clear_events(world);
            true
        }
        CMD_MULTIBODY_JOINT_SET_MOTOR => unsafe {
            crate::rapier::joints::world_multibody_joint_set_motor(
                world,
                handle,
                cmd_u32(payload, 8),
                cmd_f64(payload, 16),
                cmd_f64(payload, 24),
            )
            .0 != 0
        },
        CMD_BODY_SET_STATUS => unsafe {
            crate::rapier::rigid_body::rigid_body_set_status(
                world,
                handle,
                cmd_u32(payload, 8),
                wake,
            )
            .0 != 0
        },
        CMD_BODY_SET_POSE => unsafe {
            let pos = cmd_vec3(payload, 8);
            let x = cmd_f64(payload, 32);
            let y = cmd_f64(payload, 40);
            let z = cmd_f64(payload, 48);
            let w2 = 1.0 - x * x - y * y - z * z;
            let mut w = w2.max(0.0).sqrt();
            if (cmd_u32(payload, 56) & 2) != 0 {
                w = -w;
            }
            let q = Quat {
                i: x,
                j: y,
                k: z,
                w,
            };
            crate::rapier::rigid_body::rigid_body_set_pose(world, handle, pos, q, wake).0 != 0
        },
        CMD_BODY_SET_NEXT_KINEMATIC_POSITION => unsafe {
            crate::rapier::rigid_body::rigid_body_set_next_kinematic_position(
                world,
                handle,
                cmd_vec3(payload, 8),
            )
            .0 != 0
        },
        CMD_BODY_SET_TRANSLATION => unsafe {
            crate::rapier::rigid_body::rigid_body_set_translation(
                world,
                handle,
                cmd_vec3(payload, 8),
                wake,
            )
            .0 != 0
        },
        CMD_BODY_SET_ROTATION => unsafe {
            crate::rapier::rigid_body::rigid_body_set_rotation(
                world,
                handle,
                cmd_quat(payload, 8),
                wake,
            )
            .0 != 0
        },
        CMD_BODY_SET_LINVEL => unsafe {
            crate::rapier::rigid_body::rigid_body_set_linvel(
                world,
                handle,
                cmd_vec3(payload, 8),
                wake,
            )
            .0 != 0
        },
        CMD_BODY_SET_ANGVEL => unsafe {
            crate::rapier::rigid_body::rigid_body_set_angvel(
                world,
                handle,
                cmd_vec3(payload, 8),
                wake,
            )
            .0 != 0
        },
        CMD_BODY_ADD_FORCE => unsafe {
            crate::rapier::rigid_body::rigid_body_add_force(
                world,
                handle,
                cmd_vec3(payload, 8),
                wake,
            )
            .0 != 0
        },
        CMD_BODY_ADD_FORCE_AT_POINT => unsafe {
            crate::rapier::rigid_body::rigid_body_add_force_at_point(
                world,
                handle,
                cmd_vec3(payload, 8),
                cmd_vec3(payload, 32),
                wake,
            )
            .0 != 0
        },
        CMD_BODY_RESET_FORCE => {
            crate::rapier::rigid_body::rigid_body_reset_force(world, handle, wake).0 != 0
        }
        CMD_BODY_ADD_TORQUE => unsafe {
            crate::rapier::rigid_body::rigid_body_add_torque(
                world,
                handle,
                cmd_vec3(payload, 8),
                wake,
            )
            .0 != 0
        },
        CMD_BODY_RESET_TORQUE => {
            crate::rapier::rigid_body::rigid_body_reset_torque(world, handle, wake).0 != 0
        }
        CMD_BODY_APPLY_IMPULSE => unsafe {
            crate::rapier::rigid_body::rigid_body_apply_impulse(
                world,
                handle,
                cmd_vec3(payload, 8),
                wake,
            )
            .0 != 0
        },
        CMD_BODY_APPLY_TORQUE_IMPULSE => unsafe {
            crate::rapier::rigid_body::rigid_body_apply_torque_impulse(
                world,
                handle,
                cmd_vec3(payload, 8),
                wake,
            )
            .0 != 0
        },
        CMD_BODY_SET_ENABLE_CCD => unsafe {
            crate::rapier::rigid_body::rigid_body_enable_ccd(
                world,
                handle,
                cmd_bool(cmd_u32(payload, 8) != 0),
            )
            .0 != 0
        },
        CMD_BODY_SET_SLEEP => crate::rapier::rigid_body::rigid_body_sleep(world, handle).0 != 0,
        CMD_BODY_SET_WAKE_UP => unsafe {
            crate::rapier::rigid_body::rigid_body_wake_up(
                world,
                handle,
                cmd_bool(cmd_u32(payload, 8) != 0),
            )
            .0 != 0
        },
        CMD_COLLIDER_SET_TRANSLATION => unsafe {
            crate::rapier::collider::collider_set_translation(world, handle, cmd_vec3(payload, 8)).0
                != 0
        },
        CMD_COLLIDER_SET_ROTATION => unsafe {
            crate::rapier::collider::collider_set_rotation(world, handle, cmd_quat(payload, 8)).0
                != 0
        },
        CMD_COLLIDER_SET_POSE => unsafe {
            let pos = cmd_vec3(payload, 8);
            let x = cmd_f64(payload, 32);
            let y = cmd_f64(payload, 40);
            let z = cmd_f64(payload, 48);
            let w2 = 1.0 - x * x - y * y - z * z;
            let mut w = w2.max(0.0).sqrt();
            if (cmd_u32(payload, 56) & 2) != 0 {
                w = -w;
            }
            crate::rapier::collider::collider_set_pose(
                world,
                handle,
                pos,
                Quat {
                    i: x,
                    j: y,
                    k: z,
                    w,
                },
            )
            .0 != 0
        },
        CMD_COLLIDER_SET_SENSOR => unsafe {
            crate::rapier::collider::collider_set_sensor(
                world,
                handle,
                cmd_bool(cmd_u32(payload, 8) != 0),
            )
            .0 != 0
        },
        CMD_COLLIDER_SET_FRICTION => unsafe {
            crate::rapier::collider::collider_set_friction(world, handle, cmd_f64(payload, 8)).0
                != 0
        },
        CMD_COLLIDER_SET_FRICTION_COMBINE_RULE => unsafe {
            crate::rapier::collider::collider_set_friction_combine_rule(
                world,
                handle,
                cmd_u32(payload, 8),
            )
            .0 != 0
        },
        CMD_COLLIDER_SET_RESTITUTION => unsafe {
            crate::rapier::collider::collider_set_restitution(world, handle, cmd_f64(payload, 8)).0
                != 0
        },
        CMD_COLLIDER_SET_RESTITUTION_COMBINE_RULE => unsafe {
            crate::rapier::collider::collider_set_restitution_combine_rule(
                world,
                handle,
                cmd_u32(payload, 8),
            )
            .0 != 0
        },
        CMD_COLLIDER_SET_COLLISION_GROUPS => unsafe {
            let groups = InteractionGroupsDesc {
                memberships: cmd_u32(payload, 8),
                filter: cmd_u32(payload, 12),
            };
            crate::rapier::collider::collider_set_collision_groups(world, handle, groups).0 != 0
        },
        CMD_COLLIDER_SET_SOLVER_GROUPS => unsafe {
            let groups = InteractionGroupsDesc {
                memberships: cmd_u32(payload, 8),
                filter: cmd_u32(payload, 12),
            };
            crate::rapier::collider::collider_set_solver_groups(world, handle, groups).0 != 0
        },
        CMD_COLLIDER_SET_ACTIVE_EVENTS => unsafe {
            crate::rapier::collider::collider_set_active_events(world, handle, cmd_u32(payload, 8))
                .0
                != 0
        },
        CMD_COLLIDER_SET_ACTIVE_HOOKS => unsafe {
            crate::rapier::collider::collider_set_active_hooks(world, handle, cmd_u32(payload, 8)).0
                != 0
        },
        CMD_COLLIDER_SET_CONTACT_FORCE_EVENT_THRESHOLD => unsafe {
            crate::rapier::collider::collider_set_contact_force_event_threshold(
                world,
                handle,
                cmd_f64(payload, 8),
            )
            .0 != 0
        },
        _ => {
            set_error(ERR_UNSUPPORTED, "unsupported command type");
            false
        }
    };
    if ok { 1 } else { 0 }
}

/// Read `[tail, head)` command slots serially.
///
/// The Java producer owns `head`/`tail`. This function only reads and parses
/// slots; it returns the number read. The write region must be at least
/// [`MPS_COMMAND_RING_BYTES`] bytes, which means `world_double_buffer_create`
/// must receive a large enough `ring_bytes`.
///
/// The world gate is held only while the region addresses are fetched:
/// `apply_command` dispatches to the public entries, which take the gate
/// themselves.
///
/// # Safety
///
/// `world` must be a valid pointer returned by `world_create`.
#[unsafe(no_mangle)]
pub extern "C" fn world_read_commands(world: *mut WorldHandle, count: u32) -> u32 {
    ffi_guard(0, || {
        let (base, write_out) = {
            let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
                set_error(ERR_NULL_POINTER, "world is null");
                return 0;
            };
            let Some(buffer) = world.inner.double_buffer.as_ref() else {
                return 0;
            };
            if buffer.write_size() < COMMAND_RING_BYTES {
                return 0;
            }
            (
                buffer.write_address() as *const u8,
                buffer.write_out_address() as *mut u8,
            )
        };
        let count = count as usize;
        for index in 0..count {
            let slot = index * COMMAND_SLOT_BYTES;
            let kind = unsafe { base.add(slot).cast::<u32>().read_unaligned() };
            let result = unsafe { apply_command(world, kind, base.add(slot + 4), write_out) };
            let result = if result == 0 { u64::MAX - 1 } else { result };
            unsafe {
                write_out
                    .add(index * COMMAND_WRITE_OUT_SLOT_BYTES)
                    .cast::<u64>()
                    .write_unaligned(result);
            }
        }
        clear_error();
        count as u32
    })
}

// ---------------------------------------------------------------------------
// Tests

// ---------------------------------------------------------------------------
// Shared Arena FFI — zero-JNI physics data access
//
// The entries below are published C ABI, so every one of them exists with its
// exact symbol, parameter list and return type in **both** build
// configurations. What changes is the answer:
//
// - with the `arena` feature (the default) they behave as documented, and
// - without it the implementation is not in the library at all, so they refuse
//   instead of pretending to succeed: `Bool::FALSE` plus `ERR_UNSUPPORTED` for
//   the boolean entries, `0` for the integer and pointer accessors, and a
//   no-op that reports `ERR_UNSUPPORTED` for the two `void` entries. No entry
//   returns a struct, so the "zeroed struct" case does not arise here.
//
// `world_get_shared_arena_address` returning `0` and
// `world_get_shared_arena_segment_count` returning `0` are the "this host has
// no arena" answers a host must already handle: they are exactly what a
// feature-on build returns before `world_create_shared_arena` is called. A
// host that asks `world_create_shared_arena` learns the difference, because
// the refusal sets `ERR_UNSUPPORTED` and `last_error_*` says so.
// ---------------------------------------------------------------------------

/// The message the arena entries report when the implementation is not part of
/// this library. Only a stripped build can produce it, so it is compiled only
/// there.
#[cfg(not(feature = "arena"))]
const ARENA_NOT_BUILT_IN: &str = "the shared-memory arena is not compiled into this library (built without the `arena` feature); use the classic FFI read-back";

/// Whether this build carries the shared-memory arena implementation.
///
/// The single source of truth for "is the arena compiled in", so a probe
/// (`mps-ffm`'s `abi_supports_arena`, the access-mode report in `mps-jni`) asks
/// this instead of repeating the `cfg` test in another crate. `false` means
/// every `world_*arena*` entry answers as its "not built in" case documents:
/// creation refuses with `ERR_UNSUPPORTED`, and the accessors answer `0`.
pub fn arena_compiled() -> bool {
    cfg!(feature = "arena")
}

/// Create a shared-memory physics arena.
///
/// Returns the arena pointer as a u64 (suitable for `MemorySegment.ofAddress` in Java).
/// The arena persists for the lifetime of the world.
///
/// At most one arena may exist per world. Calling this again while an arena
/// is still live fails with `ERR_INVALID_ARGUMENT` and leaves the existing
/// arena untouched — call `world_destroy_shared_arena` first to recreate one.
///
/// WARNING (Java side): before calling `world_destroy_shared_arena`, the
/// `MemorySegment` mapping the arena must be released/unmapped; destroying
/// the arena frees the underlying memory, and any still-mapped Java segment
/// would become a use-after-free. The same holds for a
/// `worldGetArenaDirectByteBuffer` result. A later
/// `world_create_shared_arena` is a **new allocation**: fetch
/// [`world_shared_arena_descriptor`] again and rebuild every mapping instead of
/// reusing the old buffer, even if the address looks unchanged.
///
/// `max_bodies` — max concurrent bodies to mirror
/// `max_events` — max pending collision/contact events
/// `max_commands` — max pending commands (force/set pose etc.)
/// `out_address` — receives the arena base address
/// `out_size` — receives the total arena size in bytes (for Java MemorySegment mapping)
///
/// Without the `arena` feature this returns `Bool::FALSE`, sets
/// `ERR_UNSUPPORTED` and leaves both out-parameters untouched: the library has
/// no arena implementation, so there is no address and no size to report.
///
/// # Safety
/// `world` must be a valid pointer returned by `world_create`; `out_address`
/// and `out_size` may be null, otherwise each must point to a writable u64.
#[unsafe(no_mangle)]
pub extern "C" fn world_create_shared_arena(
    world: *mut WorldHandle,
    max_bodies: u32,
    max_colliders: u32,
    max_events: u32,
    max_commands: u32,
    out_address: *mut u64,
    out_size: *mut u64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        // Not built in: no arena can ever exist in this library, so the refusal
        // is the whole answer — including leaving the two out-parameters
        // untouched, because there is no address and no size to report.
        #[cfg(not(feature = "arena"))]
        {
            let _ = (
                world,
                max_bodies,
                max_colliders,
                max_events,
                max_commands,
                out_address,
                out_size,
            );
            set_error(ERR_UNSUPPORTED, ARENA_NOT_BUILT_IN);
            Bool::FALSE
        }
        #[cfg(feature = "arena")]
        {
            let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
                set_error(ERR_NULL_POINTER, "world is null");
                return Bool::FALSE;
            };
            if world.inner.shared_arena.is_some() {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "shared arena already exists; destroy it before recreating",
                );
                return Bool::FALSE;
            }
            if max_bodies == 0 || max_colliders == 0 || max_events == 0 || max_commands == 0 {
                set_error(ERR_INVALID_ARGUMENT, "arena capacities must be >0");
                return Bool::FALSE;
            }

            let Some(arena) = crate::rapier::shared_arena::SharedPhysicsArena::new(
                max_bodies,
                max_colliders,
                max_events,
                max_commands,
            ) else {
                set_error(ERR_CAPACITY, "arena capacities exceed limits");
                return Bool::FALSE;
            };
            let addr = arena.address();
            let sz = arena.size() as u64;

            world.inner.shared_arena = Some(Box::new(arena));

            if let Some(p) = unsafe { out_address.as_mut() } {
                *p = addr;
            }
            if let Some(p) = unsafe { out_size.as_mut() } {
                *p = sz;
            }
            clear_error();
            Bool::TRUE
        }
    })
}

/// Destroy the shared arena (if any).
///
/// Every mapping of the arena dies with this call: release the
/// `MemorySegment` / `ByteBuffer` **before** calling it, and fetch a fresh
/// [`world_shared_arena_descriptor`] after the next
/// [`world_create_shared_arena`]. The descriptor's epoch is what lets a host
/// recognize that a cached mapping belongs to the destroyed allocation.
///
/// # Safety
/// `world` must be a valid pointer returned by `world_create` (or null).  Any
/// Java `MemorySegment` mapping the arena must be released before this call.
///
/// Without the `arena` feature there is nothing to destroy and the entry is a
/// no-op that reports `ERR_UNSUPPORTED` — a `void` entry cannot answer
/// otherwise, and the error slot is what keeps the refusal visible.
#[unsafe(no_mangle)]
pub extern "C" fn world_destroy_shared_arena(world: *mut WorldHandle) {
    ffi_guard((), || {
        #[cfg(not(feature = "arena"))]
        {
            let _ = world;
            set_error(ERR_UNSUPPORTED, ARENA_NOT_BUILT_IN);
        }
        #[cfg(feature = "arena")]
        {
            if let Some((_world_lock, world)) = unsafe { world_mut(world) } {
                world.inner.shared_arena = None;
            }
        }
    })
}

/// Get the arena address (returns 0 if no arena).
///
/// Returns `0` without the `arena` feature too: "no arena here" is already a
/// documented answer of this entry, and the reason is available from
/// [`arena_compiled`] and from `world_create_shared_arena`'s refusal.
///
/// **Do not pair this with [`world_get_shared_arena_size`] to map the arena.**
/// The two calls are two separate gate acquisitions, so a host on one thread can
/// observe the address of a newly created arena with the size of the one that
/// was just destroyed. Use [`world_shared_arena_descriptor`] for the mapping
/// step; these single-word getters stay for diagnostics and for hosts that
/// already hold a mapping they know is current.
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn world_get_shared_arena_address(world: *const WorldHandle) -> u64 {
    ffi_guard(0, || {
        #[cfg(not(feature = "arena"))]
        {
            let _ = world;
            0
        }
        #[cfg(feature = "arena")]
        {
            let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
                return 0;
            };
            world.inner.shared_arena.as_ref().map_or(0, |a| a.address())
        }
    })
}

/// Number of collision / contact-force events the shared arena dropped because
/// the event ring was full.
///
/// A full ring is reported here instead of through the error slot: world_step
/// still succeeds, and the host decides whether to grow the ring. The counter
/// is monotonic for the lifetime of the arena and resets when the arena is
/// recreated.
///
/// `0` without the `arena` feature: no ring exists to drop anything.
///
/// # Safety
/// world must be a valid world pointer (or null); null yields 0.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_shared_arena_dropped(world: *const WorldHandle) -> u32 {
    ffi_guard(0, || {
        #[cfg(not(feature = "arena"))]
        {
            let _ = world;
            0
        }
        #[cfg(feature = "arena")]
        {
            let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
                return 0;
            };
            world
                .inner
                .shared_arena
                .as_ref()
                .map_or(0, |arena| arena.dropped_events())
        }
    })
}

/// Number of shared-arena commands the drain rejected since the arena was
/// created.
///
/// A command is rejected when the host declared the wrong command-protocol
/// version, named a `cmd_type` this build does not know, targeted a body index
/// that is not live, passed a non-finite argument, sent a quaternion that is not
/// unit-length, or asked for a negative damping.  The first rejection of a step
/// is also what `last_error_*` reports; this counter covers the rest and is not
/// cleared by a later successful step.
///
/// `0` without the `arena` feature: no command ring exists, so nothing can be
/// rejected.
///
/// # Safety
/// world must be a valid world pointer (or null); null yields 0.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_shared_arena_rejected_commands(world: *const WorldHandle) -> u32 {
    ffi_guard(0, || {
        #[cfg(not(feature = "arena"))]
        {
            let _ = world;
            0
        }
        #[cfg(feature = "arena")]
        {
            let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
                return 0;
            };
            world
                .inner
                .shared_arena
                .as_ref()
                .map_or(0, |arena| arena.rejected_commands())
        }
    })
}

/// Get the arena size (returns 0 if no arena).
///
/// Returns `0` without the `arena` feature as well (see
/// [`world_get_shared_arena_address`]).
///
/// Like [`world_get_shared_arena_address`], this is a single-word read: it is
/// **not** safe to combine the two for a mapping. Ask
/// [`world_shared_arena_descriptor`] for address, size and epoch in one
/// snapshot.
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn world_get_shared_arena_size(world: *const WorldHandle) -> u64 {
    ffi_guard(0, || {
        #[cfg(not(feature = "arena"))]
        {
            let _ = world;
            0
        }
        #[cfg(feature = "arena")]
        {
            let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
                return 0;
            };
            world
                .inner
                .shared_arena
                .as_ref()
                .map_or(0, |a| a.size() as u64)
        }
    })
}

/// One atomic snapshot of the shared arena: `[address, size, epoch]`.
///
/// This is the entry a host must use whenever it is about to **map** the arena
/// (a `java.nio.ByteBuffer`, an FFM `MemorySegment`, a raw pointer). The two
/// getters [`world_get_shared_arena_address`] and [`world_get_shared_arena_size`]
/// each take the world gate, but they take it *twice*: another thread can run
/// `world_destroy_shared_arena` + `world_create_shared_arena` between them, and
/// the host then maps the new address with the old size. This entry reads all
/// three words while holding one shared gate, so address and size always
/// describe the same allocation, and the host never has to reason about the
/// interleaving.
///
/// `out` receives, in this order:
///
/// ```text
/// out[0] = base address of segment 0 (0 never happens on success)
/// out[1] = total logical size in bytes
/// out[2] = publication epoch of this allocation
/// ```
///
/// The epoch is `0` on a freshly created arena and increments by one per
/// `world_step` publication, so it strictly increases while the arena lives and
/// **starts over** when the arena is destroyed and recreated (see the
/// `shared_arena` module docs). A host that keeps a cached mapping compares the
/// epoch it last accepted with this one: a smaller value — or a different
/// address/size — means the mapping belongs to a previous allocation and must be
/// released and rebuilt. The epoch is not a frame counter; `frame_generation` in
/// the arena header is what a host re-reads around the slots of one frame.
///
/// Returns `3` when the three values were written. On failure it returns `0` and
/// writes nothing:
///
/// - `ERR_NULL_POINTER` — `world` is null (or not a live world) or `out` is null;
/// - `ERR_CAPACITY` — `capacity < 3`;
/// - `ERR_NOT_FOUND` — the world has no live arena (destroy it first, or create
///   one with [`world_create_shared_arena`]);
/// - `ERR_UNSUPPORTED` — the library was built without the `arena` feature.
///
/// A call that succeeds clears the error slot, like every other successful
/// out-parameter entry.
///
/// # Safety
/// `world` must be a valid world pointer (or null); `out` must point to at least
/// `capacity` writable `u64` values (or be null, which is refused).
#[unsafe(no_mangle)]
pub extern "C" fn world_shared_arena_descriptor(
    world: *const WorldHandle,
    out: *mut u64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        #[cfg(not(feature = "arena"))]
        {
            let _ = (world, out, capacity);
            set_error(ERR_UNSUPPORTED, ARENA_NOT_BUILT_IN);
            return 0;
        }
        #[cfg(feature = "arena")]
        {
            if out.is_null() {
                set_error(ERR_NULL_POINTER, "arena descriptor output is null");
                return 0;
            }
            if capacity < 3 {
                set_error(
                    ERR_CAPACITY,
                    "arena descriptor output capacity must be at least 3",
                );
                return 0;
            }
            let Some(arena) = world.inner.shared_arena.as_deref() else {
                set_error(ERR_NOT_FOUND, "world has no shared arena");
                return 0;
            };
            // Read all three through one `&SharedPhysicsArena` while the shared
            // world gate is held: destroy/create need the exclusive gate, so they
            // cannot interleave here and the words describe one allocation.
            let address = arena.address();
            let size = arena.size() as u64;
            let epoch = arena.publish_epoch();
            // SAFETY: the caller documents `out` (checked non-null above) as at
            // least `capacity` writable `u64` values, and `capacity >= 3`.
            let values = unsafe { std::slice::from_raw_parts_mut(out, 3) };
            values[0] = address;
            values[1] = size;
            values[2] = epoch;
            clear_error();
            3
        }
    })
}

/// Number of physical segments the shared arena is split into (0 without an
/// arena).
///
/// `1` for every arena that fits in one host mapping, which is every
/// configuration that was legal before segmentation existed: such a host keeps
/// mapping `world_get_shared_arena_address` + `world_get_shared_arena_size` as
/// one buffer. A larger arena raises header `flags` bit
/// `MPS_CORE_ARENA_FLAG_SEGMENTED` and the host maps segment `0..count` through
/// the `world_get_shared_arena_segment_*` accessors.
///
/// `0` without the `arena` feature: no arena, so no segments. A host that
/// loops `0..count` therefore does nothing instead of mapping garbage.
///
/// # Safety
/// `world` must be a valid world pointer (or null); null yields 0.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_shared_arena_segment_count(world: *const WorldHandle) -> u32 {
    ffi_guard(0, || {
        #[cfg(not(feature = "arena"))]
        {
            let _ = world;
            0
        }
        #[cfg(feature = "arena")]
        {
            let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
                return 0;
            };
            world
                .inner
                .shared_arena
                .as_ref()
                .map_or(0, |a| a.segment_count())
        }
    })
}

/// Address of arena segment `index` (0 when there is no arena, or the index is
/// out of range).
///
/// `0` without the `arena` feature, for the same reason: there is no segment
/// to address.
///
/// # Safety
/// `world` must be a valid world pointer (or null); null yields 0.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_shared_arena_segment_address(
    world: *const WorldHandle,
    index: u32,
) -> u64 {
    ffi_guard(0, || {
        #[cfg(not(feature = "arena"))]
        {
            let _ = (world, index);
            0
        }
        #[cfg(feature = "arena")]
        {
            let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
                return 0;
            };
            world
                .inner
                .shared_arena
                .as_ref()
                .map_or(0, |a| a.segment_address(index))
        }
    })
}

/// Size in bytes of arena segment `index` (0 when there is no arena, or the
/// index is out of range). Never exceeds
/// `MPS_CORE_ARENA_SEGMENT_BYTES`, so it always fits a `ByteBuffer.capacity()`.
///
/// `0` without the `arena` feature.
///
/// # Safety
/// `world` must be a valid world pointer (or null); null yields 0.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_shared_arena_segment_size(
    world: *const WorldHandle,
    index: u32,
) -> u64 {
    ffi_guard(0, || {
        #[cfg(not(feature = "arena"))]
        {
            let _ = (world, index);
            0
        }
        #[cfg(feature = "arena")]
        {
            let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
                return 0;
            };
            world
                .inner
                .shared_arena
                .as_ref()
                .map_or(0, |a| a.segment_size(index))
        }
    })
}

/// Logical arena offset segment `index` starts at (0 when out of range).
///
/// With the per-segment `size`, this lets a host resolve any logical offset
/// (a body slot, a command slot, a ring position) to its segment without
/// hard-coding the layout: the offsets and strides in the header stay
/// authoritative.
///
/// `0` without the `arena` feature.
///
/// # Safety
/// `world` must be a valid world pointer (or null); null yields 0.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_shared_arena_segment_logical_start(
    world: *const WorldHandle,
    index: u32,
) -> u64 {
    ffi_guard(0, || {
        #[cfg(not(feature = "arena"))]
        {
            let _ = (world, index);
            0
        }
        #[cfg(feature = "arena")]
        {
            let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
                return 0;
            };
            world
                .inner
                .shared_arena
                .as_ref()
                .map_or(0, |a| a.segment_logical_start(index))
        }
    })
}

/// First body slot (arena index) held by segment `index`, or `u32::MAX` when
/// the segment holds no body slot.
///
/// `0` without the `arena` feature — not `u32::MAX`, which this entry reserves
/// for "segment holds no body slot": a stripped build reports `0` here and
/// `0` from `world_get_shared_arena_segment_count`, so a host that only asks
/// after seeing a non-zero count never reads this answer.
///
/// # Safety
/// `world` must be a valid world pointer (or null); null yields `u32::MAX`.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_shared_arena_segment_body_base(
    world: *const WorldHandle,
    index: u32,
) -> u32 {
    ffi_guard(u32::MAX, || {
        #[cfg(not(feature = "arena"))]
        {
            let _ = (world, index);
            0
        }
        #[cfg(feature = "arena")]
        {
            let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
                return u32::MAX;
            };
            world
                .inner
                .shared_arena
                .as_ref()
                .map_or(u32::MAX, |a| a.segment_body_base(index))
        }
    })
}

/// Number of body slots segment `index` holds (0 when it holds none).
///
/// This is the per-segment body capacity: a host that maps segments instead of
/// the whole arena reads body `i` from the segment whose
/// `[body_base, body_base + body_capacity)` range contains `i`.
///
/// `0` without the `arena` feature: the library publishes no body slots.
///
/// # Safety
/// `world` must be a valid world pointer (or null); null yields 0.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_shared_arena_segment_body_capacity(
    world: *const WorldHandle,
    index: u32,
) -> u32 {
    ffi_guard(0, || {
        #[cfg(not(feature = "arena"))]
        {
            let _ = (world, index);
            0
        }
        #[cfg(feature = "arena")]
        {
            let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
                return 0;
            };
            world
                .inner
                .shared_arena
                .as_ref()
                .map_or(0, |a| a.segment_body_capacity(index))
        }
    })
}

/// First body whose handle-map entry segment `index` holds (`u32::MAX` when it
/// holds none, or when the handle map is disabled).
///
/// `0` without the `arena` feature, like
/// [`world_get_shared_arena_segment_body_base`].
///
/// # Safety
/// `world` must be a valid world pointer (or null); null yields `u32::MAX`.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_shared_arena_segment_handle_base(
    world: *const WorldHandle,
    index: u32,
) -> u32 {
    ffi_guard(u32::MAX, || {
        #[cfg(not(feature = "arena"))]
        {
            let _ = (world, index);
            0
        }
        #[cfg(feature = "arena")]
        {
            let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
                return u32::MAX;
            };
            world
                .inner
                .shared_arena
                .as_ref()
                .map_or(u32::MAX, |a| a.segment_handle_base(index))
        }
    })
}

/// Number of handle-map entries segment `index` holds (0 when none).
///
/// `0` without the `arena` feature.
///
/// # Safety
/// `world` must be a valid world pointer (or null); null yields 0.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_shared_arena_segment_handle_capacity(
    world: *const WorldHandle,
    index: u32,
) -> u32 {
    ffi_guard(0, || {
        #[cfg(not(feature = "arena"))]
        {
            let _ = (world, index);
            0
        }
        #[cfg(feature = "arena")]
        {
            let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
                return 0;
            };
            world
                .inner
                .shared_arena
                .as_ref()
                .map_or(0, |a| a.segment_handle_capacity(index))
        }
    })
}

/// Reset the event ring (Java calls this after draining events).
///
/// # Safety
/// `world` must be a valid pointer returned by `world_create` (or null) and not
/// yet destroyed.
///
/// Without the `arena` feature this is a no-op that reports `ERR_UNSUPPORTED`:
/// there is no event ring to reset.
#[unsafe(no_mangle)]
pub extern "C" fn world_reset_shared_arena_events(world: *mut WorldHandle) {
    ffi_guard((), || {
        #[cfg(not(feature = "arena"))]
        {
            let _ = world;
            set_error(ERR_UNSUPPORTED, ARENA_NOT_BUILT_IN);
        }
        #[cfg(feature = "arena")]
        {
            let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
                return;
            };
            if let Some(ref arena) = world.inner.shared_arena {
                arena.reset_event_ring();
            }
        }
    })
}

/// Enable or disable relative force for a rigid body.
/// When enabled, forces applied via `rigid_body_add_force_at_local_point`
/// will be applied at the local attachment point instead of world coordinates.
///
/// # Safety
/// `world` must be a valid pointer returned by `world_create` (or null).
#[cfg(feature = "relative-force")]
#[unsafe(no_mangle)]
pub extern "C" fn world_set_relative_force_enabled(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    enabled: Bool,
    local_point: Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(_) = world.inner.bodies.get(unpack_rigid_body_handle(handle)) else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        if !vec3_finite(local_point) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite local point");
            return Bool::FALSE;
        }
        world
            .inner
            .relative_force
            .insert(handle, (enabled.0 != 0, local_point));
        clear_error();
        Bool::TRUE
    })
}

/// Check if relative force is enabled for a rigid body.
///
/// # Safety
/// `world` must be a valid pointer returned by `world_create` (or null).
#[cfg(feature = "relative-force")]
#[unsafe(no_mangle)]
pub extern "C" fn world_get_relative_force_enabled(
    world: *const WorldHandle,
    handle: RigidBodyHandleRaw,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(_) = world.inner.bodies.get(unpack_rigid_body_handle(handle)) else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        let enabled = world
            .inner
            .relative_force
            .get(&handle)
            .map(|v| v.0)
            .unwrap_or(false);
        clear_error();
        Bool(enabled as u8)
    })
}

/// Get the local attachment point for relative force.
///
/// # Safety
/// `world` must be a valid pointer returned by `world_create` (or null).
#[cfg(feature = "relative-force")]
#[unsafe(no_mangle)]
pub extern "C" fn world_get_relative_force_local_point(
    world: *const WorldHandle,
    handle: RigidBodyHandleRaw,
) -> Vec3 {
    ffi_guard(Vec3::default(), || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Vec3::default();
        };
        let Some(_) = world.inner.bodies.get(unpack_rigid_body_handle(handle)) else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Vec3::default();
        };
        let local_point = world
            .inner
            .relative_force
            .get(&handle)
            .map(|v| v.1)
            .unwrap_or(Vec3::default());
        clear_error();
        local_point
    })
}

/// Set the local attachment point for relative force.
///
/// # Safety
/// `world` must be a valid pointer returned by `world_create` (or null).
#[cfg(feature = "relative-force")]
#[unsafe(no_mangle)]
pub extern "C" fn world_set_relative_force_local_point(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
    local_point: Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(_) = world.inner.bodies.get(unpack_rigid_body_handle(handle)) else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        if !vec3_finite(local_point) {
            set_error(ERR_INVALID_ARGUMENT, "non-finite local point");
            return Bool::FALSE;
        }
        // Insert-or-update: keep existing enabled state, only replace point.
        world
            .inner
            .relative_force
            .entry(handle)
            .and_modify(|(_, point)| *point = local_point)
            .or_insert((false, local_point));
        clear_error();
        Bool::TRUE
    })
}

/// Remove relative force configuration for a rigid body.
///
/// # Safety
/// `world` must be a valid pointer returned by `world_create` (or null).
#[cfg(feature = "relative-force")]
#[unsafe(no_mangle)]
pub extern "C" fn world_remove_relative_force(
    world: *mut WorldHandle,
    handle: RigidBodyHandleRaw,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let removed = world.inner.relative_force.remove(&handle).is_some();
        if !removed {
            set_error(ERR_NOT_FOUND, "relative force not configured for this body");
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Enable or disable collision detection between two specific colliders, regardless
/// of their collision groups, solver hooks, or whether they are connected by a joint.
///
/// This surfaces the per-pair collision filtering exposed by Rapier's `World`
/// (`set_collision_enabled`). Unlike collision groups, the two colliders need not
/// belong to the same body or be jointed; any pair can be disabled. Disabling a
/// pair that was previously disabled (or enabling a pair that was never disabled)
/// is a no-op. The setting persists across `world_step` calls: a disabled pair's
/// existing contact manifolds are cleared on the next step.
///
/// # Safety
///
/// `world` must be a valid pointer returned by `world_create` (or null). `collider1`
/// and `collider2` must be valid `ColliderHandleRaw` values returned at insert time.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_collision_enabled(
    world: *mut WorldHandle,
    collider1: ColliderHandleRaw,
    collider2: ColliderHandleRaw,
    enabled: Bool,
) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return;
        };
        let c1 = unpack_collider_handle(collider1);
        let c2 = unpack_collider_handle(collider2);
        world.inner.set_collision_enabled(c1, c2, enabled.0 != 0);
    })
}
