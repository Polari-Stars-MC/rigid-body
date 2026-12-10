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

use crate::rapier::error::{
    ERR_CAPACITY, ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_UNSUPPORTED,
    clear_error, ffi_guard, set_error,
};
use crate::rapier::ffi::{
    Bool, ColliderHandleRaw, ColliderMemHandle, InteractionGroupsDesc, JointBuilderHandle,
    MAX_OUTPUT_CAPACITY, Quat, RigidBodyHandleRaw, RigidBodyMemHandle, Vec3, WorldHandle,
    force_law_type_from_u32, isometry_from_parts, pack_collider_handle, pack_impulse_joint_handle,
    pack_rigid_body_handle, quat_finite, unpack_collider_handle, unpack_rigid_body_handle,
    vec3_finite, vec3_to_rapier,
};
use crate::rapier::forces::{BodyForceLog, ForceFacade, ForceRegistry};
use crate::rapier::registry::IdRegistry;
use crate::rapier::terrain_gravity::TerrainGravitySource;

const MAX_STEP_SECONDS: f64 = 1.0;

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
    let mut selected: std::collections::HashSet<_> = handles.iter().copied().collect();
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
    for handle in selected {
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
    changed
}

fn apply_region_states(world: &mut PhysicsWorld, regions: &[WorldRegion], dt: f64) {
    let mut desired = std::collections::HashMap::new();
    for region in regions {
        for handle in world.region_handles(region.center, region.radius2.sqrt(), dt) {
            let entry = desired.entry(handle).or_insert((i32::MIN, region.active));
            if region.priority >= entry.0 {
                *entry = (region.priority, region.active);
            }
        }
    }
    for (handle, (_, active)) in desired {
        if let Some(body) = world.bodies.get_mut(handle) {
            if active && body.is_sleeping() {
                body.wake_up(true);
            } else if !active && !body.is_sleeping() {
                body.sleep();
            }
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
        let Some(w) = (unsafe { world.as_mut() }) else {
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
    /// Scratch buffer for arena command → handle mapping.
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
    /// P1.8: Coulomb hook 同步跟踪。`true` 时 `world_step` 末尾需要对一遍 collider
    /// 把 `MODIFY_SOLVER_CONTACTS` bit 设上；扫描完成后清零、记录当时的 collider 数量，
    /// 下次只在数量变化（新增/移除 collider）或 Coulomb law 切换时再扫。
    pub(crate) coulomb_hook_dirty: bool,
    /// P1.8: 上次完成 Coulomb hook 同步时的 `colliders.len()`，用于在 step 入口
    /// 廉价判定是否有新插入/移除的 collider 破坏了既有 hook 状态。
    pub(crate) coulomb_hook_last_collider_count: usize,
    /// P1.9: arena handle 映射的「当前正文长度」——上一次 `arena_idx_map` rebuild
    /// 时 `bodies.len()`。step 入口比较 `bodies.len()` 与此值，相等则跳过 clear+rebuild。
    pub(crate) arena_idx_map_body_count: usize,
}

impl Default for FrameWorkBuffers {
    fn default() -> Self {
        Self {
            body_log: Vec::with_capacity(256),
            friction_work: Vec::with_capacity(512),
            pending_forces: smallvec::SmallVec::new(),
            arena_idx_map: Vec::with_capacity(256),
            scratch_force_pairs: smallvec::SmallVec::new(),
            scratch_force_pairs_alt: smallvec::SmallVec::new(),
            scratch_body_data: smallvec::SmallVec::new(),
            coulomb_hook_dirty: true,
            coulomb_hook_last_collider_count: 0,
            arena_idx_map_body_count: 0,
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

/// Write one cold record, using the host-visible dirty bit for its leading
/// `updated` byte, then copy it into place.
#[inline]
unsafe fn db_finish_cold_stack(out: *mut u8, offset: usize, cold: &mut [u8], dirty: bool) {
    let len = cold.len();
    cold[0] = u8::from(dirty);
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
        let read_size = data_size.checked_add(ring_size)?;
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
            let target_bodies = Self::target_capacity(bodies, DOUBLE_BUFFER_MIN_BODIES);
            let target_colliders = Self::target_capacity(colliders, DOUBLE_BUFFER_MIN_COLLIDERS);
            let target_joints = Self::target_capacity(joints, DOUBLE_BUFFER_MIN_JOINTS);
            let target_data = Self::data_size_for(target_bodies, target_colliders, target_joints);
            if self.data_size > target_data && self.data_size - target_data >= self.data_size / 2 {
                new_bodies = target_bodies;
                new_colliders = target_colliders;
                new_joints = target_joints;
            }
        }

        if new_bodies == self.body_capacity
            && new_colliders == self.collider_capacity
            && new_joints == self.joint_capacity
        {
            return false;
        }

        let new_data_size = Self::data_size_for(new_bodies, new_colliders, new_joints);
        let Some(new_read_size) = new_data_size.checked_add(self.ring_size) else {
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

    pub(crate) fn size(&self) -> usize {
        self.read_size
    }

    pub(crate) fn write_size(&self) -> usize {
        self.write_size
    }

    pub(crate) fn write_out_address(&self) -> u64 {
        self.write_out as u64
    }

    pub(crate) fn data_size(&self) -> usize {
        self.data_size
    }

    pub(crate) fn ring_size(&self) -> usize {
        self.ring_size
    }

    pub(crate) fn body_capacity(&self) -> usize {
        self.body_capacity
    }

    pub(crate) fn collider_capacity(&self) -> usize {
        self.collider_capacity
    }

    pub(crate) fn joint_capacity(&self) -> usize {
        self.joint_capacity
    }

    pub(crate) fn body_hot_offset(&self) -> usize {
        0
    }

    pub(crate) fn collider_hot_offset(&self) -> usize {
        self.body_capacity * DOUBLE_BUFFER_BODY_HOT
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
        self.data_size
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
                db_finish_cold_stack(out, offset, &mut cold, body.cold_dirty);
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
                db_write_u64(
                    c,
                    8,
                    collider
                        .parent()
                        .map_or(0, |parent| pack_rigid_body_handle(parent)),
                );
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
                db_finish_cold_stack(out, offset, &mut cold, collider.cold_dirty);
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
                db_finish_cold_stack(out, offset, &mut cold, false);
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
        // SAFETY: both pointers came from `alloc_zeroed` with these layouts.
        unsafe {
            std::alloc::dealloc(self.read, read_layout);
            std::alloc::dealloc(self.write, write_layout);
            std::alloc::dealloc(self.write_out, write_out_layout);
        }
    }
}

pub struct PhysicsWorld {
    body_spatial_index: parking_lot::Mutex<Option<BodySpatialIndex>>,
    pub(crate) regions: Vec<WorldRegion>,
    pub(crate) region_tick: u64,
    pub(crate) region_version: u64,
    pub(crate) region_order_version: u64,
    pub(crate) region_order: Vec<usize>,
    pub(crate) runtime_settings: WorldRuntimeSettings,
    pub(crate) default_collision_mode: super::collision_mode::WorldCollisionMode,
    pub(crate) pipeline: PhysicsPipeline,
    pub(crate) gravity: Vector,
    pub(crate) integration_parameters: IntegrationParameters,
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
    /// All SPH fluid bodies (particle clouds). Stepped independently after the
    /// rigid-body pipeline, mirroring `soft_bodies`. See
    /// `.hermes/plans/2026-08-30_fluid-sph-roadmap.md`.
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
    /// Per-collider voxel source grid for in-place voxel edits. Keyed by the
    /// `ColliderHandleRaw` returned at insert time; populated only for
    /// colliders built from a voxel builder. Empty for non-voxel colliders.
    pub(crate) voxel_grids: std::collections::HashMap<
        crate::rapier::ffi::ColliderHandleRaw,
        crate::rapier::voxel::VoxelCache,
    >,
    /// Persistent per-frame work buffers — cleared and reused each `world_step`.
    pub(crate) buffers: FrameWorkBuffers,
    /// When true, `world_step` clears every dynamic body's accumulated user
    /// force (from `add_force` / `add_force_at_point`) **after** the step has
    /// integrated it, at the end of the same `world_step` call. Default `true`,
    /// which preserves the historical behaviour; set it to `false` to let
    /// one-shot forces persist across steps. See
    /// [`world_set_clear_user_force_after_step`].
    pub(crate) clear_user_force_after_step: bool,
    /// Like [`Self::clear_user_force_after_step`] but for `user_torque`.
    /// Default `false` (historical: torques are only cleared by the explicit
    /// `rigid_body_reset_torque`-style entry points).
    pub(crate) clear_user_torque_after_step: bool,
    /// Optional two-region bridge: native data is written into `read`;
    /// `write` is reserved for the Java command queue.
    pub(crate) double_buffer: Option<WorldDoubleBuffer>,
    /// Relative force feature: per-body enabled state and local attachment point.
    #[cfg(feature = "relative-force")]
    pub(crate) relative_force: DashMap<RigidBodyHandleRaw, (bool, Vec3)>,
}

impl PhysicsWorld {
    fn region_handles(&self, center: Vector, radius: f64, dt: f64) -> Vec<RigidBodyHandle> {
        let mut cache = self.body_spatial_index.lock();
        let index =
            cache.get_or_insert_with(|| BodySpatialIndex::new(&self.bodies, &self.colliders));
        index.sync(&self.bodies, dt);
        index.query(center, radius, dt)
    }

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
        self.bodies.clear_all_cold_dirty();
        self.colliders.clear_all_cold_dirty();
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
            region_tick: 0,
            region_version: 0,
            region_order_version: u64::MAX,
            region_order: Vec::new(),
            runtime_settings: WorldRuntimeSettings::default(),
            default_collision_mode: super::collision_mode::WorldCollisionMode::Simple,
            pipeline: PhysicsPipeline::new(),
            gravity: vec3_to_rapier(gravity),
            integration_parameters,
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
            fluids: Vec::new(),
            granular_bodies: Vec::new(),
            granular_proxies: std::collections::HashMap::new(),
            articulations: IdRegistry::new(),
            granular_dig_spawn: None,
            debug_recording: None,
            fluid_proxies: std::collections::HashMap::new(),
            skin_bindings: std::collections::HashMap::new(),
            character_bodies: IdRegistry::new(),
            sensor_zones: IdRegistry::new(),
            vehicle_controllers: IdRegistry::new(),
            tire_models: IdRegistry::new(),
            hair_systems: IdRegistry::new(),
            rope_knots: IdRegistry::new(),
            servo_bodies: IdRegistry::new(),
            fracture_mesh_bodies: IdRegistry::new(),
            voxel_soft_meta: std::collections::HashMap::new(),
            soft_body_proxies: std::collections::HashMap::new(),
            hooks: crate::rapier::events::CallbackPhysicsHooks::new(events.clone()),
            events,
            force_registry: ForceRegistry::new(),
            terrain_gravity_source: None,
            disasters: IdRegistry::new(),
            volcanoes: IdRegistry::new(),
            volcano_bodies: std::collections::HashMap::new(),
            voxel_grids: std::collections::HashMap::new(),
            buffers: FrameWorkBuffers::default(),
            clear_user_force_after_step: true,
            clear_user_torque_after_step: false,
            double_buffer: None,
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

/// Create a new physics world.  Non-finite gravity components fall back to zero.
///
/// The returned pointer is owned by Rust; release it with `world_destroy`.
///
/// # Safety
/// No pointer arguments are dereferenced.  The returned pointer is owned by
/// Rust and must be released exactly once with `world_destroy`.
#[unsafe(no_mangle)]
pub extern "C" fn world_create(gravity: Vec3) -> *mut WorldHandle {
    ffi_guard(std::ptr::null_mut(), || {
        let gravity = if vec3_finite(gravity) {
            gravity
        } else {
            Vec3::default()
        };

        Box::into_raw(Box::new(WorldHandle {
            magic: crate::rapier::ffi::types::WORLD_HANDLE_MAGIC,
            inner: PhysicsWorld::new(gravity),
        }))
    })
}

/// Destroy a physics world created by `world_create`.  Null is a no-op.
///
/// # Safety
/// `world` must be a pointer returned by `world_create` (or null) and must not
/// be used again after this call.
#[unsafe(no_mangle)]
pub extern "C" fn world_destroy(world: *mut WorldHandle) {
    ffi_guard((), || {
        if world.is_null() {
            return;
        }

        unsafe {
            // Zero the magic first so any stale handle is detectable afterwards.
            (*world).magic = 0;
            drop(Box::from_raw(world));
        }
    })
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
        #[cfg(feature = "profiler")]
        let profile = std::env::var_os("MPS_STEP_PROFILE").is_some();
        #[cfg(feature = "profiler")]
        let profile_start = std::time::Instant::now();
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return;
        };
        // Acquire the world write lock through a raw pointer so the guard does
        // not hold a borrow of `world.inner`; the step mutates every subsystem.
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

        world.inner.integration_parameters.dt = delta_seconds;
        world.inner.region_tick = world.inner.region_tick.wrapping_add(1);
        let tick = world.inner.region_tick;
        if world.inner.region_order_version != world.inner.region_version {
            world.inner.region_order = (0..world.inner.regions.len()).collect();
            world
                .inner
                .region_order
                .sort_by_key(|&i| world.inner.regions[i].priority);
            world.inner.region_order_version = world.inner.region_version;
        }
        let due: Vec<_> = world
            .inner
            .region_order
            .iter()
            .filter_map(|&i| world.inner.regions.get(i).copied())
            .filter(|r| tick % r.step_interval as u64 == 0)
            .collect();
        apply_region_states(&mut world.inner, &due, delta_seconds);

        // --- Coulomb hook setup (P1.8: dirty flag + collider count guard) ---
        // 稳态下整段退化为 O(1)（`coulomb_hook_dirty=false` 且 collider 数量不变
        // 时跳过遍历），只在以下触发重扫：首帧 / Coulomb law 切换（setter 把
        // dirty 标 true）/ collider 数量变化（新增/移除）。rebuild 完毕后清零
        // dirty、记下当次 collider 数量，下次只在结构变化时再扫。
        let custom = world.inner.events.custom_physics();
        let coulomb_active = custom
            .coulomb_friction
            .is_some_and(|law| law.enabled.0 != 0);

        if !coulomb_active {
            // Coulomb 没启用：下次启用时强制扫一次（dirty 已是此处不再设回
            // false）。last_collider_count 同步清 0，保证重启用时即便 collider
            // 数量恰好与上次记下的相等，dirty 也会驱动扫描。
            world.inner.buffers.coulomb_hook_dirty = true;
            world.inner.buffers.coulomb_hook_last_collider_count = 0;
        } else if world.inner.buffers.coulomb_hook_dirty
            || world.inner.colliders.len() != world.inner.buffers.coulomb_hook_last_collider_count
        {
            let hook_bit = ActiveHooks::MODIFY_SOLVER_CONTACTS;
            for (_, collider) in world.inner.colliders.iter_mut() {
                let current = collider.active_hooks();
                if !current.contains(hook_bit) {
                    collider.set_active_hooks(current | hook_bit);
                }
            }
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
        // P1+P5 fix: put drained buffers back for next frame reuse
        let empty_log = std::mem::take(facade.body_log);
        world.inner.buffers.body_log = empty_log;
        world.inner.buffers.pending_forces = std::mem::take(facade.pending_forces);
        world.inner.buffers.friction_work = std::mem::take(facade.friction_work);
        world.inner.buffers.scratch_force_pairs = std::mem::take(facade.scratch_force_pairs);
        world.inner.buffers.scratch_force_pairs_alt =
            std::mem::take(facade.scratch_force_pairs_alt);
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

        // 官方后端：把授权数据镜像成 rapier `SoftBody`，位姿/外力推进官方体；
        // 真正的求解在下面的 `pipeline.step` 里完成，步进后 `collect` 写回。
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

        // 官方软体后端：求解在 `pipeline.step` 内完成，这里把解写回授权数据，
        // 让 `soft_body_*` 的读接口（粒子/能量/体积）拿到本步结果。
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

        // 绑定粒子的“跟随刚体”由官方软体自己的 attachment 机制完成：`collect` 已把
        // 官方解写回授权数据，这里不再需要 fork 的手动跟随。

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

        // 4b. Optional post-step cleanup of user force/torque.
        // Rapier's `add_force` is a *persistent* force that the step does NOT
        // clear, so a law's force (or a one-shot FFI force) would keep acting on
        // every subsequent frame until explicitly reset. With the flag enabled
        // (force default: true) we clear it after the step, once it has already
        // been integrated into velocity — harmless for the frame just simulated,
        // but stops an unregistered law (or a spent one-shot force) from acting
        // forever. Registered laws re-apply their force each frame inside
        // `apply_all` above, so they stay correct.
        let clear_force_after_step = world.inner.clear_user_force_after_step;
        let clear_torque_after_step = world.inner.clear_user_torque_after_step;
        let spatial = world.inner.body_spatial_index.get_mut();
        if let Some(index) = spatial {
            index.sync(&world.inner.bodies, world.inner.integration_parameters.dt);
        }
        for (handle, body) in world.inner.bodies.iter_mut() {
            if body.is_dynamic() {
                if clear_force_after_step {
                    body.reset_forces(false);
                }
                if clear_torque_after_step {
                    body.reset_torques(false);
                }
            }
            if let Some(index) = spatial {
                index.update(handle, body, world.inner.integration_parameters.dt);
            }
        }
        world.inner.bodies.clear_spatial_changes();
        if let Some(index) = spatial {
            index.journal_cleared();
        }
    })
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
        let Some(world) = (unsafe { world.as_ref() }) else {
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
        let Some(world) = (unsafe { world.as_mut() }) else {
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
    if let Some(index) = cache.as_mut() {
        index.update_snapshot(
            parent,
            body,
            &world.colliders,
            world.integration_parameters.dt,
        );
    }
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
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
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
        let Some(world) = (unsafe { world.as_mut() }) else {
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
        let Some(world) = (unsafe { world.as_mut() }) else {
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
        let Some(world) = (unsafe { world.as_ref() }) else {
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
        let Some(world) = (unsafe { world.as_mut() }) else {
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
        let Some(world) = (unsafe { world.as_ref() }) else {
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

/// Set the world gravity vector.  Non-finite input is ignored.
///
/// # Safety
/// `world` must be a valid pointer returned by `world_create` and not yet destroyed.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_gravity(world: *mut WorldHandle, gravity: Vec3) {
    ffi_guard((), || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            return;
        };
        if !vec3_finite(gravity) {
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
        let Some(world) = (unsafe { world.as_ref() }) else {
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
        let Some(world) = (unsafe { world.as_ref() }) else {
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
        let Some(world) = (unsafe { world.as_ref() }) else {
            return -1;
        };

        world.inner.colliders.len() as i32
    })
}

/// Set contact solver parameters used by Rapier's contact pipeline.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_contact_parameters(world: *mut WorldHandle, internal_pgs: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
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
        let Some(world) = (unsafe { world.as_mut() }) else {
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
        let Some(world) = (unsafe { world.as_mut() }) else {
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

/// Parallel, non-locking variant of [`world_update_body_poses`].
///
/// Same 7-f64-per-body input (`pos3 + quat4`), same validation/skip rules and the
/// same return value: the number of entries whose handle exists and whose pose
/// is finite (duplicate handles are counted per entry, last valid entry wins).
///
/// Unlike [`world_update_body_poses`] this takes no lock and fans the
/// `set_position` calls out across the rayon pool once the input reaches
/// `PAR_MIN_ITEMS` entries. The caller must therefore be the thread that owns the
/// world and must call this behind `world_step` (no concurrent step/mutation);
/// use it for host-side pose streaming of many bodies.
///
/// # Safety
///
/// `world` must be a valid pointer returned by `world_create`; `handles` and
/// `values` must point to readable arrays of `count` handles and `count * 7`
/// f64 values respectively. No concurrent `world_step`/mutation is allowed for
/// the duration of this call.
#[unsafe(no_mangle)]
pub extern "C" fn world_update_body_poses_behind(
    world: *mut WorldHandle,
    handles: *const RigidBodyHandleRaw,
    values: *const f64,
    count: u32,
    wake_up: crate::rapier::ffi::Bool,
) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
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
        let Some(world) = (unsafe { world.as_mut() }) else {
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
        let Some(world) = (unsafe { world.as_ref() }) else {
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
        let Some(world) = (unsafe { world.as_ref() }) else {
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
        let Some(world) = (unsafe { world.as_mut() }) else {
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
        let Some(world) = (unsafe { world.as_ref() }) else {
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
        let Some(world) = (unsafe { world.as_ref() }) else {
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
        let Some(world) = (unsafe { world.as_mut() }) else {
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
        let Some(world) = (unsafe { world.as_mut() }) else {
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
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return;
        };
        let c1 = unpack_collider_handle(collider1);
        let c2 = unpack_collider_handle(collider2);
        world.inner.set_collision_enabled(c1, c2, enabled.0 != 0);
    })
}

/// One entry of [`world_batch_add_forces_at_points`]: the target body, the
/// world-space point the force acts at, and the force vector itself.
///
/// The torque contribution is `(point - body.world_com) × force`, exactly like
/// the single-body `rigid_body_add_force_at_point`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ForceAtPointRequest {
    pub handle: RigidBodyHandleRaw,
    pub point: Vec3,
    pub force: Vec3,
}

/// Batch version of `rigid_body_add_force_at_point`: one call for many
/// `(handle, point, force)` tuples.
///
/// Entries with a missing/stale handle or non-finite point/force are skipped;
/// the return value is the number of entries that reached an existing body
/// (fixed/kinematic bodies are counted but `add_force_at_point` is a no-op for
/// them, mirroring the single-body FFI). Returns 0 with `ERR_NOT_FOUND` when no
/// entry was applicable.
///
/// This takes no lock; like the other `rigid_body_add_*` entries it
/// must be called from the thread owning the world, outside `world_step`.
///
/// # Safety
///
/// `world` must be a valid pointer returned by `world_create`; `requests` must
/// point to at least `count` readable [`ForceAtPointRequest`] values.
#[unsafe(no_mangle)]
pub extern "C" fn world_batch_add_forces_at_points(
    world: *mut WorldHandle,
    requests: *const ForceAtPointRequest,
    count: u32,
    wake_up: Bool,
) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if requests.is_null()
            || count == 0
            || count as usize > crate::rapier::batch::MAX_BATCH_REQUESTS
        {
            set_error(ERR_CAPACITY, "invalid batch force input");
            return 0;
        }

        let requests = unsafe { std::slice::from_raw_parts(requests, count as usize) };
        let wake = wake_up.0 != 0;
        let mut updated = 0u32;
        for request in requests {
            if !vec3_finite(request.point) || !vec3_finite(request.force) {
                continue;
            }
            let Some(body) = world
                .inner
                .bodies
                .get_mut(unpack_rigid_body_handle(request.handle))
            else {
                continue;
            };
            body.add_force_at_point(
                vec3_to_rapier(request.force),
                vec3_to_rapier(request.point),
                wake,
            );
            updated += 1;
        }

        if updated == 0 {
            set_error(ERR_NOT_FOUND, "no batch forces were applied");
        } else {
            clear_error();
        }
        updated
    })
}

/// Enable/disable clearing every dynamic body's accumulated user force
/// (`add_force` / `add_force_at_point`) at the **end** of each `world_step`,
/// after the step has integrated it into velocity.
///
/// Default is `true`, which preserves the historical one-shot force behaviour:
/// a force applied between two steps acts for exactly one step and is cleared
/// on that step's way out. Set it to `false` to keep user forces across steps
/// (they then behave like persistent forces until explicitly reset).
///
/// # Safety
///
/// `world` must be a valid pointer returned by `world_create` (or null).
#[unsafe(no_mangle)]
pub extern "C" fn world_set_clear_user_force_after_step(
    world: *mut WorldHandle,
    enabled: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        world.inner.clear_user_force_after_step = enabled.0 != 0;
        clear_error();
        Bool::TRUE
    })
}

/// Whether `world_step` clears user forces after stepping. See
/// [`world_set_clear_user_force_after_step`].
///
/// # Safety
///
/// `world` must be a valid pointer returned by `world_create` (or null).
#[unsafe(no_mangle)]
pub extern "C" fn world_get_clear_user_force_after_step(world: *const WorldHandle) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some(world) = (unsafe { world.as_ref() }) else {
            return Bool::FALSE;
        };
        Bool::from(world.inner.clear_user_force_after_step)
    })
}

/// Enable/disable clearing every dynamic body's accumulated user torque at the
/// **end** of each `world_step`. Default is `false` (historical: user torques
/// are only cleared by the explicit `rigid_body_reset_torque` entry points).
///
/// # Safety
///
/// `world` must be a valid pointer returned by `world_create` (or null).
#[unsafe(no_mangle)]
pub extern "C" fn world_set_clear_user_torque_after_step(
    world: *mut WorldHandle,
    enabled: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        world.inner.clear_user_torque_after_step = enabled.0 != 0;
        clear_error();
        Bool::TRUE
    })
}

/// Whether `world_step` clears user torques after stepping. See
/// [`world_set_clear_user_torque_after_step`].
///
/// # Safety
///
/// `world` must be a valid pointer returned by `world_create` (or null).
#[unsafe(no_mangle)]
pub extern "C" fn world_get_clear_user_torque_after_step(world: *const WorldHandle) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some(world) = (unsafe { world.as_ref() }) else {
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
        let Some(world) = (unsafe { world.as_mut() }) else {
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

/// Size in bytes of each bridge region, or 0 when none was created.
///
/// # Safety
///
/// `world` must be a valid pointer returned by `world_create` (or null).
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_size(world: *const WorldHandle) -> u64 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_ref() }) else {
            return 0;
        };
        world
            .inner
            .double_buffer
            .as_ref()
            .map_or(0, |buffer| buffer.size() as u64)
    })
}

/// Address of the current reader region, or 0 when none was created.
///
/// # Safety
///
/// `world` must be a valid pointer returned by `world_create` (or null).
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_read_address(world: *const WorldHandle) -> u64 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_ref() }) else {
            return 0;
        };
        world
            .inner
            .double_buffer
            .as_ref()
            .map_or(0, WorldDoubleBuffer::read_address)
    })
}

/// Record-data size of each bridge region, excluding the trailing ring buffer.
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_data_size(world: *const WorldHandle) -> u64 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_ref() }) else {
            return 0;
        };
        world
            .inner
            .double_buffer
            .as_ref()
            .map_or(0, |buffer| buffer.data_size() as u64)
    })
}

/// Ring-buffer size appended to each bridge region.
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_ring_size(world: *const WorldHandle) -> u64 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_ref() }) else {
            return 0;
        };
        world
            .inner
            .double_buffer
            .as_ref()
            .map_or(0, |buffer| buffer.ring_size() as u64)
    })
}

/// Body record capacity of each bridge region.
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_body_capacity(world: *const WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_ref() }) else {
            return 0;
        };
        world.inner.double_buffer.as_ref().map_or(0, |buffer| {
            buffer.body_capacity().min(u32::MAX as usize) as u32
        })
    })
}

/// Collider record capacity of each bridge region.
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_collider_capacity(world: *const WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_ref() }) else {
            return 0;
        };
        world.inner.double_buffer.as_ref().map_or(0, |buffer| {
            buffer.collider_capacity().min(u32::MAX as usize) as u32
        })
    })
}

/// Joint record capacity of each bridge region.
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_joint_capacity(world: *const WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_ref() }) else {
            return 0;
        };
        world.inner.double_buffer.as_ref().map_or(0, |buffer| {
            buffer.joint_capacity().min(u32::MAX as usize) as u32
        })
    })
}

/// Byte offset of the collider records inside each region.
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_collider_offset(world: *const WorldHandle) -> u64 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_ref() }) else {
            return 0;
        };
        world
            .inner
            .double_buffer
            .as_ref()
            .map_or(0, |buffer| buffer.collider_hot_offset() as u64)
    })
}

/// Byte offset of the joint records inside each region.
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_joint_offset(world: *const WorldHandle) -> u64 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_ref() }) else {
            return 0;
        };
        world
            .inner
            .double_buffer
            .as_ref()
            .map_or(0, |buffer| buffer.joint_cold_offset() as u64)
    })
}

/// Byte offset of the trailing ring buffer inside each region.
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_ring_offset(world: *const WorldHandle) -> u64 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_ref() }) else {
            return 0;
        };
        world
            .inner
            .double_buffer
            .as_ref()
            .map_or(0, |buffer| buffer.ring_offset() as u64)
    })
}

/// Byte offset of the body cold records inside each region.
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_body_cold_offset(world: *const WorldHandle) -> u64 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_ref() }) else {
            return 0;
        };
        world
            .inner
            .double_buffer
            .as_ref()
            .map_or(0, |buffer| buffer.body_cold_offset() as u64)
    })
}

/// Byte offset of the collider cold records inside each region.
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_collider_cold_offset(world: *const WorldHandle) -> u64 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_ref() }) else {
            return 0;
        };
        world
            .inner
            .double_buffer
            .as_ref()
            .map_or(0, |buffer| buffer.collider_cold_offset() as u64)
    })
}

/// Refresh the read region with one frame of world data.
///
/// Call explicitly from the thread that owns the world, after `world_step`.
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_refresh_read(world: *mut WorldHandle) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if world.inner.double_buffer.is_none() {
            set_error(ERR_INVALID_ARGUMENT, "double buffer was not created");
            return Bool::FALSE;
        }
        world.inner.refresh_double_buffer_read();
        clear_error();
        Bool::TRUE
    })
}

/// Address of the writable command region.
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_write_address(world: *const WorldHandle) -> u64 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_ref() }) else {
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
#[unsafe(no_mangle)]
pub extern "C" fn world_double_buffer_write_out_address(world: *const WorldHandle) -> u64 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_ref() }) else {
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

/// Resolve a wait-out slot reference written by Java for a same-batch add.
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
        CMD_BODY_SET_POSE => ((unsafe { cmd_u32(payload, 56) }) & 1 != 0),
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
            if (unsafe { cmd_u32(payload, 56) } & 2) != 0 {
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
        CMD_BODY_RESET_FORCE => unsafe {
            crate::rapier::rigid_body::rigid_body_reset_force(world, handle, wake).0 != 0
        },
        CMD_BODY_ADD_TORQUE => unsafe {
            crate::rapier::rigid_body::rigid_body_add_torque(
                world,
                handle,
                cmd_vec3(payload, 8),
                wake,
            )
            .0 != 0
        },
        CMD_BODY_RESET_TORQUE => unsafe {
            crate::rapier::rigid_body::rigid_body_reset_torque(world, handle, wake).0 != 0
        },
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
        CMD_BODY_SET_SLEEP => unsafe {
            crate::rapier::rigid_body::rigid_body_sleep(world, handle).0 != 0
        },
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
            if (unsafe { cmd_u32(payload, 56) } & 2) != 0 {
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
#[unsafe(no_mangle)]
pub extern "C" fn world_read_commands(world: *mut WorldHandle, head: u64, tail: u64) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        let Some(buffer) = world.inner.double_buffer.as_ref() else {
            set_error(ERR_INVALID_ARGUMENT, "double buffer was not created");
            return 0;
        };
        if buffer.write_size() < COMMAND_RING_BYTES {
            set_error(
                ERR_CAPACITY,
                "write region is too small for the command ring",
            );
            return 0;
        }
        if head < tail || head - tail > COMMAND_CAPACITY as u64 {
            set_error(ERR_INVALID_ARGUMENT, "invalid command head/tail");
            return 0;
        }
        let count = (head - tail) as usize;
        let base = buffer.write_address() as *const u8;
        let write_out = buffer.write_out_address() as *mut u8;
        let world_ptr = world as *mut WorldHandle;
        let mut applied = 0u32;
        for i in 0..count {
            let index = (tail as usize + i) % COMMAND_CAPACITY;
            unsafe {
                write_out
                    .add(index * COMMAND_WRITE_OUT_SLOT_BYTES)
                    .cast::<u64>()
                    .write_unaligned(u64::MAX);
            }
            unsafe {
                write_out
                    .add(index * COMMAND_WRITE_OUT_SLOT_BYTES)
                    .cast::<u64>()
                    .write_unaligned(u64::MAX);
            }
            let slot = index * COMMAND_SLOT_BYTES;
            let kind = unsafe { base.add(slot).cast::<u32>().read_unaligned() };
            let result = unsafe { apply_command(world_ptr, kind, base.add(slot + 4), write_out) };
            unsafe {
                write_out
                    .add(index * COMMAND_WRITE_OUT_SLOT_BYTES)
                    .cast::<u64>()
                    .write_unaligned(result);
            }
            if result != 0 {
                applied += 1;
            } else {
                return applied;
            }
        }
        clear_error();
        applied
    })
}
