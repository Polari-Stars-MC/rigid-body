//! Soft-body pipeline FFI boundary.
//!
//! Every soft body of this project is solved by the vendored fork's `SoftBodySet`, and
//! the fork's `dynamics::soft_pipeline` runs on top of it at the top and the bottom of
//! every `world_step`: it gathers the particles into a structure-of-arrays view (with a
//! one-dimensional record stream), evaluates the edge stream 4/8-wide, distributes the
//! passes through the rigid pipeline's push/pop engine, keeps a per-body registry of
//! persistent forces with a force-cancellation policy, and optionally projects edges
//! stretched past a strain limit — on the CPU, or on a device when the build and the
//! machine have one. [`soft_body`] keeps the entries that existed before that pipeline
//! (create, edit, read, tear, save/restore) and keeps them unchanged; this module is the
//! surface of the pipeline itself.
//!
//! Three contracts hold for every entry here:
//!
//! * additive only: no published name or parameter of [`soft_body`] changes;
//! * the configuration lives in `PhysicsWorld::soft_pipeline_config` and is pushed into
//!   `PhysicsPipeline::soft_pipeline` when it changes, so a switch applies from the next
//!   `world_step` and never touches the particle data;
//! * every entry reports through the thread-local error slot (`ERR_NOT_FOUND` for an
//!   unknown soft-body id, `ERR_NULL_POINTER` for a required null output,
//!   `ERR_INVALID_ARGUMENT` for an out-of-range enumerator or a non-finite scalar,
//!   `ERR_UNSUPPORTED` for a state the ABI cannot satisfy, e.g. re-enabling a GPU path
//!   that a latch already closed, or a mirror that cannot be built).
//!
//! # What is controllable
//!
//! | entry | effect | default |
//! | --- | --- | --- |
//! | `soft_pipeline_set_push_pop` | distribute the passes through the push/pop engine | off |
//! | `soft_pipeline_set_strain_limit` | Jacobi strain limiter (limit / omega / iterations) | off |
//! | `soft_pipeline_set_cancel` | force cancellation against the material's elastic load | off |
//! | `soft_pipeline_set_gpu_mode` | run the limiter on a device when one is usable | off |
//! | `soft_pipeline_set_gpu_threshold` | edge count below which the device is not used | 8192 |
//! | `soft_pipeline_set_gpu_adapter_policy` | which adapters the probe may select | software off, virtual rejected, `f32` refused on an `f64` build |
//! | `soft_pipeline_set_budget` | particle/edge cap; a bigger step runs with the passes off | no cap |
//!
//! Every switch is observable: [`soft_pipeline_get_stats`] reports what the last step
//! gathered, evaluated, projected and absorbed, [`soft_pipeline_get_config`] reads the
//! switches back, [`soft_pipeline_get_budget`] reports the cap and how often it fired, and
//! [`soft_pipeline_get_backend`] names why the limiter stayed on the CPU.
//!
//! # The GPU switch
//!
//! The policy is one reversible level plus two one-way latches:
//!
//! | entry | scope | reversible |
//! | --- | --- | --- |
//! | `soft_pipeline_set_gpu_mode` | one world, this run | yes |
//! | `soft_pipeline_disable_gpu` | one world, rest of its life | no |
//! | `soft_pipeline_disable_gpu_globally` | the whole process | no |
//!
//! `RAPIER_SOFT_GPU` and `RAPIER_GPU` do the same from the environment (see
//! [`soft_pipeline_apply_env`]). A build without the `gpu` cargo feature still answers
//! every entry: the backend report then names
//! `MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED` and the limiter runs on the
//! CPU reference.
//!
//! # Persistent forces
//!
//! The registry is per soft body and addresses particles by index, so a host can push a
//! thruster on a range of particles and keep it across steps. The pipeline adds those
//! forces for the step and takes them back out afterwards, so a force the host wrote
//! itself (`SoftParticle::force`) is never double-applied. Cancellation fades what the
//! material demonstrably holds off (the elastic load, or the body's contact load).
//!
//! [`soft_body`]: crate::rapier::soft_body

use std::os::raw::c_char;

use crate::rapier::error::{
    ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_UNSUPPORTED, clear_error, ffi_guard,
    set_error,
};
use crate::rapier::ffi::types::{world_mut, world_ref};
use crate::rapier::ffi::{Bool, Vec3, WorldHandle, vec3_finite, vec3_from_rapier, vec3_to_rapier};
use crate::rapier::soft_data::{SoftBodyId, SoftBodySet};
use rapier3d::prelude::force_containers::{ForceKind, Persistence};
use rapier3d::prelude::particle_pipeline::{
    DeviceClass, GPU_DISABLE_ENV, GpuBackend, GpuInfo, GpuMode, GpuPrecision, GpuUnavailable,
    disable_gpu_globally, gpu_globally_disabled, parse_gpu_disable_env,
};
use rapier3d::prelude::rigid_pipeline::{CancelKinds, ForceCancelConfig, ForceCancelMode};
use rapier3d::prelude::soft_pipeline::{
    ParticleForceEntry, SOFT_GPU_ENV, SoftPipelineConfig, SoftPipelineStats as ForkStats, SoftSoa,
};
use rapier3d::prelude::{SoftBodyHandle, Vector};

// ── Enumerators of the ABI ──────────────────────────────────────────────

/// GPU policy: run the limiter on a device when the build and the machine have one.
pub const MPS_SOFT_PIPELINE_GPU_MODE_AUTO: u32 = 0;
/// GPU policy: never load a driver, never probe, never fall back to the GPU.
pub const MPS_SOFT_PIPELINE_GPU_MODE_OFF: u32 = 1;

/// The last step projected on a device, so the `MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_*`
/// codes do not apply.
pub const MPS_SOFT_PIPELINE_GPU_OK: u32 = 0;
/// GPU compute is disabled by the switch or by one of the latches.
pub const MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_DISABLED: u32 = 1;
/// This library was built without the `gpu` cargo feature.
pub const MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED: u32 = 2;
/// No adapter matched the configured policy.
pub const MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_NO_ADAPTER: u32 = 3;
/// The platform cannot host a compute device.
pub const MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_UNSUPPORTED_PLATFORM: u32 = 4;
/// The `f64` build refused an `f32`-only device.
pub const MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_PRECISION_MISMATCH: u32 = 5;
/// Adapter or device initialisation failed.
pub const MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_INIT_FAILED: u32 = 6;
/// The device was lost, or a submission failed, after initialisation.
pub const MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_DEVICE_LOST: u32 = 7;
/// The edge stream is below the configured `min_edges` threshold.
pub const MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_TOO_FEW_EDGES: u32 = 8;
/// A dispatch or submission ran out of the working memory the policy allows.
pub const MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_BUDGET_EXCEEDED: u32 = 9;
/// No GPU library is loaded: absent, unloadable, or rejected by the loader.
pub const MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_LIBRARY_MISSING: u32 = 10;
/// A GPU library is loaded but this backend cannot run here.
pub const MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE: u32 = 11;

/// Force cancellation is off: the registries are applied as stored.
pub const MPS_SOFT_PIPELINE_CANCEL_MODE_OFF: u32 = 0;
/// Cancellation fades what the material holds off at `rate_per_s` per second.
pub const MPS_SOFT_PIPELINE_CANCEL_MODE_GRADUAL: u32 = 1;
/// Cancellation removes the opposed part in one step (servo-like forces).
pub const MPS_SOFT_PIPELINE_CANCEL_MODE_INSTANT: u32 = 2;

/// Cancellable kind bit: steady thrust.
pub const MPS_SOFT_PIPELINE_CANCEL_THRUST: u32 = 1 << 0;
/// Cancellable kind bit: aerodynamic wind.
pub const MPS_SOFT_PIPELINE_CANCEL_WIND: u32 = 1 << 1;
/// Cancellable kind bit: magnetic field.
pub const MPS_SOFT_PIPELINE_CANCEL_MAGNETIC: u32 = 1 << 2;
/// Cancellable kind bit: legacy user forces.
pub const MPS_SOFT_PIPELINE_CANCEL_USER: u32 = 1 << 3;
/// Cancellable kind bit: user-defined custom kinds.
pub const MPS_SOFT_PIPELINE_CANCEL_CUSTOM: u32 = 1 << 4;
/// Every kind a contact is allowed to absorb (the default).
pub const MPS_SOFT_PIPELINE_CANCEL_ALL_APPLIED: u32 = 0b1_1111;

/// Registry force kind: world gravity.
pub const MPS_SOFT_PIPELINE_FORCE_GRAVITY: u32 = 0;
/// Registry force kind: steady / pulsed thrust.
pub const MPS_SOFT_PIPELINE_FORCE_THRUST: u32 = 1;
/// Registry force kind: magnetic / electromagnetic.
pub const MPS_SOFT_PIPELINE_FORCE_MAGNETIC: u32 = 2;
/// Registry force kind: aerodynamic / fluid wind.
pub const MPS_SOFT_PIPELINE_FORCE_WIND: u32 = 3;
/// Registry force kind: surface friction.
pub const MPS_SOFT_PIPELINE_FORCE_FRICTION: u32 = 4;
/// Registry force kind: contact normal reaction.
pub const MPS_SOFT_PIPELINE_FORCE_CONTACT_REACTION: u32 = 5;
/// Registry force kind: one-shot event force.
pub const MPS_SOFT_PIPELINE_FORCE_EVENT: u32 = 6;
/// Registry force kind: legacy user force.
pub const MPS_SOFT_PIPELINE_FORCE_USER: u32 = 7;
/// Registry force kind: user-defined kinds; kind value `8 + n` is `Custom(n)`.
pub const MPS_SOFT_PIPELINE_FORCE_CUSTOM_BASE: u32 = 8;

/// SoA attribute selector: the particles' positions.
pub const MPS_SOFT_PIPELINE_SOA_POSITION: u32 = 0;
/// SoA attribute selector: the particles' velocities.
pub const MPS_SOFT_PIPELINE_SOA_VELOCITY: u32 = 1;
/// SoA attribute selector: the particles' accumulated force.
pub const MPS_SOFT_PIPELINE_SOA_FORCE: u32 = 2;
/// SoA attribute selector: the rest pose the body was created in.
pub const MPS_SOFT_PIPELINE_SOA_REST: u32 = 3;

/// SoA scalar selector: particle masses.
pub const MPS_SOFT_PIPELINE_SOA_MASS: u32 = 0;
/// SoA scalar selector: particle inverse masses (`0` for a pinned particle).
pub const MPS_SOFT_PIPELINE_SOA_INV_MASS: u32 = 1;

// ── Report structures ───────────────────────────────────────────────────

/// What the last step's pipeline passes saw and did.
///
/// Every count is `u64` rather than `usize` so the layout is the same on a 32-bit and a
/// 64-bit host.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct SoftPipelineStats {
    /// Soft bodies gathered.
    pub bodies: u64,
    /// Particles gathered.
    pub particles: u64,
    /// Edges packed into the edge stream.
    pub edges: u64,
    /// Particles a registry entry applied a force to.
    pub forced_particles: u64,
    /// Sum of the registry forces applied for the step (summed over the particles each
    /// entry acts on).
    pub force_applied: Vec3,
    /// Edges with `stretch > 0`.
    pub strain_stretched: u64,
    /// Largest `|strain|` over the stream, after the projection when one ran.
    pub strain_max: f64,
    /// Mean `|strain|` over the stream.
    pub strain_mean: f64,
    /// `Bool::TRUE` when some edge could not be evaluated (non-finite position).
    pub strain_non_finite: Bool,
    /// Edges over the limit before the projection.
    pub limit_over: u64,
    /// Particles the projection moved.
    pub limit_moved: u64,
    /// Largest `|strain|` seen while projecting.
    pub limit_max_strain: f64,
    /// Bodies whose stored forces the cancellation pass examined.
    pub cancel_bodies: u64,
    /// Bodies that had something cancelled.
    pub cancel_cancelled_bodies: u64,
    /// Stored entries that lost magnitude.
    pub cancel_entries: u64,
    /// Sum of the resistance the material exerted on those bodies.
    pub cancel_resistance: Vec3,
    /// Sum of the force the resistance absorbed.
    pub cancel_cancelled: Vec3,
    /// `Bool::TRUE` when the passes were distributed by the push/pop engine.
    pub push_pop: Bool,
    /// `Bool::TRUE` when the projection ran on a device.
    pub limit_on_gpu: Bool,
}

/// Where the limiter ran in the last step, and why it was not a device.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct SoftPipelineBackendReport {
    /// `Bool::TRUE` when the projection ran on a device.
    pub on_gpu: Bool,
    /// [`MPS_SOFT_PIPELINE_GPU_OK`] when it did, otherwise one of the
    /// `MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_*` codes.
    pub cpu_reason: u32,
    /// `Bool::TRUE` when this pipeline holds a device, i.e. exactly when
    /// [`soft_pipeline_get_gpu_details`] and the two name copies can succeed. A device
    /// may be held while the projection is off, so this is not `on_gpu`.
    pub has_device: Bool,
}

/// Identity and precision of the device the limiter runs on.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct SoftPipelineGpuDetails {
    /// Graphics API, one of `MPS_SOFT_PIPELINE_GPU_API_*` (shared numbering with the
    /// particle pipeline: Vulkan `0`, D3D12 `1`, Metal `2`, OpenGL `3`).
    pub api: u32,
    /// Adapter class: discrete `0`, integrated `1`, virtual `2`, software `3`, unknown `4`.
    pub device_class: u32,
    /// PCI/USB vendor id (`0x10DE` = NVIDIA, `0x1002` = AMD, `0x8086` = Intel).
    pub vendor: u32,
    /// Kernel precision: `f32` `0`, `f64` `1`.
    pub precision: u32,
    /// Compute workgroup size the kernels were compiled with.
    pub workgroup_size: u32,
    /// Bytes [`soft_pipeline_copy_gpu_name`] needs, including the terminating NUL.
    pub name_bytes: u32,
    /// Bytes [`soft_pipeline_copy_gpu_driver`] needs, including the terminating NUL.
    pub driver_bytes: u32,
}

/// The switches the pipeline currently holds.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct SoftPipelineConfigReport {
    /// `Bool::TRUE` when the passes run through the push/pop engine.
    pub push_pop: Bool,
    /// `Bool::TRUE` when a strain limit is configured.
    pub has_strain_limit: Bool,
    /// The configured limit (a ratio: `0.05` = 5%).
    pub strain_limit: f64,
    /// Under-relaxation of the projection, in `[0, 1]`.
    pub strain_omega: f64,
    /// Projection passes per step.
    pub strain_iterations: u32,
    /// GPU policy, [`MPS_SOFT_PIPELINE_GPU_MODE_AUTO`] or
    /// [`MPS_SOFT_PIPELINE_GPU_MODE_OFF`].
    pub gpu_mode: u32,
    /// Edge count below which the device is not used.
    pub min_edges: u32,
    /// Cancellation mode, one of `MPS_SOFT_PIPELINE_CANCEL_MODE_*`.
    pub cancel_mode: u32,
    /// Gradual cancellation rate in `1/s` (`0` for the other modes).
    pub cancel_rate_per_s: f64,
    /// Cancellable kinds, a mask of `MPS_SOFT_PIPELINE_CANCEL_*`.
    pub cancel_kinds: u32,
    /// Resistances below this are ignored.
    pub cancel_min_resistance: f64,
    /// Speed along the force below which a body counts as blocked.
    pub cancel_blocked_speed: f64,
    /// Fraction of each entry that is never cancelled.
    pub cancel_residual: f64,
    /// Hard cap on the force one body may lose per step.
    pub cancel_max_per_step: f64,
    /// `Bool::TRUE` when at least one pass is enabled.
    pub enabled: Bool,
}

/// The per-step budget gate.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct SoftPipelineBudgetReport {
    /// Particle cap (`0` = no cap).
    pub max_particles: u64,
    /// Edge cap (`0` = no cap).
    pub max_edges: u64,
    /// Particles the authority data held when the cap was last measured.
    pub particles: u64,
    /// Edges the authority data held when the cap was last measured.
    pub edges: u64,
    /// `Bool::TRUE` when the current step is running with the passes off.
    pub gated: Bool,
    /// Steps the cap turned the passes off for.
    pub skipped_steps: u64,
}

/// One entry of a body's persistent force registry.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct SoftPipelineForceEntry {
    /// Id of the entry, for [`soft_pipeline_force_remove`].
    pub id: u64,
    /// First particle of the range.
    pub first: u32,
    /// Number of particles the force applies to.
    pub count: u32,
    /// The force applied to each of them, every step until removed.
    pub force: Vec3,
    /// `Bool::TRUE` when the entry survives [`soft_pipeline_drain_transient`].
    pub persistent: Bool,
}

// ── The budget gate ─────────────────────────────────────────────────────

/// Per-step budget of the soft-body pipeline: what the world runs with, and whether the
/// last measurement exceeded it.
///
/// The fork has no size cap of its own (only the device threshold and the iteration
/// count), so the bound on what one step costs is kept here, on the authority data: a
/// step whose soft bodies exceed `max_particles` or `max_edges` runs with the passes off
/// and counts the skip.
///
/// "Off" means the projection, the cancellation pass and the per-edge strain work: what the
/// switches configure. Persistent registry forces are *not* disabled by the gate — they are
/// forces the host asked for, not a performance feature — and the fork gathers a body that
/// still holds a registry, empty or not, because the gather is what applies those forces.
/// A gated world whose bodies have registries therefore still pays for the SoA view; a
/// world that never used the registries pays nothing.
#[derive(Clone, Copy, Debug, Default)]
pub struct SoftPipelineBudget {
    /// Particle cap (`0` = no cap).
    pub max_particles: usize,
    /// Edge cap (`0` = no cap).
    pub max_edges: usize,
    /// Particles counted by the last measurement.
    pub particles: usize,
    /// Edges counted by the last measurement.
    pub edges: usize,
    /// Whether the passes are off for the current step.
    pub gated: bool,
    /// Steps the cap turned the passes off for.
    pub skipped_steps: u64,
}

impl SoftPipelineBudget {
    /// Measures the authority data and returns whether the budget is exceeded.
    ///
    /// "Edge" is what the pipeline packs: every spring and every distance constraint, in
    /// the order the authority data holds them. The pass visits every live body and every
    /// particle once, so it costs one walk of the soft-body data.
    ///
    /// Callers skip the call entirely when no cap is set (see `world_step`), so an
    /// uncapped world never pays for the count and its `particles`/`edges` fields stay at
    /// the last measured value.
    pub fn measure(&mut self, set: &SoftBodySet) -> bool {
        let mut particles = 0usize;
        let mut edges = 0usize;
        for (_, body) in set.iter() {
            particles += body.particles.len();
            edges += body.springs.len() + body.distance_constraints.len();
        }
        self.particles = particles;
        self.edges = edges;
        (self.max_particles != 0 && particles > self.max_particles)
            || (self.max_edges != 0 && edges > self.max_edges)
    }

    /// `true` when a cap is configured, i.e. when [`Self::measure`] has to run.
    #[inline]
    pub fn is_capped(&self) -> bool {
        self.max_particles != 0 || self.max_edges != 0
    }
}

// ── Internal helpers ────────────────────────────────────────────────────

/// Push the world's configuration into the pipeline, unless the budget gate is holding
/// the passes off for the current step.
fn apply_config(world: &mut WorldHandle) {
    if world.inner.soft_pipeline_budget.gated {
        return;
    }
    let config = world.inner.soft_pipeline_config;
    world.inner.pipeline.soft_pipeline.set_config(config);
}

/// The configuration, updated in place and pushed to the pipeline.
fn with_config(world: &mut WorldHandle, edit: impl FnOnce(&mut SoftPipelineConfig)) {
    edit(&mut world.inner.soft_pipeline_config);
    apply_config(world);
}

/// `true` when a latch already closed the GPU path of this world.
///
/// The per-world latch, the process-wide switch and both environment variables count:
/// re-enabling the GPU is only possible when none of them is set, which is what makes
/// each of them one-way.
fn gpu_latched(world: &WorldHandle) -> bool {
    if world.inner.soft_gpu_world_disabled || gpu_globally_disabled() {
        return true;
    }
    parse_gpu_disable_env(std::env::var(GPU_DISABLE_ENV).ok().as_deref())
        || parse_gpu_disable_env(std::env::var(SOFT_GPU_ENV).ok().as_deref())
}

fn force_kind_from_u32(kind: u32) -> ForceKind {
    match kind {
        MPS_SOFT_PIPELINE_FORCE_GRAVITY => ForceKind::Gravity,
        MPS_SOFT_PIPELINE_FORCE_THRUST => ForceKind::Thrust,
        MPS_SOFT_PIPELINE_FORCE_MAGNETIC => ForceKind::Magnetic,
        MPS_SOFT_PIPELINE_FORCE_WIND => ForceKind::Wind,
        MPS_SOFT_PIPELINE_FORCE_FRICTION => ForceKind::Friction,
        MPS_SOFT_PIPELINE_FORCE_CONTACT_REACTION => ForceKind::ContactReaction,
        MPS_SOFT_PIPELINE_FORCE_EVENT => ForceKind::Event,
        MPS_SOFT_PIPELINE_FORCE_USER => ForceKind::User,
        custom => ForceKind::Custom(custom - MPS_SOFT_PIPELINE_FORCE_CUSTOM_BASE),
    }
}

fn persistence_from_bool(persistent: Bool) -> Persistence {
    if persistent == Bool::TRUE {
        Persistence::Persistent
    } else {
        Persistence::Transient
    }
}

fn cancel_kinds_from_mask(mask: u32) -> CancelKinds {
    let mut kinds = CancelKinds::NONE;
    if mask & MPS_SOFT_PIPELINE_CANCEL_THRUST != 0 {
        kinds = kinds.union(CancelKinds::THRUST);
    }
    if mask & MPS_SOFT_PIPELINE_CANCEL_WIND != 0 {
        kinds = kinds.union(CancelKinds::WIND);
    }
    if mask & MPS_SOFT_PIPELINE_CANCEL_MAGNETIC != 0 {
        kinds = kinds.union(CancelKinds::MAGNETIC);
    }
    if mask & MPS_SOFT_PIPELINE_CANCEL_USER != 0 {
        kinds = kinds.union(CancelKinds::USER);
    }
    if mask & MPS_SOFT_PIPELINE_CANCEL_CUSTOM != 0 {
        kinds = kinds.union(CancelKinds::CUSTOM);
    }
    kinds
}

fn cancel_kinds_to_mask(kinds: CancelKinds) -> u32 {
    let mut mask = 0u32;
    for (bit, kind) in [
        (MPS_SOFT_PIPELINE_CANCEL_THRUST, ForceKind::Thrust),
        (MPS_SOFT_PIPELINE_CANCEL_WIND, ForceKind::Wind),
        (MPS_SOFT_PIPELINE_CANCEL_MAGNETIC, ForceKind::Magnetic),
        (MPS_SOFT_PIPELINE_CANCEL_USER, ForceKind::User),
        (MPS_SOFT_PIPELINE_CANCEL_CUSTOM, ForceKind::Custom(0)),
    ] {
        if kinds.contains(kind) {
            mask |= bit;
        }
    }
    mask
}

fn gpu_unavailable_to_u32(reason: &GpuUnavailable) -> u32 {
    match reason {
        GpuUnavailable::Disabled => MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_DISABLED,
        GpuUnavailable::FeatureNotEnabled => MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED,
        GpuUnavailable::NoAdapter => MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_NO_ADAPTER,
        GpuUnavailable::LibraryMissing => MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_LIBRARY_MISSING,
        GpuUnavailable::BackendUnavailable => MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE,
        GpuUnavailable::PrecisionMismatch => MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_PRECISION_MISMATCH,
        GpuUnavailable::InitFailed(_) => MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_INIT_FAILED,
        GpuUnavailable::DeviceLost(_) => MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_DEVICE_LOST,
        // The device threshold of the soft pipeline is an edge count.
        GpuUnavailable::TooFewParticles => MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_TOO_FEW_EDGES,
        GpuUnavailable::BudgetExceeded(_) => MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_BUDGET_EXCEEDED,
    }
}

/// The device the limiter runs on, when this build has one and it is in use.
fn device_info(world: &WorldHandle) -> Option<GpuInfo> {
    device_info_inner(&world.inner.pipeline.soft_pipeline)
}

fn device_info_inner(pipeline: &rapier3d::prelude::soft_pipeline::SoftPipeline) -> Option<GpuInfo> {
    pipeline.gpu_info().cloned()
}

/// The upstream mirror handle of a soft body, building the mirror when it does not exist
/// yet.
///
/// The registries and the SoA view address bodies by their upstream handle, and a host
/// may register a persistent force long before the first `world_step`; the mirror is
/// therefore built on demand instead of refusing the call.
fn mirror_handle(world: &mut WorldHandle, id: u32) -> Option<SoftBodyHandle> {
    if world.inner.soft_bodies.get(SoftBodyId(id)).is_none() {
        set_error(ERR_NOT_FOUND, "unknown soft-body id");
        return None;
    }
    let handle = crate::rapier::soft_upstream::ensure_mirror(
        id,
        &world.inner.soft_bodies,
        &mut world.inner.upstream_soft_bodies,
        &mut world.inner.soft_upstream_slots,
        &mut world.inner.islands,
        &mut world.inner.bodies,
        &mut world.inner.colliders,
        &mut world.inner.impulse_joints,
        &mut world.inner.multibody_joints,
    );
    if handle.is_none() {
        set_error(
            ERR_UNSUPPORTED,
            "the soft body has no upstream mirror and none could be built",
        );
    }
    handle
}

/// Copy `value` as a NUL-terminated string into `buf`, returning the byte count the
/// caller needs including the terminating NUL.
fn copy_string(value: &str, buf: *mut c_char, capacity: u32) -> u32 {
    let bytes = value.as_bytes();
    let needed = bytes.len() as u32 + 1;
    if !buf.is_null() && capacity > 0 {
        let room = capacity as usize;
        let count = bytes.len().min(room - 1);
        // SAFETY: the caller contract of every entry using this helper is that `buf` is
        // writable for `capacity` bytes, and `count < room`.
        unsafe {
            std::ptr::copy_nonoverlapping(bytes.as_ptr() as *const c_char, buf, count);
            *buf.add(count) = 0;
        }
    }
    needed
}

fn stats_report(stats: &ForkStats) -> SoftPipelineStats {
    SoftPipelineStats {
        bodies: stats.bodies as u64,
        particles: stats.particles as u64,
        edges: stats.edges as u64,
        forced_particles: stats.forced_particles as u64,
        force_applied: vec3_from_rapier(stats.force_applied),
        strain_stretched: stats.strain.stretched as u64,
        strain_max: stats.strain.max_strain,
        strain_mean: stats.strain.mean_strain,
        strain_non_finite: bool_to_ffi(stats.strain.non_finite),
        limit_over: stats.limit.over_limit as u64,
        limit_moved: stats.limit.moved as u64,
        limit_max_strain: stats.limit.max_strain,
        cancel_bodies: stats.cancel.bodies as u64,
        cancel_cancelled_bodies: stats.cancel.cancelled_bodies as u64,
        cancel_entries: stats.cancel.entries as u64,
        cancel_resistance: vec3_from_rapier(stats.cancel.resistance),
        cancel_cancelled: vec3_from_rapier(stats.cancel.cancelled),
        push_pop: bool_to_ffi(stats.push_pop),
        limit_on_gpu: bool_to_ffi(stats.limit_on_gpu),
    }
}

fn bool_to_ffi(value: bool) -> Bool {
    if value { Bool::TRUE } else { Bool::FALSE }
}

fn gpu_api_to_u32(api: GpuBackend) -> u32 {
    match api {
        GpuBackend::Vulkan => 0,
        GpuBackend::Dx12 => 1,
        GpuBackend::Metal => 2,
        GpuBackend::Gl => 3,
        GpuBackend::Cuda => 4,
        GpuBackend::Cann => 5,
        GpuBackend::OpenCl => 6,
    }
}

fn device_class_to_u32(class: DeviceClass) -> u32 {
    match class {
        DeviceClass::Discrete => 0,
        DeviceClass::Integrated => 1,
        DeviceClass::Virtual => 2,
        DeviceClass::Software => 3,
        DeviceClass::Unknown => 4,
    }
}

fn precision_to_u32(precision: GpuPrecision) -> u32 {
    match precision {
        GpuPrecision::F32 => 0,
        GpuPrecision::F64 => 1,
    }
}

// ── Configuration: switches ─────────────────────────────────────────────

/// Distribute the pipeline passes through the push/pop engine.
///
/// The engine claims a batch, pushes its first index and pops it back, so the result
/// cannot depend on the worker count: the switch trades a little bookkeeping for
/// parallel throughput and never changes the numbers.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_set_push_pop(world: *mut WorldHandle, enabled: Bool) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_set_push_pop: world is null",
            );
            return Bool::FALSE;
        };
        with_config(world, |config| config.push_pop = enabled == Bool::TRUE);
        clear_error();
        Bool::TRUE
    })
}

/// Set the Jacobi strain limiter.
///
/// `limit` is a ratio (`0.05` folds edges stretched past 5% back), and it must be finite
/// and `>= 0`; a value of `0` limits every edge to its rest length. `omega` is the
/// under-relaxation in `[0, 1]` and `iterations` the number of projection passes per step
/// (at least `1`). The projection only ever pulls over-stretched ends *together*, so it
/// cannot inject stretch and cannot compress the material below what the solver decided.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_set_strain_limit(
    world: *mut WorldHandle,
    limit: f64,
    omega: f64,
    iterations: u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_set_strain_limit: world is null",
            );
            return Bool::FALSE;
        };
        if !limit.is_finite() || limit < 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_pipeline_set_strain_limit: limit must be finite and >= 0",
            );
            return Bool::FALSE;
        }
        if !omega.is_finite() || !(0.0..=1.0).contains(&omega) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_pipeline_set_strain_limit: omega must be in [0, 1]",
            );
            return Bool::FALSE;
        }
        if iterations == 0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_pipeline_set_strain_limit: iterations must be >= 1",
            );
            return Bool::FALSE;
        }
        with_config(world, |config| {
            config.strain_limit = Some(limit);
            config.strain_omega = omega;
            config.strain_iterations = iterations;
        });
        clear_error();
        Bool::TRUE
    })
}

/// Turn the strain limiter off, keeping the rest of the configuration.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_clear_strain_limit(world: *mut WorldHandle) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_clear_strain_limit: world is null",
            );
            return Bool::FALSE;
        };
        with_config(world, |config| config.strain_limit = None);
        clear_error();
        Bool::TRUE
    })
}

/// Set the force-cancellation policy.
///
/// * `mode` — [`MPS_SOFT_PIPELINE_CANCEL_MODE_OFF`],
///   [`MPS_SOFT_PIPELINE_CANCEL_MODE_GRADUAL`] or
///   [`MPS_SOFT_PIPELINE_CANCEL_MODE_INSTANT`];
/// * `rate_per_s` — fraction of the opposed force absorbed per second (gradual only,
///   `>= 0`; ignored by the other modes);
/// * `kinds` — mask of the cancellable kinds (`MPS_SOFT_PIPELINE_CANCEL_*`); gravity,
///   friction, contact reaction and event forces are never cancellable whatever the
///   mask says;
/// * `min_resistance` — resistances weaker than this are ignored (`>= 0`);
/// * `blocked_speed` — speed along the force below which a body counts as blocked
///   (`>= 0`);
/// * `residual` — fraction of each entry never cancelled, in `[0, 1)`;
/// * `max_cancel_per_step` — hard cap on the force one body may lose per step (`>= 0`).
///
/// The resistance is the material's elastic load over the body's edges (or the body's
/// contact load when it has contacts), the soft-body counterpart of the rigid pipeline's
/// contact resistance.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn soft_pipeline_set_cancel(
    world: *mut WorldHandle,
    mode: u32,
    rate_per_s: f64,
    kinds: u32,
    min_resistance: f64,
    blocked_speed: f64,
    residual: f64,
    max_cancel_per_step: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_pipeline_set_cancel: world is null");
            return Bool::FALSE;
        };
        let cancel_mode = match mode {
            MPS_SOFT_PIPELINE_CANCEL_MODE_OFF => None,
            MPS_SOFT_PIPELINE_CANCEL_MODE_GRADUAL => {
                if !rate_per_s.is_finite() || rate_per_s < 0.0 {
                    set_error(
                        ERR_INVALID_ARGUMENT,
                        "soft_pipeline_set_cancel: rate_per_s must be finite and >= 0",
                    );
                    return Bool::FALSE;
                }
                Some(ForceCancelMode::Gradual { rate_per_s })
            }
            MPS_SOFT_PIPELINE_CANCEL_MODE_INSTANT => Some(ForceCancelMode::Instant),
            _ => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_pipeline_set_cancel: unknown mode",
                );
                return Bool::FALSE;
            }
        };
        if !min_resistance.is_finite() || min_resistance < 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_pipeline_set_cancel: min_resistance must be finite and >= 0",
            );
            return Bool::FALSE;
        }
        if !blocked_speed.is_finite() || blocked_speed < 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_pipeline_set_cancel: blocked_speed must be finite and >= 0",
            );
            return Bool::FALSE;
        }
        if !residual.is_finite() || !(0.0..1.0).contains(&residual) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_pipeline_set_cancel: residual must be in [0, 1)",
            );
            return Bool::FALSE;
        }
        if !max_cancel_per_step.is_finite() || max_cancel_per_step < 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_pipeline_set_cancel: max_cancel_per_step must be finite and >= 0",
            );
            return Bool::FALSE;
        }
        with_config(world, |config| {
            config.cancel = match cancel_mode {
                Some(mode) => ForceCancelConfig {
                    mode,
                    kinds: cancel_kinds_from_mask(kinds),
                    min_resistance,
                    blocked_speed,
                    residual,
                    max_cancel_per_step,
                },
                None => ForceCancelConfig::default(),
            };
        });
        clear_error();
        Bool::TRUE
    })
}

/// Turn force cancellation off, keeping the rest of the configuration.
///
/// The stored registry forces are untouched: they are applied as stored again from the
/// next step.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_clear_cancel(world: *mut WorldHandle) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_clear_cancel: world is null",
            );
            return Bool::FALSE;
        };
        with_config(world, |config| config.cancel = ForceCancelConfig::default());
        clear_error();
        Bool::TRUE
    })
}

/// Read the switches back.
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `out` must point to writable space for
/// one [`SoftPipelineConfigReport`].
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_get_config(
    world: *const WorldHandle,
    out: *mut SoftPipelineConfigReport,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_pipeline_get_config: world is null");
            return Bool::FALSE;
        };
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "soft_pipeline_get_config: output is null");
            return Bool::FALSE;
        };
        let config = world.inner.soft_pipeline_config;
        let (mode, rate) = match config.cancel.mode {
            ForceCancelMode::Off => (MPS_SOFT_PIPELINE_CANCEL_MODE_OFF, 0.0),
            ForceCancelMode::Gradual { rate_per_s } => {
                (MPS_SOFT_PIPELINE_CANCEL_MODE_GRADUAL, rate_per_s)
            }
            ForceCancelMode::Instant => (MPS_SOFT_PIPELINE_CANCEL_MODE_INSTANT, 0.0),
        };
        *out = SoftPipelineConfigReport {
            push_pop: bool_to_ffi(config.push_pop),
            has_strain_limit: bool_to_ffi(config.strain_limit.is_some()),
            strain_limit: config.strain_limit.unwrap_or(0.0),
            strain_omega: config.strain_omega,
            strain_iterations: config.strain_iterations,
            gpu_mode: match config.gpu {
                GpuMode::Auto => MPS_SOFT_PIPELINE_GPU_MODE_AUTO,
                GpuMode::Off => MPS_SOFT_PIPELINE_GPU_MODE_OFF,
            },
            min_edges: config.min_edges as u32,
            cancel_mode: mode,
            cancel_rate_per_s: rate,
            cancel_kinds: cancel_kinds_to_mask(config.cancel.kinds),
            cancel_min_resistance: config.cancel.min_resistance,
            cancel_blocked_speed: config.cancel.blocked_speed,
            cancel_residual: config.cancel.residual,
            cancel_max_per_step: config.cancel.max_cancel_per_step,
            enabled: bool_to_ffi(config.enabled()),
        };
        clear_error();
        Bool::TRUE
    })
}

// ── GPU switch and latches ──────────────────────────────────────────────

/// Set the GPU policy: [`MPS_SOFT_PIPELINE_GPU_MODE_AUTO`] probes a device on the next
/// step, [`MPS_SOFT_PIPELINE_GPU_MODE_OFF`] never touches one.
///
/// Switching back to `AUTO` is refused with `ERR_UNSUPPORTED` once a latch has closed the
/// GPU path (a [`soft_pipeline_disable_gpu`], a
/// [`soft_pipeline_disable_gpu_globally`], `RAPIER_SOFT_GPU` or `RAPIER_GPU`). The
/// limiter still needs a strain limit to have anything to project.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_set_gpu_mode(world: *mut WorldHandle, mode: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_set_gpu_mode: world is null",
            );
            return Bool::FALSE;
        };
        let gpu_mode = match mode {
            MPS_SOFT_PIPELINE_GPU_MODE_AUTO => GpuMode::Auto,
            MPS_SOFT_PIPELINE_GPU_MODE_OFF => GpuMode::Off,
            _ => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_pipeline_set_gpu_mode: unknown mode",
                );
                return Bool::FALSE;
            }
        };
        if gpu_mode == GpuMode::Auto && gpu_latched(world) {
            set_error(
                ERR_UNSUPPORTED,
                "soft_pipeline_set_gpu_mode: a latch already closed the gpu path for this world",
            );
            return Bool::FALSE;
        }
        with_config(world, |config| config.gpu = gpu_mode);
        clear_error();
        Bool::TRUE
    })
}

/// Read back the GPU policy (`u32::MAX` on a null world).
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_get_gpu_mode(world: *const WorldHandle) -> u32 {
    ffi_guard(u32::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_get_gpu_mode: world is null",
            );
            return u32::MAX;
        };
        clear_error();
        match world.inner.soft_pipeline_config.gpu {
            GpuMode::Auto => MPS_SOFT_PIPELINE_GPU_MODE_AUTO,
            GpuMode::Off => MPS_SOFT_PIPELINE_GPU_MODE_OFF,
        }
    })
}

/// Set the edge count below which the limiter stays on the CPU even when a device is
/// available.
///
/// The test is `edges < min_edges`, so `0` disables the threshold and a value above the
/// edge stream keeps the projection on the CPU. The default is 8192: one dispatch plus a
/// read-back per stage costs more than a tiny projection. Below the threshold the backend
/// report names `MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_TOO_FEW_EDGES`.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_set_gpu_threshold(world: *mut WorldHandle, min_edges: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_set_gpu_threshold: world is null",
            );
            return Bool::FALSE;
        };
        with_config(world, |config| config.min_edges = min_edges as usize);
        clear_error();
        Bool::TRUE
    })
}

/// Set which adapters the strain limiter may select.
///
/// * `allow_software` — accept a software rasteriser (WARP, lavapipe, SwiftShader) as a
///   last resort when the machine has no real device. Off by default: those adapters
///   usually lose to the CPU SIMD path.
/// * `reject_virtual` — never select a virtualised adapter (VDI, remote desktop). On by
///   default: some of those drivers hang on compute dispatch.
/// * `allow_f32_on_f64` — in an `f64` build, accept an `f32` device instead of preferring
///   the `f64` CPU path. Off by default, and the switch a host has to set to reach a
///   device at all on this build: every stock kernel is `f32`, so without it the probe
///   answers `MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_PRECISION_MISMATCH` and the projection
///   stays on the CPU.
///
/// The policy shapes the next probe, not a device already held: a pipeline that holds one
/// keeps it until the policy goes `OFF`, the device is lost, or the process latches GPU
/// compute off. Setting a wider policy than the one a `PRECISION_MISMATCH` latch was
/// recorded under releases that latch, so "turn the device on, learn the build cannot
/// use it, then permit `f32`" still reaches the device; every other latch (no library, a
/// lost device, a deliberate disable) keeps its meaning.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_set_gpu_adapter_policy(
    world: *mut WorldHandle,
    allow_software: Bool,
    reject_virtual: Bool,
    allow_f32_on_f64: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_set_gpu_adapter_policy: world is null",
            );
            return Bool::FALSE;
        };
        with_config(world, |config| {
            config.gpu_allow_software_adapters = allow_software == Bool::TRUE;
            config.gpu_reject_virtual_adapters = reject_virtual == Bool::TRUE;
            config.gpu_allow_f32_on_f64 = allow_f32_on_f64 == Bool::TRUE;
        });
        clear_error();
        Bool::TRUE
    })
}

/// Permanently move this world's pipeline to the CPU and release its device now.
///
/// One-way: the latch is recorded on the world, so a later
/// [`soft_pipeline_set_gpu_mode`] with `MPS_SOFT_PIPELINE_GPU_MODE_AUTO` is refused with
/// `ERR_UNSUPPORTED`. The projection keeps running on the CPU reference.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_disable_gpu(world: *mut WorldHandle) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_pipeline_disable_gpu: world is null");
            return Bool::FALSE;
        };
        world.inner.soft_gpu_world_disabled = true;
        with_config(world, |config| config.gpu = GpuMode::Off);
        clear_error();
        Bool::TRUE
    })
}

/// Permanently disable GPU compute for the rest of the process.
///
/// Idempotent, and there is deliberately no counterpart: a shipped simulation must be
/// able to trust that a stray configuration call cannot resurrect the GPU path. Every
/// pipeline of the process — the particle one included — sees the latch, and a device
/// already held is released on the next step.
///
/// # Safety
///
/// No pointer parameters; safe to call from any thread.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_disable_gpu_globally() {
    ffi_guard((), disable_gpu_globally);
}

/// `Bool::TRUE` when GPU compute has been disabled for this process.
///
/// # Safety
///
/// No pointer parameters; safe to call from any thread.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_gpu_globally_disabled() -> Bool {
    ffi_guard(Bool::FALSE, || bool_to_ffi(gpu_globally_disabled()))
}

/// Read the GPU policy of the environment into this world's configuration.
///
/// `RAPIER_SOFT_GPU=off` (or `0`, `false`, `no`, `cpu`) and `RAPIER_GPU=off` latch the
/// process-wide switch off and leave the world on the CPU; an `on`-like value permits
/// [`MPS_SOFT_PIPELINE_GPU_MODE_AUTO`] unless a latch is already set. When neither
/// variable is set nothing changes, so a deployment that says nothing about the device
/// keeps the policy the programmatic switches configured. Only the GPU policy is taken
/// from the environment: the strain limit, the cancellation policy and the budget stay as
/// configured here, because those are simulation decisions, not deployment ones.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_apply_env(world: *mut WorldHandle) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_pipeline_apply_env: world is null");
            return Bool::FALSE;
        };
        let from_env = SoftPipelineConfig::from_env();
        let soft_set = std::env::var_os(rapier3d::dynamics::soft_pipeline::SOFT_GPU_ENV);
        let shared_set = std::env::var_os(rapier3d::dynamics::particle_pipeline::GPU_DISABLE_ENV);
        if soft_set.is_none() && shared_set.is_none() {
            // Nothing was asked for: keep whatever the programmatic switches decided.
            clear_error();
            return Bool::TRUE;
        }
        if from_env.gpu == GpuMode::Auto && gpu_latched(world) {
            set_error(
                ERR_UNSUPPORTED,
                "soft_pipeline_apply_env: a latch already closed the gpu path for this world",
            );
            return Bool::FALSE;
        }
        with_config(world, |config| config.gpu = from_env.gpu);
        clear_error();
        Bool::TRUE
    })
}

// ── Budget gate ─────────────────────────────────────────────────────────

/// Cap the work one step's pipeline passes may do.
///
/// `max_particles` and `max_edges` are hard caps on the authority data (`0` = no cap). A
/// step whose live soft bodies exceed either runs with the passes off and counts the skip
/// in [`soft_pipeline_get_budget`]; the next step below the cap runs them again. This is
/// the bound the fork does not have: its own thresholds (`min_edges`, `strain_iterations`)
/// shape one pass, not the size of the scene.
///
/// Persistent registry forces are not gated: they are forces the host asked for, and a
/// gated step still applies them — which also means it still gathers the bodies that hold a
/// registry. A world that never used the registries pays nothing when the cap fires.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_set_budget(
    world: *mut WorldHandle,
    max_particles: u32,
    max_edges: u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_pipeline_set_budget: world is null");
            return Bool::FALSE;
        };
        world.inner.soft_pipeline_budget.max_particles = max_particles as usize;
        world.inner.soft_pipeline_budget.max_edges = max_edges as usize;
        // Apply the new cap now, so a host that never steps again still sees the honest
        // report, and so the gate matches the caps from the first step on. Lifting every
        // cap skips the count: an uncapped world must not pay for a walk it does not use.
        let gated = if world.inner.soft_pipeline_budget.is_capped() {
            world
                .inner
                .soft_pipeline_budget
                .measure(&world.inner.soft_bodies)
        } else {
            false
        };
        if gated != world.inner.soft_pipeline_budget.gated {
            world.inner.soft_pipeline_budget.gated = gated;
            let config = if gated {
                SoftPipelineConfig::default()
            } else {
                world.inner.soft_pipeline_config
            };
            world.inner.pipeline.soft_pipeline.set_config(config);
        }
        clear_error();
        Bool::TRUE
    })
}

/// Read the per-step budget and what the gate last decided.
///
/// `particles` and `edges` describe the authority data as it was when the cap was last
/// measured, i.e. since the last capped `world_step` or `soft_pipeline_set_budget`. A world
/// with both caps at `0` never measures, so those two fields stay at `0` until a cap is
/// set.
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `out` must point to writable space for
/// one [`SoftPipelineBudgetReport`].
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_get_budget(
    world: *const WorldHandle,
    out: *mut SoftPipelineBudgetReport,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_pipeline_get_budget: world is null");
            return Bool::FALSE;
        };
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "soft_pipeline_get_budget: output is null");
            return Bool::FALSE;
        };
        let budget = world.inner.soft_pipeline_budget;
        *out = SoftPipelineBudgetReport {
            max_particles: budget.max_particles as u64,
            max_edges: budget.max_edges as u64,
            particles: budget.particles as u64,
            edges: budget.edges as u64,
            gated: bool_to_ffi(budget.gated),
            skipped_steps: budget.skipped_steps,
        };
        clear_error();
        Bool::TRUE
    })
}

// ── Observation: kernels, backend, statistics ───────────────────────────

/// Lane width of the soft-body SIMD kernels in this build (4 or 8).
///
/// # Safety
///
/// No pointer parameters; safe to call from any thread.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_lane_width() -> u32 {
    ffi_guard(1, || SoftSoa::lanes() as u32)
}

/// `Bool::TRUE` when this build has the explicit SIMD kernels compiled in, i.e. when
/// [`soft_pipeline_lane_width`] is greater than one.
///
/// # Safety
///
/// No pointer parameters; safe to call from any thread.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_simd_available() -> Bool {
    ffi_guard(Bool::FALSE, || bool_to_ffi(SoftSoa::lanes() > 1))
}

/// Fill `out` with the statistics of the last step's pipeline passes.
///
/// The report describes the *input* of the last step (the SoA view and the edges the
/// passes gathered before the solver ran), plus what the projection and the cancellation
/// pass did to it. A step that gathered nothing — the default configuration with no
/// registry forces, or a step the budget gate withheld — reports zero everywhere.
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `out` must point to writable space for
/// one [`SoftPipelineStats`].
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_get_stats(
    world: *const WorldHandle,
    out: *mut SoftPipelineStats,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_pipeline_get_stats: world is null");
            return Bool::FALSE;
        };
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "soft_pipeline_get_stats: output is null");
            return Bool::FALSE;
        };
        *out = stats_report(&world.inner.pipeline.soft_pipeline.stats());
        clear_error();
        Bool::TRUE
    })
}

/// Fill `out` with where the limiter ran in the last step and, when it was the CPU, why
/// it was not a device.
///
/// A world that never stepped names the CPU with reason [`MPS_SOFT_PIPELINE_GPU_OK`]:
/// nothing has been decided yet.
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `out` must point to writable space for
/// one [`SoftPipelineBackendReport`].
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_get_backend(
    world: *const WorldHandle,
    out: *mut SoftPipelineBackendReport,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_pipeline_get_backend: world is null");
            return Bool::FALSE;
        };
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_get_backend: output is null",
            );
            return Bool::FALSE;
        };
        let pipeline = &world.inner.pipeline.soft_pipeline;
        let stats = pipeline.stats();
        let reason = if stats.limit_on_gpu {
            None
        } else {
            stats.gpu_unavailable.as_ref().map(gpu_unavailable_to_u32)
        };
        *out = SoftPipelineBackendReport {
            on_gpu: bool_to_ffi(stats.limit_on_gpu),
            cpu_reason: reason.unwrap_or(MPS_SOFT_PIPELINE_GPU_OK),
            // The same test `soft_pipeline_get_gpu_details` and the two name copies use,
            // so `has_device` answers exactly whether they can succeed: a device may
            // exist while the limiter is off, and then it is probeable but unused.
            has_device: bool_to_ffi(device_info_inner(pipeline).is_some()),
        };
        clear_error();
        Bool::TRUE
    })
}

/// Fill `out` with the identity of the device the limiter runs on.
///
/// Returns `Bool::FALSE` with `ERR_UNSUPPORTED` when the last step did not project on a
/// device; the reasons are in [`soft_pipeline_get_backend`].
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `out` must point to writable space for
/// one [`SoftPipelineGpuDetails`].
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_get_gpu_details(
    world: *const WorldHandle,
    out: *mut SoftPipelineGpuDetails,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_get_gpu_details: world is null",
            );
            return Bool::FALSE;
        };
        let Some(info) = device_info(world) else {
            set_error(
                ERR_UNSUPPORTED,
                "soft_pipeline_get_gpu_details: the limiter is not running on a device",
            );
            return Bool::FALSE;
        };
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_get_gpu_details: output is null",
            );
            return Bool::FALSE;
        };
        *out = SoftPipelineGpuDetails {
            api: gpu_api_to_u32(info.backend),
            device_class: device_class_to_u32(info.class),
            vendor: info.vendor,
            precision: precision_to_u32(info.precision),
            workgroup_size: info.workgroup_size,
            name_bytes: info.name.len() as u32 + 1,
            driver_bytes: info.driver.len() as u32 + 1,
        };
        clear_error();
        Bool::TRUE
    })
}

/// Copy the adapter name of the device the limiter runs on into `buf`.
///
/// Returns the number of bytes the caller needs including the terminating NUL (a short
/// buffer is truncated and still terminated), or `0` with `ERR_UNSUPPORTED` when the
/// limiter has no device.
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `buf` must be null or writable for
/// `capacity` bytes.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_copy_gpu_name(
    world: *const WorldHandle,
    buf: *mut c_char,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_copy_gpu_name: world is null",
            );
            return 0;
        };
        let Some(info) = device_info(world) else {
            set_error(
                ERR_UNSUPPORTED,
                "soft_pipeline_copy_gpu_name: the limiter is not running on a device",
            );
            return 0;
        };
        clear_error();
        copy_string(&info.name, buf, capacity)
    })
}

/// Copy the driver description of the device the limiter runs on into `buf`, with the
/// same contract as [`soft_pipeline_copy_gpu_name`].
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `buf` must be null or writable for
/// `capacity` bytes.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_copy_gpu_driver(
    world: *const WorldHandle,
    buf: *mut c_char,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_copy_gpu_driver: world is null",
            );
            return 0;
        };
        let Some(info) = device_info(world) else {
            set_error(
                ERR_UNSUPPORTED,
                "soft_pipeline_copy_gpu_driver: the limiter is not running on a device",
            );
            return 0;
        };
        clear_error();
        copy_string(&info.driver, buf, capacity)
    })
}

/// Copy the human-readable reason the limiter stayed on the CPU into `buf`, with the same
/// contract as [`soft_pipeline_copy_gpu_name`].
///
/// The text is empty (byte count 1) when the last step projected on a device or has not
/// happened yet.
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `buf` must be null or writable for
/// `capacity` bytes.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_copy_cpu_reason(
    world: *const WorldHandle,
    buf: *mut c_char,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_copy_cpu_reason: world is null",
            );
            return 0;
        };
        let stats = world.inner.pipeline.soft_pipeline.stats();
        let text = match stats.gpu_unavailable {
            Some(reason) => reason.to_string(),
            None => String::new(),
        };
        clear_error();
        copy_string(&text, buf, capacity)
    })
}

// ── Observation: SoA and edge read-back ─────────────────────────────────

/// Report where a soft body's particles sit in the SoA view.
///
/// The view is the whole world's in ascending handle order, so one body is a contiguous
/// range. `out_first` receives the first index and `out_count` the number of particles
/// (both `0` before the first step, or when the body has no mirror). Either output
/// pointer may be null to skip it.
///
/// # Safety
///
/// `world` must be a valid world pointer or null; every `out_*` pointer must be null or
/// point to writable `u32` space.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_body_range(
    world: *const WorldHandle,
    id: u32,
    out_first: *mut u32,
    out_count: *mut u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_pipeline_body_range: world is null");
            return Bool::FALSE;
        };
        if world.inner.soft_bodies.get(SoftBodyId(id)).is_none() {
            set_error(
                ERR_NOT_FOUND,
                "soft_pipeline_body_range: unknown soft-body id",
            );
            return Bool::FALSE;
        }
        let range = world.inner.soft_upstream_slots.get(&id).and_then(|slot| {
            world
                .inner
                .pipeline
                .soft_pipeline
                .soa()
                .range_of(slot.handle)
        });
        let (first, count) = match range {
            Some(range) => (range.first, range.count),
            None => (0, 0),
        };
        if let Some(out) = unsafe { out_first.as_mut() } {
            *out = first;
        }
        if let Some(out) = unsafe { out_count.as_mut() } {
            *out = count;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Copy one vector column of the SoA view into `out_xyz`.
///
/// `attribute` selects the column: [`MPS_SOFT_PIPELINE_SOA_POSITION`],
/// [`MPS_SOFT_PIPELINE_SOA_VELOCITY`], [`MPS_SOFT_PIPELINE_SOA_FORCE`] or
/// [`MPS_SOFT_PIPELINE_SOA_REST`]. `out_xyz` receives `3 * n` interleaved `f64` values
/// (`x0, y0, z0, x1, ...`) where `n` is the return value, i.e. `min(len, capacity)`.
///
/// The view holds every soft body of the world, in ascending handle order: use
/// [`soft_pipeline_body_range`] to find one body's slice.
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `out_xyz` must be null or writable for
/// `3 * capacity` `f64` values.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_read_soa_vector(
    world: *const WorldHandle,
    attribute: u32,
    out_xyz: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_read_soa_vector: world is null",
            );
            return 0;
        };
        let soa = world.inner.pipeline.soft_pipeline.soa();
        let column = match attribute {
            MPS_SOFT_PIPELINE_SOA_POSITION => soa.pos(),
            MPS_SOFT_PIPELINE_SOA_VELOCITY => soa.vel(),
            MPS_SOFT_PIPELINE_SOA_FORCE => soa.force(),
            MPS_SOFT_PIPELINE_SOA_REST => soa.rest(),
            _ => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_pipeline_read_soa_vector: attribute is not a vector column",
                );
                return 0;
            }
        };
        let count = column.len().min(capacity as usize);
        if count == 0 {
            clear_error();
            return 0;
        }
        if out_xyz.is_null() {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_read_soa_vector: output is null",
            );
            return 0;
        }
        for i in 0..count {
            let value = column.get(i);
            // SAFETY: the caller contract reserves `3 * capacity` values and
            // `i < count <= capacity`.
            unsafe {
                *out_xyz.add(3 * i) = value.x;
                *out_xyz.add(3 * i + 1) = value.y;
                *out_xyz.add(3 * i + 2) = value.z;
            }
        }
        clear_error();
        count as u32
    })
}

/// Copy one scalar column of the SoA view into `out`.
///
/// `attribute` selects the column: [`MPS_SOFT_PIPELINE_SOA_MASS`] or
/// [`MPS_SOFT_PIPELINE_SOA_INV_MASS`]. Returns `min(len, capacity)`.
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `out` must be null or writable for
/// `capacity` `f64` values.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_read_soa_scalar(
    world: *const WorldHandle,
    attribute: u32,
    out: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_read_soa_scalar: world is null",
            );
            return 0;
        };
        let soa = world.inner.pipeline.soft_pipeline.soa();
        let column: &[f64] = match attribute {
            MPS_SOFT_PIPELINE_SOA_MASS => soa.mass(),
            MPS_SOFT_PIPELINE_SOA_INV_MASS => soa.inv_mass(),
            _ => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_pipeline_read_soa_scalar: attribute is not a scalar column",
                );
                return 0;
            }
        };
        let count = column.len().min(capacity as usize);
        if count == 0 {
            clear_error();
            return 0;
        }
        if out.is_null() {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_read_soa_scalar: output is null",
            );
            return 0;
        }
        // SAFETY: both buffers hold at least `count` `f64` values: the source is the
        // column's own slice, the destination is the caller's `capacity`.
        unsafe {
            std::ptr::copy_nonoverlapping(column.as_ptr(), out, count);
        }
        clear_error();
        count as u32
    })
}

/// Copy the endpoint pair and rest length of every packed edge into the three outputs.
///
/// `out_a`, `out_b` and `out_rest` each receive `n` values where `n` is the return value,
/// i.e. `min(edge count, capacity)`; any of them may be null to skip that column. The
/// edge stream is the whole world's, one contiguous range per body (the fork keeps the
/// same order as [`soft_pipeline_read_soa_vector`]).
///
/// # Safety
///
/// `world` must be a valid world pointer or null; every output must be null or writable
/// for `capacity` values of its type.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_read_edges(
    world: *const WorldHandle,
    out_a: *mut u32,
    out_b: *mut u32,
    out_rest: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_pipeline_read_edges: world is null");
            return 0;
        };
        let pack = world.inner.pipeline.soft_pipeline.edges();
        let count = pack.len().min(capacity as usize);
        if count == 0 {
            clear_error();
            return 0;
        }
        for i in 0..count {
            if !out_a.is_null() {
                // SAFETY: the caller reserves `capacity` `u32` values and `i < count`.
                unsafe { *out_a.add(i) = pack.a()[i] };
            }
            if !out_b.is_null() {
                // SAFETY: same contract as `out_a`.
                unsafe { *out_b.add(i) = pack.b()[i] };
            }
            if !out_rest.is_null() {
                // SAFETY: the caller reserves `capacity` `f64` values and `i < count`.
                unsafe { *out_rest.add(i) = pack.rest()[i] };
            }
        }
        clear_error();
        count as u32
    })
}

// ── Persistent force registry ───────────────────────────────────────────

/// Add a persistent force to `first..first + count` particles of one soft body and
/// return the entry's id.
///
/// `persistent` = `Bool::TRUE` re-applies the force every step until it is removed;
/// `Bool::FALSE` applies it once and drops it at the end of that step. The pipeline adds
/// the entry on top of the particle's own `force` for the step and takes it back out
/// afterwards, so nothing double-applies.
///
/// Returns `u64::MAX` on error.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn soft_pipeline_force_add(
    world: *mut WorldHandle,
    id: u32,
    kind: u32,
    persistent: Bool,
    first: u32,
    count: u32,
    force: Vec3,
) -> u64 {
    ffi_guard(u64::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_pipeline_force_add: world is null");
            return u64::MAX;
        };
        if !vec3_finite(force) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_pipeline_force_add: force is not finite",
            );
            return u64::MAX;
        }
        let force_kind = force_kind_from_u32(kind);
        let particles = world
            .inner
            .soft_bodies
            .get(SoftBodyId(id))
            .map_or(0, |body| body.particles.len());
        let first_index = first as usize;
        let count_index = count as usize;
        if first_index > particles || count_index > particles.saturating_sub(first_index) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_pipeline_force_add: the particle range is outside the body",
            );
            return u64::MAX;
        }
        let Some(handle) = mirror_handle(world, id) else {
            return u64::MAX;
        };
        let registry = world.inner.pipeline.soft_pipeline.registry_mut(handle);
        let entry = registry.add(
            force_kind,
            persistence_from_bool(persistent),
            first,
            count,
            vec3_to_rapier(force),
        );
        clear_error();
        entry
    })
}

/// Add a persistent force to every particle of one soft body and return the entry's id.
///
/// Returns `u64::MAX` on error.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_force_add_body(
    world: *mut WorldHandle,
    id: u32,
    kind: u32,
    persistent: Bool,
    force: Vec3,
) -> u64 {
    ffi_guard(u64::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_force_add_body: world is null",
            );
            return u64::MAX;
        };
        if !vec3_finite(force) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_pipeline_force_add_body: force is not finite",
            );
            return u64::MAX;
        }
        let force_kind = force_kind_from_u32(kind);
        let particles = world
            .inner
            .soft_bodies
            .get(SoftBodyId(id))
            .map_or(0, |body| body.particles.len());
        let Some(handle) = mirror_handle(world, id) else {
            return u64::MAX;
        };
        let registry = world.inner.pipeline.soft_pipeline.registry_mut(handle);
        let entry = registry.add_body(
            force_kind,
            persistence_from_bool(persistent),
            particles,
            vec3_to_rapier(force),
        );
        clear_error();
        entry
    })
}

/// Remove one registry entry of a body, returning whether it was there.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_force_remove(
    world: *mut WorldHandle,
    id: u32,
    kind: u32,
    entry: u64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_force_remove: world is null",
            );
            return Bool::FALSE;
        };
        let force_kind = force_kind_from_u32(kind);
        let Some(handle) = mirror_handle(world, id) else {
            return Bool::FALSE;
        };
        let removed = world
            .inner
            .pipeline
            .soft_pipeline
            .registry_mut(handle)
            .remove(force_kind, entry);
        if !removed {
            set_error(
                ERR_NOT_FOUND,
                "soft_pipeline_force_remove: no such entry in this kind",
            );
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Remove every registry entry of one kind from a body.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_force_clear_kind(
    world: *mut WorldHandle,
    id: u32,
    kind: u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_force_clear_kind: world is null",
            );
            return Bool::FALSE;
        };
        let force_kind = force_kind_from_u32(kind);
        let Some(handle) = mirror_handle(world, id) else {
            return Bool::FALSE;
        };
        world
            .inner
            .pipeline
            .soft_pipeline
            .registry_mut(handle)
            .clear_kind(force_kind);
        clear_error();
        Bool::TRUE
    })
}

/// Remove every registry entry of a body, all kinds included.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_force_clear(world: *mut WorldHandle, id: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_pipeline_force_clear: world is null");
            return Bool::FALSE;
        };
        let Some(handle) = mirror_handle(world, id) else {
            return Bool::FALSE;
        };
        world
            .inner
            .pipeline
            .soft_pipeline
            .registry_mut(handle)
            .clear();
        clear_error();
        Bool::TRUE
    })
}

/// Number of registry entries a body holds (`u32::MAX` for an unknown id).
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_force_count(world: *const WorldHandle, id: u32) -> u32 {
    ffi_guard(u32::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_pipeline_force_count: world is null");
            return u32::MAX;
        };
        if world.inner.soft_bodies.get(SoftBodyId(id)).is_none() {
            set_error(
                ERR_NOT_FOUND,
                "soft_pipeline_force_count: unknown soft-body id",
            );
            return u32::MAX;
        }
        let count = world
            .inner
            .soft_upstream_slots
            .get(&id)
            .and_then(|slot| world.inner.pipeline.soft_pipeline.registry(slot.handle))
            .map_or(0, |registry| registry.len());
        clear_error();
        count as u32
    })
}

/// Sum of the forces a body's registry holds into `out`.
///
/// This is the per-particle sum (`Σ F` over the entries' ranges), i.e. what the pipeline
/// adds to the body's particles for the step before cancellation.
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `out` must point to writable space for
/// one [`Vec3`].
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_force_total(
    world: *const WorldHandle,
    id: u32,
    out: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_pipeline_force_total: world is null");
            return Bool::FALSE;
        };
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_force_total: output is null",
            );
            return Bool::FALSE;
        };
        if world.inner.soft_bodies.get(SoftBodyId(id)).is_none() {
            set_error(
                ERR_NOT_FOUND,
                "soft_pipeline_force_total: unknown soft-body id",
            );
            return Bool::FALSE;
        }
        let total = world
            .inner
            .soft_upstream_slots
            .get(&id)
            .and_then(|slot| world.inner.pipeline.soft_pipeline.registry(slot.handle))
            .map_or(Vector::ZERO, |registry| registry.total_force());
        *out = vec3_from_rapier(total);
        clear_error();
        Bool::TRUE
    })
}

/// Read one registry entry of a body.
///
/// `index` is the entry's position within its kind, in insertion order (the order
/// [`soft_pipeline_force_add`] calls happened). Returns `Bool::FALSE` with
/// `ERR_NOT_FOUND` for an unknown kind/index or a body without a registry.
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `out` must point to writable space for
/// one [`SoftPipelineForceEntry`].
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_force_entry(
    world: *const WorldHandle,
    id: u32,
    kind: u32,
    index: u32,
    out: *mut SoftPipelineForceEntry,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_pipeline_force_entry: world is null");
            return Bool::FALSE;
        };
        let force_kind = force_kind_from_u32(kind);
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_force_entry: output is null",
            );
            return Bool::FALSE;
        };
        if world.inner.soft_bodies.get(SoftBodyId(id)).is_none() {
            set_error(
                ERR_NOT_FOUND,
                "soft_pipeline_force_entry: unknown soft-body id",
            );
            return Bool::FALSE;
        }
        let entry: Option<ParticleForceEntry> = world
            .inner
            .soft_upstream_slots
            .get(&id)
            .and_then(|slot| world.inner.pipeline.soft_pipeline.registry(slot.handle))
            .and_then(|registry| registry.entries(force_kind).get(index as usize).copied());
        let Some(entry) = entry else {
            set_error(
                ERR_NOT_FOUND,
                "soft_pipeline_force_entry: no such entry in this kind",
            );
            return Bool::FALSE;
        };
        *out = SoftPipelineForceEntry {
            id: entry.id,
            first: entry.first,
            count: entry.count,
            force: vec3_from_rapier(entry.force),
            persistent: bool_to_ffi(entry.persistence == Persistence::Persistent),
        };
        clear_error();
        Bool::TRUE
    })
}

/// Drop every transient registry entry of the world and return how many were dropped.
///
/// The pipeline already drains them at the end of the step they were added in; the entry
/// exists for a host that wants the one-shot entries gone before that step runs.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_drain_transient(world: *mut WorldHandle) -> u32 {
    ffi_guard(u32::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_drain_transient: world is null",
            );
            return u32::MAX;
        };
        let drained = world.inner.pipeline.soft_pipeline.drain_transient();
        clear_error();
        drained as u32
    })
}

/// Number of soft bodies that hold a registry (`u32::MAX` on a null world).
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_pipeline_registry_count(world: *const WorldHandle) -> u32 {
    ffi_guard(u32::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_pipeline_registry_count: world is null",
            );
            return u32::MAX;
        };
        clear_error();
        world.inner.pipeline.soft_pipeline.forces().len() as u32
    })
}
