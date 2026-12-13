//! Skeletal soft-body support (Phase 1, route A) —composition layer.
//!
//! A **skeletal soft body** is a chain/tree of rigid-body "nodes" connected by
//! spring joints. This is the cheapest soft-body formulation: it reuses the
//! existing rigid-body solver + impulse-joint machinery unchanged, and expresses
//! softness entirely through joint springs (`stiffness`/`damping`). No new physics
//! is invented —we only *compose* the already-exposed FFI primitives:
//!
//! * `rigid_body_builder_create` / `rigid_body_builder_build` / `world_insert_rigid_body`
//! * `collider_builder_create_sphere` / `collider_builder_build` / `world_insert_collider_with_parent`
//! * `joint_builder_create(Spring, axis, k, c)` / `world_insert_impulse_joint`
//!
//! ## Why this is safe w.r.t. the fork's invariants
//!
//! * **No SoA boundary touched.** Every node is a normal rigid body; springs are
//!   normal impulse joints. The SIMD solver buffers (`velocities`/`accelerations`)
//!   are untouched.
//! * **bit-identical friendly.** We introduce no new floating-point numerics —
//!   the spring force is computed inside rapier's own joint solver, which already
//!   respects `enhanced-determinism`.
//! * **Reuses `force_containers` indirectly.** Springs are persistent joint
//!   constraints, so they survive across steps like any other joint (no per-step
//!   re-application needed), mirroring the `Persistent` force lifecycle.
//!
//! Phase 2 (mass-spring) and Phase 3 (deformable mesh) layer on top of this with
//! point-mass + `SoftBody` structures; this module is the route-A entry point.

use crate::rapier::ffi::types::{world_mut, world_ref};

use crate::rapier::error::{
    ERR_CAPACITY, ERR_INTERNAL, ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER,
    ERR_UNSUPPORTED, clear_error, ffi_guard, set_error,
};
use crate::rapier::ffi::{
    Bool, ColliderMemHandle, JointBuilderHandle, RigidBodyHandleRaw, Sphere, Vec3, WorldHandle,
    pack_rigid_body_handle, unpack_rigid_body_handle, vec3_finite, vec3_from_rapier,
    vec3_to_rapier,
};
use crate::rapier::soft_data::TearCriterion;
use crate::rapier::soft_data::{
    CohesionParams, PlasticityParams, SelfCollisionParams, ThermalParams, ViscoelasticParams, Wind,
};
use crate::rapier::soft_data::{SoftBody, SoftBodyId, SoftSolver};
use rapier3d::math::{Rotation, Vector};
use rapier3d::prelude::{
    ColliderBuilder, ColliderHandle, Group, InteractionGroups, RigidBodyBuilder, RigidBodyHandle,
    RigidBodyType,
};
use std::collections::HashSet;

/// Per-particle linear-blend-skinning (LBS) binding. A particle may be influenced
/// by up to 4 bones; `weight` sums to 1. `local[k]` is the particle's rest
/// position expressed in bone `bone_idx[k]`'s bind-pose frame (an offset vector),
/// precomputed at bind time, so the per-step skinning is just
/// `Σ w_k · (boneRot_k · local_k + boneTrans_k)`.
#[derive(Clone)]
// Written by `soft_body_set_vertex_weights` (and mirrored into
// `soft_data::VertexSkin`), consumed once the LBS skinning pass in the solver
// lands —fields intentionally retained until then.
#[allow(dead_code)]
pub(crate) struct VertexSkin {
    pub bone_idx: [u32; 4],
    pub weight: [f64; 4],
    pub local: [Vector; 4],
}

impl Default for VertexSkin {
    fn default() -> Self {
        Self {
            bone_idx: [0; 4],
            weight: [0.0; 4],
            local: [Vector::ZERO; 4],
        }
    }
}

/// A skeleton bound to one soft body: the list of bone rigid bodies, each bone's
/// bind-pose world translation/rotation, and the per-particle bindings.
pub(crate) struct SkeletonBinding {
    pub bones: Vec<RigidBodyHandle>,
    pub bind_translation: Vec<Vector>,
    pub bind_rotation: Vec<Rotation>,
    pub vertices: std::collections::HashMap<u32, VertexSkin>,
}

/// Phase 5d bookkeeping: which voxel cell maps to which soft-body particle.
///
/// Built by [`soft_body_voxel_build`] alongside the body, then consulted/updated
/// by [`soft_body_voxel_dig`] so a dug-out cell can be mapped back to the exact
/// particle to remove. `map[cell_linear] == particle_index` (or `-1` if the cell
/// was empty or already dug). After each dig the map is rebuilt to mirror
/// `SoftBody::remove_particle`'s index shift (every surviving index `> removed`
/// is decremented).
pub(crate) struct VoxelSoftMeta {
    pub sx: usize,
    pub sy: usize,
    pub sz: usize,
    /// World-space origin of the soft body's voxel grid (cell (0,0,0) center is
    /// `origin + 0.5 * voxel_size`). Needed by Phase 5g to map a dug collider
    /// cell (in a different grid's coordinate space) back to this soft body's
    /// cell coordinates via world-space overlap.
    pub origin: Vec3,
    /// Uniform voxel edge length of the soft body's grid (matching the
    /// `voxel_size` argument of `soft_body_voxel_build`).
    pub voxel_size: f64,
    pub map: Vec<i64>,
}

const JOINT_TYPE_SPRING: u32 = 4;

/// Construct a rigid-body node (sphere) and insert it into the world.
///
/// Returns the packed handle, or `0` (`ERR_*`) on failure. `is_anchor` nodes are
/// created `fixed` so the chain can hang from them.
///
/// # Safety
/// `world` must be a valid world pointer.
unsafe fn spawn_node(
    world: &mut WorldHandle,
    position: Vec3,
    mass: f64,
    radius: f64,
    fixed: bool,
) -> RigidBodyHandleRaw {
    let built = rapier3d::prelude::RigidBodyBuilder::new(if fixed {
        rapier3d::prelude::RigidBodyType::Fixed
    } else {
        rapier3d::prelude::RigidBodyType::Dynamic
    })
    .translation(vec3_to_rapier(position))
    .additional_mass(mass)
    .build();
    let body_handle = crate::rapier::rigid_body::insert_rigid_body_built(world, built);
    if body_handle == 0 {
        return 0;
    }

    // Attach a sphere collider so the node participates in collision.
    let sphere = Sphere {
        center: Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        },
        radius,
    };
    let collider_builder = crate::rapier::collider::collider_builder_create_sphere(sphere);
    if collider_builder.is_null() {
        return body_handle; // body is fine even without a collider
    }
    let collider = crate::rapier::collider::collider_builder_build(collider_builder);
    if !collider.is_null() {
        // The build registered the handle; an unregistered pointer here has
        // already been released, so it must not reach `Box::from_raw`.
        if crate::rapier::registry::take_mem(collider) {
            let ColliderMemHandle {
                inner,
                voxel_source,
            } = *unsafe { Box::from_raw(collider) };
            crate::rapier::collider::insert_collider_built(
                world,
                inner,
                voxel_source,
                Some(body_handle),
            );
        } else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft node collider was already released",
            );
        }
    }
    body_handle
}

/// Create a spring joint between two bodies and insert it into the world.
///
/// # Safety
/// `world` must be a valid world pointer; `body1`/`body2` must be valid handles.
unsafe fn link_spring(
    world: &mut WorldHandle,
    body1: RigidBodyHandleRaw,
    body2: RigidBodyHandleRaw,
    axis: Vec3,
    stiffness: f64,
    damping: f64,
    rest_length: f64,
) -> Bool {
    let builder =
        crate::rapier::joints::joint_builder_create(JOINT_TYPE_SPRING, axis, stiffness, damping);
    if builder.is_null() {
        return Bool::FALSE;
    }
    // Spring joint rest length is configured via the joint's limits/length; we set
    // the motor target to `rest_length` so the spring centers there.
    crate::rapier::joints::joint_builder_set_motor_position(
        builder,
        0, // primary axis
        rest_length,
        stiffness,
        damping,
    );
    // `joint_builder_create` registered the pointer; taking it back here is what
    // keeps a later `joint_builder_destroy`/`world_insert_impulse_joint` from
    // freeing the same allocation again. An unregistered pointer has already
    // been consumed and must not reach `Box::from_raw`.
    if !crate::rapier::registry::take_builder(builder) {
        set_error(
            ERR_INVALID_ARGUMENT,
            "spring joint builder was already released",
        );
        return Bool::FALSE;
    }
    let JointBuilderHandle { inner: joint } = *unsafe { Box::from_raw(builder) };
    let _ = crate::rapier::joints::build_and_insert(world, body1, body2, joint, true);
    Bool::TRUE
}

/// Create a skeletal soft body as a chain (line) of spring-linked rigid nodes.
///
/// Nodes are placed `spacing` apart along `axis` starting at the world origin (or
/// at `anchor` if `anchor != 0`). Adjacent nodes are joined by a spring joint with
/// the given `stiffness`/`damping`; the spring's rest length is `spacing`, so the
/// chain behaves like a soft rope / articulated strand.
///
/// # Parameters
/// * `node_count` — number of nodes (must be ≥ 1).
/// * `spacing` — distance between adjacent nodes / spring rest length (> 0).
/// * `node_mass` — mass of each node (> 0).
/// * `node_radius` — collision sphere radius of each node (> 0).
/// * `anchor` — `RigidBodyHandleRaw` to pin the first node to (0 = first node is a
///   free/fixed root at the origin; pass a valid handle to hang from it).
/// * `axis` — unit direction of the chain (need not be normalized; it is normalized
///   internally; must be finite and non-zero).
/// * `stiffness` / `damping` — spring coefficients (≥ 0).
///
/// # Returns
/// The number of nodes successfully created (0 on error). On partial failure the
/// already-created nodes/joints remain in the world (caller may clear the world).
///
/// # Safety
/// `world` must be a valid world pointer returned by `world_create`.
#[unsafe(no_mangle)]
pub extern "C" fn soft_chain_create(
    world: *mut WorldHandle,
    node_count: u32,
    spacing: f64,
    node_mass: f64,
    node_radius: f64,
    anchor: RigidBodyHandleRaw,
    axis: Vec3,
    stiffness: f64,
    damping: f64,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if node_count == 0
            || !spacing.is_finite()
            || spacing <= 0.0
            || !node_mass.is_finite()
            || node_mass <= 0.0
            || !node_radius.is_finite()
            || node_radius <= 0.0
            || !vec3_finite(axis)
            || !stiffness.is_finite()
            || stiffness < 0.0
            || !damping.is_finite()
            || damping < 0.0
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_chain_create: invalid parameters",
            );
            return 0;
        }

        let axis_v = vec3_to_rapier(axis);
        let len = axis_v.length();
        if len <= 1e-9 {
            set_error(ERR_INVALID_ARGUMENT, "soft_chain_create: zero axis");
            return 0;
        }
        let dir = axis_v / len;

        let origin = if anchor == 0 {
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            }
        } else {
            match world.inner.bodies.get(unpack_rigid_body_handle(anchor)) {
                Some(b) => vec3_from_rapier(b.translation()),
                None => {
                    set_error(ERR_INVALID_ARGUMENT, "soft_chain_create: bad anchor");
                    return 0;
                }
            }
        };

        let mut handles: Vec<RigidBodyHandleRaw> = Vec::with_capacity(node_count as usize);
        let mut created = 0u32;
        // First node: a fixed root at `origin` when no anchor; otherwise the anchor
        // itself is node 0 and we link node 1 to it.
        let start_fixed = anchor == 0;
        for i in 0..node_count {
            let d = spacing * i as f64;
            let pos_v = Vec3 {
                x: origin.x + dir.x * d,
                y: origin.y + dir.y * d,
                z: origin.z + dir.z * d,
            };
            let fixed = start_fixed && i == 0;
            let h = unsafe { spawn_node(world, pos_v, node_mass, node_radius, fixed) };
            if h == 0 {
                set_error(ERR_INVALID_ARGUMENT, "soft_chain_create: node spawn failed");
                break;
            }
            handles.push(h);
            created += 1;

            // Link to previous node (or anchor for the first real node).
            let prev = if i == 0 {
                if anchor != 0 { Some(anchor) } else { None }
            } else {
                Some(handles[i as usize - 1])
            };
            if let Some(prev_h) = prev {
                let ok =
                    unsafe { link_spring(world, prev_h, h, axis, stiffness, damping, spacing) };
                if ok == Bool::FALSE {
                    set_error(
                        ERR_INVALID_ARGUMENT,
                        "soft_chain_create: spring link failed",
                    );
                    break;
                }
            }
        }

        clear_error();
        created
    })
}

/// Read back the node handles of a soft chain that was just created.
///
/// Call [`soft_chain_create`] first; the chain's node handles are the last
/// `count` *dynamic* bodies, but to avoid ambiguity this helper snapshots the
/// *currently dynamic* bodies whose colliders are spheres of `node_radius`. For
/// simplicity it returns the handles of all dynamic bodies currently in the world
/// (callers typically create a fresh world per chain).
///
/// # Safety
/// `world` must be a valid world pointer; `out_handles` must point to writable
/// memory for `capacity` handles.
#[unsafe(no_mangle)]
pub extern "C" fn soft_chain_node_handles(
    world: *const WorldHandle,
    out_handles: *mut RigidBodyHandleRaw,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if out_handles.is_null() || capacity == 0 {
            return 0;
        }
        let out = unsafe { std::slice::from_raw_parts_mut(out_handles, capacity as usize) };
        let mut written = 0u32;
        for (h, body) in world.inner.bodies.iter() {
            if !body.is_dynamic() {
                continue;
            }
            if written as usize >= out.len() {
                break;
            }
            out[written as usize] = pack_rigid_body_handle(h);
            written += 1;
        }
        written
    })
}

// ── Phase 4: Minecraft voxel → soft-body + terrain-gravity coupling ──────────
//
// Phase 4 wires soft bodies into the Minecraft link-up chain:
// * `soft_body_voxel_build`: turns a `VoxelGrid` (a Minecraft chunk) into a
//   point-mass / spring soft body — one particle at the centre of every solid
//   block, and a spring between face-adjacent solid blocks (Phase 2 mass-spring
//   forces, via `SoftBody::add_spring`; free particles are integrated on their
//   own by `SoftBody::step`, bound particles go through the Phase 2
//   force_containers force routing). The soft body is inserted into
//   `world.inner.soft_bodies` (the Phase 0b hook-in point) and advanced by
//   `world_step`.
// * `soft_body_set_gravity`: sets the per-body constant acceleration of a soft
//   body (the terrain-gravity coupling hook). The caller samples
//   `terrain_gravity_acceleration` every step and writes it here, so the soft
//   body feels planetary / spherical gravity.
//
// Chunk destruction → soft-body update: the caller first edits the `VoxelGrid`
// and rebuilds the soft body (or later hooks up the Phase 2 edge deletion). This
// MVP provides the voxel→soft-body entry point; the destruction interlock simply
// rebuilds after the Minecraft side deletes the cell.
//
// Note: the `anvilkit` entity→SoftBody interlock (the third Phase 4 item)
// depends on the `anvilkit-bridge` feature, which currently has pre-existing
// compile errors under `--all-features`, so this MVP leaves out the anvilkit
// path; the voxel and terrain-gravity items can be verified independently,
// without anvilkit.

/// Build a mass-spring soft body from a `VoxelGrid` (Minecraft chunk).
///
/// One point-mass particle is placed at the center of every *solid* voxel
/// (`voxels[i] != 0`). Face-adjacent solid voxels are connected by a Hookean
/// spring with the given `stiffness`/`damping` and rest length equal to the
/// cell spacing along that axis. The resulting [`SoftBody`] is inserted into the
/// world's `soft_bodies` set and advanced by `world_step`.
///
/// # Parameters
/// * `voxels` — flat `size_x * size_y * size_z` array, indexing `x + size_x*(z +
///   size_z*y)`; non-zero = solid.
/// * `size_x/y/z` — grid dimensions (each > 0, product ≥ `voxels.len()`).
/// * `voxel_size` — world-space size of one cell edge (uniform; > 0).
/// * `origin` — world-space position of the (0,0,0) cell corner.
/// * `particle_mass` — mass of each solid-cell particle (> 0).
/// * `stiffness` / `damping` — spring coefficients (≥ 0).
/// * `pin_boundary` — when non-zero, particles whose cell touches the grid edge
///   are created pinned (`inv_mass = 0`), so the soft body is anchored to the
///   chunk boundary (useful for hanging terrain/structures from the world).
///
/// # Returns
/// The `SoftBodyId` (as `u32`) on success, or `0` on error (`ERR_*`).
///
/// # Safety
/// `world` must be a valid world pointer; `voxels` must point to `voxels_len`
/// readable bytes.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_voxel_build(
    world: *mut WorldHandle,
    voxels: *const u8,
    voxels_len: u32,
    size_x: u32,
    size_y: u32,
    size_z: u32,
    voxel_size: f64,
    origin: Vec3,
    particle_mass: f64,
    stiffness: f64,
    damping: f64,
    pin_boundary: Bool,
) -> u32 {
    ffi_guard(u32::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return u32::MAX;
        };
        if voxels.is_null()
            || voxels_len == 0
            || size_x == 0
            || size_y == 0
            || size_z == 0
            || !voxel_size.is_finite()
            || voxel_size <= 0.0
            || !particle_mass.is_finite()
            || particle_mass <= 0.0
            || !stiffness.is_finite()
            || stiffness < 0.0
            || !damping.is_finite()
            || damping < 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "soft_body_voxel_build: bad params");
            return u32::MAX;
        }
        let n = size_x as usize * size_y as usize * size_z as usize;
        if n > voxels_len as usize {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_voxel_build: grid exceeds voxels_len",
            );
            return u32::MAX;
        }
        let grid = unsafe { std::slice::from_raw_parts(voxels, voxels_len as usize) };

        let mut body = crate::rapier::soft_data::SoftBody::new(Vector::ZERO);
        // Map (x,y,z) -> particle index; only solid cells get a particle.
        let mut index: Vec<i64> = vec![-1; n];
        let mut count = 0u32;
        for y in 0..size_y as usize {
            for z in 0..size_z as usize {
                for x in 0..size_x as usize {
                    let gx = x as f64 * voxel_size;
                    let gy = y as f64 * voxel_size;
                    let gz = z as f64 * voxel_size;
                    let pos = Vec3 {
                        x: origin.x + gx + 0.5 * voxel_size,
                        y: origin.y + gy + 0.5 * voxel_size,
                        z: origin.z + gz + 0.5 * voxel_size,
                    };
                    let solid = grid[x + size_x as usize * (z + size_z as usize * y)] != 0;
                    if !solid {
                        continue;
                    }
                    let at_boundary = pin_boundary == Bool::TRUE
                        && (x == 0
                            || y == 0
                            || z == 0
                            || x + 1 == size_x as usize
                            || y + 1 == size_y as usize
                            || z + 1 == size_z as usize);
                    let idx = if at_boundary {
                        body.add_pinned(vec3_to_rapier(pos))
                    } else {
                        let i = body.add_particle(vec3_to_rapier(pos));
                        // set mass via inverse mass (1/m)
                        body.particles[i].inv_mass = 1.0 / particle_mass;
                        i
                    };
                    index[x + size_x as usize * (z + size_z as usize * y)] = idx as i64;
                    count += 1;
                }
            }
        }
        if count == 0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_voxel_build: no solid voxels",
            );
            return u32::MAX;
        }

        // Connect face-adjacent solid cells with springs (avoid double-linking by
        // only scanning +X, +Y, +Z neighbours).
        let sx = size_x as usize;
        let sz = size_z as usize;
        let at = |x: usize, y: usize, z: usize| x + sx * (z + sz * y);
        let neighbours = [(1, 0, 0), (0, 1, 0), (0, 0, 1)];
        for y in 0..size_y as usize {
            for z in 0..sz {
                for x in 0..sx {
                    let a = index[at(x, y, z)];
                    if a < 0 {
                        continue;
                    }
                    for (dx, dy, dz) in neighbours {
                        let nx = x + dx;
                        let ny = y + dy;
                        let nz = z + dz;
                        if nx >= sx || ny >= size_y as usize || nz >= sz {
                            continue;
                        }
                        let b = index[at(nx, ny, nz)];
                        if b < 0 {
                            continue;
                        }
                        body.add_spring(a as usize, b as usize, stiffness, damping);
                    }
                }
            }
        }

        clear_error();
        let id = world.inner.soft_bodies.insert(body);
        // Phase 5d: record the voxel→particle mapping so a later dig can resolve
        // which cell maps to which particle index (and rebuild after shifts).
        world.inner.voxel_soft_meta.insert(
            id.0,
            VoxelSoftMeta {
                sx,
                sy: size_y as usize,
                sz,
                origin,
                voxel_size,
                map: index.clone(),
            },
        );
        id.0
    })
}

/// Set the per-body constant acceleration (gravity) of a soft body.
///
/// This is the terrain-gravity coupling hook: the caller samples
/// `terrain_gravity_acceleration` per step and writes the resulting vector here,
/// so a soft body falls under planetary/spherical gravity instead of the world's
/// uniform `gravity`. Returns `Bool::TRUE` on success.
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_gravity(world: *mut WorldHandle, id: u32, gravity: Vec3) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !vec3_finite(gravity) {
            set_error(ERR_INVALID_ARGUMENT, "soft_body_set_gravity: bad gravity");
            return Bool::FALSE;
        }
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_set_gravity: unknown id");
            return Bool::FALSE;
        };
        body.gravity = vec3_to_rapier(gravity);
        clear_error();
        Bool::TRUE
    })
}

// ── Phase 7: wind / air-resistance + sleeping + diagnostics ───────────────
//
// Shared soft-body mechanisms:
//   * `SoftBody::apply_wind(accel, drag)` / `clear_wind()` —external force.
//   * `SoftBodySet::sleep/wake/is_sleeping` —coarse sleep state (skips step).
//   * `SoftBody::kinetic_energy()` / `total_volume()` —scalar diagnostics.

/// Phase 7: enable a uniform wind / air-resistance field on a soft body.
///
/// `accel` is a constant wind acceleration (`m/s²`) applied to every free
/// particle (like a sideways gravity); `drag` is a linear air-resistance
/// coefficient (`1/s`, `F_drag = -m·drag·v`). Both components must be finite.
///
/// # Returns
/// `Bool::TRUE` on success, `Bool::FALSE` on `ERR_*` (null world, bad id,
/// non-finite arguments).
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_apply_wind(
    world: *mut WorldHandle,
    id: u32,
    accel: Vec3,
    drag: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !vec3_finite(accel) || !drag.is_finite() {
            set_error(ERR_INVALID_ARGUMENT, "soft_body_apply_wind: bad accel/drag");
            return Bool::FALSE;
        }
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_apply_wind: unknown id");
            return Bool::FALSE;
        };
        body.apply_wind(vec3_to_rapier(accel), drag);
        clear_error();
        Bool::TRUE
    })
}

/// Phase 7: disable the wind field on a soft body (`None`).
///
/// # Returns
/// `Bool::TRUE` on success, `Bool::FALSE` on `ERR_*` (null world, bad id).
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_clear_wind(world: *mut WorldHandle, id: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_clear_wind: unknown id");
            return Bool::FALSE;
        };
        body.clear_wind();
        clear_error();
        Bool::TRUE
    })
}

// ── Phase 28: clear/disabling variants for the *set_* material toggles ──────
//
// The fork's `SoftBody` pairs every switchable material behaviour with a
// `clear_*` method (`clear_pressure` / `clear_self_collision` /
// `clear_cross_collision` / `clear_volume_conservation` / `clear_cohesion`), but
// only `clear_wind` used to be exported. This group fills in the remaining 5
// disabling variants: callers no longer have to set a parameter to "0/negative"
// and hope the feature turns off — they disable it explicitly, which keeps the
// tests and the interlock logic clearer.

/// Phase 28 — disable the internal pressure (equivalent to `pressure = None`;
/// the balloon deflates).
///
/// # Returns
/// `Bool::TRUE` on success; `Bool::FALSE` when `id` is unknown / world is null.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_clear_pressure(world: *mut WorldHandle, id: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_clear_pressure: unknown id");
            return Bool::FALSE;
        };
        sb.clear_pressure();
        clear_error();
        Bool::TRUE
    })
}

/// Phase 28 — disable self-collision (equivalent to `self_collision = None`, no
/// friction).
///
/// # Returns
/// `Bool::TRUE` on success; `Bool::FALSE` when `id` is unknown / world is null.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_clear_self_collision(world: *mut WorldHandle, id: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_clear_self_collision: unknown id");
            return Bool::FALSE;
        };
        sb.clear_self_collision();
        clear_error();
        Bool::TRUE
    })
}

/// Phase 28 — disable cross-body (soft-soft) collision (equivalent to
/// `cross_collision = None`, no friction).
///
/// # Returns
/// `Bool::TRUE` on success; `Bool::FALSE` when `id` is unknown / world is null.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_clear_cross_collision(world: *mut WorldHandle, id: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_clear_cross_collision: unknown id");
            return Bool::FALSE;
        };
        sb.clear_cross_collision();
        clear_error();
        Bool::TRUE
    })
}

/// Phase 28 — disable the volume-conservation constraint (equivalent to
/// `volume_conservation = None`; the blob may be compressed freely).
///
/// # Returns
/// `Bool::TRUE` on success; `Bool::FALSE` when `id` is unknown / world is null.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_clear_volume_conservation(world: *mut WorldHandle, id: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(
                ERR_NOT_FOUND,
                "soft_body_clear_volume_conservation: unknown id",
            );
            return Bool::FALSE;
        };
        sb.clear_volume_conservation();
        clear_error();
        Bool::TRUE
    })
}

/// # Phase 29 — enable tetrahedral corotated linear elasticity (rotation-invariant shape matching)
///
/// In every XPBD iteration, after the volume constraint, each tetrahedron is
/// projected towards the best rotation of its rest shape (polar-decomposition
/// shape matching), which provides rotation-invariant linear-elastic deviatoric
/// strain recovery. The rest shape is snapshotted from the current particle
/// positions at call time (enable it on an undeformed mesh).
/// `stiffness` is the per-iteration relaxation factor, taking values in `(0, 1]`.
///
/// # Returns
/// `Bool::TRUE` when enabled; `id` unknown / world is null / `stiffness` invalid
/// (non-finite, <=0, >1) → `Bool::FALSE`.
///
/// # Safety
/// `world` must be valid; `stiffness` must be finite and `0 < stiffness <= 1`.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_corotated(
    world: *mut WorldHandle,
    id: u32,
    stiffness: f64,
) -> Bool {
    // Shim (migration step 2): forwards to the generic property channel.
    //
    // The **signature, failure sentinel and error-code semantics of this entry
    // point do not change**; only the implementation became a one-line forward.
    // It is now the same code as
    // `soft_body_set_param(world, id, SOFT_PARAM_COROTATED, stiffness)`, so
    // "old and new are equivalent" turned from a test assertion into an
    // implementation fact.
    //
    // Validation (`0 < stiffness <= 1`) is still done by
    // `SoftBody::set_corotated` itself; the channel does not validate a second
    // time — otherwise the two paths could reach two different conclusions.
    //
    // The outer `ffi_guard` is kept: `verify_ffi_guard` requires every
    // `extern "C"` entry point to contain it directly instead of relying on a
    // guard inside the callee.
    ffi_guard(Bool::FALSE, || {
        soft_body_set_param(world, id, SOFT_PARAM_COROTATED, stiffness)
    })
}

/// # Phase 29 — disable corotated linear elasticity
///
/// Equivalent to `corotated = None`; the volume constraint and the other features
/// are unaffected.
///
/// # Returns
/// `Bool::TRUE` when disabled; `id` unknown / world is null → `Bool::FALSE`.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_clear_corotated(world: *mut WorldHandle, id: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_clear_corotated: unknown id");
            return Bool::FALSE;
        };
        sb.clear_corotated();
        clear_error();
        Bool::TRUE
    })
}

/// # Phase 30 — enable the Neo-Hookean logarithmic volume energy
///
/// In every XPBD iteration the tetrahedral volume constraint switches to the
/// non-linear residual `C = ln(V/V₀)` (with the lower bound 1e-6 on J to keep it
/// finite), compliance = `stiffness/dt²`. The logarithmic form makes the volume
/// resistance grow without bound under compression (physically correct
/// incompressibility) instead of the bounded push-back of the linear `V − V₀`.
/// Enabling it overrides the compliance of `volume_conservation`; disabling it
/// falls back to the linear volume constraint.
///
/// # Returns
/// `Bool::TRUE` when enabled; `id` unknown / world is null / `stiffness` invalid
/// (non-finite, negative) → `Bool::FALSE`.
///
/// # Safety
/// `world` must be valid; `stiffness` must be finite and non-negative.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_neo_hookean(
    world: *mut WorldHandle,
    id: u32,
    stiffness: f64,
) -> Bool {
    // Shim (migration step 2): forwards to the generic property channel. The
    // signature, the failure sentinel and the error codes are unchanged; range
    // validation is still done by the `soft_data` setter itself.
    //
    // The outer `ffi_guard` is kept: `verify_ffi_guard` requires every
    // `extern "C"` entry point to contain it directly instead of relying on a
    // guard inside the callee.
    ffi_guard(Bool::FALSE, || {
        soft_body_set_param(world, id, SOFT_PARAM_NEO_HOOKEAN, stiffness)
    })
}

/// # Phase 30 — disable the Neo-Hookean volume energy
///
/// Equivalent to `neo_hookean = None`; the volume constraint falls back to the
/// linear residual + the `volume_conservation` compliance.
///
/// # Returns
/// `Bool::TRUE` when disabled; `id` unknown / world is null → `Bool::FALSE`.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_clear_neo_hookean(world: *mut WorldHandle, id: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_clear_neo_hookean: unknown id");
            return Bool::FALSE;
        };
        sb.clear_neo_hookean();
        clear_error();
        Bool::TRUE
    })
}

/// Phase 31 — set the global active-strain activation factor of a soft body,
/// γ∈[0,1] (the "muscle contraction" level).
///
/// The effective rest length of every spring / distance constraint becomes
/// `rest * (1 - γ)`; a positive value actively pulls both ends together.
/// Non-finite values are ignored (no-op). `0` is the passive baseline.
///
/// # Returns
/// `Bool::TRUE` always succeeds (except that an unknown `id` or a null world
/// returns `Bool::FALSE`).
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_activation(world: *mut WorldHandle, id: u32, gamma: f64) -> Bool {
    // Shim (migration step 2): forwards to the generic property channel. The
    // signature, the failure sentinel and the error codes are unchanged; range
    // validation is still done by the `soft_data` setter itself.
    //
    // The outer `ffi_guard` is kept: `verify_ffi_guard` requires every
    // `extern "C"` entry point to contain it directly instead of relying on a
    // guard inside the callee.
    ffi_guard(Bool::FALSE, || {
        soft_body_set_param(world, id, SOFT_PARAM_ACTIVATION, gamma)
    })
}

/// Phase 31 — set the active-strain activation factor of a single spring
/// (by the index returned by `add_spring`).
///
/// An out-of-range / non-finite `activation`, or one outside [0,1], is rejected
/// and returns `Bool::FALSE`.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_spring_activation(
    world: *mut WorldHandle,
    id: u32,
    index: u32,
    activation: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_set_spring_activation: unknown id");
            return Bool::FALSE;
        };
        if sb.set_spring_activation(index as usize, activation) {
            clear_error();
            Bool::TRUE
        } else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_spring_activation: bad index/value",
            );
            Bool::FALSE
        }
    })
}

/// Phase 31 — set the active-strain activation factor of a single distance
/// constraint (by the index returned by `add_distance_constraint`).
///
/// An out-of-range / non-finite `activation`, or one outside [0,1], is rejected
/// and returns `Bool::FALSE`.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_distance_constraint_activation(
    world: *mut WorldHandle,
    id: u32,
    index: u32,
    activation: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(
                ERR_NOT_FOUND,
                "soft_body_set_distance_constraint_activation: unknown id",
            );
            return Bool::FALSE;
        };
        if sb.set_distance_constraint_activation(index as usize, activation) {
            clear_error();
            Bool::TRUE
        } else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_distance_constraint_activation: bad index/value",
            );
            Bool::FALSE
        }
    })
}

/// Phase 32 — set the muscle fibre direction `dir = (dx, dy, dz)` of a single
/// distance constraint (by the index returned by `add_distance_constraint`). A
/// non-zero vector is normalised and used as the active contraction direction
/// (anisotropic actuation); an all-zero vector clears the fibre (falling back to
/// contraction along the edge). `Bool::FALSE` means `id` unknown / index out of
/// range / vector non-finite.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_fibre_direction(
    world: *mut WorldHandle,
    id: u32,
    index: u32,
    dx: f64,
    dy: f64,
    dz: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_set_fibre_direction: unknown id");
            return Bool::FALSE;
        };
        let dir = Vector {
            x: dx,
            y: dy,
            z: dz,
        };
        if sb.set_fibre_direction(index as usize, dir) {
            clear_error();
            Bool::TRUE
        } else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_fibre_direction: bad index/value",
            );
            Bool::FALSE
        }
    })
}

/// Phase 32 — set the muscle fibre direction of a single spring (by the index
/// returned by `add_spring`); semantics as in
/// `soft_body_set_fibre_direction`. `Bool::FALSE` means `id` unknown / index out
/// of range / vector non-finite.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_spring_fibre_direction(
    world: *mut WorldHandle,
    id: u32,
    index: u32,
    dx: f64,
    dy: f64,
    dz: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(
                ERR_NOT_FOUND,
                "soft_body_set_spring_fibre_direction: unknown id",
            );
            return Bool::FALSE;
        };
        let dir = Vector {
            x: dx,
            y: dy,
            z: dz,
        };
        if sb.set_spring_fibre_direction(index as usize, dir) {
            clear_error();
            Bool::TRUE
        } else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_spring_fibre_direction: bad index/value",
            );
            Bool::FALSE
        }
    })
}

/// Phase 28 — disable cohesion / tearable glue (equivalent to `cohesion = None`;
/// bodies no longer stick to each other).
///
/// # Returns
/// `Bool::TRUE` on success; `Bool::FALSE` when `id` is unknown / world is null.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_clear_cohesion(world: *mut WorldHandle, id: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_clear_cohesion: unknown id");
            return Bool::FALSE;
        };
        sb.clear_cohesion();
        clear_error();
        Bool::TRUE
    })
}

/// Selects the soft-body solver backend for this world.
///
/// `mode` is `0` for the fork's historical integrator and `1` for rapier v0.36's
/// official `SoftBody`. Only the official backend is currently integrated into
/// `world_step`; mode 0 returns `ERR_UNSUPPORTED` rather than claiming to switch
/// to a solver that is not run by the world pipeline.
///
/// # Returns
/// `Bool::TRUE` on success, `Bool::FALSE` on `ERR_*` (null world, unknown mode).
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_backend(world: *mut WorldHandle, mode: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_set_backend: world is null");
            return Bool::FALSE;
        };
        let Some(backend) = crate::rapier::soft_upstream::SoftBodyBackend::from_ffi(mode) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_backend: mode must be 0 (fork) or 1 (upstream)",
            );
            return Bool::FALSE;
        };
        if backend == crate::rapier::soft_upstream::SoftBodyBackend::Fork {
            set_error(
                ERR_UNSUPPORTED,
                "soft_body_set_backend: fork backend is not integrated into world_step",
            );
            return Bool::FALSE;
        }
        world.inner.soft_backend = backend;
        clear_error();
        Bool::TRUE
    })
}

/// Phase 7: mark a soft body as sleeping (no further integration until woken).
///
/// # Returns
/// `Bool::TRUE` if the body existed and was put to sleep, `Bool::FALSE` on
/// `ERR_*` (null world, bad id).
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_sleep(world: *mut WorldHandle, id: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        if !world.inner.soft_bodies.sleep(sid) {
            set_error(ERR_NOT_FOUND, "soft_body_sleep: unknown id");
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Phase 7: wake a sleeping soft body (resume integration).
///
/// # Returns
/// `Bool::TRUE` if the body existed and was woken, `Bool::FALSE` on `ERR_*`
/// (null world, bad id).
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_wake(world: *mut WorldHandle, id: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        if !world.inner.soft_bodies.wake(sid) {
            set_error(ERR_NOT_FOUND, "soft_body_wake: unknown id");
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Phase 7: whether a soft body is currently sleeping.
///
/// # Returns
/// `Bool::TRUE` if sleeping, `Bool::FALSE` if awake or the id is unknown /
/// world is null (and `ERR_*` is set).
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_is_sleeping(world: *const WorldHandle, id: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        if world.inner.soft_bodies.get(sid).is_none() {
            set_error(ERR_NOT_FOUND, "soft_body_is_sleeping: unknown id");
            return Bool::FALSE;
        }
        // `is_sleeping` returns false for unknown ids too; we already checked.
        clear_error();
        Bool::from(world.inner.soft_bodies.is_sleeping(sid))
    })
}

/// Phase 7: total kinetic energy of a soft body's free particles (`½·m·|v|²`).
///
/// # Returns
/// The kinetic energy (finite), or `0.0` with `ERR_*` set on null world / bad id.
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_kinetic_energy(world: *const WorldHandle, id: u32) -> f64 {
    ffi_guard(0.0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0.0;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_kinetic_energy: unknown id");
            return 0.0;
        };
        clear_error();
        body.kinetic_energy()
    })
}

/// Phase 7: normalized total volume of a soft body's tetrahedra
/// (sum of `|V|/|V_rest|`, so a unit-scaled, deformation-sensitive scalar).
/// For bodies with no tetrahedra this is `0.0`.
///
/// # Returns
/// The normalized volume (finite), or `0.0` with `ERR_*` set on null world /
/// bad id.
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_total_volume(world: *const WorldHandle, id: u32) -> f64 {
    ffi_guard(0.0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0.0;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_total_volume: unknown id");
            return 0.0;
        };
        clear_error();
        body.total_volume()
    })
}

/// # Phase 8 — anchor any soft-body particle to a rigid body
///
/// Binds particle number `particle` of soft body `id` to rigid body `body` so it
/// follows that body's translation/rotation rigidly. `attach_point` is the world
/// position of the bind point (usually the particle's current position); the
/// function converts it to body-local coordinates internally, so it does not
/// drift while following the body. After binding, the particle stops integrating
/// locally and its spring/damping forces are routed into the body's
/// `force_containers` by `SoftBodySet::write_spring_forces` (the soft body drags
/// the rigid body).
///
/// # Returns
/// `Bool::TRUE` on success; `Bool::FALSE` when `particle` is out of range /
/// `body` does not exist / world is null.
///
/// # Safety
/// `world` must be valid; every component of `attach_point` must be finite.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_attach_particle(
    world: *mut WorldHandle,
    id: u32,
    particle: u32,
    body: RigidBodyHandleRaw,
    attach_point: Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !vec3_finite(attach_point) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_attach_particle: non-finite point",
            );
            return Bool::FALSE;
        }
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_attach_particle: unknown id");
            return Bool::FALSE;
        };
        let rbh = unpack_rigid_body_handle(body);
        if world.inner.bodies.get(rbh).is_none() {
            set_error(ERR_NOT_FOUND, "soft_body_attach_particle: unknown body");
            return Bool::FALSE;
        }
        let pt = vec3_to_rapier(attach_point);
        match sb.attach_particle(particle as usize, rbh, pt, &world.inner.bodies) {
            true => {
                clear_error();
                Bool::TRUE
            }
            false => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_body_attach_particle: particle out of range",
                );
                Bool::FALSE
            }
        }
    })
}

/// # Phase 8 — release a particle from its rigid-body anchor
///
/// Unbinds particle number `particle` of soft body `id` from any bound rigid body
/// and restores it as a free (locally integrated) particle. An already free
/// particle counts as success (idempotent).
///
/// # Returns
/// `Bool::TRUE` on success (including already free); `Bool::FALSE` when
/// `particle` is out of range / world is null.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_detach_particle(
    world: *mut WorldHandle,
    id: u32,
    particle: u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_detach_particle: unknown id");
            return Bool::FALSE;
        };
        match sb.detach_particle(particle as usize) {
            true => {
                clear_error();
                Bool::TRUE
            }
            false => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_body_detach_particle: particle out of range",
                );
                Bool::FALSE
            }
        }
    })
}

/// # Phase 9 — set the tear threshold (strain threshold)
///
/// Sets the tear threshold of soft body `id` to `strain_to_break` (strain =
/// `(|len| − rest)/rest`, i.e. the stretch relative to the rest length). At the
/// beginning of every `step`, any **structural edge** (XPBD distance constraint
/// or MassSpring spring) whose strain exceeds the threshold is removed; triangle
/// faces that lose any structural edge are deleted as well, so a torn cloth stops
/// rendering the broken faces.
///
/// - `enabled != 0` and `strain_to_break > 0`: tearing on (threshold =
///   `strain_to_break`).
/// - `enabled == 0`: tearing off (equivalent to `tear_strain = None`, the
///   default).
/// - `strain_to_break <= 0`: treated as invalid, tearing off (so that nothing is
///   torn apart on the very first step).
///
/// # Returns
/// `Bool::TRUE` on success (including disabling); `Bool::FALSE` when `id` is
/// unknown / world is null.
///
/// # Safety
/// `world` must be valid; `strain_to_break` must be finite.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_tear_strain(
    world: *mut WorldHandle,
    id: u32,
    strain_to_break: f64,
    enabled: u8,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !strain_to_break.is_finite() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_tear_strain: non-finite threshold",
            );
            return Bool::FALSE;
        }
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_set_tear_strain: unknown id");
            return Bool::FALSE;
        };
        let strain = if enabled != 0 && strain_to_break > 0.0 {
            Some(strain_to_break)
        } else {
            None
        };
        sb.set_tear_strain(strain);
        clear_error();
        Bool::TRUE
    })
}

/// # Phase 27 — set the fracture-mechanics tear criterion (axial stress threshold)
///
/// Sets the tear criterion of soft body `id` to `Stress(threshold)`: any
/// structural edge (XPBD distance constraint or MassSpring spring) breaks when its
/// axial force `|k·(len − rest)|` exceeds `threshold`. `k` = the spring stiffness,
/// or `1/(compliance + ε)` for an XPBD distance constraint.
/// `enabled == 0` or `threshold <= 0` disables tearing (equivalent to
/// `tear = None`).
///
/// # Returns
/// `Bool::TRUE` on success (including disabling); `Bool::FALSE` when `id` is
/// unknown / world is null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_tear_stress(
    world: *mut WorldHandle,
    id: u32,
    stress_to_break: f64,
    enabled: u8,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !stress_to_break.is_finite() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_tear_stress: non-finite threshold",
            );
            return Bool::FALSE;
        }
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_set_tear_stress: unknown id");
            return Bool::FALSE;
        };
        let stress = if enabled != 0 && stress_to_break > 0.0 {
            Some(stress_to_break)
        } else {
            None
        };
        sb.set_tear_stress(stress);
        clear_error();
        Bool::TRUE
    })
}

/// # Phase 27 — set the fracture-mechanics tear criterion (strain energy / fracture toughness threshold)
///
/// Sets the tear criterion of soft body `id` to `Energy(threshold)`: any
/// structural edge breaks when its elastic strain energy `½·k·(len − rest)²`
/// exceeds `threshold` (a proxy for the critical fracture energy release rate).
/// `enabled == 0` or `threshold <= 0` disables tearing (equivalent to
/// `tear = None`).
///
/// # Returns
/// `Bool::TRUE` on success (including disabling); `Bool::FALSE` when `id` is
/// unknown / world is null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_tear_energy(
    world: *mut WorldHandle,
    id: u32,
    energy_to_break: f64,
    enabled: u8,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !energy_to_break.is_finite() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_tear_energy: non-finite threshold",
            );
            return Bool::FALSE;
        }
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_set_tear_energy: unknown id");
            return Bool::FALSE;
        };
        let energy = if enabled != 0 && energy_to_break > 0.0 {
            Some(energy_to_break)
        } else {
            None
        };
        sb.set_tear_energy(energy);
        clear_error();
        Bool::TRUE
    })
}

/// # Phase 27 — set the body-level orthotropic stiffness axes
///
/// With `anisotropy != 0` and finite `x,y,z >= 0`, direction-dependent stiffness
/// is enabled: the effective XPBD compliance of each edge becomes
/// `base / (nᵀ·diag(x,y,z)·n)` (n is the unit edge direction), so edges aligned
/// with the x axis get stiffer when `x > 1`. Passing `enabled == 0` or
/// `x=y=z=0` disables it (every edge stays isotropic).
///
/// # Returns
/// `Bool::TRUE` on success (including disabling); `Bool::FALSE` when `world` is
/// null / the vector contains a non-finite value / it contains a negative
/// component.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_anisotropy(
    world: *mut WorldHandle,
    id: u32,
    x: f64,
    y: f64,
    z: f64,
    enabled: u8,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_anisotropy: non-finite component",
            );
            return Bool::FALSE;
        }
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_set_anisotropy: unknown id");
            return Bool::FALSE;
        };
        let axes = if enabled != 0 && x >= 0.0 && y >= 0.0 && z >= 0.0 && (x + y + z) > 0.0 {
            Some(rapier3d::math::Vector::new(x, y, z))
        } else {
            None
        };
        sb.set_anisotropy(axes);
        clear_error();
        Bool::TRUE
    })
}

/// # Phase 27 — set the viscoelastic (rate-dependent) constitutive law
///
/// With `enabled != 0` and `rate_coefficient >= 0`: Kelvin-Voigt-style strain-rate
/// hardening is enabled — the effective stiffness is
/// `k_eff = k·(1 + rate_coefficient·|d(strain)/dt|)`, so fast-stretched edges are
/// stiffer than slowly stretched ones (polymer / viscoelastic behaviour).
/// `enabled == 0` or invalid parameters disable it (pure elasticity).
///
/// # Returns
/// `Bool::TRUE` on success (including disabling); invalid parameters return
/// `Bool::FALSE`.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_viscoelastic(
    world: *mut WorldHandle,
    id: u32,
    rate_coefficient: f64,
    enabled: u8,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !rate_coefficient.is_finite() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_viscoelastic: non-finite coefficient",
            );
            return Bool::FALSE;
        }
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_set_viscoelastic: unknown id");
            return Bool::FALSE;
        };
        let ok = if enabled != 0 && rate_coefficient >= 0.0 {
            sb.set_viscoelastic(Some(crate::rapier::soft_data::ViscoelasticParams {
                rate_coefficient,
            }))
        } else {
            sb.set_viscoelastic(None)
        };
        if !ok {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_viscoelastic: invalid coefficient",
            );
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}

/// # Phase 27 — set a uniform temperature field (thermal expansion + temperature-dependent modulus)
///
/// With `enabled != 0` and finite parameters satisfying
/// `stiffness_temp_coeff·|temp−ambient| < 1`, the temperature field is enabled —
/// the rest length of every edge grows as `rest·(1 + expansion·ΔT)` and the
/// stiffness softens as `k·(1 − stiffness_temp_coeff·ΔT)`. Disabling
/// (`enabled == 0` or invalid) returns to isothermal behaviour.
///
/// # Returns
/// `Bool::TRUE` on success (including disabling); invalid parameters return
/// `Bool::FALSE`.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_thermal(
    world: *mut WorldHandle,
    id: u32,
    temp: f64,
    ambient: f64,
    expansion: f64,
    stiffness_temp_coeff: f64,
    enabled: u8,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !temp.is_finite()
            || !ambient.is_finite()
            || !expansion.is_finite()
            || !stiffness_temp_coeff.is_finite()
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_thermal: non-finite parameter",
            );
            return Bool::FALSE;
        }
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_set_thermal: unknown id");
            return Bool::FALSE;
        };
        let ok = if enabled != 0 {
            sb.set_thermal(Some(crate::rapier::soft_data::ThermalParams {
                temp,
                ambient,
                expansion,
                stiffness_temp_coeff,
            }))
        } else {
            sb.set_thermal(None)
        };
        if !ok {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_thermal: invalid thermal params",
            );
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}

/// # Phase 10 — set the plasticity parameters (permanent deformation / plasticine / memory foam)
///
/// Sets the plasticity of soft body `id` to
/// `PlasticityParams { yield_strain, creep }`:
/// - When the elastic strain magnitude `|(|len| − rest)/rest|` of any structural
///   edge (XPBD distance constraint or MassSpring spring) exceeds `yield_strain`,
///   each step moves rest_length towards the current length by `creep` (clamped to
///   `[0,1]`), so the deformation is permanently "frozen" instead of springing
///   back.
/// - `enabled != 0` and `yield_strain > 0`: plasticity on (threshold=yield_strain,
///   rate=creep).
/// - `enabled == 0`: plasticity off (equivalent to `plasticity = None`, i.e.
///   fully elastic, the default).
/// - `yield_strain <= 0` or `creep <= 0`: treated as invalid, plasticity off.
///
/// # Returns
/// `Bool::TRUE` on success (including disabling); `Bool::FALSE` when `id` is
/// unknown / world is null.
///
/// # Safety
/// `world` must be valid; `yield_strain` / `creep` must be finite.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_plasticity(
    world: *mut WorldHandle,
    id: u32,
    yield_strain: f64,
    creep: f64,
    enabled: u8,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !yield_strain.is_finite() || !creep.is_finite() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_plasticity: non-finite parameter",
            );
            return Bool::FALSE;
        }
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_set_plasticity: unknown id");
            return Bool::FALSE;
        };
        let params = if enabled != 0 && yield_strain > 0.0 {
            Some(crate::rapier::soft_data::PlasticityParams {
                yield_strain,
                creep,
            })
        } else {
            None
        };
        sb.set_plasticity(params);
        clear_error();
        Bool::TRUE
    })
}

// ── Phase 28: manual-trigger behavior FFI (no new fork mechanics) ───────────
//
// The fork's `SoftBody` runs both the plasticity projection `apply_plasticity` and
// `tear` inside step, driven by the configuration; but the outside world
// (especially tests / interlock loops) sometimes needs "run it once right now"
// without advancing a time step. This group exposes two manual-trigger entry
// points plus one spring-force read-back entry point, all of which merely wrap
// existing methods — zero fork changes.

/// Phase 28 — trigger one plasticity projection manually (freeze the rest_length of
/// structural edges beyond `yield_strain` towards their current length by `creep`).
/// Plasticity normally applies automatically inside `step`; this FFI lets the caller
/// "set the shape" immediately without advancing a time step (for example, bake a
/// permanent deformation right after a single Minecraft block edit). It requires a
/// `PlasticityParams` configured through `soft_body_set_plasticity`, otherwise it
/// is a no-op.
///
/// # Returns
/// `Bool::TRUE` when triggered; `Bool::FALSE` when `id` is unknown / world is null.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_apply_plasticity(world: *mut WorldHandle, id: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_apply_plasticity: unknown id");
            return Bool::FALSE;
        };
        sb.apply_plasticity();
        clear_error();
        Bool::TRUE
    })
}

/// Phase 28 — trigger one tear pass manually: immediately discard every structural
/// edge that exceeds the `tear` threshold (strain / axial stress / strain energy,
/// as configured through `soft_body_set_tear_*`), deleting along with it the
/// triangle faces that lose their edge support. Tearing normally happens at the top
/// of `step`; this FFI lets the caller tear right away while "not advancing a time
/// step" (for example, loading a pre-torn state in one shot, or showing the fracture
/// at any moment inside an interlock loop). With no `tear` threshold configured it
/// is a no-op (returning `Bool::TRUE`).
///
/// # Returns
/// `Bool::TRUE` when triggered (including the no-op); `Bool::FALSE` when `id` is
/// unknown / world is null.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_tear_now(world: *mut WorldHandle, id: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_tear_now: unknown id");
            return Bool::FALSE;
        };
        sb.tear();
        clear_error();
        Bool::TRUE
    })
}

/// Phase 28 — read back the accumulated spring/damping force of every particle (for
/// debugging / visualisation). `out_forces` points to a writable buffer of
/// `capacity` `Vec3`s; entry `i` is the net force on particle `i` (computed from
/// `spring_damping_forces`). A buffer that is too small is truncated (never
/// out-of-bounds); the real particle count is returned (independent of capacity).
/// A null `out_forces` or `capacity == 0` only returns the count, writing nothing.
///
/// # Safety
/// `world` must be valid; `out_forces` (if non-null) must point to at least
/// `capacity` `Vec3`s.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_read_spring_forces(
    world: *const WorldHandle,
    id: u32,
    out_forces: *mut Vec3,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        let sid = SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_read_spring_forces: unknown id");
            return 0;
        };
        let forces = sb.spring_damping_forces();
        if !out_forces.is_null() && capacity > 0 {
            let out = unsafe { std::slice::from_raw_parts_mut(out_forces, capacity as usize) };
            let n = forces.len().min(out.len());
            for (i, f) in forces.iter().take(n).enumerate() {
                out[i] = vec3_from_rapier(*f);
            }
        }
        clear_error();
        forces.len() as u32
    })
}

/// # Phase 11 — set the internal pressure (inflation / balloon model)
///
/// Sets the internal pressure of soft body `id` to `pressure` (force/area). Every
/// step, in `compute_forces` (MassSpring) and `step_xpbd` (the predict step), an
/// outward push `F = pressure · area` is applied along the face normal of every
/// free particle of each **closed triangle mesh**, inflating the closed shell.
/// `pressure > 0` enables it; `pressure <= 0` counts as disabled (equivalent to
/// `pressure = None`, the default).
///
/// It is a pure external force, structurally the same as the wind field; it
/// introduces no new solver mechanics. `self.triangles` must form a closed manifold
/// to behave like a real balloon; an open sheet bulges along the single-face normal.
///
/// # Returns
/// `Bool::TRUE` on success; `Bool::FALSE` when `id` is unknown / world is null.
///
/// # Safety
/// `world` must be valid; `pressure` must be finite.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_pressure(world: *mut WorldHandle, id: u32, pressure: f64) -> Bool {
    // Shim (migration step 2): forwards to the generic property channel. The
    // signature, the failure sentinel and the error codes are unchanged; range
    // validation is still done by the `soft_data` setter itself.
    //
    // The outer `ffi_guard` is kept: `verify_ffi_guard` requires every
    // `extern "C"` entry point to contain it directly instead of relying on a
    // guard inside the callee.
    ffi_guard(Bool::FALSE, || {
        soft_body_set_param(world, id, SOFT_PARAM_PRESSURE, pressure)
    })
}

/// # Phase 12 — enable/disable soft-body self-collision
///
/// Sets the self-collision of soft body `id` to `radius` (the particle sphere
/// radius) + `stiffness` (the XPBD repulsion-constraint compliance, `0` = hard).
/// During every step's solve, any two free particles whose centre distance is
/// `< 2*radius` are pushed apart along the connecting line (each treated as a
/// sphere of that radius), but **direct structural neighbours** (particle pairs
/// already joined by a distance_constraint edge) are excluded so they are not
/// misreported as colliding. A uniform spatial hash does the broad phase and the
/// projection runs per iteration inside both the MassSpring and the XPBD paths —
/// pure position constraints, no new solver mechanics. Invalid parameters
/// (`radius <= 0` / `stiffness < 0` / non-finite) return `Bool::FALSE` and do not
/// enable it.
///
/// # Returns
/// `Bool::TRUE` when enabled; `id` unknown / world is null / invalid parameters →
/// `Bool::FALSE`.
///
/// # Safety
/// `world` must be valid; `radius` / `stiffness` must be finite.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_self_collision(
    world: *mut WorldHandle,
    id: u32,
    radius: f64,
    stiffness: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !radius.is_finite() || !stiffness.is_finite() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_self_collision: non-finite radius/stiffness",
            );
            return Bool::FALSE;
        }
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_set_self_collision: unknown id");
            return Bool::FALSE;
        };
        // set_self_collision rejects bad params (returns false). A valid-id rejection
        // is a parameter error -> report FALSE (mirrors soft_body_set_pressure /
        // soft_body_set_plasticity convention for invalid arguments).
        let ok = sb.set_self_collision(radius, stiffness);
        if !ok {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_self_collision: radius<=0 or stiffness<0",
            );
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}

/// # Phase 13 — change a single spring's stiffness at runtime
///
/// Changes the stiffness (Hookean `k`) of the spring at index `index` (returned by
/// `soft_body_add_spring`) in soft body `id` to `stiffness`. It is meant for
/// tuning material heterogeneity in place after construction (for example making
/// the "bone" springs stiff and the "tendon" ones soft) without rebuilding the
/// topology. `stiffness < 0` or non-finite → returns `Bool::FALSE` and changes
/// nothing.
///
/// # Returns
/// `Bool::TRUE` when modified; `id` unknown / `index` out of range / world is null
/// / invalid parameters → `Bool::FALSE`.
///
/// # Safety
/// `world` must be valid; `stiffness` must be finite and non-negative.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_spring_stiffness(
    world: *mut WorldHandle,
    id: u32,
    index: u32,
    stiffness: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_set_spring_stiffness: unknown id");
            return Bool::FALSE;
        };
        if sb.set_spring_stiffness(index as usize, stiffness) {
            clear_error();
            Bool::TRUE
        } else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_spring_stiffness: bad index or negative/non-finite stiffness",
            );
            Bool::FALSE
        }
    })
}

/// # Phase 13 — change a single XPBD distance constraint's compliance at runtime
///
/// Changes the XPBD distance-constraint compliance (compliance α) of the constraint
/// at index `index` (returned by `soft_body_add_distance_constraint`) in soft body
/// `id` to `compliance`. The XPBD solver reads each constraint's own compliance
/// (see `step_xpbd`), so different edges can have different stiffnesses.
/// `compliance < 0` or non-finite → returns `Bool::FALSE` and changes nothing.
///
/// # Returns
/// `Bool::TRUE` when modified; `id` unknown / `index` out of range / world is null
/// / invalid parameters → `Bool::FALSE`.
///
/// # Safety
/// `world` must be valid; `compliance` must be finite and non-negative.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_distance_constraint_compliance(
    world: *mut WorldHandle,
    id: u32,
    index: u32,
    compliance: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(
                ERR_NOT_FOUND,
                "soft_body_set_distance_constraint_compliance: unknown id",
            );
            return Bool::FALSE;
        };
        if sb.set_distance_constraint_compliance(index as usize, compliance) {
            clear_error();
            Bool::TRUE
        } else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_distance_constraint_compliance: bad index or negative/non-finite compliance",
            );
            Bool::FALSE
        }
    })
}

/// # Phase 19 — set the "compression" compliance of one distance constraint (anisotropic compliance)
///
/// Sets the **compression** XPBD compliance `α_c` of distance constraint `index` in
/// soft body `id` to `compression`. That constraint originally had a single
/// `compliance` (shared by stretching and compression, i.e. isotropic). This
/// function lets it use the `compression` compliance independently when
/// **compressed** (`len < rest`, squeezed shorter) — a cloth/foam can then "resist
/// stretching but fold easily", which is standard anisotropic XPBD behaviour. The
/// `stretch` compliance is still controlled by
/// `soft_body_set_distance_constraint_compliance`; making the two equal returns to
/// isotropic behaviour. The solver picks the matching compliance per iteration from
/// the sign of the current strain. Invalid parameters (`index` out of range /
/// `compression` negative or non-finite) return `Bool::FALSE`.
///
/// # Returns
/// `Bool::TRUE` on success; `id` unknown / constraint `index` out of range /
/// invalid parameters → `Bool::FALSE`.
///
/// # Safety
/// `world` must be valid; `index` must be in `[0, constraint count)`;
/// `compression >= 0` and finite.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_distance_constraint_compression(
    world: *mut WorldHandle,
    id: u32,
    index: u32,
    compression: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(
                ERR_NOT_FOUND,
                "soft_body_set_distance_constraint_compression: unknown id",
            );
            return Bool::FALSE;
        };
        if sb.set_distance_constraint_compression(index as usize, compression) {
            clear_error();
            Bool::TRUE
        } else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_distance_constraint_compression: bad index or negative/non-finite compression",
            );
            Bool::FALSE
        }
    })
}

/// # Phase 14 — enable/disable soft-soft collision between soft bodies (soft-soft / cross-body)
///
/// Sets the soft-soft collision of soft body `id` to `radius` (the particle sphere
/// radius) + `stiffness` (the XPBD repulsion-constraint compliance, `0` = hard).
/// After the world-level step finishes, for any two soft bodies that **both** have
/// soft-soft collision enabled, free particles whose centre distance is
/// `< 2·min(ra,rb)` are pushed apart along the connecting line (each treated as a
/// sphere of that radius). It reuses the Phase 12 spatial hash + XPBD projection
/// primitives but walks soft-body pairs at the world level. Only inter-body pairs
/// are resolved (self-collision inside one body is Phase 12's job). Invalid
/// parameters (`radius <= 0` / `stiffness < 0` / non-finite) return `Bool::FALSE`
/// and do not enable it.
///
/// # Returns
/// `Bool::TRUE` when enabled; `id` unknown / world is null / invalid parameters →
/// `Bool::FALSE`.
///
/// # Safety
/// `world` must be valid; `radius` / `stiffness` must be finite.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_cross_collision(
    world: *mut WorldHandle,
    id: u32,
    radius: f64,
    stiffness: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !radius.is_finite() || !stiffness.is_finite() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_cross_collision: non-finite radius/stiffness",
            );
            return Bool::FALSE;
        }
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_set_cross_collision: unknown id");
            return Bool::FALSE;
        };
        if sb.set_cross_collision(radius, stiffness) {
            clear_error();
            Bool::TRUE
        } else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_cross_collision: radius<=0 or stiffness<0",
            );
            Bool::FALSE
        }
    })
}

/// # Phase 20 — set the self-collision contact friction coefficient μ (0 ≤ μ ≤ 1)
///
/// Self-collision must first be enabled with `soft_body_set_self_collision`. μ
/// controls what fraction of the tangential relative velocity at a contact is
/// damped (μ=0 no friction, μ=1 completely removes tangential sliding,
/// Coulomb-style). Invalid parameters (non-finite / out of range / self-collision
/// not enabled) return `Bool::FALSE` and change no state.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_self_collision_friction(
    world: *mut WorldHandle,
    id: u32,
    mu: f64,
) -> Bool {
    // Shim (migration step 2): forwards to the generic property channel. The
    // signature, the failure sentinel and the error codes are unchanged; range
    // validation is still done by the `soft_data` setter itself.
    //
    // The outer `ffi_guard` is kept: `verify_ffi_guard` requires every
    // `extern "C"` entry point to contain it directly instead of relying on a
    // guard inside the callee.
    ffi_guard(Bool::FALSE, || {
        soft_body_set_param(world, id, SOFT_PARAM_SELF_COLLISION_FRICTION, mu)
    })
}

/// # Phase 20 — set the soft-soft (cross-body) contact friction coefficient μ (0 ≤ μ ≤ 1)
///
/// Cross-body collision must first be enabled with
/// `soft_body_set_cross_collision`. Semantics match self-collision friction: it
/// damps the tangential relative velocity at a contact. The effective μ is
/// `min(μ_a, μ_b)` of the two bodies (if either body is frictionless, the contact
/// is frictionless). Invalid parameters return `Bool::FALSE`.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_cross_collision_friction(
    world: *mut WorldHandle,
    id: u32,
    mu: f64,
) -> Bool {
    // Shim (migration step 2): forwards to the generic property channel. The
    // signature, the failure sentinel and the error codes are unchanged; range
    // validation is still done by the `soft_data` setter itself.
    //
    // The outer `ffi_guard` is kept: `verify_ffi_guard` requires every
    // `extern "C"` entry point to contain it directly instead of relying on a
    // guard inside the callee.
    ffi_guard(Bool::FALSE, || {
        soft_body_set_param(world, id, SOFT_PARAM_CROSS_COLLISION_FRICTION, mu)
    })
}

/// # Phase 16 — enable/disable the volume-conservation constraint (separate compliance, decoupled from the distance solver)
///
/// Sets the tetrahedral volume-constraint compliance of soft body `id` to
/// `compliance` (`0` = hard / incompressible). Once enabled, each tetrahedral
/// volume constraint inside `step_xpbd` is solved with `α̃ = compliance / dt²` —
/// independent of the distance solver's compliance, so edges can be very soft
/// while the volume stays hard (an incompressible blob). It is orthogonal to the
/// Phase 11 pressure: pressure is an outward inflating force, whereas this
/// constraint pulls the total volume back to its rest value. After disabling
/// (`clear`) the volume constraint falls back to the global solver compliance.
///
/// # Returns
/// `Bool::TRUE` when enabled; `id` unknown / world is null / invalid parameters →
/// `Bool::FALSE`.
///
/// # Safety
/// `world` must be valid; `compliance` must be finite and non-negative.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_volume_conservation(
    world: *mut WorldHandle,
    id: u32,
    compliance: f64,
) -> Bool {
    // Shim (migration step 2): forwards to the generic property channel. The
    // signature, the failure sentinel and the error codes are unchanged; range
    // validation is still done by the `soft_data` setter itself.
    //
    // The outer `ffi_guard` is kept: `verify_ffi_guard` requires every
    // `extern "C"` entry point to contain it directly instead of relying on a
    // guard inside the callee.
    ffi_guard(Bool::FALSE, || {
        soft_body_set_param(world, id, SOFT_PARAM_VOLUME_CONSERVATION, compliance)
    })
}

/// # Phase 18 — set the global internal (structural) damping coefficient
///
/// Sets the `damping` of soft body `id` to `d`. Every step multiplies the velocity
/// of each free particle by `1 - d` (jelly / slime style energy dissipation),
/// orthogonal to the Phase 0 spring axial damping and the Phase 13 per-constraint
/// compliance. `d=0` means no damping; `d in [0,1)` converges oscillations faster;
/// `d>=1` or invalid (non-finite / negative) returns `Bool::FALSE`.
///
/// # Returns
/// `Bool::TRUE` when set; `id` unknown / world is null / invalid parameters →
/// `Bool::FALSE`.
///
/// # Safety
/// `world` must be valid; `d` must be finite and `0 <= d < 1`.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_damping(world: *mut WorldHandle, id: u32, d: f64) -> Bool {
    // Shim (migration step 2): forwards to the generic property channel. The
    // signature, the failure sentinel and the error codes are unchanged; range
    // validation is still done by the `soft_data` setter itself.
    //
    // The outer `ffi_guard` is kept: `verify_ffi_guard` requires every
    // `extern "C"` entry point to contain it directly instead of relying on a
    // guard inside the callee.
    ffi_guard(Bool::FALSE, || {
        soft_body_set_param(world, id, SOFT_PARAM_DAMPING, d)
    })
}

/// # Phase 17 — enable/disable cohesion between soft bodies (tearable adhesion glue)
///
/// Sets the `cohesion` of soft body `id` to
/// `CohesionParams{radius, stiffness, break_distance}`. Once enabled, between this
/// soft body and *other* soft bodies that also enabled cohesion: free particles
/// that come within `radius` of each other are attracted to the contact distance
/// (`radius`), sticking the two bodies together (the dual of Phase 9 tearing). The
/// bond can break: if a pair has been pulled beyond `break_distance`, this step no
/// longer attracts (the glue tears). `break_distance=inf` means permanent glue.
/// After disabling (`clear`) they no longer stick. Invalid parameters (radius<=0 /
/// stiffness<0 / break_distance<=radius / any NaN) return `Bool::FALSE` and do not
/// enable it; note that `break_distance=inf` is legal (permanent glue).
///
/// # Returns
/// `Bool::TRUE` when enabled; `id` unknown / world is null / invalid parameters →
/// `Bool::FALSE`.
///
/// # Safety
/// `world` must be valid; the parameters must be finite and satisfy the
/// constraints.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_cohesion(
    world: *mut WorldHandle,
    id: u32,
    radius: f64,
    stiffness: f64,
    break_distance: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let sid = crate::rapier::soft_data::SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_set_cohesion: unknown id");
            return Bool::FALSE;
        };
        if sb.set_cohesion(radius, stiffness, break_distance) {
            clear_error();
            Bool::TRUE
        } else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_cohesion: bad radius/stiffness/break_distance",
            );
            Bool::FALSE
        }
    })
}

// ── Phase 5a: general soft-body builder (unlock arbitrary topology) ──────────
// Phase 4 only exposed the two high-level entry points "voxel grid → soft body"
// and "set gravity", so an external caller (JNI/FFM/Minecraft) could not build a
// soft body of arbitrary topology (custom particles, springs, XPBD distance
// constraints, tetrahedral volume elements), nor switch solvers. This group of
// FFIs exposes rapier `SoftBody`'s `add_particle` / `add_pinned` / `add_spring` /
// `add_distance_constraint` / `add_tetrahedron` / `configure_xpbd`, so upper
// layers can assemble a soft body point by point.
//
// Convention: success returns the real id / particle index (0 is allowed — the
// first soft body or particle has index 0); failure returns `u32::MAX`
// (`add_*`/`create`) or `Bool::FALSE` (the boolean ones) and sets `ERR_*`.

/// Create an empty soft body in the world and return its `SoftBodyId`.
///
/// The body starts in the `MassSpring` solver; switch it to XPBD with
/// [`soft_body_configure_solver`] if you intend to use distance/tetra constraints.
///
/// # Returns
/// The `SoftBodyId` (as `u32`) on success, or `u32::MAX` on error (`ERR_*`).
///
/// # Safety
/// `world` must be a valid world pointer returned by `world_create`.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_create(world: *mut WorldHandle, gravity: Vec3) -> u32 {
    ffi_guard(u32::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_create: world is null");
            return u32::MAX;
        };
        if !vec3_finite(gravity) {
            set_error(ERR_INVALID_ARGUMENT, "soft_body_create: bad gravity");
            return u32::MAX;
        }
        clear_error();
        let body = SoftBody::new(vec3_to_rapier(gravity));
        let id = world.inner.soft_bodies.insert(body);
        id.0
    })
}

/// Clone a soft body into a new standalone body, returning the new body id.
///
/// Deep-copies the source body verbatim —particles (position/velocity/inv_mass),
/// springs, distance constraints, tetrahedra (+ rest volumes), triangles, solver
/// selection, gravity, sleeping, damping, substeps, and every optional field
/// (wind, pressure, tearing, plasticity, self/cross collision, volume
/// conservation, cohesion). The original is untouched.
///
/// The clone is intentionally **collision-decoupled** (`collide = false`): proxy
/// colliders live in the world's proxy table keyed by `SoftBodyId`, not inside the
/// body, so a copied `collide == true` would have no proxies to drive it and would
/// freeze. Call `soft_body_enable_collision` on the new id to rebuild proxies if the
/// clone needs collision response.
///
/// Returns the new body id, or `u32::MAX` if `world` is null or `id` is unknown.
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_clone(world: *mut WorldHandle, id: u32) -> u32 {
    ffi_guard(u32::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_clone: world is null");
            return u32::MAX;
        };
        let sid = SoftBodyId(id);
        let Some(src) = world.inner.soft_bodies.get(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_clone: unknown id");
            return u32::MAX;
        };
        let mut cloned = src.clone();
        // Standalone clone: disable collision coupling so it self-integrates (its id
        // has no proxy colliders in the world's proxy table yet).
        cloned.collide = false;
        let new_id = world.inner.soft_bodies.insert(cloned);
        clear_error();
        new_id.0
    })
}

/// Add a particle to a soft body.
///
/// * `mass` —particle mass (> 0, finite). Ignored when `pinned` is non-zero
///   (a pinned particle has infinite mass / `inv_mass = 0` and acts as an anchor).
/// * `x/y/z` —initial world position (finite).
///
/// # Returns
/// The particle index (as `u32`) on success, or `u32::MAX` on error (`ERR_*`).
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_add_particle(
    world: *mut WorldHandle,
    id: u32,
    x: f64,
    y: f64,
    z: f64,
    mass: f64,
    pinned: Bool,
) -> u32 {
    ffi_guard(u32::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_add_particle: world is null");
            return u32::MAX;
        };
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            set_error(ERR_INVALID_ARGUMENT, "soft_body_add_particle: bad position");
            return u32::MAX;
        }
        if pinned == Bool::FALSE && (!mass.is_finite() || mass <= 0.0) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_add_particle: mass must be > 0",
            );
            return u32::MAX;
        }
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_add_particle: unknown id");
            return u32::MAX;
        };
        let pos = Vector::new(x, y, z);
        let idx = if pinned == Bool::TRUE {
            body.add_pinned(pos)
        } else {
            let i = body.add_particle(pos);
            body.particles[i].inv_mass = 1.0 / mass;
            i
        };
        clear_error();
        idx as u32
    })
}

/// Add a Hookean spring (edge) between two particles of a soft body.
///
/// Used by the `MassSpring` solver. Returns `Bool::TRUE` on success.
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_add_spring(
    world: *mut WorldHandle,
    id: u32,
    a: u32,
    b: u32,
    stiffness: f64,
    damping: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_add_spring: world is null");
            return Bool::FALSE;
        };
        if !stiffness.is_finite() || stiffness < 0.0 || !damping.is_finite() || damping < 0.0 {
            set_error(ERR_INVALID_ARGUMENT, "soft_body_add_spring: bad params");
            return Bool::FALSE;
        }
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_add_spring: unknown id");
            return Bool::FALSE;
        };
        match body.add_spring(a as usize, b as usize, stiffness, damping) {
            Some(_) => {
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_body_add_spring: bad particle indices",
                );
                Bool::FALSE
            }
        }
    })
}

/// Add an XPBD distance constraint (edge) between two particles.
///
/// Used by the `Xpbd` solver; switch the body to XPBD first with
/// [`soft_body_configure_solver`]. Returns `Bool::TRUE` on success.
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_add_distance_constraint(
    world: *mut WorldHandle,
    id: u32,
    a: u32,
    b: u32,
    compliance: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_body_add_distance_constraint: world is null",
            );
            return Bool::FALSE;
        };
        if !compliance.is_finite() || compliance < 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_add_distance_constraint: bad compliance",
            );
            return Bool::FALSE;
        }
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(
                ERR_NOT_FOUND,
                "soft_body_add_distance_constraint: unknown id",
            );
            return Bool::FALSE;
        };
        match body.add_distance_constraint(a as usize, b as usize, compliance) {
            Some(_) => {
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_body_add_distance_constraint: bad particle indices",
                );
                Bool::FALSE
            }
        }
    })
}

/// Add a tetrahedral volume element `[a, b, c, d]` to a soft body.
///
/// Used by the `Xpbd` solver's volume-preservation constraint; the rest
/// (reference) signed volume is cached at add time. Returns `Bool::TRUE` on
/// success.
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_add_tetrahedron(
    world: *mut WorldHandle,
    id: u32,
    a: u32,
    b: u32,
    c: u32,
    d: u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_add_tetrahedron: world is null");
            return Bool::FALSE;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_add_tetrahedron: unknown id");
            return Bool::FALSE;
        };
        match body.add_tetrahedron([a, b, c, d]) {
            Some(_) => {
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_body_add_tetrahedron: bad/degenerate indices",
                );
                Bool::FALSE
            }
        }
    })
}

/// # Phase 21 - adaptive tetrahedral subdivision (1 -> 4 barycentric split).
///
/// Inserts one new particle at the centroid of each source tetrahedron and replaces
/// it with four sub-tetrahedra sharing that centroid. The four sub-volumes sum to the
/// parent volume, so the XPBD volume-conservation constraint (Phase 16) stays
/// consistent; the centroid is a vertex of every sub-tet, so no extra distance edges
/// are added (that would over-constrain the solve). A source tet is split only when
/// its longest edge exceeds `max_edge_len`; pass a non-finite value to subdivide all.
/// The shell topology (`triangles`) is left untouched (volumetric refinement only).
/// Returns the number of source tetrahedra actually split (0 if none qualified).
/// Unknown id or a body with no tetrahedra returns 0 with no side effect.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_subdivide_tetrahedra(
    world: *mut WorldHandle,
    id: u32,
    max_edge_len: f64,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_body_subdivide_tetrahedra: world is null",
            );
            return 0;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_subdivide_tetrahedra: unknown id");
            return 0;
        };
        let n = body.subdivide_tetrahedra(max_edge_len);
        clear_error();
        n as u32
    })
}

/// Phase 6 —cloth: add a triangular face `[a, b, c]` to a soft body's shell
/// topology. The three structural edges are registered automatically as
/// distance constraints (rest length from current spacing); duplicate edges
/// shared with neighbouring triangles are de-duplicated inside rapier. Bending
/// is composed separately by the caller via `soft_body_add_bending` (a single
/// cross-diagonal distance constraint) —no new mechanics, fully reusing the
/// existing XPBD distance solver.
///
/// Returns `Bool::TRUE` on success. `Bool::FALSE` if the body/id is unknown, an
/// index is out of bounds or duplicated, or the face is degenerate (a zero-length
/// edge).
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_add_triangle(
    world: *mut WorldHandle,
    id: u32,
    a: u32,
    b: u32,
    c: u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_add_triangle: world is null");
            return Bool::FALSE;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_add_triangle: unknown id");
            return Bool::FALSE;
        };
        match body.add_triangle([a, b, c]) {
            Some(_) => {
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_body_add_triangle: bad/degenerate indices",
                );
                Bool::FALSE
            }
        }
    })
}

/// Phase 6 —cloth: add a single bending edge between particles `p` and `q` as
/// a distance constraint (rest length from current spacing). Compose bending
/// across a quad by calling this for its two diagonals, or across a fold line by
/// linking the un-shared vertices of two adjacent triangles. Reuses the existing
/// XPBD distance solver (no new mechanics).
///
/// Returns `Bool::TRUE` on success. `Bool::FALSE` if the body/id is unknown, an
/// index is out of bounds, or the endpoints coincide.
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_add_bending(world: *mut WorldHandle, id: u32, p: u32, q: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_add_bending: world is null");
            return Bool::FALSE;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_add_bending: unknown id");
            return Bool::FALSE;
        };
        match body.add_bending_constraint(p as usize, q as usize) {
            Some(_) => {
                clear_error();
                Bool::TRUE
            }
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_body_add_bending: bad/coincident indices",
                );
                Bool::FALSE
            }
        }
    })
}

/// Switch a soft body's solver.
///
/// * `solver_mode` — `0` = `MassSpring` (Hookean springs, semi-implicit Euler);
///   `1` = `Xpbd { iterations, compliance }` (position-based distance + volume
///   constraints).
/// * `iterations` — XPBD Gauss-Seidel iterations (> 0 when `solver_mode == 1`).
/// * `compliance` — XPBD default compliance (≥ 0, finite).
///
/// Returns `Bool::TRUE` on success.
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_configure_solver(
    world: *mut WorldHandle,
    id: u32,
    solver_mode: u32,
    iterations: u32,
    compliance: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_body_configure_solver: world is null",
            );
            return Bool::FALSE;
        };
        if !compliance.is_finite() || compliance < 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_configure_solver: bad compliance",
            );
            return Bool::FALSE;
        }
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_configure_solver: unknown id");
            return Bool::FALSE;
        };
        match solver_mode {
            0 => {
                body.solver = SoftSolver::MassSpring;
                clear_error();
                Bool::TRUE
            }
            1 => {
                if iterations == 0 {
                    set_error(
                        ERR_INVALID_ARGUMENT,
                        "soft_body_configure_solver: iterations must be > 0",
                    );
                    return Bool::FALSE;
                }
                body.configure_xpbd(iterations, compliance);
                clear_error();
                Bool::TRUE
            }
            _ => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_body_configure_solver: unknown solver_mode",
                );
                Bool::FALSE
            }
        }
    })
}

// ── Phase 5c: biological soft bodies (reusing the Phase 3 tetrahedral XPBD volume constraint) ──
//
// `soft_body_build_tetra_mesh` loads particles + tetrahedral topology in one go,
// automatically builds an XPBD distance constraint for the 6 edges of every
// tetrahedron (de-duplicated) and switches to the Xpbd solver. The volume
// constraint activates automatically with the tetrahedra inside
// `SoftBody::step_xpbd` — which yields a "slime / jellyfish" style compressible,
// rebounding soft-body creature without any new physics.
// The function only wraps the existing rapier API and does not change the fork.

/// Build a tetrahedral-mesh soft body from raw particle positions and tetrahedra,
/// then switch it to the XPBD solver so the volume constraints are active.
///
/// `particles` is a `particles_len`-long array of `Vec3`; `tets` is a flat array
/// of `tets_len * 4` `u32` vertex indices (`[a,b,c,d, a,b,c,d, ...]`). For every
/// tetrahedron, its 6 edges are added as XPBD distance constraints (deduplicated
/// across shared edges). Finally the body is configured with `iterations`/`compliance`.
///
/// Returns the new `SoftBodyId` (as `u32`) or `u32::MAX` on error.
pub(crate) fn soft_body_build_tetra_mesh_impl(
    world: &mut crate::rapier::world::PhysicsWorld,
    gravity: Vec3,
    particles: *const Vec3,
    particles_len: u32,
    tets: *const u32,
    tets_len: u32,
    particle_mass: f64,
    compliance: f64,
    iterations: u32,
) -> u32 {
    if particles.is_null() || particles_len == 0 || tets.is_null() || tets_len == 0 {
        set_error(
            ERR_INVALID_ARGUMENT,
            "soft_body_build_tetra_mesh: empty input",
        );
        return u32::MAX;
    }
    if !vec3_finite(gravity)
        || !particle_mass.is_finite()
        || particle_mass <= 0.0
        || !compliance.is_finite()
        || compliance < 0.0
        || iterations == 0
    {
        set_error(
            ERR_INVALID_ARGUMENT,
            "soft_body_build_tetra_mesh: bad gravity/mass/compliance/iterations",
        );
        return u32::MAX;
    }
    // The caller supplies bare pointers plus counts, so the counts are the
    // only thing that can be bounded: cap them before the first read and
    // compute the tetrahedron element count with overflow checking.
    if particles_len as usize > MAX_TETRA_PARTICLES {
        set_error(
            ERR_CAPACITY,
            "soft_body_build_tetra_mesh: particle count exceeds MAX_TETRA_PARTICLES",
        );
        return u32::MAX;
    }
    let tetra_indices = match (tets_len as usize).checked_mul(4) {
        Some(n) if n <= MAX_TETRA_INDICES => n,
        _ => {
            set_error(
                ERR_CAPACITY,
                "soft_body_build_tetra_mesh: tetrahedron count exceeds MAX_TETRA_INDICES",
            );
            return u32::MAX;
        }
    };
    let plist = unsafe { std::slice::from_raw_parts(particles, particles_len as usize) };
    let tlist = unsafe { std::slice::from_raw_parts(tets, tetra_indices) };

    let mut body = SoftBody::new(vec3_to_rapier(gravity));
    // Add particles (all dynamic; caller may pin later via soft_body_add_particle
    // is not applicable to existing particles, so pins are added up-front by the
    // caller through a separate pinned-particle path if needed).
    for p in plist {
        if !vec3_finite(*p) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_build_tetra_mesh: non-finite particle",
            );
            return u32::MAX;
        }
        let i = body.add_particle(vec3_to_rapier(*p));
        body.particles[i].inv_mass = 1.0 / particle_mass;
    }

    // Add tetrahedra + their 6 edges as XPBD distance constraints (dedup edges).
    let mut edges: HashSet<(u32, u32)> = HashSet::new();
    let mut tet_fail = false;
    for t in tlist.as_chunks::<4>().0 {
        let tet = [t[0], t[1], t[2], t[3]];
        if body.add_tetrahedron(tet).is_none() {
            tet_fail = true;
            break;
        }
        for (a, b) in [
            (tet[0], tet[1]),
            (tet[0], tet[2]),
            (tet[0], tet[3]),
            (tet[1], tet[2]),
            (tet[1], tet[3]),
            (tet[2], tet[3]),
        ] {
            let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
            edges.insert((lo, hi));
        }
    }
    if tet_fail {
        set_error(
            ERR_INVALID_ARGUMENT,
            "soft_body_build_tetra_mesh: bad tetrahedron indices",
        );
        return u32::MAX;
    }
    for (lo, hi) in edges {
        // compliance propagates to edges too; rest length captured from geometry.
        body.add_distance_constraint(lo as usize, hi as usize, compliance);
    }

    body.configure_xpbd(iterations, compliance);
    let id = world.soft_bodies.insert(body);
    clear_error();
    id.0
}

/// Build a tetrahedral-mesh soft body from raw particle positions and tetrahedra,
/// then switch it to the XPBD solver so the volume constraints are active.
///
/// `particles` is a `particles_len`-long array of `Vec3`; `tets` is a flat array
/// of `tets_len * 4` `u32` vertex indices (`[a,b,c,d, a,b,c,d, ...]`). For every
/// tetrahedron, its 6 edges are added as XPBD distance constraints (deduplicated
/// across shared edges). Finally the body is configured with `iterations`/`compliance`.
///
/// Returns the new `SoftBodyId` (as `u32`) or `u32::MAX` on error.
///
/// # Safety
/// `world` must be a valid world pointer. `particles`/`tets` must point to arrays
/// of at least `particles_len` / `tets_len*4` elements respectively.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_build_tetra_mesh(
    world: *mut WorldHandle,
    gravity: Vec3,
    particles: *const Vec3,
    particles_len: u32,
    tets: *const u32,
    tets_len: u32,
    particle_mass: f64,
    compliance: f64,
    iterations: u32,
) -> u32 {
    ffi_guard(u32::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_body_build_tetra_mesh: world is null",
            );
            return u32::MAX;
        };

        soft_body_build_tetra_mesh_impl(
            &mut world.inner,
            gravity,
            particles,
            particles_len,
            tets,
            tets_len,
            particle_mass,
            compliance,
            iterations,
        )
    })
}

// ── Phase 33: rope / hair-strand soft-body builder (pure composition layer, zero fork changes) ──
//
// Reuses the Phase 5a primitives (`soft_body_create` + `add_particle` +
// `add_distance_constraint` + `configure_solver`), lays out N particles linearly
// along the given start→end direction and connects neighbours with XPBD distance
// constraints, producing a rope or hair strand that can hang, swing or form a
// closed loop. The bending constraints (distance constraints across adjacent
// triples of points) make a hair strand resist folding and look more like a lock
// of hair than a string of beads. No new physics.

/// Build a rope / hair strand soft body from a start point to an end point.
///
/// * `start_x/y/z` / `end_x/y/z` — the two endpoints of the strand (finite).
///   The `n` particles are placed at uniform `t = i/(n-1)` interpolation
///   (`i ∈ [0, n)`), so the strand is straight at rest.
/// * `n` — particle count; must be `>= 2`.
/// * `particle_mass` — mass of each (dynamic) particle (`> 0`, finite).
/// * `compliance` / `iterations` — XPBD stretch parameters for the segment
///   edges (and the bending edges when `bending != 0`).
/// * `pin_start` / `pin_end` — when non-zero, clamp that endpoint's particle to
///   infinite mass (anchor). A hanging rope uses `pin_start = 1, pin_end = 0`;
///   a free strand uses both `0`.
/// * `closed` — when non-zero, the strand is a closed loop: an extra edge links
///   the last particle back to the first (and, with `bending`, the wrap-around
///   bending edge too). Useful for necklaces / rings.
/// * `bending` — when non-zero, every adjacent triple gets a bending distance
///   constraint across its outer particles (rest length from the straight rest
///   spacing), giving the strand resistance to sharp folding (hair-like).
///
/// The body is switched to the XPBD solver automatically. Returns the new
/// `SoftBodyId` (as `u32`) or `u32::MAX` on error (`ERR_*`).
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_build_rope(
    world: *mut WorldHandle,
    start_x: f64,
    start_y: f64,
    start_z: f64,
    end_x: f64,
    end_y: f64,
    end_z: f64,
    n: u32,
    particle_mass: f64,
    compliance: f64,
    iterations: u32,
    pin_start: u8,
    pin_end: u8,
    closed: u8,
    bending: u8,
) -> u32 {
    ffi_guard(u32::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_build_rope: world is null");
            return u32::MAX;
        };
        if !start_x.is_finite()
            || !start_y.is_finite()
            || !start_z.is_finite()
            || !end_x.is_finite()
            || !end_y.is_finite()
            || !end_z.is_finite()
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_build_rope: non-finite endpoint",
            );
            return u32::MAX;
        }
        if n < 2
            || !particle_mass.is_finite()
            || particle_mass <= 0.0
            || !compliance.is_finite()
            || compliance < 0.0
            || iterations == 0
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_build_rope: bad n/mass/compliance/iterations",
            );
            return u32::MAX;
        }
        let n = n as usize;
        let s = Vector::new(start_x, start_y, start_z);
        let e = Vector::new(end_x, end_y, end_z);
        // Uniform straight rest layout.
        let mut body = SoftBody::new(Vector::ZERO);
        for i in 0..n {
            let t = if n == 1 {
                0.0
            } else {
                i as f64 / (n - 1) as f64
            };
            let pos = s + (e - s) * t;
            // Pin endpoints only when clamping is requested for that end.
            let pin_this = (i == 0 && pin_start != 0) || (i == n - 1 && pin_end != 0);
            let idx = if pin_this {
                body.add_pinned(pos)
            } else {
                let j = body.add_particle(pos);
                body.particles[j].inv_mass = 1.0 / particle_mass;
                j
            };
            debug_assert_eq!(idx, i);
        }
        // Stretch edges (adjacent pairs; wrap for closed loop).
        let seg_pairs: Vec<(usize, usize)> = {
            let mut pairs = Vec::with_capacity(n);
            for i in 0..(n - 1) {
                pairs.push((i, i + 1));
            }
            if closed != 0 {
                pairs.push((n - 1, 0));
            }
            pairs
        };
        // Bending edges: outer particles of each adjacent triple (i, i+1, i+2);
        // wrap the last for a closed loop so hair folds resist uniformly.
        let bend_pairs: Vec<(usize, usize)> = {
            let mut pairs = Vec::with_capacity(n.max(1));
            for i in 0..(n.saturating_sub(2)) {
                pairs.push((i, i + 2));
            }
            if closed != 0 && n >= 3 {
                pairs.push((n - 2, 0));
                pairs.push((n - 1, 1));
            }
            pairs
        };
        for (a, b) in &seg_pairs {
            body.add_distance_constraint(*a, *b, compliance);
        }
        if bending != 0 {
            for (a, b) in &bend_pairs {
                body.add_distance_constraint(*a, *b, compliance);
            }
        }
        body.configure_xpbd(iterations, compliance);
        let id = world.inner.soft_bodies.insert(body);
        clear_error();
        id.0
    })
}

// ── Phase 34: grid / block soft-body builder (pure composition layer, zero fork changes) ──
//
// Lays out a particle grid at `nx × ny × nz` resolution inside the box
// `[min, max]`, connecting adjacent (6-neighbourhood: face-adjacent) particles with
// XPBD distance constraints. Optionally pins the whole outer boundary
// (pin_boundary != 0), producing a globally deformable / breakable / sagging jelly,
// rubber block or terrain body. Isomorphic to rope, it fully reuses the Phase 5a
// primitives and adds no new physics.

/// Build a regular grid / block soft body filling the axis-aligned box
/// `[min_*, max_*]` with `nx × ny × nz` particles spaced uniformly.
///
/// * `min_*` / `max_*` —box extents (all finite, `max_* > min_*` per axis).
/// * `nx` / `ny` / `nz` —particle counts per axis; each must be `>= 1`.
///   Total particle count = `nx * ny * nz` (capped to avoid runaway allocation:
///   rejects if `> 1_000_000`).
/// * `particle_mass` —mass of each (dynamic) particle (`> 0`, finite).
/// * `compliance` / `iterations` —XPBD stretch parameters for the grid edges.
/// * `pin_boundary` —when non-zero, every particle on the outer surface of the
///   grid (any index at `0` or `n-1` on any axis) is pinned to infinite mass,
///   so the block hangs/sits from its boundary like a fixed jelly mould.
///
/// Face-adjacent neighbours (6-connectivity) are linked by XPBD distance
/// constraints (de-duplicated). The body is switched to the XPBD solver
/// automatically. Returns the new `SoftBodyId` (as `u32`) or `u32::MAX` on error.
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_build_grid(
    world: *mut WorldHandle,
    min_x: f64,
    min_y: f64,
    min_z: f64,
    max_x: f64,
    max_y: f64,
    max_z: f64,
    nx: u32,
    ny: u32,
    nz: u32,
    particle_mass: f64,
    compliance: f64,
    iterations: u32,
    pin_boundary: u8,
) -> u32 {
    ffi_guard(u32::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_build_grid: world is null");
            return u32::MAX;
        };
        if !min_x.is_finite()
            || !min_y.is_finite()
            || !min_z.is_finite()
            || !max_x.is_finite()
            || !max_y.is_finite()
            || !max_z.is_finite()
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_build_grid: non-finite extents",
            );
            return u32::MAX;
        }
        if max_x <= min_x || max_y <= min_y || max_z <= min_z {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_build_grid: empty/inverted box",
            );
            return u32::MAX;
        }
        if nx == 0 || ny == 0 || nz == 0 || !particle_mass.is_finite() || particle_mass <= 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_build_grid: bad resolution/mass",
            );
            return u32::MAX;
        }
        if !compliance.is_finite() || compliance < 0.0 || iterations == 0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_build_grid: bad compliance/iterations",
            );
            return u32::MAX;
        }
        let (nx, ny, nz) = (nx as usize, ny as usize, nz as usize);
        let total = nx as u64 * ny as u64 * nz as u64;
        if total > 1_000_000 {
            set_error(
                ERR_CAPACITY,
                "soft_body_build_grid: too many particles (>1M)",
            );
            return u32::MAX;
        }

        let sx = (max_x - min_x) / (nx as f64 - 1.0).max(1.0);
        let sy = (max_y - min_y) / (ny as f64 - 1.0).max(1.0);
        let sz = (max_z - min_z) / (nz as f64 - 1.0).max(1.0);

        let mut body = SoftBody::new(Vector::ZERO);
        // Linear index: i + j*nx + k*nx*ny.
        let idx = |i: usize, j: usize, k: usize| i + j * nx + k * nx * ny;
        for k in 0..nz {
            for j in 0..ny {
                for i in 0..nx {
                    let pos = Vector::new(
                        min_x + sx * i as f64,
                        min_y + sy * j as f64,
                        min_z + sz * k as f64,
                    );
                    let on_boundary =
                        i == 0 || i == nx - 1 || j == 0 || j == ny - 1 || k == 0 || k == nz - 1;
                    let pin_this = pin_boundary != 0 && on_boundary && (nx > 1 || ny > 1 || nz > 1);
                    let p = if pin_this {
                        body.add_pinned(pos)
                    } else {
                        let p = body.add_particle(pos);
                        body.particles[p].inv_mass = 1.0 / particle_mass;
                        p
                    };
                    debug_assert_eq!(p, idx(i, j, k));
                }
            }
        }

        // 6-connectivity face edges, de-duplicated.
        let mut edges: HashSet<(u32, u32)> = HashSet::new();
        for k in 0..nz {
            for j in 0..ny {
                for i in 0..nx {
                    let a = idx(i, j, k) as u32;
                    if i + 1 < nx {
                        let b = idx(i + 1, j, k) as u32;
                        edges.insert((a.min(b), a.max(b)));
                    }
                    if j + 1 < ny {
                        let b = idx(i, j + 1, k) as u32;
                        edges.insert((a.min(b), a.max(b)));
                    }
                    if k + 1 < nz {
                        let b = idx(i, j, k + 1) as u32;
                        edges.insert((a.min(b), a.max(b)));
                    }
                }
            }
        }
        for (lo, hi) in edges {
            body.add_distance_constraint(lo as usize, hi as usize, compliance);
        }

        body.configure_xpbd(iterations, compliance);
        let id = world.inner.soft_bodies.insert(body);
        clear_error();
        id.0
    })
}

// ── Phase 5b: query / readback / lifecycle FFI (close the loop) ──────────────
//
// Phase 5a lets the outside world "build" a soft body; this group lets it
// "query / read / delete / destroy" — the closed loop that the Minecraft interlock
// needs (read particles back for rendering, delete particles on chunk destruction,
// destroy the soft body when the entity disappears). Id-returning calls keep the
// `u32::MAX` sentinel; boolean ones keep `Bool::FALSE`; `SoftBodyId` goes through
// rapier `SoftBodySet::remove`, which uses a tombstone, so the remaining ids stay
// valid after a removal.

/// Number of live soft bodies in the world.
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_count(world: *const WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_count: world is null");
            return 0;
        };
        clear_error();
        world.inner.soft_bodies.count() as u32
    })
}

/// Number of particles in a soft body. Returns `u32::MAX` for an unknown id.
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_particle_count(world: *const WorldHandle, id: u32) -> u32 {
    ffi_guard(u32::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_particle_count: world is null");
            return u32::MAX;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_particle_count: unknown id");
            return u32::MAX;
        };
        clear_error();
        body.particles.len() as u32
    })
}

/// Read back a particle's position and velocity.
///
/// `out_pos` / `out_vel` must point to writable `Vec3`; either may be null to
/// skip that output. Returns `Bool::TRUE` on success.
///
/// # Safety
/// `world` must be a valid world pointer; `out_pos`/`out_vel` (if non-null) must
/// point to writable `Vec3`.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_get_particle(
    world: *const WorldHandle,
    id: u32,
    index: u32,
    out_pos: *mut Vec3,
    out_vel: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_get_particle: world is null");
            return Bool::FALSE;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_get_particle: unknown id");
            return Bool::FALSE;
        };
        let i = index as usize;
        let Some(p) = body.particles.get(i) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_get_particle: index out of bounds",
            );
            return Bool::FALSE;
        };
        if !out_pos.is_null() {
            unsafe {
                *out_pos = vec3_from_rapier(p.pos);
            }
        }
        if !out_vel.is_null() {
            unsafe {
                *out_vel = vec3_from_rapier(p.vel);
            }
        }
        clear_error();
        Bool::TRUE
    })
}

/// Set a single particle's linear velocity to `(vx, vy, vz)`, overwriting it.
///
/// Pinned particles (`inv_mass == 0`) are skipped —their velocity is meaningless
/// because the integrator reseeds it from the bound rigid body every step, so this
/// returns `Bool::FALSE` for them. `Err::FALSE` is also returned for a null world,
/// an unknown body id, or an out-of-range `index`. On success the particle's `vel`
/// field is updated in place and `Bool::TRUE` is returned.
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_particle_velocity(
    world: *mut WorldHandle,
    id: u32,
    index: u32,
    vx: f64,
    vy: f64,
    vz: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_body_set_particle_velocity: world is null",
            );
            return Bool::FALSE;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_set_particle_velocity: unknown id");
            return Bool::FALSE;
        };
        let idx = index as usize;
        if idx >= body.particles.len() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_particle_velocity: index out of range",
            );
            return Bool::FALSE;
        }
        if body.particles[idx].inv_mass == 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_particle_velocity: particle is pinned",
            );
            return Bool::FALSE;
        }
        body.particles[idx].vel = Vector {
            x: vx,
            y: vy,
            z: vz,
        };
        clear_error();
        Bool::TRUE
    })
}

/// Remove a particle (and every spring / distance constraint / tetrahedron that
/// references it) from a soft body, keeping the remaining topology valid.
/// Returns `Bool::TRUE` on success.
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_remove_particle(world: *mut WorldHandle, id: u32, index: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_remove_particle: world is null");
            return Bool::FALSE;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_remove_particle: unknown id");
            return Bool::FALSE;
        };
        if body.remove_particle(index as usize) {
            clear_error();
            Bool::TRUE
        } else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_remove_particle: index out of bounds",
            );
            Bool::FALSE
        }
    })
}

/// Apply a linear impulse to a single soft-body particle.
///
/// The impulse `J = (fx, fy, fz)` changes the particle velocity by `J * inv_mass`,
/// i.e. `p.vel += J * p.inv_mass`. For collision-coupled bodies the updated velocity
/// is pushed into the particle's proxy rigid body at the next step (see the
/// soft-body/rigid-body coupling loop), so a contact reaction naturally follows; for
/// non-coupled bodies the fork integrator consumes `p.vel` directly. Pinned particles
/// (`inv_mass == 0`, e.g. anchors) are unaffected. This is the primitive for
/// grab/poke/kick interactions on a single vertex. Pure state mutation: no solver
/// structural change.
///
/// Returns `Bool::TRUE` on success, `Bool::FALSE` if `world` is null, `id` is unknown,
/// `index` is out of bounds, or any component of the impulse is non-finite.
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_apply_particle_impulse(
    world: *mut WorldHandle,
    id: u32,
    index: u32,
    fx: f64,
    fy: f64,
    fz: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_body_apply_particle_impulse: world is null",
            );
            return Bool::FALSE;
        };
        if !fx.is_finite() || !fy.is_finite() || !fz.is_finite() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_apply_particle_impulse: impulse must be finite",
            );
            return Bool::FALSE;
        }
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(
                ERR_NOT_FOUND,
                "soft_body_apply_particle_impulse: unknown id",
            );
            return Bool::FALSE;
        };
        let i = index as usize;
        if i >= body.particles.len() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_apply_particle_impulse: index out of bounds",
            );
            return Bool::FALSE;
        }
        let p = &mut body.particles[i];
        let inv = p.inv_mass;
        // inv_mass == 0 (pinned) → no velocity change, but still a valid op.
        p.vel += Vector::new(fx * inv, fy * inv, fz * inv);
        clear_error();
        Bool::TRUE
    })
}

/// Read the axis-aligned bounding box (min/max corners) and centroid of a soft body.
///
/// Computes the AABB and the per-particle average position (`centroid`) from the
/// body's current particle positions. Useful for frustum culling, broad-phase
/// spatial queries, LOD, and nearest-neighbour tests against other bodies. Pure
/// read-out: does not affect the solver. Bodies with zero particles return
/// `Bool::FALSE` (the box is undefined).
///
/// Any of `out_min`/`out_max`/`out_centroid` may be null to skip that output.
///
/// Returns `Bool::TRUE` on success, `Bool::FALSE` if `world` is null, `id` is
/// unknown, or the body has no particles.
///
/// # Safety
/// `world` must be a valid world pointer; non-null output pointers must each target
/// a writable `Vec3`.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_read_aabb(
    world: *const WorldHandle,
    id: u32,
    out_min: *mut Vec3,
    out_max: *mut Vec3,
    out_centroid: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_read_aabb: world is null");
            return Bool::FALSE;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_read_aabb: unknown id");
            return Bool::FALSE;
        };
        if body.particles.is_empty() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_read_aabb: body has no particles",
            );
            return Bool::FALSE;
        }
        let mut min = body.particles[0].pos;
        let mut max = body.particles[0].pos;
        let mut sum = Vector::ZERO;
        for p in body.particles.iter() {
            min = min.min(p.pos);
            max = max.max(p.pos);
            sum += p.pos;
        }
        let n = body.particles.len() as f64;
        let centroid = sum / n;
        if !out_min.is_null() {
            unsafe { *out_min = vec3_from_rapier(min) };
        }
        if !out_max.is_null() {
            unsafe { *out_max = vec3_from_rapier(max) };
        }
        if !out_centroid.is_null() {
            unsafe { *out_centroid = vec3_from_rapier(centroid) };
        }
        clear_error();
        Bool::TRUE
    })
}

/// Destroy a soft body, freeing its storage. Other live `SoftBodyId`s remain
/// valid (the id slot becomes a tombstone). Returns `Bool::TRUE` on success.
///
/// # Safety
/// `world` must be a valid world pointer.
/// Phase 25 #5: hand-rolled binary (de)serialization of a [`SoftBody`].
///
/// `SoftBody` does not derive `Serialize` (no `serde` feature on the fork), so we
/// walk its public fields directly. The format is a fixed little-endian `u8` blob:
///
/// ```text
/// MAGIC[2] = b"SB" | VERSION: u8 (1) | COUNT fields...
/// ```
///
/// Every scalar is `f64` (rapier3d-f64 `Real`) written as 8 little-endian bytes;
/// `u32` as 4 LE bytes; `bool` as 1 byte; `Vector` as 3×`f64`. `Option<T>` is a 1
/// byte tag (0 = None, 1 = Some) followed by the payload. `SoftSolver` is 1 byte
/// (0 = MassSpring, 1 = Xpbd) + the Xpbd payload when present. `RigidBodyHandle`
/// (inside `SoftParticle::bound_body`) packs to `(u32 id, u32 generation)` via
/// `into_raw_parts`.
///
/// The blob is written into a caller-supplied `*mut u8` buffer of `capacity`
/// bytes; `soft_body_state_size` returns the exact size needed so the caller can
/// allocate. `soft_body_restore_state` rebuilds a body at a (possibly new) id and
/// returns `Bool::FALSE` on buffer underflow / magic mismatch so a corrupt blob
/// cannot produce a half-built body.
/// Pure mps-core: it only ever touches the `SoftBody`'s public fields via
/// `SoftBodySet`'s `get`/`get_mut`. The fork is unchanged.
const SB_MAGIC_0: u8 = b'S';
const SB_MAGIC_1: u8 = b'B';
/// Current blob version. Version 3 appends the body's rest pose.
const SB_VERSION: u8 = 3;
/// Oldest blob version this build still restores. A version-2 blob has no rest pose:
/// its saved pose becomes the rest pose, which is the best the blob can describe.
const SB_MIN_VERSION: u8 = 2;

// ── little-endian writers ───────────────────────────────────────────────────────
fn sb_push_u8(buf: &mut Vec<u8>, v: u8) {
    buf.push(v);
}
fn sb_push_u32(buf: &mut Vec<u8>, v: u32) {
    buf.extend_from_slice(&v.to_le_bytes());
}
fn sb_push_f64(buf: &mut Vec<u8>, v: f64) {
    buf.extend_from_slice(&v.to_le_bytes());
}
fn sb_push_bool(buf: &mut Vec<u8>, v: bool) {
    buf.push(if v { 1 } else { 0 });
}
fn sb_push_vec(buf: &mut Vec<u8>, v: Vector) {
    sb_push_f64(buf, v.x);
    sb_push_f64(buf, v.y);
    sb_push_f64(buf, v.z);
}
fn sb_push_option_f64(buf: &mut Vec<u8>, v: Option<f64>) {
    match v {
        Some(x) => {
            sb_push_u8(buf, 1);
            sb_push_f64(buf, x);
        }
        None => sb_push_u8(buf, 0),
    }
}
fn sb_push_option_vec3(buf: &mut Vec<u8>, v: Option<Vector>) {
    match v {
        Some(v) => {
            sb_push_u8(buf, 1);
            sb_push_vec(buf, v);
        }
        None => sb_push_u8(buf, 0),
    }
}

// ── little-endian readers ────────────────────────────────────────────────────────
struct SbCursor<'a> {
    data: &'a [u8],
    pos: usize,
}
impl<'a> SbCursor<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }
    fn take_u8(&mut self) -> Option<u8> {
        let b = *self.data.get(self.pos)?;
        self.pos += 1;
        Some(b)
    }
    fn take_u32(&mut self) -> Option<u32> {
        let s = self.data.get(self.pos..self.pos + 4)?;
        self.pos += 4;
        Some(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
    }
    fn take_f64(&mut self) -> Option<f64> {
        let s = self.data.get(self.pos..self.pos + 8)?;
        self.pos += 8;
        Some(f64::from_le_bytes([
            s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7],
        ]))
    }
    fn take_bool(&mut self) -> Option<bool> {
        Some(self.take_u8()? != 0)
    }
    fn take_vec(&mut self) -> Option<Vector> {
        let x = self.take_f64()?;
        let y = self.take_f64()?;
        let z = self.take_f64()?;
        Some(Vector { x, y, z })
    }
    fn take_option_f64(&mut self) -> Option<Option<f64>> {
        match self.take_u8()? {
            0 => Some(None),
            _ => Some(Some(self.take_f64()?)),
        }
    }
    fn take_option_vec3(&mut self) -> Option<Option<Vector>> {
        match self.take_u8()? {
            0 => Some(None),
            _ => Some(self.take_vec()),
        }
    }
}

fn sb_serialize_particle(buf: &mut Vec<u8>, p: &SoftParticle) {
    sb_push_vec(buf, p.pos);
    sb_push_vec(buf, p.vel);
    sb_push_vec(buf, p.force);
    sb_push_f64(buf, p.inv_mass);
    match &p.bound_body {
        Some(h) => {
            sb_push_u8(buf, 1);
            let (id, genid) = h.into_raw_parts();
            sb_push_u32(buf, id);
            sb_push_u32(buf, genid);
        }
        None => sb_push_u8(buf, 0),
    }
    sb_push_vec(buf, p.bound_local);
}

fn sb_serialize_wind(buf: &mut Vec<u8>, w: &Wind) {
    sb_push_vec(buf, w.accel);
    sb_push_f64(buf, w.drag);
}

fn sb_serialize_plasticity(buf: &mut Vec<u8>, p: &PlasticityParams) {
    sb_push_f64(buf, p.yield_strain);
    sb_push_f64(buf, p.creep);
}

fn sb_serialize_self_collision(buf: &mut Vec<u8>, s: &SelfCollisionParams) {
    sb_push_f64(buf, s.radius);
    sb_push_f64(buf, s.stiffness);
    sb_push_option_f64(buf, s.friction);
}

fn sb_serialize_cohesion(buf: &mut Vec<u8>, c: &CohesionParams) {
    sb_push_f64(buf, c.radius);
    sb_push_f64(buf, c.stiffness);
    sb_push_f64(buf, c.break_distance);
}

fn sb_serialize_body(buf: &mut Vec<u8>, b: &SoftBody) {
    sb_push_u8(buf, SB_MAGIC_0);
    sb_push_u8(buf, SB_MAGIC_1);
    sb_push_u8(buf, SB_VERSION);
    // particles
    sb_push_u32(buf, b.particles.len() as u32);
    for p in b.particles.iter() {
        sb_serialize_particle(buf, p);
    }
    // springs
    sb_push_u32(buf, b.springs.len() as u32);
    for s in b.springs.iter() {
        sb_push_u32(buf, s.a as u32);
        sb_push_u32(buf, s.b as u32);
        sb_push_f64(buf, s.rest_length);
        sb_push_f64(buf, s.stiffness);
        sb_push_f64(buf, s.damping);
        sb_push_f64(buf, s.activation);
        sb_push_option_vec3(buf, s.fibre);
    }
    // distance constraints
    sb_push_u32(buf, b.distance_constraints.len() as u32);
    for d in b.distance_constraints.iter() {
        sb_push_u32(buf, d.a as u32);
        sb_push_u32(buf, d.b as u32);
        sb_push_f64(buf, d.rest);
        sb_push_f64(buf, d.compliance);
        sb_push_f64(buf, d.compression);
        sb_push_f64(buf, d.activation);
        sb_push_option_vec3(buf, d.fibre);
    }
    // tetrahedra (+ rest volumes)
    sb_push_u32(buf, b.tetrahedra.len() as u32);
    for t in b.tetrahedra.iter() {
        sb_push_u32(buf, t[0]);
        sb_push_u32(buf, t[1]);
        sb_push_u32(buf, t[2]);
        sb_push_u32(buf, t[3]);
    }
    sb_push_u32(buf, b.tetra_rest_volumes.len() as u32);
    for v in b.tetra_rest_volumes.iter() {
        sb_push_f64(buf, *v);
    }
    // triangles
    sb_push_u32(buf, b.triangles.len() as u32);
    for t in b.triangles.iter() {
        sb_push_u32(buf, t[0]);
        sb_push_u32(buf, t[1]);
        sb_push_u32(buf, t[2]);
    }
    // solver
    match b.solver {
        SoftSolver::MassSpring => sb_push_u8(buf, 0),
        SoftSolver::Xpbd {
            iterations,
            compliance,
        } => {
            sb_push_u8(buf, 1);
            sb_push_u32(buf, iterations);
            sb_push_f64(buf, compliance);
        }
    }
    sb_push_vec(buf, b.gravity);
    sb_push_bool(buf, b.sleeping);
    sb_push_bool(buf, b.collide);
    sb_push_f64(buf, b.particle_radius);
    // wind
    match &b.wind {
        Some(w) => {
            sb_push_u8(buf, 1);
            sb_serialize_wind(buf, w);
        }
        None => sb_push_u8(buf, 0),
    }
    // pressure
    sb_push_option_f64(buf, b.pressure);
    sb_push_f64(buf, b.damping);
    sb_push_u32(buf, b.substeps);
    // tear criterion (Phase 27: enum Strain/Stress/Energy)
    match &b.tear {
        Some(TearCriterion::Strain(t)) => {
            sb_push_u8(buf, 0);
            sb_push_f64(buf, *t);
        }
        Some(TearCriterion::Stress(t)) => {
            sb_push_u8(buf, 1);
            sb_push_f64(buf, *t);
        }
        Some(TearCriterion::Energy(t)) => {
            sb_push_u8(buf, 2);
            sb_push_f64(buf, *t);
        }
        None => sb_push_u8(buf, 0xff),
    }
    // anisotropy (Phase 27: optional orthotropic axes)
    match &b.anisotropy {
        Some(v) => {
            sb_push_u8(buf, 1);
            sb_push_vec(buf, *v);
        }
        None => sb_push_u8(buf, 0),
    }
    // viscoelastic (Phase 27: rate-dependent constitutive)
    match &b.viscoelastic {
        Some(v) => {
            sb_push_u8(buf, 1);
            sb_push_f64(buf, v.rate_coefficient);
        }
        None => sb_push_u8(buf, 0),
    }
    // temperature (Phase 27: uniform thermal field)
    match &b.temperature {
        Some(th) => {
            sb_push_u8(buf, 1);
            sb_push_f64(buf, th.temp);
            sb_push_f64(buf, th.ambient);
            sb_push_f64(buf, th.expansion);
            sb_push_f64(buf, th.stiffness_temp_coeff);
        }
        None => sb_push_u8(buf, 0),
    }
    // plasticity
    match &b.plasticity {
        Some(p) => {
            sb_push_u8(buf, 1);
            sb_serialize_plasticity(buf, p);
        }
        None => sb_push_u8(buf, 0),
    }
    // self_collision
    match &b.self_collision {
        Some(s) => {
            sb_push_u8(buf, 1);
            sb_serialize_self_collision(buf, s);
        }
        None => sb_push_u8(buf, 0),
    }
    // cross_collision
    match &b.cross_collision {
        Some(s) => {
            sb_push_u8(buf, 1);
            sb_serialize_self_collision(buf, s);
        }
        None => sb_push_u8(buf, 0),
    }
    // volume_conservation
    sb_push_option_f64(buf, b.volume_conservation);
    // cohesion
    match &b.cohesion {
        Some(c) => {
            sb_push_u8(buf, 1);
            sb_serialize_cohesion(buf, c);
        }
        None => sb_push_u8(buf, 0),
    }
    // corotated (Phase 29): Option<f64> stiffness + rest-shape matrices.
    match b.corotated {
        Some(k) => {
            sb_push_u8(buf, 1);
            sb_push_f64(buf, k);
            sb_push_u32(buf, b.tetra_rest_shapes.len() as u32);
            for m in &b.tetra_rest_shapes {
                for row in m.iter() {
                    for v in row.iter() {
                        sb_push_f64(buf, *v);
                    }
                }
            }
        }
        None => sb_push_u8(buf, 0),
    } // neo_hookean (Phase 30)
    sb_push_option_f64(buf, b.neo_hookean);
    // rest pose (version 3): the pose the body was created in. Appended last so a
    // version-2 reader is not affected, and so a body that never recorded one writes
    // a zero count instead of a plausible-looking current pose.
    if b.rest_positions.len() == b.particles.len() {
        sb_push_u32(buf, b.particles.len() as u32);
        for p in &b.rest_positions {
            sb_push_vec(buf, *p);
        }
    } else {
        sb_push_u32(buf, 0);
    }
}

fn sb_deserialize_particle(c: &mut SbCursor) -> Option<SoftParticle> {
    let pos = c.take_vec()?;
    let vel = c.take_vec()?;
    let force = c.take_vec()?;
    let inv_mass = c.take_f64()?;
    let bound_body = match c.take_u8()? {
        0 => None,
        _ => {
            let id = c.take_u32()?;
            let genid = c.take_u32()?;
            Some(RigidBodyHandle::from_raw_parts(id, genid))
        }
    };
    let bound_local = c.take_vec()?;
    Some(SoftParticle {
        pos,
        vel,
        force,
        inv_mass,
        bound_body,
        bound_local,
    })
}

fn sb_deserialize_wind(c: &mut SbCursor) -> Option<Wind> {
    let accel = c.take_vec()?;
    let drag = c.take_f64()?;
    Some(Wind { accel, drag })
}

fn sb_deserialize_plasticity(c: &mut SbCursor) -> Option<PlasticityParams> {
    let yield_strain = c.take_f64()?;
    let creep = c.take_f64()?;
    Some(PlasticityParams {
        yield_strain,
        creep,
    })
}

fn sb_deserialize_self_collision(c: &mut SbCursor) -> Option<SelfCollisionParams> {
    let radius = c.take_f64()?;
    let stiffness = c.take_f64()?;
    let friction = c.take_option_f64()?;
    Some(SelfCollisionParams {
        radius,
        stiffness,
        friction,
    })
}

fn sb_deserialize_cohesion(c: &mut SbCursor) -> Option<CohesionParams> {
    let radius = c.take_f64()?;
    let stiffness = c.take_f64()?;
    let break_distance = c.take_f64()?;
    Some(CohesionParams {
        radius,
        stiffness,
        break_distance,
    })
}

fn sb_deserialize_body(c: &mut SbCursor) -> Option<SoftBody> {
    if c.take_u8()? != SB_MAGIC_0 || c.take_u8()? != SB_MAGIC_1 {
        return None;
    }
    let version = c.take_u8()?;
    if !(SB_MIN_VERSION..=SB_VERSION).contains(&version) {
        return None;
    }
    let np = c.take_u32()? as usize;
    let mut particles = Vec::with_capacity(np);
    for _ in 0..np {
        particles.push(sb_deserialize_particle(c)?);
    }
    let ns = c.take_u32()? as usize;
    let mut springs = Vec::with_capacity(ns);
    for _ in 0..ns {
        springs.push(SoftSpring {
            a: c.take_u32()? as usize,
            b: c.take_u32()? as usize,
            rest_length: c.take_f64()?,
            stiffness: c.take_f64()?,
            damping: c.take_f64()?,
            activation: c.take_f64()?,
            fibre: c.take_option_vec3()?,
        });
    }
    let nd = c.take_u32()? as usize;
    let mut distance_constraints = Vec::with_capacity(nd);
    for _ in 0..nd {
        distance_constraints.push(SoftDistance {
            a: c.take_u32()? as usize,
            b: c.take_u32()? as usize,
            rest: c.take_f64()?,
            compliance: c.take_f64()?,
            compression: c.take_f64()?,
            activation: c.take_f64()?,
            fibre: c.take_option_vec3()?,
        });
    }
    let nt = c.take_u32()? as usize;
    let mut tetrahedra = Vec::with_capacity(nt);
    for _ in 0..nt {
        tetrahedra.push([c.take_u32()?, c.take_u32()?, c.take_u32()?, c.take_u32()?]);
    }
    let ntrv = c.take_u32()? as usize;
    let mut tetra_rest_volumes = Vec::with_capacity(ntrv);
    for _ in 0..ntrv {
        tetra_rest_volumes.push(c.take_f64()?);
    }
    let ntri = c.take_u32()? as usize;
    let mut triangles = Vec::with_capacity(ntri);
    for _ in 0..ntri {
        triangles.push([c.take_u32()?, c.take_u32()?, c.take_u32()?]);
    }
    let solver = match c.take_u8()? {
        0 => SoftSolver::MassSpring,
        _ => {
            let iterations = c.take_u32()?;
            let compliance = c.take_f64()?;
            SoftSolver::Xpbd {
                iterations,
                compliance,
            }
        }
    };
    let gravity = c.take_vec()?;
    let sleeping = c.take_bool()?;
    let collide = c.take_bool()?;
    let particle_radius = c.take_f64()?;
    let wind = match c.take_u8()? {
        0 => None,
        _ => Some(sb_deserialize_wind(c)?),
    };
    let pressure = c.take_option_f64()?;
    let damping = c.take_f64()?;
    let substeps = c.take_u32()?;
    let tear = match c.take_u8()? {
        0 => Some(TearCriterion::Strain(c.take_f64()?)),
        1 => Some(TearCriterion::Stress(c.take_f64()?)),
        2 => Some(TearCriterion::Energy(c.take_f64()?)),
        _ => None,
    };
    let anisotropy = match c.take_u8()? {
        0 => None,
        _ => Some(c.take_vec()?),
    };
    let viscoelastic = match c.take_u8()? {
        0 => None,
        _ => Some(ViscoelasticParams {
            rate_coefficient: c.take_f64()?,
        }),
    };
    let temperature = match c.take_u8()? {
        0 => None,
        _ => Some(ThermalParams {
            temp: c.take_f64()?,
            ambient: c.take_f64()?,
            expansion: c.take_f64()?,
            stiffness_temp_coeff: c.take_f64()?,
        }),
    };
    let plasticity = match c.take_u8()? {
        0 => None,
        _ => Some(sb_deserialize_plasticity(c)?),
    };
    let self_collision = match c.take_u8()? {
        0 => None,
        _ => Some(sb_deserialize_self_collision(c)?),
    };
    let cross_collision = match c.take_u8()? {
        0 => None,
        _ => Some(sb_deserialize_self_collision(c)?),
    };
    let volume_conservation = c.take_option_f64()?;
    let cohesion = match c.take_u8()? {
        0 => None,
        _ => Some(sb_deserialize_cohesion(c)?),
    };
    let (corotated, tetra_rest_shapes) = match c.take_u8()? {
        0 => (None, Vec::new()),
        _ => {
            let k = c.take_f64()?;
            let n = c.take_u32()? as usize;
            let mut shapes = Vec::with_capacity(n);
            for _ in 0..n {
                let mut m = [[0.0f64; 3]; 3];
                for row in &mut m[..] {
                    for v in &mut row[..] {
                        *v = c.take_f64()?;
                    }
                }
                shapes.push(m);
            }
            (Some(k), shapes)
        }
    };
    let neo_hookean = c.take_option_f64()?;
    // Rest pose (version 3). A version-2 blob stops here, so it restores with no rest
    // pose recorded: the readers then fall back to the saved positions, which is all a
    // version-2 blob ever described.
    let rest_positions = if version >= 3 {
        let nr = c.take_u32()? as usize;
        if nr != 0 && nr != np {
            return None;
        }
        let mut rest = Vec::with_capacity(nr);
        for _ in 0..nr {
            rest.push(c.take_vec()?);
        }
        rest
    } else {
        Vec::new()
    };
    Some(SoftBody {
        particles,
        rest_positions,
        springs,
        distance_constraints,
        tetrahedra,
        tetra_rest_volumes,
        triangles,
        solver,
        gravity,
        sleeping,
        collide,
        particle_radius,
        wind,
        pressure,
        damping,
        substeps,
        tear,
        anisotropy,
        viscoelastic,
        temperature,
        plasticity,
        skin: None,
        skin_targets: Vec::new(),
        self_collision,
        cross_collision,
        volume_conservation,
        cohesion,
        corotated,
        tetra_rest_shapes,
        neo_hookean,
        // A restored body is a different topology than the mirror was built
        // from even when the blob describes the same counts, so it takes a
        // fresh revision and the mirror rebuilds on the next prepare.
        topology_revision: crate::rapier::soft_data::next_topology_revision(),
    })
}

/// Local aliases so the deserializer reads the exact field types without pulling
/// the fork's private struct names into scope. `Spring`/`DistanceConstraint` are
/// `Clone + Copy` with public fields, so we construct them field-by-field.
use crate::rapier::soft_data::DistanceConstraint as SoftDistance;
use crate::rapier::soft_data::SoftParticle;
use crate::rapier::soft_data::Spring as SoftSpring;

/// Check every topology index of a deserialized body against its particle count.
///
/// The solver indexes `particles[a]` directly (`soft_data.rs`), so a blob whose
/// spring / distance-constraint / tetrahedron / triangle indices point outside
/// the particle array would panic on every following `world_step` — one bad blob
/// would leave the world permanently unusable behind `ERR_INTERNAL`. The deserializer
/// therefore rejects such a blob instead of installing it, and names the first
/// offending element so the caller can tell a corrupt blob from a truncated one.
fn sb_topology_error(body: &SoftBody) -> Option<String> {
    let n = body.particles.len();
    for (i, s) in body.springs.iter().enumerate() {
        if s.a >= n || s.b >= n {
            return Some(format!(
                "spring {i} references particle {} of {n}",
                s.a.max(s.b)
            ));
        }
    }
    for (i, d) in body.distance_constraints.iter().enumerate() {
        if d.a >= n || d.b >= n {
            return Some(format!(
                "distance constraint {i} references particle {} of {n}",
                d.a.max(d.b)
            ));
        }
    }
    for (i, t) in body.tetrahedra.iter().enumerate() {
        if let Some(&v) = t.iter().find(|&&v| v as usize >= n) {
            return Some(format!("tetrahedron {i} references particle {v} of {n}"));
        }
    }
    for (i, t) in body.triangles.iter().enumerate() {
        if let Some(&v) = t.iter().find(|&&v| v as usize >= n) {
            return Some(format!("triangle {i} references particle {v} of {n}"));
        }
    }
    None
}

/// Upper bound on particles accepted by `soft_body_build_tetra_mesh` (bare
/// pointer + count, so the count is the only checkable input).
const MAX_TETRA_PARTICLES: usize = 1_000_000;
/// Upper bound on tetrahedron indices (4 per tetrahedron) accepted by
/// `soft_body_build_tetra_mesh`.
const MAX_TETRA_INDICES: usize = 4_000_000;

/// Return the exact serialized size (in bytes) of a soft body's state, or
/// `u32::MAX` if `world` is null or `id` is unknown. Allocate a buffer of this
/// size before calling [`soft_body_save_state`].
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_state_size(world: *const WorldHandle, id: u32) -> u32 {
    ffi_guard(u32::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_state_size: world is null");
            return u32::MAX;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_state_size: unknown id");
            return u32::MAX;
        };
        let mut buf = Vec::new();
        sb_serialize_body(&mut buf, body);
        // size is exact: serialize once to measure; this is O(state) but cheap.
        buf.len() as u32
    })
}

/// Serialize a soft body's full state into `out` (capacity `out_capacity` bytes).
///
/// Returns `Bool::TRUE` on success, or `Bool::FALSE` if `world`/`id` is invalid or
/// the buffer is too small (`ERR_CAPACITY`). Call [`soft_body_state_size`] first to
/// size the buffer. The blob is portable across bodies (feed it to
/// [`soft_body_restore_state`] on the same or a new id).
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_save_state(
    world: *const WorldHandle,
    id: u32,
    out: *mut u8,
    out_capacity: u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_save_state: world is null");
            return Bool::FALSE;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_save_state: unknown id");
            return Bool::FALSE;
        };
        let mut buf = Vec::new();
        sb_serialize_body(&mut buf, body);
        let needed = buf.len();
        if needed > out_capacity as usize {
            set_error(ERR_CAPACITY, "soft_body_save_state: buffer too small");
            return Bool::FALSE;
        }
        let out_slice = unsafe { std::slice::from_raw_parts_mut(out, needed) };
        out_slice.copy_from_slice(&buf);
        clear_error();
        Bool::TRUE
    })
}

/// Restore a soft body's full state from `data` (length `data_len` bytes) into the
/// body `id`. The body must already exist (created with [`soft_body_create`]); this
/// replaces its entire state. Returns `Bool::FALSE` on a null world / unknown id /
/// buffer underflow / magic-or-version mismatch / a topology index outside the
/// particle array (`ERR_INVALID_ARGUMENT`). A corrupt blob never leaves a
/// half-built body —the whole state is built in a temporary first, then swapped
/// in via `get_mut`.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_restore_state(
    world: *mut WorldHandle,
    id: u32,
    data: *const u8,
    data_len: u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_restore_state: world is null");
            return Bool::FALSE;
        };
        let sid = SoftBodyId(id);
        if world.inner.soft_bodies.get(sid).is_none() {
            set_error(ERR_NOT_FOUND, "soft_body_restore_state: unknown id");
            return Bool::FALSE;
        }
        if data.is_null() {
            set_error(ERR_NULL_POINTER, "soft_body_restore_state: data is null");
            return Bool::FALSE;
        }
        let src = unsafe { std::slice::from_raw_parts(data, data_len as usize) };
        let mut cursor = SbCursor::new(src);
        let mut restored = match sb_deserialize_body(&mut cursor) {
            Some(b) => b,
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_body_restore_state: corrupt blob (bad magic/version/truncated)",
                );
                return Bool::FALSE;
            }
        };
        // Structural check before the blob is installed: an index outside the
        // particle array is not a "slightly wrong" body, it is one the solver
        // panics on every frame.
        if let Some(reason) = sb_topology_error(&restored) {
            set_error(
                ERR_INVALID_ARGUMENT,
                &format!("soft_body_restore_state: corrupt blob, {reason}"),
            );
            return Bool::FALSE;
        }
        // Swap the whole rebuilt body in. `collide` is preserved from the blob; if
        // the body was collision-coupled its proxy table is keyed by id and still
        // valid, so this is consistent.
        // A version-2 blob carries no rest pose. Its saved pose is the only shape the
        // blob describes, so record it as the rest pose now: the alternative is to
        // leave the record empty and let the first rebuild adopt whatever pose the body
        // has reached by then, which is strictly worse information.
        restored.ensure_rest_positions();
        // The id was validated above; a miss here is a race against another
        // entry point removing the body inside this call, reported as
        // ERR_NOT_FOUND rather than unwrapped into ffi_guard's "internal panic".
        let Some(target) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_restore_state: unknown id");
            return Bool::FALSE;
        };
        *target = restored;
        clear_error();
        Bool::TRUE
    })
}

/// Remove a soft body's collision proxies.
///
/// Each proxy is a real dynamic `RigidBody` plus a ball `Collider` inserted into
/// the world, so dropping the `SoftBodySet` slot without this leaves invisible
/// solid balls behind. Shared by `soft_body_enable_collision(false)` and by the
/// full teardown below.
fn remove_soft_body_proxies(world: &mut WorldHandle, id: u32) {
    if let Some(proxies) = world.inner.soft_body_proxies.remove(&id) {
        for ph in proxies.into_iter().flatten() {
            world.inner.bodies.remove(
                ph,
                &mut world.inner.islands,
                &mut world.inner.colliders,
                &mut world.inner.impulse_joints,
                &mut world.inner.multibody_joints,
                &mut world.inner.upstream_soft_bodies,
                false,
            );
        }
    }
}

/// Remove every side table that belongs to a soft body: proxies, LBS skin
/// binding, and voxel-edit metadata.
///
/// `soft_body_destroy` used to drop only the `SoftBodySet` slot. `world_step`
/// skips ids that are no longer in `soft_bodies`, so the proxies stopped being
/// driven —but they stayed in the world as dynamic colliders, i.e. a destroyed
/// 512×512 cloth kept ~262k invisible solid balls shoving the rest of the
/// scene around. `skin_bindings` / `voxel_soft_meta` were never removed at all,
/// so they leaked for the lifetime of the world.
fn teardown_soft_body(world: &mut WorldHandle, id: u32) {
    remove_soft_body_proxies(world, id);
    world.inner.skin_bindings.remove(&id);
    world.inner.voxel_soft_meta.remove(&id);
}

#[unsafe(no_mangle)]
pub extern "C" fn soft_body_destroy(world: *mut WorldHandle, id: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_destroy: world is null");
            return Bool::FALSE;
        };
        let sid = SoftBodyId(id);
        if world.inner.soft_bodies.remove(sid) {
            teardown_soft_body(world, id);
            clear_error();
            Bool::TRUE
        } else {
            set_error(ERR_NOT_FOUND, "soft_body_destroy: unknown id");
            Bool::FALSE
        }
    })
}

// ── Phase 5i: topology read-back (for rendering) ─────────────────────────────
//
// The three FFIs copy a soft body's "current state + topology" into a
// caller-provided buffer in one shot, so the render layer (the Minecraft side) can
// pull and rebuild the mesh every frame without calling `soft_body_get_particle`
// per particle. Semantics follow `world_dynamic_body_snapshot`: the caller
// allocates a buffer large enough for `capacity`, the FFI writes the first
// `min(count, capacity)` elements and returns the *real* element count (so the
// caller can grow and retry when capacity was short). Every function returns 0
// idempotently for out-of-range values / null pointers instead of panicking.

/// Bulk read-back of particles: position (world-space) + inverse mass (0 = pinned).
/// `out_pos` must have room for at least `capacity` `Vec3`s; `out_inv_mass` for at
/// least `capacity` `f64`s. A null out-parameter skips that channel (only non-null
/// channels are written), but the total particle count is still returned.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_read_particles(
    world: *const WorldHandle,
    id: u32,
    out_pos: *mut Vec3,
    out_inv_mass: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_read_particles: world is null");
            return 0;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_read_particles: unknown id");
            return 0;
        };
        let n = body.particles.len();
        let cap = capacity as usize;
        if !out_pos.is_null() && cap > 0 {
            let slice = unsafe { std::slice::from_raw_parts_mut(out_pos, cap) };
            for (i, p) in body.particles.iter().enumerate().take(cap) {
                slice[i] = vec3_from_rapier(p.pos);
            }
        }
        if !out_inv_mass.is_null() && cap > 0 {
            let slice = unsafe { std::slice::from_raw_parts_mut(out_inv_mass, cap) };
            for (i, p) in body.particles.iter().enumerate().take(cap) {
                slice[i] = p.inv_mass;
            }
        }
        clear_error();
        n as u32
    })
}

/// Bulk read-back of edges (springs + distance constraints merged). Every edge is 2
/// `u32` particle indices. `out_edges` must have room for at least `capacity`
/// `u32`s (i.e. `capacity/2` edges). Edge order: all springs first, then all
/// distance_constraints (together with `soft_body_read_tetrahedra` this lets the
/// render layer tell soft edges from hard ones, if it needs to).
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_read_edges(
    world: *const WorldHandle,
    id: u32,
    out_edges: *mut u32,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_read_edges: world is null");
            return 0;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_read_edges: unknown id");
            return 0;
        };
        let total_edges = body.springs.len() + body.distance_constraints.len();
        let cap = capacity as usize;
        if !out_edges.is_null() && cap > 0 {
            let slice = unsafe { std::slice::from_raw_parts_mut(out_edges, cap) };
            let mut w = 0usize;
            for s in body.springs.iter() {
                if w + 2 > cap {
                    break;
                }
                slice[w] = s.a as u32;
                slice[w + 1] = s.b as u32;
                w += 2;
            }
            for d in body.distance_constraints.iter() {
                if w + 2 > cap {
                    break;
                }
                slice[w] = d.a as u32;
                slice[w + 1] = d.b as u32;
                w += 2;
            }
        }
        clear_error();
        total_edges as u32
    })
}

/// Bulk read-back of tetrahedra (XPBD volume-constraint cells). Every tetrahedron is
/// 4 `u32` particle indices. `out_tets` must have room for at least `capacity`
/// `u32`s (i.e. `capacity/4` tetrahedra).
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_read_tetrahedra(
    world: *const WorldHandle,
    id: u32,
    out_tets: *mut u32,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_read_tetrahedra: world is null");
            return 0;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_read_tetrahedra: unknown id");
            return 0;
        };
        let n = body.tetrahedra.len();
        let cap = capacity as usize;
        if !out_tets.is_null() && cap > 0 {
            let slice = unsafe { std::slice::from_raw_parts_mut(out_tets, cap) };
            for (i, t) in body.tetrahedra.iter().enumerate().take(cap / 4) {
                let base = i * 4;
                slice[base] = t[0];
                slice[base + 1] = t[1];
                slice[base + 2] = t[2];
                slice[base + 3] = t[3];
            }
        }
        clear_error();
        n as u32
    })
}

/// Phase 6 — cloth: bulk read-back of triangle faces (shell topology). Every
/// triangle is 3 `u32` particle indices. `out_tris` must have room for at least
/// `capacity` `u32`s (i.e. `capacity/3` triangles). Together with
/// `soft_body_read_edges` this lets the render layer tell structural edges from
/// bending edges.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_read_triangles(
    world: *const WorldHandle,
    id: u32,
    out_tris: *mut u32,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_read_triangles: world is null");
            return 0;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_read_triangles: unknown id");
            return 0;
        };
        let n = body.triangles.len();
        let cap = capacity as usize;
        if !out_tris.is_null() && cap > 0 {
            let slice = unsafe { std::slice::from_raw_parts_mut(out_tris, cap) };
            for (i, t) in body.triangles.iter().enumerate().take(cap / 3) {
                let base = i * 3;
                slice[base] = t[0];
                slice[base + 1] = t[1];
                slice[base + 2] = t[2];
            }
        }
        clear_error();
        n as u32
    })
}

#[unsafe(no_mangle)]
/// Phase 27 (B7): exports the soft body's true triangle surface mesh (not the
/// per-particle Ball proxy approximation). Writes up to `vert_cap` vertices (3 f64
/// each) into `out_verts` and up to `tri_cap` triangle indices (3 u32 each) into
/// `out_tris`. Returns the vertex count (so the caller can size its buffers); either
/// buffer may be null to query sizes only. Triangle count comes from
/// `soft_body_read_surface_triangle_count`. This enables mesh-level collision queries
/// (ray-cast, closest-point projection vs static terrain) against the actual surface.
pub extern "C" fn soft_body_read_surface_mesh(
    world: *const WorldHandle,
    id: u32,
    out_verts: *mut f64,
    vert_cap: u32,
    out_tris: *mut u32,
    tri_cap: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_body_read_surface_mesh: world is null",
            );
            return 0;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_read_surface_mesh: unknown id");
            return 0;
        };
        let vcap = vert_cap as usize;
        if !out_verts.is_null() && vcap > 0 {
            let slice = unsafe { std::slice::from_raw_parts_mut(out_verts, vcap) };
            for (i, part) in body.particles.iter().enumerate().take(vcap / 3) {
                let base = i * 3;
                slice[base] = part.pos.x;
                slice[base + 1] = part.pos.y;
                slice[base + 2] = part.pos.z;
            }
        }
        let tcap = tri_cap as usize;
        if !out_tris.is_null() && tcap > 0 {
            let slice = unsafe { std::slice::from_raw_parts_mut(out_tris, tcap) };
            for (i, tri) in body.triangles.iter().enumerate().take(tcap / 3) {
                let base = i * 3;
                slice[base] = tri[0];
                slice[base + 1] = tri[1];
                slice[base + 2] = tri[2];
            }
        }
        clear_error();
        body.particles.len() as u32
    })
}

#[unsafe(no_mangle)]
/// Phase 27 (B7): returns the triangle count of a soft body's surface mesh.
pub extern "C" fn soft_body_read_surface_triangle_count(world: *const WorldHandle, id: u32) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_body_read_surface_triangle_count: world is null",
            );
            return 0;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get(sid) else {
            set_error(
                ERR_NOT_FOUND,
                "soft_body_read_surface_triangle_count: unknown id",
            );
            return 0;
        };
        clear_error();
        body.triangles.len() as u32
    })
}

/// Compatibility entry kept for ABI stability — **not a per-body solver**.
///
/// Soft-body solving has exactly one implementation: the upstream XPBD solve
/// that `world_step` runs (`soft_upstream::prepare` → `pipeline.step` →
/// `soft_upstream::collect`). `soft_data::SoftBody` carries no integrator of its
/// own, and the only solve entry in the crate takes the whole world, so this
/// entry cannot advance one body without either duplicating the solver or
/// stepping every other body behind the host's back.
///
/// It is therefore **reserved for a host-side integrator / a future per-body
/// solver and is not provided today**: the entry validates its arguments and
/// then always reports `ERR_UNSUPPORTED` naming `world_step`, instead of
/// returning success without moving the body. The name and signature are part of
/// the published C ABI and do not change.
///
/// A host that integrates a soft body itself owns the state: the ABI offers
/// [`soft_body_read_particles`] for the read side and
/// [`soft_body_save_state`] / [`soft_body_restore_state`] to install a full
/// state back (there is no per-particle position setter).
///
/// # Returns
/// `ERR_NULL_POINTER` for a null world, `ERR_NOT_FOUND` for an unknown `id`,
/// otherwise `ERR_UNSUPPORTED`. `dt` is accepted for ABI compatibility and
/// ignored; it is not validated because no integration happens.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_step_mass_spring(world: *mut WorldHandle, id: u32, dt: f64) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_body_step_mass_spring: world is null",
            );
            return ERR_NULL_POINTER;
        };
        let sid = SoftBodyId(id);
        if world.inner.soft_bodies.get(sid).is_none() {
            set_error(ERR_NOT_FOUND, "soft_body_step_mass_spring: unknown id");
            return ERR_NOT_FOUND;
        }
        let _ = dt;
        set_error(
            ERR_UNSUPPORTED,
            "soft_body_step_mass_spring: per-body stepping is not provided; \
             the soft-body solve runs inside world_step",
        );
        ERR_UNSUPPORTED
    })
}

/// Compatibility entry for the historical backward-Euler comparison path
/// (`soft_body_step_mass_spring` = explicit, this = implicit).
///
/// Both paths were part of the fork's per-body `SoftBody::step`, which no longer
/// exists: solving is unified into `world_step` (one upstream XPBD solve for the
/// whole world). Like [`soft_body_step_mass_spring`], this entry is **reserved
/// for a host-side integrator and is not provided today**, and it reports
/// `ERR_UNSUPPORTED` after validating `world` and `id` rather than pretending to
/// have advanced the body. The name and signature are part of the published
/// C ABI and do not change.
///
/// # Returns
/// `ERR_NULL_POINTER` for a null world, `ERR_NOT_FOUND` for an unknown `id`,
/// otherwise `ERR_UNSUPPORTED`. `dt` is accepted for ABI compatibility and
/// ignored; it is not validated because no integration happens.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_step_implicit(world: *mut WorldHandle, id: u32, dt: f64) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_step_implicit: world is null");
            return ERR_NULL_POINTER;
        };
        let sid = SoftBodyId(id);
        if world.inner.soft_bodies.get(sid).is_none() {
            set_error(ERR_NOT_FOUND, "soft_body_step_implicit: unknown id");
            return ERR_NOT_FOUND;
        }
        let _ = dt;
        set_error(
            ERR_UNSUPPORTED,
            "soft_body_step_implicit: per-body stepping is not provided; \
             the soft-body solve runs inside world_step",
        );
        ERR_UNSUPPORTED
    })
}

// ── Phase 22: per-edge stress / tension read-out (for the render layer / upper logic only, does not touch the solver) ──
//
// Soft bodies can now read back positions / topology (read_particles / read_edges
// / read_tetrahedra / read_triangles), but there is **no per-edge tension** — debug
// visualisation (colour-mapping stress) and "tear risk" logic have to compute edge
// lengths themselves. This adds a pure read-out FFI: for every structural edge
// (springs + XPBD distance constraints) it returns the normalised strain
// strain = (len - rest) / rest (rest==0 → 0.0). The length is computed on the fly
// from the existing particle positions; it does not change the fork or the solver
// and follows the marshalling shape of read_edges.

/// Read per-edge normalized strain (stress proxy) for a soft body.
///
/// Edges are enumerated in the same order as [`soft_body_read_edges`]: every
/// `Spring` first, then every `DistanceConstraint`. For each edge the function
/// writes `strain = (current_len - rest) / rest` (0.0 when `rest == 0`) into
/// `out_strain[..]`. Returns the total edge count (so the caller can size its
/// buffer); when `out_strain` is null or `capacity` is 0 the count is returned
/// without writing.
///
/// This is a pure read-out for debug visualisation / "tear risk" UI; it does
/// not affect the solver. Symmetry / determinism are irrelevant because no state
/// is mutated.
///
/// # Safety
/// `world` must be a valid world pointer. `out_strain` must point to an array of
/// at least `capacity` `f64` elements when non-null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_read_stress(
    world: *const WorldHandle,
    id: u32,
    out_strain: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_read_stress: world is null");
            return 0;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_read_stress: unknown id");
            return 0;
        };
        let total = body.springs.len() + body.distance_constraints.len();
        let cap = capacity as usize;
        if !out_strain.is_null() && cap > 0 {
            let slice = unsafe { std::slice::from_raw_parts_mut(out_strain, cap) };
            let mut w = 0usize;
            for s in body.springs.iter() {
                if w >= cap {
                    break;
                }
                let len = (body.particles[s.a].pos - body.particles[s.b].pos).length();
                let rest = s.rest_length;
                slice[w] = if rest > 0.0 { (len - rest) / rest } else { 0.0 };
                w += 1;
            }
            for d in body.distance_constraints.iter() {
                if w >= cap {
                    break;
                }
                let len = (body.particles[d.a].pos - body.particles[d.b].pos).length();
                let rest = d.rest;
                slice[w] = if rest > 0.0 { (len - rest) / rest } else { 0.0 };
                w += 1;
            }
        }
        clear_error();
        total as u32
    })
}

// ── Phase 23a: rest-length scaling (pure state scaling, for breathing / growth / squash animations) ──
//
// The existing FFI can add springs / distance constraints and set stiffnesses, but
// **cannot scale rest lengths globally** — animations such as "breathing", "muscle
// contraction" or "being squeezed and stretched" could only be done one edge at a
// time, or not at all (an XPBD distance constraint's rest is captured when it is
// added). This adds pure state scaling: multiply every spring rest_length and every
// distance-constraint rest by factor. It does not change the fork or the solver and,
// like Phase 22, is a pure mps-core addition.

/// Uniformly scale the rest length of every structural edge (springs + XPBD
/// distance constraints) in a soft body by `factor`.
///
/// This is a one-shot state mutation (not a per-step force): it multiplies each
/// `Spring::rest_length` and `DistanceConstraint::rest` by `factor`. It is the
/// cheap primitive behind "breathing" / "muscle contraction" / "squeeze-stretch"
/// effects —previously users had to retune every edge by hand. `factor` must be
/// strictly positive; a non-positive value returns `ERR_INVALID_ARGUMENT` and
/// touches nothing.
///
/// Returns the number of edges scaled (springs + distance constraints), or 0 on
/// null world / unknown id / invalid factor.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_scale_rest_length(
    world: *mut WorldHandle,
    id: u32,
    factor: f64,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_body_scale_rest_length: world is null",
            );
            return 0;
        };
        if !factor.is_finite() || factor <= 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_scale_rest_length: factor must be > 0",
            );
            return 0;
        }
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_scale_rest_length: unknown id");
            return 0;
        };
        let n = body.springs.len() + body.distance_constraints.len();
        for s in body.springs.iter_mut() {
            s.rest_length *= factor;
        }
        for d in body.distance_constraints.iter_mut() {
            d.rest *= factor;
        }
        clear_error();
        n as u32
    })
}

// ── Phase 23b: per-triangle normal read-back (pure read-only, for render-layer lighting / debug visualisation) ──
//
// To light soft bodies / cloth correctly the render layer needs per-triangle
// normals. Triangle topology can already be read back (read_triangles), but the
// normals had to be computed by the upper layer from particle positions. This adds
// a pure read-only read-back: compute each triangle's normal on the fly
// ((p1-p0)×(p2-p0), normalised) and write 3 f64s. The vectors are computed from the
// existing particle positions; it does not change the fork or the solver and shares
// its origin with the Phase 22 stress read-back.

/// Read per-triangle unit normals for a soft body.
///
/// Triangles are enumerated in the order returned by [`soft_body_read_triangles`].
/// For each triangle `T = (i0, i1, i2)` the function writes the unit normal
/// `(p1 - p0) × (p2 - p0)` normalized into `out_normals[3*k .. 3*k+3]`. Returns
/// the triangle count (so the caller can size its buffer); when `out_normals` is
/// null or `capacity` is 0 the count is returned without writing. Degenerate
/// triangles yield a zero normal, and so does a triangle whose vertex indices
/// fall outside the body's particle array: that case also reports `ERR_INTERNAL`
/// (inconsistent topology) and still returns the triangle count, so every slot
/// the caller may read has been written instead of panicking.
///
/// Pure read-out for rendering / debug visualisation; does not affect the solver.
///
/// # Safety
/// `world` must be a valid world pointer. `out_normals` must point to an array of
/// at least `capacity` `f64` elements when non-null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_read_normals(
    world: *const WorldHandle,
    id: u32,
    out_normals: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_read_normals: world is null");
            return 0;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_read_normals: unknown id");
            return 0;
        };
        let n = body.triangles.len();
        let cap = capacity as usize;
        if !out_normals.is_null() && cap > 0 {
            let slice = unsafe { std::slice::from_raw_parts_mut(out_normals, cap) };
            let mut out_of_range = 0usize;
            for (k, t) in body.triangles.iter().enumerate().take(cap / 3) {
                let base = k * 3;
                // Index through `get`: a triangle whose vertex index falls outside
                // the particle array means the body's topology and its particle list
                // disagree. Direct indexing would panic inside the FFI call, so the
                // triangle is reported and yields a zero normal (the same value a
                // degenerate triangle gets), keeping the written count equal to the
                // returned count.
                let (Some(p0), Some(p1), Some(p2)) = (
                    body.particles.get(t[0] as usize),
                    body.particles.get(t[1] as usize),
                    body.particles.get(t[2] as usize),
                ) else {
                    out_of_range += 1;
                    slice[base] = 0.0;
                    slice[base + 1] = 0.0;
                    slice[base + 2] = 0.0;
                    continue;
                };
                let (p0, p1, p2) = (p0.pos, p1.pos, p2.pos);
                let nrm = (p1 - p0).cross(p2 - p0);
                let len = nrm.length();
                let (nx, ny, nz) = if len > 1e-12 {
                    let inv = 1.0 / len;
                    (nrm.x * inv, nrm.y * inv, nrm.z * inv)
                } else {
                    (0.0, 0.0, 0.0)
                };
                slice[base] = nx;
                slice[base + 1] = ny;
                slice[base + 2] = nz;
            }
            if out_of_range > 0 {
                set_error(
                    ERR_INTERNAL,
                    &format!(
                        "soft_body_read_normals: {out_of_range} triangle(s) reference particles outside the body"
                    ),
                );
                return n as u32;
            }
        }
        clear_error();
        n as u32
    })
}

// ── Phase 25 #1: contact-force read-back (pure mps-core, zero fork changes) ──────────
//
// soft_body_collision gives every free particle a proxy dynamic rigid body + Ball
// collider; rapier's narrow phase computes contact forces on the proxy. Here
// ContactPair::total_impulse() is accumulated on every proxy collider and written
// back as each particle's net contact-force vector. Pure read-only, it does not
// change the solver and shares its origin with the Phase 22 stress and Phase 23
// normal read-backs. With collide==false or no proxy everything is 0, and the
// particle count is returned (same convention as read_normals: when capacity is
// short, only cap entries are written).

/// Read the per-particle net contact force for a collision-coupled soft body.
///
/// For each free particle that has a proxy collider, the function sums the
/// `ContactPair::total_impulse` over every active contact pair touching that
/// collider, writing the net force vector into `out_fx/out_fy/out_fz[k]`. This is
/// the contact reaction the soft body exerts/feels through its proxy colliders —
/// the primitive behind "step on a soft cushion and get pushed back up" logic.
///
/// Returns the particle count (so the caller can size its buffer); when `out_fx`
/// is null or `capacity` is 0 the count is returned without writing. Bodies with
/// `collide == false` (no proxies) yield zero force for every particle. Pure
/// read-out: does not affect the solver.
///
/// # Safety
/// `world` must be a valid world pointer. `out_fx/out_fy/out_fz` must each point
/// to an array of at least `capacity` `f64` elements when non-null.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_read_contact_force(
    world: *const WorldHandle,
    id: u32,
    out_fx: *mut f64,
    out_fy: *mut f64,
    out_fz: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_body_read_contact_force: world is null",
            );
            return 0;
        };
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_read_contact_force: unknown id");
            return 0;
        };
        let n = body.particles.len();
        let cap = capacity as usize;

        // Accumulator per particle, reused whether or not we write it out.
        let mut fx = vec![0.0f64; n];
        let mut fy = vec![0.0f64; n];
        let mut fz = vec![0.0f64; n];

        // Only collision-coupled bodies have proxies; everything else is zero.
        if let Some(proxies) = world.inner.soft_body_proxies.get(&id) {
            // Map collider handle -> owning particle index (proxy colliders only).
            let mut col_to_particle: std::collections::HashMap<ColliderHandle, usize> =
                std::collections::HashMap::new();
            for (i, ph) in proxies.iter().enumerate() {
                let Some(rb_h) = ph else {
                    continue;
                };
                let Some(rb) = world.inner.bodies.get(*rb_h) else {
                    continue;
                };
                for c in rb.colliders() {
                    col_to_particle.insert(*c, i);
                }
            }
            for pair in world.inner.narrow_phase.contact_pairs() {
                let imp = pair.total_impulse();
                // Force on collider2 = +imp, on collider1 = -imp (Newton's 3rd law;
                // `total_impulse` is the force on collider2, pointing from c1 to c2).
                if let Some(&i1) = col_to_particle.get(&pair.collider1) {
                    fx[i1] -= imp.x;
                    fy[i1] -= imp.y;
                    fz[i1] -= imp.z;
                }
                if let Some(&i2) = col_to_particle.get(&pair.collider2) {
                    fx[i2] += imp.x;
                    fy[i2] += imp.y;
                    fz[i2] += imp.z;
                }
            }
        }

        if !out_fx.is_null() && !out_fy.is_null() && !out_fz.is_null() && cap > 0 {
            let m = cap.min(n);
            let sx = unsafe { std::slice::from_raw_parts_mut(out_fx, cap) };
            let sy = unsafe { std::slice::from_raw_parts_mut(out_fy, cap) };
            let sz = unsafe { std::slice::from_raw_parts_mut(out_fz, cap) };
            sx[..m].copy_from_slice(&fx[..m]);
            sy[..m].copy_from_slice(&fy[..m]);
            sz[..m].copy_from_slice(&fz[..m]);
        }
        clear_error();
        n as u32
    })
}

// ── Phase 24: expose XPBD/MassSpring substeps (touches the fork: the SoftBody.substeps field) ──
//
// The solver's step_xpbd / step_mass_spring currently run a single substep (the
// frame dt is projected in one go). With substeps exposed, each frame's dt is split
// into n equal parts and projected independently per substep, so stiff materials /
// high compliance converge faster and more stably. The change lives in the fork's
// SoftBody::step loop + set_substeps; mps-core only mirrors one FFI. n==0 is
// rejected (the previous value is kept), matching the guard on the fork side.

/// Set the extra solver iterations applied at end-of-step sync for a soft body.
///
/// Official semantics: `n` (clamped to the engine's `max_extra_substeps` cap of 4)
/// extra constraint-projection passes are run on top of the base solver iterations
/// at the end of each step. This is *not* a time subdivision of the frame `dt`:
/// the frame is still integrated once. Higher `n` improves convergence of stiff /
/// high-compliance edges at extra CPU cost. `n == 0` is rejected and leaves the
/// previous value unchanged.
///
/// Returns the new substep count, or 0 on null world / unknown id / invalid `n`.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_substeps(world: *mut WorldHandle, id: u32, n: u32) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_set_substeps: world is null");
            return 0;
        };
        if n == 0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_substeps: n must be >= 1",
            );
            return 0;
        }
        let sid = SoftBodyId(id);
        let Some(body) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_set_substeps: unknown id");
            return 0;
        };
        body.set_substeps(n);
        clear_error();
        body.substeps
    })
}

// ── Phase 5d: chunk destruction → soft-body rebuild interlock (Minecraft loop) ──

//
// After the voxel terrain reports a `set_cell` destruction event, the upper layer
// calls this FFI: it maps the excavated cell (cx,cy,cz) through `voxel_soft_meta` to
// the matching particle index, calls `SoftBody::remove_particle` to delete that
// particle plus its springs/constraints, and rebuilds the mapping in place (the
// remaining indices shift with remove_particle). The soft body keeps simulating on
// the new topology — this is the atomic operation behind "break a block → the soft
// body collapses".

/// Dig out a single voxel cell of a soft body built via `soft_body_voxel_build`,
/// removing the particle that occupies it (plus its incident springs/constraints)
/// and rebuilding the voxel→particle map so further digs stay consistent.
///
/// Returns `Bool::TRUE` on success. `Bool::FALSE` if the body/id is unknown, the
/// cell is out of bounds, or the cell is already empty/dug.
///
/// # Safety
/// `world` must be a valid world pointer returned by `world_create`.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_voxel_dig(
    world: *mut WorldHandle,
    id: u32,
    cell_x: u32,
    cell_y: u32,
    cell_z: u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_voxel_dig: world is null");
            return Bool::FALSE;
        };
        soft_body_voxel_dig_inner(world, id, cell_x, cell_y, cell_z)
    })
}

/// Core of [`soft_body_voxel_dig`] operating on an already-unwrapped world
/// handle. Exposed as `pub(crate)` so `collider_voxel_edit` can propagate a
/// terrain dig to overlapping soft bodies (Phase 5g) without re-wrapping the
/// raw pointer.
pub(crate) fn soft_body_voxel_dig_inner(
    world: &mut WorldHandle,
    id: u32,
    cell_x: u32,
    cell_y: u32,
    cell_z: u32,
) -> Bool {
    let sid = SoftBodyId(id);
    let Some(body) = world.inner.soft_bodies.get_mut(sid) else {
        set_error(ERR_NOT_FOUND, "soft_body_voxel_dig: unknown id");
        return Bool::FALSE;
    };
    let Some(meta) = world.inner.voxel_soft_meta.get_mut(&id) else {
        set_error(
            ERR_NOT_FOUND,
            "soft_body_voxel_dig: body has no voxel mapping",
        );
        return Bool::FALSE;
    };
    // cell_linear uses the same layout as VoxelGrid::index / soft_body_voxel_build.
    if cell_x as usize >= meta.sx || cell_y as usize >= meta.sy || cell_z as usize >= meta.sz {
        set_error(
            ERR_INVALID_ARGUMENT,
            "soft_body_voxel_dig: cell out of bounds",
        );
        return Bool::FALSE;
    }
    let cell_linear = cell_x as usize + meta.sx * (cell_z as usize + meta.sz * cell_y as usize);
    let p_idx = match meta.map.get(cell_linear).copied() {
        Some(v) if v >= 0 => v as usize,
        _ => {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_voxel_dig: cell is empty or already dug",
            );
            return Bool::FALSE;
        }
    };
    if !body.remove_particle(p_idx) {
        set_error(
            ERR_INVALID_ARGUMENT,
            "soft_body_voxel_dig: remove_particle failed",
        );
        return Bool::FALSE;
    }
    // Rebuild the map: the dug cell becomes -1; every surviving index that was
    // > p_idx shifts down by one (mirrors SoftBody::remove_particle).
    for m in meta.map.iter_mut() {
        if *m == p_idx as i64 {
            *m = -1;
        } else if *m > p_idx as i64 {
            *m -= 1;
        }
    }
    clear_error();
    Bool::TRUE
}

/// Phase 5g: when a voxel collider cell is dug (set to empty), propagate the
/// dig to every soft body whose voxel grid overlaps that world-space cell. For
/// each soft body we convert the dug cell's world-center into the soft body's
/// own cell coordinates (stored in `VoxelSoftMeta.origin` / `voxel_size`) and
/// call `soft_body_voxel_dig_inner`. Digs are best-effort and idempotent: a
/// soft cell that is already empty/dug simply returns `Bool::FALSE` without
/// disturbing the body.
///
/// Must be called when no other borrow of `world.inner` (e.g. a `VoxelCache`)
/// is live, since it mutates `soft_bodies` + `voxel_soft_meta`.
pub(crate) fn propagate_dig_to_soft_bodies(world: &mut WorldHandle, world_center: Vec3) {
    // Snapshot the ids first to keep the borrow of `voxel_soft_meta` short.
    let ids: Vec<u32> = world.inner.voxel_soft_meta.keys().copied().collect();
    for id in ids {
        let (sx, sy, sz, origin, voxel_size) = {
            let meta = match world.inner.voxel_soft_meta.get(&id) {
                Some(m) => m,
                None => continue,
            };
            (meta.sx, meta.sy, meta.sz, meta.origin, meta.voxel_size)
        };
        if !voxel_size.is_finite() || voxel_size <= 0.0 {
            continue;
        }
        // World-center → soft-body cell coordinate (uniform grid).
        let scx = ((world_center.x - origin.x) / voxel_size - 0.5).round() as i64;
        let scy = ((world_center.y - origin.y) / voxel_size - 0.5).round() as i64;
        let scz = ((world_center.z - origin.z) / voxel_size - 0.5).round() as i64;
        if scx < 0
            || scy < 0
            || scz < 0
            || scx as usize >= sx
            || scy as usize >= sy
            || scz as usize >= sz
        {
            continue;
        }
        soft_body_voxel_dig_inner(world, id, scx as u32, scy as u32, scz as u32);
    }
}

// ── Phase 5f: soft-body/rigid-body collision (proxy collider bridge) ─────────
//
// Every free particle (inv_mass > 0) gets a dynamic `RigidBody` + `Ball` collider
// (a proxy, `gravity_scale = 0`, mass = 1/inv_mass). Before the rigid step,
// `world_step` writes the particle forces/pose into the proxy; the narrow
// phase/contact then acts on the proxy naturally, and after the step the proxy's
// post-contact pose is read back into the particle — so soft bodies are blocked,
// bounced and stacked by terrain/entities. It fully reuses the existing contact
// machinery and does not change the rapier solver. With `SoftBody.collide` set to
// true, `SoftBody::step` skips self-integration (the proxy drives the position).
// Pinned particles (inv_mass == 0) get no proxy; their position is fixed
// externally.

/// Enable or disable rigid-body collision coupling for a soft body.
///
/// Borrow-taking implementation behind `soft_body_enable_collision`, so an
/// in-crate caller that already holds the world gate (for example the rope-knot
/// builder) can enable coupling without re-entering the FFI.
///
/// Returns `Bool::TRUE` on success.
pub(crate) fn soft_body_enable_collision_impl(
    world: &mut WorldHandle,
    id: u32,
    particle_radius: f64,
    enabled: Bool,
) -> Bool {
    let sid = SoftBodyId(id);
    // Validate up front, and without holding a `&mut` into `soft_bodies`:
    // the proxy teardown below mutates `bodies`/`colliders`, and a live
    // field borrow of `soft_bodies` would make that a double borrow.
    let particle_count = match world.inner.soft_bodies.get(sid) {
        Some(body) => body.particles.len(),
        None => {
            set_error(ERR_NOT_FOUND, "soft_body_enable_collision: unknown id");
            return Bool::FALSE;
        }
    };
    if particle_radius <= 0.0 || !particle_radius.is_finite() {
        set_error(
            ERR_INVALID_ARGUMENT,
            "soft_body_enable_collision: bad particle_radius",
        );
        return Bool::FALSE;
    }
    // Both branches tear the previous proxy set down first. Re-enabling
    // must not leak it: the old code overwrote the table entry directly, so
    // every repeated `enable_collision(true)` (the documented way to
    // re-sync after adding particles) orphaned a full set of dynamic
    // bodies + colliders that stayed in the world and kept colliding.
    remove_soft_body_proxies(world, id);
    if enabled == Bool::FALSE {
        if let Some(body) = world.inner.soft_bodies.get_mut(sid) {
            body.collide = false;
        }
        clear_error();
        return Bool::TRUE;
    }
    let Some(body) = world.inner.soft_bodies.get_mut(sid) else {
        set_error(ERR_NOT_FOUND, "soft_body_enable_collision: unknown id");
        return Bool::FALSE;
    };
    body.collide = true;
    body.particle_radius = particle_radius;
    let mut proxies: Vec<Option<RigidBodyHandle>> = Vec::with_capacity(particle_count);
    for p in &body.particles {
        if p.inv_mass == 0.0 {
            proxies.push(None); // pinned: no proxy
            continue;
        }
        let mass = 1.0 / p.inv_mass;
        // NOTE: gravity_scale must stay at the world default (1.0): the proxy is a
        // real dynamic body solved by the rigid solver, and there is no soft-side
        // integrator that would re-apply gravity (unlike the fluid/granular DEM
        // clouds, which integrate gravity themselves). With gravity_scale(0) the
        // proxy —and therefore the particle read back from it —never falls.
        let rb = RigidBodyBuilder::new(RigidBodyType::Dynamic)
            .additional_mass(mass)
            .translation(p.pos)
            .linvel(p.vel)
            .build();
        let h = world.inner.bodies.insert(rb);
        world
            .inner
            .live_bodies
            .insert(crate::rapier::ffi::pack_rigid_body_handle(h));
        // Phase 15: zero the collider's own density so the proxy's mass is *exactly*
        // the particle mass (`additional_mass`) and not inflated by the ball's volume.
        // A non-zero collider mass unbalances two-way momentum transfer (a light soft
        // particle would drive an over-heavy proxy that cannot cleanly push dynamic
        // rigid bodies). Density 0 keeps the reaction physically symmetric.
        // Phase 5f (extended): per-body collision group so that particles of the
        // SAME soft body do not collide with each other (their proxy balls overlap
        // when the particle spacing is below 2·radius, which would otherwise make
        // the body self-explode), while particles of DIFFERENT soft bodies —and
        // rigid-body terrain —still collide through the rapier narrow-phase.
        // We assign each body a distinct bit (bit 1..=31, cycling on id overflow);
        // membership = that bit only, filter = everything except that bit (so it
        // collides with other bodies and with group-0 rigid colliders).
        let group_bit = 1u32 << ((id % 31) + 1);
        let groups = InteractionGroups::all()
            .with_memberships(Group::from_bits_truncate(group_bit))
            .with_filter(Group::from_bits_truncate(!group_bit));
        let col = ColliderBuilder::ball(particle_radius)
            .density(0.0)
            .collision_groups(groups)
            .build();
        world
            .inner
            .colliders
            .insert_with_parent(col, h, &mut world.inner.bodies);
        proxies.push(Some(h));
    }
    world.inner.soft_body_proxies.insert(id, proxies);
    clear_error();
    Bool::TRUE
}

/// Enable or disable rigid-body collision coupling for a soft body.
///
/// When `enabled` is `Bool::TRUE`, one dynamic `Ball` collider (radius `particle_radius`)
/// is created per free particle and registered in the world's collision-proxy table; the
/// body's `collide` flag is set so the integration layer drives its particles from the
/// proxies. When `Bool::FALSE`, any existing proxies are removed and `collide` is cleared.
///
/// Returns `Bool::TRUE` on success.
///
/// # Safety
/// `world` must be a valid world pointer returned by `world_create`.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_enable_collision(
    world: *mut WorldHandle,
    id: u32,
    particle_radius: f64,
    enabled: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_body_enable_collision: world is null",
            );
            return Bool::FALSE;
        };

        soft_body_enable_collision_impl(world, id, particle_radius, enabled)
    })
}

/// Bind a skeleton (a list of rigid bodies acting as bones) to a soft body for
/// linear-blend skinning (LBS). Records each bone's current world transform as its
/// bind pose and precomputes the inverse; per-particle weights are then set with
/// [`soft_body_set_vertex_weights`]. `world_step` applies the skinning every step.
///
/// * `bone_count` — number of bones (≤ `bones.len()`).
/// * `bones` — pointer to `bone_count` `RigidBodyHandleRaw` (packed `u64`) values.
///
/// Returns the number of bones bound, or `0` on error.
///
/// # Safety
/// `world` must be valid; `bones` must point to `bone_count` valid handle words.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_bind_skeleton(
    world: *mut WorldHandle,
    id: u32,
    bone_count: u32,
    bones: *const u64,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_bind_skeleton: world is null");
            return 0;
        };
        if id as usize >= world.inner.soft_bodies.len() {
            set_error(ERR_NOT_FOUND, "soft_body_bind_skeleton: unknown id");
            return 0;
        }
        if bone_count == 0 || bones.is_null() {
            set_error(ERR_INVALID_ARGUMENT, "soft_body_bind_skeleton: no bones");
            return 0;
        }
        let count = bone_count as usize;
        let mut handles: Vec<RigidBodyHandle> = Vec::with_capacity(count);
        let mut bind_translation: Vec<Vector> = Vec::with_capacity(count);
        let mut bind_rotation: Vec<Rotation> = Vec::with_capacity(count);
        for i in 0..count {
            let raw = unsafe { *bones.add(i) };
            let h = unpack_rigid_body_handle(raw);
            let rb = match world.inner.bodies.get(h) {
                Some(rb) => rb,
                None => {
                    set_error(ERR_NOT_FOUND, "soft_body_bind_skeleton: bad bone handle");
                    return 0;
                }
            };
            handles.push(h);
            bind_translation.push(rb.translation());
            bind_rotation.push(*rb.rotation());
        }
        let binding = SkeletonBinding {
            bones: handles.clone(),
            bind_translation: bind_translation.clone(),
            bind_rotation: bind_rotation.clone(),
            vertices: std::collections::HashMap::new(),
        };
        world.inner.skin_bindings.insert(id, binding);
        if let Some(sb) = world.inner.soft_bodies.get_mut(SoftBodyId(id)) {
            sb.skin = Some(crate::rapier::soft_data::SkinBinding {
                bones: handles,
                bind_translation,
                bind_rotation,
                vertices: std::collections::HashMap::new(),
            });
            sb.skin_targets = vec![Vector::ZERO; sb.particles.len()];
        }
        clear_error();
        bone_count
    })
}

/// Bind one soft-body particle to up to 4 bones with linear-blend-skinning
/// weights. Weights need not be normalized; they are normalized here. The
/// particle's current world position is recorded as its rest pose and converted
/// into each bone's bind-pose frame for the per-step skinning.
///
/// * `bone_indices` —pointer to `4` `u32` bone slots (unused slots ignored).
/// * `weights` —pointer to `4` `f64` weight slots.
///
/// Returns `Bool::TRUE` on success.
///
/// # Safety
/// `world` must be valid; `bone_indices`/`weights` must point to 4 elements.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_vertex_weights(
    world: *mut WorldHandle,
    id: u32,
    particle_index: u32,
    bone_indices: *const u32,
    weights: *const f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_body_set_vertex_weights: world is null",
            );
            return Bool::FALSE;
        };
        let idx = id as usize;
        if idx >= world.inner.soft_bodies.len() {
            set_error(ERR_NOT_FOUND, "soft_body_set_vertex_weights: unknown id");
            return Bool::FALSE;
        }
        if bone_indices.is_null() || weights.is_null() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_vertex_weights: null pointers",
            );
            return Bool::FALSE;
        }
        let binding = match world.inner.skin_bindings.get_mut(&id) {
            Some(b) => b,
            None => {
                set_error(
                    ERR_NOT_FOUND,
                    "soft_body_set_vertex_weights: skeleton not bound",
                );
                return Bool::FALSE;
            }
        };
        let sb = match world.inner.soft_bodies.get(SoftBodyId(id)) {
            Some(sb) => sb,
            None => {
                set_error(ERR_NOT_FOUND, "soft_body_set_vertex_weights: bad body");
                return Bool::FALSE;
            }
        };
        let pi = particle_index as usize;
        let p = match sb.particles.get(pi) {
            Some(p) => p,
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_body_set_vertex_weights: bad particle index",
                );
                return Bool::FALSE;
            }
        };
        let rest = p.pos;
        let mut bone_idx = [0u32; 4];
        let mut weight = [0.0f64; 4];
        let mut local = [Vector::ZERO; 4];
        let mut wsum = 0.0f64;
        for k in 0..4 {
            let w = unsafe { *weights.add(k) };
            if w <= 0.0 {
                continue;
            }
            let bi = unsafe { *bone_indices.add(k) } as usize;
            if bi >= binding.bones.len() {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_body_set_vertex_weights: bone index out of range",
                );
                return Bool::FALSE;
            }
            bone_idx[k] = bi as u32;
            weight[k] = w;
            wsum += w;
            // Rest position expressed in bone `bi`'s bind-pose frame (offset vector).
            local[k] = binding.bind_rotation[bi].inverse() * (rest - binding.bind_translation[bi]);
        }
        if wsum <= 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_vertex_weights: no positive weights",
            );
            return Bool::FALSE;
        }
        // Normalize weights so the blend is affine-invariant.
        #[allow(clippy::needless_range_loop)]
        for k in 0..4 {
            weight[k] /= wsum;
        }
        binding.vertices.insert(
            particle_index,
            VertexSkin {
                bone_idx,
                weight,
                local,
            },
        );
        if let Some(sb) = world.inner.soft_bodies.get_mut(SoftBodyId(id)) {
            if let Some(skin) = sb.skin.as_mut() {
                skin.vertices.insert(
                    particle_index,
                    crate::rapier::soft_data::VertexSkin {
                        bone_idx,
                        weight,
                        local,
                    },
                );
            }
            sb.skin_targets = vec![Vector::ZERO; sb.particles.len()];
        }
        clear_error();
        Bool::TRUE
    })
}

// ── Generic property channel ────────────────────────────────────────────────
//
// This group of entry points is the first slice of the ABI convergence. Goal: fold
// the pure-scalar setters of the `soft_body_set_<prop>` kind into a single
// `soft_body_set_param`, so new capabilities only add enum values without touching
// the signature.
//
// ## Why not convert everything in one go
//
// Refactoring 949 entry points at once would make failures extremely hard to
// localise (the existing 1374 tests were accumulated step by step). So the most
// typical small slice is done, verified, and only then the question is asked
// whether to continue.
//
// ## Enum value-range allocation (must be respected)
//
//   `0x0000_0000..0x0000_03E7`  scalar properties (this slice uses this range)
//   `0x0000_03E8..0x0000_07CF`  vector properties (reserved)
//   `0x0000_07D0..0x0000_0BB7`  topology editing (reserved, see the design doc, second batch)
//
// **An allocated enum value is never reused.** With a version mismatch an old
// library receives a new enum value, and `soft_body_set_param` must explicitly
// return `ERR_INVALID_ARGUMENT` instead of treating it as 0 — silently treating it
// as 0 would make people believe the set succeeded.

/// Property numbers for `soft_body_set_param` / `soft_body_get_param`.
///
/// cbindgen exports every `pub const u32` as a `#define SOFT_PARAM_*` in the header,
/// so the C side needs no manual synchronisation. But **the header is generated**,
/// so a value drift only shows up on rebase; the tests therefore still check every
/// Rust constant against `soft_body_param_abi_version()` one by one (see
/// `crates/mps-test/src/rapier/soft_body.rs`).
pub const SOFT_PARAM_COROTATED: u32 = 0;
pub const SOFT_PARAM_NEO_HOOKEAN: u32 = 1;
pub const SOFT_PARAM_PRESSURE: u32 = 2;
pub const SOFT_PARAM_DAMPING: u32 = 3;
pub const SOFT_PARAM_SUBSTEPS: u32 = 4;
pub const SOFT_PARAM_ACTIVATION: u32 = 5;
/// Self-collision contact friction coefficient μ (self-collision must be enabled first; 0 ≤ μ ≤ 1).
pub const SOFT_PARAM_SELF_COLLISION_FRICTION: u32 = 6;
/// Cross-body collision contact friction coefficient μ (cross-body collision must be enabled first; 0 ≤ μ ≤ 1).
pub const SOFT_PARAM_CROSS_COLLISION_FRICTION: u32 = 7;
/// Volume-conservation constraint compliance (`0` = hard / incompressible).
pub const SOFT_PARAM_VOLUME_CONSERVATION: u32 = 8;

/// Number of scalar properties allocated so far. The C side uses it for forward
/// compatibility probing: an old library returns a smaller number, from which the
/// host derives which `SOFT_PARAM_*` are unavailable.
///
/// This number **only ever grows**, and a reclaimed value is **never reused**.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_param_abi_version() -> u32 {
    // Even though this body is a literal, AGENTS.md requires every `extern "C"`
    // entry to go through `ffi_guard` (catch_unwind). Keeping the rule uniform
    // also keeps the guard test a simple "every entry is wrapped" check rather
    // than growing a hand-maintained exemption list.
    ffi_guard(0, || 9)
}

/// Generic scalar-property write channel.
///
/// Semantics (three rules, as documented for this parameter channel):
///
/// 1. **Failure means "unchanged", not "set to 0"** — if any validation step fails,
///    the entity state stays completely unchanged.
/// 2. **An unknown `param` returns `ERR_INVALID_ARGUMENT`** — no panic, no silent
///    treatment as 0.
/// 3. The property name and value range of each `param` are the ones documented on
///    the matching `SOFT_PARAM_*` constant above.
///
/// # Returns
/// `Bool::TRUE` on success; world null → `ERR_NULL_POINTER`; `id` unknown →
/// `ERR_NOT_FOUND`; `param` unallocated or its value out of range →
/// `ERR_INVALID_ARGUMENT`.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_param(
    world: *mut WorldHandle,
    id: u32,
    param: u32,
    value: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_set_param: world is null");
            return Bool::FALSE;
        };
        let sid = SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_set_param: unknown id");
            return Bool::FALSE;
        };
        // Each property validates its own range, matching the validation of the
        // matching dedicated entry point one for one — otherwise the same thing
        // could reach two different conclusions through the two paths.
        //
        // On failure **the property's own error message is preserved** instead of
        // replying with a generic "rejected by validator". Reason: once the
        // dedicated entry points became shims (migration step 2), the error message
        // is the only clue the host can see, and generalising it would make
        // "stiffness too large" and "id does not exist" indistinguishable.
        let fail_msg = |msg: &str| {
            set_error(ERR_INVALID_ARGUMENT, msg);
            Bool::FALSE
        };
        let ok = match param {
            SOFT_PARAM_COROTATED => sb.set_corotated(value),
            SOFT_PARAM_NEO_HOOKEAN => sb.set_neo_hookean(value),
            SOFT_PARAM_PRESSURE => {
                // Pressure has no range restriction (it may be positive or
                // negative) but must be finite — the dedicated entry point already
                // rejected NaN/Inf, and the channel must not be more permissive.
                if !value.is_finite() {
                    return fail_msg("soft_body_set_param: non-finite pressure");
                }
                sb.set_pressure(value);
                true
            }
            SOFT_PARAM_DAMPING => sb.set_damping(value),
            SOFT_PARAM_SUBSTEPS => {
                // Substeps are a u32-semantics scalar: non-integer, above the upper bound, or 0 are all rejected.
                if !value.is_finite() || value < 1.0 || value > 64.0 || value.fract() != 0.0 {
                    return fail_msg("soft_body_set_param: substeps must be an integer in 1..=64");
                }
                sb.set_substeps(value as u32)
            }
            SOFT_PARAM_ACTIVATION => sb.set_activation(value),
            SOFT_PARAM_SELF_COLLISION_FRICTION => sb.set_self_collision_friction(value),
            SOFT_PARAM_CROSS_COLLISION_FRICTION => sb.set_cross_collision_friction(value),
            SOFT_PARAM_VOLUME_CONSERVATION => sb.set_volume_conservation(value),
            _ => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_body_set_param: unknown param id (see soft_body_param_abi_version)",
                );
                return Bool::FALSE;
            }
        };
        if ok {
            clear_error();
            Bool::TRUE
        } else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_param: value rejected by the property's validator",
            );
            Bool::FALSE
        }
    })
}

/// The `u8`-returning variant; semantics as in [`soft_body_set_param`].
///
/// # Safety
/// Same as [`soft_body_set_param`].
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_param_flag(
    world: *mut WorldHandle,
    id: u32,
    param: u32,
    value: f64,
) -> u8 {
    ffi_guard(0, || soft_body_set_param(world, id, param, value).0)
}

/// Generic scalar-property read channel.
///
/// # Returns
/// `Bool::TRUE` on success, with the value written into `out`; any failure leaves
/// **`out` untouched** (semantics rule 1). `out` null → `ERR_NULL_POINTER`; `param`
/// unallocated or the property not readable → `ERR_INVALID_ARGUMENT`.
///
/// In this slice `substeps` / `damping` / `pressure` are readable, whereas
/// `corotated` / `neo_hookean` / `activation` and the three properties that
/// "require a prerequisite feature first" are not — the former have no body-level
/// scalar, and the latter depend on the state of an `Option` payload, where clearly
/// reporting "not readable" beats inventing a number.
///
/// # Safety
/// `world` must be valid; `out` must point to at least one writable `f64`.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_get_param(
    world: *mut WorldHandle,
    id: u32,
    param: u32,
    out: *mut f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_get_param: world is null");
            return Bool::FALSE;
        };
        if out.is_null() {
            set_error(ERR_NULL_POINTER, "soft_body_get_param: out is null");
            return Bool::FALSE;
        }
        let sid = SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_get_param: unknown id");
            return Bool::FALSE;
        };
        let value = match param {
            SOFT_PARAM_SUBSTEPS => sb.substeps as f64,
            SOFT_PARAM_DAMPING => sb.damping,
            SOFT_PARAM_PRESSURE => sb.pressure.unwrap_or(0.0),
            SOFT_PARAM_COROTATED
            | SOFT_PARAM_NEO_HOOKEAN
            | SOFT_PARAM_ACTIVATION
            | SOFT_PARAM_SELF_COLLISION_FRICTION
            | SOFT_PARAM_CROSS_COLLISION_FRICTION
            | SOFT_PARAM_VOLUME_CONSERVATION => {
                // corotated / neo_hookean record a rest-shape snapshot + a
                // stiffness, which semantically means "is it enabled"; activation
                // is per-spring / per-constraint and has no body-level scalar. The
                // latter three live inside `Option<…>` payloads, so "the current
                // value" is undefined while they are off. Clearly reporting "not
                // readable" beats inventing a number.
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_body_get_param: that param is write-only in this ABI version",
                );
                return Bool::FALSE;
            }
            _ => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_body_get_param: unknown param id (see soft_body_param_abi_version)",
                );
                return Bool::FALSE;
            }
        };
        unsafe {
            *out = value;
        }
        clear_error();
        Bool::TRUE
    })
}

// ── clear channel (second batch) ────────────────────────────────────────────
//
// The 8 `soft_body_clear_<prop>` entry points are all `(world, id) -> Bool`, clearing
// one `Option<…>` payload. They are merged into a single
// `soft_body_clear_param(world, id, param)`.
//
// Semantically clear means "set the property to absent", so it belongs to the same
// family of write operations as `set_param`, but it **cannot** be replaced by
// `set_param(e, PROP, 0.0)` — `0.0` is a legal property value (for example a
// volume-conservation compliance of 0 = hard), and "off" and "set to 0" are two
// different things.

/// Property numbers for `soft_body_clear_param`.
///
/// They reuse the number space of `set_param`: when a property can be both set and
/// cleared, the same number is used, so the host only has to keep one property
/// table.
pub const SOFT_CLEAR_WIND: u32 = 0;
pub const SOFT_CLEAR_PRESSURE: u32 = 1;
pub const SOFT_CLEAR_SELF_COLLISION: u32 = 2;
pub const SOFT_CLEAR_CROSS_COLLISION: u32 = 3;
pub const SOFT_CLEAR_VOLUME_CONSERVATION: u32 = 4;
pub const SOFT_CLEAR_COROTATED: u32 = 5;
pub const SOFT_CLEAR_NEO_HOOKEAN: u32 = 6;
pub const SOFT_CLEAR_COHESION: u32 = 7;

/// Number of clear properties allocated so far. It is counted independently of
/// `soft_body_param_abi_version`, because the property sets of the two channels do
/// not coincide (for example `damping` can be set but has no clear).
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_clear_param_abi_version() -> u32 {
    ffi_guard(0, || 8)
}

/// Generic property-clear channel: sets a property back to "absent".
///
/// # Returns
/// `Bool::TRUE` on success; world null → `ERR_NULL_POINTER`; `id` unknown →
/// `ERR_NOT_FOUND`; `param` unallocated → `ERR_INVALID_ARGUMENT`.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_clear_param(world: *mut WorldHandle, id: u32, param: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "soft_body_clear_param: world is null");
            return Bool::FALSE;
        };
        let sid = SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_clear_param: unknown id");
            return Bool::FALSE;
        };
        match param {
            SOFT_CLEAR_WIND => sb.clear_wind(),
            SOFT_CLEAR_PRESSURE => sb.clear_pressure(),
            SOFT_CLEAR_SELF_COLLISION => sb.clear_self_collision(),
            SOFT_CLEAR_CROSS_COLLISION => sb.clear_cross_collision(),
            SOFT_CLEAR_VOLUME_CONSERVATION => sb.clear_volume_conservation(),
            SOFT_CLEAR_COROTATED => sb.clear_corotated(),
            SOFT_CLEAR_NEO_HOOKEAN => sb.clear_neo_hookean(),
            SOFT_CLEAR_COHESION => sb.clear_cohesion(),
            _ => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_body_clear_param: unknown param id \
                     (see soft_body_clear_param_abi_version)",
                );
                return Bool::FALSE;
            }
        }
        clear_error();
        Bool::TRUE
    })
}

// ── indexed channel (third batch) ───────────────────────────────────────────
//
// The 5 per-element setters look like `(world, id, index, value) -> Bool`: spring
// stiffness, spring activation, distance-constraint compliance, distance-constraint
// activation and distance-constraint compression. They carry one more `index` than
// the body-level properties, so they need a channel of their own — cramming them
// into `set_param` would make the signature `(world, id, param, value)` and lose the
// index.
//
// `soft_body_set_fibre_direction` / `set_spring_fibre_direction` /
// `set_particle_velocity` are **not** in this batch: they are (index + 3
// components) and need a vector channel, see the vector section of the design doc.

/// Property numbers for `soft_body_set_indexed_param`.
pub const SOFT_IDX_SPRING_STIFFNESS: u32 = 0;
pub const SOFT_IDX_SPRING_ACTIVATION: u32 = 1;
pub const SOFT_IDX_DISTANCE_COMPLIANCE: u32 = 2;
pub const SOFT_IDX_DISTANCE_ACTIVATION: u32 = 3;
pub const SOFT_IDX_DISTANCE_COMPRESSION: u32 = 4;

/// Number of indexed properties allocated so far.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_indexed_param_abi_version() -> u32 {
    ffi_guard(0, || 5)
}

/// Per-element property write channel.
///
/// # Returns
/// `Bool::TRUE` on success; world null → `ERR_NULL_POINTER`; `id` unknown or `index`
/// out of range → `ERR_NOT_FOUND`; `param` unallocated or its value out of range →
/// `ERR_INVALID_ARGUMENT`.
///
/// # Safety
/// `world` must be valid.
#[unsafe(no_mangle)]
pub extern "C" fn soft_body_set_indexed_param(
    world: *mut WorldHandle,
    id: u32,
    param: u32,
    index: u32,
    value: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "soft_body_set_indexed_param: world is null",
            );
            return Bool::FALSE;
        };
        let sid = SoftBodyId(id);
        let Some(sb) = world.inner.soft_bodies.get_mut(sid) else {
            set_error(ERR_NOT_FOUND, "soft_body_set_indexed_param: unknown id");
            return Bool::FALSE;
        };
        let ok = match param {
            SOFT_IDX_SPRING_STIFFNESS => sb.set_spring_stiffness(index as usize, value),
            SOFT_IDX_SPRING_ACTIVATION => sb.set_spring_activation(index as usize, value),
            SOFT_IDX_DISTANCE_COMPLIANCE => {
                sb.set_distance_constraint_compliance(index as usize, value)
            }
            SOFT_IDX_DISTANCE_ACTIVATION => {
                sb.set_distance_constraint_activation(index as usize, value)
            }
            SOFT_IDX_DISTANCE_COMPRESSION => {
                sb.set_distance_constraint_compression(index as usize, value)
            }
            _ => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "soft_body_set_indexed_param: unknown param id \
                     (see soft_body_indexed_param_abi_version)",
                );
                return Bool::FALSE;
            }
        };
        if ok {
            clear_error();
            Bool::TRUE
        } else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "soft_body_set_indexed_param: index out of range or value rejected",
            );
            Bool::FALSE
        }
    })
}
