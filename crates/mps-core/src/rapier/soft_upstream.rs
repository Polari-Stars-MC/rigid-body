//! Official `SoftBody` backend: mirrors the mps soft-body authority data onto rapier
//! v0.36's soft body and lets that solve it.
//!
//! Migration goal: soft-body **solving** has exactly one implementation (the official
//! XPBD elements + deformable colliders), while the mps side keeps **authority**
//! (incremental `add_particle` / `add_spring` / `add_triangle` / `add_tetrahedron`) and
//! **query** (particles, energy, volume, stress). Not one of the 89 `soft_body_*` C ABI
//! signatures changes.
//!
//! ## Two synchronisations per step
//!
//! ```text
//! prepare():  rebuild the official body when the topology changed → push pose/velocity → write extension terms into fork_extras → per-body gravity
//! pipeline.step(...)                      ← official solve (elasticity/volume/contact/CCD)
//! collect():  write the official body's solution back into the authority data ← the C ABI read interfaces return this step's result
//! ```
//!
//! ## Where the extension terms land
//!
//! The fork-only constitutive behaviours (wind, pressure, body-level damping,
//! temperature field, viscoelasticity, anisotropy, active strain, cohesion, substeps,
//! the three tear criteria) are already fused into the official solve path inside
//! rapier (`dynamics::soft_body::fork_extras`); this file only translates the mps
//! fields into setter calls.
//!
//! ## The rest pose of a rebuilt body
//!
//! An official soft body measures its elements against the shape it was built in: edge
//! rest lengths, dihedral rest angles and cell rest volumes all come from the built pose.
//! For a body created straight from a builder call that is the same thing, but a rebuild
//! (a tear, an incremental edit, a restore from a saved blob) happens at whatever pose the
//! body has reached by then, and a body rebuilt from a deformed pose believes the
//! deformation is its rest shape — it stops springing back and its cells carry the wrong
//! volume. The authority data therefore records the pose each body was created in
//! (`SoftBody::rest_positions`), and the builder is given that record; a body that never
//! recorded one is built at rest, which is exactly the old behaviour.

use std::collections::{HashMap, HashSet};

use crate::rapier::soft_data::{
    DistanceConstraint, SoftBody as ForkSoftBody, SoftBodyId, SoftBodySet as ForkSoftBodySet,
    SoftParticle, TearCriterion,
};
use rapier3d::math::Real;
use rapier3d::prelude::SpringCoefficients;
use rapier3d::prelude::{
    ColliderSet, ForkTearCriterion, ImpulseJointSet, IslandManager, MultibodyJointSet,
    RigidBodySet, SoftBodyBuilder, SoftBodyHandle, SoftBodySet, ThermalParams, Vector,
    ViscoelasticParams, Wind,
};

/// Soft-body solve backend.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum SoftBodyBackend {
    /// The fork's own integrator (the historical path, gradually replaced by the official backend).
    Fork,
    /// rapier's official `SoftBody` solve (the default: the migration target).
    #[default]
    Upstream,
}

impl SoftBodyBackend {
    /// C ABI mode values: `0` = fork, `1` = upstream.
    pub(crate) fn from_ffi(mode: u32) -> Option<Self> {
        match mode {
            0 => Some(Self::Fork),
            1 => Some(Self::Upstream),
            _ => None,
        }
    }
}

/// The mirror of one authority body inside the official `SoftBodySet`.
#[derive(Clone, Copy)]
pub(crate) struct UpstreamSlot {
    pub(crate) handle: SoftBodyHandle,
    /// Topology revision of the authority body when the mirror was built.
    ///
    /// [`crate::rapier::soft_data::SoftBody::topology_revision`] is bumped by every
    /// topology edit (particle/edge/face/tetrahedron add or remove, rest-pose
    /// record, rigid-body binding, collision/cell-model flag), so comparing it is
    /// enough to decide whether this mirror is stale. Fetching no longer hashes
    /// the rest positions, particles and index arrays on every step.
    revision: u64,
}

/// Build one official soft body from the authority data.
///
/// Edges = the endpoint pairs of springs ∪ distance constraints (both describe the same set of structural edges, just for different solvers); when triangle faces exist the surface is registered as well, so the official deformable collider takes effect; a particle cloud without face topology gets no surface collider.
fn build(
    body: &ForkSoftBody,
    bodies: &mut RigidBodySet,
    colliders: &mut ColliderSet,
    set: &mut SoftBodySet,
) -> SoftBodyHandle {
    let positions: Vec<Vector> = body.particles.iter().map(|p| p.pos).collect();

    let mut edges = Vec::with_capacity(body.springs.len() + body.distance_constraints.len());
    for s in &body.springs {
        edges.push([s.a as u32, s.b as u32]);
    }
    for c in &body.distance_constraints {
        edges.push([c.a as u32, c.b as u32]);
    }

    let pinned: Vec<u32> = body
        .particles
        .iter()
        .enumerate()
        .filter(|(_, p)| p.inv_mass == 0.0)
        .map(|(i, _)| i as u32)
        .collect();

    // Mirror the fork's per-particle masses. The official solver computes
    // acceleration as `force × official_inv_mass`, and `prepare` pushes
    // fork-mass-scaled forces (`gravity · m_fork`); if the official body kept
    // the builder default (mass 1.0), gravity would be under-applied by the
    // mass ratio (a 0.02-mass balloon would feel g/50). Pinned particles
    // report mass 0 in the fork data; their value is irrelevant (they are
    // pinned via `pinned_particles`), so fill them with the free-particle mean
    // to keep the builder's all-positive finite-masses validation happy.
    let mut masses: Vec<Real> = body.particles.iter().map(|p| p.mass()).collect();
    let mean_free_mass = {
        let free: Vec<Real> = masses
            .iter()
            .copied()
            .filter(|m| m.is_finite() && *m > 0.0)
            .collect();
        if free.is_empty() {
            1.0
        } else {
            free.iter().sum::<Real>() / free.len() as Real
        }
    };
    for m in &mut masses {
        if !m.is_finite() || *m <= 0.0 {
            *m = mean_free_mass;
        }
    }

    // The pose the body was created in, one entry per particle. `rest_positions()` only
    // answers when the record is parallel to the particles; a body built field by field
    // (or deserialized from a version-2 blob) is treated as built at rest.
    let rest: Vec<Vector> = match body.rest_positions() {
        Some(recorded) => recorded.to_vec(),
        None => positions.clone(),
    };

    // The rest length each edge has now, in the same order as `edges` above. The active
    // strain `γ` scales the rest length toward zero, exactly as `prepare` does every
    // step, so a rebuild does not lose an activation.
    let activation_scale = |activation: Real| 1.0 - activation.clamp(0.0, 1.0);
    let edge_rest_lengths: Vec<Real> = body
        .springs
        .iter()
        .map(|s| s.rest_length * activation_scale(s.activation))
        .chain(
            body.distance_constraints
                .iter()
                .map(|c| c.rest * activation_scale(c.activation)),
        )
        .collect();

    let velocities: Vec<Vector> = body.particles.iter().map(|p| p.vel).collect();

    let mut builder = SoftBodyBuilder::new(positions)
        .edges(edges)
        .pinned_particles(pinned)
        .masses(masses)
        // The pose the body was created in, when the authority data recorded one, so the
        // elements measure their rest lengths, angles and volumes against the rest shape
        // instead of the deformed pose a rebuild happens to find. A body that never
        // recorded a rest pose is built at rest, exactly as before.
        .rest_positions(rest)
        // The rest length every edge has *now*, in the order the edges were just built
        // (springs, then distance constraints): the permanent set a plastic material or
        // an active-strain activation left on it. `prepare` re-syncs these every step for
        // the parts that change without a rebuild.
        .edge_rest_lengths(edge_rest_lengths)
        // A rebuilt body keeps the velocity it had; without it a tear or a topology edit
        // would stop the body dead for one step.
        .particle_velocities(velocities)
        // Each soft body may have its own gravity: the official solver only knows world
        // gravity × gravity_scale, so it is switched off here and `prepare` converts
        // `body.gravity` into particle forces every step.
        .gravity_scale(0.0)
        .can_sleep(true);

    // self-collision → official self_contacts + particle radius.
    if let Some(sc) = body.self_collision {
        builder = builder.self_contacts(true).particle_radius(sc.radius);
    }
    // corotated / neo-hookean → cell model + shape matching.
    if body.corotated.is_some() {
        builder = builder
            .cell_model(rapier3d::dynamics::SoftBodyCellModel::Corotational)
            .shape_matching(true);
    }
    if body.neo_hookean.is_some() {
        builder = builder
            .cell_model(rapier3d::dynamics::SoftBodyCellModel::NeoHookean)
            .shape_matching(true);
    }

    if body.triangles.is_empty() {
        builder = builder.no_surface_collider();
    } else {
        builder = builder.surface(body.triangles.clone());
        // surface-collider friction from self/cross collision params.
        if let Some(sc) = body.self_collision.or(body.cross_collision)
            && let Some(mu) = sc.friction
        {
            builder = builder
                .surface_collider(rapier3d::geometry::ColliderBuilder::default().friction(mu));
        }
    }

    set.insert(builder, bodies, colliders)
}

/// Convert an official tear piece into authorized mps soft-body data.
///
/// The official solver owns the authoritative particle/cell/boundary state after
/// a tear; this clones the material template and rebuilds the piece topology.
pub fn fork_from_upstream(
    sim: &rapier3d::prelude::SoftBody,
    template: &ForkSoftBody,
) -> ForkSoftBody {
    let mut body = template.clone();
    body.particles.clear();
    body.rest_positions.clear();
    body.springs.clear();
    body.distance_constraints.clear();
    body.tetrahedra.clear();
    body.tetra_rest_volumes.clear();
    body.tetra_rest_shapes.clear();
    body.triangles.clear();
    // Bound skin vertices index the template's original particles; the fragment
    // has its own particle numbering, so the skin binding no longer applies.
    body.skin = None;
    body.skin_targets.clear();
    body.tear = None;
    body.cross_collision = None;
    body.self_collision = None;

    let n = sim.num_particles();
    let mass = if n > 0 {
        (sim.mass() / n as Real).max(1.0e-6)
    } else {
        1.0e-3
    };
    for i in 0..n {
        let mut p = SoftParticle::new(sim.particle_position(i));
        p.vel = sim.particle_velocity(i);
        p.inv_mass = 1.0 / mass;
        // The fragment's current pose is the pose the next rebuild starts from, so
        // the rest-pose record stays parallel to the particle array.
        body.rest_positions.push(p.pos);
        body.particles.push(p);
    }
    for e in sim.edges() {
        body.distance_constraints.push(DistanceConstraint {
            a: e.vertices[0] as usize,
            b: e.vertices[1] as usize,
            rest: e.rest_length,
            compliance: 1.0e-6,
            compression: 1.0e-6,
            activation: 0.0,
            fibre: None,
        });
    }
    for c in sim.cells() {
        body.tetrahedra.push(c.vertices);
        body.tetra_rest_volumes.push(c.rest_volume);
    }
    body.triangles = sim.boundary().to_vec();
    body.solver = template.solver;
    // The fragment is a new topology: give it a fresh revision so the mirror
    // tracking in `prepare` never mistakes it for the template's body.
    body.mark_topology_changed();
    body
}

/// Translate the extension terms of the authority data into rapier's `fork_extras` settings.
fn sync_extras(sim: &mut rapier3d::prelude::SoftBody, body: &ForkSoftBody) {
    sim.set_wind_field(body.wind.map(|w| Wind {
        accel: w.accel,
        drag: w.drag,
    }));
    // Phase 11 internal pressure: the official solver consumes `fork.pressure` directly
    // (a boundary-surface pressure), so it has to be synchronised every frame
    // (`soft_body_set_pressure` only writes the authority data).
    sim.set_internal_pressure(body.pressure);
    let _ = sim.set_fork_damping(body.damping.clamp(0.0, 0.999));
    let _ = sim.set_thermal_field(body.temperature.map(|t| ThermalParams {
        temp: t.temp,
        ambient: t.ambient,
        expansion: t.expansion,
        stiffness_temp_coeff: t.stiffness_temp_coeff,
    }));
    let _ = sim.set_viscoelastic_layer(body.viscoelastic.map(|v| ViscoelasticParams {
        rate_coefficient: v.rate_coefficient,
    }));
    let _ = sim.set_anisotropy_axes(body.anisotropy);
    let _ = sim.set_cohesion_glue(None); // handled in authorized layer (apply_cohesion)
    let _ = sim.set_extra_substeps(body.substeps.max(1));
    sim.set_tear_criterion(body.tear.map(|t| match t {
        TearCriterion::Strain(threshold) => ForkTearCriterion::Strain(threshold),
        TearCriterion::Stress(threshold) => ForkTearCriterion::Stress(threshold),
        TearCriterion::Energy(threshold) => ForkTearCriterion::Energy(threshold),
    }));
}

/// Before stepping: rebuild on demand, advance pose/velocity and per-body gravity.
#[allow(clippy::too_many_arguments)]
pub(crate) fn prepare(
    fork: &mut ForkSoftBodySet,
    set: &mut SoftBodySet,
    slots: &mut HashMap<u32, UpstreamSlot>,
    islands: &mut IslandManager,
    bodies: &mut RigidBodySet,
    colliders: &mut ColliderSet,
    impulse_joints: &mut ImpulseJointSet,
    multibody_joints: &mut MultibodyJointSet,
) {
    // First drop the mirrors that are no longer in the authority set (`soft_body_destroy` only touches the authority data).
    if !slots.is_empty() {
        let stale: Vec<u32> = slots
            .keys()
            .copied()
            .filter(|id| fork.get(SoftBodyId(*id)).is_none())
            .collect();
        for id in stale {
            if let Some(slot) = slots.remove(&id)
                && set.contains(slot.handle)
            {
                set.remove(
                    slot.handle,
                    islands,
                    bodies,
                    colliders,
                    impulse_joints,
                    multibody_joints,
                );
            }
        }
    }
    // Official tears create new soft-body pieces. Mirror each orphan into the
    // authorized fork set when a template body exists; otherwise drop it from the
    // official set to avoid memory/behavior drift.
    let slot_handles: HashSet<SoftBodyHandle> = slots.values().map(|s| s.handle).collect();
    let orphans: Vec<SoftBodyHandle> = set
        .iter()
        .map(|(h, _)| h)
        .filter(|h| !slot_handles.contains(h))
        .collect();
    let template = fork.iter().next().map(|(_, b)| b.clone());
    for h in orphans {
        if let (Some(sim), Some(template)) = (set.get(h), template.as_ref()) {
            let body = fork_from_upstream(sim, template);
            let revision = body.topology_revision;
            let new_id = fork.insert(body);
            slots.insert(
                new_id.0,
                UpstreamSlot {
                    handle: h,
                    revision,
                },
            );
            continue;
        }
        if set.contains(h) {
            set.remove(
                h,
                islands,
                bodies,
                colliders,
                impulse_joints,
                multibody_joints,
            );
        }
    }

    for id in 0..fork.len() {
        let Some(body) = fork.get_mut(SoftBodyId(id as u32)) else {
            continue;
        };
        // The authority data owns the topology revision: it is bumped by every
        // edit a rebuild is needed for, so this check is one integer compare
        // instead of re-hashing the whole rest pose, particle array and index
        // arrays every step.
        let revision = body.topology_revision;

        let rebuild = match slots.get(&(id as u32)) {
            Some(slot) => slot.revision != revision || !set.contains(slot.handle),
            None => true,
        };
        if rebuild {
            if let Some(slot) = slots.get(&(id as u32))
                && set.contains(slot.handle)
            {
                set.remove(
                    slot.handle,
                    islands,
                    bodies,
                    colliders,
                    impulse_joints,
                    multibody_joints,
                );
            }
            let handle = build(body, bodies, colliders, set);
            slots.insert(id as u32, UpstreamSlot { handle, revision });
        }

        let Some(handle) = slots.get(&(id as u32)).map(|s| s.handle) else {
            continue;
        };
        // Prerequisite for an official soft body to take part in the solve (see
        // `collect_awake_bodies`): the root rigid body must be in an active island, must not
        // be sleeping and must be enabled. An mps soft body has no collider, so the island
        // never picks it up on its own — hence the explicit wake every step.
        if !body.sleeping
            && let Some(root) = set.get(handle).map(|s| s.root_body())
            && let Some(rb) = bodies.get_mut(root)
        {
            rb.set_enabled(true);
            rb.wake_up(true);
        }
        let Some(sim) = set.get_mut(handle) else {
            continue;
        };

        // Topology/external parameters: fully synchronised every time (all of them cheap field assignments and wake calls).
        sync_extras(sim, body);

        // Pose/velocity: the authority data is the source of truth. The whole batch is only
        // pushed on rebuild: pushing every step would overlay the official solve result as a
        // "user teleport" and pin the soft body in place.
        sim.reset_forces(false);
        let n = sim.num_particles().min(body.particles.len());
        if rebuild {
            for (i, p) in body.particles.iter().take(n).enumerate() {
                sim.set_particle_position(i, p.pos);
                sim.set_particle_velocity(i, p.vel);
            }
            // Particles bound to a rigid body: the official solver has its own attachment
            // (the anchor's local coordinates are computed from the current pose), and
            // registering it once on rebuild is enough.
            // Bound particles are driven via kinematic target below, not the official
            // two-way attachment constraint (which would drag the rigid body back).
            for (i, p) in body.particles.iter().take(n).enumerate() {
                if p.bound_body.is_some() {
                    sim.detach_particle(i);
                }
            }
        }

        // Skin deformation (LBS): compute the target positions from the current bone poses and cache them for collect() to overwrite.
        if let Some(skin) = &body.skin {
            if body.skin_targets.len() != body.particles.len() {
                body.skin_targets = vec![rapier3d::math::Vector::ZERO; body.particles.len()];
            }
            for i in 0..body.particles.len() {
                body.skin_targets[i] = body.particles[i].pos;
            }
            for (pi, vs) in &skin.vertices {
                let mut pos = rapier3d::math::Vector::ZERO;
                for k in 0..4 {
                    let w = vs.weight[k];
                    if w <= 0.0 {
                        continue;
                    }
                    let bi = vs.bone_idx[k] as usize;
                    if bi >= skin.bones.len() {
                        continue;
                    }
                    if let Some(rb) = bodies.get(skin.bones[bi]) {
                        pos += w * (rb.position() * vs.local[k]);
                    }
                }
                if (*pi as usize) < body.skin_targets.len() {
                    body.skin_targets[*pi as usize] = pos;
                }
            }
        }

        // Pinned particles bound to a rigid body: the official attach_particle is a
        // point-to-point constraint and cannot drive a particle with inv_mass=0, so here they
        // are set as kinematic targets every step, reproducing the fork's rigid-follow
        // semantics.
        // Particles bound to a rigid body: the fork semantics are rigid following, while the
        // official attach_particle is a point-to-point constraint with no effect on pinned
        // particles; here the pose/velocity are written directly every step to get rigid
        // following.
        for (i, p) in body.particles.iter().take(n).enumerate() {
            if let Some(anchor) = p.bound_body
                && let Some(rb) = bodies.get(anchor)
            {
                let target = rb.position() * p.bound_local;
                sim.set_particle_pinned(i, true);
                sim.set_particle_position(i, target);
                sim.set_particle_velocity(i, rb.linvel());
            }
        }

        // Cross-collision bodies: push the (possibly friction-damped) authorized
        // velocities back into the solver so the damping persists across steps.
        if body.cross_collision.is_some() {
            for (i, p) in body.particles.iter().take(n).enumerate() {
                if p.inv_mass > 0.0 {
                    sim.set_particle_velocity(i, p.vel);
                }
            }
        }

        // Per-body gravity: the official g is off, so it is applied per particle from the fork's `gravity`.
        let gravity = body.gravity;
        for (i, p) in body.particles.iter().take(n).enumerate() {
            let inv_mass = p.inv_mass;
            if inv_mass <= 0.0 {
                continue;
            }
            let mass = 1.0 / inv_mass;
            sim.add_particle_force(i, gravity * mass, false);
        }

        // Per-edge rest length: convert each spring/distance constraint's own activation
        // (active strain) into the official edge's rest length (`rest·(1 − γ)`). The official
        // edge order matches `build` — `springs` first, then `distance_constraints` — so the
        // indices line up directly.
        let base = body.springs.len();
        for (k, s) in body.springs.iter().enumerate() {
            sim.set_edge_rest_length(k, s.rest_length * (1.0 - s.activation.clamp(0.0, 1.0)));
        }
        for (k, c) in body.distance_constraints.iter().enumerate() {
            sim.set_edge_rest_length(base + k, c.rest * (1.0 - c.activation.clamp(0.0, 1.0)));
        }

        // Per-edge stiffness: the fork uses `Spring.stiffness` (N/m) and
        // `DistanceConstraint.compliance` (XPBD α), whereas the official edge uses
        // `SpringCoefficients` (natural frequency in Hz + damping ratio). The conversion here
        // is monotonic: `f = √(k/m)/2π`; for α, `f = 1/(2π√(α·m))`, with α→0 treated as rigid
        // (high frequency).
        for (k, s) in body.springs.iter().enumerate() {
            let m = edge_mass(body, s.a, s.b);
            let f = (s.stiffness / m).sqrt() / (2.0 * std::f64::consts::PI);
            sim.set_edge_softness(k, Some(softness(f)));
        }
        for (k, c) in body.distance_constraints.iter().enumerate() {
            let m = edge_mass(body, c.a, c.b);
            let f = if body.pressure.is_some() && c.compliance <= 1.0e-9 {
                // A pressurized shell with rigid edges cannot inflate; force a soft
                // edge frequency so the pressure force can stretch the skin.
                0.2
            } else if c.compliance <= 1.0e-9 {
                RIGID_FREQUENCY
            } else {
                1.0 / (2.0 * std::f64::consts::PI * (c.compliance * m).sqrt())
            };
            sim.set_edge_softness(base + k, Some(softness(f)));
            let fc = if c.compression <= 1.0e-9 {
                RIGID_FREQUENCY
            } else {
                1.0 / (2.0 * std::f64::consts::PI * (c.compression * m).sqrt())
            };
            sim.set_edge_compression_softness(base + k, Some(softness(fc)));
        }

        // The authority data's `sleeping` maps straight onto the official enabled switch: the
        // official side has its own sleep system (island + root rigid body), and all that is
        // guaranteed here is that "a soft body marked asleep is not advanced".
        sim.set_enabled(!body.sleeping);
        // The authority data is the source of truth: wake explicitly every step, otherwise the official path skips the solve according to the root body's sleep state.
        if !body.sleeping {
            sim.wake_up();
        }
    }
}

/// Builds (or rebuilds) the mirror of one authority body on demand and returns its
/// handle.
///
/// [`prepare`] does the same for every body once per step; this entry exists so the
/// soft-body pipeline's registries and observers can address a body before the first
/// `world_step` ran. It only builds: the extension terms, the per-body gravity and the
/// edge softness are still synchronised by `prepare`, which sees a matching signature
/// and therefore does not rebuild again.
#[allow(clippy::too_many_arguments)]
pub(crate) fn ensure_mirror(
    id: u32,
    fork: &ForkSoftBodySet,
    set: &mut SoftBodySet,
    slots: &mut HashMap<u32, UpstreamSlot>,
    islands: &mut IslandManager,
    bodies: &mut RigidBodySet,
    colliders: &mut ColliderSet,
    impulse_joints: &mut ImpulseJointSet,
    multibody_joints: &mut MultibodyJointSet,
) -> Option<SoftBodyHandle> {
    let body = fork.get(SoftBodyId(id))?;
    let revision = body.topology_revision;
    if let Some(slot) = slots.get(&id)
        && slot.revision == revision
        && set.contains(slot.handle)
    {
        return Some(slot.handle);
    }
    if let Some(slot) = slots.get(&id).copied()
        && set.contains(slot.handle)
    {
        set.remove(
            slot.handle,
            islands,
            bodies,
            colliders,
            impulse_joints,
            multibody_joints,
        );
    }
    let handle = build(body, bodies, colliders, set);
    slots.insert(id, UpstreamSlot { handle, revision });
    Some(handle)
}

/// After stepping: write the official body's solution back into the authority data (the C ABI read interfaces read the authority data).
pub(crate) fn collect(
    fork: &mut ForkSoftBodySet,
    set: &SoftBodySet,
    slots: &HashMap<u32, UpstreamSlot>,
) {
    for (id, slot) in slots {
        let Some(sim) = set.get(slot.handle) else {
            continue;
        };
        let Some(body) = fork.get_mut(SoftBodyId(*id)) else {
            continue;
        };
        let n = sim.num_particles().min(body.particles.len());
        for (i, p) in body.particles.iter_mut().take(n).enumerate() {
            p.pos = sim.particle_position(i);
            p.vel = sim.particle_velocity(i);
        }
        // Apply LBS in authorized layer: override skinned particles' positions.
        if body.skin.is_some() {
            let nn = body.skin_targets.len().min(body.particles.len());
            for i in 0..nn {
                body.particles[i].pos = body.skin_targets[i];
            }
        }
        // Mirror official tears: drop authorized edges/triangles that the solver
        // removed (including those lost to a split). Particle indices are assumed
        // to still line up for the retained piece; orphan split pieces are
        // reclaimed in `prepare()`.
        let surviving_edges: HashSet<(usize, usize)> = sim
            .edges()
            .iter()
            .map(|e| {
                let a = e.vertices[0] as usize;
                let b = e.vertices[1] as usize;
                (a.min(b), a.max(b))
            })
            .collect();
        // The teardown below edits the authority topology (the official tear path
        // and the authorized criterion both drop edges/faces), so count first and
        // bump the revision only when something was really removed.
        let topology_before = (
            body.springs.len(),
            body.distance_constraints.len(),
            body.triangles.len(),
        );
        body.springs
            .retain(|s| surviving_edges.contains(&(s.a.min(s.b), s.a.max(s.b))));
        body.distance_constraints
            .retain(|c| surviving_edges.contains(&(c.a.min(c.b), c.a.max(c.b))));
        let surviving_tris: HashSet<[u32; 3]> = sim
            .boundary()
            .iter()
            .map(|t| {
                let mut tri = [t[0], t[1], t[2]];
                tri.sort();
                tri
            })
            .collect();
        body.triangles.retain(|t| {
            let mut tri = *t;
            tri.sort();
            surviving_tris.contains(&tri)
        });
        // plasticity: apply fork's rest-length creep on authorized data
        if body.plasticity.is_some() {
            body.apply_plasticity();
        }
        // tearing: apply fork's tear criterion on authorized data (official tearing is
        // not reliably mirrored, so run the authorized tear pass here).
        if body.tear.is_some() {
            body.tear();
        }
        if topology_before
            != (
                body.springs.len(),
                body.distance_constraints.len(),
                body.triangles.len(),
            )
        {
            body.mark_topology_changed();
        }
        // The authorized `sleeping` flag is the source of truth (set by
        // `soft_body_sleep`/`soft_body_wake`); never clear it from the mirror — a
        // disabled official body reports `is_sleeping() == false`, which would
        // otherwise clobber a forced sleep and re-enable the body next step.
        // Natural (energy-based) sleep only ever *sets* the flag here.
        body.sleeping = body.sleeping || sim.is_sleeping();
    }
    // Cohesion glue is applied on authorized data (see SoftBodySet::apply_cohesion).
    fork.apply_self_collision();
    fork.apply_cross_collision();
    fork.apply_cohesion();
}

/// Damping ratio used by the per-edge conversion: close to critical damping, to avoid introducing extra oscillation.
const EDGE_DAMPING_RATIO: Real = 0.7;
/// Natural frequency (Hz) treated as "rigid".
const RIGID_FREQUENCY: Real = 120.0;

/// Equivalent mass of one edge: the average of the two endpoint particles' masses.
fn edge_mass(body: &ForkSoftBody, a: usize, b: usize) -> Real {
    let ma = body.particles.get(a).map(|p| p.mass()).unwrap_or(1.0);
    let mb = body.particles.get(b).map(|p| p.mass()).unwrap_or(1.0);
    ((ma + mb) * 0.5).max(1.0e-9)
}

/// Fold a natural frequency into the official edge's softness coefficient (the frequency is clamped to a sensible range).
fn softness(frequency: Real) -> SpringCoefficients<Real> {
    SpringCoefficients {
        natural_frequency: frequency.clamp(0.1, RIGID_FREQUENCY),
        damping_ratio: EDGE_DAMPING_RATIO,
    }
}
