//! `rapier` / `state` / `soft_body`: 42 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean softBodyConfigureSolver(long world, int id, int solver_mode, int iterations, double compliance) { sb::soft_body_configure_solver(wm(world), id as u32, solver_mode as u32, checked_u32_from_jint(iterations), compliance).0 as jbyte });

// Phase 5b: query / read-back / lifecycle
jni!(boolean softBodySetGravity(long world, int id, double gravity_x, double gravity_y, double gravity_z) { sb::soft_body_set_gravity(wm(world), id as u32, v3(gravity_x, gravity_y, gravity_z)).0 as jbyte });

jni!(long softBodyCount(long world) { sb::soft_body_count(wcp(world)) as jlong });

jni!(long softBodyParticleCount(long world, int id) { sb::soft_body_particle_count(wcp(world), id as u32) as jlong });

jni!(boolean softBodyGetParticle(long world, int id, int index, long out_pos, long out_vel) { sb::soft_body_get_particle(wcp(world), id as u32, index as u32, pm::<Vec3>(out_pos), pm::<Vec3>(out_vel)).0 as jbyte });

jni!(boolean softBodySetParticleVelocity(long world, int id, int index, double vx, double vy, double vz) { sb::soft_body_set_particle_velocity(wm(world), id as u32, index as u32, vx, vy, vz).0 as jbyte });

jni!(int softBodyStateSize(long world, int id) { sb::soft_body_state_size(wcp(world), id as u32) as jint });

jni!(int softBodyScaleRestLength(long world, int id, double factor) { sb::soft_body_scale_rest_length(wm(world), id as u32, factor) as jint });

jni!(int softBodySetSubsteps(long world, int id, int n) { sb::soft_body_set_substeps(wm(world), id as u32, checked_u32_from_jint(n)) as jint });

jni!(boolean softBodyIsSleeping(long world, int id) { sb::soft_body_is_sleeping(wcp(world), id as u32).0 as jbyte });

jni!(double softBodyKineticEnergy(long world, int id) { sb::soft_body_kinetic_energy(wcp(world), id as u32) });

jni!(double softBodyTotalVolume(long world, int id) { sb::soft_body_total_volume(wcp(world), id as u32) });

// Phase 9: tear threshold (strain threshold; >0 enables, <=0/disabled turns it off)
jni!(boolean softBodySetTearStrain(long world, int id, double strainToBreak, int enabled) { sb::soft_body_set_tear_strain(wm(world), id as u32, strainToBreak, enabled as u8).0 as jbyte });

// Phase 27: fracture-mechanics tear criterion - axial stress threshold
jni!(boolean softBodySetTearStress(long world, int id, double stressToBreak, int enabled) { sb::soft_body_set_tear_stress(wm(world), id as u32, stressToBreak, enabled as u8).0 as jbyte });

// Phase 27: fracture-mechanics tear criterion - strain energy / fracture toughness threshold
jni!(boolean softBodySetTearEnergy(long world, int id, double energyToBreak, int enabled) { sb::soft_body_set_tear_energy(wm(world), id as u32, energyToBreak, enabled as u8).0 as jbyte });

// Phase 27: body-level orthotropic stiffness axes
jni!(boolean softBodySetAnisotropy(long world, int id, double x, double y, double z, int enabled) { sb::soft_body_set_anisotropy(wm(world), id as u32, x, y, z, enabled as u8).0 as jbyte });

// Phase 27: viscoelastic (rate-dependent) constitutive law
jni!(boolean softBodySetViscoelastic(long world, int id, double rateCoefficient, int enabled) { sb::soft_body_set_viscoelastic(wm(world), id as u32, rateCoefficient, enabled as u8).0 as jbyte });

// Phase 27: uniform temperature field (thermal expansion + temperature-dependent modulus)
jni!(boolean softBodySetThermal(long world, int id, double temp, double ambient, double expansion, double stiffnessTempCoeff, int enabled) { sb::soft_body_set_thermal(wm(world), id as u32, temp, ambient, expansion, stiffnessTempCoeff, enabled as u8).0 as jbyte });

// Phase 10: plasticity (permanent deformation, plasticine / memory foam)
jni!(boolean softBodySetPlasticity(long world, int id, double yieldStrain, double creep, int enabled) { sb::soft_body_set_plasticity(wm(world), id as u32, yieldStrain, creep, enabled as u8).0 as jbyte });

jni!(boolean softBodyTearNow(long world, int id) { sb::soft_body_tear_now(wm(world), id as u32).0 as jbyte });

// Phase 11: inflation / pressure (a closed triangle mesh inflated along its normals)
jni!(boolean softBodySetPressure(long world, int id, double pressure) { sb::soft_body_set_pressure(wm(world), id as u32, pressure).0 as jbyte });

// Phase 12: soft-body self-collision: spatial-hash broad phase + per-iteration position projection
jni!(boolean softBodySetSelfCollision(long world, int id, double radius, double stiffness) { sb::soft_body_set_self_collision(wm(world), id as u32, radius, stiffness).0 as jbyte });

// Phase 13: change a single spring stiffness at runtime (Hookean k)
jni!(boolean softBodySetSpringStiffness(long world, int id, int index, double stiffness) { sb::soft_body_set_spring_stiffness(wm(world), id as u32, index as u32, stiffness).0 as jbyte });

// Phase 13: change a single XPBD distance-constraint compliance at runtime (compliance α)
jni!(boolean softBodySetDistanceConstraintCompliance(long world, int id, int index, double compliance) { sb::soft_body_set_distance_constraint_compliance(wm(world), id as u32, index as u32, compliance).0 as jbyte });

// Phase 19: anisotropic compliance (compression side)
jni!(boolean softBodySetDistanceConstraintCompression(long world, int id, int index, double compression) { sb::soft_body_set_distance_constraint_compression(wm(world), id as u32, index as u32, compression).0 as jbyte });

// Phase 14: soft-soft collision (soft-soft / cross-body): a world-level spatial hash + per-soft-body-pair projection
jni!(boolean softBodySetCrossCollision(long world, int id, double radius, double stiffness) { sb::soft_body_set_cross_collision(wm(world), id as u32, radius, stiffness).0 as jbyte });

// Phase 20: soft-soft contact friction (self-collision / cross-body)
jni!(boolean softBodySetSelfCollisionFriction(long world, int id, double mu) { sb::soft_body_set_self_collision_friction(wm(world), id as u32, mu).0 as jbyte });

jni!(boolean softBodySetCrossCollisionFriction(long world, int id, double mu) { sb::soft_body_set_cross_collision_friction(wm(world), id as u32, mu).0 as jbyte });

// Phase 16: volume-conservation constraint (separate compliance)
jni!(boolean softBodySetVolumeConservation(long world, int id, double compliance) { sb::soft_body_set_volume_conservation(wm(world), id as u32, compliance).0 as jbyte });

jni!(boolean softBodySetCorotated(long world, int id, double stiffness) { sb::soft_body_set_corotated(wm(world), id as u32, stiffness).0 as jbyte });

jni!(boolean softBodySetNeoHookean(long world, int id, double stiffness) { sb::soft_body_set_neo_hookean(wm(world), id as u32, stiffness).0 as jbyte });

// Phase 17: cohesion between soft bodies (tearable adhesion)
jni!(boolean softBodySetCohesion(long world, int id, double radius, double stiffness, double breakDistance) { sb::soft_body_set_cohesion(wm(world), id as u32, radius, stiffness, breakDistance).0 as jbyte });

// Phase 18: global internal damping
jni!(boolean softBodySetDamping(long world, int id, double d) { sb::soft_body_set_damping(wm(world), id as u32, d).0 as jbyte });

// Phase 31: active strain / muscle contraction (per-edge effective rest length = rest*(1-activation))
jni!(boolean softBodySetActivation(long world, int id, double gamma) { sb::soft_body_set_activation(wm(world), id as u32, gamma).0 as jbyte });

jni!(boolean softBodySetSpringActivation(long world, int id, int index, double activation) { sb::soft_body_set_spring_activation(wm(world), id as u32, index as u32, activation).0 as jbyte });

jni!(boolean softBodySetDistanceConstraintActivation(long world, int id, int index, double activation) { sb::soft_body_set_distance_constraint_activation(wm(world), id as u32, index as u32, activation).0 as jbyte });

// Phase 32: muscle fibre direction (direction of anisotropic active contraction)
jni!(boolean softBodySetFibreDirection(long world, int id, int index, double dx, double dy, double dz) { sb::soft_body_set_fibre_direction(wm(world), id as u32, index as u32, dx, dy, dz).0 as jbyte });

jni!(boolean softBodySetSpringFibreDirection(long world, int id, int index, double dx, double dy, double dz) { sb::soft_body_set_spring_fibre_direction(wm(world), id as u32, index as u32, dx, dy, dz).0 as jbyte });

// Phase 5f: soft-body/rigid-body collision (proxy collider bridge)
jni!(boolean softBodyEnableCollision(long world, int id, double particle_radius, int enabled) { sb::soft_body_enable_collision(wm(world), id as u32, particle_radius, jb(enabled)).0 as jbyte });

// Phase 5f: soft-body skeleton binding + per-vertex skin weights (fills in the previously missing JNI binding)
jni!(int softBodyBindSkeleton(long world, int id, int boneCount, long bones) {
    sb::soft_body_bind_skeleton(wm(world), id as u32, checked_u32_from_jint(boneCount), bones as *const u64) as jint
});

jni!(boolean softBodySetVertexWeights(long world, int id, int particleIndex, long boneIndices, long weights) {
    sb::soft_body_set_vertex_weights(wm(world), id as u32, particleIndex as u32, boneIndices as *const u32, weights as *const f64).0 as jbyte
});

jni!(int softChainNodeHandles(long world, long outHandles, int capacity) {
    sb::soft_chain_node_handles(wcp(world), outHandles as *mut RRaw, checked_u32_from_jint(capacity)) as jint
});
