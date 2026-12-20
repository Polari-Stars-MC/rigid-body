//! `rapier` / `state` / `events`: 21 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean worldRegisterTerrainGravityPolyhedron(long world, long vertices_xyz, int n_vertices, long face_indices, int n_faces, double density) {
    ev::world_register_terrain_gravity_polyhedron(wm(world), p::<f64>(vertices_xyz), checked_u32_from_jint(n_vertices), p::<u32>(face_indices), checked_u32_from_jint(n_faces), density).0 as jbyte
});

jni!(boolean worldRegisterTerrainGravityDem(long world, long dem, int nx, int ny, double resolution, double reference_radius, double surface_density) {
    ev::world_register_terrain_gravity_dem(wm(world), p::<f64>(dem), checked_u32_from_jint(nx), checked_u32_from_jint(ny), resolution, reference_radius, surface_density).0 as jbyte
});

jni!(boolean worldRegisterTerrainGravityMascon(long world) {
    ev::world_register_terrain_gravity_mascon(wm(world)).0 as jbyte
});

jni!(boolean worldUnregisterTerrainGravity(long world) {
    ev::world_unregister_terrain_gravity(wm(world)).0 as jbyte
});

jni!(long worldGetCollisionEvent(long world, int index, long out_event) {
    let event = ev::world_get_collision_event(wcp(world), u32_from_jint(index));
    if let Some(out) = unsafe { pm::<CER>(out_event).as_mut() } { *out = event; }
    handle_or_fail(event.collider1 as u64)
});

jni!(int worldGetCollisionEvents(long world, long out_events, int capacity) {
    ev::world_get_collision_events(wcp(world), pm::<CER>(out_events), checked_u32_from_jint(capacity)) as jint
});

jni!(int worldCollisionEventCapacity(long world) { let _ = world; ev::world_collision_event_capacity() as jint });

jni!(long worldGetContactForceEvent(long world, int index, long out_event) {
    let event = ev::world_get_contact_force_event(wcp(world), u32_from_jint(index));
    if let Some(out) = unsafe { pm::<ContactForceEventRecord>(out_event).as_mut() } { *out = event; }
    handle_or_fail(event.collider1 as u64)
});

jni!(int worldGetContactForceEvents(long world, long out_events, int capacity) {
    ev::world_get_contact_force_events(wcp(world), pm::<ContactForceEventRecord>(out_events), checked_u32_from_jint(capacity)) as jint
});

// =========================================================================
// Force law API — Coulomb friction, air drag, external force, Newton gravity
// =========================================================================
jni!(boolean worldSetCoulombFrictionLaw(long world, double static_coefficient, double dynamic_coefficient, double velocity_threshold, int enabled) {
    ev::world_set_coulomb_friction_law(wm(world), CoulombFrictionLaw {
        static_coefficient, dynamic_coefficient, velocity_threshold, enabled: jb(enabled),
    }).0 as jbyte
});

jni!(boolean worldSetAirDragLaw(long world, double fluid_vx, double fluid_vy, double fluid_vz, double density, double viscosity, double char_len, double ref_area, double cd, double re_limit, int enabled) {
    ev::world_set_air_drag_law(wm(world), AirDragLaw {
        fluid_velocity: v3(fluid_vx, fluid_vy, fluid_vz), density, dynamic_viscosity: viscosity,
        characteristic_length: char_len, reference_area: ref_area, drag_coefficient: cd,
        reynolds_stokes_limit: re_limit, enabled: jb(enabled),
    }).0 as jbyte
});

jni!(boolean worldSetExternalForceLaw(long world, double buoyancy_gravity_x, double buoyancy_gravity_y, double buoyancy_gravity_z, double fluid_density, double displaced_volume, int buoyancy_enabled, double charge, double electric_x, double electric_y, double electric_z, double magnetic_x, double magnetic_y, double magnetic_z, int em_enabled, double spring_x, double spring_y, double spring_z, double spring_stiffness, double spring_damping, int elastic_enabled, double gravity_source_x, double gravity_source_y, double gravity_source_z, double gravitational_parameter, int gravity_enabled, int enabled) {
    ev::world_set_external_force_law(wm(world), ExternalForceLaw {
        buoyancy_gravity: v3(buoyancy_gravity_x, buoyancy_gravity_y, buoyancy_gravity_z),
        fluid_density, displaced_volume, buoyancy_enabled: jb(buoyancy_enabled),
        charge, electric_field: v3(electric_x, electric_y, electric_z),
        magnetic_field: v3(magnetic_x, magnetic_y, magnetic_z), electromagnetic_enabled: jb(em_enabled),
        spring_anchor: v3(spring_x, spring_y, spring_z), spring_stiffness, spring_damping,
        elastic_enabled: jb(elastic_enabled),
        gravity_source: v3(gravity_source_x, gravity_source_y, gravity_source_z),
        gravitational_parameter, gravity_enabled: jb(gravity_enabled),
        enabled: jb(enabled),
    }).0 as jbyte
});

jni!(boolean worldSetNewtonGravityLaw(long world, double gravitational_constant, double min_distance, double max_distance, int enabled) {
    ev::world_set_newton_gravity_law(wm(world), NewtonGravityLaw {
        gravitational_constant, min_distance, max_distance, enabled: jb(enabled),
    }).0 as jbyte
});

// =========================================================================
// Force law API — solar-wind pressure / dynamical friction / MOND gravity
// (PHYSICS_EXPANSION_PLAN C1: mirrors world_set_solar_wind_pressure_law &
// friends from mps-core events.rs.  See crates/mps-core/src/rapier/events.rs.)
// =========================================================================
jni!(boolean worldSetSolarWindPressureLaw(long world, double proton_density, double v_sw_mps, double wind_dir_x, double wind_dir_y, double wind_dir_z, double effective_area_m2, int enabled) {
    ev::world_set_solar_wind_pressure_law(wm(world), SolarWindPressureLaw {
        proton_density, v_sw_mps, wind_direction: v3(wind_dir_x, wind_dir_y, wind_dir_z),
        effective_area_m2, enabled: jb(enabled),
    }).0 as jbyte
});

jni!(boolean worldSetDynamicalFrictionLaw(long world, double background_density, double coulomb_log, int enabled) {
    ev::world_set_dynamical_friction_law(wm(world), DynamicalFrictionLaw {
        background_density_kg_m3: background_density, coulomb_log, enabled: jb(enabled),
    }).0 as jbyte
});

jni!(boolean worldSetMonDGravityLaw(long world, double newtonian_a, double mond_a_zero, double direction_x, double direction_y, double direction_z, int enabled) {
    ev::world_set_mond_gravity_law(wm(world), MonDGravityLaw {
        newtonian_a, mond_a_zero, direction: v3(direction_x, direction_y, direction_z),
        enabled: jb(enabled),
    }).0 as jbyte
});

// =========================================================================
// Force law API — Eddington-limited radiation pressure (PHYSICS_EXPANSION_PLAN C2)
// =========================================================================
jni!(boolean worldSetEddingtonRadiationPressureLaw(long world, double mass_kg, double opacity, double source_x, double source_y, double source_z, double effective_area_m2, int enabled) {
    ev::world_set_eddington_radiation_pressure_law(wm(world), EddingtonRadiationPressureLaw {
        mass_kg, opacity, source_position: v3(source_x, source_y, source_z),
        effective_area_m2, enabled: jb(enabled),
    }).0 as jbyte
});

// =========================================================================
// Force law API — X-ray disc bolometric irradiation (PHYSICS_EXPANSION_PLAN C3)
// =========================================================================
jni!(boolean worldSetXrayIrradiationLaw(long world, double k_t_eff_kev, double r_in_km, double spectral_hardening, double source_x, double source_y, double source_z, double effective_area_m2, int enabled) {
    ev::world_set_xray_irradiation_law(wm(world), XrayIrradiationLaw {
        k_t_eff_kev, r_in_km, spectral_hardening, source_position: v3(source_x, source_y, source_z),
        effective_area_m2, enabled: jb(enabled),
    }).0 as jbyte
});

// =========================================================================
// Force law API — Pulsar magnetic-dipole torque (PHYSICS_EXPANSION_PLAN C3)
// =========================================================================
jni!(boolean worldSetPulsarMagneticDipoleLaw(long world, double moment_of_inertia, double ns_radius_m, double period_ms, double period_derivative, double pulsar_x, double pulsar_y, double pulsar_z, double spin_x, double spin_y, double spin_z, double mu_x, double mu_y, double mu_z, int enabled) {
    ev::world_set_pulsar_magnetic_dipole_law(wm(world), PulsarMagneticDipoleLaw {
        moment_of_inertia, ns_radius_m, period_ms, period_derivative,
        pulsar_position: v3(pulsar_x, pulsar_y, pulsar_z),
        spin_axis: v3(spin_x, spin_y, spin_z),
        body_dipole_moment: v3(mu_x, mu_y, mu_z),
        enabled: jb(enabled),
    }).0 as jbyte
});

// =========================================================================
// Force law API — Jeans-escape drag (PHYSICS_EXPANSION_PLAN C4)
// =========================================================================
jni!(boolean worldSetJeansEscapeLaw(long world, double n_exo, double temperature, double escape_parameter, double mass_kg, double dir_x, double dir_y, double dir_z, double effective_area_m2, int enabled) {
    ev::world_set_jeans_escape_law(wm(world), JeansEscapeLaw {
        n_exo, temperature, escape_parameter, mass_kg,
        escape_direction: v3(dir_x, dir_y, dir_z),
        effective_area_m2, enabled: jb(enabled),
    }).0 as jbyte
});

jni!(boolean worldSetEventDispatchMode(long world, int mode) { ev::world_set_event_dispatch_mode(wm(world), u32_from_jint(mode)).0 as jbyte });
