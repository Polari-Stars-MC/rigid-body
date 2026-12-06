//! `rapier` / `lifecycle` / `events`: 14 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(void worldClearEvents(long world) { ev::world_clear_events(wm(world)); });

jni!(void worldClearContactPairFilterCallback(long world) { ev::world_clear_contact_pair_filter_callback(wm(world)); });

jni!(void worldClearIntersectionPairFilterCallback(long world) { ev::world_clear_intersection_pair_filter_callback(wm(world)); });

jni!(boolean worldClearCoulombFrictionLaw(long world) { ev::world_clear_coulomb_friction_law(wm(world)); Bool::TRUE.0 as jbyte });

jni!(boolean worldClearAirDragLaw(long world) { ev::world_clear_air_drag_law(wm(world)); Bool::TRUE.0 as jbyte });

jni!(boolean worldClearExternalForceLaw(long world) { ev::world_clear_external_force_law(wm(world)); Bool::TRUE.0 as jbyte });

jni!(boolean worldClearNewtonGravityLaw(long world) { ev::world_clear_newton_gravity_law(wm(world)); Bool::TRUE.0 as jbyte });

jni!(boolean worldClearSolarWindPressureLaw(long world) { ev::world_clear_solar_wind_pressure_law(wm(world)); Bool::TRUE.0 as jbyte });

jni!(boolean worldClearDynamicalFrictionLaw(long world) { ev::world_clear_dynamical_friction_law(wm(world)); Bool::TRUE.0 as jbyte });

jni!(boolean worldClearMonDGravityLaw(long world) { ev::world_clear_mond_gravity_law(wm(world)); Bool::TRUE.0 as jbyte });

jni!(boolean worldClearEddingtonRadiationPressureLaw(long world) { ev::world_clear_eddington_radiation_pressure_law(wm(world)); Bool::TRUE.0 as jbyte });

jni!(boolean worldClearXrayIrradiationLaw(long world) { ev::world_clear_xray_irradiation_law(wm(world)); Bool::TRUE.0 as jbyte });

jni!(boolean worldClearPulsarMagneticDipoleLaw(long world) { ev::world_clear_pulsar_magnetic_dipole_law(wm(world)); Bool::TRUE.0 as jbyte });

jni!(boolean worldClearJeansEscapeLaw(long world) { ev::world_clear_jeans_escape_law(wm(world)); Bool::TRUE.0 as jbyte });
