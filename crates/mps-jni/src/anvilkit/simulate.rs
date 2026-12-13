//! `anvilkit` / `simulate` / `anvilkit`: 6 JNI entries.
//!
//! Purpose: advancing, syncing and applying forces to a live world.
//! Domain: the MPS module the entries drive.

#[cfg(feature = "anvilkit-bridge")]
use crate::prelude::*;

#[cfg(feature = "anvilkit-bridge")]
jni!(void anvilKitAppUpdate(long app) { ak::anvilkit_app_update(m::<AKH>(app)); });

#[cfg(feature = "anvilkit-bridge")]
jni!(int anvilKitAppSyncToWorld(long app, long world) {
    ak::anvilkit_app_sync_to_world(m::<AKH>(app), wm(world)) as jint
});

#[cfg(feature = "anvilkit-bridge")]
jni!(boolean anvilKitAppApplyAeroSurfaces(long app, long world, long entity_bits, double wind_x, double wind_y, double wind_z, double air_density, long surfaces, int surface_count, int wake_up, long out_report) {
    ak::anvilkit_app_apply_aero_surfaces(m::<AKH>(app), wm(world), entity_bits as u64, v3(wind_x, wind_y, wind_z), air_density, p::<AeroSurface>(surfaces), checked_u32_from_jint(surface_count), jb(wake_up), pm::<AeroForceReport>(out_report)).0 as jbyte
});

#[cfg(feature = "anvilkit-bridge")]
jni!(boolean anvilKitAppApplyAeroVoxelGrid(long app, long world, long entity_bits, double wind_x, double wind_y, double wind_z, double air_density, long voxels, int size_x, int size_y, int size_z, double voxel_size, double origin_x, double origin_y, double origin_z, double drag_coefficient, double lift_coefficient, int wake_up, long out_report) {
    ak::anvilkit_app_apply_aero_voxel_grid(m::<AKH>(app), wm(world), entity_bits as u64, v3(wind_x, wind_y, wind_z), air_density, p::<u8>(voxels), checked_u32_from_jint(size_x), checked_u32_from_jint(size_y), checked_u32_from_jint(size_z), voxel_size, v3(origin_x, origin_y, origin_z), drag_coefficient, lift_coefficient, jb(wake_up), pm::<AeroForceReport>(out_report)).0 as jbyte
});

#[cfg(feature = "anvilkit-bridge")]
jni!(boolean anvilKitAppApplyFluidAabbForces(long app, long world, long entity_bits, double center_x, double center_y, double center_z, double half_x, double half_y, double half_z, double density, double linear_drag, double quadratic_drag, double angular_drag, double flow_x, double flow_y, double flow_z, double gravity_x, double gravity_y, double gravity_z, double body_half_x, double body_half_y, double body_half_z, double body_volume, int wake_up, long out_report) {
    ak::anvilkit_app_apply_fluid_aabb_forces(
        m::<AKH>(app),
        wm(world),
        entity_bits as u64,
        FluidVolume {
            center: v3(center_x, center_y, center_z),
            half_extents: v3(half_x, half_y, half_z),
            density,
            linear_drag,
            quadratic_drag,
            angular_drag,
            flow_velocity: v3(flow_x, flow_y, flow_z),
            gravity: v3(gravity_x, gravity_y, gravity_z),
        },
        v3(body_half_x, body_half_y, body_half_z),
        body_volume,
        jb(wake_up),
        pm::<FluidForceReport>(out_report)
    ).0 as jbyte
});

#[cfg(feature = "anvilkit-bridge")]
jni!(boolean anvilKitAppApplyTrajectoryForces(long app, long world, long entity_bits, double gravity_x, double gravity_y, double gravity_z, double flow_x, double flow_y, double flow_z, double mass, double reference_area, double density, double drag_coefficient, double lift_coefficient, double lift_x, double lift_y, double lift_z, int wake_up, long out_report) {
    ak::anvilkit_app_apply_trajectory_forces(
        m::<AKH>(app),
        wm(world),
        entity_bits as u64,
        TrajectoryEnvironment {
            gravity: v3(gravity_x, gravity_y, gravity_z),
            flow_velocity: v3(flow_x, flow_y, flow_z),
            mass,
            reference_area,
            density,
            drag_coefficient,
            lift_coefficient,
            lift_direction: v3(lift_x, lift_y, lift_z),
        },
        jb(wake_up),
        pm::<TrajectoryForceReport>(out_report)
    ).0 as jbyte
});
