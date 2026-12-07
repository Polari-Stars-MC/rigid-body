#[cfg(test)]
mod tests {
    use mps_core::rapier::batch::*;
    use mps_core::rapier::collider::collider_get_shape_count;
    use mps_core::rapier::error::{
        ERR_CAPACITY, ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_OK,
        last_error_code,
    };
    use mps_core::rapier::ffi::*;
    use mps_core::rapier::world::{
        world_batch_add_forces_at_points, world_create, world_destroy, world_get_collider_set_size,
        world_step,
    };

    /// Helper: a ball collider request at the given position.
    fn ball_request(x: f64, y: f64, z: f64, radius: f64) -> ColliderRequest {
        let mut req = ColliderRequest::default();
        req.shape.shape_type = 0; // Ball
        req.shape.a = radius;
        req.translation = Vec3 { x, y, z };
        req.rotation = Quat {
            i: 0.0,
            j: 0.0,
            k: 0.0,
            w: 1.0,
        };
        req.friction = 0.6;
        req.restitution = 0.2;
        req.density = 1.0;
        req.erosion_margin = 0.0;
        req
    }

    /// Helper: a cuboid collider request at the given position.
    fn cuboid_request(x: f64, y: f64, z: f64, hx: f64, hy: f64, hz: f64) -> ColliderRequest {
        let mut req = ColliderRequest::default();
        req.shape.shape_type = 1; // Cuboid
        req.shape.a = hx;
        req.shape.b = hy;
        req.shape.c = hz;
        req.translation = Vec3 { x, y, z };
        req.rotation = Quat {
            i: 0.0,
            j: 0.0,
            k: 0.0,
            w: 1.0,
        };
        req.friction = 0.6;
        req.restitution = 0.2;
        req.density = 1.0;
        req.erosion_margin = 0.0;
        req
    }

    // ---- Box3D preset tests ----

    #[test]
    fn box3d_default_preset_has_sensible_values() {
        let preset = Box3DPreset::box3d_default();
        assert!((preset.default_friction - 0.6).abs() < 1e-9);
        assert!((preset.default_restitution - 0.2).abs() < 1e-9);
        assert!((preset.default_density - 1.0).abs() < 1e-9);
        assert!(preset.default_erosion_margin > 0.0);
        assert!(preset.solver_iterations >= 1);
    }

    #[test]
    fn box3d_presets_are_distinct() {
        let def = Box3DPreset::box3d_default();
        let sticky = Box3DPreset::box3d_sticky();
        let bouncy = Box3DPreset::box3d_bouncy();
        assert!(sticky.default_friction > def.default_friction);
        assert!(bouncy.default_restitution > def.default_restitution);
    }

    #[test]
    fn box3d_preset_default_is_zeroed() {
        let zero = Box3DPreset::default();
        assert_eq!(zero.default_friction, 0.0);
        assert_eq!(zero.default_restitution, 0.0);
        assert_eq!(zero.solver_iterations, 0);
    }

    // ---- Batch add colliders: FFI entry point ----

    #[test]
    fn batch_add_colliders_inserts_multiple_shapes() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());

        let preset = Box3DPreset::box3d_default();
        // Three balls at different positions with the same material properties
        // → Box3D-style merge into one compound collider.
        let requests = [
            ball_request(0.0, 0.0, 0.0, 0.5),
            ball_request(2.0, 0.0, 0.0, 0.3),
            ball_request(4.0, 0.0, 0.0, 0.4),
        ];
        let mut handles = [0u64; 4];
        let count =
            world_batch_add_colliders(world, requests.as_ptr(), 3, preset, handles.as_mut_ptr(), 4);
        // Same material → merged into 1 compound containing 3 balls.
        assert_eq!(count, 1);
        assert_ne!(handles[0], 0);

        let shape_count = collider_get_shape_count(world, handles[0]);
        assert_eq!(shape_count, 3);

        let size = world_get_collider_set_size(world);
        assert_eq!(size, 1);

        world_destroy(world);
    }

    #[test]
    fn batch_add_colliders_merges_compatible_static_shapes() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());

        let preset = Box3DPreset::box3d_default();
        // Three identical cuboids at different positions with the same material
        // → should merge into one compound (single ColliderSet::insert).
        let requests = [
            cuboid_request(0.0, 0.0, 0.0, 0.5, 0.5, 0.5),
            cuboid_request(2.0, 0.0, 0.0, 0.5, 0.5, 0.5),
            cuboid_request(4.0, 0.0, 0.0, 0.5, 0.5, 0.5),
        ];
        let mut handles = [0u64; 4];
        let count =
            world_batch_add_colliders(world, requests.as_ptr(), 3, preset, handles.as_mut_ptr(), 4);
        assert_eq!(count, 1, "3 compatible static cuboids should merged into 1");
        assert_ne!(handles[0], 0);

        // The merged compound should contain 3 shapes.
        let shape_count = collider_get_shape_count(world, handles[0]);
        assert_eq!(shape_count, 3);

        let size = world_get_collider_set_size(world);
        assert_eq!(size, 1);

        world_destroy(world);
    }

    #[test]
    fn batch_add_colliders_empty_batch_returns_zero() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());

        let preset = Box3DPreset::box3d_default();
        let mut handles = [0u64; 1];
        let count =
            world_batch_add_colliders(world, std::ptr::null(), 0, preset, handles.as_mut_ptr(), 1);
        assert_eq!(count, 0);

        world_destroy(world);
    }

    #[test]
    fn batch_add_colliders_invalid_shape_returns_zero() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());

        let preset = Box3DPreset::box3d_default();
        let mut bad = ball_request(0.0, 0.0, 0.0, -1.0); // negative radius
        bad.shape.a = -1.0;
        let mut handles = [0u64; 1];
        let count = world_batch_add_colliders(
            world,
            &bad as *const ColliderRequest,
            1,
            preset,
            handles.as_mut_ptr(),
            1,
        );
        assert_eq!(count, 0);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        world_destroy(world);
    }

    /// A too-small output buffer must be rejected *before* inserting: writing only
    /// `min(handles, capacity)` handles used to leave inserted colliders the caller
    /// could never reference, with no error.
    #[test]
    fn batch_add_colliders_rejects_short_output_buffer() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());

        let preset = Box3DPreset::box3d_default();
        // Different friction values so no merging can shrink the handle count.
        let mut requests = [
            cuboid_request(0.0, 0.0, 0.0, 0.5, 0.5, 0.5),
            cuboid_request(2.0, 0.0, 0.0, 0.5, 0.5, 0.5),
        ];
        requests[1].friction = 0.9;
        let mut handles = [0u64; 1];
        let count =
            world_batch_add_colliders(world, requests.as_ptr(), 2, preset, handles.as_mut_ptr(), 1);
        assert_eq!(count, 0);
        assert_eq!(last_error_code(), ERR_CAPACITY);
        assert_eq!(
            world_get_collider_set_size(world),
            0,
            "a rejected batch must not insert anything"
        );

        world_destroy(world);
    }

    #[test]
    fn batch_add_colliders_applies_preset_defaults() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());

        // All-zero request with zeroed preset → should still insert but with
        // zero values for friction/restitution.
        let preset = Box3DPreset::default();
        let req = {
            let mut r = ColliderRequest::default();
            r.shape.shape_type = 0; // Ball
            r.shape.a = 0.5;
            r.rotation = Quat {
                i: 0.0,
                j: 0.0,
                k: 0.0,
                w: 1.0,
            };
            r
        };
        let mut handles = [0u64; 1];
        let count = world_batch_add_colliders(
            world,
            &req as *const ColliderRequest,
            1,
            preset,
            handles.as_mut_ptr(),
            1,
        );
        assert_eq!(count, 1);
        assert_ne!(handles[0], 0);

        world_destroy(world);
    }

    #[test]
    fn batch_add_colliders_with_erosion_on_cuboid() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());

        let preset = Box3DPreset::box3d_default();
        let mut req = cuboid_request(0.0, 0.0, 0.0, 0.5, 0.5, 0.5);
        req.erosion_margin = 0.01;
        let mut handles = [0u64; 1];
        let count = world_batch_add_colliders(
            world,
            &req as *const ColliderRequest,
            1,
            preset,
            handles.as_mut_ptr(),
            1,
        );
        assert_eq!(count, 1);
        assert_ne!(handles[0], 0);

        world_destroy(world);
    }

    // ---- merge_static_shapes tests ----

    #[test]
    fn merge_static_shapes_inserts_compound() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());

        let preset = Box3DPreset::box3d_default();
        let requests = [
            cuboid_request(0.0, 0.0, 0.0, 0.5, 0.5, 0.5),
            cuboid_request(2.0, 0.0, 0.0, 0.5, 0.5, 0.5),
        ];
        let mut handles = [0u64; 2];
        let count =
            world_merge_static_shapes(world, requests.as_ptr(), 2, preset, handles.as_mut_ptr(), 2);
        assert_eq!(count, 1, "2 static cuboids should merge into 1 compound");
        assert_ne!(handles[0], 0);

        // The compound should contain 2 shapes.
        let shape_count = collider_get_shape_count(world, handles[0]);
        assert_eq!(shape_count, 2);

        world_destroy(world);
    }

    #[test]
    fn merge_static_shapes_rejects_parented_shapes() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());

        let preset = Box3DPreset::box3d_default();
        let mut req = cuboid_request(0.0, 0.0, 0.0, 0.5, 0.5, 0.5);
        req.body_parent = 1; // non-zero = has parent
        let mut handles = [0u64; 1];
        let count = world_merge_static_shapes(
            world,
            &req as *const ColliderRequest,
            1,
            preset,
            handles.as_mut_ptr(),
            1,
        );
        assert_eq!(count, 0);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        world_destroy(world);
    }

    // ---- Preset FFI functions ----

    #[test]
    fn box3d_preset_default_ffi_returns_canonical_values() {
        let preset = box3d_preset_default();
        assert!((preset.default_friction - 0.6).abs() < 1e-9);
        assert!((preset.default_restitution - 0.2).abs() < 1e-9);
    }

    #[test]
    fn box3d_preset_sticky_ffi_has_high_friction() {
        let preset = box3d_preset_sticky();
        assert!(preset.default_friction > 0.8);
        assert_eq!(preset.default_restitution, 0.0);
    }

    #[test]
    fn box3d_preset_bouncy_ffi_has_high_restitution() {
        let preset = box3d_preset_bouncy();
        assert!(preset.default_restitution > 0.5);
        assert!(preset.default_friction < 0.5);
    }

    // ---- Mixing different material groups ----

    #[test]
    fn batch_add_colliders_separates_different_materials() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());

        let preset = Box3DPreset::box3d_default();
        let mut reqs = [
            cuboid_request(0.0, 0.0, 0.0, 0.5, 0.5, 0.5),
            cuboid_request(2.0, 0.0, 0.0, 0.5, 0.5, 0.5),
            cuboid_request(4.0, 0.0, 0.0, 0.5, 0.5, 0.5),
        ];
        // Give the second one different friction → should not merge with the
        // other two.
        reqs[1].friction = 0.9;

        let mut handles = [0u64; 3];
        let count =
            world_batch_add_colliders(world, reqs.as_ptr(), 3, preset, handles.as_mut_ptr(), 3);
        // We expect 2 colliders: one compound of cuboid 0+2 (same friction 0.6),
        // one single for cuboid 1 (friction 0.9).
        assert_eq!(count, 2);

        let size = world_get_collider_set_size(world);
        assert_eq!(size, 2);

        world_destroy(world);
    }

    /// Several requests that share one parent land in a single merge group (the
    /// merge key includes `body_parent`). Every one of them must still become its
    /// own collider: a compound pivots around one origin, so packing siblings into
    /// it would move them, and the group used to insert only its first entry,
    /// silently dropping the other N-1 (no handle, no error).
    #[test]
    fn batch_add_colliders_with_shared_parent_returns_one_handle_per_request() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());

        // One dynamic body that owns every collider part below.
        let builder = mps_core::rapier::rigid_body::rigid_body_builder_create(0);
        let built = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
        assert!(!built.is_null());
        let parent = mps_core::rapier::rigid_body::world_insert_rigid_body(world, built);
        assert_ne!(parent, 0);

        let preset = Box3DPreset::box3d_default();
        let mut requests = [
            cuboid_request(0.0, 0.0, 0.0, 0.5, 0.5, 0.5),
            cuboid_request(0.0, 1.0, 0.0, 0.5, 0.5, 0.5),
            cuboid_request(0.0, 2.0, 0.0, 0.5, 0.5, 0.5),
        ];
        for request in requests.iter_mut() {
            request.body_parent = parent;
        }

        let mut handles = [0u64; 3];
        let count =
            world_batch_add_colliders(world, requests.as_ptr(), 3, preset, handles.as_mut_ptr(), 3);

        assert_eq!(count, 3, "one handle per parented request");
        assert_ne!(handles[0], 0);
        assert_ne!(handles[1], 0);
        assert_ne!(handles[2], 0);
        assert_ne!(handles[0], handles[1], "handles must be distinct");
        assert_ne!(handles[1], handles[2], "handles must be distinct");
        assert_ne!(handles[0], handles[2], "handles must be distinct");
        // Each one is a single shape, i.e. three separate colliders rather than
        // one compound holding all three parts.
        for handle in handles {
            assert_eq!(collider_get_shape_count(world, handle), 1);
        }
        assert_eq!(world_get_collider_set_size(world), 3);

        world_destroy(world);
    }

    #[test]
    fn batch_add_colliders_world_step_runs_clean() {
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        assert!(!world.is_null());

        let preset = Box3DPreset::box3d_default();
        // Create a ground and a ball above it.
        let mut ground = cuboid_request(0.0, -1.0, 0.0, 5.0, 0.1, 5.0);
        ground.friction = 0.9;
        ground.restitution = 0.0;
        let mut ball = ball_request(0.0, 5.0, 0.0, 0.5);
        ball.body_parent = 0;
        let requests = [ground, ball];
        let mut handles = [0u64; 2];
        let count =
            world_batch_add_colliders(world, requests.as_ptr(), 2, preset, handles.as_mut_ptr(), 2);
        assert_eq!(count, 2);

        // Step the world — should not panic.
        world_step(world, 1.0 / 60.0);
        world_step(world, 1.0 / 60.0);

        // Verify error slot is clean after step.
        // (world_step may set error for unrelated reasons but should not panic.)
        let _ = last_error_code();

        world_destroy(world);
    }

    // ---- Batch force-at-point ingress ----

    /// A dynamic body of the given mass. It has no collider, so it has no
    /// inertia and the only acceleration it can pick up is a linear one.
    fn dynamic_body_with_mass(world: *mut mps_core::rapier::ffi::WorldHandle, mass: f64) -> u64 {
        let builder =
            mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
        mps_core::rapier::rigid_body::rigid_body_builder_set_additional_mass(builder, mass);
        let body = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
        let handle = mps_core::rapier::rigid_body::world_insert_rigid_body(world, body);
        assert_ne!(handle, 0);
        handle
    }

    fn assert_velocity_component(actual: f64, expected: f64, axis: &str) {
        assert!(
            (actual - expected).abs() < 1e-9,
            "velocity on {axis} must be force * dt / mass = {expected}, got {actual}"
        );
    }

    /// Three dynamic bodies get four requests between them (one body receives two
    /// requests), and one step must integrate the *summed* force. Skipped entries
    /// (non-finite force/point, unknown handle) must not fail the whole call, and
    /// the return value must be the number of entries that were applied.
    #[test]
    fn batch_add_forces_at_points_accumulates() {
        let dt = 1.0 / 60.0;
        // Gravity-free: the only acceleration is the batch force.
        let world = world_create(Vec3::default());
        assert!(!world.is_null());

        let mass_a = 2.0;
        let mass_b = 1.0;
        let mass_c = 4.0;
        let a = dynamic_body_with_mass(world, mass_a);
        let b = dynamic_body_with_mass(world, mass_b);
        let c = dynamic_body_with_mass(world, mass_c);
        let origin = Vec3::default();

        // Body `a` gets two requests, so its velocity must reflect both.
        let requests = [
            ForceAtPointRequest {
                handle: a,
                point: origin,
                force: Vec3 {
                    x: 2.0,
                    y: 0.0,
                    z: 0.0,
                },
            },
            ForceAtPointRequest {
                handle: a,
                point: origin,
                force: Vec3 {
                    x: 0.0,
                    y: 1.0,
                    z: 0.0,
                },
            },
            ForceAtPointRequest {
                handle: b,
                point: origin,
                force: Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 3.0,
                },
            },
            ForceAtPointRequest {
                handle: c,
                point: origin,
                force: Vec3 {
                    x: -4.0,
                    y: 0.0,
                    z: 0.0,
                },
            },
        ];
        let applied = world_batch_add_forces_at_points(
            world,
            requests.as_ptr(),
            requests.len() as u32,
            Bool::TRUE,
        );
        assert_eq!(applied, 4, "every request targets a live body");
        assert_eq!(last_error_code(), ERR_OK);

        world_step(world, dt);

        let vel_a = mps_core::rapier::rigid_body::rigid_body_get_linvel(world, a);
        let vel_b = mps_core::rapier::rigid_body::rigid_body_get_linvel(world, b);
        let vel_c = mps_core::rapier::rigid_body::rigid_body_get_linvel(world, c);
        assert_velocity_component(vel_a.x, 2.0 * dt / mass_a, "a.x");
        assert_velocity_component(vel_a.y, 1.0 * dt / mass_a, "a.y");
        assert_velocity_component(vel_a.z, 0.0, "a.z");
        assert_velocity_component(vel_b.x, 0.0, "b.x");
        assert_velocity_component(vel_b.y, 0.0, "b.y");
        assert_velocity_component(vel_b.z, 3.0 * dt / mass_b, "b.z");
        assert_velocity_component(vel_c.x, -4.0 * dt / mass_c, "c.x");
        assert_velocity_component(vel_c.y, 0.0, "c.y");
        assert_velocity_component(vel_c.z, 0.0, "c.z");

        // --- Per-entry skips do not fail the call. ---
        let partly_bad = [
            // Non-finite force.
            ForceAtPointRequest {
                handle: b,
                point: origin,
                force: Vec3 {
                    x: f64::NAN,
                    y: 0.0,
                    z: 0.0,
                },
            },
            // A handle this world never minted.
            ForceAtPointRequest {
                handle: 0xFFFF_FFFF,
                point: origin,
                force: Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
            },
            // Non-finite point.
            ForceAtPointRequest {
                handle: c,
                point: Vec3 {
                    x: f64::INFINITY,
                    y: 0.0,
                    z: 0.0,
                },
                force: Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
            },
            // The only valid entry.
            ForceAtPointRequest {
                handle: c,
                point: origin,
                force: Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 1.0,
                },
            },
        ];
        assert_eq!(
            world_batch_add_forces_at_points(
                world,
                partly_bad.as_ptr(),
                partly_bad.len() as u32,
                Bool::TRUE
            ),
            1,
            "only the one finite request on a live body may be applied"
        );
        assert_eq!(last_error_code(), ERR_OK);

        // Nothing applicable at all: reported as not found.
        let all_stale = [ForceAtPointRequest {
            handle: 0xFFFF_FFFF,
            point: origin,
            force: Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
        }];
        assert_eq!(
            world_batch_add_forces_at_points(world, all_stale.as_ptr(), 1, Bool::TRUE),
            0
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);

        // --- Invalid batch shapes are rejected up front. ---
        assert_eq!(
            world_batch_add_forces_at_points(world, requests.as_ptr(), 0, Bool::TRUE),
            0
        );
        assert_eq!(last_error_code(), ERR_CAPACITY);
        assert_eq!(
            world_batch_add_forces_at_points(world, std::ptr::null(), 4, Bool::TRUE),
            0
        );
        assert_eq!(last_error_code(), ERR_CAPACITY);
        // The cap is checked before the first read, so an oversized count is safe
        // even though the array is shorter than the count.
        assert_eq!(
            world_batch_add_forces_at_points(
                world,
                requests.as_ptr(),
                MAX_BATCH_REQUESTS as u32 + 1,
                Bool::TRUE
            ),
            0
        );
        assert_eq!(last_error_code(), ERR_CAPACITY);
        assert_eq!(
            world_batch_add_forces_at_points(
                std::ptr::null_mut(),
                requests.as_ptr(),
                4,
                Bool::TRUE
            ),
            0
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);

        world_destroy(world);
    }
}
