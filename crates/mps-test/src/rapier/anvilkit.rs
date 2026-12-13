#[cfg(all(test, feature = "anvilkit-bridge"))]
mod tests {
    use mps_core::rapier::anvilkit::*;
    use mps_core::rapier::ffi::*;
    use mps_core::rapier::world::{world_create, world_destroy};

    fn test_material() -> MaterialProperties {
        MaterialProperties {
            density: 2.0,
            friction: 0.6,
            restitution: 0.3,
            youngs_modulus: 2.0e11,
            poisson_ratio: 0.3,
            thermal_expansion: 1.2e-5,
        }
    }

    #[test]
    fn material_formulas_work() {
        let material = test_material();
        let mut stress = StressStrainReport::default();
        assert_eq!(
            material_stress_strain_linear(material, 0.001, 10.0, &mut stress),
            Bool::TRUE
        );
        assert!(stress.stress > 0.0);
        assert!(stress.thermal_strain > 0.0);

        let rebound = material_elastic_collision_relative_speed(-5.0, material.restitution);
        assert!(rebound > 0.0);

        let mut hertz = HertzContactReport::default();
        assert_eq!(
            material_hertz_contact_force(
                material, material, 0.5, 0.5, 0.001, 0.2, 10.0, &mut hertz,
            ),
            Bool::TRUE
        );
        assert!(hertz.normal_force > 0.0);
        assert!(hertz.contact_area > 0.0);
        assert!(hertz.total_force > hertz.normal_force);
    }

    #[test]
    fn anvilkit_entity_links_to_soft_body() {
        let app = anvilkit_app_create();
        assert!(!app.is_null());
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        assert!(!world.is_null());

        // Spawn an anvilkit entity (a rigid body at the origin).
        let entity_bits = anvilkit_app_spawn_body(
            app,
            Vec3 {
                x: 1.0,
                y: 2.0,
                z: 3.0,
            },
            Quat {
                i: 0.0,
                j: 0.0,
                k: 0.0,
                w: 1.0,
            },
            0, // dynamic
        );
        assert_ne!(entity_bits, 0, "entity should spawn");

        // Bind a soft body to that entity.
        let sb_id =
            anvilkit_app_spawn_soft_body(app, world, entity_bits, 1.0, 80.0, 1.0, Bool::FALSE);
        assert!(sb_id != u32::MAX, "soft body should be created for entity");

        // The entity→soft-body reverse lookup must resolve.
        let looked_up = anvilkit_app_entity_to_soft_body(app, entity_bits);
        assert_eq!(looked_up, sb_id, "entity maps back to its soft body");

        // The soft body must exist in the world and contain the anchored particle.
        let sb = unsafe {
            (*world)
                .inner
                .soft_bodies
                .get(mps_core::rapier::soft_data::SoftBodyId(sb_id))
        };
        let sb = sb.expect("soft body present in world");
        // Phase 5c: the bound soft body is a bounding-box tetra mesh — eight corner
        // particles plus six tetrahedra (was a single point-mass before 5c).
        assert_eq!(
            sb.particles.len(),
            8,
            "bounding-box tetra soft body (8 corners)"
        );
        assert_eq!(
            sb.tetrahedra.len(),
            6,
            "bounding-box tetra soft body (6 tetrahedra)"
        );

        // A bogus entity yields the dense-id failure sentinel, not 0: the first
        // soft body of a world is id 0.
        assert_eq!(
            anvilkit_app_entity_to_soft_body(app, 0xFFFF_FFFF_FFFF_FFFF),
            u32::MAX
        );

        anvilkit_app_destroy(app);
        world_destroy(world);
    }

    /// Every constraint creation used to free the joint builder twice: the
    /// insert consumes the pointer (`Box::from_raw`) and the entry then called
    /// `joint_builder_destroy` on the same address. Churning the allocator with
    /// many create/remove cycles is what makes that visible (a double free of an
    /// identical block corrupts the next allocation instead of failing loudly).
    #[test]
    fn anvilkit_constraint_create_does_not_double_free_the_builder() {
        let app = anvilkit_app_create();
        assert!(!app.is_null());
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        assert!(!world.is_null());

        let unit_rotation = Quat {
            i: 0.0,
            j: 0.0,
            k: 0.0,
            w: 1.0,
        };
        let a = anvilkit_app_spawn_body(
            app,
            Vec3 {
                x: 0.0,
                y: 5.0,
                z: 0.0,
            },
            unit_rotation,
            0,
        );
        let b = anvilkit_app_spawn_body(
            app,
            Vec3 {
                x: 0.0,
                y: 4.0,
                z: 0.0,
            },
            unit_rotation,
            0,
        );
        assert_ne!(a, 0, "first entity should spawn");
        assert_ne!(b, 0, "second entity should spawn");
        assert_eq!(
            anvilkit_app_sync_to_world(app, world),
            2,
            "both entities reach the world"
        );

        for round in 0..8 {
            let constraint = anvilkit_app_create_constraint(
                app,
                world,
                a,
                b,
                0, // fixed
                Vec3 {
                    x: 0.0,
                    y: 1.0,
                    z: 0.0,
                },
                0.0,
                0.0,
                Bool::TRUE,
            );
            assert_ne!(constraint, 0, "round {round}: constraint should be created");
            assert_ne!(
                anvilkit_app_constraint_to_joint(app, constraint),
                0,
                "round {round}: constraint resolves to a joint"
            );
            assert_eq!(
                anvilkit_app_remove_constraint(app, world, constraint, Bool::TRUE),
                Bool::TRUE,
                "round {round}: constraint should be removed"
            );
            assert_eq!(
                anvilkit_app_constraint_to_joint(app, constraint),
                0,
                "round {round}: removed constraint no longer resolves"
            );
        }

        anvilkit_app_destroy(app);
        world_destroy(world);
    }

    /// A second destroy of the same app used to free the allocation twice — and
    /// read the gate's liveness bit through the pointer after it had been freed.
    /// The registry take now rejects the second call before any dereference, so
    /// the error is reported deterministically instead of depending on the freed
    /// heap still holding the old bit.
    #[test]
    fn anvilkit_app_destroy_rejects_a_second_call() {
        use mps_core::rapier::error::{
            ERR_INVALID_ARGUMENT, ERR_OK, last_error_clear, last_error_code,
        };

        last_error_clear();
        let app = anvilkit_app_create();
        assert!(!app.is_null());
        anvilkit_app_destroy(app);
        assert_eq!(last_error_code(), ERR_OK, "the first destroy must succeed");
        last_error_clear();
        anvilkit_app_destroy(app);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    }
}
