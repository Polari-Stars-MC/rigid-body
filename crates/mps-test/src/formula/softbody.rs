#[cfg(test)]
mod tests {
    use mps_formula::ffi::*;
    use mps_formula::softbody::*;

    fn v3(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3 { x, y, z }
    }

    #[test]
    fn prediction_spring_and_distance_constraint_work() {
        let positions = [v3(0.0, 0.0, 0.0), v3(2.0, 0.0, 0.0)];
        let velocities = [v3(0.0, 0.0, 0.0), v3(0.0, 0.0, 0.0)];
        let inverse_masses = [1.0, 1.0];
        let mut predicted = [Vec3::default(); 2];
        assert_eq!(
            softbody_predict_positions(
                positions.as_ptr(),
                velocities.as_ptr(),
                inverse_masses.as_ptr(),
                2,
                v3(0.0, -10.0, 0.0),
                0.0,
                0.1,
                predicted.as_mut_ptr(),
                2,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        assert!(predicted[0].y < 0.0);

        let spring = [SoftSpring {
            particle_a: 0,
            particle_b: 1,
            rest_length: 1.0,
            stiffness: 10.0,
            damping: 0.0,
        }];
        let mut forces = [Vec3::default(); 2];
        assert_eq!(
            softbody_mass_spring_forces(
                positions.as_ptr(),
                velocities.as_ptr(),
                2,
                spring.as_ptr(),
                1,
                forces.as_mut_ptr(),
                2,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        assert!(forces[0].x > 0.0);

        let mut projected = positions;
        let mut constraints = [SoftDistanceConstraint {
            particle_a: 0,
            particle_b: 1,
            rest_length: 1.0,
            stiffness: 1.0,
            compliance: 0.0,
            lambda: 0.0,
        }];
        assert_eq!(
            softbody_solve_xpbd_distance_constraints(
                projected.as_mut_ptr(),
                inverse_masses.as_ptr(),
                2,
                constraints.as_mut_ptr(),
                1,
                0.1,
                4,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        let distance = (vec3_to_rapier(projected[1]) - vec3_to_rapier(projected[0])).length();
        assert!((distance - 1.0).abs() < 1.0e-8);
    }

    #[test]
    fn collision_volume_and_velocity_update_work() {
        let inverse_masses = [1.0, 1.0, 1.0, 1.0];
        let mut positions = [
            v3(0.0, 0.0, 0.0),
            v3(1.2, 0.0, 0.0),
            v3(0.0, 1.0, 0.0),
            v3(0.0, 0.0, 1.0),
        ];
        let mut volumes = [SoftVolumeConstraint {
            particle_a: 0,
            particle_b: 1,
            particle_c: 2,
            particle_d: 3,
            rest_volume: 1.0 / 6.0,
            compliance: 0.0,
            lambda: 0.0,
        }];
        assert_eq!(
            softbody_solve_xpbd_volume_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                4,
                volumes.as_mut_ptr(),
                1,
                0.1,
                8,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        let v3f = |p: Vec3| mps_formula::math::Vector3f64::new(p.x, p.y, p.z);
        let volume = tetra_volume(
            v3f(positions[0]),
            v3f(positions[1]),
            v3f(positions[2]),
            v3f(positions[3]),
        );
        assert!((volume - 1.0 / 6.0).abs() < 1.0e-4);

        let mut colliding = [v3(0.0, 0.0, 0.0)];
        let sphere = [SoftSphereCollision {
            center: v3(0.0, 0.0, 0.0),
            radius: 2.0,
        }];
        assert_eq!(
            softbody_solve_sphere_collision_constraints(
                colliding.as_mut_ptr(),
                inverse_masses.as_ptr(),
                1,
                sphere.as_ptr(),
                1,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        assert!((vec3_to_rapier(colliding[0]).length() - 2.0).abs() < 1.0e-8);

        let mut velocities = [Vec3::default()];
        let previous = [v3(0.0, 0.0, 0.0)];
        assert_eq!(
            softbody_update_velocities(
                previous.as_ptr(),
                colliding.as_ptr(),
                1,
                0.5,
                velocities.as_mut_ptr(),
                1,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        assert!(vec3_to_rapier(velocities[0]).length() > 0.0);
    }

    fn two_particles() -> ([Vec3; 2], [Vec3; 2], [f64; 2]) {
        (
            [v3(0.0, 0.0, 0.0), v3(2.0, 0.0, 0.0)],
            [v3(0.0, 0.0, 0.0), v3(0.0, 0.0, 0.0)],
            [1.0, 1.0],
        )
    }

    #[test]
    fn predict_rejects_null_capacity_and_non_finite() {
        let (positions, velocities, masses) = two_particles();
        let mut predicted = [Vec3::default(); 2];
        assert_eq!(
            softbody_predict_positions(
                std::ptr::null(),
                velocities.as_ptr(),
                masses.as_ptr(),
                2,
                v3(0.0, -10.0, 0.0),
                0.0,
                0.1,
                predicted.as_mut_ptr(),
                2,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        assert_eq!(
            softbody_predict_positions(
                positions.as_ptr(),
                velocities.as_ptr(),
                masses.as_ptr(),
                0,
                v3(0.0, -10.0, 0.0),
                0.0,
                0.1,
                predicted.as_mut_ptr(),
                0,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        // capacity smaller than the particle count is a capacity error.
        assert_eq!(
            softbody_predict_positions(
                positions.as_ptr(),
                velocities.as_ptr(),
                masses.as_ptr(),
                2,
                v3(0.0, -10.0, 0.0),
                0.0,
                0.1,
                predicted.as_mut_ptr(),
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        // The hard cap is 2_000_000 particles.
        assert_eq!(
            softbody_predict_positions(
                positions.as_ptr(),
                velocities.as_ptr(),
                masses.as_ptr(),
                2_000_001,
                v3(0.0, -10.0, 0.0),
                0.0,
                0.1,
                predicted.as_mut_ptr(),
                2_000_001,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        for (g, damping, dt) in [
            (v3(f64::NAN, 0.0, 0.0), 0.0, 0.1),
            (v3(0.0, f64::INFINITY, 0.0), 0.0, 0.1),
            (v3(0.0, -10.0, 0.0), -0.1, 0.1),
            (v3(0.0, -10.0, 0.0), f64::NAN, 0.1),
            (v3(0.0, -10.0, 0.0), 0.0, f64::NEG_INFINITY),
            (v3(0.0, -10.0, 0.0), 0.0, -1.0e-9),
        ] {
            assert_eq!(
                softbody_predict_positions(
                    positions.as_ptr(),
                    velocities.as_ptr(),
                    masses.as_ptr(),
                    2,
                    g,
                    damping,
                    dt,
                    predicted.as_mut_ptr(),
                    2,
                    std::ptr::null_mut(),
                ),
                Bool::FALSE,
                "g={g:?} damping={damping} dt={dt}"
            );
        }
        let mut bad_pos = positions;
        bad_pos[0].x = f64::NAN;
        assert_eq!(
            softbody_predict_positions(
                bad_pos.as_ptr(),
                velocities.as_ptr(),
                masses.as_ptr(),
                2,
                v3(0.0, -10.0, 0.0),
                0.0,
                0.1,
                predicted.as_mut_ptr(),
                2,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        let mut bad_mass = masses;
        bad_mass[1] = f64::INFINITY;
        assert_eq!(
            softbody_predict_positions(
                positions.as_ptr(),
                velocities.as_ptr(),
                bad_mass.as_ptr(),
                2,
                v3(0.0, -10.0, 0.0),
                0.0,
                0.1,
                predicted.as_mut_ptr(),
                2,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        // A pinned particle (inverse mass 0) does not fall.
        let pinned = [0.0, 0.0];
        assert_eq!(
            softbody_predict_positions(
                positions.as_ptr(),
                velocities.as_ptr(),
                pinned.as_ptr(),
                2,
                v3(0.0, -10.0, 0.0),
                0.0,
                0.1,
                predicted.as_mut_ptr(),
                2,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        assert!(predicted[0].y.abs() < 1.0e-15);
        assert!(predicted[1].y.abs() < 1.0e-15);
    }

    #[test]
    fn spring_rejects_bad_index_and_non_finite_coefficients() {
        let (positions, velocities, _) = two_particles();
        let mut forces = [Vec3::default(); 2];
        let spring = [SoftSpring {
            particle_a: 0,
            particle_b: 2,
            rest_length: 1.0,
            stiffness: 1.0,
            damping: 0.0,
        }];
        assert_eq!(
            softbody_mass_spring_forces(
                positions.as_ptr(),
                velocities.as_ptr(),
                2,
                spring.as_ptr(),
                1,
                forces.as_mut_ptr(),
                2,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        for (rest, k, c) in [
            (f64::NAN, 1.0, 0.0),
            (-1.0, 1.0, 0.0),
            (1.0, f64::INFINITY, 0.0),
            (1.0, -0.1, 0.0),
            (1.0, 1.0, f64::NAN),
            (1.0, 1.0, -1.0),
        ] {
            let spring = [SoftSpring {
                particle_a: 0,
                particle_b: 1,
                rest_length: rest,
                stiffness: k,
                damping: c,
            }];
            assert_eq!(
                softbody_mass_spring_forces(
                    positions.as_ptr(),
                    velocities.as_ptr(),
                    2,
                    spring.as_ptr(),
                    1,
                    forces.as_mut_ptr(),
                    2,
                    std::ptr::null_mut(),
                ),
                Bool::FALSE,
                "rest={rest} k={k} c={c}"
            );
        }
        assert_eq!(
            softbody_mass_spring_forces(
                std::ptr::null(),
                velocities.as_ptr(),
                2,
                std::ptr::null(),
                1,
                forces.as_mut_ptr(),
                2,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        // Zero springs is legal and writes a zero force field.
        assert_eq!(
            softbody_mass_spring_forces(
                positions.as_ptr(),
                velocities.as_ptr(),
                2,
                std::ptr::null(),
                0,
                forces.as_mut_ptr(),
                2,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        assert!(forces[0].x.abs() < 1.0e-15 && forces[1].x.abs() < 1.0e-15);
    }

    #[test]
    fn distance_constraint_rejects_bad_inputs_and_keeps_coincident_points() {
        let inverse_masses = [1.0, 1.0];
        let mut positions = [v3(0.0, 0.0, 0.0), v3(0.0, 0.0, 0.0)];
        let mut constraints = [SoftDistanceConstraint {
            particle_a: 0,
            particle_b: 1,
            rest_length: 1.0,
            stiffness: 1.0,
            compliance: 0.0,
            lambda: 0.0,
        }];
        // Zero separation has no direction; the solver must not NaN the points.
        assert_eq!(
            softbody_solve_xpbd_distance_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                2,
                constraints.as_mut_ptr(),
                1,
                0.1,
                4,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        assert!(positions[0].x.is_finite() && positions[1].x.is_finite());

        positions = [v3(0.0, 0.0, 0.0), v3(2.0, 0.0, 0.0)];
        constraints[0].lambda = f64::NAN;
        assert_eq!(
            softbody_solve_xpbd_distance_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                2,
                constraints.as_mut_ptr(),
                1,
                0.1,
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        constraints[0].lambda = 0.0;
        constraints[0].rest_length = f64::INFINITY;
        assert_eq!(
            softbody_solve_xpbd_distance_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                2,
                constraints.as_mut_ptr(),
                1,
                0.1,
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        constraints[0].rest_length = 1.0;
        constraints[0].particle_b = 9;
        assert_eq!(
            softbody_solve_xpbd_distance_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                2,
                constraints.as_mut_ptr(),
                1,
                0.1,
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        assert_eq!(
            softbody_solve_xpbd_distance_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                2,
                constraints.as_mut_ptr(),
                1,
                f64::NAN,
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        assert_eq!(
            softbody_solve_xpbd_distance_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                2,
                constraints.as_mut_ptr(),
                1,
                0.1,
                10_001,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        assert_eq!(
            softbody_solve_xpbd_distance_constraints(
                std::ptr::null_mut(),
                inverse_masses.as_ptr(),
                2,
                std::ptr::null_mut(),
                0,
                0.1,
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
    }

    #[test]
    fn xpbd_distance_zero_and_tiny_steps_are_stable_and_validate_particles() {
        let inverse_masses = [1.0, 1.0];
        let mut positions = [v3(0.0, 0.0, 0.0), v3(2.0, 0.0, 0.0)];
        let mut constraints = [SoftDistanceConstraint {
            particle_a: 0,
            particle_b: 1,
            rest_length: 1.0,
            stiffness: 1.0,
            compliance: 1.0,
            lambda: 0.0,
        }];
        assert_eq!(
            softbody_solve_xpbd_distance_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                2,
                constraints.as_mut_ptr(),
                1,
                0.0,
                4,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        assert_eq!(positions[0].x, 0.0);
        assert_eq!(positions[1].x, 2.0);
        assert_eq!(constraints[0].lambda, 0.0);

        assert_eq!(
            softbody_solve_xpbd_distance_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                2,
                constraints.as_mut_ptr(),
                1,
                1.0e-200,
                1,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        assert!(positions.iter().all(|p| p.x.is_finite()));
        assert!((positions[1].x - 2.0).abs() < 1.0e-12);

        let invalid_masses = [1.0, f64::NAN];
        assert_eq!(
            softbody_solve_xpbd_distance_constraints(
                positions.as_mut_ptr(),
                invalid_masses.as_ptr(),
                2,
                constraints.as_mut_ptr(),
                1,
                0.1,
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        let mut invalid_positions = positions;
        invalid_positions[0].z = f64::INFINITY;
        assert_eq!(
            softbody_solve_xpbd_distance_constraints(
                invalid_positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                2,
                constraints.as_mut_ptr(),
                1,
                0.1,
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        assert_eq!(
            softbody_solve_xpbd_distance_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                2,
                constraints.as_mut_ptr(),
                1,
                f64::MAX,
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
    }

    #[test]
    fn bending_constraint_projects_like_a_distance_and_rejects_null() {
        let inverse_masses = [1.0, 1.0];
        let mut positions = [v3(0.0, 0.0, 0.0), v3(3.0, 0.0, 0.0)];
        let mut bends = [SoftBendingConstraint {
            particle_a: 0,
            particle_b: 1,
            rest_distance: 1.0,
            stiffness: 1.0,
            compliance: 0.0,
            lambda: 0.0,
        }];
        assert_eq!(
            softbody_solve_xpbd_bending_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                2,
                bends.as_mut_ptr(),
                1,
                0.1,
                8,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        let distance = (vec3_to_rapier(positions[1]) - vec3_to_rapier(positions[0])).length();
        assert!((distance - 1.0).abs() < 1.0e-8);
        assert!(bends[0].lambda.is_finite());
        assert_eq!(
            softbody_solve_xpbd_bending_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                2,
                std::ptr::null_mut(),
                1,
                0.1,
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        bends[0].stiffness = f64::NAN;
        assert_eq!(
            softbody_solve_xpbd_bending_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                2,
                bends.as_mut_ptr(),
                1,
                0.1,
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
    }

    #[test]
    fn sphere_collision_rejects_non_finite_and_pins_static_particles() {
        let mut positions = [v3(0.0, 0.0, 0.0)];
        let inverse_masses = [1.0];
        let bad = [SoftSphereCollision {
            center: v3(f64::NAN, 0.0, 0.0),
            radius: 1.0,
        }];
        assert_eq!(
            softbody_solve_sphere_collision_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                1,
                bad.as_ptr(),
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        let bad = [SoftSphereCollision {
            center: v3(0.0, 0.0, 0.0),
            radius: f64::INFINITY,
        }];
        assert_eq!(
            softbody_solve_sphere_collision_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                1,
                bad.as_ptr(),
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        let bad = [SoftSphereCollision {
            center: v3(0.0, 0.0, 0.0),
            radius: -0.1,
        }];
        assert_eq!(
            softbody_solve_sphere_collision_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                1,
                bad.as_ptr(),
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        // Inverse mass 0 is kinematic: the particle stays inside the sphere.
        let pinned = [0.0];
        let sphere = [SoftSphereCollision {
            center: v3(0.0, 0.0, 0.0),
            radius: 2.0,
        }];
        assert_eq!(
            softbody_solve_sphere_collision_constraints(
                positions.as_mut_ptr(),
                pinned.as_ptr(),
                1,
                sphere.as_ptr(),
                1,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        assert!(positions[0].x.abs() < 1.0e-15 && positions[0].y.abs() < 1.0e-15);
        assert_eq!(
            softbody_solve_sphere_collision_constraints(
                std::ptr::null_mut(),
                inverse_masses.as_ptr(),
                1,
                sphere.as_ptr(),
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
    }

    #[test]
    fn volume_constraint_rejects_bad_index_and_non_finite_rest() {
        let inverse_masses = [1.0, 1.0, 1.0, 1.0];
        let mut positions = [
            v3(0.0, 0.0, 0.0),
            v3(1.0, 0.0, 0.0),
            v3(0.0, 1.0, 0.0),
            v3(0.0, 0.0, 1.0),
        ];
        let mut volumes = [SoftVolumeConstraint {
            particle_a: 0,
            particle_b: 1,
            particle_c: 2,
            particle_d: 4,
            rest_volume: 1.0 / 6.0,
            compliance: 0.0,
            lambda: 0.0,
        }];
        assert_eq!(
            softbody_solve_xpbd_volume_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                4,
                volumes.as_mut_ptr(),
                1,
                0.1,
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        volumes[0].particle_d = 3;
        volumes[0].rest_volume = f64::NAN;
        assert_eq!(
            softbody_solve_xpbd_volume_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                4,
                volumes.as_mut_ptr(),
                1,
                0.1,
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        volumes[0].rest_volume = 1.0 / 6.0;
        volumes[0].compliance = -1.0;
        assert_eq!(
            softbody_solve_xpbd_volume_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                4,
                volumes.as_mut_ptr(),
                1,
                0.1,
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        volumes[0].compliance = 0.0;
        volumes[0].lambda = f64::INFINITY;
        assert_eq!(
            softbody_solve_xpbd_volume_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                4,
                volumes.as_mut_ptr(),
                1,
                0.1,
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        volumes[0].lambda = 0.0;
        assert_eq!(
            softbody_solve_xpbd_volume_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                4,
                volumes.as_mut_ptr(),
                1,
                f64::NAN,
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        assert_eq!(
            softbody_solve_xpbd_volume_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                4,
                volumes.as_mut_ptr(),
                1,
                0.1,
                10_001,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        // A flat tetrahedron (zero volume) must stay finite rather than NaN.
        positions[3] = v3(0.5, 0.5, 0.0);
        volumes[0].rest_volume = 0.0;
        assert_eq!(
            softbody_solve_xpbd_volume_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                4,
                volumes.as_mut_ptr(),
                1,
                0.1,
                2,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        assert!(
            positions
                .iter()
                .all(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
        );
    }

    #[test]
    fn xpbd_volume_zero_and_tiny_steps_are_stable_and_empty_is_safe() {
        let inverse_masses = [1.0, 1.0, 1.0, 1.0];
        let mut positions = [
            v3(0.0, 0.0, 0.0),
            v3(1.2, 0.0, 0.0),
            v3(0.0, 1.0, 0.0),
            v3(0.0, 0.0, 1.0),
        ];
        let mut constraints = [SoftVolumeConstraint {
            particle_a: 0,
            particle_b: 1,
            particle_c: 2,
            particle_d: 3,
            rest_volume: 1.0 / 6.0,
            compliance: 1.0,
            lambda: 0.0,
        }];
        let original_positions = positions;
        assert_eq!(
            softbody_solve_xpbd_volume_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                4,
                constraints.as_mut_ptr(),
                1,
                0.0,
                4,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        assert!(
            positions
                .iter()
                .zip(original_positions)
                .all(|(actual, original)| actual.x == original.x
                    && actual.y == original.y
                    && actual.z == original.z)
        );
        assert_eq!(constraints[0].lambda, 0.0);

        assert_eq!(
            softbody_solve_xpbd_volume_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                4,
                constraints.as_mut_ptr(),
                1,
                1.0e-200,
                1,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        assert!(
            positions
                .iter()
                .all(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
        );
        assert!(
            positions
                .iter()
                .zip(original_positions)
                .all(|(actual, original)| (actual.x - original.x).abs() < 1.0e-12
                    && (actual.y - original.y).abs() < 1.0e-12
                    && (actual.z - original.z).abs() < 1.0e-12)
        );

        assert_eq!(
            softbody_solve_xpbd_volume_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                4,
                std::ptr::null_mut(),
                0,
                0.1,
                1,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );

        let invalid_masses = [1.0, 1.0, -1.0, 1.0];
        assert_eq!(
            softbody_solve_xpbd_volume_constraints(
                positions.as_mut_ptr(),
                invalid_masses.as_ptr(),
                4,
                constraints.as_mut_ptr(),
                1,
                0.1,
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        let mut invalid_positions = positions;
        invalid_positions[0].x = f64::NAN;
        assert_eq!(
            softbody_solve_xpbd_volume_constraints(
                invalid_positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                4,
                constraints.as_mut_ptr(),
                1,
                0.1,
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        assert_eq!(
            softbody_solve_xpbd_volume_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                4,
                constraints.as_mut_ptr(),
                1,
                f64::MAX,
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
    }

    #[test]
    fn xpbd_volume_static_particles_with_compliance_remain_finite() {
        let inverse_masses = [0.0, 0.0, 0.0, 0.0];
        let mut positions = [
            v3(0.0, 0.0, 0.0),
            v3(1.0, 0.0, 0.0),
            v3(0.0, 1.0, 0.0),
            v3(0.0, 0.0, 1.0),
        ];
        let original_positions = positions;
        let mut constraints = [SoftVolumeConstraint {
            particle_a: 0,
            particle_b: 1,
            particle_c: 2,
            particle_d: 3,
            rest_volume: 0.0,
            compliance: 1.0e-200,
            lambda: 0.0,
        }];

        assert_eq!(
            softbody_solve_xpbd_volume_constraints(
                positions.as_mut_ptr(),
                inverse_masses.as_ptr(),
                4,
                constraints.as_mut_ptr(),
                1,
                1.0e100,
                1,
                std::ptr::null_mut(),
            ),
            Bool::TRUE
        );
        assert!(
            positions
                .iter()
                .all(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
        );
        assert!(
            positions
                .iter()
                .zip(original_positions)
                .all(|(actual, original)| actual.x == original.x
                    && actual.y == original.y
                    && actual.z == original.z)
        );
        assert_eq!(constraints[0].lambda, 0.0);
    }

    #[test]
    fn xpbd_hard_volume_skips_positive_subnormal_effective_weight() {
        let inverse_masses = [1.0e-310_f64; 4];
        // Unit tetrahedron gradients have squared norms summing to 1/6.
        assert!((inverse_masses[0] / 6.0).is_subnormal());
        let mut positions = [
            v3(0.0, 0.0, 0.0),
            v3(1.0, 0.0, 0.0),
            v3(0.0, 1.0, 0.0),
            v3(0.0, 0.0, 1.0),
        ];
        let original = positions;
        let mut constraint = SoftVolumeConstraint {
            particle_a: 0,
            particle_b: 1,
            particle_c: 2,
            particle_d: 3,
            rest_volume: 0.0,
            compliance: 0.0,
            lambda: 0.0,
        };
        for dt in [0.1, 1.0e-200] {
            assert_eq!(
                softbody_solve_xpbd_volume_constraints(
                    positions.as_mut_ptr(),
                    inverse_masses.as_ptr(),
                    4,
                    &mut constraint,
                    1,
                    dt,
                    1,
                    std::ptr::null_mut(),
                ),
                Bool::TRUE
            );
            for (actual, expected) in positions.iter().zip(original) {
                assert_eq!(
                    [actual.x, actual.y, actual.z],
                    [expected.x, expected.y, expected.z]
                );
            }
            assert_eq!(constraint.lambda, 0.0);
        }
    }

    #[test]
    fn tetra_volume_signed_and_overflows_without_panicking() {
        use mps_formula::math::Vector3f64;
        let a = Vector3f64::new(0.0, 0.0, 0.0);
        let b = Vector3f64::new(1.0, 0.0, 0.0);
        let c = Vector3f64::new(0.0, 1.0, 0.0);
        let d = Vector3f64::new(0.0, 0.0, 1.0);
        assert!((tetra_volume(a, b, c, d) - 1.0 / 6.0).abs() < 1.0e-15);
        // Opposite winding flips the sign; the function does not take abs.
        assert!((tetra_volume(a, b, d, c) + 1.0 / 6.0).abs() < 1.0e-15);
        let huge = Vector3f64::new(1.0e200, 0.0, 0.0);
        let volume = tetra_volume(a, huge, Vector3f64::new(0.0, 1.0e200, 0.0), d);
        // (1e200 x 1e200) overflows f64 to infinity; it must not panic.
        assert!(volume.is_infinite());
        let nan = tetra_volume(Vector3f64::new(f64::NAN, 0.0, 0.0), b, c, d);
        assert!(nan.is_nan());
    }

    #[test]
    fn velocity_update_rejects_bad_dt_and_non_finite_positions() {
        let previous = [v3(0.0, 0.0, 0.0)];
        let current = [v3(1.0, 0.0, 0.0)];
        let mut velocities = [Vec3::default()];
        for dt in [0.0, -0.1, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                softbody_update_velocities(
                    previous.as_ptr(),
                    current.as_ptr(),
                    1,
                    dt,
                    velocities.as_mut_ptr(),
                    1,
                    std::ptr::null_mut(),
                ),
                Bool::FALSE,
                "dt={dt}"
            );
        }
        let bad = [v3(f64::NAN, 0.0, 0.0)];
        assert_eq!(
            softbody_update_velocities(
                bad.as_ptr(),
                current.as_ptr(),
                1,
                0.5,
                velocities.as_mut_ptr(),
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        let bad = [v3(0.0, f64::NEG_INFINITY, 0.0)];
        assert_eq!(
            softbody_update_velocities(
                previous.as_ptr(),
                bad.as_ptr(),
                1,
                0.5,
                velocities.as_mut_ptr(),
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        assert_eq!(
            softbody_update_velocities(
                previous.as_ptr(),
                current.as_ptr(),
                1,
                0.5,
                std::ptr::null_mut(),
                1,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        assert_eq!(
            softbody_update_velocities(
                previous.as_ptr(),
                current.as_ptr(),
                1,
                0.5,
                velocities.as_mut_ptr(),
                0,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
        assert_eq!(
            softbody_update_velocities(
                previous.as_ptr(),
                current.as_ptr(),
                2_000_001,
                0.5,
                velocities.as_mut_ptr(),
                2_000_001,
                std::ptr::null_mut(),
            ),
            Bool::FALSE
        );
    }
}
