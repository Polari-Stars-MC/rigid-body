#[cfg(test)]
mod tests {
    use mps_core::rapier::circuit_motor::{
        DcMotorCircuit, apply_motor_circuit, motor_circuit_create, motor_circuit_current,
        motor_circuit_destroy, motor_circuit_step,
    };
    use mps_core::rapier::ffi::{BodyStatus, Vec3};
    use mps_core::rapier::{rigid_body, world};

    fn body_with_inertia(world_handle: *mut mps_core::rapier::ffi::WorldHandle) -> u64 {
        let builder = rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body::rigid_body_builder_set_additional_mass_properties(
            builder,
            Vec3::default(),
            1.0,
            Vec3 {
                x: 1.0,
                y: 1.0,
                z: 1.0,
            },
        );
        let body = rigid_body::rigid_body_builder_build(builder);
        rigid_body::world_insert_rigid_body(world_handle, body)
    }

    #[test]
    fn motor_circuit_steps_current_and_torque() {
        let mut circuit = DcMotorCircuit::new(
            12.0,
            1.0,
            0.5,
            0.01,
            0.01,
            0.0,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
        )
        .expect("valid circuit");
        let step = circuit.step(0.0, 0.1).expect("valid step");
        assert!((step.current - 2.175230963064218).abs() < 1.0e-12);
        assert!((step.torque - 0.021752309630642182).abs() < 1.0e-12);
        assert!((circuit.torque().unwrap() - step.torque).abs() < 1.0e-12);
    }

    #[test]
    fn motor_circuit_applies_torque_to_a_rigid_body() {
        let world_handle = world::world_create(Vec3::default());
        let body = body_with_inertia(world_handle);
        let mut circuit = DcMotorCircuit::new(
            12.0,
            1.0,
            0.5,
            0.01,
            0.01,
            0.0,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
        )
        .expect("valid circuit");

        let step = apply_motor_circuit(world_handle, body, &mut circuit, 0.1)
            .expect("valid coupling step");
        assert!(step.torque > 0.0);
        world::world_step(world_handle, 0.001);
        let angular_velocity = rigid_body::rigid_body_get_angvel(world_handle, body);
        assert!(angular_velocity.y > 0.0);
        world::world_destroy(world_handle);
    }

    #[test]
    fn invalid_motor_parameters_are_rejected() {
        assert!(
            DcMotorCircuit::new(
                12.0,
                0.0,
                0.5,
                0.01,
                0.01,
                0.0,
                Vec3 {
                    x: 0.0,
                    y: 1.0,
                    z: 0.0,
                },
            )
            .is_none()
        );
        assert!(DcMotorCircuit::new(12.0, 1.0, 0.5, 0.01, 0.01, 0.0, Vec3::default(),).is_none());
    }

    #[test]
    fn gearbox_multiplies_the_motor_torque() {
        let mut circuit = DcMotorCircuit::new(
            12.0,
            1.0,
            0.5,
            0.01,
            0.01,
            0.0,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
        )
        .expect("valid circuit");
        circuit
            .set_thermal(293.15, 5.0, 50.0, 2000.0)
            .expect("valid thermal");
        circuit.set_gearbox(4.0, 0.8).expect("valid gearbox");
        let step = circuit.step(0.0, 0.1).expect("valid step");
        assert!((step.motor_torque - 0.021752309630642182).abs() < 1.0e-12);
        assert!((step.torque - step.motor_torque * 4.0 * 0.8).abs() < 1.0e-12);
        assert!((circuit.output_torque().unwrap() - step.torque).abs() < 1.0e-12);
    }

    #[test]
    fn thermal_model_produces_a_continuous_torque_limit() {
        let circuit = DcMotorCircuit::new(
            12.0,
            1.0,
            0.5,
            0.01,
            0.01,
            0.0,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
        )
        .expect("valid circuit");
        assert!((circuit.continuous_torque_limit(300.0).unwrap() - 0.04472135955).abs() < 1.0e-9);
        assert_eq!(circuit.continuous_torque_limit(400.0).unwrap(), 0.0);
    }

    #[test]
    fn bus_capacitor_energy_flows_into_the_armature() {
        let mut circuit = DcMotorCircuit::new(
            0.0,
            1.0,
            0.5,
            0.01,
            0.01,
            0.0,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
        )
        .expect("valid circuit");
        circuit
            .set_thermal(293.15, 5.0, 50.0, 2000.0)
            .expect("valid thermal");
        circuit
            .set_bus_capacitor(0.1, 1.0, 12.0)
            .expect("valid capacitor");
        let initial_capacitor = 0.5 * 0.1 * 12.0 * 12.0;
        let step = circuit.step(0.0, 0.01).expect("valid step");
        assert!(step.current > 0.0);
        assert!(step.capacitor_energy < initial_capacitor);
        assert!(step.inductor_energy > 0.0);
    }

    #[test]
    fn battery_supplies_current_and_depletes_state_of_charge() {
        let mut circuit = DcMotorCircuit::new(
            0.0,
            1.0,
            0.5,
            0.01,
            0.01,
            0.0,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
        )
        .expect("valid circuit");
        circuit
            .set_thermal(293.15, 5.0, 50.0, 2000.0)
            .expect("valid thermal");
        circuit
            .set_battery(12.0, 1.0, 10.0, 1.0)
            .expect("valid battery");
        let step = circuit.step(0.0, 0.1).expect("valid step");
        assert!(step.current > 0.0);
        assert!(step.battery_terminal_voltage < 12.0);
        assert!(step.battery_soc < 1.0);
        assert!(step.battery_soc > 0.999);
    }

    #[test]
    fn c_abi_creates_steps_and_destroys_a_motor_circuit() {
        let world_handle = world::world_create(Vec3::default());
        let body = body_with_inertia(world_handle);
        let id = motor_circuit_create(
            world_handle,
            body,
            12.0,
            1.0,
            0.5,
            0.01,
            0.01,
            0.0,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);
        assert!(motor_circuit_step(world_handle, id, 0.1).0 != 0);
        assert!(motor_circuit_current(world_handle, id) > 0.0);
        assert!(motor_circuit_destroy(world_handle, id).0 != 0);
        assert!(motor_circuit_destroy(world_handle, id).0 == 0);
        world::world_destroy(world_handle);
    }
}
