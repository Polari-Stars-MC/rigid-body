//! `rapier` / `lifecycle` / motor_circuit: 9 JNI entries.
//!
//! Creates and drives a DC-motor circuit attached to a rigid body; the
//! simulation step remains the host's `worldStep` call.

use crate::prelude::*;

jni!(long motorCircuitCreate(long world, long body, double voltage, double resistance, double inductance, double back_emf, double torque_constant, double initial_current, double axis_x, double axis_y, double axis_z) {
    id_or_fail(cm::motor_circuit_create(
        wm(world),
        body as u64,
        voltage,
        resistance,
        inductance,
        back_emf,
        torque_constant,
        initial_current,
        v3(axis_x, axis_y, axis_z),
    ))
});

jni!(boolean motorCircuitSetGearbox(long world, int id, double ratio, double efficiency) {
    cm::motor_circuit_set_gearbox(wm(world), u32_from_jint(id), ratio, efficiency).0 as jbyte
});

jni!(boolean motorCircuitSetThermal(long world, int id, double ambient_temperature, double thermal_resistance, double thermal_capacity, double max_temperature) {
    cm::motor_circuit_set_thermal(
        wm(world),
        u32_from_jint(id),
        ambient_temperature,
        thermal_resistance,
        thermal_capacity,
        max_temperature,
    )
    .0 as jbyte
});

jni!(boolean motorCircuitSetBus(long world, int id, double capacitance, double source_resistance, double initial_voltage) {
    cm::motor_circuit_set_bus(
        wm(world),
        u32_from_jint(id),
        capacitance,
        source_resistance,
        initial_voltage,
    )
    .0 as jbyte
});

jni!(boolean motorCircuitSetBattery(long world, int id, double open_circuit_voltage, double internal_resistance, double capacity_ah, double state_of_charge) {
    cm::motor_circuit_set_battery(
        wm(world),
        u32_from_jint(id),
        open_circuit_voltage,
        internal_resistance,
        capacity_ah,
        state_of_charge,
    )
    .0 as jbyte
});

jni!(boolean motorCircuitStep(long world, int id, double dt) {
    cm::motor_circuit_step(wm(world), u32_from_jint(id), dt).0 as jbyte
});

jni!(double motorCircuitCurrent(long world, int id) {
    cm::motor_circuit_current(wm(world), u32_from_jint(id))
});

jni!(double motorCircuitTemperature(long world, int id) {
    cm::motor_circuit_temperature(wm(world), u32_from_jint(id))
});

jni!(boolean motorCircuitDestroy(long world, int id) {
    cm::motor_circuit_destroy(wm(world), u32_from_jint(id)).0 as jbyte
});
