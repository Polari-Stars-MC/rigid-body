//! A DC-motor circuit coupled to a rigid body.
//!
//! `DcMotorCircuit` owns the armature current, optional DC-link capacitor
//! voltage and winding temperature. `apply_motor_circuit` reads the body's
//! angular velocity about the motor axis, advances the electrical/thermal state
//! and adds the geared, thermally limited torque to the body. The caller owns
//! the world step; this module never steps the world or creates a body.
//!
//! The gearbox ratio is motor speed / output speed, and output torque is
//! `ratio * efficiency * motor_torque`. A positive `bus_capacitance` models a
//! capacitor charged through `source_resistance`; with the source removed or
//! low, the capacitor and armature inductance can feed mechanical power back
//! through the motor. This is still one lumped machine, not a general netlist
//! solver; `mps_formula::circuit::solve_dc_network` covers multi-node resistor
//! networks.

use crate::rapier::error::{
    self, ERR_CAPACITY, ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, clear_error,
    ffi_guard, set_error,
};
use crate::rapier::ffi::types::world_mut;
use crate::rapier::ffi::{Bool, RigidBodyHandleRaw, Vec3, WorldHandle, unpack_rigid_body_handle};
use crate::rapier::rigid_body;
use mps_formula::circuit::{dc_motor_current_step, dc_motor_torque};
use mps_formula::motors::thermal_step;

/// One stepped motor state, including energy and thermal diagnostics.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotorStep {
    pub current: f64,
    /// Electromagnetic torque at the motor shaft, before the gearbox.
    pub motor_torque: f64,
    /// Torque delivered to the body after gearbox and thermal limiting.
    pub torque: f64,
    /// Motor-side angular velocity used for the back-EMF update.
    pub angular_velocity: f64,
    pub temperature: f64,
    pub continuous_torque_limit: f64,
    pub copper_loss: f64,
    pub capacitor_energy: f64,
    pub inductor_energy: f64,
    pub mechanical_power: f64,
    pub battery_soc: f64,
    pub battery_terminal_voltage: f64,
}

/// One registry entry: the body and the circuit state coupled to it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct MotorCircuitEntity {
    pub body: RigidBodyHandleRaw,
    pub circuit: DcMotorCircuit,
}

/// Electrical, gearbox and thermal state of one brushed DC motor.
#[derive(Clone, Copy, Debug)]
pub struct DcMotorCircuit {
    pub voltage: f64,
    pub resistance: f64,
    pub inductance: f64,
    /// Back-EMF constant [V·s/rad].
    pub back_emf_constant: f64,
    /// Torque constant [N·m/A].
    pub torque_constant: f64,
    pub current: f64,
    /// Unit axis in world coordinates.
    pub axis: Vec3,
    /// Motor speed / output speed. Must be positive.
    pub gear_ratio: f64,
    /// Gearbox efficiency in `(0, 1]`.
    pub gear_efficiency: f64,
    pub ambient_temperature: f64,
    pub temperature: f64,
    /// Winding-to-ambient thermal resistance [K/W].
    pub thermal_resistance: f64,
    /// Lumped winding thermal capacity [J/K].
    pub thermal_capacity: f64,
    pub max_temperature: f64,
    /// DC-link capacitance; `0` means an ideal voltage source.
    pub bus_capacitance: f64,
    /// Source resistance used to charge the DC-link capacitor.
    pub source_resistance: f64,
    pub bus_voltage: f64,
    /// Optional battery: open-circuit voltage, internal resistance and capacity.
    /// `battery_capacity_ah == 0` keeps the ideal `voltage` source.
    pub battery_open_circuit_voltage: f64,
    pub battery_internal_resistance: f64,
    pub battery_capacity_ah: f64,
    pub battery_soc: f64,
}

impl DcMotorCircuit {
    /// Validates the electrical parameters and normalizes the axis.
    ///
    /// Defaults: gear ratio 1, gearbox efficiency 1, 20 °C ambient/winding,
    /// 5 K/W thermal resistance, 50 J/K thermal capacity, 120 °C limit and no
    /// DC-link capacitor.
    pub fn new(
        voltage: f64,
        resistance: f64,
        inductance: f64,
        back_emf_constant: f64,
        torque_constant: f64,
        current: f64,
        axis: Vec3,
    ) -> Option<Self> {
        let length_sq = axis.x * axis.x + axis.y * axis.y + axis.z * axis.z;
        if !voltage.is_finite()
            || !resistance.is_finite()
            || resistance <= 0.0
            || !inductance.is_finite()
            || inductance <= 0.0
            || !back_emf_constant.is_finite()
            || back_emf_constant <= 0.0
            || !torque_constant.is_finite()
            || torque_constant <= 0.0
            || !current.is_finite()
            || !axis.x.is_finite()
            || !axis.y.is_finite()
            || !axis.z.is_finite()
            || length_sq <= 0.0
        {
            return None;
        }
        let length = length_sq.sqrt();
        Some(Self {
            voltage,
            resistance,
            inductance,
            back_emf_constant,
            torque_constant,
            current,
            axis: Vec3 {
                x: axis.x / length,
                y: axis.y / length,
                z: axis.z / length,
            },
            gear_ratio: 1.0,
            gear_efficiency: 1.0,
            ambient_temperature: 293.15,
            temperature: 293.15,
            thermal_resistance: 5.0,
            thermal_capacity: 50.0,
            max_temperature: 393.15,
            bus_capacitance: 0.0,
            source_resistance: 0.0,
            bus_voltage: voltage,
            battery_open_circuit_voltage: 0.0,
            battery_internal_resistance: 0.0,
            battery_capacity_ah: 0.0,
            battery_soc: 0.0,
        })
    }

    /// Sets the gearbox ratio and efficiency.
    pub fn set_gearbox(&mut self, ratio: f64, efficiency: f64) -> Option<()> {
        if !ratio.is_finite()
            || ratio <= 0.0
            || !efficiency.is_finite()
            || efficiency <= 0.0
            || efficiency > 1.0
        {
            return None;
        }
        self.gear_ratio = ratio;
        self.gear_efficiency = efficiency;
        Some(())
    }

    /// Sets the winding thermal model and resets the winding to ambient.
    pub fn set_thermal(
        &mut self,
        ambient_temperature: f64,
        thermal_resistance: f64,
        thermal_capacity: f64,
        max_temperature: f64,
    ) -> Option<()> {
        if !ambient_temperature.is_finite()
            || !thermal_resistance.is_finite()
            || thermal_resistance <= 0.0
            || !thermal_capacity.is_finite()
            || thermal_capacity <= 0.0
            || !max_temperature.is_finite()
            || max_temperature <= ambient_temperature
        {
            return None;
        }
        self.ambient_temperature = ambient_temperature;
        self.temperature = ambient_temperature;
        self.thermal_resistance = thermal_resistance;
        self.thermal_capacity = thermal_capacity;
        self.max_temperature = max_temperature;
        Some(())
    }

    /// Attaches a DC-link capacitor charged through `source_resistance`.
    pub fn set_bus_capacitor(
        &mut self,
        capacitance: f64,
        source_resistance: f64,
        initial_voltage: f64,
    ) -> Option<()> {
        if !capacitance.is_finite()
            || capacitance <= 0.0
            || !source_resistance.is_finite()
            || source_resistance <= 0.0
            || !initial_voltage.is_finite()
        {
            return None;
        }
        self.bus_capacitance = capacitance;
        self.source_resistance = source_resistance;
        self.bus_voltage = initial_voltage;
        Some(())
    }

    /// Replaces the ideal voltage source with a battery model.
    ///
    /// `capacity_ah > 0` activates the battery; `soc` is in `[0, 1]`.
    pub fn set_battery(
        &mut self,
        open_circuit_voltage: f64,
        internal_resistance: f64,
        capacity_ah: f64,
        state_of_charge: f64,
    ) -> Option<()> {
        if !open_circuit_voltage.is_finite()
            || !internal_resistance.is_finite()
            || internal_resistance < 0.0
            || !capacity_ah.is_finite()
            || capacity_ah <= 0.0
            || !state_of_charge.is_finite()
            || !(0.0..=1.0).contains(&state_of_charge)
        {
            return None;
        }
        self.battery_open_circuit_voltage = open_circuit_voltage;
        self.battery_internal_resistance = internal_resistance;
        self.battery_capacity_ah = capacity_ah;
        self.battery_soc = state_of_charge;
        Some(())
    }

    /// Advances the armature current, temperature and mechanical output.
    pub fn step(&mut self, angular_velocity: f64, delta_time: f64) -> Option<MotorStep> {
        if !self.is_valid()
            || !angular_velocity.is_finite()
            || !delta_time.is_finite()
            || delta_time < 0.0
        {
            return None;
        }
        let battery_active = self.battery_capacity_ah > 0.0;
        let source_voltage = if battery_active {
            self.battery_open_circuit_voltage
        } else {
            self.voltage
        };
        let current = if self.bus_capacitance > 0.0 {
            let source_resistance = if battery_active {
                self.source_resistance + self.battery_internal_resistance
            } else {
                self.source_resistance
            };
            if source_resistance <= 0.0 {
                return None;
            }
            let di = (self.bus_voltage
                - self.resistance * self.current
                - self.back_emf_constant * angular_velocity)
                / self.inductance;
            let dv = ((source_voltage - self.bus_voltage) / source_resistance - self.current)
                / self.bus_capacitance;
            let new_current = self.current + delta_time * di;
            let new_voltage = self.bus_voltage + delta_time * dv;
            if !new_current.is_finite() || !new_voltage.is_finite() {
                return None;
            }
            self.bus_voltage = new_voltage;
            new_current
        } else if battery_active {
            dc_motor_current_step(
                self.current,
                source_voltage,
                self.resistance + self.battery_internal_resistance,
                self.inductance,
                self.back_emf_constant,
                angular_velocity,
                delta_time,
            )?
        } else {
            dc_motor_current_step(
                self.current,
                self.voltage,
                self.resistance,
                self.inductance,
                self.back_emf_constant,
                angular_velocity,
                delta_time,
            )?
        };
        let motor_torque = dc_motor_torque(self.torque_constant, current)?;
        let copper_loss = current * current * self.resistance;
        let temperature = thermal_step(
            self.temperature,
            self.ambient_temperature,
            copper_loss,
            self.thermal_capacity,
            self.thermal_resistance,
            delta_time,
        )?;
        let continuous_torque_limit = self.continuous_torque_limit(temperature)?;
        let geared_torque = motor_torque * self.gear_ratio * self.gear_efficiency;
        let torque = geared_torque.clamp(-continuous_torque_limit, continuous_torque_limit);
        let output_omega = angular_velocity / self.gear_ratio;
        let mechanical_power = torque * output_omega;
        let battery_soc = if battery_active {
            (self.battery_soc - current * delta_time / (self.battery_capacity_ah * 3600.0))
                .clamp(0.0, 1.0)
        } else {
            self.battery_soc
        };
        let battery_terminal_voltage = if battery_active {
            self.battery_open_circuit_voltage - current * self.battery_internal_resistance
        } else {
            self.voltage
        };
        self.current = current;
        self.temperature = temperature;
        self.battery_soc = battery_soc;
        Some(MotorStep {
            current,
            motor_torque,
            torque,
            angular_velocity,
            temperature,
            continuous_torque_limit,
            copper_loss,
            capacitor_energy: 0.5 * self.bus_capacitance * self.bus_voltage * self.bus_voltage,
            inductor_energy: 0.5 * self.inductance * current * current,
            mechanical_power,
            battery_soc,
            battery_terminal_voltage,
        })
    }

    /// Returns the motor-shaft torque at the current armature current.
    pub fn torque(&self) -> Option<f64> {
        dc_motor_torque(self.torque_constant, self.current)
    }

    /// Returns the geared, thermally limited output torque.
    pub fn output_torque(&self) -> Option<f64> {
        let limit = self.continuous_torque_limit(self.temperature)?;
        let torque = dc_motor_torque(self.torque_constant, self.current)?
            * self.gear_ratio
            * self.gear_efficiency;
        Some(torque.clamp(-limit, limit))
    }

    /// Current continuous torque limit from the winding thermal model.
    pub fn continuous_torque_limit(&self, temperature: f64) -> Option<f64> {
        if !temperature.is_finite() || self.thermal_resistance <= 0.0 || self.resistance <= 0.0 {
            return None;
        }
        if temperature >= self.max_temperature {
            return Some(0.0);
        }
        let delta = (self.max_temperature - self.ambient_temperature).max(0.0);
        let current_limit = (delta / (self.thermal_resistance * self.resistance)).sqrt();
        let limit = self.torque_constant * current_limit;
        limit.is_finite().then_some(limit)
    }

    /// Validity of all electrical, gearbox, thermal and bus-capacitor fields.
    pub fn is_valid(&self) -> bool {
        self.voltage.is_finite()
            && self.resistance.is_finite()
            && self.resistance > 0.0
            && self.inductance.is_finite()
            && self.inductance > 0.0
            && self.back_emf_constant.is_finite()
            && self.back_emf_constant > 0.0
            && self.torque_constant.is_finite()
            && self.torque_constant > 0.0
            && self.current.is_finite()
            && self.axis.x.is_finite()
            && self.axis.y.is_finite()
            && self.axis.z.is_finite()
            && self.axis.x * self.axis.x + self.axis.y * self.axis.y + self.axis.z * self.axis.z
                > 0.0
            && self.gear_ratio.is_finite()
            && self.gear_ratio > 0.0
            && self.gear_efficiency.is_finite()
            && self.gear_efficiency > 0.0
            && self.gear_efficiency <= 1.0
            && self.ambient_temperature.is_finite()
            && self.temperature.is_finite()
            && self.thermal_resistance.is_finite()
            && self.thermal_resistance > 0.0
            && self.thermal_capacity.is_finite()
            && self.thermal_capacity > 0.0
            && self.max_temperature.is_finite()
            && self.max_temperature > self.ambient_temperature
            && self.bus_capacitance.is_finite()
            && self.bus_capacitance >= 0.0
            && self.source_resistance.is_finite()
            && self.source_resistance >= 0.0
            && self.bus_voltage.is_finite()
            && self.battery_open_circuit_voltage.is_finite()
            && self.battery_internal_resistance.is_finite()
            && self.battery_internal_resistance >= 0.0
            && self.battery_capacity_ah.is_finite()
            && self.battery_capacity_ah >= 0.0
            && self.battery_soc.is_finite()
            && (0.0..=1.0).contains(&self.battery_soc)
            && (self.bus_capacitance == 0.0
                || self.source_resistance > 0.0
                || (self.battery_capacity_ah > 0.0 && self.battery_internal_resistance > 0.0))
    }
}

/// Reads a body's axial angular velocity, steps a motor circuit and applies the
/// resulting torque to the body.
///
/// The body-side angular velocity is converted to motor speed by the gearbox
/// ratio. The torque returned in `MotorStep` is the geared, thermally limited
/// output torque; the caller should step the rigid-body world after this call.
pub fn apply_motor_circuit(
    world: *mut WorldHandle,
    body: RigidBodyHandleRaw,
    circuit: &mut DcMotorCircuit,
    delta_time: f64,
) -> Option<MotorStep> {
    let axis_length = (circuit.axis.x * circuit.axis.x
        + circuit.axis.y * circuit.axis.y
        + circuit.axis.z * circuit.axis.z)
        .sqrt();
    if !axis_length.is_finite() || axis_length <= 0.0 {
        return None;
    }
    let axis = Vec3 {
        x: circuit.axis.x / axis_length,
        y: circuit.axis.y / axis_length,
        z: circuit.axis.z / axis_length,
    };

    error::last_error_clear();
    let angular_velocity = rigid_body::rigid_body_get_angvel(world, body);
    if error::last_error_code() != 0 {
        return None;
    }
    let axial_velocity =
        angular_velocity.x * axis.x + angular_velocity.y * axis.y + angular_velocity.z * axis.z;
    let motor_velocity = circuit.gear_ratio * axial_velocity;
    let step = circuit.step(motor_velocity, delta_time)?;
    let torque = Vec3 {
        x: axis.x * step.torque,
        y: axis.y * step.torque,
        z: axis.z * step.torque,
    };
    error::last_error_clear();
    let applied = rigid_body::rigid_body_add_torque(world, body, torque, Bool::TRUE);
    if applied.0 == 0 {
        return None;
    }
    Some(step)
}

/// Creates a DC-motor circuit attached to an existing rigid body.
///
/// Returns a stable circuit id, or `u32::MAX` on an invalid body/parameter.
#[unsafe(no_mangle)]
pub extern "C" fn motor_circuit_create(
    world: *mut WorldHandle,
    body: RigidBodyHandleRaw,
    voltage: f64,
    resistance: f64,
    inductance: f64,
    back_emf_constant: f64,
    torque_constant: f64,
    initial_current: f64,
    axis: Vec3,
) -> u32 {
    ffi_guard(u32::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return u32::MAX;
        };
        if world
            .inner
            .bodies
            .get(unpack_rigid_body_handle(body))
            .is_none()
        {
            set_error(ERR_NOT_FOUND, "motor body was not found");
            return u32::MAX;
        }
        let Some(circuit) = DcMotorCircuit::new(
            voltage,
            resistance,
            inductance,
            back_emf_constant,
            torque_constant,
            initial_current,
            axis,
        ) else {
            set_error(ERR_INVALID_ARGUMENT, "invalid motor circuit parameters");
            return u32::MAX;
        };
        let id = world
            .inner
            .motor_circuits
            .insert(MotorCircuitEntity { body, circuit });
        if id == u32::MAX {
            set_error(ERR_CAPACITY, "motor circuit registry exhausted");
            return u32::MAX;
        }
        clear_error();
        id
    })
}

/// Sets the gearbox ratio and efficiency.
#[unsafe(no_mangle)]
pub extern "C" fn motor_circuit_set_gearbox(
    world: *mut WorldHandle,
    id: u32,
    ratio: f64,
    efficiency: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(entity) = world.inner.motor_circuits.get_mut(id) else {
            set_error(ERR_NOT_FOUND, "motor circuit was not found");
            return Bool::FALSE;
        };
        if entity.circuit.set_gearbox(ratio, efficiency).is_none() {
            set_error(ERR_INVALID_ARGUMENT, "invalid gearbox parameters");
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Sets the winding thermal model and resets the winding to ambient.
#[unsafe(no_mangle)]
pub extern "C" fn motor_circuit_set_thermal(
    world: *mut WorldHandle,
    id: u32,
    ambient_temperature: f64,
    thermal_resistance: f64,
    thermal_capacity: f64,
    max_temperature: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(entity) = world.inner.motor_circuits.get_mut(id) else {
            set_error(ERR_NOT_FOUND, "motor circuit was not found");
            return Bool::FALSE;
        };
        if entity
            .circuit
            .set_thermal(
                ambient_temperature,
                thermal_resistance,
                thermal_capacity,
                max_temperature,
            )
            .is_none()
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid thermal parameters");
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Attaches a DC-link capacitor charged through `source_resistance`.
#[unsafe(no_mangle)]
pub extern "C" fn motor_circuit_set_bus(
    world: *mut WorldHandle,
    id: u32,
    capacitance: f64,
    source_resistance: f64,
    initial_voltage: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(entity) = world.inner.motor_circuits.get_mut(id) else {
            set_error(ERR_NOT_FOUND, "motor circuit was not found");
            return Bool::FALSE;
        };
        if entity
            .circuit
            .set_bus_capacitor(capacitance, source_resistance, initial_voltage)
            .is_none()
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid bus capacitor parameters");
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Replaces the ideal voltage source with a battery and state of charge.
#[unsafe(no_mangle)]
pub extern "C" fn motor_circuit_set_battery(
    world: *mut WorldHandle,
    id: u32,
    open_circuit_voltage: f64,
    internal_resistance: f64,
    capacity_ah: f64,
    state_of_charge: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(entity) = world.inner.motor_circuits.get_mut(id) else {
            set_error(ERR_NOT_FOUND, "motor circuit was not found");
            return Bool::FALSE;
        };
        if entity
            .circuit
            .set_battery(
                open_circuit_voltage,
                internal_resistance,
                capacity_ah,
                state_of_charge,
            )
            .is_none()
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid battery parameters");
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Advances one motor circuit and applies its torque to the coupled body.
#[unsafe(no_mangle)]
pub extern "C" fn motor_circuit_step(world: *mut WorldHandle, id: u32, delta_time: f64) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let (body, mut circuit) = {
            let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
                set_error(ERR_NULL_POINTER, "world is null");
                return Bool::FALSE;
            };
            let Some(entity) = world.inner.motor_circuits.get(id) else {
                set_error(ERR_NOT_FOUND, "motor circuit was not found");
                return Bool::FALSE;
            };
            (entity.body, entity.circuit)
        };
        if apply_motor_circuit(world, body, &mut circuit, delta_time).is_none() {
            set_error(ERR_INVALID_ARGUMENT, "motor circuit step failed");
            return Bool::FALSE;
        }
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(entity) = world.inner.motor_circuits.get_mut(id) else {
            set_error(ERR_NOT_FOUND, "motor circuit was not found");
            return Bool::FALSE;
        };
        entity.circuit = circuit;
        clear_error();
        Bool::TRUE
    })
}

/// Returns the armature current, or NaN when the circuit does not exist.
#[unsafe(no_mangle)]
pub extern "C" fn motor_circuit_current(world: *mut WorldHandle, id: u32) -> f64 {
    ffi_guard(f64::NAN, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return f64::NAN;
        };
        let Some(entity) = world.inner.motor_circuits.get(id) else {
            set_error(ERR_NOT_FOUND, "motor circuit was not found");
            return f64::NAN;
        };
        clear_error();
        entity.circuit.current
    })
}

/// Returns the winding temperature, or NaN when the circuit does not exist.
#[unsafe(no_mangle)]
pub extern "C" fn motor_circuit_temperature(world: *mut WorldHandle, id: u32) -> f64 {
    ffi_guard(f64::NAN, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return f64::NAN;
        };
        let Some(entity) = world.inner.motor_circuits.get(id) else {
            set_error(ERR_NOT_FOUND, "motor circuit was not found");
            return f64::NAN;
        };
        clear_error();
        entity.circuit.temperature
    })
}

/// Destroys a motor circuit; the rigid body itself is not removed.
#[unsafe(no_mangle)]
pub extern "C" fn motor_circuit_destroy(world: *mut WorldHandle, id: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if world.inner.motor_circuits.remove(id).is_none() {
            set_error(ERR_NOT_FOUND, "motor circuit was not found");
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}
