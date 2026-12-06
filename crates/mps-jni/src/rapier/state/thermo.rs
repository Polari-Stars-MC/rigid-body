//! `rapier` / `state` / `thermo`: 5 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// =========================================================================
// Thermodynamics — ideal gas law & polytropic processes
// =========================================================================
jni!(boolean thermodynamicsIdealGasPressure(double volume, double moles, double temperature, long out) { th::thermodynamics_ideal_gas_pressure(volume, moles, temperature, pm::<f64>(out)).0 as jbyte });

jni!(boolean thermodynamicsIdealGasVolume(double pressure, double moles, double temperature, long out) { th::thermodynamics_ideal_gas_volume(pressure, moles, temperature, pm::<f64>(out)).0 as jbyte });

jni!(boolean thermodynamicsIdealGasTemperature(double pressure, double volume, double moles, long out) { th::thermodynamics_ideal_gas_temperature(pressure, volume, moles, pm::<f64>(out)).0 as jbyte });

jni!(boolean thermodynamicsPolytropicPressure(double p1, double v1, double v2, double gamma, long out) { th::thermodynamics_polytropic_pressure(p1, v1, v2, gamma, pm::<f64>(out)).0 as jbyte });

jni!(boolean thermodynamicsPolytropicWork(double p1, double v1, double p2, double v2, double gamma, long out) { th::thermodynamics_polytropic_work(p1, v1, p2, v2, gamma, pm::<f64>(out)).0 as jbyte });
