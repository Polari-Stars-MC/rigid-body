//! `cosmos` / `state` / `radio`: 2 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::cosmos::support::*;
use crate::prelude::*;

// Submit transceiver nodes in bulk: `values` points to `count * 18` f64s (native direct memory).
// Per-node layout (in f64 order):
// `id, px,py,pz, vx,vy,vz, dx,dy,dz, frequency, power, sensitivity,
// rx_gain, tx_gain, beam_angle, owner_body, rx_beam_angle`
// id/owner_body are encoded with `f64::from_bits(u64)` (Java uses `Double.longBitsToDouble`).
// Whole-table overwrite semantics: the submitted node set is the complete set of online transceivers for this frame.
jni_space!(int cosmosWorldRadioSubmitNodes(long world, long values, int count) {
    let w = unsafe { (world as isize as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return 0; };
    let ptr = values as isize as *const f64;
    let n = u32_from_jint(count) as usize;
    let nodes = if n > 0 && !ptr.is_null() {
        let slice = unsafe { std::slice::from_raw_parts(ptr, n * 18) };
        slice
            .as_chunks::<18>()
            .0
            .iter()
            .map(|v| mps_cosmos::radio::RadioNode {
                id: v[0] as u64,
                pos: Vector::new(v[1], v[2], v[3]),
                vel: Vector::new(v[4], v[5], v[6]),
                dir: Vector::new(v[7], v[8], v[9])
                    .try_normalize()
                    .unwrap_or(Vector::Z),
                frequency: v[10],
                power: v[11],
                sensitivity: v[12],
                rx_gain: v[13],
                tx_gain: v[14],
                beam_angle: v[15],
                rx_beam_angle: mps_cosmos::radio::sanitize_beam_angle(v[17]),
                owner_body: (v[16] != 0.0).then_some(v[16] as u64),
            })
            .collect()
    } else {
        Vec::new()
    };
    w.radio_set_nodes(nodes);
    n as jint
});

// Submit active signals in bulk: `values` points to `count * 16` f64s (native direct memory).
// Per-signal layout:
// `id, birth_ms, ox,oy,oz, ovx,ovy,ovz, odx,ody,odz,
// frequency, energy, tx_gain, beam_angle, owner_body`
// id/owner_body use `f64::from_bits(u64)` encoding. Waves are built outside directly; there is no "transmitter".
jni_space!(int cosmosWorldRadioSubmitSignals(long world, long values, int count) {
    let w = unsafe { (world as isize as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return 0; };
    let ptr = values as isize as *const f64;
    let n = u32_from_jint(count) as usize;
    if n == 0 || ptr.is_null() {
        return 0;
    }
    let slice = unsafe { std::slice::from_raw_parts(ptr, n * 16) };
    let signals: Vec<mps_cosmos::radio::ActiveSignal> = slice
        .as_chunks::<16>()
        .0
        .iter()
        .map(|v| mps_cosmos::radio::ActiveSignal {
            id: v[0] as u64,
            birth_ms: v[1] as u64,
            origin: Vector::new(v[2], v[3], v[4]),
            origin_vel: Vector::new(v[5], v[6], v[7]),
            origin_dir: Vector::new(v[8], v[9], v[10]),
            frequency: v[11],
            energy: v[12],
            tx_gain: v[13],
            beam_angle: v[14],
            owner_body: (v[15] != 0.0).then_some(v[15] as u64),
            schedule: Vec::new(),
            cursor: 0,
        })
        .collect();
    w.radio_submit_signals(signals);
    n as jint
});
