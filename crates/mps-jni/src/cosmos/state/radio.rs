//! `cosmos` / `state` / `radio`: 2 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.
//!
//! # Id encoding
//!
//! Both bulk entries carry 64-bit ids in `f64` slots: `id` and `owner_body` (and the ids the
//! read-back side returns) are **bit patterns**, i.e. Java writes `Double.longBitsToDouble(id)`
//! and this side reads `f64::to_bits()`, matching the C ABI (`crates/mps-cosmos/src/ffi.rs`
//! decodes every radio id with `to_bits()`). Only `birth_ms` is a plain millisecond count.
//!
//! A numeric cast is *not* interchangeable: nearly every u64 id bit pattern decodes to a
//! subnormal or NaN/Inf `f64`, and `as u64` turns all of those into `0` (or keeps garbage),
//! which collapses the whole node/signal table onto id 0.

use crate::cosmos::support::*;
use crate::prelude::*;

/// Most transceiver nodes one [`cosmosWorldRadioSubmitNodes`] call may submit.
///
/// The pointer arrives from Java as a bare `long`, so nothing but this constant bounds the
/// `from_raw_parts(ptr, count * 18)` behind it: a bogus `count` would otherwise read gigabytes
/// out of caller memory. 65 536 nodes is 9 MiB of f64 payload - orders of magnitude above any
/// real antenna table, and small enough to refuse an absurd count before the first read.
const MAX_RADIO_NODES: usize = 65_536;

/// Most signals one [`cosmosWorldRadioSubmitSignals`] call may submit (see [`MAX_RADIO_NODES`];
/// 16 f64 per signal, so 65 536 of them is 8 MiB).
const MAX_RADIO_SIGNALS: usize = 65_536;

// Submit transceiver nodes in bulk: `values` points to `count * 18` f64s (native direct memory).
// Per-node layout (in f64 order):
// `id, px,py,pz, vx,vy,vz, dx,dy,dz, frequency, power, sensitivity,
// rx_gain, tx_gain, beam_angle, owner_body, rx_beam_angle`
// id/owner_body are encoded with `f64::from_bits(u64)` (Java uses `Double.longBitsToDouble`).
// Whole-table overwrite semantics: the submitted node set is the complete set of online transceivers for this frame.
// `count == 0` clears the table. A count above `MAX_RADIO_NODES`, a null pointer with `count > 0`, or a
// non-finite physical value is refused with `ERR_*` in the error slot and the table is left untouched.
jni_space!(int cosmosWorldRadioSubmitNodes(long world, long values, int count) {
    let Some(w) = world_mut(world) else {
        if world == 0 {
            er::set_error(er::ERR_NULL_POINTER, "cosmos world is null");
        }
        return 0;
    };
    // `count == 0` clears the table (whole-table semantics), so a negative count
    // must not be collapsed onto it -- that would silently drop every node. The
    // helper refuses it and leaves the reason in the error slot.
    let Some(n) = count_from_jint(count) else {
        return 0;
    };
    let n = n as usize;
    if n > MAX_RADIO_NODES {
        er::set_error(
            er::ERR_CAPACITY,
            &format!("at most {MAX_RADIO_NODES} radio nodes may be submitted per call, got {n}"),
        );
        return 0;
    }
    if n == 0 {
        // Whole-table semantics: an empty table means "no transceiver is online".
        w.radio_set_nodes(Vec::new());
        return 0;
    }
    let Some(value_count) = n.checked_mul(18) else {
        er::set_error(er::ERR_CAPACITY, "radio node byte count overflows");
        return 0;
    };
    let Some(slice) = (unsafe {
        checked_input_slice(p::<f64>(values), value_count, "radio node values")
    }) else {
        return 0;
    };
    let mut nodes = Vec::with_capacity(n);
    for v in slice.as_chunks::<18>().0 {
        // Same guard the C entry applies (`cosmos_world_radio_register_node`): a NaN/Inf payload
        // means the caller's state is already broken, so it is rejected instead of propagated
        // into the propagation formulae.
        if !v[1..16].iter().all(|value| value.is_finite()) || !v[17].is_finite() {
            er::set_error(
                er::ERR_INVALID_ARGUMENT,
                "node physical values must be finite",
            );
            return 0;
        }
        nodes.push(mps_cosmos::radio::RadioNode {
            id: v[0].to_bits(),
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
            owner_body: (v[16].to_bits() != 0).then_some(v[16].to_bits()),
        });
    }
    w.radio_set_nodes(nodes);
    n as jint
});

// Submit active signals in bulk: `values` points to `count * 16` f64s (native direct memory).
// Per-signal layout:
// `id, birth_ms, ox,oy,oz, ovx,ovy,ovz, odx,ody,odz,
// frequency, energy, tx_gain, beam_angle, owner_body`
// id/owner_body use the `f64::from_bits(u64)` encoding of the module header; `birth_ms` is a plain
// millisecond count. Waves are built outside directly; there is no "transmitter".
// A count above `MAX_RADIO_SIGNALS`, a null pointer with `count > 0`, or a non-finite physical value is
// refused with `ERR_*` in the error slot and nothing is submitted.
jni_space!(int cosmosWorldRadioSubmitSignals(long world, long values, int count) {
    let Some(w) = world_mut(world) else {
        if world == 0 {
            er::set_error(er::ERR_NULL_POINTER, "cosmos world is null");
        }
        return 0;
    };
    // Same as `cosmosWorldRadioSubmitNodes`: `0` is a documented no-op (submit
    // nothing, keep the wave list as it is), so a negative count is refused.
    let Some(n) = count_from_jint(count) else {
        return 0;
    };
    let n = n as usize;
    if n > MAX_RADIO_SIGNALS {
        er::set_error(
            er::ERR_CAPACITY,
            &format!("at most {MAX_RADIO_SIGNALS} radio signals may be submitted per call, got {n}"),
        );
        return 0;
    }
    if n == 0 {
        return 0;
    }
    let Some(value_count) = n.checked_mul(16) else {
        er::set_error(er::ERR_CAPACITY, "radio signal byte count overflows");
        return 0;
    };
    let Some(slice) = (unsafe {
        checked_input_slice(p::<f64>(values), value_count, "radio signal values")
    }) else {
        return 0;
    };
    let mut signals: Vec<mps_cosmos::radio::ActiveSignal> = Vec::with_capacity(n);
    for v in slice.as_chunks::<16>().0 {
        // Same guard as `cosmos_world_radio_submit_signal`: a NaN/Inf energy would pollute
        // `energy · dist_att · att · rx_gain` (a NaN result, or noise read as a packet).
        if !v[1].is_finite() || !v[2..15].iter().all(|value| value.is_finite()) {
            er::set_error(
                er::ERR_INVALID_ARGUMENT,
                "signal physical values must be finite",
            );
            return 0;
        }
        signals.push(mps_cosmos::radio::ActiveSignal {
            id: v[0].to_bits(),
            birth_ms: v[1] as u64,
            origin: Vector::new(v[2], v[3], v[4]),
            origin_vel: Vector::new(v[5], v[6], v[7]),
            origin_dir: Vector::new(v[8], v[9], v[10])
                .try_normalize()
                .unwrap_or(Vector::Z),
            frequency: v[11],
            energy: v[12],
            tx_gain: v[13],
            beam_angle: v[14],
            owner_body: (v[15].to_bits() != 0).then_some(v[15].to_bits()),
            schedule: Vec::new(),
            cursor: 0,
        });
    }
    w.radio_submit_signals(signals);
    n as jint
});
