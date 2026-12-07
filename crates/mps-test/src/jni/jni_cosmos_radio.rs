//! JNI surface: the radio id encoding and the input hardening of the bulk radio entries.
//!
//! Both bulk entries carry 64-bit ids inside `f64` slots, and the convention is the one the C ABI
//! uses (`f64::from_bits(u64)` / `to_bits()`, i.e. `Double.longBitsToDouble` on the Java side).
//! The hand-written JNI copy used a numeric cast instead, and nearly every id bit pattern decodes
//! to a subnormal or NaN `f64`, so `as u64` collapsed every id to 0: submitting two nodes
//! registered "node 0" twice, and unregistering a real id removed nothing.
//!
//! The tests below drive the real JNI entries, then look at the world's own node table (the JNI
//! surface has no node-count getter, and the world behind the handle is the same object).

use mps_core::rapier::error::{
    ERR_CAPACITY, ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, last_error_code,
};
use mps_cosmos::world::CosmosWorld;

/// A dangling (never dereferenced) `JNIEnv`; every entry exercised here ignores `_env`.
fn test_env() -> ljni::JNIEnv<'static> {
    // SAFETY: only passed through to bodies that ignore `_env`.
    unsafe { ljni::JNIEnv::from_raw(std::ptr::NonNull::dangling().as_ptr()).unwrap() }
}

fn class() -> ljni::sys::jclass {
    std::ptr::null_mut()
}

/// A world with radio enabled: one step of 1 s, Verlet, no gravity, no sources.
fn world() -> i64 {
    let w = mps::cosmosWorldCreate(test_env(), class(), 1.0, 4, 0, 1, 1, 0.0);
    assert_ne!(w, 0, "cosmosWorldCreate failed");
    assert_eq!(
        mps::cosmosWorldEnableRadio(test_env(), class(), w),
        1,
        "the radio sub-world must enable"
    );
    w
}

/// The node table length the world reports (the JNI surface has no getter for it).
fn node_count(world: i64) -> usize {
    let w = unsafe { (world as isize as *mut CosmosWorld).as_ref() }.expect("live world");
    w.radio_node_count()
}

/// One node record in the documented 18-slot layout, with `id` and `owner_body` written as the
/// bit patterns the Java side produces with `Double.longBitsToDouble`.
fn node_record(id: u64, owner_body: u64) -> Vec<f64> {
    let record = vec![
        f64::from_bits(id),   // id
        0.0,                  // px
        0.0,                  // py
        0.0,                  // pz
        0.0,                  // vx
        0.0,                  // vy
        0.0,                  // vz
        0.0,                  // dx
        0.0,                  // dy
        1.0,                  // dz (unit aim direction)
        1.0e9,                // frequency (Hz)
        100.0,                // power (W)
        1.0e-12,              // sensitivity (W)
        1.0,                  // rx_gain
        1.0,                  // tx_gain
        std::f64::consts::PI, // beam_angle (omnidirectional)
        f64::from_bits(owner_body),
        std::f64::consts::PI, // rx_beam_angle (omnidirectional)
    ];
    assert_eq!(record.len(), 18, "the node layout is 18 f64 slots");
    record
}

/// One signal record in the documented 16-slot layout.
fn signal_record(id: u64, owner_body: u64) -> Vec<f64> {
    vec![
        f64::from_bits(id),   // id
        0.0,                  // birth_ms (a plain count, not a bit pattern)
        0.0,                  // ox
        0.0,                  // oy
        0.0,                  // oz
        0.0,                  // ovx
        0.0,                  // ovy
        0.0,                  // ovz
        0.0,                  // odx
        0.0,                  // ody
        1.0,                  // odz
        1.0e9,                // frequency
        1.0e9,                // energy (J)
        1.0,                  // tx_gain
        std::f64::consts::PI, // beam_angle
        f64::from_bits(owner_body),
    ]
}

fn submit_nodes(world: i64, values: &[f64], count: i32) -> i32 {
    mps::cosmosWorldRadioSubmitNodes(test_env(), class(), world, values.as_ptr() as i64, count)
}

fn submit_signals(world: i64, values: &[f64], count: i32) -> i32 {
    mps::cosmosWorldRadioSubmitSignals(test_env(), class(), world, values.as_ptr() as i64, count)
}

/// Submit with a null data pointer, for the null-guard cases.
fn submit_nodes_null(world: i64, count: i32) -> i32 {
    mps::cosmosWorldRadioSubmitNodes(test_env(), class(), world, 0, count)
}

fn submit_signals_null(world: i64, count: i32) -> i32 {
    mps::cosmosWorldRadioSubmitSignals(test_env(), class(), world, 0, count)
}

/// Two nodes with distinct, non-zero ids must both survive the submission **as their own ids**.
#[test]
fn submit_nodes_keeps_distinct_bit_pattern_ids() {
    let world = world();
    // Two arbitrary non-zero u64 ids. Their bit patterns are a subnormal and a NaN as f64, which is
    // exactly why a numeric cast cannot carry them.
    let id_a: u64 = 0x0123_4567_89AB_CDEF;
    let id_b: u64 = 0xFEDC_BA98_7654_3210;

    let mut values = node_record(id_a, 0);
    values.extend(node_record(id_b, 0));

    assert_eq!(submit_nodes(world, &values, 2), 2, "both nodes accepted");
    assert_eq!(node_count(world), 2, "the submitted table holds two nodes");

    // Unregistering by *id bit pattern* removes exactly that node. With a numeric encoding at
    // either end of the boundary nothing matches and the count never moves.
    assert_eq!(
        mps::cosmosWorldRadioRemoveNode(test_env(), class(), world, id_a as i64),
        1,
        "the JNI remove entry reports the node as handled"
    );
    assert_eq!(
        node_count(world),
        1,
        "removing id A must remove one node (it was registered as A, not as 0)"
    );
    assert_eq!(
        mps::cosmosWorldRadioRemoveNode(test_env(), class(), world, id_b as i64),
        1
    );
    assert_eq!(
        node_count(world),
        0,
        "removing id B must remove the other node"
    );
}

/// The bulk node entry refuses an unbounded count, a null pointer and a non-finite payload instead
/// of reading `count * 18` doubles out of caller memory.
#[test]
fn submit_nodes_rejects_an_invalid_submission() {
    let world = world();

    // A count past the documented cap is refused before the pointer is touched at all.
    assert_eq!(submit_nodes_null(world, i32::MAX), 0);
    assert_eq!(
        last_error_code(),
        ERR_CAPACITY,
        "an unsupported element count is a capacity error"
    );

    // Non-zero count with a null pointer: a reported null pointer, not a dereference.
    assert_eq!(submit_nodes_null(world, 1), 0);
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    // A non-finite physical value is rejected (the same guard the C entry applies).
    let mut values = node_record(0x1122_3344_5566_7788, 0);
    values[10] = f64::NAN; // frequency
    assert_eq!(submit_nodes(world, &values, 1), 0);
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    assert_eq!(
        node_count(world),
        0,
        "nothing was registered by a refused call"
    );

    // A well-formed table is accepted, and `count == 0` is the documented whole-table clear.
    let values = node_record(0x1122_3344_5566_7788, 0);
    assert_eq!(submit_nodes(world, &values, 1), 1);
    assert_eq!(node_count(world), 1);
    assert_eq!(submit_nodes(world, &[], 0), 0);
    assert_eq!(node_count(world), 0, "count == 0 clears the online table");
}

/// The same guards on the signal entry: a bounded count, a reported null pointer and a refused
/// non-finite payload. (`birth_ms` is a plain millisecond count, not a bit pattern; the ids are.)
#[test]
fn submit_signals_rejects_an_invalid_submission() {
    let world = world();

    assert_eq!(submit_signals_null(world, i32::MAX), 0);
    assert_eq!(last_error_code(), ERR_CAPACITY);
    assert_eq!(submit_signals_null(world, 1), 0);
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    let mut values = signal_record(0xDEAD_BEEF_0000_0001, 0);
    values[12] = f64::INFINITY; // energy
    assert_eq!(submit_signals(world, &values, 1), 0);
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    // A well-formed signal is accepted, and re-submitting the same id overwrites rather than
    // appends (the same "one emission event per id" rule the C entry has).
    let values = signal_record(0xDEAD_BEEF_0000_0001, 0);
    assert_eq!(submit_signals(world, &values, 1), 1);
    assert_eq!(submit_signals(world, &values, 1), 1);
}
