//! `mps_cosmos::ffi` entry tests -- the FFI batch snapshot interface (performance analysis .MD section 11.1/12.1,
//! regression guard for the M1 + L1 landing).
//!
//! Before this, the cosmos FFI had no batch-snapshot equivalent at all: the MC mod had to call `cosmos_body_translation_out` N times
//! to read N satellite positions (N=1000 means ~600us/tick of dispatch overhead + minor GC churn). The new
//! `cosmos_world_dynamic_body_snapshot`
//! merges the whole batch into one native call + one contiguous f64[], cutting latency from ~600us to ~50us per tick.
//!
//! This file calls the FFI functions directly (inside this crate that is equivalent to the JNI path calling FFI), without the JNI macros,
//! so it runs one level below the JVM -- exactly the ABI shape promised in the mps-cosmos `ffi.rs` comments.
//! Verification points (breaking any of them counts as an ABI regression):
//! 1. count matches the number of nodes;
//! 2. the handle encoding = (idx << 32) | generation -- the same as the existing cosmos per-body handle
//!    and recoverable through `unpack_handle`;
//! 3. positions flattened into `values[i*7..i*7+3]`, equal item by item to what the per-body
//!    `cosmos_body_translation_out` returns;
//! 4. with a capacity below N only the first `capacity` bodies are written and nothing goes past the buffer;
//! 5. a null world / null buffer / zero capacity -> safely returns 0 (no panic, no UB).

#![cfg(test)]

use mps_cosmos::bodies::satellite_builder;
use mps_cosmos::ffi::{
    COSMOS_SPEC_FOREIGN_FRAME, COSMOS_SPEC_INVALID, COSMOS_SPEC_TRUNCATED, CosmosBeltParticle,
    CosmosBeltSpec, CosmosStarAnchor, CosmosStarSpec, CosmosWorldGuard, cosmos_belt_particle,
    cosmos_belt_particles_near, cosmos_belt_validate, cosmos_body_class_out, cosmos_body_set_class,
    cosmos_frame_add_child_leveled, cosmos_frame_add_root, cosmos_frame_exact_anchor_out,
    cosmos_frame_level, cosmos_frame_set_exact_anchor, cosmos_star_system_attach_planet,
    cosmos_star_system_build, cosmos_star_system_star_position, cosmos_world_dynamic_body_snapshot,
    cosmos_world_dynamic_body_snapshot_count,
};
use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration, RelativisticCorrection};
use mps_formula::error::{ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, ERR_OK};
use rapier3d::prelude::Vector;

/// The default cosmos configuration (no celestial / sun registered; used for pure structural tests of the snapshot count + flattened layout).
fn empty_world() -> CosmosWorld {
    CosmosWorld::new({
        CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 1.0,
            solver_iterations: 4,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            central_body: None,
            orbit_integration: OrbitIntegration::default(),
            verlet_substeps: 1,
            adaptive_substeps: false,
            adaptive_tolerance: 1e-9,
            relativistic_correction: RelativisticCorrection::None,
        }
    })
}

/// Recover `pack_handle = ((idx << 32) | generation) + 1` (bit-for-bit the same arithmetic as `mps-cosmos`'s `ffi.rs::unpack_handle`,
/// including the +1 offset) -- written independently here so the test does not depend on a private fn of `mps_cosmos::ffi`.
fn unpack_handle(packed: u64) -> (u32, u32) {
    let raw = packed.checked_sub(1).unwrap_or(u64::MAX);
    let idx = ((raw >> 32) & 0xFFFF_FFFF) as u32;
    let generation = (raw & 0xFFFF_FFFF) as u32;
    (idx, generation)
}

#[test]
fn radio_buffers_reject_null_and_misaligned_pointers() {
    use mps_cosmos::ffi::{
        cosmos_world_radio_register_node, cosmos_world_radio_submit_signal,
        cosmos_world_radio_take_results,
    };
    use mps_formula::error::{ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, clear_error, error_code};

    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    world.enable_radio();
    let mut storage = [0.0_f64; 18];
    // The offset stays within a live allocation but violates f64 alignment.
    let misaligned = storage
        .as_mut_ptr()
        .cast::<u8>()
        .wrapping_add(1)
        .cast::<f64>();
    for ptr in [std::ptr::null_mut(), misaligned] {
        let expected = if ptr.is_null() {
            ERR_NULL_POINTER
        } else {
            ERR_INVALID_ARGUMENT
        };
        clear_error();
        assert_eq!(cosmos_world_radio_register_node(world.as_mut_ptr(), ptr), 0);
        assert_eq!(error_code(), expected);
        clear_error();
        assert_eq!(cosmos_world_radio_submit_signal(world.as_mut_ptr(), ptr), 0);
        assert_eq!(error_code(), expected);
        clear_error();
        assert_eq!(
            cosmos_world_radio_take_results(world.as_mut_ptr(), ptr, 1),
            0
        );
        assert_eq!(error_code(), expected);
    }
    assert_eq!(storage, [0.0; 18]);
}

#[test]
fn radio_buffers_accept_documented_eighteen_field_layout() {
    use mps_cosmos::ffi::{cosmos_world_radio_register_node, cosmos_world_radio_submit_signal};
    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    world.enable_radio();
    let node = [
        1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1e9, 1.0, 1e-12, 1.0, 1.0, 1.0, 0.0, 3.0,
    ];
    let signal = [
        1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1e9, 1.0, 1.0, 1.0, 0.0,
    ];
    assert_eq!(
        cosmos_world_radio_register_node(world.as_mut_ptr(), node.as_ptr()),
        1
    );
    assert_eq!(
        cosmos_world_radio_submit_signal(world.as_mut_ptr(), signal.as_ptr()),
        1
    );
}

#[test]
fn snapshot_rejects_misaligned_outputs_without_writing() {
    use mps_formula::error::{ERR_INVALID_ARGUMENT, clear_error, error_code};
    let mut storage = [0_u64; 8];
    let mut values = [0.0_f64; 7];
    let world = empty_world();
    let world = CosmosWorldGuard::new(world);
    let ptr = storage
        .as_mut_ptr()
        .cast::<u8>()
        .wrapping_add(1)
        .cast::<u64>();
    clear_error();
    assert_eq!(
        cosmos_world_dynamic_body_snapshot(world.as_ptr(), ptr, values.as_mut_ptr(), 1),
        0
    );
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
    assert_eq!(storage, [0; 8]);
    assert_eq!(values, [0.0; 7]);
}

#[test]
fn snapshot_count_matches_world_dynamic_body_count() {
    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    // No bodies at first.
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(world.as_ptr()), 0);

    // Insert 3 bodies (the first two dynamic satellites + a third fixed body).
    let _sat1 = world.insert_body(satellite_builder(
        1.0,
        Vector::new(1.0, 0.0, 0.0),
        Vector::ZERO,
        0.1,
    ));
    let _sat2 = world.insert_body(satellite_builder(
        2.0,
        Vector::new(2.0, 0.0, 0.0),
        Vector::ZERO,
        0.1,
    ));
    let _ = world.insert_body(mps_cosmos::bodies::fixed_body_builder(Vector::new(
        0.0, 0.0, 0.0,
    )));

    // Count only dynamic bodies (fixed does not count), matching `world.dynamic_body_count()`.
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(world.as_ptr()), 2);
}

#[test]
fn snapshot_writes_pos_and_handles_in_expected_layout() {
    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    let sat1 = world.insert_body(satellite_builder(
        1.0,
        Vector::new(10.0, 20.0, 30.0),
        Vector::ZERO,
        0.1,
    ));
    let sat2 = world.insert_body(satellite_builder(
        2.0,
        Vector::new(40.0, 50.0, 60.0),
        Vector::ZERO,
        0.1,
    ));

    // Preallocate: 2 bodies x 7 f64 + 2 u64 handles.
    let mut handles = vec![0u64; 2];
    let mut values = vec![0f64; 2 * 7];
    let n = cosmos_world_dynamic_body_snapshot(
        world.as_ptr(),
        handles.as_mut_ptr(),
        values.as_mut_ptr(),
        2,
    );
    assert_eq!(n, 2, "snapshot should write both bodies");

    // The recovered handle should map back to a RigidBodyHandle (the same as the per-body path).
    let (id1, gen1) = unpack_handle(handles[0]);
    let (id2, _gen2) = unpack_handle(handles[1]);
    let (expect1, expect2) = (sat1.into_raw_parts(), sat2.into_raw_parts());
    assert_eq!((id1, gen1), expect1, "handle[0] encoding");
    assert_eq!((id2, _gen2), expect2, "handle[1] encoding");

    // Verify the flattened positions (values[i*7..i*7+3]), equivalent to the per-body `body_translation`.
    // bodies.iter() yields insertion order -> sat1 first, sat2 second.
    assert_eq!(values[0..3], [10.0, 20.0, 30.0], "sat1 pos");
    assert_eq!(values[7..10], [40.0, 50.0, 60.0], "sat2 pos");

    // The rotation slots [3..7] should be the identity (0,0,0,1) -- satellite_builder does not customise rotation.
    assert_eq!(values[3..7], [0.0, 0.0, 0.0, 1.0], "sat1 identity quat");
    assert_eq!(values[10..14], [0.0, 0.0, 0.0, 1.0], "sat2 identity quat");
}

#[test]
fn snapshot_truncates_to_capacity_without_overflow() {
    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    for i in 0..5 {
        let _ = world.insert_body(satellite_builder(
            1.0,
            Vector::new(i as f64, 0.0, 0.0),
            Vector::ZERO,
            0.1,
        ));
    }
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(world.as_ptr()), 5);

    // Capacity 3: only 3 bodies may be written, never past the buffer.
    let mut handles = vec![u64::MAX; 5];
    let mut values = vec![f64::NAN; 5 * 7];
    let n = cosmos_world_dynamic_body_snapshot(
        world.as_ptr(),
        handles.as_mut_ptr(),
        values.as_mut_ptr(),
        3,
    );
    assert_eq!(n, 3);
    // The unwritten part keeps its sentinel ("nothing is polluted beyond capacity" -- FFI must not write out of bounds).
    assert_eq!(handles[3], u64::MAX);
    assert_eq!(handles[4], u64::MAX);
    assert!(values[3 * 7].is_nan());
    assert!(values[4 * 7].is_nan());
}

#[test]
fn snapshot_handles_null_world_and_buffers_safely() {
    use mps_cosmos::ffi::cosmos_world_dynamic_body_count;
    use std::ptr;

    // null world -> 0, no panic.
    assert_eq!(cosmos_world_dynamic_body_count(ptr::null()), 0);
    assert_eq!(cosmos_world_dynamic_body_count(ptr::null()), 0);
    let mut h = vec![0u64; 1];
    let mut v = vec![0f64; 7];
    assert_eq!(
        cosmos_world_dynamic_body_snapshot(ptr::null(), h.as_mut_ptr(), v.as_mut_ptr(), 1),
        0
    );

    // valid world + null buffer -> 0.
    let world = CosmosWorldGuard::new(empty_world());
    assert_eq!(
        cosmos_world_dynamic_body_snapshot(world.as_ptr(), ptr::null_mut(), v.as_mut_ptr(), 1),
        0
    );
    assert_eq!(
        cosmos_world_dynamic_body_snapshot(world.as_ptr(), h.as_mut_ptr(), ptr::null_mut(), 1),
        0
    );

    // zero capacity -> 0.
    assert_eq!(
        cosmos_world_dynamic_body_snapshot(world.as_ptr(), h.as_mut_ptr(), v.as_mut_ptr(), 0),
        0
    );
}

#[test]
fn snapshot_round_trip_against_per_body_translation_out() {
    // Verify that the batch snapshot and the per-body `cosmos_body_translation_out` return exactly the same positions
    // -- that is the core contract of the M1+L1 change: Java can migrate from N JNI round trips to one batch
    // call and get exactly the same position values (the precondition for replacing the per-body path).
    use mps_cosmos::ffi::cosmos_body_translation_out;
    use mps_formula::ffi::Vec3;

    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    let h1 = world.insert_body(satellite_builder(
        1.0,
        Vector::new(1.5, 2.5, 3.5),
        Vector::ZERO,
        0.1,
    ));
    let h2 = world.insert_body(satellite_builder(
        2.0,
        Vector::new(-4.0, 0.5, 7.2),
        Vector::ZERO,
        0.1,
    ));

    // The per-body path: loop N times to fetch positions.
    let mut per_body_pos = [Vec3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    }; 2];
    let pack = |h: rapier3d::prelude::RigidBodyHandle| -> u64 {
        let (idx, generation) = h.into_raw_parts();
        // Same as `mps_cosmos::ffi::pack_handle`: the result is +1, and 0 is reserved for failure/invalid.
        (((idx as u64) << 32) | (generation as u64)).wrapping_add(1)
    };
    // The FFI signature is `out: *mut Vec3`. The owning guard keeps the world
    // alive and registered while these raw pointers are used, without retaining a Rust borrow.
    let _ = cosmos_body_translation_out(world.as_ptr(), pack(h1), &mut per_body_pos[0] as *mut _);
    let _ = cosmos_body_translation_out(world.as_ptr(), pack(h2), &mut per_body_pos[1] as *mut _);

    // The batch path: one pull.
    let mut handles = vec![0u64; 2];
    let mut values = vec![0f64; 2 * 7];
    let n = cosmos_world_dynamic_body_snapshot(
        world.as_ptr(),
        handles.as_mut_ptr(),
        values.as_mut_ptr(),
        2,
    );
    assert_eq!(n, 2);

    // The positions of the two bodies must be exactly equal.
    assert_eq!(
        values[0..3],
        [per_body_pos[0].x, per_body_pos[0].y, per_body_pos[0].z]
    );
    assert_eq!(
        values[7..10],
        [per_body_pos[1].x, per_body_pos[1].y, per_body_pos[1].z]
    );
}

// ===========================================================================
// Shared arena zero-copy round-trip (Java command ring -> Rust drain -> state read-back)
// ===========================================================================
//
// These tests read and write the arena shared memory in native order (equivalent to the Java-side `ByteBuffer`
// mapping) and verify the zero-copy path:
//   - Java declares its command-protocol version in the header `flags` field, then writes commands into the command
//     ring (command type + body index + up to seven f64 arguments, command protocol v3);
//   - at the head of `step` Rust runs `drain_commands` to apply them, and `flush_all_bodies` at the tail to
//     flatten the rigid-body state into the body slots;
// - with not a single per-body JNI round trip in between.
//
// The layout constants come from `mps_cosmos::arena` and are the same ones mps-core's command ring uses. Breaking
// any offset is treated as an ABI regression.

use mps_cosmos::arena::{
    ARENA_VERSION, MPS_COSMOS_ARENA_MAGIC, MPS_COSMOS_BODY_SLOT_STRIDE,
    MPS_COSMOS_CMD_HOST_PROTOCOL_SHIFT, MPS_COSMOS_CMD_OFF_ARG0, MPS_COSMOS_CMD_OFF_BODY,
    MPS_COSMOS_CMD_OFF_TYPE, MPS_COSMOS_CMD_PROTOCOL_VERSION, MPS_COSMOS_CMD_SLOT_STRIDE,
    MPS_COSMOS_HEADER_SIZE, OFF_BODY_COUNT, OFF_CMD_RING, OFF_CMD_WRITE, OFF_FLAGS,
};

/// Map the arena base address into a writable raw pointer so the test can emulate Java's command writes.
fn arena_mut(addr: u64) -> *mut u8 {
    addr as *mut u8
}

/// Read the linear velocity of a body slot (zero-copy read-back), index `i`.
unsafe fn read_body_linvel(base: *mut u8, i: usize) -> [f64; 3] {
    unsafe {
        let slot = base.add(MPS_COSMOS_HEADER_SIZE + i * MPS_COSMOS_BODY_SLOT_STRIDE as usize);
        [
            (slot.add(32) as *const f64).read_unaligned(),
            (slot.add(40) as *const f64).read_unaligned(),
            (slot.add(48) as *const f64).read_unaligned(),
        ]
    }
}

/// Read the position of a body slot (zero-copy read-back).
unsafe fn read_body_pos(base: *mut u8, i: usize) -> [f64; 3] {
    unsafe {
        let slot = base.add(MPS_COSMOS_HEADER_SIZE + i * MPS_COSMOS_BODY_SLOT_STRIDE as usize);
        [
            (slot.add(8) as *const f64).read_unaligned(),
            (slot.add(16) as *const f64).read_unaligned(),
            (slot.add(24) as *const f64).read_unaligned(),
        ]
    }
}

/// Write one command into the command ring (the equivalent Java-side operation)
/// and bump `cmd_write`.
///
/// Also stamps the command-protocol version into the header `flags` field the
/// way a real host must before its first command: without that declaration the
/// drain rejects the whole batch with `ERR_UNSUPPORTED`.
unsafe fn write_command(
    base: *mut u8,
    cmd_ring_base: usize,
    slot: usize,
    cmd_type: u32,
    body_index: u32,
    a: [f64; 3],
) {
    unsafe {
        (base.add(OFF_FLAGS) as *mut u32)
            .write_unaligned(MPS_COSMOS_CMD_PROTOCOL_VERSION << MPS_COSMOS_CMD_HOST_PROTOCOL_SHIFT);
        let p = base.add(cmd_ring_base + slot * MPS_COSMOS_CMD_SLOT_STRIDE as usize);
        (p.add(MPS_COSMOS_CMD_OFF_TYPE as usize) as *mut u32).write_unaligned(cmd_type);
        (p.add(MPS_COSMOS_CMD_OFF_BODY as usize) as *mut u32).write_unaligned(body_index);
        (p.add(MPS_COSMOS_CMD_OFF_ARG0 as usize) as *mut f64).write_unaligned(a[0]);
        (p.add(MPS_COSMOS_CMD_OFF_ARG0 as usize + 8) as *mut f64).write_unaligned(a[1]);
        (p.add(MPS_COSMOS_CMD_OFF_ARG0 as usize + 16) as *mut f64).write_unaligned(a[2]);
    }
}

/// Write a command with the full protocol-v3 argument tail (`a0..a6`).
unsafe fn write_command_wide(
    base: *mut u8,
    cmd_ring_base: usize,
    slot: usize,
    cmd_type: u32,
    body_index: u32,
    a: [f64; 7],
) {
    unsafe {
        (base.add(OFF_FLAGS) as *mut u32)
            .write_unaligned(MPS_COSMOS_CMD_PROTOCOL_VERSION << MPS_COSMOS_CMD_HOST_PROTOCOL_SHIFT);
        let p = base.add(cmd_ring_base + slot * MPS_COSMOS_CMD_SLOT_STRIDE as usize);
        (p.add(MPS_COSMOS_CMD_OFF_TYPE as usize) as *mut u32).write_unaligned(cmd_type);
        (p.add(MPS_COSMOS_CMD_OFF_BODY as usize) as *mut u32).write_unaligned(body_index);
        for (index, value) in a.iter().enumerate() {
            (p.add(MPS_COSMOS_CMD_OFF_ARG0 as usize + index * 8) as *mut f64)
                .write_unaligned(*value);
        }
    }
}

/// The framed arena tests use the one-kick Verlet path so their expected
/// positions isolate command persistence from higher-order integration.
fn framed_arena_world(dt: f64) -> CosmosWorld {
    CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt,
        orbit_integration: OrbitIntegration::Verlet,
        ..CosmosWorldConfig::default()
    })
}

fn assert_vector_close(actual: Vector, expected: Vector) {
    assert!(
        (actual - expected).length() < 1e-10,
        "actual {actual:?}, expected {expected:?}"
    );
}

#[test]
fn arena_header_is_valid_after_create() {
    let mut world = empty_world();
    let _sat = world.insert_body(satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 0.1));
    assert!(world.create_shared_arena(64, 64), "arena create");

    let addr = world.shared_arena_address();
    let size = world.shared_arena_size();
    assert_ne!(addr, 0);
    assert!(size > MPS_COSMOS_HEADER_SIZE as u64);

    // Zero-copy header read: magic / version / body_count.
    unsafe {
        let base = arena_mut(addr);
        let magic = (base as *const u64).read_unaligned();
        assert_eq!(magic, MPS_COSMOS_ARENA_MAGIC, "arena magic");
        let version = (base.add(8) as *const u32).read_unaligned();
        assert_eq!(version, ARENA_VERSION, "arena version");
        let body_count = (base.add(OFF_BODY_COUNT) as *const u32).read_unaligned();
        // Not stepped yet, so flush has not run and body_count is still 0; the layout is legal though.
        assert_eq!(body_count, 0);
    }

    world.destroy_shared_arena();
    assert_eq!(world.shared_arena_address(), 0, "arena freed");
}

#[test]
fn arena_set_velocity_command_roundtrip_zero_copy() {
    let mut world = empty_world();
    // Default orbit_integration = Yoshida4 (the explicit-integrator path).
    let _sat = world.insert_body(satellite_builder(
        1.0,
        Vector::new(0.0, 0.0, 0.0),
        Vector::ZERO,
        0.1,
    ));
    assert!(world.create_shared_arena(64, 64));

    let addr = world.shared_arena_address();
    let base = arena_mut(addr);
    unsafe {
        // The command ring base address is written into the header at `new` time (OFF_CMD_RING).
        let cmd_ring_base = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
        // Java writes SetVelocity (type=2) for body 0 -> (1, 2, 3).
        write_command(base, cmd_ring_base, 0, 2, 0, [1.0, 2.0, 3.0]);
        // bump cmd_write = 1 (Java wrote one full command).
        (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(1);
    }

    // Rust side step: drain the commands at the head (SetVelocity) -> flush the body slots at the tail.
    world.step(0.5);

    // Zero-copy read-back: body 0's linvel should equal the commanded value; the position is advanced by the explicit
    // integrator (gravity is 0, only straight-line motion -> displacement = v*dt = (0.5, 1.0, 1.5)).
    unsafe {
        let vel = read_body_linvel(base, 0);
        assert!(
            (vel[0] - 1.0).abs() < 1e-9
                && (vel[1] - 2.0).abs() < 1e-9
                && (vel[2] - 3.0).abs() < 1e-9,
            "linvel after SetVelocity command: {vel:?}"
        );
        let pos = read_body_pos(base, 0);
        assert!(
            (pos[0] - 0.5).abs() < 1e-9
                && (pos[1] - 1.0).abs() < 1e-9
                && (pos[2] - 1.5).abs() < 1e-9,
            "pos after SetVelocity command (v·dt): {pos:?}"
        );
        // Reading body_count should give 1 (flush wrote 1 body).
        let body_count = (base.add(OFF_BODY_COUNT) as *const u32).read_unaligned();
        assert_eq!(body_count, 1, "body_count after step");
        // The command ring has been drained and cleared (cmd_write is reset).
        let cmd_write = (base.add(OFF_CMD_WRITE) as *const u32).read_unaligned();
        assert_eq!(cmd_write, 0, "cmd ring drained");
    }

    world.destroy_shared_arena();
}

#[test]
fn arena_add_force_command_roundtrip_explicit_path() {
    let mut world = empty_world();
    // The explicit-integrator path (Yoshida4). A commanded force F should fold into a = F/m and be injected into the semi-implicit Euler correction.
    let _sat = world.insert_body(satellite_builder(
        2.0, // mass = 2 kg
        Vector::new(0.0, 0.0, 0.0),
        Vector::ZERO,
        0.1,
    ));
    assert!(world.create_shared_arena(64, 64));

    let addr = world.shared_arena_address();
    let base = arena_mut(addr);
    unsafe {
        let cmd_ring_base = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
        // AddForce (type=0) for body 0 -> (4, 0, 0) N. a = F/m = (2, 0, 0).
        write_command(base, cmd_ring_base, 0, 0, 0, [4.0, 0.0, 0.0]);
        (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(1);
    }

    world.step(1.0); // dt = 1.0

    // Zero-copy read-back: dv = a*dt = (2,0,0); displacement ~ 0.5*a*dt^2 = (1,0,0) (semi-implicit correction + integrator).
    unsafe {
        let vel = read_body_linvel(base, 0);
        assert!(
            (vel[0] - 2.0).abs() < 1e-6,
            "linvel after AddForce (a·dt): {vel:?}"
        );
        let pos = read_body_pos(base, 0);
        assert!(
            pos[0] > 0.9 && pos[0] < 1.1,
            "pos after AddForce (½·a·dt²): {pos:?}"
        );
    }

    world.destroy_shared_arena();
}

#[test]
fn arena_ffi_create_get_address_size_roundtrip() {
    // Verified through the FFI entry points (equivalent to the JNI path): create returns the address/size, get_* reads them back consistently.
    use mps_cosmos::ffi::{
        cosmos_world_create_shared_arena, cosmos_world_destroy_shared_arena,
        cosmos_world_get_shared_arena_address, cosmos_world_get_shared_arena_size,
    };

    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    let _sat = world.insert_body(satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 0.1));

    let mut out_addr: u64 = 0;
    let mut out_size: u64 = 0;
    let ok = cosmos_world_create_shared_arena(
        world.as_mut_ptr(),
        128,
        128,
        &mut out_addr as *mut u64,
        &mut out_size as *mut u64,
    );
    assert_eq!(ok, 1, "ffi create ok");
    assert_eq!(
        out_addr,
        cosmos_world_get_shared_arena_address(world.as_ptr())
    );
    assert_eq!(out_size, cosmos_world_get_shared_arena_size(world.as_ptr()));
    assert!(out_addr != 0 && out_size > MPS_COSMOS_HEADER_SIZE as u64);

    cosmos_world_destroy_shared_arena(world.as_mut_ptr());
    assert_eq!(cosmos_world_get_shared_arena_address(world.as_ptr()), 0);
}

/// P2 (2026-09 multithreading adaptation) -- the parallel snapshot branch (>= 128 bodies use the order-preserving rayon parallel computation)
/// agrees with the world state value by value: handles can be unpacked, positions are bit-identical to `body.translation()`,
/// and the dynamic-body count matches (fixed bodies are excluded).
#[test]
fn snapshot_parallel_branch_matches_world_state() {
    const N: usize = 300; // >= SNAPSHOT_PARALLEL_MIN(128) -> the rayon parallel branch
    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    for i in 0..N {
        let pos = Vector::new(i as f64 * 1.5, -(i as f64) * 0.75, i as f64 * 3.25);
        let vel = Vector::new(i as f64 * 0.1, i as f64, -(i as f64) * 0.2);
        world.insert_body(satellite_builder(1000.0, pos, vel, 0.1));
    }
    // One fixed body: the dynamic snapshot must exclude it.
    let _ = world.insert_body(mps_cosmos::bodies::fixed_body_builder(Vector::new(
        9999.0, 0.0, 0.0,
    )));

    assert_eq!(
        cosmos_world_dynamic_body_snapshot_count(world.as_ptr()),
        N as u32
    );

    let mut handles = vec![0u64; N];
    let mut values = vec![0f64; N * 7];
    let written = cosmos_world_dynamic_body_snapshot(
        world.as_ptr(),
        handles.as_mut_ptr(),
        values.as_mut_ptr(),
        N as u32,
    );
    assert_eq!(written as usize, N);

    for (i, handle_raw) in handles.iter().enumerate() {
        let (idx, generation) = unpack_handle(*handle_raw);
        let h = rapier3d::prelude::RigidBodyHandle::from_raw_parts(idx, generation);
        let body = world.bodies().get(h).expect("handle must resolve");
        assert!(body.is_dynamic(), "fixed body leaked into dynamic snapshot");
        let t = body.translation();
        assert_eq!(values[i * 7], t.x, "tx mismatch at {i}");
        assert_eq!(values[i * 7 + 1], t.y, "ty mismatch at {i}");
        assert_eq!(values[i * 7 + 2], t.z, "tz mismatch at {i}");
        // The w component of the quaternion is bit-identical (the snapshot only reads the pose and introduces no conversion).
        assert_eq!(
            values[i * 7 + 6],
            body.rotation().w,
            "quat w mismatch at {i}"
        );
    }
}

/// Oversized-step command contract: `dt > MAX_STEP_DT` is rejected before
/// arena commands are consumed, so the body and command ring remain unchanged.
#[test]
fn arena_add_force_survives_rapier_force_substeps() {
    let mut world = CosmosWorld::new({
        CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 1.0,
            solver_iterations: 4,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            central_body: None,
            orbit_integration: OrbitIntegration::RapierForce,
            verlet_substeps: 1,
            adaptive_substeps: false,
            adaptive_tolerance: 1e-9,
            relativistic_correction: RelativisticCorrection::None,
        }
    });
    // mass = 2 kg, commanded force F = (4,0,0) N -> a = 2 m/s^2. dt = 30s -> 3 substeps of 10s.
    let _sat = world.insert_body(satellite_builder(
        2.0,
        Vector::new(0.0, 0.0, 0.0),
        Vector::ZERO,
        0.1,
    ));
    assert!(world.create_shared_arena(64, 64));

    let addr = world.shared_arena_address();
    let base = arena_mut(addr);
    unsafe {
        let cmd_ring_base = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
        write_command(base, cmd_ring_base, 0, 0, 0, [4.0, 0.0, 0.0]);
        (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(1);
    }

    let result = world.step(30.0); // oversized steps are rejected uniformly
    assert_eq!(
        result,
        mps_cosmos::world::StepResult::Skipped(mps_cosmos::world::StepSkipReason::TooLarge)
    );

    // The command must remain pending because validation happens before drain.
    let vel = world
        .bodies()
        .iter()
        .next()
        .map(|(_, b)| b.linvel())
        .expect("satellite body");
    assert!(
        vel.x.abs() < 1e-6,
        "rejected oversized step must not apply command force: linvel.x = {}",
        vel.x
    );
    assert!(vel.y.abs() < 1e-6 && vel.z.abs() < 1e-6, "{vel:?}");

    world.destroy_shared_arena();
}

// ---------------------------------------------------------------------------
// Command protocol v3 semantics
// ---------------------------------------------------------------------------

/// `SetPose` (3) carries the orientation in `a3..a6`: the command that used to
/// set "position only" now sets the pose the host actually asked for.
#[test]
fn arena_set_pose_command_applies_quaternion() {
    let mut world = empty_world();
    world.insert_body(satellite_builder(
        1.0,
        Vector::new(0.0, 0.0, 0.0),
        Vector::ZERO,
        0.1,
    ));
    assert!(world.create_shared_arena(64, 64));

    let base = arena_mut(world.shared_arena_address());
    let half = std::f64::consts::FRAC_1_SQRT_2;
    unsafe {
        let cmd_ring_base = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
        // position (1,2,3) + 90 deg about +z, all in one 64-byte slot.
        write_command_wide(
            base,
            cmd_ring_base,
            0,
            3,
            0,
            [1.0, 2.0, 3.0, 0.0, 0.0, half, half],
        );
        (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(1);
    }

    world.step(1.0 / 60.0);

    let body = world
        .bodies()
        .iter()
        .next()
        .map(|(_, b)| b)
        .expect("satellite body");
    assert!(
        (body.translation().x - 1.0).abs() < 1e-9,
        "position not applied: {:?}",
        body.translation()
    );
    assert!(
        (body.rotation().w - half).abs() < 1e-9 && (body.rotation().z - half).abs() < 1e-9,
        "pose quaternion was dropped: {:?}",
        body.rotation()
    );
    assert_eq!(world.shared_arena_rejected_commands(), 0);

    world.destroy_shared_arena();
}

/// A framed SetVelocity writes the converted local value, not just the Rapier
/// cache. Both the first and second steps must therefore retain the command.
#[test]
fn arena_framed_set_velocity_survives_the_next_two_steps() {
    use mps_cosmos::offset::{Offset, Position};
    use rapier3d::prelude::Rotation;

    let mut world = framed_arena_world(0.25);
    let root = world.frames_mut().graph_mut().add_root();
    assert!(
        world
            .frames_mut()
            .graph_mut()
            .set_rotation(root, Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2))
    );
    let frame = world
        .frames_mut()
        .graph_mut()
        .add_child(root, Offset::ZERO, None)
        .unwrap();
    assert!(
        world
            .frames_mut()
            .graph_mut()
            .set_origin_velocity(frame, Vector::new(1.0, 0.0, 0.0))
    );
    let body = world.insert_body(
        satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 0.1)
            .gravity_scale(0.0)
            .linear_damping(0.0)
            .angular_damping(0.0),
    );
    world
        .assign_frame_local(body, frame, Position::ORIGIN)
        .unwrap();
    assert!(world.create_shared_arena(4, 4));

    let base = arena_mut(world.shared_arena_address());
    unsafe {
        let commands = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
        // Undoing root Rz90 maps world +3y to root-local +3x; the declared
        // +1x origin velocity leaves an authoritative local velocity of +2x.
        write_command(base, commands, 0, 2, 0, [0.0, 3.0, 0.0]);
        (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(1);
    }

    for (local_x, root_y) in [(0.5, 0.5), (1.0, 1.0)] {
        world.step(0.25);
        let state = world.frames().state(body).unwrap();
        assert_vector_close(state.position().to_vector(), Vector::new(local_x, 0.0, 0.0));
        assert_vector_close(state.velocity, Vector::new(2.0, 0.0, 0.0));
        assert_vector_close(world.body_linvel(body).unwrap(), Vector::new(0.0, 3.0, 0.0));
        let (position, velocity) = unsafe { (read_body_pos(base, 0), read_body_linvel(base, 0)) };
        assert_vector_close(
            Vector::new(position[0], position[1], position[2]),
            Vector::new(0.0, root_y, 0.0),
        );
        assert_vector_close(
            Vector::new(velocity[0], velocity[1], velocity[2]),
            Vector::new(0.0, 3.0, 0.0),
        );
    }
    assert_eq!(world.shared_arena_rejected_commands(), 0);
    world.destroy_shared_arena();
}

/// SetPose converts the root position into the authoritative local coordinate
/// before committing either store, and preserves the requested orientation.
#[test]
fn arena_framed_set_pose_survives_the_next_two_steps() {
    use mps_cosmos::offset::{Offset, Position};
    use rapier3d::prelude::Rotation;

    let mut world = framed_arena_world(0.5);
    let root = world.frames_mut().graph_mut().add_root();
    let root_rotation = Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2);
    assert!(
        world
            .frames_mut()
            .graph_mut()
            .set_rotation(root, root_rotation)
    );
    let frame = world
        .frames_mut()
        .graph_mut()
        .add_child(root, Offset::new(10.0, 0.0, 0.0), None)
        .unwrap();
    let body = world.insert_body(
        satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 0.1)
            .gravity_scale(0.0)
            .linear_damping(0.0)
            .angular_damping(0.0),
    );
    world
        .assign_frame_local(body, frame, Position::ORIGIN)
        .unwrap();
    assert!(world.create_shared_arena(4, 4));

    let base = arena_mut(world.shared_arena_address());
    let half = std::f64::consts::FRAC_1_SQRT_2;
    let expected_rotation = Rotation::from_xyzw(0.0, 0.0, half, half);
    unsafe {
        let commands = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
        // Root Rz90 inverse maps world (0,12,0) to root-local (12,0,0).
        // Subtracting the frame origin leaves authoritative local (2,0,0).
        write_command_wide(
            base,
            commands,
            0,
            3,
            0,
            [0.0, 12.0, 0.0, 0.0, 0.0, half, half],
        );
        (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(1);
    }

    for _ in 0..2 {
        world.step(0.5);
        let state = world.frames().state(body).unwrap();
        assert_vector_close(state.position().to_vector(), Vector::new(2.0, 0.0, 0.0));
        assert_vector_close(state.velocity, Vector::ZERO);
        let actual_rotation = world.body_rotation(body).unwrap();
        assert!(
            (actual_rotation.x - expected_rotation.x).abs() < 1e-12
                && (actual_rotation.y - expected_rotation.y).abs() < 1e-12
                && (actual_rotation.z - expected_rotation.z).abs() < 1e-12
                && (actual_rotation.w - expected_rotation.w).abs() < 1e-12
        );
        let position = unsafe { read_body_pos(base, 0) };
        assert_vector_close(
            Vector::new(position[0], position[1], position[2]),
            Vector::new(0.0, 12.0, 0.0),
        );
    }
    assert_eq!(world.shared_arena_rejected_commands(), 0);
    world.destroy_shared_arena();
}

/// Teleporting within a rotating frame preserves Rapier's world-linear-
/// velocity semantics by rebasing the local velocity at the new radius.
#[test]
fn arena_framed_set_pose_teleport_preserves_world_velocity() {
    use mps_cosmos::offset::{Offset, Position};
    use rapier3d::prelude::{RigidBodyType, Rotation};

    let mut world = framed_arena_world(0.25);
    let root = world.frames_mut().graph_mut().add_root();
    let frame_rotation = Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2);
    let omega = Vector::new(0.4, -0.7, 0.9);
    let frame = world
        .frames_mut()
        .graph_mut()
        .add_child_spinning(root, Offset::ZERO, Some(frame_rotation), omega)
        .unwrap();
    let old_local_position = Position::new(1.0, 2.0, 3.0);
    let old_local_velocity = Vector::new(0.2, -0.1, 0.3);
    let mut builder = satellite_builder(1.0, Vector::ZERO, old_local_velocity, 0.1)
        .gravity_scale(0.0)
        .linear_damping(0.0)
        .angular_damping(0.0);
    // A velocity-based kinematic body accepts direct pose/velocity writes but
    // does not integrate under advance_framed_bodies. That isolates the command
    // from the physical Coriolis delta that a dynamic step would legitimately add.
    builder.body_type = RigidBodyType::KinematicVelocityBased;
    let body = world.insert_body(builder);
    world
        .assign_frame_local(body, frame, old_local_position)
        .unwrap();
    // assign_frame_local synchronizes the position cache immediately; obtain
    // the velocity view from the same authoritative local state explicitly.
    let old_world_velocity = world
        .frames()
        .root_velocity(world.frames().state(body).unwrap());
    let new_local_position = Position::new(-4.0, 5.0, 1.0);
    let root_position = world
        .frames()
        .graph()
        .position_in_root(frame, new_local_position)
        .unwrap()
        .to_vector();
    let expected_local_velocity = frame_rotation.inverse()
        * (old_world_velocity - omega.cross(frame_rotation * new_local_position.to_vector()));
    assert!(world.create_shared_arena(4, 4));

    let base = arena_mut(world.shared_arena_address());
    unsafe {
        let commands = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
        write_command_wide(
            base,
            commands,
            0,
            3,
            0,
            [
                root_position.x,
                root_position.y,
                root_position.z,
                0.0,
                0.0,
                0.0,
                0.0,
            ],
        );
        (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(1);
    }

    for step_index in 0..2 {
        world.step(0.25);
        let state = world.frames().state(body).unwrap();
        assert_vector_close(state.position().to_vector(), new_local_position.to_vector());
        assert_vector_close(state.velocity, expected_local_velocity);
        assert_eq!(world.body_linvel(body), Some(old_world_velocity));
        let cached_position = world.body_translation(body).unwrap();
        if step_index == 0 {
            assert_vector_close(cached_position, root_position);
        }
        let (position, velocity) = unsafe { (read_body_pos(base, 0), read_body_linvel(base, 0)) };
        // The kinematic body is not integrated when advance_rotations later
        // turns the frame. Verify the published readback against its actual
        // cached pose instead of treating that later rotation as a body step.
        assert_eq!(
            position,
            [cached_position.x, cached_position.y, cached_position.z]
        );
        assert_eq!(
            velocity,
            [
                old_world_velocity.x,
                old_world_velocity.y,
                old_world_velocity.z
            ]
        );
    }
    assert_eq!(world.shared_arena_rejected_commands(), 0);
    world.destroy_shared_arena();
}

/// ApplyImpulse uses Rapier's own effective inverse mass and locked world axes,
/// then rebases the resulting world velocity into the authoritative frame.
#[test]
fn arena_framed_apply_impulse_survives_two_steps_and_respects_locks() {
    use mps_cosmos::offset::{Offset, Position};
    use rapier3d::prelude::Rotation;

    let mut world = framed_arena_world(0.5);
    let root = world.frames_mut().graph_mut().add_root();
    assert!(
        world
            .frames_mut()
            .graph_mut()
            .set_rotation(root, Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2))
    );
    let frame = world
        .frames_mut()
        .graph_mut()
        .add_child(root, Offset::ZERO, None)
        .unwrap();
    let body = world.insert_body(
        satellite_builder(2.0, Vector::ZERO, Vector::ZERO, 0.1)
            .enabled_translations(true, false, true)
            .gravity_scale(0.0)
            .linear_damping(0.0)
            .angular_damping(0.0),
    );
    world
        .assign_frame_local(body, frame, Position::ORIGIN)
        .unwrap();
    assert!(world.set_body_linvel(body, Vector::new(1.0, 2.0, 3.0)));
    assert!(world.create_shared_arena(4, 4));

    let base = arena_mut(world.shared_arena_address());
    unsafe {
        let commands = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
        // Mass 2 gives delta (2,5,-1), but locked world y removes its +5.
        // New world velocity (3,2,2) converts to local (2,-3,2).
        write_command(base, commands, 0, 4, 0, [4.0, 10.0, -2.0]);
        (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(1);
    }

    for (local_position, root_position) in [
        (Vector::new(1.0, -1.5, 1.0), Vector::new(1.5, 1.0, 1.0)),
        (Vector::new(2.0, -3.0, 2.0), Vector::new(3.0, 2.0, 2.0)),
    ] {
        world.step(0.5);
        let state = world.frames().state(body).unwrap();
        assert_vector_close(state.position().to_vector(), local_position);
        assert_vector_close(state.velocity, Vector::new(2.0, -3.0, 2.0));
        assert_vector_close(world.body_linvel(body).unwrap(), Vector::new(3.0, 2.0, 2.0));
        let (position, velocity) = unsafe { (read_body_pos(base, 0), read_body_linvel(base, 0)) };
        assert_vector_close(
            Vector::new(position[0], position[1], position[2]),
            root_position,
        );
        assert_vector_close(
            Vector::new(velocity[0], velocity[1], velocity[2]),
            Vector::new(3.0, 2.0, 2.0),
        );
    }
    assert_eq!(world.shared_arena_rejected_commands(), 0);
    world.destroy_shared_arena();
}

/// Rapier impulse no-ops neither rebase nor wake, while a non-zero dynamic
/// impulse wakes its target even when every translation axis is locked.
#[test]
fn arena_framed_apply_impulse_preserves_noop_and_wake_semantics() {
    use mps_cosmos::offset::{Offset, Position};
    use rapier3d::prelude::{RigidBodyType, Rotation};

    let mut world = framed_arena_world(0.25);
    let root = world.frames_mut().graph_mut().add_root();
    let rotating = world
        .frames_mut()
        .graph_mut()
        .add_child_spinning(
            root,
            Offset::ZERO,
            Some(Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2)),
            Vector::new(0.0, 0.0, 2.0),
        )
        .unwrap();
    let stationary = world
        .frames_mut()
        .graph_mut()
        .add_child(root, Offset::ZERO, None)
        .unwrap();

    let mut non_dynamic_builder =
        satellite_builder(1.0, Vector::ZERO, Vector::new(3.0, 4.0, 5.0), 0.1)
            .gravity_scale(0.0)
            .linear_damping(0.0)
            .angular_damping(0.0)
            .can_sleep(true)
            .sleeping(true);
    non_dynamic_builder.body_type = RigidBodyType::KinematicVelocityBased;
    let non_dynamic = world.insert_body(non_dynamic_builder);
    world
        .assign_frame_local(non_dynamic, rotating, Position::new(1.0, 0.0, 0.0))
        .unwrap();
    let non_dynamic_state = world.frames().state(non_dynamic).unwrap();
    let non_dynamic_velocity = world.body_linvel(non_dynamic).unwrap();

    let zero_impulse = world.insert_body(
        satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 0.1)
            .gravity_scale(0.0)
            .linear_damping(0.0)
            .angular_damping(0.0)
            .can_sleep(true)
            .sleeping(true),
    );
    world
        .assign_frame_local(zero_impulse, stationary, Position::ORIGIN)
        .unwrap();
    let fully_locked = world.insert_body(
        satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 0.1)
            .lock_translations()
            .gravity_scale(0.0)
            .linear_damping(0.0)
            .angular_damping(0.0)
            .can_sleep(true)
            .sleeping(true),
    );
    world
        .assign_frame_local(fully_locked, stationary, Position::ORIGIN)
        .unwrap();
    let fixed = world.insert_body(mps_cosmos::bodies::fixed_body_builder(Vector::ZERO));
    world
        .replay_attach(
            fixed,
            rotating,
            Position::new(2.0, 0.0, 0.0),
            Vector::new(-1.0, 6.0, 2.0),
        )
        .unwrap();
    let fixed_state = world.frames().state(fixed).unwrap();
    assert!(world.create_shared_arena(4, 4));

    let base = arena_mut(world.shared_arena_address());
    unsafe {
        let commands = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
        write_command(base, commands, 0, 4, 0, [6.0, 7.0, 8.0]);
        write_command(base, commands, 1, 4, 1, [0.0, 0.0, 0.0]);
        write_command(base, commands, 2, 4, 2, [6.0, 7.0, 8.0]);
        write_command(base, commands, 3, 2, 3, [9.0, 10.0, 11.0]);
        (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(4);
    }
    world.step(0.25);

    assert_eq!(
        world.frames().state(non_dynamic),
        Some(non_dynamic_state),
        "a non-dynamic no-op must not convert its raw cache into local velocity"
    );
    assert_eq!(world.body_linvel(non_dynamic), Some(non_dynamic_velocity));
    assert!(world.bodies().get(non_dynamic).unwrap().is_sleeping());
    assert!(
        world.bodies().get(zero_impulse).unwrap().is_sleeping(),
        "Rapier's zero impulse is a complete no-op"
    );
    assert!(
        !world.bodies().get(fully_locked).unwrap().is_sleeping(),
        "a non-zero dynamic impulse wakes even when every axis is locked"
    );
    for handle in [zero_impulse, fully_locked] {
        let state = world.frames().state(handle).unwrap();
        assert_eq!(state.position(), Position::ORIGIN);
        assert_eq!(state.velocity, Vector::ZERO);
        assert_eq!(world.body_linvel(handle), Some(Vector::ZERO));
    }
    assert_eq!(world.frames().state(fixed), Some(fixed_state));
    assert_eq!(world.body_linvel(fixed), Some(Vector::ZERO));
    assert_eq!(world.shared_arena_rejected_commands(), 0);
    world.destroy_shared_arena();
}

/// Frozen framed commands are all rejected before Rapier's unload-time Fixed
/// no-op can hide them, and none of the writes resurfaces through domain load.
#[test]
fn arena_frozen_framed_commands_are_rejected_without_reload_pollution() {
    use mps_cosmos::domain::{DomainIndex, DomainLattice};
    use mps_cosmos::offset::Position;

    let mut world = framed_arena_world(0.25);
    let root = world.frames_mut().graph_mut().add_root();
    let domain = world
        .frames_mut()
        .graph_mut()
        .add_domain(root, DomainLattice::default_domain(), DomainIndex::origin())
        .unwrap();
    world.domain_register(domain).unwrap();
    let initial_velocity = Vector::new(1.25, -2.5, 3.75);
    let body = world.insert_body(
        satellite_builder(1.0, Vector::ZERO, initial_velocity, 0.1)
            .gravity_scale(0.0)
            .linear_damping(0.0)
            .angular_damping(0.0),
    );
    world
        .assign_frame_local(body, domain, Position::new(4.0, 5.0, 6.0))
        .unwrap();
    assert!(world.create_shared_arena(4, 4));
    let authoritative = world.frames().state(body).unwrap();
    world.domain_unload(domain).unwrap();
    let cached_position = world.body_translation(body).unwrap();
    let cached_velocity = world.body_linvel(body).unwrap();
    let cached_rotation = world.body_rotation(body).unwrap();

    let base = arena_mut(world.shared_arena_address());
    unsafe {
        let commands = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
        write_command(base, commands, 0, 2, 0, [9.0, 10.0, 11.0]);
        write_command_wide(
            base,
            commands,
            1,
            3,
            0,
            [9.0, 10.0, 11.0, 0.0, 0.0, 0.0, 1.0],
        );
        write_command(base, commands, 2, 4, 0, [6.0, 0.0, 0.0]);
        (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(3);
    }
    world.step(0.25);

    assert_eq!(world.shared_arena_rejected_commands(), 3);
    assert_eq!(world.frames().state(body), Some(authoritative));
    assert_eq!(world.body_translation(body), Some(cached_position));
    assert_eq!(world.body_linvel(body), Some(cached_velocity));
    assert_eq!(world.body_rotation(body), Some(cached_rotation));
    assert_eq!(world.domain_is_loaded(domain), Some(false));

    world.domain_load(domain).unwrap();
    assert_eq!(world.frames().state(body), Some(authoritative));
    assert_eq!(world.body_translation(body), Some(cached_position));
    assert_eq!(world.body_linvel(body), Some(authoritative.velocity));
    assert_eq!(world.body_rotation(body), Some(cached_rotation));
    assert_eq!(world.shared_arena_rejected_commands(), 3);
    world.destroy_shared_arena();
}

/// Conversion failure rejects each whole framed command. An invalid quaternion
/// also rejects SetPose before its otherwise-convertible position can land.
#[test]
fn arena_framed_command_rejections_are_atomic_and_counted() {
    use mps_cosmos::offset::{Offset, Position};

    let mut world = framed_arena_world(0.25);
    let root = world.frames_mut().graph_mut().add_root();
    let frame = world
        .frames_mut()
        .graph_mut()
        .add_child(root, Offset::ZERO, None)
        .unwrap();
    let initial_velocity = Vector::new(2.0, 3.0, 4.0);
    let body = world.insert_body(
        satellite_builder(2.0, Vector::ZERO, initial_velocity, 0.1)
            .gravity_scale(0.0)
            .linear_damping(0.0)
            .angular_damping(0.0),
    );
    world
        .assign_frame_local(body, frame, Position::new(f64::MAX, 0.0, 0.0))
        .unwrap();
    // The existing local position plus this new origin overflows. Velocity
    // conversion must fail on that unreachable current root position, while a
    // requested SetPose x=-MAX overflows during root-to-local subtraction.
    assert!(
        world
            .frames_mut()
            .graph_mut()
            .set_origin(frame, Offset::new(f64::MAX, 0.0, 0.0))
    );
    assert!(world.create_shared_arena(4, 4));

    let before_state = world.frames().state(body).unwrap();
    let before_position = world.body_translation(body).unwrap();
    let before_velocity = world.body_linvel(body).unwrap();
    let before_rotation = world.body_rotation(body).unwrap();
    let base = arena_mut(world.shared_arena_address());
    unsafe {
        let commands = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
        write_command_wide(base, commands, 0, 2, 0, [9.0, 8.0, 7.0, 0.0, 0.0, 0.0, 0.0]);
        write_command_wide(
            base,
            commands,
            1,
            3,
            0,
            [-f64::MAX, 4.0, 5.0, 0.0, 0.0, 0.0, 1.0],
        );
        write_command_wide(base, commands, 2, 4, 0, [6.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        // This position is convertible, but the non-unit quaternion must keep
        // the entire pose command from touching either position or rotation.
        write_command_wide(base, commands, 3, 3, 0, [7.0, 8.0, 9.0, 0.0, 0.0, 0.0, 2.0]);
        (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(4);
    }

    for expected_rejections in [4, 4] {
        world.step(0.25);
        assert_eq!(world.frames().state(body), Some(before_state));
        assert_eq!(world.body_translation(body), Some(before_position));
        assert_eq!(world.body_linvel(body), Some(before_velocity));
        assert_eq!(world.body_rotation(body), Some(before_rotation));
        assert_eq!(world.shared_arena_rejected_commands(), expected_rejections);
        let (position, velocity) = unsafe { (read_body_pos(base, 0), read_body_linvel(base, 0)) };
        assert_eq!(
            position,
            [before_position.x, before_position.y, before_position.z]
        );
        assert_eq!(
            velocity,
            [before_velocity.x, before_velocity.y, before_velocity.z]
        );
    }
    world.destroy_shared_arena();
}

/// `SetAngularVelocity` (14) closes the gap the ring had: before v3 there was no
/// way to set a body's angular velocity through shared memory at all.
#[test]
fn arena_set_angular_velocity_command_is_applied() {
    let mut world = empty_world();
    world.insert_body(satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 0.1));
    assert!(world.create_shared_arena(64, 64));

    let base = arena_mut(world.shared_arena_address());
    unsafe {
        let cmd_ring_base = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
        write_command_wide(
            base,
            cmd_ring_base,
            0,
            14,
            0,
            [0.0, 0.0, 0.5, 0.0, 0.0, 0.0, 0.0],
        );
        (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(1);
    }

    world.step(1.0 / 60.0);

    let body = world
        .bodies()
        .iter()
        .next()
        .map(|(_, b)| b)
        .expect("satellite body");
    assert!(
        (body.angvel().z - 0.5).abs() < 1e-6,
        "angular velocity not applied: {:?}",
        body.angvel()
    );

    world.destroy_shared_arena();
}

/// `AddForceAtPoint` (12) is accepted and its force reaches the body: the
/// command used to be rejected outright while the slot had no room for a point.
#[test]
fn arena_add_force_at_point_applies_the_force() {
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 1.0,
        solver_iterations: 4,
        ccd_substeps: 0,
        n_body_softening_sq: 0.0,
        central_body: None,
        orbit_integration: OrbitIntegration::RapierForce,
        verlet_substeps: 1,
        adaptive_substeps: false,
        adaptive_tolerance: 1e-9,
        relativistic_correction: RelativisticCorrection::None,
    });
    // mass = 2 kg, force (4,0,0) N applied at (0,1,0) -> a = 2 m/s^2.
    world.insert_body(satellite_builder(2.0, Vector::ZERO, Vector::ZERO, 0.1));
    assert!(world.create_shared_arena(64, 64));

    let base = arena_mut(world.shared_arena_address());
    unsafe {
        let cmd_ring_base = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
        write_command_wide(
            base,
            cmd_ring_base,
            0,
            12,
            0,
            [4.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        );
        (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(1);
    }

    world.step(1.0);

    let body = world
        .bodies()
        .iter()
        .next()
        .map(|(_, b)| b)
        .expect("satellite body");
    assert!(
        (body.linvel().x - 2.0).abs() < 1e-6,
        "linvel after AddForceAtPoint (a*dt): {:?}",
        body.linvel()
    );
    assert_eq!(
        world.shared_arena_rejected_commands(),
        0,
        "AddForceAtPoint must not be rejected any more"
    );

    world.destroy_shared_arena();
}

/// A host that never declared the command-protocol version gets its batch
/// rejected and counted — writing v2 slots into a v3 ring would be silent
/// misinterpretation.
#[test]
fn arena_undeclared_protocol_rejects_the_batch() {
    let mut world = empty_world();
    world.insert_body(satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 0.1));
    assert!(world.create_shared_arena(64, 64));

    let base = arena_mut(world.shared_arena_address());
    unsafe {
        let cmd_ring_base = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
        // Deliberately no protocol declaration in the header `flags` word.
        let p = base.add(cmd_ring_base);
        (p as *mut u32).write_unaligned(2); // SetVelocity
        (p.add(4) as *mut u32).write_unaligned(0); // body_index
        (p.add(8) as *mut f64).write_unaligned(5.0);
        (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(1);
    }

    world.step(1.0 / 60.0);

    assert_eq!(
        world.shared_arena_rejected_commands(),
        1,
        "the undeclared batch must be counted as rejected"
    );
    let body = world
        .bodies()
        .iter()
        .next()
        .map(|(_, b)| b)
        .expect("satellite body");
    assert!(
        body.linvel().x.abs() < 1e-12,
        "an undeclared batch was applied anyway: {:?}",
        body.linvel()
    );
    let cmd_write = unsafe { (base.add(OFF_CMD_WRITE) as *const u32).read_unaligned() };
    assert_eq!(cmd_write, 0, "the rejected batch must still be consumed");

    world.destroy_shared_arena();
}

// ---------------------------------------------------------------------------
// The C ABI of the frame graph / frame scope
//
// This group pins the **wire contract**, not the internal implementation: frame ids start at 1 (0 = failure sentinel),
// the status codes are `COSMOS_FRAME_*`, and the coordinate channel is 3 x f64. Changing any of them breaks the ABI.
// ---------------------------------------------------------------------------

/// Frame ids start at 1: `0` is the failure sentinel for the whole ABI (handled the same way as the packed body handle),
/// so the first root frame must return 1.
#[test]
fn frame_ids_are_one_based_and_zero_is_the_failure_sentinel() {
    use mps_cosmos::ffi::{
        cosmos_frame_add_child, cosmos_frame_add_root, cosmos_world_frame_count,
    };

    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    assert_eq!(cosmos_world_frame_count(world.as_ptr()), 0);

    let root = cosmos_frame_add_root(world.as_mut_ptr());
    assert_eq!(
        root, 1,
        "the first root frame must be 1; 0 is reserved for the failure sentinel"
    );

    let child = cosmos_frame_add_child(world.as_mut_ptr(), root, 1.5e11, 0.0, 0.0);
    assert_eq!(child, 2);
    assert_eq!(cosmos_world_frame_count(world.as_ptr()), 2);

    // Parent-child relation: add under the child frame and the depth grows level by level.
    let grand = cosmos_frame_add_child(world.as_mut_ptr(), child, 1e9, 0.0, 0.0);
    assert_eq!(grand, 3);
    // Depth budget 7 (the full chain: universe -> **universe domain** -> galaxy -> sector ->
    // calibration point -> star -> planet -> moon).
    // `grand` is already at depth 2, so 5 more levels reach depth 7 (ids 4..=8), and one more would exceed the limit.
    let mut deepest = grand;
    for expect in 4u32..=8 {
        deepest = cosmos_frame_add_child(world.as_mut_ptr(), deepest, 1e6, 0.0, 0.0);
        assert_eq!(deepest, expect, "depth {expect} must still be addable");
    }
    assert_eq!(
        cosmos_frame_add_child(world.as_mut_ptr(), deepest, 1.0, 0.0, 0.0),
        mps_cosmos::ffi::COSMOS_FRAME_DEPTH_EXCEEDED,
        "exceeding MAX_FRAME_DEPTH (7) must return the depth error code"
    );
}

/// Invalid input goes through **status codes** rather than panics: null world, NaN offset, a frame handle from another graph.
#[test]
fn frame_abi_rejects_bad_input_with_status_codes() {
    use mps_cosmos::ffi::{
        cosmos_body_assign_frame_local, cosmos_frame_add_child, cosmos_frame_add_root,
    };
    use std::ptr;

    // null world: add_root returns 0 (the failure sentinel).
    assert_eq!(cosmos_frame_add_root(ptr::null_mut()), 0);

    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    let root = cosmos_frame_add_root(world.as_mut_ptr());
    // A NaN offset -> rejected (0).
    assert_eq!(
        cosmos_frame_add_child(world.as_mut_ptr(), root, f64::NAN, 0.0, 0.0),
        0,
        "a NaN frame origin must be rejected"
    );
    // A forged parent frame id -> a non-zero failure code.
    let bogus = cosmos_frame_add_child(world.as_mut_ptr(), 9999, 1.0, 0.0, 0.0);
    assert_eq!(bogus, mps_cosmos::ffi::COSMOS_FRAME_UNKNOWN_FRAME);

    // An in-frame NaN coordinate -> NON_FINITE.
    let sat = world.insert_body(satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 0.1));
    let handle = ((sat.into_raw_parts().0 as u64) << 32 | sat.into_raw_parts().1 as u64) + 1;
    assert_eq!(
        cosmos_body_assign_frame_local(world.as_mut_ptr(), handle, root, f64::INFINITY, 0.0, 0.0),
        mps_cosmos::ffi::COSMOS_FRAME_NON_FINITE
    );
}

/// The in-frame position channel: writes 3 x f64 and the return value distinguishes "in-frame" from "root frame".
#[test]
fn frame_local_out_distinguishes_frame_from_root_view() {
    use mps_cosmos::ffi::{
        COSMOS_FRAME_OK, cosmos_body_assign_frame_local, cosmos_body_detach_frame,
        cosmos_body_frame_id, cosmos_body_frame_local_out, cosmos_frame_add_child,
        cosmos_frame_add_root, cosmos_separation_between_bodies, cosmos_world_framed_body_count,
    };
    use mps_cosmos::world::OrbitIntegration;

    let world = CosmosWorld::new(CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt: 1.0,
        solver_iterations: 4,
        ccd_substeps: 0,
        n_body_softening_sq: 0.0,
        central_body: None,
        orbit_integration: OrbitIntegration::Verlet,
        verlet_substeps: 1,
        ..CosmosWorldConfig::default()
    });
    let mut world = CosmosWorldGuard::new(world);
    let root = cosmos_frame_add_root(world.as_mut_ptr());
    let planet = cosmos_frame_add_child(world.as_mut_ptr(), root, 1e26, 0.0, 0.0);

    let sat = world.insert_body(satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 0.1));
    let (idx, generation) = sat.into_raw_parts();
    let packed = ((idx as u64) << 32 | generation as u64) + 1;

    // Freshly inserted without a frame: `frame_local_out` writes the root-frame coordinate and returns 0.
    let mut out = [0.0f64; 3];
    assert_eq!(
        cosmos_body_frame_local_out(world.as_ptr(), packed, out.as_mut_ptr()),
        0,
        "returns 0 without a frame (it wrote the root-frame coordinate)"
    );
    assert_eq!(cosmos_body_frame_id(world.as_ptr(), packed), 0);

    // Assigned to the planet frame at 1e26, with an in-frame coordinate of 7e6.
    assert_eq!(
        cosmos_body_assign_frame_local(world.as_mut_ptr(), packed, planet, 7.0e6, 0.0, 0.0),
        COSMOS_FRAME_OK
    );
    assert_eq!(cosmos_world_framed_body_count(world.as_ptr()), 1);
    assert_eq!(cosmos_body_frame_id(world.as_ptr(), packed), planet);
    assert_eq!(
        cosmos_body_frame_local_out(world.as_ptr(), packed, out.as_mut_ptr()),
        1,
        "returns 1 with a frame (it wrote the in-frame coordinate)"
    );
    assert_eq!(
        out[0], 7.0e6,
        "the in-frame coordinate must be preserved bit for bit"
    );

    // The root-frame view has absorbed it: +7e6 at 1e26 cannot be represented in f64.
    assert_eq!(
        world.body_translation(sat).unwrap().x,
        1e26,
        "the cached root-frame view swallowed the 7e6 (the ulp at that magnitude is 2.2e10 m)"
    );

    // The offset between two framed bodies: in the same frame it is just the in-frame difference.
    let sat2 = world.insert_body(satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 0.1));
    let (i2, g2) = sat2.into_raw_parts();
    let packed2 = ((i2 as u64) << 32 | g2 as u64) + 1;
    assert_eq!(
        cosmos_body_assign_frame_local(
            world.as_mut_ptr(),
            packed2,
            planet,
            7.0e6 + 100.0,
            0.0,
            0.0
        ),
        COSMOS_FRAME_OK
    );
    let mut sep = [0.0f64; 3];
    assert_eq!(
        cosmos_separation_between_bodies(world.as_ptr(), packed2, packed, sep.as_mut_ptr()),
        COSMOS_FRAME_OK
    );
    assert_eq!(
        sep[0], 100.0,
        "in the same frame the offset is the in-frame difference"
    );

    // Across roots: a body in another tree has no common coordinate.
    let other_root = cosmos_frame_add_root(world.as_mut_ptr());
    let sat3 = world.insert_body(satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 0.1));
    let (i3, g3) = sat3.into_raw_parts();
    let packed3 = ((i3 as u64) << 32 | g3 as u64) + 1;
    assert_eq!(
        cosmos_body_assign_frame_local(world.as_mut_ptr(), packed3, other_root, 0.0, 0.0, 0.0),
        COSMOS_FRAME_OK
    );
    assert_eq!(
        cosmos_separation_between_bodies(world.as_ptr(), packed3, packed, sep.as_mut_ptr()),
        mps_cosmos::ffi::COSMOS_FRAME_DIFFERENT_ROOT,
        "different trees have no common coordinates"
    );

    // After detaching the frame scope it goes back to the root-frame path.
    assert_eq!(cosmos_body_detach_frame(world.as_mut_ptr(), packed), 1);
    assert_eq!(
        cosmos_body_detach_frame(world.as_mut_ptr(), packed),
        0,
        "detaching twice returns 0"
    );
    assert_eq!(cosmos_body_frame_id(world.as_ptr(), packed), 0);
}

// ---------------------------------------------------------------------------
// The frame-name C ABI
//
// A name is **semantics** rather than a number: it lets the host recognise a chain of frame ids as a real celestial body, and it is the only
// source of "galaxy name / sector name" in a domain archive. This group pins four things:
//
// 1. two-stage reading (ask the length first, then fetch the bytes), and **not a single byte is written when the buffer is too small**;
// 2. both `null` and the empty string mean "clear", and the two are indistinguishable after a round trip;
// 3. invalid UTF-8 is rejected rather than stuffed into a broken string;
// 4. renaming **does not affect any computation** (the state stepped before and after renaming is bit-identical).
// ---------------------------------------------------------------------------

/// Write -> read back -> clear; and pins the "never half-write" contract of the two-stage read.
#[test]
fn frame_name_roundtrips_and_clears() {
    use mps_cosmos::ffi::{
        COSMOS_FRAME_OK, COSMOS_FRAME_UNKNOWN_FRAME, cosmos_frame_add_root, cosmos_frame_name_len,
        cosmos_frame_name_out, cosmos_frame_set_name,
    };

    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    let root = cosmos_frame_add_root(world.as_mut_ptr());

    // No name set yet: length 0, and reading writes 0 bytes.
    assert_eq!(cosmos_frame_name_len(world.as_ptr(), root), 0);
    let mut buf = [0u8; 64];
    assert_eq!(
        cosmos_frame_name_out(world.as_ptr(), root, buf.as_mut_ptr(), buf.len() as u32),
        0
    );

    // A multi-byte UTF-8 name: the length counts **bytes**, not characters.
    let name = "猎户臂 0 号星域";
    assert_eq!(
        cosmos_frame_set_name(world.as_mut_ptr(), root, name.as_ptr(), name.len() as u32),
        COSMOS_FRAME_OK
    );
    let byte_len = name.len() as i64;
    assert!(byte_len > 0);
    assert_eq!(cosmos_frame_name_len(world.as_ptr(), root), byte_len);
    assert_eq!(
        cosmos_frame_name_out(world.as_ptr(), root, buf.as_mut_ptr(), buf.len() as u32),
        byte_len
    );
    assert_eq!(&buf[..byte_len as usize], name.as_bytes());

    // **Not a single byte is written when the buffer is too small**: a half-written UTF-8 sequence is harder to find than an empty buffer.
    let mut tiny = [0xAAu8; 4];
    assert_eq!(
        cosmos_frame_name_out(world.as_ptr(), root, tiny.as_mut_ptr(), 4),
        byte_len,
        "it still returns the full length so the caller can grow the buffer"
    );
    assert_eq!(
        tiny, [0xAA; 4],
        "too small means write nothing at all, never leave a half sequence"
    );

    // Both the empty string and null mean clear, and afterwards the two cannot be told apart.
    assert_eq!(
        cosmos_frame_set_name(world.as_mut_ptr(), root, name.as_ptr(), 0),
        COSMOS_FRAME_OK,
        "length 0 = clear"
    );
    assert_eq!(cosmos_frame_name_len(world.as_ptr(), root), 0);
    assert_eq!(
        cosmos_frame_set_name(world.as_mut_ptr(), root, std::ptr::null(), 0),
        COSMOS_FRAME_OK,
        "null = clear (idempotent)"
    );

    // Frame does not exist: the length function returns -1 and the setter returns UNKNOWN_FRAME.
    assert_eq!(cosmos_frame_name_len(world.as_ptr(), 9999), -1);
    assert_eq!(
        cosmos_frame_set_name(world.as_mut_ptr(), 9999, b"x".as_ptr(), 1),
        COSMOS_FRAME_UNKNOWN_FRAME
    );
}

/// A non-UTF-8 name is **rejected** (rather than stuffed into a broken string).
#[test]
fn frame_name_rejects_invalid_utf8() {
    use mps_cosmos::ffi::{
        COSMOS_FRAME_OK, cosmos_frame_add_root, cosmos_frame_name_len, cosmos_frame_set_name,
    };

    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    let root = cosmos_frame_add_root(world.as_mut_ptr());

    // 0xFF is an illegal leading byte in UTF-8.
    let bad = [0xFFu8, 0xFE];
    assert_ne!(
        cosmos_frame_set_name(world.as_mut_ptr(), root, bad.as_ptr(), bad.len() as u32),
        COSMOS_FRAME_OK
    );
    assert_eq!(
        cosmos_frame_name_len(world.as_ptr(), root),
        0,
        "a rejection leaves no half-built state"
    );

    // A legal two-byte sequence (`e-acute` = C3 A9) passes.
    let good = "é";
    assert_eq!(
        cosmos_frame_set_name(world.as_mut_ptr(), root, good.as_ptr(), good.len() as u32),
        COSMOS_FRAME_OK
    );
    assert_eq!(cosmos_frame_name_len(world.as_ptr(), root), 2);
}

/// Renaming **takes no part in any computation**: the name changes, yet the state stepped afterwards must be bit-identical.
#[test]
fn frame_name_does_not_affect_dynamics() {
    use mps_cosmos::ffi::{
        COSMOS_FRAME_OK, cosmos_body_assign_frame_local, cosmos_frame_add_child,
        cosmos_frame_add_root, cosmos_frame_set_name,
    };
    use mps_cosmos::world::OrbitIntegration;

    let build = |with_name: bool| {
        let world = CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 1.0,
            solver_iterations: 4,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            central_body: None,
            orbit_integration: OrbitIntegration::Verlet,
            verlet_substeps: 1,
            ..CosmosWorldConfig::default()
        });
        let mut world = CosmosWorldGuard::new(world);
        let root = cosmos_frame_add_root(world.as_mut_ptr());
        let planet = cosmos_frame_add_child(world.as_mut_ptr(), root, 1e26, 0.0, 0.0);
        if with_name {
            let name = "Earth";
            assert_eq!(
                cosmos_frame_set_name(world.as_mut_ptr(), planet, name.as_ptr(), name.len() as u32),
                COSMOS_FRAME_OK
            );
        }
        let sat = world.insert_body(satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 0.1));
        let (idx, generation) = sat.into_raw_parts();
        let packed = ((idx as u64) << 32 | generation as u64) + 1;
        assert_eq!(
            cosmos_body_assign_frame_local(world.as_mut_ptr(), packed, planet, 7.0e6, 0.0, 0.0),
            COSMOS_FRAME_OK
        );
        (world, sat)
    };

    let (mut named, sat_named) = build(true);
    let (mut anon, sat_anon) = build(false);
    for _ in 0..10 {
        named.step(1.0);
        anon.step(1.0);
    }
    let a = named.frames().state(sat_named).unwrap();
    let b = anon.frames().state(sat_anon).unwrap();
    assert_eq!(
        a.position().xyz().0.to_bits(),
        b.position().xyz().0.to_bits(),
        "renaming must not change the dynamics (x)"
    );
    assert_eq!(
        a.velocity.y.to_bits(),
        b.velocity.y.to_bits(),
        "renaming must not change the dynamics (v_y)"
    );
}

/// The C ABI surface of the built-in celestial catalogue.
///
/// It covers five new entry points, focusing on two conventions that are **easy to get silently wrong**:
///
/// 1. **Frame handles are 1-based** (`0` = none), consistent with `cosmos_frame_set_name`;
/// 2. **the `position` of a framed gravity source is an in-frame coordinate**, and the root-frame position must go through
///    `cosmos_world_celestial_root_position`。
mod astronomy_catalogue {
    use mps_cosmos::ffi::{
        cosmos_frame_by_name, cosmos_world_build_exoplanets, cosmos_world_build_nearby_stars,
        cosmos_world_celestial_count, cosmos_world_celestial_root_position,
        cosmos_world_register_exoplanet_gravity, cosmos_world_register_stellar_gravity,
    };
    use mps_cosmos::galaxy::MILKY_WAY_NAME;
    use rapier3d::prelude::Vector;

    use super::CosmosWorldGuard;
    use crate::cosmos_fixtures::world;

    #[test]
    fn catalogue_entries_build_and_register() {
        let w = world();
        let mut w = CosmosWorldGuard::new(w);
        let p = w.as_mut_ptr();

        // galaxy = 0 -> build a Universe -> Domain -> Galaxy skeleton yourself.
        let stars = cosmos_world_build_nearby_stars(p, 0);
        assert_eq!(stars, 30, "the whole catalogue becomes Star frames");

        // Look up a frame by name: FFI handles are 1-based.
        let name = "Proxima Centauri";
        let frame = cosmos_frame_by_name(p, name.as_ptr(), name.len() as u32);
        assert!(frame > 0, "Proxima must be found by name");
        // The frame graph is 0-based internally, and name lookup returns (index + 1).
        assert_eq!(
            w.frames()
                .graph()
                .frame_by_name(name)
                .map(|f| f.index() + 1),
            Some(frame),
            "the FFI handle is 1-based, matching cosmos_frame_set_name"
        );
        // Neither an empty name nor an unknown name counts as a hit.
        assert_eq!(cosmos_frame_by_name(p, name.as_ptr(), 0), 0);
        let missing = "Nibiru";
        assert_eq!(
            cosmos_frame_by_name(p, missing.as_ptr(), missing.len() as u32),
            0
        );

        // All registered / only the nearest 1 registered.
        assert_eq!(cosmos_world_register_stellar_gravity(p, 0), 30);
        assert_eq!(cosmos_world_register_stellar_gravity(p, 1), 1);

        // Exoplanet frame + gravity source.
        assert_eq!(cosmos_world_build_exoplanets(p), 11);
        assert_eq!(cosmos_world_register_exoplanet_gravity(p), 11);

        let count = cosmos_world_celestial_count(p);
        assert_eq!(
            count,
            30 + 1 + 11,
            "30 stars + 1 nearest again + 11 planets"
        );
    }

    /// `cosmos_world_celestial_root_position` gives the **root-frame** coordinate.
    ///
    /// The `position` of a framed source is an in-frame coordinate (0 here), so reading it directly can only give 0 -- that is the wrong
    /// interpretation. This assertion pins "you must go through this entry point to convert".
    #[test]
    fn celestial_root_position_converts_frame_local_to_root() {
        let w = world();
        let mut w = CosmosWorldGuard::new(w);
        let p = w.as_mut_ptr();
        cosmos_world_build_nearby_stars(p, 0);
        cosmos_world_register_stellar_gravity(p, 0);
        let count = cosmos_world_celestial_count(p);
        assert_eq!(count, 30);

        // Every in-frame position is 0 (the star sits at the origin of its own frame).
        assert!(
            w.celestials().iter().all(|c| c.position == Vector::ZERO),
            "framed sources store frame-local coordinates; a star sits at its own origin"
        );

        let mut saw_far = false;
        for i in 0..count {
            let mut out = [0.0f64; 3];
            assert_eq!(
                cosmos_world_celestial_root_position(p, i, out.as_mut_ptr()),
                0,
                "index {i} must convert"
            );
            let len = (out[0] * out[0] + out[1] * out[1] + out[2] * out[2]).sqrt();
            assert!(len.is_finite(), "index {i}: root position must be finite");
            if len > 1.0e15 {
                saw_far = true;
            }
        }
        assert!(
            saw_far,
            "catalogued stars are light-years from the origin in root coordinates"
        );

        // Out of bounds must fail (return non-zero) rather than write garbage.
        let mut out = [0.0f64; 3];
        assert_ne!(
            cosmos_world_celestial_root_position(p, count, out.as_mut_ptr()),
            0,
            "out-of-range index must be rejected"
        );
    }

    /// The `galaxy` argument is 1-based: passing a real frame id reuses that frame instead of creating a second Milky Way.
    #[test]
    fn galaxy_argument_is_one_based_and_reused() {
        let w = world();
        let mut w = CosmosWorldGuard::new(w);
        let p = w.as_mut_ptr();
        // Build it once first (the self-built skeleton) to obtain a galaxy frame.
        assert_eq!(cosmos_world_build_nearby_stars(p, 0), 30);
        let galaxy_frame = w
            .frames()
            .graph()
            .frame_by_name(MILKY_WAY_NAME)
            .expect("the skeleton names its galaxy");
        let handle = u64::from(galaxy_frame.index()) + 1;
        let before = w.frames().graph().len();

        // Reuse: the frame count only grows with new sectors under the existing Galaxy, no extra Universe/Domain/Galaxy.
        assert_eq!(cosmos_world_build_nearby_stars(p, handle), 30);
        let galax = w
            .frames()
            .graph()
            .ids()
            .filter(|id| {
                w.frames().graph().frame(*id).and_then(|f| f.name()) == Some(MILKY_WAY_NAME)
            })
            .count();
        assert_eq!(
            galax, 1,
            "galaxy=handle must reuse, not create a second one"
        );
        assert!(w.frames().graph().len() > before, "frames were appended");
    }
}

// ---------------------------------------------------------------------------
// Frame-handle decoding and ABI version
// ---------------------------------------------------------------------------

/// `0` is the ABI's "no frame" encoding, while real frames are `index + 1`.
///
/// It used to decode to frame index 0 — the root — so a host that passed `0` by
/// accident silently operated on the root frame instead of getting an error. It
/// must now fall into the function's own "unknown frame" path (`-2` for
/// `cosmos_frame_level`), with the error slot naming the real cause.
#[test]
fn frame_handle_zero_does_not_address_the_root() {
    use mps_cosmos::ffi::cosmos_frame_level;
    use mps_cosmos::frames::FrameLevel;

    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    let root = world
        .frames_mut()
        .graph_mut()
        .add_root_leveled(FrameLevel::Universe);
    assert_eq!(root.index(), 0, "precondition: the root is frame index 0");

    mps_formula::error::clear_error();
    assert!(
        cosmos_frame_level(world.as_ptr(), 1) >= 0,
        "frame handle 1 must resolve to the root and report its level"
    );

    mps_formula::error::clear_error();
    assert_eq!(
        cosmos_frame_level(world.as_ptr(), 0),
        -2,
        "handle 0 must not be decoded as frame 0"
    );
    assert_eq!(
        mps_formula::error::error_code(),
        mps_cosmos::error::ERR_INVALID_ARGUMENT,
        "the rejection must be explained through the error slot"
    );
}

/// The ABI version must be queryable from the library itself (a host that links
/// only `cosmos` cannot read `mps-ffm`'s probe constant).
#[test]
fn abi_version_is_reported_and_non_zero() {
    let version = mps_cosmos::ffi::cosmos_abi_version();
    assert_ne!(version, 0, "0 would be indistinguishable from a failure");
    assert_eq!(version, mps_cosmos::ffi::COSMOS_ABI_VERSION);
}

// -- world snapshot: refuse the inexpressible, round trip the nameable --------

/// A host-built celestial body: it is in neither the solar-system table nor the
/// stellar / exoplanet tables, so no archive can name it.
static HOST_BODY: mps_formula::celestial_data::CelestialBody =
    mps_formula::celestial_data::CelestialBody {
        name: "host-built",
        gm: 3.986_004_418e14,
        equatorial_radius: 6.3781e6,
        flattening: 0.0,
        rotation_rate: 0.0,
        j2: 0.0,
        j3: 0.0,
        j4: 0.0,
        j5: 0.0,
        j6: 0.0,
        max_degree: 0,
        c_coeffs: &[],
        s_coeffs: &[],
        ref_radius: 6.3781e6,
        surface_density: 0.0,
        scale_height: 0.0,
        solar_pressure_constant: 0.0,
    };

/// An isolated temporary directory under `target/` (writable even where the
/// system temp directory is not).
fn snapshot_root(tag: &str) -> std::path::PathBuf {
    use std::sync::atomic::{AtomicU32, Ordering};
    static SEQ: AtomicU32 = AtomicU32::new(0);
    let n = SEQ.fetch_add(1, Ordering::Relaxed);
    let dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../target/world_snapshot_tests")
        .join(format!("{}_{}_{}", std::process::id(), tag, n));
    let _ = std::fs::remove_dir_all(&dir);
    dir
}

/// FNV-1a 64 -- the world/domain archive checksum. Reimplemented so these tests
/// can hand-build an old archive by patching bytes and re-stamping the checksum.
fn archive_checksum(bytes: &[u8]) -> u64 {
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    for b in bytes {
        hash ^= *b as u64;
        hash = hash.wrapping_mul(0x0000_0100_0000_01B3);
    }
    hash
}

/// `cosmos_world_save` must **refuse** a world the format cannot express.
///
/// The old encoder stamped an illegal kind byte `0xFF` for a source with no
/// stable identity: the save returned success and the file could never be read
/// back. Saving must fail instead -- a refused save loses nothing but this tick,
/// while an unreadable file loses the whole world.
#[test]
fn world_save_refuses_an_unnameable_celestial_source() {
    use mps_cosmos::ffi::{COSMOS_FRAME_WORLD_UNREPRESENTABLE, cosmos_world_save};
    use mps_cosmos::gravity::CelestialSource;
    use mps_formula::error::{ERR_OK, clear_error, error_code};

    let root = snapshot_root("save_unnameable_source");
    let path = root.join("w.mpsworld");
    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    world.add_celestial(CelestialSource::new(&HOST_BODY, 0));

    clear_error();
    let text = path.to_str().expect("utf-8 path");
    let rc = cosmos_world_save(world.as_ptr(), text.as_ptr(), text.len() as u32);

    assert_eq!(
        rc, COSMOS_FRAME_WORLD_UNREPRESENTABLE,
        "saving a world with an unnameable source must be refused, not written"
    );
    assert_ne!(
        error_code(),
        ERR_OK,
        "the reason must reach the thread-local error slot"
    );
    assert!(
        !path.is_file(),
        "a refused save must not leave a file behind: it could never be read back"
    );
    let _ = std::fs::remove_dir_all(&root);
}

/// The same rule for `set_central_body(Some(&HOST_BODY))`: a central body that is
/// not in a static table has no v6 identity, so the archive cannot carry it.
#[test]
fn world_save_refuses_an_unnameable_central_body() {
    use mps_cosmos::ffi::{COSMOS_FRAME_WORLD_UNREPRESENTABLE, cosmos_world_save};
    use mps_formula::error::{ERR_OK, clear_error, error_code};

    let root = snapshot_root("save_unnameable_central");
    let path = root.join("w.mpsworld");
    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    world.set_central_body(Some(&HOST_BODY));

    clear_error();
    let text = path.to_str().expect("utf-8 path");
    let rc = cosmos_world_save(world.as_ptr(), text.as_ptr(), text.len() as u32);

    assert_eq!(rc, COSMOS_FRAME_WORLD_UNREPRESENTABLE);
    assert_ne!(error_code(), ERR_OK);
    assert!(!path.is_file(), "nothing may be written for a refused save");
    let _ = std::fs::remove_dir_all(&root);
}

/// A nameable source round trips: a nearby star as centre + gravity source.
///
/// This is the case the v6 identity (kind + name) exists for: a bare solar-system
/// id cannot name a nearby star, so before v6 this world could be saved but never
/// loaded.
#[test]
fn world_roundtrip_keeps_a_named_celestial_identity() {
    use mps_cosmos::ffi::{cosmos_world_load, cosmos_world_save};
    use mps_cosmos::gravity::CelestialSource;
    use mps_formula::error::{ERR_OK, clear_error, error_code};

    let star =
        mps_formula::stellar_bodies::stellar_body_at(0).expect("the stellar table is never empty");

    let root = snapshot_root("world_named_celestial");
    let path = root.join("w.mpsworld");
    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    world.set_central_body(Some(star));
    world.add_celestial(CelestialSource::new(star, 0));

    clear_error();
    let text = path.to_str().expect("utf-8 path");
    let rc = cosmos_world_save(world.as_ptr(), text.as_ptr(), text.len() as u32);
    assert_eq!(rc, 0, "a nameable world must save (rc={rc})");
    assert_eq!(error_code(), ERR_OK);

    let restored = empty_world();
    let mut restored = CosmosWorldGuard::new(restored);
    let rc = cosmos_world_load(restored.as_mut_ptr(), text.as_ptr(), text.len() as u32);
    assert_eq!(rc, 0, "the archive must load back (rc={rc})");
    assert_eq!(error_code(), ERR_OK);

    assert_eq!(
        restored.central_body().map(|b| b.name),
        Some(star.name),
        "the central body identity must survive: a bare id cannot name a nearby star"
    );
    assert_eq!(
        restored.celestials().len(),
        1,
        "the source table must survive"
    );
    assert_eq!(
        restored.celestials()[0].body.name,
        star.name,
        "the gravity source identity must survive"
    );
    let _ = std::fs::remove_dir_all(&root);
}

/// `cosmos_domain_restore_out` must expose `angular_velocity_lost`.
///
/// The older `cosmos_domain_restore` has no out parameter, so a host using it
/// cannot tell "these bodies never spun" from "the archive could not say".
#[test]
fn domain_restore_out_exposes_angular_velocity_loss() {
    use mps_cosmos::domain::{DomainIndex, DomainLattice};
    use mps_cosmos::domain_store::DomainStore;
    use mps_cosmos::ffi::{CosmosDomainRestoreReport, cosmos_domain_restore_out};
    use mps_cosmos::frames::FrameLevel;
    use mps_cosmos::offset::Position;

    let root = snapshot_root("restore_out");
    let store = DomainStore::new(&root);
    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    let universe = world
        .frames_mut()
        .graph_mut()
        .add_root_leveled(FrameLevel::Universe);
    let domain = world
        .frames_mut()
        .graph_mut()
        .add_domain(
            universe,
            DomainLattice::default_domain(),
            DomainIndex::new(7, 7, 7),
        )
        .expect("domain frame");
    let spin = Vector::new(0.11, -0.23, 0.37);
    let b = satellite_builder(900.0, Vector::ZERO, Vector::new(0.0, 7450.0, 0.0), 1.0).angvel(spin);
    let h = world.insert_body(b);
    world
        .assign_frame_local(h, domain, Position::new(7.0e6, 0.0, 0.0))
        .expect("assign frame-local position");
    world.domain_register(domain).expect("register domain");

    let archive = world.build_domain_archive(domain).expect("build archive");
    let v5 = root.join("v5.mpsdom");
    store.save_archive_to(&v5, &archive).expect("save v5");

    // Hand-built v4 archive: same bytes with the angular-velocity tail removed.
    // With no spinning body left the tail is exactly `[present = 1][count = 0]`.
    let mut zeroed = archive.clone();
    for body in &mut zeroed.bodies {
        body.angular_velocity = Vector::ZERO;
    }
    let zero = root.join("zero.mpsdom");
    store.save_archive_to(&zero, &zeroed).expect("save zeroed");
    let bytes = std::fs::read(&zero).expect("read zeroed archive");
    // Both tail sections are two bytes each with no entries (class since v7, angvel since v5).
    let mut v4 = bytes[..bytes.len() - 4].to_vec();
    v4[4..6].copy_from_slice(&4u16.to_le_bytes());
    let sum = archive_checksum(&v4[15..]);
    v4[7..15].copy_from_slice(&sum.to_le_bytes());
    let v4_path = root.join("v4.mpsdom");
    std::fs::write(&v4_path, &v4).expect("write v4");

    // The ABI encodes "no frame" as 0 and real frames as `index + 1`.
    let frame_arg = domain.index() + 1;

    let text = v5.to_str().expect("utf-8 path");
    let mut report = CosmosDomainRestoreReport::default();
    let rc = cosmos_domain_restore_out(
        world.as_mut_ptr(),
        frame_arg,
        text.as_ptr(),
        text.len() as u32,
        &mut report,
    );
    assert_eq!(rc, 0, "v5 restore must succeed");
    assert_eq!(
        report.angular_velocity_lost, 0,
        "a v5 archive carries the angular-velocity section"
    );
    assert_eq!(
        world.bodies().get(h).unwrap().angvel(),
        spin,
        "the spin must come back from a v5 archive"
    );

    let text = v4_path.to_str().expect("utf-8 path");
    let mut report = CosmosDomainRestoreReport::default();
    let rc = cosmos_domain_restore_out(
        world.as_mut_ptr(),
        frame_arg,
        text.as_ptr(),
        text.len() as u32,
        &mut report,
    );
    assert_eq!(rc, 0, "v4 archives stay readable");
    assert_eq!(
        report.angular_velocity_lost, 1,
        "a v4 archive has no angular-velocity section and the report must say so"
    );
    assert_eq!(
        world.bodies().get(h).unwrap().angvel(),
        Vector::ZERO,
        "the compatibility default is zero"
    );
    let _ = std::fs::remove_dir_all(&root);
}

/// `cosmos_world_insert_body*` must fail with `0`, as documented.
///
/// It used to return `u64::MAX`, so a host that checked `handle != 0` (the
/// documented contract, and what `pack_handle`'s `+1` guarantees) saw a *success*
/// value for a failed insert and then fed a bogus handle to the rest of the ABI.
/// The builder is consumed by the call either way, which is what makes the
/// null-world path a leak unless the callee frees it.
#[test]
fn insert_body_reports_zero_on_failure() {
    use mps_cosmos::ffi::{
        cosmos_builder_destroy, cosmos_satellite_builder, cosmos_world_insert_body,
        cosmos_world_insert_body_as_gravity_source,
    };
    use mps_formula::error::{ERR_INVALID_ARGUMENT, clear_error, error_code};
    use std::ptr;

    let b = cosmos_satellite_builder(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    assert!(!b.is_null());
    assert_eq!(
        cosmos_world_insert_body(ptr::null_mut(), b),
        0,
        "a null world must report the documented failure value 0"
    );
    clear_error();
    cosmos_builder_destroy(b);
    assert_eq!(
        error_code(),
        ERR_INVALID_ARGUMENT,
        "the failed insert consumed and retired its builder"
    );
    let rebuilt = cosmos_satellite_builder(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    assert_ne!(rebuilt, b, "a consumed shell must never be reused");
    cosmos_builder_destroy(rebuilt);

    let b = cosmos_satellite_builder(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    assert_eq!(
        cosmos_world_insert_body_as_gravity_source(ptr::null_mut(), b, 1.0e3),
        0,
        "the gravity-source variant uses the same failure value"
    );

    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    assert_eq!(
        cosmos_world_insert_body(world.as_mut_ptr(), ptr::null_mut()),
        0,
        "a null builder is a failure, not a silent success"
    );
    assert_eq!(world.bodies().len(), 0, "no body may be created");
}

// ---------------------------------------------------------------------------------------
// Belts and star systems (additive exports; see `mps_cosmos::belt` and
// `mps_cosmos::star_system`). The point of these tests is that the C shape and the Rust
// shape agree: the same description must derive the same bodies, and the frame the host is
// told to attach a planet to must be the frame the builder would have produced.
// ---------------------------------------------------------------------------------------

/// Solar gravitational parameter, used by the star-system fixtures.
const MU_SOLAR: f64 = 1.327_124_400_18e20;

/// A plausible main-belt description in frame `parent`.
fn belt_spec(parent: u32) -> CosmosBeltSpec {
    CosmosBeltSpec {
        parent,
        mu: 1.327_124_400_18e20,
        semi_major_axis_min: 3.1e11,
        semi_major_axis_max: 4.9e11,
        eccentricity_min: 0.0,
        eccentricity_max: 0.2,
        inclination_min: 0.0,
        inclination_max: 0.3,
        phase_min: 0.0,
        phase_max: std::f64::consts::TAU,
        radius_min: 100.0,
        radius_max: 50_000.0,
        count: 1_000_000,
        seed: 0x00C0_FFEE_1234_5678,
    }
}

/// One star of a two-star system, written the way a host would.
fn star_spec(mass_kg: f64, phase_rad: f64) -> CosmosStarSpec {
    CosmosStarSpec {
        mass_kg,
        semi_major_axis_m: 1.0e11,
        eccentricity: 0.0,
        inclination_rad: 0.0,
        raan_rad: 0.0,
        argument_of_periapsis_rad: 0.0,
        phase_rad,
    }
}

/// The belt exports derive the same body twice and reject what cannot mean anything.
#[test]
fn belt_exports_round_trip_and_validate() {
    let spec = belt_spec(1);
    assert_eq!(
        cosmos_belt_validate(&spec),
        ERR_OK,
        "a valid description must validate"
    );

    // Same index, same bits - the property the whole module rests on.
    let mut first = std::mem::MaybeUninit::<CosmosBeltParticle>::uninit();
    let mut again = std::mem::MaybeUninit::<CosmosBeltParticle>::uninit();
    assert_eq!(cosmos_belt_particle(&spec, 7, first.as_mut_ptr()), ERR_OK);
    assert_eq!(cosmos_belt_particle(&spec, 7, again.as_mut_ptr()), ERR_OK);
    // SAFETY: both calls reported success, so both structs are initialised.
    let (first, again) = unsafe { (first.assume_init(), again.assume_init()) };
    assert_eq!(first.x.to_bits(), again.x.to_bits());
    assert_eq!(first.y.to_bits(), again.y.to_bits());
    assert_eq!(first.z.to_bits(), again.z.to_bits());
    assert_eq!(
        first.frame, spec.parent,
        "the particle is in the belt's frame"
    );

    // An empty belt is not usable, and that is reported before anything is derived.
    let mut empty = spec;
    empty.count = 0;
    assert_eq!(cosmos_belt_validate(&empty), COSMOS_SPEC_INVALID);

    // A null output is a null-pointer error, not a silent success.
    assert_eq!(
        cosmos_belt_particle(&spec, 0, std::ptr::null_mut()),
        ERR_NULL_POINTER
    );
}

/// A near-field query in a frame that is not the belt's parent is an error: coordinates from
/// different frames are not the same kind of value.
#[test]
fn belt_near_query_refuses_a_foreign_frame() {
    let spec = belt_spec(1);
    let mut written = 0u32;
    let mut out = [CosmosBeltParticle {
        frame: 0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
        radius_m: 0.0,
    }; 8];
    let code = cosmos_belt_particles_near(
        &spec,
        2, // not the parent
        0.0,
        0.0,
        0.0,
        1.0e9,
        16,
        out.as_mut_ptr(),
        out.len() as u32,
        &mut written,
    );
    assert_eq!(code, COSMOS_SPEC_FOREIGN_FRAME);
    assert_eq!(written, 0, "nothing may be reported as written on failure");
}

/// Building a star system creates levels 4 and 5, and the star position the host is given is
/// exactly the origin the S-type planet frame ends up with.
#[test]
fn star_system_build_agrees_with_the_star_position_export() {
    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    let galaxy = cosmos_frame_add_root(world.as_mut_ptr());
    assert_ne!(galaxy, 0, "a root frame must be created");
    // The root is level 0; a barycentre must hang from a galaxy, so demote by building a
    // galaxy under the root and using that.
    let galaxy_child = cosmos_frame_add_child_leveled(world.as_mut_ptr(), galaxy, 0.0, 0.0, 0.0, 2);
    assert_ne!(galaxy_child, 0);

    let stars = [
        star_spec(1.989e30, 0.0),
        star_spec(1.989e30, std::f64::consts::PI),
    ];
    let mut barycenter = 0u32;
    let mut system = 0u32;
    let code = cosmos_star_system_build(
        world.as_mut_ptr(),
        galaxy_child,
        MU_SOLAR,
        stars.as_ptr(),
        stars.len() as u32,
        &mut barycenter,
        &mut system,
    );
    assert_eq!(code, ERR_OK, "the system must build");
    assert_eq!(cosmos_frame_level(world.as_ptr(), barycenter), 4);
    assert_eq!(cosmos_frame_level(world.as_ptr(), system), 5);

    // The star anchor the host can query, and the S-type planet built on it, must agree.
    let mut anchor = CosmosStarAnchor {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };
    assert_eq!(
        cosmos_star_system_star_position(
            MU_SOLAR,
            stars.as_ptr(),
            stars.len() as u32,
            0,
            &mut anchor,
        ),
        ERR_OK
    );
    assert!(
        (anchor.x - 1.0e11).abs() < 10.0,
        "the star must sit on its own orbit radius, got {:e}",
        anchor.x
    );

    let mut planet = 0u32;
    assert_eq!(
        cosmos_star_system_attach_planet(
            world.as_mut_ptr(),
            system,
            anchor.x,
            anchor.y,
            anchor.z,
            &mut planet
        ),
        ERR_OK
    );
    assert_eq!(cosmos_frame_level(world.as_ptr(), planet), 6);

    // A P-type planet attaches at the barycentre.
    let mut p_type = 0u32;
    assert_eq!(
        cosmos_star_system_attach_planet(world.as_mut_ptr(), system, 0.0, 0.0, 0.0, &mut p_type),
        ERR_OK
    );
    assert_ne!(p_type, planet);
}

/// A system without stars is refused before any frame is created.
#[test]
fn star_system_rejects_an_empty_star_list() {
    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    let root = cosmos_frame_add_root(world.as_mut_ptr());
    let mut barycenter = 0u32;
    let mut system = 0u32;
    assert_eq!(
        cosmos_star_system_build(
            world.as_mut_ptr(),
            root,
            MU_SOLAR,
            std::ptr::null(),
            0,
            &mut barycenter,
            &mut system,
        ),
        COSMOS_SPEC_INVALID
    );
    assert_eq!(barycenter, 0);
    assert_eq!(system, 0);
}

/// An exact anchor put in through the C ABI comes back out unchanged, and a frame without one
/// reports zero bytes rather than an error.
#[test]
fn exact_anchor_round_trips_through_the_c_abi() {
    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    let root = cosmos_frame_add_root(world.as_mut_ptr());

    // 1e21 m + 123456.789 m, encoded the way the archive encodes it.
    let anchor = mps_cosmos::storage::StoredCoord::Galaxy([
        mps_cosmos::storage::GalaxyDecimal::parse_metres("1000000000000000123456.789")
            .expect("valid decimal"),
        mps_cosmos::storage::GalaxyDecimal::from_micros(0),
        mps_cosmos::storage::GalaxyDecimal::from_micros(0),
    ]);
    let mut encoded = Vec::new();
    anchor.encode(&mut encoded);
    assert_eq!(
        cosmos_frame_set_exact_anchor(
            world.as_mut_ptr(),
            root,
            encoded.as_ptr(),
            encoded.len() as u32
        ),
        ERR_OK
    );

    let mut written = 0u32;
    let mut out = [0u8; 64];
    assert_eq!(
        cosmos_frame_exact_anchor_out(
            world.as_ptr(),
            root,
            out.as_mut_ptr(),
            out.len() as u32,
            &mut written
        ),
        ERR_OK
    );
    assert_eq!(written as usize, encoded.len());
    assert_eq!(
        &out[..written as usize],
        &encoded[..],
        "the anchor must come back byte for byte"
    );

    // A frame with no anchor is not an error; it simply reports nothing.
    let other = cosmos_frame_add_root(world.as_mut_ptr());
    let mut none_written = 1u32;
    assert_eq!(
        cosmos_frame_exact_anchor_out(
            world.as_ptr(),
            other,
            out.as_mut_ptr(),
            out.len() as u32,
            &mut none_written
        ),
        ERR_OK
    );
    assert_eq!(none_written, 0);

    // A capacity that cannot hold it is reported instead of a partial write.
    let mut written = 0u32;
    assert_eq!(
        cosmos_frame_exact_anchor_out(world.as_ptr(), root, out.as_mut_ptr(), 2, &mut written),
        COSMOS_SPEC_TRUNCATED
    );
}

/// A declared class set through the ABI reads back through the ABI, and an undeclared body
/// answers 0 rather than a made-up class.
#[test]
fn body_class_round_trips_through_the_c_abi() {
    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    let galaxy = cosmos_frame_add_root(world.as_mut_ptr());
    let mut b = satellite_builder(900.0, Vector::ZERO, Vector::ZERO, 1.0);
    b = b.gravity_scale(0.0);
    let body = world.insert_body(b);
    let packed = {
        // The same packing the snapshot exports use: (idx << 32) | generation, plus one.
        let (idx, generation) = rapier3d::prelude::RigidBodyHandle::into_raw_parts(body);
        (((idx as u64) << 32) | (generation as u64)).wrapping_add(1)
    };

    // Declare an S-type planet around star 1 of the galaxy frame.
    assert_eq!(
        cosmos_body_set_class(world.as_mut_ptr(), packed, 2, galaxy, 1),
        ERR_OK
    );
    let mut tag = 0u32;
    let mut frame = 0u32;
    let mut star = -1i32;
    assert_eq!(
        cosmos_body_class_out(world.as_ptr(), packed, &mut tag, &mut frame, &mut star),
        1,
        "a declared body reports 1"
    );
    assert_eq!(tag, 2);
    assert_eq!(frame, galaxy);
    assert_eq!(star, 1);

    // An undeclared body reports 0 and leaves the outs alone.
    let other = {
        let mut b = satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 1.0);
        b = b.gravity_scale(0.0);
        let h = world.insert_body(b);
        let (idx, generation) = rapier3d::prelude::RigidBodyHandle::into_raw_parts(h);
        (((idx as u64) << 32) | (generation as u64)).wrapping_add(1)
    };
    let mut tag2 = 99u32;
    let mut frame2 = 99u32;
    let mut star2 = 99i32;
    assert_eq!(
        cosmos_body_class_out(world.as_ptr(), other, &mut tag2, &mut frame2, &mut star2),
        0
    );
    assert_eq!(tag2, 99, "an absent class must not touch the outputs");

    // An unknown tag is rejected instead of being mapped to something plausible.
    assert_eq!(
        cosmos_body_set_class(world.as_mut_ptr(), packed, 9, galaxy, 0),
        ERR_INVALID_ARGUMENT
    );
}

// ===========================================================================
// Arena `AddForce` on a framed body
// ===========================================================================

/// A body living in a frame must consume the arena `AddForce` command exactly like a body in the
/// root frame.
///
/// The framed path (`advance_framed_bodies`) reads only `arena_cmd_torques`, so an `AddForce` (and
/// the force half of `AddForceAtPoint`) targeted at an in-frame body was drained, cached, and then
/// never applied: the body silently ignored the command while the same body in the root frame
/// accelerated. Both halves are written by the same drain, so the only correct fix is for both
/// paths to consume them the same way.
#[test]
fn arena_add_force_moves_a_framed_body_like_a_root_body() {
    use mps_cosmos::offset::Position;

    let mut world = empty_world();
    let frame = world.frames_mut().graph_mut().add_root();
    let root_body = world.insert_body(satellite_builder(
        2.0,
        Vector::new(1.0e6, 0.0, 0.0),
        Vector::ZERO,
        0.1,
    ));
    let framed_body = world.insert_body(satellite_builder(
        2.0,
        Vector::new(1.0e6, 0.0, 0.0),
        Vector::ZERO,
        0.1,
    ));
    world
        .assign_frame_local(framed_body, frame, Position::new(1.0e6, 0.0, 0.0))
        .expect("a body can live in the root frame");

    assert!(world.create_shared_arena(64, 64), "arena create");
    let base = arena_mut(world.shared_arena_address());
    let (force_x, dt) = (10.0_f64, 0.5_f64);
    unsafe {
        let cmd_ring_base = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
        // The same command for both bodies (arena indices 0 and 1, i.e. insertion order).
        write_command(base, cmd_ring_base, 0, 0, 0, [force_x, 0.0, 0.0]);
        write_command(base, cmd_ring_base, 1, 0, 1, [force_x, 0.0, 0.0]);
        (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(2);
    }

    world.step(dt);

    let root_pos = world.body_translation(root_body).expect("root body");
    let root_vel = world.body_linvel(root_body).expect("root body");
    let framed_pos = world.body_translation(framed_body).expect("framed body");
    let framed_vel = world.body_linvel(framed_body).expect("framed body");

    // Semi-implicit Euler correction, F/m * dt on the velocity and F/m * dt^2 / 2 on the position.
    let accel = force_x / 2.0;
    assert!(
        (root_vel.x - accel * dt).abs() < 1e-9,
        "the root body must take the command force: {:?}",
        root_vel
    );
    assert!(
        (framed_vel.x - accel * dt).abs() < 1e-9,
        "the framed body must take the same command force: {:?}",
        framed_vel
    );
    let expected = 1.0e6 + accel * 0.5 * dt * dt;
    assert!(
        (framed_pos.x - expected).abs() < 1e-6,
        "the framed body must also *move*: expected x ≈ {expected}, got {:?}",
        framed_pos
    );
    // Same force, same mass, same dt -> the same state on both paths.
    assert!((root_vel.x - framed_vel.x).abs() < 1e-9);
    assert!((root_pos.x - framed_pos.x).abs() < 1e-6);
    assert_eq!(root_vel.y, framed_vel.y);
    assert_eq!(root_vel.z, framed_vel.z);
}

/// The additive planet-override entry: every code round-trips, every refusal names
/// its error code, and a refused write leaves the setting untouched.
///
/// The entry is the C surface of `CosmosWorld::set_atmosphere_model`; what the
/// override then *does* to the drag is proved on both engine paths by
/// `cosmos::perturbation::world_atmosphere_override_reaches_both_paths_and_unset_is_bit_identical`.
/// Here only the ABI contract is at stake: `1`/`0` with a code in the error slot,
/// and "not one of the five codes" being a refusal rather than a silent Earth.
#[test]
fn atmosphere_model_override_validates_its_codes_and_round_trips() {
    use mps_cosmos::ffi::{
        COSMOS_ATMOSPHERE_EARTH, COSMOS_ATMOSPHERE_INFER, COSMOS_ATMOSPHERE_JUPITER,
        COSMOS_ATMOSPHERE_MARS, COSMOS_ATMOSPHERE_TITAN, cosmos_world_atmosphere_model,
        cosmos_world_set_atmosphere_model,
    };
    use mps_formula::error::{ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, clear_error, error_code};

    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    // A world that never set one infers the planet from the central body.
    clear_error();
    assert_eq!(
        cosmos_world_atmosphere_model(world.as_ptr()),
        COSMOS_ATMOSPHERE_INFER,
        "an untouched world must report the inference"
    );
    assert_eq!(error_code(), ERR_OK);

    // A null world is a null pointer, on both entries.
    assert_eq!(
        cosmos_world_set_atmosphere_model(std::ptr::null_mut(), COSMOS_ATMOSPHERE_MARS),
        0
    );
    assert_eq!(error_code(), ERR_NULL_POINTER);
    assert_eq!(
        cosmos_world_atmosphere_model(std::ptr::null()),
        COSMOS_ATMOSPHERE_INFER
    );
    assert_eq!(error_code(), ERR_NULL_POINTER);

    // An unknown code is refused and the setting does not move.
    for code in [-9, 4, 99, i32::MAX] {
        assert_eq!(
            cosmos_world_set_atmosphere_model(world.as_mut_ptr(), code),
            0,
            "code {code} must be refused"
        );
        assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(
            cosmos_world_atmosphere_model(world.as_ptr()),
            COSMOS_ATMOSPHERE_INFER,
            "a refused write must not land"
        );
    }

    // Every legal code round-trips, including the inference code as a clear.
    for code in [
        COSMOS_ATMOSPHERE_EARTH,
        COSMOS_ATMOSPHERE_MARS,
        COSMOS_ATMOSPHERE_TITAN,
        COSMOS_ATMOSPHERE_JUPITER,
        COSMOS_ATMOSPHERE_INFER,
    ] {
        assert_eq!(
            cosmos_world_set_atmosphere_model(world.as_mut_ptr(), code),
            1,
            "code {code} must be accepted"
        );
        assert_eq!(error_code(), ERR_OK);
        assert_eq!(cosmos_world_atmosphere_model(world.as_ptr()), code);
    }
}

/// `cosmos_apply_body_burn` writes the spent mass and a positive x velocity,
/// and a zero direction is refused without touching the mass.
#[test]
fn apply_body_burn_writes_mass_and_rejects_a_zero_direction() {
    use mps_cosmos::ffi::{cosmos_apply_body_burn, cosmos_body_linvel_out};
    use mps_formula::error::{ERR_INVALID_ARGUMENT, ERR_OK, error_code};
    use mps_formula::ffi::Vec3;

    let world = empty_world();
    let mut world = CosmosWorldGuard::new(world);
    let body = world.insert_body(satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 0.1));
    let packed = {
        let (idx, generation) = rapier3d::prelude::RigidBodyHandle::into_raw_parts(body);
        (((idx as u64) << 32) | (generation as u64)).wrapping_add(1)
    };

    let mut out_mass = 0.0_f64;
    assert_eq!(
        cosmos_apply_body_burn(
            world.as_mut_ptr(),
            packed,
            200.0,
            300.0,
            10.0,
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            2.0,
            &mut out_mass,
        ),
        ERR_OK
    );
    assert_eq!(error_code(), ERR_OK);
    assert!((out_mass - 980.0).abs() < 1e-9, "out_mass = {out_mass}");
    assert!(
        (world.body_mass(body).expect("body") - 980.0).abs() < 1e-9,
        "body mass must follow the burn"
    );
    let mut linvel = Vec3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };
    assert_eq!(
        cosmos_body_linvel_out(world.as_ptr(), packed, &mut linvel),
        1,
        "the velocity read must succeed"
    );
    assert!(
        linvel.x > 0.0,
        "burn along +x must raise vx, got {}",
        linvel.x
    );

    let mass_before = world.body_mass(body).expect("body");
    let mut untouched = 123.0_f64;
    assert_eq!(
        cosmos_apply_body_burn(
            world.as_mut_ptr(),
            packed,
            200.0,
            300.0,
            10.0,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            2.0,
            &mut untouched,
        ),
        ERR_INVALID_ARGUMENT
    );
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
    assert_eq!(untouched, 123.0, "a rejected burn must not write out_mass");
    assert_eq!(world.body_mass(body).expect("body"), mass_before);
}

/// Destroying a world removes its handle shell from the live set forever.
/// Rebuilding uses a fresh shell and cannot reanimate the old handle or let
/// operations on it affect the replacement world.
#[test]
fn world_destroy_twice_is_not_a_double_free() {
    use mps_cosmos::ffi::{
        cosmos_satellite_builder, cosmos_world_create, cosmos_world_destroy,
        cosmos_world_dynamic_body_snapshot_count, cosmos_world_insert_body,
    };
    use mps_formula::error::{ERR_INVALID_ARGUMENT, clear_error, error_code};

    let world = cosmos_world_create(0.01, 4, 1, 1, 1, 0.0);
    assert!(!world.is_null());
    let builder = cosmos_satellite_builder(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    assert_ne!(cosmos_world_insert_body(world, builder), 0);
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(world), 1);
    cosmos_world_destroy(world);
    clear_error();
    cosmos_world_destroy(world);
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);

    let again = cosmos_world_create(0.01, 4, 1, 1, 1, 0.0);
    assert!(!again.is_null(), "a later create must still succeed");
    assert_ne!(
        again, world,
        "a fresh world handle must use a distinct, never-reused shell"
    );
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(again), 0);

    clear_error();
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(world), 0);
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
    clear_error();
    cosmos_world_destroy(world);
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
    assert_eq!(
        cosmos_world_dynamic_body_snapshot_count(again),
        0,
        "rejecting the stale handle must not damage its replacement"
    );

    cosmos_world_destroy(again);

    // Churn makes reuse of the now-freed real world address likely. Every fresh
    // handle must still get its own shell and leave the original handle dead.
    for _ in 0..32 {
        let churned = cosmos_world_create(0.01, 4, 1, 1, 1, 0.0);
        assert!(!churned.is_null());
        assert_ne!(churned, world);
        clear_error();
        assert_eq!(cosmos_world_dynamic_body_snapshot_count(world), 0);
        assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(cosmos_world_dynamic_body_snapshot_count(churned), 0);
        cosmos_world_destroy(churned);
    }
}

/// Registering an owned world returns a fresh shell handle, distinct from the
/// real allocation address. Destroying that handle leaves the shell permanently
/// rejected.
#[test]
fn registering_an_owned_world_returns_a_handle_shell() {
    use mps_cosmos::ffi::{
        cosmos_register_world, cosmos_world_destroy, cosmos_world_dynamic_body_snapshot_count,
        cosmos_world_is_registered,
    };
    use mps_formula::error::{ERR_INVALID_ARGUMENT, clear_error, error_code};

    // SAFETY: this is the unique allocation from `Box::into_raw`; ownership is
    // transferred only if registration succeeds.
    let real = Box::into_raw(Box::new(empty_world()));
    // SAFETY: `real` is a valid, uniquely owned `CosmosWorld` allocation.
    let handle = unsafe { cosmos_register_world(real) };
    assert!(!handle.is_null(), "registering a fresh world must succeed");
    assert_ne!(
        handle as usize, real as usize,
        "the handle must be a separate shell, not the real world address"
    );
    assert!(cosmos_world_is_registered(handle));
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(handle), 0);

    cosmos_world_destroy(handle);
    assert!(!cosmos_world_is_registered(handle));
    clear_error();
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(handle), 0);
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);

    assert!(
        unsafe { cosmos_register_world(std::ptr::null_mut()) }.is_null(),
        "registering null must fail without taking ownership"
    );
}

/// Registering an owned builder returns a handle shell that resolves to the
/// real builder and can be destroyed normally.
#[test]
fn registering_an_owned_builder_returns_a_handle_shell() {
    use mps_cosmos::bodies::CosmosRigidBodyBuilder;
    use mps_cosmos::ffi::{
        cosmos_builder_destroy, cosmos_builder_is_registered, cosmos_register_builder,
    };
    use mps_formula::error::{ERR_INVALID_ARGUMENT, clear_error, error_code};

    let real = Box::into_raw(Box::new(CosmosRigidBodyBuilder::new(satellite_builder(
        1.0,
        Vector::ZERO,
        Vector::ZERO,
        0.1,
    ))));
    // SAFETY: `real` is a valid, uniquely owned builder allocation.
    let handle = unsafe { cosmos_register_builder(real) };
    assert!(
        !handle.is_null(),
        "registering a fresh builder must succeed"
    );
    assert_ne!(
        handle as usize, real as usize,
        "the builder handle must be a separate shell"
    );
    assert!(cosmos_builder_is_registered(handle));

    cosmos_builder_destroy(handle);
    assert!(!cosmos_builder_is_registered(handle));
    clear_error();
    cosmos_builder_destroy(handle);
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
    assert!(
        unsafe { cosmos_register_builder(std::ptr::null_mut()).is_null() },
        "registering a null builder must fail without taking ownership"
    );
}

/// Dropping an owning guard removes its handle shell from the live set and
/// rejects later queries on that handle.
#[test]
fn owned_world_guard_drop_rejects_the_old_address() {
    use mps_cosmos::ffi::{cosmos_world_dynamic_body_snapshot_count, cosmos_world_is_registered};
    use mps_formula::error::{ERR_INVALID_ARGUMENT, clear_error, error_code};

    let mut world = CosmosWorldGuard::new(empty_world());
    let ptr = world.as_mut_ptr();
    assert!(cosmos_world_is_registered(ptr));
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(ptr), 0);

    drop(world);
    assert!(!cosmos_world_is_registered(ptr));
    clear_error();
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(ptr), 0);
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
}

/// Explicit destroy and the owning guard's drop coordinate through the handle
/// shell, so only the successful live removal releases the real world.
#[test]
fn owned_world_destroy_and_guard_drop_do_not_double_drop() {
    use mps_cosmos::ffi::{
        cosmos_world_destroy, cosmos_world_dynamic_body_snapshot_count, cosmos_world_is_registered,
    };
    use mps_formula::error::{ERR_INVALID_ARGUMENT, clear_error, error_code};

    let mut world = CosmosWorldGuard::new(empty_world());
    world.insert_body(satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 0.1));
    let ptr = world.as_mut_ptr();
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(ptr), 1);

    cosmos_world_destroy(ptr);
    assert!(!cosmos_world_is_registered(ptr));
    clear_error();
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(ptr), 0);
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
    drop(world);
}

/// Guards expose distinct shell handles; dropping one guard rejects only its
/// own handle and leaves a replacement guard's world untouched.
#[test]
fn owned_world_guard_handles_are_distinct_shells() {
    use mps_cosmos::ffi::{cosmos_world_dynamic_body_snapshot_count, cosmos_world_is_registered};
    use mps_formula::error::{ERR_INVALID_ARGUMENT, clear_error, error_code};

    let mut first = CosmosWorldGuard::new(empty_world());
    let first_handle = first.as_mut_ptr();
    let mut second = CosmosWorldGuard::new(empty_world());
    let second_handle = second.as_mut_ptr();
    assert_ne!(
        first_handle, second_handle,
        "each guard must receive its own handle shell"
    );
    assert!(cosmos_world_is_registered(first_handle));
    assert!(cosmos_world_is_registered(second_handle));

    drop(first);
    assert!(!cosmos_world_is_registered(first_handle));
    clear_error();
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(first_handle), 0);
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
    assert!(
        cosmos_world_is_registered(second_handle),
        "dropping one guard must not retire another guard's handle"
    );
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(second_handle), 0);
}

/// Dereferencing a guard after an explicit FFI destroy panics, and the guard's
/// drop during unwinding does not release the world a second time.
#[test]
#[should_panic(expected = "world guard used after destroy")]
fn owned_world_guard_deref_after_destroy_panics() {
    use mps_cosmos::ffi::cosmos_world_destroy;

    let mut world = CosmosWorldGuard::new(empty_world());
    world.insert_body(satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 0.1));
    let ptr = world.as_mut_ptr();
    cosmos_world_destroy(ptr);
    let _ = world.body_count();
}

/// A misaligned address must be rejected by a cheap entry without a crash.
#[test]
fn world_step_rejects_a_misaligned_pointer() {
    use mps_cosmos::ffi::cosmos_world_step;
    use mps_formula::error::{ERR_INVALID_ARGUMENT, error_code};

    let misaligned = std::ptr::without_provenance_mut::<mps_cosmos::world::CosmosWorld>(1);
    let rc = cosmos_world_step(misaligned, 0.01);
    assert_eq!(rc, -2);
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
}

/// Destroy and consumption both remove a builder handle shell from the live set
/// without making later builders stale or letting old handles mutate the
/// destination world.
#[test]
fn builder_destroy_twice_is_not_a_double_free() {
    use mps_cosmos::ffi::{
        cosmos_builder_destroy, cosmos_satellite_builder, cosmos_world_create,
        cosmos_world_destroy, cosmos_world_dynamic_body_snapshot_count, cosmos_world_insert_body,
    };
    use mps_formula::error::{ERR_INVALID_ARGUMENT, error_code};

    let destroyed = cosmos_satellite_builder(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    assert!(!destroyed.is_null());
    cosmos_builder_destroy(destroyed);
    cosmos_builder_destroy(destroyed);
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);

    let after_destroy = cosmos_satellite_builder(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    assert_ne!(after_destroy, destroyed);
    let world = cosmos_world_create(0.01, 4, 1, 1, 1, 0.0);
    assert_eq!(cosmos_world_insert_body(world, destroyed), 0);
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(world), 0);
    let body = cosmos_world_insert_body(world, after_destroy);
    assert_ne!(
        body, 0,
        "builder ownership transfers on successful insertion"
    );
    assert_eq!(
        mps_cosmos::ffi::cosmos_world_dynamic_body_snapshot_count(world),
        1,
        "a serialized world operation succeeds after builder ownership transfer"
    );

    let after_consume = cosmos_satellite_builder(2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    assert_ne!(after_consume, after_destroy);
    assert_ne!(
        after_consume, destroyed,
        "each builder round must receive its own handle shell"
    );
    cosmos_builder_destroy(after_destroy);
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
    assert_eq!(
        cosmos_world_dynamic_body_snapshot_count(world),
        1,
        "a consumed stale handle cannot affect the new builder or world"
    );
    assert_ne!(cosmos_world_insert_body(world, after_consume), 0);
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(world), 2);
    assert_eq!(cosmos_world_insert_body(world, after_destroy), 0);
    assert_eq!(cosmos_world_dynamic_body_snapshot_count(world), 2);

    cosmos_world_destroy(world);
    assert_eq!(
        mps_cosmos::ffi::cosmos_world_dynamic_body_snapshot_count(world),
        0,
        "an operation after serialized destruction is rejected"
    );
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
}
