//! `mps_cosmos::arena` mirror tests -- layout-invariant guard (the "template contract" of the zero-copy ABI).
//!
//! The real end-to-end command-ring -> state read-back round trip lives in the `arena_*` cases of `ffi.rs` (which read and
//! write the arena shared memory in native order, equivalent to the Java-side `ByteBuffer` mapping). This
//! file only guards **the consistency of the layout constants themselves** -- any wrong offset/stride blows up here first,
//! exposing an ABI regression earlier than the end-to-end cases:
//! 1. the body slot stride >= the slot contents (gen 8B + pos 24B + vel 24B + angvel 24B + tail 16B);
//! 2. the command slot stride = 5 x u64 (cmd_type, body_index, a0, a1, a2);
//! 3. every header offset-table entry stays in bounds (inside the 128B header);
//! 4. the command ring base address (the `OFF_CMD_RING` written into the header at `new` time) is laid out contiguously with the capacity
//!    and matches the region `flush_all_bodies` actually writes.

#![cfg(test)]

use mps_cosmos::arena::{
    ARENA_VERSION, MPS_COSMOS_ARENA_MAGIC, MPS_COSMOS_ARENA_MAX_SEGMENTS,
    MPS_COSMOS_ARENA_SEGMENT_BYTES, MPS_COSMOS_BODY_SLOT_FLAG_CHANGED, MPS_COSMOS_BODY_SLOT_STRIDE,
    MPS_COSMOS_CMD_SLOT_STRIDE, MPS_COSMOS_HEADER_SIZE, MPS_COSMOS_MAX_ARENA_BODIES,
    MPS_COSMOS_MAX_ARENA_COMMANDS, MPS_COSMOS_MAX_ARENA_TOTAL_BYTES, OFF_BODY_COUNT,
    OFF_BODY_DOMAIN_EDGE_EXP, OFF_BODY_DOMAIN_INDEX, OFF_BODY_FLAGS, OFF_BODY_SECTOR_EDGE_EXP,
    OFF_BODY_SECTOR_INDEX, OFF_BODY_SLOT_BASE, OFF_CMD_RING, OFF_CMD_WRITE, OFF_FRAME_GENERATION,
    SharedArena,
};
use mps_cosmos::domain::DOMAIN_INDEX_BYTES;
use mps_cosmos::sector::{SECTOR_INDEX_BYTES, SectorIndex};

#[test]
#[allow(clippy::assertions_on_constants)]
fn arena_layout_constants_are_self_consistent() {
    // The body slots follow the 128B header; the body slot stride must hold the slot contents:
    // gen(u64=8) + pos(3×f64=24) + vel(3×f64=24) + angvel(3×f64=24)
    // + body_type(u32) + sleeping(u32) + user_data(u64) = 8+24+24+24+4+4+8 = 96；
    // v2 adds a 48-byte domain index (3 x i128 big-endian two's complement) + edge_exp(u32)
    // + alignment padding -> 160.
    assert_eq!(MPS_COSMOS_BODY_SLOT_STRIDE, 256, "body slot stride");
    // Command slot = command protocol v3: 64 bytes, the same field offsets as
    // mps-core's ring (cmd_type@0, body_index@4, a0..a6@8..64).
    assert_eq!(MPS_COSMOS_CMD_SLOT_STRIDE, 64, "cmd slot stride");

    // Every header offset-table entry stays inside the 128B header.
    assert!(OFF_BODY_COUNT < MPS_COSMOS_HEADER_SIZE);
    assert!(OFF_CMD_WRITE < MPS_COSMOS_HEADER_SIZE);
    assert!(OFF_CMD_RING < MPS_COSMOS_HEADER_SIZE);
    assert_eq!(
        OFF_BODY_SLOT_BASE, MPS_COSMOS_HEADER_SIZE,
        "body slots start at header end"
    );

    // magic / version are non-zero and stable identifiers.
    assert_ne!(MPS_COSMOS_ARENA_MAGIC, 0);
    // v3: the body slot gains the universe-domain index (96B + edge_exp); the layout changed, so the version does.
    // v4: the command slot widens from 40 to 64 bytes and adopts mps-core's
    // command-protocol v3 field offsets.
    // v5: the cross-slot frame generation (header offset 112) and the body slot's
    // changed bit (slot offset 152) — both inside the sizes v4 published, so the
    // header, the slot and every offset a host already reads stay where they were.
    assert_eq!(ARENA_VERSION, 5);
    // The two v5 words sit where the layout says they do, inside the records the
    // stride publishes.
    assert!(OFF_FRAME_GENERATION + 8 <= MPS_COSMOS_HEADER_SIZE);
    assert_eq!(
        OFF_FRAME_GENERATION % 8,
        0,
        "a u64 header word must be aligned"
    );
    assert!(OFF_BODY_FLAGS + 4 <= MPS_COSMOS_BODY_SLOT_STRIDE as usize);
    assert_eq!(
        OFF_BODY_FLAGS, 152,
        "the word of the v3 alignment padding, between the two edge exponents and the domain index"
    );
    assert_eq!(
        MPS_COSMOS_BODY_SLOT_FLAG_CHANGED, 1,
        "bit0 of the flags word is the changed bit"
    );
    // The domain-block fields must sit inside the slot and must not overlap the others.
    assert!(OFF_BODY_SECTOR_INDEX + SECTOR_INDEX_BYTES <= OFF_BODY_SECTOR_EDGE_EXP);
    assert!(OFF_BODY_SECTOR_EDGE_EXP + 4 <= MPS_COSMOS_BODY_SLOT_STRIDE as usize);
    assert_eq!(
        SECTOR_INDEX_BYTES, 48,
        "3 x 16-byte big-endian two's complement"
    );
    // Universe-domain fields: 96 bytes, right after the reserved area, not overrunning the end.
    assert_eq!(
        DOMAIN_INDEX_BYTES, 96,
        "3 x 32-byte big-endian two's complement"
    );
    assert!(OFF_BODY_DOMAIN_EDGE_EXP + 4 <= OFF_BODY_DOMAIN_INDEX);
    assert!(OFF_BODY_DOMAIN_INDEX + DOMAIN_INDEX_BYTES <= MPS_COSMOS_BODY_SLOT_STRIDE as usize);
}

#[test]
#[allow(clippy::assertions_on_constants)]
fn arena_capacity_bounds_are_sane() {
    assert!(MPS_COSMOS_MAX_ARENA_BODIES > 0);
    assert!(MPS_COSMOS_MAX_ARENA_COMMANDS > 0);
    // A single host mapping must fit `java.nio.ByteBuffer` (int capacity), so the
    // *segment* is the bounded unit; the total may span many of them.
    assert!(MPS_COSMOS_ARENA_SEGMENT_BYTES <= i32::MAX as usize);
    assert!(
        MPS_COSMOS_MAX_ARENA_TOTAL_BYTES
            <= MPS_COSMOS_ARENA_MAX_SEGMENTS as usize * MPS_COSMOS_ARENA_SEGMENT_BYTES
    );
}

/// The segment plan is what the host maps, so it must be a pure function of the
/// capacities: a restore that rebuilds the arena from the recorded capacities
/// has to land on the exact same mapping layout.
#[test]
fn cosmos_arena_segment_plan_is_a_pure_function_of_the_capacities() {
    let first = SharedArena::segment_plan(1024, 64).expect("plan");
    let second = SharedArena::segment_plan(1024, 64).expect("plan");
    assert_eq!(
        first, second,
        "the plan must not depend on anything but the capacities",
    );
    assert_eq!(first.len(), 1, "a small arena must stay a single mapping");
    let descriptor = first[0];
    assert_eq!(descriptor.logical_start, 0);
    assert_eq!(descriptor.body_base, 0);
    assert_eq!(descriptor.body_capacity, 1024);
    assert_eq!(descriptor.handle_base, 0);
    assert_eq!(descriptor.handle_capacity, 1024);
}

/// A host reads one value through one mapping: a segment cut may never split a
/// body slot, a handle-map entry or the header.
#[test]
fn cosmos_arena_segment_cuts_never_split_an_access_unit() {
    let segment_bytes = 4096u64;
    let (bodies, commands) = (1000u32, 32u32);
    let plan = SharedArena::segment_plan_with(bodies, commands, segment_bytes, 4096).expect("plan");

    let body_offset = MPS_COSMOS_HEADER_SIZE as u64;
    let handle_offset = body_offset + bodies as u64 * MPS_COSMOS_BODY_SLOT_STRIDE as u64;
    // The plan has to tile exactly the arena the creator allocates for the same
    // capacities. This arena has no optional regions at all (no collider slots,
    // no event ring, no force report / integration params / force summary), so
    // its layout is header + body slots + body handle map + command ring and
    // nothing else — the same layout it allocated before the protocol moved into
    // `mps-arena`.
    let arena = SharedArena::new(bodies, commands).expect("arena alloc");
    let expected_total =
        handle_offset + bodies as u64 * 8 + commands as u64 * MPS_COSMOS_CMD_SLOT_STRIDE as u64;
    assert_eq!(
        arena.size() as u64,
        expected_total,
        "an arena with no optional regions allocates no bytes for them",
    );

    let mut cursor = 0u64;
    let mut bodies_seen = 0u32;
    let mut handles_seen = 0u32;
    for descriptor in &plan {
        assert_eq!(
            descriptor.logical_start, cursor,
            "segments must tile the logical layout without gaps",
        );
        assert!(descriptor.size > 0, "a segment must hold something");
        assert!(
            descriptor.size <= segment_bytes,
            "segment size {} exceeds the requested {segment_bytes}",
            descriptor.size,
        );
        assert!(
            descriptor.size <= i32::MAX as u64,
            "one mapping must still fit an int-sized ByteBuffer",
        );
        let start = descriptor.logical_start;
        let end = start + descriptor.size;

        if descriptor.body_capacity > 0 {
            assert_eq!(
                descriptor.body_base, bodies_seen,
                "body ranges must be contiguous across segments",
            );
            let first =
                body_offset + descriptor.body_base as u64 * MPS_COSMOS_BODY_SLOT_STRIDE as u64;
            let last_end =
                first + descriptor.body_capacity as u64 * MPS_COSMOS_BODY_SLOT_STRIDE as u64;
            assert!(
                first >= start && last_end <= end,
                "a body slot straddles a segment cut",
            );
            bodies_seen += descriptor.body_capacity;
        } else {
            assert_eq!(descriptor.body_base, u32::MAX);
        }

        if descriptor.handle_capacity > 0 {
            assert_eq!(descriptor.handle_base, handles_seen);
            let first = handle_offset + descriptor.handle_base as u64 * 8;
            let last_end = first + descriptor.handle_capacity as u64 * 8;
            assert!(
                first >= start && last_end <= end,
                "a handle entry straddles a segment cut",
            );
            handles_seen += descriptor.handle_capacity;
        }

        cursor += descriptor.size;
    }
    assert_eq!(cursor, expected_total, "the segments must cover the layout");
    assert_eq!(bodies_seen, bodies, "every body slot must be reachable");
    assert_eq!(handles_seen, bodies, "every handle entry must be reachable");
}

/// The capacity caps must still be expressible after segmentation: 1e8 bodies
/// need several 1 GiB segments, and one segment is (correctly) refused.
#[test]
fn cosmos_arena_segment_plan_scales_to_the_capacity_caps() {
    let plan =
        SharedArena::segment_plan(MPS_COSMOS_MAX_ARENA_BODIES, MPS_COSMOS_MAX_ARENA_COMMANDS)
            .expect("the capacity caps must stay expressible");
    assert!(plan.len() > 1, "1e8 body slots cannot fit one mapping");
    for descriptor in &plan {
        assert!(descriptor.size <= MPS_COSMOS_ARENA_SEGMENT_BYTES as u64);
        assert!(descriptor.size <= i32::MAX as u64);
    }
    assert!(
        SharedArena::segment_plan_with(
            MPS_COSMOS_MAX_ARENA_BODIES,
            MPS_COSMOS_MAX_ARENA_COMMANDS,
            1024 * 1024 * 1024,
            1,
        )
        .is_none(),
        "a single segment must be refused for the largest capacity",
    );
    assert!(
        SharedArena::segment_plan(MPS_COSMOS_MAX_ARENA_BODIES + 1, 8).is_none(),
        "a capacity above the cap must be refused",
    );
}

/// Both crates cut the arena on the same rule without depending on each other:
/// `mps-cosmos` mirrors `mps-core`'s planner, so the two must agree on the
/// invariants (one mapping never exceeds the segment size, cuts land on
/// access-unit boundaries, and every body slot is reachable exactly once).
#[test]
fn cosmos_and_core_segment_rules_agree() {
    for bodies in [1u32, 43, 512, 1000, 4096] {
        let core = mps_core::rapier::shared_arena::SharedPhysicsArena::segment_plan_with(
            bodies, 0, 0, 0, 4096, 4096,
        )
        .expect("core plan");
        let cosmos = SharedArena::segment_plan_with(bodies, 1, 4096, 4096).expect("cosmos plan");
        // The two crates define their own `SegmentDescriptor` (they must not
        // depend on each other), so the shared rule is checked on plain tuples.
        let core_rules: Vec<(u64, u64, u32, u32)> = core
            .iter()
            .map(|d| (d.logical_start, d.size, d.body_base, d.body_capacity))
            .collect();
        let cosmos_rules: Vec<(u64, u64, u32, u32)> = cosmos
            .iter()
            .map(|d| (d.logical_start, d.size, d.body_base, d.body_capacity))
            .collect();
        for plan in [&core_rules, &cosmos_rules] {
            let mut covered = 0u32;
            let mut cursor = 0u64;
            for &(logical_start, size, body_base, body_capacity) in plan {
                assert_eq!(logical_start, cursor);
                assert!(size <= 4096);
                cursor += size;
                if body_capacity > 0 {
                    assert_eq!(body_base, covered);
                    covered += body_capacity;
                }
            }
            assert_eq!(covered, bodies, "every body slot must be reachable once");
        }
    }
}

#[test]
fn cosmos_small_arena_reports_one_segment() {
    let arena = SharedArena::new(1024, 64).expect("arena alloc");
    assert_eq!(arena.segment_count(), 1);
    assert_eq!(arena.segment_address(0), arena.address());
    assert_eq!(arena.segment_size(0), arena.size() as u64);
    assert_eq!(arena.segment_logical_start(0), 0);
    assert_eq!(arena.segment_body_base(0), 0);
    assert_eq!(arena.segment_body_capacity(0), 1024);
    assert_eq!(arena.segment_handle_base(0), 0);
    assert_eq!(arena.segment_handle_capacity(0), 1024);
    assert_eq!(arena.segment_descriptors().len(), 1);
    // Out-of-range indices answer with the documented sentinels.
    assert_eq!(arena.segment_address(1), 0);
    assert_eq!(arena.segment_size(1), 0);
    assert_eq!(arena.segment_body_base(1), u32::MAX);
    assert_eq!(arena.segment_body_capacity(1), 0);
}

#[test]
fn arena_ring_base_follows_body_slots_contiguously() {
    // The command ring follows the body slots and the body handle map (8 B per
    // body) directly: this arena has none of the optional regions, so nothing
    // sits between them. The pinned numbers below are the pre-`mps-arena` ones,
    // which is the point — reserving an optional region would move the ring.
    let arena = mps_cosmos::arena::SharedArena::new(8, 8).expect("arena alloc");
    let addr = arena.address();
    let after_handle_map =
        MPS_COSMOS_HEADER_SIZE + 8 * MPS_COSMOS_BODY_SLOT_STRIDE as usize + 8 * 8;
    unsafe {
        let base = addr as *const u8;
        let cmd_ring_base = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
        assert_eq!(
            cmd_ring_base, after_handle_map,
            "the command ring starts right after the body slots and the handle map",
        );
        assert_eq!(
            cmd_ring_base + 8 * MPS_COSMOS_CMD_SLOT_STRIDE as usize,
            arena.size(),
            "the command ring is the last region of the layout",
        );
    }
    // The layout is exactly header + body slots + handle map + command ring:
    // 128 + 8 x 256 + 8 x 8 + 8 x 64 = 2 752 bytes, the size this arena
    // allocated before the protocol moved into `mps-arena`.
    assert_eq!(arena.size(), 2752);
}

/// The five optional regions this arena does not have are absent, not empty: the
/// header publishes offset 0 for each of them (a host reads 0 as "this arena has
/// no such region"), and none of them contributes a byte to `size()`.
#[test]
fn the_absent_regions_publish_offset_zero() {
    use mps_arena::header::{
        OFF_BODY_HANDLE_MAP, OFF_COLLIDER_SLOTS, OFF_EVENT_RING, OFF_FORCE_REPORT,
        OFF_FORCE_SUMMARY, OFF_INTEGRATION_PARAMS,
    };

    let arena = SharedArena::new(16, 4).expect("arena alloc");
    let header = |offset: usize| -> usize { arena.header_u64(offset) as usize };

    // What this arena does have: the body slots (right after the header), the
    // handle map and the command ring, laid out back to back with no gaps.
    assert_eq!(
        header(OFF_BODY_HANDLE_MAP),
        MPS_COSMOS_HEADER_SIZE + 16 * 256
    );
    assert_eq!(
        header(OFF_CMD_RING),
        MPS_COSMOS_HEADER_SIZE + 16 * 256 + 16 * 8
    );

    // What it does not: collider slots, the event ring and the three fixed
    // force-law regions. All five are capacity 0, so they occupy no bytes and
    // report offset 0.
    assert_eq!(header(OFF_COLLIDER_SLOTS), 0, "no collider slots");
    assert_eq!(header(OFF_EVENT_RING), 0, "no event ring");
    assert_eq!(header(OFF_FORCE_REPORT), 0, "no force report");
    assert_eq!(header(OFF_INTEGRATION_PARAMS), 0, "no integration params");
    assert_eq!(header(OFF_FORCE_SUMMARY), 0, "no force summary");
    assert_eq!(
        arena.size(),
        MPS_COSMOS_HEADER_SIZE + 16 * 256 + 16 * 8 + 4 * MPS_COSMOS_CMD_SLOT_STRIDE as usize,
        "only the body slots, the handle map and the command ring take space",
    );

    // The writers for those regions are inert rather than writing into the
    // header at offset 0 (the arena has no force-law payload and no colliders).
    let magic_before = arena.header_u64(0);
    arena.write_integration_params(1.0 / 60.0, 4, 2, [0.0, -9.81, 0.0]);
    arena.write_force_summary(1.5, [1.0, 2.0, 3.0], [4.0, 5.0, 6.0], 1, 1);
    arena.write_force_contribution(0, [1.0, 2.0, 3.0], 1, 1);
    arena.finish_force_report(1);
    arena.flush_collider(0, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, 0);
    arena.clear_collider_slot(0);
    assert_eq!(arena.header_u64(0), magic_before, "the header is untouched");
    assert_eq!(arena.header_u32(mps_arena::header::OFF_FORCE_LAW_COUNT), 0);
}

/// P2 (2026-09 multithreading adaptation) -- the parallel branch of `flush_all_bodies` (>= 512 bodies) matches the serial
/// semantics: after flushing 600 rigid bodies, reading back every slot must give positions/velocities/handle-map/header active count
/// exactly equal to the rigid-body state (the slots do not overlap, so parallel and serial writes are bit-identical).
#[test]
fn flush_all_bodies_parallel_matches_body_state() {
    use mps_cosmos::arena::SharedArena;
    use rapier3d::prelude::{RigidBodyBuilder, RigidBodySet, Vector};

    const N: usize = 600; // >= FLUSH_PARALLEL_MIN(512) -> the rayon parallel branch
    let arena = SharedArena::new(N as u32, 4).expect("arena alloc");
    let mut bodies = RigidBodySet::new();
    let mut expect = Vec::with_capacity(N);
    for i in 0..N {
        let pos = Vector::new(i as f64 * 1.5, -(i as f64) * 0.5, i as f64 * 2.25);
        let vel = Vector::new(i as f64 * 0.25, -(i as f64) * 2.0, i as f64);
        let h = bodies.insert(
            RigidBodyBuilder::dynamic()
                .translation(pos)
                .linvel(vel)
                .build(),
        );
        expect.push((h, pos, vel));
    }

    arena.flush_all_bodies(&bodies);

    let base = arena.address() as *const u8;
    unsafe {
        // header active count (OFF_BODY_COUNT = 32).
        let count = base.add(OFF_BODY_COUNT).cast::<u32>().read_unaligned();
        assert_eq!(count as usize, N, "header body count");

        // handle-map (after body_slots, 8B/body) + per-slot pos/vel read-back.
        let handle_map =
            base.add(MPS_COSMOS_HEADER_SIZE + N * MPS_COSMOS_BODY_SLOT_STRIDE as usize);
        for (i, (h, pos, vel)) in expect.iter().enumerate() {
            let slot = base.add(MPS_COSMOS_HEADER_SIZE + i * MPS_COSMOS_BODY_SLOT_STRIDE as usize);
            let px = slot.add(8).cast::<f64>().read_unaligned();
            let py = slot.add(16).cast::<f64>().read_unaligned();
            let pz = slot.add(24).cast::<f64>().read_unaligned();
            let vx = slot.add(32).cast::<f64>().read_unaligned();
            let vy = slot.add(40).cast::<f64>().read_unaligned();
            let vz = slot.add(48).cast::<f64>().read_unaligned();
            assert_eq!((px, py, pz), (pos.x, pos.y, pos.z), "pos slot {i}");
            assert_eq!((vx, vy, vz), (vel.x, vel.y, vel.z), "vel slot {i}");
            let raw = handle_map.add(i * 8).cast::<u64>().read_unaligned();
            assert_eq!(raw, h.into_raw_parts().0 as u64, "handle map slot {i}");
        }
    }
}

/// **Domain block** recorded per body inside the arena slot: 48 bytes of big-endian two's complement + `edge_exp`.
///
/// This pins the landing of "record per block": after mapping the `ByteBuffer`, the host reads the block index
/// straight out with `new BigInteger(byte[16])`, with no custom decoding.
///
#[test]
fn arena_body_slot_records_the_sector_chunk() {
    use mps_cosmos::arena::{SECTOR_EDGE_EXP_NONE, SharedArena};
    use rapier3d::prelude::{RigidBodyBuilder, RigidBodySet, Vector};

    let arena = SharedArena::new(4, 4).expect("arena alloc");
    let mut bodies = RigidBodySet::new();
    let h0 = bodies.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::ZERO)
            .build(),
    );
    let _h1 = bodies.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::ZERO)
            .build(),
    );

    // h0 is inside a block (a negative index, exercising two's complement); h1 is in no block.
    let chunk = SectorIndex::new(-3, 7, -1);
    let edge_exp = 53u32;
    arena.flush_all_bodies_with_chunks(&bodies, &|handle| {
        if handle == h0 {
            mps_cosmos::arena::ChunkRef {
                sector: Some((chunk, edge_exp)),
                domain: None,
                hidden: false,
            }
        } else {
            mps_cosmos::arena::ChunkRef::EMPTY
        }
    });

    let base = arena.address() as *const u8;
    unsafe {
        let slot0 = base.add(MPS_COSMOS_HEADER_SIZE);
        let mut bytes = [0u8; SECTOR_INDEX_BYTES];
        for (i, b) in bytes.iter_mut().enumerate() {
            *b = slot0.add(OFF_BODY_SECTOR_INDEX + i).read_unaligned();
        }
        assert_eq!(
            SectorIndex::from_bytes(&bytes),
            chunk,
            "the arena slot must carry the chunk index byte-exactly"
        );
        let e = slot0
            .add(OFF_BODY_SECTOR_EDGE_EXP)
            .cast::<u32>()
            .read_unaligned();
        assert_eq!(e, edge_exp, "edge exponent travels with the index");

        // A negative index must be two's complement (first byte 0xFF), not "absolute value + sign bit".
        assert_eq!(bytes[0], 0xFF, "big-endian two's complement for -3");

        // Not inside any block -> sentinel.
        let slot1 = base.add(MPS_COSMOS_HEADER_SIZE + MPS_COSMOS_BODY_SLOT_STRIDE as usize);
        let e1 = slot1
            .add(OFF_BODY_SECTOR_EDGE_EXP)
            .cast::<u32>()
            .read_unaligned();
        assert_eq!(
            e1, SECTOR_EDGE_EXP_NONE,
            "a body outside any chunk gets the sentinel"
        );
    }
}

/// Stress the published generation protocol with one writer and one reader
/// per slot. Readers only accept an even generation that is unchanged across
/// the payload copy; a torn or partially published record must never pass.
#[test]
fn body_slot_seqlock_concurrent_readers_never_accept_torn_payload() {
    use std::sync::{
        Arc, Barrier,
        atomic::{AtomicU64, Ordering},
    };
    use std::thread;
    const SLOTS: usize = 4;
    const ITERS: u64 = 50_000;
    let arena = Arc::new(mps_cosmos::arena::SharedArena::new(SLOTS as u32, 4).unwrap());
    let start = Arc::new(Barrier::new(SLOTS * 2));
    let mut threads = Vec::new();
    for slot_index in 0..SLOTS {
        let writer_arena = Arc::clone(&arena);
        let writer_start = Arc::clone(&start);
        threads.push(thread::spawn(move || {
            writer_start.wait();
            let base = writer_arena.address() as *mut u8;
            let slot = unsafe {
                base.add(MPS_COSMOS_HEADER_SIZE + slot_index * MPS_COSMOS_BODY_SLOT_STRIDE as usize)
            };
            let generation = unsafe { &*(slot as *const AtomicU64) };
            for value in 1..=ITERS {
                let odd = value * 2 - 1;
                generation.store(odd, Ordering::Release);
                unsafe {
                    (&*(slot.add(8) as *const AtomicU64)).store(value, Ordering::Relaxed);
                    (&*(slot.add(16) as *const AtomicU64)).store(!value, Ordering::Relaxed);
                    (&*(slot.add(24) as *const AtomicU64)).store(value ^ 0xA5A5, Ordering::Relaxed);
                }
                generation.store(value * 2, Ordering::Release);
            }
        }));
        let reader_arena = Arc::clone(&arena);
        let reader_start = Arc::clone(&start);
        threads.push(thread::spawn(move || {
            reader_start.wait();
            let base = reader_arena.address() as *const u8;
            let slot = unsafe {
                base.add(MPS_COSMOS_HEADER_SIZE + slot_index * MPS_COSMOS_BODY_SLOT_STRIDE as usize)
            };
            let generation = unsafe { &*(slot as *const AtomicU64) };
            let mut accepted = 0;
            while accepted < ITERS {
                let before = generation.load(Ordering::Acquire);
                if before == 0 || before & 1 != 0 {
                    continue;
                }
                let (a, b, c) = unsafe {
                    (
                        (&*(slot.add(8) as *const AtomicU64)).load(Ordering::Relaxed),
                        (&*(slot.add(16) as *const AtomicU64)).load(Ordering::Relaxed),
                        (&*(slot.add(24) as *const AtomicU64)).load(Ordering::Relaxed),
                    )
                };
                let after = generation.load(Ordering::Acquire);
                if before == after && after & 1 == 0 {
                    assert_eq!((b, c), (!a, a ^ 0xA5A5));
                    accepted += 1;
                }
            }
        }));
    }
    for thread in threads {
        thread.join().unwrap();
    }
}

/// Repeatedly publish a complete SPSC batch and drain it. This specifically
/// exercises reset-after-drain and ring wrap-around without violating the
/// documented single-producer/single-consumer ownership rule.
#[test]
fn command_ring_spsc_batches_reset_without_loss() {
    use std::sync::{
        Arc, Barrier,
        atomic::{AtomicU32, Ordering},
    };
    use std::thread;
    const BATCHES: u32 = 2_000;
    const CAPACITY: u32 = 32;
    let arena = Arc::new(mps_cosmos::arena::SharedArena::new(1, CAPACITY).unwrap());
    let start = Arc::new(Barrier::new(2));
    let producer_arena = Arc::clone(&arena);
    let producer_start = Arc::clone(&start);
    let producer = thread::spawn(move || {
        producer_start.wait();
        let base = producer_arena.address() as *mut u8;
        let ring_offset =
            unsafe { (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize };
        for batch in 0..BATCHES {
            for index in 0..CAPACITY {
                let slot = unsafe {
                    base.add(ring_offset + index as usize * MPS_COSMOS_CMD_SLOT_STRIDE as usize)
                };
                unsafe {
                    (slot as *mut u32).write_unaligned(2);
                    (slot.add(4) as *mut u32).write_unaligned(index);
                    (slot.add(8) as *mut f64).write_unaligned(batch as f64);
                }
            }
            unsafe {
                (&*(base.add(OFF_CMD_WRITE) as *const AtomicU32))
                    .store(CAPACITY, Ordering::Release);
            }
            while unsafe {
                (&*(base.add(OFF_CMD_WRITE) as *const AtomicU32)).load(Ordering::Acquire) != 0
            } {
                thread::yield_now();
            }
        }
    });
    start.wait();
    let mut seen = vec![false; BATCHES as usize];
    for _batch in 0..BATCHES {
        loop {
            let header = unsafe {
                let header_ptr =
                    (arena.address() as *const u8).add(OFF_CMD_WRITE) as *const AtomicU32;
                (&*header_ptr).load(Ordering::Acquire)
            };
            if header == 0 {
                thread::yield_now();
                continue;
            }
            let commands = arena.drain_commands();
            assert!(!commands.is_empty());
            assert_eq!(commands.len(), CAPACITY as usize);
            let observed = commands[0].args[0] as usize;
            assert!(observed < BATCHES as usize);
            assert!(
                commands
                    .iter()
                    .all(|command| command.args[0] == observed as f64)
            );
            assert!(!seen[observed], "batch {observed} drained twice");
            seen[observed] = true;
            break;
        }
    }
    producer.join().unwrap();
    assert!(seen.into_iter().all(|value| value));
}

/// The frame generation is the cross-slot contract: **odd while a writer is
/// inside a frame, even when the arena is stable**, and it only ever moves
/// forward.
///
/// A host validates a read with it (`before` even, `after == before`), so the
/// word has to be honest even when a caller mis-sequences the pair. Read through
/// the published header offset, because that is what a host does.
#[test]
fn frame_generation_is_even_between_frames_and_odd_inside_one() {
    use mps_cosmos::arena::SharedArena;
    use rapier3d::prelude::{RigidBodyBuilder, RigidBodySet, Vector};

    let arena = SharedArena::new(4, 4).expect("arena alloc");
    let mut bodies = RigidBodySet::new();
    bodies.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::ZERO)
            .build(),
    );

    let base = arena.address() as *const u8;
    let generation = || unsafe {
        base.add(OFF_FRAME_GENERATION)
            .cast::<u64>()
            .read_unaligned()
    };

    assert_eq!(generation(), 0, "nothing published yet");

    arena.begin_frame();
    assert_eq!(generation() % 2, 1, "an open frame must read odd");
    arena.end_frame();
    let first = generation();
    assert_eq!(first % 2, 0, "a closed frame must read even");

    // A second close is a no-op rather than a new frame.
    arena.end_frame();
    assert_eq!(generation(), first, "closing twice must not open a frame");

    // A full flush is exactly one frame: odd inside, even after, and forward.
    arena.flush_all_bodies(&bodies);
    let second = generation();
    assert_eq!(second % 2, 0, "a flush leaves the arena stable");
    assert!(second > first, "the generation only moves forward");

    // The reader contract on the window: while it is open the word stays odd, so
    // a sample taken there is rejected and retried; closing it advances the
    // counter by exactly one (to even). This pins the boundary the `SeqCst` fence
    // in `begin_frame` keeps the slot writes behind.
    arena.begin_frame();
    let inside = generation();
    assert_eq!(
        inside % 2,
        1,
        "the odd marker must span the whole slot-write window"
    );
    assert_eq!(
        generation(),
        inside,
        "the marker must not move while the window is open"
    );
    assert!(
        !(inside % 2 == 0 && inside == generation()),
        "a sample taken inside the window must fail the reader's accept test"
    );
    arena.end_frame();
    assert_eq!(
        generation(),
        inside + 1,
        "closing a frame advances the generation by one, to even"
    );
}

/// The **cross-slot** contract a host follows: read `frame_generation` before the
/// slots, read the slots, read it again, and accept only when the two reads are
/// equal and even (retrying otherwise).
///
/// One writer republishes four body slots with the same frame tag on every flush;
/// a reader following the protocol must never accept a sample in which the slots
/// disagree. That is what the odd marker (plus the fence after it, which keeps
/// the slot writes from becoming visible ahead of the marker on a weakly-ordered
/// target) buys: an unchanged even marker means no slot write of a later frame
/// is visible yet.
#[test]
fn frame_generation_reader_never_accepts_a_mixed_frame() {
    use std::sync::{
        Arc, Barrier,
        atomic::{AtomicU64, Ordering},
    };
    use std::thread;

    use rapier3d::prelude::{RigidBodyBuilder, RigidBodySet, Vector};

    const SLOTS: usize = 4;
    const FRAMES: u64 = 20_000;

    let arena = Arc::new(SharedArena::new(SLOTS as u32, 4).expect("arena alloc"));
    let start = Arc::new(Barrier::new(2));
    // `usize` keeps the pointer `Send`; the arena itself is shared through the Arc.
    let base = arena.address() as usize;

    let writer_arena = Arc::clone(&arena);
    let writer_start = Arc::clone(&start);
    let writer = thread::spawn(move || {
        let mut bodies = RigidBodySet::new();
        let handles: Vec<_> = (0..SLOTS)
            .map(|_| bodies.insert(RigidBodyBuilder::dynamic().build()))
            .collect();
        writer_start.wait();
        for frame in 1..=FRAMES {
            // Every slot of one frame carries the same tag, so a mixed frame is
            // directly observable as two different tags in one accepted sample.
            for &handle in &handles {
                if let Some(body) = bodies.get_mut(handle) {
                    body.set_translation(Vector::new(frame as f64, 0.0, 0.0), false);
                }
            }
            writer_arena.flush_all_bodies(&bodies);
        }
    });

    let reader_start = Arc::clone(&start);
    let reader = thread::spawn(move || {
        let base = base as *const u8;
        let generation = || unsafe {
            (&*(base.add(OFF_FRAME_GENERATION) as *const AtomicU64)).load(Ordering::Acquire)
        };
        reader_start.wait();
        let mut accepted = 0u64;
        while accepted < FRAMES / 4 {
            let before = generation();
            if before == 0 || before & 1 != 0 {
                continue;
            }
            let mut tags = [0.0f64; SLOTS];
            for (slot, tag) in tags.iter_mut().enumerate() {
                let bits = unsafe {
                    (&*(base.add(
                        MPS_COSMOS_HEADER_SIZE + slot * MPS_COSMOS_BODY_SLOT_STRIDE as usize + 8,
                    ) as *const AtomicU64))
                        .load(Ordering::Relaxed)
                };
                *tag = f64::from_bits(bits);
            }
            let after = generation();
            if before == after && after & 1 == 0 {
                assert!(
                    tags.iter().all(|tag| *tag == tags[0]),
                    "a frame accepted under an unchanged even generation mixed two steps: {tags:?}"
                );
                accepted += 1;
            }
        }
    });

    writer.join().unwrap();
    reader.join().unwrap();
}

/// A body whose payload is identical to the one published immediately before
/// reports **no** change on the later frame.
#[test]
fn a_quiescent_body_reports_no_change() {
    use mps_cosmos::arena::SharedArena;
    use rapier3d::prelude::{RigidBodyBuilder, RigidBodySet, Vector};

    let arena = SharedArena::new(4, 4).expect("arena alloc");
    let mut bodies = RigidBodySet::new();
    bodies.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::new(1.0, 2.0, 3.0))
            .build(),
    );

    let base = arena.address() as *const u8;
    let flags = || unsafe {
        base.add(MPS_COSMOS_HEADER_SIZE + OFF_BODY_FLAGS)
            .cast::<u32>()
            .read_unaligned()
    };

    // The first published frame has nothing to be compared against: a slot that
    // carried only zeros differs from the record, so the bit is set.
    arena.flush_all_bodies(&bodies);
    assert_eq!(
        flags() & MPS_COSMOS_BODY_SLOT_FLAG_CHANGED,
        MPS_COSMOS_BODY_SLOT_FLAG_CHANGED,
        "the first frame is a change from the empty slot"
    );

    arena.flush_all_bodies(&bodies);
    assert_eq!(
        flags() & MPS_COSMOS_BODY_SLOT_FLAG_CHANGED,
        0,
        "an unmoved body must not claim a change"
    );
}

/// A body that moves sets the bit on the frame that moved it and clears it on
/// the frame after, once it is quiescent again.
#[test]
fn a_body_that_moves_reports_one_change_then_quiet() {
    use mps_cosmos::arena::SharedArena;
    use rapier3d::prelude::{RigidBodyBuilder, RigidBodySet, Vector};

    let arena = SharedArena::new(4, 4).expect("arena alloc");
    let mut bodies = RigidBodySet::new();
    let handle = bodies.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::new(1.0, 2.0, 3.0))
            .build(),
    );
    arena.flush_all_bodies(&bodies);

    let base = arena.address() as *const u8;
    let flags = || unsafe {
        base.add(MPS_COSMOS_HEADER_SIZE + OFF_BODY_FLAGS)
            .cast::<u32>()
            .read_unaligned()
    };
    let slot_pos = || unsafe {
        let slot = base.add(MPS_COSMOS_HEADER_SIZE);
        (
            slot.add(8).cast::<f64>().read_unaligned(),
            slot.add(16).cast::<f64>().read_unaligned(),
            slot.add(24).cast::<f64>().read_unaligned(),
        )
    };
    assert_eq!(slot_pos(), (1.0, 2.0, 3.0));

    bodies
        .get_mut(handle)
        .unwrap()
        .set_translation(Vector::new(4.0, 5.0, 6.0), true);
    arena.flush_all_bodies(&bodies);
    assert_eq!(slot_pos(), (4.0, 5.0, 6.0), "the slot followed the body");
    assert_eq!(
        flags() & MPS_COSMOS_BODY_SLOT_FLAG_CHANGED,
        MPS_COSMOS_BODY_SLOT_FLAG_CHANGED,
        "the frame that moved the body is a change"
    );

    arena.flush_all_bodies(&bodies);
    assert_eq!(
        flags() & MPS_COSMOS_BODY_SLOT_FLAG_CHANGED,
        0,
        "the frame after it is not"
    );
}

/// The comparison is against the **immediately previous published frame**, not
/// against "any earlier state": returning to a payload two frames back is still
/// a change.
#[test]
fn returning_to_the_previous_payload_two_frames_back_is_a_change() {
    use mps_cosmos::arena::SharedArena;
    use rapier3d::prelude::{RigidBodyBuilder, RigidBodySet, Vector};

    let arena = SharedArena::new(4, 4).expect("arena alloc");
    let mut bodies = RigidBodySet::new();
    let handle = bodies.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::new(1.0, 0.0, 0.0))
            .build(),
    );
    arena.flush_all_bodies(&bodies);

    let base = arena.address() as *const u8;
    let flags = || unsafe {
        base.add(MPS_COSMOS_HEADER_SIZE + OFF_BODY_FLAGS)
            .cast::<u32>()
            .read_unaligned()
    };

    // A -> B sets the bit, and B is now the previous frame.
    bodies
        .get_mut(handle)
        .unwrap()
        .set_translation(Vector::new(2.0, 0.0, 0.0), true);
    arena.flush_all_bodies(&bodies);
    assert_ne!(flags() & MPS_COSMOS_BODY_SLOT_FLAG_CHANGED, 0);

    // B -> A *is* a change, even though A was published two frames ago.
    bodies
        .get_mut(handle)
        .unwrap()
        .set_translation(Vector::new(1.0, 0.0, 0.0), true);
    arena.flush_all_bodies(&bodies);
    assert_eq!(
        flags() & MPS_COSMOS_BODY_SLOT_FLAG_CHANGED,
        MPS_COSMOS_BODY_SLOT_FLAG_CHANGED,
        "returning to an older payload still differs from the previous frame"
    );

    // Publishing A again, however, is not.
    arena.flush_all_bodies(&bodies);
    assert_eq!(flags() & MPS_COSMOS_BODY_SLOT_FLAG_CHANGED, 0);
}

/// A slot no frame has written yet never claims a change.
#[test]
fn a_never_published_slot_reports_no_change() {
    use mps_cosmos::arena::SharedArena;
    use rapier3d::prelude::{RigidBodyBuilder, RigidBodySet, Vector};

    // Capacity four, one body: slots 1..3 are never published.
    let arena = SharedArena::new(4, 4).expect("arena alloc");
    let mut bodies = RigidBodySet::new();
    bodies.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::ZERO)
            .build(),
    );
    arena.flush_all_bodies(&bodies);
    arena.flush_all_bodies(&bodies);

    let base = arena.address() as *const u8;
    unsafe {
        for index in 1..4usize {
            let slot =
                base.add(MPS_COSMOS_HEADER_SIZE + index * MPS_COSMOS_BODY_SLOT_STRIDE as usize);
            let flags = slot.add(OFF_BODY_FLAGS).cast::<u32>().read_unaligned();
            assert_eq!(flags, 0, "slot {index} was never published");
        }
        // The published one is quiet on the second frame, which also proves the
        // loop above is reading the right word.
        let slot = base.add(MPS_COSMOS_HEADER_SIZE);
        assert_eq!(slot.add(OFF_BODY_FLAGS).cast::<u32>().read_unaligned(), 0);
    }
}

/// The bit covers the whole record, not just the pose: changing only the block
/// tail (the sector chunk) on an otherwise unmoved body is still a change.
#[test]
fn the_change_bit_covers_the_block_tail_not_just_the_pose() {
    use mps_cosmos::arena::{ChunkRef, SharedArena};
    use rapier3d::prelude::{RigidBodyBuilder, RigidBodySet, Vector};

    let arena = SharedArena::new(4, 4).expect("arena alloc");
    let mut bodies = RigidBodySet::new();
    let handle = bodies.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::ZERO)
            .build(),
    );

    let chunk = SectorIndex::new(1, 2, 3);
    arena.flush_all_bodies(&bodies);
    let base = arena.address() as *const u8;
    let flags = || unsafe {
        base.add(MPS_COSMOS_HEADER_SIZE + OFF_BODY_FLAGS)
            .cast::<u32>()
            .read_unaligned()
    };

    // Same pose, different block tail.
    arena.flush_all_bodies_with_chunks(&bodies, &|h| {
        if h == handle {
            ChunkRef {
                sector: Some((chunk, 53)),
                domain: None,
                hidden: false,
            }
        } else {
            ChunkRef::EMPTY
        }
    });
    assert_eq!(
        flags() & MPS_COSMOS_BODY_SLOT_FLAG_CHANGED,
        MPS_COSMOS_BODY_SLOT_FLAG_CHANGED,
        "a block-tail change must set the bit even when the pose is identical"
    );

    // And the same tail again is quiet.
    arena.flush_all_bodies_with_chunks(&bodies, &|h| {
        if h == handle {
            ChunkRef {
                sector: Some((chunk, 53)),
                domain: None,
                hidden: false,
            }
        } else {
            ChunkRef::EMPTY
        }
    });
    assert_eq!(flags() & MPS_COSMOS_BODY_SLOT_FLAG_CHANGED, 0);
}
