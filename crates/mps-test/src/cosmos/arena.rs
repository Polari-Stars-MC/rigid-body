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
    ARENA_VERSION, MPS_COSMOS_ARENA_MAGIC, MPS_COSMOS_BODY_SLOT_STRIDE, MPS_COSMOS_CMD_SLOT_STRIDE,
    MPS_COSMOS_HEADER_SIZE, MPS_COSMOS_MAX_ARENA_BODIES, MPS_COSMOS_MAX_ARENA_COMMANDS,
    MPS_COSMOS_MAX_ARENA_TOTAL_BYTES, OFF_BODY_COUNT, OFF_BODY_DOMAIN_EDGE_EXP,
    OFF_BODY_DOMAIN_INDEX, OFF_BODY_SECTOR_EDGE_EXP, OFF_BODY_SECTOR_INDEX, OFF_BODY_SLOT_BASE,
    OFF_CMD_RING, OFF_CMD_WRITE,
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
    assert_eq!(ARENA_VERSION, 4);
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
    // The 256 MiB cap must be <= i32::MAX (Java `ByteBuffer.capacity()` is an int).
    assert!(MPS_COSMOS_MAX_ARENA_TOTAL_BYTES <= i32::MAX as usize);
}

#[test]
fn arena_ring_base_follows_body_slots_contiguously() {
    // Build an arena and check that the command ring base = end of body_slots + body_handle_map (8B/body).
    let arena = mps_cosmos::arena::SharedArena::new(8, 8).expect("arena alloc");
    let addr = arena.address();
    unsafe {
        let base = addr as *const u8;
        let cmd_ring_base = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
        let expected = MPS_COSMOS_HEADER_SIZE + 8 * MPS_COSMOS_BODY_SLOT_STRIDE as usize + 8 * 8;
        assert_eq!(cmd_ring_base, expected, "cmd ring base offset");
    }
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
