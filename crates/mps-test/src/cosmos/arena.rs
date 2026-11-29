//! `mps_cosmos::arena` 镜像测试 —— 布局不变量守护（零拷贝 ABI 的"模板契约"）。
//!
//! 真正的命令环→状态回读端到端往返在 `ffi.rs` 的 `arena_*` 用例里（直接对
//! arena 共享内存做 native-order 读写，等价于 Java 侧 `ByteBuffer` 映射）。本
//! 文件只守护**布局常量自身的一致性**——任一偏移/步长被改错都会先在这里炸，
//! 比端到端用例更早暴露 ABI 回归：
//! 1. body 槽步长 ≥ 槽内容（gen 8B + pos 24B + vel 24B + angvel 24B + 尾 16B）；
//! 2. 命令槽步长 = 5 × u64（cmd_type, body_index, a0, a1, a2）；
//! 3. header 偏移表不越界（落在 128B header 内）；
//! 4. 命令环基地址（header 在 `new` 时写入的 `OFF_CMD_RING`）随容量连续排布，
//!    与 `flush_all_bodies` 实际写入的区域一致。

#![cfg(test)]

use mps_cosmos::arena::{
    ARENA_MAGIC, ARENA_VERSION, BODY_SLOT_STRIDE, CMD_SLOT_STRIDE, HEADER_SIZE, MAX_ARENA_BODIES,
    MAX_ARENA_COMMANDS, MAX_ARENA_TOTAL_BYTES, OFF_BODY_COUNT, OFF_BODY_DOMAIN_EDGE_EXP,
    OFF_BODY_DOMAIN_INDEX, OFF_BODY_SECTOR_EDGE_EXP, OFF_BODY_SECTOR_INDEX, OFF_BODY_SLOT_BASE,
    OFF_CMD_RING, OFF_CMD_WRITE,
};
use mps_cosmos::domain::DOMAIN_INDEX_BYTES;
use mps_cosmos::sector::{SECTOR_INDEX_BYTES, SectorIndex};

#[test]
#[allow(clippy::assertions_on_constants)]
fn arena_layout_constants_are_self_consistent() {
    // 128B header 之后紧跟 body 槽；body 槽步长必须容纳槽内容：
    // gen(u64=8) + pos(3×f64=24) + vel(3×f64=24) + angvel(3×f64=24)
    // + body_type(u32) + sleeping(u32) + user_data(u64) = 8+24+24+24+4+4+8 = 96；
    // v2（ADR-0055）再加 48 字节星域索引（3 × i128 大端补码）+ edge_exp(u32)
    // + 对齐填充 → 160。
    assert_eq!(BODY_SLOT_STRIDE, 256, "body slot stride");
    // 命令槽 = 5 × u64（cmd_type, body_index, a0, a1, a2）= 40。
    assert_eq!(CMD_SLOT_STRIDE, 40, "cmd slot stride");

    // header 偏移表全部落在 128B header 内。
    assert!(OFF_BODY_COUNT < HEADER_SIZE);
    assert!(OFF_CMD_WRITE < HEADER_SIZE);
    assert!(OFF_CMD_RING < HEADER_SIZE);
    assert_eq!(
        OFF_BODY_SLOT_BASE, HEADER_SIZE,
        "body slots start at header end"
    );

    // magic / version 非零且为稳定标识。
    assert_ne!(ARENA_MAGIC, 0);
    // v3（ADR-0056）：body 槽再加宇宙域索引（96B + edge_exp），布局变了就升版本。
    assert_eq!(ARENA_VERSION, 3);
    // 星域区块字段必须落在槽内，且不与他人重叠。
    assert!(OFF_BODY_SECTOR_INDEX + SECTOR_INDEX_BYTES <= OFF_BODY_SECTOR_EDGE_EXP);
    assert!(OFF_BODY_SECTOR_EDGE_EXP + 4 <= BODY_SLOT_STRIDE as usize);
    assert_eq!(SECTOR_INDEX_BYTES, 48, "3 × 16 字节大端补码");
    // 宇宙域字段：96 字节，紧跟保留区之后，末尾不越界。
    assert_eq!(DOMAIN_INDEX_BYTES, 96, "3 × 32 字节大端补码");
    assert!(OFF_BODY_DOMAIN_EDGE_EXP + 4 <= OFF_BODY_DOMAIN_INDEX);
    assert!(OFF_BODY_DOMAIN_INDEX + DOMAIN_INDEX_BYTES <= BODY_SLOT_STRIDE as usize);
}

#[test]
#[allow(clippy::assertions_on_constants)]
fn arena_capacity_bounds_are_sane() {
    assert!(MAX_ARENA_BODIES > 0);
    assert!(MAX_ARENA_COMMANDS > 0);
    // 256 MiB 上限必须 ≤ i32::MAX（Java `ByteBuffer.capacity()` 为 int）。
    assert!(MAX_ARENA_TOTAL_BYTES <= i32::MAX as usize);
}

#[test]
fn arena_ring_base_follows_body_slots_contiguously() {
    // 构造一个 arena，校验命令环基地址 = body_slots 末尾 + body_handle_map(8B/体)。
    let arena = mps_cosmos::arena::SharedArena::new(8, 8).expect("arena alloc");
    let addr = arena.address();
    unsafe {
        let base = addr as *const u8;
        let cmd_ring_base = (base.add(OFF_CMD_RING) as *const u64).read_unaligned() as usize;
        let expected = HEADER_SIZE + 8 * BODY_SLOT_STRIDE as usize + 8 * 8;
        assert_eq!(cmd_ring_base, expected, "cmd ring base offset");
    }
}

/// P2（2026-09 多线程适配）——`flush_all_bodies` 并行分支（≥ 512 体）与串行
/// 语义一致：600 个刚体 flush 后逐槽回读，位置/速度/handle-map/header 活跃数
/// 必须与刚体状态逐值一致（槽互不重叠，并行写与串行写逐位相同）。
#[test]
fn flush_all_bodies_parallel_matches_body_state() {
    use mps_cosmos::arena::SharedArena;
    use rapier3d::prelude::{RigidBodyBuilder, RigidBodySet, Vector};

    const N: usize = 600; // ≥ FLUSH_PARALLEL_MIN(512) → rayon 并行分支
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
        // header 活跃数（OFF_BODY_COUNT = 32）。
        let count = base.add(OFF_BODY_COUNT).cast::<u32>().read_unaligned();
        assert_eq!(count as usize, N, "header body count");

        // handle-map（body_slots 之后，8B/体）+ 逐槽 pos/vel 回读。
        let handle_map = base.add(HEADER_SIZE + N * BODY_SLOT_STRIDE as usize);
        for (i, (h, pos, vel)) in expect.iter().enumerate() {
            let slot = base.add(HEADER_SIZE + i * BODY_SLOT_STRIDE as usize);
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

/// **星域区块**按体记录在 arena 槽里（[ADR-0055]）：48 字节大端补码 + `edge_exp`。
///
/// 这条钉的是「按区块记录」的落地：宿主映射 `ByteBuffer` 后用
/// `new BigInteger(byte[16])` 直接读出区块索引，不需要任何自定义解码。
///
/// [ADR-0055]: ../../../../docs/adr/0055-sector-lattice.md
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

    // h0 在区块内（负索引，考验补码），h1 不在任何区块。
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
        let slot0 = base.add(HEADER_SIZE);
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

        // 负索引必须是补码（首字节 0xFF），而不是「取绝对值 + 符号位」。
        assert_eq!(bytes[0], 0xFF, "big-endian two's complement for -3");

        // 不在区块内 → 哨兵。
        let slot1 = base.add(HEADER_SIZE + BODY_SLOT_STRIDE as usize);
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
            let slot = unsafe { base.add(HEADER_SIZE + slot_index * BODY_SLOT_STRIDE as usize) };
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
            let slot = unsafe { base.add(HEADER_SIZE + slot_index * BODY_SLOT_STRIDE as usize) };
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
                let slot =
                    unsafe { base.add(ring_offset + index as usize * CMD_SLOT_STRIDE as usize) };
                unsafe {
                    (slot as *mut u32).write_unaligned(2);
                    (slot.add(8) as *mut u32).write_unaligned(index);
                    (slot.add(16) as *mut f64).write_unaligned(batch as f64);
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
            let observed = commands[0].2 as usize;
            assert!(observed < BATCHES as usize);
            assert!(commands.iter().all(|command| command.2 == observed as f64));
            assert!(!seen[observed], "batch {observed} drained twice");
            seen[observed] = true;
            break;
        }
    }
    producer.join().unwrap();
    assert!(seen.into_iter().all(|value| value));
}
