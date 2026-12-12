//! Mirror of `mps_arena::publish`: the record-driven publisher, exercised.
//!
//! The `mode_abi` mirror pins the contract's layout and names. This module is the
//! behavioural half, and it needs something the contract alone cannot provide: an
//! arena to write into. Every test here builds a real [`Arena`](mps_arena::Arena),
//! fills records through the vtable exactly as a host would, calls the exported
//! entry and then reads the bytes back out of the slot — the same read a Java or C
//! host performs.
//!
//! The assertions that matter, and why each one is here:
//!
//! * **the slot carries the record** — a frame is only useful if the pose, both
//!   velocities, the kind/sleep words, `user_data` and the opaque tail land at the
//!   offsets the published body-slot table names;
//! * **the library and the in-tree writer agree byte for byte** — this is the
//!   claim that makes "the library executes the publisher" a fact: the same
//!   numbers, written by both writers, produce identical 144-byte slots including
//!   the generation and the changed bit;
//! * **the frame bookkeeping is the in-tree rule** — the count is published, a
//!   shrunken frame reclaims `[active .. previous)`, and the frame counter ends
//!   even (odd while the frame is open);
//! * **refusals are specific and write nothing** — a bad configuration, a record
//!   the slot cannot carry and a host callback that answers nonsense each produce
//!   their own code, with the count and the frame counter untouched.
//!
//! There is deliberately no "a panicking host callback is caught" test: a panic
//! inside an `extern "C" fn` aborts the process before the entry's barrier could
//! see it, so the contract's rule is that a host callback must not panic — the
//! host wraps its own callbacks (the `mps-core` provider does, with `ffi_guard`).

#[cfg(test)]
mod tests {
    use core::ffi::c_void;

    use mps_arena::header::{
        BODY_SLOT_FLAG_CHANGED, BODY_SLOT_FLAGS_OFFSET, COLLIDER_SLOT_FLAG_CHANGED,
        COLLIDER_SLOT_FLAGS_OFFSET, JOINT_FLAG_CHANGED, OFF_BODY_COUNT, OFF_COLLIDER_COUNT,
        OFF_COLLIDER_SLOTS, OFF_JOINT_COUNT, OFF_JOINT_FLAGS, OFF_JOINT_RESERVED, OFF_JOINT_SLOTS,
    };
    use mps_arena::publish::{
        BODY_TAIL_CAPACITY, BODY_TAIL_OFFSET, COLLIDER_TAIL_CAPACITY, COLLIDER_TAIL_OFFSET,
        FLAVOUR_RIGID_BODIES, JOINT_TAIL_CAPACITY, JOINT_TAIL_OFFSET, MpsBodySlotV1,
        MpsColliderSlotV1, MpsJointSlotV1, MpsPublisherConfigV1, MpsPublisherHostV1,
        PUBLISH_BAD_CONFIG, PUBLISH_BAD_RECORD, PUBLISH_HOST_ERROR, PUBLISH_NULL_POINTER,
        PUBLISH_OK, PUBLISHER_ABI_VERSION,
    };
    use mps_arena::{Arena, ArenaSpec};

    /// The rigid-body arena geometry, written out so a change to it fails here
    /// rather than silently moving what the publisher addresses.
    fn spec() -> ArenaSpec {
        ArenaSpec {
            magic: 0x4D50535F4152454E,
            version: 7,
            header_size: 176,
            body_slot_stride: 144,
            collider_slot_stride: 96,
            cmd_slot_stride: 64,
            event_slot_stride: 64,
            max_bodies: 100_000_000,
            max_colliders: 100_000_000,
            collider_side: true,
            max_events: 100_000_000,
            max_commands: 100_000_000,
            max_joints: 16_384,
            joint_slot_stride: 128,
            body_cold_slot_stride: 64,
            segment_bytes: 1024 * 1024 * 1024,
            max_segments: 1024,
            max_total_bytes: 1024 * 1024 * 1024 * 1024,
            flag_segmented: 1,
        }
    }

    /// The publisher configuration the rigid-body layout needs: bodies only, so it
    /// is the frame version 2 published.
    fn config() -> MpsPublisherConfigV1 {
        MpsPublisherConfigV1 {
            abi_version: PUBLISHER_ABI_VERSION,
            flavour: FLAVOUR_RIGID_BODIES,
            header_bytes: 176,
            body_slot_stride: 144,
            flags_offset: BODY_SLOT_FLAGS_OFFSET as u32,
            frame_generation_offset: 128,
            body_count_offset: OFF_BODY_COUNT as u32,
            reserved0: 0,
            reserved: [0; 2],
            ..no_optional_regions()
        }
    }

    /// A configuration with neither optional region declared: the version-2 frame
    /// of a host that has not asked for colliders or joints.
    fn no_optional_regions() -> MpsPublisherConfigV1 {
        MpsPublisherConfigV1 {
            abi_version: PUBLISHER_ABI_VERSION,
            flavour: 0,
            header_bytes: 0,
            body_slot_stride: 0,
            flags_offset: 0,
            frame_generation_offset: 0,
            body_count_offset: 0,
            reserved0: 0,
            reserved: [0; 2],
            collider_slots_offset: 0,
            collider_slot_stride: 0,
            collider_flags_offset: 0,
            collider_count_offset: 0,
            collider_capacity: 0,
            joint_slots_offset: 0,
            joint_slot_stride: 0,
            joint_flags_offset: 0,
            joint_count_offset: 0,
            joint_capacity: 0,
            reserved_v3: [0; 2],
        }
    }

    /// [`config`] plus the collider and joint regions of the arena [`spec`]
    /// builds: the whole frame, in one window.
    ///
    /// Everything about the two regions comes from the arena itself — the bases
    /// from its header, the strides from its spec, the capacities from the object —
    /// so the fixture cannot describe a region the arena does not have. That is
    /// also why the arena passed here must be built with a collider capacity (see
    /// [`full_arena`]).
    fn full_config(arena: &Arena) -> MpsPublisherConfigV1 {
        let spec = arena.spec();
        assert!(
            arena.header_u64(OFF_COLLIDER_SLOTS) > 0,
            "the fixture arena must reserve a collider region"
        );
        assert!(
            arena.header_u64(OFF_JOINT_SLOTS) > 0,
            "the fixture arena must reserve a joint region"
        );
        MpsPublisherConfigV1 {
            collider_slots_offset: arena.header_u64(OFF_COLLIDER_SLOTS),
            collider_slot_stride: spec.collider_slot_stride,
            collider_flags_offset: COLLIDER_SLOT_FLAGS_OFFSET as u32,
            collider_count_offset: OFF_COLLIDER_COUNT as u32,
            collider_capacity: arena.max_colliders(),
            joint_slots_offset: arena.header_u64(OFF_JOINT_SLOTS),
            joint_slot_stride: spec.joint_slot_stride,
            joint_flags_offset: OFF_JOINT_FLAGS as u32,
            joint_count_offset: OFF_JOINT_COUNT as u32,
            joint_capacity: arena.max_joints(),
            ..config()
        }
    }

    /// A four-body, four-collider arena: the fixture every region-level test uses,
    /// because it is the smallest layout that has all three regions.
    fn full_arena() -> Arena {
        Arena::new(spec(), 4, 4, 0, 0).expect("arena creation failed")
    }

    /// One `u32` word of the arena at `offset`.
    fn arena_u32(arena: &Arena, offset: usize) -> u32 {
        // SAFETY: `offset` is inside the arena the caller names.
        unsafe { (arena.as_ptr().add(offset) as *const u32).read_unaligned() }
    }

    /// One `u64` word of the arena at `offset`.
    fn arena_u64(arena: &Arena, offset: usize) -> u64 {
        // SAFETY: as `arena_u32`.
        unsafe { (arena.as_ptr().add(offset) as *const u64).read_unaligned() }
    }

    /// Byte offset of collider slot `index` (the base comes from the header, the
    /// stride from the spec, exactly as a host computes it).
    fn collider_slot_offset(arena: &Arena, index: u32) -> usize {
        arena.header_u64(OFF_COLLIDER_SLOTS) as usize
            + index as usize * arena.spec().collider_slot_stride as usize
    }

    /// Byte offset of joint record `index`.
    fn joint_slot_offset(arena: &Arena, index: u32) -> usize {
        arena.header_u64(OFF_JOINT_SLOTS) as usize
            + index as usize * arena.spec().joint_slot_stride as usize
    }

    /// Every byte of a region, from its base to the end of its last slot.
    fn region_bytes(arena: &Arena, base: usize, len: usize) -> Vec<u8> {
        // SAFETY: `base .. base + len` is a region of the arena this test owns.
        unsafe { std::slice::from_raw_parts(arena.as_ptr().add(base), len).to_vec() }
    }

    /// A collider record with a recognisable payload and a full-length tail.
    ///
    /// The tail bytes are the published collider-slot table's payload: parent index
    /// at 0, its reserved word at 4 (zero), the pose at 8, the three material words
    /// at 32/40/48 and the four collider words at 56..72. Writing them here is what
    /// lets the in-tree comparison below say the same numbers the record carries.
    fn collider_record(index: u32) -> MpsColliderSlotV1 {
        let mut record = MpsColliderSlotV1::ZEROED;
        record.index = index;
        // The whole payload of the arena's 96-byte collider slot: everything from
        // the byte behind the seqlock generation up to the flags word.
        record.tail_len = (COLLIDER_SLOT_FLAGS_OFFSET - COLLIDER_TAIL_OFFSET) as u32;
        assert!((record.tail_len as usize) <= COLLIDER_TAIL_CAPACITY);
        let values: [(usize, [u8; 8]); 8] = [
            (8, 1.5f64.to_ne_bytes()),
            (16, (-2.5f64).to_ne_bytes()),
            (24, 3.25f64.to_ne_bytes()),
            (32, 0.75f64.to_ne_bytes()),
            (40, 0.25f64.to_ne_bytes()),
            (48, 1000.0f64.to_ne_bytes()),
            // sensor | active_events | memberships | filter, as two words.
            (56, [1, 0, 0, 0, 3, 0, 0, 0]),
            (64, [0b1010, 0, 0, 0, 0b0101, 0, 0, 0]),
        ];
        for (at, bytes) in values {
            record.tail[at..at + 8].copy_from_slice(&bytes);
        }
        // parent_body_index: 7, and its reserved word stays zero.
        record.tail[0..4].copy_from_slice(&7u32.to_ne_bytes());
        record
    }

    /// A joint record with a recognisable payload and a full-length tail.
    fn joint_record(index: u32) -> MpsJointSlotV1 {
        let mut record = MpsJointSlotV1::ZEROED;
        record.index = index;
        // "enabled" plus "this record holds a published joint", which is what the
        // in-tree writer publishes in the same word.
        record.flags = mps_arena::header::JOINT_FLAG_ENABLED | mps_arena::header::JOINT_FLAG_VALID;
        // The whole payload of the arena's 128-byte joint record: the shared prefix
        // in front of the flags word plus everything behind it up to the reserved
        // tail.
        record.tail_len =
            (OFF_JOINT_FLAGS - JOINT_TAIL_OFFSET + OFF_JOINT_RESERVED - OFF_JOINT_FLAGS - 4) as u32;
        assert!((record.tail_len as usize) <= JOINT_TAIL_CAPACITY);
        record.tail[0..8].copy_from_slice(&0x1234_5678_9ABC_DEF0u64.to_ne_bytes());
        record.tail[8..12].copy_from_slice(&1u32.to_ne_bytes());
        record.tail[12..20].copy_from_slice(&11u64.to_ne_bytes());
        record.tail[20..28].copy_from_slice(&22u64.to_ne_bytes());
        for (component, value) in [0.5f64, 0.0, 0.0].into_iter().enumerate() {
            let at = 28 + component * 8;
            record.tail[at..at + 8].copy_from_slice(&value.to_ne_bytes());
        }
        for (component, value) in [-0.5f64, 0.0, 0.0].into_iter().enumerate() {
            let at = 52 + component * 8;
            record.tail[at..at + 8].copy_from_slice(&value.to_ne_bytes());
        }
        for (component, value) in [0.25f64, -0.125, 0.0625].into_iter().enumerate() {
            let at = 76 + component * 8;
            record.tail[at..at + 8].copy_from_slice(&value.to_ne_bytes());
        }
        record.tail[100..104].copy_from_slice(&1u32.to_ne_bytes());
        record
    }

    /// The in-tree twin of [`collider_record`]: the same numbers through
    /// `Arena::flush_collider`.
    fn flush_collider_in_tree(arena: &Arena, record: &MpsColliderSlotV1) {
        arena.flush_collider(
            record.index,
            7,
            f64::from_ne_bytes(record.tail[8..16].try_into().unwrap()),
            f64::from_ne_bytes(record.tail[16..24].try_into().unwrap()),
            f64::from_ne_bytes(record.tail[24..32].try_into().unwrap()),
            f64::from_ne_bytes(record.tail[32..40].try_into().unwrap()),
            f64::from_ne_bytes(record.tail[40..48].try_into().unwrap()),
            f64::from_ne_bytes(record.tail[48..56].try_into().unwrap()),
            u32::from_ne_bytes(record.tail[56..60].try_into().unwrap()),
            u32::from_ne_bytes(record.tail[60..64].try_into().unwrap()),
            u32::from_ne_bytes(record.tail[64..68].try_into().unwrap()),
            u32::from_ne_bytes(record.tail[68..72].try_into().unwrap()),
        );
    }

    /// The in-tree twin of [`joint_record`]: the same numbers through
    /// `Arena::flush_joint`.
    fn flush_joint_in_tree(arena: &Arena, record: &MpsJointSlotV1) {
        let wide = |at: usize| f64::from_ne_bytes(record.tail[at..at + 8].try_into().unwrap());
        arena.flush_joint(
            record.index,
            u64::from_ne_bytes(record.tail[0..8].try_into().unwrap()),
            u32::from_ne_bytes(record.tail[8..12].try_into().unwrap()),
            record.flags,
            u64::from_ne_bytes(record.tail[12..20].try_into().unwrap()),
            u64::from_ne_bytes(record.tail[20..28].try_into().unwrap()),
            [wide(28), wide(36), wide(44)],
            [wide(52), wide(60), wide(68)],
            [wide(76), wide(84), wide(92)],
            u32::from_ne_bytes(record.tail[100..104].try_into().unwrap()),
        );
    }

    /// A 256-byte body slot with its flags word at 152: the widest geometry in
    /// the workspace, and the one that puts payload on **both** sides of the
    /// flags word.
    ///
    /// It is the shape, not a flavour: the cosmos record is 256 bytes with its
    /// flags word at 152 but keeps a handle at `0..8` instead of a seqlock
    /// generation and orders its fields differently, so it is **not** published
    /// through this driver (see `devlog/POA.md`). The geometry is enough to test
    /// the tail rule, which is what this fixture is for.
    fn wide_spec() -> ArenaSpec {
        let mut spec = spec();
        spec.body_slot_stride = 256;
        spec
    }

    /// The configuration of [`wide_spec`]: the wide slot, the flags word at 152.
    fn wide_config() -> MpsPublisherConfigV1 {
        MpsPublisherConfigV1 {
            abi_version: PUBLISHER_ABI_VERSION,
            flavour: FLAVOUR_RIGID_BODIES,
            header_bytes: 176,
            body_slot_stride: 256,
            flags_offset: 152,
            frame_generation_offset: 128,
            body_count_offset: OFF_BODY_COUNT as u32,
            reserved0: 0,
            reserved: [0; 2],
            ..no_optional_regions()
        }
    }

    /// The host state behind the `context` pointer: what a real host would keep.
    ///
    /// It carries one record list per region, the walk positions answered with
    /// `0` (skip) per region, the failure switches, and a log of which region the
    /// driver asked about first, so the one-frame order is observable and not just
    /// claimed.
    #[derive(Default)]
    struct Frame {
        records: Vec<MpsBodySlotV1>,
        collider_records: Vec<MpsColliderSlotV1>,
        joint_records: Vec<MpsJointSlotV1>,
        /// Walk positions answered with `0` (skip) instead of a record.
        skip: Vec<u32>,
        skip_collider: Vec<u32>,
        skip_joint: Vec<u32>,
        /// When set, the matching `*_count` answers non-zero (a host-side failure).
        fail_count: bool,
        fail_collider_count: bool,
        fail_joint_count: bool,
        /// When set, `body_slot` / `collider_slot` answer `-2` (neither 0 nor 1).
        fail_slot: Option<u32>,
        fail_collider_slot: Option<u32>,
        began: u32,
        ended: u32,
        /// One letter per `*_count` call, in the order they ran: `b`, `c`, `j`.
        order: Vec<u8>,
    }

    fn frame_with(records: Vec<MpsBodySlotV1>) -> Frame {
        Frame {
            records,
            ..Frame::default()
        }
    }

    extern "C" fn frame_begin(context: *mut c_void) {
        // SAFETY: every call of the entry in this module passes a live `Frame`.
        let frame = unsafe { &mut *(context as *mut Frame) };
        frame.began += 1;
    }

    extern "C" fn frame_end(context: *mut c_void) {
        // SAFETY: see `frame_begin`.
        let frame = unsafe { &mut *(context as *mut Frame) };
        frame.ended += 1;
    }

    extern "C" fn body_count(context: *mut c_void, out: *mut u32) -> i32 {
        // SAFETY: see `frame_begin`, and the entry always passes its own word.
        let frame = unsafe { &mut *(context as *mut Frame) };
        frame.order.push(b'b');
        if frame.fail_count {
            return 7;
        }
        unsafe { out.write(frame.records.len() as u32) };
        0
    }

    extern "C" fn body_slot(context: *mut c_void, index: u32, out: *mut MpsBodySlotV1) -> i32 {
        // SAFETY: see `frame_begin`, and the entry always passes a record it owns.
        let frame = unsafe { &*(context as *const Frame) };
        if frame.fail_slot == Some(index) {
            return -2;
        }
        if frame.skip.contains(&index) {
            return 0;
        }
        let Some(record) = frame.records.get(index as usize) else {
            return -1;
        };
        unsafe { out.write(*record) };
        1
    }

    extern "C" fn collider_count(context: *mut c_void, out: *mut u32) -> i32 {
        // SAFETY: see `body_count`.
        let frame = unsafe { &mut *(context as *mut Frame) };
        frame.order.push(b'c');
        if frame.fail_collider_count {
            return 7;
        }
        unsafe { out.write(frame.collider_records.len() as u32) };
        0
    }

    extern "C" fn collider_slot(
        context: *mut c_void,
        index: u32,
        out: *mut MpsColliderSlotV1,
    ) -> i32 {
        // SAFETY: see `body_slot`.
        let frame = unsafe { &*(context as *const Frame) };
        if frame.fail_collider_slot == Some(index) {
            return -2;
        }
        if frame.skip_collider.contains(&index) {
            return 0;
        }
        let Some(record) = frame.collider_records.get(index as usize) else {
            return -1;
        };
        unsafe { out.write(*record) };
        1
    }

    extern "C" fn joint_count(context: *mut c_void, out: *mut u32) -> i32 {
        // SAFETY: see `body_count`.
        let frame = unsafe { &mut *(context as *mut Frame) };
        frame.order.push(b'j');
        if frame.fail_joint_count {
            return 7;
        }
        unsafe { out.write(frame.joint_records.len() as u32) };
        0
    }

    extern "C" fn joint_slot(context: *mut c_void, index: u32, out: *mut MpsJointSlotV1) -> i32 {
        // SAFETY: see `body_slot`.
        let frame = unsafe { &*(context as *const Frame) };
        if frame.skip_joint.contains(&index) {
            return 0;
        }
        let Some(record) = frame.joint_records.get(index as usize) else {
            return -1;
        };
        unsafe { out.write(*record) };
        1
    }

    fn host() -> MpsPublisherHostV1 {
        MpsPublisherHostV1 {
            frame_begin: Some(frame_begin),
            frame_end: Some(frame_end),
            body_count: Some(body_count),
            body_slot: Some(body_slot),
            reserved: [0; 2],
            collider_count: Some(collider_count),
            collider_slot: Some(collider_slot),
            joint_count: Some(joint_count),
            joint_slot: Some(joint_slot),
            reserved_v3: [0; 2],
        }
    }

    /// The same vtable without the four optional callbacks: what a version-2 host
    /// passes, and all a frame with no optional region needs.
    fn body_only_host() -> MpsPublisherHostV1 {
        MpsPublisherHostV1 {
            collider_count: None,
            collider_slot: None,
            joint_count: None,
            joint_slot: None,
            ..host()
        }
    }

    /// Call the exported entry the way a host does: base pointer, length, the two
    /// structs and the opaque context.
    ///
    /// The `unsafe` is the caller's half of the contract: the arena object owns
    /// the buffer for the whole call, and the frame outlives the callbacks. Every
    /// test below reaches the entry through this one function, so the pointer
    /// contract is stated once.
    fn publish(
        arena: &Arena,
        config: &MpsPublisherConfigV1,
        host: &MpsPublisherHostV1,
        frame: &mut Frame,
    ) -> i32 {
        publish_bytes(arena, arena.size() as u64, config, host, frame)
    }

    /// [`publish`] with the length the host claims to have mapped.
    ///
    /// The pointer still addresses a whole live arena, so a test can describe a
    /// buffer that is shorter than the header without making the *test* read out
    /// of bounds: the length alone is the thing under test.
    fn publish_bytes(
        arena: &Arena,
        arena_bytes: u64,
        config: &MpsPublisherConfigV1,
        host: &MpsPublisherHostV1,
        frame: &mut Frame,
    ) -> i32 {
        // SAFETY: `arena` owns its buffer for the whole call, `config` and `host`
        // outlive it, and `frame` is a live local. `arena_bytes` is the host's
        // claim about the buffer, which is exactly what the driver validates.
        unsafe {
            mps_arena::publish::mps_arena_publish_frame_v1(
                arena.as_ptr().cast_mut(),
                arena_bytes,
                config,
                host,
                (frame as *mut Frame).cast::<c_void>(),
            )
        }
    }

    /// A record describing one known body, with a non-zero orientation tail so the
    /// tail bytes are part of every comparison.
    fn record(index: u32) -> MpsBodySlotV1 {
        let mut record = MpsBodySlotV1::ZEROED;
        record.index = index;
        record.body_type = 0;
        record.sleeping = 1;
        record.user_data = 0x1122_3344_5566_7788;
        record.position = [1.5, -2.5, 3.25];
        record.linvel = [0.5, 1.5, -0.5];
        record.angvel = [2.0, -1.0, 0.25];
        // The orientation the rigid-body flavour carries in its tail.
        for (component, value) in [0.0f64, 0.0, 0.5, 0.5].into_iter().enumerate() {
            let at = component * 8;
            record.tail[at..at + 8].copy_from_slice(&value.to_ne_bytes());
        }
        record.tail_len = 32;
        record
    }

    /// Read the flags word of one slot.
    fn slot_flags(arena: &Arena, index: u32) -> u32 {
        let slot = arena.body_slot_ptr(index);
        unsafe { (slot.add(BODY_SLOT_FLAGS_OFFSET) as *const u32).read_unaligned() }
    }

    /// Read the seqlock generation of one slot.
    fn slot_generation(arena: &Arena, index: u32) -> u64 {
        let slot = arena.body_slot_ptr(index);
        unsafe { (slot as *const u64).read_unaligned() }
    }

    /// One frame publishes the record at the offsets the body-slot table names.
    #[test]
    fn a_frame_publishes_the_record_the_contract_describes() {
        let arena = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        let mut frame = frame_with(vec![record(0)]);
        assert_eq!(publish(&arena, &config(), &host(), &mut frame), PUBLISH_OK);
        assert_eq!(frame.began, 1, "frame_begin runs once");
        assert_eq!(frame.ended, 1, "frame_end runs once");

        // The count and the frame window are the in-tree rules.
        assert_eq!(arena.header_u32(OFF_BODY_COUNT), 1);
        assert_eq!(arena.frame_generation(), 2, "begin + end leave an even 2");
        assert_eq!(arena.frame_generation() % 2, 0);

        let slot = arena.body_slot_ptr(0);
        assert_eq!(slot_generation(&arena, 0) % 2, 0);
        assert!(slot_generation(&arena, 0) > 0);
        // SAFETY: slot 0 of a 4-body arena, at the offsets the slot table pins.
        unsafe {
            assert_eq!((slot.add(8) as *const f64).read_unaligned(), 1.5);
            assert_eq!((slot.add(16) as *const f64).read_unaligned(), -2.5);
            assert_eq!((slot.add(24) as *const f64).read_unaligned(), 3.25);
            assert_eq!((slot.add(32) as *const f64).read_unaligned(), 0.5);
            assert_eq!((slot.add(40) as *const f64).read_unaligned(), 1.5);
            assert_eq!((slot.add(48) as *const f64).read_unaligned(), -0.5);
            assert_eq!((slot.add(56) as *const f64).read_unaligned(), 2.0);
            assert_eq!((slot.add(72) as *const f64).read_unaligned(), 0.25);
            assert_eq!((slot.add(80) as *const u32).read_unaligned(), 0);
            assert_eq!((slot.add(84) as *const u32).read_unaligned(), 1);
            assert_eq!(
                (slot.add(88) as *const u64).read_unaligned(),
                0x1122_3344_5566_7788
            );
            // The opaque tail, verbatim: the driver never interprets it.
            assert_eq!(
                (slot.add(BODY_TAIL_OFFSET) as *const f64).read_unaligned(),
                0.0
            );
            assert_eq!(
                (slot.add(BODY_TAIL_OFFSET + 16) as *const f64).read_unaligned(),
                0.5
            );
            assert_eq!(
                (slot.add(BODY_TAIL_OFFSET + 24) as *const f64).read_unaligned(),
                0.5
            );
            // The reserved tail behind the flags word is zero.
            for offset in (BODY_SLOT_FLAGS_OFFSET + 4)..144 {
                assert_eq!((slot.add(offset) as *const u8).read_unaligned(), 0);
            }
        }
        assert_eq!(
            slot_flags(&arena, 0) & BODY_SLOT_FLAG_CHANGED,
            BODY_SLOT_FLAG_CHANGED,
            "the first frame differs from the empty slot"
        );
    }

    /// A tail shorter than the space in front of the flags word publishes the
    /// bytes after it as zero, not as whatever the record happened to hold there.
    ///
    /// The record is 160 bytes wide but only `tail_len` of them are data; a host
    /// that poisons the rest (this test fills it with `0xFF`) must not be able to
    /// write past the part it declared, and must not leave the previous frame's
    /// bytes behind either.
    #[test]
    fn a_short_tail_publishes_zero_behind_it() {
        let arena = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        let mut short = record(0);
        short.tail = [0xFF; BODY_TAIL_CAPACITY];
        short.tail[..8].copy_from_slice(&1.0f64.to_ne_bytes());
        short.tail_len = 8;
        let mut frame = frame_with(vec![short]);
        assert_eq!(publish(&arena, &config(), &host(), &mut frame), PUBLISH_OK);

        let slot = arena.body_slot_ptr(0);
        // SAFETY: slot 0 is inside the capacity; the tail runs 96..128.
        unsafe {
            assert_eq!(
                (slot.add(BODY_TAIL_OFFSET) as *const f64).read_unaligned(),
                1.0,
                "the declared tail bytes are published"
            );
            for offset in (BODY_TAIL_OFFSET + 8)..BODY_SLOT_FLAGS_OFFSET {
                assert_eq!(
                    (slot.add(offset) as *const u8).read_unaligned(),
                    0,
                    "byte {offset} of the undeclared tail region is zero"
                );
            }
        }
    }

    /// A tail that straddles the flags word is published whole: the bytes in
    /// front of the word first, then the bytes behind it.
    ///
    /// This is the shape a 256-byte slot with its flags word at 152 has — 56
    /// bytes in front, 100 behind — and it is why the tail capacity is 160 rather
    /// than "the space in front of the flags word": the region the library does
    /// not model has two halves, and a flavour's payload can need both.
    #[test]
    fn a_tail_that_straddles_the_flags_word_is_published_whole() {
        let arena = Arena::new(wide_spec(), 4, 0, 0, 0).expect("arena creation failed");
        let mut wide = MpsBodySlotV1::ZEROED;
        wide.index = 0;
        wide.position = [1.0, 2.0, 3.0];
        // 56 + 100 = 156 bytes: a recognisable pattern so every published byte can
        // be traced to its tail offset.
        for (offset, byte) in wide.tail.iter_mut().take(156).enumerate() {
            *byte = (offset as u8).wrapping_add(1);
        }
        wide.tail_len = 156;
        let mut frame = frame_with(vec![wide]);
        assert_eq!(
            publish(&arena, &wide_config(), &host(), &mut frame),
            PUBLISH_OK
        );

        let slot = arena.body_slot_ptr(0);
        // SAFETY: slot 0 of a 4-body arena with a 256-byte stride.
        unsafe {
            for offset in 0..56 {
                assert_eq!(
                    (slot.add(BODY_TAIL_OFFSET + offset) as *const u8).read_unaligned(),
                    (offset as u8).wrapping_add(1),
                    "tail byte {offset} belongs in front of the flags word"
                );
            }
            for offset in 0..100 {
                assert_eq!(
                    (slot.add(156 + offset) as *const u8).read_unaligned(),
                    ((56 + offset) as u8).wrapping_add(1),
                    "tail byte {} belongs behind the flags word",
                    56 + offset
                );
            }
            // The flags word itself is the record format's, not the tail's.
            assert_eq!(
                (slot.add(152) as *const u32).read_unaligned() & BODY_SLOT_FLAG_CHANGED,
                BODY_SLOT_FLAG_CHANGED,
                "the flags word still carries the computed change bit"
            );
        }
    }

    /// The changed bit answers "differs from the previous published frame", on both
    /// paths, for a body that moves and one that does not.
    #[test]
    fn the_changed_bit_answers_the_previous_frame() {
        let arena = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        let mut frame = frame_with(vec![record(0)]);
        assert_eq!(publish(&arena, &config(), &host(), &mut frame), PUBLISH_OK);
        assert_ne!(
            slot_flags(&arena, 0) & BODY_SLOT_FLAG_CHANGED,
            0,
            "first publication differs from the empty slot"
        );

        // Same record again: byte-for-byte the previous frame, so the bit clears.
        frame.records[0] = record(0);
        assert_eq!(publish(&arena, &config(), &host(), &mut frame), PUBLISH_OK);
        assert_eq!(
            slot_flags(&arena, 0) & BODY_SLOT_FLAG_CHANGED,
            0,
            "an unchanged body does not claim a change"
        );

        // The body moves: the bit is back.
        frame.records[0].position = [1.75, -2.5, 3.25];
        assert_eq!(publish(&arena, &config(), &host(), &mut frame), PUBLISH_OK);
        assert_ne!(
            slot_flags(&arena, 0) & BODY_SLOT_FLAG_CHANGED,
            0,
            "a moved body claims the change"
        );
    }

    /// The library's slot bytes are the in-tree writer's slot bytes: same numbers,
    /// same generation, same flags.
    #[test]
    fn the_library_and_the_in_tree_writer_publish_the_same_bytes() {
        let in_tree = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        let library = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");

        let value = record(0);
        in_tree.flush_body(
            0,
            value.position[0],
            value.position[1],
            value.position[2],
            value.linvel[0],
            value.linvel[1],
            value.linvel[2],
            value.angvel[0],
            value.angvel[1],
            value.angvel[2],
            value.body_type,
            value.sleeping,
            value.user_data,
            // The orientation the record carries in its tail.
            f64::from_ne_bytes(value.tail[0..8].try_into().unwrap()),
            f64::from_ne_bytes(value.tail[8..16].try_into().unwrap()),
            f64::from_ne_bytes(value.tail[16..24].try_into().unwrap()),
            f64::from_ne_bytes(value.tail[24..32].try_into().unwrap()),
        );

        let mut frame = frame_with(vec![value]);
        assert_eq!(
            publish(&library, &config(), &host(), &mut frame),
            PUBLISH_OK
        );

        let in_tree_slot = in_tree.body_slot_ptr(0);
        let library_slot = library.body_slot_ptr(0);
        // SAFETY: both pointers address a whole slot inside their own arena.
        let in_tree_bytes = unsafe { std::slice::from_raw_parts(in_tree_slot, 144) };
        let library_bytes = unsafe { std::slice::from_raw_parts(library_slot, 144) };
        assert_eq!(
            in_tree_bytes, library_bytes,
            "the two publishers must produce identical 144-byte slots"
        );
        assert_eq!(slot_generation(&in_tree, 0), slot_generation(&library, 0));
        assert_eq!(slot_flags(&in_tree, 0), slot_flags(&library, 0));
    }

    /// The count and the reclaim range follow the in-tree `finish_body_flush` rule.
    #[test]
    fn a_shrunken_frame_reclaims_the_slots_it_no_longer_covers() {
        let arena = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        let mut frame = frame_with(vec![record(0), record(1), record(2)]);
        assert_eq!(publish(&arena, &config(), &host(), &mut frame), PUBLISH_OK);
        assert_eq!(arena.header_u32(OFF_BODY_COUNT), 3);
        for index in 0..3 {
            assert!(slot_generation(&arena, index) > 0);
        }

        // One body left: slots [1 .. 3) are reclaimed, and the count says one.
        let mut shrunken = frame_with(vec![record(0)]);
        assert_eq!(
            publish(&arena, &config(), &host(), &mut shrunken),
            PUBLISH_OK
        );
        assert_eq!(arena.header_u32(OFF_BODY_COUNT), 1);
        assert_eq!(
            slot_generation(&arena, 0) % 2,
            0,
            "the surviving slot was published again"
        );
        for index in 1..3 {
            assert_eq!(
                slot_generation(&arena, index),
                0,
                "slot {index} left the published window and must read as empty"
            );
        }
        // The frame counter moved twice per frame, and is even.
        assert_eq!(arena.frame_generation(), 4);
    }

    /// A configuration that does not describe a slot is refused before anything is
    /// written, and the refusal names the configuration.
    #[test]
    fn a_configuration_that_does_not_describe_a_slot_is_refused() {
        let arena = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        let mut cases: Vec<(&str, MpsPublisherConfigV1)> = Vec::new();

        let mut bad = config();
        bad.abi_version = PUBLISHER_ABI_VERSION + 1;
        cases.push(("a newer contract version", bad));

        let mut bad = config();
        bad.flags_offset = 140;
        bad.body_slot_stride = 140;
        cases.push(("a flags word outside the slot", bad));

        let mut bad = config();
        bad.header_bytes = 64;
        cases.push(("a header too small for the arena header", bad));

        let mut bad = config();
        bad.frame_generation_offset = 200;
        cases.push(("a frame counter outside the header", bad));

        let mut bad = config();
        bad.body_count_offset = 174;
        cases.push(("a body count outside the header", bad));

        let mut bad = config();
        bad.body_slot_stride = 512;
        bad.flags_offset = 500;
        cases.push(("a payload wider than the driver's buffer", bad));

        for (why, config) in cases {
            let mut frame = frame_with(vec![record(0)]);
            assert_eq!(
                publish(&arena, &config, &host(), &mut frame),
                PUBLISH_BAD_CONFIG,
                "{why} must be refused as a bad configuration"
            );
            assert_eq!(frame.began, 0, "{why}: no callback may run");
            assert_eq!(
                arena.header_u32(OFF_BODY_COUNT),
                0,
                "{why}: nothing written"
            );
            assert_eq!(arena.frame_generation(), 0, "{why}: no frame opened");
        }
    }

    /// A length that does not cover the header is refused *before* the driver
    /// reads a header word, so a host that describes an empty or truncated
    /// mapping cannot make the frame publisher read past the bytes it described.
    ///
    /// The pointer is a whole live arena on purpose: the *length* is the wrong
    /// part, which is what a host with a partly mapped buffer produces. Without
    /// the bound, `publish_frame` reads the arena's `max_bodies` word (arena
    /// offset 16) before it ever compares `arena_bytes` with the header, so a
    /// zero-length call is an out-of-bounds read of the host's buffer.
    #[test]
    fn a_length_shorter_than_the_header_is_refused_before_the_header_is_read() {
        let arena = full_arena();
        // `config().header_bytes` is the regional header (176 bytes) the layout
        // was built with; a buffer shorter than that cannot carry the words the
        // driver reads out of the header.
        let header_bytes = u64::from(config().header_bytes);
        for length in [0u64, 1, 8, 16, header_bytes / 2, header_bytes - 1] {
            let mut frame = frame_with(vec![record(0)]);
            assert_eq!(
                publish_bytes(&arena, length, &config(), &host(), &mut frame),
                PUBLISH_BAD_CONFIG,
                "a {length}-byte buffer cannot hold the {header_bytes}-byte header"
            );
            assert_eq!(frame.began, 0, "{length}: no frame callback may run");
            assert_eq!(frame.ended, 0, "{length}: no frame callback may run");
            assert_eq!(
                arena.header_u32(OFF_BODY_COUNT),
                0,
                "{length}: nothing may be written"
            );
            assert_eq!(
                arena.frame_generation(),
                0,
                "{length}: no frame may be opened"
            );
        }

        // The new bound is not a blanket refusal: a buffer that covers the header
        // and its slots still publishes the frame exactly as before.
        let mut frame = frame_with(vec![record(0)]);
        assert_eq!(publish(&arena, &config(), &host(), &mut frame), PUBLISH_OK);
        assert_eq!(arena.header_u32(OFF_BODY_COUNT), 1);
        assert_eq!(arena.frame_generation() % 2, 0, "the frame is closed again");
    }

    /// A record the slot cannot carry stops the frame at that record, and the
    /// refusal names the record.
    #[test]
    fn a_record_the_contract_cannot_carry_is_refused() {
        let arena = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");

        let mut too_long = record(0);
        // The rigid-body slot leaves 32 bytes in front of its flags word and 12
        // behind it, so 44 is the whole unmodelled region and 48 cannot fit.
        too_long.tail_len = 48;
        let mut frame = frame_with(vec![too_long]);
        assert_eq!(
            publish(&arena, &config(), &host(), &mut frame),
            PUBLISH_BAD_RECORD
        );
        assert_eq!(arena.frame_generation() % 2, 0, "the frame is closed again");
        assert_eq!(arena.header_u32(OFF_BODY_COUNT), 0);

        let mut unaligned = record(0);
        unaligned.tail_len = 30;
        let frame_start = arena.frame_generation();
        let mut frame = frame_with(vec![unaligned]);
        assert_eq!(
            publish(&arena, &config(), &host(), &mut frame),
            PUBLISH_BAD_RECORD
        );
        assert_eq!(arena.frame_generation(), frame_start + 2);

        // A record for a slot the published count does not cover is not a record
        // this frame may publish.
        let mut elsewhere = record(2);
        elsewhere.index = 2;
        let mut frame = frame_with(vec![elsewhere]);
        assert_eq!(
            publish(&arena, &config(), &host(), &mut frame),
            PUBLISH_BAD_RECORD,
            "count 1 cannot cover slot 2"
        );

        // The same slot accepts a tail that exactly fills the unmodelled region —
        // 32 bytes in front of the flags word plus 12 behind it — so the refusal
        // above is about the size, not about the offset rule.
        let full = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        let mut filling = record(0);
        filling.tail_len = 44;
        let mut frame = frame_with(vec![filling]);
        assert_eq!(
            publish(&full, &config(), &host(), &mut frame),
            PUBLISH_OK,
            "44 bytes is exactly the unmodelled region of the rigid-body slot"
        );
    }

    /// A host callback that answers something the contract does not define is
    /// reported as a host error, not smoothed over.
    #[test]
    fn a_host_callback_that_answers_nonsense_is_a_host_error() {
        let arena = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");

        let mut frame = frame_with(vec![record(0)]);
        frame.fail_count = true;
        assert_eq!(
            publish(&arena, &config(), &host(), &mut frame),
            PUBLISH_HOST_ERROR
        );
        assert_eq!(arena.frame_generation() % 2, 0);
        assert_eq!(arena.header_u32(OFF_BODY_COUNT), 0);

        let mut frame = frame_with(vec![record(0)]);
        frame.fail_slot = Some(0);
        assert_eq!(
            publish(&arena, &config(), &host(), &mut frame),
            PUBLISH_HOST_ERROR
        );
        assert_eq!(arena.header_u32(OFF_BODY_COUNT), 0);
    }

    /// A skipped walk position leaves the slot as it was, and the count still
    /// covers the indices the frame did publish.
    #[test]
    fn a_skipped_position_leaves_its_slot_alone() {
        let arena = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        let mut frame = frame_with(vec![record(0), record(1)]);
        assert_eq!(publish(&arena, &config(), &host(), &mut frame), PUBLISH_OK);
        let first_generation = slot_generation(&arena, 1);

        let mut skipping = frame_with(vec![record(0), record(1)]);
        skipping.skip = vec![1];
        assert_eq!(
            publish(&arena, &config(), &host(), &mut skipping),
            PUBLISH_OK
        );
        assert_eq!(
            slot_generation(&arena, 1),
            first_generation,
            "a skipped slot is not written at all"
        );
        assert_eq!(
            arena.header_u32(OFF_BODY_COUNT),
            2,
            "the count still covers the index the frame skipped"
        );
    }

    /// The three pointer arguments are checked before anything is dereferenced.
    #[test]
    fn null_arguments_are_refused() {
        let arena = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        let config = config();
        let host = host();
        let mut frame = frame_with(vec![record(0)]);
        let context = (&mut frame as *mut Frame).cast::<c_void>();

        // SAFETY: every call below owns or points at a live value; the null case
        // is the one under test and is refused before any dereference.
        let (null_arena, null_config, null_host) = unsafe {
            (
                mps_arena::publish::mps_arena_publish_frame_v1(
                    std::ptr::null_mut(),
                    arena.size() as u64,
                    &config,
                    &host,
                    context,
                ),
                mps_arena::publish::mps_arena_publish_frame_v1(
                    arena.as_ptr().cast_mut(),
                    arena.size() as u64,
                    std::ptr::null(),
                    &host,
                    context,
                ),
                mps_arena::publish::mps_arena_publish_frame_v1(
                    arena.as_ptr().cast_mut(),
                    arena.size() as u64,
                    &config,
                    std::ptr::null(),
                    context,
                ),
            )
        };
        assert_eq!(null_arena, PUBLISH_NULL_POINTER);
        assert_eq!(null_config, PUBLISH_NULL_POINTER);
        assert_eq!(null_host, PUBLISH_NULL_POINTER);
        assert_eq!(frame.began, 0, "no callback ran for a refused call");
        assert_eq!(arena.header_u32(OFF_BODY_COUNT), 0);
    }

    /// The arena buffer described by the caller bounds every write: a length that
    /// cannot hold the slots the header declares is refused instead of written.
    #[test]
    fn a_buffer_too_small_for_its_own_header_is_refused() {
        let arena = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        let mut frame = frame_with(vec![record(0)]);
        // SAFETY: the pointers describe a live arena, the two structs outlive the
        // call and the frame is a live local; the length is the input under test.
        let status = unsafe {
            mps_arena::publish::mps_arena_publish_frame_v1(
                arena.as_ptr().cast_mut(),
                176,
                &config(),
                &host(),
                (&mut frame as *mut Frame).cast::<c_void>(),
            )
        };
        assert_eq!(
            status, PUBLISH_BAD_CONFIG,
            "176 bytes cannot hold the header and four 144-byte slots"
        );
        assert_eq!(frame.began, 0);
    }

    // -----------------------------------------------------------------------
    // The collider and joint regions (contract version 3)
    // -----------------------------------------------------------------------
    //
    // The tests above are the version-2 frame, body region only, and they keep
    // passing untouched: that is the proof that a configuration declaring neither
    // new region publishes exactly what it published before. The tests below are
    // the same class of proof for the two regions version 3 added — the record
    // lands where the slot table says, the library and the in-tree writer produce
    // identical bytes, and the changed bit answers the previous frame on both
    // paths.

    /// One frame publishes bodies, then colliders, then joints, and publishes the
    /// three counts after them — all inside one frame window.
    #[test]
    fn one_frame_publishes_bodies_then_colliders_then_joints() {
        let arena = full_arena();
        let mut frame = frame_with(vec![record(0)]);
        frame.collider_records = vec![collider_record(0), collider_record(1)];
        frame.joint_records = vec![joint_record(0)];

        assert_eq!(
            publish(&arena, &full_config(&arena), &host(), &mut frame),
            PUBLISH_OK
        );
        assert_eq!(frame.began, 1, "frame_begin runs once");
        assert_eq!(frame.ended, 1, "frame_end runs once");
        assert_eq!(
            frame.order, b"bcj",
            "the driver asks for the regions in the order a reader needs them"
        );
        assert_eq!(
            arena.frame_generation(),
            2,
            "one window for all three regions: begin + end"
        );

        // The three counts are published, after the three walks.
        assert_eq!(arena.header_u32(OFF_BODY_COUNT), 1);
        assert_eq!(arena.header_u32(OFF_COLLIDER_COUNT), 2);
        assert_eq!(arena.header_u32(OFF_JOINT_COUNT), 1);

        // Every record was written, each inside its own seqlock window.
        for index in 0..2 {
            let generation = arena_u64(&arena, collider_slot_offset(&arena, index));
            assert!(
                generation > 0 && generation.is_multiple_of(2),
                "collider {index} generation {generation} is not a stable seqlock value"
            );
        }
        let generation = arena_u64(&arena, joint_slot_offset(&arena, 0));
        assert!(generation > 0 && generation.is_multiple_of(2));

        // The collider payload landed at the offsets the collider-slot table names,
        // with the change bit set (the slot was empty before this frame).
        let slot = collider_slot_offset(&arena, 0);
        assert_eq!(arena_u32(&arena, slot + 8), 7, "parent_body_index");
        assert_eq!(
            arena_u32(&arena, slot + COLLIDER_SLOT_FLAGS_OFFSET) & COLLIDER_SLOT_FLAG_CHANGED,
            COLLIDER_SLOT_FLAG_CHANGED
        );
        // And so did the joint record's: kind 1, body handles 11 and 22.
        let record = joint_slot_offset(&arena, 0);
        assert_eq!(arena_u32(&arena, record + 16), 1, "joint kind");
        assert_eq!(arena_u64(&arena, record + 24), 11);
        assert_eq!(arena_u64(&arena, record + 32), 22);
        assert!(
            arena_u32(&arena, record + OFF_JOINT_FLAGS) & JOINT_FLAG_CHANGED == JOINT_FLAG_CHANGED,
            "the first frame differs from the empty record"
        );
        assert!(
            arena_u32(&arena, record + OFF_JOINT_FLAGS) & mps_arena::header::JOINT_FLAG_VALID != 0,
            "the flags word the host supplied is published"
        );
    }

    /// **The proof for the collider region**: the same records published twice —
    /// once in-tree and once through the library — leave identical bytes.
    #[test]
    fn the_library_and_the_in_tree_writer_publish_the_same_collider_bytes() {
        let in_tree = full_arena();
        let library = full_arena();

        let records = vec![collider_record(0), collider_record(1), collider_record(2)];
        for record in &records {
            flush_collider_in_tree(&in_tree, record);
        }
        in_tree.finish_collider_flush(records.len() as u32);

        let mut frame = Frame {
            collider_records: records.clone(),
            ..Frame::default()
        };
        assert_eq!(
            publish(&library, &full_config(&library), &host(), &mut frame),
            PUBLISH_OK
        );

        let base = in_tree.header_u64(OFF_COLLIDER_SLOTS) as usize;
        assert!(base > 0, "the collider region offset is published");
        assert_eq!(
            base,
            library.header_u64(OFF_COLLIDER_SLOTS) as usize,
            "both arenas publish the same collider base"
        );
        assert_eq!(
            in_tree.header_u32(OFF_COLLIDER_COUNT),
            library.header_u32(OFF_COLLIDER_COUNT),
            "the published collider count"
        );
        assert_eq!(
            in_tree.header_u32(OFF_COLLIDER_COUNT),
            3,
            "three records, three slots"
        );

        // The whole region, up to the arena's capacity, so a slot neither path
        // wrote is compared too.
        let len = in_tree.max_colliders() as usize * in_tree.spec().collider_slot_stride as usize;
        assert_eq!(
            region_bytes(&in_tree, base, len),
            region_bytes(&library, base, len),
            "the two publishers must produce identical collider-slot bytes"
        );
    }

    /// **The proof for the joint region**: the same records published twice — once
    /// in-tree and once through the library — leave identical bytes.
    #[test]
    fn the_library_and_the_in_tree_writer_publish_the_same_joint_bytes() {
        let in_tree = full_arena();
        let library = full_arena();

        let records = vec![joint_record(0), joint_record(1)];
        for record in &records {
            flush_joint_in_tree(&in_tree, record);
        }
        in_tree.finish_joint_flush(records.len() as u32);

        let mut frame = Frame {
            joint_records: records.clone(),
            ..Frame::default()
        };
        assert_eq!(
            publish(&library, &full_config(&library), &host(), &mut frame),
            PUBLISH_OK
        );

        let base = in_tree.header_u64(OFF_JOINT_SLOTS) as usize;
        assert!(base > 0, "the joint region offset is published");
        assert_eq!(
            in_tree.header_u32(OFF_JOINT_COUNT),
            library.header_u32(OFF_JOINT_COUNT),
            "the published joint count"
        );
        // Two records plus the reclaim tail: the in-tree flush clears nothing here
        // (previous was 0), so only the two records are compared.
        let len = 2 * in_tree.spec().joint_slot_stride as usize;
        assert_eq!(
            region_bytes(&in_tree, base, len),
            region_bytes(&library, base, len),
            "the two publishers must produce identical joint-record bytes"
        );
    }

    /// The changed bit of both new regions answers "differs from the previous
    /// published frame": set on the frame that moves a record, clear on the frame
    /// after.
    #[test]
    fn the_collider_and_joint_changed_bits_answer_the_previous_frame() {
        let arena = full_arena();
        let mut frame = Frame {
            collider_records: vec![collider_record(0)],
            joint_records: vec![joint_record(0)],
            ..Frame::default()
        };
        let collider_changed = |arena: &Arena| {
            arena_u32(
                arena,
                collider_slot_offset(arena, 0) + COLLIDER_SLOT_FLAGS_OFFSET,
            ) & COLLIDER_SLOT_FLAG_CHANGED
        };
        let joint_changed = |arena: &Arena| {
            arena_u32(arena, joint_slot_offset(arena, 0) + OFF_JOINT_FLAGS) & JOINT_FLAG_CHANGED
        };

        assert_eq!(
            publish(&arena, &full_config(&arena), &host(), &mut frame),
            PUBLISH_OK
        );
        assert_ne!(
            collider_changed(&arena),
            0,
            "the first collider frame differs from the empty slot"
        );
        assert_ne!(
            joint_changed(&arena),
            0,
            "the first joint frame differs from the empty record"
        );

        // The same records again: byte-for-byte the previous frame, so both bits
        // clear.
        assert_eq!(
            publish(&arena, &full_config(&arena), &host(), &mut frame),
            PUBLISH_OK
        );
        assert_eq!(
            collider_changed(&arena),
            0,
            "a collider that did not move must not claim a change"
        );
        assert_eq!(
            joint_changed(&arena),
            0,
            "a joint whose payload repeated must not claim a change"
        );

        // One byte of each payload flips: both bits are back.
        frame.collider_records[0].tail[8] ^= 0x01;
        frame.joint_records[0].tail[76] ^= 0x01;
        assert_eq!(
            publish(&arena, &full_config(&arena), &host(), &mut frame),
            PUBLISH_OK
        );
        assert_ne!(
            collider_changed(&arena),
            0,
            "a moved collider claims the change"
        );
        assert_ne!(
            joint_changed(&arena),
            0,
            "a joint whose impulse changed claims the change"
        );
    }

    /// A configuration that declares neither region publishes exactly the frame
    /// version 2 published — with the callbacks either absent (a version-2 host) or
    /// present but never asked (a version-3 host that wants bodies only).
    #[test]
    fn a_configuration_without_the_optional_regions_publishes_only_bodies() {
        for (why, host) in [
            ("a version-2 vtable", body_only_host()),
            ("a vtable that has the callbacks", host()),
        ] {
            let arena = full_arena();
            let mut frame = Frame {
                records: vec![record(0)],
                collider_records: vec![collider_record(0)],
                joint_records: vec![joint_record(0)],
                ..Frame::default()
            };
            assert_eq!(
                publish(&arena, &config(), &host, &mut frame),
                PUBLISH_OK,
                "{why}: a body-only configuration must publish"
            );
            assert_eq!(
                frame.order, b"b",
                "{why}: no optional region may be asked about"
            );
            assert_eq!(arena.header_u32(OFF_BODY_COUNT), 1);
            assert_eq!(
                arena.header_u32(OFF_COLLIDER_COUNT),
                0,
                "{why}: no collider count was published"
            );
            assert_eq!(
                arena.header_u32(OFF_JOINT_COUNT),
                0,
                "{why}: no joint count was published"
            );
            for index in 0..arena.max_colliders() {
                assert_eq!(
                    arena_u64(&arena, collider_slot_offset(&arena, index)),
                    0,
                    "{why}: collider slot {index} must stay empty"
                );
            }
            assert_eq!(
                arena_u64(&arena, joint_slot_offset(&arena, 0)),
                0,
                "{why}: the joint record must stay empty"
            );
            assert_eq!(arena.frame_generation(), 2, "{why}: one frame, one window");
        }
    }

    /// A region the configuration declares is a region the vtable has to serve:
    /// without its two callbacks the frame is refused before anything is written.
    #[test]
    fn a_declared_region_without_its_callbacks_is_refused() {
        let arena = full_arena();

        let mut frame = frame_with(vec![record(0)]);
        assert_eq!(
            publish(&arena, &full_config(&arena), &body_only_host(), &mut frame),
            PUBLISH_BAD_CONFIG,
            "neither optional region has callbacks"
        );
        assert_eq!(frame.began, 0, "no callback may run");
        assert_eq!(arena.frame_generation(), 0, "no frame opened");
        assert_eq!(arena.header_u32(OFF_BODY_COUNT), 0);

        // Only the collider callbacks are present: the joint region is still
        // declared and still unserved.
        let mut half = body_only_host();
        half.collider_count = Some(collider_count);
        half.collider_slot = Some(collider_slot);
        let mut frame = frame_with(vec![record(0)]);
        assert_eq!(
            publish(&arena, &full_config(&arena), &half, &mut frame),
            PUBLISH_BAD_CONFIG,
            "a declared joint region without callbacks is a bad configuration"
        );
        assert_eq!(frame.began, 0);
    }

    /// A collider record the slot cannot carry stops the frame at that record, and
    /// the refusal names the record.
    #[test]
    fn a_collider_record_the_slot_cannot_carry_is_refused() {
        // The collider slot leaves 72 bytes in front of its flags word and 12
        // behind it, so 84 is the whole unmodelled region and 88 cannot fit.
        let cases: [(&str, u32, i32); 3] = [
            ("a tail above the slot's room", 88, PUBLISH_BAD_RECORD),
            ("a tail that is not whole words", 74, PUBLISH_BAD_RECORD),
            (
                "a tail above the record's capacity",
                100,
                PUBLISH_BAD_RECORD,
            ),
        ];
        for (why, tail_len, expected) in cases {
            let arena = full_arena();
            let mut record = collider_record(0);
            record.tail_len = tail_len;
            let mut frame = Frame {
                collider_records: vec![record],
                ..Frame::default()
            };
            assert_eq!(
                publish(&arena, &full_config(&arena), &host(), &mut frame),
                expected,
                "{why} must be refused as a bad record"
            );
            assert_eq!(
                arena.frame_generation() % 2,
                0,
                "{why}: the frame is closed again"
            );
            assert_eq!(
                arena.header_u32(OFF_COLLIDER_COUNT),
                0,
                "{why}: no count of the failed frame is published"
            );
        }

        // The same slot accepts a tail that exactly fills the unmodelled region,
        // so the refusals above are about the size, not about the offset rule.
        let arena = full_arena();
        let mut record = collider_record(0);
        record.tail_len = 84;
        let mut frame = Frame {
            collider_records: vec![record],
            ..Frame::default()
        };
        assert_eq!(
            publish(&arena, &full_config(&arena), &host(), &mut frame),
            PUBLISH_OK,
            "84 bytes is exactly the unmodelled region of the collider slot"
        );
    }

    /// A shrunken frame reclaims the slot a record left behind, and a skipped
    /// record leaves its slot alone — the collider and joint halves of the rules the
    /// body tests state.
    #[test]
    fn a_shrunken_collider_frame_reclaims_the_slots_it_no_longer_covers() {
        let arena = full_arena();
        let mut frame = Frame {
            collider_records: vec![collider_record(0), collider_record(1), collider_record(2)],
            ..Frame::default()
        };
        assert_eq!(
            publish(&arena, &full_config(&arena), &host(), &mut frame),
            PUBLISH_OK
        );
        assert_eq!(arena.header_u32(OFF_COLLIDER_COUNT), 3);
        let written = arena_u64(&arena, collider_slot_offset(&arena, 2));
        assert!(written > 0);

        // One collider left: slots [1 .. 3) are reclaimed, and the count says one.
        let mut shrunken = Frame {
            collider_records: vec![collider_record(0)],
            ..Frame::default()
        };
        assert_eq!(
            publish(&arena, &full_config(&arena), &host(), &mut shrunken),
            PUBLISH_OK
        );
        assert_eq!(arena.header_u32(OFF_COLLIDER_COUNT), 1);
        for index in 1..3 {
            assert_eq!(
                arena_u64(&arena, collider_slot_offset(&arena, index)),
                0,
                "collider slot {index} left the published window"
            );
        }

        // A skip is not a write: the slot keeps the generation it had.
        let before = arena_u64(&arena, joint_slot_offset(&arena, 0));
        let mut published = Frame {
            joint_records: vec![joint_record(0)],
            ..Frame::default()
        };
        assert_eq!(
            publish(&arena, &full_config(&arena), &host(), &mut published),
            PUBLISH_OK
        );
        let after = arena_u64(&arena, joint_slot_offset(&arena, 0));
        assert!(after > before, "the joint record was published");

        let mut skipping = Frame {
            skip_joint: vec![0],
            joint_records: vec![joint_record(0)],
            ..Frame::default()
        };
        assert_eq!(
            publish(&arena, &full_config(&arena), &host(), &mut skipping),
            PUBLISH_OK
        );
        assert_eq!(
            arena_u64(&arena, joint_slot_offset(&arena, 0)),
            after,
            "a skipped joint record is not written at all"
        );
        assert_eq!(
            arena.header_u32(OFF_JOINT_COUNT),
            1,
            "the count still covers the index the frame skipped"
        );
    }
}
