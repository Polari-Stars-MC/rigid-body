//! Mirror of `mps-unsafe/src/layout.rs` — the metadata tables of the shared
//! arena wire format.
//!
//! Two questions, one file:
//!
//! 1. Does every number `mps-unsafe` publishes still describe `mps-arena`?
//!    (`the_metadata_matches_mps_arena`.) That crate owns the header, the command
//!    slot and the flag split, so a wire-format change has to fail here in the
//!    commit that made it, not in a host three releases later.
//! 2. Do the *payload* numbers — the ones `mps-arena` deliberately does not own —
//!    still describe what the two arena crates actually write?
//!    (`the_published_body_slot_layouts_match_the_real_writers`.) This is the
//!    assertion neither `mps-core` nor `mps-cosmos` can make about itself, and
//!    the only reason `mps-unsafe` has a mirror at all: it may not depend on
//!    them, so it cannot check them on its own.

#[cfg(test)]
mod tests {
    use mps_unsafe::layout;

    /// Every header word, in the order the module documents them, as
    /// `(name, published offset, published width, mps-arena's offset)`.
    ///
    /// Written out rather than derived so a header word that is dropped from the
    /// table is caught here as well as by the crate's own `const` assertion.
    const HEADER_TABLE: &[(&str, u32, u32, usize)] = &[
        (
            "magic",
            layout::HEADER_MAGIC_OFFSET,
            layout::HEADER_MAGIC_WIDTH,
            mps_arena::header::OFF_MAGIC,
        ),
        (
            "version",
            layout::HEADER_VERSION_OFFSET,
            layout::HEADER_VERSION_WIDTH,
            mps_arena::header::OFF_VERSION,
        ),
        (
            "flags",
            layout::HEADER_FLAGS_OFFSET,
            layout::HEADER_FLAGS_WIDTH,
            mps_arena::header::OFF_FLAGS,
        ),
        (
            "max_bodies",
            layout::HEADER_MAX_BODIES_OFFSET,
            layout::HEADER_CAPACITY_WIDTH,
            mps_arena::header::OFF_MAX_BODIES,
        ),
        (
            "max_colliders",
            layout::HEADER_MAX_COLLIDERS_OFFSET,
            layout::HEADER_CAPACITY_WIDTH,
            mps_arena::header::OFF_MAX_COLLIDERS,
        ),
        (
            "max_events",
            layout::HEADER_MAX_EVENTS_OFFSET,
            layout::HEADER_CAPACITY_WIDTH,
            mps_arena::header::OFF_MAX_EVENTS,
        ),
        (
            "max_commands",
            layout::HEADER_MAX_COMMANDS_OFFSET,
            layout::HEADER_CAPACITY_WIDTH,
            mps_arena::header::OFF_MAX_COMMANDS,
        ),
        (
            "body_count",
            layout::HEADER_BODY_COUNT_OFFSET,
            layout::HEADER_COUNTER_WIDTH,
            mps_arena::header::OFF_BODY_COUNT,
        ),
        (
            "collider_count",
            layout::HEADER_COLLIDER_COUNT_OFFSET,
            layout::HEADER_COUNTER_WIDTH,
            mps_arena::header::OFF_COLLIDER_COUNT,
        ),
        (
            "event_count",
            layout::HEADER_EVENT_COUNT_OFFSET,
            layout::HEADER_COUNTER_WIDTH,
            mps_arena::header::OFF_EVENT_COUNT,
        ),
        (
            "cmd_write",
            layout::HEADER_CMD_WRITE_OFFSET,
            layout::HEADER_COUNTER_WIDTH,
            mps_arena::header::OFF_CMD_WRITE,
        ),
        (
            "body_slot_stride",
            layout::HEADER_BODY_SLOT_STRIDE_OFFSET,
            layout::HEADER_STRIDE_WIDTH,
            mps_arena::header::OFF_BODY_SLOT_STRIDE,
        ),
        (
            "collider_slot_stride",
            layout::HEADER_COLLIDER_SLOT_STRIDE_OFFSET,
            layout::HEADER_STRIDE_WIDTH,
            mps_arena::header::OFF_COLLIDER_SLOT_STRIDE,
        ),
        (
            "cmd_slot_stride",
            layout::HEADER_CMD_SLOT_STRIDE_OFFSET,
            layout::HEADER_STRIDE_WIDTH,
            mps_arena::header::OFF_CMD_SLOT_STRIDE,
        ),
        (
            "event_slot_stride",
            layout::HEADER_EVENT_SLOT_STRIDE_OFFSET,
            layout::HEADER_STRIDE_WIDTH,
            mps_arena::header::OFF_EVENT_SLOT_STRIDE,
        ),
        (
            "body_handle_map",
            layout::HEADER_BODY_HANDLE_MAP_OFFSET,
            layout::HEADER_REGION_OFFSET_WIDTH,
            mps_arena::header::OFF_BODY_HANDLE_MAP,
        ),
        (
            "force_report",
            layout::HEADER_FORCE_REPORT_OFFSET,
            layout::HEADER_REGION_OFFSET_WIDTH,
            mps_arena::header::OFF_FORCE_REPORT,
        ),
        (
            "integration_params",
            layout::HEADER_INTEGRATION_PARAMS_OFFSET,
            layout::HEADER_REGION_OFFSET_WIDTH,
            mps_arena::header::OFF_INTEGRATION_PARAMS,
        ),
        (
            "force_summary",
            layout::HEADER_FORCE_SUMMARY_OFFSET,
            layout::HEADER_REGION_OFFSET_WIDTH,
            mps_arena::header::OFF_FORCE_SUMMARY,
        ),
        (
            "cmd_ring",
            layout::HEADER_CMD_RING_OFFSET,
            layout::HEADER_REGION_OFFSET_WIDTH,
            mps_arena::header::OFF_CMD_RING,
        ),
        (
            "event_ring",
            layout::HEADER_EVENT_RING_OFFSET,
            layout::HEADER_REGION_OFFSET_WIDTH,
            mps_arena::header::OFF_EVENT_RING,
        ),
        (
            "collider_slots",
            layout::HEADER_COLLIDER_SLOTS_OFFSET,
            layout::HEADER_REGION_OFFSET_WIDTH,
            mps_arena::header::OFF_COLLIDER_SLOTS,
        ),
        (
            "force_law_count",
            layout::HEADER_FORCE_LAW_COUNT_OFFSET,
            layout::HEADER_COUNTER_WIDTH,
            mps_arena::header::OFF_FORCE_LAW_COUNT,
        ),
        (
            "cmd_rejected",
            layout::HEADER_CMD_REJECTED_OFFSET,
            layout::HEADER_COUNTER_WIDTH,
            mps_arena::header::OFF_CMD_REJECTED,
        ),
        // v4: the frame-bearing words. An arena that publishes the regional
        // header has none of them — they exist only from `FRAME_HEADER_BYTES`
        // upwards. The last of them is the body-slot base, the word that stops a
        // host from deriving the base out of a header size.
        (
            "frame_generation",
            layout::HEADER_FRAME_GENERATION_OFFSET,
            layout::HEADER_MAGIC_WIDTH,
            mps_arena::header::OFF_FRAME_GENERATION,
        ),
        (
            "joint_count",
            layout::HEADER_JOINT_COUNT_OFFSET,
            layout::HEADER_COUNTER_WIDTH,
            mps_arena::header::OFF_JOINT_COUNT,
        ),
        (
            "joint_slot_stride",
            layout::HEADER_JOINT_SLOT_STRIDE_OFFSET,
            layout::HEADER_STRIDE_WIDTH,
            mps_arena::header::OFF_JOINT_SLOT_STRIDE,
        ),
        (
            "joint_slots",
            layout::HEADER_JOINT_SLOTS_OFFSET,
            layout::HEADER_REGION_OFFSET_WIDTH,
            mps_arena::header::OFF_JOINT_SLOTS,
        ),
        (
            "body_slots",
            layout::HEADER_BODY_SLOTS_OFFSET,
            layout::HEADER_REGION_OFFSET_WIDTH,
            mps_arena::header::OFF_BODY_SLOTS,
        ),
        // v5: the body cold region. Its base and its record stride are the last
        // two words of the frame-bearing header, so a host that wants one of the
        // rarely-read per-body fields finds them without a header-size guess.
        (
            "body_cold_slots",
            layout::HEADER_BODY_COLD_SLOTS_OFFSET,
            layout::HEADER_REGION_OFFSET_WIDTH,
            mps_arena::header::OFF_BODY_COLD_SLOTS,
        ),
        (
            "body_cold_slot_stride",
            layout::HEADER_BODY_COLD_SLOT_STRIDE_OFFSET,
            layout::HEADER_STRIDE_WIDTH,
            mps_arena::header::OFF_BODY_COLD_SLOT_STRIDE,
        ),
    ];

    /// Every header offset the accessor publishes is the one `mps-arena` writes,
    /// the widths are the size of the words they describe, and the table walks
    /// forward with no overlap and nothing hanging outside the header.
    ///
    /// The last point is what a host depends on: the offset table doubles as the
    /// map of the record, so an offset that lands inside its predecessor's word
    /// would mean two fields share four bytes.
    #[test]
    fn the_metadata_matches_mps_arena() {
        assert_eq!(
            HEADER_TABLE.len(),
            layout::HEADER_WORDS.len(),
            "the mirror table and the published table must list the same words",
        );

        for (name, offset, width, canonical) in HEADER_TABLE {
            assert_eq!(
                *offset as usize, *canonical,
                "header word `{name}`: published offset disagrees with mps-arena",
            );
            assert!(
                *width == 4 || *width == 8,
                "header word `{name}`: a width is 4 or 8 bytes, got {width}",
            );
            assert_eq!(
                *offset % *width,
                0,
                "header word `{name}`: offset {offset} is not aligned for a {width}-byte word",
            );
            assert!(
                offset + width <= layout::CORE_HEADER_BYTES,
                "header word `{name}` ends at {} , past the {}-byte header",
                offset + width,
                layout::CORE_HEADER_BYTES,
            );
        }

        // Strictly increasing, non-overlapping.
        for pair in HEADER_TABLE.windows(2) {
            let (previous, next) = (&pair[0], &pair[1]);
            assert!(
                next.1 > previous.1,
                "header offsets must increase: `{}` at {} then `{}` at {}",
                previous.0,
                previous.1,
                next.0,
                next.1,
            );
            assert!(
                next.1 >= previous.1 + previous.2,
                "header words overlap: `{}` covers {}..{} and `{}` starts at {}",
                previous.0,
                previous.1,
                previous.1 + previous.2,
                next.0,
                next.1,
            );
        }

        // The two tables are literally the same table.
        for (index, (offset, width)) in layout::HEADER_WORDS.iter().enumerate() {
            assert_eq!(
                (*offset, *width),
                (HEADER_TABLE[index].1, HEADER_TABLE[index].2)
            );
        }

        // Command-protocol handshake and flag split.
        assert_eq!(
            layout::PROTOCOL_VERSION,
            mps_arena::header::CMD_PROTOCOL_VERSION,
            "the protocol version a host declares must be the one the drain speaks",
        );
        assert_eq!(
            layout::PROTOCOL_SHIFT,
            mps_arena::header::CMD_HOST_PROTOCOL_SHIFT,
        );
        assert_eq!(
            layout::FLAGS_HANDSHAKE,
            mps_arena::header::CMD_PROTOCOL_VERSION << mps_arena::header::CMD_HOST_PROTOCOL_SHIFT,
            "the handshake word must be the declaration the drain reads",
        );
        assert_eq!(
            layout::FLAGS_ARENA_BITS & layout::FLAGS_HANDSHAKE,
            0,
            "the handshake must not touch the arena's own flag bits",
        );

        // Command slot geometry.
        assert_eq!(
            layout::COMMAND_TYPE_OFFSET as usize,
            mps_arena::layout::CMD_OFF_TYPE
        );
        assert_eq!(
            layout::COMMAND_BODY_OFFSET as usize,
            mps_arena::layout::CMD_OFF_BODY
        );
        assert_eq!(
            layout::COMMAND_ARG_BASE as usize,
            mps_arena::layout::CMD_OFF_ARG0
        );
        assert_eq!(
            layout::COMMAND_ARG_STRIDE as usize,
            mps_arena::layout::CMD_ARG_STRIDE
        );
        assert_eq!(layout::COMMAND_ARG_COUNT as usize, mps_arena::CMD_ARG_COUNT);
        assert_eq!(
            layout::COMMAND_SLOT_STRIDE as usize,
            mps_arena::layout::CMD_OFF_ARG0
                + mps_arena::CMD_ARG_COUNT * mps_arena::layout::CMD_ARG_STRIDE,
            "one command slot is the header words plus every argument",
        );
        assert_eq!(
            layout::COMMAND_ADD_FORCE,
            mps_arena::CommandType::AddForce as u32,
        );
        assert_eq!(layout::COMMAND_TYPE_MAX, mps_arena::CommandType::MAX);

        // Segment geometry is not `mps-arena`'s to own (it arrives as an
        // `ArenaSpec` field), so only its own consistency is checkable here; the
        // values are pinned against `mps-core` / `mps-cosmos` below. The rules
        // are compile-time facts, so they live in a `const` block instead of a
        // run-time assertion.
        const {
            assert!(layout::SEGMENT_BYTES >= layout::MIN_SEGMENT_BYTES);
            assert!(layout::SEGMENT_BYTES == 1024 * 1024 * 1024);
            assert!(layout::MAX_SEGMENTS == 1024);
        }
    }

    /// The published body-slot base: the table's row is the word `mps-arena`
    /// writes, the frame-bearing header carries it, and a real rigid-body arena
    /// publishes its header size there.
    ///
    /// The word exists because the opposite happened: every host derived the base
    /// from a header size, the header grew first from 128 to 160 and then to 176,
    /// and every slot read moved with it in silence.
    #[test]
    fn the_published_body_slot_base_matches_the_arena() {
        assert_eq!(layout::HEADER_BODY_SLOTS_OFFSET, 152);
        assert_eq!(
            layout::HEADER_BODY_SLOTS_OFFSET as usize,
            mps_arena::header::OFF_BODY_SLOTS,
        );
        assert_eq!(
            layout::FRAME_HEADER_BYTES as usize,
            mps_arena::header::FRAME_HEADER_BYTES,
            "the frame-bearing header ends where the shared crate says it does",
        );
        assert_eq!(layout::FRAME_HEADER_BYTES, 176);
        assert_eq!(
            layout::FRAME_HEADER_BYTES,
            layout::CORE_HEADER_BYTES,
            "the rigid-body base is the whole frame-bearing header",
        );
        assert_eq!(
            layout::HEADER_BODY_SLOTS_OFFSET + layout::HEADER_REGION_OFFSET_WIDTH,
            layout::HEADER_BODY_COLD_SLOTS_OFFSET,
            "the body-slot base is followed by the two cold words",
        );
        // The table lists the cold words last, with the widths the arena stores.
        let words = layout::HEADER_WORDS;
        let (cold_base, cold_base_width) = words[words.len() - 2];
        assert_eq!(cold_base, layout::HEADER_BODY_COLD_SLOTS_OFFSET);
        assert_eq!(cold_base_width, layout::HEADER_REGION_OFFSET_WIDTH);
        let (cold_stride, cold_stride_width) = words[words.len() - 1];
        assert_eq!(cold_stride, layout::HEADER_BODY_COLD_SLOT_STRIDE_OFFSET);
        assert_eq!(cold_stride_width, layout::HEADER_STRIDE_WIDTH);
        // The cold words end before the record does: the header is padded to a
        // whole 8-byte word, which is what keeps the first body slot aligned.
        assert_eq!(
            cold_stride + cold_stride_width,
            layout::FRAME_HEADER_BYTES - 4
        );

        #[cfg(feature = "core")]
        {
            let arena = mps_core::rapier::shared_arena::SharedPhysicsArena::new(4, 0, 0, 8)
                .expect("a 4-body arena must fit");
            assert_eq!(
                arena.header_u64(layout::HEADER_BODY_SLOTS_OFFSET as usize),
                layout::CORE_HEADER_BYTES as u64,
                "a rigid-body arena publishes its body-slot base",
            );
            assert_eq!(arena.body_slots(), layout::CORE_HEADER_BYTES as u64);
            // ... and the cold region's base and stride, at the published offsets.
            assert_eq!(
                arena.header_u32(layout::HEADER_BODY_COLD_SLOT_STRIDE_OFFSET as usize),
                layout::CORE_BODY_COLD_STRIDE,
                "a rigid-body arena publishes its cold-record stride",
            );
            assert!(
                arena.header_u64(layout::HEADER_BODY_COLD_SLOTS_OFFSET as usize) > 0,
                "a rigid-body arena has a body cold region",
            );
        }
    }

    /// The two published body-slot layouts are what the real writers write, and
    /// the cold table is what the real cold writer writes.
    ///
    /// For each arena flavour: create an arena, put one body in a
    /// `RigidBodySet`, run that crate's **own** flush path, and read the raw
    /// bytes back at the offsets `CORE_BODY_SLOT` / `COSMOS_BODY_SLOT` publish.
    /// A wrong offset cannot survive this: the values are distinct per field, so
    /// reading the right value at the published offset can only happen if the
    /// table describes the writer.
    ///
    /// The tail is checked too, and it is where the two flavours differ: the
    /// rigid-body slot ends with `body_type`/`sleeping`/`user_data`, **the
    /// rotation** (appended at +96 when the slot grew from 96 to 128 bytes) and
    /// **the flags word** (appended at +128 when it grew to 144, with 12 zero
    /// reserved bytes behind it); the cosmos slot ends with the sector and domain
    /// index blocks and publishes neither a rotation nor a flags word. Either way
    /// the tail lengths add up to the stride exactly, so neither record has an
    /// unpublished hole.
    #[test]
    fn the_published_body_slot_layouts_match_the_real_writers() {
        assert_eq!(
            layout::CORE_BODY_SLOT.quat,
            96,
            "the rigid-body slot publishes the appended rotation at +96",
        );
        assert_eq!(
            layout::CORE_BODY_SLOT.flags,
            128,
            "the rigid-body slot publishes the appended flags word at +128",
        );
        assert_eq!(
            layout::COSMOS_BODY_SLOT.quat,
            layout::BODY_SLOT_NO_FIELD,
            "the cosmos slot publishes no rotation",
        );
        assert_eq!(
            layout::COSMOS_BODY_SLOT.flags,
            layout::BODY_SLOT_NO_FIELD,
            "the cosmos slot publishes no flags word",
        );
        // The change bits the two records carry, pinned to the crate that owns the
        // wire format: a host that hardcodes either reads the wrong bit.
        assert_eq!(
            layout::BODY_SLOT_FLAG_CHANGED,
            mps_arena::header::BODY_SLOT_FLAG_CHANGED,
            "the hot slot's changed bit must be the one the writer sets",
        );
        assert_eq!(
            layout::BODY_COLD_FLAG_CHANGED,
            mps_arena::header::BODY_COLD_FLAG_CHANGED,
            "the cold record's changed bit must be the one the writer sets",
        );
        assert_eq!(
            layout::CORE_BODY_SLOT.flags as usize,
            mps_arena::header::BODY_SLOT_FLAGS_OFFSET,
            "the published flags offset must be the one the writer stores at",
        );
        assert_eq!(
            layout::CORE_BODY_SLOT.stride as usize,
            mps_arena::header::BODY_SLOT_BYTES,
            "the published stride must be the record the writer stores",
        );
        // The shared prefix: a host that reads a pose works on either flavour.
        assert_eq!(
            layout::CORE_BODY_SLOT.generation,
            layout::COSMOS_BODY_SLOT.generation
        );
        assert_eq!(
            layout::CORE_BODY_SLOT.pose_x,
            layout::COSMOS_BODY_SLOT.pose_x
        );
        assert_eq!(
            layout::CORE_BODY_SLOT.linvel,
            layout::COSMOS_BODY_SLOT.linvel
        );
        assert_eq!(
            layout::CORE_BODY_SLOT.angvel,
            layout::COSMOS_BODY_SLOT.angvel
        );
        // The cold table describes the rigid-body flavour only.
        assert_eq!(
            layout::body_cold_slot_layout(layout::FLAVOUR_CORE),
            Some(layout::CORE_BODY_COLD)
        );
        assert_eq!(
            layout::body_cold_slot_layout(layout::FLAVOUR_COSMOS),
            None,
            "a cosmos arena has no cold region to describe",
        );

        #[cfg(feature = "core")]
        {
            rigid_body_arena_writes_the_published_layout();
            rigid_body_arena_writes_the_published_cold_layout();
        }
        #[cfg(feature = "cosmos")]
        cosmos_arena_writes_the_published_layout();
    }

    /// Arena version 7's collider flags word and joint changed bit: the numbers
    /// this crate publishes must be the ones `mps-arena` writes and `mps-core`
    /// advertises in its header.
    ///
    /// This crate publishes no collider-record *table* (see the "Collider slots"
    /// section of `layout.rs`), so the stride, the flags offset and the bit are
    /// pinned one by one — and the real writer is asked to prove them: one
    /// collider flushed through `mps-core`'s own slot writer must land its changed
    /// bit at the published offset of the published stride.
    #[test]
    fn the_published_collider_and_joint_bits_match_the_arena() {
        assert_eq!(
            layout::COLLIDER_STRIDE_CORE as usize,
            mps_arena::header::COLLIDER_SLOT_BYTES,
            "the published collider stride must be the record the shared writer stores",
        );
        assert_eq!(
            layout::COLLIDER_FLAGS_OFFSET as usize,
            mps_arena::header::COLLIDER_SLOT_FLAGS_OFFSET,
            "the published collider flags offset must be the writer's",
        );
        assert_eq!(
            layout::COLLIDER_FLAG_CHANGED,
            mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED,
            "the collider's changed bit must be the one the writer sets",
        );
        assert_eq!(
            layout::JOINT_SLOT_STRIDE as usize,
            mps_arena::header::JOINT_SLOT_BYTES,
            "the published joint stride must be the record the shared writer stores",
        );
        assert_eq!(
            layout::JOINT_FLAGS_OFFSET as usize,
            mps_arena::header::OFF_JOINT_FLAGS,
            "the published joint flags offset must be the writer's",
        );
        assert_eq!(
            layout::JOINT_FLAG_ENABLED,
            mps_arena::header::JOINT_FLAG_ENABLED,
            "the joint's enabled bit must be the one the writer reads",
        );
        assert_eq!(
            layout::JOINT_FLAG_VALID,
            mps_arena::header::JOINT_FLAG_VALID,
            "the joint's valid bit must be the one the writer adds",
        );
        assert_eq!(
            layout::JOINT_FLAG_CHANGED,
            mps_arena::header::JOINT_FLAG_CHANGED,
            "the joint's changed bit must be the one the writer sets",
        );
        // The three changed bits are one definition, so no two of them share a
        // word with a bit the payload already uses.
        assert_eq!(
            layout::JOINT_FLAG_CHANGED & (layout::JOINT_FLAG_ENABLED | layout::JOINT_FLAG_VALID),
            0,
            "the joint's changed bit must not collide with enabled or valid",
        );

        #[cfg(feature = "core")]
        {
            use mps_core::rapier::shared_arena::{
                COLLIDER_SLOT_STRIDE, MPS_CORE_COLLIDER_SLOT_STRIDE,
            };
            assert_eq!(layout::COLLIDER_STRIDE_CORE, MPS_CORE_COLLIDER_SLOT_STRIDE);
            assert_eq!(layout::COLLIDER_STRIDE_CORE, COLLIDER_SLOT_STRIDE);

            let arena = mps_core::rapier::shared_arena::SharedPhysicsArena::new(1, 4, 0, 8)
                .expect("a 1-body, 4-collider arena must fit");
            assert_eq!(
                arena.header_u32(layout::HEADER_COLLIDER_SLOT_STRIDE_OFFSET as usize),
                layout::COLLIDER_STRIDE_CORE,
                "a rigid-body arena publishes its collider stride",
            );
            let base = arena.header_u64(layout::HEADER_COLLIDER_SLOTS_OFFSET as usize) as usize;
            assert!(base > 0, "a 4-collider arena publishes a collider region");
            arena.flush_collider(0, u32::MAX, 1.5, -2.5, 3.5, 0.5, 0.25, 1.0, 0, 0, 0, 0);

            // SAFETY: the arena owns the slot for its lifetime, index 0 is inside
            // the 4-collider capacity, and the two reads are unaligned reads of a
            // word the flush above wrote.
            unsafe {
                let slot = arena.as_ptr().cast_mut().wrapping_add(base);
                let generation = (slot as *const u64).read_unaligned();
                assert_eq!(generation % 2, 0, "a flushed collider slot is stable");
                assert!(
                    generation > 0,
                    "a published collider slot is not generation 0"
                );
                let flags = (slot.add(layout::COLLIDER_FLAGS_OFFSET as usize) as *const u32)
                    .read_unaligned();
                assert_eq!(
                    flags & layout::COLLIDER_FLAG_CHANGED,
                    layout::COLLIDER_FLAG_CHANGED,
                    "a first publication differs from the empty slot, and the bit lands at the \
                     published offset of the published stride",
                );
                // The reserved tail behind the word is zero, and the next record
                // starts exactly one published stride later.
                for offset in
                    (layout::COLLIDER_FLAGS_OFFSET + 4..layout::COLLIDER_STRIDE_CORE).step_by(4)
                {
                    assert_eq!(
                        (slot.add(offset as usize) as *const u32).read_unaligned(),
                        0,
                        "reserved byte {offset} of the collider slot is not zero",
                    );
                }
                let second = slot.add(layout::COLLIDER_STRIDE_CORE as usize);
                assert_eq!(
                    (second as *const u64).read_unaligned(),
                    0,
                    "the second collider slot was never written",
                );
            }
        }
    }

    /// The `mps-core` half of
    /// [`the_published_body_slot_layouts_match_the_real_writers`].
    #[cfg(feature = "core")]
    fn rigid_body_arena_writes_the_published_layout() {
        use rapier3d::prelude::{Pose, RigidBodyBuilder, RigidBodySet, Rotation, Vector};

        let arena = mps_core::rapier::shared_arena::SharedPhysicsArena::new(4, 0, 0, 8)
            .expect("a 4-body arena must fit");
        let mut bodies = RigidBodySet::new();
        let user_data = 0x0123_4567_89AB_CDEF_u128;
        // 90 degrees about +z: two components are exactly zero and two are
        // non-zero, so a rotation read one component off would show up as a
        // mismatch rather than as a plausible quaternion.
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let handle = bodies.insert(
            RigidBodyBuilder::dynamic()
                .pose(Pose::from_parts(
                    Vector::new(1.5, -2.25, 3.75),
                    Rotation::from_xyzw(0.0, 0.0, half, half),
                ))
                .linvel(Vector::new(0.5, -0.125, 7.0))
                .angvel(Vector::new(8.0, -9.5, 0.25))
                .user_data(user_data)
                .build(),
        );
        arena.flush_all_bodies(&bodies);

        // The header publishes the stride the layout table claims.
        let published_stride = arena.header_u32(layout::HEADER_BODY_SLOT_STRIDE_OFFSET as usize);
        assert_eq!(
            published_stride,
            layout::CORE_BODY_SLOT.stride,
            "the body-slot stride in the header must be the one the table publishes",
        );
        assert_eq!(
            published_stride,
            mps_core::rapier::shared_arena::MPS_CORE_BODY_SLOT_STRIDE,
        );
        assert_eq!(
            layout::CORE_HEADER_BYTES as usize,
            mps_core::rapier::shared_arena::MPS_CORE_HEADER_SIZE,
            "the body slots start at the header size",
        );
        assert_eq!(
            layout::FRAME_HEADER_BYTES as usize,
            mps_arena::header::FRAME_HEADER_BYTES,
            "the frame-bearing header ends where the shared crate says it does",
        );
        assert_eq!(
            layout::CORE_HEADER_BYTES - layout::HEADER_BYTES,
            48,
            "the regional header is the narrower of the two shipped sizes",
        );

        let slot = arena.body_slot_ptr(0);
        // SAFETY: the arena owns this slot for its lifetime, index 0 is inside
        // the 4-body capacity, and every read below is an unaligned read of a
        // field the writer just wrote.
        unsafe {
            let generation = read_u64(slot, layout::CORE_BODY_SLOT.generation);
            assert_eq!(
                generation % 2,
                0,
                "after a flush the seqlock generation is even (stable)",
            );
            assert!(
                generation > 0,
                "a written slot is not generation 0 (which means empty)",
            );
            assert_eq!(
                read_f64(slot, layout::CORE_BODY_SLOT.pose_x),
                1.5,
                "pos_x lands at the published offset",
            );
            assert_eq!(read_f64(slot, layout::CORE_BODY_SLOT.pose_x + 8), -2.25);
            assert_eq!(read_f64(slot, layout::CORE_BODY_SLOT.pose_x + 16), 3.75);
            assert_eq!(
                read_f64(slot, layout::CORE_BODY_SLOT.linvel),
                0.5,
                "vel_x lands at the published offset",
            );
            assert_eq!(read_f64(slot, layout::CORE_BODY_SLOT.linvel + 8), -0.125);
            assert_eq!(read_f64(slot, layout::CORE_BODY_SLOT.linvel + 16), 7.0);
            assert_eq!(
                read_f64(slot, layout::CORE_BODY_SLOT.angvel),
                8.0,
                "angvel_x lands at the published offset",
            );
            assert_eq!(read_f64(slot, layout::CORE_BODY_SLOT.angvel + 8), -9.5);
            assert_eq!(read_f64(slot, layout::CORE_BODY_SLOT.angvel + 16), 0.25);

            // The tail: body_type(4) + sleeping(4) + user_data(8) + the rotation
            // (4 x f64) + the flags word (4) + 12 reserved bytes, exactly the 64
            // bytes the table claims and nothing after it.
            assert_eq!(
                read_u32(slot, layout::CORE_BODY_SLOT.extra),
                0,
                "a dynamic body reports body_type 0 at the tail offset",
            );
            assert_eq!(
                read_u32(slot, layout::CORE_BODY_SLOT.extra + 4),
                0,
                "a freshly inserted body is awake, and sleeping is the tail's second word",
            );
            assert_eq!(
                read_u64(slot, layout::CORE_BODY_SLOT.extra + 8),
                user_data as u64,
                "user_data is the tail's third word",
            );
            // The appended rotation: the four components the `RigidBodySet`
            // reports, at the published offset, bit for bit.
            let rotation = *bodies
                .get(handle)
                .expect("the body is in the set")
                .rotation();
            assert_eq!(
                read_f64(slot, layout::CORE_BODY_SLOT.quat).to_bits(),
                rotation.x.to_bits(),
                "the rotation's x lands at the published quat offset",
            );
            assert_eq!(
                read_f64(slot, layout::CORE_BODY_SLOT.quat + 8).to_bits(),
                rotation.y.to_bits(),
            );
            assert_eq!(
                read_f64(slot, layout::CORE_BODY_SLOT.quat + 16).to_bits(),
                rotation.z.to_bits(),
            );
            assert_eq!(
                read_f64(slot, layout::CORE_BODY_SLOT.quat + 24).to_bits(),
                rotation.w.to_bits(),
            );
            // Two components are exactly zero here, so a rotation written one
            // word off cannot pass as the right quaternion.
            assert_eq!(read_f64(slot, layout::CORE_BODY_SLOT.quat), 0.0);
            assert_eq!(read_f64(slot, layout::CORE_BODY_SLOT.quat + 8), 0.0);
            assert_eq!(
                layout::CORE_BODY_SLOT.quat + 32,
                layout::CORE_BODY_SLOT.flags,
                "the flags word follows the rotation",
            );
            // The first flush into a zeroed slot publishes a payload that differs
            // from it, so the changed bit is set; the 12 reserved bytes behind the
            // word stay zero.
            assert_eq!(
                read_u32(slot, layout::CORE_BODY_SLOT.flags) & layout::BODY_SLOT_FLAG_CHANGED,
                layout::BODY_SLOT_FLAG_CHANGED,
                "a first publication differs from the empty slot",
            );
            for offset in
                (layout::CORE_BODY_SLOT.flags + 4..layout::CORE_BODY_SLOT.stride).step_by(4)
            {
                assert_eq!(
                    read_u32(slot, offset),
                    0,
                    "reserved byte {offset} of the hot slot is not zero",
                );
            }
            assert_eq!(
                layout::CORE_BODY_SLOT.extra + layout::CORE_BODY_SLOT_TAIL_BYTES,
                layout::CORE_BODY_SLOT.stride,
                "the tail has to reach the end of the slot: no unpublished gap",
            );
        }
    }

    /// The `mps-core` half of the **cold** table
    /// [`layout::CORE_BODY_COLD`]: one body through `flush_all_bodies`, then read
    /// the cold record back at the offsets the table publishes — and compare the
    /// published values with the ones the `RigidBodySet` itself reports.
    ///
    /// The cold region is reached the way a host reaches it: the header's
    /// `body_cold_slots` base plus `index * body_cold_slot_stride`. No offset in
    /// this function comes from anywhere else.
    #[cfg(feature = "core")]
    fn rigid_body_arena_writes_the_published_cold_layout() {
        use rapier3d::prelude::{Pose, RigidBodyBuilder, RigidBodySet, Rotation, Vector};

        let arena = mps_core::rapier::shared_arena::SharedPhysicsArena::new(4, 0, 0, 8)
            .expect("a 4-body arena must fit");
        assert_eq!(
            arena.header_u32(layout::HEADER_BODY_COLD_SLOT_STRIDE_OFFSET as usize),
            layout::CORE_BODY_COLD.stride,
            "the cold stride in the header must be the one the table publishes",
        );
        assert_eq!(
            layout::CORE_BODY_COLD.stride,
            mps_core::rapier::shared_arena::MPS_CORE_BODY_COLD_SLOT_STRIDE,
        );

        let mut bodies = RigidBodySet::new();
        let handle = bodies.insert(
            RigidBodyBuilder::dynamic()
                .pose(Pose::from_parts(
                    Vector::new(4.0, 5.0, 6.0),
                    Rotation::from_xyzw(0.0, 0.0, 0.0, 1.0),
                ))
                .additional_mass(3.0)
                .linear_damping(0.25)
                .angular_damping(0.5)
                .gravity_scale(0.75)
                .ccd_enabled(true)
                .user_data(0x1111_2222_3333_4444)
                .build(),
        );
        arena.flush_all_bodies(&bodies);
        let body = bodies.get(handle).expect("the body is in the set");

        // The cold record, located only through the published words.
        let base = arena.header_u64(layout::HEADER_BODY_COLD_SLOTS_OFFSET as usize) as usize;
        let stride =
            arena.header_u32(layout::HEADER_BODY_COLD_SLOT_STRIDE_OFFSET as usize) as usize;
        assert!(base > 0, "a rigid-body arena publishes a cold region");
        assert_eq!(stride, layout::CORE_BODY_COLD.stride as usize);
        let record = arena.as_ptr().cast_mut().wrapping_add(base);
        let map_base = arena.header_u64(layout::HEADER_BODY_HANDLE_MAP_OFFSET as usize) as usize;
        // SAFETY: `base` and `map_base` came out of the header, slot 0 is inside
        // the 4-body capacity, and every read below is an unaligned read of a
        // field the flush above wrote.
        unsafe {
            let generation = read_u64(record, layout::CORE_BODY_COLD.generation);
            assert_eq!(
                generation % 2,
                0,
                "a cold record is stable after a flush (even generation)",
            );
            assert!(
                generation > 0,
                "a published cold record is not generation 0"
            );
            assert_eq!(
                read_u64(record, layout::CORE_BODY_COLD.handle),
                (arena.as_ptr().add(map_base) as *const u64).read_unaligned(),
                "the published handle is the one the body handle map publishes",
            );
            assert_eq!(
                read_f64(record, layout::CORE_BODY_COLD.mass).to_bits(),
                body.mass().to_bits(),
                "mass is the body's own mass",
            );
            // A collider-less body has no mass in this fork, so the published
            // inverse mass is 0 -- never an infinity. The positive-mass path is
            // pinned by `rapier::shared_arena`'s rotation/cold test, which builds
            // a body with a real collider.
            let expected_inv_mass = if body.mass() > 0.0 {
                1.0 / body.mass()
            } else {
                0.0
            };
            assert_eq!(
                read_f64(record, layout::CORE_BODY_COLD.inv_mass).to_bits(),
                expected_inv_mass.to_bits(),
                "inv_mass is 1 / mass, and 0 for a body without mass",
            );
            assert_eq!(
                read_f64(record, layout::CORE_BODY_COLD.linear_damping).to_bits(),
                body.linear_damping().to_bits(),
                "linear_damping is the body's own",
            );
            assert_eq!(
                read_f64(record, layout::CORE_BODY_COLD.angular_damping).to_bits(),
                body.angular_damping().to_bits(),
                "angular_damping is the body's own",
            );
            assert_eq!(
                read_f64(record, layout::CORE_BODY_COLD.gravity_scale).to_bits(),
                body.gravity_scale().to_bits(),
                "gravity_scale is the body's own",
            );
            assert_eq!(
                read_u32(record, layout::CORE_BODY_COLD.locked_axes),
                body.locked_axes().bits() as u32,
                "locked_axes is the body's own mask",
            );
            let flags = read_u32(record, layout::CORE_BODY_COLD.flags);
            assert_eq!(
                flags & layout::BODY_COLD_FLAG_CCD_ENABLED != 0,
                body.is_ccd_enabled(),
                "the ccd flag mirrors the body",
            );
            assert_eq!(
                flags & layout::BODY_COLD_FLAG_ENABLED != 0,
                body.is_enabled(),
                "the enabled flag mirrors the body",
            );
            assert!(
                flags & layout::BODY_COLD_FLAG_CCD_ENABLED != 0,
                "ccd was on"
            );
            // The record is one access unit of the published stride: slot 1
            // starts exactly there and holds nothing.
            assert_eq!(
                read_u64(record.add(stride), layout::CORE_BODY_COLD.generation),
                0,
                "the second cold record was never written",
            );
        }
    }

    /// The `mps-cosmos` half of
    /// [`the_published_body_slot_layouts_match_the_real_writers`].
    #[cfg(feature = "cosmos")]
    fn cosmos_arena_writes_the_published_layout() {
        use mps_cosmos::arena::{
            DOMAIN_EDGE_EXP_NONE, MPS_COSMOS_BODY_SLOT_STRIDE, MPS_COSMOS_HEADER_SIZE,
            OFF_BODY_DOMAIN_EDGE_EXP, OFF_BODY_DOMAIN_INDEX, OFF_BODY_SECTOR_EDGE_EXP,
            OFF_BODY_SECTOR_INDEX, SECTOR_EDGE_EXP_NONE, SharedArena,
        };
        use mps_cosmos::domain::DOMAIN_INDEX_BYTES;
        use mps_cosmos::sector::SECTOR_INDEX_BYTES;
        use rapier3d::prelude::{RigidBodyBuilder, RigidBodySet, Vector};

        let arena = SharedArena::new(4, 8).expect("a 4-body arena must fit");
        let mut bodies = RigidBodySet::new();
        let user_data = 0x0FED_CBA9_8765_4321_u128;
        bodies.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(-1.5, 2.25, -3.75))
                .linvel(Vector::new(-0.5, 0.125, -7.0))
                .angvel(Vector::new(-8.0, 9.5, -0.25))
                .user_data(user_data)
                .build(),
        );
        // The default flush path: no containing block, i.e. the sector and
        // domain slots carry their "not inside any block" sentinels.
        arena.flush_all_bodies(&bodies);

        assert_eq!(
            arena.header_u32(layout::HEADER_BODY_SLOT_STRIDE_OFFSET as usize),
            layout::COSMOS_BODY_SLOT.stride,
            "the body-slot stride in the header must be the one the table publishes",
        );
        assert_eq!(layout::COSMOS_BODY_SLOT.stride, MPS_COSMOS_BODY_SLOT_STRIDE);
        assert_eq!(
            layout::HEADER_BYTES as usize,
            MPS_COSMOS_HEADER_SIZE,
            "the body slots start at the header size",
        );
        // The tail is where the two flavours part company, so its offsets are
        // the payload crate's own constants.
        assert_eq!(
            layout::COSMOS_BODY_SLOT.extra as usize,
            OFF_BODY_SECTOR_INDEX,
            "the tail starts at the sector index",
        );
        assert_eq!(
            layout::COSMOS_BODY_SLOT.extra as usize + SECTOR_INDEX_BYTES,
            OFF_BODY_SECTOR_EDGE_EXP,
        );
        assert_eq!(
            layout::COSMOS_BODY_SLOT.extra as usize + SECTOR_INDEX_BYTES + 4,
            OFF_BODY_DOMAIN_EDGE_EXP,
        );
        assert_eq!(
            layout::COSMOS_BODY_SLOT.extra as usize + 64,
            OFF_BODY_DOMAIN_INDEX,
            "the domain index follows the sector block and its two exponents",
        );
        assert_eq!(
            layout::COSMOS_BODY_SLOT.extra + layout::COSMOS_BODY_SLOT_TAIL_BYTES,
            layout::COSMOS_BODY_SLOT.stride,
            "the tail has to reach the end of the slot",
        );
        assert_eq!(
            layout::COSMOS_BODY_SLOT_TAIL_BYTES as usize,
            SECTOR_INDEX_BYTES + 8 + 8 + DOMAIN_INDEX_BYTES,
            "tail = sector block + its two exponents + padding + domain block",
        );

        let slot = arena.body_slot_ptr(0);
        // SAFETY: same contract as the rigid-body half: the arena owns the slot,
        // index 0 is inside the capacity, and every read is an unaligned read of
        // a field the writer just wrote.
        unsafe {
            let generation = read_u64(slot, layout::COSMOS_BODY_SLOT.generation);
            assert_eq!(generation % 2, 0, "after a flush the generation is even");
            assert!(generation > 0, "a written slot is not generation 0");
            assert_eq!(
                read_f64(slot, layout::COSMOS_BODY_SLOT.pose_x),
                -1.5,
                "pos_x lands at the published offset",
            );
            assert_eq!(read_f64(slot, layout::COSMOS_BODY_SLOT.pose_x + 8), 2.25);
            assert_eq!(read_f64(slot, layout::COSMOS_BODY_SLOT.pose_x + 16), -3.75);
            assert_eq!(read_f64(slot, layout::COSMOS_BODY_SLOT.linvel), -0.5);
            assert_eq!(read_f64(slot, layout::COSMOS_BODY_SLOT.linvel + 8), 0.125);
            assert_eq!(read_f64(slot, layout::COSMOS_BODY_SLOT.linvel + 16), -7.0);
            assert_eq!(read_f64(slot, layout::COSMOS_BODY_SLOT.angvel), -8.0);
            assert_eq!(read_f64(slot, layout::COSMOS_BODY_SLOT.angvel + 8), 9.5);
            assert_eq!(read_f64(slot, layout::COSMOS_BODY_SLOT.angvel + 16), -0.25);

            // The cosmos tail: a body in no block carries sentinels, so the two
            // exponents at the published offsets are the "none" values and the
            // two index blocks are all zero. Reading them at the published
            // offsets is the assertion; a shifted tail would read a pose word.
            assert_eq!(
                read_u32(
                    slot,
                    layout::COSMOS_BODY_SLOT.extra + SECTOR_INDEX_BYTES as u32
                ),
                SECTOR_EDGE_EXP_NONE,
                "no containing sector publishes the sector sentinel",
            );
            assert_eq!(
                read_u32(
                    slot,
                    layout::COSMOS_BODY_SLOT.extra + SECTOR_INDEX_BYTES as u32 + 4
                ),
                DOMAIN_EDGE_EXP_NONE,
                "no containing domain publishes the domain sentinel",
            );
            for index in 0..SECTOR_INDEX_BYTES {
                assert_eq!(
                    slot.add(layout::COSMOS_BODY_SLOT.extra as usize + index)
                        .read_unaligned(),
                    0,
                    "the sector index block is zero when the body is in no sector",
                );
            }
            for index in 0..DOMAIN_INDEX_BYTES {
                assert_eq!(
                    slot.add(layout::COSMOS_BODY_SLOT.extra as usize + 64 + index)
                        .read_unaligned(),
                    0,
                    "the domain index block is zero when the body is in no domain",
                );
            }
            // The shared tail words have the same meaning here as in the
            // rigid-body slot.
            assert_eq!(read_u32(slot, layout::COSMOS_BODY_SLOT.extra - 16), 0);
            assert_eq!(read_u32(slot, layout::COSMOS_BODY_SLOT.extra - 12), 0);
            assert_eq!(
                read_u64(slot, layout::COSMOS_BODY_SLOT.extra - 8),
                user_data as u64,
            );
        }
    }

    /// A command written with only the published geometry drains back through
    /// `mps-arena` unchanged.
    ///
    /// This is the Java-side contract of `SharedArena.pushForceCommand` without
    /// a JVM: write one `AddForce` slot at
    /// `cmd_ring_offset + 0 * cmd_slot_stride`, using the published field
    /// offsets, and publish `cmd_write` the way the Java class does
    /// (`mps-arena`'s release store). The drain has to hand back exactly that
    /// command with exactly those arguments — if the table named the wrong word
    /// for `body_index` or `a0`, the engine would apply a force to another body
    /// or no force at all.
    #[test]
    fn a_command_written_at_the_published_offsets_drains_through_mps_arena() {
        use mps_arena::Arena;

        let spec = mps_arena::ArenaSpec {
            magic: 0x4D50535F4152454E,
            version: 3,
            header_size: layout::HEADER_BYTES,
            body_slot_stride: layout::CORE_BODY_SLOT.stride,
            collider_slot_stride: layout::COLLIDER_STRIDE_CORE,
            cmd_slot_stride: layout::COMMAND_SLOT_STRIDE,
            event_slot_stride: 64,
            max_bodies: 1024,
            max_colliders: 1024,
            // This arena mirrors `mps-cosmos`'s *header* shape (no joint region and
            // no body cold region, so no frame-bearing header words either), but
            // it keeps a collider side so the force-law regions stay where they
            // were for this command test.
            collider_side: true,
            max_events: 1024,
            max_commands: 1024,
            // This arena mirrors `mps-cosmos`'s shape: no joint region and no
            // body cold region, so no frame-bearing header words either.
            max_joints: 0,
            joint_slot_stride: 0,
            body_cold_slot_stride: 0,
            segment_bytes: layout::SEGMENT_BYTES as u32,
            max_segments: layout::MAX_SEGMENTS,
            max_total_bytes: 1024 * 1024 * 1024,
            flag_segmented: layout::SEGMENTED_FLAG,
        };
        let arena = Arena::new(spec, 4, 0, 0, 8).expect("a small arena must fit");

        // The geometry the host reads out of the header is the geometry the
        // table publishes.
        assert_eq!(
            arena.header_u32(layout::HEADER_CMD_SLOT_STRIDE_OFFSET as usize),
            layout::COMMAND_SLOT_STRIDE,
        );
        assert_eq!(
            arena.header_u32(layout::HEADER_BODY_SLOT_STRIDE_OFFSET as usize),
            layout::CORE_BODY_SLOT.stride,
        );

        // The handshake `mps_unsafe_flags_handshake` reports is the declaration
        // the drain acknowledges.
        arena.set_header_u32(
            layout::HEADER_FLAGS_OFFSET as usize,
            arena.flags() | layout::FLAGS_HANDSHAKE,
        );
        assert_eq!(arena.host_protocol(), layout::PROTOCOL_VERSION);

        let ring = arena.header_u64(layout::HEADER_CMD_RING_OFFSET as usize) as usize;
        let slot = arena.as_ptr().cast_mut().wrapping_add(ring);
        let args = [1.5_f64, -2.25, 3.75];
        // SAFETY: the ring offset came out of the header, slot 0 is inside the
        // 8-command capacity, and each write is an unaligned store into a slot
        // this test owns (nothing else is draining it).
        unsafe {
            (slot.add(layout::COMMAND_TYPE_OFFSET as usize) as *mut u32)
                .write_unaligned(layout::COMMAND_ADD_FORCE);
            (slot.add(layout::COMMAND_BODY_OFFSET as usize) as *mut u32).write_unaligned(2);
            for (index, value) in args.iter().enumerate() {
                (slot.add(
                    layout::COMMAND_ARG_BASE as usize + index * layout::COMMAND_ARG_STRIDE as usize,
                ) as *mut f64)
                    .write_unaligned(*value);
            }
        }
        // Commit: bump the write index the way `SharedArena.pushForceCommand`
        // does, i.e. after the slot is written.
        arena.set_header_u32(layout::HEADER_CMD_WRITE_OFFSET as usize, 1);

        let drained = arena.drain_commands();
        assert_eq!(drained.len(), 1, "exactly the one command was pending");
        let command = drained[0];
        assert_eq!(command.cmd_type, layout::COMMAND_ADD_FORCE);
        assert_eq!(command.kind(), Some(mps_arena::CommandType::AddForce));
        assert_eq!(
            command.body_index, 2,
            "body_index lands at the published offset"
        );
        assert_eq!(
            command.vec_at(0),
            args,
            "a0..a2 land at the published offsets",
        );
        assert_eq!(
            command.args[3..],
            [0.0; 4],
            "the arguments the command does not use are left as the host wrote them",
        );
        // The drain reset the index, so the next frame starts empty.
        assert_eq!(arena.pending_command_count(), 0);
    }

    /// Read a `u64` at `offset` bytes into `slot`.
    ///
    /// # Safety
    ///
    /// `slot` must point to at least `offset + 8` readable bytes.
    unsafe fn read_u64(slot: *const u8, offset: u32) -> u64 {
        unsafe { (slot.add(offset as usize) as *const u64).read_unaligned() }
    }

    /// Read a `u32` at `offset` bytes into `slot`.
    ///
    /// # Safety
    ///
    /// `slot` must point to at least `offset + 4` readable bytes.
    unsafe fn read_u32(slot: *const u8, offset: u32) -> u32 {
        unsafe { (slot.add(offset as usize) as *const u32).read_unaligned() }
    }

    /// Read an `f64` at `offset` bytes into `slot`.
    ///
    /// # Safety
    ///
    /// `slot` must point to at least `offset + 8` readable bytes.
    unsafe fn read_f64(slot: *const u8, offset: u32) -> f64 {
        unsafe { (slot.add(offset as usize) as *const f64).read_unaligned() }
    }

    /// Parse a `private static final int <name> = <value>;` line out of the Java class.
    fn java_int_constant(source: &str, name: &str) -> u64 {
        let needle = format!("static final int {name} = ");
        let start = source
            .find(&needle)
            .unwrap_or_else(|| panic!("SharedArena.java no longer declares {name}"));
        let rest = &source[start + needle.len()..];
        let end = rest
            .find(';')
            .unwrap_or_else(|| panic!("{name} has no terminator"));
        rest[..end]
            .trim()
            .parse()
            .unwrap_or_else(|err| panic!("{name} is not a decimal literal: {err}"))
    }

    /// Parse a `private static final long <name> = 0x...L;` line out of the Java class.
    fn java_hex_constant(source: &str, name: &str) -> u64 {
        let needle = format!("static final long {name} = ");
        let start = source
            .find(&needle)
            .unwrap_or_else(|| panic!("SharedArena.java no longer declares {name}"));
        let rest = &source[start + needle.len()..];
        let end = rest
            .find(';')
            .unwrap_or_else(|| panic!("{name} has no terminator"));
        let literal = rest[..end].trim().trim_end_matches(['L', 'l']);
        let hex = literal
            .strip_prefix("0x")
            .or_else(|| literal.strip_prefix("0X"))
            .unwrap_or_else(|| panic!("{name} is not a hex literal"));
        u64::from_str_radix(hex, 16).unwrap_or_else(|err| panic!("{name} is not hex: {err}"))
    }

    /// The generated Java accessor hardcodes the magic and layout version of the two
    /// arenas, because a JVM cannot read a Rust `const`. Nothing else ties those two
    /// copies together, and a stale one fails as a *runtime* rejection of a perfectly
    /// good arena -- `SharedArena.map` throws before a single byte is read twice.
    ///
    /// This test is that tie: it parses the Java literals and compares them with the
    /// crates that own them, so bumping `MPS_ARENA_VERSION` without touching the Java
    /// class fails here, in the bumping commit.
    #[test]
    fn the_java_accessor_knows_the_arena_magic_and_version() {
        let path = crate::fixture_paths::project_root()
            .join("crates/mps-unsafe/java/org/polaris2023/mps_rigid_body/util/SharedArena.java");
        let source = std::fs::read_to_string(&path)
            .unwrap_or_else(|err| panic!("cannot read {}: {err}", path.display()));

        assert_eq!(
            java_hex_constant(&source, "MAGIC_RIGID_BODY"),
            mps_core::rapier::shared_arena::MPS_CORE_ARENA_MAGIC,
            "the Java class describes a different rigid-body arena magic"
        );
        assert_eq!(
            java_int_constant(&source, "VERSION_RIGID_BODY"),
            u64::from(mps_core::rapier::shared_arena::MPS_ARENA_VERSION),
            "the Java class describes a stale rigid-body arena version"
        );
        assert_eq!(
            java_hex_constant(&source, "MAGIC_COSMOS"),
            mps_cosmos::arena::MPS_COSMOS_ARENA_MAGIC,
            "the Java class describes a different cosmos arena magic"
        );
        assert_eq!(
            java_int_constant(&source, "VERSION_COSMOS"),
            u64::from(mps_cosmos::arena::ARENA_VERSION),
            "the Java class describes a stale cosmos arena version"
        );
    }
}
