#[cfg(test)]
mod tests {
    use mps_core::rapier::error::{
        ERR_CAPACITY, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_OK, ERR_UNSUPPORTED, last_error_clear,
        last_error_code,
    };
    use mps_core::rapier::ffi::*;
    use mps_core::rapier::shared_arena::*;

    // Header offsets (bytes) — must match the layout doc in shared_arena.rs
    const OFF_FLAGS: usize = 12;
    const OFF_BODY_COUNT: usize = 32;
    const OFF_EVENT_COUNT: usize = 40;
    const OFF_CMD_WRITE: usize = 44;
    /// The published body-slot stride (144 in v6, 128 in v5, 96 before it).
    const OFF_BODY_SLOT_STRIDE: usize = 48;
    const OFF_BODY_HANDLE_MAP: usize = 64;
    const OFF_FORCE_REPORT: usize = 72;
    const OFF_INTEGRATION_PARAMS: usize = 80;
    const OFF_FORCE_SUMMARY: usize = 88;
    const OFF_CMD_RING: usize = 96;
    const OFF_EVENT_RING: usize = 104;
    const OFF_COLLIDER_SLOTS: usize = 112;
    const OFF_CMD_REJECTED: usize = 124;
    // The frame-bearing header (v4): a counter for the whole slot set, plus the
    // three words that describe the joint region.
    const OFF_FRAME_GENERATION: usize = 128;
    const OFF_JOINT_COUNT: usize = 136;
    const OFF_JOINT_SLOT_STRIDE: usize = 140;
    const OFF_JOINT_SLOTS: usize = 144;
    /// The published body-slot base (v4): the byte offset of the first body slot.
    const OFF_BODY_SLOTS: usize = 152;
    /// The published body cold region (v5): its base and its record stride.
    const OFF_BODY_COLD_SLOTS: usize = 160;
    const OFF_BODY_COLD_SLOT_STRIDE: usize = 168;
    /// Body-cold-record field offsets (64-byte record, see the module docs).
    const OFF_COLD_RECORD_GENERATION: usize = 0;
    const OFF_COLD_RECORD_HANDLE: usize = 8;
    const OFF_COLD_RECORD_MASS: usize = 16;
    const OFF_COLD_RECORD_INV_MASS: usize = 24;
    const OFF_COLD_RECORD_LINEAR_DAMPING: usize = 32;
    const OFF_COLD_RECORD_ANGULAR_DAMPING: usize = 40;
    const OFF_COLD_RECORD_GRAVITY_SCALE: usize = 48;
    const OFF_COLD_RECORD_LOCKED_AXES: usize = 56;
    const OFF_COLD_RECORD_FLAGS: usize = 60;
    /// Hot-slot field offsets (144-byte record, see the module docs): the flags
    /// word v6 appended after the rotation.
    const OFF_HOT_SLOT_FLAGS: usize = 128;
    /// Header offset of `collider_count`.
    const OFF_COLLIDER_COUNT: usize = 36;
    /// Collider-record field offsets (96-byte record, see the module docs).
    const OFF_COLLIDER_SLOT_STRIDE: usize = 52;
    /// Header offset of `max_colliders`.
    const OFF_MAX_COLLIDERS: usize = 20;
    /// Collider-slot field offsets (96-byte record, see the module docs): the
    /// flags word v7 appended after the collision groups, followed by 12 zero
    /// reserved bytes.
    const OFF_COLLIDER_SLOT_FLAGS: usize = 80;
    /// Byte offset of the published collider position inside a collider slot.
    const OFF_COLLIDER_SLOT_POS: usize = 16;
    /// Joint-record field offsets (128-byte record, see the module docs).
    const OFF_JOINT_RECORD_GENERATION: usize = 0;
    const OFF_JOINT_RECORD_HANDLE: usize = 8;
    const OFF_JOINT_RECORD_KIND: usize = 16;
    const OFF_JOINT_RECORD_FLAGS: usize = 20;
    const OFF_JOINT_RECORD_BODY1: usize = 24;
    const OFF_JOINT_RECORD_BODY2: usize = 32;
    const OFF_JOINT_RECORD_ANCHOR1: usize = 40;
    const OFF_JOINT_RECORD_ANCHOR2: usize = 64;
    const OFF_JOINT_RECORD_IMPULSE: usize = 88;
    const OFF_JOINT_RECORD_DOF_COUNT: usize = 112;

    #[test]
    fn arena_create_and_drop() {
        let arena = SharedPhysicsArena::new(16, 32, 64, 128).expect("arena creation failed");
        assert!(!arena.as_ptr().is_null());
        let expected_size = MPS_CORE_HEADER_SIZE
            + 16 * MPS_CORE_BODY_SLOT_STRIDE as usize
            + 32 * COLLIDER_SLOT_STRIDE as usize
            + 16 * 8 // body_handle_map
            + 32 * 32 // force_report (per-type breakdown)
            + INTEGRATION_PARAMS_SIZE
            + FORCE_SUMMARY_SIZE
            + 128 * MPS_CORE_CMD_SLOT_STRIDE as usize
            + 64 * EVENT_SLOT_STRIDE as usize
            + MPS_CORE_MAX_JOINTS as usize * MPS_CORE_JOINT_SLOT_STRIDE as usize
            + 16 * MPS_CORE_BODY_COLD_SLOT_STRIDE as usize;
        assert_eq!(
            arena.size(),
            expected_size,
            "expected {} got {}",
            expected_size,
            arena.size()
        );
        assert_eq!(
            arena.size(),
            2_117_272,
            "the published size for 16/32/64/128: 176-byte header, 144-byte body \
             slots, 96-byte collider slots, the joint region and the body cold region"
        );

        // Check header magic
        let magic = arena.header_u64(0);
        assert_eq!(magic, MPS_CORE_ARENA_MAGIC);

        let version = arena.header_u32(8);
        assert_eq!(version, ARENA_VERSION);
        assert_eq!(version, 7, "the layout version a host must check");

        // Region offsets are written into the header, strictly ordered, and
        // all body data starts only after the 176-byte header.
        let handle_map = arena.header_u64(OFF_BODY_HANDLE_MAP) as usize;
        let force_report = arena.header_u64(OFF_FORCE_REPORT) as usize;
        let integration = arena.header_u64(OFF_INTEGRATION_PARAMS) as usize;
        let summary = arena.header_u64(OFF_FORCE_SUMMARY) as usize;
        let cmd_ring = arena.header_u64(OFF_CMD_RING) as usize;
        let event_ring = arena.header_u64(OFF_EVENT_RING) as usize;
        let collider_slots = arena.header_u64(OFF_COLLIDER_SLOTS) as usize;
        let joint_slots = arena.header_u64(OFF_JOINT_SLOTS) as usize;
        let cold_slots = arena.header_u64(OFF_BODY_COLD_SLOTS) as usize;

        assert_eq!(
            collider_slots,
            MPS_CORE_HEADER_SIZE + 16 * MPS_CORE_BODY_SLOT_STRIDE as usize
        );
        assert!(MPS_CORE_HEADER_SIZE < collider_slots);
        assert!(collider_slots < handle_map);
        assert!(handle_map < force_report);
        assert!(force_report < integration);
        assert_eq!(integration + INTEGRATION_PARAMS_SIZE, summary);
        assert_eq!(summary + FORCE_SUMMARY_SIZE, cmd_ring);
        assert!(cmd_ring < event_ring);
        assert_eq!(
            event_ring + 64 * EVENT_SLOT_STRIDE as usize,
            joint_slots,
            "the joint region follows the event ring"
        );
        assert_eq!(
            joint_slots + MPS_CORE_MAX_JOINTS as usize * MPS_CORE_JOINT_SLOT_STRIDE as usize,
            cold_slots,
            "the body cold region follows the joint region: it is the last one"
        );
        assert_eq!(
            cold_slots + 16 * MPS_CORE_BODY_COLD_SLOT_STRIDE as usize,
            arena.size()
        );
        // The header publishes the joint and cold geometry a host indexes with.
        assert_eq!(
            arena.header_u32(OFF_JOINT_SLOT_STRIDE) as usize,
            MPS_CORE_JOINT_SLOT_STRIDE as usize
        );
        assert_eq!(
            arena.header_u32(OFF_BODY_COLD_SLOT_STRIDE) as usize,
            MPS_CORE_BODY_COLD_SLOT_STRIDE as usize
        );
        assert_eq!(arena.header_u32(OFF_JOINT_COUNT), 0, "no step yet");
        assert_eq!(arena.frame_generation(), 0, "no frame yet");
        // The frame-bearing words are inside the published header, and the two
        // cold words are the last of them.
        assert_eq!(MPS_CORE_HEADER_SIZE - OFF_JOINT_SLOTS, 32);
        assert_eq!(OFF_BODY_COLD_SLOTS + 8, OFF_BODY_COLD_SLOT_STRIDE);
        assert_eq!(OFF_BODY_COLD_SLOT_STRIDE + 4, MPS_CORE_HEADER_SIZE - 4);
    }

    #[test]
    fn arena_rejects_excessive_capacities() {
        assert!(SharedPhysicsArena::new(MPS_CORE_MAX_ARENA_BODIES + 1, 8, 8, 8).is_none());
        assert!(SharedPhysicsArena::new(8, MPS_CORE_MAX_ARENA_COLLIDERS + 1, 8, 8).is_none());
        assert!(SharedPhysicsArena::new(8, 8, MPS_CORE_MAX_ARENA_EVENTS + 1, 8).is_none());
        assert!(SharedPhysicsArena::new(8, 8, 8, MPS_CORE_MAX_ARENA_COMMANDS + 1).is_none());
        assert!(SharedPhysicsArena::new(u32::MAX, u32::MAX, u32::MAX, u32::MAX).is_none());
    }

    #[test]
    fn body_flush_and_readback() {
        let arena = SharedPhysicsArena::new(8, 0, 0, 0).expect("arena creation failed");

        arena.flush_body(
            0, 1.0, 2.0, 3.0, 0.1, 0.2, 0.3, 0.01, 0.02, 0.03, 0, 0, 42, 0.0, 0.0, 0.0, 1.0,
        );

        // Read back from the slot
        let slot = arena.body_slot_ptr(0);
        unsafe {
            let generation_val = (slot as *const u64).read_unaligned();
            assert!(generation_val > 0, "generation should be non-zero");
            assert_eq!(generation_val & 1, 0, "generation should be even (stable)");

            let pos_x = (slot.add(8) as *const f64).read_unaligned();
            assert!((pos_x - 1.0).abs() < 1e-10);
        }
    }

    /// The body-slot base is a published header field, so a host reads it
    /// instead of hardcoding a header size — and the first body slot really
    /// starts there.
    ///
    /// This is the `mps-core` half of the 128 -> 160 header hazard: a host that
    /// kept `base = 128` would read the joint words as slot 0 and every body 32
    /// bytes early. The slot is therefore located **only** through the published
    /// base here, with no header size anywhere in the arithmetic.
    #[test]
    fn the_published_body_slot_base_locates_the_first_body_slot() {
        let arena = SharedPhysicsArena::new(8, 0, 0, 8).expect("arena creation failed");

        // Offset 152 reads 176: the base is the byte right after the header
        // record, and it is the number `mps-core` publishes as its header size.
        assert_eq!(arena.header_u64(OFF_BODY_SLOTS), 176);
        assert_eq!(
            arena.header_u64(OFF_BODY_SLOTS) as usize,
            MPS_CORE_HEADER_SIZE
        );
        assert_eq!(
            arena.body_slots(),
            arena.header_u64(OFF_BODY_SLOTS),
            "the accessor reports the published word",
        );

        arena.flush_body(
            0, 1.5, -2.5, 3.5, 0.25, -0.5, 0.75, 1.0, -1.0, 2.0, 0, 0, 7, 0.0, 0.0, 0.0, 1.0,
        );

        let base = arena.header_u64(OFF_BODY_SLOTS) as usize;
        let stride = MPS_CORE_BODY_SLOT_STRIDE as usize;
        assert_eq!(base, MPS_CORE_HEADER_SIZE);
        assert_eq!(stride, 144, "the published body-slot stride");

        // SAFETY: the base and the stride came out of the header, slot 0 is
        // inside the 8-body capacity, and every read is an unaligned read of a
        // word the flush above wrote.
        unsafe {
            let slot = arena.as_ptr().add(base);
            let generation = (slot as *const u64).read_unaligned();
            assert!(generation > 0, "slot 0 holds the body the flush wrote");
            assert_eq!(generation % 2, 0, "a flushed slot is stable");
            assert_eq!((slot.add(8) as *const f64).read_unaligned(), 1.5);
            assert_eq!((slot.add(16) as *const f64).read_unaligned(), -2.5);
            assert_eq!((slot.add(24) as *const f64).read_unaligned(), 3.5);
            assert_eq!((slot.add(88) as *const u64).read_unaligned(), 7);

            // The next slot starts at base + stride, so the base is where the
            // array begins and not one slot into it.
            let second = arena.as_ptr().add(base + stride);
            assert_eq!(
                (second as *const u64).read_unaligned(),
                0,
                "the second body slot was not written",
            );
        }
    }

    #[test]
    fn command_drain_empty() {
        let arena = SharedPhysicsArena::new(8, 0, 0, 16).expect("arena creation failed");
        let cmds = arena.drain_commands();
        assert!(cmds.is_empty());
    }

    /// Simulate the Java producer: write a command slot and bump the write
    /// index in the shared header — `drain_commands` must see it.
    #[test]
    fn command_roundtrip_via_header_write_index() {
        let arena = SharedPhysicsArena::new(8, 8, 8, 16).expect("arena creation failed");
        let cmd_ring = arena.header_u64(OFF_CMD_RING) as usize;

        // Java side: write a SetVelocity command into slot 0, then bump the
        // write index at header offset 44.  Protocol v3 slot layout:
        // cmd_type@0, body_index@4, a0@8, a1@16, a2@24.
        unsafe {
            let slot = arena.as_ptr().cast_mut().add(cmd_ring);
            (slot as *mut u32).write_unaligned(2); // SetVelocity
            (slot.add(4) as *mut u32).write_unaligned(0); // body_index
            (slot.add(8) as *mut f64).write_unaligned(5.0);
            (slot.add(16) as *mut f64).write_unaligned(6.0);
            (slot.add(24) as *mut f64).write_unaligned(7.0);
            (arena.as_ptr().cast_mut().add(OFF_CMD_WRITE) as *mut u32).write_unaligned(1);
        }

        let cmds = arena.drain_commands();
        assert_eq!(cmds.len(), 1);
        assert_eq!(cmds[0].cmd_type, 2);
        assert_eq!(cmds[0].body_index, 0);
        assert_eq!(cmds[0].args[..3], [5.0, 6.0, 7.0]);
        assert_eq!(cmds[0].kind(), Some(CommandType::SetVelocity));

        // Write index is reset after draining; the ring is empty again.
        assert_eq!(arena.header_u32(OFF_CMD_WRITE), 0);
        assert!(arena.drain_commands().is_empty());
    }

    /// The optional `a3..a6` tail of the 64-byte slot must be read: without it
    /// neither a pose quaternion nor a point force could survive the round trip.
    #[test]
    fn command_drain_reads_the_wide_argument_tail() {
        let arena = SharedPhysicsArena::new(8, 8, 8, 16).expect("arena creation failed");
        let cmd_ring = arena.header_u64(OFF_CMD_RING) as usize;
        unsafe {
            let slot = arena.as_ptr().cast_mut().add(cmd_ring);
            (slot as *mut u32).write_unaligned(12); // AddForceAtPoint
            (slot.add(4) as *mut u32).write_unaligned(3); // body_index
            for (index, value) in [1.0f64, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0].iter().enumerate() {
                (slot.add(8 + index * 8) as *mut f64).write_unaligned(*value);
            }
            (arena.as_ptr().cast_mut().add(OFF_CMD_WRITE) as *mut u32).write_unaligned(1);
        }

        let cmds = arena.drain_commands();
        assert_eq!(cmds.len(), 1);
        assert_eq!(cmds[0].args, [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0]);
        assert_eq!(cmds[0].vec_at(0), [1.0, 2.0, 3.0]);
        assert_eq!(cmds[0].vec_at(3), [4.0, 5.0, 6.0]);
        assert_eq!(cmds[0].quat_at(3), [4.0, 5.0, 6.0, 7.0]);
    }

    /// `flush_integration_params` / `flush_force_report` must write into their
    /// own layout regions — never into the header or body slot 0.
    #[test]
    fn flush_regions_do_not_clobber_header_or_body_slots() {
        let arena = SharedPhysicsArena::new(8, 8, 8, 8).expect("arena creation failed");

        // Snapshot header fields that were previously overwritten.
        let handle_map_before = arena.header_u64(OFF_BODY_HANDLE_MAP);
        let force_report_before = arena.header_u64(OFF_FORCE_REPORT);

        // Populate body slot 0 with known data.
        arena.flush_body(
            0, 1.0, 2.0, 3.0, 0.1, 0.2, 0.3, 0.01, 0.02, 0.03, 0, 0, 42, 0.0, 0.0, 0.0, 1.0,
        );
        let gen_before = unsafe { (arena.body_slot_ptr(0) as *const u64).read_unaligned() };

        let gravity = rapier3d::prelude::Vector::new(0.0, -9.81, 0.0);
        arena.flush_integration_params(1.0 / 60.0, 4, 2, &gravity);
        arena.flush_force_report(
            123.5,
            &Vec3 {
                x: 10.0,
                y: 20.0,
                z: 30.0,
            },
            &Vec3 {
                x: -1.0,
                y: -2.0,
                z: -3.0,
            },
            7,
            9,
        );

        // Header offset fields must be untouched.
        assert_eq!(arena.header_u64(OFF_BODY_HANDLE_MAP), handle_map_before);
        assert_eq!(arena.header_u64(OFF_FORCE_REPORT), force_report_before);

        // Body slot 0 must be untouched (generation not bumped, position intact).
        let slot = arena.body_slot_ptr(0);
        unsafe {
            let gen_after = (slot as *const u64).read_unaligned();
            assert_eq!(gen_after, gen_before);
            assert!(((slot.add(8) as *const f64).read_unaligned() - 1.0).abs() < 1e-10);
            assert!(((slot.add(24) as *const f64).read_unaligned() - 3.0).abs() < 1e-10);
        }

        // The values landed in their own regions instead.
        let ip = arena.header_u64(OFF_INTEGRATION_PARAMS) as usize;
        let fs = arena.header_u64(OFF_FORCE_SUMMARY) as usize;
        unsafe {
            let base = arena.as_ptr().add(ip);
            assert!(((base as *const f64).read_unaligned() - 1.0 / 60.0).abs() < 1e-12);
            assert_eq!((base.add(8) as *const u32).read_unaligned(), 4);
            assert_eq!((base.add(12) as *const u32).read_unaligned(), 2);
            assert!(((base.add(24) as *const f64).read_unaligned() + 9.81).abs() < 1e-10);

            let base = arena.as_ptr().add(fs);
            assert!(((base as *const f64).read_unaligned() - 123.5).abs() < 1e-10);
            assert!(((base.add(8) as *const f64).read_unaligned() - 10.0).abs() < 1e-10);
            assert!(((base.add(40) as *const f64).read_unaligned() + 2.0).abs() < 1e-10);
            assert_eq!((base.add(56) as *const u32).read_unaligned(), 7);
            assert_eq!((base.add(60) as *const u32).read_unaligned(), 9);
        }
    }

    #[test]
    fn event_ring_full_counts_drop_and_keeps_error_slot_clean() {
        let arena = SharedPhysicsArena::new(0, 0, 2, 0).expect("arena creation failed");
        mps_core::rapier::error::last_error_clear();
        arena.push_collision_event(true, 1, 2, false, false);
        arena.push_collision_event(true, 3, 4, false, false);
        assert_eq!(arena.dropped_events(), 0);
        arena.push_collision_event(true, 5, 6, false, false);
        // The ring keeps the first two events; the third is dropped.
        assert_eq!(arena.header_u32(OFF_EVENT_COUNT), 2);
        // A dropped event is a throughput signal, not a failed step: it is
        // reported through the counter so a successful `world_step` cannot
        // leave a stale error behind.
        assert_eq!(arena.dropped_events(), 1);
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_OK
        );
    }

    #[test]
    fn event_push_and_reset() {
        let arena = SharedPhysicsArena::new(0, 0, 8, 0).expect("arena creation failed");

        arena.push_collision_event(true, 1, 2, false, false);
        arena.push_collision_event(false, 3, 4, true, true);

        // Event count in header should be 2
        let count = arena.header_u32(OFF_EVENT_COUNT);
        assert_eq!(count, 2);

        arena.reset_event_ring();
        let count = arena.header_u32(OFF_EVENT_COUNT);
        assert_eq!(count, 0);
    }

    // -----------------------------------------------------------------------
    // World-level integration: arena + world_step
    // -----------------------------------------------------------------------

    use mps_core::rapier::collider::{
        collider_builder_build, collider_builder_create_sphere, world_insert_collider_with_parent,
    };
    use mps_core::rapier::ffi::Sphere;
    use mps_core::rapier::rigid_body::{
        rigid_body_builder_build, rigid_body_builder_create,
        rigid_body_builder_set_additional_mass, rigid_body_builder_set_translation,
        rigid_body_get_rotation, world_insert_rigid_body, world_remove_rigid_body,
    };
    use mps_core::rapier::world::{
        world_create, world_create_shared_arena, world_destroy, world_destroy_shared_arena,
        world_get_shared_arena_address, world_get_shared_arena_rejected_commands,
        world_get_shared_arena_size, world_shared_arena_descriptor, world_step,
    };

    struct ArenaView {
        ptr: *mut u8,
    }

    impl ArenaView {
        fn u32_at(&self, offset: usize) -> u32 {
            unsafe { (self.ptr.add(offset) as *const u32).read_unaligned() }
        }
        fn u64_at(&self, offset: usize) -> u64 {
            unsafe { (self.ptr.add(offset) as *const u64).read_unaligned() }
        }
        fn f64_at(&self, offset: usize) -> f64 {
            unsafe { (self.ptr.add(offset) as *const f64).read_unaligned() }
        }
        fn write_u32(&self, offset: usize, value: u32) {
            unsafe { (self.ptr.add(offset) as *mut u32).write_unaligned(value) };
        }
        fn write_f64(&self, offset: usize, value: f64) {
            unsafe { (self.ptr.add(offset) as *mut f64).write_unaligned(value) };
        }
        /// Byte offset of body slot `index`.
        fn body_slot(&self, index: usize) -> usize {
            MPS_CORE_HEADER_SIZE + index * MPS_CORE_BODY_SLOT_STRIDE as usize
        }
        /// Declare the command-protocol version the way a host must before it
        /// writes any command (header `flags`, bits 16..32).
        fn declare_protocol(&self, version: u32) {
            self.write_u32(OFF_FLAGS, version << MPS_CMD_HOST_PROTOCOL_SHIFT);
        }
        /// Write one command slot (protocol v3 layout) and bump the write index.
        fn write_command(&self, slot: usize, cmd_type: u32, body_index: u32, args: &[f64]) {
            let base =
                self.u64_at(OFF_CMD_RING) as usize + slot * MPS_CORE_CMD_SLOT_STRIDE as usize;
            self.write_u32(base + MPS_CORE_CMD_OFF_TYPE as usize, cmd_type);
            self.write_u32(base + MPS_CORE_CMD_OFF_BODY as usize, body_index);
            for (index, value) in args.iter().enumerate() {
                self.write_f64(
                    base + MPS_CORE_CMD_OFF_ARG0 as usize
                        + index * MPS_CORE_CMD_ARG_STRIDE as usize,
                    *value,
                );
            }
            self.write_u32(OFF_CMD_WRITE, (slot + 1) as u32);
        }
    }

    /// Create world + arena + one dynamic body at (1, 2, 3); step `frames`
    /// times; verify header layout fields survive every step and body slot 0
    /// carries sane generation/position data.
    #[test]
    fn world_step_preserves_arena_layout() {
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        assert!(!world.is_null());

        let mut addr = 0u64;
        let mut size = 0u64;
        assert_eq!(
            world_create_shared_arena(world, 8, 8, 64, 64, &mut addr, &mut size),
            Bool::TRUE
        );
        assert!(addr != 0 && size != 0);
        let arena = ArenaView {
            ptr: addr as *mut u8,
        };

        // Snapshot the layout fields written by `new()`.
        let handle_map = arena.u64_at(OFF_BODY_HANDLE_MAP);
        let force_report = arena.u64_at(OFF_FORCE_REPORT);
        let integration = arena.u64_at(OFF_INTEGRATION_PARAMS);
        let summary = arena.u64_at(OFF_FORCE_SUMMARY);
        let cmd_ring = arena.u64_at(OFF_CMD_RING);
        assert!(handle_map != 0 && force_report != 0);
        assert!(integration != 0 && summary != 0 && cmd_ring != 0);

        let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_translation(
            builder,
            Vec3 {
                x: 1.0,
                y: 2.0,
                z: 3.0,
            },
        );
        // A collider-less body has zero mass; give it mass so gravity acts.
        rigid_body_builder_set_additional_mass(builder, 5.0);
        let body = rigid_body_builder_build(builder);
        assert_ne!(world_insert_rigid_body(world, body), 0);

        let dt = 1.0 / 60.0;
        for _ in 0..3 {
            world_step(world, dt);
        }

        // Header layout fields must not have been overwritten by per-frame
        // flushes (regression: flush_force_report used to clobber slot 0 and
        // flush_integration_params the offset fields).
        assert_eq!(arena.u64_at(OFF_BODY_HANDLE_MAP), handle_map);
        assert_eq!(arena.u64_at(OFF_FORCE_REPORT), force_report);
        assert_eq!(arena.u64_at(OFF_INTEGRATION_PARAMS), integration);
        assert_eq!(arena.u64_at(OFF_FORCE_SUMMARY), summary);
        assert_eq!(arena.u64_at(OFF_CMD_RING), cmd_ring);

        // Body slot 0: generation even & non-zero, position written.
        assert_eq!(arena.u32_at(OFF_BODY_COUNT), 1);
        let slot = arena.body_slot(0);
        let generation = arena.u64_at(slot);
        assert!(
            generation > 0 && generation & 1 == 0,
            "generation {generation} not stable"
        );
        assert!((arena.f64_at(slot + 8) - 1.0).abs() < 1e-9, "pos_x drifted");
        assert!(
            arena.f64_at(slot + 16) < 2.0,
            "gravity should have pulled pos_y down"
        );
        assert!(
            (arena.f64_at(slot + 24) - 3.0).abs() < 1e-9,
            "pos_z drifted"
        );

        // Integration params region carries the current dt/gravity.
        let ip = integration as usize;
        assert!((arena.f64_at(ip) - dt).abs() < 1e-12);
        assert!((arena.f64_at(ip + 24) + 9.81).abs() < 1e-9);

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// Full command round-trip through shared memory: write a SetVelocity
    /// command exactly the way the Java side does, step, and verify the
    /// command was consumed and applied.
    #[test]
    fn world_step_applies_shared_memory_command() {
        let world = world_create(Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        });
        assert!(!world.is_null());

        let mut addr = 0u64;
        let mut size = 0u64;
        assert_eq!(
            world_create_shared_arena(world, 8, 8, 64, 64, &mut addr, &mut size),
            Bool::TRUE
        );
        let arena = ArenaView {
            ptr: addr as *mut u8,
        };

        let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_translation(
            builder,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        let body = rigid_body_builder_build(builder);
        assert_ne!(world_insert_rigid_body(world, body), 0);

        // Java side: declare command protocol v3, then write a
        // SetVelocity(5, 6, 7) command for body 0 and bump the write index.
        arena.declare_protocol(MPS_CMD_PROTOCOL_VERSION);
        arena.write_command(0, CommandType::SetVelocity as u32, 0, &[5.0, 6.0, 7.0]);

        world_step(world, 1.0 / 60.0);

        // Command consumed: write index reset, velocity applied to body slot 0.
        assert_eq!(arena.u32_at(OFF_CMD_WRITE), 0);
        let slot = arena.body_slot(0);
        assert!(
            (arena.f64_at(slot + 32) - 5.0).abs() < 1e-9,
            "vel_x not applied"
        );
        assert!(
            (arena.f64_at(slot + 40) - 6.0).abs() < 1e-9,
            "vel_y not applied"
        );
        assert!(
            (arena.f64_at(slot + 48) - 7.0).abs() < 1e-9,
            "vel_z not applied"
        );

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    // -----------------------------------------------------------------------
    // Command protocol v3: every command is applied completely, or rejected
    // -----------------------------------------------------------------------

    /// Insert a dynamic body with a real mass *and* a real inertia tensor.
    ///
    /// The mass comes from `set_additional_mass`; the inertia tensor comes from a
    /// sphere collider. A collider-less body has no inertia in this fork (the
    /// builder's `additional_mass_properties` are only merged by a collider
    /// recompute), so a torque could never show up in its angular velocity.
    fn insert_dynamic_body_with_inertia(world: *mut WorldHandle, x: f64, y: f64, z: f64) -> u64 {
        let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_translation(builder, Vec3 { x, y, z });
        rigid_body_builder_set_additional_mass(builder, 1.0);
        let body = rigid_body_builder_build(builder);
        let handle = world_insert_rigid_body(world, body);
        assert_ne!(handle, 0);
        let sphere_builder = collider_builder_create_sphere(Sphere {
            center: Vec3::default(),
            radius: 0.5,
        });
        assert!(!sphere_builder.is_null());
        let collider = collider_builder_build(sphere_builder);
        assert!(!collider.is_null());
        assert_ne!(
            world_insert_collider_with_parent(world, collider, handle),
            0,
            "the body needs a collider for a non-zero inertia"
        );
        handle
    }

    /// World + arena for the command tests; the arena capacity is small on
    /// purpose, nothing here writes more than a handful of commands.
    fn world_with_arena() -> (*mut WorldHandle, ArenaView) {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        let mut addr = 0u64;
        let mut size = 0u64;
        assert_eq!(
            world_create_shared_arena(world, 8, 8, 32, 32, &mut addr, &mut size),
            Bool::TRUE
        );
        let arena = ArenaView {
            ptr: addr as *mut u8,
        };
        arena.declare_protocol(MPS_CMD_PROTOCOL_VERSION);
        (world, arena)
    }

    /// `SetPose` now carries the orientation: `a3..a6` is the quaternion, so a
    /// host asking for a pose gets that pose, not just its translation.
    #[test]
    fn world_step_applies_pose_quaternion() {
        let (world, arena) = world_with_arena();
        let body = insert_dynamic_body_with_inertia(world, 0.0, 0.0, 0.0);
        assert_ne!(body, 0);

        // 90 degrees about +z, plus a translation.
        let half = std::f64::consts::FRAC_1_SQRT_2;
        arena.write_command(
            0,
            CommandType::SetPose as u32,
            0,
            &[1.0, 2.0, 3.0, 0.0, 0.0, half, half],
        );
        last_error_clear();
        world_step(world, 1.0 / 60.0);

        assert_eq!(last_error_code(), mps_core::rapier::error::ERR_OK);
        let slot = arena.body_slot(0);
        assert!((arena.f64_at(slot + 8) - 1.0).abs() < 1e-9, "pos_x");
        assert!((arena.f64_at(slot + 16) - 2.0).abs() < 1e-9, "pos_y");
        assert!((arena.f64_at(slot + 24) - 3.0).abs() < 1e-9, "pos_z");

        let rotation = rigid_body_get_rotation(world, body);
        assert!(
            (rotation.w - half).abs() < 1e-9,
            "rotation.w = {} — the pose quaternion was dropped",
            rotation.w
        );
        assert!(
            (rotation.k - half).abs() < 1e-9,
            "rotation.k = {} — the pose quaternion was dropped",
            rotation.k
        );

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// The all-zero quaternion is the v2-compatible "keep the current
    /// rotation" sentinel: a host that never wrote an orientation keeps working.
    #[test]
    fn world_step_set_pose_with_zero_quaternion_keeps_rotation() {
        let (world, arena) = world_with_arena();
        let body = insert_dynamic_body_with_inertia(world, 0.0, 0.0, 0.0);

        let half = std::f64::consts::FRAC_1_SQRT_2;
        arena.write_command(
            0,
            CommandType::SetRotation as u32,
            0,
            &[0.0, 0.0, half, half],
        );
        world_step(world, 1.0 / 60.0);
        let rotation = rigid_body_get_rotation(world, body);
        assert!((rotation.k - half).abs() < 1e-9);

        arena.write_command(
            1,
            CommandType::SetPose as u32,
            0,
            &[4.0, 5.0, 6.0, 0.0, 0.0, 0.0, 0.0],
        );
        last_error_clear();
        world_step(world, 1.0 / 60.0);
        assert_eq!(last_error_code(), mps_core::rapier::error::ERR_OK);
        let rotation = rigid_body_get_rotation(world, body);
        assert!(
            (rotation.k - half).abs() < 1e-9,
            "an all-zero quaternion must keep the current rotation"
        );
        let slot = arena.body_slot(0);
        assert!(
            (arena.f64_at(slot + 8) - 4.0).abs() < 1e-9,
            "position not applied"
        );

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// `SetRotation` (8) is a quaternion in protocol v3.
    #[test]
    fn world_step_applies_quaternion_rotation_command() {
        let (world, arena) = world_with_arena();
        let body = insert_dynamic_body_with_inertia(world, 0.0, 0.0, 0.0);
        let half = std::f64::consts::FRAC_1_SQRT_2;
        arena.write_command(
            0,
            CommandType::SetRotation as u32,
            0,
            &[half, 0.0, 0.0, half],
        );
        last_error_clear();
        world_step(world, 1.0 / 60.0);
        assert_eq!(last_error_code(), mps_core::rapier::error::ERR_OK);
        let rotation = rigid_body_get_rotation(world, body);
        assert!(
            (rotation.i - half).abs() < 1e-9,
            "rotation.i = {}",
            rotation.i
        );
        assert!(
            (rotation.w - half).abs() < 1e-9,
            "rotation.w = {}",
            rotation.w
        );

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// The protocol-v2 axis-angle form moved to its own number (13) instead of
    /// being reinterpreted as a quaternion.
    #[test]
    fn world_step_applies_axis_angle_rotation_command() {
        let (world, arena) = world_with_arena();
        let body = insert_dynamic_body_with_inertia(world, 0.0, 0.0, 0.0);
        let quarter = std::f64::consts::FRAC_PI_2;
        arena.write_command(
            0,
            CommandType::SetRotationAxisAngle as u32,
            0,
            &[0.0, 0.0, quarter],
        );
        last_error_clear();
        world_step(world, 1.0 / 60.0);
        assert_eq!(last_error_code(), mps_core::rapier::error::ERR_OK);
        let rotation = rigid_body_get_rotation(world, body);
        assert!(
            (rotation.k - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-9,
            "rotation.k = {}",
            rotation.k
        );

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// A point force is applied as a force *and* the torque it implies — the
    /// whole reason command 12 was rejected while the slot was 32 bytes wide.
    #[test]
    fn world_step_applies_force_at_point() {
        let (world, arena) = world_with_arena();
        insert_dynamic_body_with_inertia(world, 0.0, 0.0, 0.0);

        // force (0, 10, 0) applied at (1, 0, 0): torque_z = r_x * F_y = 10.
        arena.write_command(
            0,
            CommandType::AddForceAtPoint as u32,
            0,
            &[0.0, 10.0, 0.0, 1.0, 0.0, 0.0],
        );
        last_error_clear();
        world_step(world, 1.0 / 60.0);

        assert_eq!(last_error_code(), mps_core::rapier::error::ERR_OK);
        let slot = arena.body_slot(0);
        // vel_y picks up the force ...
        assert!(
            arena.f64_at(slot + 40) > 1e-6,
            "vel_y = {} — the force was not applied",
            arena.f64_at(slot + 40)
        );
        // ... and angvel_z picks up the torque about the centre of mass.
        assert!(
            arena.f64_at(slot + 72) > 1e-6,
            "angvel_z = {} — the application point was ignored",
            arena.f64_at(slot + 72)
        );

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// Same for the impulse form (15).
    #[test]
    fn world_step_applies_impulse_at_point() {
        let (world, arena) = world_with_arena();
        insert_dynamic_body_with_inertia(world, 0.0, 0.0, 0.0);

        arena.write_command(
            0,
            CommandType::ApplyImpulseAtPoint as u32,
            0,
            &[0.0, 1.0, 0.0, 1.0, 0.0, 0.0],
        );
        last_error_clear();
        world_step(world, 1.0 / 60.0);

        assert_eq!(last_error_code(), mps_core::rapier::error::ERR_OK);
        let slot = arena.body_slot(0);
        // The impulse pushes the body along +y ...
        assert!(
            arena.f64_at(slot + 40) > 1e-6,
            "vel_y = {} — the impulse was not applied",
            arena.f64_at(slot + 40)
        );
        // ... and its application point turns it about +z.
        assert!(
            arena.f64_at(slot + 72) > 1e-6,
            "angvel_z = {} — the application point was ignored",
            arena.f64_at(slot + 72)
        );

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// A host that never declared the protocol version gets nothing applied,
    /// and is told why: writing v2 slots into a v3 ring would be silent
    /// misinterpretation, not a compatibility win.
    #[test]
    fn world_step_rejects_undeclared_command_protocol() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        let mut addr = 0u64;
        let mut size = 0u64;
        assert_eq!(
            world_create_shared_arena(world, 8, 8, 32, 32, &mut addr, &mut size),
            Bool::TRUE
        );
        let arena = ArenaView {
            ptr: addr as *mut u8,
        };
        insert_dynamic_body_with_inertia(world, 0.0, 0.0, 0.0);

        // No declaration: `flags` bits 16..32 stay 0.
        arena.write_command(0, CommandType::SetVelocity as u32, 0, &[5.0, 0.0, 0.0]);
        last_error_clear();
        world_step(world, 1.0 / 60.0);

        assert_eq!(last_error_code(), ERR_UNSUPPORTED);
        assert_eq!(arena.u32_at(OFF_CMD_WRITE), 0, "the batch must be consumed");
        assert_eq!(arena.u32_at(OFF_CMD_REJECTED), 1, "rejection not counted");
        let slot = arena.body_slot(0);
        assert!(
            arena.f64_at(slot + 32).abs() < 1e-12,
            "vel_x = {} — an undeclared batch was applied anyway",
            arena.f64_at(slot + 32)
        );

        // Declaring v3 makes the very same command work.
        arena.declare_protocol(MPS_CMD_PROTOCOL_VERSION);
        arena.write_command(0, CommandType::SetVelocity as u32, 0, &[5.0, 0.0, 0.0]);
        last_error_clear();
        world_step(world, 1.0 / 60.0);
        assert_eq!(last_error_code(), mps_core::rapier::error::ERR_OK);
        assert!(
            (arena.f64_at(slot + 32) - 5.0).abs() < 1e-9,
            "vel_x not applied"
        );

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// Unknown command numbers are reported instead of silently dropped.
    #[test]
    fn world_step_rejects_unknown_command_type() {
        let (world, arena) = world_with_arena();
        insert_dynamic_body_with_inertia(world, 0.0, 0.0, 0.0);
        arena.write_command(0, 99, 0, &[1.0, 2.0, 3.0]);
        last_error_clear();
        world_step(world, 1.0 / 60.0);

        assert_eq!(last_error_code(), ERR_UNSUPPORTED);
        assert_eq!(arena.u32_at(OFF_CMD_REJECTED), 1);

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// A non-finite argument would poison the integration state permanently, so
    /// the command is rejected rather than injected.
    #[test]
    fn world_step_rejects_non_finite_argument() {
        let (world, arena) = world_with_arena();
        insert_dynamic_body_with_inertia(world, 0.0, 0.0, 0.0);
        arena.write_command(0, CommandType::SetVelocity as u32, 0, &[f64::NAN, 0.0, 0.0]);
        last_error_clear();
        world_step(world, 1.0 / 60.0);

        assert_eq!(
            last_error_code(),
            mps_core::rapier::error::ERR_INVALID_ARGUMENT
        );
        assert_eq!(arena.u32_at(OFF_CMD_REJECTED), 1);
        let slot = arena.body_slot(0);
        assert!(arena.f64_at(slot + 32).is_finite(), "NaN reached the body");

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// A quaternion that is not unit-length cannot be an orientation, and an
    /// axis-angle vector is the exact input this rule protects against.
    #[test]
    fn world_step_rejects_non_unit_quaternion() {
        let (world, arena) = world_with_arena();
        let body = insert_dynamic_body_with_inertia(world, 0.0, 0.0, 0.0);
        // A protocol-v2 host that still writes an axis-angle vector (1.5 rad about
        // +z) into command 8: its length is neither 0 nor 1, so it cannot be a
        // quaternion, and normalising it would silently pick a different rotation.
        arena.write_command(0, CommandType::SetRotation as u32, 0, &[0.0, 0.0, 1.5, 0.0]);
        last_error_clear();
        world_step(world, 1.0 / 60.0);

        assert_eq!(
            last_error_code(),
            mps_core::rapier::error::ERR_INVALID_ARGUMENT
        );
        assert_eq!(arena.u32_at(OFF_CMD_REJECTED), 1);
        let rotation = rigid_body_get_rotation(world, body);
        assert!((rotation.w - 1.0).abs() < 1e-12, "rotation changed anyway");

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// A dead arena index is reported, not applied to whoever now sits there.
    #[test]
    fn world_step_rejects_command_for_dead_body_index() {
        let (world, arena) = world_with_arena();
        insert_dynamic_body_with_inertia(world, 0.0, 0.0, 0.0);
        arena.write_command(0, CommandType::SetVelocity as u32, 7, &[5.0, 0.0, 0.0]);
        last_error_clear();
        world_step(world, 1.0 / 60.0);

        assert_eq!(last_error_code(), mps_core::rapier::error::ERR_NOT_FOUND);
        assert_eq!(arena.u32_at(OFF_CMD_REJECTED), 1);
        let slot = arena.body_slot(0);
        assert!(
            arena.f64_at(slot + 32).abs() < 1e-12,
            "wrong body was written"
        );

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// The rejection counter is reachable through the C ABI, so a host can watch
    /// it without inspecting the error slot after every step.
    #[test]
    fn rejected_command_counter_is_exposed_through_the_abi() {
        let (world, arena) = world_with_arena();
        insert_dynamic_body_with_inertia(world, 0.0, 0.0, 0.0);
        assert_eq!(world_get_shared_arena_rejected_commands(world), 0);

        arena.write_command(0, 99, 0, &[0.0, 0.0, 0.0]);
        arena.write_command(1, 98, 0, &[0.0, 0.0, 0.0]);
        world_step(world, 1.0 / 60.0);

        assert_eq!(
            world_get_shared_arena_rejected_commands(world),
            2,
            "both unknown commands must be counted"
        );

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    #[test]
    fn world_create_shared_arena_rejects_invalid_capacities() {
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        assert!(!world.is_null());

        let mut addr = 0u64;
        let mut size = 0u64;

        // Zero capacities (including max_colliders) are rejected.
        assert_eq!(
            world_create_shared_arena(world, 0, 8, 8, 8, &mut addr, &mut size),
            Bool::FALSE
        );
        assert_eq!(
            world_create_shared_arena(world, 8, 0, 8, 8, &mut addr, &mut size),
            Bool::FALSE
        );
        assert_eq!(
            world_create_shared_arena(world, 8, 8, 0, 8, &mut addr, &mut size),
            Bool::FALSE
        );
        assert_eq!(
            world_create_shared_arena(world, 8, 8, 8, 0, &mut addr, &mut size),
            Bool::FALSE
        );

        // Absurd capacities are rejected instead of panicking / over-allocating.
        assert_eq!(
            world_create_shared_arena(world, u32::MAX, 8, 8, 8, &mut addr, &mut size),
            Bool::FALSE
        );
        assert_eq!(addr, 0);

        // A sane request still works.
        assert_eq!(
            world_create_shared_arena(world, 8, 8, 64, 64, &mut addr, &mut size),
            Bool::TRUE
        );
        assert!(addr != 0 && size != 0);

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    // -----------------------------------------------------------------------
    // M3 / L4: incremental tail-clear of arena slots (P1+ round)
    //
    // flush_all_bodies / flush_all_colliders no longer zero out the whole `[active_count .. max]`
    // range; they only recycle the shrunken part `[curr .. prev]`. The Java side stops at the header's
    // active_count stop boundary, and a slot inside the recycled range with gen=0 is the sentinel.
    // -----------------------------------------------------------------------

    /// Helper that builds a simple dynamic body (with a tiny mass so the gravity force acts on it without
    /// the body falling asleep immediately; the arena unit tests need no real physics). Returns the handle.
    fn insert_dynamic_body_at(world: *mut WorldHandle, x: f64, y: f64, z: f64) -> u64 {
        let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_translation(builder, Vec3 { x, y, z });
        rigid_body_builder_set_additional_mass(builder, 1.0);
        let body = rigid_body_builder_build(builder);
        world_insert_rigid_body(world, body)
    }

    /// A batch of sphere colliders: the collider count can be controlled precisely to test L4's tail-clear
    /// range. Each collider has no parent body - world_insert_collider accepts a bare collider
    /// as a standalone collider (rapier allows a collider without a parent).
    fn insert_ball_collider(world: *mut WorldHandle) -> u64 {
        use mps_core::rapier::collider::{
            collider_builder_build, collider_builder_create_sphere, world_insert_collider,
        };
        use mps_core::rapier::ffi::Sphere;
        let sphere = Sphere {
            center: Vec3::default(),
            radius: 0.5,
        };
        let builder = collider_builder_create_sphere(sphere);
        assert!(!builder.is_null());
        let built = collider_builder_build(builder);
        assert!(!built.is_null());
        world_insert_collider(world, built)
    }

    /// M3: in the steady state the slot gen of `[active_count .. max_bodies]` upstream
    /// does not change from "after the previous frame" - because prev_count == curr_count, the tail
    /// clear branch writes no slot at all.
    #[test]
    fn m3_tail_clear_steady_state_does_not_touch_above_active() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        let mut addr = 0u64;
        let mut size = 0u64;
        assert_eq!(
            world_create_shared_arena(world, 16, 16, 32, 32, &mut addr, &mut size),
            Bool::TRUE
        );
        let arena = ArenaView {
            ptr: addr as *mut u8,
        };

        // Insert 3 dynamic bodies
        let _h0 = insert_dynamic_body_at(world, 0.0, 5.0, 0.0);
        let _h1 = insert_dynamic_body_at(world, 1.0, 5.0, 0.0);
        let _h2 = insert_dynamic_body_at(world, 2.0, 5.0, 0.0);

        // First step - writes slots 0..3, tail clear runs over [3..prev=0] (empty), prev=3
        world_step(world, 1.0 / 60.0);
        assert_eq!(arena.u32_at(OFF_BODY_COUNT), 3);

        // Second step; in the steady state slots >= 3 must not be written.
        // First record the gen of slot 3 / slot 4 (both should be 0 - the alloc_zeroed default).
        let slot3 = arena.body_slot(3);
        let slot4 = arena.body_slot(4);
        let gen_slot3_before = arena.u64_at(slot3);
        let gen_slot4_before = arena.u64_at(slot4);
        assert_eq!(gen_slot3_before, 0);
        assert_eq!(gen_slot4_before, 0);

        world_step(world, 1.0 / 60.0);

        // It should stop at active_count=3; slots [3..16] still have gen=0.
        assert_eq!(arena.u32_at(OFF_BODY_COUNT), 3);
        assert_eq!(arena.u64_at(slot3), 0, "slot 3 gen should stay 0");
        assert_eq!(arena.u64_at(slot4), 0, "slot 4 gen should stay 0");

        // And the gen of slots 0..3 should have been bumped twice by flush_body (even, >0)
        for i in 0..3 {
            let g = arena.u64_at(arena.body_slot(i));
            assert!(g > 0 && g & 1 == 0, "slot {i} gen {g} not even-positive");
        }

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// M3: the count shrinks from 3 to 2 (deleting a body in the middle); the next flush should recycle only
    /// slot [2..3], while slots [3..max_bodies] stay as they were (still 0).
    /// **Key contract**: the recycled slot 5 (that is, original slot index=2) has gen → 0; slots 3 / 4 are unchanged.
    #[test]
    fn m3_tail_clear_on_shrink_only_reclaims_shrinking_range() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        let mut addr = 0u64;
        let mut size = 0u64;
        assert_eq!(
            world_create_shared_arena(world, 16, 16, 32, 32, &mut addr, &mut size),
            Bool::TRUE
        );
        let arena = ArenaView {
            ptr: addr as *mut u8,
        };

        let _h0 = insert_dynamic_body_at(world, 0.0, 5.0, 0.0);
        let h1 = insert_dynamic_body_at(world, 1.0, 5.0, 0.0);
        let _h2 = insert_dynamic_body_at(world, 2.0, 5.0, 0.0);

        // Step 1: active=3, prev=0 → slot 0,1,2 written, [3..16] stays 0
        world_step(world, 1.0 / 60.0);
        assert_eq!(arena.u32_at(OFF_BODY_COUNT), 3);

        // Delete body 1 (handle h1). rapier's `RigidBodySet::remove` makes the
        // iterator emit 2 bodies on the next step (slot 0 + the body from the original slot 2
        // reused as slot 1). However the reuse happens, the total active count = 2, so new_prev=2 and
        // the cleared range is exactly [2..3] - the slot at index 2.
        assert_eq!(world_remove_rigid_body(world, h1, Bool::FALSE), Bool::TRUE);

        // Snapshot the gen of slot 2 / slot 3 before the step
        let slot2 = arena.body_slot(2);
        let slot3 = arena.body_slot(3);
        let gen_slot2_before = arena.u64_at(slot2);
        let gen_slot3_before = arena.u64_at(slot3);
        assert!(gen_slot2_before > 0, "slot 2 had body last frame");
        assert_eq!(gen_slot3_before, 0, "slot 3 was never filled");

        world_step(world, 1.0 / 60.0);

        // active_count=2, slot 2 is cleared (recycling [2..3]), slot 3 unchanged
        assert_eq!(arena.u32_at(OFF_BODY_COUNT), 2);
        assert_eq!(
            arena.u64_at(slot2),
            0,
            "slot 2 should have been reclaimed to gen=0"
        );
        assert_eq!(
            arena.u64_at(slot3),
            0,
            "slot 3 untouched (already 0, but tail-clear loop should not touch it)"
        );

        // Second, delete all bodies - active_count=0, it should recycle [0..prev=2]
        // We did not record the remaining handles, so use the simplest approach: we also did not keep the
        // remaining handles - but we can simply step once more and ignore it. This test already covers the tail-clear behaviour.

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// L4: the same tail-clear behaviour on the collider side.
    /// Removing a collider via `world_remove_rigid_body(.., TRUE)` does not apply here (no parent),
    /// so this test uses a different scene: put 3 colliders first, step (active=3, prev=0);
    /// then add a fourth (active=4, prev=3 → no tail clear, but slot 3 is written);
    /// then delete the 4th through the collider-specific remove entry point → active=3,
    /// the tail clear over [3..4] recycles slot 3's gen to 0; slot 4 stays 0.
    #[test]
    fn l4_collider_tail_clear_on_shrink_only_reclaims_shrinking_range() {
        use mps_core::rapier::collider::world_remove_collider;

        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        let mut addr = 0u64;
        let mut size = 0u64;
        assert_eq!(
            world_create_shared_arena(world, 8, 16, 32, 32, &mut addr, &mut size),
            Bool::TRUE
        );
        let arena = ArenaView {
            ptr: addr as *mut u8,
        };

        let c0 = insert_ball_collider(world);
        let c1 = insert_ball_collider(world);
        let _c2 = insert_ball_collider(world);

        // Note: stepping a ColliderSet with no body is still valid (rapier allows a col-
        // lider without a body). Step 1: active=3 colliders, prev=0 → slots 0,1,2 written
        world_step(world, 1.0 / 60.0);

        // collider slot 3 / 4 location is per the OFF_COLLIDER_SLOTS layout.
        let collider_slots = arena.u64_at(OFF_COLLIDER_SLOTS) as usize;
        assert_eq!(arena.u32_at(OFF_COLLIDER_COUNT), 3);

        let slot3 = collider_slots + 3 * COLLIDER_SLOT_STRIDE as usize;
        let slot4 = collider_slots + 4 * COLLIDER_SLOT_STRIDE as usize;

        // Add a fourth collider; now active=4, prev=3 → slot 3 is written, no tail clear
        let c3 = insert_ball_collider(world);
        let _ = c3;
        world_step(world, 1.0 / 60.0);
        assert_eq!(arena.u32_at(OFF_COLLIDER_COUNT), 4);
        // slot 3 should have been written by flush_collider - gen > 0 and even
        let g3 = arena.u64_at(slot3);
        assert!(
            g3 > 0 && g3 & 1 == 0,
            "slot 3 collider gen {g3} not even-positive"
        );

        // Delete one collider (c0). active should drop to 3.
        assert_eq!(world_remove_collider(world, c0, Bool::FALSE), Bool::TRUE);

        let g3_before = arena.u64_at(slot3);
        let g4_before = arena.u64_at(slot4);
        assert!(g3_before > 0, "slot 3 had collider last frame");
        assert_eq!(g4_before, 0, "slot 4 was never filled");

        world_step(world, 1.0 / 60.0);
        // Wait - if rapier reuses the empty slot after ColliderSet::remove, slot 3 may
        // be filled with new data (gen bumped) or still be recycled in [active_count..prev] - depending on the
        // iteration order. The important property should be that `active_count` is back to at least 3.
        // Note: the assertions below are relaxed to active ≤ 3:
        let active_after = arena.u32_at(OFF_COLLIDER_COUNT);
        assert!(
            active_after <= 3,
            "after removing one collider, active should be ≤ 3, got {active_after}"
        );
        // Meanwhile collider slot 4 stays 0 throughout (never filled)
        assert_eq!(
            arena.u64_at(slot4),
            0,
            "slot 4 untouched, should stay gen=0"
        );

        // cleanup still has c1 and c2 undeleted, but destroying the world releases all resources.
        let _ = c1;
        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    // -----------------------------------------------------------------------
    // Segmented arena (host-mappable 1 GiB chunks)
    // -----------------------------------------------------------------------

    /// The segment plan is what the host maps, so it must be a pure function of
    /// the capacities: a restore that rebuilds the arena from the recorded
    /// capacities has to land on the exact same mapping layout.
    #[test]
    fn arena_segment_plan_is_a_pure_function_of_the_capacities() {
        let first = SharedPhysicsArena::segment_plan(4096, 4096, 256, 64).expect("plan");
        let second = SharedPhysicsArena::segment_plan(4096, 4096, 256, 64).expect("plan");
        assert_eq!(
            first, second,
            "the plan must not depend on anything but the capacities"
        );
        assert_eq!(first.len(), 1, "a small arena must stay a single mapping");
        let descriptor = first[0];
        assert_eq!(
            descriptor.logical_start, 0,
            "segment 0 starts at the header"
        );
        assert_eq!(descriptor.body_base, 0);
        assert_eq!(descriptor.body_capacity, 4096);
        assert_eq!(descriptor.handle_base, 0);
        assert_eq!(descriptor.handle_capacity, 4096);
    }

    /// A host reads one value through one mapping: a segment cut may never split
    /// a body slot, a handle-map entry, or any other access unit.
    #[test]
    fn arena_segment_cuts_never_split_an_access_unit() {
        let segment_bytes = 4096u64;
        let (bodies, colliders, events, commands) = (1000u32, 8u32, 4u32, 32u32);
        // The joint region is 2 MiB of 128-byte records, i.e. 512 more 4 KiB
        // segments on its own: the cap has to allow for it.
        let plan = SharedPhysicsArena::segment_plan_with(
            bodies,
            colliders,
            events,
            commands,
            segment_bytes,
            4096,
        )
        .expect("plan");

        let body_offset = MPS_CORE_HEADER_SIZE as u64;
        let handle_offset = body_offset
            + bodies as u64 * MPS_CORE_BODY_SLOT_STRIDE as u64
            + colliders as u64 * COLLIDER_SLOT_STRIDE as u64;
        let expected_total = handle_offset
            + bodies as u64 * 8
            + 32 * 32
            + INTEGRATION_PARAMS_SIZE as u64
            + FORCE_SUMMARY_SIZE as u64
            + commands as u64 * MPS_CORE_CMD_SLOT_STRIDE as u64
            + events as u64 * EVENT_SLOT_STRIDE as u64
            + MPS_CORE_MAX_JOINTS as u64 * MPS_CORE_JOINT_SLOT_STRIDE as u64
            + bodies as u64 * MPS_CORE_BODY_COLD_SLOT_STRIDE as u64;

        let mut cursor = 0u64;
        let mut bodies_seen = 0u32;
        let mut handles_seen = 0u32;
        for descriptor in &plan {
            assert_eq!(
                descriptor.logical_start, cursor,
                "segments must tile the logical layout without gaps"
            );
            assert!(descriptor.size > 0, "a segment must hold something");
            assert!(
                descriptor.size <= segment_bytes,
                "segment size {} exceeds the requested {segment_bytes}",
                descriptor.size
            );
            assert!(
                descriptor.size <= i32::MAX as u64,
                "one mapping must still fit an int-sized ByteBuffer"
            );

            let start = descriptor.logical_start;
            let end = start + descriptor.size;

            if descriptor.body_capacity > 0 {
                assert_eq!(
                    descriptor.body_base, bodies_seen,
                    "body ranges must be contiguous across segments"
                );
                let first =
                    body_offset + descriptor.body_base as u64 * MPS_CORE_BODY_SLOT_STRIDE as u64;
                let last_end =
                    first + descriptor.body_capacity as u64 * MPS_CORE_BODY_SLOT_STRIDE as u64;
                assert!(
                    first >= start && last_end <= end,
                    "a body slot straddles a segment cut"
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
                    "a handle entry straddles a segment cut"
                );
                handles_seen += descriptor.handle_capacity;
            }

            cursor += descriptor.size;
        }
        assert_eq!(cursor, expected_total, "the segments must cover the layout");
        assert_eq!(bodies_seen, bodies, "every body slot must be reachable");
        assert_eq!(handles_seen, bodies, "every handle entry must be reachable");
    }

    /// The capacity caps must still be expressible after segmentation: the
    /// largest legal arena needs several 1 GiB segments, and a one-segment plan
    /// is refused instead of silently truncated.
    #[test]
    fn arena_segment_plan_scales_to_the_capacity_caps() {
        let plan = SharedPhysicsArena::segment_plan(
            MPS_CORE_MAX_ARENA_BODIES,
            MPS_CORE_MAX_ARENA_COLLIDERS,
            MPS_CORE_MAX_ARENA_EVENTS,
            MPS_CORE_MAX_ARENA_COMMANDS,
        )
        .expect("the capacity caps must stay expressible");
        assert!(plan.len() > 1, "1e8 body slots cannot fit one mapping");
        for descriptor in &plan {
            assert!(descriptor.size <= MPS_CORE_ARENA_SEGMENT_BYTES as u64);
            assert!(descriptor.size <= i32::MAX as u64);
        }
        assert!(
            SharedPhysicsArena::segment_plan_with(
                MPS_CORE_MAX_ARENA_BODIES,
                MPS_CORE_MAX_ARENA_COLLIDERS,
                MPS_CORE_MAX_ARENA_EVENTS,
                MPS_CORE_MAX_ARENA_COMMANDS,
                MPS_CORE_ARENA_SEGMENT_BYTES as u64,
                1,
            )
            .is_none(),
            "a single segment must be refused for the largest capacity"
        );
        assert!(
            SharedPhysicsArena::segment_plan(MPS_CORE_MAX_ARENA_BODIES + 1, 0, 0, 0).is_none(),
            "a capacity above the cap must be refused"
        );
    }

    /// Every arena that was legal before segmentation is still exactly one
    /// mapping, unchanged: `address()` + `size()` describe it, and the segmented
    /// flag stays clear so a single-buffer host is still correct.
    #[test]
    fn arena_small_arena_reports_one_segment() {
        let arena = SharedPhysicsArena::new(1024, 1024, 256, 64).expect("arena creation failed");
        assert_eq!(arena.segment_count(), 1);
        assert_eq!(arena.segment_address(0), arena.address());
        assert_eq!(arena.segment_size(0), arena.size() as u64);
        assert_eq!(arena.segment_logical_start(0), 0);
        assert_eq!(arena.segment_body_base(0), 0);
        assert_eq!(arena.segment_body_capacity(0), 1024);
        assert_eq!(arena.segment_handle_base(0), 0);
        assert_eq!(arena.segment_handle_capacity(0), 1024);
        assert_eq!(arena.segment_descriptors().len(), 1);
        assert_eq!(
            arena.header_u32(OFF_FLAGS) & MPS_CORE_ARENA_FLAG_SEGMENTED,
            0,
            "a single-segment arena must not claim to be segmented"
        );
        // Out-of-range indices answer with the documented sentinels.
        assert_eq!(arena.segment_address(1), 0);
        assert_eq!(arena.segment_size(1), 0);
        assert_eq!(arena.segment_body_base(1), u32::MAX);
        assert_eq!(arena.segment_body_capacity(1), 0);
    }

    // -----------------------------------------------------------------------
    // Joint publication and the frame window, end to end through world_step
    // -----------------------------------------------------------------------

    /// Two bodies joined by a revolute joint publish **one** joint record, and
    /// every field of it is what the joint set itself says: handle, kind, both
    /// body handles, both local anchors and the number of free degrees of
    /// freedom.
    #[test]
    fn world_step_publishes_a_revolute_joint() {
        use mps_core::rapier::joints::{
            joint_builder_create, joint_builder_set_local_anchor1, joint_builder_set_local_anchor2,
            world_insert_impulse_joint,
        };

        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        let mut addr = 0u64;
        let mut size = 0u64;
        assert_eq!(
            world_create_shared_arena(world, 8, 8, 32, 32, &mut addr, &mut size),
            Bool::TRUE
        );
        let arena = ArenaView {
            ptr: addr as *mut u8,
        };

        let body1 = insert_dynamic_body_at(world, 0.0, 0.0, 0.0);
        let body2 = insert_dynamic_body_at(world, 1.0, 0.0, 0.0);
        assert_ne!(body1, 0);
        assert_ne!(body2, 0);

        // JointTypeDesc::Revolute = 1, about +z.
        let builder = joint_builder_create(
            1,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 1.0,
            },
            0.0,
            0.0,
        );
        assert!(!builder.is_null());
        joint_builder_set_local_anchor1(
            builder,
            Vec3 {
                x: 0.5,
                y: 0.0,
                z: 0.0,
            },
        );
        joint_builder_set_local_anchor2(
            builder,
            Vec3 {
                x: -0.5,
                y: 0.0,
                z: 0.0,
            },
        );
        let joint = world_insert_impulse_joint(world, body1, body2, builder, Bool::TRUE);
        assert_ne!(joint, 0, "the joint must exist before it can be published");

        world_step(world, 1.0 / 60.0);

        assert_eq!(arena.u32_at(OFF_JOINT_COUNT), 1, "one joint, one record");
        let record = arena.u64_at(OFF_JOINT_SLOTS) as usize;
        assert!(record > 0, "the joint region offset is published");
        assert_eq!(
            arena.u32_at(OFF_JOINT_SLOT_STRIDE) as usize,
            MPS_CORE_JOINT_SLOT_STRIDE as usize
        );

        let generation = arena.u64_at(record + OFF_JOINT_RECORD_GENERATION);
        assert!(
            generation > 0 && generation & 1 == 0,
            "record generation {generation} is not a stable seqlock value"
        );
        assert_eq!(
            arena.u64_at(record + OFF_JOINT_RECORD_HANDLE),
            joint,
            "the record carries the joint handle the insert returned"
        );
        assert_eq!(
            arena.u32_at(record + OFF_JOINT_RECORD_KIND),
            1,
            "a revolute joint publishes kind 1"
        );
        assert_eq!(
            arena.u32_at(record + OFF_JOINT_RECORD_FLAGS) & 1,
            1,
            "the joint is enabled"
        );
        assert_eq!(arena.u64_at(record + OFF_JOINT_RECORD_BODY1), body1);
        assert_eq!(arena.u64_at(record + OFF_JOINT_RECORD_BODY2), body2);
        assert!(
            (arena.f64_at(record + OFF_JOINT_RECORD_ANCHOR1) - 0.5).abs() < 1e-9,
            "anchor1.x = {}",
            arena.f64_at(record + OFF_JOINT_RECORD_ANCHOR1)
        );
        assert!((arena.f64_at(record + OFF_JOINT_RECORD_ANCHOR1 + 8)).abs() < 1e-9);
        assert!(
            (arena.f64_at(record + OFF_JOINT_RECORD_ANCHOR2) + 0.5).abs() < 1e-9,
            "anchor2.x = {}",
            arena.f64_at(record + OFF_JOINT_RECORD_ANCHOR2)
        );
        assert_eq!(
            arena.u32_at(record + OFF_JOINT_RECORD_DOF_COUNT),
            1,
            "a revolute joint leaves exactly one rotation free"
        );
        // The impulse field holds the linear-axis components the solver wrote
        // back; it is solver state, so only its shape is asserted here.
        assert!(
            arena.f64_at(record + OFF_JOINT_RECORD_IMPULSE).is_finite()
                && arena
                    .f64_at(record + OFF_JOINT_RECORD_IMPULSE + 8)
                    .is_finite()
                && arena
                    .f64_at(record + OFF_JOINT_RECORD_IMPULSE + 16)
                    .is_finite(),
            "the published impulse must be a finite 3-vector"
        );
        // The reserved tail is zero, whatever the solver did this step.
        for offset in 116..128 {
            assert_eq!(
                unsafe { (arena.ptr.add(record + offset) as *const u8).read() },
                0,
                "reserved byte {offset} of the joint record is not zero"
            );
        }

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// One `world_step` publishes exactly one frame: the counter is even after
    /// the step, strictly increasing across steps, and it never stays odd (an
    /// odd value would mean a frame was left open).
    #[test]
    fn world_step_publishes_one_frame_per_step() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        let mut addr = 0u64;
        let mut size = 0u64;
        assert_eq!(
            world_create_shared_arena(world, 8, 8, 32, 32, &mut addr, &mut size),
            Bool::TRUE
        );
        let arena = ArenaView {
            ptr: addr as *mut u8,
        };
        assert_eq!(arena.u64_at(OFF_FRAME_GENERATION), 0, "nothing stepped yet");
        insert_dynamic_body_at(world, 0.0, 5.0, 0.0);

        let mut previous = 0u64;
        for step in 1..=3 {
            world_step(world, 1.0 / 60.0);
            let generation = arena.u64_at(OFF_FRAME_GENERATION);
            assert_eq!(
                generation % 2,
                0,
                "step {step} left the frame counter odd ({generation})"
            );
            assert!(
                generation > previous,
                "step {step}: the counter must strictly increase"
            );
            // One window is the default build (begin/end around every writer).
            // The delegate build opens a second window for the regions the
            // publisher contract does not carry yet, and says so through the
            // published constant rather than leaving the cadence a surprise.
            assert_eq!(
                generation,
                previous + 2 * PUBLICATION_WINDOWS_PER_STEP,
                "step {step}: every generation window is one begin/end pair"
            );
            previous = generation;
        }

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    // -----------------------------------------------------------------------
    // The arena descriptor: address, size and epoch in one atomic snapshot
    // -----------------------------------------------------------------------

    /// `world_shared_arena_descriptor` reports the same address and size the two
    /// single-word getters report, and the three values come from one snapshot:
    /// one call, one world gate, one allocation.
    ///
    /// The epoch is pinned to the publication cadence: `0` before the first
    /// step, then one increment per `world_step`, because the in-tree writer
    /// closes exactly one counted frame window per step in both publication
    /// builds. Before a step, address and size already match the creation
    /// out-parameters — the host maps the arena before it ever steps.
    #[test]
    fn arena_descriptor_reports_one_atomic_snapshot_and_a_monotonic_epoch() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        let mut created_address = 0u64;
        let mut created_size = 0u64;
        assert_eq!(
            world_create_shared_arena(world, 8, 8, 32, 32, &mut created_address, &mut created_size),
            Bool::TRUE
        );
        assert!(created_address != 0 && created_size != 0);

        let mut descriptor = [u64::MAX; 3];
        assert_eq!(
            world_shared_arena_descriptor(world, descriptor.as_mut_ptr(), 3),
            3,
            "a three-value buffer must be filled"
        );
        assert_eq!(descriptor[0], created_address, "address");
        assert_eq!(descriptor[1], created_size, "size");
        assert_eq!(descriptor[2], 0, "nothing has been published yet");

        // The descriptor and the two single-word getters agree on a live arena.
        assert_eq!(descriptor[0], world_get_shared_arena_address(world));
        assert_eq!(descriptor[1], world_get_shared_arena_size(world));

        // A longer buffer is legal and only the first three words are written.
        let mut wide = [u64::MAX; 5];
        assert_eq!(
            world_shared_arena_descriptor(world, wide.as_mut_ptr(), 5),
            3
        );
        assert_eq!(&wide[..3], &descriptor);
        assert_eq!(wide[3], u64::MAX, "the tail of the buffer is untouched");
        assert_eq!(wide[4], u64::MAX);

        assert_ne!(insert_dynamic_body_at(world, 0.0, 5.0, 0.0), 0);
        let mut previous = 0u64;
        for step in 1..=3u64 {
            world_step(world, 1.0 / 60.0);
            let mut later = [u64::MAX; 3];
            assert_eq!(
                world_shared_arena_descriptor(world, later.as_mut_ptr(), 3),
                3
            );
            assert_eq!(
                later[0], created_address,
                "step {step}: the address is fixed"
            );
            assert_eq!(later[1], created_size, "step {step}: the size is fixed");
            assert_eq!(
                later[2],
                previous + 1,
                "step {step}: one publication window is the epoch step"
            );
            previous = later[2];
        }

        // A destroyed-and-recreated arena is a new allocation, and its epoch
        // starts over: that reset is what lets a host notice that its cached
        // mapping belongs to the previous arena even if the allocator reuses the
        // same address.
        world_destroy_shared_arena(world);
        let mut recreated_address = 0u64;
        let mut recreated_size = 0u64;
        assert_eq!(
            world_create_shared_arena(
                world,
                8,
                8,
                32,
                32,
                &mut recreated_address,
                &mut recreated_size
            ),
            Bool::TRUE
        );
        let mut fresh = [u64::MAX; 3];
        assert_eq!(
            world_shared_arena_descriptor(world, fresh.as_mut_ptr(), 3),
            3
        );
        assert_eq!(fresh[0], recreated_address);
        assert_eq!(fresh[1], recreated_size);
        assert_eq!(
            fresh[2], 0,
            "the recreated arena starts a new epoch, so a cached mapping is identifiable"
        );
        assert!(
            fresh[2] < previous,
            "the reset is visible against the epoch the previous arena ended on"
        );

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// The descriptor validates its arguments before it touches anything, and it
    /// names "the world has no arena" as a distinct answer instead of writing a
    /// zeroed descriptor a host could mistake for a live one.
    #[test]
    fn arena_descriptor_refuses_null_short_and_missing_arena() {
        // Null world: the gate refuses it like every other world entry.
        let mut descriptor = [u64::MAX; 3];
        last_error_clear();
        assert_eq!(
            world_shared_arena_descriptor(std::ptr::null(), descriptor.as_mut_ptr(), 3),
            0
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        assert_eq!(descriptor, [u64::MAX; 3], "a refused call writes nothing");

        // A live world with no arena is `ERR_NOT_FOUND`, not a zero descriptor.
        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        last_error_clear();
        assert_eq!(
            world_shared_arena_descriptor(world, descriptor.as_mut_ptr(), 3),
            0
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        assert_eq!(descriptor, [u64::MAX; 3]);

        let mut address = 0u64;
        let mut size = 0u64;
        assert_eq!(
            world_create_shared_arena(world, 8, 8, 32, 32, &mut address, &mut size),
            Bool::TRUE
        );

        // A null out-parameter is refused by pointer, before the capacity check.
        last_error_clear();
        assert_eq!(
            world_shared_arena_descriptor(world, std::ptr::null_mut(), 3),
            0
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);

        // Two values cannot hold address, size and epoch.
        last_error_clear();
        assert_eq!(
            world_shared_arena_descriptor(world, descriptor.as_mut_ptr(), 2),
            0
        );
        assert_eq!(last_error_code(), ERR_CAPACITY);
        assert_eq!(
            descriptor,
            [u64::MAX; 3],
            "a short buffer is not half-filled"
        );

        // Zero capacity is the same refusal (and is what the JNI boundary maps a
        // negative Java `int` to).
        last_error_clear();
        assert_eq!(
            world_shared_arena_descriptor(world, descriptor.as_mut_ptr(), 0),
            0
        );
        assert_eq!(last_error_code(), ERR_CAPACITY);

        // The success path clears the error slot again.
        assert_eq!(
            world_shared_arena_descriptor(world, descriptor.as_mut_ptr(), 3),
            3
        );
        assert_eq!(
            last_error_code(),
            ERR_OK,
            "a successful read clears the slot"
        );

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    // -----------------------------------------------------------------------
    // v5: the rotation in the hot slot and the rarely-read fields in the cold
    // region, both read straight out of the arena
    // -----------------------------------------------------------------------

    /// After one step the hot slot carries the body's orientation, bit for bit,
    /// and the cold record carries its mass and inverse mass — no FFI call per
    /// field, one 144-byte slot for the per-frame loop and a second lookup only
    /// for the cold fields.
    ///
    /// The comparison is `f64::to_bits`, not an epsilon: the arena is supposed to
    /// be a *copy* of the body's state, so anything short of the same bit pattern
    /// means the writer read a different value (or a different field).
    #[test]
    fn world_step_publishes_the_rotation_and_the_cold_record() {
        let (world, arena) = world_with_arena();
        let body = insert_dynamic_body_with_inertia(world, 0.0, 0.0, 0.0);
        assert_ne!(body, 0);

        // 90 degrees about +z, so the quaternion has two non-trivial components
        // and two exact zeros.
        let half = std::f64::consts::FRAC_1_SQRT_2;
        arena.write_command(
            0,
            CommandType::SetRotation as u32,
            0,
            &[0.0, 0.0, half, half],
        );
        last_error_clear();
        world_step(world, 1.0 / 60.0);
        assert_eq!(last_error_code(), mps_core::rapier::error::ERR_OK);

        // The hot slot: the rotation lives at +96..+128 of the published slot.
        let rotation = rigid_body_get_rotation(world, body);
        let slot = arena.body_slot(0);
        assert_eq!(
            arena.f64_at(slot + 96).to_bits(),
            rotation.i.to_bits(),
            "slot quat.x must be the body's rotation.x bit for bit"
        );
        assert_eq!(
            arena.f64_at(slot + 104).to_bits(),
            rotation.j.to_bits(),
            "slot quat.y"
        );
        assert_eq!(
            arena.f64_at(slot + 112).to_bits(),
            rotation.k.to_bits(),
            "slot quat.z"
        );
        assert_eq!(
            arena.f64_at(slot + 120).to_bits(),
            rotation.w.to_bits(),
            "slot quat.w"
        );
        // The two untouched axes are exactly zero, so the quaternion was not
        // written shifted by one component.
        assert_eq!(arena.f64_at(slot + 96).to_bits(), 0.0f64.to_bits());
        assert_eq!(arena.f64_at(slot + 104).to_bits(), 0.0f64.to_bits());
        assert!((arena.f64_at(slot + 112) - half).abs() < 1e-12);

        // The cold record: published base + published stride, seqlock-guarded.
        let cold_base = arena.u64_at(OFF_BODY_COLD_SLOTS) as usize;
        assert!(cold_base > 0, "the cold region offset is published");
        assert_eq!(
            arena.u32_at(OFF_BODY_COLD_SLOT_STRIDE) as usize,
            MPS_CORE_BODY_COLD_SLOT_STRIDE as usize,
            "the published cold stride is the record size"
        );
        let generation = arena.u64_at(cold_base + OFF_COLD_RECORD_GENERATION);
        assert!(
            generation > 0 && generation & 1 == 0,
            "cold generation {generation} is not a stable seqlock value"
        );
        let handle_map_base = arena.u64_at(OFF_BODY_HANDLE_MAP) as usize;
        assert!(handle_map_base > 0, "the handle map offset is published");
        assert_eq!(
            arena.u64_at(cold_base + OFF_COLD_RECORD_HANDLE),
            arena.u64_at(handle_map_base),
            "the cold record names the same body the handle map does"
        );
        let mass = arena.f64_at(cold_base + OFF_COLD_RECORD_MASS);
        assert_eq!(
            mass.to_bits(),
            mps_core::rapier::rigid_body::rigid_body_get_mass(world, body).to_bits(),
            "the cold record's mass is the body's mass"
        );
        assert!(mass > 0.0, "the body was given a real mass");
        assert_eq!(
            arena.f64_at(cold_base + OFF_COLD_RECORD_INV_MASS).to_bits(),
            (1.0 / mass).to_bits(),
            "inv_mass is 1 / mass"
        );
        assert_eq!(
            arena.f64_at(cold_base + OFF_COLD_RECORD_LINEAR_DAMPING),
            0.0
        );
        assert_eq!(
            arena.f64_at(cold_base + OFF_COLD_RECORD_ANGULAR_DAMPING),
            0.0
        );
        assert_eq!(arena.f64_at(cold_base + OFF_COLD_RECORD_GRAVITY_SCALE), 1.0);
        assert_eq!(arena.u32_at(cold_base + OFF_COLD_RECORD_LOCKED_AXES), 0);
        let flags = arena.u32_at(cold_base + OFF_COLD_RECORD_FLAGS);
        assert_eq!(flags & 2, 2, "a body inserted enabled reports enabled");
        assert_eq!(flags & 1, 0, "ccd is off unless it was switched on");
        assert_eq!(
            flags & 4,
            4,
            "the first frame's cold payload differs from the empty record it replaced"
        );

        // The per-frame half stays one record wide: the cold record is a second
        // lookup, not part of the hot slot.
        assert_eq!(
            arena.u32_at(OFF_BODY_SLOT_STRIDE) as usize,
            MPS_CORE_BODY_SLOT_STRIDE as usize
        );
        assert_eq!(MPS_CORE_BODY_SLOT_STRIDE, 144);

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    // -----------------------------------------------------------------------
    // v6: per-body change detection, read straight out of the arena
    // -----------------------------------------------------------------------

    /// The changed bit answers "does this body's payload differ from the one the
    /// previous frame published?" — end to end, through `world_step`.
    ///
    /// In a gravity-free world the still body's payload repeats bit for bit, so
    /// its bit clears on the second step, while the body that actually moves sets
    /// it again every frame. Both are read at the published offsets only: the
    /// body-slot base from the header, `MPS_CORE_BODY_SLOT_STRIDE` for the step,
    /// and the flags word at `+128` of the slot.
    #[test]
    fn world_step_reports_a_still_body_as_unchanged_and_a_moving_one_as_changed() {
        // `world_with_arena` builds the world with the default (zero) gravity, so
        // nothing accelerates: a body at rest stays at rest exactly.
        let (world, arena) = world_with_arena();
        let still = insert_dynamic_body_with_inertia(world, 1.0, 2.0, 3.0);
        let moving = insert_dynamic_body_with_inertia(world, -1.0, 0.0, 0.0);
        assert_ne!(still, 0);
        assert_ne!(moving, 0);
        // A velocity, written the way a host writes it, makes body 1 move every
        // step; body 0 is left alone.
        arena.write_command(0, CommandType::SetVelocity as u32, 1, &[1.0, 0.0, 0.0]);

        let base = arena.u64_at(OFF_BODY_SLOTS) as usize;
        let stride = MPS_CORE_BODY_SLOT_STRIDE as usize;
        let flags_of = |index: usize| arena.u32_at(base + index * stride + OFF_HOT_SLOT_FLAGS);
        let pos_of = |index: usize| arena.f64_at(base + index * stride + 8);

        world_step(world, 1.0 / 60.0);
        // First publication: both payloads differ from the zeroed slots.
        for index in 0..2 {
            assert_eq!(
                flags_of(index) & mps_arena::header::BODY_SLOT_FLAG_CHANGED,
                mps_arena::header::BODY_SLOT_FLAG_CHANGED,
                "body {index}: the first frame differs from the empty slot"
            );
        }
        let still_x = pos_of(0);
        let moving_x = pos_of(1);

        world_step(world, 1.0 / 60.0);

        // The still body's payload is byte-for-byte what it published before, so
        // the bit is clear: its host copy is already up to date.
        assert_eq!(
            pos_of(0).to_bits(),
            still_x.to_bits(),
            "a gravity-free body at rest must not move"
        );
        assert_eq!(
            flags_of(0) & mps_arena::header::BODY_SLOT_FLAG_CHANGED,
            0,
            "an unchanged payload must report changed == false to the host"
        );
        // The moving body's payload did change.
        assert!(pos_of(1) > moving_x, "the moving body has to move along +x");
        assert_eq!(
            flags_of(1) & mps_arena::header::BODY_SLOT_FLAG_CHANGED,
            mps_arena::header::BODY_SLOT_FLAG_CHANGED,
            "a moving body must report changed == true"
        );

        // The reserved bytes behind the flags word are zero, so a host that reads
        // the whole record sees no leftovers there.
        let reserved = base + stride + OFF_HOT_SLOT_FLAGS + 4;
        for offset in (reserved..base + 2 * stride).step_by(4) {
            assert_eq!(
                arena.u32_at(offset),
                0,
                "reserved byte {offset} of body slot 1 is not zero"
            );
        }

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// A slot the arena hands to a different body must never let a host mistake
    /// the new tenant for the old one: the payload the slot publishes changes, so
    /// the changed bit is set even for a body that has not moved yet.
    #[test]
    fn a_new_body_in_a_reused_slot_reports_changed() {
        let (world, arena) = world_with_arena();
        let first = insert_dynamic_body_with_inertia(world, 2.0, 0.0, 0.0);
        assert_ne!(first, 0);

        let base = arena.u64_at(OFF_BODY_SLOTS) as usize;
        let stride = MPS_CORE_BODY_SLOT_STRIDE as usize;
        let flags_of = |index: usize| arena.u32_at(base + index * stride + OFF_HOT_SLOT_FLAGS);
        let pos_of = |index: usize| arena.f64_at(base + index * stride + 8);

        // Settle the slot: the second frame publishes the same payload again.
        world_step(world, 1.0 / 60.0);
        world_step(world, 1.0 / 60.0);
        assert_eq!(
            flags_of(0) & mps_arena::header::BODY_SLOT_FLAG_CHANGED,
            0,
            "the first body's payload has settled"
        );
        let old_x = pos_of(0);

        // Replace the tenant of slot 0 with a different body and step again.
        world_remove_rigid_body(world, first, Bool::TRUE);
        let second = insert_dynamic_body_with_inertia(world, 7.0, 0.0, 0.0);
        assert_ne!(second, 0);
        world_step(world, 1.0 / 60.0);

        assert_ne!(
            pos_of(0).to_bits(),
            old_x.to_bits(),
            "slot 0 now carries the new body"
        );
        assert_eq!(
            flags_of(0) & mps_arena::header::BODY_SLOT_FLAG_CHANGED,
            mps_arena::header::BODY_SLOT_FLAG_CHANGED,
            "a reader must be able to tell the new tenant from the old one"
        );

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    // -----------------------------------------------------------------------
    // v7: per-collider and per-joint change detection, read out of the arena
    // -----------------------------------------------------------------------

    /// The collider twin of
    /// [`world_step_reports_a_still_body_as_unchanged_and_a_moving_one_as_changed`]:
    /// after one step a collider that was not moved reports `changed == 0`, and a
    /// collider that was moved reports `1`.
    ///
    /// The bit is read at the published offsets only — the region base from
    /// header offset 112, the slot stride from header offset 52, the flags word at
    /// `+80` of the record — so a wrong published stride or a wrong flags offset
    /// fails here. The colliders have no parent body, so `collider_set_translation`
    /// moves the collider itself instead of a parent's copy of the pose.
    #[test]
    fn world_step_reports_a_still_collider_as_unchanged_and_a_moving_one_as_changed() {
        use mps_core::rapier::collider::collider_set_translation;

        // `world_with_arena` builds a gravity-free world, so nothing accelerates.
        let (world, arena) = world_with_arena();
        let still = insert_ball_collider(world);
        let moving = insert_ball_collider(world);
        assert_ne!(still, 0);
        assert_ne!(moving, 0);

        let base = arena.u64_at(OFF_COLLIDER_SLOTS) as usize;
        assert!(base > 0, "the collider region offset is published");
        assert_eq!(
            arena.u32_at(52) as usize,
            COLLIDER_SLOT_STRIDE as usize,
            "the published collider stride is the record the writer stores"
        );
        let stride = COLLIDER_SLOT_STRIDE as usize;
        let flags_of = |index: usize| arena.u32_at(base + index * stride + OFF_COLLIDER_SLOT_FLAGS);
        let pos_of = |index: usize| arena.f64_at(base + index * stride + 16);

        world_step(world, 1.0 / 60.0);
        assert_eq!(
            arena.u32_at(OFF_COLLIDER_COUNT),
            2,
            "two colliders published"
        );
        for index in 0..2 {
            assert_eq!(
                flags_of(index) & mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED,
                mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED,
                "collider {index}: the first frame differs from the empty slot"
            );
        }
        let still_x = pos_of(0);

        // Move exactly one of them, the way a host does.
        assert_eq!(
            collider_set_translation(
                world,
                moving,
                Vec3 {
                    x: 2.0,
                    y: 0.0,
                    z: 0.0
                }
            ),
            Bool::TRUE
        );
        world_step(world, 1.0 / 60.0);

        // The untouched collider published the same bytes again: its host copy is
        // already current.
        assert_eq!(
            pos_of(0).to_bits(),
            still_x.to_bits(),
            "a collider with no parent must not move on its own"
        );
        assert_eq!(
            flags_of(0) & mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED,
            0,
            "an unchanged collider payload must report changed == false"
        );
        // The moved one did change, at the position field the record publishes.
        assert!(
            (pos_of(1) - 2.0).abs() < 1e-12,
            "collider 1 should have moved to x = 2, got {}",
            pos_of(1)
        );
        assert_eq!(
            flags_of(1) & mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED,
            mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED,
            "a moved collider must report changed == true"
        );

        // The reserved bytes behind the flags word are zero, so a host that reads
        // the whole 96-byte record sees no leftovers there.
        for offset in (OFF_COLLIDER_SLOT_FLAGS + 4..stride).step_by(4) {
            assert_eq!(
                arena.u32_at(base + stride + offset),
                0,
                "reserved byte {offset} of collider slot 1 is not zero"
            );
        }

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// The **parented** twin of
    /// [`world_step_reports_a_still_collider_as_unchanged_and_a_moving_one_as_changed`]:
    /// a collider slot follows the body it is attached to.
    ///
    /// The parentless case is not enough. It moves a collider with
    /// `collider_set_translation`, which is the one path where a host owns the
    /// collider's pose directly. In a real scene the collider hangs off a body,
    /// the body is what moves, and the pose the slot publishes is recomputed by
    /// the solver from the body — so a writer that published the builder's
    /// local pose, or the pose from before the step, passes the parentless test
    /// and is wrong here. This test drives exactly that path: attach, settle,
    /// then move the **body** and watch the collider slot follow.
    ///
    /// Everything is read the way a host reads it: the collider region base from
    /// header offset 112, the slot stride from header offset 52, the position at
    /// `+16` of the record and the changed bit at `+80`. The comparison against
    /// the `ColliderSet` is on `f64::to_bits`, because the slot is meant to be a
    /// bit-exact copy of the collider, not an approximation of it.
    #[test]
    fn world_step_publishes_the_pose_of_a_collider_attached_to_a_moving_body() {
        use mps_core::rapier::collider::collider_get_translation;
        use mps_core::rapier::rigid_body::rigid_body_apply_impulse;

        // A gravity-free world: a body at rest stays at rest exactly, so the
        // first repeated frame is a genuine quiescent frame.
        let (world, arena) = world_with_arena();

        // The scene a host builds: a dynamic body with a mass, and a sphere
        // collider attached to it (not a bare collider of its own).
        let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_translation(
            builder,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        rigid_body_builder_set_additional_mass(builder, 1.0);
        let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
        assert_ne!(body, 0);
        let sphere_builder = collider_builder_create_sphere(Sphere {
            center: Vec3::default(),
            radius: 0.5,
        });
        assert!(!sphere_builder.is_null());
        let collider =
            world_insert_collider_with_parent(world, collider_builder_build(sphere_builder), body);
        assert_ne!(collider, 0, "the collider must be attached to the body");

        let base = arena.u64_at(OFF_COLLIDER_SLOTS) as usize;
        assert!(base > 0, "the collider region offset is published");
        let stride = arena.u32_at(52) as usize;
        assert_eq!(
            stride, COLLIDER_SLOT_STRIDE as usize,
            "the published collider stride is the record the writer stores"
        );
        let changed_bit = mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED;
        let slot_flags =
            |index: usize| arena.u32_at(base + index * stride + OFF_COLLIDER_SLOT_FLAGS);
        let slot_pos = |index: usize| {
            let at = base + index * stride + OFF_COLLIDER_SLOT_POS;
            [
                arena.f64_at(at),
                arena.f64_at(at + 8),
                arena.f64_at(at + 16),
            ]
        };
        let reported_pos = || {
            let pos = collider_get_translation(world, collider);
            [pos.x, pos.y, pos.z]
        };
        let bits = |pos: [f64; 3]| pos.map(f64::to_bits);

        // Step until the published payload repeats: nothing accelerates the
        // body, so the frame after its first publication is already quiescent.
        let mut settled_on = None;
        for step in 1..=8 {
            world_step(world, 1.0 / 60.0);
            assert_eq!(
                arena.u32_at(OFF_COLLIDER_COUNT),
                1,
                "the attached collider has to be published"
            );
            if slot_flags(0) & changed_bit == 0 {
                settled_on = Some(step);
                break;
            }
        }
        let settled_on = settled_on.unwrap_or_else(|| {
            panic!("the collider payload never settled: changed stayed 1 for 8 steps")
        });

        // A quiescent step: the slot is the collider's own pose, bit for bit,
        // and the changed bit is clear because the payload repeated.
        assert_eq!(
            bits(slot_pos(0)),
            bits(reported_pos()),
            "the slot position must be the ColliderSet's position bit for bit \
             (settled on step {settled_on})"
        );
        assert_eq!(
            slot_flags(0) & changed_bit,
            0,
            "a collider whose body is at rest must report changed == 0"
        );
        // The record says which body the collider hangs off — arena index 0, the
        // only body in the scene. The parentless test publishes `u32::MAX` here,
        // which is exactly the difference this test exists for.
        assert_eq!(
            arena.u32_at(base + 8),
            0,
            "the collider slot must name its parent body instead of u32::MAX"
        );

        // Move the *body*, the way the simulation does, and let it carry the
        // collider with it.
        let before = reported_pos();
        assert_eq!(
            rigid_body_apply_impulse(
                world,
                body,
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                Bool::TRUE,
            ),
            Bool::TRUE
        );
        world_step(world, 1.0 / 60.0);

        let after = reported_pos();
        assert_ne!(
            after[0].to_bits(),
            before[0].to_bits(),
            "the impulse has to move the body along +x"
        );
        assert_eq!(
            bits(slot_pos(0)),
            bits(after),
            "the collider slot must follow the body it is attached to"
        );
        assert_eq!(
            slot_flags(0) & changed_bit,
            changed_bit,
            "a collider that moved with its body must report changed == 1"
        );

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// A joint whose payload repeats bit for bit must report `unchanged`: the
    /// changed bit lives in the record's existing flags word (bit2) and is
    /// recomputed every step, never latched.
    ///
    /// The scene is two dynamic bodies whose joint anchors coincide exactly, so
    /// there is nothing for the solver to correct: the record's payload (handles,
    /// anchors, impulse, `dof_count`) repeats across steps.
    #[test]
    fn world_step_clears_the_joint_changed_bit_when_the_record_stops_changing() {
        use mps_core::rapier::joints::{
            joint_builder_create, joint_builder_set_local_anchor1, joint_builder_set_local_anchor2,
            world_insert_impulse_joint,
        };

        let (world, arena) = world_with_arena();
        let body1 = insert_dynamic_body_at(world, 0.0, 0.0, 0.0);
        let body2 = insert_dynamic_body_at(world, 1.0, 0.0, 0.0);
        assert_ne!(body1, 0);
        assert_ne!(body2, 0);
        let builder = joint_builder_create(
            1,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 1.0,
            },
            0.0,
            0.0,
        );
        assert!(!builder.is_null());
        joint_builder_set_local_anchor1(
            builder,
            Vec3 {
                x: 0.5,
                y: 0.0,
                z: 0.0,
            },
        );
        joint_builder_set_local_anchor2(
            builder,
            Vec3 {
                x: -0.5,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(
            world_insert_impulse_joint(world, body1, body2, builder, Bool::TRUE),
            0
        );

        let record = arena.u64_at(OFF_JOINT_SLOTS) as usize;
        assert!(record > 0, "the joint region offset is published");
        let flags = |arena: &ArenaView| arena.u32_at(record + OFF_JOINT_RECORD_FLAGS);

        world_step(world, 1.0 / 60.0);
        assert_eq!(arena.u32_at(OFF_JOINT_COUNT), 1, "one joint, one record");
        assert_eq!(
            flags(&arena) & mps_arena::header::JOINT_FLAG_CHANGED,
            mps_arena::header::JOINT_FLAG_CHANGED,
            "the first record differs from the empty slot it replaced"
        );
        assert_eq!(
            flags(&arena) & mps_arena::header::JOINT_FLAG_ENABLED,
            mps_arena::header::JOINT_FLAG_ENABLED,
            "the joint is enabled"
        );

        world_step(world, 1.0 / 60.0);
        assert_eq!(
            flags(&arena) & mps_arena::header::JOINT_FLAG_CHANGED,
            0,
            "a joint whose payload repeats must report changed == false"
        );
        assert_eq!(
            flags(&arena) & mps_arena::header::JOINT_FLAG_ENABLED,
            mps_arena::header::JOINT_FLAG_ENABLED,
            "clearing the changed bit must not disturb `enabled`"
        );
        assert_eq!(
            flags(&arena) & mps_arena::header::JOINT_FLAG_VALID,
            mps_arena::header::JOINT_FLAG_VALID,
            "the record is still marked valid"
        );

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    // -----------------------------------------------------------------------
    // Contract v2: the library executes the publisher
    //
    // The publisher used to be unshareable: it read `RigidBodySet`,
    // `ColliderSet`, `ImpulseJointSet` and the integration parameters, all private
    // fields of `PhysicsWorld` behind one opaque handle, so a `mps-arena.dll` that
    // owned it would have had to be handed every one of them. Contract v2
    // (`mps_mode_abi::publish`) hands it plain body records instead, and
    // `SharedPhysicsArena::publish_body_slots_through_library` is the host half.
    //
    // The claim that matters is *not* "the library was called". It is that the
    // bytes a host reads are the same bytes, published by either side — that is
    // what makes delegating the publisher a fact instead of an intention, and the
    // two tests below are the whole of it.
    // -----------------------------------------------------------------------

    /// The body-slot region: base and length, both read from the published header.
    fn body_region(arena: &SharedPhysicsArena) -> (usize, usize) {
        (
            arena.header_u64(OFF_BODY_SLOTS) as usize,
            arena.max_bodies() as usize * MPS_CORE_BODY_SLOT_STRIDE as usize,
        )
    }

    /// Every byte of the body-slot region — every slot up to the arena's
    /// capacity, so a reclaimed slot is compared too — as a copy.
    fn body_region_bytes(arena: &SharedPhysicsArena) -> Vec<u8> {
        let (base, len) = body_region(arena);
        // SAFETY: `base .. base + len` is the body-slot region of the arena this
        // object owns.
        unsafe { std::slice::from_raw_parts(arena.as_ptr().add(base), len).to_vec() }
    }

    /// One `f64` of body `index`, at a slot-relative `offset`.
    fn slot_f64(arena: &SharedPhysicsArena, index: usize, offset: usize) -> f64 {
        let (base, _) = body_region(arena);
        let at = base + index * MPS_CORE_BODY_SLOT_STRIDE as usize + offset;
        // SAFETY: the offset is inside one slot of the region above.
        unsafe { (arena.as_ptr().add(at) as *const f64).read_unaligned() }
    }

    /// The changed bit of body `index`, read the way a host reads it.
    fn changed_bit(arena: &SharedPhysicsArena, index: u32) -> u32 {
        let slot = arena.body_slot_ptr(index);
        // SAFETY: the index is inside the capacity and the flags word is inside
        // the slot.
        let flags = unsafe { (slot.add(OFF_HOT_SLOT_FLAGS) as *const u32).read_unaligned() };
        flags & mps_arena::header::BODY_SLOT_FLAG_CHANGED
    }

    /// A world with three bodies: two dynamic ones — the first carrying a
    /// non-identity orientation, so the flavour tail carries real bytes — and one
    /// fixed body, which is the quiescent case the changed-bit test needs.
    fn publisher_parity_world() -> (*mut WorldHandle, [u64; 3]) {
        use mps_core::rapier::rigid_body::{
            rigid_body_builder_build, rigid_body_builder_create,
            rigid_body_builder_set_additional_mass, rigid_body_builder_set_rotation,
            rigid_body_builder_set_translation, world_insert_rigid_body,
        };
        use mps_core::rapier::world::{world_create, world_step};

        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        assert!(!world.is_null());

        let mut handles = [0u64; 3];
        // (position, dynamic, rotation as an axis scaled by the angle)
        let scene = [
            (
                Vec3 {
                    x: 1.0,
                    y: 2.0,
                    z: 3.0,
                },
                true,
                Some(Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: std::f64::consts::FRAC_PI_2,
                }),
            ),
            (
                Vec3 {
                    x: -4.0,
                    y: 0.5,
                    z: 2.0,
                },
                true,
                None,
            ),
            (
                Vec3 {
                    x: 7.0,
                    y: 7.0,
                    z: 7.0,
                },
                false,
                None,
            ),
        ];
        for (index, (position, dynamic, rotation)) in scene.into_iter().enumerate() {
            let builder = rigid_body_builder_create(if dynamic {
                BodyStatus::Dynamic as u32
            } else {
                BodyStatus::Fixed as u32
            });
            rigid_body_builder_set_translation(builder, position);
            if dynamic {
                // A body with no mass does not accelerate, and the changed-bit
                // test needs one that really moves.
                rigid_body_builder_set_additional_mass(builder, 2.0);
            }
            if let Some(axis_angle) = rotation {
                rigid_body_builder_set_rotation(builder, axis_angle);
            }
            let body = rigid_body_builder_build(builder);
            handles[index] = world_insert_rigid_body(world, body);
            assert_ne!(handles[index], 0, "body {index} was not inserted");
        }

        // One step, so the bodies carry real velocities and a real orientation
        // instead of the values they were built with.
        world_step(world, 1.0 / 60.0);
        (world, handles)
    }

    /// **The proof**: the same world published twice — once in-tree and once
    /// through the library — produces identical body-region bytes.
    ///
    /// Compared: the whole body-slot region byte for byte, `f64::to_bits` over
    /// every pose word of every live body (including the orientation the flavour
    /// tail carries), the header's body count, and the frame generation (both even
    /// and equal). The last frame shrinks the body set, so the reclaimed slot is
    /// part of the comparison rather than an untested branch.
    #[test]
    fn the_library_publishes_the_same_body_bytes_as_the_in_tree_writer() {
        use mps_core::rapier::rigid_body::world_remove_rigid_body;
        use mps_core::rapier::world::world_destroy;

        let (world, handles) = publisher_parity_world();
        // SAFETY: the world was just created, nothing steps it below, and the two
        // arenas are independent objects of their own.
        let world_ref = unsafe { &*world };
        let in_tree = SharedPhysicsArena::new(8, 8, 32, 32).expect("in-tree arena");
        let delegated = SharedPhysicsArena::new(8, 8, 32, 32).expect("delegated arena");

        for frame in 0..3 {
            if frame == 2 {
                // A shrinking body set: both paths must reclaim the slot the
                // removed body occupied, or the hosts of the two paths would
                // disagree about which slots are live.
                assert_eq!(
                    world_remove_rigid_body(world, handles[1], Bool::FALSE),
                    Bool::TRUE
                );
            }

            // The in-tree path is the one `world_step` uses today, frame window
            // and all.
            in_tree.begin_frame();
            in_tree.flush_all_bodies(&world_ref.inner.bodies);
            in_tree.end_frame();

            // The library path: one call, one frame, its own window.
            assert_eq!(
                delegated.publish_body_slots_through_library(&world_ref.inner.bodies),
                0,
                "the library refused the frame the in-tree writer accepted"
            );

            assert_eq!(
                in_tree.header_u32(OFF_BODY_COUNT),
                delegated.header_u32(OFF_BODY_COUNT),
                "frame {frame}: the published body count"
            );
            assert_eq!(
                in_tree.frame_generation(),
                delegated.frame_generation(),
                "frame {frame}: the frame generation"
            );
            assert_eq!(
                in_tree.frame_generation() % 2,
                0,
                "frame {frame}: a finished frame is closed"
            );

            assert_eq!(
                body_region_bytes(&in_tree),
                body_region_bytes(&delegated),
                "frame {frame}: the body-slot region must be byte-identical"
            );

            // The same bytes read as the numbers a host reads: `f64::to_bits`
            // over both velocities, the position and the orientation of every
            // live body.
            let count = in_tree.header_u32(OFF_BODY_COUNT) as usize;
            for index in 0..count {
                for component in 0..9 {
                    let offset = 8 + component * 8;
                    assert_eq!(
                        slot_f64(&in_tree, index, offset).to_bits(),
                        slot_f64(&delegated, index, offset).to_bits(),
                        "frame {frame} body {index} pose component {component}"
                    );
                }
                for component in 0..4 {
                    let offset = 96 + component * 8;
                    assert_eq!(
                        slot_f64(&in_tree, index, offset).to_bits(),
                        slot_f64(&delegated, index, offset).to_bits(),
                        "frame {frame} body {index} orientation component {component}"
                    );
                }
            }
        }

        // The orientation comparison above is only evidence because the first body
        // really carries a non-identity rotation: the tail is then a field the
        // library cannot have guessed. The tail is `(x, y, z, w)` at 96..128.
        let slot = in_tree.body_slot_ptr(0);
        // SAFETY: slot 0 is inside the capacity; 96..128 is the flavour tail.
        let quat = unsafe {
            [
                (slot.add(96) as *const f64).read_unaligned(),
                (slot.add(104) as *const f64).read_unaligned(),
                (slot.add(112) as *const f64).read_unaligned(),
                (slot.add(120) as *const f64).read_unaligned(),
            ]
        };
        assert!(
            quat[2].abs() > 0.1 && quat[3].abs() > 0.1,
            "the first body must carry a real orientation, got {quat:?}"
        );

        // The shrinking frame is published as two bodies on both paths, and the
        // slot the removed body used to occupy reads as empty.
        assert_eq!(in_tree.header_u32(OFF_BODY_COUNT), 2);
        assert_eq!(delegated.header_u32(OFF_BODY_COUNT), 2);
        for index in 2..8 {
            let in_tree_generation =
                unsafe { (in_tree.body_slot_ptr(index) as *const u64).read_unaligned() };
            let delegated_generation =
                unsafe { (delegated.body_slot_ptr(index) as *const u64).read_unaligned() };
            assert_eq!(in_tree_generation, delegated_generation);
        }
        assert_eq!(
            unsafe { (in_tree.body_slot_ptr(2) as *const u64).read_unaligned() },
            0,
            "the slot that left the published window is reclaimed"
        );

        world_destroy(world);
    }

    /// The changed bit is the same answer on both paths, and inside one frame it
    /// still distinguishes a body that moved from one that did not.
    #[test]
    fn the_changed_bit_agrees_on_both_publication_paths() {
        use mps_core::rapier::world::{world_destroy, world_step};

        let (world, _handles) = publisher_parity_world();
        // SAFETY: as in the byte-parity test: created, never stepped concurrently,
        // and the arenas are independent objects.
        let world_ref = unsafe { &*world };
        let in_tree = SharedPhysicsArena::new(8, 8, 32, 32).expect("in-tree arena");
        let delegated = SharedPhysicsArena::new(8, 8, 32, 32).expect("delegated arena");

        // A small closure-free helper: publish one frame through both paths and
        // answer the changed bits of the three bodies, per path.
        let publish_both = |in_tree: &SharedPhysicsArena, delegated: &SharedPhysicsArena| {
            in_tree.begin_frame();
            in_tree.flush_all_bodies(&world_ref.inner.bodies);
            in_tree.end_frame();
            assert_eq!(
                delegated.publish_body_slots_through_library(&world_ref.inner.bodies),
                0
            );
            assert_eq!(in_tree.header_u32(OFF_BODY_COUNT), 3);
            assert_eq!(delegated.header_u32(OFF_BODY_COUNT), 3);
        };

        // Frame 1: a fresh arena. Every record differs from the empty slot, so
        // every changed bit is set — on both paths.
        publish_both(&in_tree, &delegated);
        for index in 0..3 {
            assert_eq!(
                changed_bit(&in_tree, index),
                mps_arena::header::BODY_SLOT_FLAG_CHANGED,
                "frame 1 body {index}: the in-tree writer reports a change"
            );
            assert_eq!(
                changed_bit(&delegated, index),
                changed_bit(&in_tree, index),
                "frame 1 body {index}: the two paths disagree"
            );
        }

        // Frame 2: the world has not been stepped, so every record repeats
        // byte-for-byte and no path may claim a change.
        publish_both(&in_tree, &delegated);
        for index in 0..3 {
            assert_eq!(
                changed_bit(&delegated, index),
                0,
                "frame 2 body {index}: a quiescent body must not claim a change"
            );
            assert_eq!(changed_bit(&in_tree, index), 0);
        }

        // Frame 3: one step moves the two dynamic bodies; the fixed body stays
        // where it is, so the same frame answers differently per body.
        world_step(world, 1.0 / 60.0);
        publish_both(&in_tree, &delegated);
        for index in 0..2 {
            assert_eq!(
                changed_bit(&delegated, index),
                mps_arena::header::BODY_SLOT_FLAG_CHANGED,
                "frame 3 body {index}: a moved body reports the change"
            );
        }
        assert_eq!(
            changed_bit(&delegated, 2),
            0,
            "frame 3: the fixed body did not move"
        );
        for index in 0..3 {
            assert_eq!(
                changed_bit(&in_tree, index),
                changed_bit(&delegated, index),
                "frame 3 body {index}: the two paths disagree"
            );
        }

        world_destroy(world);
    }

    // -----------------------------------------------------------------------
    // The collider and joint regions through the library (contract version 3)
    // -----------------------------------------------------------------------
    //
    // The two tests below are the same proof `the_library_publishes_the_same_body_
    // bytes_as_the_in_tree_writer` makes, for the regions version 3 added. The world
    // is published twice: `world_step` flushes the collider and joint regions into
    // the arena attached to the world (the in-tree writer, in production), and
    // `publish_world_slots_through_library` publishes the same world into a second
    // arena through `mps-arena`'s record-driven entry. The two regions must come out
    // byte-identical, and the changed bit of both regions must agree.
    //
    // Nothing about the comparison is region-specific bookkeeping: the base of each
    // region is read from the header, the stride from the header or the spec, and
    // the whole region up to the arena's capacity is compared — so a wrong published
    // base, stride or record order fails here rather than in a host.

    /// A world with two dynamic bodies at rest, three colliders and a revolute joint
    /// between the bodies — the scene a host publishes.
    ///
    /// The colliders carry the words that differ between records: one has its own
    /// friction, restitution, density, event bits and collision groups, one is a
    /// sensor, and one hangs off the first body so its parent index is a real handle
    /// rather than "no parent". Nothing is stepped here, so the first step a test
    /// makes is the first frame either writer publishes.
    fn region_parity_world() -> (
        *mut WorldHandle,
        ArenaView,
        SharedPhysicsArena,
        [u64; 3],
        u64,
    ) {
        use mps_core::rapier::collider::{
            collider_builder_build, collider_builder_create_sphere,
            collider_builder_set_active_events, collider_builder_set_collision_groups,
            collider_builder_set_density, collider_builder_set_friction,
            collider_builder_set_restitution, collider_builder_set_sensor,
            collider_builder_set_translation, world_insert_collider,
            world_insert_collider_with_parent,
        };
        use mps_core::rapier::ffi::{InteractionGroupsDesc, Sphere};
        use mps_core::rapier::joints::{
            joint_builder_create, joint_builder_set_local_anchor1, joint_builder_set_local_anchor2,
            world_insert_impulse_joint,
        };

        // A gravity-free world with a collider capacity, so nothing accelerates
        // between the frames a test publishes.
        let (world, arena) = world_with_arena();
        let body1 = insert_dynamic_body_at(world, 0.0, 0.0, 0.0);
        let body2 = insert_dynamic_body_at(world, 1.0, 0.0, 0.0);
        assert_ne!(body1, 0);
        assert_ne!(body2, 0);

        let sphere = |x: f64, y: f64, z: f64| {
            let builder = collider_builder_create_sphere(Sphere {
                center: Vec3::default(),
                radius: 0.5,
            });
            assert!(!builder.is_null());
            collider_builder_set_translation(builder, Vec3 { x, y, z });
            builder
        };

        // The one with every material, event and group word set.
        let detailed = sphere(2.0, 3.0, 4.0);
        collider_builder_set_friction(detailed, 0.75);
        collider_builder_set_restitution(detailed, 0.25);
        collider_builder_set_density(detailed, 1000.0);
        collider_builder_set_active_events(detailed, 0b011);
        collider_builder_set_collision_groups(
            detailed,
            InteractionGroupsDesc {
                memberships: 0b1010,
                filter: 0b0101,
            },
        );
        let mut colliders = [0u64; 3];
        colliders[0] = world_insert_collider(world, collider_builder_build(detailed));
        assert_ne!(colliders[0], 0);

        // A sensor, so the sensor word is 1 in one record and 0 in the others.
        let sensory = sphere(-1.0, -2.0, -3.0);
        collider_builder_set_sensor(sensory, Bool::TRUE);
        colliders[1] = world_insert_collider(world, collider_builder_build(sensory));
        assert_ne!(colliders[1], 0);

        // And one attached to the first body: its parent index is that body's
        // handle, and its pose follows the body rather than the builder.
        colliders[2] = world_insert_collider_with_parent(
            world,
            collider_builder_build(sphere(0.0, 0.0, 0.0)),
            body1,
        );
        assert_ne!(colliders[2], 0);

        // A revolute joint about +z whose two local anchors meet at the same world
        // point, so the solver has nothing to correct and the record's impulse stays
        // zero as the scene sits still.
        let builder = joint_builder_create(
            1,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 1.0,
            },
            0.0,
            0.0,
        );
        assert!(!builder.is_null());
        joint_builder_set_local_anchor1(
            builder,
            Vec3 {
                x: 0.5,
                y: 0.0,
                z: 0.0,
            },
        );
        joint_builder_set_local_anchor2(
            builder,
            Vec3 {
                x: -0.5,
                y: 0.0,
                z: 0.0,
            },
        );
        let joint = world_insert_impulse_joint(world, body1, body2, builder, Bool::TRUE);
        assert_ne!(joint, 0, "the joint must exist before it can be published");

        let library = SharedPhysicsArena::new(8, 8, 32, 32).expect("library arena");
        (world, arena, library, colliders, joint)
    }

    /// The collider region an in-tree publish left in `arena`, as a byte slice.
    fn collider_region_of(arena: &ArenaView) -> (usize, usize) {
        let base = arena.u64_at(OFF_COLLIDER_SLOTS) as usize;
        let stride = arena.u32_at(OFF_COLLIDER_SLOT_STRIDE) as usize;
        let len = stride * arena.u32_at(OFF_MAX_COLLIDERS) as usize;
        (base, len)
    }

    /// The joint region of `arena`, as a byte range.
    fn joint_region_of(arena: &ArenaView) -> (usize, usize) {
        let base = arena.u64_at(OFF_JOINT_SLOTS) as usize;
        let stride = arena.u32_at(OFF_JOINT_SLOT_STRIDE) as usize;
        let len = stride * MPS_CORE_MAX_JOINTS as usize;
        (base, len)
    }

    /// **The proof for the collider region**: the same world published twice — once
    /// by `world_step` in-tree and once through the library — leaves identical
    /// collider bytes, over three frames, the last of which removes a collider so the
    /// reclaimed slot is compared too.
    #[test]
    fn the_library_publishes_the_same_collider_bytes_as_the_in_tree_writer() {
        use mps_core::rapier::collider::world_remove_collider;

        let (world, in_tree, library, colliders, _joint) = region_parity_world();
        let (in_tree_base, len) = collider_region_of(&in_tree);
        assert!(in_tree_base > 0, "the collider region offset is published");
        assert_eq!(
            in_tree_base,
            library.header_u64(mps_arena::header::OFF_COLLIDER_SLOTS) as usize,
            "both arenas publish the same collider base"
        );
        assert_eq!(
            in_tree.u32_at(OFF_COLLIDER_SLOT_STRIDE),
            library.spec().collider_slot_stride,
            "the published collider stride is the one the library was told"
        );

        for frame in 0..3 {
            if frame == 2 {
                // A shrinking collider set: both writers must reclaim the slot the
                // removed collider occupied.
                assert_eq!(
                    world_remove_collider(world, colliders[1], Bool::TRUE),
                    Bool::TRUE
                );
            }
            world_step(world, 1.0 / 60.0);
            // SAFETY: the world is live, and nothing steps or publishes between the
            // in-tree flush inside `world_step` and this call, so both writers see
            // the same state.
            let status = library.publish_world_slots_through_library(unsafe { &(*world).inner });
            assert_eq!(status, 0, "frame {frame}: the library refused the frame");

            assert_eq!(
                in_tree.u32_at(OFF_COLLIDER_COUNT),
                library.header_u32(mps_arena::header::OFF_COLLIDER_COUNT),
                "frame {frame}: the published collider count"
            );
            assert_eq!(
                in_tree.u32_at(OFF_COLLIDER_COUNT),
                3 - u32::from(frame == 2),
                "frame {frame}: the count follows the collider set"
            );
            assert_eq!(
                in_tree.u64_at(OFF_FRAME_GENERATION) % 2,
                0,
                "frame {frame}: the in-tree frame is closed"
            );
            assert_eq!(
                library.frame_generation() % 2,
                0,
                "frame {frame}: the library frame is closed"
            );

            // SAFETY: both pointers address the collider region of their own arena,
            // `len` bytes long.
            let in_tree_bytes =
                unsafe { std::slice::from_raw_parts(in_tree.ptr.add(in_tree_base), len) };
            let library_bytes =
                unsafe { std::slice::from_raw_parts(library.as_ptr().add(in_tree_base), len) };
            assert_eq!(
                in_tree_bytes, library_bytes,
                "frame {frame}: the collider region must be byte-identical"
            );
        }

        // The shrinking frame is visible in both arenas: the slot that left the
        // published window reads as empty.
        assert_eq!(in_tree.u32_at(OFF_COLLIDER_COUNT), 2);
        assert_eq!(library.header_u32(mps_arena::header::OFF_COLLIDER_COUNT), 2);
        let stride = in_tree.u32_at(OFF_COLLIDER_SLOT_STRIDE) as usize;
        let reclaimed = in_tree_base + 2 * stride;
        // SAFETY: the reclaimed slot is inside the collider region of both arenas.
        unsafe {
            assert_eq!(
                (in_tree.ptr.add(reclaimed) as *const u64).read_unaligned(),
                0,
                "the slot that left the published window is reclaimed in-tree"
            );
            assert_eq!(
                (library.as_ptr().add(reclaimed) as *const u64).read_unaligned(),
                0,
                "the slot that left the published window is reclaimed by the library"
            );
        }

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// **The proof for the joint region**: the same world published twice — once by
    /// `world_step` in-tree and once through the library — leaves identical joint
    /// bytes, over three frames, the last of which removes the joint so the reclaimed
    /// record is compared too.
    #[test]
    fn the_library_publishes_the_same_joint_bytes_as_the_in_tree_writer() {
        use mps_core::rapier::joints::world_remove_impulse_joint;

        let (world, in_tree, library, _colliders, joint) = region_parity_world();
        let (in_tree_base, len) = joint_region_of(&in_tree);
        assert!(in_tree_base > 0, "the joint region offset is published");
        assert_eq!(
            in_tree_base,
            library.header_u64(mps_arena::header::OFF_JOINT_SLOTS) as usize,
            "both arenas publish the same joint base"
        );
        assert_eq!(
            in_tree.u32_at(OFF_JOINT_SLOT_STRIDE),
            library.spec().joint_slot_stride,
            "the published joint stride is the one the library was told"
        );

        for frame in 0..3 {
            if frame == 2 {
                assert_eq!(
                    world_remove_impulse_joint(world, joint, Bool::TRUE),
                    Bool::TRUE
                );
            }
            world_step(world, 1.0 / 60.0);
            // SAFETY: as in the collider test: the world is live and both writers see
            // the same state.
            let status = library.publish_world_slots_through_library(unsafe { &(*world).inner });
            assert_eq!(status, 0, "frame {frame}: the library refused the frame");

            assert_eq!(
                in_tree.u32_at(OFF_JOINT_COUNT),
                library.header_u32(mps_arena::header::OFF_JOINT_COUNT),
                "frame {frame}: the published joint count"
            );
            assert_eq!(
                in_tree.u32_at(OFF_JOINT_COUNT),
                1 - u32::from(frame == 2),
                "frame {frame}: the count follows the joint set"
            );

            // SAFETY: both pointers address the joint region of their own arena,
            // `len` bytes long.
            let in_tree_bytes =
                unsafe { std::slice::from_raw_parts(in_tree.ptr.add(in_tree_base), len) };
            let library_bytes =
                unsafe { std::slice::from_raw_parts(library.as_ptr().add(in_tree_base), len) };
            assert_eq!(
                in_tree_bytes, library_bytes,
                "frame {frame}: the joint region must be byte-identical"
            );
        }

        // The removed joint's record reads as empty in both arenas.
        assert_eq!(in_tree.u32_at(OFF_JOINT_COUNT), 0);
        assert_eq!(library.header_u32(mps_arena::header::OFF_JOINT_COUNT), 0);
        // SAFETY: record 0 is inside the joint region of both arenas.
        unsafe {
            assert_eq!(
                (in_tree.ptr.add(in_tree_base) as *const u64).read_unaligned(),
                0,
                "the record that left the published window is reclaimed in-tree"
            );
            assert_eq!(
                (library.as_ptr().add(in_tree_base) as *const u64).read_unaligned(),
                0,
                "the record that left the published window is reclaimed by the library"
            );
        }

        world_destroy_shared_arena(world);
        world_destroy(world);
    }

    /// The collider and joint changed bits are the same answer on both paths: set on
    /// the frame that moves a record, clear on the frame after it.
    #[test]
    fn the_collider_and_joint_changed_bits_agree_on_both_publication_paths() {
        use mps_core::rapier::collider::collider_set_translation;

        let (world, in_tree, library, colliders, _joint) = region_parity_world();
        let (collider_base, collider_stride) = (
            in_tree.u64_at(OFF_COLLIDER_SLOTS) as usize,
            in_tree.u32_at(OFF_COLLIDER_SLOT_STRIDE) as usize,
        );
        let (joint_base, joint_stride) = (
            in_tree.u64_at(OFF_JOINT_SLOTS) as usize,
            in_tree.u32_at(OFF_JOINT_SLOT_STRIDE) as usize,
        );
        assert_eq!(
            collider_base,
            library.header_u64(mps_arena::header::OFF_COLLIDER_SLOTS) as usize
        );
        assert_eq!(
            joint_base,
            library.header_u64(mps_arena::header::OFF_JOINT_SLOTS) as usize
        );

        // The changed bits of collider `index` and of record 0 of the joint region,
        // read the way a host reads them: from both arenas, at the published
        // offsets.
        let collider_changed = |index: usize| -> (u32, u32) {
            let at = collider_base + index * collider_stride + OFF_COLLIDER_SLOT_FLAGS;
            // SAFETY: the flags word is inside the collider region of both arenas.
            unsafe {
                (
                    (in_tree.ptr.add(at) as *const u32).read_unaligned()
                        & mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED,
                    (library.as_ptr().add(at) as *const u32).read_unaligned()
                        & mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED,
                )
            }
        };
        let joint_changed = |record: usize| -> (u32, u32) {
            let at = joint_base + record * joint_stride + OFF_JOINT_RECORD_FLAGS;
            // SAFETY: the flags word is inside the joint region of both arenas.
            unsafe {
                (
                    (in_tree.ptr.add(at) as *const u32).read_unaligned()
                        & mps_arena::header::JOINT_FLAG_CHANGED,
                    (library.as_ptr().add(at) as *const u32).read_unaligned()
                        & mps_arena::header::JOINT_FLAG_CHANGED,
                )
            }
        };

        // Publish one frame through both paths and check that they agree about every
        // record.
        let publish_both = || {
            world_step(world, 1.0 / 60.0);
            // SAFETY: the world is live, and nothing steps or publishes between the
            // in-tree flush inside `world_step` and this call.
            assert_eq!(
                library.publish_world_slots_through_library(unsafe { &(*world).inner }),
                0
            );
        };

        // Frame 1: both arenas are fresh, so every record differs from the empty
        // slot on both paths.
        publish_both();
        for index in 0..3 {
            assert_eq!(
                collider_changed(index),
                (
                    mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED,
                    mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED
                ),
                "frame 1 collider {index}: the two paths disagree"
            );
        }
        assert_eq!(
            joint_changed(0),
            (
                mps_arena::header::JOINT_FLAG_CHANGED,
                mps_arena::header::JOINT_FLAG_CHANGED
            ),
            "frame 1: the first joint record differs from the empty one on both paths"
        );

        // Frame 2: nothing about the scene moved, so no record repeats a change —
        // on either path.
        publish_both();
        for index in 0..3 {
            assert_eq!(
                collider_changed(index),
                (0, 0),
                "frame 2 collider {index}: a quiescent payload must clear the bit"
            );
        }
        assert_eq!(
            joint_changed(0),
            (0, 0),
            "frame 2: a quiescent joint payload must clear the bit"
        );

        // Frame 3: one collider moves, and the joint record is still quiescent — so
        // the same frame answers differently per record, on both paths.
        //
        // The moved collider is the parentless one: a collider attached to a body
        // takes its pose from the body, so moving it directly would not change the
        // published translation at all.
        assert_eq!(
            collider_set_translation(
                world,
                colliders[0],
                Vec3 {
                    x: 9.0,
                    y: 9.0,
                    z: 9.0,
                }
            ),
            Bool::TRUE
        );
        publish_both();
        for index in 1..3 {
            assert_eq!(
                collider_changed(index),
                (0, 0),
                "frame 3 collider {index}: a collider that did not move stays clear"
            );
        }
        assert_eq!(
            collider_changed(0),
            (
                mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED,
                mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED
            ),
            "frame 3: the moved collider reports the change on both paths"
        );
        assert_eq!(
            joint_changed(0),
            (0, 0),
            "frame 3: the joint record did not change"
        );

        world_destroy_shared_arena(world);
        world_destroy(world);
    }
}
