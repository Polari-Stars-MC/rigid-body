//! Mirror of `mps-mode-abi`'s second contract: the record-driven publisher.
//!
//! Contract v1 (the descriptor, mirrored by [`super::contract`]) says *which*
//! optional library answered. Contract v2 says *what the library does with a
//! frame*: the host fills plain records through a vtable and the library writes the
//! arena slots. Version 3 of that contract added the collider and joint regions to
//! the body region version 2 carried. The tests here pin the three things a host
//! and a library can drift on without noticing:
//!
//! * the **layout** — record, configuration and vtable sizes and offsets, which
//!   are `#[repr(C)]` promises across a shared-library boundary;
//! * the **names and codes** — the publish symbol, the status codes and their
//!   distinctness, because a host that sees "not OK" without a reason cannot tell
//!   a bad configuration from a bad record;
//! * the **version split** — the publisher numbers itself, and the descriptor
//!   keeps its version-1 shape and symbol count, so adding this contract really is
//!   additive.
//!
//! The behavioural half of the contract (does a frame really publish the slot the
//! record describes, is the changed bit the same answer as the in-tree writer's)
//! lives in the `arena` mirror, which owns an arena to write into.

#[cfg(test)]
mod tests {
    use mps_mode_abi::publish::{
        ARENA_PUBLISH_SYMBOL, BODY_TAIL_CAPACITY, BODY_TAIL_OFFSET, COLLIDER_TAIL_CAPACITY,
        COLLIDER_TAIL_OFFSET, FLAVOUR_OPAQUE, FLAVOUR_RIGID_BODIES, JOINT_TAIL_CAPACITY,
        JOINT_TAIL_OFFSET, MpsBodySlotV1, MpsColliderSlotV1, MpsJointSlotV1, MpsPublisherConfigV1,
        MpsPublisherHostV1, PUBLISH_BAD_CONFIG, PUBLISH_BAD_RECORD, PUBLISH_HOST_ERROR,
        PUBLISH_NULL_POINTER, PUBLISH_OK, PUBLISH_PANIC, PUBLISH_SPLIT_LAYOUT,
        PUBLISHER_ABI_VERSION, publish_status_text,
    };
    use mps_mode_abi::{
        ARENA_DESCRIPTOR_SYMBOL, MODE_ABI_VERSION, MODE_SYMBOLS, UNSAFE_DESCRIPTOR_SYMBOL,
    };

    /// The three per-record `#[repr(C)]` promises a host fills on its side.
    ///
    /// The body record keeps every offset version 2 gave it; the collider and joint
    /// records are new in version 3, so their layout is pinned here in full.
    #[test]
    fn the_record_layout_is_pinned() {
        assert_eq!(
            std::mem::size_of::<MpsBodySlotV1>(),
            264,
            "4+4+4+4+4+4 + 8 + 24 + 24 + 24 + 160; a new field means a v2 record"
        );
        assert_eq!(std::mem::offset_of!(MpsBodySlotV1, index), 0);
        assert_eq!(std::mem::offset_of!(MpsBodySlotV1, flags), 16);
        assert_eq!(std::mem::offset_of!(MpsBodySlotV1, user_data), 24);
        assert_eq!(std::mem::offset_of!(MpsBodySlotV1, position), 32);
        assert_eq!(std::mem::offset_of!(MpsBodySlotV1, linvel), 56);
        assert_eq!(std::mem::offset_of!(MpsBodySlotV1, angvel), 80);
        assert_eq!(std::mem::offset_of!(MpsBodySlotV1, tail), 104);
        assert_eq!(
            std::mem::offset_of!(MpsBodySlotV1, tail) + BODY_TAIL_CAPACITY,
            std::mem::size_of::<MpsBodySlotV1>(),
            "the tail is the last field, so a bigger capacity moves nothing else"
        );
        assert_eq!(BODY_TAIL_CAPACITY, 160);
        assert_eq!(BODY_TAIL_OFFSET, 96);
        assert_eq!(
            BODY_TAIL_CAPACITY % 4,
            0,
            "the tail is published as whole slot words"
        );

        // The collider record: index, the host's flags word, the tail length and
        // the opaque tail. There is no `user_data` field because the collider slot
        // has no such word.
        assert_eq!(
            std::mem::size_of::<MpsColliderSlotV1>(),
            112,
            "4 + 4 + 4 + 4 + 96; a new field means a new record version"
        );
        assert_eq!(std::mem::offset_of!(MpsColliderSlotV1, index), 0);
        assert_eq!(std::mem::offset_of!(MpsColliderSlotV1, flags), 4);
        assert_eq!(std::mem::offset_of!(MpsColliderSlotV1, tail_len), 8);
        assert_eq!(std::mem::offset_of!(MpsColliderSlotV1, reserved), 12);
        assert_eq!(std::mem::offset_of!(MpsColliderSlotV1, tail), 16);
        assert_eq!(COLLIDER_TAIL_CAPACITY, 96);
        assert_eq!(COLLIDER_TAIL_OFFSET, 8);
        assert_eq!(COLLIDER_TAIL_CAPACITY % 4, 0);

        // The joint record: the same shape with a wider tail, because the joint
        // record's payload is larger than the collider's.
        assert_eq!(
            std::mem::size_of::<MpsJointSlotV1>(),
            144,
            "4 + 4 + 4 + 4 + 128"
        );
        assert_eq!(std::mem::offset_of!(MpsJointSlotV1, index), 0);
        assert_eq!(std::mem::offset_of!(MpsJointSlotV1, flags), 4);
        assert_eq!(std::mem::offset_of!(MpsJointSlotV1, tail), 16);
        assert_eq!(JOINT_TAIL_CAPACITY, 128);
        assert_eq!(JOINT_TAIL_OFFSET, 8);
        assert_eq!(JOINT_TAIL_CAPACITY % 4, 0);
    }

    /// A zeroed record is a valid record: every field publishes zero.
    #[test]
    fn a_zeroed_record_publishes_zero() {
        let record = MpsBodySlotV1::ZEROED;
        assert_eq!(record, MpsBodySlotV1::ZEROED);
        assert_eq!(record.index, 0);
        assert_eq!(record.body_type, 0);
        assert_eq!(record.sleeping, 0);
        assert_eq!(record.tail_len, 0);
        assert_eq!(record.flags, 0, "no change bit travels in the record");
        assert_eq!(record.reserved, 0);
        assert_eq!(record.user_data, 0);
        assert_eq!(record.position, [0.0; 3]);
        assert_eq!(record.linvel, [0.0; 3]);
        assert_eq!(record.angvel, [0.0; 3]);
        assert!(record.tail.iter().all(|byte| *byte == 0));

        let collider = MpsColliderSlotV1::ZEROED;
        assert_eq!(collider, MpsColliderSlotV1::ZEROED);
        assert_eq!(collider.index, 0);
        assert_eq!(collider.flags, 0, "no change bit travels in the record");
        assert_eq!(collider.tail_len, 0);
        assert_eq!(collider.reserved, 0);
        assert!(collider.tail.iter().all(|byte| *byte == 0));

        let joint = MpsJointSlotV1::ZEROED;
        assert_eq!(joint, MpsJointSlotV1::ZEROED);
        assert_eq!(joint.index, 0);
        assert_eq!(joint.flags, 0);
        assert_eq!(joint.tail_len, 0);
        assert!(joint.tail.iter().all(|byte| *byte == 0));
    }

    /// The configuration and the vtable: two more `#[repr(C)]` layouts, both grown
    /// by version 3 and both still ending in a reserved tail so a future field
    /// keeps this version's size.
    #[test]
    fn the_config_and_vtable_layouts_are_pinned() {
        assert_eq!(
            std::mem::size_of::<MpsPublisherConfigV1>(),
            112,
            "7 × 4 + 4 + 2 × 8 (version 2) + the collider and joint regions + 2 × 8"
        );
        assert_eq!(std::mem::offset_of!(MpsPublisherConfigV1, abi_version), 0);
        assert_eq!(
            std::mem::offset_of!(MpsPublisherConfigV1, body_count_offset),
            24
        );
        assert_eq!(std::mem::offset_of!(MpsPublisherConfigV1, reserved0), 28);
        // Version 2's offsets are untouched: version 3 appended behind them.
        assert_eq!(std::mem::offset_of!(MpsPublisherConfigV1, reserved), 32);
        assert_eq!(
            std::mem::offset_of!(MpsPublisherConfigV1, collider_slots_offset),
            48
        );
        assert_eq!(
            std::mem::offset_of!(MpsPublisherConfigV1, collider_capacity),
            68
        );
        assert_eq!(
            std::mem::offset_of!(MpsPublisherConfigV1, joint_slots_offset),
            72
        );
        assert_eq!(
            std::mem::offset_of!(MpsPublisherConfigV1, joint_capacity),
            92
        );
        assert_eq!(std::mem::offset_of!(MpsPublisherConfigV1, reserved_v3), 96);

        assert_eq!(
            std::mem::size_of::<MpsPublisherHostV1>(),
            96,
            "4 callbacks + 2 reserved words (version 2) + 4 callbacks + 2 reserved words"
        );
        assert_eq!(std::mem::offset_of!(MpsPublisherHostV1, frame_begin), 0);
        assert_eq!(std::mem::offset_of!(MpsPublisherHostV1, frame_end), 8);
        assert_eq!(std::mem::offset_of!(MpsPublisherHostV1, body_count), 16);
        assert_eq!(std::mem::offset_of!(MpsPublisherHostV1, body_slot), 24);
        assert_eq!(std::mem::offset_of!(MpsPublisherHostV1, reserved), 32);
        assert_eq!(std::mem::offset_of!(MpsPublisherHostV1, collider_count), 48);
        assert_eq!(std::mem::offset_of!(MpsPublisherHostV1, collider_slot), 56);
        assert_eq!(std::mem::offset_of!(MpsPublisherHostV1, joint_count), 64);
        assert_eq!(std::mem::offset_of!(MpsPublisherHostV1, joint_slot), 72);
        assert_eq!(std::mem::offset_of!(MpsPublisherHostV1, reserved_v3), 80);

        // The optional hooks are null-or-a-pointer, which is what a C host writes
        // for "no callback"; the two body callbacks are the ones an absent value is
        // refused for, the four optional ones are refused only when their region is
        // declared.
        let host = MpsPublisherHostV1 {
            frame_begin: None,
            frame_end: None,
            body_count: None,
            body_slot: None,
            reserved: [0; 2],
            collider_count: None,
            collider_slot: None,
            joint_count: None,
            joint_slot: None,
            reserved_v3: [0; 2],
        };
        assert!(host.frame_begin.is_none() && host.body_slot.is_none());
        assert!(host.collider_slot.is_none() && host.joint_slot.is_none());

        // A configuration that declares neither optional region is the version-2
        // frame: both strides are zero and every other region word with them.
        let config = MpsPublisherConfigV1 {
            abi_version: PUBLISHER_ABI_VERSION,
            flavour: FLAVOUR_RIGID_BODIES,
            header_bytes: 176,
            body_slot_stride: 144,
            flags_offset: 128,
            frame_generation_offset: 128,
            body_count_offset: 32,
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
        };
        assert_eq!(config.collider_slot_stride, 0);
        assert_eq!(config.joint_slot_stride, 0);
    }

    /// The two contract numbers are independent: adding the publisher does not
    /// renumber the descriptor, and it does not change what the descriptor says
    /// about a mode library's symbol count.
    #[test]
    fn the_publisher_is_its_own_contract_and_leaves_contract_one_alone() {
        assert_eq!(
            PUBLISHER_ABI_VERSION, 3,
            "version 3 added the collider and joint regions to the frame"
        );
        assert_eq!(MODE_ABI_VERSION, 1, "the descriptor contract stays 1");
        assert_eq!(MODE_SYMBOLS, 1, "the descriptor still counts its own entry");
        assert_eq!(FLAVOUR_OPAQUE, 0);
        assert_eq!(FLAVOUR_RIGID_BODIES, 1);
    }

    /// One more exported symbol, and it cannot be confused with the descriptors.
    #[test]
    fn the_publish_symbol_is_a_resolvable_name_of_its_own() {
        let symbol = ARENA_PUBLISH_SYMBOL;
        assert_eq!(symbol, b"mps_arena_publish_frame_v1\0");
        assert_eq!(
            symbol.last(),
            Some(&0),
            "the trailing NUL is part of the name a loader takes"
        );
        let text = &symbol[..symbol.len() - 1];
        assert!(text.is_ascii(), "a loader takes a byte string, not text");
        assert!(
            text.iter().all(|byte| *byte != 0),
            "an interior NUL would cut the lookup short"
        );
        assert!(
            text.starts_with(b"mps_arena_") && text.ends_with(b"_v1"),
            "the name carries the library and the version"
        );
        assert_ne!(symbol, ARENA_DESCRIPTOR_SYMBOL);
        assert_ne!(symbol, UNSAFE_DESCRIPTOR_SYMBOL);
    }

    /// The status codes: distinct, and each with a name a report can print.
    #[test]
    fn the_status_codes_are_distinct_and_named() {
        let codes = [
            PUBLISH_OK,
            PUBLISH_NULL_POINTER,
            PUBLISH_BAD_CONFIG,
            PUBLISH_BAD_RECORD,
            PUBLISH_HOST_ERROR,
            PUBLISH_PANIC,
            PUBLISH_SPLIT_LAYOUT,
        ];
        for (index, code) in codes.iter().enumerate() {
            for other in &codes[index + 1..] {
                assert_ne!(code, other, "two publish codes collapsed onto one value");
            }
            assert_ne!(
                publish_status_text(*code),
                "unknown status",
                "every code this version defines has a name"
            );
        }
        assert_eq!(publish_status_text(PUBLISH_OK), "ok");
        assert_eq!(publish_status_text(PUBLISH_BAD_RECORD), "bad record");
        assert_eq!(publish_status_text(PUBLISH_SPLIT_LAYOUT), "split layout");
        assert_eq!(publish_status_text(999), "unknown status");
    }

    /// The library really exports the entry under the contract's name.
    ///
    /// `mps-arena` is linked into this binary by the `mode_abi` feature, so the
    /// call below resolves the exported function itself rather than a Rust-side
    /// twin. Null arguments are the one input that is answered without touching a
    /// pointer, which is exactly what makes it a safe smoke test of the export.
    #[test]
    fn the_arena_library_exports_the_publish_entry() {
        // SAFETY: every pointer argument is null, and the entry's first check
        // refuses null before it dereferences anything.
        let status = unsafe {
            mps_arena::publish::mps_arena_publish_frame_v1(
                std::ptr::null_mut(),
                0,
                std::ptr::null(),
                std::ptr::null(),
                std::ptr::null_mut(),
            )
        };
        assert_eq!(
            status, PUBLISH_NULL_POINTER,
            "the entry exists and refuses a null arena before it dereferences it"
        );
    }
}
