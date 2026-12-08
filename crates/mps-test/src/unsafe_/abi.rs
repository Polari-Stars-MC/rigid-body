//! Mirror of `mps-unsafe/src/abi.rs` — the `mps_unsafe_*` C entries.
//!
//! The entries exist so that a host which is not written in Rust can read the
//! same geometry a Rust host reads as constants. That makes the interesting
//! property here a *round trip*: each entry has to answer exactly the constant
//! it reports on, and it has to answer rather than fault when the caller passes
//! nothing, because a null out-pointer is the one mistake a C or JVM host makes
//! by accident and it must not corrupt the process.
//!
//! The status codes are a second contract: `mps-unsafe` may not depend on
//! `mps-core` to publish an error code, so it restates the numbering — and this
//! file pins the restatement to `mps-core`'s table.

#[cfg(test)]
mod tests {
    use core::ptr;

    use mps_unsafe::abi;
    use mps_unsafe::layout::{self, BodySlotLayout};

    /// Every entry answers the number its constant publishes.
    ///
    /// The constants are what a Rust host compiles against; these calls are what
    /// a C or `Unsafe` host reads at run time. If the two ever disagree, one of
    /// the two host kinds reads a different wire format — which is the exact
    /// failure `mps-unsafe` exists to prevent.
    #[test]
    fn the_abi_entries_round_trip() {
        // The contract version, and the handshake word.
        assert_eq!(abi::mps_unsafe_abi_version(), abi::ABI_VERSION);
        assert_eq!(abi::mps_unsafe_flags_handshake(), layout::FLAGS_HANDSHAKE,);
        // The same word in the spelling `mps-arena` uses: the declaration the
        // drain compares against the host's `flags`.
        assert_eq!(
            layout::FLAGS_HANDSHAKE,
            mps_arena::header::CMD_PROTOCOL_VERSION << mps_arena::header::CMD_HOST_PROTOCOL_SHIFT,
        );

        // Body slot layouts: one entry, two flavours, and a refusal for the rest.
        let mut reported = BodySlotLayout {
            stride: 0,
            generation: 0,
            pose_x: 0,
            quat: 0,
            linvel: 0,
            angvel: 0,
            extra: 0,
            flags: 0,
        };
        assert_eq!(
            unsafe { abi::mps_unsafe_body_slot_layout(layout::FLAVOUR_CORE, &mut reported) },
            abi::ERR_OK,
        );
        assert_eq!(
            reported,
            layout::CORE_BODY_SLOT,
            "flavour 0 is the rigid-body slot"
        );

        assert_eq!(
            unsafe { abi::mps_unsafe_body_slot_layout(layout::FLAVOUR_COSMOS, &mut reported) },
            abi::ERR_OK,
        );
        assert_eq!(
            reported,
            layout::COSMOS_BODY_SLOT,
            "flavour 1 is the cosmos slot"
        );

        // An unknown flavour is refused *and* leaves the caller's struct alone:
        // a defaulted layout would make a host read the wrong words silently.
        let mut untouched = layout::CORE_BODY_SLOT;
        assert_eq!(
            unsafe { abi::mps_unsafe_body_slot_layout(2, &mut untouched) },
            abi::ERR_INVALID_ARGUMENT,
        );
        assert_eq!(untouched, layout::CORE_BODY_SLOT);
        assert_eq!(
            unsafe { abi::mps_unsafe_body_slot_layout(u32::MAX, &mut untouched) },
            abi::ERR_INVALID_ARGUMENT,
        );

        // A null out-pointer for the one-answer entry is a caller bug, and is
        // reported instead of written through.
        assert_eq!(
            unsafe { abi::mps_unsafe_body_slot_layout(layout::FLAVOUR_CORE, ptr::null_mut()) },
            abi::ERR_NULL_POINTER,
        );

        // Command slot geometry: all six values.
        let (
            mut cmd_type,
            mut cmd_body,
            mut arg_base,
            mut arg_stride,
            mut arg_count,
            mut slot_stride,
        ) = (0u32, 0u32, 0u32, 0u32, 0u32, 0u32);
        assert_eq!(
            unsafe {
                abi::mps_unsafe_command_slot_geometry(
                    &mut cmd_type,
                    &mut cmd_body,
                    &mut arg_base,
                    &mut arg_stride,
                    &mut arg_count,
                    &mut slot_stride,
                )
            },
            abi::ERR_OK,
        );
        assert_eq!(cmd_type, layout::COMMAND_TYPE_OFFSET);
        assert_eq!(cmd_body, layout::COMMAND_BODY_OFFSET);
        assert_eq!(arg_base, layout::COMMAND_ARG_BASE);
        assert_eq!(arg_stride, layout::COMMAND_ARG_STRIDE);
        assert_eq!(arg_count, layout::COMMAND_ARG_COUNT);
        assert_eq!(slot_stride, layout::COMMAND_SLOT_STRIDE);

        // Segment geometry: segment size, segment count cap, segmented flag.
        let (mut segment_bytes, mut max_segments, mut segmented_flag) = (0u64, 0u32, 0u32);
        assert_eq!(
            unsafe {
                abi::mps_unsafe_segment_geometry(
                    &mut segment_bytes,
                    &mut max_segments,
                    &mut segmented_flag,
                )
            },
            abi::ERR_OK,
        );
        assert_eq!(segment_bytes, layout::SEGMENT_BYTES);
        assert_eq!(max_segments, layout::MAX_SEGMENTS);
        assert_eq!(segmented_flag, layout::SEGMENTED_FLAG);
    }

    /// A host may ask for a subset of the values by passing null for the rest.
    ///
    /// Both multi-value entries skip a null out-pointer instead of refusing the
    /// call, so a host that needs one number does not have to own five
    /// temporaries — and a null can never fault, whatever the caller passes.
    #[test]
    fn a_null_out_pointer_is_skipped_not_faulted() {
        // Only the second value asked for.
        let mut cmd_body = 0u32;
        assert_eq!(
            unsafe {
                abi::mps_unsafe_command_slot_geometry(
                    ptr::null_mut(),
                    &mut cmd_body,
                    ptr::null_mut(),
                    ptr::null_mut(),
                    ptr::null_mut(),
                    ptr::null_mut(),
                )
            },
            abi::ERR_OK,
        );
        assert_eq!(cmd_body, layout::COMMAND_BODY_OFFSET);

        // Nothing asked for at all: still a success, and nothing written.
        assert_eq!(
            unsafe {
                abi::mps_unsafe_command_slot_geometry(
                    ptr::null_mut(),
                    ptr::null_mut(),
                    ptr::null_mut(),
                    ptr::null_mut(),
                    ptr::null_mut(),
                    ptr::null_mut(),
                )
            },
            abi::ERR_OK,
        );
        assert_eq!(
            unsafe {
                abi::mps_unsafe_segment_geometry(ptr::null_mut(), ptr::null_mut(), ptr::null_mut())
            },
            abi::ERR_OK,
        );
        // A mixed call: one value asked for, the others null.
        let mut max_segments = 0u32;
        assert_eq!(
            unsafe {
                abi::mps_unsafe_segment_geometry(
                    ptr::null_mut(),
                    &mut max_segments,
                    ptr::null_mut(),
                )
            },
            abi::ERR_OK,
        );
        assert_eq!(max_segments, layout::MAX_SEGMENTS);
    }

    /// The restated status codes are `mps-core`'s numbers.
    ///
    /// `mps-unsafe` must not link `mps-core` to publish an error code (a host
    /// that only maps an arena should not pull in a physics engine), so the
    /// table is a literal here. This test is the pin: a host that maps `0` to
    /// "ok" and `2` to "invalid argument" is correct for both crates or for
    /// neither.
    #[test]
    #[cfg(feature = "core")]
    fn the_status_codes_match_mps_core() {
        use mps_core::rapier::error as core_error;

        assert_eq!(abi::ERR_OK, core_error::ERR_OK);
        assert_eq!(abi::ERR_NULL_POINTER, core_error::ERR_NULL_POINTER);
        assert_eq!(abi::ERR_INVALID_ARGUMENT, core_error::ERR_INVALID_ARGUMENT);
        assert_eq!(abi::ERR_NOT_FOUND, core_error::ERR_NOT_FOUND);
        assert_eq!(abi::ERR_CAPACITY, core_error::ERR_CAPACITY);
        assert_eq!(abi::ERR_UNSUPPORTED, core_error::ERR_UNSUPPORTED);
        assert_eq!(abi::ERR_INTERNAL, core_error::ERR_INTERNAL);
    }
}
