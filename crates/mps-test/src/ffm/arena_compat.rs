//! ABI lock-in test for `shared_arena` constants (OPTIMIZATION.md §10).
//!
//! The 11 constants below pin the shared-memory arena's binary layout, which
//! Java reads via `java.lang.foreign.MemorySegment` through `mps-ffm`. They
//! are **ABI-sensitive**: changing any of them silently breaks cross-language
//! access without a compile-time or runtime signal. `mps-ffm::ABI_VERSION` is
//! the companion guard — when any of these values intentionally changes,
//! bump `ABI_VERSION` so the Java side raises `IllegalStateException` on a
//! version mismatch.
//!
//! This module locks the current values with a unit test so accidental drift
//! fails CI loudly instead of producing silent memory corruption.

/// `pub` under `cfg(test)` so [`version_consistency`] (§N6) can cross-check
/// the same canonical "current" value. The mirror constants in
/// `version_consistency.rs::CURRENT_*` are asserted equal to these in a
/// third cross-test, so bumping one side without the other fails CI visibly.
#[cfg(test)]
pub const ARENA_VERSION_PIN: u32 = 7;
#[cfg(test)]
pub const ABI_VERSION_PIN: u32 = 5;

#[cfg(test)]
mod tests {
    use super::{ABI_VERSION_PIN, ARENA_VERSION_PIN};
    use mps_core::rapier::shared_arena::*;

    /// Asserts the 11 ABI-sensitive `shared_arena` constants keep their
    /// locked values. If this test fails, the arena ABI was changed
    /// breakingly — bump [`mps_ffm::ABI_VERSION`] (and the matching Java-side
    /// version check) so foreign callers fail loudly instead of reading
    /// shifted fields.
    ///
    /// The `*_PIN` constants immediately above (file-level, `cfg(test)`) are
    /// re-exported to §N6's `version_consistency` test so that this file and
    /// that file agree on the canonical "current" versions — if either side
    /// drifts, both tests fail in their own terms AND a third cross-check
    /// fails.
    ///
    /// See OPTIMIZATION.md §10 for rationale and §13 for the dead-code
    /// cleanup context.
    #[test]
    fn arena_constants_are_locked() {
        assert_eq!(
            ARENA_VERSION, ARENA_VERSION_PIN,
            "ARENA_VERSION drifted: shared_arena ABI changed — bump mps-ffm::ABI_VERSION \
             to trigger the Java-side IllegalStateException fail-safe"
        );
        assert_eq!(
            MPS_CORE_BODY_SLOT_STRIDE, 144,
            "MPS_CORE_BODY_SLOT_STRIDE drifted: shared_arena ABI changed — bump mps-ffm::ABI_VERSION"
        );
        assert_eq!(
            MPS_CORE_CMD_SLOT_STRIDE, 64,
            "MPS_CORE_CMD_SLOT_STRIDE drifted: shared_arena ABI changed — bump mps-ffm::ABI_VERSION"
        );
        assert_eq!(
            MPS_CORE_CMD_OFF_BODY, 4,
            "command-protocol field offsets drifted: the body index must stay at offset 4"
        );
        assert_eq!(
            MPS_CORE_CMD_OFF_ARG0, 8,
            "command-protocol field offsets drifted: a0 must stay at offset 8"
        );
        assert_eq!(
            MPS_CORE_CMD_ARG_COUNT, 7,
            "a command slot must carry seven f64 arguments (protocol v3)"
        );
        assert_eq!(
            MPS_CMD_PROTOCOL_VERSION, 3,
            "command-protocol version drifted: hosts declare this in header flags bits 16..32"
        );
        assert_eq!(
            COLLIDER_SLOT_STRIDE, 96,
            "COLLIDER_SLOT_STRIDE drifted: shared_arena ABI changed — bump mps-ffm::ABI_VERSION"
        );
        assert_eq!(
            MPS_CORE_COLLIDER_SLOT_STRIDE, 96,
            "MPS_CORE_COLLIDER_SLOT_STRIDE drifted: the collider record changed — bump \
             mps-ffm::ABI_VERSION"
        );
        assert_eq!(
            EVENT_SLOT_STRIDE, 64,
            "EVENT_SLOT_STRIDE drifted: shared_arena ABI changed — bump mps-ffm::ABI_VERSION"
        );
        assert_eq!(
            MPS_CORE_HEADER_SIZE, 176,
            "MPS_CORE_HEADER_SIZE drifted: shared_arena ABI changed — bump mps-ffm::ABI_VERSION"
        );
        assert_eq!(
            MPS_CORE_JOINT_SLOT_STRIDE, 128,
            "MPS_CORE_JOINT_SLOT_STRIDE drifted: the joint record changed — bump \
             mps-ffm::ABI_VERSION"
        );
        assert_eq!(
            MPS_CORE_BODY_COLD_SLOT_STRIDE, 64,
            "MPS_CORE_BODY_COLD_SLOT_STRIDE drifted: the body cold record changed — bump \
             mps-ffm::ABI_VERSION"
        );
        // v6: the per-body change bits. They live inside the records (bit0 of the
        // hot slot's flags word, bit2 of the cold record's), so no header word and
        // no record field was added — but a foreign caller reads them by value, so
        // they are pinned like every other published number.
        assert_eq!(
            mps_arena::header::BODY_SLOT_FLAGS_OFFSET,
            128,
            "the hot slot's flags word moved: a host reads it at the published offset"
        );
        assert_eq!(
            mps_arena::header::BODY_SLOT_FLAG_CHANGED,
            1,
            "the hot slot's changed bit moved: it is bit0 of the flags word"
        );
        assert_eq!(
            mps_arena::header::BODY_COLD_FLAG_CHANGED,
            4,
            "the cold record's changed bit moved: it is bit2 of the existing flags word"
        );
        // v7: the collider slot's flags word (bit0, appended at +80 of a 96-byte
        // record) and the joint record's changed bit (bit2 of the word it already
        // had). No header word moved, but a foreign caller reads both by value, so
        // they are pinned like every other published number.
        assert_eq!(
            mps_arena::header::COLLIDER_SLOT_FLAGS_OFFSET,
            80,
            "the collider slot's flags word moved: a host reads it at the published offset"
        );
        assert_eq!(
            mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED,
            1,
            "the collider slot's changed bit moved: it is bit0 of its flags word"
        );
        assert_eq!(
            mps_arena::header::JOINT_FLAG_CHANGED,
            4,
            "the joint record's changed bit moved: it is bit2 of the existing flags word"
        );
        assert_eq!(
            mps_core::rapier::shared_arena::MPS_CORE_COLLIDER_SLOT_STRIDE as usize,
            mps_arena::header::COLLIDER_SLOT_BYTES,
            "the published collider stride must be the record the shared writer stores"
        );
        assert_eq!(
            mps_core::rapier::shared_arena::MPS_CORE_BODY_SLOT_STRIDE as usize,
            mps_arena::header::BODY_SLOT_BYTES,
            "the published body slot stride must be the record the shared writer stores"
        );
        assert_eq!(
            MPS_CORE_MAX_JOINTS, 16_384,
            "MPS_CORE_MAX_JOINTS drifted: the joint region size changed — bump \
             mps-ffm::ABI_VERSION"
        );
        assert_eq!(
            MPS_CORE_MAX_ARENA_BODIES, 100_000_000,
            "MPS_CORE_MAX_ARENA_BODIES drifted: shared_arena ABI changed — bump mps-ffm::ABI_VERSION"
        );
        assert_eq!(
            MPS_CORE_MAX_ARENA_COLLIDERS, 100_000_000,
            "MPS_CORE_MAX_ARENA_COLLIDERS drifted: shared_arena ABI changed — bump mps-ffm::ABI_VERSION"
        );
        assert_eq!(
            MPS_CORE_MAX_ARENA_COMMANDS, 100_000_000,
            "MPS_CORE_MAX_ARENA_COMMANDS drifted: shared_arena ABI changed — bump mps-ffm::ABI_VERSION"
        );
        assert_eq!(
            MPS_CORE_MAX_ARENA_EVENTS, 100_000_000,
            "MPS_CORE_MAX_ARENA_EVENTS drifted: shared_arena ABI changed — bump mps-ffm::ABI_VERSION"
        );
        assert_eq!(
            MPS_CORE_MAX_ARENA_TOTAL_BYTES,
            1024 * 1024 * 1024 * 1024,
            "MPS_CORE_MAX_ARENA_TOTAL_BYTES drifted: shared_arena ABI changed — bump mps-ffm::ABI_VERSION"
        );
        // Segmentation must stay inside one host mapping: a `ByteBuffer`
        // indexes with an `int`, so no segment may ever exceed `i32::MAX`.
        assert_eq!(
            MPS_CORE_ARENA_SEGMENT_BYTES,
            1024 * 1024 * 1024,
            "MPS_CORE_ARENA_SEGMENT_BYTES drifted: the host mapping size changed"
        );
        assert!(
            MPS_CORE_ARENA_SEGMENT_BYTES <= i32::MAX as usize,
            "one segment must still fit a `java.nio.ByteBuffer` (int capacity)"
        );
        assert_eq!(
            MPS_CORE_ARENA_MAX_SEGMENTS, 1024,
            "MPS_CORE_ARENA_MAX_SEGMENTS drifted: the total arena cap changed"
        );
        assert_eq!(
            MPS_CORE_ARENA_FLAG_SEGMENTED, 1,
            "MPS_CORE_ARENA_FLAG_SEGMENTED drifted: it is header `flags` bit 0"
        );

        // Companion version lock (same direction as ARENA_VERSION):
        // if shared_arena::ARENA_VERSION changes, ABI_VERSION must change too.
        assert_eq!(
            mps_ffm::ABI_VERSION,
            ABI_VERSION_PIN,
            "mps-ffm::ABI_VERSION drifted — when ARENA_VERSION bumps this must bump in lockstep \
             so Java raises IllegalStateException as a fail-safe (OPTIMIZATION.md §10)"
        );
    }
}
