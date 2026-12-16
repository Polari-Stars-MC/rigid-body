//! `abi` / `state` / `bridge`: 2 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

/// Capacity that a legacy single-segment `DirectByteBuffer` may expose.
///
/// The logical size of a segmented arena is the sum of several independent
/// allocations, so it must never be paired with the first segment's address.
/// `None` also preserves the Java `int` indexing bound for custom segment
/// limits. This helper is public for the JNI mirror; it has no C/JNI export.
pub fn arena_direct_buffer_capacity(logical_size: u64, segment_bytes: u64) -> Option<usize> {
    if logical_size == 0 || logical_size > segment_bytes || logical_size > i32::MAX as u64 {
        None
    } else {
        Some(logical_size as usize)
    }
}

jni!(boolean bridgeVec3ToSlot(double x, double y, double z, long slot) {
    unsafe { br::write_vec3_to_slot(slot, v3(x, y, z)) }.into()
});

jni!(boolean bridgeQuatToSlot(double i, double j, double k, double w, long slot) {
    unsafe { br::write_quat_to_slot(slot, qt(i, j, k, w)) }.into()
});
