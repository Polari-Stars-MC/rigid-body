//! `rapier` / `events` / `debug_recording`: 17 JNI entries.
//!
//! Purpose: the event, sensor and recording streams.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// Capture one frame (usually called after worldStep). Succeeds silently when not recording.
jni!(int debugRecordingCapture(long world) {
    mps_core::rapier::debug_recording::debug_recording_capture(wm(world)) as jint
});

// Drop the retained recording (frees memory). Always returns ERR_OK.
jni!(int debugRecordingDrop(long world) {
    mps_core::rapier::debug_recording::debug_recording_drop(wm(world)) as jint
});

// Enable (or disable) the v2 event segment: later captures append this step's collision start/end and
// contact-force events (5 f64 slots per event) at the frame tail, and the frame magic becomes MPSDR02. It must be called
// after start and before capture; older viewers identify v1 frames by magic, so neither misreads the other.
// Returns `ERR_OK`(0) on success; non-zero is an error code (see `abiLastErrorCode`).
jni!(int debugRecordingEnableEvents(long world, int enable) {
    mps_core::rapier::debug_recording::debug_recording_enable_events(
        wm(world),
        if enable != 0 { Bool::TRUE } else { Bool::FALSE },
    ) as jint
});

// Clear this frame's pending frame-scope entries (v3). Call it first in every step -- without clearing, entries
// would accumulate across steps (frame state changes every step, so accumulating stitches history into one frame).
jni!(int debugRecordingClearFrameScopes(long world) {
    mps_core::rapier::debug_recording::debug_recording_clear_frame_scopes(wm(world)) as jint
});

// Append one frame-scope entry to the next frame (v3).
// Layout: scope_id+1, parent_id+1, origin(3), quat ijKw(4), omega(3) = 12 f64 slots.
// Frames that called it carry the MPSDR03 magic and a scope segment; frames that did not stay v1/v2 (zero format change).
jni!(int debugRecordingPushFrameScope(long world, int scope_id, int parent_id,
        double ox, double oy, double oz,
        double qi, double qj, double qk, double qw,
        double wx, double wy, double wz) {
    mps_core::rapier::debug_recording::debug_recording_push_frame_scope(
        wm(world), scope_id as u32, parent_id as u32,
        ox, oy, oz, qi, qj, qk, qw, wx, wy, wz,
    ) as jint
});

// Append one framed-body attachment to the next frame (v3): handle + frame_id+1 + in-frame position(3) + in-frame velocity(3)
// = 8 f64 slots. The coordinates in this segment are the **authoritative in-frame values**, not the cached root-frame view of translation --
// the latter cannot even hold 7e6 at 1e26 m.
jni!(int debugRecordingPushFrameAttach(long world, long handle, int frame_id,
        double lx, double ly, double lz,
        double vx, double vy, double vz) {
    mps_core::rapier::debug_recording::debug_recording_push_frame_attach(
        wm(world), handle as u64, frame_id as u32, lx, ly, lz, vx, vy, vz,
    ) as jint
});

// Number of framed-body attachments pending for this frame (diagnostics).
jni!(int debugRecordingFrameAttachCount(long world) {
    mps_core::rapier::debug_recording::debug_recording_frame_attach_count(wm(world)) as jint
});

// Attach **star-domain sector** metadata to an already pushed scope (v4).
// scope_id must be exactly what pushFrameScope received (including its +1 encoding).
jni!(int debugRecordingPushFrameSector(long world, int scope_id, int edge_exp,
        double x, double y, double z) {
    mps_core::rapier::debug_recording::debug_recording_push_frame_sector(
        wm(world), scope_id as u32, edge_exp as u32, x, y, z,
    ) as jint
});

// Attach **universe-domain** metadata to an already pushed scope (v5, see §7).
// index is 96 bytes of big-endian two's complement (3 × 32), the same shape as the cosmosFrameDomainOut output.
// Not pushing this segment -> the recorded frames lose domain membership (dynamics stay bit-identical, so nothing goes red).
jni_e_c!(int debugRecordingPushFrameDomain(env _env, class _class, long world, int frame_id,
        int edge_exp, byte_array index) {
    match jbytearray_to_array(&_env, index) {
        // null = the frame is a domain but has no index (the domain containing the origin): the C side accepts null.
        None => mps_core::rapier::debug_recording::debug_recording_push_frame_domain(
            wm(world), frame_id as u32, edge_exp as u32, std::ptr::null(),
        ) as jint,
        Some(bytes) => {
            if bytes.len() != 96 {
                er::set_error(er::ERR_INVALID_ARGUMENT, "domain index must be 96 bytes");
                return er::ERR_INVALID_ARGUMENT as jint;
            }
            mps_core::rapier::debug_recording::debug_recording_push_frame_domain(
                wm(world), frame_id as u32, edge_exp as u32, bytes.as_ptr(),
            ) as jint
        }
    }
});

// How many slots one universe-domain entry occupies (27).
jni!(int debugRecordingDomainSlots() {
    mps_core::rapier::debug_recording::debug_recording_domain_slots() as jint
});

// How many slots one framed-body attachment entry occupies (8).
jni!(int debugRecordingAttachSlots() {
    mps_core::rapier::debug_recording::debug_recording_attach_slots() as jint
});

// Number of frame-scope entries pending for this frame (diagnostics).
jni!(int debugRecordingFrameScopeCount(long world) {
    mps_core::rapier::debug_recording::debug_recording_frame_scope_count(wm(world)) as jint
});

// How many f64 slots one frame-scope entry occupies (hosts size the export buffer with it).
jni!(int debugRecordingScopeSlots() {
    mps_core::rapier::debug_recording::debug_recording_scope_slots() as jint
});

// Export the whole recording (two-phase: call with out=0 first to get the total f64 slot count, then allocate a buffer and call again).
// blob: [frame_count, dropped, per frame (magic, count, dt, per body handle+13 lanes)].
// Returns the number of slots written / 0 (buffer too small or no recording).
jni!(int debugRecordingExport(long world, long out, int out_len) {
    mps_core::rapier::debug_recording::debug_recording_export(
        wm(world),
        pm::<f64>(out),
        checked_u32_from_jint(out_len),
    ) as jint
});

// Read one frame (0 = oldest retained frame). Layout [count, dt, per body handle+13 lanes].
// Returns the slot count / 0 (out of range or buffer too small).
jni!(int debugRecordingFrame(long world, int frame_index, long out, int out_len) {
    mps_core::rapier::debug_recording::debug_recording_frame(
        wm(world),
        checked_u32_from_jint(frame_index),
        pm::<f64>(out),
        checked_u32_from_jint(out_len),
    ) as jint
});

// Start recording. max_frames = ring capacity (1..=MAX_OUTPUT_CAPACITY); overflow overwrites the oldest frame.
// Returns `ERR_OK`(0) on success; non-zero is an error code (see `abiLastErrorCode`).
jni!(int debugRecordingStart(long world, int max_frames) {
    mps_core::rapier::debug_recording::debug_recording_start(wm(world), checked_u32_from_jint(max_frames)) as jint
});

// Stop recording and return the number of retained frames (0 = not recording, error code ERR_UNSUPPORTED).
jni!(int debugRecordingStop(long world) {
    mps_core::rapier::debug_recording::debug_recording_stop(wm(world)) as jint
});
