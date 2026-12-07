//! `cosmos` / `readback` / `sector`: 2 JNI entries.
//!
//! Purpose: reading the native side back into Java: buffers, arrays, snapshots, state blobs.
//! Domain: the MPS module the entries drive.

use crate::cosmos::support::*;
use crate::prelude::*;

// Read the star-domain index (writes 48 bytes into the byte[] behind out_index_bytes) + the edge exponent.
// Returns 1 = it is a star-domain frame, 0 = it is not. `out_edge_exp` is an 8-byte buffer that receives a `u32`.
// A failed byte[] write (null or shorter than 48 bytes) is propagated: 0 with ERR_INVALID_ARGUMENT, never a
// success that left the caller's buffer stale.
jni_e_c!(int cosmosFrameSectorOut(env _env, class _class, long world, int frame,
        byte_array out_index_bytes, long out_edge_exp) {
    let mut buf = vec![0u8; mps_cosmos::sector::SECTOR_INDEX_BYTES];
    let rc = mps_cosmos::ffi::cosmos_frame_sector_out(
        world as isize as *const CosmosWorld, frame as u32,
        buf.as_mut_ptr(), pm::<u32>(out_edge_exp),
    );
    if rc == 1 && !jbytearray_set(&_env, out_index_bytes, &buf) {
        er::set_error(
            er::ERR_INVALID_ARGUMENT,
            "out_index_bytes must be a non-null Java byte[] of at least 48 bytes",
        );
        return 0;
    }
    rc as jint
});

// Exact radius of a star-domain index (2^52), written as 16 bytes of big-endian two's complement.
// A failed byte[] write is propagated as above (ERR_INVALID_ARGUMENT, return 0).
jni_e_c!(int cosmosSectorMaxIndexOut(env _env, class _class, byte_array out_index_bytes) {
    let mut buf = [0u8; mps_cosmos::sector::SECTOR_COMPONENT_BYTES];
    let rc = mps_cosmos::ffi::cosmos_sector_max_index_out(buf.as_mut_ptr());
    if rc == 1 && !jbytearray_set(&_env, out_index_bytes, &buf) {
        er::set_error(
            er::ERR_INVALID_ARGUMENT,
            "out_index_bytes must be a non-null Java byte[] of at least 16 bytes",
        );
        return 0;
    }
    rc as jint
});
