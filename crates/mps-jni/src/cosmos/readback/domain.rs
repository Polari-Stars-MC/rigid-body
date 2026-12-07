//! `cosmos` / `readback` / `domain`: 1 JNI entry.
//!
//! Purpose: reading the native side back into Java: buffers, arrays, snapshots, state blobs.
//! Domain: the MPS module the entries drive.

use crate::cosmos::support::*;
use crate::prelude::*;

// Read the universe-domain index (writes 96 bytes) + the edge exponent. Returns 1 = it is a domain frame.
// A failed byte[] write (null or shorter than 96 bytes) is **propagated**: the entry returns 0 with
// ERR_INVALID_ARGUMENT instead of reporting 1 while the caller's buffer still holds old data.
jni_e_c!(int cosmosFrameDomainOut(env _env, class _class, long world, int frame,
        byte_array out_index_bytes, long out_edge_exp) {
    let mut buf = vec![0u8; mps_cosmos::domain::DOMAIN_INDEX_BYTES];
    let rc = mps_cosmos::ffi::cosmos_frame_domain_out(
        world as isize as *const CosmosWorld, frame as u32,
        buf.as_mut_ptr(), pm::<u32>(out_edge_exp),
    );
    if rc == 1 && !jbytearray_set(&_env, out_index_bytes, &buf) {
        er::set_error(
            er::ERR_INVALID_ARGUMENT,
            "out_index_bytes must be a non-null Java byte[] of at least 96 bytes",
        );
        return 0;
    }
    rc as jint
});
