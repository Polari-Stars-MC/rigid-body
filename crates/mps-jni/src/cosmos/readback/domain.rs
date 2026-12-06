//! `cosmos` / `readback` / `domain`: 1 JNI entry.
//!
//! Purpose: reading the native side back into Java: buffers, arrays, snapshots, state blobs.
//! Domain: the MPS module the entries drive.

use crate::cosmos::support::*;
use crate::prelude::*;

// Read the universe-domain index (writes 96 bytes) + the edge exponent. Returns 1 = it is a domain frame.
jni_e_c!(int cosmosFrameDomainOut(env _env, class _class, long world, int frame,
        byte_array out_index_bytes, long out_edge_exp) {
    let mut buf = vec![0u8; mps_cosmos::domain::DOMAIN_INDEX_BYTES];
    let rc = mps_cosmos::ffi::cosmos_frame_domain_out(
        world as isize as *const CosmosWorld, frame as u32,
        buf.as_mut_ptr(), pm::<u32>(out_edge_exp),
    );
    if rc == 1 {
        let _ = jbytearray_set(&_env, out_index_bytes, &buf);
    }
    rc as jint
});
