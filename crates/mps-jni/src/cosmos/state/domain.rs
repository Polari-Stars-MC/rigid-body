//! `cosmos` / `state` / `domain`: 1 JNI entry.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::cosmos::support::*;
use crate::prelude::*;

// World coordinates -> universe-domain index (writes 96 bytes). Returns 1 = found.
jni_e_c!(int cosmosWorldDomainOf(env _env, class _class, long world,
        double x, double y, double z, byte_array out_index_bytes) {
    let mut buf = vec![0u8; mps_cosmos::domain::DOMAIN_INDEX_BYTES];
    let rc = mps_cosmos::ffi::cosmos_world_domain_of(
        world as isize as *const CosmosWorld, x, y, z, buf.as_mut_ptr(),
    );
    if rc == 1 {
        let _ = jbytearray_set(&_env, out_index_bytes, &buf);
    }
    rc as jint
});
