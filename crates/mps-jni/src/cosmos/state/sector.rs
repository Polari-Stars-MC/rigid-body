//! `cosmos` / `state` / `sector`: 1 JNI entry.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::cosmos::support::*;
use crate::prelude::*;

// Galaxy coordinates -> star-domain index (writes 48 bytes). Returns 1 = found, 0 = no partition / invalid coordinates / out of range.
// A failed byte[] write (null or shorter than 48 bytes) is propagated: 0 with ERR_INVALID_ARGUMENT, instead of
// returning 1 while the caller's buffer still holds the previous index.
jni_e_c!(int cosmosWorldSectorOf(env _env, class _class, long world,
        double x, double y, double z, byte_array out_index_bytes) {
    let mut buf = vec![0u8; mps_cosmos::sector::SECTOR_INDEX_BYTES];
    let rc = mps_cosmos::ffi::cosmos_world_sector_of(
        world as isize as *const CosmosWorld, x, y, z, buf.as_mut_ptr(),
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
