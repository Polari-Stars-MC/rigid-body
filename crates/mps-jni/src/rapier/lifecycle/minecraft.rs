//! `rapier` / `lifecycle` / `minecraft`: 1 JNI entry.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni_e_c!(long terrainColliderBuilderCreate(env _env, class _class, long snapshot, int length) {
    if snapshot == 0 || length <= 0 {
        return -1;
    }
    ptr_or_fail(mc::terrain_collider_builder_create(p::<u8>(snapshot), checked_u32_from_jint(length) as usize))
});
