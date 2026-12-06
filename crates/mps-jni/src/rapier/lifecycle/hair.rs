//! `rapier` / `lifecycle` / `hair`: 3 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// ---- Hair / fur systems ----
// `strands` is a `long` to an array of 96-byte HairStrandDesc entries
// (root_local@0, direction@24, segment_count@48, length@56, segment_radius@64,
// stiffness@72, damping@80, density@88).
jni!(long hairSystemCreate(long world, long attached_body, long strands, int strand_count) {
    handle_or_fail(hr::hair_system_create(wm(world), attached_body as RRaw,
        p::<hr::HairStrandDesc>(strands), checked_u32_from_jint(strand_count)) as u64)
});

jni!(boolean hairSystemBuild(long world, int id) {
    hr::hair_system_build(wm(world), u32_from_jint(id)).0 as jbyte
});

jni!(boolean hairSystemRemove(long world, int id) {
    hr::hair_system_remove(wm(world), u32_from_jint(id)).0 as jbyte
});
