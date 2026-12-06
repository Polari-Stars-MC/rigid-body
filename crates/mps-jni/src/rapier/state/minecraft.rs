//! `rapier` / `state` / `minecraft`: 1 JNI entry.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// Terrain chunk snapshot -> collider builder (does not attach a rigid body). snapshot is a Java-side Unsafe pinned-memory pointer, length is the actual byte count.
// The material table no longer travels with the chunk: after loading the data pack Java plugs in the shared-memory pointer of the global table (reload calls it again).
jni!(boolean terrainSetGlobalTables(long pointer) {
    (unsafe { mc::set_global_tables(p::<u8>(pointer)) }) as jbyte
});
