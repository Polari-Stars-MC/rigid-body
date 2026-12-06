//! `rapier` / `simulate` / `character_body`: 3 JNI entries.
//!
//! Purpose: advancing, syncing and applying forces to a live world.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean characterBodyMove(long world, int id, double dx, double dy, double dz, double dt, long out_movement) {
    let mv = cb_::character_body_move(wm(world), u32_from_jint(id), v3(dx,dy,dz), dt);
    if let Some(out) = unsafe { pm::<EffectiveCharacterMovement>(out_movement).as_mut() } { *out = mv; }
    mv.grounded.0 as jbyte
});

jni!(boolean characterBodySolveImpulses(long world, int id, double dt, double character_mass) {
    cb_::character_body_solve_impulses(wm(world), u32_from_jint(id), dt, character_mass).0 as jbyte
});

jni!(long characterBodyMoveWithTerrain(long world, int id, double dx, double dy, double dz, double dt, long out_movement) {
    let m = cb_::character_body_move_with_terrain(wm(world), u32_from_jint(id), v3(dx,dy,dz), dt);
    if let Some(out) = unsafe { pm::<EffectiveCharacterMovement>(out_movement).as_mut() } { *out = m; }
    handle_or_fail(m.translation.y as u64)
});
