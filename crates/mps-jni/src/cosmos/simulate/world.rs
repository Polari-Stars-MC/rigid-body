//! `cosmos` / `simulate` / `world`: 5 JNI entries.
//!
//! Purpose: advancing, syncing and applying forces to a live world.
//! Domain: the MPS module the entries drive.

use crate::cosmos::support::*;
use crate::prelude::*;

// Advance one step and return a `StepResult` encoded as an `int`:
// - `>0`: `Stepped(n)` -- the actually advanced seconds ×1000 (i.e. n_millisec);
// - `-1`: `Substepped` (completed via substeps; the exact substep count / substep dt does not fit in a single int,
//   use `cosmosWorldStepDetailed` for details);
// - `-2`: `Skipped(NonFinite)` (dt is NaN/Inf);
// - `-3`: `Skipped(NonPositive)` (dt <= 0);
// - `-4`: `Skipped(TooLarge)` (dt exceeds the hard cap of 10 s, `MAX_STEP_DT` in `mps_cosmos::world`);
// - `i32::MIN`: the panic fallback sentinel (`cosmos::ffi::STEP_PANIC_SENTINEL`) - impossible to confuse with any
//   legal result; the error slot already holds ERR_INTERNAL.
//
// The "pack into a single int" design keeps the common Java-side `if (r > 0)` check simple.
//
// This delegates to the C entry so the JNI and C answers cannot drift apart. The local copy used to fall back to
// `-1` on a panic (the macro default for `int`), which is the *legal* "substepped" answer: a panic inside a step
// was reported to the host as a successful substep.
jni_space!(int cosmosWorldStep(long world, double dt) {
    mps_cosmos::ffi::cosmos_world_step(world as isize as *mut CosmosWorld, dt) as jint
});

// `step_n`: advance `dt` `n` times in a loop; if any step is invalid the whole batch is rejected.
// Returns 0 = success; 1 = NonFinite; 2 = NonPositive; 3 = TooLarge; -1 = negative count.
jni_space!(int cosmosWorldStepN(long world, double dt, int n) {
    let Some(n) = count_from_jint(n) else { return -1; };
    let Some(w) = world_mut(world) else { return 1; };
    // Discard only errors left by earlier calls. Arena protocol and command
    // rejections reported by this step must survive its successful return.
    er::clear_error();
    match w.step_n(dt, n) {
        Ok(()) => 0,
        Err(StepSkipReason::NonFinite) => 1,
        Err(StepSkipReason::NonPositive) => 2,
        Err(StepSkipReason::TooLarge) => 3,
    }
});

// cosmos floating origin: manual recenter. Takes (px,py,pz) as the new origin and translates all rigid bodies and gravity sources
// together; `out_offset` receives `-(px,py,pz)`. Returns 1 = performed, 0 = not performed.
// Unlike the core `worldAutoRecenter`, a cosmos world holds only rigid bodies + celestial sources,
// so it can translate unconditionally (there are no soft bodies/fluids/granular bodies to move along).
//
// "Not performed" is a real answer: `CosmosWorld::recenter` returns a **zero** offset (it did nothing) when the
// frame graph is non-empty or the pivot is not finite. The hand-written copy used to return 1 unconditionally, so
// a host was told the world had been re-centred while its coordinates were untouched. `out_offset` is still
// written (with that zero) so the caller can clear its own pending delta.
jni_space!(int cosmosWorldRecenter(long world, double px, double py, double pz, long out_offset) {
    let Some(w) = world_mut(world) else { return 0; };
    let offset = w.recenter(Vector::new(px, py, pz));
    if let Some(out) = unsafe { pm::<Vec3>(out_offset).as_mut() } {
        out.x = offset.x; out.y = offset.y; out.z = offset.z;
    }
    if offset == Vector::ZERO { 0 } else { 1 }
});

// cosmos floating origin: auto recenter. Performed only when the pivot body is more than `threshold` metres from the origin.
// Returns 1 = performed (`out_offset` valid); 0 = not performed (`out_offset` untouched).
jni_space!(int cosmosWorldAutoRecenter(long world, long pivot, double threshold, long out_offset) {
    let Some(w) = world_mut(world) else { return 0; };
    let (executed, offset) = w.auto_recenter(unpack_handle(pivot), threshold);
    if !executed {
        return 0;
    }
    if let Some(out) = unsafe { pm::<Vec3>(out_offset).as_mut() } {
        out.x = offset.x; out.y = offset.y; out.z = offset.z;
    }
    1
});

// Explicitly advance one radio propagation round (call it after the celestial step).
jni_space!(boolean cosmosWorldRadioStep(long world) {
    mps_cosmos::ffi::cosmos_world_radio_step(world as isize as *mut CosmosWorld) as jbyte
});
