//! `cosmos` / `state` / `builder`: 6 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::cosmos::support::*;
use crate::prelude::*;

// Build a dynamic rigid-body builder (mass in kg, initial position/velocity). Returns a `*mut` pointer
// to Java; it is later handed to `cosmosInsertBody` for insertion.
jni_space!(long cosmosSatelliteBuilder(double mass, double px, double py, double pz, double vx, double vy, double vz, double radius) {
    // Same allocation the C entry registers, so destroy and insert share one registry.
    let ptr = mps_cosmos::ffi::cosmos_satellite_builder(mass, px, py, pz, vx, vy, vz, radius);
    ptr_or_fail(ptr)
});

// Build a fixed (static) rigid-body builder -- suited to being the central body of an n-body gravity source.
jni_space!(long cosmosFixedBodyBuilder(double px, double py, double pz) {
    ptr_or_fail(mps_cosmos::ffi::cosmos_fixed_body_builder(px, py, pz))
});

// Chain-set common builder properties such as inertia/damping before handing it to `cosmosInsertBody`. Here
// the most commonly used ones are exposed: linear/angular damping, translation lock and `gravity_scale`.
jni_space!(void cosmosBuilderSetLinearDamping(long builder, double value) {
    if let Some(b) = builder_mut(builder) { b.linear_damping = value; }
});

jni_space!(void cosmosBuilderSetAngularDamping(long builder, double value) {
    if let Some(b) = builder_mut(builder) { b.angular_damping = value; }
});

jni_space!(void cosmosBuilderSetGravityScale(long builder, double value) {
    if let Some(b) = builder_mut(builder) { b.gravity_scale = value; }
});

// **Enable** translation lock (the dynamic body no longer translates, it can only rotate).
// `RigidBodyBuilder::lock_translations` is a chained API that consumes self, so it is rewritten
// **in place** here: `ptr::read` takes the value out, it is transformed, then `ptr::write` puts it back into the same memory,
// which is equivalent to a trailing `.lock_translations()` while the address in the caller's hand stays valid.
//
// The old form was `Box::from_raw` -> transform -> `Box::into_raw(Box::new(..))` with the new address
// dropped into `let _ =`: the old allocation was freed and the Java-side `long` became a dangling pointer -- any later
// `cosmosBuilderSet*` was a use-after-free, `cosmosWorldInsertBody` did a
// `Box::from_raw` on a wild pointer (which even "looks normal" when the allocator reuses the same address),
// and `cosmosBuilderDestroy` was a double free.
jni_space!(void cosmosBuilderLockTranslations(long builder) {
    // The C entry rewrites the builder in place after the registry check, so a
    // stale or null handle is refused instead of read; the prelude guard
    // blanks it here first (null / misaligned / unregistered all report and
    // hand the C entry its own null path).
    mps_cosmos::ffi::cosmos_builder_lock_translations(
        checked::<CosmosRigidBodyBuilder>(builder).unwrap_or(std::ptr::null_mut()),
    );
});
