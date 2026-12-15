//! Handle packing and builder access shared by the cosmos entries.

use crate::prelude::*;

pub(crate) use mps_cosmos::bodies::CosmosRigidBodyBuilder;
pub(crate) use mps_cosmos::gravity::CelestialSource;
// `StepResult` is deliberately absent: `cosmosWorldStep` delegates to `cosmos_world_step`, which
// owns the `StepResult` -> `int` mapping (and its panic sentinel), so nothing in this crate inspects
// the enum any more. `StepSkipReason` is still matched by `cosmosWorldStepN`.
pub(crate) use mps_cosmos::world::{
    CosmosWorld, CosmosWorldConfig, OrbitIntegration, StepSkipReason,
};
pub(crate) use mps_cosmos::{RigidBodyBuilder, RigidBodyHandle, Vector};

/// `RigidBodyHandle` <-> `jlong` packing. The high 32 bits hold the index, the low 32 hold
/// generation -- matching the order of `RigidBodyHandle::into_raw_parts()`.
///
/// **Result +1**: `(idx = 0, generation = 0)` is a legal handle for the first rigid body; packing it as 0 would collide
/// with the "failure" sentinel (the Java side writes `if (handle != 0)`), so a valid handle would be discarded as failure.
/// Packing itself now lives in `mps_cosmos::ffi` (the insert entries return the packed `u64`).
pub(crate) fn unpack_handle(packed: jlong) -> RigidBodyHandle {
    let raw = (packed as u64).checked_sub(1).unwrap_or(u64::MAX);
    let idx = ((raw >> 32) & 0xFFFF_FFFF) as u32;
    let generation = (raw & 0xFFFF_FFFF) as u32;
    RigidBodyHandle::from_raw_parts(idx, generation)
}

/// Get `&'static CelestialBody` from a `CelestialBodyId` (integer 0..=9); an invalid id yields
/// `None`. Mirrors `mps_formula::celestial_data::celestial_body_id_from_u32`.
pub(crate) fn celestial_by_id(
    id: jint,
) -> Option<&'static mps_formula::celestial_data::CelestialBody> {
    let id = u32::try_from(id).ok()?;
    mps_formula::celestial_data::celestial_body_id_from_u32(id)
        .map(mps_formula::celestial_data::get_celestial_body)
}

/// Exact length of a fixed-size index blob the C ABI will read by pointer alone.
///
/// `cosmos_frame_add_sector` / `cosmos_frame_add_domain` take `*const u8` and copy
/// [`SECTOR_INDEX_BYTES`] / [`DOMAIN_INDEX_BYTES`] with no length argument, so a short
/// Java `byte[]` is an out-of-bounds read. The JNI layer is the only place that knows
/// the real array length (`jbytearray_to_array` returns a `Vec` of that length), and
/// it must refuse anything that is not exactly `expected` before the pointer is handed
/// over. Longer arrays are refused too: the C side would silently ignore the tail.
///
/// [`SECTOR_INDEX_BYTES`]: mps_cosmos::sector::SECTOR_INDEX_BYTES
/// [`DOMAIN_INDEX_BYTES`]: mps_cosmos::domain::DOMAIN_INDEX_BYTES
pub fn index_len_ok(len: usize, expected: usize) -> bool {
    len == expected
}

/// Borrow a builder this crate registered. Null, stale and misaligned addresses
/// return `None` without a dereference (the error slot names which). The caller
/// must serialize this access with all other use, insertion and destruction of
/// the same builder; the registry check does not pin its allocation.
pub(crate) fn builder_mut(builder: jlong) -> Option<&'static mut RigidBodyBuilder> {
    // The prelude guard blanks null / misaligned / unregistered values, so the
    // registry borrow below only ever sees a live address.
    let ptr = checked::<CosmosRigidBodyBuilder>(builder)?;
    // SAFETY: `ptr` was registered when checked. The caller's per-handle
    // serialization keeps it alive for this borrow; the registry itself does
    // not hold a borrow or pin the allocation.
    let wrapped = unsafe { mps_cosmos::ffi::cosmos_builder_mut_registered(ptr) }?;
    Some(wrapped.as_inner_mut())
}

/// Borrow a world this crate registered. Null, stale and misaligned addresses
/// return `None` without a dereference. The caller must serialize this access
/// with every other operation and destruction of the same world; the registry
/// check does not pin its allocation.
pub(crate) fn world_mut(world: jlong) -> Option<&'static mut CosmosWorld> {
    let ptr = checked::<CosmosWorld>(world)?;
    // SAFETY: the caller's per-handle serialization keeps the checked world
    // alive for this borrow; the registry does not pin it.
    unsafe { mps_cosmos::ffi::cosmos_world_mut_registered(ptr) }
}

/// Shared borrow of a registered world. Same refusal and synchronization rules
/// as [`world_mut`].
pub(crate) fn world_ref(world: jlong) -> Option<&'static CosmosWorld> {
    let ptr = checked::<CosmosWorld>(world)?;
    // SAFETY: the caller's per-handle serialization keeps the checked world
    // alive for this borrow; the registry does not pin it.
    unsafe { mps_cosmos::ffi::cosmos_world_ref_registered(ptr) }
}
