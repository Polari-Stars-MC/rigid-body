//! Handle packing and builder access shared by the cosmos entries.

use crate::prelude::*;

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
pub(crate) fn pack_handle(h: RigidBodyHandle) -> jlong {
    let (idx, generation) = h.into_raw_parts();
    (((idx as u64) << 32) | (generation as u64)).wrapping_add(1) as i64
}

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

/// Take a mutable reference to the `RigidBodyBuilder` behind the raw pointer (for the builder's chained setters).
/// 0 (null) returns `None` (consistent with the catch_unwind fallback, avoiding a panic).
pub(crate) fn builder_mut(builder: jlong) -> Option<&'static mut RigidBodyBuilder> {
    if builder == 0 {
        return None;
    }
    unsafe { (builder as *mut RigidBodyBuilder).as_mut() }
}
