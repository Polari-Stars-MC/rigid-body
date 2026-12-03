//! Space rigid-body construction helpers.
//!
//! A thin wrapper around the common spacecraft parameters (mass, initial position/velocity, optional orientation) that internally
//! calls `rapier3d::prelude::RigidBodyBuilder::dynamic()` and sets the mass properties
//! plus translation/linear velocity. The returned `RigidBodyBuilder` can still be configured further in a chain before being handed
//! [`crate::CosmosWorld::insert_body`].

use rapier3d::prelude::{MassProperties, RigidBodyBuilder, Vector};

/// Opaque C ABI builder handle (the `CosmosRigidBodyBuilder *` in `cosmos.h`).
///
/// cbindgen runs with `parse_deps = true` (including `mps-formula`) but only generates declarations for functions **defined
/// inside this crate**: previously the `extern "C"` signatures used rapier's
/// `RigidBodyBuilder` directly, so the header ended up with a bare `RigidBodyBuilder *` carrying no typedef at all and
/// `cosmos.h` could not compile on its own. This type follows mps-core's `RigidBodyBuilderHandle`
/// (no `repr` attribute plus a private `inner` field -> cbindgen emits only
/// `typedef struct CosmosRigidBodyBuilder CosmosRigidBodyBuilder;`).
///
/// `#[repr(transparent)]` is deliberately not added (otherwise cbindgen looks through the single-field struct and emits the header's
/// typedef as an alias to an undefined `RigidBodyBuilder`, so `cosmos.h` again fails to
/// compile). A single-field repr(Rust) struct has the same size and alignment as the field itself (the same precedent as
/// mps-core's `RigidBodyBuilderHandle`): the JNI side (mps-jni) still allocates the builder as
/// `Box<RigidBodyBuilder>` and passes the raw pointer as a jlong, which matches the raw-pointer layout of the ffi side's
/// `Box<CosmosRigidBodyBuilder>` and converts safely - so the builder handles created by the two paths
/// are still the same piece of memory at the ABI level.
pub struct CosmosRigidBodyBuilder {
    inner: RigidBodyBuilder,
}

impl CosmosRigidBodyBuilder {
    pub fn new(inner: RigidBodyBuilder) -> Self {
        Self { inner }
    }

    pub fn as_inner(&self) -> &RigidBodyBuilder {
        &self.inner
    }

    pub fn as_inner_mut(&mut self) -> &mut RigidBodyBuilder {
        &mut self.inner
    }

    pub fn into_inner(self) -> RigidBodyBuilder {
        self.inner
    }
}

impl std::fmt::Debug for CosmosRigidBodyBuilder {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CosmosRigidBodyBuilder")
            .finish_non_exhaustive()
    }
}

/// Build a dynamic rigid-body builder from a mass (kg) and an initial position and velocity (SI units).
///
/// The inertia tensor is that of a uniform sphere, `I = 2/5 · m · r²`, where `r` comes from `radius`
/// (it only estimates the inertia, no collider is created). For `radius <= 0` a small positive inertia is used
/// to avoid a singularity.
pub fn satellite_builder(
    mass: f64,
    position: Vector,
    velocity: Vector,
    radius: f64,
) -> RigidBodyBuilder {
    let inertia = if radius > 0.0 && mass > 0.0 {
        (2.0 / 5.0) * mass * radius * radius
    } else {
        1.0e-3 // degenerate case: a very small but non-zero inertia
    };
    RigidBodyBuilder::dynamic()
        // rapier 0.35 changed the sleep criterion from \"linear velocity threshold\" to \"pose drift\" - an idle satellite
        // at a large `dt` would fall asleep in a single step and zero its linvel, which conflicts with the project's \"celestials float forever\"
        // semantics. Sleep is disabled forever for a freshly launched satellite: its velocity is decided entirely by our
        // integrator or by the Rapier force laws (fixed_body_builder may still sleep, but a fixed body's velocity is
        // unaffected by sleeping).
        .can_sleep(false)
        .additional_mass_properties(MassProperties::new(
            Vector::ZERO,
            mass,
            Vector::splat(inertia),
        ))
        .translation(position)
        .linvel(velocity)
}

/// Build a fixed (static) rigid-body builder from a position only - suitable as the centre of an n-body gravity source
/// (such as a star or planet body) that takes no part in dynamic stepping.
pub fn fixed_body_builder(position: Vector) -> RigidBodyBuilder {
    RigidBodyBuilder::fixed().translation(position)
}
