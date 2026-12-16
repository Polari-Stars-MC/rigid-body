//! Frame scopes: turning "which frame a body belongs to" from a convention into explicit state (P2, ).
//!
//!  provides the frame graph,
//! but the frame graph by itself is only mathematics - no body lives in it. This module supplies the other half:
//!
//! ```text
//! authoritative state:  (frame_id, in-frame coordinates)  <- small quantities, ~1e-16 relative precision at every scale
//! cached view:          rigid_body.translation        <- root-frame coordinates, for the arena / queries / the host
//! ```
//!
//! # Why the authoritative state has to be in-frame coordinates
//!
//! The f64 ulp at `1e26 m` is `2.2e10 m`, so 60 seconds of orbital motion (~450 km) at that magnitude moves
//! **not a single bit** (measured). So root-frame coordinates cannot carry multi-scale dynamics; they can only be
//! a cached view for humans and for the host to read. Keeping root-frame coordinates in `translation` is deliberate: the arena,
//! radio, the Roche/Hill radii and `recenter` all read it as root-frame coordinates, and switching it to in-frame coordinates would make those
//! places **silently** compute the wrong thing.
//!
//! # Boundaries (all three are deliberate)
//!
//! 1. **Only one level of rotating frame is supported.** A rotating ancestor needs hop-by-hop coordinate transforms, which this crate does not
//!    implement, so `assign` rejects it outright ([`FrameError::NestedRotationNotSupported`]).
//!    The approximation is exactly right when the axes are coaxial and silently wrong when they are not - the hardest bug to find, hence the rejection.
//! 2. **In-frame bodies never take the `RapierForce` path.** That path hands the forces to rapier's
//!    semi-implicit Euler, so integration happens in `translation` (the root frame) and there is nowhere to put in-frame precision.
//!    `CosmosWorld::assign_frame` rejects it outright in that mode.
//! 3. **No contacts across frames.** rapier's solver pairs bodies by root-frame coordinates, and a cross-frame contact would need a
//!    transform at the moment of contact, which it cannot do. In-frame bodies' colliders go into per-frame collision groups and do
//!    not interact with other frames ([`FrameScope::collision_groups_for`]). cosmos creates no colliders today,
//!    so this step is a no-op for now - the hook is in place and takes effect once the collider API lands.
//!
//! # Dynamics in a rotating frame
//!
//! In a rotating frame with angular velocity `ω` (measured in the frame, rad/s) the inertial acceleration `a` becomes the in-frame acceleration:
//!
//! ```text
//! a_frame = a_inertial − 2·ω×v_frame − ω×(ω×r_frame)
//!            └── Coriolis ──┘   └── centrifugal ──┘
//! ```
//!
//! Both terms use **in-frame** quantities only (`r_frame`, `v_frame`) - which is precisely the direct benefit of in-frame coordinates
//! being the authoritative state: they never have to be lifted to the root frame first (which would lose bits at large scales).
//!
//! The Euler force is not needed: `ω` is treated as constant within a step (`dω/dt = 0`).
//!

use crate::frames::{Anchored, FrameError, FrameGraph, FrameId};
use crate::offset::{Offset, Position};
use rapier3d::prelude::{
    Group, InteractionGroups, InteractionTestMode, RigidBodyHandle, Rotation, Vector,
};

/// The authoritative state of one in-frame body: in-frame coordinates + velocity.
///
/// The velocity is measured **in this frame** (not in the root frame): they differ in a rotating frame, and `v_frame` is what the integrator advances.
/// Each hop contributes `R * v_frame + ω×(R*r_frame) + v_origin` in its parent basis, with parent-basis `ω`; the root view also applies the root orientation.
/// Only the source and target endpoint origin velocities participate; intermediate hops never accumulate them.
/// Here `v_origin` is the velocity the body's own frame declares for its origin (zero unless the caller set one).
///
/// # Why the frame and the coordinate are one field
///
/// They used to be two public fields, which made "a coordinate stored under a frame it was never
/// expressed in" expressible: any caller could read `state.frame` and `state.position` separately
/// and hand them to different calls. They are now a single [`Anchored`], so the two halves cannot
/// be separated at all; [`Self::frame`] and [`Self::position`] are read-only views for the call
/// sites that only need one half, and nothing can construct a state from a mismatched pair.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrameLocalState {
    /// The frame it belongs to and the coordinates in it, inseparable by construction.
    anchored: Anchored,
    /// Velocity (m/s), measured **in this frame**. Identical bit for bit to the root-frame velocity in a rotation-free frame.
    pub velocity: Vector,
}

impl FrameLocalState {
    /// The frame it belongs to.
    pub fn frame(self) -> FrameId {
        self.anchored.frame()
    }

    /// Coordinates in this frame (metres). This is the authoritative value.
    pub fn position(self) -> Position {
        self.anchored.local()
    }

    /// The frame and the coordinate as one value, dropping the velocity.
    ///
    /// This is the convergent accessor: every [`Anchored`]-taking entrance on [`FrameScope`] starts
    /// from a value like this, so a caller never hands over a frame and a coordinate as two
    /// separate arguments that can drift apart.
    pub fn anchored(self) -> Anchored {
        Anchored::new(self.frame(), self.position())
    }

    /// Rebuilds the state from a frame-tagged coordinate plus an in-frame velocity.
    ///
    /// The exact inverse of [`Self::anchored`]: both directions move the same bits, which is what
    /// lets the [`Anchored`] entrances be additive instead of a second source of truth.
    pub fn from_anchored(at: Anchored, velocity: Vector) -> Self {
        Self {
            anchored: at,
            velocity,
        }
    }
}

/// The effect of a rotating frame on unit mass (Coriolis + centrifugal), measured in the frame.
///
/// `ω` is the frame's angular velocity (measured in the frame, rad/s), `r` the in-frame coordinates and `v` the in-frame velocity:
///
/// ```text
/// Coriolis: −2·ω × v
/// Centrifugal: −ω × (ω × r)
/// ```
///
/// Both are **fictitious forces**: they do not appear in the inertial frame's force laws but are the correction terms of
/// "writing the equations of motion in a non-inertial frame". They are therefore added **after** the integrator's acceleration
/// evaluation instead of being mixed into the force-law sequence of [`crate::integrator::total_acceleration`] - mixing them in would break
/// the layering rule "force laws only take relative displacements", because the centrifugal term depends on the absolute `r`.
///
/// See .
#[inline]
pub fn rotational_inertial_acceleration(omega: Vector, r: Vector, v: Vector) -> Vector {
    if omega == Vector::ZERO {
        return Vector::ZERO;
    }
    let coriolis = -2.0 * omega.cross(v);
    let centrifugal = -omega.cross(omega.cross(r));
    coriolis + centrifugal
}

/// Frame scopes: the frame graph plus every body's authoritative in-frame state.
///
/// Indexed by arena slot number (the same convention as `perturbations` and `kahan_state`); after a rigid body is removed
/// rapier reuses the slot number, so `CosmosWorld` must call [`Self::forget`] when it removes a rigid body.
#[derive(Clone, Debug, Default)]
pub struct FrameScope {
    graph: FrameGraph,
    /// The authoritative state by arena slot number. `None` = this body has no frame scope (it runs the old root-frame path).
    states: Vec<Option<FrameLocalState>>,
    /// The handles of in-frame bodies (for hot-path iteration, avoiding a scan of everything on every substep).
    framed: Vec<RigidBodyHandle>,
    /// **Declared body classes** by arena slot (see [`crate::body_role`]).
    ///
    /// Kept in the same struct as `states` so the two share one lifecycle: [`Self::forget`]
    /// clears both, and a reused arena slot can no more inherit a stale class than a stale
    /// coordinate. `None` = the host has not said what this body is.
    classes: Vec<Option<crate::body_role::BodyClass>>,
}

impl FrameScope {
    /// An empty scope: no frame at all (not even a root) and no in-frame body.
    ///
    /// While `is_active() == false` `CosmosWorld` runs a path that is **bit-identical** to the one before the change.
    pub fn new() -> Self {
        Self::default()
    }

    /// The frame graph (read-only).
    pub fn graph(&self) -> &FrameGraph {
        &self.graph
    }

    /// The frame graph (mutable): adding frames, changing frame origins. Changing a frame origin **does not** move the stored in-frame coordinates -
    /// that is the benefit of in-frame coordinates being authoritative (redefining the coordinate system does not move the physics).
    pub fn graph_mut(&mut self) -> &mut FrameGraph {
        &mut self.graph
    }

    /// Whether any body has a frame.
    ///
    /// The hot-path gate: while `false`, `CosmosWorld` takes no frame logic at all and behaves bit-identically to before the change.
    pub fn is_active(&self) -> bool {
        !self.framed.is_empty()
    }

    /// The handles of in-frame bodies (order = assignment order).
    pub fn framed_handles(&self) -> &[RigidBodyHandle] {
        &self.framed
    }

    /// A body's authoritative state; returns `None` when it has no frame.
    pub fn state(&self, handle: RigidBodyHandle) -> Option<FrameLocalState> {
        let idx = handle.into_raw_parts().0 as usize;
        self.states.get(idx).copied().flatten()
    }

    /// The body's frame and coordinate as one value; `None` when it has no frame.
    ///
    /// The vesting point of the convergence: a caller holding an [`Anchored`] cannot name a frame
    /// that differs from the one its coordinate was expressed in.
    pub fn anchored(&self, handle: RigidBodyHandle) -> Option<Anchored> {
        self.state(handle).map(FrameLocalState::anchored)
    }

    /// Whether a body has a frame.
    pub fn is_framed(&self, handle: RigidBodyHandle) -> bool {
        self.state(handle).is_some()
    }

    /// Declares what a body is (see [`crate::body_role`]).
    ///
    /// Independent of the frame: a body may be classified before or after it is attached, and
    /// the declaration is **not** rejected when the frame disagrees - both orders have to work.
    /// Use [`crate::body_role::BodyClass::contradicts_frame_level`] to check consistency.
    pub fn set_class(&mut self, handle: RigidBodyHandle, class: crate::body_role::BodyClass) {
        if self.in_frozen_frame(handle) {
            return;
        }
        let idx = handle.into_raw_parts().0 as usize;
        if idx >= self.classes.len() {
            self.classes.resize(idx + 1, None);
        }
        self.classes[idx] = Some(class);
    }

    /// The declared class of a body, if the host declared one.
    pub fn class(&self, handle: RigidBodyHandle) -> Option<crate::body_role::BodyClass> {
        let idx = handle.into_raw_parts().0 as usize;
        self.classes.get(idx).copied().flatten()
    }

    /// Removes a declared class without touching the frame.
    pub fn clear_class(&mut self, handle: RigidBodyHandle) {
        if self.in_frozen_frame(handle) {
            return;
        }
        let idx = handle.into_raw_parts().0 as usize;
        if let Some(slot) = self.classes.get_mut(idx) {
            *slot = None;
        }
    }

    /// Number of in-frame bodies.
    pub fn len(&self) -> usize {
        self.framed.len()
    }

    /// There are no in-frame bodies.
    pub fn is_empty(&self) -> bool {
        self.framed.is_empty()
    }

    /// Register a rigid body under `frame`, using its **current root-frame coordinates** as the starting point (the body does not jump).
    ///
    /// Rejected cases (all of them "would silently compute the wrong thing", not style issues):
    /// - `frame` does not exist -> [`FrameError::UnknownFrame`];
    /// - the root-frame coordinates are not finite -> [`FrameError::NonFiniteOrigin`];
    /// - an ancestor frame is also rotating -> [`FrameError::NestedRotationNotSupported`].
    ///
    /// # When this entrance **cannot** be used
    ///
    /// It derives the in-frame coordinates from "root-frame coordinates − frame origin", and when the root frame has already lost
    /// significant bits that step yields the **wrong value**: a body in a planet frame at `1e26 m`, `7e6 m` from the frame origin, gives
    /// `1e26 + 7e6 == 1e26` (the ulp at that magnitude is `2.2e10 m`), so the subtraction gives 0.
    ///
    /// In other words: **deriving in-frame coordinates from root-frame coordinates is only valid if the root-frame coordinates could hold them in the first place.**
    /// When they cannot (which is exactly why frame scopes exist), use [`Self::assign_local`] to supply the in-frame coordinates directly.
    pub fn assign(
        &mut self,
        handle: RigidBodyHandle,
        frame: FrameId,
        root_position: Vector,
        velocity: Vector,
    ) -> Result<FrameLocalState, FrameError> {
        if !root_position.x.is_finite()
            || !root_position.y.is_finite()
            || !root_position.z.is_finite()
        {
            return Err(FrameError::NonFiniteOrigin);
        }
        // Single-level rotation check: with a rotating ancestor there is no usable fictitious-force formula.
        let omega = self.graph.check_single_level_rotation(frame)?;
        let local = self
            .graph
            .position_from_root(frame, Position::from_vector(root_position))?;
        self.register(handle, Anchored::new(frame, local), velocity, omega)
    }

    /// Register a rigid body under `frame`, **supplying the in-frame coordinates directly** (not derived from root-frame coordinates).
    ///
    /// This is the correct entrance for multi-scale scenes: in-frame coordinates are small and always fit; root-frame coordinates are only a cached
    /// view, and deriving from them loses bits (see the notes on [`Self::assign`]).
    ///
    /// `velocity` is the **in-frame** velocity (different from the root-frame velocity in a rotating frame). The rejected cases are the same as
    /// for [`Self::assign`].
    pub fn assign_local(
        &mut self,
        handle: RigidBodyHandle,
        frame: FrameId,
        local: Position,
        velocity: Vector,
    ) -> Result<FrameLocalState, FrameError> {
        if !velocity.x.is_finite() || !velocity.y.is_finite() || !velocity.z.is_finite() {
            return Err(FrameError::NonFiniteOrigin);
        }
        let omega = self.graph.check_single_level_rotation(frame)?;
        self.register(handle, Anchored::new(frame, local), velocity, omega)
    }

    /// [`Self::assign_local`] with the frame glued to the coordinate it describes.
    ///
    /// It delegates instead of re-deriving, so the rejections are the same by construction
    /// (unknown frame, non-finite velocity or coordinate, nested rotation) and so are the bits.
    pub fn assign_anchored(
        &mut self,
        handle: RigidBodyHandle,
        at: Anchored,
        velocity: Vector,
    ) -> Result<FrameLocalState, FrameError> {
        self.assign_local(handle, at.frame(), at.local(), velocity)
    }

    /// The single write path for an in-frame state: validation plus slot bookkeeping.
    ///
    /// Takes the frame and its coordinate as one [`Anchored`] because the two are only meaningful
    /// together - a bare `(FrameId, Position)` pair is exactly the shape that lets a coordinate
    /// expressed in one frame be stored under another.
    fn register(
        &mut self,
        handle: RigidBodyHandle,
        at: Anchored,
        velocity: Vector,
        _omega: Vector,
    ) -> Result<FrameLocalState, FrameError> {
        if self.graph.frozen(at.frame()) || self.in_frozen_frame(handle) {
            return Err(FrameError::UnknownFrame);
        }
        if !at.local().is_finite()
            || !velocity.x.is_finite()
            || !velocity.y.is_finite()
            || !velocity.z.is_finite()
        {
            return Err(FrameError::NonFiniteOrigin);
        }
        let state = FrameLocalState::from_anchored(at, velocity);
        let idx = handle.into_raw_parts().0 as usize;
        if idx >= self.states.len() {
            self.states.resize(idx + 1, None);
        }
        if self.states[idx].is_none() {
            self.framed.push(handle);
        }
        self.states[idx] = Some(state);
        Ok(state)
    }

    /// Convert a frame's parent-basis angular velocity into its local basis.
    ///
    /// Identity rotations and zero angular velocity return the stored vector
    /// unchanged, preserving the existing rotation-free path bit for bit.
    pub(crate) fn local_angular_velocity(&self, frame: FrameId) -> Vector {
        self.graph
            .frame(frame)
            .map(|f| {
                let omega = f.angular_velocity();
                let rotation = f.rotation();
                if omega == Vector::ZERO || rotation == Rotation::IDENTITY {
                    omega
                } else {
                    rotation.inverse() * omega
                }
            })
            .unwrap_or(Vector::ZERO)
    }

    /// The angular velocity of a body's frame in **local coordinates**; zero when it has no frame.
    pub fn angular_velocity_of(&self, handle: RigidBodyHandle) -> Vector {
        let Some(state) = self.state(handle) else {
            return Vector::ZERO;
        };
        self.local_angular_velocity(state.frame())
    }

    /// The **fictitious-force acceleration** of an in-frame body (Coriolis + centrifugal), added by the integrator after the force laws.
    ///
    /// A non-rotating frame returns [`Vector::ZERO`], so the caller needs no branch.
    pub fn inertial_acceleration(&self, state: FrameLocalState) -> Vector {
        let omega = self.local_angular_velocity(state.frame());
        rotational_inertial_acceleration(omega, state.position().to_vector(), state.velocity)
    }

    /// Rebase a velocity through the nearest common ancestor of the two endpoint
    /// parent bases. The three source terms stay separate until every one has
    /// reached the target basis:
    ///
    /// - local velocity starts in the source frame and first crosses `R_source`;
    /// - angular transport is `omega × (R_source * r)`, already in source-parent
    ///   coordinates because `omega` is parent-basis;
    /// - origin velocity is declared in that same source-parent basis.
    ///
    /// Only the source and target endpoint origin velocities are read. In
    /// particular, no ancestor origin velocity is accumulated while walking the
    /// rotation paths. Static ancestor rotations are ordinary basis changes;
    /// the existing spinning-ancestor admission checks remain at the callers.
    fn rebase_velocity(
        &self,
        source: FrameLocalState,
        target: Anchored,
    ) -> Result<Vector, FrameError> {
        if source.frame() == target.frame() {
            return Ok(source.velocity);
        }
        let rotate = |rotation: Rotation, vector: Vector| {
            if rotation == Rotation::IDENTITY {
                vector
            } else {
                rotation * vector
            }
        };

        let source_data = self
            .graph
            .frame(source.frame())
            .ok_or(FrameError::UnknownFrame)?;
        let target_data = self
            .graph
            .frame(target.frame())
            .ok_or(FrameError::UnknownFrame)?;
        let source_parent = source_data.parent();
        let target_parent = target_data.parent();
        // A root has no parent basis. Its own rotation is the final world-view
        // transform and is deliberately applied by `root_velocity`, not here.
        let source_basis = source_parent.unwrap_or(source.frame());
        let target_basis = target_parent.unwrap_or(target.frame());
        let nca = self
            .graph
            .nearest_common_ancestor(source_basis, target_basis)
            .ok_or(FrameError::DifferentRoot)?;

        let source_rotation = source_data.rotation();
        let (mut local, mut transport, mut origin) = if source_parent.is_some() {
            (
                rotate(source_rotation, source.velocity),
                source_data
                    .angular_velocity()
                    .cross(rotate(source_rotation, source.position().to_vector())),
                source_data.origin_velocity(),
            )
        } else {
            (source.velocity, Vector::ZERO, Vector::ZERO)
        };

        // Lift each term independently from its actual basis to the NCA.
        let mut current = source_basis;
        let mut hops = 0u32;
        while current != nca {
            let frame = self.graph.frame(current).ok_or(FrameError::UnknownFrame)?;
            current = frame.parent().ok_or(FrameError::DifferentRoot)?;
            hops += 1;
            if hops > crate::frames::MAX_FRAME_DEPTH {
                return Err(FrameError::DepthExceeded);
            }
            let rotation = frame.rotation();
            local = rotate(rotation, local);
            transport = rotate(rotation, transport);
            origin = rotate(rotation, origin);
        }

        // Lower in the exact reverse order. Do not add local velocity to angular
        // transport before these rotations: their original bases differ.
        let mut target_path = Vec::with_capacity(crate::frames::MAX_FRAME_DEPTH as usize);
        current = target_basis;
        hops = 0;
        while current != nca {
            let frame = self.graph.frame(current).ok_or(FrameError::UnknownFrame)?;
            target_path.push(frame.rotation());
            current = frame.parent().ok_or(FrameError::DifferentRoot)?;
            hops += 1;
            if hops > crate::frames::MAX_FRAME_DEPTH {
                return Err(FrameError::DepthExceeded);
            }
        }
        for rotation in target_path.into_iter().rev() {
            let inverse = rotation.inverse();
            local = rotate(inverse, local);
            transport = rotate(inverse, transport);
            origin = rotate(inverse, origin);
        }

        let (target_transport, target_origin) = if target_parent.is_some() {
            let target_rotation = target_data.rotation();
            let inverse = target_rotation.inverse();
            local = rotate(inverse, local);
            transport = rotate(inverse, transport);
            origin = rotate(inverse, origin);
            let radius = rotate(target_rotation, target.local().to_vector());
            (
                rotate(inverse, target_data.angular_velocity().cross(radius)),
                rotate(inverse, target_data.origin_velocity()),
            )
        } else {
            (Vector::ZERO, Vector::ZERO)
        };
        let velocity = (local + transport) + origin - target_transport - target_origin;
        if velocity.x.is_finite() && velocity.y.is_finite() && velocity.z.is_finite() {
            Ok(velocity)
        } else {
            Err(FrameError::NonFiniteOrigin)
        }
    }

    /// The velocity of an in-frame body in the **world/root view**:
    /// `v_parent = R * v_frame + ω×(R*r_frame) + v_origin`, composed through
    /// the NCA and finally rotated by the root frame's own orientation.
    ///
    /// `v_origin` is the translational velocity **this frame itself** declares for its origin, relative
    /// to its parent ([`crate::frames::Frame::origin_velocity`]). It is caller-declared and defaults to
    /// zero; it is not inferred from the origin and it is **not** summed along the ancestor chain.
    /// For non-identity `R`, the local velocity is `R*v_frame` and the angular
    /// transport is `ω×(R*r_frame)`, with `ω` in the parent basis. Only for an
    /// identity rotation is the default-origin formula bit-identical to
    /// `v_frame + ω×r_frame`.
    ///
    /// Writing back `translation` does not need it (a pose only needs a position), but arena read-back and host queries have to
    /// see the root-frame velocity, otherwise the illusion of "moving in the frame, still in the world" spreads into diagnostics.
    pub fn root_velocity(&self, state: FrameLocalState) -> Vector {
        let result: Result<Vector, FrameError> = (|| {
            let root = self.graph.root_of(state.frame())?;
            let root_position = self
                .graph
                .position_in(root, state.position(), state.frame())?;
            let velocity = self.rebase_velocity(state, Anchored::new(root, root_position))?;
            let rotation = self
                .graph
                .frame(root)
                .ok_or(FrameError::UnknownFrame)?
                .rotation();
            Ok(if rotation == Rotation::IDENTITY {
                velocity
            } else {
                rotation * velocity
            })
        })();
        result.unwrap_or(Vector::new(f64::NAN, f64::NAN, f64::NAN))
    }

    /// Convert a world/root-view velocity into this state's local basis.
    ///
    /// This is the exact reverse operation order of [`Self::root_velocity`]:
    /// undo the root orientation first, then run the same NCA rebase into the
    /// target frame at its existing local position.
    pub(crate) fn velocity_from_root(
        &self,
        state: FrameLocalState,
        velocity: Vector,
    ) -> Result<Vector, FrameError> {
        let root = self.graph.root_of(state.frame())?;
        let root_position = self
            .graph
            .position_in(root, state.position(), state.frame())?;
        let rotation = self
            .graph
            .frame(root)
            .ok_or(FrameError::UnknownFrame)?
            .rotation();
        let root_velocity = if rotation == Rotation::IDENTITY {
            velocity
        } else {
            rotation.inverse() * velocity
        };
        let root_state =
            FrameLocalState::from_anchored(Anchored::new(root, root_position), root_velocity);
        self.rebase_velocity(root_state, state.anchored())
    }

    /// Whether this body's authoritative frame is frozen by domain lifecycle.
    pub(crate) fn is_frozen(&self, handle: RigidBodyHandle) -> bool {
        self.in_frozen_frame(handle)
    }

    fn in_frozen_frame(&self, handle: RigidBodyHandle) -> bool {
        self.state(handle)
            .is_some_and(|st| self.graph.frozen(st.frame()))
    }

    /// Update the in-frame position of an active body. Unloaded domains are read-only.
    ///
    /// The frame is deliberately **not** settable here: it is half of the same [`Anchored`], so a
    /// caller that wants to move a body to another frame must go through [`Self::reparent`], which
    /// converts the coordinate and rebases the velocity. Assigning a coordinate while keeping the
    /// tag is the only thing this can express.
    pub fn set_local_position(&mut self, handle: RigidBodyHandle, position: Position) {
        if self.in_frozen_frame(handle) {
            return;
        }
        let idx = handle.into_raw_parts().0 as usize;
        if let Some(Some(state)) = self.states.get_mut(idx) {
            *state = FrameLocalState::from_anchored(
                Anchored::new(state.frame(), position),
                state.velocity,
            );
        }
    }

    /// [`Self::set_local_position`] with the coordinate carrying its frame tag.
    ///
    /// When `at` names a different frame than the body currently has, this still writes only the
    /// coordinate and leaves the frame alone: re-tagging a body is [`Self::reparent`], which also
    /// converts the coordinate and rebases the velocity. Silently adopting `at`'s frame here would
    /// store a coordinate that was never converted, so the extra argument is a tag, not an order.
    pub fn set_local_position_at(&mut self, handle: RigidBodyHandle, at: Anchored) {
        self.set_local_position(handle, at.local());
    }

    /// Update the velocity of an active in-frame body. Unloaded domains are read-only.
    pub fn set_velocity(&mut self, handle: RigidBodyHandle, velocity: Vector) {
        if self.in_frozen_frame(handle) {
            return;
        }
        let idx = handle.into_raw_parts().0 as usize;
        if let Some(Some(state)) = self.states.get_mut(idx) {
            state.velocity = velocity;
        }
    }

    /// **Re-parent across frames** (comet capture / escape, ).
    ///
    /// Move an in-frame body's authoritative state from `old_frame` to `new_frame`, converting the coordinates through the **nearest common
    /// ancestor** and rebasing the velocity through the fictitious-force relation:
    ///
    /// ```text
    /// v_parent_old = R_old*v_old + ω_old×(R_old*r_old) + v_origin_old
    /// v_new        = R_new⁻¹*v_parent_new − R_new⁻¹*(ω_new×(R_new*r_new) + v_origin_new)
    /// ```
    ///
    /// `v_origin` is the translational velocity **that frame itself** declares for its origin
    /// ([`crate::frames::Frame::origin_velocity`]), relative to its own parent. It is caller-declared
    /// and defaults to zero; it is not inferred from an orbit, and it is **not** summed along the
    /// ancestor chain. Each endpoint's `ω` is expressed in its parent basis. The
    /// cross-product terms are the transport velocity of a point fixed in a
    /// rotating frame. This rebasing keeps the same inertial velocity, merely described in another
    /// coordinate system. When neither frame rotates and both origin velocities stay at the default
    /// zero, it degenerates into a pure position conversion and the velocity is bit-identical.
    ///
    /// # Why the NCA is mandatory
    ///
    /// When a comet is captured by a planet out of a star system (`1e16 m` scale), the old coordinates are small in the star system and the new ones
    /// are small in the planet system too, but **the `1.5e11 m` difference in between** can only be computed in the planet-star common
    /// ancestor. Going around the root would put both sides at `1e26`, where the `1.6e10 m` ulp turns the post-capture
    /// orbit into noise.
    ///
    /// # Rejected cases
    ///
    /// The body has no frame (`handle` has no authoritative state), the old and new frames have different roots, or the new frame has a nested rotation.
    /// Any failure **changes no state at all** - a failed capture beats capturing into the wrong position.
    ///
    pub fn reparent(
        &mut self,
        handle: RigidBodyHandle,
        new_frame: FrameId,
    ) -> Result<FrameLocalState, FrameError> {
        let old = self.state(handle).ok_or(FrameError::UnknownFrame)?;
        if self.graph.frozen(old.frame()) || self.graph.frozen(new_frame) {
            return Err(FrameError::UnknownFrame);
        }
        if old.frame() == new_frame {
            return Ok(old);
        }
        // The nested-rotation check comes first: when it fails, no partial write has happened.
        self.graph.check_single_level_rotation(new_frame)?;

        // Position: NCA conversion (shortest path, least rounding).
        let new_position = self
            .graph
            .position_in(new_frame, old.position(), old.frame())?;

        // Velocity follows the graph's NCA discipline, with basis-aware
        // local, angular-transport and endpoint-origin terms.
        let new_velocity = self.rebase_velocity(old, Anchored::new(new_frame, new_position))?;
        if !new_position.is_finite()
            || !new_velocity.x.is_finite()
            || !new_velocity.y.is_finite()
            || !new_velocity.z.is_finite()
        {
            return Err(FrameError::NonFiniteOrigin);
        }

        let state =
            FrameLocalState::from_anchored(Anchored::new(new_frame, new_position), new_velocity);
        let idx = handle.into_raw_parts().0 as usize;
        if idx < self.states.len() {
            self.states[idx] = Some(state);
        }
        Ok(state)
    }

    /// Remove a body's frame scope (back to the old root-frame path). Returns the state that was removed.
    pub fn detach(&mut self, handle: RigidBodyHandle) -> Option<FrameLocalState> {
        if self.in_frozen_frame(handle) {
            return None;
        }
        let idx = handle.into_raw_parts().0 as usize;
        let prev = self.states.get_mut(idx)?.take()?;
        self.framed.retain(|h| *h != handle);
        Some(prev)
    }

    /// Forget a body (called when a rigid body is removed, so a reused slot cannot pass an old frame off as a new one).
    ///
    /// The same root cause as the arithmetic problem of `packed u64` handles (the lesson): rapier's
    /// `Arena::remove` leaves a tombstone and reuses the slot number, so without clearing it you read in-frame state belonging to an
    /// **old body**.
    pub fn forget(&mut self, handle: RigidBodyHandle) {
        let idx = handle.into_raw_parts().0 as usize;
        if let Some(slot) = self.states.get_mut(idx) {
            *slot = None;
        }
        // The class has the same slot-reuse hazard as the state: a new body in a reused slot
        // must not inherit "you are a planet of that system".
        if let Some(slot) = self.classes.get_mut(idx) {
            *slot = None;
        }
        self.framed.retain(|h| *h != handle);
    }

    /// In-frame coordinates -> root-frame coordinates (the cached view).
    pub fn root_position(
        &self,
        handle: RigidBodyHandle,
        state: FrameLocalState,
    ) -> Result<Position, FrameError> {
        let _ = handle;
        self.root_position_of(state.anchored())
    }

    /// [`Self::root_position`] for a caller that holds no handle to pass along (a probe, a
    /// celestial source, a candidate position): same arithmetic, one argument.
    ///
    /// It cannot delegate to [`Self::root_position`] directly, because that entrance needs a
    /// `RigidBodyHandle` it immediately discards; both entrances delegate to the same private
    /// function instead, so the result is identical by construction rather than by copy.
    pub fn root_position_at(&self, at: Anchored) -> Result<Position, FrameError> {
        self.root_position_of(at)
    }

    /// The one implementation behind [`Self::root_position`] and [`Self::root_position_at`].
    ///
    /// It takes an [`Anchored`] rather than a `(frame, position)` pair so that the frame the
    /// coordinate is lifted out of cannot be a different frame than the one it is read in.
    fn root_position_of(&self, at: Anchored) -> Result<Position, FrameError> {
        self.graph.position_in_root(at.frame(), at.local())
    }

    /// Displacement between two in-frame bodies, computed in their **nearest common ancestor** (pointing from `b` to `a`).
    ///
    /// This is the only correct entrance for cross-frame gravity: subtracting the two root-frame coordinates directly mixes two coordinate systems.
    pub fn separation(
        &self,
        a: RigidBodyHandle,
        b: RigidBodyHandle,
    ) -> Option<Result<Offset, FrameError>> {
        let sa = self.state(a)?;
        let sb = self.state(b)?;
        Some(self.separation_of(sa.anchored(), sb.anchored()))
    }

    /// [`Self::separation`] for callers that already hold coordinates instead of handles (force
    /// probes, candidate sources).
    ///
    /// The handle-based form now feeds this one, so there is a single computation of "displacement
    /// in the nearest common ancestor" and the two entrances cannot disagree.
    pub fn separation_of(&self, a: Anchored, b: Anchored) -> Result<Offset, FrameError> {
        // The graph already has the tag-carrying form, so this goes through it instead of
        // unpacking the pair again: one implementation, one place to read.
        self.graph.separation_of(a, b)
    }

    /// Displacement from an in-frame body to "a root-frame coordinate point", computed in the **nearest common ancestor**.
    ///
    /// Used to convert celestial / n-body sources given in root coordinates into an in-frame body's coordinate system (when the source itself
    /// carries no frame, its root-frame coordinates are just `position`).
    ///
    /// # Why the point is tagged and handed to the graph instead of being subtracted at the root
    ///
    /// The point arrives in root coordinates, so it is tagged with the tree's root and passed to
    /// [`FrameGraph::separation_of`] - the single implementation of "displacement between two tagged coordinates".
    /// Two consequences, both deliberate:
    ///
    /// - when the body already lives in the root frame (the common case: a source without a frame) that call
    ///   short-circuits to one subtraction, bit-identical to [`CelestialSource::offset_to`](crate::gravity::CelestialSource::offset_to);
    /// - when it does not, the graph lifts the body's coordinate to the common ancestor (which, for a root point, is that
    ///   root) **and applies its resolvability gate**. A pair the chain cannot resolve comes back as
    ///   [`FrameError::PrecisionExhausted`] instead of a plausible number.
    ///
    /// The gate is the entire point of this shape. The previous version lifted the body to the root by hand and
    /// subtracted there with no gate: at `1e21 m` one ulp is `1.2e5 m`, so a body `3 m` from its frame origin was
    /// lifted onto the frame origin and the displacement came back as exactly `0 m` - a well-formed zero that a force
    /// law turns into zero gravity, with nothing reporting anything.
    ///
    /// A non-finite root coordinate is rejected with [`FrameError::NonFiniteOrigin`] at the entrance:
    /// `separation_of` only notices it when a conversion actually runs, and the same-frame shortcut runs none.
    pub fn offset_to_root_point(
        &self,
        handle: RigidBodyHandle,
        root_point: Vector,
    ) -> Option<Result<Offset, FrameError>> {
        let s = self.state(handle)?;
        let point = Position::from_vector(root_point);
        if !point.is_finite() {
            return Some(Err(FrameError::NonFiniteOrigin));
        }
        let root = match self.graph.root_of(s.frame()) {
            Ok(r) => r,
            Err(e) => return Some(Err(e)),
        };
        Some(
            self.graph
                .separation_of(s.anchored(), Anchored::new(root, point)),
        )
    }

    /// Collision groups for an in-frame body: **one group per frame, interacting only within the same frame**.
    ///
    /// Returning `None` means the body has no frame (the caller should leave the existing groups alone). The bit
    /// **position** is `1 + frame.index()` (bits 1..=31), **deliberately avoiding bit 0**: rapier's `Group::GROUP_1`
    /// (bit 0) is the default membership of bodies without a frame, and taking it would let "frame-less body <->
    /// frame 0 body" accidentally pass the two-way test (the frame-less filter is `ALL`), leaving a back door for
    /// cross-frame contacts.
    ///
    /// # 31 frames, and what happens to the 32nd
    ///
    /// `Group` is `u32` in rapier (32 bits, `GROUP_1`..`GROUP_32`), so with bit 0 reserved for frame-less bodies only
    /// **31 distinct frame groups** exist - there is no 64-bit variant to switch to without replacing the solver's
    /// interaction filter wholesale. The old mapping (`1 + index % 31`) folded every 31st frame onto the same bit, so
    /// frame 0 and frame 31 satisfied each other's two-way test and could contact across frames **silently**, which is
    /// precisely what this gate exists to prevent.
    ///
    /// Now the mapping is injective over `0..=30` and frames with a higher index get
    /// [`InteractionGroups::none()`]: they contact nothing at all, not even bodies of their own frame. That is a
    /// visible, fail-closed degradation (a frame that cannot be told apart is not allowed to touch anything) instead
    /// of a silent cross-frame contact. Raising the limit needs a different design - a per-collider side table or
    /// per-pair filtering - not a wider number; cosmos creates no colliders today, so no scene is affected yet.
    ///
    /// The rule is **stricter** than [`FrameGraph::can_interact`]: the level gate allows ancestor/descendant frames to
    /// interact (far-field gravity needs that), but solver contacts only make sense within one frame - a cross-frame contact would need a
    /// coordinate transform at the moment of contact, and rapier's contact solver cannot do that.
    pub fn collision_groups_for(&self, handle: RigidBodyHandle) -> Option<InteractionGroups> {
        let s = self.state(handle)?;
        Some(match Self::frame_group_bit(s.frame()) {
            Some(bits) => {
                let group = Group::from_bits_truncate(bits);
                InteractionGroups::new(group, group, InteractionTestMode::And)
            }
            // Fail closed: this frame's index does not fit a distinct bit, so it must not share one.
            None => InteractionGroups::none(),
        })
    }

    /// Collision-group bit for a frame: `1 << (1 + index)`, i.e. bits 1..=31, avoiding a clash with the frame-less
    /// default group in bit 0.
    ///
    /// `None` means "no distinct bit is left": with 32 bits in a `Group` and bit 0 reserved, only frame indices
    /// `0..=30` can be represented. The caller turns that into a fail-closed group rather than folding the frame onto
    /// a bit that already belongs to another frame.
    fn frame_group_bit(frame: FrameId) -> Option<u32> {
        // `1 + index` is the bit position; it has to stay in 1..=31 so that `1 << position` lands in bits 1..=31.
        frame
            .index()
            .checked_add(1)
            .filter(|bit| *bit < 32)
            .map(|bit| 1u32 << bit)
    }
}
