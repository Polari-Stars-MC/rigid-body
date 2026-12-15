//! **Load / unload / state caching** for domains ( §5).
//!
//! A domain is one block of the universe, and the universe is infinite in theory: a host cannot and need not hold every domain in
//! memory and in the arena at the same time. So domains have a lifecycle:
//!
//! ```text
//!   register ──► loaded ──unload──► unloaded (the state goes into the cache, the bodies are frozen)
//!                  ▲                    │
//!                  └────── load ────────┘
//! ```
//!
//! # What the "cache" actually caches
//!
//! It caches the **authoritative state**: `origin / rotation /
//! angular_velocity` of every frame in the domain, plus the **in-frame coordinates and velocities** of every framed body in it. Restoring must write back
//! exactly those, not root-frame coordinates - root-frame coordinates are only a cached view and start losing bits once the chain is deep.
//!
//! # Why unloading must **freeze**
//!
//! If the state were only copied into the cache without freezing, the bodies would keep integrating while unloaded and the cache would be stale at once; the next
//! `load` would **drag it back to an older instant** - a silent "time reversal", far more dangerous than not caching at all.
//!
//! So unloading turns the domain's dynamic bodies into `Fixed` and loading restores the original body type. That way "unloading" means
//! "freeze + archive", and the semantics are closed.
//!
//! # What this module does **not** do
//!
//! It frees no memory (the slots for frames and bodies are kept, their contents are merely frozen or cached). Real release requires the host to drop
//! the whole world; domain granularity only guarantees that "an inactive domain costs no arena bandwidth", not that it "costs no process memory".
//!

use crate::domain::DomainIndex;
use crate::frames::FrameId;
use crate::offset::{Offset, Position};
use rapier3d::prelude::{RigidBodyHandle, RigidBodyType, Rotation, Vector};

/// The **authoritative state** stored when a domain is unloaded.
///
/// `PartialEq` exists for the archive layer: an archive read back has to equal the in-memory cache field by field before one can speak of
/// "what goes in comes out as the same state".
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DomainCache {
    /// Per frame in the domain: `(frame, origin, orientation, angular velocity)`.
    pub frames: Vec<(FrameId, Offset, Rotation, Vector)>,
    /// Per framed body in the domain: `(handle, in-frame coordinates, velocity, body type before unloading)`.
    ///
    /// The body type has to be stored: unloading changes it to `Fixed` to freeze the body, and loading must restore the **original** type, otherwise a body
    /// that was genuinely at rest would go from `Fixed` to `Dynamic` after a reload and start falling out of nowhere.
    /// The tuple is (handle, in-frame coordinates, linear velocity, angular velocity, body type).
    ///
    /// **The angular velocity has to be there**: on unload, set_body_type(Fixed) makes Rapier zero the
    /// vels wholesale (linear and angular together). If only the linear velocity were stored, one
    /// unload -> load cycle would zero the spin forever - and the spin angular velocity is, outside the orbit, the quantity most easily overlooked
    /// and most easily amplified by a torque. Nor can the linear velocity be expected to be rebuilt later: a body without a frame has no
    /// code path that would recompute it.
    pub bodies: Vec<(RigidBodyHandle, Position, Vector, Vector, RigidBodyType)>,
}

/// One registered domain.
#[derive(Clone, Debug)]
pub struct DomainSlot {
    /// The domain's frame (the one at `FrameLevel::Domain` in the frame graph).
    pub frame: FrameId,
    /// Lattice index.
    pub index: DomainIndex,
    /// Edge-length exponent.
    pub edge_exp: u32,
    /// `None` = loaded (the state lives in the simulation); `Some` = unloaded (the state lives in this cache).
    pub cache: Option<DomainCache>,
}

impl DomainSlot {
    /// Whether it is loaded.
    #[inline]
    pub fn is_loaded(&self) -> bool {
        self.cache.is_none()
    }
}

/// Domain registry: which domains exist, whether each of them is loaded, and where the state lives while unloaded.
///
/// Handles are allocated by index and never removed - the same reason as for [`crate::frames::FrameGraph`]: removing and re-creating would let
/// an old record in the cache impersonate a new domain.
#[derive(Clone, Debug, Default)]
pub struct DomainRegistry {
    slots: Vec<DomainSlot>,
}

impl DomainRegistry {
    /// An empty registry.
    pub fn new() -> Self {
        Self { slots: Vec::new() }
    }

    /// Register a domain. Registering the same frame twice returns `false` (idempotent, an existing cache is not overwritten).
    pub fn register(&mut self, frame: FrameId, index: DomainIndex, edge_exp: u32) -> bool {
        if self.slot(frame).is_some() {
            return false;
        }
        self.slots.push(DomainSlot {
            frame,
            index,
            edge_exp,
            cache: None,
        });
        true
    }

    /// Number of registered domains.
    pub fn len(&self) -> usize {
        self.slots.len()
    }

    /// Whether no domain is registered at all.
    pub fn is_empty(&self) -> bool {
        self.slots.is_empty()
    }

    /// Look up by frame.
    pub fn slot(&self, frame: FrameId) -> Option<&DomainSlot> {
        self.slots.iter().find(|s| s.frame == frame)
    }

    pub(crate) fn entries(&self) -> impl Iterator<Item = &DomainSlot> {
        self.slots.iter()
    }

    /// Locate by frame (mutable).
    pub fn slot_mut(&mut self, frame: FrameId) -> Option<&mut DomainSlot> {
        self.slots.iter_mut().find(|s| s.frame == frame)
    }

    /// Whether that domain is loaded; `None` = this frame was never registered.
    pub fn is_loaded(&self, frame: FrameId) -> Option<bool> {
        self.slot(frame).map(|s| s.is_loaded())
    }

    /// Drop one rigid body from **every** cached (unloaded) domain.
    ///
    /// A cache holds the frozen authoritative state of the bodies that lived in
    /// the domain when it was unloaded (see [`DomainCache::bodies`]). When such a
    /// body is removed from the world — the one path that can delete a body that
    /// is already frozen — its entry has to go too: `domain_load` writes each
    /// cached entry back into the frame scope and the body set, and Rapier hands
    /// the removed body's slot number to the next inserted body, so a leftover
    /// entry would resurrect the removed body's position, velocity and body type
    /// inside a different body with no error anywhere.
    ///
    /// A no-op when the handle is cached nowhere.
    pub fn forget_body(&mut self, handle: RigidBodyHandle) {
        for slot in &mut self.slots {
            if let Some(cache) = slot.cache.as_mut() {
                cache.bodies.retain(|(cached, ..)| *cached != handle);
            }
        }
    }

    /// Number of loaded domains (the host uses it to decide its "active domain budget").
    pub fn loaded_count(&self) -> usize {
        self.slots.iter().filter(|s| s.is_loaded()).count()
    }

    /// Number of unloaded domains.
    pub fn unloaded_count(&self) -> usize {
        self.slots.iter().filter(|s| !s.is_loaded()).count()
    }

    /// List of registered domain frames (in registration order).
    ///
    /// The world snapshot needs it: the registry state is itself part of the **world state** - if it is not rebuilt after a cold start,
    /// bodies inside unloaded domains stay at Fixed forever (the snapshot stores the frozen body type) and there is no
    /// error at all. See  §7.
    pub fn frames(&self) -> impl Iterator<Item = FrameId> + '_ {
        self.slots.iter().map(|s| s.frame)
    }

    /// Whether this domain frame is an **unloaded** domain (for the arena hot path to decide "upload this body or not").
    ///
    /// `None` (not registered) is treated as "loaded": an unregistered frame should not vanish from the host's view just because the registry
    /// lacks an entry - that would be invisible data loss.
    #[inline]
    pub fn is_unloaded(&self, frame: FrameId) -> bool {
        matches!(self.slot(frame), Some(s) if !s.is_loaded())
    }
}
