//! Body-center BVH, independent of collider presence and broad-phase freshness.
use rapier3d::geometry::Aabb;
use rapier3d::parry::bounding_volume::BoundingVolume;
use rapier3d::parry::partitioning::{Bvh, BvhBuildStrategy};
use rapier3d::prelude::{ColliderSet, RigidBody, RigidBodyHandle, RigidBodySet, Vector};

/// One cached body entry.
///
/// `spin` (the angular velocity magnitude) and `shape_radius` are stored
/// separately, so the cheap pose fields can be compared before any collider AABB
/// is computed: the velocity bound the swept AABB uses is only
/// `spin + shape_radius`, which is exactly what the single `w` of the old tuple
/// carried.
#[derive(Clone, Copy, PartialEq)]
struct BodyEntry {
    handle: RigidBodyHandle,
    p: Vector,
    v: Vector,
    spin: f64,
    shape_radius: f64,
}

impl BodyEntry {
    /// Velocity bound of the swept AABB: angular speed plus the body-wide
    /// collider radius.
    fn w(&self) -> f64 {
        self.spin + self.shape_radius
    }

    /// The AABB the BVH stores for this entry: the segment `p ..= p + v*dt`
    /// padded by `w*dt`.
    fn aabb(&self, dt: f64) -> Aabb {
        let next = self.p + self.v * dt;
        let pad = self.w() * dt;
        Aabb::new(
            self.p.min(next) - Vector::splat(pad),
            self.p.max(next) + Vector::splat(pad),
        )
    }
}

/// Largest half-extent length among the body's attached colliders, `0.0` for a
/// collider-less body.
///
/// This is the only per-body work that needs collider geometry
/// (`compute_aabb`), so it is called only when the decision to (re)build an
/// entry was already made.
fn shape_radius(body: &RigidBody, colliders: &ColliderSet) -> f64 {
    body.colliders()
        .iter()
        .filter_map(|h| colliders.get(*h))
        .map(|c| c.compute_aabb().half_extents().length())
        .fold(0.0, f64::max)
}

pub(crate) struct BodySpatialIndex {
    bvh: Bvh,
    entries: Vec<Option<BodyEntry>>,
    cursor: usize,
}

impl BodySpatialIndex {
    pub fn new(bodies: &RigidBodySet, colliders: &ColliderSet) -> Self {
        let mut entries = Vec::new();
        for (handle, body) in bodies.iter() {
            if body.is_dynamic() && body.translation().is_finite() {
                let index = handle.into_raw_parts().0 as usize;
                entries.resize(entries.len().max(index + 1), None);
                entries[index] = Some(BodyEntry {
                    handle,
                    p: body.translation(),
                    v: body.linvel(),
                    spin: body.angvel().length(),
                    shape_radius: shape_radius(body, colliders),
                });
            }
        }
        let bvh = Bvh::from_iter(
            BvhBuildStrategy::default(),
            entries
                .iter()
                .enumerate()
                .filter_map(|(i, entry)| entry.map(|entry| (i, entry.aabb(1.0 / 60.0)))),
        );
        Self {
            bvh,
            entries,
            cursor: bodies.spatial_changes().len(),
        }
    }

    pub fn update(
        &mut self,
        handle: RigidBodyHandle,
        body: &RigidBody,
        colliders: &ColliderSet,
        dt: f64,
    ) {
        self.update_inner(handle, body, colliders, dt, false);
    }

    /// [`Self::update`] from the change journal: the body is known to have been
    /// touched, so the collider geometry is always re-read.
    ///
    /// The cheap "pose unchanged" skip of the per-step sweep must not apply
    /// here: attaching/detaching a collider or editing its local pose/shape
    /// journals the parent body without moving it, and the body-wide collider
    /// radius is exactly what changed. Every collider edit in the engine
    /// resolves the parent through a journaling accessor, so a body whose
    /// colliders changed is always seen by this path (or by an earlier journal
    /// increment) before the sweep can skip it.
    fn update_journaled(
        &mut self,
        handle: RigidBodyHandle,
        body: &RigidBody,
        colliders: &ColliderSet,
        dt: f64,
    ) {
        self.update_inner(handle, body, colliders, dt, true);
    }

    fn update_inner(
        &mut self,
        handle: RigidBodyHandle,
        body: &RigidBody,
        colliders: &ColliderSet,
        dt: f64,
        journaled: bool,
    ) {
        let index = handle.into_raw_parts().0 as usize;
        // s218: only a dynamic body with a finite pose belongs in the index, and
        // that decision needs no collider geometry. A static/kinematic body used
        // to pay one `compute_aabb` per attached collider every step only to
        // have the value thrown away here.
        if !body.is_dynamic() || !body.translation().is_finite() {
            if let Some(entry) = self.entries.get_mut(index)
                && entry.take().is_some()
            {
                self.bvh.remove(index as u32);
            }
            return;
        }
        let p = body.translation();
        let v = body.linvel();
        let spin = body.angvel().length();
        // s218: the "pose unchanged" fast path of the per-step sweep. A body
        // that is not in the change journal cannot have had a collider edit
        // since its entry was last written (see `update_journaled`), so when
        // pose, velocity and spin all match the cached entry there is nothing
        // left for the entry to change and no collider AABB is recomputed.
        if !journaled
            && let Some(entry) = self.entries.get(index).copied().flatten()
            && entry.handle == handle
            && entry.p == p
            && entry.v == v
            && entry.spin == spin
        {
            return;
        }
        let value = BodyEntry {
            handle,
            p,
            v,
            spin,
            shape_radius: shape_radius(body, colliders),
        };
        if index >= self.entries.len() {
            self.entries.resize(index + 1, None);
        }
        if self.entries[index] == Some(value) {
            return;
        }
        self.bvh.insert(value.aabb(dt), index as u32);
        self.entries[index] = Some(value);
    }

    #[allow(dead_code)]
    pub fn update_snapshot(
        &mut self,
        handle: RigidBodyHandle,
        body: &RigidBody,
        colliders: &ColliderSet,
        dt: f64,
    ) {
        let shape_radius = shape_radius(body, colliders);
        self.update_values(
            handle,
            body.translation(),
            body.linvel(),
            body.angvel().length(),
            shape_radius,
            dt,
            handle.into_raw_parts().0 as usize,
        );
    }

    fn update_values(
        &mut self,
        handle: RigidBodyHandle,
        p: Vector,
        v: Vector,
        spin: f64,
        shape_radius: f64,
        dt: f64,
        index: usize,
    ) {
        if index >= self.entries.len() {
            self.entries.resize(index + 1, None);
        }
        let value = BodyEntry {
            handle,
            p,
            v,
            spin,
            shape_radius,
        };
        if self.entries[index] != Some(value) {
            self.bvh.insert(value.aabb(dt), index as u32);
            self.entries[index] = Some(value);
        }
    }

    pub fn sync(&mut self, bodies: &RigidBodySet, colliders: &ColliderSet, dt: f64) {
        for &index in &bodies.spatial_changes()[self.cursor..] {
            // Resolve the latest generation, including remove/reinsert before query.
            if let Some((body, handle)) = bodies.get_unknown_gen(index) {
                self.update_journaled(handle, body, colliders, dt);
            } else if let Some(entry) = self.entries.get_mut(index as usize)
                && entry.take().is_some()
            {
                self.bvh.remove(index);
            }
        }
        self.cursor = bodies.spatial_changes().len();
    }

    pub fn journal_cleared(&mut self) {
        self.cursor = 0;
    }

    pub fn query(&self, center: Vector, radius: f64, dt: f64) -> Vec<RigidBodyHandle> {
        let ext = Vector::splat(radius);
        let bounds = Aabb::new(center - ext, center + ext);
        self.bvh
            .leaves(|node| node.aabb().intersects(&bounds))
            .filter_map(|index| self.entries[index as usize])
            .filter(|entry| {
                segment_distance_squared(entry.p, entry.p + entry.v * dt, center)
                    <= (radius + entry.w() * dt).powi(2)
            })
            .map(|entry| entry.handle)
            .collect()
    }
}

fn segment_distance_squared(start: Vector, end: Vector, point: Vector) -> f64 {
    let delta = end - start;
    let denom = delta.length_squared();
    if denom <= f64::EPSILON {
        return (point - start).length_squared();
    }
    let t = ((point - start).dot(delta) / denom).clamp(0.0, 1.0);
    (point - (start + delta * t)).length_squared()
}
