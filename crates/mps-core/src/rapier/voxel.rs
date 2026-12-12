use crate::rapier::ffi::types::{world_mut, world_ref};

use std::slice;

use rayon::prelude::*;

use rapier3d::math::{Pose, Rotation, Vector};
use rapier3d::prelude::{ColliderBuilder, SharedShape};

use crate::rapier::error::{
    ERR_CAPACITY, ERR_INTERNAL, ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER,
    ERR_UNSUPPORTED, ffi_guard, set_error,
};
use crate::rapier::ffi::{
    AabbDesc, Bool, ColliderBuilderHandle, ColliderHandleRaw, Obb, QueryFilterDesc,
    RigidBodyHandleRaw, Vec3, VoxelBuildStats, VoxelColliderMode, VoxelColliderOptions,
    WorldHandle, quat_finite, quat_to_rapier, unpack_collider_handle, vec3_finite,
    voxel_collider_mode_from_raw,
};
use crate::rapier::registry::register_builder;

/// Maximum height allowed by a Minecraft dimension (4064 blocks = 254 sections).
/// The terrain voxel grid is 16 × world height × 16, so the cell cap follows the world
/// height instead of sticking to the old 256-block limit.
pub const MC_MAX_WORLD_HEIGHT: usize = 4064;
pub const MAX_VOXEL_CELLS: usize = 16 * MC_MAX_WORLD_HEIGHT * 16; // 1_040_384
/// Part-count cap for a compound collider: it scales with the world height too (the old 100k was sized for a 384-block world).
pub const MAX_COMPOUND_PARTS: usize = 1_000_000;
const MAX_SURFACE_VERTICES: usize = 1_000_000;
const MAX_SURFACE_TRIANGLES: usize = 500_000;

pub struct VoxelGrid<'a> {
    pub voxels: &'a [u8],
    pub size_x: usize,
    pub size_y: usize,
    pub size_z: usize,
    pub voxel_size_x: f64,
    pub voxel_size_y: f64,
    pub voxel_size_z: f64,
    pub origin: Vec3,
}

#[derive(Clone)]
pub(crate) struct OwnedVoxelGrid {
    voxels: Vec<u8>,
    size_x: usize,
    size_y: usize,
    size_z: usize,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
    origin: Vec3,
}

impl OwnedVoxelGrid {
    fn as_grid(&self) -> VoxelGrid<'_> {
        VoxelGrid {
            voxels: &self.voxels,
            size_x: self.size_x,
            size_y: self.size_y,
            size_z: self.size_z,
            voxel_size_x: self.voxel_size_x,
            voxel_size_y: self.voxel_size_y,
            voxel_size_z: self.voxel_size_z,
            origin: self.origin,
        }
    }

    /// Flip a single cell to `solid` (0 = empty, non-zero = solid) and return
    /// `true` if the cell actually changed. Out-of-range coordinates are
    /// ignored and report `false` (no-op).
    fn set_cell(&mut self, x: i64, y: i64, z: i64, solid: bool) -> bool {
        if x < 0
            || y < 0
            || z < 0
            || x as usize >= self.size_x
            || y as usize >= self.size_y
            || z as usize >= self.size_z
        {
            return false;
        }
        let Some(index) = self.as_grid().index(x as usize, y as usize, z as usize) else {
            return false;
        };
        let new_value: u8 = if solid { 1 } else { 0 };
        let changed = self.voxels[index] != new_value;
        self.voxels[index] = new_value;
        changed
    }
}

/// Per-collider source grid retained so an inserted voxel collider can be
/// edited in place (single cell or full overwrite) without re-uploading the
/// whole grid from Java and without changing its `ColliderHandleRaw`.
///
/// Only colliders built from `collider_builder_create_voxels*` / `*_aabb` /
/// `*_obb` carry a cache entry; everything else is `None`.
#[derive(Clone)]
pub(crate) struct VoxelCache {
    pub(crate) grid: OwnedVoxelGrid,
    pub(crate) options: VoxelColliderOptions,
}

impl VoxelCache {
    /// Rebuild a `ColliderBuilder` from the current grid. Returns `None` when
    /// the grid is empty (e.g. every cell was dug out) — callers should treat
    /// that as "remove the collider" rather than `set_shape(None)`.
    pub(crate) fn rebuild(&self) -> Option<ColliderBuilder> {
        build_voxel_collider(&self.grid.as_grid(), self.options)
    }
}

impl VoxelGrid<'_> {
    fn index(&self, x: usize, y: usize, z: usize) -> Option<usize> {
        let plane = self.size_x.checked_mul(self.size_z)?;
        let base = y.checked_mul(plane)?;
        let row = z.checked_mul(self.size_x)?;

        base.checked_add(row)?.checked_add(x)
    }

    fn is_solid(&self, x: usize, y: usize, z: usize) -> bool {
        self.index(x, y, z)
            .and_then(|index| self.voxels.get(index))
            .is_some_and(|voxel| *voxel != 0)
    }

    fn is_solid_checked(&self, x: isize, y: isize, z: isize) -> bool {
        if x < 0
            || y < 0
            || z < 0
            || x as usize >= self.size_x
            || y as usize >= self.size_y
            || z as usize >= self.size_z
        {
            return false;
        }

        self.is_solid(x as usize, y as usize, z as usize)
    }

    fn cell_min(&self, x: usize, y: usize, z: usize) -> Vector {
        Vector::new(
            self.origin.x + x as f64 * self.voxel_size_x,
            self.origin.y + y as f64 * self.voxel_size_y,
            self.origin.z + z as f64 * self.voxel_size_z,
        )
    }
}

fn choose_mode(solid_count: usize, options: VoxelColliderOptions) -> VoxelColliderMode {
    let mode = voxel_collider_mode_from_raw(options.mode);
    if mode != VoxelColliderMode::Auto {
        return mode;
    }
    if solid_count <= options.small_voxel_limit as usize {
        return VoxelColliderMode::Cuboids;
    }
    if options.dynamic_body.0 != 0 {
        return VoxelColliderMode::GreedyCuboids;
    }
    if solid_count >= options.mesh_voxel_limit as usize {
        return VoxelColliderMode::SurfaceMesh;
    }
    VoxelColliderMode::GreedyCuboids
}

#[allow(clippy::too_many_arguments)]
fn push_cuboid(
    grid: &VoxelGrid<'_>,
    parts: &mut Vec<(Pose, SharedShape)>,
    x: usize,
    y: usize,
    z: usize,
    max_x: usize,
    max_y: usize,
    max_z: usize,
) {
    let size_x = (max_x - x) as f64 * grid.voxel_size_x;
    let size_y = (max_y - y) as f64 * grid.voxel_size_y;
    let size_z = (max_z - z) as f64 * grid.voxel_size_z;
    if size_x <= 0.0 || size_y <= 0.0 || size_z <= 0.0 {
        return;
    }

    let center = Vector::new(
        grid.origin.x + (x as f64 + (max_x - x) as f64 * 0.5) * grid.voxel_size_x,
        grid.origin.y + (y as f64 + (max_y - y) as f64 * 0.5) * grid.voxel_size_y,
        grid.origin.z + (z as f64 + (max_z - z) as f64 * 0.5) * grid.voxel_size_z,
    );
    parts.push((
        Pose::from_parts(center, Rotation::IDENTITY),
        SharedShape::cuboid(size_x * 0.5, size_y * 0.5, size_z * 0.5),
    ));
}

fn build_cuboids(grid: &VoxelGrid<'_>, solid_count: usize) -> Option<ColliderBuilder> {
    if solid_count > MAX_COMPOUND_PARTS {
        return None;
    }

    let mut parts = Vec::with_capacity(solid_count);
    for z in 0..grid.size_z {
        for y in 0..grid.size_y {
            for x in 0..grid.size_x {
                if grid.is_solid(x, y, z) {
                    push_cuboid(grid, &mut parts, x, y, z, x + 1, y + 1, z + 1);
                    if parts.len() > MAX_COMPOUND_PARTS {
                        return None;
                    }
                }
            }
        }
    }
    (!parts.is_empty()).then(|| ColliderBuilder::compound(parts))
}

fn build_greedy_cuboids(grid: &VoxelGrid<'_>) -> Option<ColliderBuilder> {
    let chunk_size = 32usize;
    let y_starts: Vec<_> = (0..grid.size_y).step_by(chunk_size).collect();
    let chunk_parts = y_starts
        .into_par_iter()
        .map(|y_start| {
            build_greedy_cuboids_y_range(grid, y_start, (y_start + chunk_size).min(grid.size_y))
        })
        .collect::<Option<Vec<_>>>()?;
    let total_parts = chunk_parts
        .iter()
        .try_fold(0usize, |total, parts| total.checked_add(parts.len()))?;
    if total_parts > MAX_COMPOUND_PARTS {
        return None;
    }

    let mut parts = Vec::with_capacity(total_parts);
    for mut chunk in chunk_parts {
        parts.append(&mut chunk);
    }
    (!parts.is_empty()).then(|| ColliderBuilder::compound(parts))
}

fn build_greedy_cuboids_y_range(
    grid: &VoxelGrid<'_>,
    y_start: usize,
    y_end: usize,
) -> Option<Vec<(Pose, SharedShape)>> {
    // Use generation-counter visited array instead of bool vec — avoids
    // O(n) zeroing per call.  Each invocation bumps `gen`; a cell is
    // "visited" when visited[cell] == gen.
    let cell_count = grid.voxels.len();
    let mut visited: Vec<u32> = vec![0; cell_count];
    let generation = 1u32;
    let mut parts = Vec::new();

    for z in 0..grid.size_z {
        for y in y_start..y_end {
            for x in 0..grid.size_x {
                let start = grid.index(x, y, z)?;
                if visited[start] == generation || !grid.is_solid(x, y, z) {
                    continue;
                }

                let mut max_x = x + 1;
                while max_x < grid.size_x {
                    let i = grid.index(max_x, y, z)?;
                    if visited[i] == generation || !grid.is_solid(max_x, y, z) {
                        break;
                    }
                    max_x += 1;
                }

                let mut max_y = y + 1;
                'expand_y: while max_y < y_end {
                    for xx in x..max_x {
                        let i = grid.index(xx, max_y, z)?;
                        if visited[i] == generation || !grid.is_solid(xx, max_y, z) {
                            break 'expand_y;
                        }
                    }
                    max_y += 1;
                }

                let mut max_z = z + 1;
                'expand_z: while max_z < grid.size_z {
                    for yy in y..max_y {
                        for xx in x..max_x {
                            let i = grid.index(xx, yy, max_z)?;
                            if visited[i] == generation || !grid.is_solid(xx, yy, max_z) {
                                break 'expand_z;
                            }
                        }
                    }
                    max_z += 1;
                }

                for zz in z..max_z {
                    for yy in y..max_y {
                        for xx in x..max_x {
                            let i = grid.index(xx, yy, zz)?;
                            visited[i] = generation;
                        }
                    }
                }

                push_cuboid(grid, &mut parts, x, y, z, max_x, max_y, max_z);
            }
        }
    }

    Some(parts)
}

fn count_greedy_cuboids(grid: &VoxelGrid<'_>) -> Option<usize> {
    let mut visited: Vec<u32> = vec![0; grid.voxels.len()];
    let generation = 1u32;
    let mut count = 0usize;

    for z in 0..grid.size_z {
        for y in 0..grid.size_y {
            for x in 0..grid.size_x {
                let start = grid.index(x, y, z)?;
                if visited[start] == generation || !grid.is_solid(x, y, z) {
                    continue;
                }

                let mut max_x = x + 1;
                while max_x < grid.size_x {
                    let i = grid.index(max_x, y, z)?;
                    if visited[i] == generation || !grid.is_solid(max_x, y, z) {
                        break;
                    }
                    max_x += 1;
                }

                let mut max_y = y + 1;
                'expand_y: while max_y < grid.size_y {
                    for xx in x..max_x {
                        let i = grid.index(xx, max_y, z)?;
                        if visited[i] == generation || !grid.is_solid(xx, max_y, z) {
                            break 'expand_y;
                        }
                    }
                    max_y += 1;
                }

                let mut max_z = z + 1;
                'expand_z: while max_z < grid.size_z {
                    for yy in y..max_y {
                        for xx in x..max_x {
                            let i = grid.index(xx, yy, max_z)?;
                            if visited[i] == generation || !grid.is_solid(xx, yy, max_z) {
                                break 'expand_z;
                            }
                        }
                    }
                    max_z += 1;
                }

                for zz in z..max_z {
                    for yy in y..max_y {
                        for xx in x..max_x {
                            let i = grid.index(xx, yy, zz)?;
                            visited[i] = generation;
                        }
                    }
                }

                count += 1;
            }
        }
    }

    Some(count)
}

fn count_surface_faces(grid: &VoxelGrid<'_>) -> usize {
    let mut faces = 0usize;
    for z in 0..grid.size_z {
        for y in 0..grid.size_y {
            for x in 0..grid.size_x {
                if !grid.is_solid(x, y, z) {
                    continue;
                }
                let x = x as isize;
                let y = y as isize;
                let z = z as isize;
                faces += (!grid.is_solid_checked(x - 1, y, z)) as usize;
                faces += (!grid.is_solid_checked(x + 1, y, z)) as usize;
                faces += (!grid.is_solid_checked(x, y - 1, z)) as usize;
                faces += (!grid.is_solid_checked(x, y + 1, z)) as usize;
                faces += (!grid.is_solid_checked(x, y, z - 1)) as usize;
                faces += (!grid.is_solid_checked(x, y, z + 1)) as usize;
            }
        }
    }
    faces
}

fn push_face(
    vertices: &mut Vec<Vector>,
    indices: &mut Vec<[u32; 3]>,
    corners: [Vector; 4],
) -> Option<()> {
    if vertices.len() + 4 > MAX_SURFACE_VERTICES || indices.len() + 2 > MAX_SURFACE_TRIANGLES {
        return None;
    }

    let base = u32::try_from(vertices.len()).ok()?;
    vertices.extend(corners);
    indices.push([base, base + 1, base + 2]);
    indices.push([base, base + 2, base + 3]);
    Some(())
}

fn build_surface_mesh(grid: &VoxelGrid<'_>, solid_count: usize) -> Option<ColliderBuilder> {
    let face_capacity = solid_count.saturating_mul(6);
    let mut vertices = Vec::with_capacity(face_capacity.saturating_mul(4).min(65_536));
    let mut indices = Vec::with_capacity(face_capacity.saturating_mul(2).min(32_768));
    let sx = grid.voxel_size_x;
    let sy = grid.voxel_size_y;
    let sz = grid.voxel_size_z;

    for z in 0..grid.size_z {
        for y in 0..grid.size_y {
            for x in 0..grid.size_x {
                if !grid.is_solid(x, y, z) {
                    continue;
                }

                let min = grid.cell_min(x, y, z);
                let max = min + Vector::new(sx, sy, sz);
                let x = x as isize;
                let y = y as isize;
                let z = z as isize;

                if !grid.is_solid_checked(x - 1, y, z) {
                    push_face(
                        &mut vertices,
                        &mut indices,
                        [
                            Vector::new(min.x, min.y, min.z),
                            Vector::new(min.x, min.y, max.z),
                            Vector::new(min.x, max.y, max.z),
                            Vector::new(min.x, max.y, min.z),
                        ],
                    )?;
                }
                if !grid.is_solid_checked(x + 1, y, z) {
                    push_face(
                        &mut vertices,
                        &mut indices,
                        [
                            Vector::new(max.x, min.y, min.z),
                            Vector::new(max.x, max.y, min.z),
                            Vector::new(max.x, max.y, max.z),
                            Vector::new(max.x, min.y, max.z),
                        ],
                    )?;
                }
                if !grid.is_solid_checked(x, y - 1, z) {
                    push_face(
                        &mut vertices,
                        &mut indices,
                        [
                            Vector::new(min.x, min.y, min.z),
                            Vector::new(max.x, min.y, min.z),
                            Vector::new(max.x, min.y, max.z),
                            Vector::new(min.x, min.y, max.z),
                        ],
                    )?;
                }
                if !grid.is_solid_checked(x, y + 1, z) {
                    push_face(
                        &mut vertices,
                        &mut indices,
                        [
                            Vector::new(min.x, max.y, min.z),
                            Vector::new(min.x, max.y, max.z),
                            Vector::new(max.x, max.y, max.z),
                            Vector::new(max.x, max.y, min.z),
                        ],
                    )?;
                }
                if !grid.is_solid_checked(x, y, z - 1) {
                    push_face(
                        &mut vertices,
                        &mut indices,
                        [
                            Vector::new(min.x, min.y, min.z),
                            Vector::new(min.x, max.y, min.z),
                            Vector::new(max.x, max.y, min.z),
                            Vector::new(max.x, min.y, min.z),
                        ],
                    )?;
                }
                if !grid.is_solid_checked(x, y, z + 1) {
                    push_face(
                        &mut vertices,
                        &mut indices,
                        [
                            Vector::new(min.x, min.y, max.z),
                            Vector::new(max.x, min.y, max.z),
                            Vector::new(max.x, max.y, max.z),
                            Vector::new(min.x, max.y, max.z),
                        ],
                    )?;
                }
            }
        }
    }

    if vertices.is_empty() {
        return None;
    }

    ColliderBuilder::trimesh(vertices, indices).ok()
}

pub fn build_voxel_collider(
    grid: &VoxelGrid<'_>,
    options: VoxelColliderOptions,
) -> Option<ColliderBuilder> {
    let solid_count = grid.voxels.iter().filter(|voxel| **voxel != 0).count();
    if solid_count == 0 {
        return None;
    }

    match choose_mode(solid_count, options) {
        // choose_mode never returns Auto; fall back to GreedyCuboids (its
        // default resolution) instead of panicking if that ever changes.
        VoxelColliderMode::Auto => build_greedy_cuboids(grid),
        VoxelColliderMode::Cuboids => build_cuboids(grid, solid_count),
        VoxelColliderMode::GreedyCuboids => build_greedy_cuboids(grid),
        VoxelColliderMode::SurfaceMesh => build_surface_mesh(grid, solid_count),
    }
}

fn usize_to_u32(value: usize) -> u32 {
    value.min(u32::MAX as usize) as u32
}

fn compute_voxel_build_stats(
    grid: &VoxelGrid<'_>,
    options: VoxelColliderOptions,
) -> VoxelBuildStats {
    let cell_count = grid.voxels.len();
    let solid_count = grid.voxels.iter().filter(|voxel| **voxel != 0).count();
    if solid_count == 0 {
        return VoxelBuildStats {
            cell_count: usize_to_u32(cell_count),
            size_x: usize_to_u32(grid.size_x),
            size_y: usize_to_u32(grid.size_y),
            size_z: usize_to_u32(grid.size_z),
            ..VoxelBuildStats::default()
        };
    }

    let mode = choose_mode(solid_count, options);
    let mut stats = VoxelBuildStats {
        cell_count: usize_to_u32(cell_count),
        solid_count: usize_to_u32(solid_count),
        selected_mode: mode as u32,
        size_x: usize_to_u32(grid.size_x),
        size_y: usize_to_u32(grid.size_y),
        size_z: usize_to_u32(grid.size_z),
        ..VoxelBuildStats::default()
    };

    match mode {
        // choose_mode never returns Auto; estimate as GreedyCuboids (its
        // default resolution) instead of panicking if that ever changes.
        VoxelColliderMode::Auto => {
            stats.estimated_parts = count_greedy_cuboids(grid).map(usize_to_u32).unwrap_or(0);
        }
        VoxelColliderMode::Cuboids => {
            stats.estimated_parts = usize_to_u32(solid_count);
        }
        VoxelColliderMode::GreedyCuboids => {
            stats.estimated_parts = count_greedy_cuboids(grid).map(usize_to_u32).unwrap_or(0);
        }
        VoxelColliderMode::SurfaceMesh => {
            let faces = count_surface_faces(grid);
            stats.estimated_vertices = usize_to_u32(faces.saturating_mul(4));
            stats.estimated_triangles = usize_to_u32(faces.saturating_mul(2));
        }
    }

    stats
}

fn ceil_to_usize(value: f64) -> Option<usize> {
    if !value.is_finite() || value < 0.0 {
        return None;
    }
    let value = value.ceil();
    if value > usize::MAX as f64 {
        return None;
    }
    Some(value as usize)
}

fn build_aabb_voxel_grid(
    aabb: AabbDesc,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
) -> Option<OwnedVoxelGrid> {
    if !vec3_finite(aabb.mins)
        || !vec3_finite(aabb.maxs)
        || !voxel_size_x.is_finite()
        || voxel_size_x <= 0.0
        || !voxel_size_y.is_finite()
        || voxel_size_y <= 0.0
        || !voxel_size_z.is_finite()
        || voxel_size_z <= 0.0
        || aabb.mins.x >= aabb.maxs.x
        || aabb.mins.y >= aabb.maxs.y
        || aabb.mins.z >= aabb.maxs.z
    {
        set_error(ERR_INVALID_ARGUMENT, "invalid aabb or voxel size");
        return None;
    }

    let Some(size_x) = ceil_to_usize((aabb.maxs.x - aabb.mins.x) / voxel_size_x) else {
        set_error(ERR_CAPACITY, "voxel grid size overflow");
        return None;
    };
    let Some(size_y) = ceil_to_usize((aabb.maxs.y - aabb.mins.y) / voxel_size_y) else {
        set_error(ERR_CAPACITY, "voxel grid size overflow");
        return None;
    };
    let Some(size_z) = ceil_to_usize((aabb.maxs.z - aabb.mins.z) / voxel_size_z) else {
        set_error(ERR_CAPACITY, "voxel grid size overflow");
        return None;
    };
    if size_x == 0 || size_y == 0 || size_z == 0 {
        set_error(ERR_INVALID_ARGUMENT, "voxel grid dimension is zero");
        return None;
    }
    let Some(len) = size_x
        .checked_mul(size_y)
        .and_then(|xy| xy.checked_mul(size_z))
    else {
        set_error(ERR_CAPACITY, "voxel grid size overflow");
        return None;
    };
    if len > MAX_VOXEL_CELLS {
        set_error(ERR_CAPACITY, "voxel grid too large");
        return None;
    }

    Some(OwnedVoxelGrid {
        voxels: vec![1; len],
        size_x,
        size_y,
        size_z,
        voxel_size_x,
        voxel_size_y,
        voxel_size_z,
        origin: aabb.mins,
    })
}

fn obb_world_aabb(obb: Obb, rotation: Rotation) -> Option<AabbDesc> {
    if !vec3_finite(obb.center)
        || !vec3_finite(obb.half_extents)
        || !quat_finite(obb.rotation)
        || obb.half_extents.x <= 0.0
        || obb.half_extents.y <= 0.0
        || obb.half_extents.z <= 0.0
    {
        set_error(ERR_INVALID_ARGUMENT, "invalid obb");
        return None;
    }

    let mut mins = Vec3 {
        x: f64::INFINITY,
        y: f64::INFINITY,
        z: f64::INFINITY,
    };
    let mut maxs = Vec3 {
        x: f64::NEG_INFINITY,
        y: f64::NEG_INFINITY,
        z: f64::NEG_INFINITY,
    };
    for sx in [-1.0, 1.0] {
        for sy in [-1.0, 1.0] {
            for sz in [-1.0, 1.0] {
                let local = Vector::new(
                    obb.half_extents.x * sx,
                    obb.half_extents.y * sy,
                    obb.half_extents.z * sz,
                );
                let point =
                    rotation * local + Vector::new(obb.center.x, obb.center.y, obb.center.z);
                mins.x = mins.x.min(point.x);
                mins.y = mins.y.min(point.y);
                mins.z = mins.z.min(point.z);
                maxs.x = maxs.x.max(point.x);
                maxs.y = maxs.y.max(point.y);
                maxs.z = maxs.z.max(point.z);
            }
        }
    }

    Some(AabbDesc { mins, maxs })
}

fn build_obb_voxel_grid(
    obb: Obb,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
) -> Option<OwnedVoxelGrid> {
    if !voxel_size_x.is_finite()
        || voxel_size_x <= 0.0
        || !voxel_size_y.is_finite()
        || voxel_size_y <= 0.0
        || !voxel_size_z.is_finite()
        || voxel_size_z <= 0.0
    {
        set_error(ERR_INVALID_ARGUMENT, "invalid voxel size");
        return None;
    }
    let rotation = quat_to_rapier(obb.rotation);
    let bounds = obb_world_aabb(obb, rotation)?;
    let mut grid = build_aabb_voxel_grid(bounds, voxel_size_x, voxel_size_y, voxel_size_z)?;
    let inverse_rotation = rotation.inverse();
    let center = Vector::new(obb.center.x, obb.center.y, obb.center.z);
    let half = Vector::new(obb.half_extents.x, obb.half_extents.y, obb.half_extents.z);

    let mut solid_count = 0usize;
    for z in 0..grid.size_z {
        for y in 0..grid.size_y {
            for x in 0..grid.size_x {
                let world = Vector::new(
                    grid.origin.x + (x as f64 + 0.5) * voxel_size_x,
                    grid.origin.y + (y as f64 + 0.5) * voxel_size_y,
                    grid.origin.z + (z as f64 + 0.5) * voxel_size_z,
                );
                let local = inverse_rotation * (world - center);
                let solid =
                    local.x.abs() <= half.x && local.y.abs() <= half.y && local.z.abs() <= half.z;
                let index = z * grid.size_x * grid.size_y + y * grid.size_x + x;
                grid.voxels[index] = solid as u8;
                solid_count += solid as usize;
            }
        }
    }

    (solid_count > 0).then_some(grid)
}

fn builder_from_owned_grid(
    grid: OwnedVoxelGrid,
    options: VoxelColliderOptions,
) -> *mut ColliderBuilderHandle {
    let grid_ref = grid.as_grid();
    let Some(builder) = build_voxel_collider(&grid_ref, options) else {
        set_error(ERR_CAPACITY, "voxel collider build failed");
        return std::ptr::null_mut();
    };

    let builder = Box::into_raw(Box::new(ColliderBuilderHandle {
        inner: builder,
        voxel_source: Some(VoxelCache { grid, options }),
    }));
    register_builder(builder);
    builder
}

fn create_voxels_with_options(
    voxels: *const u8,
    size_x: u32,
    size_y: u32,
    size_z: u32,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
    origin: Vec3,
    options: VoxelColliderOptions,
) -> *mut ColliderBuilderHandle {
    if voxels.is_null() {
        set_error(ERR_NULL_POINTER, "voxels is null");
        return std::ptr::null_mut();
    }
    if size_x == 0
        || size_y == 0
        || size_z == 0
        || !voxel_size_x.is_finite()
        || voxel_size_x <= 0.0
        || !voxel_size_y.is_finite()
        || voxel_size_y <= 0.0
        || !voxel_size_z.is_finite()
        || voxel_size_z <= 0.0
        || !origin.x.is_finite()
        || !origin.y.is_finite()
        || !origin.z.is_finite()
    {
        set_error(ERR_INVALID_ARGUMENT, "invalid voxel grid arguments");
        return std::ptr::null_mut();
    }

    let Some(xy) = (size_x as usize).checked_mul(size_y as usize) else {
        set_error(ERR_CAPACITY, "voxel grid size overflow");
        return std::ptr::null_mut();
    };
    let Some(len) = xy.checked_mul(size_z as usize) else {
        set_error(ERR_CAPACITY, "voxel grid size overflow");
        return std::ptr::null_mut();
    };
    if len > MAX_VOXEL_CELLS {
        set_error(ERR_CAPACITY, "voxel grid too large");
        return std::ptr::null_mut();
    }

    let voxels = unsafe { slice::from_raw_parts(voxels, len) };
    let grid = VoxelGrid {
        voxels,
        size_x: size_x as usize,
        size_y: size_y as usize,
        size_z: size_z as usize,
        voxel_size_x,
        voxel_size_y,
        voxel_size_z,
        origin,
    };

    let Some(builder) = build_voxel_collider(&grid, options) else {
        set_error(ERR_CAPACITY, "voxel collider build failed");
        return std::ptr::null_mut();
    };

    // Retain an owned copy of the source grid so the collider can be edited in
    // place / ray-picked later. Without this, `collider_voxel_edit`,
    // `collider_set_voxels` and `collider_voxel_ray_pick` would see no cache.
    let owned = OwnedVoxelGrid {
        voxels: voxels.to_vec(),
        size_x: size_x as usize,
        size_y: size_y as usize,
        size_z: size_z as usize,
        voxel_size_x,
        voxel_size_y,
        voxel_size_z,
        origin,
    };

    let builder = Box::into_raw(Box::new(ColliderBuilderHandle {
        inner: builder,
        voxel_source: Some(VoxelCache {
            grid: owned,
            options,
        }),
    }));
    register_builder(builder);
    builder
}

/// # Safety
///
/// `voxels` must point to at least `size_x * size_y * size_z` readable bytes
/// for the duration of the call. The returned builder handle is owned by the
/// caller and must be released through the collider-builder ABI.
#[unsafe(no_mangle)]
pub extern "C" fn collider_builder_create_voxels(
    voxels: *const u8,
    size_x: u32,
    size_y: u32,
    size_z: u32,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
    origin: Vec3,
    options: VoxelColliderOptions,
) -> *mut ColliderBuilderHandle {
    ffi_guard(std::ptr::null_mut(), || {
        create_voxels_with_options(
            voxels,
            size_x,
            size_y,
            size_z,
            voxel_size_x,
            voxel_size_y,
            voxel_size_z,
            origin,
            options,
        )
    })
}

/// # Safety
///
/// Same pointer contract as `collider_builder_create_voxels`.
#[unsafe(no_mangle)]
pub extern "C" fn collider_builder_create_voxels_auto(
    voxels: *const u8,
    size_x: u32,
    size_y: u32,
    size_z: u32,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
    origin: Vec3,
    dynamic_body: crate::rapier::ffi::Bool,
) -> *mut ColliderBuilderHandle {
    ffi_guard(std::ptr::null_mut(), || {
        create_voxels_with_options(
            voxels,
            size_x,
            size_y,
            size_z,
            voxel_size_x,
            voxel_size_y,
            voxel_size_z,
            origin,
            VoxelColliderOptions {
                dynamic_body,
                ..VoxelColliderOptions::default()
            },
        )
    })
}

/// # Safety
///
/// `voxels` must point to at least `size_x * size_y * size_z` readable bytes
/// for the duration of the call.
#[unsafe(no_mangle)]
pub extern "C" fn voxel_build_stats(
    voxels: *const u8,
    size_x: u32,
    size_y: u32,
    size_z: u32,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
    origin: Vec3,
    options: VoxelColliderOptions,
) -> VoxelBuildStats {
    ffi_guard(VoxelBuildStats::default(), || {
        if voxels.is_null() {
            set_error(ERR_NULL_POINTER, "voxels is null");
            return VoxelBuildStats::default();
        }
        if size_x == 0
            || size_y == 0
            || size_z == 0
            || !voxel_size_x.is_finite()
            || voxel_size_x <= 0.0
            || !voxel_size_y.is_finite()
            || voxel_size_y <= 0.0
            || !voxel_size_z.is_finite()
            || voxel_size_z <= 0.0
            || !origin.x.is_finite()
            || !origin.y.is_finite()
            || !origin.z.is_finite()
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid voxel grid arguments");
            return VoxelBuildStats::default();
        }
        let Some(xy) = (size_x as usize).checked_mul(size_y as usize) else {
            set_error(ERR_CAPACITY, "voxel grid size overflow");
            return VoxelBuildStats::default();
        };
        let Some(len) = xy.checked_mul(size_z as usize) else {
            set_error(ERR_CAPACITY, "voxel grid size overflow");
            return VoxelBuildStats::default();
        };
        if len > MAX_VOXEL_CELLS {
            set_error(ERR_CAPACITY, "voxel grid too large");
            return VoxelBuildStats::default();
        }

        let voxels = unsafe { slice::from_raw_parts(voxels, len) };
        let grid = VoxelGrid {
            voxels,
            size_x: size_x as usize,
            size_y: size_y as usize,
            size_z: size_z as usize,
            voxel_size_x,
            voxel_size_y,
            voxel_size_z,
            origin,
        };
        compute_voxel_build_stats(&grid, options)
    })
}

/// Deterministic full-3D greedy box bake: merges every solid cell into the
/// smallest possible list of axis-aligned boxes (x → y → z sweep, single pass,
/// generation-counter visited mask shared with the collider builders).
///
/// This is the pure "compound baker" half of the voxel pipeline: bake once per
/// chunk on the Java side, cache the box list, and hand the cached min/max
/// boxes to [`crate::rapier::collider::collider_builder_create_compound_boxes`]
/// to rebuild the collider without re-running the merge (or re-uploading the
/// voxel grid).
///
/// Boxes are emitted in sweep order (z, then y, then x), deterministic for a
/// given grid. Returns `None` on index overflow; the FFI wrapper maps that to
/// `ERR_INTERNAL`.
pub fn bake_voxel_boxes(grid: &VoxelGrid<'_>) -> Option<Vec<[f64; 6]>> {
    let cell_count = grid.voxels.len();
    let mut visited: Vec<u32> = vec![0; cell_count];
    const GENERATION: u32 = 1;
    let mut boxes = Vec::new();

    for z in 0..grid.size_z {
        for y in 0..grid.size_y {
            for x in 0..grid.size_x {
                let start = grid.index(x, y, z)?;
                if visited[start] == GENERATION || !grid.is_solid(x, y, z) {
                    continue;
                }

                // Identical sweep to `build_greedy_cuboids_y_range` minus the
                // y-range clamp (bake is single-threaded over the whole grid).
                let mut max_x = x + 1;
                while max_x < grid.size_x {
                    let i = grid.index(max_x, y, z)?;
                    if visited[i] == GENERATION || !grid.is_solid(max_x, y, z) {
                        break;
                    }
                    max_x += 1;
                }

                let mut max_y = y + 1;
                'expand_y: while max_y < grid.size_y {
                    for xx in x..max_x {
                        let i = grid.index(xx, max_y, z)?;
                        if visited[i] == GENERATION || !grid.is_solid(xx, max_y, z) {
                            break 'expand_y;
                        }
                    }
                    max_y += 1;
                }

                let mut max_z = z + 1;
                'expand_z: while max_z < grid.size_z {
                    for yy in y..max_y {
                        for xx in x..max_x {
                            let i = grid.index(xx, yy, max_z)?;
                            if visited[i] == GENERATION || !grid.is_solid(xx, yy, max_z) {
                                break 'expand_z;
                            }
                        }
                    }
                    max_z += 1;
                }

                for zz in z..max_z {
                    for yy in y..max_y {
                        for xx in x..max_x {
                            let i = grid.index(xx, yy, zz)?;
                            visited[i] = GENERATION;
                        }
                    }
                }

                let min = grid.cell_min(x, y, z);
                let max = grid.cell_min(max_x, max_y, max_z);
                boxes.push([min.x, min.y, min.z, max.x, max.y, max.z]);
            }
        }
    }

    Some(boxes)
}

/// Number of f64 values `voxel_bake_boxes` writes per baked box (min/max).
const BAKE_BOX_STRIDE: usize = 6;

/// Bakes a voxel grid into a deterministic axis-aligned box list (the
/// "compound baker" FFI entry).
///
/// Merges every solid cell into the fewest axis-aligned boxes via a full-3D
/// greedy sweep, then writes `count * 6` f64 values to `out_boxes` (min_x,
/// min_y, min_z, max_x, max_y, max_z per box, world coordinates) and returns
/// the box count. Java caches this list per chunk and rebuilds colliders from
/// the cached boxes with `collider_builder_create_compound_boxes` — no voxel
/// re-upload, no re-merge.
///
/// Pass `out_boxes = null` (with any `out_count`) to only query the count and
/// size the buffer; a buffer holding fewer than `count * 6` f64s fails with
/// `ERR_CAPACITY` and nothing is written.
///
/// # Safety
///
/// `voxels` must point to at least `size_x*size_y*size_z` readable bytes;
/// `out_boxes` must be null or point to at least `out_count` writable f64s.
#[unsafe(no_mangle)]
pub extern "C" fn voxel_bake_boxes(
    voxels: *const u8,
    size_x: u32,
    size_y: u32,
    size_z: u32,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
    origin: Vec3,
    out_boxes: *mut f64,
    out_count: u32,
) -> u32 {
    ffi_guard(0, || {
        if voxels.is_null() {
            set_error(ERR_NULL_POINTER, "voxels is null");
            return 0;
        }
        if size_x == 0
            || size_y == 0
            || size_z == 0
            || !voxel_size_x.is_finite()
            || voxel_size_x <= 0.0
            || !voxel_size_y.is_finite()
            || voxel_size_y <= 0.0
            || !voxel_size_z.is_finite()
            || voxel_size_z <= 0.0
            || !origin.x.is_finite()
            || !origin.y.is_finite()
            || !origin.z.is_finite()
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid voxel grid arguments");
            return 0;
        }
        let Some(xy) = (size_x as usize).checked_mul(size_y as usize) else {
            set_error(ERR_CAPACITY, "voxel grid size overflow");
            return 0;
        };
        let Some(len) = xy.checked_mul(size_z as usize) else {
            set_error(ERR_CAPACITY, "voxel grid size overflow");
            return 0;
        };
        if len > MAX_VOXEL_CELLS {
            set_error(ERR_CAPACITY, "voxel grid too large");
            return 0;
        }

        let voxels = unsafe { slice::from_raw_parts(voxels, len) };
        let grid = VoxelGrid {
            voxels,
            size_x: size_x as usize,
            size_y: size_y as usize,
            size_z: size_z as usize,
            voxel_size_x,
            voxel_size_y,
            voxel_size_z,
            origin,
        };
        let Some(boxes) = bake_voxel_boxes(&grid) else {
            set_error(ERR_INTERNAL, "voxel bake failed");
            return 0;
        };

        if out_boxes.is_null() {
            // Count-only query.
            return usize_to_u32(boxes.len());
        }
        let needed = boxes.len().saturating_mul(BAKE_BOX_STRIDE);
        if (out_count as usize) < needed {
            set_error(ERR_CAPACITY, "bake box buffer too small");
            return 0;
        }
        unsafe {
            for (i, b) in boxes.iter().enumerate() {
                for (j, v) in b.iter().enumerate() {
                    out_boxes.add(i * BAKE_BOX_STRIDE + j).write_unaligned(*v);
                }
            }
        }
        usize_to_u32(boxes.len())
    })
}

/// Computes build statistics for a voxelized AABB without building a collider.
///
/// # Safety
///
/// All arguments are passed by value; no pointers are dereferenced. `aabb`
/// must have finite mins/maxs with `mins < maxs` on every axis, and each
/// voxel size must be finite and positive; violations fail with
/// `ERR_INVALID_ARGUMENT` (or `ERR_CAPACITY` when the grid exceeds the cell
/// limit) and return a zeroed `VoxelBuildStats`.
#[unsafe(no_mangle)]
pub extern "C" fn voxel_aabb_build_stats(
    aabb: AabbDesc,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
    options: VoxelColliderOptions,
) -> VoxelBuildStats {
    ffi_guard(VoxelBuildStats::default(), || {
        let Some(grid) = build_aabb_voxel_grid(aabb, voxel_size_x, voxel_size_y, voxel_size_z)
        else {
            return VoxelBuildStats::default();
        };
        compute_voxel_build_stats(&grid.as_grid(), options)
    })
}

/// Computes build statistics for a voxelized OBB without building a collider.
///
/// # Safety
///
/// All arguments are passed by value; no pointers are dereferenced. `obb`
/// must have a finite center and rotation and finite, positive half extents,
/// and each voxel size must be finite and positive; violations fail with
/// `ERR_INVALID_ARGUMENT` (or `ERR_CAPACITY` when the grid exceeds the cell
/// limit) and return a zeroed `VoxelBuildStats`.
#[unsafe(no_mangle)]
pub extern "C" fn voxel_obb_build_stats(
    obb: Obb,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
    options: VoxelColliderOptions,
) -> VoxelBuildStats {
    ffi_guard(VoxelBuildStats::default(), || {
        let Some(grid) = build_obb_voxel_grid(obb, voxel_size_x, voxel_size_y, voxel_size_z) else {
            return VoxelBuildStats::default();
        };
        compute_voxel_build_stats(&grid.as_grid(), options)
    })
}

/// # Safety
///
/// `out_stats` must be null or point to a valid, writable `VoxelBuildStats`.
#[unsafe(no_mangle)]
pub extern "C" fn voxel_aabb_build_stats_out(
    aabb: AabbDesc,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
    options: VoxelColliderOptions,
    out_stats: *mut VoxelBuildStats,
) {
    ffi_guard((), || {
        let Some(out_stats) = (unsafe { out_stats.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "voxel build stats output is null");
            return;
        };
        *out_stats =
            voxel_aabb_build_stats(aabb, voxel_size_x, voxel_size_y, voxel_size_z, options);
    })
}

/// # Safety
///
/// `out_stats` must be null or point to a valid, writable `VoxelBuildStats`.
#[unsafe(no_mangle)]
pub extern "C" fn voxel_obb_build_stats_out(
    obb: Obb,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
    options: VoxelColliderOptions,
    out_stats: *mut VoxelBuildStats,
) {
    ffi_guard((), || {
        let Some(out_stats) = (unsafe { out_stats.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "voxel build stats output is null");
            return;
        };
        *out_stats = voxel_obb_build_stats(obb, voxel_size_x, voxel_size_y, voxel_size_z, options);
    })
}

/// Builds a collider builder from an AABB voxelized at the given voxel size.
///
/// # Safety
///
/// All arguments are passed by value; no pointers are dereferenced. `aabb`
/// must have finite mins/maxs with `mins < maxs` on every axis, and each
/// voxel size must be finite and positive; violations fail with
/// `ERR_INVALID_ARGUMENT` (or `ERR_CAPACITY` when the grid exceeds the cell
/// limit) and return null. The returned builder handle is owned by the
/// caller and must be released through the collider-builder ABI.
#[unsafe(no_mangle)]
pub extern "C" fn collider_builder_create_voxel_aabb(
    aabb: AabbDesc,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
    options: VoxelColliderOptions,
) -> *mut ColliderBuilderHandle {
    ffi_guard(std::ptr::null_mut(), || {
        let Some(grid) = build_aabb_voxel_grid(aabb, voxel_size_x, voxel_size_y, voxel_size_z)
        else {
            return std::ptr::null_mut();
        };
        builder_from_owned_grid(grid, options)
    })
}

/// Builds a collider builder from a voxelized AABB with default options.
///
/// # Safety
///
/// Same argument contract as `collider_builder_create_voxel_aabb`.
#[unsafe(no_mangle)]
pub extern "C" fn collider_builder_create_voxel_aabb_auto(
    aabb: AabbDesc,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
    dynamic_body: crate::rapier::ffi::Bool,
) -> *mut ColliderBuilderHandle {
    ffi_guard(std::ptr::null_mut(), || {
        collider_builder_create_voxel_aabb(
            aabb,
            voxel_size_x,
            voxel_size_y,
            voxel_size_z,
            VoxelColliderOptions {
                dynamic_body,
                ..VoxelColliderOptions::default()
            },
        )
    })
}

/// Builds a collider builder from an OBB voxelized at the given voxel size.
///
/// # Safety
///
/// All arguments are passed by value; no pointers are dereferenced. `obb`
/// must have a finite center and rotation and finite, positive half extents,
/// and each voxel size must be finite and positive; violations fail with
/// `ERR_INVALID_ARGUMENT` (or `ERR_CAPACITY` when the grid exceeds the cell
/// limit) and return null. The returned builder handle is owned by the
/// caller and must be released through the collider-builder ABI.
#[unsafe(no_mangle)]
pub extern "C" fn collider_builder_create_voxel_obb(
    obb: Obb,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
    options: VoxelColliderOptions,
) -> *mut ColliderBuilderHandle {
    ffi_guard(std::ptr::null_mut(), || {
        let Some(grid) = build_obb_voxel_grid(obb, voxel_size_x, voxel_size_y, voxel_size_z) else {
            return std::ptr::null_mut();
        };
        builder_from_owned_grid(grid, options)
    })
}

/// Builds a collider builder from a voxelized OBB with default options.
///
/// # Safety
///
/// Same argument contract as `collider_builder_create_voxel_obb`.
#[unsafe(no_mangle)]
pub extern "C" fn collider_builder_create_voxel_obb_auto(
    obb: Obb,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
    dynamic_body: crate::rapier::ffi::Bool,
) -> *mut ColliderBuilderHandle {
    ffi_guard(std::ptr::null_mut(), || {
        collider_builder_create_voxel_obb(
            obb,
            voxel_size_x,
            voxel_size_y,
            voxel_size_z,
            VoxelColliderOptions {
                dynamic_body,
                ..VoxelColliderOptions::default()
            },
        )
    })
}

/// # Safety
///
/// `world` must be null or a valid world handle. `out_handles` must be null
/// or point to `capacity` writable `ColliderHandleRaw` entries.
#[unsafe(no_mangle)]
pub extern "C" fn query_intersect_voxel_aabb(
    world: *const WorldHandle,
    aabb: AabbDesc,
    filter: QueryFilterDesc,
    out_handles: *mut ColliderHandleRaw,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        crate::rapier::query::query_intersect_obb(
            world,
            Obb {
                center: Vec3 {
                    x: (aabb.mins.x + aabb.maxs.x) * 0.5,
                    y: (aabb.mins.y + aabb.maxs.y) * 0.5,
                    z: (aabb.mins.z + aabb.maxs.z) * 0.5,
                },
                half_extents: Vec3 {
                    x: (aabb.maxs.x - aabb.mins.x) * 0.5,
                    y: (aabb.maxs.y - aabb.mins.y) * 0.5,
                    z: (aabb.maxs.z - aabb.mins.z) * 0.5,
                },
                rotation: crate::rapier::ffi::Quat {
                    i: 0.0,
                    j: 0.0,
                    k: 0.0,
                    w: 1.0,
                },
            },
            filter,
            out_handles,
            capacity,
        )
    })
}

/// # Safety
///
/// `world` must be null or a valid world handle.
#[unsafe(no_mangle)]
pub extern "C" fn query_intersect_voxel_aabb_count(
    world: *const WorldHandle,
    aabb: AabbDesc,
    filter: QueryFilterDesc,
) -> u32 {
    ffi_guard(0, || {
        crate::rapier::query::query_intersect_obb_count(
            world,
            Obb {
                center: Vec3 {
                    x: (aabb.mins.x + aabb.maxs.x) * 0.5,
                    y: (aabb.mins.y + aabb.maxs.y) * 0.5,
                    z: (aabb.mins.z + aabb.maxs.z) * 0.5,
                },
                half_extents: Vec3 {
                    x: (aabb.maxs.x - aabb.mins.x) * 0.5,
                    y: (aabb.maxs.y - aabb.mins.y) * 0.5,
                    z: (aabb.maxs.z - aabb.mins.z) * 0.5,
                },
                rotation: crate::rapier::ffi::Quat {
                    i: 0.0,
                    j: 0.0,
                    k: 0.0,
                    w: 1.0,
                },
            },
            filter,
        )
    })
}

/// # Safety
///
/// `world` must be null or a valid world handle. `out_handles` must be null
/// or point to `capacity` writable `ColliderHandleRaw` entries.
#[unsafe(no_mangle)]
pub extern "C" fn query_intersect_voxel_obb(
    world: *const WorldHandle,
    obb: Obb,
    filter: QueryFilterDesc,
    out_handles: *mut ColliderHandleRaw,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        crate::rapier::query::query_intersect_obb(world, obb, filter, out_handles, capacity)
    })
}

/// # Safety
///
/// `world` must be null or a valid world handle.
#[unsafe(no_mangle)]
pub extern "C" fn query_intersect_voxel_obb_count(
    world: *const WorldHandle,
    obb: Obb,
    filter: QueryFilterDesc,
) -> u32 {
    ffi_guard(0, || {
        crate::rapier::query::query_intersect_obb_count(world, obb, filter)
    })
}

/// # Safety
///
/// `world` must be null or a valid world handle. On failure any partially
/// inserted body is removed again before returning 0.
#[unsafe(no_mangle)]
pub extern "C" fn world_insert_static_voxel_aabb(
    world: *mut WorldHandle,
    aabb: AabbDesc,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
    options: VoxelColliderOptions,
    friction: f64,
    restitution: f64,
) -> RigidBodyHandleRaw {
    ffi_guard(0, || {
        let body = crate::rapier::rigid_body::rigid_body_builder_build(
            crate::rapier::rigid_body::rigid_body_builder_create(
                crate::rapier::ffi::BodyStatus::Fixed as u32,
            ),
        );
        if body.is_null() {
            set_error(ERR_INTERNAL, "voxel body creation failed");
            return 0;
        }
        let body_handle = crate::rapier::rigid_body::world_insert_rigid_body(world, body);
        if body_handle == 0 {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        }
        let builder = collider_builder_create_voxel_aabb(
            aabb,
            voxel_size_x,
            voxel_size_y,
            voxel_size_z,
            options,
        );
        if builder.is_null() {
            // collider_builder_create_voxel_aabb already reported the error.
            crate::rapier::rigid_body::world_remove_rigid_body(world, body_handle, Bool::TRUE);
            return 0;
        }
        crate::rapier::collider::collider_builder_set_friction(builder, friction);
        crate::rapier::collider::collider_builder_set_restitution(builder, restitution);
        let collider = crate::rapier::collider::collider_builder_build(builder);
        if collider.is_null() {
            set_error(ERR_INTERNAL, "voxel collider build failed");
            crate::rapier::rigid_body::world_remove_rigid_body(world, body_handle, Bool::TRUE);
            return 0;
        }
        let collider_handle = crate::rapier::collider::world_insert_collider_with_parent(
            world,
            collider,
            body_handle,
        );
        if collider_handle == 0 {
            set_error(ERR_INTERNAL, "voxel collider insertion failed");
            crate::rapier::rigid_body::world_remove_rigid_body(world, body_handle, Bool::TRUE);
            return 0;
        }
        body_handle
    })
}

/// # Safety
///
/// `world` must be null or a valid world handle. On failure any partially
/// inserted body is removed again before returning 0.
#[unsafe(no_mangle)]
pub extern "C" fn world_insert_dynamic_voxel_obb(
    world: *mut WorldHandle,
    obb: Obb,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
    mut options: VoxelColliderOptions,
    density: f64,
    friction: f64,
    restitution: f64,
) -> RigidBodyHandleRaw {
    ffi_guard(0, || {
        options.dynamic_body = Bool::TRUE;
        let body = crate::rapier::rigid_body::rigid_body_builder_build(
            crate::rapier::rigid_body::rigid_body_builder_create(
                crate::rapier::ffi::BodyStatus::Dynamic as u32,
            ),
        );
        if body.is_null() {
            set_error(ERR_INTERNAL, "voxel body creation failed");
            return 0;
        }
        let body_handle = crate::rapier::rigid_body::world_insert_rigid_body(world, body);
        if body_handle == 0 {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        }
        let builder = collider_builder_create_voxel_obb(
            Obb {
                center: Vec3::default(),
                half_extents: obb.half_extents,
                rotation: crate::rapier::ffi::Quat {
                    i: 0.0,
                    j: 0.0,
                    k: 0.0,
                    w: 1.0,
                },
            },
            voxel_size_x,
            voxel_size_y,
            voxel_size_z,
            options,
        );
        if builder.is_null() {
            // collider_builder_create_voxel_obb already reported the error.
            crate::rapier::rigid_body::world_remove_rigid_body(world, body_handle, Bool::TRUE);
            return 0;
        }
        crate::rapier::collider::collider_builder_set_density(builder, density);
        crate::rapier::collider::collider_builder_set_friction(builder, friction);
        crate::rapier::collider::collider_builder_set_restitution(builder, restitution);
        let collider = crate::rapier::collider::collider_builder_build(builder);
        if collider.is_null() {
            set_error(ERR_INTERNAL, "voxel collider build failed");
            crate::rapier::rigid_body::world_remove_rigid_body(world, body_handle, Bool::TRUE);
            return 0;
        }
        let collider_handle = crate::rapier::collider::world_insert_collider_with_parent(
            world,
            collider,
            body_handle,
        );
        if collider_handle == 0 {
            set_error(ERR_INTERNAL, "voxel collider insertion failed");
            crate::rapier::rigid_body::world_remove_rigid_body(world, body_handle, Bool::TRUE);
            return 0;
        }
        crate::rapier::rigid_body::rigid_body_set_pose(
            world,
            body_handle,
            obb.center,
            obb.rotation,
            Bool::TRUE,
        );
        body_handle
    })
}

/// Flip a single voxel cell of an already-inserted voxel collider **in place**,
/// rebuilding its shape and keeping the same `ColliderHandleRaw`.
///
/// `solid` is treated as boolean (non-zero = solid). The world must hold the
/// voxel source grid for `handle` (i.e. the collider was built from
/// `collider_builder_create_voxel*`). Out-of-range coordinates are a no-op that
/// still returns `Bool::TRUE` (nothing to update). If the cell did not change,
/// the collider is left untouched (no rebuild). When the last solid cell is
/// removed and the grid becomes empty, the collider is removed from the world
/// and its handle becomes invalid — callers should drop their reference.
///
/// # Safety
/// `world` must be a valid pointer returned by `world_create`.
#[unsafe(no_mangle)]
pub extern "C" fn collider_voxel_cell_at_point(
    world: *const WorldHandle,
    collider: ColliderHandleRaw,
    point: Vec3,
    out_block: *mut VoxelCoord,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !vec3_finite(point) {
            set_error(ERR_INVALID_ARGUMENT, "invalid point");
            return Bool::FALSE;
        }

        let Some(cache) = world.inner.voxel_grids.get(&collider) else {
            set_error(ERR_UNSUPPORTED, "collider is not a voxel collider");
            if let Some(out) = unsafe { out_block.as_mut() } {
                *out = VoxelCoord::default();
            }
            return Bool::FALSE;
        };

        let g = &cache.grid;
        let ix = ((point.x - g.origin.x) / g.voxel_size_x).floor() as i64;
        let iy = ((point.y - g.origin.y) / g.voxel_size_y).floor() as i64;
        let iz = ((point.z - g.origin.z) / g.voxel_size_z).floor() as i64;
        if ix < 0
            || iy < 0
            || iz < 0
            || ix as usize >= g.size_x
            || iy as usize >= g.size_y
            || iz as usize >= g.size_z
        {
            if let Some(out) = unsafe { out_block.as_mut() } {
                *out = VoxelCoord::default();
            }
            return Bool::FALSE;
        }

        if let Some(out) = unsafe { out_block.as_mut() } {
            *out = VoxelCoord {
                found: Bool::TRUE,
                ix,
                iy,
                iz,
                nx: 0.0,
                ny: 0.0,
                nz: 0.0,
            };
        }
        Bool::TRUE
    })
}

/// Read whether a single voxel cell of a voxel collider is solid (non-zero)
/// or empty (zero) without modifying the grid.
///
/// The read counterpart of `collider_voxel_edit`: `edit` writes a cell, this
/// one reads it back. It completes the in-place voxel editing toolkit so the
/// mod no longer has to keep its own mirror copy of the grid just to answer
/// "is this block solid?" — needed for block-break drops / place checks /
/// standing-on-block queries (pair it with `collider_voxel_cell_at_point` to
/// turn a world point into a (ix,iy,iz) and then ask this fn for its state).
///
/// # Output
/// On success `out_solid` is written with the cell's solidity (non-zero if the
/// byte at `(x,y,z)` is non-zero) and the function returns `TRUE`. On a null
/// `world`, a non-voxel collider, or out-of-range coordinates it returns
/// `FALSE` and writes `0` to `out_solid`.
///
/// # Errors
/// Returns `Bool::FALSE` and sets an error code for a null `world`, or a
/// `collider` that is not backed by a voxel grid (out-of-range coordinates use
/// `ERR_INVALID_ARGUMENT`).
#[unsafe(no_mangle)]
pub extern "C" fn collider_voxel_read_cell(
    world: *const WorldHandle,
    collider: ColliderHandleRaw,
    x: i64,
    y: i64,
    z: i64,
    out_solid: *mut u8,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            if let Some(out) = unsafe { out_solid.as_mut() } {
                *out = 0;
            }
            return Bool::FALSE;
        };

        let Some(cache) = world.inner.voxel_grids.get(&collider) else {
            set_error(ERR_UNSUPPORTED, "collider is not a voxel collider");
            if let Some(out) = unsafe { out_solid.as_mut() } {
                *out = 0;
            }
            return Bool::FALSE;
        };

        let g = &cache.grid;
        if x < 0
            || y < 0
            || z < 0
            || x as usize >= g.size_x
            || y as usize >= g.size_y
            || z as usize >= g.size_z
        {
            set_error(ERR_INVALID_ARGUMENT, "cell coordinate out of range");
            if let Some(out) = unsafe { out_solid.as_mut() } {
                *out = 0;
            }
            return Bool::FALSE;
        }

        let plane = g.size_x * g.size_z;
        let index = (y as usize) * plane + (z as usize) * g.size_x + (x as usize);
        let solid = *g.voxels.get(index).unwrap_or(&0) != 0;

        if let Some(out) = unsafe { out_solid.as_mut() } {
            *out = u8::from(solid);
        }
        Bool::TRUE
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn collider_voxel_edit(
    world: *mut WorldHandle,
    handle: ColliderHandleRaw,
    x: i64,
    y: i64,
    z: i64,
    solid: i32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };

        // ── Phase 5g: terrain dig → soft-body collapse ──────────────────────
        // When a cell is dug (solid set to 0), propagate the removal to every
        // soft body whose voxel grid overlaps that world-space cell. We compute
        // the dug cell's world-center from the collider grid (immutable borrow
        // first), then release that borrow before mutating soft bodies (the
        // two live in disjoint fields of `world.inner`).
        // Snapshot the dug cell's world centre before the mutable cache
        // borrow below (Phase 5g pattern).
        let dig_center = if solid == 0 {
            if let Some(cache) = world.inner.voxel_grids.get(&handle) {
                let g = &cache.grid;
                Some(Vec3 {
                    x: g.origin.x + (x as f64 + 0.5) * g.voxel_size_x,
                    y: g.origin.y + (y as f64 + 0.5) * g.voxel_size_y,
                    z: g.origin.z + (z as f64 + 0.5) * g.voxel_size_z,
                })
            } else {
                None
            }
        } else {
            None
        };
        if solid == 0
            && let Some(wc) = dig_center
        {
            crate::rapier::soft_body::propagate_dig_to_soft_bodies(world, wc);
        }

        let Some(cache) = world.inner.voxel_grids.get_mut(&handle) else {
            set_error(
                ERR_UNSUPPORTED,
                "collider is not a voxel collider (no source grid)",
            );
            return Bool::FALSE;
        };

        let changed = cache.grid.set_cell(x, y, z, solid != 0);
        if !changed {
            return Bool::TRUE;
        }

        // Phase 37: voxel-dig → grain spawn. After a real dig (changed=true),
        // drop one grain at the dug cell's world centre into the linked
        // granular body, if any. `dig_center` was snapshot before the mutable
        // cache borrow; granular bodies live in a disjoint field of
        // `world.inner`.
        if solid == 0
            && let Some(wc) = dig_center
            && let Some((gid, gm, gr)) = world.inner.granular_dig_spawn
            && let Some(body) = world.inner.granular_bodies.get_mut(gid as usize)
        {
            body.add_particle(
                rapier3d::math::Vector::new(wc.x, wc.y, wc.z),
                rapier3d::math::Vector::ZERO,
                gm,
                gr,
            );
        }

        match cache.rebuild() {
            Some(builder) => {
                let collider_handle = unpack_collider_handle(handle);
                if let Some(collider) = world.inner.colliders.get_mut(collider_handle) {
                    // rapier 0.36 removed SharedShape::wrap(Arc<dyn Shape>);
                    // SharedShape::new accepts any impl Shape, and Box<dyn Shape> satisfies it.
                    // So clone the built collider's own SharedShape directly (Arc sharing, no copy).
                    collider.set_shape(builder.shape.clone());
                    Bool::TRUE
                } else {
                    set_error(ERR_NOT_FOUND, "collider not found");
                    Bool::FALSE
                }
            }
            // Grid is now empty: remove the collider and its cache entry.
            None => {
                world.inner.voxel_grids.remove(&handle);
                world
                    .inner
                    .colliders
                    .remove(
                        unpack_collider_handle(handle),
                        &mut world.inner.islands,
                        &mut world.inner.bodies,
                        &mut world.inner.upstream_soft_bodies,
                        true,
                    )
                    .is_some()
                    .into()
            }
        }
    })
}

/// Overwrite the entire voxel grid of an already-inserted voxel collider **in
/// place**, rebuilding its shape and keeping the same `ColliderHandleRaw`.
///
/// This is the bulk counterpart of `collider_voxel_edit` for chunk reloads /
/// regeneration: pass the full grid plus the same voxel sizing, origin, and
/// build options used at creation time. When the new grid is empty the
/// collider is removed (its handle becomes invalid).
///
/// # Safety
/// `voxels` must point to at least `size_x * size_y * size_z` readable bytes
/// for the duration of the call. `world` must be a valid `world_create` handle.
#[unsafe(no_mangle)]
pub extern "C" fn collider_set_voxels(
    world: *mut WorldHandle,
    handle: ColliderHandleRaw,
    voxels: *const u8,
    size_x: u32,
    size_y: u32,
    size_z: u32,
    voxel_size_x: f64,
    voxel_size_y: f64,
    voxel_size_z: f64,
    origin: Vec3,
    mode: u32,
    dynamic_body: i32,
    small_voxel_limit: u32,
    mesh_voxel_limit: u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if voxels.is_null() {
            set_error(ERR_NULL_POINTER, "voxels is null");
            return Bool::FALSE;
        }
        if size_x == 0
            || size_y == 0
            || size_z == 0
            || !voxel_size_x.is_finite()
            || voxel_size_x <= 0.0
            || !voxel_size_y.is_finite()
            || voxel_size_y <= 0.0
            || !voxel_size_z.is_finite()
            || voxel_size_z <= 0.0
            || !origin.x.is_finite()
            || !origin.y.is_finite()
            || !origin.z.is_finite()
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid voxel grid arguments");
            return Bool::FALSE;
        }
        let Some(len) = (size_x as usize)
            .checked_mul(size_y as usize)
            .and_then(|xy| xy.checked_mul(size_z as usize))
        else {
            set_error(ERR_CAPACITY, "voxel grid size overflow");
            return Bool::FALSE;
        };
        if len > MAX_VOXEL_CELLS {
            set_error(ERR_CAPACITY, "voxel grid too large");
            return Bool::FALSE;
        }

        let voxels = unsafe { slice::from_raw_parts(voxels, len) }.to_vec();
        let options = VoxelColliderOptions {
            mode,
            dynamic_body: Bool((dynamic_body != 0) as u8),
            small_voxel_limit,
            mesh_voxel_limit,
        };
        let grid = OwnedVoxelGrid {
            voxels,
            size_x: size_x as usize,
            size_y: size_y as usize,
            size_z: size_z as usize,
            voxel_size_x,
            voxel_size_y,
            voxel_size_z,
            origin,
        };

        match build_voxel_collider(&grid.as_grid(), options) {
            Some(builder) => {
                let collider_handle = unpack_collider_handle(handle);
                if let Some(collider) = world.inner.colliders.get_mut(collider_handle) {
                    // rapier 0.36 removed SharedShape::wrap(Arc<dyn Shape>);
                    // SharedShape::new accepts any impl Shape, and Box<dyn Shape> satisfies it.
                    // So clone the built collider's own SharedShape directly (Arc sharing, no copy).
                    collider.set_shape(builder.shape.clone());
                    // Keep the cache in sync so later single-cell edits work.
                    world
                        .inner
                        .voxel_grids
                        .insert(handle, VoxelCache { grid, options });
                    Bool::TRUE
                } else {
                    set_error(ERR_NOT_FOUND, "collider not found");
                    Bool::FALSE
                }
            }
            // New grid empty: remove the collider and its cache entry.
            None => {
                world.inner.voxel_grids.remove(&handle);
                world
                    .inner
                    .colliders
                    .remove(
                        unpack_collider_handle(handle),
                        &mut world.inner.islands,
                        &mut world.inner.bodies,
                        &mut world.inner.upstream_soft_bodies,
                        true,
                    )
                    .is_some()
                    .into()
            }
        }
    })
}

/// Output of `collider_voxel_ray_pick`: the voxel cell coordinate that a ray
/// hit on a voxel collider, plus the surface normal at the hit (so the caller
/// can derive the adjacent cell for "place on face").
///
/// `found` is `FALSE` when the ray missed, hit a different collider, or the
/// resolved cell is out of the grid bounds.
///
/// Layout (C ABI, read by Java via `Unsafe`):
/// `found` @0 (u8), `ix` @8, `iy` @16, `iz` @24 (i64),
/// `nx` @32, `ny` @40, `nz` @48 (f64). `SIZEOF` = 56.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct VoxelCoord {
    pub found: Bool,
    pub ix: i64,
    pub iy: i64,
    pub iz: i64,
    pub nx: f64,
    pub ny: f64,
    pub nz: f64,
}

/// Cast a ray restricted to a single voxel collider and resolve the hit back
/// to the voxel cell coordinate in that collider's local grid.
///
/// Pairs with `collider_voxel_edit`: pick the cell a player's ray points at,
/// then flip it. `origin` / `direction` / `max_toi` / `solid` mirror
/// `query_cast_ray`. Returns `TRUE` and fills `out_block` only when the ray
/// actually hit `collider` (a voxel collider with a retained source grid).
///
/// # Safety
/// `world` must be a valid `world_create` handle; `out_block` may be null or
/// must point to writable space for one `VoxelCoord`.
#[unsafe(no_mangle)]
pub extern "C" fn collider_voxel_ray_pick(
    world: *const WorldHandle,
    collider: ColliderHandleRaw,
    origin: Vec3,
    direction: Vec3,
    max_toi: f64,
    solid: Bool,
    out_block: *mut VoxelCoord,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !vec3_finite(origin) || !vec3_finite(direction) || !max_toi.is_finite() || max_toi < 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid ray parameters");
            return Bool::FALSE;
        }

        let hit = crate::rapier::query::query_cast_ray_impl(
            &world.inner,
            origin,
            direction,
            max_toi,
            solid,
            QueryFilterDesc::default(),
        );
        if hit.collider == 0 || hit.collider != collider {
            if let Some(out) = unsafe { out_block.as_mut() } {
                *out = VoxelCoord::default();
            }
            return Bool::FALSE;
        }

        let Some(cache) = world.inner.voxel_grids.get(&collider) else {
            set_error(ERR_UNSUPPORTED, "collider is not a voxel collider");
            if let Some(out) = unsafe { out_block.as_mut() } {
                *out = VoxelCoord::default();
            }
            return Bool::FALSE;
        };

        let g = &cache.grid;
        // Nudge the hit point a hair *into* the hit cell — i.e. opposite the
        // surface normal — so a ray that lands on a cell *face* (the common
        // case: the player aims at a block from outside) resolves to that
        // cell instead of the empty space just past it. A nudge along the ray
        // direction would push past the surface into the adjacent (or
        // out-of-bounds) cell.
        let eps = 1e-4;
        let point = Vec3 {
            x: origin.x + direction.x * hit.time_of_impact - hit.normal.x * eps,
            y: origin.y + direction.y * hit.time_of_impact - hit.normal.y * eps,
            z: origin.z + direction.z * hit.time_of_impact - hit.normal.z * eps,
        };
        let ix = ((point.x - g.origin.x) / g.voxel_size_x).floor() as i64;
        let iy = ((point.y - g.origin.y) / g.voxel_size_y).floor() as i64;
        let iz = ((point.z - g.origin.z) / g.voxel_size_z).floor() as i64;
        if ix < 0
            || iy < 0
            || iz < 0
            || ix as usize >= g.size_x
            || iy as usize >= g.size_y
            || iz as usize >= g.size_z
        {
            if let Some(out) = unsafe { out_block.as_mut() } {
                *out = VoxelCoord::default();
            }
            return Bool::FALSE;
        }

        if let Some(out) = unsafe { out_block.as_mut() } {
            *out = VoxelCoord {
                found: Bool::TRUE,
                ix,
                iy,
                iz,
                nx: hit.normal.x,
                ny: hit.normal.y,
                nz: hit.normal.z,
            };
        }
        Bool::TRUE
    })
}
