//! Minecraft terrain snapshot decoding -> per-material greedy merge -> collider builders.
//!
//! The layout matches the Java side `TerrainChunkSnapshot.capture` (little-endian, one contiguous block):
//! ```text
//! i32 magic "TSNP", i32 sectionCount, i32 minSectionY,
//! i32 materialCount, [f64; 3] * materialCount,            density / friction / restitution
//! i32 paletteCount, (i32 stateId, i32 materialIndex) * paletteCount,
//! i32 nonFullCount, [i32 stateId, i32 boxCount, [f64; 6] * boxCount] * nonFullCount,
//! sectionCount raw MC section blobs
//! ```
//!
//! A section blob is exactly MC's `PalettedContainer.write` output: u8 bits + palette + varint longCount + long[].
//! bits==0 is a single-value section (one varint only), 1..8 is an explicit palette, >=9 uses the global palette (no palette in the stream).
//!
//! Decoding happens once on the main thread and each cell is routed into a per-material boolean grid over the whole chunk; threads only do the greedy merge,
//! one material per thread. The material key is friction/restitution only, so blocks that differ only in density stay in one merged collider. The collider then
//! receives the volume-weighted mean of those densities (total mass over total volume), not a per-block density and not a center of mass.

use std::collections::{HashMap, HashSet};

use rayon::prelude::*;

use rapier3d::math::{Pose, Vector};
use rapier3d::prelude::{ColliderBuilder, SharedShape};

use crate::rapier::error::{
    ERR_CAPACITY, ERR_INTERNAL, ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, clear_error,
    ffi_guard, set_error,
};
use crate::rapier::ffi::ColliderBuilderHandle;
use crate::rapier::registry::register_builder;

pub const MAGIC: i32 = 0x5453_4E50; // "TSNP"

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BlockMaterial {
    pub density: f64,
    pub friction: f64,
    pub restitution: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Aabb {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

#[derive(Debug, Default)]
pub struct ChunkHeader {
    pub section_count: u32,
    pub min_section_y: i32,
    pub non_full_boxes: HashMap<i32, Vec<Aabb>>,
    pub sections_offset: usize,
}

struct Cursor<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Cursor<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    fn i32(&mut self) -> Result<i32, &'static str> {
        let end = self.pos.checked_add(4).ok_or("offset overflow")?;
        let bytes = self
            .data
            .get(self.pos..end)
            .ok_or("unexpected end of chunk snapshot")?;
        self.pos = end;
        Ok(i32::from_le_bytes(bytes.try_into().unwrap()))
    }

    fn f64(&mut self) -> Result<f64, &'static str> {
        let end = self.pos.checked_add(8).ok_or("offset overflow")?;
        let bytes = self
            .data
            .get(self.pos..end)
            .ok_or("unexpected end of chunk snapshot")?;
        self.pos = end;
        Ok(f64::from_le_bytes(bytes.try_into().unwrap()))
    }

    /// MC varint (low bits first, 7 bits per byte)
    fn varint(&mut self) -> Result<i32, &'static str> {
        let mut value = 0u32;
        for shift in (0..35).step_by(7) {
            let byte = *self.data.get(self.pos).ok_or("unexpected end of varint")?;
            self.pos += 1;
            value |= ((byte & 0x7F) as u32) << shift;
            if byte & 0x80 == 0 {
                return Ok(value as i32);
            }
        }
        Err("varint too long")
    }
}

/// Decodes the snapshot header: magic + section info + incomplete-block table.
/// The material table no longer travels with the chunk; Java pushes it once after a datapack load (see [`set_global_tables`]).
pub fn read_header(data: &[u8]) -> Result<(ChunkHeader, MaterialTable), &'static str> {
    read_header_with(data, None)
}

/// Same as [`read_header`], but the material table can be supplied by the caller.
///
/// `None` falls through to the process-global table, which is what the legacy
/// `terrain_collider_builder_create` path does. The `world_*` entry points pass
/// the world's own table, so two worlds can hold different materials.
pub fn read_header_with(
    data: &[u8],
    materials: Option<MaterialTable>,
) -> Result<(ChunkHeader, MaterialTable), &'static str> {
    let mut cursor = Cursor::new(data);
    if cursor.i32()? != MAGIC {
        return Err("bad magic: not a Minecraft terrain snapshot");
    }

    let mut header = ChunkHeader {
        section_count: cursor.i32()? as u32,
        min_section_y: cursor.i32()?,
        ..Default::default()
    };

    // No materials, no collider: either the caller passed a table or the global
    // slot has one.
    let materials = materials
        .or_else(global_tables)
        .ok_or("global material tables are not set")?;

    let non_full_count = cursor.i32()?;
    header
        .non_full_boxes
        .reserve(non_full_count.max(0) as usize);
    for _ in 0..non_full_count {
        let state_id = cursor.i32()?;
        let box_count = cursor.i32()?.max(0) as usize;
        let mut boxes = Vec::with_capacity(box_count);
        for _ in 0..box_count {
            boxes.push(Aabb {
                min: [cursor.f64()?, cursor.f64()?, cursor.f64()?],
                max: [cursor.f64()?, cursor.f64()?, cursor.f64()?],
            });
        }
        header.non_full_boxes.insert(state_id, boxes);
    }

    header.sections_offset = cursor.pos;
    Ok((header, materials))
}

/// In-packet material table: one material per 3 f64 (density/friction/restitution).
#[derive(Debug, Default, Clone)]
pub struct MaterialTable {
    entries: Vec<BlockMaterial>,
    /// Block-state id -> material index (the global palette, pushed over whole once Java has built it)
    palette: Vec<i32>,
}

impl MaterialTable {
    /// entries: one material per 3 f64; palette: block-state id -> material index.
    pub fn from_parts(entries: Vec<BlockMaterial>, palette: Vec<i32>) -> Self {
        Self { entries, palette }
    }

    pub fn get(&self, index: u32) -> Option<BlockMaterial> {
        self.entries.get(index as usize).copied()
    }

    /// State ids index the global palette directly (the chunk no longer carries a pairing table)
    pub fn material_of(&self, _header: &ChunkHeader, state_id: i32) -> Option<BlockMaterial> {
        if state_id < 0 {
            return None;
        }
        let index = *self.palette.get(state_id as usize)?;
        if index < 0 {
            return None; // Negative = air / a block with no collision shape; this cell takes no part
        }
        self.get(index as u32)
    }
}

/// The process-global table read by the world-less published path
/// (`terrain_collider_builder_create`).
///
/// `set_global_tables(pointer)` and `read_header(data)` have no world parameter,
/// so this slot cannot be per-world: it is process-wide and last-writer-wins.
/// `world_set_global_tables(world, pointer)` publishes to this slot **as well
/// as** to that world, so the published setter -> builder pair works through the
/// C ABI, while the additive `world_terrain_collider_builder_create` serves the
/// same world's own copy so two worlds stay independent. Moving the legacy pair
/// onto a world parameter is a published-ABI change (see AGENTS.md hard rules).
static GLOBAL_TABLES: std::sync::Mutex<Option<MaterialTable>> = std::sync::Mutex::new(None);

/// Hard upper bounds on the shared terrain material table.
///
/// The table header comes from the host, so its counts are untrusted input: an
/// `i32` that the native side never validated would otherwise size the vectors
/// and the read loop. 4k materials and 64k palette entries are far above any
/// real resource pack.
pub const MPS_MAX_GLOBAL_MATERIALS: usize = 4096;
pub const MPS_MAX_GLOBAL_PALETTE: usize = 65536;

fn global_tables() -> Option<MaterialTable> {
    match GLOBAL_TABLES.lock() {
        Ok(guard) => guard.clone(),
        Err(_) => {
            // A panic while the table was held would otherwise degrade every
            // later chunk to "no materials" while reporting success.
            set_error(
                ERR_INTERNAL,
                "minecraft terrain material table lock is poisoned",
            );
            None
        }
    }
}

/// Pointer layout (written by the Java `TerrainMaterialTable.publishSharedTable`):
/// `+0 i32 material count`, `+4 i32 palette length`, `+8: 24 x count bytes (one material per 3 f64)`,
/// followed by `4 x length bytes (block-state id -> material index)`.
///
/// Java frees the old block when it swaps tables, so this must **copy** the data and never keep the pointer.
///
/// # Safety
///
/// `pointer` must address a readable block with the layout above and the correct length.
pub unsafe fn set_global_tables(pointer: *const u8) -> bool {
    let Some(table) = (unsafe { parse_tables(pointer) }) else {
        return false;
    };
    match GLOBAL_TABLES.lock() {
        Ok(mut guard) => {
            *guard = Some(table);
            true
        }
        Err(_) => {
            set_error(
                ERR_INTERNAL,
                "minecraft terrain material table lock is poisoned",
            );
            false
        }
    }
}

/// Stores the table on one world **and** publishes it to the process-global slot.
///
/// The per-world copy is what makes islands independent (two servers in one
/// process each keep their own materials through
/// [`world_terrain_collider_builder_create`]). The process-global copy is the one
/// read by the published, world-less [`terrain_collider_builder_create`], so a
/// host that pushes its table here can keep using the legacy builder instead of
/// receiving "global material tables are not set".
///
/// The global slot is process-wide and last-writer-wins: after several worlds
/// have called this, the legacy builder sees the most recently published table.
/// Multi-world hosts that need isolation must build through
/// [`world_terrain_collider_builder_create`].
///
/// Additive companion to [`set_global_tables`]: the published
/// `set_global_tables(pointer)` signature stays as it is.
///
/// # Safety
///
/// `world` must be a pointer from `world_create` and not yet destroyed;
/// `pointer` must address a readable block with the layout above.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_global_tables(
    world: *mut crate::rapier::ffi::types::WorldHandle,
    pointer: *const u8,
) -> crate::rapier::ffi::Bool {
    crate::rapier::error::ffi_guard(crate::rapier::ffi::Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { crate::rapier::ffi::types::world_mut(world) })
        else {
            set_error(ERR_NULL_POINTER, "world is null");
            return crate::rapier::ffi::Bool::FALSE;
        };
        let Some(table) = (unsafe { parse_tables(pointer) }) else {
            return crate::rapier::ffi::Bool::FALSE;
        };
        // Publish the world-less path first: if that slot is poisoned there is no
        // point keeping a per-world copy the legacy builder cannot see, and the
        // caller must know the table did not become reachable through
        // `terrain_collider_builder_create`.
        match GLOBAL_TABLES.lock() {
            Ok(mut guard) => *guard = Some(table.clone()),
            Err(_) => {
                set_error(
                    ERR_INTERNAL,
                    "minecraft terrain material table lock is poisoned",
                );
                return crate::rapier::ffi::Bool::FALSE;
            }
        }
        match world.inner.minecraft_tables.lock() {
            Ok(mut guard) => {
                *guard = Some(table);
                clear_error();
                crate::rapier::ffi::Bool::TRUE
            }
            Err(_) => {
                set_error(
                    ERR_INTERNAL,
                    "minecraft terrain material table lock is poisoned",
                );
                crate::rapier::ffi::Bool::FALSE
            }
        }
    })
}

/// Parses the host-supplied table block; shared by the global and per-world setters.
///
/// # Safety
///
/// `pointer` must address a readable block with the layout documented on
/// [`set_global_tables`] (or be null, which returns `None`).
unsafe fn parse_tables(pointer: *const u8) -> Option<MaterialTable> {
    if pointer.is_null() {
        return None;
    }
    unsafe {
        let material_count =
            i32::from_le_bytes(std::slice::from_raw_parts(pointer, 4).try_into().unwrap()).max(0)
                as usize;
        let palette_len = i32::from_le_bytes(
            std::slice::from_raw_parts(pointer.add(4), 4)
                .try_into()
                .unwrap(),
        )
        .max(0) as usize;

        // Reject absurd counts before the first read: the header is host-supplied
        // and a corrupt one would otherwise drive a multi-GB allocation and a
        // read loop far past the end of the buffer.
        if material_count > MPS_MAX_GLOBAL_MATERIALS || palette_len > MPS_MAX_GLOBAL_PALETTE {
            set_error(
                ERR_CAPACITY,
                "minecraft terrain material table exceeds MPS_MAX_GLOBAL_MATERIALS / MPS_MAX_GLOBAL_PALETTE",
            );
            return None;
        }

        let mut entries = Vec::with_capacity(material_count);
        for i in 0..material_count {
            let base = pointer.add(8 + i * 24);
            let read = |offset: usize| {
                f64::from_le_bytes(
                    std::slice::from_raw_parts(base.add(offset), 8)
                        .try_into()
                        .unwrap(),
                )
            };
            entries.push(BlockMaterial {
                density: read(0),
                friction: read(8),
                restitution: read(16),
            });
        }

        let palette_base = pointer.add(8 + material_count * 24);
        let mut palette = Vec::with_capacity(palette_len);
        for i in 0..palette_len {
            let value = i32::from_le_bytes(
                std::slice::from_raw_parts(palette_base.add(i * 4), 4)
                    .try_into()
                    .unwrap(),
            );
            palette.push(value);
        }

        Some(MaterialTable::from_parts(entries, palette))
    }
}

/// Material key (friction/restitution only).
///
/// Density is deliberately absent: splitting a merge on density would change how many colliders a
/// chunk produces. A merged box may therefore contain several densities; the builder turns those
/// into one volume-weighted equivalent density instead.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct MaterialKey {
    pub friction: u64,
    pub restitution: u64,
}

impl MaterialKey {
    pub fn of(material: BlockMaterial) -> Self {
        Self {
            friction: material.friction.to_bits(),
            restitution: material.restitution.to_bits(),
        }
    }

    pub fn to_pair(self) -> (f64, f64) {
        (
            f64::from_bits(self.friction),
            f64::from_bits(self.restitution),
        )
    }
}

#[derive(Debug, Clone)]
pub struct MaterialBoxes {
    pub friction: f64,
    pub restitution: f64,
    /// Volume-weighted equivalent density of every block in this group, or `None` when no block
    /// contributed a finite density greater than zero. `None` leaves the collider at the builder
    /// default, which is the behavior from before density was applied.
    ///
    /// This is `sum(volume * density) / sum(volume)`. It is not a center of mass and not an inertia
    /// tensor: those need the merge split apart, which this path does not do.
    pub density: Option<f64>,
    pub boxes: Vec<Aabb>,
}

/// Decoded metadata for one section (16 blocks tall).
struct SectionMeta {
    bits: usize,
    palette: Vec<i32>,
    longs_offset: usize,
    long_count: usize,
    /// Global palette: the values are block-state ids; the stream carries no palette section
    global: bool,
}

impl SectionMeta {
    fn per_long(&self) -> usize {
        (64 / self.bits.max(1)).max(1)
    }

    fn mask(&self) -> u64 {
        if self.bits >= 64 {
            u64::MAX
        } else {
            (1u64 << self.bits) - 1
        }
    }

    /// Palette/global index for this cell (returns -1 when decoding runs past the end).
    #[inline]
    fn value(&self, data: &[u8], cell: usize) -> i32 {
        if self.long_count == 0 {
            // Single-value section: the storage is always 0, so every cell points at palette entry 0 (which holds the block-state id)
            return if self.palette.is_empty() { -1 } else { 0 };
        }
        let per_long = self.per_long();
        let long_index = cell / per_long;
        if long_index >= self.long_count {
            return -1;
        }
        let offset = (cell % per_long) * self.bits;
        let base = self.longs_offset + long_index * 8;
        let Some(bytes) = data.get(base..base + 8) else {
            return -1;
        };
        // MC writes longs through FriendlyByteBuf, and netty defaults to big-endian
        let word = u64::from_be_bytes(bytes.try_into().unwrap());
        ((word >> offset) & self.mask()) as i32
    }
}

/// A boolean grid over the whole chunk: stride = x + z*16 + y*256, with y starting at min_y.
///
/// `mass` and `volume` accumulate only the full cells of this material group. They are inputs to
/// one volume-weighted equivalent density for the whole merged collider, not a center of mass.
pub struct Grid {
    min_y: i32,
    height: usize,
    cells: Vec<bool>,
    /// Sum of `cell volume * density` over cells whose density was usable.
    mass: f64,
    /// Sum of cell volumes that contributed to `mass`.
    volume: f64,
}

impl Grid {
    fn new(min_y: i32, height: usize) -> Self {
        Self {
            min_y,
            height,
            cells: vec![false; 16 * 16 * height],
            mass: 0.0,
            volume: 0.0,
        }
    }

    /// Fold one full cell into the equivalent-density totals.
    ///
    /// A full cell is one cubic metre. A density that is missing, non-finite, or not greater than
    /// zero adds nothing, so the collider keeps the pre-density behavior when every cell is like
    /// that.
    fn accumulate(&mut self, density: f64) {
        if density.is_finite() && density > 0.0 {
            self.mass += density;
            self.volume += 1.0;
        }
    }

    #[inline]
    fn set(&mut self, x: usize, y: i32, z: usize) {
        let row = (y - self.min_y) as usize;
        if row >= self.height {
            return;
        }
        self.cells[x + z * 16 + row * 256] = true;
    }
}

/// Reads each section header (bits / palette / long-array position) and collects material keys from the palettes.
fn read_sections(
    data: &[u8],
    header: &ChunkHeader,
    table: &MaterialTable,
) -> Result<(Vec<SectionMeta>, Vec<MaterialKey>), &'static str> {
    let mut cursor = Cursor::new(data);
    cursor.pos = header.sections_offset;
    let mut metas = Vec::with_capacity(header.section_count as usize);
    let mut keys: Vec<MaterialKey> = Vec::new();

    for _ in 0..header.section_count {
        let bits = *cursor.data.get(cursor.pos).ok_or("unexpected end (bits)")? as usize;
        cursor.pos += 1;

        let mut palette: Vec<i32> = Vec::new();
        if bits == 0 {
            // Single-value section: one varint (the value itself), no size prefix
            palette.push(cursor.varint()?);
        } else if bits <= 8 {
            let palette_len = cursor.varint()?.max(0) as usize;
            palette.reserve(palette_len);
            for _ in 0..palette_len {
                palette.push(cursor.varint()?);
            }
        }

        // MC's Data::write = writeByte(bits) + palette.write + writeLongArray,
        // and writeLongArray always writes a varint length (even for length 0), so one must be read unconditionally here
        let long_count = cursor.varint()?.max(0) as usize;
        let longs_offset = cursor.pos;
        cursor.pos = cursor
            .pos
            .checked_add(long_count * 8)
            .ok_or("offset overflow")?;
        if cursor.pos > cursor.data.len() {
            return Err("unexpected end (longs)");
        }

        for state_id in &palette {
            if let Some(material) = table.material_of(header, *state_id) {
                let key = MaterialKey::of(material);
                if !keys.contains(&key) {
                    keys.push(key);
                }
            }
        }

        metas.push(SectionMeta {
            bits,
            palette,
            longs_offset,
            long_count,
            global: bits >= 9,
        });
    }

    Ok((metas, keys))
}

/// Main thread: decode the whole chunk and route each cell into the per-material grids (one chunk-wide boolean array per material).
pub fn extract_grids(
    data: &[u8],
) -> Result<
    (
        Vec<MaterialKey>,
        Vec<Grid>,
        Vec<Vec<Aabb>>,
        Vec<f64>,
        Vec<f64>,
        i32,
        usize,
    ),
    &'static str,
> {
    extract_grids_with(data, None)
}

/// Same as [`extract_grids`] with an explicit material table (`None` = global).
///
/// The two `Vec<f64>` after the incomplete-block boxes are, per material group, the mass and the
/// volume of those boxes. Together with [`Grid`]'s own totals they make one volume-weighted
/// equivalent density. Neither vector is a center of mass.
pub fn extract_grids_with(
    data: &[u8],
    materials: Option<MaterialTable>,
) -> Result<
    (
        Vec<MaterialKey>,
        Vec<Grid>,
        Vec<Vec<Aabb>>,
        Vec<f64>,
        Vec<f64>,
        i32,
        usize,
    ),
    &'static str,
> {
    let (header, table) = read_header_with(data, materials)?;
    let min_y = header.min_section_y * 16;
    let height = header.section_count as usize * 16;
    let (metas, mut keys) = read_sections(data, &header, &table)?;

    // A global-palette section reveals no materials from its palette, so the used state ids must be decoded first (rare)
    for meta in &metas {
        if !meta.global || meta.long_count == 0 {
            continue;
        }
        let mut seen: HashSet<i32> = HashSet::new();
        for cell in 0..4096usize {
            let value = meta.value(data, cell);
            if value >= 0 {
                seen.insert(value);
            }
        }
        for state_id in seen {
            if let Some(material) = table.material_of(&header, state_id) {
                let key = MaterialKey::of(material);
                if !keys.contains(&key) {
                    keys.push(key);
                }
            }
        }
    }

    let mut grids: Vec<Grid> = keys.iter().map(|_| Grid::new(min_y, height)).collect();
    // Incomplete blocks skip the boolean grid: translated to their cell position they go straight into the same collider.
    // Their volume still feeds the same equivalent density; the boxes themselves are unchanged.
    let mut extra: Vec<Vec<Aabb>> = keys.iter().map(|_| Vec::new()).collect();
    let mut extra_mass: Vec<f64> = vec![0.0; keys.len()];
    let mut extra_volume: Vec<f64> = vec![0.0; keys.len()];

    // The single decode, routing each cell
    for (section, meta) in metas.iter().enumerate() {
        if meta.long_count == 0 && meta.palette.is_empty() {
            continue;
        }
        let section_y = min_y + (section as i32) * 16;

        let mut targets: Vec<usize> = vec![usize::MAX; meta.palette.len()];
        let mut densities: Vec<f64> = vec![f64::NAN; meta.palette.len()];
        let mut shape_boxes: Vec<Option<&Vec<Aabb>>> = vec![None; meta.palette.len()];
        for (i, state_id) in meta.palette.iter().enumerate() {
            if let Some(material) = table.material_of(&header, *state_id) {
                let key = MaterialKey::of(material);
                if let Some(slot) = keys.iter().position(|k| *k == key) {
                    targets[i] = slot;
                }
                densities[i] = material.density;
            }
            shape_boxes[i] = header.non_full_boxes.get(state_id);
        }

        for cell in 0..4096usize {
            let raw = meta.value(data, cell);
            if raw < 0 {
                continue;
            }
            let (slot, density, local_boxes) = if meta.global {
                let Some(material) = table.material_of(&header, raw) else {
                    continue;
                };
                let key = MaterialKey::of(material);
                let Some(slot) = keys.iter().position(|k| *k == key) else {
                    continue;
                };
                (slot, material.density, header.non_full_boxes.get(&raw))
            } else {
                let index = raw as usize;
                if index >= targets.len() {
                    continue;
                }
                (targets[index], densities[index], shape_boxes[index])
            };
            if slot == usize::MAX {
                continue;
            }

            let x = cell & 15;
            let z = (cell >> 4) & 15;
            let y = (cell >> 8) & 15;
            match local_boxes {
                Some(list) => {
                    let base_y = (section_y + y as i32) as f64;
                    // Same rule as a full cell: only a finite density above zero counts, and the
                    // volume is the shape boxes themselves, not the whole cubic metre.
                    let mut shape_volume = 0.0;
                    for local in list {
                        let dx = local.max[0] - local.min[0];
                        let dy = local.max[1] - local.min[1];
                        let dz = local.max[2] - local.min[2];
                        if dx > 0.0 && dy > 0.0 && dz > 0.0 {
                            shape_volume += dx * dy * dz;
                        }
                        extra[slot].push(Aabb {
                            min: [
                                x as f64 + local.min[0],
                                base_y + local.min[1],
                                z as f64 + local.min[2],
                            ],
                            max: [
                                x as f64 + local.max[0],
                                base_y + local.max[1],
                                z as f64 + local.max[2],
                            ],
                        });
                    }
                    if density.is_finite() && density > 0.0 && shape_volume > 0.0 {
                        extra_mass[slot] += shape_volume * density;
                        extra_volume[slot] += shape_volume;
                    }
                }
                None => {
                    grids[slot].set(x, section_y + y as i32, z);
                    grids[slot].accumulate(density);
                }
            }
        }
    }

    Ok((keys, grids, extra, extra_mass, extra_volume, min_y, height))
}

/// `sum(volume * density) / sum(volume)` when any positive finite density was seen, otherwise `None`.
///
/// `None` means the collider must not call `density()`, so it stays on the builder default. The
/// quotient is an equivalent density of the merged volume. It is not a center of mass.
fn equivalent_density(mass: f64, volume: f64) -> Option<f64> {
    if volume > 0.0 && mass.is_finite() {
        let density = mass / volume;
        if density.is_finite() && density > 0.0 {
            return Some(density);
        }
    }
    None
}

/// Multithreaded: each material is greedily merged into boxes over the whole chunk.
pub fn greedy_merge(
    keys: &[MaterialKey],
    grids: Vec<Grid>,
    extra: Vec<Vec<Aabb>>,
    extra_mass: Vec<f64>,
    extra_volume: Vec<f64>,
    min_y: i32,
    _height: usize,
) -> Vec<MaterialBoxes> {
    keys.par_iter()
        .zip(grids.into_par_iter())
        .zip(extra.into_par_iter())
        .zip(extra_mass.into_par_iter())
        .zip(extra_volume.into_par_iter())
        .map(|((((key, grid), extra), extra_mass), extra_volume)| {
            let (friction, restitution) = key.to_pair();
            // Full cells and incomplete-block boxes share one merged collider, so their mass and
            // volume add before the single division. Still not a center of mass.
            let density = equivalent_density(grid.mass + extra_mass, grid.volume + extra_volume);
            let mut boxes = merge_grid(&grid, min_y);
            boxes.extend(extra);
            MaterialBoxes {
                friction,
                restitution,
                density,
                boxes,
            }
        })
        .collect()
}

fn merge_grid(grid: &Grid, min_y: i32) -> Vec<Aabb> {
    let h = grid.height;
    let mut used = vec![false; 16 * 16 * h];
    let mut boxes = Vec::new();
    for y in 0..h {
        for z in 0..16 {
            for x in 0..16 {
                let start = x + z * 16 + y * 256;
                if !grid.cells[start] || used[start] {
                    continue;
                }
                let mut ex = x;
                while ex + 1 < 16
                    && grid.cells[(ex + 1) + z * 16 + y * 256]
                    && !used[(ex + 1) + z * 16 + y * 256]
                {
                    ex += 1;
                }
                let mut ez = z;
                'z: while ez + 1 < 16 {
                    for xx in x..=ex {
                        let i = xx + (ez + 1) * 16 + y * 256;
                        if !grid.cells[i] || used[i] {
                            break 'z;
                        }
                    }
                    ez += 1;
                }
                let mut ey = y;
                'y: while ey + 1 < h {
                    for zz in z..=ez {
                        for xx in x..=ex {
                            let i = xx + zz * 16 + (ey + 1) * 256;
                            if !grid.cells[i] || used[i] {
                                break 'y;
                            }
                        }
                    }
                    ey += 1;
                }
                for yy in y..=ey {
                    for zz in z..=ez {
                        for xx in x..=ex {
                            used[xx + zz * 16 + yy * 256] = true;
                        }
                    }
                }
                boxes.push(Aabb {
                    min: [x as f64, (min_y + y as i32) as f64, z as f64],
                    max: [
                        (ex + 1) as f64,
                        (min_y + ey as i32 + 1) as f64,
                        (ez + 1) as f64,
                    ],
                });
            }
        }
    }
    boxes
}

/// Produces collider builders straight from a chunk snapshot (no rigid body involved); Java decides what to attach them to.
///
/// Full blocks become the greedily merged large boxes, incomplete blocks keep their own shape boxes, and both go into one compound.
///
/// # Semantic difference from upstream rapier 0.35 (merged from DeepSpace-Studio/mps)
///
/// The original attached its own `ShapeMaterial` to **every sub-shape** (per-shape friction /
/// restitution). rapier 0.36 removed `ShapeMaterial`: a material now lives only on
/// the collider and applies per manifold (see `ColliderMaterial`), so the sub-shapes
/// of a compound can no longer each carry one.
///
/// The way the original semantics are kept here: **each material group returns its own ColliderBuilder**,
/// and the caller attaches them as several colliders of one rigid body. If a compound mixes
/// materials, the older `build_terrain_collider` path only sees the first group's coefficients - so
/// to be correct per material you must use [`build_terrain_colliders`].
///
/// A single-material chunk (the overwhelming majority) behaves exactly like the original.
pub fn build_terrain_collider(data: &[u8]) -> Result<ColliderBuilder, &'static str> {
    build_terrain_collider_with(data, None)
}

/// Same as [`build_terrain_collider`] with an explicit material table (`None` = global).
pub fn build_terrain_collider_with(
    data: &[u8],
    materials: Option<MaterialTable>,
) -> Result<ColliderBuilder, &'static str> {
    let mut builders = build_terrain_colliders_with(data, materials)?;
    // The first group is the largest (`greedy_merge` groups by material in a stable order).
    Ok(builders.remove(0))
}

/// Emits colliders grouped by material: one `ColliderBuilder` per material.
///
/// Under rapier 0.36 this is the only correct way to keep "different blocks, different friction": the material lives
/// on a collider, so different materials must be different colliders. The returned order matches
/// `greedy_merge` (the material group that appears first comes first); an empty input is an error.
pub fn build_terrain_colliders(data: &[u8]) -> Result<Vec<ColliderBuilder>, &'static str> {
    build_terrain_colliders_with(data, None)
}

/// Same as [`build_terrain_colliders`] with an explicit material table (`None` = global).
pub fn build_terrain_colliders_with(
    data: &[u8],
    materials: Option<MaterialTable>,
) -> Result<Vec<ColliderBuilder>, &'static str> {
    let (keys, grids, extra, extra_mass, extra_volume, min_y, height) =
        extract_grids_with(data, materials)?;
    let materials = greedy_merge(&keys, grids, extra, extra_mass, extra_volume, min_y, height);

    let mut out: Vec<ColliderBuilder> = Vec::new();
    for material in materials {
        let mut shapes: Vec<(Pose, SharedShape)> = Vec::new();
        for b in material.boxes {
            let half = Vector::new(
                (b.max[0] - b.min[0]) * 0.5,
                (b.max[1] - b.min[1]) * 0.5,
                (b.max[2] - b.min[2]) * 0.5,
            );
            if half.x <= 0.0 || half.y <= 0.0 || half.z <= 0.0 {
                continue;
            }
            let center = Vector::new(
                (b.min[0] + b.max[0]) * 0.5,
                (b.min[1] + b.max[1]) * 0.5,
                (b.min[2] + b.max[2]) * 0.5,
            );
            shapes.push((
                Pose::from_translation(center),
                SharedShape::cuboid(half.x, half.y, half.z),
            ));
        }
        if shapes.is_empty() {
            continue;
        }
        // The material rides on the collider (the 0.36 model), not on each sub-shape.
        // Density is the volume-weighted equivalent of every block in this merge, not a center of
        // mass. A missing, non-finite, or non-positive density skips the call so the builder keeps
        // its default (the behavior from before density was applied).
        let mut builder = ColliderBuilder::new(SharedShape::compound(shapes))
            .friction(material.friction)
            .restitution(material.restitution);
        if let Some(density) = material.density {
            builder = builder.density(density);
        }
        out.push(builder);
    }

    if out.is_empty() {
        return Err("chunk snapshot has no collision shapes");
    }
    Ok(out)
}

/// Builds collider builders straight from a snapshot in memory owned by Java (no rigid body attached).
///
/// The material table comes from the process-global slot: either the published
/// [`set_global_tables`] or [`world_set_global_tables`] publishes it there. The
/// slot is process-wide and last-writer-wins, so multi-world hosts that need
/// per-world materials use [`world_terrain_collider_builder_create`].
///
/// # Safety
///
/// `data` must address at least `len` readable bytes and stay valid for the duration of one call.
#[unsafe(no_mangle)]
pub extern "C" fn terrain_collider_builder_create(
    data: *const u8,
    len: usize,
) -> *mut ColliderBuilderHandle {
    ffi_guard(std::ptr::null_mut(), || {
        if data.is_null() || len == 0 {
            set_error(ERR_NULL_POINTER, "terrain snapshot is null");
            return std::ptr::null_mut();
        }
        let bytes = unsafe { std::slice::from_raw_parts(data, len) };
        let Ok(builder) = build_terrain_collider(bytes) else {
            set_error(ERR_INVALID_ARGUMENT, "invalid terrain snapshot");
            return std::ptr::null_mut();
        };
        let builder = Box::into_raw(Box::new(ColliderBuilderHandle {
            inner: builder,
            voxel_source: None,
        }));
        register_builder(builder);
        builder
    })
}

/// Builds the terrain collider from **this world's** material table.
///
/// Additive companion to [`terrain_collider_builder_create`]: the published
/// entry point keeps its signature and the global table, while a host that runs
/// several worlds calls this one after [`world_set_global_tables`] so each world
/// uses its own materials.
///
/// # Safety
///
/// `world` must come from `world_create` and not yet be destroyed; `data` must
/// address at least `len` readable bytes and stay valid for the duration of one
/// call.
#[unsafe(no_mangle)]
pub extern "C" fn world_terrain_collider_builder_create(
    world: *const crate::rapier::ffi::types::WorldHandle,
    data: *const u8,
    len: usize,
) -> *mut ColliderBuilderHandle {
    ffi_guard(std::ptr::null_mut(), || {
        let Some((_world_lock, world)) = (unsafe { crate::rapier::ffi::types::world_ref(world) })
        else {
            set_error(ERR_NULL_POINTER, "world is null");
            return std::ptr::null_mut();
        };
        if data.is_null() || len == 0 {
            set_error(ERR_NULL_POINTER, "terrain snapshot is null");
            return std::ptr::null_mut();
        }
        let table = match world.inner.minecraft_tables.lock() {
            Ok(guard) => guard.clone(),
            Err(_) => {
                set_error(
                    ERR_INTERNAL,
                    "minecraft terrain material table lock is poisoned",
                );
                return std::ptr::null_mut();
            }
        };
        let Some(table) = table else {
            set_error(
                ERR_NOT_FOUND,
                "this world has no terrain material table; call world_set_global_tables first",
            );
            return std::ptr::null_mut();
        };
        let bytes = unsafe { std::slice::from_raw_parts(data, len) };
        let Ok(builder) = build_terrain_collider_with(bytes, Some(table)) else {
            set_error(ERR_INVALID_ARGUMENT, "invalid terrain snapshot");
            return std::ptr::null_mut();
        };
        clear_error();
        let builder = Box::into_raw(Box::new(ColliderBuilderHandle {
            inner: builder,
            voxel_source: None,
        }));
        register_builder(builder);
        builder
    })
}
