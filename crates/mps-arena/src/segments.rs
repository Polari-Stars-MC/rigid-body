//! `mps_arena::segments` — the segmented (multi-mapping) arena.
//!
//! # Why segments
//!
//! A single arena allocation is exposed to the host as one `java.nio.ByteBuffer`
//! (JNI `NewDirectByteBuffer`) or one `MemorySegment` (FFM).  A `ByteBuffer`
//! indexes with an `int`, so one mapping can never exceed `Integer::MAX_VALUE`
//! (2 GiB).  An arena that needs more than that is therefore **one logical
//! arena split over several physical allocations**, each of which the host maps
//! separately.
//!
//! # What stays the same
//!
//! The logical layout does not move: the header is still at offset 0, body slots
//! still start right after it, and every region offset and slot stride published
//! in the header keeps its meaning.  `address()` and `size()` still describe the
//! arena, so a host that only ever maps one buffer keeps working exactly as
//! before as long as the arena fits in one segment (which is the case for every
//! configuration that was legal before segmentation existed).  A host maps the
//! rest through the `segment_*` accessors, and [`Arena::segment_for_offset`]
//! resolves a logical offset to `(segment, local offset)`.
//!
//! # Optional regions
//!
//! Only the header, the body slots and the command ring are required.  Every
//! other region — collider slots, the event ring, the force report, the
//! integration-parameters block, the force-summary block, the joint region, the
//! body cold region — exists only when the arena asks for it: a region whose
//! capacity is 0 (and, for a slot array, whose stride is 0) is **not laid out at
//! all**.  It contributes no bytes, its offset is 0, and it is absent from the
//! region list below, so a zero stride never reaches the planner's cut
//! arithmetic: the region is skipped, not divided by.
//!
//! The joint region and, after it, the body cold region are always the **last**
//! ones, so a payload that starts publishing joints or cold records appends bytes
//! instead of moving an offset a host already reads.
//!
//! # The one structural rule
//!
//! **A segment cut may never split an access unit.**  Cuts happen either at a
//! region boundary or, inside a region, at a whole multiple of that region's
//! stride (measured from the region's own start).  Every body slot, collider
//! slot, command slot, event slot and handle-map entry therefore lives entirely
//! inside one segment, so the host never has to stitch two mappings together to
//! read or write one value.
//!
//! # Determinism
//!
//! The plan is a pure function of `(region list, segment bytes, max segments)`.
//! Since the region list is itself a pure function of the arena capacities and
//! the [`ArenaSpec`] strides, a world archive that records only the capacities
//! rebuilds exactly the same segment shape on restore — the archive format does
//! not change.

use std::alloc::{Layout, alloc_zeroed, dealloc};

use crate::Arena;
use crate::header::{
    BODY_COLD_SLOT_BYTES, BODY_SLOT_BYTES, COLLIDER_SLOT_BYTES, EVENT_SLOT_BYTES,
    FORCE_REPORT_SLOT_SIZE, FORCE_REPORT_SLOTS, FORCE_SUMMARY_SIZE, INTEGRATION_PARAMS_SIZE,
    JOINT_SLOT_BYTES,
};
use crate::layout::{ArenaSpec, CMD_ARG_COUNT, CMD_ARG_STRIDE, CMD_OFF_ARG0};

/// Alignment every segment allocation uses (matches the pre-segmentation arena).
const SEGMENT_ALIGN: usize = 64;

/// Size of one body handle-map entry: the owning crate's handle, packed as a
/// `u64`.
pub(crate) const HANDLE_ENTRY_BYTES: usize = 8;

/// One contiguous, access-unit-aligned region of the logical arena layout.
///
/// `stride` is the size of the smallest unit the host (or the engine) reads or
/// writes as one value: a slot stride for the slot arrays, the whole region
/// length for the small fixed regions (so they are never split at all).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Region {
    /// Logical byte offset from the arena base.
    offset: usize,
    /// Region length in bytes (a whole number of `stride` units).
    len: usize,
    /// Access-unit size: cuts inside this region must be a multiple of it.
    stride: usize,
}

/// One physical allocation backing a slice of the logical arena.
pub(crate) struct Segment {
    /// Base address of the allocation.
    pub(crate) ptr: *mut u8,
    /// Logical byte offset this segment starts at.
    pub(crate) start: usize,
    /// Allocated length in bytes.
    pub(crate) len: usize,
}

// SAFETY: a `Segment` is a plain ownership record for one allocation; the
// address is only dereferenced through the arena's `at()`, which the arena's
// `Send`/`Sync` impls already cover.
unsafe impl Send for Segment {}
unsafe impl Sync for Segment {}

impl Drop for Segment {
    fn drop(&mut self) {
        if self.ptr.is_null() {
            return;
        }
        let layout = Layout::from_size_align(self.len, SEGMENT_ALIGN)
            .expect("a segment layout was valid when it was allocated");
        unsafe { dealloc(self.ptr, layout) };
        self.ptr = std::ptr::null_mut();
    }
}

/// One segment of the arena, described the way a host maps it.
///
/// `logical_start` + `size` locate the segment inside the layout the header
/// describes; `body_base` + `body_capacity` and `handle_base` + `handle_capacity`
/// say which body slots and handle-map entries it holds.  A segment that holds
/// no body slot reports `body_base == u32::MAX` and `body_capacity == 0`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SegmentDescriptor {
    /// Logical arena offset this segment starts at.
    pub logical_start: u64,
    /// Segment length in bytes.
    pub size: u64,
    /// First body slot (arena index) held by this segment, or `u32::MAX`.
    pub body_base: u32,
    /// Number of body slots held by this segment.
    pub body_capacity: u32,
    /// First body whose handle-map entry this segment holds, or `u32::MAX`.
    pub handle_base: u32,
    /// Number of handle-map entries held by this segment.
    pub handle_capacity: u32,
}

/// The logical layout of the arena, expressed in access-unit-aligned regions.
///
/// One place computes the offsets, so the allocator, the segment plan, the
/// descriptor table and the tests cannot drift apart.  The per-arena numbers
/// (header size, strides) come from the [`ArenaSpec`]; the capacities are the
/// ones the arena is being created with.
///
/// An offset of 0 means "this region does not exist" (only the header itself
/// legitimately starts at 0), and such a region also has size 0 and contributes
/// no bytes to [`LayoutSpec::total`].
pub struct LayoutSpec {
    /// The per-arena parameters this layout was computed from.
    pub spec: ArenaSpec,
    /// Byte offset of the body-slot array (required region).
    pub body_slots_offset: usize,
    /// Length of the body-slot array in bytes.
    pub body_slots_size: usize,
    /// Byte offset of the collider-slot array (0 = the arena has none).
    pub collider_slots_offset: usize,
    /// Length of the collider-slot array in bytes (0 when there is none).
    pub collider_slots_size: usize,
    /// Byte offset of the body handle map.
    pub body_handle_map_offset: usize,
    /// Length of the body handle map in bytes.
    pub body_handle_map_size: usize,
    /// Byte offset of the per-force-type report region (0 = absent).
    pub force_report_offset: usize,
    /// Byte offset of the integration-params region (0 = absent).
    pub integration_params_offset: usize,
    /// Byte offset of the force-summary region (0 = absent).
    pub force_summary_offset: usize,
    /// Byte offset of the command ring (required region).
    pub cmd_ring_offset: usize,
    /// Length of the command ring in bytes.
    pub cmd_ring_size: usize,
    /// Byte offset of the event ring (0 = the arena has none).
    pub event_ring_offset: usize,
    /// Length of the event ring in bytes (0 when there is none).
    pub event_ring_size: usize,
    /// Byte offset of the joint region (0 = the arena has none).
    ///
    /// The joint region is laid out **last**, after the event ring, so a payload
    /// that switches joints on moves no existing region offset: everything a
    /// host already reads keeps its number.
    pub joint_slots_offset: usize,
    /// Length of the joint region in bytes (0 when there is none).
    pub joint_slots_size: usize,
    /// Byte offset of the body cold region (0 = the arena has none).
    ///
    /// The cold region is laid out **last of all**, after the joint region, for
    /// the same reason the joint region follows the event ring: a payload that
    /// starts publishing the rarely-read per-body fields appends bytes at the end
    /// of the layout and moves no offset a host already reads.
    pub body_cold_slots_offset: usize,
    /// Length of the body cold region in bytes (0 when there is none).
    pub body_cold_slots_size: usize,
    /// Total logical size of the arena in bytes.
    pub total: usize,
}

impl LayoutSpec {
    /// Lay the arena out for a set of capacities.
    ///
    /// Pure arithmetic: the spec's capacity caps are checked before this is
    /// called, so every product stays far inside `usize` on a 64-bit target.
    ///
    /// The order is fixed — header, body slots, collider slots, handle map,
    /// force report, integration params, force summary, command ring, event ring,
    /// joint region, body cold region — and a region that does not exist is
    /// simply left out of that sequence, so the regions around it close up
    /// instead of leaving a gap of zero-byte slots behind.
    ///
    /// The joint region and then the body cold region are the **last** ones,
    /// which is what keeps every offset a host already reads stable when a
    /// payload starts publishing joints or cold records.
    pub fn new(
        spec: ArenaSpec,
        max_bodies: u32,
        max_colliders: u32,
        max_events: u32,
        max_commands: u32,
    ) -> Self {
        let header_size = spec.header_size as usize;
        let body_slots_size = max_bodies as usize * spec.body_slot_stride as usize;
        let collider_slots_size = max_colliders as usize * spec.collider_slot_stride as usize;
        let body_handle_map_size = max_bodies as usize * HANDLE_ENTRY_BYTES;
        let cmd_ring_size = max_commands as usize * spec.cmd_slot_stride as usize;
        let event_ring_size = max_events as usize * spec.event_slot_stride as usize;
        // The joint capacity comes from the spec (see
        // [`ArenaSpec::max_joints`]), so the region exists for every arena of a
        // joint-publishing flavour and for no arena of a flavour that sets it to
        // 0.
        let joint_slots_size = if spec.has_joints() {
            spec.max_joints as usize * spec.joint_slot_stride as usize
        } else {
            0
        };
        // The body cold region holds one record per **body slot**, so its
        // capacity is the body capacity and it needs no capacity word of its own:
        // a zero body capacity (or a flavour with no cold stride) means no bytes
        // and a published offset of 0.
        let body_cold_slots_size = if spec.has_body_cold() {
            max_bodies as usize * spec.body_cold_slot_stride as usize
        } else {
            0
        };

        // Required regions, laid out back to back from offset 0.  Their offsets
        // are always published, even when one of them holds nothing (an arena
        // created with no body capacity still has a body-slot region, of zero
        // bytes, right after the header).
        let body_slots_offset = header_size;
        let mut cursor = body_slots_offset + body_slots_size;

        // Optional regions: present only when they occupy bytes.  A region that
        // does not exist reports offset 0 and consumes no layout space.
        let collider_slots_offset = take_region(&mut cursor, collider_slots_size);

        let body_handle_map_offset = cursor;
        cursor += body_handle_map_size;

        // The three fixed force-law regions sit between the handle map and the
        // command ring, and only an arena with a collider side publishes them.
        let (force_report_offset, integration_params_offset, force_summary_offset) =
            if spec.has_force_regions() {
                let force_report =
                    take_region(&mut cursor, FORCE_REPORT_SLOTS * FORCE_REPORT_SLOT_SIZE);
                let integration = take_region(&mut cursor, INTEGRATION_PARAMS_SIZE);
                let summary = take_region(&mut cursor, FORCE_SUMMARY_SIZE);
                (force_report, integration, summary)
            } else {
                (0, 0, 0)
            };

        let cmd_ring_offset = cursor;
        cursor += cmd_ring_size;

        let event_ring_offset = take_region(&mut cursor, event_ring_size);

        // The joint region is last on purpose: a payload that starts publishing
        // joints adds bytes at the end of the layout and moves no offset a host
        // already reads.
        let joint_slots_offset = take_region(&mut cursor, joint_slots_size);

        // The body cold region follows the joint region, i.e. it is the very last
        // region of the layout: the rarely-read per-body fields cost a per-frame
        // loop nothing, and switching them on moves no offset either.
        let body_cold_slots_offset = take_region(&mut cursor, body_cold_slots_size);

        let total = cursor;

        Self {
            spec,
            body_slots_offset,
            body_slots_size,
            collider_slots_offset,
            collider_slots_size,
            body_handle_map_offset,
            body_handle_map_size,
            force_report_offset,
            integration_params_offset,
            force_summary_offset,
            cmd_ring_offset,
            cmd_ring_size,
            event_ring_offset,
            event_ring_size,
            joint_slots_offset,
            joint_slots_size,
            body_cold_slots_offset,
            body_cold_slots_size,
            total,
        }
    }

    /// The access-unit-aligned region list the segment plan is cut against.
    ///
    /// Only regions that occupy bytes are listed.  A region that does not exist
    /// is skipped here rather than given a zero stride, so the planner never
    /// divides by the stride of a region the arena does not have, and the cuts
    /// stay on the boundaries of the regions that do exist.
    fn regions(&self) -> Vec<Region> {
        let mut regions = Vec::with_capacity(11);
        // The header mixes u32 and u64 fields, all 8-byte aligned: an 8-byte
        // access unit is the smallest thing that may never be split.
        push_region(&mut regions, 0, self.spec.header_size as usize, 8);
        push_region(
            &mut regions,
            self.body_slots_offset,
            self.body_slots_size,
            self.spec.body_slot_stride as usize,
        );
        push_region(
            &mut regions,
            self.collider_slots_offset,
            self.collider_slots_size,
            self.spec.collider_slot_stride as usize,
        );
        push_region(
            &mut regions,
            self.body_handle_map_offset,
            self.body_handle_map_size,
            HANDLE_ENTRY_BYTES,
        );
        if self.spec.has_force_regions() {
            push_region(
                &mut regions,
                self.force_report_offset,
                FORCE_REPORT_SLOTS * FORCE_REPORT_SLOT_SIZE,
                FORCE_REPORT_SLOT_SIZE,
            );
            push_region(
                &mut regions,
                self.integration_params_offset,
                INTEGRATION_PARAMS_SIZE,
                INTEGRATION_PARAMS_SIZE,
            );
            push_region(
                &mut regions,
                self.force_summary_offset,
                FORCE_SUMMARY_SIZE,
                FORCE_SUMMARY_SIZE,
            );
        }
        push_region(
            &mut regions,
            self.cmd_ring_offset,
            self.cmd_ring_size,
            self.spec.cmd_slot_stride as usize,
        );
        push_region(
            &mut regions,
            self.event_ring_offset,
            self.event_ring_size,
            self.spec.event_slot_stride as usize,
        );
        push_region(
            &mut regions,
            self.joint_slots_offset,
            self.joint_slots_size,
            self.spec.joint_slot_stride as usize,
        );
        push_region(
            &mut regions,
            self.body_cold_slots_offset,
            self.body_cold_slots_size,
            self.spec.body_cold_slot_stride as usize,
        );
        regions
    }
}

/// Add one region to the running layout cursor and report where it landed.
///
/// A region that occupies no bytes does not exist: it gets offset 0 and the
/// cursor does not move, so the next region starts where this one would have.
fn take_region(cursor: &mut usize, len: usize) -> usize {
    if len == 0 {
        return 0;
    }
    let offset = *cursor;
    *cursor += len;
    offset
}

/// Push one region onto the plan's region list, unless it occupies no bytes.
///
/// The skip is what keeps a zero stride out of [`SegmentPlan::plan`]: a region
/// the arena does not have has no access unit to align a cut to, so it must not
/// appear in the list at all.
fn push_region(regions: &mut Vec<Region>, offset: usize, len: usize, stride: usize) {
    if len == 0 {
        return;
    }
    debug_assert!(stride > 0, "a region that occupies bytes has a stride");
    regions.push(Region {
        offset,
        len,
        stride,
    });
}

/// The segmentation plan: where each segment starts inside the logical arena.
struct SegmentPlan {
    /// Logical start offset of every segment, ascending. The end of segment `i`
    /// is `starts[i + 1]`, or `total` for the last one.
    starts: Vec<usize>,
    /// Total logical size of the arena.
    total: usize,
}

impl SegmentPlan {
    /// Build the plan for a contiguous, ordered region list.
    ///
    /// The list never contains a region that occupies no bytes (see
    /// [`LayoutSpec::regions`]): an arena that does not have a region does not
    /// get a stride for it either, so the access-unit arithmetic below only ever
    /// sees regions that exist.
    ///
    /// Returns `None` when the plan would need more than `max_segments`
    /// segments (the caller reports that as a rejected request), or when a
    /// region cannot be laid out at all (a stride larger than a whole segment —
    /// impossible with the shipped numbers, kept as an explicit failure rather
    /// than a silently empty segment).
    fn plan(regions: &[Region], segment_bytes: usize, max_segments: usize) -> Option<Self> {
        debug_assert!(segment_bytes >= 4096);
        debug_assert!(max_segments >= 1);

        let mut total = 0usize;
        for region in regions {
            debug_assert_eq!(
                region.offset, total,
                "regions must be contiguous and ordered",
            );
            debug_assert!(region.stride > 0, "a region stride must be positive");
            debug_assert_eq!(
                region.len % region.stride,
                0,
                "a region must be a whole number of access units",
            );
            total = region.offset.checked_add(region.len)?;
        }

        let mut starts = vec![0usize];
        for region in regions {
            let mut filled = 0usize;
            while filled < region.len {
                let absolute = region.offset + filled;
                let segment_start = *starts.last().expect("starts is never empty");
                let used = absolute - segment_start;

                if used >= segment_bytes {
                    // The current segment is exactly full on an access-unit
                    // boundary (either a region boundary or a stride multiple).
                    starts.push(absolute);
                    if starts.len() > max_segments {
                        return None;
                    }
                    continue;
                }

                let available = segment_bytes - used;
                let remaining = region.len - filled;
                if remaining <= available {
                    break;
                }

                let units = available / region.stride;
                if units == 0 {
                    // Not even one access unit fits in what is left, so the
                    // segment has to be closed at the region boundary instead.
                    // `used == 0` here would mean a segment cannot hold a single
                    // unit at all; refuse instead of looping on an empty segment.
                    if used == 0 {
                        return None;
                    }
                    starts.push(absolute);
                    if starts.len() > max_segments {
                        return None;
                    }
                    continue;
                }

                filled += units * region.stride;
                starts.push(region.offset + filled);
                if starts.len() > max_segments {
                    return None;
                }
            }
        }

        Some(Self { starts, total })
    }

    /// Number of segments.
    fn count(&self) -> usize {
        self.starts.len()
    }

    /// Logical start offset of segment `index`.
    fn start(&self, index: usize) -> usize {
        self.starts[index]
    }

    /// Length in bytes of segment `index`.
    fn len(&self, index: usize) -> usize {
        let end = self.starts.get(index + 1).copied().unwrap_or(self.total);
        end - self.starts[index]
    }

    /// The `[base, count)` unit range of `[region_offset, region_offset + region_len)`
    /// that segment `index` holds, or `None` when it holds none of it.
    fn unit_range(
        &self,
        index: usize,
        region_offset: usize,
        region_len: usize,
        stride: usize,
    ) -> Option<(u32, u32)> {
        if index >= self.count() || region_len == 0 {
            return None;
        }
        let segment_start = self.start(index);
        let segment_end = segment_start + self.len(index);
        let region_end = region_offset + region_len;
        let low = segment_start.max(region_offset);
        let high = segment_end.min(region_end);
        if low >= high {
            return None;
        }
        let inside = low - region_offset;
        debug_assert_eq!(
            inside % stride,
            0,
            "a segment cut must fall on an access-unit boundary",
        );
        Some((
            u32::try_from(inside / stride).ok()?,
            u32::try_from((high - low) / stride).ok()?,
        ))
    }
}

/// Whether every region the spec declares can hold one whole record.
///
/// Each slot array is addressed as `base + index * stride` and written by a
/// fixed-width record writer, so a stride below the record width would make one
/// slot's write run into the next slot — with the writers' `debug_assert!` alone
/// that is a silent cross-slot overwrite in a release build. [`Arena::new`] and
/// [`Arena::segment_plan_with`] therefore refuse such a spec with `None` instead
/// of laying out slots no writer can address safely.
///
/// The widths, and where each one is stated:
///
/// - body hot slot: [`BODY_SLOT_BYTES`] (144), `header.rs`;
/// - body cold record: [`BODY_COLD_SLOT_BYTES`] (64), `header.rs`;
/// - collider slot: [`COLLIDER_SLOT_BYTES`] (96), `header.rs`;
/// - joint record: [`JOINT_SLOT_BYTES`] (128), `header.rs`;
/// - command slot: [`CMD_OFF_ARG0`] + [`CMD_ARG_COUNT`] × [`CMD_ARG_STRIDE`] (64),
///   `layout.rs` (one command's header words plus every argument);
/// - event slot: [`EVENT_SLOT_BYTES`] (64), `header.rs`.
///
/// A zero stride is **not** "too small": it is the spec's documented way of
/// saying "this flavour has no such region", so it stays legal and lays out no
/// bytes at all. A non-zero stride is checked even when the current creation call
/// asks for a zero capacity, because a stride describes the flavour, not the
/// call. The two required regions (body slots and the command ring) have no
/// "absent" value — [`ArenaSpec::is_layout_describable`] already rejects a zero
/// stride for them — so their width is checked unconditionally.
///
/// The fixed regions are **not** spec-driven: the force report
/// ([`FORCE_REPORT_SLOTS`] × [`FORCE_REPORT_SLOT_SIZE`]), the integration params,
/// the force summary and the body handle map ([`HANDLE_ENTRY_BYTES`]) are laid
/// out from compiled-in constants, so a spec has no stride to under-size and
/// there is nothing to check for them here.
pub(crate) fn record_widths_fit(spec: &ArenaSpec) -> bool {
    let command_slot_bytes = CMD_OFF_ARG0 + CMD_ARG_COUNT * CMD_ARG_STRIDE;
    // "Absent, or wide enough for one whole record": the one rule every optional
    // region follows.
    let absent_or_fits = |stride: u32, record: usize| stride == 0 || stride as usize >= record;
    spec.body_slot_stride as usize >= BODY_SLOT_BYTES
        && spec.cmd_slot_stride as usize >= command_slot_bytes
        && absent_or_fits(spec.collider_slot_stride, COLLIDER_SLOT_BYTES)
        && absent_or_fits(spec.event_slot_stride, EVENT_SLOT_BYTES)
        && absent_or_fits(spec.joint_slot_stride, JOINT_SLOT_BYTES)
        && absent_or_fits(spec.body_cold_slot_stride, BODY_COLD_SLOT_BYTES)
}

/// Plan the segments of a layout, or `None` when it does not fit the limits.
///
/// This is the single source of truth: [`Arena::new`] cuts the real allocation
/// with it, and a public wrapper hands the same answer to a host (or a test)
/// without allocating anything.
pub(crate) fn descriptors(
    layout: &LayoutSpec,
    segment_bytes: usize,
    max_segments: usize,
) -> Option<Vec<SegmentDescriptor>> {
    let regions = layout.regions();
    let plan = SegmentPlan::plan(&regions, segment_bytes, max_segments)?;
    let body_stride = layout.spec.body_slot_stride as usize;
    let mut out = Vec::with_capacity(plan.count());
    for index in 0..plan.count() {
        let body = plan.unit_range(
            index,
            layout.body_slots_offset,
            layout.body_slots_size,
            body_stride,
        );
        let handle = plan.unit_range(
            index,
            layout.body_handle_map_offset,
            layout.body_handle_map_size,
            HANDLE_ENTRY_BYTES,
        );
        out.push(SegmentDescriptor {
            logical_start: plan.start(index) as u64,
            size: plan.len(index) as u64,
            body_base: body.map_or(u32::MAX, |(base, _)| base),
            body_capacity: body.map_or(0, |(_, count)| count),
            handle_base: handle.map_or(u32::MAX, |(base, _)| base),
            handle_capacity: handle.map_or(0, |(_, count)| count),
        });
    }
    Some(out)
}

/// Allocate one zeroed block per segment, following the same plan.
///
/// Returns `None` when any allocation fails; the segments allocated so far are
/// released by their own `Drop`, so a failed arena creation leaks nothing.
pub(crate) fn allocate(
    layout: &LayoutSpec,
    segment_bytes: usize,
    max_segments: usize,
) -> Option<Vec<Segment>> {
    let regions = layout.regions();
    let plan = SegmentPlan::plan(&regions, segment_bytes, max_segments)?;
    let mut segments: Vec<Segment> = Vec::with_capacity(plan.count());
    for index in 0..plan.count() {
        let len = plan.len(index);
        let layout = Layout::from_size_align(len, SEGMENT_ALIGN).ok()?;
        let ptr = unsafe { alloc_zeroed(layout) };
        if ptr.is_null() {
            return None;
        }
        segments.push(Segment {
            ptr,
            start: plan.start(index),
            len,
        });
    }
    Some(segments)
}

impl Arena {
    /// Translate a logical offset into a pointer inside the owning segment.
    ///
    /// Single-segment arenas (every configuration that fitted in one mapping
    /// before segmentation existed) take the direct path, so the hot loops keep
    /// the exact cost they had.
    pub(crate) fn at(&self, offset: usize) -> *mut u8 {
        if let [only] = self.segments.as_slice() {
            debug_assert!(offset < only.len, "logical offset outside the arena");
            return unsafe { only.ptr.add(offset) };
        }
        let index = self
            .segments
            .partition_point(|segment| segment.start <= offset)
            - 1;
        let segment = &self.segments[index];
        debug_assert!(
            offset - segment.start < segment.len,
            "logical offset outside the arena",
        );
        unsafe { segment.ptr.add(offset - segment.start) }
    }

    /// Resolve a logical arena offset to `(segment index, local offset)`.
    ///
    /// A host that maps every segment needs this to turn an offset it read from
    /// the header into an address inside one mapping; `None` when the offset
    /// lies outside the arena.
    pub fn segment_for_offset(&self, offset: usize) -> Option<(u32, usize)> {
        if offset >= self.size {
            return None;
        }
        let index = self
            .segments
            .partition_point(|segment| segment.start <= offset)
            - 1;
        let segment = &self.segments[index];
        Some((index as u32, offset - segment.start))
    }

    /// Describe every segment of this arena (one entry per host mapping).
    pub fn segment_descriptors(&self) -> Vec<SegmentDescriptor> {
        self.descriptors.clone()
    }

    /// Number of physical segments backing this arena.
    ///
    /// `1` for every arena small enough to fit in one host mapping. The host
    /// maps each segment separately; a single-mapping host is correct only when
    /// this returns `1` (or when it accepts that it sees just segment 0).
    pub fn segment_count(&self) -> u32 {
        self.descriptors.len() as u32
    }

    /// Address of segment `index` (0 when the index is out of range).
    pub fn segment_address(&self, index: u32) -> u64 {
        self.segments
            .get(index as usize)
            .map_or(0, |segment| segment.ptr as u64)
    }

    /// Size in bytes of segment `index` (0 when the index is out of range).
    pub fn segment_size(&self, index: u32) -> u64 {
        self.descriptors
            .get(index as usize)
            .map_or(0, |descriptor| descriptor.size)
    }

    /// Logical arena offset segment `index` starts at (0 when out of range).
    ///
    /// `segment_size` and `segment_logical_start` together tell the host where
    /// the segment sits in the layout the header describes, so a host helper can
    /// resolve any logical offset to `(segment, local offset)`.
    pub fn segment_logical_start(&self, index: u32) -> u64 {
        self.descriptors
            .get(index as usize)
            .map_or(0, |descriptor| descriptor.logical_start)
    }

    /// First body slot (arena index) that segment `index` holds.
    ///
    /// [`u32::MAX`] when the segment holds no body slot at all — a segment made
    /// of, say, the collision-event ring only.
    pub fn segment_body_base(&self, index: u32) -> u32 {
        self.descriptors
            .get(index as usize)
            .map_or(u32::MAX, |descriptor| descriptor.body_base)
    }

    /// Number of body slots segment `index` holds (0 when it holds none).
    pub fn segment_body_capacity(&self, index: u32) -> u32 {
        self.descriptors
            .get(index as usize)
            .map_or(0, |descriptor| descriptor.body_capacity)
    }

    /// First body whose handle-map entry segment `index` holds
    /// ([`u32::MAX`] when it holds none, or when the map is disabled).
    pub fn segment_handle_base(&self, index: u32) -> u32 {
        self.descriptors
            .get(index as usize)
            .map_or(u32::MAX, |descriptor| descriptor.handle_base)
    }

    /// Number of handle-map entries segment `index` holds (0 when none).
    pub fn segment_handle_capacity(&self, index: u32) -> u32 {
        self.descriptors
            .get(index as usize)
            .map_or(0, |descriptor| descriptor.handle_capacity)
    }
}
