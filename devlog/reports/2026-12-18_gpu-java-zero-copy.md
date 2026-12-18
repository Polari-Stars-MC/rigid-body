# GPU: a Java zero-copy data plane

Date: 2026-12-18. Status: design, awaiting the user's approval to implement.

Scope: how a JVM reads the result of a GPU stage without a copy through Rust, and how a Java
program that owns a Vulkan (or OpenGL) context can consume the engine's device memory directly.
The design is written for the stack this repository has today (one `f64` Vulkan backend behind a
loadable dispatcher, one shared-memory arena, JNI plus a C ABI), not for a hypothetical one.

---

## 1. What "zero-copy" can and cannot mean on a JVM

The phrase has three different meanings and only two of them are reachable:

| meaning | reachable? | why |
| --- | --- | --- |
| **No marshalling copy** — the JVM never allocates a `double[]`, a `ByteBuffer` or a `MemorySegment` copy to receive GPU data | yes | a native pointer plus a length is all a JVM accessor needs (`sun.misc.Unsafe`, `java.lang.foreign`) |
| **No transport copy** — the device writes into memory the JVM already maps, so the engine performs no `memcpy` | yes, conditionally | the memory must be host-visible (the backend's buffers already are) or imported through `VK_EXT_external_memory_host` |
| **No CPU involvement at all** — a Java-owned GPU API consumes the buffer as a `VkBuffer` / GL texture | yes, separately | needs an exported OS handle (`VK_KHR_external_memory_win32` / `VK_EXT_external_memory_dma_buf`) and a synchronisation object; this is the "Java calls Vulkan" path, tier E |

The JVM has no way to bind arbitrary memory as a device-local Vulkan buffer, and no JVM API
reaches a Vulkan device without JNI or FFM. So "zero-copy" on the Java side always means one of
the three rows above; a design that promises "the JVM reads device-local memory" is wrong on
Windows and Linux alike. This report therefore separates *transport* (who memcpys) from
*producer placement* (which values exist on the device to be read at all).

## 2. Where the bytes move today

The GPU path is already a synchronous, host-visible design; that is what makes a zero-copy
publication possible without a second memory model.

```text
fluid world (SoA f64)                    mps-core / fork
        │ pack (CPU, algorithmic reorder into cell-slot order)
        ▼
FluidScratch { Vec<f64> }                rapier/src/dynamics/particle_pipeline/gpu_device.rs
        │ device.fluid_step(&step, &mut out)          <- raw pointers cross the ABI
        ▼
mps-gpu-abi MpsFluidStepV2 / MpsFluidOutV2
        │
        ▼
mps-vulkan Buffer::write_reals / write_words        <- memcpy #1 (upload)
        │ dispatch, wait fence
        ▼
mps-vulkan Buffer::read_reals                       <- memcpy #2 (read-back)
        │
        ▼
FluidScratch unpack → integration → state
```

Reference points in the tree:

- `crates/mps-core/src/rapier/gpu/device.rs` — `HostDevice::fluid_step` / `soft_step` pack the
  fork's slices into the ABI structs by pointer; no element is copied at this boundary.
- `crates/mps-vulkan/src/device.rs` — `Buffer` is `HOST_VISIBLE | HOST_COHERENT`, permanently
  mapped (`Buffer::new`, `Buffer::write_reals`, `Buffer::read_reals`). The two `memcpy`s above
  are the upload and the read-back.
- `rapier/src/dynamics/particle_pipeline/gpu_device.rs` — `FluidScratch` is the set of `Vec<f64>`
  the step is packed into and unpacked from.
- `crates/mps-arena/src/segments.rs` — arena segments are `alloc_zeroed` with 64-byte alignment,
  handed to the JVM as addresses (`segment_address`), which `SharedArena.java` maps with
  `sun.misc.Unsafe`.

Today the JVM sees none of this: the only zero-copy channel into a JVM is the shared arena, and
the arena carries rigid-body slots and commands, never particle state. A Java client that wants
the fluid or soft-body result must ask per body through JNI, or copy the arena.

## 3. Options considered

| tier | what the JVM gets | who owns the memory | transport copies removed | needs | risk |
| --- | --- | --- | --- | --- | --- |
| **A. Buffer view** | raw mapped pointer of a stage buffer (`pos_mass`, `vel`, `rho_pres`, `acc`, soft `positions`), plus a generation counter | the backend (its own `VkDeviceMemory`) | none for the consumer: the JVM reads the backend's mapping, not a copy of it; the engine's own read-back stays for its computation | 1 ABI symbol, loader, host wrapper, JNI, Java view | low |
| **B. Publish region** | a page-aligned region the host fills after the step: packed inputs, GPU outputs, integrated `render_pos`/`render_vel`, `epoch` | the host (`alloc_zeroed`, page-aligned) | none for the consumer; one host publication copy remains, the same kind the arena publisher already performs | host module, C + JNI entries, Java class | low |
| **C. Region as GPU target** | the same region, but the device writes `rho_pres`/`acc`/`render_pos` straight into it | the host | all transport copies on the output path | the B region plus the fork's `FluidScratch`/`SoftScratch` becoming region-backed and backend buffer carving | medium |
| **D. Region import** | the region (or an arena segment) is the Vulkan buffer, imported by the device | the host / the arena | C, plus no second mapping for the JVM | `VK_EXT_external_memory_host`, page-aligned region, per-buffer import | medium, gated by the adapter |
| **E. Export handles** | an OS handle (`OPAQUE_WIN32` / `dma-buf`) plus a timeline semaphore, imported by a Java-owned Vulkan context | the backend | the CPU never maps anything | `VK_KHR_external_memory_win32` / `VK_EXT_external_memory_dma_buf`, `VK_KHR_timeline_semaphore`, a Java Vulkan client | high, external consumer |

Recommendation: **A, then B, then C/D, and E only when a concrete Java Vulkan client exists.**
A is a few hundred lines and answers "give me the GPU's numbers with no copies" for a custom
integration; B is what a renderer actually wants; C/D turn B into a true zero-copy publication;
E is a different product (a Java-side GPU consumer) and should not gate the first three.

## 4. Decisions this design takes

1. **One new published object: the GPU region.** A versioned, self-describing block of memory with
   a header, a buffer table and fixed-capacity buffers. It is the only new surface the JVM sees.
2. **The region is not the arena.** The arena protocol (header magic, command ring, slot strides,
   segment limits) carries rigid-body and cosmos payloads and is versioned for them. Adding a
   particle payload to it would move the version of both arenas and of the Java accessors for a
   feature that has nothing to do with body slots. The region reuses the *pattern* (magic, version,
   offset table, page-aligned mapping) and none of the protocol.
3. **The v2 GPU contract does not change.** `MpsFluidStepV2`, `MpsSoftStepV2`,
   `mps_gpu_fluid_step_v2` and `mps_gpu_soft_step_v2` keep their layouts and names. The region is
   an optional capability discovered by new, optional symbols (section 6); a backend without them
   still loads and still answers v2 steps.
4. **Nothing is silently emulated.** If the region cannot be created (capacity, alignment, memory
   type) or the device cannot export, the call answers a status plus the engine's error text, and
   the host stays on the copy path. No "best effort" publication with half the buffers filled.
5. **The JVM never reads a device-local buffer.** Every published byte is host-visible by
   construction, which is why no extension is required for A and B.
6. **Publication is single-writer.** Only the host writes `epoch` and the status word; Java only
   reads them (a volatile load). Only the device writes the GPU output buffers in C/D.

## 5. The region wire format (v1)

One allocation, `region_bytes`, page-aligned and a whole number of pages. All offsets are relative
to the region base; every buffer starts on a 64-byte boundary and every entry is 64 bytes.

```text
offset  size  field
0       8     magic            u64, 0x3152_5550_4753_504D  ("MPSGPUR1" little endian)
8       4     version          u32, 1
12      4     flags            u32, bit0 host-owned, bit1 device-owned, bit2 imported,
                               bit3 exported, bit4 double-buffered
16      4     header_bytes     u32, 512
20      4     buffer_count     u32
24      8     region_bytes     u64
32      8     epoch            u64, incremented after every successful publish
40      8     frame            u64, the world frame the region describes
48      4     stage            u32, 0 empty, 1 fluid, 2 soft
52      4     capacity         u32, max particles this region was sized for
56      4     status           u32, last publish/step status, 0 = ok
60      4     table_offset     u32, = 512
64      4     table_entry_bytes u32, = 64
68      4     count            u32, particles published by the last frame
72      8     buffer_base      u64, base of the buffer bytes, page-aligned
80      8     buffer_bytes     u64, bytes from buffer_base to region end
88      8     reserved[3]
...
512     -     buffer table
```

`buffer_base` is the first page boundary at or after `table_offset + buffer_count *
table_entry_bytes`, so the buffer bytes never share a page with the header or the table. Both
numbers are published, so neither side derives them from a size it remembers.

Buffer table entry, 64 bytes:

```text
0   4  kind             u32, see below
4   4  flags            u32, bit0 readable by the host, bit1 written by the device,
                          bit2 present, bit3 stable (never reallocated)
8   8  offset           u64, from the region base
16  8  bytes            u64
24  8  elements         u64
32  4  element_bytes    u32
36  4  stride_bytes     u32
40  4  min_alignment    u32, the binding offset alignment the backend needs
44  4  reserved         u32
48  8  reserved[2]
```

Kind codes (`mps_gpu_abi::BUFFER_*`):

| code | buffer | reals / words per element |
| --- | --- | --- |
| 0 | `pos_mass` | 4 f64 (`x, y, z, mass`) |
| 1 | `vel` | 4 f64 (`vx, vy, vz, 0`) |
| 2 | `cells` | 28 u32 (`CELLS_STRIDE`) |
| 3 | `offsets` | 1 u32, `count + 1` |
| 4 | `cell_starts` | 1 u32, `cell_count + 1` |
| 5 | `rho_pres` | 4 f64 (`density, pressure, 0, 0`) |
| 6 | `acc` | 12 f64 (the three `vec4` lanes of `MpsFluidOutV2::acc`) |
| 7 | `render_pos` | 4 f64 (`x, y, z, 0`), integrated position for a renderer |
| 8 | `render_vel` | 4 f64 (`vx, vy, vz, 0`) |
| 9 | `soft_positions` | 4 f64 (`MpsSoftOutV2::positions`) |
| 10 | `soft_inv_mass` | 1 f64 |
| 11 | `soft_edge_ends` | 2 u32 |
| 12 | `soft_edge_rest` | 1 f64 |
| 13 | `soft_incidence_starts` | 1 u32 |
| 14 | `soft_incidence_entries` | 1 u32 |

A region sized for `capacity` particles is laid out as:

```text
pos_mass        capacity * 32
vel             capacity * 32
cells           capacity * 112
offsets         (capacity + 1) * 4
cell_starts     (capacity + 1) * 4
rho_pres        capacity * 32
acc             capacity * 96
render_pos      capacity * 32
render_vel      capacity * 32
```

The per-particle sum is 376 bytes (`32+32+112+4+4+32+96+32+32`), so 100,000 particles need about
37.6 MB plus the 512-byte header and the 15 table entries. The 1 GiB per-allocation ceiling the
arena already respects leaves the region usable up to about 2.8 million particles, which is far
above the threshold at which the GPU path is worth running. The soft layout uses the same table
with kinds 9–14 and is sized by `particle_count` and `edge_count`; one region serves one stage at
a time, which the `stage` field records.

Why the integrated `render_pos` is its own buffer: the GPU computes `acc`, not a position. The
integration happens on the host today, and tier B publishes its result. Tier C/F can later move
integration to the device without changing the consumer contract, because the buffer already
exists.

## 6. Contract additions in `mps-gpu-abi`

`ABI_VERSION` stays `2`. The additions are a separate, optional capability with its own version:

```rust
/// Version of the optional region/share surface. A backend that exports none of the
/// symbols below is still a valid version-2 backend.
pub const SHARE_VERSION: u32 = 1;

/// Handle kinds a region can be exported as.
pub const HANDLE_WIN32: u32 = 0;
pub const HANDLE_FD: u32 = 1;
pub const HANDLE_DMABUF: u32 = 2;

/// What a backend can do with shared memory. Filled by `mps_gpu_share_caps_v1`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct MpsGpuShareCapsV1 {
    pub share_version: u32,
    /// bit0 host-memory import, bit1 region creation, bit2 win32 export,
    /// bit3 fd export, bit4 dma-buf export, bit5 timeline semaphore export.
    pub flags: u32,
    /// `VkPhysicalDeviceExternalMemoryHostPropertiesEXT::minImportedHostPointerAlignment`,
    /// 0 when import is unsupported.
    pub min_import_alignment: u64,
    /// Memory types that accept a host-pointer import (`VkMemoryHostPointerPropertiesEXT`).
    pub import_memory_type_bits: u32,
    /// Bitmask of `HANDLE_*` the backend can export.
    pub export_handle_types: u32,
    pub reserved: u32,
}

/// One externally owned region, described by the host.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct MpsGpuRegionDescV1 {
    pub version: u32,
    pub flags: u32,
    /// Base of the region's single mapping. Must be page-aligned.
    pub address: *mut u8,
    pub bytes: u64,
    pub buffer_count: u32,
    /// Offset of the buffer table inside the region (= 512 for v1).
    pub table_offset: u32,
    /// Size of one buffer-table entry (= 64 for v1).
    pub table_entry_bytes: u32,
    /// Where the buffer bytes start; the header publishes it, the host does not derive it.
    pub buffer_base: u64,
    pub reserved: u32,
}

/// The header a region answers with, for a C caller and for the host.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct MpsGpuRegionInfoV1 {
    /// Base of the region's single mapping (the address the JVM maps).
    pub address: *mut u8,
    pub bytes: u64,
    /// Incremented after every successful publish; 0 before the first one.
    pub epoch: u64,
    pub frame: u64,
    /// 0 empty, 1 fluid, 2 soft.
    pub stage: u32,
    /// Max particles the region was sized for.
    pub capacity: u32,
    /// Last publish or step status, [`STATUS_OK`] when clean.
    pub status: u32,
    pub buffer_count: u32,
    pub table_offset: u32,
    pub table_entry_bytes: u32,
    /// Particles the last publish wrote.
    pub count: u32,
    /// bit0 host-owned, bit1 device-owned, bit2 imported, bit3 exported.
    pub flags: u32,
    pub buffer_base: u64,
    pub reserved: u32,
}

/// An exportable handle for a device-owned region.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct MpsGpuExportV1 {
    pub handle: i64,       // HANDLE on Windows, fd on Linux
    pub semaphore: i64,    // exported timeline semaphore, 0 when unflagged
    pub handle_type: u32,
    pub memory_bytes: u64,
    pub flags: u32,
    pub reserved: u32,
}
```

New, **optional** symbols (resolved with `dlsym`-equivalent lookup; absence means "this backend
has no region support", not a load failure):

| symbol | signature | purpose |
| --- | --- | --- |
| `mps_gpu_share_caps_v1` | `fn(DeviceHandle, *mut MpsGpuShareCapsV1) -> i32` | what this device can do |
| `mps_gpu_region_create_v1` | `fn(DeviceHandle, u32 capacity, u32 flags, *mut MpsGpuRegionInfoV1) -> i32` | device-owned region (tier A/C) |
| `mps_gpu_region_destroy_v1` | `fn(DeviceHandle, *mut MpsGpuRegionInfoV1) -> i32` | free the device-owned region |
| `mps_gpu_region_attach_v1` | `fn(DeviceHandle, *const MpsGpuRegionDescV1, *mut RegionHandle) -> i32` | host/arena-owned region (tier D) |
| `mps_gpu_region_detach_v1` | `fn(DeviceHandle, RegionHandle) -> i32` | drop the imports |
| `mps_gpu_region_export_v1` | `fn(DeviceHandle, RegionHandle, u32 handle_type, *mut MpsGpuExportV1) -> i32` | tier E |
| `mps_gpu_buffer_view_v1` | `fn(DeviceHandle, u32 kind, *mut MpsGpuBufferViewV1) -> i32` | tier A |

`MpsGpuRegionInfoV1` carries the same numbers as the header the JVM reads (section 5), so a C
caller and a Java caller are handed one description rather than two. It is a Rust-side packing,
not an overlay of the wire layout: both sides read the header field by field, at the offsets
section 5 publishes.

`MpsGpuBufferViewV1`:

```rust
#[repr(C)]
pub struct MpsGpuBufferViewV1 {
    pub address: *mut u8,   // the vkMapMemory address of the stage buffer
    pub bytes: u64,
    pub kind: u32,
    pub generation: u32,    // bumped whenever the buffer is reallocated
    pub stride_bytes: u32,
    pub reserved: u32,
}
```

The loadable-library rule stays intact: `DEVICE_SYMBOLS` (the eleven required names) does not
grow, so a backend built before this change still loads and still runs both stages. The loader
gains a second list, `OPTIONAL_SYMBOLS`, and the host reports region support as absent when any
of them is missing.

## 7. Backend changes in `mps-vulkan`

### 7.1 Buffer carving (tier A and C)

`Context` gains a region table, one entry per live world region (the device is process-wide while
a region is per world, so several may be open at once):

```rust
struct Region {
    memory: vk::DeviceMemory,   // one allocation, HOST_VISIBLE | HOST_COHERENT
    mapped: *mut u8,
    bytes: u64,
    // One buffer per slot, each bound into `memory` at its published offset.
    buffers: [vk::Buffer; SLOT_COUNT],
    sizes: [u64; SLOT_COUNT],
    generation: u32,
    capacity: u32,
}

impl Context {
    fn create_region(&mut self, capacity: u32, flags: u32) -> Result<RegionHandle, Status>;
    fn bind_region_buffer(
        &self,
        region: &Region,
        kind: u32,
        offset: u64,
        bytes: u64,
    ) -> Result<vk::Buffer, Status>;
}
```

`RegionHandle` follows the contract's handle rule: an opaque `*mut c_void` this library produced,
passed back only to this library.

`Buffer::new` keeps its behaviour for the copy path. A carved buffer is created with
`vkCreateBuffer` + `vkBindBufferMemory(buffer, region.memory, offset)`; the descriptor range is
`{ offset: 0, range: WHOLE_SIZE }` because the binding already starts at the slot. Binding offsets
must satisfy `minStorageBufferOffsetAlignment`; the region layout keeps every slot on a 64-byte
boundary and the backend refuses (with a message) when the device reports a larger granularity
than 64.

Tier A is the same carving without the JVM writing: `mps_gpu_buffer_view_v1` answers the mapped
pointer and generation of the stage buffer the caller named.

### 7.2 Import (tier D)

Only when `VK_EXT_external_memory_host` is enabled and the memory type is importable:

```rust
// The instance is created at API_VERSION_1_0 (see `probe`) and `Context` keeps the loader as
// `_entry`, so the capability query runs through the KHR entry point, not the core 1.1 one.

// 1. Query once at probe:
let mut host = vk::PhysicalDeviceExternalMemoryHostPropertiesEXT::default();
let mut props = vk::PhysicalDeviceProperties2::default().push_next(&mut host);
context.instance.get_physical_device_properties2(physical, &mut props);
// host.min_imported_host_pointer_alignment, 4096 on both adapters measured here.

// 2. Check the buffer usage against the handle type:
let mut ext = vk::ExternalBufferProperties::default();
let info = vk::PhysicalDeviceExternalBufferInfo {
    usage: vk::BufferUsageFlags::STORAGE_BUFFER,
    handle_type: vk::ExternalMemoryHandleTypeFlags::HOST_ALLOCATION_EXT,
    ..Default::default()
};
ash::khr::external_memory_capabilities::Instance::new(&context.entry, &context.instance)
    .get_physical_device_external_buffer_properties(physical, &info, &mut ext);
// ext.external_memory_properties.external_memory_features must contain IMPORTABLE.

// 3. Import one allocation for the whole region:
let mut import = vk::ImportMemoryHostPointerInfoEXT {
    handle_type: vk::ExternalMemoryHandleTypeFlags::HOST_ALLOCATION_EXT,
    p_host_pointer: region.address.cast(),
    ..Default::default()
};
let allocate = vk::MemoryAllocateInfo {
    allocation_size: requirements.size,
    memory_type_index: importable_type,
    ..Default::default()
}.push_next(&mut import);
```

Rules the backend must enforce, and refuse loudly when they fail:

- `region.address` and every buffer offset are multiples of `min_import_alignment`;
- the whole region is one allocation (one import per region, buffers bound at offsets);
- the memory type is `HOST_VISIBLE | HOST_COHERENT` and importable — non-coherent imports need
  explicit cache maintenance the design does not want to carry, so they are refused;
- the region outlives every import: `region_detach` and `region_destroy` are the only ways out,
  and the host must destroy the region *after* releasing the device.

### 7.3 Export (tier E)

Only when the memory type reports `EXPORTABLE` for the chosen handle type, and only for a
`DEDICATED` allocation (`vk::MemoryDedicatedAllocateInfo`) created with `vk::ExportMemoryAllocateInfo`:

- Windows: `VK_KHR_external_memory_win32` + `vkGetMemoryWin32HandleKHR` (`OPAQUE_WIN32`), plus a
  `VK_KHR_external_semaphore_win32` timeline semaphore;
- Linux: `VK_KHR_external_memory_fd` + `vkGetMemoryFdKHR` (`OPAQUE_FD`), or
  `VK_EXT_external_memory_dma_buf` (`DMA_BUF_EXT`) when the device reports it, plus
  `VK_KHR_external_semaphore_fd`.

A host-visible exportable allocation is system memory on a discrete GPU; that is the price of a
JVM that maps it, and it is the same memory tier A already uses. The export is worth doing only
for a Java Vulkan consumer that keeps the buffer on the device. A tier-E region is therefore
device-owned without being host-owned (header `flags` bit1 set, bit0 clear), which is why the JVM
never maps it and why it is a second region kind rather than the tier-B region.

## 8. Host changes in `mps-core`

A new module `crates/mps-core/src/rapier/gpu/region.rs` owns the region lifecycle:

- `Region::create(device, capacity)` asks the backend (tier A/C) or allocates a page-aligned block
  with `std::alloc` and attaches it (tier D);
- `Region::publish(world, frame)` runs after a successful GPU stage and writes the packed inputs,
  the GPU outputs and the integrated `render_pos`/`render_vel` into the region, then bumps `epoch`
  with a `Release` store;
- `Region::view(kind)` answers `(address, bytes, generation)` for tier A;
- `Region::export(handle_type)` forwards to the backend for tier E.

The C surface is additive, in the same `gpu_*` family as `gpu_available`:

```c
struct Bool gpu_region_create(struct WorldHandle *world, uint32_t capacity,
                              struct MpsGpuRegionInfo *out);
void        gpu_region_destroy(struct WorldHandle *world);
struct Bool gpu_region_info(const struct WorldHandle *world,
                            struct MpsGpuRegionInfo *out);
struct Bool gpu_buffer_view(const struct WorldHandle *world, uint32_t kind,
                            struct MpsGpuBufferView *out);
struct Bool gpu_region_export(const struct WorldHandle *world, uint32_t handle_type,
                              struct MpsGpuExport *out);
```

The arena's segment allocator aligns to `SEGMENT_ALIGN` (64), so a region is not carved out of an
arena segment: the host calls `Layout::from_size_align(bytes, 4096)` itself, which keeps
`SEGMENT_ALIGN` at its published value and keeps the arena's layout untouched. A region is one
mapping, capped at 1 GiB (about 2.8 million particles); a larger request is refused rather than
split, so a JVM view never has to stitch two mappings.

`publish` is the only new per-frame work on the host and it is bounded: for a 100,000-particle
fluid it copies about 38 MB, the same order as the arena's body-slot publication; it can be
skipped entirely if no region is live.

## 9. Java side

### 9.1 The accessor

`crates/mps-unsafe/java/org/polaris2023/mps_rigid_body/util/GpuRegion.java`, in the same style as
`SharedArena.java`, over the checked `NativeMemory` view:

```java
public final class GpuRegion {
    public static final long MAGIC   = 0x3152_5550_4753_504DL; // "MPSGPUR1"
    public static final int  VERSION = 1;

    public static final int OFF_MAGIC = 0, OFF_VERSION = 8, OFF_FLAGS = 12,
        OFF_HEADER_BYTES = 16, OFF_BUFFER_COUNT = 20, OFF_REGION_BYTES = 24,
        OFF_EPOCH = 32, OFF_FRAME = 40, OFF_STAGE = 48, OFF_CAPACITY = 52,
        OFF_STATUS = 56, OFF_TABLE_OFFSET = 60, OFF_TABLE_ENTRY = 64,
        OFF_COUNT = 68, OFF_BUFFER_BASE = 72, OFF_BUFFER_BYTES = 80;

    public static GpuRegion map(NativeMemory memory) { /* validates magic + version */ }

    public long epoch()          { return memory.getLong(OFF_EPOCH); }   // volatile read
    public int  stage()          { return memory.getInt(OFF_STAGE); }
    public int  capacity()       { return memory.getInt(OFF_CAPACITY); }
    public int  count()          { return memory.getInt(OFF_COUNT); }     // published this frame
    public int  status()         { return memory.getInt(OFF_STATUS); }
    public NativeMemory buffer(int kind) { /* table walk, offset view */ }
    public double position(int particle, int lane) { /* buffer(7) + i * 32 + lane * 8 */ }
}
```

The epoch read must be volatile (`NativeMemory` already has `getLongVolatile`); everything else is
written before the release store the host performs, so an acquire read of the epoch orders the rest.

### 9.2 The JNI entries

Added to `crates/mps-jni/src/rapier/gpu.rs`, following the existing `jni!` forms:

```text
boolean gpuRegionCreate(long world, int capacity)
void    gpuRegionDestroy(long world)
long    gpuRegionAddress(long world)          // 0 when absent
long    gpuRegionBytes(long world)
boolean gpuBufferView(long world, int kind, long out)
boolean gpuRegionExport(long world, int handleType, long out)
boolean gpuShareCaps(long out)                          // what this device can do
```

The address is a `long` and the JVM reads it through `NativeMemory` with 64-bit offsets, so a
region is one mapping and needs no segment list; the 1 GiB cap above is what keeps it that way.

### 9.3 The frame loop a Java host writes

```java
// once
if (!MPSNative.gpuRegionCreate(world, 100_000)) {
    throw new IllegalStateException("gpu region refused, error " + MPSNative.abiLastErrorCode());
}
long addr  = MPSNative.gpuRegionAddress(world);
long bytes = MPSNative.gpuRegionBytes(world);
GpuRegion region = GpuRegion.map(new NativeMemory(addr, bytes));

// per frame
MPSNative.worldStep(world, deltaSeconds);     // the one JNI call; the GPU stage runs inside
long epoch = region.epoch();                 // no JNI call, a volatile read of mapped memory
if (epoch != renderedEpoch) {
    int n = region.count();                  // particles published this frame
    for (int i = 0; i < n; i++) {
        double x = region.position(i, 0);
        double y = region.position(i, 1);
        double z = region.position(i, 2);
        // feed the renderer; no array, no ByteBuffer, no copy
    }
    renderedEpoch = epoch;
}
```

If the host prefers `ByteBuffer`, `new NativeMemory(addr, bytes).view(offset, len)` plus a
`Unsafe`-backed `DoubleBuffer` view is the existing pattern; the design does not require one.

### 9.4 FFM hosts

A Java 22+ host can call the dispatcher directly, without `mps-jni`:

```java
var linker = Linker.nativeLinker();
var lib = SymbolLookup.libraryLookup(Path.of("mps-gpu.dll"), Arena.global());
var probe = linker.downcallHandle(lib.find("mps_gpu_probe_v1").orElseThrow(),
        FunctionDescriptor.of(JAVA_INT, ADDRESS, ADDRESS, ADDRESS));
// ... probe, then attach a region, then step
```

FFM is a second caller of the same contract; it does not need a second implementation. The design
only has to guarantee that every new entry takes plain integers and pointers.

## 10. Tier E: Java-owned Vulkan consuming the device memory

The sequence a Java Vulkan client performs (LWJGL or a hand-rolled FFM binding) is the mirror of
section 7.3:

1. `vkGetPhysicalDeviceExternalBufferProperties` for `OPAQUE_WIN32` and check `IMPORTABLE`;
2. `vkAllocateMemory` with `VkImportMemoryWin32HandleInfoKHR` (or `VkImportMemoryFdInfoKHR`) using
   the handle from `gpu_region_export`;
3. `vkCreateBuffer` + `vkBindBufferMemory` on that memory, then use it as an SSBO;
4. before consuming, `vkWaitSemaphores` on the imported timeline semaphore at the value the engine
   published in `MpsGpuExportV1`/region header; after consuming, signal it back so the engine can
   reuse the slot.

Constraints that make or break this tier, and that the implementation must check:

- the Java device must be the **same physical device** for `OPAQUE_WIN32` (Windows returns
  device-local handles); a VM or a second GPU cannot import it;
- the engine's allocation must be `EXPORTABLE` for that handle type and **dedicated**;
- the Java client must not map the memory itself: it is device-local on this tier;
- a Java OpenGL client (Minecraft) is a different interop chain (`WGL_NV_DX_interop2` or
  `GL_EXT_external_objects_win32`); that chain is **not** promised by this design and would be its
  own report.

Because no Vulkan consumer exists in this repository, tier E is accepted at contract level: a Rust
test consumer imports the exported handle into a second Vulkan device context and reads the buffer,
and the Java steps are documented. A JVM-side test would need an LWJGL dependency, which the test
tree does not have and this design does not add.

## 11. Compatibility rules

| combination | behaviour |
| --- | --- |
| new host + old backend (no optional symbols) | loads; region calls answer `STATUS_BACKEND_UNAVAILABLE` with "this backend has no region support"; both stages keep working |
| old host + new backend | ignores the new symbols; the backend's copy path runs |
| v2 stage structs | unchanged, byte for byte; a v2 step on a region-carved buffer and on a copy buffer is the same call |
| `ABI_VERSION` | stays 2; the region surface carries `SHARE_VERSION` and optional symbols |
| published C ABI | additive only; `include/rigid_body.h` is regenerated, no name or parameter changes |
| arena | untouched: no new header field, no version bump, `SEGMENT_ALIGN` stays 64 |
| Java accessors | `SharedArena`/`NativeMemory` untouched; `GpuRegion` is new |

The one deliberate coupling: a region is per world (the fluid and soft pipelines are per world),
while a device is per process. Two worlds may each own a region; the device serialises the steps
behind its existing lock, so a region never sees two writers.

## 12. Failure and refusal table

| condition | answer |
| --- | --- |
| backend has no region symbols | `STATUS_BACKEND_UNAVAILABLE`, host stays on the copy path |
| `capacity` is 0 | `STATUS_INVALID_ARGUMENT` |
| the region would exceed the 1 GiB cap or the device's budget | `STATUS_BUDGET_EXCEEDED` |
| `vkAllocateMemory` for the region fails | `STATUS_INIT_FAILED` with `vkAllocateMemory failed: …` |
| a particle count above `capacity` at publish time | `STATUS_BUDGET_EXCEEDED`; the region keeps its previous contents and `epoch` is not bumped |
| host region not page-aligned, or not `min_import_alignment` | `STATUS_INVALID_ARGUMENT` (tier D) |
| memory type not importable / not coherent | `STATUS_BACKEND_UNAVAILABLE` with the queried bits in the message |
| handle type not exportable | `STATUS_BACKEND_UNAVAILABLE` |
| device lost during a stepped region | `STATUS_DEVICE_LOST`, region marked unusable, the host latches |
| JVM reads `epoch` before the first publish | 0; `stage` 0 and `count` 0, the region is empty but already sized |

No region call panics: the optional entries run under `abi::guard_status` like every other export.

## 13. Verification plan

1. **ABI contract mirror** (`crates/mps-test/src/gpu/region_contract.rs`): struct sizes and
   field offsets, `SHARE_VERSION`, the optional-symbol list, and a check that
   `DEVICE_SYMBOLS` did not grow.
2. **Loader contract**: an old-style fake backend without the optional symbols still loads and
   still steps; region calls report unsupported.
3. **Region layout guard**: the Rust header constants equal the `GpuRegion.java` constants (the
   same guard `unsafe_/layout.rs` already runs for `SharedArena.java`), and the 64-byte entry
   alignment holds for every kind.
4. **Publish round-trip** (no device): a fake device that fills the region with a known pattern;
   `publish` must copy it, bump `epoch`, and leave `status` 0.
5. **Device parity with a region**: on the GTX 1060, the same fluid input stepped through the copy
   path and through a carved region must produce bit-identical `acc`/`rho_pres`, and the region
   contents must equal the read-back arrays.
6. **Java smoke test** (`crates/mps-test/java/gpu-region/`): the existing javac harness; the
   region address is read through `NativeMemory`, one particle's position is compared against the
   C entry's read-back, and the epoch protocol is exercised twice.
7. **Tier D on hardware**: `VK_EXT_external_memory_host` present on both adapters here; the test
   imports a host region and runs the parity comparison again.
8. **Tier E, if implemented**: a Rust test consumer imports the exported handle and its semaphore.
9. **Gates**: `cargo run -p xtask -- verify`, `dump-metrics` after any test-count change,
   `readme-metrics`, both READMEs and `devlog/main.md` updated.

## 14. Performance model and what to measure

The transport saving is easy to bound: the upload plus read-back of the stage buffers is
`32 + 32 + 112 + 4 + 4 = 184` bytes per particle up and `32 + 96 = 128` bytes back — for a
100,000-particle fluid, about 18 MB up and 13 MB back per step, plus the JNI-side array copies a
per-body Java API would need. Removing them is worth measuring, not asserting.

The measurements that decide whether tiers C–E are worth it:

| metric | method |
| --- | --- |
| step wall time, copy path vs region path | the existing device parity harness, 10k/50k/100k particles, 200 steps |
| host publish cost (tier B) | the same harness with publish on and off |
| PCIe traffic | GPU-side counters are unavailable here, so wall time on a discrete GPU is the proxy |
| JVM-side read cost | Java smoke test: 100k `position()` reads, compare against a `DoubleBuffer` copy |
| allocated region bytes | the region header, asserted against the formula in section 5 |

Acceptance threshold proposed: tier C must not be slower than the copy path at 100k particles, and
tier B's publish must stay under 10% of the step time; if either fails, the tier is reported as
not worth shipping rather than tuned indefinitely.

## 15. Risks and open questions

- **Windows handle mapping.** Tier A avoids the question because the backend hands out its own
  `vkMapMemory` pointer. Only tier E touches OS handles, and only after a Rust import test proves
  them on the target driver.
- **Import alignment.** 4096 bytes on both adapters here. A device with a larger alignment still
  works (the region allocator takes it from the caps), but a JVM that pre-allocates the region
  itself would have to honour it; the design keeps allocation on the engine side for that reason.
- **Fork change in tier C.** `FluidScratch`/`SoftScratch` becoming region-backed edits the
  vendored `rapier/` fork, which is the one part of the tree the workspace treats as a separate
  project. The alternative (the shader writing results twice) is rejected as a permanent design;
  if the fork change is not acceptable, tier C stops at "the GPU writes `acc` into the region in
  addition to its own buffer" and tier B's publish stays.
- **`render_pos` is integrated on the host.** Until a GPU integration pass exists (a separate
  feature, not a transport feature), the published positions are one host computation behind the
  device's `acc`. That is the honest limit of "zero-copy" for a renderer: the copy is gone, the
  computation placement is unchanged.
- **Second JVM / second process.** A region is process-local memory; a second JVM cannot map it
  without an OS-level shared section, which is future work and would change the ownership rules.
- **Async overlap.** The step is synchronous, so one buffer is enough and Java reads after the
  call returns. A double-buffered region (header bit4) is reserved for a future async path and is
  not implemented.
- **Java version.** `sun.misc.Unsafe` works from JDK 8 to 21+ with the flag the existing
  `NativeMemory` documents; `MemorySegment` needs 22. The design keeps `NativeMemory` as the
  primary path and documents FFM as an alternative.

## 16. Task breakdown

Ordered so every step is independently reviewable and the repo is green at the end of each.

| id | task | touches | evidence |
| --- | --- | --- | --- |
| J1 | `mps-gpu-abi`: `SHARE_VERSION`, region/buffer structs, `BUFFER_*` codes, optional-symbol list | `crates/mps-gpu-abi` | `region_contract` mirror, compile-time size asserts |
| J2 | `mps-vulkan`: region allocation, buffer carving, `buffer_view`, caps probe | `crates/mps-vulkan/src/device.rs` | device test: carved buffer parity |
| J3 | `mps-gpu` dispatcher + `mps-core` loader: optional symbols, status mapping | `crates/mps-gpu`, `crates/mps-core/src/rapier/gpu` | loader tests, old-backend test |
| J4 | `mps-core`: region lifecycle + publish, C entries under `ffi_guard` | `crates/mps-core/src/rapier/gpu/region.rs`, `.../gpu/mod.rs` | publish round-trip mirror, generated header |
| J5 | `mps-jni`: the seven region entries and the Java declaration ledger | `crates/mps-jni/src/rapier/gpu.rs` | JNI ledger guard, javac harness |
| J6 | `GpuRegion.java` + offset guard + smoke test | `crates/mps-unsafe/java`, `crates/mps-test/java/gpu-region` | offset guard, Java run |
| J7 | tier C: region-carved stage buffers and region-backed scratch | `crates/mps-vulkan`, `rapier/src/dynamics/particle_pipeline` | bit-identical parity, wall-time table |
| J8 | tier D: `VK_EXT_external_memory_host` import + caps refusal | `crates/mps-vulkan` | hardware run on both adapters |
| J9 | tier E: export + timeline semaphore + documented Java steps | `crates/mps-vulkan` | Rust import consumer |

J1–J6 are the shippable "Java reads GPU data with no copy" milestone. J7–J9 are gated on J1–J6
being green and on a measured need.
