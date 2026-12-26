#ifndef RIGID_BODY_H
#define RIGID_BODY_H

#pragma once

/* Generated with cbindgen:0.29.4 */

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
/* -------------------------------------------------------------------------
 * Feature-gated exports - NOT part of the default build
 *
 * Every symbol listed below is declared by this header but defined only when
 * the named Cargo feature is enabled, so the default cdylib does not export
 * it. A host that compiles against this header and links that default library
 * fails at load time, not at compile time. Enable the feature, or do not
 * reference the symbol.
 *
 * The list is generated text, kept in sync with crates/mps-test/build.rs by
 * `cargo run -p xtask -- verify`, which fails when the two disagree.
 *
 * anvilkit-bridge:
 *   anvilkit_app_apply_aero_surfaces
 *   anvilkit_app_apply_aero_voxel_grid
 *   anvilkit_app_apply_fluid_aabb_forces
 *   anvilkit_app_apply_trajectory_forces
 *   anvilkit_app_constraint_to_joint
 *   anvilkit_app_create
 *   anvilkit_app_create_constraint
 *   anvilkit_app_destroy
 *   anvilkit_app_entity_to_body
 *   anvilkit_app_entity_to_collider
 *   anvilkit_app_entity_to_soft_body
 *   anvilkit_app_remove_constraint
 *   anvilkit_app_set_material
 *   anvilkit_app_set_transform
 *   anvilkit_app_spawn_body
 *   anvilkit_app_spawn_body_with_collider
 *   anvilkit_app_spawn_soft_body
 *   anvilkit_app_sync_to_world
 *   anvilkit_app_update
 *   material_elastic_collision_relative_speed
 *   material_hertz_contact_force
 *   material_stress_strain_linear
 * relative-force:
 *   rigid_body_add_force_at_local_point
 *   rigid_body_add_force_at_local_point_flag
 *   rigid_body_add_torque_at_local_point
 *   rigid_body_add_torque_at_local_point_flag
 *   world_get_relative_force_enabled
 *   world_get_relative_force_local_point
 *   world_remove_relative_force
 *   world_set_relative_force_enabled
 *   world_set_relative_force_local_point
 * ------------------------------------------------------------------------- */


/**
 * Upper bound on balloon particles accepted in one creation call.
 *
 * The shell has `rings · segments + 2` particles and `add_triangle` dedups
 * its edges with an O(existing-edges) scan, giving O(n²) build cost — 4k
 * particles (~8k edges) keeps that well under a second while capping
 * allocation on hostile inputs.
 */
#define BALLOON_MAX_PARTICLES 4096

/**
 * Maximum number of requests a single batch can hold.  Prevents a runaway
 * caller from exhausting memory before [`ColliderBatch::execute`] runs.
 */
#define MAX_BATCH_REQUESTS 100000

/**
 * Maximum number of compound parts in a single merged collider.  Rapier's
 * compound shape stores parts in a `Vec` so the practical limit is available
 * memory; we cap to keep broadphase insertion tractable.
 */
#define MAX_COMPOUND_PARTS 50000

/**
 * Upper bound on cloth particles accepted in one creation call.
 *
 * 512 × 512 ≈ 262k particles ≈ 1M springs keeps a single cloth well inside
 * interactive-step territory and caps allocation on hostile inputs.
 */
#define CLOTH_MAX_PARTICLES 262144

/**
 * Property numbers for `collider_set_param`.
 *
 * This is a **separate number space** from `SOFT_PARAM_*` — the two channels have
 * different entity types, so mixing them would be meaningless.
 */
#define COLLIDER_PARAM_FRICTION 0

#define COLLIDER_PARAM_ROLLING_RESISTANCE 1

#define COLLIDER_PARAM_RESTITUTION 2

#define COLLIDER_PARAM_CONTACT_FORCE_EVENT_THRESHOLD 3

/**
 * Friction combine rule: `0`=Average, `1`=Min, `2`=Multiply, `3`=Max, `4`=ClampedSum.
 *
 * **Note**: consistent with the dedicated `collider_set_friction_combine_rule`
 * entry point, an out-of-range value is silently treated as `Average` (that entry
 * point's `_ =>` branch). This is existing behaviour; the channel follows it rather
 * than switching to rejection — changing the semantics is a separate decision and
 * does not belong in a convergence change.
 */
#define COLLIDER_PARAM_FRICTION_COMBINE_RULE 4

#define COLLIDER_PARAM_RESTITUTION_COMBINE_RULE 5

/**
 * Active event bits (bitfield, see `active_events_from_bits`).
 */
#define COLLIDER_PARAM_ACTIVE_EVENTS 6

/**
 * Active hook bits (bitfield, see `active_hooks_from_bits`).
 */
#define COLLIDER_PARAM_ACTIVE_HOOKS 7

/**
 * Sensor flag (`0` = solid, non-`0` = sensor).
 */
#define COLLIDER_PARAM_SENSOR 8

/**
 * Property numbers for `collider_set_vec3_param`.
 */
#define COLLIDER_VEC3_TRANSLATION 0

/**
 * Rotation uses a quaternion, which goes through `collider_set_quat_param` (4 components).
 */
#define COLLIDER_QUAT_ROTATION 0

/**
 * Property numbers for `collider_set_u32x2_param`.
 */
#define COLLIDER_U32X2_COLLISION_GROUPS 0

#define COLLIDER_U32X2_SOLVER_GROUPS 1

/**
 * Hard upper bound on the expected hail impacts one body may receive from a
 * single hail cell in one [`disaster_apply_forces`] call.
 *
 * `intensity · reference_area · dt` is host-supplied and otherwise unbounded:
 * an intensity of `1e9` at `1/60 s` with a 1 m² reference area would drive
 * ~1.7e7 loop iterations per body, and a larger `dt` reaches billions. A cell
 * whose expected count exceeds this cap is rejected with `ERR_CAPACITY` before
 * any body is touched, so one bad host value can neither stall the step nor
 * overflow the reported counter.
 */
#define MPS_MAX_HAIL_IMPACTS 1000000

#define ERR_OK 0

#define ERR_NULL_POINTER 1

#define ERR_INVALID_ARGUMENT 2

#define ERR_NOT_FOUND 3

#define ERR_CAPACITY 4

#define ERR_UNSUPPORTED 5

#define ERR_INTERNAL 6

/**
 * Upper bound on `capacity`.
 *
 * The C ABI passes the queue as a bare pointer with **no length parameter**,
 * so every bounds check inside this module is faith-based: the length of the
 * `bitmap()` / `payload()` slices is derived from `capacity`, which the
 * producer writes. Without a cap a corrupt or hostile header (`capacity =
 * 1 << 40` is a valid power of two) makes `from_raw_parts` describe petabytes
 * and the very first indexed access is out of bounds.
 *
 * 1 M slots is 56 MiB of payload at stride 7 and far above any realistic
 * per-frame force batch.
 */
#define MAX_FORCE_QUEUE_CAPACITY (1 << 20)

/**
 * Magic stamped into every live [`WorldHandle`] so a stale or forged `jlong`
 * can be detected instead of dereferenced (use-after-free / wild pointer).
 */
#define WORLD_HANDLE_MAGIC 5571044408009313348

/**
 * Upper bound on the reserved slot count. The C ABI passes a bare count.
 */
#define MAX_INGRESS_SLOTS (1 << 16)

/**
 * Upper bound on rope particles accepted in one creation call.
 *
 * Ropes are one-dimensional; 64k particles is far past any interactive
 * tether use and caps allocation on hostile inputs.
 */
#define ROPE_MAX_PARTICLES 65536

/**
 * Compression compliance used in unilateral (cable) mode.
 *
 * With `dt = 1/60 s` the XPBD projection weight `α/dt²` reaches ~3.6e12,
 * dwarfing typical inverse masses (~10), so the positional correction on the
 * compression side is ~1e-12 of a normal constraint — i.e. shortening is
 * free, which is exactly what a cable is.
 */
#define ROPE_CABLE_COMPRESSION_COMPLIANCE 1e9

/**
 * Gravitational constant (N·m²/kg²).
 */
#define G 6.67430e-11

/**
 * Number of `f64` values `world_joint_limits_out` writes.
 *
 * One `limit_axes` mask plus six `(min, max)` pairs, one per joint axis.
 */
#define JOINT_LIMITS_OUT_LEN 13

/**
 * Number of `f64` values `world_joint_motor_out` writes.
 *
 * One `motor_axes` mask plus six motor rows of six fields each.
 */
#define JOINT_MOTOR_OUT_LEN 37

#define MAGIC 1414745680

/**
 * Hard upper bounds on the shared terrain material table.
 *
 * The table header comes from the host, so its counts are untrusted input: an
 * `i32` that the native side never validated would otherwise size the vectors
 * and the read loop. 4k materials and 64k palette entries are far above any
 * real resource pack.
 */
#define MPS_MAX_GLOBAL_MATERIALS 4096

#define MPS_MAX_GLOBAL_PALETTE 65536

/**
 * Upper bound on the reserved body count, mirroring the arena conventions
 * elsewhere in this crate: the C ABI carries a bare count, so it is capped
 * before any allocation is sized from it.
 */
#define MAX_MIRROR_BODIES (1 << 20)

/**
 * Pair-stage traversal: one stack per particle (gather pass pushes the 27
 * neighbourhood cell slots, force pass pops them).
 */
#define MPS_FLUID_STACK_MODE_PER_PARTICLE 0

/**
 * Pair-stage traversal: one parallel stack per cell (each particle is pushed
 * once, then popped to emit its pairs).
 */
#define MPS_FLUID_STACK_MODE_PER_CELL 1

/**
 * GPU policy: probe a device when the build and the machine have one.
 */
#define MPS_FLUID_GPU_MODE_AUTO 0

/**
 * GPU policy: never load a driver, never probe, never fall back to the GPU.
 */
#define MPS_FLUID_GPU_MODE_OFF 1

/**
 * The last step ran on a GPU, so the `MPS_FLUID_GPU_UNAVAILABLE_*` codes do not
 * apply.
 */
#define MPS_FLUID_GPU_OK 0

/**
 * GPU compute is disabled by the switch or by one of the latches.
 */
#define MPS_FLUID_GPU_UNAVAILABLE_DISABLED 1

/**
 * This library was built without the `gpu` cargo feature.
 */
#define MPS_FLUID_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED 2

/**
 * No adapter matched the configured policy.
 */
#define MPS_FLUID_GPU_UNAVAILABLE_NO_ADAPTER 3

/**
 * The platform cannot host a compute device.
 */
#define MPS_FLUID_GPU_UNAVAILABLE_UNSUPPORTED_PLATFORM 4

/**
 * The `f64` build refused an `f32`-only device.
 */
#define MPS_FLUID_GPU_UNAVAILABLE_PRECISION_MISMATCH 5

/**
 * Adapter or device initialisation failed.
 */
#define MPS_FLUID_GPU_UNAVAILABLE_INIT_FAILED 6

/**
 * The device was lost, or a submission failed, after initialisation.
 */
#define MPS_FLUID_GPU_UNAVAILABLE_DEVICE_LOST 7

/**
 * The cloud is below the configured `min_particles_for_gpu` threshold.
 */
#define MPS_FLUID_GPU_UNAVAILABLE_TOO_FEW_PARTICLES 8

/**
 * The step needs more GPU working memory than the configured pair budget.
 */
#define MPS_FLUID_GPU_UNAVAILABLE_BUDGET_EXCEEDED 9

/**
 * No GPU library is loaded: absent, unloadable, or rejected by the loader. This is
 * what a build without a GPU deployment reports; 2 keeps its old meaning (`no GPU
 * support compiled in`) and is never produced any more.
 */
#define MPS_FLUID_GPU_UNAVAILABLE_LIBRARY_MISSING 10

/**
 * A GPU library is loaded but this backend cannot run here: no driver, no CUDA
 * runtime, an unsupported device.
 */
#define MPS_FLUID_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE 11

/**
 * Scalar CPU code, one thread.
 */
#define MPS_FLUID_BACKEND_CPU_SCALAR 0

/**
 * Explicitly vectorised CPU code (4- or 8-wide lanes).
 */
#define MPS_FLUID_BACKEND_CPU_SIMD 1

/**
 * CPU code parallelised over the worker threads.
 */
#define MPS_FLUID_BACKEND_CPU_PARALLEL 2

/**
 * wgpu compute on a GPU adapter.
 */
#define MPS_FLUID_BACKEND_GPU 3

/**
 * Vulkan.
 */
#define MPS_FLUID_GPU_API_VULKAN 0

/**
 * Direct3D 12. Published; no backend reports it.
 */
#define MPS_FLUID_GPU_API_DX12 1

/**
 * Metal. Published; no backend reports it.
 */
#define MPS_FLUID_GPU_API_METAL 2

/**
 * OpenGL / OpenGL ES. Published; no backend reports it.
 */
#define MPS_FLUID_GPU_API_OPENGL 3

/**
 * CUDA. Published; no backend reports it.
 */
#define MPS_FLUID_GPU_API_CUDA 4

/**
 * CANN (Ascend NPU). Published; no backend reports it.
 */
#define MPS_FLUID_GPU_API_CANN 5

/**
 * OpenCL. Published; no backend reports it.
 */
#define MPS_FLUID_GPU_API_OPENCL 6

/**
 * A discrete GPU with its own memory.
 */
#define MPS_FLUID_DEVICE_CLASS_DISCRETE 0

/**
 * A GPU sharing system memory.
 */
#define MPS_FLUID_DEVICE_CLASS_INTEGRATED 1

/**
 * A GPU exposed by a virtualisation or remote-desktop layer.
 */
#define MPS_FLUID_DEVICE_CLASS_VIRTUAL 2

/**
 * A CPU implementation of the graphics API (WARP, lavapipe, SwiftShader).
 */
#define MPS_FLUID_DEVICE_CLASS_SOFTWARE 3

/**
 * The API did not report a class.
 */
#define MPS_FLUID_DEVICE_CLASS_UNKNOWN 4

/**
 * The kernels run in 32-bit floats.
 */
#define MPS_FLUID_PRECISION_F32 0

/**
 * The kernels run in 64-bit floats (reserved: no stock WebGPU device offers it).
 */
#define MPS_FLUID_PRECISION_F64 1

/**
 * SoA attribute selector: world-space positions (vector).
 */
#define MPS_FLUID_SOA_POSITION 0

/**
 * SoA attribute selector: velocities (vector).
 */
#define MPS_FLUID_SOA_VELOCITY 1

/**
 * SoA attribute selector: acceleration of the last step (vector).
 */
#define MPS_FLUID_SOA_ACCELERATION 2

/**
 * SoA attribute selector: masses (scalar).
 */
#define MPS_FLUID_SOA_MASS 3

/**
 * SoA attribute selector: SPH density of the last step (scalar).
 */
#define MPS_FLUID_SOA_DENSITY 4

/**
 * SoA attribute selector: SPH pressure of the last step (scalar).
 */
#define MPS_FLUID_SOA_PRESSURE 5

/**
 * Property numbers for `rigid_body_set_param`.
 */
#define RIGID_BODY_PARAM_ENABLE_CCD 0

/**
 * `wake_up(strong)`: non-zero = strong wake-up (clears the sleep timer), zero = normal wake-up.
 */
#define RIGID_BODY_PARAM_WAKE_UP 1

/**
 * `enabled`: pauses/resumes the simulation of this body.
 */
#define RIGID_BODY_PARAM_ENABLED 2

/**
 * Property numbers for `rigid_body_set_vec3_flag_param`.
 *
 * **The accumulating kind (0~3) and the setting kind (4~6) must be numbered separately** — see the semantic split above.
 */
#define RIGID_BODY_VEC3_ADD_FORCE 0

#define RIGID_BODY_VEC3_ADD_TORQUE 1

#define RIGID_BODY_VEC3_APPLY_IMPULSE 2

#define RIGID_BODY_VEC3_APPLY_TORQUE_IMPULSE 3

#define RIGID_BODY_VEC3_SET_LINVEL 4

#define RIGID_BODY_VEC3_SET_ANGVEL 5

#define RIGID_BODY_VEC3_SET_TRANSLATION 6

/**
 * Number of bits [`Access`] can hold. Raising it past 64 means widening the
 * masks; the type is `u64` on purpose so a claim is one CAS.
 */
#define SUBSYSTEM_COUNT 17

/**
 * Shard mask meaning "all bodies". A job that does not narrow itself to a shard
 * range conflicts with every other body job.
 */
#define ALL_BODY_SHARDS UINT64_MAX

/**
 * Magic number identifying a valid arena: "MPS_AREN"
 */
#define MPS_CORE_ARENA_MAGIC 5571044407640212814

/**
 * Current arena layout version — increment when layout changes.
 *
 * Named `MPS_ARENA_VERSION` (not `ARENA_VERSION`) because cbindgen turns this
 * const into a C macro in `include/rigid_body.h`, and a bare `ARENA_VERSION`
 * macro would collide with `cosmos.h`'s `ARENA_VERSION 1` when a host includes
 * both headers. A protocol v3 (new arena layout) must still bump this value.
 *
 * v3 widened the command slot from 32 to 64 bytes (see [`CommandType`]), so
 * every host has to re-read `cmd_slot_stride` from the header instead of
 * hard-coding 32.
 *
 * v4 widened the header from 128 to 160 bytes (the frame counter and the three
 * joint-region words, plus alignment padding) and appended the joint region
 * after the event ring, so a host has to re-read `body_slots_offset`-implied
 * numbers — in practice `MPS_CORE_HEADER_SIZE` and the `joint_*` words — and
 * must not keep the old 128 anywhere.
 *
 * v5 widened the body slot from 96 to 128 bytes (the rotation was **appended**,
 * so no existing field moved), grew the header from 160 to 176 bytes (the two
 * body-cold words) and appended an optional body cold region after the joint
 * region. A host must re-read `MPS_CORE_BODY_SLOT_STRIDE`,
 * `MPS_CORE_HEADER_SIZE` and the `body_cold_*` words instead of keeping the old
 * 96 / 160 anywhere.
 *
 * v6 widened the body slot from 128 to 144 bytes again — the `flags` word at
 * offset 128 (bit0 = "this payload differs from the one the previous published
 * frame carried") and its 12 zero reserved bytes were **appended**, so every
 * field a host already reads kept its offset, the header stayed 176 bytes and
 * no header word was added. A host must re-read `MPS_CORE_BODY_SLOT_STRIDE`
 * (and, on the cold side, bit2 of the existing flags word) instead of keeping
 * the old 128.
 *
 * v7 gives the collider slot a `flags` word too: the 80-byte record grew to 96
 * bytes with `flags` at 80 (bit0 = the same "differs from the previous published
 * frame" answer) and 12 zero reserved bytes behind it, so no existing collider
 * field moved but `COLLIDER_SLOT_STRIDE` /
 * [`MPS_CORE_COLLIDER_SLOT_STRIDE`] did. The joint record keeps its 128 bytes:
 * its existing flags word gained bit2 with that same meaning. No header word was
 * added or moved, and a host must re-read the collider stride (offset 52)
 * instead of keeping the old 80.
 */
#define MPS_ARENA_VERSION 7

/**
 * Strides (must match Java side exactly)
 *
 * 144 bytes: the 96-byte record every arena shares up to `user_data`, the
 * body's orientation as four `f64` at 96..128, and then the appended `flags`
 * word at 128 (`mps_arena::header::BODY_SLOT_FLAG_CHANGED`) plus 12 reserved
 * bytes that are always zero. Both were appended, so every offset a host
 * already reads kept its number.
 */
#define MPS_CORE_BODY_SLOT_STRIDE 144

/**
 * Body cold record stride — one 64-byte record per body slot, in the optional
 * cold region laid out last (see the module docs for the field table).
 */
#define MPS_CORE_BODY_COLD_SLOT_STRIDE 64

/**
 * Collider slot stride — 96 bytes since arena version 7: the 80-byte record
 * every earlier version published, then the appended `flags` word at 80
 * (`mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED`) and 12 reserved bytes that
 * are always zero. Both were appended, so every collider field a host already
 * reads kept its offset.
 */
#define MPS_CORE_COLLIDER_SLOT_STRIDE 96

/**
 * The stride under the name this crate has always published it with. Kept as
 * one more spelling of the same published number rather than a second value:
 * the two are pinned to each other below.
 */
#define COLLIDER_SLOT_STRIDE 96

/**
 * Command slot stride — 64 bytes in command protocol v3 (was 32 in v2).
 */
#define MPS_CORE_CMD_SLOT_STRIDE 64

/**
 * Event record stride — the 64-byte event record `mps_arena::header` owns.
 *
 * A literal (not `mps_arena::header::EVENT_SLOT_BYTES`) for the same reason as
 * [`MPS_CORE_CMD_ARG_COUNT`]: cbindgen emits this const as the C macro
 * `EVENT_SLOT_STRIDE` and cannot render a cross-crate path into a macro body,
 * so the number stays here and is pinned to `mps-arena`'s value by an assertion
 * below — a drift fails the build instead of publishing a header that disagrees
 * with the ring behind it.
 */
#define EVENT_SLOT_STRIDE 64

/**
 * Joint record stride — one 128-byte record per joint (see the module docs for
 * the field table).
 */
#define MPS_CORE_JOINT_SLOT_STRIDE 128

/**
 * Byte offset of the `cmd_type` field inside a command slot.
 */
#define MPS_CORE_CMD_OFF_TYPE 0

/**
 * Byte offset of the `body_index` field inside a command slot.
 */
#define MPS_CORE_CMD_OFF_BODY 4

/**
 * Byte offset of `a0`, the first `f64` argument, inside a command slot.
 */
#define MPS_CORE_CMD_OFF_ARG0 8

/**
 * Distance between two consecutive `f64` arguments inside a command slot.
 */
#define MPS_CORE_CMD_ARG_STRIDE 8

/**
 * Number of `f64` arguments a command slot carries.
 *
 * A literal (not `CMD_ARG_COUNT`) because cbindgen emits it as a C macro: a
 * cross-item reference would leave `#define ... CMD_ARG_COUNT` in the header,
 * which no C compiler can resolve. The assertion below pins the two together.
 */
#define MPS_CORE_CMD_ARG_COUNT 7

/**
 * Command-protocol version this build speaks.
 *
 * The host declares the version it speaks in header `flags`, shifted left by
 * [`MPS_CMD_HOST_PROTOCOL_SHIFT`]; the drain rejects every command with
 * `ERR_UNSUPPORTED` when the declaration is missing or differs.
 */
#define MPS_CMD_PROTOCOL_VERSION 3

/**
 * Bit offset of the host's protocol declaration inside the header `flags` field.
 */
#define MPS_CMD_HOST_PROTOCOL_SHIFT 16

/**
 * Header offset of the cumulative rejected-command counter.
 */
#define MPS_CORE_CMD_REJECTED_OFFSET 124

/**
 * Header size in bytes.
 *
 * 176 = the frame-bearing header, which carries the frame counter, the three
 * joint-region words, `body_slots_offset` (offset 152, value 176 — the base of
 * the body slots, published so a host never derives it from a header size) and
 * the two body-cold words (`body_cold_slots` at 160, `body_cold_slot_stride` at
 * 168). 128 is the *regional* header every arena flavour shares; the 48 extra
 * bytes hold the frame words, the joint words, that base and the cold words.
 */
#define MPS_CORE_HEADER_SIZE 176

/**
 * Upper bounds for arena capacities — defense against absurd FFI requests.
 *
 * `1e8` is the largest capacity the segmented layout can describe: every slot
 * index stays a `u32`, and the total allocation stays inside
 * [`MPS_CORE_MAX_ARENA_TOTAL_BYTES`]. It is *not* a memory recommendation —
 * 1e8 body slots alone are 10 GB of host RSS.
 */
#define MPS_CORE_MAX_ARENA_BODIES 100000000

#define MPS_CORE_MAX_ARENA_COLLIDERS 100000000

#define MPS_CORE_MAX_ARENA_EVENTS 100000000

#define MPS_CORE_MAX_ARENA_COMMANDS 100000000

/**
 * Number of joint records every `mps-core` arena reserves.
 *
 * Unlike the body, collider, event and command capacities — which the host
 * chooses per arena — the joint capacity is fixed here, because
 * `world_create_shared_arena`'s parameter list is published ABI and may not
 * grow a parameter. Every core arena therefore reserves this many 128-byte
 * records, i.e. 2 MiB, whatever its body capacity is: a joint needs two bodies,
 * but a scene can easily hold more joints than bodies (a ragdoll, a chain), so
 * deriving the capacity from `max_bodies` would silently truncate real scenes.
 * A scene with more joints than this publishes the first `MPS_CORE_MAX_JOINTS`
 * records and `joint_count` stops there — it never reports a count the region
 * cannot hold.
 */
#define MPS_CORE_MAX_JOINTS 16384

/**
 * Fixed logical block size of one arena segment (1 GiB).
 *
 * The arena is one logical address space split over several allocations of at
 * most this many bytes each, because a host mapping (`java.nio.ByteBuffer`,
 * FFM `MemorySegment` created from a `jint`-capacity buffer) is limited to
 * `i32::MAX` bytes per mapping. 1 GiB leaves the `int` index arithmetic four
 * doublings of headroom.
 */
#define MPS_CORE_ARENA_SEGMENT_BYTES ((1024 * 1024) * 1024)

/**
 * Hard cap on how many segments an arena may be split into (1024 × 1 GiB).
 */
#define MPS_CORE_ARENA_MAX_SEGMENTS 1024

/**
 * Header `flags` bit 0: the arena spans more than one mapping, so the host must
 * use the `world_get_shared_arena_segment_*` accessors instead of mapping
 * `address()` + `size()` as one buffer.
 */
#define MPS_CORE_ARENA_FLAG_SEGMENTED 1

/**
 * Hard cap on the total arena allocation, summed over every segment
 * (1024 segments × 1 GiB = 1 TiB).
 *
 * Segmentation removed the old fixed 256 MiB ceiling: the real limit is now the
 * segment count times the segment size, and beyond that the allocator itself.
 */
#define MPS_CORE_MAX_ARENA_TOTAL_BYTES (((1024 * 1024) * 1024) * 1024)

/**
 * Integration params region: dt(8) + solver_iterations(4) + ccd_substeps(4) + gravity(24)
 */
#define INTEGRATION_PARAMS_SIZE 40

/**
 * Force summary region: max_reynolds(8) + external force(24) + drag force(24) + counts(8)
 */
#define FORCE_SUMMARY_SIZE 64

/**
 * Number of `f64` arguments carried by one command slot.
 */
#define CMD_ARG_COUNT 7

/**
 * Tolerance on `|‖q‖ − 1|` for a quaternion received over the command ring.
 *
 * The ring is untrusted cross-process input, so a quaternion that is not
 * already unit-length is rejected instead of being normalised: normalising
 * would silently accept an axis-angle vector (the protocol-v2 meaning of
 * `SetRotation`) and turn it into a completely different orientation.
 */
#define QUAT_NORM_TOLERANCE 1e-3

/**
 * Highest command number this build understands.
 */
#define CommandType_MAX (uint32_t)CommandType_ApplyImpulseAtPoint

/**
 * Property numbers for `soft_body_set_param` / `soft_body_get_param`.
 *
 * cbindgen exports every `pub const u32` as a `#define SOFT_PARAM_*` in the header,
 * so the C side needs no manual synchronisation. But **the header is generated**,
 * so a value drift only shows up on rebase; the tests therefore still check every
 * Rust constant against `soft_body_param_abi_version()` one by one (see
 * `crates/mps-test/src/rapier/soft_body.rs`).
 */
#define SOFT_PARAM_COROTATED 0

#define SOFT_PARAM_NEO_HOOKEAN 1

#define SOFT_PARAM_PRESSURE 2

#define SOFT_PARAM_DAMPING 3

#define SOFT_PARAM_SUBSTEPS 4

#define SOFT_PARAM_ACTIVATION 5

/**
 * Self-collision contact friction coefficient μ (self-collision must be enabled first; 0 ≤ μ ≤ 1).
 */
#define SOFT_PARAM_SELF_COLLISION_FRICTION 6

/**
 * Cross-body collision contact friction coefficient μ (cross-body collision must be enabled first; 0 ≤ μ ≤ 1).
 */
#define SOFT_PARAM_CROSS_COLLISION_FRICTION 7

/**
 * Volume-conservation constraint compliance (`0` = hard / incompressible).
 */
#define SOFT_PARAM_VOLUME_CONSERVATION 8

/**
 * Property numbers for `soft_body_clear_param`.
 *
 * They reuse the number space of `set_param`: when a property can be both set and
 * cleared, the same number is used, so the host only has to keep one property
 * table.
 */
#define SOFT_CLEAR_WIND 0

#define SOFT_CLEAR_PRESSURE 1

#define SOFT_CLEAR_SELF_COLLISION 2

#define SOFT_CLEAR_CROSS_COLLISION 3

#define SOFT_CLEAR_VOLUME_CONSERVATION 4

#define SOFT_CLEAR_COROTATED 5

#define SOFT_CLEAR_NEO_HOOKEAN 6

#define SOFT_CLEAR_COHESION 7

/**
 * Property numbers for `soft_body_set_indexed_param`.
 */
#define SOFT_IDX_SPRING_STIFFNESS 0

#define SOFT_IDX_SPRING_ACTIVATION 1

#define SOFT_IDX_DISTANCE_COMPLIANCE 2

#define SOFT_IDX_DISTANCE_ACTIVATION 3

#define SOFT_IDX_DISTANCE_COMPRESSION 4

/**
 * `ForceKind::Custom` discriminator for soft-body internal spring/damping forces.
 * Routed through `force_containers` so they share the same `Persistent` lifecycle
 * and `compute_body_effective_forces` summation as gravity/thrust (Phase 2).
 */
#define SOFT_SPRING_CUSTOM_ID 20546

/**
 * GPU policy: run the limiter on a device when the build and the machine have one.
 */
#define MPS_SOFT_PIPELINE_GPU_MODE_AUTO 0

/**
 * GPU policy: never load a driver, never probe, never fall back to the GPU.
 */
#define MPS_SOFT_PIPELINE_GPU_MODE_OFF 1

/**
 * The last step projected on a device, so the `MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_*`
 * codes do not apply.
 */
#define MPS_SOFT_PIPELINE_GPU_OK 0

/**
 * GPU compute is disabled by the switch or by one of the latches.
 */
#define MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_DISABLED 1

/**
 * This library was built without the `gpu` cargo feature.
 */
#define MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED 2

/**
 * No adapter matched the configured policy.
 */
#define MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_NO_ADAPTER 3

/**
 * The platform cannot host a compute device.
 */
#define MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_UNSUPPORTED_PLATFORM 4

/**
 * The `f64` build refused an `f32`-only device.
 */
#define MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_PRECISION_MISMATCH 5

/**
 * Adapter or device initialisation failed.
 */
#define MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_INIT_FAILED 6

/**
 * The device was lost, or a submission failed, after initialisation.
 */
#define MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_DEVICE_LOST 7

/**
 * The edge stream is below the configured `min_edges` threshold.
 */
#define MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_TOO_FEW_EDGES 8

/**
 * A dispatch or submission ran out of the working memory the policy allows.
 */
#define MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_BUDGET_EXCEEDED 9

/**
 * No GPU library is loaded: absent, unloadable, or rejected by the loader.
 */
#define MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_LIBRARY_MISSING 10

/**
 * A GPU library is loaded but this backend cannot run here.
 */
#define MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE 11

/**
 * Force cancellation is off: the registries are applied as stored.
 */
#define MPS_SOFT_PIPELINE_CANCEL_MODE_OFF 0

/**
 * Cancellation fades what the material holds off at `rate_per_s` per second.
 */
#define MPS_SOFT_PIPELINE_CANCEL_MODE_GRADUAL 1

/**
 * Cancellation removes the opposed part in one step (servo-like forces).
 */
#define MPS_SOFT_PIPELINE_CANCEL_MODE_INSTANT 2

/**
 * Cancellable kind bit: steady thrust.
 */
#define MPS_SOFT_PIPELINE_CANCEL_THRUST (1 << 0)

/**
 * Cancellable kind bit: aerodynamic wind.
 */
#define MPS_SOFT_PIPELINE_CANCEL_WIND (1 << 1)

/**
 * Cancellable kind bit: magnetic field.
 */
#define MPS_SOFT_PIPELINE_CANCEL_MAGNETIC (1 << 2)

/**
 * Cancellable kind bit: legacy user forces.
 */
#define MPS_SOFT_PIPELINE_CANCEL_USER (1 << 3)

/**
 * Cancellable kind bit: user-defined custom kinds.
 */
#define MPS_SOFT_PIPELINE_CANCEL_CUSTOM (1 << 4)

/**
 * Every kind a contact is allowed to absorb (the default).
 */
#define MPS_SOFT_PIPELINE_CANCEL_ALL_APPLIED 31

/**
 * Registry force kind: world gravity.
 */
#define MPS_SOFT_PIPELINE_FORCE_GRAVITY 0

/**
 * Registry force kind: steady / pulsed thrust.
 */
#define MPS_SOFT_PIPELINE_FORCE_THRUST 1

/**
 * Registry force kind: magnetic / electromagnetic.
 */
#define MPS_SOFT_PIPELINE_FORCE_MAGNETIC 2

/**
 * Registry force kind: aerodynamic / fluid wind.
 */
#define MPS_SOFT_PIPELINE_FORCE_WIND 3

/**
 * Registry force kind: surface friction.
 */
#define MPS_SOFT_PIPELINE_FORCE_FRICTION 4

/**
 * Registry force kind: contact normal reaction.
 */
#define MPS_SOFT_PIPELINE_FORCE_CONTACT_REACTION 5

/**
 * Registry force kind: one-shot event force.
 */
#define MPS_SOFT_PIPELINE_FORCE_EVENT 6

/**
 * Registry force kind: legacy user force.
 */
#define MPS_SOFT_PIPELINE_FORCE_USER 7

/**
 * Registry force kind: user-defined kinds; kind value `8 + n` is `Custom(n)`.
 */
#define MPS_SOFT_PIPELINE_FORCE_CUSTOM_BASE 8

/**
 * SoA attribute selector: the particles' positions.
 */
#define MPS_SOFT_PIPELINE_SOA_POSITION 0

/**
 * SoA attribute selector: the particles' velocities.
 */
#define MPS_SOFT_PIPELINE_SOA_VELOCITY 1

/**
 * SoA attribute selector: the particles' accumulated force.
 */
#define MPS_SOFT_PIPELINE_SOA_FORCE 2

/**
 * SoA attribute selector: the rest pose the body was created in.
 */
#define MPS_SOFT_PIPELINE_SOA_REST 3

/**
 * SoA scalar selector: particle masses.
 */
#define MPS_SOFT_PIPELINE_SOA_MASS 0

/**
 * SoA scalar selector: particle inverse masses (`0` for a pinned particle).
 */
#define MPS_SOFT_PIPELINE_SOA_INV_MASS 1

/**
 * Particle-cloud source.
 */
#define TYNDALL_SOURCE_FLUID 0

/**
 * Granular (DEM) particle cloud.
 */
#define TYNDALL_SOURCE_GRANULAR 1

/**
 * Maximum height allowed by a Minecraft dimension (4064 blocks = 254 sections).
 * The terrain voxel grid is 16 × world height × 16, so the cell cap follows the world
 * height instead of sticking to the old 256-block limit.
 */
#define MC_MAX_WORLD_HEIGHT 4064

#define MAX_VOXEL_CELLS ((16 * MC_MAX_WORLD_HEIGHT) * 16)

/**
 * Bytes per rigid-body record in each bridge region.
 */
#define MPS_DOUBLE_BUFFER_BODY_RECORD_BYTES 192

/**
 * Bytes per collider record in each bridge region.
 */
#define MPS_DOUBLE_BUFFER_COLLIDER_RECORD_BYTES 176

/**
 * Bytes per joint record in each bridge region.
 */
#define MPS_DOUBLE_BUFFER_JOINT_RECORD_BYTES 160

/**
 * Bytes of hot rigid-body data per body.
 */
#define MPS_DOUBLE_BUFFER_BODY_HOT_BYTES 112

/**
 * Bytes of cold rigid-body data per body.
 */
#define MPS_DOUBLE_BUFFER_BODY_COLD_BYTES 80

/**
 * Bytes of hot collider data per collider.
 */
#define MPS_DOUBLE_BUFFER_COLLIDER_HOT_BYTES 64

/**
 * Bytes of cold collider data per collider.
 */
#define MPS_DOUBLE_BUFFER_COLLIDER_COLD_BYTES 112

/**
 * Bytes of cold joint data per joint.
 */
#define MPS_DOUBLE_BUFFER_JOINT_COLD_BYTES 160

/**
 * Minimum rigid-body record capacity.
 */
#define MPS_DOUBLE_BUFFER_MIN_BODIES 8

/**
 * Minimum collider record capacity.
 */
#define MPS_DOUBLE_BUFFER_MIN_COLLIDERS 8

/**
 * Minimum joint record capacity.
 */
#define MPS_DOUBLE_BUFFER_MIN_JOINTS 4

/**
 * Bytes of the read-region header. All section offsets are relative to the
 * read-region base and include this header.
 */
#define MPS_DOUBLE_BUFFER_HEADER_BYTES 128

#define MPS_DOUBLE_BUFFER_MAGIC 1297109842

#define MPS_DOUBLE_BUFFER_VERSION 1

#define MPS_DOUBLE_BUFFER_HEADER_MAGIC_OFFSET 0

#define MPS_DOUBLE_BUFFER_HEADER_VERSION_OFFSET 4

#define MPS_DOUBLE_BUFFER_HEADER_BYTES_OFFSET 8

#define MPS_DOUBLE_BUFFER_HEADER_TOTAL_SIZE_OFFSET 16

#define MPS_DOUBLE_BUFFER_HEADER_DATA_SIZE_OFFSET 24

#define MPS_DOUBLE_BUFFER_HEADER_RING_SIZE_OFFSET 32

#define MPS_DOUBLE_BUFFER_HEADER_BODY_CAPACITY_OFFSET 40

#define MPS_DOUBLE_BUFFER_HEADER_BODY_COUNT_OFFSET 12

#define MPS_DOUBLE_BUFFER_HEADER_COLLIDER_COUNT_OFFSET 52

#define MPS_DOUBLE_BUFFER_HEADER_JOINT_COUNT_OFFSET 124

#define MPS_DOUBLE_BUFFER_HEADER_COLLIDER_CAPACITY_OFFSET 44

#define MPS_DOUBLE_BUFFER_HEADER_JOINT_CAPACITY_OFFSET 48

#define MPS_DOUBLE_BUFFER_HEADER_BODY_HOT_OFFSET 56

#define MPS_DOUBLE_BUFFER_HEADER_COLLIDER_HOT_OFFSET 64

#define MPS_DOUBLE_BUFFER_HEADER_BODY_COLD_OFFSET 72

#define MPS_DOUBLE_BUFFER_HEADER_COLLIDER_COLD_OFFSET 80

#define MPS_DOUBLE_BUFFER_HEADER_JOINT_COLD_OFFSET 88

#define MPS_DOUBLE_BUFFER_HEADER_RING_OFFSET 96

#define MPS_DOUBLE_BUFFER_HEADER_BODY_HOT_BYTES_OFFSET 104

#define MPS_DOUBLE_BUFFER_HEADER_COLLIDER_HOT_BYTES_OFFSET 108

#define MPS_DOUBLE_BUFFER_HEADER_BODY_COLD_BYTES_OFFSET 112

#define MPS_DOUBLE_BUFFER_HEADER_COLLIDER_COLD_BYTES_OFFSET 116

#define MPS_DOUBLE_BUFFER_HEADER_JOINT_COLD_BYTES_OFFSET 120

/**
 * Command-ring slot size in the write region.
 */
#define MPS_COMMAND_SLOT_BYTES 64

/**
 * Maximum number of command slots in the write region.
 */
#define MPS_COMMAND_CAPACITY 4096

/**
 * Total command-ring bytes the write region must provide.
 */
#define MPS_COMMAND_RING_BYTES (MPS_COMMAND_SLOT_BYTES * MPS_COMMAND_CAPACITY)

/**
 * Bytes of the command write-out region: one `u64` result per command slot.
 */
#define MPS_COMMAND_WRITE_OUT_SLOT_BYTES 8

/**
 * Total bytes of the command write-out region.
 */
#define MPS_COMMAND_WRITE_OUT_BYTES (MPS_COMMAND_WRITE_OUT_SLOT_BYTES * MPS_COMMAND_CAPACITY)

/**
 * Copper's temperature coefficient of resistance, per kelvin.
 */
#define RareEarthMotor_COPPER_TEMP_COEFF 3.93e-3

/**
 * Aggregation policy applied to per-line accelerations after the
 * cross-consistency check.
 */
enum CrossValidateAggregation
#if defined(__cplusplus) || __STDC_VERSION__ >= 202311L
  : uint8_t
#endif // defined(__cplusplus) || __STDC_VERSION__ >= 202311L
 {
  /**
   * Newton-anchored: the Newton line is the reference. Each non-Newton
   * line contributes its difference from Newton as a *bounded* additive
   * correction (`a += correction_blend * (a_other − a_newton)`) **only**
   * if `|a_other − a_newton| / |a_newton| ≤ tolerance` — otherwise the
   * line is vetoed. This is the requested "Newton first, other
   * formulae cross-check and correct in parallel, offset kept small" mode and is the default.
   */
  CrossValidateAggregation_NewtonAnchored = 0,
  /**
   * Arithmetic mean of all surviving lines (vetoes excluded).
   */
  CrossValidateAggregation_Mean = 1,
  /**
   * Median of all surviving lines (robust to a single divergent line).
   */
  CrossValidateAggregation_Median = 2,
};
#ifndef __cplusplus
#if __STDC_VERSION__ >= 202311L
typedef enum CrossValidateAggregation CrossValidateAggregation;
#else
typedef uint8_t CrossValidateAggregation;
#endif // __STDC_VERSION__ >= 202311L
#endif // __cplusplus

/**
 * Commands the shared command ring understands (protocol v3).
 *
 * The same numbering and the same argument layout are used by `mps-cosmos`'s
 * arena; `mps-test`'s parity guard fails when the two drift apart.
 *
 * Every command takes the target body as `body_index` (an arena index) and
 * wakes the body on apply.  A command whose `body_index` is out of range, or
 * whose arguments are non-finite, is rejected with `ERR_NOT_FOUND` /
 * `ERR_INVALID_ARGUMENT` and counted; it is never approximated.
 */
enum CommandType
#if defined(__cplusplus) || __STDC_VERSION__ >= 202311L
  : uint32_t
#endif // defined(__cplusplus) || __STDC_VERSION__ >= 202311L
 {
  /**
   * `a0..a2` = force (N) applied at the centre of mass.
   */
  CommandType_AddForce = 0,
  /**
   * `a0..a2` = torque (N·m).
   */
  CommandType_AddTorque = 1,
  /**
   * `a0..a2` = linear velocity (m/s).
   */
  CommandType_SetVelocity = 2,
  /**
   * `a0..a2` = position, `a3..a6` = rotation as a unit quaternion
   * `(x, y, z, w)`.
   *
   * An all-zero quaternion is the v2-compatible sentinel for "keep the
   * current rotation"; any other value must be unit-length within
   * [`QUAT_NORM_TOLERANCE`] or the command is rejected.
   */
  CommandType_SetPose = 3,
  /**
   * `a0..a2` = impulse (N·s) applied at the centre of mass.
   */
  CommandType_ApplyImpulse = 4,
  /**
   * `a0..a2` = angular impulse (N·m·s).
   */
  CommandType_ApplyTorqueImpulse = 5,
  /**
   * Wake the body.  No arguments.
   */
  CommandType_WakeUp = 6,
  /**
   * Put the body to sleep.  No arguments.
   */
  CommandType_Sleep = 7,
  /**
   * `a0..a3` = rotation as a unit quaternion `(x, y, z, w)`.
   *
   * Protocol v2 read these three arguments as an axis-angle vector; that
   * form now has its own number ([`CommandType::SetRotationAxisAngle`]), so a
   * host still writing axis-angle here is rejected instead of being
   * reinterpreted.
   */
  CommandType_SetRotation = 8,
  /**
   * `a0` = gravity scale.  Finite; negative values (inverted gravity) are
   * allowed.
   */
  CommandType_SetGravityScale = 9,
  /**
   * `a0` = linear damping.  Must be finite and non-negative.
   */
  CommandType_SetLinearDamping = 10,
  /**
   * `a0` = angular damping.  Must be finite and non-negative.
   */
  CommandType_SetAngularDamping = 11,
  /**
   * `a0..a2` = force (N), `a3..a5` = application point in world
   * coordinates.  The torque about the centre of mass is derived by the
   * engine, exactly like `rigid_body_add_force_at_point`.
   */
  CommandType_AddForceAtPoint = 12,
  /**
   * `a0..a2` = rotation axis scaled by the angle in radians (magnitude =
   * angle).  A vector of magnitude ~0 sets the identity rotation; it is not
   * a no-op.
   */
  CommandType_SetRotationAxisAngle = 13,
  /**
   * `a0..a2` = angular velocity (rad/s).
   */
  CommandType_SetAngularVelocity = 14,
  /**
   * `a0..a2` = impulse (N·s), `a3..a5` = application point in world
   * coordinates.
   */
  CommandType_ApplyImpulseAtPoint = 15,
};
#ifndef __cplusplus
#if __STDC_VERSION__ >= 202311L
typedef enum CommandType CommandType;
#else
typedef uint32_t CommandType;
#endif // __STDC_VERSION__ >= 202311L
#endif // __cplusplus

/**
 * Policy used when inserting a collider through `world_insert_default_collider`.
 *
 */
enum WorldCollisionMode
#if defined(__cplusplus) || __STDC_VERSION__ >= 202311L
  : uint32_t
#endif // defined(__cplusplus) || __STDC_VERSION__ >= 202311L
 {
  /**
   * No collider is inserted. Set body mass explicitly if needed.
   */
  WorldCollisionMode_None = 0,
  /**
   * Select the non-compound builder supplied by the caller.
   */
  WorldCollisionMode_Simple = 1,
  /**
   * Select the compound builder supplied by the caller.
   */
  WorldCollisionMode_Compound = 2,
  /**
   * Select compound when available, otherwise simple.
   */
  WorldCollisionMode_Adaptive = 3,
};
#ifndef __cplusplus
#if __STDC_VERSION__ >= 202311L
typedef enum WorldCollisionMode WorldCollisionMode;
#else
typedef uint32_t WorldCollisionMode;
#endif // __STDC_VERSION__ >= 202311L
#endif // __cplusplus

typedef enum BodyStatus {
  BodyStatus_Dynamic = 0,
  BodyStatus_Fixed = 1,
  BodyStatus_KinematicPositionBased = 2,
  BodyStatus_KinematicVelocityBased = 3,
} BodyStatus;

typedef enum JointAxisDesc {
  JointAxisDesc_LinX = 0,
  JointAxisDesc_LinY = 1,
  JointAxisDesc_LinZ = 2,
  JointAxisDesc_AngX = 3,
  JointAxisDesc_AngY = 4,
  JointAxisDesc_AngZ = 5,
} JointAxisDesc;

typedef enum JointTypeDesc {
  JointTypeDesc_Fixed = 0,
  JointTypeDesc_Revolute = 1,
  JointTypeDesc_Prismatic = 2,
  JointTypeDesc_Rope = 3,
  JointTypeDesc_Spring = 4,
  JointTypeDesc_Spherical = 5,
  JointTypeDesc_Wheel = 6,
} JointTypeDesc;

typedef enum KdopPreset {
  KdopPreset_K6 = 6,
  KdopPreset_K14 = 14,
  KdopPreset_K18 = 18,
  KdopPreset_K26 = 26,
} KdopPreset;

typedef enum NeuralActivation {
  NeuralActivation_Relu = 0,
  NeuralActivation_Tanh = 1,
  NeuralActivation_Sin = 2,
  NeuralActivation_Linear = 3,
} NeuralActivation;

typedef enum ShapeType {
  ShapeType_Ball = 0,
  ShapeType_Cuboid = 1,
  ShapeType_CapsuleY = 2,
  ShapeType_CapsuleX = 3,
  ShapeType_CapsuleZ = 4,
  ShapeType_Cylinder = 5,
  ShapeType_RoundCylinder = 6,
  ShapeType_Cone = 7,
  ShapeType_RoundCone = 8,
  ShapeType_RoundCuboid = 9,
} ShapeType;

typedef enum VoxelColliderMode {
  VoxelColliderMode_Auto = 0,
  VoxelColliderMode_Cuboids = 1,
  VoxelColliderMode_GreedyCuboids = 2,
  VoxelColliderMode_SurfaceMesh = 3,
} VoxelColliderMode;

/**
 * A set of subsystems read and written by one job.
 */
typedef struct Access Access;

typedef struct AnvilKitAppHandle AnvilKitAppHandle;

typedef struct CRbTreeHandle CRbTreeHandle;

typedef struct CharacterControllerHandle CharacterControllerHandle;

typedef struct ColliderBuilderHandle ColliderBuilderHandle;

/**
 * Opaque FFI wrapper for a **built** collider — the pointer returned by
 * `collider_builder_build` / `world_copy_collider` and consumed by
 * `world_insert_collider*` / `collider_destroy_raw`.
 *
 * Keeps the Rapier `Collider` type name out of `rigid_body.h` so the header
 * stays self-contained C (same pattern as `RigidBodyBuilderHandle` /
 * `ColliderBuilderHandle`): cbindgen only emits
 * `typedef struct ColliderMemHandle ColliderMemHandle;`. A single-field repr(Rust)
 * struct has the same size/alignment as the wrapped collider, so boxing this
 * is layout-equivalent to boxing the `rapier3d::prelude::Collider` directly.
 */
typedef struct ColliderMemHandle ColliderMemHandle;

/**
 * Complex number (`f64` precision).
 */
typedef struct Complex Complex;

typedef struct ForceQueueHeader ForceQueueHeader;

typedef struct GenericJointBuilderHandle GenericJointBuilderHandle;

typedef struct JointBuilderHandle JointBuilderHandle;

typedef struct RTreeHandle RTreeHandle;

typedef struct RigidBodyBuilderHandle RigidBodyBuilderHandle;

/**
 * Opaque FFI wrapper for a **built** rigid body — the pointer returned by
 * `rigid_body_builder_build` / `world_copy_rigid_body` and consumed by
 * `world_insert_rigid_body` / `rigid_body_destroy_raw`.
 *
 * Keeps the Rapier `RigidBody` type name out of `rigid_body.h` so the header
 * stays self-contained C. Named `RigidBodyMemHandle` (not `RigidBodyHandle`,
 * which is Rapier's index handle imported all over this crate) and follows
 * the `memory_handle` parameter name used by the FFI docs. A single-field
 * repr(Rust) struct has the same size/alignment as the wrapped body, so
 * boxing this is layout-equivalent to boxing the `rapier3d::dynamics::RigidBody`
 * directly.
 */
typedef struct RigidBodyMemHandle RigidBodyMemHandle;

/**
 * RGB three-channel radiance.
 */
typedef struct SpectralLuminance SpectralLuminance;

typedef struct VoxelGrid VoxelGrid;

/**
 * The allocation a host holds as its world pointer.
 *
 * It is a shell around the boxed simulation state. `world_destroy` frees the
 * state (all of the world's memory) but never frees the shell, so a destroyed
 * world's address is never handed out again by the allocator. That is what
 * lets a stale pointer be rejected reliably: without it, a newer world could
 * be allocated at the same address and the stale pointer would silently refer
 * to it. The cost is one shell per destroyed world.
 *
 * The gate lives *inside* the shell rather than in the registry. An earlier
 * version kept `Arc<RwLock<()>>` in a global `LIVE_WORLDS` map, so every FFI
 * call paid two registry read locks, two hash lookups and two `Arc` refcount
 * round trips (~25-35 ns of the ~40-60 ns lock layer) just to find the lock it
 * was about to take. The shell is stable memory, so the gate can be inline and
 * the fast path is one table probe plus one lock operation.
 */
typedef struct WorldHandle WorldHandle;

typedef struct Bool {
  uint8_t _0;
} Bool;
#define Bool_FALSE (Bool){ ._0 = 0 }
#define Bool_TRUE (Bool){ ._0 = 1 }

typedef uint64_t RigidBodyHandleRaw;

/* Declared by both published headers (`rigid_body.h` and `cosmos.h`).
 * A host that links both libraries includes both headers in one
 * translation unit, where a second definition of this struct tag is a
 * redefinition error (C11 6.7.2.1, and C++ alike). Whichever header is
 * included first owns the definition, so the pair is order-independent
 * and each header is self-contained on its own. */
#ifndef MPS_VEC3_DEFINED
#define MPS_VEC3_DEFINED
typedef struct Vec3 {
  double x;
  double y;
  double z;
} Vec3;
#endif

typedef struct AeroSurface {
  struct Vec3 point;
  struct Vec3 normal;
  double area;
  double drag_coefficient;
  double lift_coefficient;
} AeroSurface;

typedef struct AeroForceReport {
  struct Vec3 total_force;
  struct Vec3 total_torque;
  uint32_t surface_count;
  uint32_t active_surface_count;
} AeroForceReport;

typedef struct Quat {
  double i;
  double j;
  double k;
  double w;
} Quat;

typedef struct ShapeDesc {
  uint32_t shape_type;
  double a;
  double b;
  double c;
  double d;
} ShapeDesc;

typedef struct MaterialProperties {
  double density;
  double friction;
  double restitution;
  double youngs_modulus;
  double poisson_ratio;
  double thermal_expansion;
} MaterialProperties;

typedef uint64_t ColliderHandleRaw;

typedef uint64_t ImpulseJointHandleRaw;

typedef struct FluidVolume {
  struct Vec3 center;
  struct Vec3 half_extents;
  double density;
  double linear_drag;
  double quadratic_drag;
  double angular_drag;
  struct Vec3 flow_velocity;
  struct Vec3 gravity;
} FluidVolume;

typedef struct FluidForceReport {
  struct Vec3 buoyancy_force;
  struct Vec3 drag_force;
  struct Vec3 angular_damping_torque;
  struct Vec3 total_force;
  struct Vec3 total_torque;
  double submerged_fraction;
  double displaced_volume;
} FluidForceReport;

typedef struct TrajectoryEnvironment {
  struct Vec3 gravity;
  struct Vec3 flow_velocity;
  double mass;
  double reference_area;
  double density;
  double drag_coefficient;
  double lift_coefficient;
  struct Vec3 lift_direction;
} TrajectoryEnvironment;

typedef struct TrajectoryForceReport {
  struct Vec3 gravity_force;
  struct Vec3 drag_force;
  struct Vec3 lift_force;
  struct Vec3 total_force;
  struct Vec3 acceleration;
} TrajectoryForceReport;

typedef struct StressStrainReport {
  double strain;
  double stress;
  double elastic_energy_density;
  double thermal_strain;
} StressStrainReport;

typedef struct HertzContactReport {
  double effective_modulus;
  double effective_radius;
  double contact_radius;
  double contact_area;
  double normal_force;
  double stiffness;
  double damping_force;
  double total_force;
} HertzContactReport;

/**
 * Descriptor for [`soft_balloon_create`].
 */
typedef struct BalloonDesc {
  /**
   * Latitude rings between the poles. Must be ≥ 2. Shell particle count is
   * `rings · segments + 2` (see [`BALLOON_MAX_PARTICLES`]).
   */
  uint32_t rings;
  /**
   * Longitude segments per ring. Must be ≥ 3.
   */
  uint32_t segments;
  /**
   * World position of the shell centre.
   */
  struct Vec3 center;
  /**
   * Shell radius. Must be > 0 and finite.
   */
  double radius;
  /**
   * Mass of each shell particle. Must be > 0 and finite.
   */
  double particle_mass;
  /**
   * XPBD compliance shared by every shell edge (tension side). `0` =
   * inextensible skin; larger = stretchier balloon. Must be ≥ 0.
   */
  double edge_compliance;
  /**
   * Initial internal pressure `P` (see the module docs). `0` starts the
   * balloon uninflated — pump it up later via `soft_body_set_pressure`.
   * Must be ≥ 0 and finite.
   */
  double pressure;
  /**
   * Gauss-Seidel projection iterations per XPBD substep. Must be ≥ 1.
   */
  uint32_t iterations;
} BalloonDesc;

typedef struct InteractionGroupsDesc {
  uint32_t memberships;
  uint32_t filter;
} InteractionGroupsDesc;

/**
 * A single collider creation request, designed for batch submission via the
 * Box3D-style pipeline.
 *
 * Fields are flat `#[repr(C)]` so the FFI caller can build a contiguous array
 * and pass `(ptr, count)` to [`world_batch_add_colliders`].
 *
 * [`world_batch_add_colliders`]: crate::rapier::world::world_batch_add_colliders
 */
typedef struct ColliderRequest {
  /**
   * Shape descriptor (shape_type + 4 floats a/b/c/d).  See [`ShapeDesc`].
   */
  struct ShapeDesc shape;
  /**
   * Local translation relative to the merged collider origin (world pos if
   * `body_parent == 0` and no merge happens).
   */
  struct Vec3 translation;
  /**
   * Local rotation as a unit quaternion (xyzw, but stored as ijkw in [`Quat`]).
   */
  struct Quat rotation;
  /**
   * Coulomb friction coefficient (≥ 0).
   */
  double friction;
  /**
   * Coefficient of restitution (≥ 0, typically < 1).
   */
  double restitution;
  /**
   * Mass density (≥ 0).  Ignored for static (parentless) shapes.
   */
  double density;
  /**
   * Collision group memberships bitmask.
   */
  struct InteractionGroupsDesc collision_groups;
  /**
   * Solver group memberships bitmask.
   */
  struct InteractionGroupsDesc solver_groups;
  /**
   * If non-zero, this collider is attached to the given rigid body.
   */
  RigidBodyHandleRaw body_parent;
  /**
   * If non-zero, the collider is a sensor (no collision response).
   */
  struct Bool is_sensor;
  /**
   * Bitmask of [`ActiveEvents`] to enable.
   */
  uint32_t active_events;
  /**
   * Bitmask of [`ActiveHooks`] to enable.
   */
  uint32_t active_hooks;
  /**
   * Per-collider erosion margin (Rapier `contact_partitioning`).  Only
   * meaningful for round shapes; 0 = no erosion.
   */
  double erosion_margin;
} ColliderRequest;

/**
 * Parameter preset that approximates Box3D's sandbox physics feel.
 *
 * These values are applied to every collider in a batch unless the request
 * itself overrides the corresponding field (> 0 for floats, non-default for
 * groups).  The preset is passed to [`ColliderBatch::new`] and used during
 * [`ColliderBatch::execute`].
 */
typedef struct Box3DPreset {
  /**
   * Default friction when the request's `friction` is <= 0.
   * Box3D feel ≈ 0.6 (moderate grip, not icy).
   */
  double default_friction;
  /**
   * Default restitution when the request's `restitution` is < 0.
   * Box3D feel ≈ 0.2 (slight bounce, realistic).
   */
  double default_restitution;
  /**
   * Default density for dynamic shapes when the request's `density` is
   * <= 0.  Box3D feel ≈ 1.0 (water-equivalent for intuitive masses).
   */
  double default_density;
  /**
   * Erosion margin applied to round shapes for stable stacking.
   * Box3D feel ≈ 0.01 (small margin prevents jitter on stacked bodies).
   */
  double default_erosion_margin;
  /**
   * Linear damping applied to dynamic bodies created by merge_static_shapes.
   * Box3D feel ≈ 0.05 (slight slow-down, prevents perpetual motion).
   */
  double linear_damping;
  /**
   * Angular damping for dynamic bodies.
   * Box3D feel ≈ 0.05.
   */
  double angular_damping;
  /**
   * CCD sub-steps for fast-moving dynamic bodies.  0 = off.
   * Box3D feel ≈ 1 (enough to prevent tunneling at sandbox speeds).
   */
  uint32_t ccd_substeps;
  /**
   * Solver iterations.  Box3D feel ≈ 4 (GoodBalance between stability and CPU).
   */
  uint32_t solver_iterations;
} Box3DPreset;

typedef struct Capsule {
  struct Vec3 a;
  struct Vec3 b;
  double radius;
} Capsule;

typedef struct Ssv {
  struct Vec3 a;
  struct Vec3 b;
  double radius;
} Ssv;

typedef struct Ellipsoid {
  struct Vec3 center;
  struct Vec3 radii;
  struct Quat rotation;
  uint32_t segments;
} Ellipsoid;

typedef struct Prism {
  struct Vec3 center;
  double radius;
  double half_height;
  uint32_t sides;
  struct Quat rotation;
} Prism;

typedef struct Cylinder {
  struct Vec3 center;
  double radius;
  double half_height;
  struct Quat rotation;
} Cylinder;

typedef struct SphericalShell {
  struct Vec3 center;
  double inner_radius;
  double outer_radius;
} SphericalShell;

typedef struct QueryFilterDesc {
  uint32_t flags;
  struct InteractionGroupsDesc groups;
  struct Bool use_groups;
  ColliderHandleRaw exclude_collider;
  struct Bool use_exclude_collider;
  RigidBodyHandleRaw exclude_rigid_body;
  struct Bool use_exclude_rigid_body;
} QueryFilterDesc;

/**
 * Descriptor for [`soft_cloth_create`].
 *
 * The cloth is generated in the plane spanned by `u_axis` (columns) and
 * `v_axis` (rows); the two axes must be finite, non-zero and not parallel.
 * Both are normalised internally, so their lengths are irrelevant.
 */
typedef struct ClothDesc {
  /**
   * Particles along `u_axis` (columns). Must be ≥ 2.
   */
  uint32_t cols;
  /**
   * Particles along `v_axis` (rows). Must be ≥ 2.
   */
  uint32_t rows;
  /**
   * Rest length between adjacent grid particles. Must be > 0 and finite.
   */
  double spacing;
  /**
   * World position of grid particle `(0, 0)`.
   */
  struct Vec3 origin;
  /**
   * Column direction (normalised internally).
   */
  struct Vec3 u_axis;
  /**
   * Row direction (normalised internally, must not be parallel to `u_axis`).
   */
  struct Vec3 v_axis;
  /**
   * Mass of each *free* particle. Must be > 0 and finite. Pinned particles
   * carry infinite mass regardless.
   */
  double particle_mass;
  /**
   * Structural spring stiffness (shear/bend are derived from it). ≥ 0.
   */
  double stiffness;
  /**
   * Spring damping, shared by all three spring families. ≥ 0.
   */
  double damping;
  /**
   * Shear stiffness = `stiffness · shear_ratio`, in `[0, 1]`. `0` disables
   * shear springs.
   */
  double shear_ratio;
  /**
   * Bend stiffness = `stiffness · bend_ratio`, in `[0, 1]`. `0` disables
   * bend springs.
   */
  double bend_ratio;
  /**
   * Border-pinning scheme, see [`ClothPinMode`].
   */
  uint32_t pin_mode;
} ClothDesc;

typedef struct Obb {
  struct Vec3 center;
  struct Vec3 half_extents;
  struct Quat rotation;
} Obb;

typedef struct Sphere {
  struct Vec3 center;
  double radius;
} Sphere;

typedef struct AabbDesc {
  struct Vec3 mins;
  struct Vec3 maxs;
} AabbDesc;

/**
 * Solver impulses applied to `collider` by contacts with `ground` during the
 * most recently completed `world_step` (not a force and not an interval sum).
 * The tangent is in the **world** coordinate system; project to the contact
 * plane using `normal_world` before taking root-local X/Z components.
 */
typedef struct ContactPairImpulseReport {
  double normal_impulse;
  struct Vec3 tangent_impulse_world;
  /**
   * Normal of the *accumulated* normal impulse applied to `collider`.
   * Zero when no positive normal impulse was applied.
   */
  struct Vec3 normal_world;
  /**
   * Number of solver contacts with nonzero normal or tangent impulse.
   */
  uint32_t contact_count;
  /**
   * The world_step counter at which this report was sampled.
   */
  uint64_t step_index;
} ContactPairImpulseReport;

typedef struct EffectiveCharacterMovement {
  struct Vec3 translation;
  struct Bool grounded;
  struct Bool is_sliding_down_slope;
} EffectiveCharacterMovement;

typedef struct CharacterCollision {
  ColliderHandleRaw collider;
  struct Vec3 character_translation;
  struct Vec3 translation_applied;
  struct Vec3 translation_remaining;
  struct Vec3 world_witness1;
  struct Vec3 world_witness2;
  struct Vec3 normal1;
  struct Vec3 normal2;
  double time_of_impact;
} CharacterCollision;

/**
 * Primary attractor descriptor used by every non-MOND line.
 */
typedef struct CrossValidateAttractor {
  /**
   * Gravitational parameter GM (m³/s²).  Must be > 0 for any line except
   * `MOND` (which is computed off the Newtonian seed).
   */
  double gm;
  /**
   * Equatorial radius (m), used by the J2/J6 line.
   */
  double equatorial_radius;
  /**
   * Zonal harmonic coefficients `[J2, J3, J4, J5, J6, ...]`.  May be empty
   * —— the J2 line will simply skip and report zero divergence contribution.
   */
  double jn[6];
  /**
   * Rotation rate (rad/s²) used by the centrifugal term folded into the
   * J2 line; pass 0 for a non-rotating primary.
   */
  double rotation_rate;
} CrossValidateAttractor;

/**
 * Boolean flag bits selecting which formula lines run this frame.
 *
 * Bit `i` set ⇒ line `i` participates.  At least one bit must be set; the
 * default (`NEWTON | J2 | QUADRUPOLE | MOND | RELATIVISTIC`) exercises all
 * five lines for maximum cross-validation coverage.
 */
typedef struct CrossValidateLineMask {
  uint64_t bits;
} CrossValidateLineMask;
#define CrossValidateLineMask_NEWTON (1 << 0)
#define CrossValidateLineMask_J2 (1 << 1)
#define CrossValidateLineMask_QUADRUPOLE (1 << 2)
#define CrossValidateLineMask_MOND (1 << 3)
#define CrossValidateLineMask_RELATIVISTIC (1 << 4)
#define CrossValidateLineMask_DEFAULT ((((CrossValidateLineMask_NEWTON | CrossValidateLineMask_J2) | CrossValidateLineMask_QUADRUPOLE) | CrossValidateLineMask_MOND) | CrossValidateLineMask_RELATIVISTIC)

/**
 * Configuration for the cross-validation gravity law.
 *
 * Set once via the `world_set_cross_validate_gravity` FFI; the law is
 * registered into `PhysicsWorld::force_registry` and re-applied every frame.
 */
typedef struct CrossValidateGravityConfig {
  /**
   * Primary attractor GM and figure parameters.
   */
  struct CrossValidateAttractor attractor;
  /**
   * Bitmask selecting which formula lines run.
   */
  struct CrossValidateLineMask mask;
  /**
   * Pairwise relative-difference tolerance; lines whose pairwise diff
   * exceeds this are flagged divergent and clipped.
   */
  double tolerance;
  /**
   * Newton-anchored correction blend factor in `[0, 1]`.  Only used by
   * `CrossValidateAggregation::NewtonAnchored`.  The accepted correction
   * contribution from each non-Newton line is scaled by this factor so the
   * frame-to-frame drift away from the Newton baseline stays bounded.
   * `0.0` ⇒ pure Newton (cross-validation only, no applied correction);
   * `1.0` ⇒ full schemaed correction once a line passes the tolerance
   * gate.  Default `1.0 / NUM_LINES as f64` ≈ `0.2` keeps the relative
   * drift per non-Newton line bounded.
   */
  double correction_blend;
  /**
   * Aggregation policy for the final acceleration vector applied to bodies.
   */
  CrossValidateAggregation aggregation;
  /**
   * MOND scale `a_0` (m/s²); 1.2e-10 is the canonical Milgrom value.
   * Only used when the MOND line is enabled.
   */
  double mond_a_zero;
  /**
   * Schwarzschild radius for the relativistic line (m).  Pass 0 to
   * auto-derive from `gm` as `rs = 2GM/c²`; ignored when the relativistic
   * line is disabled.
   */
  double schwarzschild_radius_override;
  /**
   * Enabled flag.  When `false`, the law reports itself disabled and
   * `apply()` is a no-op.
   */
  bool enabled;
} CrossValidateGravityConfig;

typedef struct CoulombFrictionLaw {
  double static_coefficient;
  double dynamic_coefficient;
  double velocity_threshold;
  struct Bool enabled;
} CoulombFrictionLaw;

typedef struct AirDragLaw {
  struct Vec3 fluid_velocity;
  double density;
  double dynamic_viscosity;
  double characteristic_length;
  double reference_area;
  double drag_coefficient;
  double reynolds_stokes_limit;
  struct Bool enabled;
} AirDragLaw;

typedef struct ExternalForceLaw {
  struct Bool buoyancy_enabled;
  double fluid_density;
  double displaced_volume;
  struct Vec3 buoyancy_gravity;
  struct Bool electromagnetic_enabled;
  double charge;
  struct Vec3 electric_field;
  struct Vec3 magnetic_field;
  struct Bool elastic_enabled;
  struct Vec3 spring_anchor;
  double spring_stiffness;
  double spring_damping;
  struct Bool gravity_enabled;
  struct Vec3 gravity_source;
  double gravitational_parameter;
  struct Bool enabled;
} ExternalForceLaw;

/**
 * Newtonian pairwise gravity configuration for body-body attraction.
 *
 * When enabled, every dynamic body attracts every other dynamic body via
 * Newton's law:  F = G · m₁ · m₂ / r².
 *
 * Set `gravitational_constant` to 6.67430e-11 for real-world gravity,
 * or a larger value for game-scale simulations.
 */
typedef struct NewtonGravityLaw {
  /**
   * Gravitational constant (default: 6.67430e-11 N·m²/kg²).
   * Use larger values for game-scale simulations.
   */
  double gravitational_constant;
  /**
   * Minimum distance to prevent division by zero (default: 0.01 m).
   */
  double min_distance;
  /**
   * Maximum distance for gravity to apply (0 = no limit).
   */
  double max_distance;
  struct Bool enabled;
} NewtonGravityLaw;

typedef struct CustomPhysicsReport {
  uint32_t body_count;
  uint32_t drag_body_count;
  uint32_t external_force_body_count;
  struct Vec3 total_drag_force;
  struct Vec3 total_external_force;
  double max_reynolds_number;
} CustomPhysicsReport;

typedef struct CollisionEventRecord {
  struct Bool started;
  ColliderHandleRaw collider1;
  ColliderHandleRaw collider2;
  struct Bool sensor;
  struct Bool removed;
} CollisionEventRecord;

typedef struct ContactForceEventRecord {
  ColliderHandleRaw collider1;
  ColliderHandleRaw collider2;
  struct Vec3 total_force;
  double total_force_magnitude;
  struct Vec3 max_force_direction;
  double max_force_magnitude;
} ContactForceEventRecord;

/**
 * Pre-allocated ring buffer for zero-allocation event caching.
 */
typedef struct EventRingBufferStats {
  /**
   * Total capacity of the ring buffer (in event records).
   */
  uint32_t capacity;
  /**
   * Number of events currently in the buffer.
   */
  uint32_t len;
  /**
   * Number of events dropped due to buffer overflow since last reset.
   */
  uint32_t dropped;
  /**
   * Whether the buffer has wrapped around (overwritten old events).
   */
  struct Bool wrapped;
} EventRingBufferStats;

/**
 * Opaque handle returned by `world_register_*_callback` — used to unregister.
 */
typedef uint64_t EventCallbackHandle;

/**
 * Configure the solar-wind dynamic-pressure force law.
 *
 * `proton_density` in protons/m³, `v_sw_mps` in m/s (world-frame bulk
 * speed along `wind_direction`), `effective_area_m2` is the body's apparent
 * disc area presented to the wind.  Push is along `wind_direction`.
 */
typedef struct SolarWindPressureLaw {
  double proton_density;
  double v_sw_mps;
  struct Vec3 wind_direction;
  double effective_area_m2;
  struct Bool enabled;
} SolarWindPressureLaw;

/**
 * Configure the Chandrasekhar dynamical-friction force law.
 *
 * `background_density_kg_m3` is the uniform ρ_bg; `coulomb_log` is ln Λ
 * (typical ~10).  When enabled, every dynamic Rapier body moving through
 * the background is decelerated opposite to its velocity.
 */
typedef struct DynamicalFrictionLaw {
  double background_density_kg_m3;
  double coulomb_log;
  struct Bool enabled;
} DynamicalFrictionLaw;

/**
 * Configure the MOND-corrected gravity force law.
 *
 * Callers supply `newtonian_a` (m/s²) — the Newtonian acceleration
 * magnitude toward the dominant attractor — along with `mond_a_zero`
 * (Milgrom scale, typical 1.2e-10 m/s²) and `direction` (world-frame
 * unit-vector toward the attractor).  When `a_N < a_0` the field is
 * boosted to `sqrt(a_N · a_0)`; otherwise the Newtonian value is used.
 */
typedef struct MonDGravityLaw {
  double newtonian_a;
  double mond_a_zero;
  struct Vec3 direction;
  struct Bool enabled;
} MonDGravityLaw;

/**
 * Configure the Eddington-limited radiation-pressure force law.
 *
 * `mass_kg` is the accretor's mass (kg); `opacity` is the opacity κ in
 * m²/kg (electron-scattering for H ≈ 0.034); `source_position` is the
 * world-frame location of the luminous accretor; `effective_area_m2` is
 * each Rapier body's apparent optical cross-section; `enabled` toggles
 * the law.  When enabled, every dynamic Rapier body is pushed outward
 * from `source_position` with force `(L_Edd / (c·4π·r²)) · A_eff` where
 * `L_Edd = 4π G M c / κ` (see
 * `mps_formula::high_energy_astro::eddington_limited_luminosity`).
 */
typedef struct EddingtonRadiationPressureLaw {
  /**
   * Accretor mass [kg].
   */
  double mass_kg;
  /**
   * Opacity κ [m²/kg].
   */
  double opacity;
  /**
   * World-frame accretor position.
   */
  struct Vec3 source_position;
  /**
   * Body apparent optical cross-section area [m²].
   */
  double effective_area_m2;
  struct Bool enabled;
} EddingtonRadiationPressureLaw;

/**
 * Configure the X-ray disc bolometric irradiation force law.
 *
 * `k_t_eff_kev` is the inner-edge effective temperature `kT_eff` in keV;
 * `r_in_km` the inner disc radius in km; `spectral_hardening` f_col;
 * `source_position` the world-frame X-ray source location;
 * `effective_area_m2` each Rapier body's apparent optical cross-section;
 * `enabled` toggles the law.  When enabled, every dynamic Rapier body is
 * pushed outward from `source_position` with force
 * `(L_X / (c·4π·r²)) · A_eff` where
 * `L_X = L_SUN · xray_disc_bolometric_luminosity(kT, r_in, f_col)` (see
 * `mps_formula::high_energy_astro::xray_disc_bolometric_luminosity`).
 */
typedef struct XrayIrradiationLaw {
  /**
   * Inner-edge effective temperature `kT_eff` [keV].
   */
  double k_t_eff_kev;
  /**
   * Inner disc radius [km].
   */
  double r_in_km;
  /**
   * Spectral hardening factor `f_col` (~1.7 for BH discs).
   */
  double spectral_hardening;
  /**
   * World-frame X-ray source position.
   */
  struct Vec3 source_position;
  /**
   * Body apparent optical cross-section area [m²].
   */
  double effective_area_m2;
  struct Bool enabled;
} XrayIrradiationLaw;

/**
 * Configure the pulsar magnetic-dipole torque law.
 *
 * `moment_of_inertia` [kg·m²], `ns_radius_m` [m], `period_ms` [ms],
 * `period_derivative` [s/s] describe the pulsar (used to compute its
 * surface B-field via `pulsar_surface_b_field`).  `pulsar_position` is its
 * world-frame location; `spin_axis` is the unit vector along its magnetic
 * (≈ rotation) axis; `body_dipole_moment` is the Rapier body's magnetic
 * dipole moment μ [A·m²] as a vector (direction = dipole axis,
 * magnitude = |μ|); `enabled` toggles the law.  When enabled, every
 * dynamic Rapier body at distance `r` from the pulsar experiences torque
 * `τ = μ × B(r)` with `B(r) = B_surf · (R_ns / r)³`.
 */
typedef struct PulsarMagneticDipoleLaw {
  /**
   * Pulsar moment of inertia [kg·m²].
   */
  double moment_of_inertia;
  /**
   * Neutron-star radius [m] (canonical 1e4 m = 10 km).
   */
  double ns_radius_m;
  /**
   * Spin period P [ms].
   */
  double period_ms;
  /**
   * Spin-down rate Ṗ [s/s].
   */
  double period_derivative;
  /**
   * World-frame pulsar position.
   */
  struct Vec3 pulsar_position;
  /**
   * Unit vector along the pulsar magnetic (≈ rotation) axis.
   */
  struct Vec3 spin_axis;
  /**
   * Body magnetic dipole moment μ [A·m²] — direction = dipole axis,
   * magnitude = |μ|.
   */
  struct Vec3 body_dipole_moment;
  struct Bool enabled;
} PulsarMagneticDipoleLaw;

/**
 * Configure the Jeans-escape drag force law.
 *
 * `n_exo` [m⁻³], `temperature` [K], `escape_parameter` λ (dimensionless),
 * `mass_kg` molecule mass [kg] describe the exobase; `escape_direction` the
 * unit vector along the escape direction (radially outward); `effective_area_m2`
 * each Rapier body's apparent cross-section; `enabled` toggles the law.
 * When enabled, every dynamic Rapier body is pushed along `escape_direction`
 * with `F = (Φ · m · v_thermal) · A_eff`, where
 * `Φ = mps_formula::heliophysics::jeans_escape_flux(n_exo, T, λ, m)` and
 * `v_thermal = √(2 k_B T / m)`.
 */
typedef struct JeansEscapeLaw {
  /**
   * Exobase number density `n_exo` [m⁻³].
   */
  double n_exo;
  /**
   * Exobase temperature `T` [K].
   */
  double temperature;
  /**
   * Jeans escape parameter λ (dimensionless).
   */
  double escape_parameter;
  /**
   * Mass of the escaping molecule `m` [kg].
   */
  double mass_kg;
  /**
   * World-frame unit vector along the escape direction.
   */
  struct Vec3 escape_direction;
  /**
   * Body apparent cross-section area [m²].
   */
  double effective_area_m2;
  struct Bool enabled;
} JeansEscapeLaw;

typedef struct NavierStokesReport {
  struct Vec3 advection;
  struct Vec3 pressure_acceleration;
  struct Vec3 viscosity_acceleration;
  struct Vec3 external_acceleration;
  struct Vec3 total_acceleration;
  struct Vec3 next_velocity;
} NavierStokesReport;

typedef struct SphParticle {
  struct Vec3 position;
  struct Vec3 velocity;
  double mass;
  double density;
  double pressure;
} SphParticle;

typedef struct SphForceReport {
  double density;
  double pressure;
  struct Vec3 pressure_force;
  struct Vec3 viscosity_force;
  struct Vec3 surface_tension_force;
  struct Vec3 total_force;
} SphForceReport;

typedef struct BernoulliReport {
  double pressure;
  double velocity;
  double elevation;
  double total_head;
  double dynamic_pressure;
} BernoulliReport;

typedef struct StressIntensityReport {
  double stress_intensity;
  struct Bool critical;
  double safety_factor;
} StressIntensityReport;

typedef struct FractureMaterial {
  double youngs_modulus;
  double poisson_ratio;
  double fracture_toughness;
  double surface_energy;
  double density;
} FractureMaterial;

typedef struct GriffithReport {
  double critical_stress;
  double energy_release_rate;
  double critical_energy_release_rate;
  struct Bool will_fracture;
} GriffithReport;

typedef struct MinerDamageReport {
  double damage;
  double remaining_life_fraction;
  struct Bool failed;
} MinerDamageReport;

typedef struct SnCurveReport {
  double cycles_to_failure;
  struct Bool infinite_life;
} SnCurveReport;

typedef struct FractureEnergyReport {
  double available_energy;
  double surface_energy_required;
  double fragment_kinetic_energy;
  struct Bool will_fracture;
} FractureEnergyReport;

typedef struct FractureModeReport {
  uint32_t mode;
  double driving_stress;
  double mixed_mode_ratio;
} FractureModeReport;

typedef struct FractureFragmentDesc {
  struct Vec3 local_center;
  struct Vec3 half_extents;
  struct Vec3 initial_velocity;
  double density;
  double friction;
  double restitution;
} FractureFragmentDesc;

typedef struct FractureReplaceReport {
  uint32_t fragment_count;
  uint32_t joint_count;
  struct Bool removed_source;
} FractureReplaceReport;

/**
 * Hair strand configuration.
 *
 * Passed as an array to `hair_system_create`; one strand becomes one soft
 * body whose root particle is bound to the attached rigid body.
 */
typedef struct HairStrandDesc {
  /**
   * Root position (in local space of the attached body).
   */
  struct Vec3 root_local;
  /**
   * Strand direction (in local space, normalized internally).
   */
  struct Vec3 direction;
  /**
   * Number of segments in this strand.
   */
  uint32_t segment_count;
  /**
   * Total length of the strand.
   */
  double length;
  /**
   * Radius of each hair segment (for collision).
   */
  double segment_radius;
  /**
   * Linear stiffness (spring constant k; lower = softer hair).
   */
  double stiffness;
  /**
   * Damping coefficient for the chain springs (0-1).
   */
  double damping;
  /**
   * Density of hair material.
   */
  double density;
} HairStrandDesc;

/**
 * Descriptor for [`soft_rope_create`].
 */
typedef struct RopeDesc {
  /**
   * Number of rope *segments*; the rope has `segments + 1` particles.
   * Must be ≥ 1 and ≤ [`ROPE_MAX_PARTICLES`] − 1.
   */
  uint32_t segments;
  /**
   * World position of the first particle.
   */
  struct Vec3 start;
  /**
   * World position of the last particle. Must be finite and farther than
   * 1e-9 from `start` (the rope is laid out along the straight span).
   */
  struct Vec3 end;
  /**
   * Mass of each *free* particle. Must be > 0 and finite. Pinned endpoints
   * carry infinite mass regardless.
   */
  double particle_mass;
  /**
   * XPBD stretch compliance `α_s` (tension side). `0` = inextensible;
   * larger = more elastic. Must be ≥ 0 and finite.
   */
  double stretch_compliance;
  /**
   * Rest-length slack factor: each segment's rest length is
   * `span/segments · (1 + slack)`. `0` = laid out exactly taut. Must be
   * ≥ 0 and finite.
   */
  double slack;
  /**
   * Gauss-Seidel projection iterations per XPBD substep. Must be ≥ 1.
   */
  uint32_t iterations;
  /**
   * When [`Bool::TRUE`], the rope only resists stretching (cable); when
   * [`Bool::FALSE`], it is a bilateral elastic cord.
   */
  struct Bool unilateral;
  /**
   * Endpoint pinning, see [`RopePinMode`].
   */
  uint32_t pin_mode;
} RopeDesc;

typedef struct MolecularParticle {
  struct Vec3 position;
  struct Vec3 velocity;
  double mass;
  double charge;
  double epsilon;
  double sigma;
} MolecularParticle;

typedef struct MolecularForceLaw {
  double coulomb_constant;
  double relative_permittivity;
  double cutoff_radius;
  double softening;
  struct Bool lennard_jones_enabled;
  struct Bool coulomb_enabled;
} MolecularForceLaw;

typedef struct MolecularPairReport {
  struct Vec3 displacement;
  double distance;
  double lennard_jones_potential;
  double coulomb_potential;
  double total_potential;
  struct Vec3 lennard_jones_force;
  struct Vec3 coulomb_force;
  struct Vec3 total_force;
} MolecularPairReport;

typedef struct NeuralBoundsDesc {
  struct Vec3 center;
  struct Vec3 half_extents;
  struct Quat rotation;
  uint32_t sample_resolution;
  uint32_t hidden_width;
  uint32_t hidden_layers;
  uint32_t activation;
  double output_scale;
  double padding;
} NeuralBoundsDesc;

/**
 * What the last step of one fluid did.
 *
 * Every count is `u64` rather than `usize` so the layout is the same on a
 * 32-bit and a 64-bit host.
 */
typedef struct FluidPipelineStats {
  /**
   * Particles simulated by the last step.
   */
  uint64_t particles;
  /**
   * Unordered neighbour pairs the force kernel visited.
   */
  uint64_t pairs;
  /**
   * Stack pushes of the last step.
   */
  uint64_t stack_pushes;
  /**
   * Stack pops of the last step.
   */
  uint64_t stack_pops;
  /**
   * Stack slots that spilled into the overflow stack.
   *
   * Reserved and always `0` in the current fork: the pop path does not spill
   * yet, so the field exists for the ABI's forward compatibility only.
   */
  uint64_t stack_overflows;
  /**
   * Occupied grid cells.
   */
  uint64_t cells;
  /**
   * Work items the parallel queue distributed (cells or particles).
   */
  uint64_t work_items;
  /**
   * Threads (CPU) or workgroups (GPU) that participated.
   */
  uint64_t lanes;
  /**
   * Neighbour pair evaluations, i.e. kernel calls.
   */
  uint64_t kernel_invocations;
  /**
   * Backend of the last step, one of [`MPS_FLUID_BACKEND_CPU_SCALAR`],
   * [`MPS_FLUID_BACKEND_CPU_SIMD`], [`MPS_FLUID_BACKEND_CPU_PARALLEL`] or
   * [`MPS_FLUID_BACKEND_GPU`].
   */
  uint32_t backend;
  /**
   * `Bool::TRUE` when the last step ran on a GPU.
   */
  struct Bool gpu;
} FluidPipelineStats;

/**
 * Where the last step of one fluid ran, and why it did not run on a GPU.
 */
typedef struct FluidBackendReport {
  /**
   * Backend of the last step (same values as [`FluidPipelineStats::backend`]).
   */
  uint32_t backend;
  /**
   * `Bool::TRUE` when the last step ran on a GPU.
   */
  struct Bool gpu;
  /**
   * Why it did not run on a GPU: [`MPS_FLUID_GPU_OK`] when it did,
   * otherwise one of the `MPS_FLUID_GPU_UNAVAILABLE_*` codes.
   */
  uint32_t cpu_reason;
  /**
   * `Bool::TRUE` when a device identity is available, i.e.
   * [`fluid_get_gpu_details`] and the two name copies succeed.
   */
  struct Bool has_device;
} FluidBackendReport;

/**
 * Identity and precision of the GPU a fluid currently runs on.
 */
typedef struct FluidGpuDetails {
  /**
   * Graphics API, one of `MPS_FLUID_GPU_API_*`.
   */
  uint32_t api;
  /**
   * Adapter class, one of `MPS_FLUID_DEVICE_CLASS_*`.
   */
  uint32_t device_class;
  /**
   * PCI/USB vendor id (`0x10DE` = NVIDIA, `0x1002` = AMD, `0x8086` = Intel).
   */
  uint32_t vendor;
  /**
   * Kernel precision, [`MPS_FLUID_PRECISION_F32`] or
   * [`MPS_FLUID_PRECISION_F64`].
   */
  uint32_t precision;
  /**
   * Compute workgroup size the kernels were compiled with.
   */
  uint32_t workgroup_size;
  /**
   * Bytes [`fluid_copy_gpu_name`] needs, including the terminating NUL.
   */
  uint32_t name_bytes;
  /**
   * Bytes [`fluid_copy_gpu_driver`] needs, including the terminating NUL.
   */
  uint32_t driver_bytes;
} FluidGpuDetails;

typedef struct RayHit {
  ColliderHandleRaw collider;
  double time_of_impact;
  struct Vec3 normal;
  uint32_t feature;
} RayHit;

typedef struct PointProjection {
  struct Vec3 point;
  struct Bool is_inside;
} PointProjection;

typedef struct ShapeCastHit {
  ColliderHandleRaw collider;
  double time_of_impact;
  struct Vec3 witness1;
  struct Vec3 witness2;
  struct Vec3 normal1;
  struct Vec3 normal2;
  uint32_t status;
} ShapeCastHit;

typedef struct ShapeCastOptionsDesc {
  double max_time_of_impact;
  double target_distance;
  struct Bool stop_at_penetration;
  struct Bool compute_impact_geometry_on_penetration;
} ShapeCastOptionsDesc;

/**
 * The switches the pipeline currently holds.
 */
typedef struct SoftPipelineConfigReport {
  /**
   * `Bool::TRUE` when the passes run through the push/pop engine.
   */
  struct Bool push_pop;
  /**
   * `Bool::TRUE` when a strain limit is configured.
   */
  struct Bool has_strain_limit;
  /**
   * The configured limit (a ratio: `0.05` = 5%).
   */
  double strain_limit;
  /**
   * Under-relaxation of the projection, in `[0, 1]`.
   */
  double strain_omega;
  /**
   * Projection passes per step.
   */
  uint32_t strain_iterations;
  /**
   * GPU policy, [`MPS_SOFT_PIPELINE_GPU_MODE_AUTO`] or
   * [`MPS_SOFT_PIPELINE_GPU_MODE_OFF`].
   */
  uint32_t gpu_mode;
  /**
   * Edge count below which the device is not used.
   */
  uint32_t min_edges;
  /**
   * Cancellation mode, one of `MPS_SOFT_PIPELINE_CANCEL_MODE_*`.
   */
  uint32_t cancel_mode;
  /**
   * Gradual cancellation rate in `1/s` (`0` for the other modes).
   */
  double cancel_rate_per_s;
  /**
   * Cancellable kinds, a mask of `MPS_SOFT_PIPELINE_CANCEL_*`.
   */
  uint32_t cancel_kinds;
  /**
   * Resistances below this are ignored.
   */
  double cancel_min_resistance;
  /**
   * Speed along the force below which a body counts as blocked.
   */
  double cancel_blocked_speed;
  /**
   * Fraction of each entry that is never cancelled.
   */
  double cancel_residual;
  /**
   * Hard cap on the force one body may lose per step.
   */
  double cancel_max_per_step;
  /**
   * `Bool::TRUE` when at least one pass is enabled.
   */
  struct Bool enabled;
} SoftPipelineConfigReport;

/**
 * The per-step budget gate.
 */
typedef struct SoftPipelineBudgetReport {
  /**
   * Particle cap (`0` = no cap).
   */
  uint64_t max_particles;
  /**
   * Edge cap (`0` = no cap).
   */
  uint64_t max_edges;
  /**
   * Particles the authority data held when the cap was last measured.
   */
  uint64_t particles;
  /**
   * Edges the authority data held when the cap was last measured.
   */
  uint64_t edges;
  /**
   * `Bool::TRUE` when the current step is running with the passes off.
   */
  struct Bool gated;
  /**
   * Steps the cap turned the passes off for.
   */
  uint64_t skipped_steps;
} SoftPipelineBudgetReport;

/**
 * What the last step's pipeline passes saw and did.
 *
 * Every count is `u64` rather than `usize` so the layout is the same on a 32-bit and a
 * 64-bit host.
 */
typedef struct SoftPipelineStats {
  /**
   * Soft bodies gathered.
   */
  uint64_t bodies;
  /**
   * Particles gathered.
   */
  uint64_t particles;
  /**
   * Edges packed into the edge stream.
   */
  uint64_t edges;
  /**
   * Particles a registry entry applied a force to.
   */
  uint64_t forced_particles;
  /**
   * Sum of the registry forces applied for the step (summed over the particles each
   * entry acts on).
   */
  struct Vec3 force_applied;
  /**
   * Edges with `stretch > 0`.
   */
  uint64_t strain_stretched;
  /**
   * Largest `|strain|` over the stream, after the projection when one ran.
   */
  double strain_max;
  /**
   * Mean `|strain|` over the stream.
   */
  double strain_mean;
  /**
   * `Bool::TRUE` when some edge could not be evaluated (non-finite position).
   */
  struct Bool strain_non_finite;
  /**
   * Edges over the limit before the projection.
   */
  uint64_t limit_over;
  /**
   * Particles the projection moved.
   */
  uint64_t limit_moved;
  /**
   * Largest `|strain|` seen while projecting.
   */
  double limit_max_strain;
  /**
   * Bodies whose stored forces the cancellation pass examined.
   */
  uint64_t cancel_bodies;
  /**
   * Bodies that had something cancelled.
   */
  uint64_t cancel_cancelled_bodies;
  /**
   * Stored entries that lost magnitude.
   */
  uint64_t cancel_entries;
  /**
   * Sum of the resistance the material exerted on those bodies.
   */
  struct Vec3 cancel_resistance;
  /**
   * Sum of the force the resistance absorbed.
   */
  struct Vec3 cancel_cancelled;
  /**
   * `Bool::TRUE` when the passes were distributed by the push/pop engine.
   */
  struct Bool push_pop;
  /**
   * `Bool::TRUE` when the projection ran on a device.
   */
  struct Bool limit_on_gpu;
} SoftPipelineStats;

/**
 * Where the limiter ran in the last step, and why it was not a device.
 */
typedef struct SoftPipelineBackendReport {
  /**
   * `Bool::TRUE` when the projection ran on a device.
   */
  struct Bool on_gpu;
  /**
   * [`MPS_SOFT_PIPELINE_GPU_OK`] when it did, otherwise one of the
   * `MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_*` codes.
   */
  uint32_t cpu_reason;
  /**
   * `Bool::TRUE` when this pipeline holds a device, i.e. exactly when
   * [`soft_pipeline_get_gpu_details`] and the two name copies can succeed. A device
   * may be held while the projection is off, so this is not `on_gpu`.
   */
  struct Bool has_device;
} SoftPipelineBackendReport;

/**
 * Identity and precision of the device the limiter runs on.
 */
typedef struct SoftPipelineGpuDetails {
  /**
   * Graphics API, one of `MPS_SOFT_PIPELINE_GPU_API_*` (shared numbering with the
   * particle pipeline: Vulkan `0`, D3D12 `1`, Metal `2`, OpenGL `3`).
   */
  uint32_t api;
  /**
   * Adapter class: discrete `0`, integrated `1`, virtual `2`, software `3`, unknown `4`.
   */
  uint32_t device_class;
  /**
   * PCI/USB vendor id (`0x10DE` = NVIDIA, `0x1002` = AMD, `0x8086` = Intel).
   */
  uint32_t vendor;
  /**
   * Kernel precision: `f32` `0`, `f64` `1`.
   */
  uint32_t precision;
  /**
   * Compute workgroup size the kernels were compiled with.
   */
  uint32_t workgroup_size;
  /**
   * Bytes [`soft_pipeline_copy_gpu_name`] needs, including the terminating NUL.
   */
  uint32_t name_bytes;
  /**
   * Bytes [`soft_pipeline_copy_gpu_driver`] needs, including the terminating NUL.
   */
  uint32_t driver_bytes;
} SoftPipelineGpuDetails;

/**
 * One entry of a body's persistent force registry.
 */
typedef struct SoftPipelineForceEntry {
  /**
   * Id of the entry, for [`soft_pipeline_force_remove`].
   */
  uint64_t id;
  /**
   * First particle of the range.
   */
  uint32_t first;
  /**
   * Number of particles the force applies to.
   */
  uint32_t count;
  /**
   * The force applied to each of them, every step until removed.
   */
  struct Vec3 force;
  /**
   * `Bool::TRUE` when the entry survives [`soft_pipeline_drain_transient`].
   */
  struct Bool persistent;
} SoftPipelineForceEntry;

typedef struct CollisionProbability {
  double probability;
  double combined_sigma;
} CollisionProbability;

/**
 * Secular (J2-only) rates of the SGP4-adjacent element set, from
 * `spaceflight::perturbation::sgp4_j2_secular_rates` (rad/s).
 */
typedef struct Sgp4SecularRates {
  /**
   * **Always `0.0` — currently not modelled.** The J2 secular drift of the
   * mean motion (`dn/dt`) is not computed; the field exists only to keep the
   * struct layout (and therefore the C ABI) stable. A caller must not treat
   * `0.0` as "measured to be zero".
   */
  double mean_motion_dot;
  /**
   * Secular drift of the right ascension of the ascending node (rad/s).
   */
  double raan_dot;
  /**
   * Secular drift of the argument of perigee (rad/s).
   */
  double argument_of_perigee_dot;
} Sgp4SecularRates;

typedef struct BangOffBangProfile {
  double coast_time;
  double total_time;
  double switch_angle;
} BangOffBangProfile;

typedef struct CwState {
  struct Vec3 position;
  struct Vec3 velocity;
} CwState;

typedef struct CwDerivative {
  struct Vec3 velocity;
  struct Vec3 acceleration;
} CwDerivative;

typedef struct DhTransform {
  double m00;
  double m01;
  double m02;
  double m03;
  double m10;
  double m11;
  double m12;
  double m13;
  double m20;
  double m21;
  double m22;
  double m23;
  double m30;
  double m31;
  double m32;
  double m33;
} DhTransform;

typedef struct FlexibleModeDerivative {
  double displacement_dot;
  double velocity_dot;
} FlexibleModeDerivative;

typedef struct ManipulatorDynamics {
  struct Vec3 torque;
} ManipulatorDynamics;

typedef struct MassProperties {
  struct Vec3 center_of_mass;
  struct Vec3 inertia_diag;
} MassProperties;

typedef struct SloshPendulumDerivative {
  double angle_dot;
  double angular_rate_dot;
} SloshPendulumDerivative;

typedef struct VariationalState {
  struct Vec3 position_dot;
  struct Vec3 velocity_dot;
} VariationalState;

typedef struct FriisLink {
  double received_power;
  double path_loss;
} FriisLink;

typedef struct GnssObservation {
  double value;
  double geometric_range;
} GnssObservation;

typedef struct RadarMeasurement {
  double range;
  double range_rate;
} RadarMeasurement;

typedef struct OrbitalElements {
  double semi_major_axis;
  double eccentricity;
  double inclination;
  double raan;
  double argument_of_periapsis;
  double true_anomaly;
} OrbitalElements;

typedef struct StateVector {
  struct Vec3 position;
  struct Vec3 velocity;
} StateVector;

typedef struct HohmannTransfer {
  double delta_v1;
  double delta_v2;
  double total_delta_v;
  double transfer_time;
} HohmannTransfer;

typedef struct AtomicOxygenErosion {
  double volume_loss;
  double mass_loss;
} AtomicOxygenErosion;

typedef struct BatteryEquivalentCircuit {
  double terminal_voltage;
  double rc_voltage_dot;
  double state_of_charge_dot;
} BatteryEquivalentCircuit;

typedef struct Co2MassBalance {
  double mass_rate;
  double next_mass;
  double concentration_rate;
} Co2MassBalance;

typedef struct ContactForceModel {
  double normal_force;
  double damping_force;
  double total_force;
} ContactForceModel;

typedef struct HallThrusterPerformance {
  double thrust;
  double specific_impulse;
  double efficiency;
} HallThrusterPerformance;

typedef struct ChemicalReactionRate {
  double reactant_rate;
  double product_rate;
} ChemicalReactionRate;

typedef struct SolarPanelPower {
  double incident_power;
  double electrical_power;
} SolarPanelPower;

typedef struct CmgExchange {
  struct Vec3 body_torque;
  struct Vec3 wheel_momentum_dot;
} CmgExchange;

typedef struct CmgRobustInverse {
  struct Vec3 gimbal_rates;
  double damping;
} CmgRobustInverse;

typedef struct ScalarKalman {
  double value;
  double covariance;
} ScalarKalman;

typedef struct LeastSquaresAttitude {
  struct Quat attitude;
  double rms_error;
} LeastSquaresAttitude;

typedef struct QuaternionDerivative {
  double i_dot;
  double j_dot;
  double k_dot;
  double w_dot;
} QuaternionDerivative;

typedef struct RigidBodyEulerDerivative {
  struct Vec3 angular_acceleration;
} RigidBodyEulerDerivative;

typedef struct AirlockDepressurization {
  double pressure;
  double pressure_rate;
} AirlockDepressurization;

typedef struct RadiatorPower {
  double emitted_power;
  double net_power;
} RadiatorPower;

typedef struct FluidLoopHeatTransfer {
  double heat_rate;
  double outlet_temperature;
} FluidLoopHeatTransfer;

typedef struct ThermalBalance {
  double net_power;
  double equilibrium_temperature;
} ThermalBalance;

/**
 * A mass concentration (mascon) on the Moon's surface.
 */
typedef struct LunarMascon {
  /**
   * Center position (Moon-fixed, meters)
   */
  struct Vec3 center;
  /**
   * Excess mass (kg) — positive = mass excess
   */
  double excess_mass;
  /**
   * Radius of the mascon (m) — used for softening
   */
  double radius;
} LunarMascon;

typedef struct TrajectoryState {
  struct Vec3 position;
  struct Vec3 velocity;
} TrajectoryState;

typedef struct TrajectoryGlideState {
  double speed;
  double flight_path_angle;
  double altitude;
  double downrange;
} TrajectoryGlideState;

typedef struct TrajectoryGlideEnvironment {
  double gravity;
  double planet_radius;
  double ballistic_coefficient;
  double lift_to_drag;
  double bank_angle;
  double reference_density;
  double scale_height;
} TrajectoryGlideEnvironment;

typedef struct TrajectoryGlideReport {
  double density;
  double dynamic_pressure;
  double drag_acceleration;
  double lift_acceleration;
  double speed_dot;
  double flight_path_angle_dot;
  double altitude_dot;
  double downrange_dot;
} TrajectoryGlideReport;

typedef struct VoxelColliderOptions {
  uint32_t mode;
  struct Bool dynamic_body;
  uint32_t small_voxel_limit;
  uint32_t mesh_voxel_limit;
} VoxelColliderOptions;

typedef struct VoxelBuildStats {
  uint32_t cell_count;
  uint32_t solid_count;
  uint32_t selected_mode;
  uint32_t estimated_parts;
  uint32_t estimated_vertices;
  uint32_t estimated_triangles;
  uint32_t size_x;
  uint32_t size_y;
  uint32_t size_z;
} VoxelBuildStats;

/**
 * Output of `collider_voxel_ray_pick`: the voxel cell coordinate that a ray
 * hit on a voxel collider, plus the surface normal at the hit (so the caller
 * can derive the adjacent cell for "place on face").
 *
 * `found` is `FALSE` when the ray missed, hit a different collider, or the
 * resolved cell is out of the grid bounds.
 *
 * Layout (C ABI, read by Java via `Unsafe`):
 * `found` @0 (u8), `ix` @8, `iy` @16, `iz` @24 (i64),
 * `nx` @32, `ny` @40, `nz` @48 (f64). `SIZEOF` = 56.
 */
typedef struct VoxelCoord {
  struct Bool found;
  int64_t ix;
  int64_t iy;
  int64_t iz;
  double nx;
  double ny;
  double nz;
} VoxelCoord;

/**
 * One entry of `world_batch_add_forces_at_points`: the target body, the
 * world-space point the force is applied at, and the force vector itself.
 *
 * The torque contribution is `(point - body.world_com) x force`, exactly like
 * the single-body `rigid_body_add_force_at_point`; the linear part is simply
 * `force`.
 *
 * `handle` is the packed opaque handle returned by the body insert entries
 * (ABI encoding, generation included), **not** an arena index: decoding it as
 * a bare slot index would address whatever body later reused that slot.
 *
 * Flat `#[repr(C)]`, so a host can pass a contiguous array plus a count to
 * `world_batch_add_forces_at_points`.
 */
typedef struct ForceAtPointRequest {
  RigidBodyHandleRaw handle;
  struct Vec3 point;
  struct Vec3 force;
} ForceAtPointRequest;

typedef struct AcousticContactDesc {
  double normal_force;
  double normal_velocity;
  double tangential_velocity;
  double contact_area;
  double dt;
} AcousticContactDesc;

typedef struct AcousticExcitationReport {
  double impulse;
  double normal_component;
  double scrape_component;
  double brightness;
  double damping;
  double amplitude;
} AcousticExcitationReport;

typedef struct AcousticMaterial {
  double density;
  double hardness;
  double damping;
  double roughness;
  double restitution;
  double sound_speed;
} AcousticMaterial;

typedef struct AcousticResonanceReport {
  struct Bool resonant;
  uint32_t nearest_mode_index;
  double nearest_frequency_hz;
  double frequency_delta_hz;
  double amplification_estimate;
} AcousticResonanceReport;

typedef struct AcousticWaveReport {
  uint32_t cell_count;
  double max_pressure;
  double acoustic_energy;
} AcousticWaveReport;

typedef struct CamConstraintDesc {
  double base_radius;
  double lift;
  double rise_angle;
  double return_angle;
  double phase;
} CamConstraintDesc;

typedef struct CamConstraintReport {
  double wrapped_angle;
  double radius;
  double follower_displacement;
  double displacement_derivative;
  double target_velocity;
  double displacement_error;
} CamConstraintReport;

typedef struct CatalystEffect {
  double concentration;
  double strength;
  double saturation;
} CatalystEffect;

typedef struct CatalystReport {
  double rate_multiplier;
  double effective_rate;
} CatalystReport;

typedef struct ConcentrationBuoyancyReport {
  double density;
  double density_delta;
  struct Vec3 buoyancy_acceleration;
  struct Vec3 buoyancy_force;
} ConcentrationBuoyancyReport;

typedef struct DensityFieldStats {
  uint32_t cell_count;
  uint32_t solid_count;
  double average_density;
  double min_density;
  double max_density;
} DensityFieldStats;

typedef struct FemConstitutiveReport {
  double lambda;
  double shear_modulus;
  double bulk_modulus;
  uint32_t matrix_size;
} FemConstitutiveReport;

typedef struct FemShapeFunctionReport {
  double weights[4];
  struct Vec3 gradients[4];
  double volume;
  struct Bool inside;
} FemShapeFunctionReport;

typedef struct FemTetrahedron {
  struct Vec3 a;
  struct Vec3 b;
  struct Vec3 c;
  struct Vec3 d;
} FemTetrahedron;

typedef struct GearConstraintDesc {
  double ratio;
  double phase;
  double backlash;
  struct Bool opposite_direction;
} GearConstraintDesc;

typedef struct GearConstraintReport {
  double target_angle;
  double target_angular_velocity;
  double angle_error;
  double velocity_error;
  double effective_ratio;
} GearConstraintReport;

typedef struct GrayScottParams {
  double diffusion_u;
  double diffusion_v;
  double feed_rate;
  double kill_rate;
  double dx;
} GrayScottParams;

typedef struct GrayScottReactionReport {
  double reaction_rate;
  double diffusion_u_term;
  double diffusion_v_term;
  double du_dt;
  double dv_dt;
} GrayScottReactionReport;

typedef struct HillMuscleDesc {
  double max_isometric_force;
  double optimal_fiber_length;
  double tendon_slack_length;
  double max_contraction_velocity;
  double parallel_stiffness;
  double series_stiffness;
  double damping;
  double pennation_angle;
} HillMuscleDesc;

typedef struct HillMuscleReport {
  double active_force;
  double parallel_elastic_force;
  double series_elastic_force;
  double damping_force;
  double total_fiber_force;
  double tendon_force;
  double joint_torque;
  double force_length_factor;
  double force_velocity_factor;
} HillMuscleReport;

typedef struct HillMuscleState {
  double activation;
  double fiber_length;
  double fiber_velocity;
  double tendon_length;
  double moment_arm;
} HillMuscleState;

typedef struct ModalAnalysisReport {
  uint32_t dof;
  uint32_t mode_count;
  uint32_t stable_mode_count;
  double max_frequency_hz;
} ModalAnalysisReport;

typedef struct ModalSynthesisReport {
  uint32_t mode_count;
  double sample;
  double peak_modal_displacement;
  double modal_energy;
} ModalSynthesisReport;

typedef struct MpcConfig {
  uint32_t state_count;
  uint32_t input_count;
  uint32_t horizon;
  double dt;
  double control_min;
  double control_max;
  uint32_t gradient_iterations;
  double step_size;
} MpcConfig;

typedef struct MpcReport {
  uint32_t horizon;
  uint32_t iterations;
  double initial_cost;
  double final_cost;
  double first_control_norm;
} MpcReport;

typedef struct NBodyForceReport {
  uint32_t body_count;
  uint32_t approximate_node_count;
  uint32_t direct_pair_count;
  double max_acceleration;
  double potential_energy;
} NBodyForceReport;

typedef struct NBodyParticle {
  struct Vec3 position;
  struct Vec3 velocity;
  double mass;
} NBodyParticle;

/**
 * Solver parameters for the N-body tree code.
 */
typedef struct NBodySolverParams {
  /**
   * Gravitational constant `G` (m³·kg⁻¹·s⁻²); must be strictly positive.
   */
  double gravitational_constant;
  /**
   * Plummer softening length (m); must be non-negative, `0` means "no
   * softening".
   */
  double softening;
  /**
   * Barnes-Hut opening angle θ (dimensionless, must be strictly positive).
   * A node is accepted as a single centre-of-mass source when
   * `node_width / distance < θ`, so a larger θ is faster and less accurate.
   */
  double opening_angle;
  /**
   * **Reserved — currently not modelled.** The multipole expansion order is
   * declared so the struct layout is stable, but no code path reads it:
   * every value produces the same plain monopole (centre-of-mass) tree sum.
   * Set it to `0`. Selecting quadrupole or higher terms would be a behaviour
   * change on a published ABI field and needs an explicit decision.
   */
  uint32_t multipole_order;
} NBodySolverParams;

typedef struct NewmarkBetaParameters {
  double beta;
  double gamma;
  double dt;
} NewmarkBetaParameters;

typedef struct NewmarkBetaReport {
  uint32_t dof;
  double beta;
  double gamma;
  double dt;
  double effective_stiffness_scale;
  double effective_damping_scale;
  double max_delta_displacement;
  double residual_norm;
} NewmarkBetaReport;

typedef struct OrbitalResonanceReport {
  uint32_t ratio_numerator;
  uint32_t ratio_denominator;
  double actual_ratio;
  double target_ratio;
  double relative_error;
  struct Bool resonant;
} OrbitalResonanceReport;

typedef struct PidGains {
  double kp;
  double ki;
  double kd;
  double output_min;
  double output_max;
  double integral_min;
  double integral_max;
} PidGains;

typedef struct PidReport {
  double error;
  double integral;
  double derivative;
  double unclamped_output;
  double output;
} PidReport;

typedef struct PidState {
  double integral;
  double previous_error;
} PidState;

typedef struct QuantumBarrier {
  double particle_energy;
  double barrier_potential;
  double barrier_width;
  double particle_mass;
  double reduced_planck;
} QuantumBarrier;

typedef struct QuantumOscillatorReport {
  double angular_frequency;
  double zero_point_energy;
  double first_excited_energy;
  double level_spacing;
} QuantumOscillatorReport;

typedef struct QuantumTunnelingReport {
  double wave_number;
  double decay_constant;
  double exponent;
  double transmission_coefficient;
  double reflection_coefficient;
} QuantumTunnelingReport;

typedef struct QuantumWaveFunction {
  double amplitude_real;
  double amplitude_imag;
} QuantumWaveFunction;

typedef struct ReactionDiffusionReport {
  uint32_t cell_count;
  double max_delta_u;
  double max_delta_v;
  double total_u;
  double total_v;
  double max_reaction_rate;
} ReactionDiffusionReport;

typedef struct RelativisticOrbitReport {
  double schwarzschild_radius;
  double periapsis_precession_per_orbit;
  struct Vec3 correction_acceleration;
} RelativisticOrbitReport;

typedef struct RocheLimitReport {
  double fluid_roche_limit;
  double rigid_roche_limit;
  struct Bool inside_fluid_limit;
  struct Bool inside_rigid_limit;
} RocheLimitReport;

typedef struct ScrewConstraintDesc {
  double lead;
  double phase;
  struct Bool right_handed;
} ScrewConstraintDesc;

typedef struct ScrewConstraintReport {
  double target_translation;
  double target_linear_velocity;
  double translation_error;
  double velocity_error;
  double meters_per_radian;
} ScrewConstraintReport;

typedef struct SimpMaterialReport {
  double density;
  double stiffness;
  double stiffness_derivative;
} SimpMaterialReport;

typedef struct SkeletalConstraintReport {
  double clamped_angle;
  double angle_error;
  double corrective_torque;
  struct Bool limited;
} SkeletalConstraintReport;

typedef struct SkeletalJointLimit {
  double min_angle;
  double max_angle;
  double stiffness;
  double damping;
} SkeletalJointLimit;

typedef struct SpatializedSample {
  double left;
  double right;
  double distance;
  double attenuation;
  double pan;
} SpatializedSample;

typedef struct SpiralConstraintDesc {
  double initial_radius;
  double radial_pitch;
  double phase;
} SpiralConstraintDesc;

typedef struct SpiralConstraintReport {
  double radius;
  struct Vec3 position;
  struct Vec3 tangent;
  double radial_velocity;
  double constraint_error;
} SpiralConstraintReport;

typedef struct StateSpaceReport {
  uint32_t state_count;
  uint32_t input_count;
  uint32_t output_count;
  double max_state_delta;
  double output_norm;
} StateSpaceReport;

typedef struct TopologyOptimizationParams {
  double volume_fraction;
  double penalization;
  double min_density;
  double move_limit;
  double filter_radius;
  double stiffness_min;
  double stiffness_solid;
} TopologyOptimizationParams;

typedef struct TopologyOptimizationReport {
  uint32_t cell_count;
  double average_density;
  double min_density;
  double max_density;
  double total_compliance;
  double max_density_change;
} TopologyOptimizationReport;















#ifdef __cplusplus
extern "C" {
#endif // __cplusplus

/**
 * Apply aerodynamic forces from a set of surfaces to a rigid body.
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer; `surfaces` must point to at
 * least `surface_count` readable `AeroSurface`s; `out_report`, when
 * non-null, must be valid for a single `AeroForceReport` write.
 */
struct Bool aero_apply_surfaces(struct WorldHandle *world,
                                RigidBodyHandleRaw body_handle,
                                struct Vec3 wind_velocity,
                                double air_density,
                                const struct AeroSurface *surfaces,
                                uint32_t surface_count,
                                struct Bool wake_up,
                                struct AeroForceReport *out_report);

/**
 * Apply aerodynamic forces derived from a voxel grid to a rigid body.
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer; `voxels` must point to at
 * least size_x×size_y×size_z readable bytes; `out_report`, when non-null,
 * must be valid for a single `AeroForceReport` write.
 */
struct Bool aero_apply_voxel_grid(struct WorldHandle *world,
                                  RigidBodyHandleRaw body_handle,
                                  struct Vec3 wind_velocity,
                                  double air_density,
                                  const uint8_t *voxels,
                                  uint32_t size_x,
                                  uint32_t size_y,
                                  uint32_t size_z,
                                  double voxel_size,
                                  struct Vec3 local_origin,
                                  double drag_coefficient,
                                  double lift_coefficient,
                                  struct Bool wake_up,
                                  struct AeroForceReport *out_report);

/**
 * Flag-returning variant of `aero_apply_voxel_grid`.
 *
 * # Safety
 *
 * Same pointer contract as `aero_apply_voxel_grid`.
 */
uint8_t aero_apply_voxel_grid_flag(struct WorldHandle *world,
                                   RigidBodyHandleRaw body_handle,
                                   struct Vec3 wind_velocity,
                                   double air_density,
                                   const uint8_t *voxels,
                                   uint32_t size_x,
                                   uint32_t size_y,
                                   uint32_t size_z,
                                   double voxel_size,
                                   struct Vec3 local_origin,
                                   double drag_coefficient,
                                   double lift_coefficient,
                                   struct Bool wake_up,
                                   struct AeroForceReport *out_report);

/**
 * Flag-returning variant of `aero_apply_surfaces`.
 *
 * # Safety
 *
 * Same pointer contract as `aero_apply_surfaces`.
 */
uint8_t aero_apply_surfaces_flag(struct WorldHandle *world,
                                 RigidBodyHandleRaw body_handle,
                                 struct Vec3 wind_velocity,
                                 double air_density,
                                 const struct AeroSurface *surfaces,
                                 uint32_t surface_count,
                                 struct Bool wake_up,
                                 struct AeroForceReport *out_report);

/**
 * Estimate the aerodynamic force of a single surface without a world.
 *
 * # Safety
 *
 * `out_report`, when non-null, must be valid for a single `AeroForceReport`
 * write.
 */
struct Bool aero_estimate_surface_force(struct Vec3 body_linvel,
                                        struct Vec3 body_angvel,
                                        struct Vec3 body_center,
                                        struct Vec3 wind_velocity,
                                        double air_density,
                                        struct AeroSurface surface,
                                        struct AeroForceReport *out_report);

/**
 * Creates a new AnvilKit app state and returns an opaque handle to it.
 *
 * # Safety
 *
 * Takes no pointers and cannot fail on input; the returned handle is owned by
 * the caller and must eventually be passed to `anvilkit_app_destroy` (or
 * leaked).
 */
struct AnvilKitAppHandle *anvilkit_app_create(void);

/**
 * # Safety
 *
 * `app` must be null or a handle returned by `anvilkit_app_create` that has
 * not been destroyed yet; ownership transfers back to Rust and the handle is
 * invalid after this call. A second call on the same pointer reports
 * `ERR_INVALID_ARGUMENT` and frees nothing (and does not read the freed box).
 */
void anvilkit_app_destroy(struct AnvilKitAppHandle *app);

/**
 * # Safety
 *
 * `app` must be null or a valid handle returned by `anvilkit_app_create`.
 */
void anvilkit_app_update(struct AnvilKitAppHandle *app);

/**
 * # Safety
 *
 * `app` must be null or a valid handle returned by `anvilkit_app_create`.
 */
uint64_t anvilkit_app_spawn_body(struct AnvilKitAppHandle *app,
                                 struct Vec3 translation,
                                 struct Quat rotation,
                                 uint32_t status);

/**
 * # Safety
 *
 * `app` must be null or a valid handle returned by `anvilkit_app_create`.
 */
uint64_t anvilkit_app_spawn_body_with_collider(struct AnvilKitAppHandle *app,
                                               struct Vec3 translation,
                                               struct Quat rotation,
                                               uint32_t status,
                                               struct ShapeDesc shape);

/**
 * # Safety
 *
 * `app` must be null or a valid handle returned by `anvilkit_app_create`.
 */
struct Bool anvilkit_app_set_transform(struct AnvilKitAppHandle *app,
                                       uint64_t entity_bits,
                                       struct Vec3 translation,
                                       struct Quat rotation);

/**
 * # Safety
 *
 * `app` must be null or a valid handle returned by `anvilkit_app_create`.
 */
struct Bool anvilkit_app_set_material(struct AnvilKitAppHandle *app,
                                      uint64_t entity_bits,
                                      struct MaterialProperties material);

/**
 * # Safety
 *
 * `app` and `world` must be null or valid handles returned by
 * `anvilkit_app_create` / the world-creation ABI.
 */
uint32_t anvilkit_app_sync_to_world(struct AnvilKitAppHandle *app, struct WorldHandle *world);

/**
 * # Safety
 *
 * `app` must be null or a valid handle returned by `anvilkit_app_create`.
 */
RigidBodyHandleRaw anvilkit_app_entity_to_body(const struct AnvilKitAppHandle *app,
                                               uint64_t entity_bits);

/**
 * # Safety
 *
 * `app` must be null or a valid handle returned by `anvilkit_app_create`.
 */
ColliderHandleRaw anvilkit_app_entity_to_collider(const struct AnvilKitAppHandle *app,
                                                  uint64_t entity_bits);

/**
 * Spawns a soft body for `entity` and returns its id (`u32::MAX` on failure).
 *
 * The body is an eight-corner tetrahedral box sized from the entity's collider
 * (an entity without a collider falls back to a 1 m cube), and `pin` anchors
 * corner 0 while leaving the other seven dynamic.
 *
 * # Safety
 *
 * `app` and `world` must be null or valid handles returned by
 * `anvilkit_app_create` / the world-creation ABI.
 */
uint32_t anvilkit_app_spawn_soft_body(struct AnvilKitAppHandle *app,
                                      struct WorldHandle *world,
                                      uint64_t entity_bits,
                                      double particle_mass,
                                      double stiffness,
                                      double damping,
                                      struct Bool pin);

/**
 * # Safety
 *
 * `app` must be null or a valid handle returned by `anvilkit_app_create`.
 */
uint32_t anvilkit_app_entity_to_soft_body(const struct AnvilKitAppHandle *app,
                                          uint64_t entity_bits);

/**
 * # Safety
 *
 * `app` and `world` must be null or valid handles returned by
 * `anvilkit_app_create` / the world-creation ABI.
 */
uint64_t anvilkit_app_create_constraint(struct AnvilKitAppHandle *app,
                                        struct WorldHandle *world,
                                        uint64_t entity1_bits,
                                        uint64_t entity2_bits,
                                        uint32_t joint_type,
                                        struct Vec3 axis_or_primary,
                                        double b,
                                        double c,
                                        struct Bool wake_up);

/**
 * # Safety
 *
 * `app` must be null or a valid handle returned by `anvilkit_app_create`.
 */
ImpulseJointHandleRaw anvilkit_app_constraint_to_joint(const struct AnvilKitAppHandle *app,
                                                       uint64_t constraint_id);

/**
 * # Safety
 *
 * `app` and `world` must be null or valid handles returned by
 * `anvilkit_app_create` / the world-creation ABI.
 */
struct Bool anvilkit_app_remove_constraint(struct AnvilKitAppHandle *app,
                                           struct WorldHandle *world,
                                           uint64_t constraint_id,
                                           struct Bool wake_up);

/**
 * # Safety
 *
 * `app` and `world` must be null or valid handles. `surfaces` must point to
 * `surface_count` readable `AeroSurface` entries, and `out_report` must be
 * null or point to a valid, writable `AeroForceReport`.
 */
struct Bool anvilkit_app_apply_aero_surfaces(struct AnvilKitAppHandle *app,
                                             struct WorldHandle *world,
                                             uint64_t entity_bits,
                                             struct Vec3 wind_velocity,
                                             double air_density,
                                             const struct AeroSurface *surfaces,
                                             uint32_t surface_count,
                                             struct Bool wake_up,
                                             struct AeroForceReport *out_report);

/**
 * # Safety
 *
 * `app` and `world` must be null or valid handles. `voxels` must point to at
 * least `size_x * size_y * size_z` readable bytes, and `out_report` must be
 * null or point to a valid, writable `AeroForceReport`.
 */
struct Bool anvilkit_app_apply_aero_voxel_grid(struct AnvilKitAppHandle *app,
                                               struct WorldHandle *world,
                                               uint64_t entity_bits,
                                               struct Vec3 wind_velocity,
                                               double air_density,
                                               const uint8_t *voxels,
                                               uint32_t size_x,
                                               uint32_t size_y,
                                               uint32_t size_z,
                                               double voxel_size,
                                               struct Vec3 local_origin,
                                               double drag_coefficient,
                                               double lift_coefficient,
                                               struct Bool wake_up,
                                               struct AeroForceReport *out_report);

/**
 * # Safety
 *
 * `app` and `world` must be null or valid handles. `out_report` must be null
 * or point to a valid, writable `FluidForceReport`.
 */
struct Bool anvilkit_app_apply_fluid_aabb_forces(struct AnvilKitAppHandle *app,
                                                 struct WorldHandle *world,
                                                 uint64_t entity_bits,
                                                 struct FluidVolume fluid_volume,
                                                 struct Vec3 body_half_extents,
                                                 double body_volume,
                                                 struct Bool wake_up,
                                                 struct FluidForceReport *out_report);

/**
 * # Safety
 *
 * `app` and `world` must be null or valid handles. `out_report` must be null
 * or point to a valid, writable `TrajectoryForceReport`.
 */
struct Bool anvilkit_app_apply_trajectory_forces(struct AnvilKitAppHandle *app,
                                                 struct WorldHandle *world,
                                                 uint64_t entity_bits,
                                                 struct TrajectoryEnvironment environment,
                                                 struct Bool wake_up,
                                                 struct TrajectoryForceReport *out_report);

/**
 * # Safety
 *
 * `out_report` must be null or point to a valid, writable `StressStrainReport`.
 */
struct Bool material_stress_strain_linear(struct MaterialProperties material,
                                          double strain,
                                          double delta_temperature,
                                          struct StressStrainReport *out_report);

/**
 * Computes the post-collision relative normal speed from restitution.
 *
 * # Safety
 *
 * All parameters are passed by value; this function performs no memory
 * access and is always memory-safe. Non-finite inputs or a negative
 * `restitution` yield `NaN`.
 */
double material_elastic_collision_relative_speed(double relative_normal_speed, double restitution);

/**
 * # Safety
 *
 * `out_report` must be null or point to a valid, writable `HertzContactReport`.
 */
struct Bool material_hertz_contact_force(struct MaterialProperties material1,
                                         struct MaterialProperties material2,
                                         double radius1,
                                         double radius2,
                                         double penetration,
                                         double penetration_rate,
                                         double damping,
                                         struct HertzContactReport *out_report);

/**
 * Create an articulated chain and return its id, or `u32::MAX` on error.
 *
 * `dir` is the chain direction (normalised internally), `joint_axis` the
 * local-space rotation axis of every revolute joint (must not be parallel to
 * `dir` — a perpendicular axis gives a planar arm). `target_angles` may be
 * null or shorter than `link_count - 1`; missing targets default to `0`.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `target_angles` must be null
 * or point to readable memory for `targets_len` doubles.
 */
uint32_t articulation_body_create(struct WorldHandle *world,
                                  struct Vec3 base,
                                  struct Vec3 dir,
                                  struct Vec3 joint_axis,
                                  uint32_t link_count,
                                  double link_radius,
                                  double link_mass,
                                  const double *target_angles,
                                  uint32_t targets_len,
                                  double stiffness,
                                  double damping);

/**
 * Rapier handle of chain link `index` (0 = base), for use with the existing
 * `rigid_body_*` / force FFI. Returns `0` on error.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint64_t articulation_body_link_handle(const struct WorldHandle *world,
                                       uint32_t id,
                                       uint32_t link_index);

/**
 * Number of links in an articulation. Returns `u32::MAX` for an unknown id.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint32_t articulation_body_link_count(const struct WorldHandle *world, uint32_t id);

/**
 * Retarget joint `joint_index`'s position motor at runtime (0-based, joint `i`
 * drives link `i` relative to link `i-1`). Reuses the gains stored at
 * creation. The whole chain is woken up so the new target takes effect
 * immediately. Returns `Bool::TRUE` on success.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool articulation_body_set_joint_target(struct WorldHandle *world,
                                               uint32_t id,
                                               uint32_t joint_index,
                                               double target_angle);

/**
 * Create an inflated balloon: a closed, pressurized sphere shell.
 *
 * Returns the new `SoftBodyId` (as `u32`), or `u32::MAX` with the
 * thread-local error slot set to an `ERR_*` code on failure. The balloon
 * integrates automatically in `world_step` — no separate stepping call is
 * needed.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null (null reports
 * `ERR_NULL_POINTER` and returns `u32::MAX`). No other pointers are
 * dereferenced; `desc` is passed by value.
 */
uint32_t soft_balloon_create(struct WorldHandle *world, struct BalloonDesc desc);

/**
 * Batch-add colliders from a flat array of [`ColliderRequest`]s.
 *
 * Creates a [`ColliderBatch`] internally, pushes all requests, executes the
 * merge + insert pipeline, and writes the resulting collider handles into
 * `out_handles`.  Returns the number of handles written.
 *
 * `out_capacity` must be at least `count`: each request yields at most one
 * handle (a merged compound yields one for the whole group, a parented request
 * yields its own). A smaller buffer is rejected with `ERR_CAPACITY` before any
 * collider is inserted, so every inserted collider is always reported back.
 *
 * The Box3D feel preset is passed by value; use [`Box3DPreset::default`] for
 * zero-initialised fields, or [`Box3DPreset::box3d_default`] via the FFI
 * convenience function [`box3d_preset_default`].
 *
 * # Safety
 *
 * `world` must be a valid pointer from `world_create`.  `requests` must point
 * to at least `count` readable `ColliderRequest` values.  `out_handles` must
 * point to writable memory for at least `count * size_of(ColliderHandleRaw)`
 * bytes (each request could produce up to one handle, fewer if merged).
 */
uint32_t world_batch_add_colliders(struct WorldHandle *world,
                                   const struct ColliderRequest *requests,
                                   uint32_t count,
                                   struct Box3DPreset preset,
                                   ColliderHandleRaw *out_handles,
                                   uint32_t out_capacity);

/**
 * Merge static shapes and insert with a single `ColliderSet::insert`.
 *
 * Like [`world_batch_add_colliders`] but requires all requests to be static
 * (parentless).  Returns the number of (compound) collider handles written.
 *
 * # Safety
 *
 * Same as [`world_batch_add_colliders`].
 */
uint32_t world_merge_static_shapes(struct WorldHandle *world,
                                   const struct ColliderRequest *requests,
                                   uint32_t count,
                                   struct Box3DPreset preset,
                                   ColliderHandleRaw *out_handles,
                                   uint32_t out_capacity);

/**
 * Convenience: get the Box3D default-feel preset.
 */
struct Box3DPreset box3d_preset_default(void);

/**
 * Convenience: get the Box3D sticky-feel preset (high friction, no bounce).
 */
struct Box3DPreset box3d_preset_sticky(void);

/**
 * Convenience: get the Box3D bouncy-feel preset (low friction, high restitution).
 */
struct Box3DPreset box3d_preset_bouncy(void);

/**
 * # Safety
 *
 * The returned builder is owned by the caller and must be consumed by
 * `collider_builder_build` or freed with `collider_builder_destroy`.
 */
struct ColliderBuilderHandle *collider_builder_create_capsule(struct Capsule capsule);

/**
 * # Safety
 *
 * The returned builder is owned by the caller and must be consumed by
 * `collider_builder_build` or freed with `collider_builder_destroy`.
 */
struct ColliderBuilderHandle *collider_builder_create_ssv(struct Ssv ssv);

/**
 * # Safety
 *
 * The returned builder is owned by the caller and must be consumed by
 * `collider_builder_build` or freed with `collider_builder_destroy`.
 */
struct ColliderBuilderHandle *collider_builder_create_ellipsoid(struct Ellipsoid ellipsoid);

/**
 * # Safety
 *
 * The returned builder is owned by the caller and must be consumed by
 * `collider_builder_build` or freed with `collider_builder_destroy`.
 */
struct ColliderBuilderHandle *collider_builder_create_prism(struct Prism prism);

/**
 * # Safety
 *
 * The returned builder is owned by the caller and must be consumed by
 * `collider_builder_build` or freed with `collider_builder_destroy`.
 */
struct ColliderBuilderHandle *collider_builder_create_cylinder(struct Cylinder cylinder);

/**
 * # Safety
 *
 * The returned builder is owned by the caller and must be consumed by
 * `collider_builder_build` or freed with `collider_builder_destroy`.
 */
struct ColliderBuilderHandle *collider_builder_create_spherical_shell(struct SphericalShell shell);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_capsule_count(const struct WorldHandle *world,
                                       struct Capsule capsule,
                                       struct QueryFilterDesc filter);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_capsule_count_all(const struct WorldHandle *world, struct Capsule capsule);

/**
 * # Safety
 *
 * `world` must be a valid world handle and `out_handles` must point to
 * writable space for at least `capacity` collider handles.
 */
uint32_t query_intersect_capsule(const struct WorldHandle *world,
                                 struct Capsule capsule,
                                 struct QueryFilterDesc filter,
                                 ColliderHandleRaw *out_handles,
                                 uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle and `out_handles` must point to
 * writable space for at least `capacity` collider handles.
 */
uint32_t query_intersect_capsule_all(const struct WorldHandle *world,
                                     struct Capsule capsule,
                                     ColliderHandleRaw *out_handles,
                                     uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_ssv_count(const struct WorldHandle *world,
                                   struct Ssv ssv,
                                   struct QueryFilterDesc filter);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_ssv_count_all(const struct WorldHandle *world, struct Ssv ssv);

/**
 * # Safety
 *
 * `world` must be a valid world handle and `out_handles` must point to
 * writable space for at least `capacity` collider handles.
 */
uint32_t query_intersect_ssv(const struct WorldHandle *world,
                             struct Ssv ssv,
                             struct QueryFilterDesc filter,
                             ColliderHandleRaw *out_handles,
                             uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle and `out_handles` must point to
 * writable space for at least `capacity` collider handles.
 */
uint32_t query_intersect_ssv_all(const struct WorldHandle *world,
                                 struct Ssv ssv,
                                 ColliderHandleRaw *out_handles,
                                 uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_ellipsoid_count(const struct WorldHandle *world,
                                         struct Ellipsoid ellipsoid,
                                         struct QueryFilterDesc filter);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_ellipsoid_count_all(const struct WorldHandle *world,
                                             struct Ellipsoid ellipsoid);

/**
 * # Safety
 *
 * `world` must be a valid world handle and `out_handles` must point to
 * writable space for at least `capacity` collider handles.
 */
uint32_t query_intersect_ellipsoid(const struct WorldHandle *world,
                                   struct Ellipsoid ellipsoid,
                                   struct QueryFilterDesc filter,
                                   ColliderHandleRaw *out_handles,
                                   uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle and `out_handles` must point to
 * writable space for at least `capacity` collider handles.
 */
uint32_t query_intersect_ellipsoid_all(const struct WorldHandle *world,
                                       struct Ellipsoid ellipsoid,
                                       ColliderHandleRaw *out_handles,
                                       uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_prism_count(const struct WorldHandle *world,
                                     struct Prism prism,
                                     struct QueryFilterDesc filter);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_prism_count_all(const struct WorldHandle *world, struct Prism prism);

/**
 * # Safety
 *
 * `world` must be a valid world handle and `out_handles` must point to
 * writable space for at least `capacity` collider handles.
 */
uint32_t query_intersect_prism(const struct WorldHandle *world,
                               struct Prism prism,
                               struct QueryFilterDesc filter,
                               ColliderHandleRaw *out_handles,
                               uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle and `out_handles` must point to
 * writable space for at least `capacity` collider handles.
 */
uint32_t query_intersect_prism_all(const struct WorldHandle *world,
                                   struct Prism prism,
                                   ColliderHandleRaw *out_handles,
                                   uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_cylinder_count(const struct WorldHandle *world,
                                        struct Cylinder cylinder,
                                        struct QueryFilterDesc filter);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_cylinder_count_all(const struct WorldHandle *world,
                                            struct Cylinder cylinder);

/**
 * # Safety
 *
 * `world` must be a valid world handle and `out_handles` must point to
 * writable space for at least `capacity` collider handles.
 */
uint32_t query_intersect_cylinder(const struct WorldHandle *world,
                                  struct Cylinder cylinder,
                                  struct QueryFilterDesc filter,
                                  ColliderHandleRaw *out_handles,
                                  uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle and `out_handles` must point to
 * writable space for at least `capacity` collider handles.
 */
uint32_t query_intersect_cylinder_all(const struct WorldHandle *world,
                                      struct Cylinder cylinder,
                                      ColliderHandleRaw *out_handles,
                                      uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_spherical_shell_count(const struct WorldHandle *world,
                                               struct SphericalShell shell,
                                               struct QueryFilterDesc filter);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_spherical_shell_count_all(const struct WorldHandle *world,
                                                   struct SphericalShell shell);

/**
 * # Safety
 *
 * `world` must be a valid world handle and `out_handles` must point to
 * writable space for at least `capacity` collider handles.
 */
uint32_t query_intersect_spherical_shell(const struct WorldHandle *world,
                                         struct SphericalShell shell,
                                         struct QueryFilterDesc filter,
                                         ColliderHandleRaw *out_handles,
                                         uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle and `out_handles` must point to
 * writable space for at least `capacity` collider handles.
 */
uint32_t query_intersect_spherical_shell_all(const struct WorldHandle *world,
                                             struct SphericalShell shell,
                                             ColliderHandleRaw *out_handles,
                                             uint32_t capacity);

/**
 * Create a cloth body as a rectangular mass-spring grid.
 *
 * Returns the new `SoftBodyId` (as `u32`), or `u32::MAX` with the thread-local
 * error slot set to an `ERR_*` code on failure. The cloth integrates
 * automatically in `world_step` — no separate stepping call is needed.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null (null reports
 * `ERR_NULL_POINTER` and returns `u32::MAX`). No other pointers are
 * dereferenced; `desc` is passed by value.
 */
uint32_t soft_cloth_create(struct WorldHandle *world, struct ClothDesc desc);

/**
 * Creates a compound collider builder from a packed array of axis-aligned boxes.
 *
 * # Safety
 *
 * `box_data` must point to at least `box_count * 6` readable `f64` values,
 * each box described as min_x, min_y, min_z, max_x, max_y, max_z.
 */
struct ColliderBuilderHandle *collider_builder_create_compound_boxes(const double *box_data,
                                                                     uint32_t box_count);

/**
 * Creates a collider builder from a generic shape type and packed shape data.
 *
 * # Safety
 *
 * All parameters are passed by value; no raw pointers are dereferenced.
 * An invalid shape descriptor fails with `ERR_INVALID_ARGUMENT` and returns null.
 */
struct ColliderBuilderHandle *collider_builder_create(uint32_t shape_type, struct Vec3 shape_data);

/**
 * Creates a halfspace collider builder with the given plane normal.
 *
 * # Safety
 *
 * `normal` is passed by value; no raw pointers are dereferenced.
 * A non-finite or zero normal fails with `ERR_INVALID_ARGUMENT` and returns null.
 */
struct ColliderBuilderHandle *collider_builder_create_halfspace(struct Vec3 normal);

/**
 * Creates a collider builder from an extended shape descriptor.
 *
 * # Safety
 *
 * `shape_desc` is passed by value; no raw pointers are dereferenced.
 * An invalid shape descriptor fails with `ERR_INVALID_ARGUMENT` and returns null.
 */
struct ColliderBuilderHandle *collider_builder_create_ex(struct ShapeDesc shape_desc);

/**
 * Creates an oriented box (cuboid) collider builder from an OBB descriptor.
 *
 * # Safety
 *
 * `obb` is passed by value; no raw pointers are dereferenced.
 * A non-finite center/rotation or non-positive half extents fail with
 * `ERR_INVALID_ARGUMENT` and return null.
 */
struct ColliderBuilderHandle *collider_builder_create_obb(struct Obb obb);

/**
 * Creates a ball collider builder from a sphere descriptor.
 *
 * # Safety
 *
 * `sphere` is passed by value; no raw pointers are dereferenced.
 * A non-finite center or a non-finite/non-positive radius fails with
 * `ERR_INVALID_ARGUMENT` and returns null.
 */
struct ColliderBuilderHandle *collider_builder_create_sphere(struct Sphere sphere);

/**
 * # Safety
 *
 * `data` must point to at least `data_x * data_y` readable `f64` height values.
 */
struct ColliderBuilderHandle *collider_builder_create_heightmap(const double *data,
                                                                uint32_t data_x,
                                                                uint32_t data_y,
                                                                struct Vec3 scale);

/**
 * # Safety
 *
 * `points_xyz` must point to at least `point_count * 3` readable `f64` values.
 */
struct ColliderBuilderHandle *collider_builder_create_convex_hull(const double *points_xyz,
                                                                  uint32_t point_count);

/**
 * # Safety
 *
 * `points_xyz` must point to at least `point_count * 3` readable `f64` values.
 */
struct ColliderBuilderHandle *collider_builder_create_point_cloud_bounds(const double *points_xyz,
                                                                         uint32_t point_count);

/**
 * Creates a collider builder covering the union of two AABBs.
 *
 * # Safety
 *
 * `first` and `second` are passed by value; no raw pointers are dereferenced.
 * An invalid AABB (non-finite or `mins > maxs`) fails with
 * `ERR_INVALID_ARGUMENT` and returns null.
 */
struct ColliderBuilderHandle *collider_builder_create_double_bv(struct AabbDesc first,
                                                                struct AabbDesc second);

/**
 * Creates a convex-hull collider builder from a skewed box (center + 3 axis vectors).
 *
 * # Safety
 *
 * All parameters are passed by value; no raw pointers are dereferenced.
 * Non-finite vectors or near-zero-length axes fail with `ERR_INVALID_ARGUMENT`
 * and return null.
 */
struct ColliderBuilderHandle *collider_builder_create_skewed_obb(struct Vec3 center,
                                                                 struct Vec3 axis_x,
                                                                 struct Vec3 axis_y,
                                                                 struct Vec3 axis_z);

/**
 * # Safety
 *
 * `points_xyz` must point to at least `point_count * 3` readable `f64` values.
 */
struct ColliderBuilderHandle *collider_builder_create_discrete_obb(const double *points_xyz,
                                                                   uint32_t point_count,
                                                                   uint32_t axis);

/**
 * # Safety
 *
 * `points_xyz` must point to at least `point_count * 3` readable `f64` values.
 */
struct ColliderBuilderHandle *collider_builder_create_fused_collapsing_bounds(const double *points_xyz,
                                                                              uint32_t point_count,
                                                                              double padding);

/**
 * # Safety
 *
 * `vertices_xyz` must point to at least `vertex_count * 3` readable `f64`
 * values and `edges` to at least `edge_count * 2` readable `u32` indices.
 */
struct ColliderBuilderHandle *collider_builder_create_edge_bvh(const double *vertices_xyz,
                                                               uint32_t vertex_count,
                                                               const uint32_t *edges,
                                                               uint32_t edge_count,
                                                               double radius);

/**
 * # Safety
 *
 * `spheres_xyzw` must point to at least `sphere_count * 4` readable `f64`
 * values (center xyz + radius per sphere).
 */
struct ColliderBuilderHandle *collider_builder_create_medial_spheres(const double *spheres_xyzw,
                                                                     uint32_t sphere_count);

/**
 * # Safety
 *
 * `builder` must be a pointer returned by a `collider_builder_create_*`
 * function. It is consumed by this call and must not be used afterwards. A
 * builder that was already built or destroyed is rejected with
 * `ERR_INVALID_ARGUMENT` and null is returned.
 *
 * The returned handle is owned by the caller and must be released exactly once
 * with `collider_destroy_raw` or consumed exactly once by
 * `world_insert_collider` / `world_insert_collider_with_parent`; a second use
 * of the same pointer is rejected with `ERR_INVALID_ARGUMENT`.
 */
struct ColliderMemHandle *collider_builder_build(struct ColliderBuilderHandle *builder);

/**
 * # Safety
 *
 * `builder` must be a pointer returned by a `collider_builder_create_*`
 * function that has not been consumed by `collider_builder_build`. A builder
 * that was already built or destroyed is rejected with
 * `ERR_INVALID_ARGUMENT` and left untouched.
 */
void collider_builder_destroy(struct ColliderBuilderHandle *builder);

/**
 * # Safety
 *
 * `collider` must be a pointer returned by `collider_builder_build` or
 * `world_copy_collider` that has not already been destroyed (or null, which is
 * a no-op). A handle that was already inserted or destroyed is rejected with
 * `ERR_INVALID_ARGUMENT` and left untouched.
 */
void collider_destroy_raw(struct ColliderMemHandle *collider);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by a `collider_builder_create_*`
 * function and not yet consumed or destroyed.
 */
void collider_builder_set_translation(struct ColliderBuilderHandle *builder,
                                      struct Vec3 translation);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by a `collider_builder_create_*`
 * function and not yet consumed or destroyed.
 */
void collider_builder_set_rotation(struct ColliderBuilderHandle *builder,
                                   struct Vec3 rotation_axis_angle);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by a `collider_builder_create_*`
 * function and not yet consumed or destroyed.
 */
void collider_builder_set_pose(struct ColliderBuilderHandle *builder,
                               struct Vec3 translation,
                               struct Quat rotation);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by a `collider_builder_create_*`
 * function and not yet consumed or destroyed.
 */
void collider_builder_set_sensor(struct ColliderBuilderHandle *builder, struct Bool sensor);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by a `collider_builder_create_*`
 * function and not yet consumed or destroyed.
 */
void collider_builder_set_friction(struct ColliderBuilderHandle *builder, double friction);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by a `collider_builder_create_*`
 * function and not yet consumed or destroyed.
 */
void collider_builder_set_restitution(struct ColliderBuilderHandle *builder, double restitution);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by a `collider_builder_create_*`
 * function and not yet consumed or destroyed.
 */
void collider_builder_set_contact_skin(struct ColliderBuilderHandle *builder, double skin);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by a `collider_builder_create_*`
 * function and not yet consumed or destroyed.
 */
void collider_builder_set_density(struct ColliderBuilderHandle *builder, double density);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by a `collider_builder_create_*`
 * function and not yet consumed or destroyed.
 */
void collider_builder_set_collision_groups(struct ColliderBuilderHandle *builder,
                                           struct InteractionGroupsDesc groups);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by a `collider_builder_create_*`
 * function and not yet consumed or destroyed.
 */
void collider_builder_set_solver_groups(struct ColliderBuilderHandle *builder,
                                        struct InteractionGroupsDesc groups);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by a `collider_builder_create_*`
 * function and not yet consumed or destroyed.
 */
void collider_builder_set_active_events(struct ColliderBuilderHandle *builder,
                                        uint32_t active_events_bits);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by a `collider_builder_create_*`
 * function and not yet consumed or destroyed.
 */
void collider_builder_set_active_hooks(struct ColliderBuilderHandle *builder,
                                       uint32_t active_hooks_bits);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by a `collider_builder_create_*`
 * function and not yet consumed or destroyed.
 */
void collider_builder_set_contact_force_event_threshold(struct ColliderBuilderHandle *builder,
                                                        double threshold);

/**
 * Insert a collider that has no parent body (world or static geometry).
 *
 * A collider inserted here is never carried by a rigid body: it stays where it
 * was built and does not move with any body. To attach a collider to a body,
 * use [`world_insert_collider_with_parent`] instead.
 *
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create`. `memory_handle`
 * must be a pointer returned by `collider_builder_build` or
 * `world_copy_collider`; it is consumed by this call. A handle that was already
 * inserted or destroyed is rejected with `ERR_INVALID_ARGUMENT` and 0 is
 * returned.
 */
ColliderHandleRaw world_insert_collider(struct WorldHandle *world,
                                        struct ColliderMemHandle *memory_handle);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create`. `memory_handle`
 * must be a pointer returned by `collider_builder_build` or
 * `world_copy_collider`; it is consumed by this call. A handle that was already
 * inserted or destroyed is rejected with `ERR_INVALID_ARGUMENT` and 0 is
 * returned.
 */
ColliderHandleRaw world_insert_collider_with_parent(struct WorldHandle *world,
                                                    struct ColliderMemHandle *memory_handle,
                                                    RigidBodyHandleRaw parent);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
struct Bool world_remove_collider(struct WorldHandle *world,
                                  ColliderHandleRaw handle,
                                  struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet
 * destroyed. The returned handle is owned by the caller and must be released
 * exactly once with `collider_destroy_raw` or consumed exactly once by
 * `world_insert_collider*`.
 */
struct ColliderMemHandle *world_copy_collider(struct WorldHandle *world, ColliderHandleRaw handle);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
uint8_t world_remove_collider_flag(struct WorldHandle *world,
                                   ColliderHandleRaw handle,
                                   struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
struct Vec3 collider_get_translation(const struct WorldHandle *world, ColliderHandleRaw handle);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
uintptr_t collider_get_shape_count(const struct WorldHandle *world, ColliderHandleRaw handle);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create`; `out_translation`
 * must point to a writable `Vec3`.
 */
void collider_get_translation_out(const struct WorldHandle *world,
                                  ColliderHandleRaw handle,
                                  struct Vec3 *out_translation);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
struct Quat collider_get_rotation(const struct WorldHandle *world, ColliderHandleRaw handle);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create`; `out_rotation`
 * must point to a writable `Quat`.
 */
void collider_get_rotation_out(const struct WorldHandle *world,
                               ColliderHandleRaw handle,
                               struct Quat *out_rotation);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
struct Bool collider_set_pose(struct WorldHandle *world,
                              ColliderHandleRaw handle,
                              struct Vec3 translation,
                              struct Quat rotation);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
struct Bool collider_set_translation(struct WorldHandle *world,
                                     ColliderHandleRaw handle,
                                     struct Vec3 translation);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
struct Bool collider_set_rotation(struct WorldHandle *world,
                                  ColliderHandleRaw handle,
                                  struct Quat rotation);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
uint8_t collider_set_pose_flag(struct WorldHandle *world,
                               ColliderHandleRaw handle,
                               struct Vec3 translation,
                               struct Quat rotation);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
struct Bool collider_set_sensor(struct WorldHandle *world,
                                ColliderHandleRaw handle,
                                struct Bool sensor);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
uint8_t collider_set_sensor_flag(struct WorldHandle *world,
                                 ColliderHandleRaw handle,
                                 struct Bool sensor);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
struct Bool collider_set_friction(struct WorldHandle *world,
                                  ColliderHandleRaw handle,
                                  double friction);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
uint8_t collider_set_friction_flag(struct WorldHandle *world,
                                   ColliderHandleRaw handle,
                                   double friction);

/**
 * Set the rolling-resistance coefficient of a collider.
 *
 * Rolling resistance opposes *rolling* —rotation about an axis lying in the
 * contact tangent plane —not sliding. Coulomb friction already stops slipping;
 * a ball that rolls without slipping has zero slip velocity, so without this
 * coefficient it rolls forever. Typical values: ~0.001 steel-on-steel,
 * ~0.01-0.03 tire-on-asphalt. `0.0` disables the constraint (default), which
 * keeps the solver on its pre-existing path.
 *
 * The resisting torque per step is bounded by `μ_r · N · r_eff`, where `N` is
 * the accumulated normal impulse of the contact manifold.
 *
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
struct Bool collider_set_rolling_resistance(struct WorldHandle *world,
                                            ColliderHandleRaw handle,
                                            double coefficient);

/**
 * `u8`-returning variant of `collider_set_rolling_resistance`.
 *
 * # Safety
 *
 * Same contract as `collider_set_rolling_resistance`.
 */
uint8_t collider_set_rolling_resistance_flag(struct WorldHandle *world,
                                             ColliderHandleRaw handle,
                                             double coefficient);

/**
 * Read the rolling-resistance coefficient of a collider.
 *
 * Returns `0.0` for an unknown collider or a null world, and sets
 * `ERR_NOT_FOUND` / `ERR_NULL_POINTER` accordingly.
 *
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
double collider_get_rolling_resistance(const struct WorldHandle *world, ColliderHandleRaw handle);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
struct Bool collider_set_restitution(struct WorldHandle *world,
                                     ColliderHandleRaw handle,
                                     double restitution);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
struct Bool collider_set_friction_combine_rule(struct WorldHandle *world,
                                               ColliderHandleRaw handle,
                                               uint32_t rule);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
struct Bool collider_set_restitution_combine_rule(struct WorldHandle *world,
                                                  ColliderHandleRaw handle,
                                                  uint32_t rule);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
uint8_t collider_set_restitution_flag(struct WorldHandle *world,
                                      ColliderHandleRaw handle,
                                      double restitution);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
struct Bool collider_set_collision_groups(struct WorldHandle *world,
                                          ColliderHandleRaw handle,
                                          struct InteractionGroupsDesc groups);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
uint8_t collider_set_collision_groups_flag(struct WorldHandle *world,
                                           ColliderHandleRaw handle,
                                           struct InteractionGroupsDesc groups);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
struct Bool collider_set_solver_groups(struct WorldHandle *world,
                                       ColliderHandleRaw handle,
                                       struct InteractionGroupsDesc groups);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
uint8_t collider_set_solver_groups_flag(struct WorldHandle *world,
                                        ColliderHandleRaw handle,
                                        struct InteractionGroupsDesc groups);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
struct Bool collider_set_active_events(struct WorldHandle *world,
                                       ColliderHandleRaw handle,
                                       uint32_t active_events_bits);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
uint8_t collider_set_active_events_flag(struct WorldHandle *world,
                                        ColliderHandleRaw handle,
                                        uint32_t active_events_bits);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
struct Bool collider_set_active_hooks(struct WorldHandle *world,
                                      ColliderHandleRaw handle,
                                      uint32_t active_hooks_bits);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
uint8_t collider_set_active_hooks_flag(struct WorldHandle *world,
                                       ColliderHandleRaw handle,
                                       uint32_t active_hooks_bits);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
struct Bool collider_set_contact_force_event_threshold(struct WorldHandle *world,
                                                       ColliderHandleRaw handle,
                                                       double threshold);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
uint8_t collider_set_contact_force_event_threshold_flag(struct WorldHandle *world,
                                                        ColliderHandleRaw handle,
                                                        double threshold);

/**
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
double collider_get_density(const struct WorldHandle *world, ColliderHandleRaw handle);

/**
 * Number of collider properties allocated so far.
 *
 * Only ever grows; an allocated number is never reused.
 */
uint32_t collider_param_abi_version(void);

/**
 * Generic collider scalar-property write channel.
 *
 * Semantics match `soft_body_set_param` (the same three rules):
 *
 * 1. **Failure means "unchanged"** — if any validation step fails, the collider
 *    state stays completely unchanged.
 * 2. **An unknown `param` returns `ERR_INVALID_ARGUMENT`**, with no silent
 *    treatment as 0.
 * 3. The property name and value range of each `param` are the ones documented
 *    on the matching `COLLIDER_PARAM_*` constant above.
 *
 * # Returns
 * `Bool::TRUE` on success; world null → `ERR_NULL_POINTER`; invalid collider handle
 * → `ERR_NOT_FOUND`; `param` unallocated or its value out of range →
 * `ERR_INVALID_ARGUMENT`.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool collider_set_param(struct WorldHandle *world,
                               ColliderHandleRaw handle,
                               uint32_t param,
                               double value);

/**
 * The `u8`-returning variant; semantics as in [`collider_set_param`].
 *
 * Among the dedicated entry points, 8 each have their own `_flag` variant
 * (`collider_set_friction_flag` and friends). The channel provides one uniform
 * wrapper instead of repeating it 8 times — exactly what the convergence is meant
 * to remove.
 *
 * # Safety
 * Same as [`collider_set_param`].
 */
uint8_t collider_set_param_flag(struct WorldHandle *world,
                                ColliderHandleRaw handle,
                                uint32_t param,
                                double value);

/**
 * Number of vector properties allocated so far.
 */
uint32_t collider_vec3_param_abi_version(void);

/**
 * Number of quaternion properties allocated so far.
 */
uint32_t collider_quat_param_abi_version(void);

/**
 * Number of "2×u32 compound payload" properties allocated so far.
 */
uint32_t collider_u32x2_param_abi_version(void);

/**
 * Vector-property write channel (`Vec3` payload).
 *
 * # Returns
 * `Bool::TRUE` on success; world null → `ERR_NULL_POINTER`; invalid handle →
 * `ERR_NOT_FOUND`; `param` unallocated or a component non-finite →
 * `ERR_INVALID_ARGUMENT`.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool collider_set_vec3_param(struct WorldHandle *world,
                                    ColliderHandleRaw handle,
                                    uint32_t param,
                                    double x,
                                    double y,
                                    double z);

/**
 * Quaternion-property write channel (`Quat` payload).
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool collider_set_quat_param(struct WorldHandle *world,
                                    ColliderHandleRaw handle,
                                    uint32_t param,
                                    double x,
                                    double y,
                                    double z,
                                    double w);

/**
 * Compound-payload write channel (fixed 2 `u32`s, e.g. `InteractionGroupsDesc`).
 *
 * **This is the limit of the design**: the channel signature hard-codes 2 `u32`s. A
 * compound property of a different payload width (3 fields, mixed types) cannot
 * reuse this channel and must open another one. So compound-payload convergence is
 * "width-level", unlike scalars, which are "shape-level".
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool collider_set_u32x2_param(struct WorldHandle *world,
                                     ColliderHandleRaw handle,
                                     uint32_t param,
                                     uint32_t a,
                                     uint32_t b);

/**
 * Query a pair of live packed collider handles after a completed solver step.
 *
 * This is intentionally pair-filtered: the caller identifies one foot and
 * one external ground collider; no other static surfaces or self-contacts are
 * mixed in. Zero contacts yield a valid, all-zero report. `step_index==0`
 * means no physics step has yet completed and is rejected.
 *
 * # Safety
 * `world` must be a live `world_create` pointer, `out_report` must be an
 * aligned writable `ContactPairImpulseReport`. No concurrent `world_step`,
 * body mutation or contact-query operation on the same world is allowed.
 */
struct Bool world_get_contact_pair_impulses(const struct WorldHandle *world,
                                            ColliderHandleRaw collider,
                                            ColliderHandleRaw ground,
                                            struct ContactPairImpulseReport *out_report);

/**
 * Creates a world with a default collider policy (0=None, 1=Simple, 2=Compound, 3=Adaptive).
 * Invalid mode returns null. Gravity follows `world_create` semantics: a
 * non-finite component is rejected with `ERR_INVALID_ARGUMENT` and null is
 * returned.
 */
struct WorldHandle *world_create_with_collision_mode(struct Vec3 gravity, uint32_t mode);

/**
 * Changes the default policy for future default insertions only.
 * # Safety
 * `world` must be live and exclusively accessible, including relative to step.
 */
struct Bool world_set_default_collision_mode(struct WorldHandle *world, uint32_t mode);

/**
 * Returns the policy or `u32::MAX` on error.
 * # Safety
 * `world` must be live, with no concurrent mutation.
 */
uint32_t world_get_default_collision_mode(const struct WorldHandle *world);

/**
 * Inserts a collider selected by the world's default policy. Builders are
 * borrowed, not consumed, and can be reused. None mode returns 0 with ERR_OK;
 * errors return 0 with a nonzero last error. Only the selected builder is read.
 * Compound mode requires a compound shape; Simple rejects compound shapes.
 * Repeated calls add colliders; existing colliders are never removed/replaced.
 * # Safety
 * `world` must be live and exclusively accessible. The selected builder must
 * be live, aligned, and not concurrently mutated; unused builders may be null.
 */
ColliderHandleRaw world_insert_default_collider(struct WorldHandle *world,
                                                RigidBodyHandleRaw body,
                                                const struct ColliderBuilderHandle *simple_builder,
                                                const struct ColliderBuilderHandle *compound_builder);

/**
 * Insert a dynamic rigid body built from a list of cuboids.
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer; `cuboids` must point to at
 * least 6×cuboid_count readable f64s (center xyz + half-extents xyz per
 * cuboid).
 */
RigidBodyHandleRaw world_insert_dynamic_cuboids(struct WorldHandle *world,
                                                struct Vec3 translation,
                                                struct Quat rotation,
                                                struct Vec3 linvel,
                                                const double *cuboids,
                                                uint32_t cuboid_count,
                                                double density,
                                                double friction,
                                                double restitution,
                                                struct InteractionGroupsDesc collision_groups,
                                                struct InteractionGroupsDesc solver_groups);

/**
 * Insert a fixed rigid body with a trimesh collider.
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer; `vertices_xyz` must point to
 * at least `vertex_xyz_len` readable f64s and `indices` to at least
 * `index_len` readable u32s.
 */
RigidBodyHandleRaw world_insert_static_trimesh(struct WorldHandle *world,
                                               const double *vertices_xyz,
                                               uint32_t vertex_xyz_len,
                                               const uint32_t *indices,
                                               uint32_t index_len,
                                               double friction,
                                               double restitution);

/**
 * Count the rigid bodies intersecting an AABB.
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer.
 */
uint32_t query_intersect_aabb_rigid_body_count(const struct WorldHandle *world,
                                               struct AabbDesc aabb,
                                               struct QueryFilterDesc filter);

/**
 * Collect the rigid body handles intersecting an AABB.
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer; `out_handles` must be valid
 * for `capacity` `RigidBodyHandleRaw` writes.
 */
uint32_t query_intersect_aabb_rigid_bodies(const struct WorldHandle *world,
                                           struct AabbDesc aabb,
                                           struct QueryFilterDesc filter,
                                           RigidBodyHandleRaw *out_handles,
                                           uint32_t capacity);

/**
 * Create a character body in `world` from a collider shape and an initial
 * translation. Returns a stable id, or `u32::MAX` on bad arguments. The character
 * is a `KinematicPositionBased` rigid body so its position is driven externally
 * by [`character_body_move`]. A world collider is inserted and parented to the
 * body so the character participates in the dynamic world (it can push other
 * bodies during `world_step`); that collider is excluded from the controller's
 * own shape-cast via a `QueryFilter`, so the character never catches itself.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
uint32_t character_body_create(struct WorldHandle *world,
                               struct ShapeDesc shape,
                               struct Vec3 translation);

/**
 * Change a character body's collision shape after creation. The new shape is
 * used by subsequent `character_body_move` calls (the controller shape-casts the
 * shape directly) and is applied to the world collider in place (so the character
 * keeps pushing other bodies with the new hitbox). Useful for Minecraft style
 * avatars that change hitbox (e.g. sneaking shrinks the box).
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`; `shape` must be a
 * valid [`ShapeDesc`] (finite params).
 */
struct Bool character_body_set_shape(struct WorldHandle *world,
                                     uint32_t id,
                                     struct ShapeDesc shape);

/**
 * Advance the character by `desired` (a desired translation for this step). The
 * controller resolves collisions/slopes/steps and the result is written back to
 * the kinematic body. Returns the effective movement (resolved translation,
 * `grounded`, `is_sliding_down_slope`).
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct EffectiveCharacterMovement character_body_move(struct WorldHandle *world,
                                                      uint32_t id,
                                                      struct Vec3 desired,
                                                      double dt);

/**
 * Set the character's up vector (used for slope/ground semantics). Defaults to
 * world +Y. Mirrors `KinematicCharacterController::setUp`.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool character_body_set_up(struct WorldHandle *world, uint32_t id, struct Vec3 up);

/**
 * Set the character controller's skin/offset (absolute, in metres).
 */
struct Bool character_body_set_offset_absolute(struct WorldHandle *world,
                                               uint32_t id,
                                               double offset);

/**
 * Set the character controller's skin/offset (relative, as a fraction of the
 * shape's dimensions).
 */
struct Bool character_body_set_offset_relative(struct WorldHandle *world,
                                               uint32_t id,
                                               double offset);

/**
 * Enable / disable auto-stepping so the character can climb block-sized ledges
 * (e.g. a 1-metre Minecraft step). `max_height` and `min_width` are absolute
 * metres; `include_dynamic_bodies` lets the step ride on moving platforms.
 */
struct Bool character_body_set_autostep(struct WorldHandle *world,
                                        uint32_t id,
                                        struct Bool enabled,
                                        double max_height,
                                        double min_width,
                                        struct Bool include_dynamic_bodies);

/**
 * Enable / disable snap-to-ground so the character sticks to block surfaces
 * instead of floating a hair above them after a step.
 */
struct Bool character_body_set_snap_to_ground(struct WorldHandle *world,
                                              uint32_t id,
                                              struct Bool enabled,
                                              double distance);

/**
 * Set the slope-climb / slope-slide angles (radians). Tune these so the
 * character climbs gentle block ramps but slides down steep ones.
 */
struct Bool character_body_set_slope_angles(struct WorldHandle *world,
                                            uint32_t id,
                                            double max_climb_angle,
                                            double min_slide_angle);

/**
 * Enable / disable sliding along walls/floors when the character is blocked.
 * `slide = true` gives the smooth Minecraft-style "glide along a wall" feel;
 * `slide = false` makes the character stop dead on contact.
 */
struct Bool character_body_set_slide(struct WorldHandle *world, uint32_t id, struct Bool slide);

/**
 * Whether the character was on the ground during the last `character_body_move`.
 * Essential for Minecraft-style jump logic (only jump when grounded).
 */
struct Bool character_body_is_grounded(const struct WorldHandle *world, uint32_t id);

/**
 * Whether the character was sliding down a slope during the last
 * `character_body_move`. Useful for Minecraft-style ice/slide behaviour.
 */
struct Bool character_body_is_sliding_down_slope(const struct WorldHandle *world, uint32_t id);

/**
 * Reliable "is the character standing on something" check for Minecraft-style
 * jump logic. This fork's `is_grounded` classifies a capsule resting on a flat
 * floor as `sliding_down_slope` (see `is_grounded_at_contact_manifold`'s normal
 * convention), so it alone is NOT a good jump gate. This helper ORs `grounded`
 * with `is_sliding_down_slope` and additionally excludes the case where the
 * character is moving strongly upward (i.e. already jumping), giving a stable
 * on-ground signal the caller can gate jumps on.
 */
struct Bool character_body_is_on_ground(const struct WorldHandle *world, uint32_t id);

/**
 * Number of collisions captured by the most recent `character_body_move`. Use
 * this with [`character_body_get_collision`] to inspect what the character hit
 * (e.g. to apply custom push forces or build a contact-reporting system).
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
uint32_t character_body_collision_count(const struct WorldHandle *world, uint32_t id);

/**
 * Read the `index`-th collision captured by the most recent `character_body_move`.
 * Returns a default (all-zero) collision if `index` is out of range.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct CharacterCollision character_body_get_collision(const struct WorldHandle *world,
                                                       uint32_t id,
                                                       uint32_t index);

/**
 * Apply the impulses accumulated from the latest `character_body_move` to the
 * dynamic bodies the character is touching. This is how a kinematic character
 * "pushes" crates/other rigid bodies. For each captured collision that was
 * actually blocked (non-zero `translation_remaining`) against a dynamic body, we
 * apply an impulse of `character_mass * remaining / dt` along the blocked
 * direction i.e. the momentum the character wanted to carry into the body.
 * Rapier's own `solve_character_collision_impulses` only separates bodies, so the
 * forward push is implemented here, with no fork changes. Call this after each
 * move that reported contacts.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool character_body_solve_impulses(struct WorldHandle *world,
                                          uint32_t id,
                                          double dt,
                                          double character_mass);

/**
 * Enable or disable transferring the character's intended momentum to the dynamic
 * bodies it is blocked against (default: enabled). When disabled, the character
 * still resolves against static geometry but does not shove dynamic bodies — it
 * "ghosts" through them. No fork changes.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool character_body_set_apply_impulses_to_dynamic_bodies(struct WorldHandle *world,
                                                                uint32_t id,
                                                                struct Bool enabled);

/**
 * Like [`character_body_move`] but additionally samples the world's registered
 * terrain gravity (polyhedron / DEM / lunar-mascon) at the character's current
 * position and folds the resulting free-fall displacement (`½·a·dt²`) into the
 * desired translation, so the character falls toward and stands on an irregular
 * small-body surface instead of floating. When no terrain-gravity law is
 * registered this is identical to `character_body_move`.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct EffectiveCharacterMovement character_body_move_with_terrain(struct WorldHandle *world,
                                                                   uint32_t id,
                                                                   struct Vec3 desired,
                                                                   double dt);

/**
 * Destroy a character body, removing its rigid body, collider and controller
 * state. Returns `Bool::TRUE` on success.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool character_body_destroy(struct WorldHandle *world, uint32_t id);

/**
 * Read the character body's current world-space translation (the kinematic body
 * pose driven by [`character_body_move`]). Writes into `out` when non-null.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`; `out` may be null.
 */
struct Bool character_body_get_translation(const struct WorldHandle *world,
                                           uint32_t id,
                                           struct Vec3 *out);

/**
 * Creates a DC-motor circuit attached to an existing rigid body.
 *
 * Returns a stable circuit id, or `u32::MAX` on an invalid body/parameter.
 */
uint32_t motor_circuit_create(struct WorldHandle *world,
                              RigidBodyHandleRaw body,
                              double voltage,
                              double resistance,
                              double inductance,
                              double back_emf_constant,
                              double torque_constant,
                              double initial_current,
                              struct Vec3 axis);

/**
 * Sets the gearbox ratio and efficiency.
 */
struct Bool motor_circuit_set_gearbox(struct WorldHandle *world,
                                      uint32_t id,
                                      double ratio,
                                      double efficiency);

/**
 * Sets the winding thermal model and resets the winding to ambient.
 */
struct Bool motor_circuit_set_thermal(struct WorldHandle *world,
                                      uint32_t id,
                                      double ambient_temperature,
                                      double thermal_resistance,
                                      double thermal_capacity,
                                      double max_temperature);

/**
 * Attaches a DC-link capacitor charged through `source_resistance`.
 */
struct Bool motor_circuit_set_bus(struct WorldHandle *world,
                                  uint32_t id,
                                  double capacitance,
                                  double source_resistance,
                                  double initial_voltage);

/**
 * Replaces the ideal voltage source with a battery and state of charge.
 */
struct Bool motor_circuit_set_battery(struct WorldHandle *world,
                                      uint32_t id,
                                      double open_circuit_voltage,
                                      double internal_resistance,
                                      double capacity_ah,
                                      double state_of_charge);

/**
 * Advances one motor circuit and applies its torque to the coupled body.
 */
struct Bool motor_circuit_step(struct WorldHandle *world, uint32_t id, double delta_time);

/**
 * Returns the armature current, or NaN when the circuit does not exist.
 */
double motor_circuit_current(struct WorldHandle *world, uint32_t id);

/**
 * Returns the winding temperature, or NaN when the circuit does not exist.
 */
double motor_circuit_temperature(struct WorldHandle *world, uint32_t id);

/**
 * Destroys a motor circuit; the rigid body itself is not removed.
 */
struct Bool motor_circuit_destroy(struct WorldHandle *world, uint32_t id);

/**
 * Creates a new character controller and returns an opaque handle to it.
 *
 * # Safety
 *
 * The returned pointer is owned by Rust and must be passed to
 * `character_controller_destroy` exactly once. Returns null on internal
 * failure (see `last_error_code`).
 */
struct CharacterControllerHandle *character_controller_create(void);

/**
 * # Safety
 *
 * `controller` must be a pointer returned by `character_controller_create` (or null,
 * which is a no-op). Ownership is transferred to Rust and the pointer must not be
 * used after this call.
 */
void character_controller_destroy(struct CharacterControllerHandle *controller);

/**
 * # Safety
 *
 * `controller` must be a valid pointer returned by `character_controller_create`
 * and must remain alive for the duration of the call.
 */
void character_controller_set_up(struct CharacterControllerHandle *controller, struct Vec3 up);

/**
 * # Safety
 *
 * `controller` must be a valid pointer returned by `character_controller_create`
 * and must remain alive for the duration of the call.
 */
void character_controller_set_offset_absolute(struct CharacterControllerHandle *controller,
                                              double offset);

/**
 * # Safety
 *
 * `controller` must be a valid pointer returned by `character_controller_create`
 * and must remain alive for the duration of the call.
 */
void character_controller_set_offset_relative(struct CharacterControllerHandle *controller,
                                              double offset);

/**
 * # Safety
 *
 * `controller` must be a valid pointer returned by `character_controller_create`
 * and must remain alive for the duration of the call.
 */
void character_controller_set_slide(struct CharacterControllerHandle *controller,
                                    struct Bool slide);

/**
 * # Safety
 *
 * `controller` must be a valid pointer returned by `character_controller_create`
 * and must remain alive for the duration of the call.
 */
void character_controller_set_autostep(struct CharacterControllerHandle *controller,
                                       struct Bool enabled,
                                       double max_height,
                                       double min_width,
                                       struct Bool include_dynamic_bodies);

/**
 * # Safety
 *
 * `controller` must be a valid pointer returned by `character_controller_create`
 * and must remain alive for the duration of the call.
 */
void character_controller_set_snap_to_ground(struct CharacterControllerHandle *controller,
                                             struct Bool enabled,
                                             double distance);

/**
 * # Safety
 *
 * `controller` must be a valid pointer returned by `character_controller_create`
 * and must remain alive for the duration of the call.
 */
void character_controller_set_slope_angles(struct CharacterControllerHandle *controller,
                                           double max_climb_angle,
                                           double min_slide_angle);

/**
 * Read back the controller's up vector.
 *
 * Writes three `f64`s (`x`, `y`, `z`) into `out` and returns `ERR_OK`, or
 * returns a non-zero code without touching the buffer (null world, controller
 * or `out`).
 *
 * # Safety
 *
 * `out` must point to a writable `Vec3`; `world` / `controller` must be null or
 * live handles (see the module's read-back note).
 */
uint32_t character_controller_get_up(const struct WorldHandle *world,
                                     const struct CharacterControllerHandle *controller,
                                     struct Vec3 *out);

/**
 * Read back the controller's offset distance.
 *
 * Writes the stored number (`f64`) — see
 * [`character_controller_get_offset_kind`] for whether it is an absolute
 * distance or a fraction of the character shape — and returns `ERR_OK`, or a
 * non-zero code without touching the buffer.
 *
 * # Safety
 *
 * `out` must point to one writable `f64`; `world` / `controller` must be null
 * or live handles.
 */
uint32_t character_controller_get_offset(const struct WorldHandle *world,
                                         const struct CharacterControllerHandle *controller,
                                         double *out);

/**
 * Read back whether the offset read by `character_controller_get_offset` is
 * absolute or relative.
 *
 * Returns `0` for `CharacterLength::Absolute` and `1` for
 * `CharacterLength::Relative`. On failure `0` is returned and the error slot
 * holds the code (`last_error_code`), which is what distinguishes a rejected
 * call from an absolute offset; the null-world, null-controller and stale-world
 * cases are all reported that way.
 *
 * # Safety
 *
 * `world` / `controller` must be null or live handles.
 */
uint8_t character_controller_get_offset_kind(const struct WorldHandle *world,
                                             const struct CharacterControllerHandle *controller);

/**
 * Read back whether the character slides along walls.
 *
 * Returns `1` when enabled and `0` when disabled. On failure `0` is returned
 * and the error slot holds the code.
 *
 * # Safety
 *
 * `world` / `controller` must be null or live handles.
 */
uint8_t character_controller_get_slide(const struct WorldHandle *world,
                                       const struct CharacterControllerHandle *controller);

/**
 * Read back the autostep geometry.
 *
 * Writes two `f64`s into `out`: `out[0]` is `max_height`, `out[1]` is
 * `min_width`, both as stored (absolute metres or a shape fraction — the
 * controller keeps only the number, as the setter takes only a number). When
 * autostep is disabled both slots are written as `0.0`; whether it is enabled,
 * and whether it also steps over dynamic bodies, is reported by
 * [`character_controller_get_flags`]. Returns `ERR_OK`, or a non-zero code
 * without touching the buffer.
 *
 * # Safety
 *
 * `out` must point to two writable `f64`s; `world` / `controller` must be null
 * or live handles.
 */
uint32_t character_controller_get_autostep(const struct WorldHandle *world,
                                           const struct CharacterControllerHandle *controller,
                                           double *out);

/**
 * Read back the snap-to-ground setting.
 *
 * Writes two `f64`s into `out`: `out[0]` is the stored distance and `out[1]` is
 * reserved and always written as `0.0` — this controller has no snap angle
 * (the setter takes only a distance), and whether snapping is enabled is
 * reported by [`character_controller_get_flags`]. When snapping is disabled
 * both slots are `0.0`. Returns `ERR_OK`, or a non-zero code without touching
 * the buffer.
 *
 * # Safety
 *
 * `out` must point to two writable `f64`s; `world` / `controller` must be null
 * or live handles.
 */
uint32_t character_controller_get_snap_to_ground(const struct WorldHandle *world,
                                                 const struct CharacterControllerHandle *controller,
                                                 double *out);

/**
 * Read back the slope angles, in radians.
 *
 * Writes two `f64`s into `out`: `out[0]` is `max_slope_climb_angle`,
 * `out[1]` is `min_slope_slide_angle`. Returns `ERR_OK`, or a non-zero code
 * without touching the buffer.
 *
 * # Safety
 *
 * `out` must point to two writable `f64`s; `world` / `controller` must be null
 * or live handles.
 */
uint32_t character_controller_get_slope_angles(const struct WorldHandle *world,
                                               const struct CharacterControllerHandle *controller,
                                               double *out);

/**
 * Read back the boolean settings as a bit mask.
 *
 * Bit layout (`1` = enabled, `0` = disabled):
 *
 * * `0x01` — `slide`;
 * * `0x02` — `autostep` is enabled;
 * * `0x04` — the enabled `autostep` also steps over dynamic bodies (`0` while
 *   autostep is disabled);
 * * `0x08` — `snap_to_ground` is enabled.
 *
 * This is the companion the numeric getters do not cover: `autostep` and
 * `snap_to_ground` are optional in the controller, and their two-slot read-backs
 * carry only the numbers. On failure `0` is returned and the error slot holds
 * the code.
 *
 * # Safety
 *
 * `world` / `controller` must be null or live handles.
 */
uint8_t character_controller_get_flags(const struct WorldHandle *world,
                                       const struct CharacterControllerHandle *controller);

/**
 * # Safety
 *
 * `world` must be a valid world pointer and `controller` a valid pointer returned by
 * `character_controller_create`; both must remain alive for the duration of the call.
 */
struct EffectiveCharacterMovement character_controller_move_shape(const struct WorldHandle *world,
                                                                  struct CharacterControllerHandle *controller,
                                                                  double dt,
                                                                  struct ShapeDesc shape_desc,
                                                                  struct Vec3 translation,
                                                                  struct Quat rotation,
                                                                  struct Vec3 desired_translation);

/**
 * # Safety
 *
 * `controller` must be a valid pointer returned by `character_controller_create`
 * and must remain alive for the duration of the call.
 */
uint32_t character_controller_collision_count(const struct CharacterControllerHandle *controller);

/**
 * # Safety
 *
 * `controller` must be a valid pointer returned by `character_controller_create`
 * and must remain alive for the duration of the call.
 */
struct CharacterCollision character_controller_get_collision(const struct CharacterControllerHandle *controller,
                                                             uint32_t index);

/**
 * # Safety
 *
 * `world` must be a valid world pointer and `controller` a valid pointer returned by
 * `character_controller_create`; both must remain alive for the duration of the call.
 */
struct Bool character_controller_solve_impulses(struct WorldHandle *world,
                                                struct CharacterControllerHandle *controller,
                                                double dt,
                                                struct ShapeDesc shape_desc,
                                                double character_mass);

/**
 * # Safety
 *
 * `world` must be a valid world pointer and `controller` a valid pointer returned by
 * `character_controller_create`; both must remain alive for the duration of the call.
 *
 * Like [`character_controller_move_shape`] but additionally samples the world's
 * registered terrain gravity (polyhedron / DEM / lunar-mascon) at the character's
 * current `translation` and folds the resulting free-fall displacement
 * (`½·a·dt²`, directed along the local terrain-gravity acceleration `a`) into the
 * desired translation.  This lets a kinematic character fall toward and stand on an
 * irregular small-body surface instead of floating.  When no terrain-gravity law is
 * registered the call is identical to `character_controller_move_shape`.
 */
struct EffectiveCharacterMovement character_controller_move_shape_with_terrain(const struct WorldHandle *world,
                                                                               struct CharacterControllerHandle *controller,
                                                                               double dt,
                                                                               struct ShapeDesc shape_desc,
                                                                               struct Vec3 translation,
                                                                               struct Quat rotation,
                                                                               struct Vec3 desired_translation);

/**
 * Create an empty red-black-tree AABB index.
 *
 * # Safety
 *
 * The returned pointer is owned by the caller and must be freed exactly once
 * with `crb_tree_destroy`.
 */
struct CRbTreeHandle *crb_tree_create(void);

/**
 * Destroy an index created by `crb_tree_create`.
 *
 * # Safety
 *
 * `tree` must be null or a pointer returned by `crb_tree_create`; it must not
 * be used again after this call. A handle that was already destroyed reports
 * `ERR_INVALID_ARGUMENT` and frees nothing.
 */
void crb_tree_destroy(struct CRbTreeHandle *tree);

/**
 * Remove every entry from the tree.
 *
 * # Safety
 *
 * `tree` must be a valid pointer returned by `crb_tree_create`.
 */
void crb_tree_clear(struct CRbTreeHandle *tree);

/**
 * Return the number of entries stored in the tree.
 *
 * # Safety
 *
 * `tree` must be a valid pointer returned by `crb_tree_create`.
 */
uint32_t crb_tree_len(const struct CRbTreeHandle *tree);

/**
 * Insert or overwrite the bounds of `id` in the tree.
 *
 * # Safety
 *
 * `tree` must be a valid pointer returned by `crb_tree_create`.
 */
struct Bool crb_tree_insert(struct CRbTreeHandle *tree, uint64_t id, struct AabbDesc aabb);

/**
 * Flag-returning variant of `crb_tree_insert`.
 *
 * # Safety
 *
 * `tree` must be a valid pointer returned by `crb_tree_create`.
 */
uint8_t crb_tree_insert_flag(struct CRbTreeHandle *tree, uint64_t id, struct AabbDesc aabb);

/**
 * Update the bounds of an existing `id` in the tree.
 *
 * # Safety
 *
 * `tree` must be a valid pointer returned by `crb_tree_create`.
 */
struct Bool crb_tree_update(struct CRbTreeHandle *tree, uint64_t id, struct AabbDesc aabb);

/**
 * Remove `id` from the tree.
 *
 * # Safety
 *
 * `tree` must be a valid pointer returned by `crb_tree_create`.
 */
struct Bool crb_tree_remove(struct CRbTreeHandle *tree, uint64_t id);

/**
 * Count the entries whose bounds intersect `aabb`.
 *
 * # Safety
 *
 * `tree` must be a valid pointer returned by `crb_tree_create`.
 */
uint32_t crb_tree_query_aabb_count(const struct CRbTreeHandle *tree, struct AabbDesc aabb);

/**
 * Write the ids of entries whose bounds intersect `aabb` into `out_ids`.
 *
 * # Safety
 *
 * `tree` must be a valid pointer returned by `crb_tree_create`, and `out_ids`
 * must point to a writable buffer of at least `capacity` `u64` elements.
 */
uint32_t crb_tree_query_aabb(const struct CRbTreeHandle *tree,
                             struct AabbDesc aabb,
                             uint64_t *out_ids,
                             uint32_t capacity);

/**
 * Set the cross-validation gravity law on the world.  Any previous
 * cross-validation law (registered under `ForceLawType::NewtonianGravity`)
 * is removed first (singleton semantics, mirroring
 * `world_set_newton_gravity_law`).
 *
 * `config.enabled == false` does **not** install a disabled law: the built-in
 * Newtonian law configured through `world_set_newton_gravity_law` is restored
 * in the slot instead, so disabling cross-validation can never leave a world
 * that relies on the registered pairwise law with zero gravity.
 */
struct Bool world_set_cross_validate_gravity(struct WorldHandle *world,
                                             struct CrossValidateGravityConfig config);

/**
 * `u8`-returning variant for environments that prefer integer returns.
 */
uint8_t world_set_cross_validate_gravity_flag(struct WorldHandle *world,
                                              struct CrossValidateGravityConfig config);

/**
 * Clear the cross-validation law from the world's registry and restore the
 * built-in Newtonian law it had replaced.
 *
 * Clearing must not leave the `ForceLawType::NewtonianGravity` slot empty when
 * the host had a Newtonian law registered before: the cross-validation law
 * removed it, so the built-in one is rebuilt from
 * `custom_physics.newton_gravity` (see [`restore_builtin_newtonian_gravity`]).
 */
void world_clear_cross_validate_gravity(struct WorldHandle *world);

/**
 * Read the last frame's cross-validation divergence pair count.
 *
 * Returns the number of (body, line_a, line_b) triples whose relative
 * difference exceeded `tolerance` in the most recent `apply()` invocation.
 * Returns 0 if the law is not registered, no `step` has run, or all
 * lines were within tolerance.
 */
uint64_t world_get_cross_validate_last_divergence(const struct WorldHandle *world);

/**
 * Configuration: convenience FFI building a default Earth-ish config in one
 * call so a Java caller does not need to populate every field by hand.
 */
struct CrossValidateGravityConfig world_cross_validate_default_config(void);

/**
 * Start capturing. Replaces any previous recording. `max_frames` is the ring
 * capacity; once full, the oldest frame is dropped.
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
uint32_t debug_recording_start(struct WorldHandle *world, uint32_t max_frames);

/**
 * Capture one frame of the current world state. No-op (returns ERR_OK) when
 * recording is not active — a hot caller can capture unconditionally after
 * every step without branching on the Java side.
 *
 * With the event section enabled the frame tail copies the collision /
 * contact-force events that are queued on the world at this instant. The copy
 * is strictly read-only: the capture never removes a queued event, so a host
 * that drains its own queue after `debug_recording_capture` still sees every
 * event of the same step (`world_clear_events` remains the only drain).
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
uint32_t debug_recording_capture(struct WorldHandle *world);

/**
 * Stop capturing. Returns the retained frame count (oldest-dropped frames
 * are NOT counted).
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
uint32_t debug_recording_stop(struct WorldHandle *world);

/**
 * Drop the retained recording (frees memory). Returns ERR_OK.
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
uint32_t debug_recording_drop(struct WorldHandle *world);

/**
 * Export the retained recording into `out` (capacity `out_len` f64 slots).
 * Returns the number of f64 slots written. Blob layout: per frame,
 * `MPSDR01`-magic slot + body_count + dt + per body (packed handle + 13
 * lanes). A leading slot carries the frame count so a replay viewer can
 * allocate: `[frame_count, f64_per_frame_max, ...frames]`.
 *
 * # Safety
 * `world` must be a valid world pointer (or null); `out` must point to
 * `out_len` writable f64s.
 */
uint32_t debug_recording_export(struct WorldHandle *world, double *out, uint32_t out_len);

/**
 * Read one retained frame (by ring index, 0 = oldest retained) into `out`
 * (capacity `out_len` f64 slots). Layout: `[body_count, dt, then per body
 * handle + 13 lanes]`. Returns lanes written or 0 on error / index OOB.
 * Used by a live viewer to poll frames without exporting the whole blob.
 *
 * # Safety
 * `world` must be a valid world pointer (or null); `out` must point to
 * `out_len` writable f64s.
 */
uint32_t debug_recording_frame(struct WorldHandle *world,
                               uint32_t frame_index,
                               double *out,
                               uint32_t out_len);

/**
 * Enable (or disable) the v2 event section: subsequent captures record this
 * step's collision start/stop and contact-force events into the frame tail
 * and stamp frames with the `MPSDR02` magic. Frames captured while disabled
 * carry the `MPSDR01` magic and no event section — both old and new viewers
 * decode either layout via the magic check.
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
uint32_t debug_recording_enable_events(struct WorldHandle *world, struct Bool enable);

/**
 * Append one frame-scope entry to the capture of the **next** frame.
 *
 * Layout (16 f64 slots per item; this entry fills the first 12 and the last 4 are left to
 * [`debug_recording_push_frame_sector`]):
 *
 * ```text
 *  0      scope_id + 1
 *  1      parent_id + 1 (0 = root)
 *  2..5   origin_xyz (parent-relative)
 *  5..9   quat_ijKw (parent-relative)
 *  9..12  omega_xyz
 * 12      sector_edge_exp + 1 (0 = not a star-domain sector)
 * 13..16 sector_x/y/z (i128 lattice point, lossless in f64)
 * ```
 *
 * `parent_id` is what lets the replayer rebuild the **topology**: `origin_in_root` alone restores the dynamics but not the parent/child relations, and then `can_interact` / nested-rotation checks would disagree with the original world.
 *
 * Typical usage (every step, before capture):
 *
 * ```text
 * debug_recording_clear_frame_scopes(world);
 * for each frame: debug_recording_push_frame_scope(world, id, parent, ox,oy,oz, qi,qj,qk,qw, wx,wy,wz);
 * for each sector frame: debug_recording_push_frame_sector(world, id, edge_exp, x, y, z);
 * for each framed body: debug_recording_push_frame_attach(world, handle, frame, lx,ly,lz, vx,vy,vz);
 * debug_recording_capture(world);
 * ```
 *
 * A frame without sector metadata is stamped `MPSDR03`; with it, `MPSDR04` (a v3 decoder steps by 12 slots and would misread the sector slots as the next scope's id, so the version number is what makes it stop).
 * A world that never touches frame scopes stays v1/v2 — **the format does not change by a single bit**.
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
uint32_t debug_recording_push_frame_scope(struct WorldHandle *world,
                                          uint32_t scope_id,
                                          uint32_t parent_id,
                                          double origin_x,
                                          double origin_y,
                                          double origin_z,
                                          double quat_i,
                                          double quat_j,
                                          double quat_k,
                                          double quat_w,
                                          double omega_x,
                                          double omega_y,
                                          double omega_z);

/**
 * Clear this frame's pending frame-scope entries (call it first in every step).
 *
 * Without clearing, entries accumulate across steps — frame state changes every step, so accumulating stitches history into one frame.
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
uint32_t debug_recording_clear_frame_scopes(struct WorldHandle *world);

/**
 * Append one **framed-body attachment** to the capture of the next frame (v3).
 *
 * Layout (8 f64 slots per item): `handle` (packed u64 via `f64::from_bits`) + `frame_id+1` + in-frame position (3) + in-frame velocity (3).
 *
 * This is the section that is **easiest to skip and least skippable** in v3: `pos` in the 13 lanes is the root-frame cached view, and at `1e26 m` it cannot even hold an offset of `7e6` (ulp `2.2e10 m`). Only with the in-frame coordinates can the replayer rebuild the state losslessly.
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
uint32_t debug_recording_push_frame_attach(struct WorldHandle *world,
                                           uint64_t handle,
                                           uint32_t frame_id,
                                           double local_x,
                                           double local_y,
                                           double local_z,
                                           double vel_x,
                                           double vel_y,
                                           double vel_z);

/**
 * Append one **universe-domain entry** to the capture of the next frame (v5).
 *
 * Layout (`DOMAIN_SLOTS` = 27 f64 slots per item): `frame_id+1` + `edge_exp+1` + a "has index" flag + 24 × 32-bit half-limbs (the 96-byte index, 4 bytes per group, big-endian).
 *
 * # Why the index uses 32-bit half-limbs instead of `f64::from_bits`
 *
 * The 96-byte two's complement of a negative index starts with `0xFF`, and when it is sliced into `f64` bit patterns 8 bytes at a time, `0xFFF8...` is exactly a **NaN**. A Java `double` round trip may quiet a signalling NaN into another NaN and the index silently changes — with no error. Each of the 24 32-bit integers is < `2^32`, which `f64` represents exactly, so the round trip is lossless.
 *
 * A null `index_bytes` or a length other than 96 → that frame is recorded as "no domain index" (a non-domain frame).
 *
 * # Safety
 * `index_bytes` must point to 96 readable bytes, or be null.
 */
uint32_t debug_recording_push_frame_domain(struct WorldHandle *world,
                                           uint32_t frame_id,
                                           uint32_t edge_exp,
                                           const uint8_t *index_bytes);

/**
 * How many f64 slots one universe-domain entry occupies (the ABI form of `DOMAIN_SLOTS`).
 */
uint32_t debug_recording_domain_slots(void);

/**
 * Number of framed-body attachments pending for this frame (diagnostics).
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
uint32_t debug_recording_frame_attach_count(struct WorldHandle *world);

/**
 * Number of frame-scope entries pending for this frame (diagnostics: confirms the host really fed them in).
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
uint32_t debug_recording_frame_scope_count(struct WorldHandle *world);

/**
 * Attach **star-domain sector** metadata to a frame-scope that was **already pushed** (v4).
 *
 * `scope_id` must be **exactly** the one `debug_recording_push_frame_scope` just received (including its `+1` encoding) — this entry looks the slot up precisely. A "look up by bare frame id" variant is deliberately not provided: with two encodings coexisting, whether `frame_id = 2` means frame 2 or "encoded 2" would have to be re-decided at every call site, and getting it wrong gives **the sector identity to a different frame**, silently and hard to trace.
 *
 * No matching frame → returns `ERR_NOT_FOUND` and changes no slot (not a silent drop: that would turn "it was a sector but was not recorded" into silent data loss).
 *
 * `x/y/z` are `i128` lattice indices. **Passing them as f64 here is safe**: an index's exact radius is `2^52`, and out-of-range indices are rejected in `add_sector`, so a legal index ↔ f64 is bit-lossless. Only the ABI/arena side needs the 16-byte encoding (that side has no notion of f64).
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 *
 */
uint32_t debug_recording_push_frame_sector(struct WorldHandle *world,
                                           uint32_t scope_id,
                                           uint32_t edge_exp,
                                           double x,
                                           double y,
                                           double z);

/**
 * How many f64 slots one frame-scope entry occupies (hosts size the export buffer with it).
 *
 * The ABI form of the compile-time constant `SCOPE_SLOTS`: cbindgen does not export Rust constants into the header, so the host asks through this entry point. It goes through `ffi_guard` even though it cannot panic, because `verify_ffi_guard` is a **static** scan (a hard rule in AGENTS.md) and the allow-list is reserved for entries with a three-way tail-call reason — a pure constant does not get an exception.
 */
uint32_t debug_recording_scope_slots(void);

/**
 * How many f64 slots one framed-body attachment entry occupies (the ABI form of `ATTACH_SLOTS`).
 */
uint32_t debug_recording_attach_slots(void);

/**
 * Push one **cross-frame reparenting** event (comet capture / escape, see §5).
 *
 * It appears in the event section of the **next** frame: `kind = 4`, `handleA` = the rigid body's packed handle, `handleB` = the frame id after reparenting (`+1` encoded, consistent with the scope section). The meaning is "this frame, this body changed reference frame" — per-frame poses let a viewer see the trajectory shape jump, but only the event can explain **why**.
 *
 * `debug_recording_enable_events` must be called first: with the event section disabled this call is **silently dropped** and reports success, so that a single capture cannot push the host into the v2/v3 format (the host should choose the format explicitly). The host simply calls it after a successful `reparent_frame` on the `cosmos` side.
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 *
 */
uint32_t debug_recording_push_frame_change(struct WorldHandle *world,
                                           uint64_t body,
                                           uint32_t new_frame);

/**
 * Register a tropical cyclone (typhoon / hurricane — the same model covers
 * both regional names; use `spin = -1` for the southern hemisphere).
 *
 * `inflow_fraction` / `height_exponent` / `reference_height` may be 0 to use
 * the model defaults (0.15 / 0.11 / 10 m). Returns `ERR_OK` and writes the
 * stable source id to `out_id` (when non-null).
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer; `out_id`, when non-null, must
 * be valid for a single `u32` write.
 */
uint8_t disaster_add_typhoon(struct WorldHandle *world,
                             struct Vec3 center,
                             double max_wind,
                             double radius_max_wind,
                             struct Vec3 translation,
                             double spin,
                             double inflow_fraction,
                             double height_exponent,
                             double reference_height,
                             uint32_t *out_id);

/**
 * Register a tornado on a vertical axis through `base`.
 *
 * Returns `ERR_OK` and writes the stable source id to `out_id` (when
 * non-null).
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer; `out_id`, when non-null, must
 * be valid for a single `u32` write.
 */
uint8_t disaster_add_tornado(struct WorldHandle *world,
                             struct Vec3 base,
                             double max_wind,
                             double core_radius,
                             double top_height,
                             struct Vec3 translation,
                             double spin,
                             double updraft_fraction,
                             uint32_t *out_id);

/**
 * Register a hailstorm cell: hailstones rain down inside a horizontal disc
 * of `radius` around `center`. `intensity` is the expected number of
 * impacts per m² of reference area per second; `disaster_apply_forces`
 * converts this into capture impulses on dynamic bodies inside the cell.
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer; `out_id`, when non-null, must
 * be valid for a single `u32` write.
 */
uint8_t disaster_add_hail(struct WorldHandle *world,
                          struct Vec3 center,
                          double radius,
                          double intensity,
                          double hail_radius,
                          uint32_t *out_id);

/**
 * Remove a disaster source by id (returns `ERR_NOT_FOUND` for a stale id).
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer.
 */
uint8_t disaster_remove(struct WorldHandle *world, uint32_t id);

/**
 * Remove every disaster source from the world.
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer.
 */
uint8_t disaster_clear(struct WorldHandle *world);

/**
 * Advance every disaster by `dt` seconds: storm centres translate with their
 * storm motion, hail RNG clocks tick. Call once per frame before
 * `disaster_apply_forces`.
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer.
 */
uint8_t disaster_advance(struct WorldHandle *world, double dt);

/**
 * Sample the combined wind field (m/s) of every registered vortex-type
 * disaster (typhoons + tornadoes; hail contributes none) at `point`.
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer; `out_wind` must be valid for
 * a single `Vec3` write.
 */
uint8_t disaster_sample_wind(struct WorldHandle *world, struct Vec3 point, struct Vec3 *out_wind);

/**
 * Sample the summed cyclostrophic pressure deficit (Pa) of all vortex
 * disasters at `point` (core pressure drop; 0 outside their reach).
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer; `out_drop` must be valid for
 * a single `f64` write.
 */
uint8_t disaster_sample_pressure_drop(struct WorldHandle *world,
                                      struct Vec3 point,
                                      double air_density,
                                      double *out_drop);

/**
 * Apply the combined disaster field to every dynamic rigid body:
 *
 * * **wind drag** — for each typhoon/tornado, `F = ½ ρ C_d A |v_rel| v_rel`
 *   from the wind sampled at the body centre of mass;
 * * **hail impacts** — for each hail cell containing the body, a
 *   deterministic (splitmix64) number of perfectly-inelastic capture
 *   impulses `m_hail · v_terminal`, directed mostly downwards with a small
 *   lateral scatter; `intensity · reference_area · dt` is the expected
 *   impact count. That expectation is capped at [`MPS_MAX_HAIL_IMPACTS`] per
 *   body: a cell above the cap makes the whole call return `ERR_CAPACITY`
 *   before any body is touched (with `ERR_CAPACITY` in the error slot) instead
 *   of iterating a host-sized loop. The accumulated impulse is delivered as an
 *   equivalent force over the frame so it flows through the normal step
 *   integration.
 *
 * `air_density` may be 0 to use the ISA sea-level default (1.225 kg/m³).
 * Writes the number of bodies that received wind force and the total number
 * of hail impulses to the optional counters.
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer; the counter pointers, when
 * non-null, must be valid for a single `u32` write each.
 */
uint8_t disaster_apply_forces(struct WorldHandle *world,
                              double air_density,
                              double drag_coefficient,
                              double reference_area,
                              double dt,
                              struct Bool wake_up,
                              uint32_t *out_body_count,
                              uint32_t *out_impact_count);

/**
 * Create a k-DOP collider builder from a point cloud.
 *
 * # Safety
 *
 * `points_xyz` must point to at least 3×point_count readable f64s. The
 * returned builder handle is owned by the caller and must be released
 * through the collider-builder destroy function.
 */
struct ColliderBuilderHandle *collider_builder_create_kdop(const double *points_xyz,
                                                           uint32_t point_count,
                                                           uint32_t preset);

/**
 * Create a fixed-directions-hull (FDH) collider builder from a point cloud.
 *
 * # Safety
 *
 * `points_xyz` must point to at least 3×point_count readable f64s and
 * `directions_xyz` to at least 3×direction_count readable f64s. The returned
 * builder handle is owned by the caller and must be released through the
 * collider-builder destroy function.
 */
struct ColliderBuilderHandle *collider_builder_create_fdh(const double *points_xyz,
                                                          uint32_t point_count,
                                                          const double *directions_xyz,
                                                          uint32_t direction_count);

/**
 * Create a sensor trigger zone from a shape descriptor. The sensor collider is
 * built with `sensor(true)` and `ActiveEvents::COLLISION_EVENTS` so rapier tracks
 * its intersections, then inserted into the world at `translation`.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`; `shape` must be a
 * valid [`ShapeDesc`] (finite params).
 */
uint32_t sensor_zone_create(struct WorldHandle *world,
                            struct ShapeDesc shape,
                            struct Vec3 translation);

/**
 * Change a sensor zone's shape after creation. The old sensor collider is
 * removed from the world and a new one built from `shape` is inserted at the
 * zone's current position. Useful for Minecraft-style trigger volumes that grow
 * or shrink as the game state changes.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`; `shape` must be a
 * valid [`ShapeDesc`] (finite params).
 */
struct Bool sensor_zone_set_shape(struct WorldHandle *world, uint32_t id, struct ShapeDesc shape);

/**
 * Disable or (re-)enable a sensor zone. A disabled zone is skipped by `poll`.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool sensor_zone_set_enabled(struct WorldHandle *world, uint32_t id, struct Bool enabled);

/**
 * Switch a sensor zone between level triggering (sticky: `is_triggered` stays
 * TRUE while anything overlaps) and rising-edge triggering (`is_triggered` is
 * TRUE only on the poll where an overlap first appears, then FALSE until the
 * zone is empty and re-entered). Edge mode is what you want for one-shot
 * "player entered the room" events.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool sensor_zone_set_edge(struct WorldHandle *world, uint32_t id, struct Bool edge);

/**
 * Recompute the set of colliders currently overlapping this sensor zone.
 *
 * Returns `Bool::TRUE` on success. After a successful poll, use
 * [`sensor_zone_contact_count`] / [`sensor_zone_get_contacts`] to read the
 * overlaps, or [`sensor_zone_is_triggered`] for the sticky "ever triggered" flag.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool sensor_zone_poll(struct WorldHandle *world, uint32_t id);

/**
 * Number of colliders currently overlapping the zone (last [`sensor_zone_poll`]).
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
uint32_t sensor_zone_contact_count(const struct WorldHandle *world, uint32_t id);

/**
 * Write up to `max_count` overlapping collider handles into `out` (packed
 * [`ColliderHandleRaw`]). Returns the number actually written.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`; `out` may be null
 * (then only the count is returned).
 */
uint32_t sensor_zone_get_contacts(const struct WorldHandle *world,
                                  uint32_t id,
                                  ColliderHandleRaw *out,
                                  uint32_t max_count);

/**
 * `Bool::TRUE` if the zone has ever overlapped anything since creation (sticky).
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool sensor_zone_is_triggered(const struct WorldHandle *world, uint32_t id);

/**
 * Read-and-clear the zone's sticky edge latch. Returns `Bool::TRUE` if a rising
 * edge had been observed since the last consume/clear, then resets the latch to
 * `FALSE`. In edge mode this is the reliable way to handle a one-shot trigger:
 * call `poll` (or `world_step` + `poll`) then `consume` exactly once per event,
 * so a single entry is never handled twice. No fork changes.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool sensor_zone_consume(struct WorldHandle *world, uint32_t id);

/**
 * Reset the zone's trigger state: clears the sticky edge latch and the
 * `ever_triggered` sticky flag. The current overlaps are left as-is (until the
 * next `poll`). Use this to re-arm a zone after handling an event, or to forget a
 * previous entry. No fork changes.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool sensor_zone_clear(struct WorldHandle *world, uint32_t id);

/**
 * Read the zone's world-space translation (its sensor collider pose).
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`; `out` may be null.
 */
struct Bool sensor_zone_get_translation(const struct WorldHandle *world,
                                        uint32_t id,
                                        struct Vec3 *out);

/**
 * Move the sensor collider (call before [`sensor_zone_poll`] to re-evaluate at a
 * new position without recreating the zone).
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool sensor_zone_set_translation(struct WorldHandle *world,
                                        uint32_t id,
                                        struct Vec3 translation);

/**
 * Destroy a sensor zone and remove its collider from the world.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool sensor_zone_destroy(struct WorldHandle *world, uint32_t id);

/**
 * Create a vehicle controller around a dynamic chassis built from `shape` at
 * `translation`. Returns a stable id, or `u32::MAX` on error.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`; `shape` must be a
 * valid [`ShapeDesc`] (finite params).
 */
uint32_t vehicle_controller_create(struct WorldHandle *world,
                                   struct ShapeDesc shape,
                                   struct Vec3 translation);

/**
 * Change a vehicle's chassis collision shape after creation. The existing
 * chassis collider is removed and a new one built from `shape` is parented to
 * the same dynamic chassis body (wheels/suspension are untouched). Useful for
 * swapping the chassis hitbox (e.g. a Minecraft minecart vs. a boat).
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`; `shape` must be a
 * valid [`ShapeDesc`] (finite params).
 */
struct Bool vehicle_controller_set_shape(struct WorldHandle *world,
                                         uint32_t id,
                                         struct ShapeDesc shape);

/**
 * Add a wheel to the vehicle. All vectors are in the chassis' local space.
 *
 * - `chassis_connection_cs`: point on the chassis where the suspension attaches.
 * - `direction_cs`: suspension direction (e.g. `-Y` to point down).
 * - `axle_cs`: wheel axle direction (e.g. `-Z` or `+X`).
 * - `suspension_rest_length`: natural suspension length.
 * - `radius`: wheel radius.
 * - `suspension_stiffness`, `suspension_compression`, `suspension_damping`,
 *   `friction_slip`, `max_suspension_travel`, `max_suspension_force`,
 *   `side_friction_stiffness`: tuning (see rapier `WheelTuning`).
 *
 * Returns the wheel index, or `u32::MAX` on error.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`; vectors must be finite.
 */
uint32_t vehicle_controller_add_wheel(struct WorldHandle *world,
                                      uint32_t id,
                                      struct Vec3 chassis_connection_cs,
                                      struct Vec3 direction_cs,
                                      struct Vec3 axle_cs,
                                      double suspension_rest_length,
                                      double radius,
                                      double suspension_stiffness,
                                      double suspension_compression,
                                      double suspension_damping,
                                      double friction_slip,
                                      double max_suspension_travel,
                                      double max_suspension_force,
                                      double side_friction_stiffness);

/**
 * Set the engine force (drive torque) on a wheel.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool vehicle_controller_set_engine_force(struct WorldHandle *world,
                                                uint32_t id,
                                                uint32_t wheel_index,
                                                double force);

/**
 * Set the brake force on a wheel.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool vehicle_controller_set_brake(struct WorldHandle *world,
                                         uint32_t id,
                                         uint32_t wheel_index,
                                         double brake);

/**
 * Set the steering angle (radians) on a wheel.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool vehicle_controller_set_steering(struct WorldHandle *world,
                                            uint32_t id,
                                            uint32_t wheel_index,
                                            double steering);

/**
 * Advance the vehicle physics by `dt`: build a `QueryPipelineMut` and let rapier
 * apply suspension/engine/brake impulses to the chassis. Call **after**
 * `world_step`.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool vehicle_controller_update(struct WorldHandle *world, uint32_t id, double dt);

/**
 * Read the chassis world-space translation.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`; `out` may be null.
 */
struct Bool vehicle_controller_get_translation(const struct WorldHandle *world,
                                               uint32_t id,
                                               struct Vec3 *out);

/**
 * Read the chassis world-space linear velocity.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`; `out` may be null.
 */
struct Bool vehicle_controller_get_velocity(const struct WorldHandle *world,
                                            uint32_t id,
                                            struct Vec3 *out);

/**
 * Read a wheel's suspension contact state (is the wheel touching the ground?).
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool vehicle_controller_wheel_on_ground(const struct WorldHandle *world,
                                               uint32_t id,
                                               uint32_t wheel_index);

/**
 * Read a wheel's contact normal (world space).
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`; `out` may be null.
 */
struct Bool vehicle_controller_wheel_contact_normal(const struct WorldHandle *world,
                                                    uint32_t id,
                                                    uint32_t wheel_index,
                                                    struct Vec3 *out);

/**
 * Destroy a vehicle controller and its chassis body + collider.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool vehicle_controller_destroy(struct WorldHandle *world, uint32_t id);

/**
 * Current thread's last error code (`ERR_OK` when no error).
 *
 * # Safety
 *
 * No pointer parameters; safe to call from any thread. The error slot is
 * thread-local, so the result reflects only errors reported on the calling
 * thread.
 */
uint32_t last_error_code(void);

/**
 * Current thread's last error message ("ok" when no error).
 *
 * The returned pointer is borrowed from a thread-local slot owned by Rust;
 * it is invalidated by the next error-reporting call on the same thread and
 * must not be freed or stored.
 *
 * # Safety
 *
 * No pointer parameters; safe to call from any thread. The returned pointer
 * is borrowed from a thread-local slot owned by Rust (no ownership transfer):
 * it remains valid only until the next error-reporting call on the same
 * thread and must not be freed by the caller.
 */
const char *last_error_message(void);

/**
 * Reset the current thread's error slot to `ERR_OK` / "ok".
 *
 * # Safety
 *
 * No pointer parameters; safe to call from any thread. Only the calling
 * thread's error slot is affected.
 */
void last_error_clear(void);

/**
 * Static name of an error code ("ERR_OK", "ERR_NULL_POINTER", ...).
 *
 * Unknown codes yield "ERR_UNKNOWN". The returned pointer refers to a
 * string with `'static` lifetime owned by Rust; it must not be freed.
 *
 * # Safety
 *
 * No pointer parameters; safe to call from any thread with any `code` value
 * (unknown codes return "ERR_UNKNOWN"). The returned pointer refers to a
 * `'static` string owned by Rust (no ownership transfer) and must not be
 * freed by the caller.
 */
const char *error_code_name(uint32_t code);

/**
 * Set (or disable) the Coulomb friction law on a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer fails with `ERR_NULL_POINTER`.
 */
struct Bool world_set_coulomb_friction_law(struct WorldHandle *world,
                                           struct CoulombFrictionLaw law);

/**
 * `u8`-returning variant of `world_set_coulomb_friction_law`.
 *
 * # Safety
 *
 * Same contract as `world_set_coulomb_friction_law`.
 */
uint8_t world_set_coulomb_friction_law_flag(struct WorldHandle *world,
                                            struct CoulombFrictionLaw law);

/**
 * Clear the Coulomb friction law on a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer is a no-op.
 */
void world_clear_coulomb_friction_law(struct WorldHandle *world);

/**
 * Read the current Coulomb friction law into `out_law`.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`;
 * `out_law` must point to writable memory for one `CoulombFrictionLaw`.
 * Null pointers fail with `ERR_NULL_POINTER`.
 */
struct Bool world_get_coulomb_friction_law(const struct WorldHandle *world,
                                           struct CoulombFrictionLaw *out_law);

/**
 * Set (or disable) the air drag law on a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer fails with `ERR_NULL_POINTER`.
 */
struct Bool world_set_air_drag_law(struct WorldHandle *world, struct AirDragLaw law);

/**
 * `u8`-returning variant of `world_set_air_drag_law`.
 *
 * # Safety
 *
 * Same contract as `world_set_air_drag_law`.
 */
uint8_t world_set_air_drag_law_flag(struct WorldHandle *world, struct AirDragLaw law);

/**
 * Clear the air drag law on a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer is a no-op.
 */
void world_clear_air_drag_law(struct WorldHandle *world);

/**
 * Read the current air drag law into `out_law`.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`;
 * `out_law` must point to writable memory for one `AirDragLaw`. Null
 * pointers fail with `ERR_NULL_POINTER`.
 */
struct Bool world_get_air_drag_law(const struct WorldHandle *world, struct AirDragLaw *out_law);

/**
 * Set (or disable) the external force law on a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer fails with `ERR_NULL_POINTER`.
 */
struct Bool world_set_external_force_law(struct WorldHandle *world, struct ExternalForceLaw law);

/**
 * `u8`-returning variant of `world_set_external_force_law`.
 *
 * # Safety
 *
 * Same contract as `world_set_external_force_law`.
 */
uint8_t world_set_external_force_law_flag(struct WorldHandle *world, struct ExternalForceLaw law);

/**
 * Clear the external force law on a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer is a no-op.
 */
void world_clear_external_force_law(struct WorldHandle *world);

/**
 * Read the current external force law into `out_law`.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`;
 * `out_law` must point to writable memory for one `ExternalForceLaw`. Null
 * pointers fail with `ERR_NULL_POINTER`.
 */
struct Bool world_get_external_force_law(const struct WorldHandle *world,
                                         struct ExternalForceLaw *out_law);

/**
 * Set (or disable) the Newton gravity law on a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer fails with `ERR_NULL_POINTER`.
 */
struct Bool world_set_newton_gravity_law(struct WorldHandle *world, struct NewtonGravityLaw law);

/**
 * `u8`-returning variant of `world_set_newton_gravity_law`.
 *
 * # Safety
 *
 * Same contract as `world_set_newton_gravity_law`.
 */
uint8_t world_set_newton_gravity_law_flag(struct WorldHandle *world, struct NewtonGravityLaw law);

/**
 * Register a polyhedron terrain-gravity law (Werner & Scheeres 1997) on the
 * world.  `vertices_xyz` is a flat `[x,y,z]` array (3·n_vertices f64),
 * `face_indices` a flat `[a,b,c]` array (3·n_faces u32), `density` the
 * constant density (kg/m³).  Replaces any prior terrain-gravity law.
 *
 * # Safety
 * `world` must be a valid world pointer; `vertices_xyz`/`face_indices` must
 * point to readable arrays of the declared sizes.
 */
struct Bool world_register_terrain_gravity_polyhedron(struct WorldHandle *world,
                                                      const double *vertices_xyz,
                                                      uint32_t n_vertices,
                                                      const uint32_t *face_indices,
                                                      uint32_t n_faces,
                                                      double density);

/**
 * Register a DEM surface-mass-distribution terrain-gravity law (direct
 * summation) on the world.  `dem` is a flat `[nx·ny]` height map (m above the
 * reference ellipsoid); `resolution`/`reference_radius` define the grid (m);
 * `surface_density` is kg/m².  Replaces any prior terrain-gravity law.
 *
 * # Safety
 * `world` must be a valid world pointer; `dem` must point to `nx·ny` readable
 * f64s.
 */
struct Bool world_register_terrain_gravity_dem(struct WorldHandle *world,
                                               const double *dem,
                                               uint32_t nx,
                                               uint32_t ny,
                                               double resolution,
                                               double reference_radius,
                                               double surface_density);

/**
 * Register the built-in lunar-mascon terrain-gravity law (GRAIL-derived,
 * Plummer-softened point masses).  Replaces any prior terrain-gravity law.
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool world_register_terrain_gravity_mascon(struct WorldHandle *world);

/**
 * Unregister the terrain-gravity law from the world (disables terrain
 * gravity; uniform `world.gravity` still applies if it is non-zero).
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool world_unregister_terrain_gravity(struct WorldHandle *world);

/**
 * Clear the Newton gravity law on a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer is a no-op.
 */
void world_clear_newton_gravity_law(struct WorldHandle *world);

/**
 * Read the current Newton gravity law into `out_law`.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`;
 * `out_law` must point to writable memory for one `NewtonGravityLaw`. Null
 * pointers fail with `ERR_NULL_POINTER`.
 */
struct Bool world_get_newton_gravity_law(const struct WorldHandle *world,
                                         struct NewtonGravityLaw *out_law);

/**
 * Read the last custom-physics report into `out_report`.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`;
 * `out_report` must point to writable memory for one `CustomPhysicsReport`.
 * Null pointers fail with `ERR_NULL_POINTER`.
 */
struct Bool world_get_custom_physics_report(const struct WorldHandle *world,
                                            struct CustomPhysicsReport *out_report);

/**
 * Clear the legacy event queues of a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer is a no-op.
 */
void world_clear_events(struct WorldHandle *world);

/**
 * Number of queued collision events (legacy Vec queue).
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer returns 0.
 */
uint32_t world_collision_event_count(const struct WorldHandle *world);

/**
 * Maximum number of collision events the legacy queue can retain, i.e. the
 * capacity a host needs to drain it in a single call.
 *
 * A host that sizes its `CollisionEventRecord` buffer to this value can call
 * [`world_get_collision_events`] once and get the whole queue back, without a
 * separate [`world_collision_event_count`] round trip (an extra world-gate
 * acquisition) and without a second drain for the events that arrived while the
 * buffer was being sized. The queue never holds more than this, so the capacity
 * is a constant and needs no world pointer at all.
 */
uint32_t world_collision_event_capacity(void);

/**
 * Read one queued collision event by index (legacy Vec queue).
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer or out-of-range index returns a zeroed record.
 */
struct CollisionEventRecord world_get_collision_event(const struct WorldHandle *world,
                                                      uint32_t index);

/**
 * Copy up to `capacity` queued collision events into `out_events`.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`;
 * `out_events` must point to writable memory for `capacity`
 * `CollisionEventRecord` elements (`0 < capacity <= MAX_OUTPUT_CAPACITY`).
 */
uint32_t world_get_collision_events(const struct WorldHandle *world,
                                    struct CollisionEventRecord *out_events,
                                    uint32_t capacity);

/**
 * Number of queued contact-force events (legacy Vec queue).
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer returns 0.
 */
uint32_t world_contact_force_event_count(const struct WorldHandle *world);

/**
 * Read one queued contact-force event by index (legacy Vec queue).
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer or out-of-range index returns a zeroed record.
 */
struct ContactForceEventRecord world_get_contact_force_event(const struct WorldHandle *world,
                                                             uint32_t index);

/**
 * Copy up to `capacity` queued contact-force events into `out_events`.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`;
 * `out_events` must point to writable memory for `capacity`
 * `ContactForceEventRecord` elements (`0 < capacity <= MAX_OUTPUT_CAPACITY`).
 */
uint32_t world_get_contact_force_events(const struct WorldHandle *world,
                                        struct ContactForceEventRecord *out_events,
                                        uint32_t capacity);

/**
 * Register an external contact-pair filter callback (s219).
 *
 * The filter runs on the physics thread inside `pipeline.step`, for every
 * broad-phase candidate pair that survives rapier's own collision-group
 * filtering. It replaces the hard-coded "always compute contacts" default
 * with the `RprPairFilter` return convention: a negative result rejects the
 * pair (no contacts, no events), `0` detects contacts without impulses and a
 * positive result computes rigid-body impulses.
 *
 * `callback` must be `0` (which unregisters, exactly like
 * [`world_clear_contact_pair_filter_callback`]) or the address of a function
 * with exactly this signature:
 *
 * ```text
 * unsafe extern "C" fn(
 *     user_data: *mut c_void,   // the `user_data` argument passed here
 *     collider1: u64,           // packed handle of the pair's first collider
 *     collider2: u64,           // packed handle of the pair's second collider
 *     rigid_body1: u64,         // packed handle; 0 when the collider has no parent body
 *     rigid_body2: u64,
 *     position1: *const Vec3,   // world translation of body 1; null when absent
 *     position2: *const Vec3,
 * ) -> i32                     // < 0 reject, 0 detect only, > 0 solve
 * ```
 *
 * The callback sees POD values only — no reference into the physics world —
 * and MUST NOT call back into any gate-taking FFI entry (`query_*`,
 * `world_step`, mutations): the call is refused with `ERR_UNSUPPORTED`
 * rather than producing undefined behaviour. Record the decision and apply
 * it after `world_step` returns.
 *
 * Registering stamps `ActiveHooks::FILTER_CONTACT_PAIRS` on every collider
 * of this world (rapier consults the hook only for pairs where at least one
 * collider carries the bit); the next `world_step` applies the bit and the
 * collider count is watched afterwards, so colliders inserted while the
 * filter is registered are covered too. Registering a filter replaces the
 * default "two non-dynamic bodies never contact" shortcut for the pairs it
 * accepts.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer fails with `ERR_NULL_POINTER`. `callback` must be `0` or the
 * address of a function with the exact signature above, and it (plus
 * `user_data`) must stay valid for the whole registration lifetime.
 */
void world_set_contact_pair_filter_callback(struct WorldHandle *world,
                                            uintptr_t callback,
                                            uintptr_t user_data);

/**
 * Register an external intersection-pair filter callback (s219).
 *
 * Same contract as [`world_set_contact_pair_filter_callback`]: the callback
 * has the exact same signature and runs inside `pipeline.step` on the
 * physics thread, but the return value is read as a predicate — any positive
 * result accepts the pair (a sensor intersection is computed), zero or a
 * negative result rejects it. Registering stamps
 * `ActiveHooks::FILTER_INTERSECTION_PAIR` on every collider of the world.
 *
 * # Safety
 *
 * Same contract as [`world_set_contact_pair_filter_callback`].
 */
void world_set_intersection_pair_filter_callback(struct WorldHandle *world,
                                                 uintptr_t callback,
                                                 uintptr_t user_data);

/**
 * Register an external contact-modification callback (s219).
 *
 * The callback runs on the physics thread inside `pipeline.step`, once per
 * contact manifold, after the internal Coulomb friction law (so the values
 * it receives already include that law's friction). It may replace the
 * manifold's aggregate properties before the solver runs, following the
 * rapier C bindings' `RprModifyContacts` contract. Invalid values (a
 * non-finite or zero normal, a negative or non-finite coefficient) leave
 * the manifold unchanged.
 *
 * `callback` must be `0` (which unregisters, exactly like
 * [`world_clear_contact_modification_callback`]) or the address of a
 * function with exactly this signature:
 *
 * ```text
 * unsafe extern "C" fn(
 *     user_data: *mut c_void,       // the `user_data` argument passed here
 *     collider1: u64,               // packed handle of the pair's first collider
 *     collider2: u64,
 *     rigid_body1: u64,             // packed handle; 0 when the collider has no parent body
 *     rigid_body2: u64,
 *     contact_count: u32,           // solver contacts in this manifold
 *     penetration: f64,             // deepest separation (negative while overlapping)
 *     normal: *mut Vec3,            // in/out world-space contact normal
 *     friction: *mut f64,           // in/out combined friction coefficient
 *     restitution: *mut f64,        // in/out combined restitution coefficient
 *     manifold_user_data: *mut u32, // in/out per-manifold persistent slot
 *     discard_contacts: *mut Bool,  // in/out; TRUE drops every solver contact
 * )
 * ```
 *
 * The callback sees POD values only and MUST NOT call back into any
 * gate-taking FFI entry (`query_*`, `world_step`, mutations): the call is
 * refused with `ERR_UNSUPPORTED`. Registering stamps
 * `ActiveHooks::MODIFY_SOLVER_CONTACTS` on every collider of the world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer fails with `ERR_NULL_POINTER`. `callback` must be `0` or the
 * address of a function with the exact signature above, and it (plus
 * `user_data`) must stay valid for the whole registration lifetime.
 */
void world_set_contact_modification_callback(struct WorldHandle *world,
                                             uintptr_t callback,
                                             uintptr_t user_data);

/**
 * Unregister the external contact-pair filter and restore the default
 * contact-pair behaviour.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer is a no-op.
 */
void world_clear_contact_pair_filter_callback(struct WorldHandle *world);

/**
 * Unregister the external intersection-pair filter and restore the default
 * intersection behaviour.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer is a no-op.
 */
void world_clear_intersection_pair_filter_callback(struct WorldHandle *world);

/**
 * Unregister the external contact-modification callback. The internal
 * Coulomb friction law (when enabled) keeps applying afterwards.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer is a no-op.
 */
void world_clear_contact_modification_callback(struct WorldHandle *world);

/**
 * Allocate a collision-event ring buffer of `capacity` records.
 * Events will be written here during `world_step` instead of (or in addition to)
 * the legacy Vec queue.  Java drains the ring buffer at its own pace.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`.
 * Init-time only: must be called before `world_step` runs on any thread and
 * with no concurrent event-ring FFI calls on the same world.  The producer
 * cache is an `UnsafeCell`; violations of this contract are caught at runtime
 * and fail with `ERR_UNSUPPORTED` (see the `events` module docs).
 */
struct Bool world_init_collision_event_ring(struct WorldHandle *world, uint32_t capacity);

/**
 * Allocate a contact-force-event ring buffer.
 *
 * # Safety
 *
 * Same init-time-only contract as `world_init_collision_event_ring`.
 */
struct Bool world_init_contact_force_event_ring(struct WorldHandle *world, uint32_t capacity);

/**
 * Drain the collision-event ring buffer into `out_events`.
 * Returns the number of events drained.  This is the **only** FFI call needed
 * per frame after init — no more count-then-allocate-then-read cycles.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`;
 * `out_events` must point to writable memory for `capacity`
 * `CollisionEventRecord` elements (`0 < capacity <= MAX_OUTPUT_CAPACITY`).
 * May run concurrently with `world_step` (SPSC drain), but only from a
 * single consumer thread.
 */
uint32_t world_drain_collision_event_ring(const struct WorldHandle *world,
                                          struct CollisionEventRecord *out_events,
                                          uint32_t capacity);

/**
 * Drain the contact-force-event ring buffer.
 *
 * # Safety
 *
 * Same contract as `world_drain_collision_event_ring`, with
 * `ContactForceEventRecord` output elements.
 */
uint32_t world_drain_contact_force_event_ring(const struct WorldHandle *world,
                                              struct ContactForceEventRecord *out_events,
                                              uint32_t capacity);

/**
 * Get the current number of events in the collision ring buffer (cheap, no lock).
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer returns 0.
 */
uint32_t world_collision_event_ring_len(const struct WorldHandle *world);

/**
 * Get the current number of events in the contact-force ring buffer.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer returns 0.
 */
uint32_t world_contact_force_event_ring_len(const struct WorldHandle *world);

/**
 * Get ring buffer statistics (capacity, occupancy, drops, wraps).
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`;
 * `out_stats` must point to writable memory for one `EventRingBufferStats`.
 * Null pointers fail with `ERR_NULL_POINTER`.
 */
struct Bool world_collision_event_ring_stats(const struct WorldHandle *world,
                                             struct EventRingBufferStats *out_stats);

/**
 * Get contact-force ring buffer statistics.
 *
 * # Safety
 *
 * Same contract as `world_collision_event_ring_stats`.
 */
struct Bool world_contact_force_event_ring_stats(const struct WorldHandle *world,
                                                 struct EventRingBufferStats *out_stats);

/**
 * Clear both ring buffers and reset drop counters.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer is a no-op.
 */
void world_clear_event_rings(struct WorldHandle *world);

/**
 * Register a collision-event callback.
 *
 * `callback` is a C function pointer (zero = unregister).
 * `user_data` is passed through unchanged to each invocation.
 * Returns an opaque handle for later unregistration.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`.
 * `callback` must be `0` ("unset") or the address of a function with the
 * exact `CollisionEventFn` signature that stays valid while registered.
 * Init-time only: must be called before `world_step` runs on any thread and
 * with no concurrent event-ring/callback FFI calls on the same world.  The
 * producer cache is an `UnsafeCell`; violations of this contract are caught
 * at runtime and fail with `ERR_UNSUPPORTED` (see the `events` module docs).
 *
 * # Callback re-entrancy
 *
 * The callback is invoked from inside `pipeline.step` while the physics
 * thread holds the exclusive side of the world gate. The callback MUST NOT
 * call any `query_*` / `world_step` / mutation FFI on this world: the call is
 * refused with `ERR_UNSUPPORTED` — record the event and process it after
 * `world_step` returns. See the `events` module docs ("Callback re-entrancy
 * contract") for the full list.
 */
EventCallbackHandle world_register_collision_callback(struct WorldHandle *world,
                                                      uintptr_t callback,
                                                      uintptr_t user_data);

/**
 * Register a contact-force-event callback.
 *
 * # Safety
 *
 * Same init-time-only contract as `world_register_collision_callback`;
 * `callback` must be `0` ("unset") or the address of a function with the
 * exact `ContactForceEventFn` signature that stays valid while registered.
 */
EventCallbackHandle world_register_contact_force_callback(struct WorldHandle *world,
                                                          uintptr_t callback,
                                                          uintptr_t user_data);

/**
 * Unregister a previously registered callback by its handle.
 * Passing 0 or an invalid handle is a no-op.
 *
 * # Safety
 *
 * Same init-time-only contract as `world_register_collision_callback`.
 */
void world_unregister_callback(struct WorldHandle *world, EventCallbackHandle handle);

/**
 * Set the event dispatch mode.
 *
 * - `Poll` (0): legacy Vec queue only (default).
 * - `Callback` (1): registered callbacks only.
 * - `Both` (2): ring buffer + callbacks.
 *
 * # Safety
 *
 * Same init-time-only contract as `world_init_collision_event_ring`.
 */
struct Bool world_set_event_dispatch_mode(struct WorldHandle *world, uint32_t mode);

/**
 * Set (or disable) the solar-wind dynamic-pressure force law on a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer fails with `ERR_NULL_POINTER`.
 */
struct Bool world_set_solar_wind_pressure_law(struct WorldHandle *world,
                                              struct SolarWindPressureLaw law);

/**
 * `u8`-returning variant of `world_set_solar_wind_pressure_law`.
 *
 * # Safety
 *
 * Same contract as `world_set_solar_wind_pressure_law`.
 */
uint8_t world_set_solar_wind_pressure_law_flag(struct WorldHandle *world,
                                               struct SolarWindPressureLaw law);

/**
 * Clear the solar-wind pressure law on a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer is a no-op.
 */
void world_clear_solar_wind_pressure_law(struct WorldHandle *world);

/**
 * Set (or disable) the Chandrasekhar dynamical-friction force law on a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer fails with `ERR_NULL_POINTER`.
 */
struct Bool world_set_dynamical_friction_law(struct WorldHandle *world,
                                             struct DynamicalFrictionLaw law);

/**
 * `u8`-returning variant of `world_set_dynamical_friction_law`.
 *
 * # Safety
 *
 * Same contract as `world_set_dynamical_friction_law`.
 */
uint8_t world_set_dynamical_friction_law_flag(struct WorldHandle *world,
                                              struct DynamicalFrictionLaw law);

/**
 * Clear the dynamical-friction law on a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer is a no-op.
 */
void world_clear_dynamical_friction_law(struct WorldHandle *world);

/**
 * Set (or disable) the MOND-corrected gravity force law on a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer fails with `ERR_NULL_POINTER`.
 */
struct Bool world_set_mond_gravity_law(struct WorldHandle *world, struct MonDGravityLaw law);

/**
 * `u8`-returning variant of `world_set_mond_gravity_law`.
 *
 * # Safety
 *
 * Same contract as `world_set_mond_gravity_law`.
 */
uint8_t world_set_mond_gravity_law_flag(struct WorldHandle *world, struct MonDGravityLaw law);

/**
 * Clear the MOND gravity law on a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer is a no-op.
 */
void world_clear_mond_gravity_law(struct WorldHandle *world);

/**
 * Set (or disable) the Eddington-limited radiation-pressure force law on
 * a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer fails with `ERR_NULL_POINTER`.
 */
struct Bool world_set_eddington_radiation_pressure_law(struct WorldHandle *world,
                                                       struct EddingtonRadiationPressureLaw law);

/**
 * `u8`-returning variant of `world_set_eddington_radiation_pressure_law`.
 *
 * # Safety
 *
 * Same contract as `world_set_eddington_radiation_pressure_law`.
 */
uint8_t world_set_eddington_radiation_pressure_law_flag(struct WorldHandle *world,
                                                        struct EddingtonRadiationPressureLaw law);

/**
 * Clear the Eddington radiation-pressure law on a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer is a no-op.
 */
void world_clear_eddington_radiation_pressure_law(struct WorldHandle *world);

/**
 * Set (or disable) the X-ray disc bolometric irradiation force law on a
 * world.  See `XrayIrradiationLaw` doc for parameter semantics.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer fails with `ERR_NULL_POINTER`.
 */
struct Bool world_set_xray_irradiation_law(struct WorldHandle *world,
                                           struct XrayIrradiationLaw law);

/**
 * `u8`-returning variant of `world_set_xray_irradiation_law`.
 *
 * # Safety
 *
 * Same contract as `world_set_xray_irradiation_law`.
 */
uint8_t world_set_xray_irradiation_law_flag(struct WorldHandle *world,
                                            struct XrayIrradiationLaw law);

/**
 * Clear the X-ray irradiation law on a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer is a no-op.
 */
void world_clear_xray_irradiation_law(struct WorldHandle *world);

/**
 * Set (or disable) the pulsar magnetic-dipole torque law on a world.
 * See `PulsarMagneticDipoleLaw` doc for parameter semantics.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer fails with `ERR_NULL_POINTER`.
 */
struct Bool world_set_pulsar_magnetic_dipole_law(struct WorldHandle *world,
                                                 struct PulsarMagneticDipoleLaw law);

/**
 * `u8`-returning variant of `world_set_pulsar_magnetic_dipole_law`.
 *
 * # Safety
 *
 * Same contract as `world_set_pulsar_magnetic_dipole_law`.
 */
uint8_t world_set_pulsar_magnetic_dipole_law_flag(struct WorldHandle *world,
                                                  struct PulsarMagneticDipoleLaw law);

/**
 * Clear the pulsar magnetic-dipole torque law on a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer is a no-op.
 */
void world_clear_pulsar_magnetic_dipole_law(struct WorldHandle *world);

/**
 * Set (or disable) the Jeans-escape drag force law on a world.
 * See `JeansEscapeLaw` doc for parameter semantics.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer fails with `ERR_NULL_POINTER`.
 */
struct Bool world_set_jeans_escape_law(struct WorldHandle *world, struct JeansEscapeLaw law);

/**
 * `u8`-returning variant of `world_set_jeans_escape_law`.
 *
 * # Safety
 *
 * Same contract as `world_set_jeans_escape_law`.
 */
uint8_t world_set_jeans_escape_law_flag(struct WorldHandle *world, struct JeansEscapeLaw law);

/**
 * Clear the Jeans-escape drag law on a world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer returned by `world_create`; a null
 * pointer is a no-op.
 */
void world_clear_jeans_escape_law(struct WorldHandle *world);

/**
 * Consumes all active slots in the force queue and applies forces to Rapier bodies.
 *
 * # Safety
 * - `world` must be a valid `WorldHandle` from `rigid_body_world_create`.
 * - `queue` must point to a valid `ForceQueueHeader` allocated by Java with
 *   matching `capacity`, `stride`, and sufficient trailing memory for bitmap + payload.
 * - Java must be the sole producer; Rust (this call) is the sole consumer.
 * - The queue memory must remain valid for the duration of this call.
 */
uint32_t rigid_body_consume_force_queue(struct WorldHandle *world, struct ForceQueueHeader *queue);

/**
 * # Safety
 *
 * `out_report` may be null or must point to writable space for one
 * `FluidForceReport`.
 */
struct Bool fluid_estimate_aabb_forces(struct FluidVolume fluid,
                                       struct Vec3 body_center,
                                       struct Vec3 body_half_extents,
                                       double body_volume,
                                       struct Vec3 body_linvel,
                                       struct Vec3 body_angvel,
                                       struct FluidForceReport *out_report);

/**
 * # Safety
 *
 * `world` must be a valid world handle; `out_report` may be null or must
 * point to writable space for one `FluidForceReport`.
 */
struct Bool fluid_apply_aabb_forces(struct WorldHandle *world,
                                    RigidBodyHandleRaw body_handle,
                                    struct FluidVolume fluid,
                                    struct Vec3 body_half_extents,
                                    double body_volume,
                                    struct Bool wake_up,
                                    struct FluidForceReport *out_report);

/**
 * # Safety
 *
 * `world` must be a valid world handle; `out_report` may be null or must
 * point to writable space for one `FluidForceReport`.
 */
uint8_t fluid_apply_aabb_forces_flag(struct WorldHandle *world,
                                     RigidBodyHandleRaw body_handle,
                                     struct FluidVolume fluid,
                                     struct Vec3 body_half_extents,
                                     double body_volume,
                                     struct Bool wake_up,
                                     struct FluidForceReport *out_report);

/**
 * # Safety
 *
 * `out_report` must point to writable space for one `NavierStokesReport`.
 */
struct Bool fluid_navier_stokes_simplified_step(struct Vec3 velocity,
                                                struct Vec3 advection,
                                                struct Vec3 pressure_gradient,
                                                struct Vec3 laplacian_velocity,
                                                struct Vec3 external_acceleration,
                                                double density,
                                                double kinematic_viscosity,
                                                double dt,
                                                struct NavierStokesReport *out_report);

/**
 * Evaluates the SPH poly6 kernel for a distance and smoothing radius.
 *
 * # Safety
 *
 * This function takes no pointers; all inputs are passed by value and there
 * are no safety requirements on the caller.
 */
double fluid_sph_poly6_kernel(double distance, double smoothing_radius);

/**
 * # Safety
 *
 * `out_gradient` must point to writable space for one `Vec3`.
 */
struct Bool fluid_sph_spiky_gradient(struct Vec3 offset,
                                     double smoothing_radius,
                                     struct Vec3 *out_gradient);

/**
 * Evaluates the Laplacian of the SPH viscosity kernel for a distance and
 * smoothing radius.
 *
 * # Safety
 *
 * This function takes no pointers; all inputs are passed by value and there
 * are no safety requirements on the caller.
 */
double fluid_sph_viscosity_laplacian(double distance, double smoothing_radius);

/**
 * # Safety
 *
 * `particles` must point to `particle_count` `SphParticle` values (or be
 * null when `particle_count` is 0); `out_density` must point to writable
 * space for one `f64`. `particle_count` above 1 048 576 is rejected with
 * `ERR_CAPACITY` instead of being walked.
 */
struct Bool fluid_sph_estimate_density(struct Vec3 position,
                                       const struct SphParticle *particles,
                                       uint32_t particle_count,
                                       double smoothing_radius,
                                       double *out_density);

/**
 * # Safety
 *
 * `particles` must point to `particle_count` `SphParticle` values (or be
 * null when `particle_count` is 0); `out_report` must point to writable
 * space for one `SphForceReport`. `particle_count` above 1 048 576 is
 * rejected with `ERR_CAPACITY` instead of being walked.
 */
struct Bool fluid_sph_estimate_forces(struct SphParticle particle,
                                      const struct SphParticle *particles,
                                      uint32_t particle_count,
                                      double smoothing_radius,
                                      double gas_constant,
                                      double rest_density,
                                      double viscosity,
                                      double surface_tension,
                                      struct SphForceReport *out_report);

/**
 * Computes the static pressure from a Bernoulli-equation total pressure.
 *
 * # Safety
 *
 * This function takes no pointers; all inputs are passed by value and there
 * are no safety requirements on the caller.
 */
double fluid_bernoulli_pressure(double total_pressure,
                                double density,
                                double velocity,
                                double gravity,
                                double elevation);

/**
 * # Safety
 *
 * `out_report` must point to writable space for one `BernoulliReport`.
 */
struct Bool fluid_bernoulli_report(double pressure,
                                   double density,
                                   double velocity,
                                   double gravity,
                                   double elevation,
                                   struct BernoulliReport *out_report);

/**
 * Create an SPH fluid world and return its id (the `Vec` index in
 * `PhysicsWorld.fluids`). Returns `u32::MAX` on error.
 *
 * * `gravity_x/y/z` constant body acceleration (finite).
 * * `smoothing_radius` SPH kernel cutoff `h` (`> 0`).
 * * `gas_constant` equation-of-state stiffness `k` (`>= 0`, finite).
 * * `rest_density` target density `ρ₀` (`> 0`).
 * * `viscosity` dynamic viscosity `μ` (`>= 0`).
 * * `surface_tension` cohesion coefficient `σ` (`>= 0`).
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
uint32_t fluid_create(struct WorldHandle *world,
                      double gravity_x,
                      double gravity_y,
                      double gravity_z,
                      double smoothing_radius,
                      double gas_constant,
                      double rest_density,
                      double viscosity,
                      double surface_tension);

/**
 * Append a particle to a fluid and return its particle index (`u32::MAX` on
 * error). `mass` must be `> 0`.
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
uint32_t fluid_add_particle(struct WorldHandle *world,
                            uint32_t id,
                            double x,
                            double y,
                            double z,
                            double vx,
                            double vy,
                            double vz,
                            double mass);

/**
 * Number of particles in a fluid (`u32::MAX` for an unknown id).
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
uint32_t fluid_particle_count(const struct WorldHandle *world, uint32_t id);

/**
 * Read a particle's position/velocity/density into the out pointers (any of
 * which may be null to skip). Returns `Bool::TRUE` on success.
 *
 * # Safety
 * `world` must be a valid world pointer; `out_*` must be null or point to
 * writable `Vec3` / `f64` space.
 */
struct Bool fluid_get_particle(const struct WorldHandle *world,
                               uint32_t id,
                               uint32_t index,
                               struct Vec3 *out_pos,
                               struct Vec3 *out_vel,
                               double *out_density);

/**
 * Advance a fluid by `dt` seconds (`> 0`). Returns `Bool::TRUE` on success.
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool fluid_step(struct WorldHandle *world, uint32_t id, double dt);

/**
 * Enable or disable rigid-body collision coupling for an SPH fluid.
 *
 * When `enabled` is `Bool::TRUE`, one dynamic `Ball` collider (radius
 * `particle_radius`) is created per particle and registered in the world's
 * collision-proxy table (`fluid_proxies`); `world_step` then syncs particle
 * poses into these proxies before the rigid step and reads the contacted poses
 * back afterwards, so the fluid is blocked/stacked by terrain and other rigid
 * bodies (and by its own particles, maintaining incompressibility). When
 * `Bool::FALSE`, any existing proxies are removed.
 *
 * Unlike soft-body proxies, fluid proxies keep the default (all-groups) collision
 * filter so particles collide with each other and with rigid bodies.
 *
 * Returns `Bool::TRUE` on success.
 *
 * # Safety
 * `world` must be a valid world pointer returned by `world_create`.
 */
struct Bool fluid_enable_collision(struct WorldHandle *world,
                                   uint32_t id,
                                   double particle_radius,
                                   struct Bool enabled);

/**
 * # Safety
 *
 * `out_report` must point to writable space for one `StressIntensityReport`.
 */
struct Bool fracture_stress_intensity_factor(double stress,
                                             double crack_length,
                                             double geometry_factor,
                                             double fracture_toughness,
                                             struct StressIntensityReport *out_report);

/**
 * # Safety
 *
 * `out_report` must point to writable space for one `GriffithReport`.
 */
struct Bool fracture_griffith_criterion(double stress,
                                        double crack_length,
                                        struct FractureMaterial material,
                                        struct GriffithReport *out_report);

/**
 * # Safety
 *
 * `cycle_counts` and `cycles_to_failure` must each point to `count` `f64`
 * values; `out_report` must point to writable space for one
 * `MinerDamageReport`.
 */
struct Bool fracture_miner_damage(const double *cycle_counts,
                                  const double *cycles_to_failure,
                                  uint32_t count,
                                  struct MinerDamageReport *out_report);

/**
 * # Safety
 *
 * `out_report` must point to writable space for one `SnCurveReport`.
 */
struct Bool fracture_sn_curve_life(double stress_amplitude,
                                   double coefficient,
                                   double exponent,
                                   double endurance_limit,
                                   struct SnCurveReport *out_report);

/**
 * # Safety
 *
 * `out_report` must point to writable space for one `FractureEnergyReport`.
 */
struct Bool fracture_energy_release(double strain_energy,
                                    double new_surface_area,
                                    double surface_energy,
                                    double kinetic_energy,
                                    struct FractureEnergyReport *out_report);

/**
 * # Safety
 *
 * `out_report` must point to writable space for one `FractureModeReport`.
 */
struct Bool fracture_mode_from_stress(double tensile_stress,
                                      double shear_stress,
                                      double compressive_stress,
                                      struct FractureModeReport *out_report);

/**
 * # Safety
 *
 * `world` must be a valid world handle; `fragments` must point to
 * `fragment_count` `FractureFragmentDesc` values; `out_body_handles` must
 * point to writable space for `capacity` body handles; `out_joint_handles`
 * must point to writable space for `capacity` joint handles when
 * `connect_fragments` is non-zero; `out_report` may be null or must point
 * to writable space for one `FractureReplaceReport`.
 */
struct Bool world_replace_body_with_fracture_fragments(struct WorldHandle *world,
                                                       RigidBodyHandleRaw source_body,
                                                       const struct FractureFragmentDesc *fragments,
                                                       uint32_t fragment_count,
                                                       struct Bool connect_fragments,
                                                       struct Bool remove_source,
                                                       RigidBodyHandleRaw *out_body_handles,
                                                       ImpulseJointHandleRaw *out_joint_handles,
                                                       uint32_t capacity,
                                                       struct FractureReplaceReport *out_report);

/**
 * Create a fracture mesh body from a rigid body and pre-defined fragments.
 *
 * The body is inserted into the world as a normal rigid body; the fragments
 * are stored for later use when fracture is triggered. Returns a stable id,
 * or `u32::MAX` on error.
 *
 * # Safety
 *
 * `world` must be a valid world pointer. `fragments` must point to
 * `fragment_count` valid descriptors.
 */
uint32_t fracture_mesh_body_create(struct WorldHandle *world,
                                   struct ShapeDesc shape,
                                   struct Vec3 translation,
                                   const struct FractureFragmentDesc *fragments,
                                   uint32_t fragment_count,
                                   struct FractureMaterial material,
                                   struct Bool connect_fragments);

/**
 * Create a fracture mesh body whose fragments are generated by Voronoi
 * pre-splitting.
 *
 * Instead of requiring hand-authored fragment descriptors, the caller
 * supplies an AABB (in the body's local space) and a set of seed points; the
 * Voronoi cell of each seed (clipped to the AABB, bisected against every
 * other seed) is box-fitted into a `FractureFragmentDesc`. `edge_shrink` is
 * a fraction in `[0.0, 0.5)` removed from each side of every fragment's
 * half-extents so adjacent fragments start with a gap instead of
 * interpenetrating (0.0 keeps the exact cell AABB). Fragment
 * `initial_velocity` starts at zero (inherited from the source body at
 * trigger time) and `density` at 0 (inherited from the material). Duplicate
 * seeds are merged and degenerate cells skipped; at least one valid cell is
 * required. Returns a stable id, or `u32::MAX` on error.
 *
 * # Safety
 *
 * `world` must be a valid world pointer. `seeds` must point to
 * `seed_count` valid `Vec3`s. `seed_count` is bounded by the same
 * `MAX_FRACTURE_MESH_PARTS` limit the fragment list obeys: the seed buffer is
 * walked before the generated fragments are checked, so an unbounded count
 * would read past the end of the caller's allocation.
 */
uint32_t fracture_mesh_body_create_with_voronoi(struct WorldHandle *world,
                                                struct ShapeDesc shape,
                                                struct Vec3 translation,
                                                struct Vec3 aabb_min,
                                                struct Vec3 aabb_max,
                                                const struct Vec3 *seeds,
                                                uint32_t seed_count,
                                                struct FractureMaterial material,
                                                struct Bool connect_fragments,
                                                double edge_shrink);

/**
 * Manually trigger fracture for a fracture mesh body.
 *
 * The original body is replaced by its pre-defined fragments. Returns `true`
 * on success, `false` on error.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool fracture_mesh_body_trigger(struct WorldHandle *world, uint32_t id);

/**
 * Set the fracture trigger mode for a fracture mesh body.
 *
 * Trigger modes: `0` = manual (`fracture_mesh_body_trigger` only), `1` =
 * stress intensity (auto-fractures when `fracture_mesh_body_set_stress`
 * reports stress ≥ `threshold`), `2` = Griffith (energy criterion, same
 * threshold form), `3` = fatigue (auto-fractures once accumulated fatigue
 * damage reaches 1.0).
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool fracture_mesh_body_set_trigger(struct WorldHandle *world,
                                           uint32_t id,
                                           uint32_t mode,
                                           double threshold);

/**
 * Set the fracture trigger mode to stress intensity (convenience wrapper
 * around `fracture_mesh_body_set_trigger` with mode `1`).
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool fracture_mesh_body_set_trigger_stress(struct WorldHandle *world,
                                                  uint32_t id,
                                                  double threshold);

/**
 * Report the current stress intensity for a fracture mesh body.
 *
 * Stores the value (readable for diagnostics via the trigger state) and
 * auto-fractures the body when the trigger mode is `StressIntensity` or
 * `Griffith` and the reported stress reaches the configured threshold.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool fracture_mesh_body_set_stress(struct WorldHandle *world, uint32_t id, double stress);

/**
 * Update fatigue damage for a fracture mesh body.
 *
 * Accumulates fatigue damage; when damage reaches 1.0, the body fractures
 * automatically if the trigger mode is `Fatigue`.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool fracture_mesh_body_add_fatigue_damage(struct WorldHandle *world,
                                                  uint32_t id,
                                                  double damage);

/**
 * Check if a fracture mesh body has fractured.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool fracture_mesh_body_is_fractured(struct WorldHandle *world, uint32_t id);

/**
 * Remove a fracture mesh body from the world.
 *
 * If the body has not yet fractured, removes the original rigid body.
 * If already fractured, this is a no-op (fragments are independent bodies).
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool fracture_mesh_body_remove(struct WorldHandle *world, uint32_t id);

/**
 * Enable automatic impact damage for a fracture mesh body.
 *
 * From then on, every `world_step` accumulates the solver contact impulse
 * (N·s) this body exchanges through any of its colliders, scaled by
 * `scale`, into the body's impact damage; once the accumulated damage
 * reaches `threshold` the body auto-fractures (same path as the manual
 * trigger: source body replaced by its fragment set). Disabling after the
 * fact is not supported —pass a huge `threshold` to effectively neutralize.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool fracture_mesh_body_enable_impact_damage(struct WorldHandle *world,
                                                    uint32_t id,
                                                    double scale,
                                                    double threshold);

/**
 * Read the accumulated impact damage of a fracture mesh body.
 *
 * Writes the current value to `out_damage` (always allowed, even after the
 * body has fractured —the value then stays at its trigger-time level).
 *
 * # Safety
 *
 * `world` must be a valid world pointer; `out_damage` must point to
 * writable memory for one `f64`.
 */
struct Bool fracture_mesh_body_get_impact_damage(struct WorldHandle *world,
                                                 uint32_t id,
                                                 double *out_damage);

/**
 * B2: turn this step's contact-force events into fracture stress and trigger automatic
 * fracture (closed loop).
 *
 * Complementary to `accumulate_impact_damage` (the solver's accumulated-impulse path,
 * called automatically every step inside `world_step`): this entry point consumes
 * `contact_force_events` (the event path, using `max_force_magnitude` as the stress
 * proxy — it reflects the peak normal force at a single contact, which is closer to
 * fracture mechanics' stress-intensity semantics). The host calls it once after
 * `world_step`:
 *
 * 1. collect all of this step's contact-force events and map them through "event
 *    endpoint collider → owning rigid body → registered fracture body", taking the
 *    maximum `max_force_magnitude` per fracture body;
 * 2. `stress = peak force × scale`, written into `current_stress_intensity`;
 * 3. fracture bodies whose trigger mode is StressIntensity/Griffith and whose stress is
 *    at or above the threshold fracture on the spot (exactly the same trigger path as
 *    the manual `fracture_mesh_body_set_stress`).
 *
 * Returns the number of fracture bodies broken by this call; a non-null `out_ids`
 * receives their ids (at most `out_cap`). After consuming, the legacy contact-force
 * event queue is cleared (single-consumer semantics).
 *
 * # Safety
 * `world` must be a valid world pointer; `out_ids` (if non-null) must be writable for
 * `out_cap` `u32`s.
 */
uint32_t world_auto_fracture_from_contact_forces(struct WorldHandle *world,
                                                 double scale,
                                                 uint32_t *out_ids,
                                                 uint32_t out_cap);

/**
 * Link (or unlink) a fracture mesh body's debris routing to a granular body.
 *
 * Once linked, triggering the fracture (manually or via any auto trigger)
 * turns every fragment whose largest half-extent is below
 * `size_threshold` into one DEM grain spawned at the fragment's world
 * centre with the source body's linear velocity; fragments at or above the
 * threshold keep becoming rigid fragment bodies. Pass `granular_id ==
 * u32::MAX` to unlink (the remaining parameters are ignored).
 *
 * Grain mass/radius are caller-chosen (the link does not derive them from
 * the fragment volume); grain spawn is best-effort —a link naming a
 * granular body destroyed before the trigger silently falls back to rigid
 * fragments for those pieces.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool fracture_mesh_body_link_granular_debris(struct WorldHandle *world,
                                                    uint32_t id,
                                                    uint32_t granular_id,
                                                    double size_threshold,
                                                    double grain_mass,
                                                    double grain_radius);

/**
 * Whether a GPU library is loaded and answered the ABI version check.
 *
 * Returns `Bool::TRUE` when a device can be created at all, `Bool::FALSE`
 * otherwise; the reasons are in [`last_failure`] and in the error slot
 * (`ERR_UNSUPPORTED`).
 */
struct Bool gpu_available(void);

/**
 * Register a GPU library the search order would miss.
 *
 * `path` is UTF-8 path bytes and is **not** NUL terminated; `len` is their
 * length. The library is opened, verified (ABI version, then every symbol of the
 * contract) and made the preferred one. A registration that fails leaves a
 * library that is already loaded and working untouched, so this is safe to call
 * with a path a host is not sure about.
 *
 * Returns `Bool::TRUE` on success, `Bool::FALSE` with the error slot set
 * otherwise: `ERR_NULL_POINTER` for a null path, `ERR_INVALID_ARGUMENT` for an
 * empty or non-UTF-8 one, `ERR_NOT_FOUND` for a path that is not a file, and
 * `ERR_UNSUPPORTED` for a file that cannot be loaded or is refused.
 *
 * # Safety
 *
 * `path` must be null or readable for `len` bytes.
 */
struct Bool gpu_register_library(const uint8_t *path, uintptr_t len);

/**
 * Register a GPU library from an image held in memory.
 *
 * `bytes`/`len` is the image and `name`/`name_len` a UTF-8 name used only to make
 * the temporary file recognisable (it is sanitised, so it cannot steer the path).
 * The image is written to a uniquely named file under the system temporary
 * directory - a shared library can only be mapped from a file - and that file is
 * deliberately left in place, because it stays mapped for the rest of the
 * process. See [`loader::register_library_bytes`].
 *
 * Returns `Bool::TRUE` on success, `Bool::FALSE` with the error slot set
 * otherwise, with the same codes as [`gpu_register_library`].
 *
 * # Safety
 *
 * `bytes` must be null or readable for `len` bytes; `name` must be null or
 * readable for `name_len` bytes.
 */
struct Bool gpu_register_library_bytes(const uint8_t *bytes,
                                       uintptr_t len,
                                       const uint8_t *name,
                                       uintptr_t name_len);

/**
 * Copy the loaded library's own display name into `buf`.
 *
 * The contract is the one every `*_copy_*` entry of this crate uses: the return
 * value is the number of bytes the caller needs **including** the terminating
 * NUL, a `capacity` of `0` only reports that length, and a short buffer is
 * truncated and still terminated. `0` with `ERR_UNSUPPORTED` means no GPU library
 * is loaded.
 *
 * # Safety
 *
 * `buf` must be null or writable for `capacity` bytes.
 */
int32_t gpu_copy_backend_name(uint8_t *buf, uint32_t capacity);

/**
 * Create a DEM granular body and return its id (the `Vec` index in
 * `PhysicsWorld.granular_bodies`). Returns `u32::MAX` on error.
 *
 * `gravity` is the body acceleration for every particle (typically the
 * world's gravity, so a granular pile falls like everything else).
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint32_t granular_create(struct WorldHandle *world,
                         struct Vec3 gravity,
                         double particle_radius,
                         double normal_stiffness,
                         double normal_damping,
                         double friction,
                         double tangential_damping);

/**
 * Append a particle to a granular body. Returns the particle index or
 * `u32::MAX` on error.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint32_t granular_add_particle(struct WorldHandle *world,
                               uint32_t id,
                               double x,
                               double y,
                               double z,
                               double vx,
                               double vy,
                               double vz,
                               double mass,
                               double radius);

/**
 * Number of particles in a granular body. Returns `u32::MAX` for an unknown
 * id.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint32_t granular_particle_count(const struct WorldHandle *world, uint32_t id);

/**
 * Batch-read granular particle positions + velocities into `out_pos` /
 * `out_vel` (each with `capacity` slots). Either out-pointer may be null to
 * skip that channel. Returns the real particle count (callers retry with a
 * bigger buffer when `capacity` is short). Null world / unknown id → `0`.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `out_pos` / `out_vel` must
 * be null or point to writable memory for `capacity` values each.
 */
uint32_t granular_read_particles(const struct WorldHandle *world,
                                 uint32_t id,
                                 struct Vec3 *out_pos,
                                 struct Vec3 *out_vel,
                                 uint32_t capacity);

/**
 * Manually advance one granular body by `dt`. `world_step` already ticks
 * every granular body —this is for callers that want a custom substep loop.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool granular_step(struct WorldHandle *world, uint32_t id, double dt);

/**
 * Link voxel digging to grain spawning: from now on, digging a solid cell
 * out of any voxel collider (`collider_voxel_edit` with `solid = 0`, or a
 * `soft_body_voxel_dig` that propagates to the collider grid) spawns one
 * grain of `grain_mass` / `grain_radius` at the cell's world centre into the
 * granular body `dig_grain_body`. Pass `dig_grain_body = u32::MAX` to unlink.
 *
 * Returns `Bool::FALSE` (and changes nothing) when `dig_grain_body` is not
 * `u32::MAX` and does not name an existing granular body.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool granular_link_voxel_dig(struct WorldHandle *world,
                                    uint32_t dig_grain_body,
                                    double grain_mass,
                                    double grain_radius);

/**
 * Query the current voxel-dig → grain-spawn link. Returns `Bool::TRUE` when
 * linked (writing the body id / mass / radius through the non-null out
 * pointers), `Bool::FALSE` when unlinked or the world is null.
 *
 * # Safety
 *
 * All out pointers may be null; `world` must be a valid world pointer or null.
 */
struct Bool granular_get_voxel_dig_link(const struct WorldHandle *world,
                                        uint32_t *out_body,
                                        double *out_mass,
                                        double *out_radius);

/**
 * Enable/disable rigid-body collision coupling for a granular body (Phase 38,
 * mirroring `fluid_enable_collision`): when enabled, every particle gets a
 * dynamic proxy `RigidBody` (gravity_scale 0 —the DEM integrator applies
 * gravity itself) plus a `Ball` collider of `particle_radius`. `world_step`
 * then syncs particle poses into the proxies before the rigid step, reads the
 * contacted poses back after it, and only then runs the DEM integrator —so
 * grains pile up on voxel terrain / rigid bodies instead of falling through.
 *
 * Enabling again re-syncs the proxy set to the current particle count (new
 * particles get proxies). Disabling destroys the proxies; the particles keep
 * their last synced poses.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool granular_enable_collision(struct WorldHandle *world,
                                      uint32_t id,
                                      double particle_radius,
                                      struct Bool enabled);

/**
 * Create a hair system attached to a rigid body.
 *
 * Returns a stable id, or `u32::MAX` on error.
 *
 * # Safety
 *
 * `world` must be a valid world pointer. `strands` must point to
 * `strand_count` valid descriptors.
 */
uint32_t hair_system_create(struct WorldHandle *world,
                            RigidBodyHandleRaw attached_body,
                            const struct HairStrandDesc *strands,
                            uint32_t strand_count);

/**
 * Build the hair strands (creates the actual soft bodies).
 *
 * This is called after `hair_system_create` to instantiate the hair geometry.
 * Returns `true` on success.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool hair_system_build(struct WorldHandle *world, uint32_t id);

/**
 * Set wind force for a hair system.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool hair_system_set_wind(struct WorldHandle *world, uint32_t id, struct Vec3 wind);

/**
 * Set gravity scale for a hair system.
 *
 * `scale = 0.0` disables gravity for hair (e.g., underwater hair).
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool hair_system_set_gravity_scale(struct WorldHandle *world, uint32_t id, double scale);

/**
 * Remove a hair system from the world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool hair_system_remove(struct WorldHandle *world, uint32_t id);

/**
 * Query the soft-body id backing a hair strand (for particle read-out, e.g.
 * rendering). Only valid after `hair_system_build`.
 *
 * Returns the `SoftBodyId.0`, or `u32::MAX` on error.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
uint32_t hair_system_strand_soft_body(struct WorldHandle *world,
                                      uint32_t id,
                                      uint32_t strand_index);

/**
 * Enable the lock-free ingress with `capacity` slots (rounded up to a power of
 * two).
 *
 * While it is enabled, `rigid_body_add_force` / `rigid_body_add_torque` no
 * longer take the world gate: they queue a command that the next `world_step`
 * applies. Disable it to get the immediate, gate-taking behaviour back.
 *
 * Returns `FALSE` for a null world (`ERR_NULL_POINTER`), a pointer that is not a
 * live `world_create` handle (`ERR_INVALID_ARGUMENT`), or a capacity outside
 * `1..=MAX_INGRESS_SLOTS` (`ERR_INVALID_ARGUMENT`).
 *
 * # Safety
 * `world` must be a pointer returned by `world_create` or null.
 */
struct Bool world_ingress_enable(struct WorldHandle *world, uint32_t capacity);

/**
 * Disable the lock-free ingress. Commands already queued are still applied by
 * the next step; further force writes take the gate again.
 *
 * Returns `FALSE` for a null world (`ERR_NULL_POINTER`), a pointer that is not a
 * live `world_create` handle, or a nested call (`ERR_INVALID_ARGUMENT` /
 * `ERR_UNSUPPORTED`, reported by the world accessor).
 *
 * # Safety
 * `world` must be a valid world pointer and must not be stepped concurrently.
 */
struct Bool world_ingress_disable(struct WorldHandle *world);

/**
 * Ingress counters: `queued`, `applied`, `dropped` (ring full), `rejected`
 * (bad handle or non-finite value at drain). Lock-free; reads the shell only.
 *
 * # Safety
 * `world` must be a pointer returned by `world_create` or null.
 */
uint32_t world_ingress_stats(const struct WorldHandle *world,
                             uint64_t *queued,
                             uint64_t *applied,
                             uint64_t *dropped,
                             uint64_t *rejected);

/**
 * Commands queued but not yet applied. Lock-free.
 *
 * # Safety
 * `world` must be a pointer returned by `world_create` or null.
 */
uint32_t world_ingress_pending(const struct WorldHandle *world);

/**
 * Create a rope body along the straight span `start → end`.
 *
 * Returns the new `SoftBodyId` (as `u32`), or `u32::MAX` with the
 * thread-local error slot set to an `ERR_*` code on failure. The rope
 * integrates automatically in `world_step` — no separate stepping call is
 * needed.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null (null reports
 * `ERR_NULL_POINTER` and returns `u32::MAX`). No other pointers are
 * dereferenced; `desc` is passed by value.
 */
uint32_t soft_rope_create(struct WorldHandle *world, struct RopeDesc desc);

/**
 * Create a rope knot system.
 *
 * Returns a stable id, or `u32::MAX` on error.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
uint32_t rope_knot_create(struct WorldHandle *world,
                          uint32_t pattern,
                          uint32_t strand_count,
                          const struct Vec3 *control_points,
                          uint32_t control_point_count,
                          double radius,
                          double stiffness,
                          double self_friction,
                          double density);

/**
 * Build the rope knot geometry (creates the per-strand soft bodies and their
 * collision proxies).
 *
 * Returns `true` on success.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool rope_knot_build(struct WorldHandle *world,
                            uint32_t id,
                            struct Vec3 start,
                            struct Vec3 end);

/**
 * Set wind force for a rope knot system.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool rope_knot_set_wind(struct WorldHandle *world, uint32_t id, struct Vec3 wind);

/**
 * Remove a rope knot system from the world.
 *
 * Tears down the per-strand collision proxies before removing the soft
 * bodies themselves.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool rope_knot_remove(struct WorldHandle *world, uint32_t id);

/**
 * Query the soft-body id backing a knot strand (for particle read-out, e.g.
 * rendering). Braids own one soft body per strand; knots and custom patterns
 * own a single one. Only valid after `rope_knot_build`.
 *
 * Returns the `SoftBodyId.0`, or `u32::MAX` on error.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
uint32_t rope_knot_strand_soft_body(struct WorldHandle *world, uint32_t id, uint32_t strand_index);

/**
 * Creates a joint builder of the given type and returns an owned pointer to it.
 *
 * # Safety
 *
 * No pointers are dereferenced. The returned pointer is owned by the caller and
 * must be released with `joint_builder_destroy` (or consumed by
 * `world_insert_impulse_joint`). Invalid parameters fail with
 * `ERR_INVALID_ARGUMENT` and return null.
 */
struct JointBuilderHandle *joint_builder_create(uint32_t joint_type,
                                                struct Vec3 axis_or_primary,
                                                double b,
                                                double c);

/**
 * # Safety
 *
 * `builder` must be a pointer returned by `joint_builder_create` (or null, which is a
 * no-op). Ownership is transferred to Rust and the pointer must not be used after
 * this call. A builder that was already inserted or destroyed is rejected with
 * `ERR_INVALID_ARGUMENT` and left untouched.
 */
void joint_builder_destroy(struct JointBuilderHandle *builder);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by `joint_builder_create` and must
 * remain alive for the duration of the call.
 */
void joint_builder_set_contacts_enabled(struct JointBuilderHandle *builder, struct Bool enabled);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by `joint_builder_create` and must
 * remain alive for the duration of the call.
 */
void joint_builder_set_local_anchor1(struct JointBuilderHandle *builder, struct Vec3 anchor);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by `joint_builder_create` and must
 * remain alive for the duration of the call.
 */
void joint_builder_set_local_anchor2(struct JointBuilderHandle *builder, struct Vec3 anchor);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by `joint_builder_create` and must
 * remain alive for the duration of the call.
 */
void joint_builder_set_limits(struct JointBuilderHandle *builder,
                              uint32_t axis,
                              double min,
                              double max);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by `joint_builder_create` and must
 * remain alive for the duration of the call.
 */
void joint_builder_set_motor_velocity(struct JointBuilderHandle *builder,
                                      uint32_t axis,
                                      double target_vel,
                                      double factor);

/**
 * # Safety
 *
 * `builder` must be a valid pointer returned by `joint_builder_create` and must
 * remain alive for the duration of the call.
 */
void joint_builder_set_motor_position(struct JointBuilderHandle *builder,
                                      uint32_t axis,
                                      double target_pos,
                                      double stiffness,
                                      double damping);

/**
 * # Safety
 *
 * `world` must be a valid world pointer. `builder` must be a pointer returned by
 * `joint_builder_create`; its ownership is consumed by this call even when the
 * insert itself fails (a null pointer is the only input left alone), so the
 * caller must not destroy it afterwards.
 */
ImpulseJointHandleRaw world_insert_impulse_joint(struct WorldHandle *world,
                                                 RigidBodyHandleRaw body1,
                                                 RigidBodyHandleRaw body2,
                                                 struct JointBuilderHandle *builder,
                                                 struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a valid world pointer and must remain alive for the duration of
 * the call.
 */
struct Bool world_remove_impulse_joint(struct WorldHandle *world,
                                       ImpulseJointHandleRaw handle,
                                       struct Bool wake_up);

/**
 * Create a Rapier GenericJoint with `locked` as a JointAxesMask bitmask.
 */
struct GenericJointBuilderHandle *generic_joint_builder_create(uint64_t locked);

void generic_joint_builder_destroy(struct GenericJointBuilderHandle *builder);

void generic_joint_builder_set_contacts_enabled(struct GenericJointBuilderHandle *builder,
                                                struct Bool enabled);

void generic_joint_builder_set_local_anchor1(struct GenericJointBuilderHandle *builder,
                                             struct Vec3 anchor);

void generic_joint_builder_set_local_anchor2(struct GenericJointBuilderHandle *builder,
                                             struct Vec3 anchor);

void generic_joint_builder_set_limits(struct GenericJointBuilderHandle *builder,
                                      uint32_t axis,
                                      double min,
                                      double max);

/**
 * ForceBased position motor with stiffness/damping, plus optional max force
 * (call `generic_joint_builder_set_motor_max_force` afterwards).
 */
void generic_joint_builder_set_motor_position(struct GenericJointBuilderHandle *builder,
                                              uint32_t axis,
                                              double target_pos,
                                              double stiffness,
                                              double damping);

void generic_joint_builder_set_motor_max_force(struct GenericJointBuilderHandle *builder,
                                               uint32_t axis,
                                               double max_force);

ImpulseJointHandleRaw world_insert_generic_joint(struct WorldHandle *world,
                                                 RigidBodyHandleRaw body1,
                                                 RigidBodyHandleRaw body2,
                                                 struct GenericJointBuilderHandle *builder,
                                                 struct Bool wake_up);

/**
 * Read one joint-space coordinate (rad/m) of an impulse joint.
 */
struct Bool world_joint_axis_state(struct WorldHandle *world,
                                   ImpulseJointHandleRaw joint,
                                   uint32_t axis,
                                   double *out_angle);

/**
 * Read the stored limits of an impulse joint.
 *
 * `out` receives `JOINT_LIMITS_OUT_LEN` `f64` values, written only on success:
 *
 * | index | meaning |
 * |---|---|
 * | `0` | `limit_axes` bitmask: bit `i` set means axis `i` is limited |
 * | `1 + 2 * i` | `limits[i].min` |
 * | `2 + 2 * i` | `limits[i].max` |
 *
 * Axes use the C ABI order: `0` = LinX, `1` = LinY, `2` = LinZ, `3` = AngX,
 * `4` = AngY, `5` = AngZ. Slots whose mask bit is clear still hold a value the
 * solver ignores, so a caller must test the mask instead of reading a default
 * range as a real limit.
 *
 * The fork stores each joint type's single limit pair on a fixed slot no matter
 * which axis the MPS builder was given, and that slot is what this getter
 * reports:
 *
 * * revolute -> AngX (the builder's principal axis lives in the local frames,
 *   not in a different limit slot);
 * * prismatic -> LinX;
 * * rope -> LinX, `[0, max_dist]` from the constructor
 *   (`joint_builder_set_limits` is ignored for this type);
 * * wheel -> LinY, `[0, rest_length]` from the constructor (`set_limits` is
 *   ignored);
 * * spherical -> the axis passed to `joint_builder_set_limits`;
 * * fixed and spring -> no limit bit at all (`set_limits` is ignored).
 *
 * Returns `JOINT_LIMITS_OUT_LEN` when the table was written, and 0 for a null
 * world, a null `out`, or an unknown joint (the error slot says which).
 *
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null. `out` must
 * be writable for `JOINT_LIMITS_OUT_LEN` `f64` values, or null.
 */
uint32_t world_joint_limits_out(const struct WorldHandle *world,
                                ImpulseJointHandleRaw joint,
                                double *out);

/**
 * Read the stored motors of an impulse joint.
 *
 * `out` receives `JOINT_MOTOR_OUT_LEN` `f64` values, written only on success:
 *
 * | index | meaning |
 * |---|---|
 * | `0` | `motor_axes` bitmask: bit `i` set means axis `i` is motorised |
 * | `1 + 6 * i` | `target_pos` |
 * | `2 + 6 * i` | `target_vel` |
 * | `3 + 6 * i` | `stiffness` |
 * | `4 + 6 * i` | `damping` |
 * | `5 + 6 * i` | `max_force` |
 * | `6 + 6 * i` | `model`: 0 = acceleration-based, 1 = force-based |
 *
 * Axes use the C ABI order (LinX, LinY, LinZ, AngX, AngY, AngZ); rows whose mask
 * bit is clear hold ignored defaults. `model` is not a motor parameter the MPS
 * builders take, but it decides how `stiffness`/`damping` are interpreted, so it
 * is reported next to them.
 *
 * The fork collapses the builder's `factor` argument of
 * `joint_builder_set_motor_velocity` into `damping`: a velocity motor is stored
 * as `stiffness = 0`, `damping = factor`, `target_vel = target`, and it leaves
 * `target_pos` untouched. A position motor is stored as `target_vel = 0`,
 * `target_pos = target`, `stiffness`/`damping` as given.
 *
 * Which axis a builder call lands on follows the same rule as
 * `world_joint_limits_out`: revolute -> AngX, prismatic -> LinX, rope -> LinX,
 * spring -> LinX (force-based, from the constructor), wheel -> LinY
 * (force-based, from the constructor), spherical -> the requested axis, fixed ->
 * no motor bit. `world_joint_set_motor` always writes the requested axis and
 * forces `model` to 1.
 *
 * Returns `JOINT_MOTOR_OUT_LEN` when the table was written, and 0 for a null
 * world, a null `out`, or an unknown joint (the error slot says which).
 *
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null. `out` must
 * be writable for `JOINT_MOTOR_OUT_LEN` `f64` values, or null.
 */
uint32_t world_joint_motor_out(const struct WorldHandle *world,
                               ImpulseJointHandleRaw joint,
                               double *out);

/**
 * Update a ForceBased position motor at runtime.
 */
struct Bool world_joint_set_motor(struct WorldHandle *world,
                                  ImpulseJointHandleRaw joint,
                                  uint32_t axis,
                                  double target,
                                  double stiffness,
                                  double damping,
                                  double max_force);

/**
 * Batch update ForceBased position motors: one call for many (joint, axis).
 */
struct Bool world_batch_set_motor(struct WorldHandle *world,
                                  uint32_t count,
                                  const uint64_t *joints,
                                  const uint32_t *axes,
                                  const double *targets,
                                  const double *stiffness,
                                  const double *damping,
                                  const double *max_forces);

/**
 * Batch read joint-space coordinates (rad/m) for many (joint, axis) pairs.
 */
struct Bool world_batch_joint_axis_state(const struct WorldHandle *world,
                                         uint32_t count,
                                         const uint64_t *joints,
                                         const uint32_t *axes,
                                         double *out);

/**
 * Move a joint axis toward a target, limiting the coordinate change to `max_step`.
 *
 * This adjusts the connected subtree's pose directly. It bounds the movement per
 * call but does not model motor forces or allow external loads to oppose the move.
 *
 * Returns TRUE when the joint was found.
 */
struct Bool world_joint_step_to_capped(struct WorldHandle *world,
                                       ImpulseJointHandleRaw joint,
                                       uint32_t axis,
                                       double target,
                                       double max_step);

/**
 * Connect two rigid bodies with a multibody joint (the equations-of-motion variant) and return the handle; `u64::MAX` = failure.
 *
 * # Safety
 * `world` / `builder` must be valid pointers; after the call the builder's ownership transfers to this function.
 */
uint64_t world_insert_multibody_joint(struct WorldHandle *world,
                                      RigidBodyHandleRaw body1,
                                      RigidBodyHandleRaw body2,
                                      struct JointBuilderHandle *builder,
                                      struct Bool wake_up);

/**
 * Set the spring motor of a multibody joint (target angle + stiffness).
 */
struct Bool world_multibody_joint_set_motor(struct WorldHandle *world,
                                            uint64_t handle,
                                            uint32_t axis,
                                            double target,
                                            double stiffness);

/**
 * Set the **torque limit** `[N·m]` or **force limit** `[N]` of one axis of a multibody joint.
 *
 * The generalized force produced by the spring, `−k·(q − rest) − c·v`, is clamped to
 * `±max_force` before it reaches the solver. This corresponds to the `max_force`
 * argument of `world_joint_set_motor` on the impulse-joint side and is a capability
 * the multibody path was missing.
 *
 * # Why it is needed
 *
 * A real motor's available torque is a **function of speed**, not a constant. Without
 * this limit a caller can only "pick a stiffness and pray", and cannot express "this
 * motor produces at most this much force at this speed". With it, the caller computes
 * the envelope every step from the [`mps_formula::motors`] model and writes it in, so
 * the nine motor models apply to both joint paths at once.
 *
 * `max_force = f64::MAX` means no limit (the default). `max_force = 0` makes that axis
 * produce no force at all while keeping the spring parameters — cheaper than removing
 * the joint and rebuilding it.
 *
 * # Safety
 *
 * `world` must be a pointer returned by `world_create` and not yet destroyed.
 */
struct Bool world_multibody_joint_set_max_force(struct WorldHandle *world,
                                                uint64_t handle,
                                                uint32_t axis,
                                                double max_force);

/**
 * The `u8`-returning variant; semantics as in [`world_multibody_joint_set_max_force`].
 *
 * # Safety
 *
 * Same as [`world_multibody_joint_set_max_force`].
 */
uint8_t world_multibody_joint_set_max_force_flag(struct WorldHandle *world,
                                                 uint64_t handle,
                                                 uint32_t axis,
                                                 double max_force);

/**
 * Read the torque/force limit of one axis of a multibody joint; returns `NaN` on failure.
 *
 * # Safety
 *
 * `world` must be a pointer returned by `world_create` and not yet destroyed.
 */
double world_multibody_joint_get_max_force(struct WorldHandle *world,
                                           uint64_t handle,
                                           uint32_t axis);

/**
 * Read the **generalized velocity** `[rad/s]` or `[m/s]` of one axis of a multibody joint; returns `NaN` on failure.
 *
 * This is the **authoritative** velocity of a multibody-driven body: every step the
 * solver overwrites the body's `vels` with the generalized velocity, so the `angvel`
 * read back from the body may already have been overwritten. To compute the envelope
 * through `torque_at_speed(ω)` of [`mps_formula::motors`], ω must be read here.
 *
 * # Safety
 *
 * `world` must be a pointer returned by `world_create` and not yet destroyed.
 */
double world_multibody_joint_get_velocity(struct WorldHandle *world,
                                          uint64_t handle,
                                          uint32_t axis);

/**
 * Set the damping coefficient of a multibody joint's spring (`F = −k(q − rest) − c·v`).
 *
 * It is independent of `stiffness`. The spring itself already carries an implicit
 * `−k·dt·v` term (required by backward-Euler consistency), which pins its damping at
 * `c = k`: raising the stiffness automatically raises the damping, so a "high damping,
 * low stiffness" braking behaviour cannot be requested on its own.
 *
 * `damping = 0` restores the pre-change behaviour (bit-identical). `damping` must be
 * finite and `>= 0`.
 *
 * # Why this is a "brake" and not just another servo
 *
 * A servo (`k > 0`) can only drive the joint towards a target angle: when the caller
 * lets go without writing a target, the spring keeps pulling the joint back to the
 * last angle written, so the body oscillates around the target. Pure damping
 * (`k = 0, c > 0`) has no target angle and only drains angular velocity, so the joint
 * really stops.
 *
 * # Safety
 *
 * `world` must be a pointer returned by `world_create` and not yet destroyed.
 */
struct Bool world_multibody_joint_set_spring_damping(struct WorldHandle *world,
                                                     uint64_t handle,
                                                     uint32_t axis,
                                                     double damping);

/**
 * The `u8`-returning variant; semantics as in [`world_multibody_joint_set_spring_damping`].
 *
 * # Safety
 *
 * Same as [`world_multibody_joint_set_spring_damping`].
 */
uint8_t world_multibody_joint_set_spring_damping_flag(struct WorldHandle *world,
                                                      uint64_t handle,
                                                      uint32_t axis,
                                                      double damping);

/**
 * Put one axis of a multibody joint into the "brake" state: turn the position
 * stiffness off and keep only damping.
 *
 * Equivalent to `set_motor(target, 0.0)` + `set_spring_damping(damping)`; it is one
 * entry point because both steps must happen together — turning off only the stiffness
 * lets the joint drift freely, and adding only damping still lets the spring pull the
 * joint back to the old target.
 *
 * `damping <= 0` means no braking (back to free), in which case the stiffness is
 * cleared as well.
 *
 * # Safety
 *
 * `world` must be a pointer returned by `world_create` and not yet destroyed.
 */
struct Bool world_multibody_joint_brake(struct WorldHandle *world,
                                        uint64_t handle,
                                        uint32_t axis,
                                        double damping);

/**
 * The `u8`-returning variant; semantics as in [`world_multibody_joint_brake`].
 *
 * # Safety
 *
 * Same as [`world_multibody_joint_brake`].
 */
uint8_t world_multibody_joint_brake_flag(struct WorldHandle *world,
                                         uint64_t handle,
                                         uint32_t axis,
                                         double damping);

/**
 * Read the generalized coordinate (angle or displacement) of a multibody joint on `axis`.
 *
 * For a body attached to a multibody, `rigid_body_get_angvel` is **not** the
 * authoritative state: `multibody::update_velocities` overwrites `bodies.vels` with the
 * solver result every step. To observe whether braking took effect, the joint's own
 * coordinate has to be read — that is this entry point.
 *
 * Returns `NaN` on failure. Success is judged the normal way for
 * `world_multibody_joint_get_coordinate`: an `f64` return type cannot carry an error
 * code, so the caller reads `abi_last_error_code`.
 *
 * # Safety
 *
 * `world` must be a pointer returned by `world_create` and not yet destroyed.
 */
double world_multibody_joint_get_coordinate(struct WorldHandle *world,
                                            uint64_t handle,
                                            uint32_t axis);

/**
 * Remove a multibody joint.
 */
struct Bool world_remove_multibody_joint(struct WorldHandle *world,
                                         uint64_t handle,
                                         struct Bool wake_up);

/**
 * Stores the table on one world **and** publishes it to the process-global slot.
 *
 * The per-world copy is what makes islands independent (two servers in one
 * process each keep their own materials through
 * [`world_terrain_collider_builder_create`]). The process-global copy is the one
 * read by the published, world-less [`terrain_collider_builder_create`], so a
 * host that pushes its table here can keep using the legacy builder instead of
 * receiving "global material tables are not set".
 *
 * The global slot is process-wide and last-writer-wins: after several worlds
 * have called this, the legacy builder sees the most recently published table.
 * Multi-world hosts that need isolation must build through
 * [`world_terrain_collider_builder_create`].
 *
 * Additive companion to [`set_global_tables`]: the published
 * `set_global_tables(pointer)` signature stays as it is.
 *
 * # Safety
 *
 * `world` must be a pointer from `world_create` and not yet destroyed;
 * `pointer` must address a readable block with the layout above.
 */
struct Bool world_set_global_tables(struct WorldHandle *world, const uint8_t *pointer);

/**
 * Builds collider builders straight from a snapshot in memory owned by Java (no rigid body attached).
 *
 * The material table comes from the process-global slot: either the published
 * [`set_global_tables`] or [`world_set_global_tables`] publishes it there. The
 * slot is process-wide and last-writer-wins, so multi-world hosts that need
 * per-world materials use [`world_terrain_collider_builder_create`].
 *
 * # Safety
 *
 * `data` must address at least `len` readable bytes and stay valid for the duration of one call.
 */
struct ColliderBuilderHandle *terrain_collider_builder_create(const uint8_t *data,
                                                              uintptr_t len);

/**
 * Builds the terrain collider from **this world's** material table.
 *
 * Additive companion to [`terrain_collider_builder_create`]: the published
 * entry point keeps its signature and the global table, while a host that runs
 * several worlds calls this one after [`world_set_global_tables`] so each world
 * uses its own materials.
 *
 * # Safety
 *
 * `world` must come from `world_create` and not yet be destroyed; `data` must
 * address at least `len` readable bytes and stay valid for the duration of one
 * call.
 */
struct ColliderBuilderHandle *world_terrain_collider_builder_create(const struct WorldHandle *world,
                                                                    const uint8_t *data,
                                                                    uintptr_t len);

/**
 * Reserve the mirror buffer and enable lock-free pose reads for `world`.
 *
 * `capacity` is the maximum number of bodies the mirror will carry; bodies
 * beyond it are skipped and counted in the `overflow` word of
 * `world_mirror_stats`. Call it before the first step (it takes the world gate,
 * so it blocks while a step runs).
 *
 * Returns `FALSE` for a null/stale world, a zero capacity, or a capacity above
 * `MAX_MIRROR_BODIES`.
 *
 * # Safety
 * `world` must be a pointer returned by `world_create` or null.
 */
struct Bool world_mirror_enable(struct WorldHandle *world, uint32_t capacity);

/**
 * Turn the mirror off. Subsequent reads report `ERR_UNSUPPORTED`; the reserved
 * buffer stays allocated (it is never freed, see the module docs).
 *
 * # Safety
 * `world` must be a valid world pointer and must not be stepped concurrently.
 */
struct Bool world_mirror_disable(struct WorldHandle *world);

/**
 * Read a body pose from the published mirror **without taking the world gate**,
 * so the call returns immediately even while `world_step` is running.
 *
 * Writes `translation.xyz` followed by `rotation.wijk` into `out_values` and
 * returns `7`. Returns `0` when the mirror is disabled or the body is not in the
 * snapshot (see [`BodyMirror::read_pose`]).
 *
 * Returns `0` and sets the thread-local error slot for a null `world`
 * (`ERR_NULL_POINTER`), a null output buffer (`ERR_NULL_POINTER`), a capacity
 * below 7 (`ERR_INVALID_ARGUMENT`), a disabled mirror or a body absent from the
 * snapshot (`ERR_UNSUPPORTED`). The slot is cleared on success — the same
 * contract as [`world_mirror_pose_blend`].
 *
 * # Safety
 * `world` must be a pointer returned by `world_create` or null. `out_values`
 * must point to at least `capacity` writable `f64` values.
 */
uint32_t world_body_pose_mirror(const struct WorldHandle *world,
                                uint64_t body_handle,
                                double *out_values,
                                uint32_t capacity);

/**
 * Read a body pose interpolated between the two most recent mirror ticks,
 * **without taking the world gate**.
 *
 * `alpha` picks the moment between the previous publish (the pose the last
 * step started from) and the current one (the pose the last step ended at):
 * `0.0` returns the previous tick, `1.0` the current tick, and values in
 * between a linear translation plus a shortest-arc quaternion slerp that is
 * renormalised to unit length. `alpha` is clamped to `[0, 1]` first, so a
 * render clock that runs slightly past either end never extrapolates a pose
 * that was not simulated. A body without a usable previous-tick sample (first
 * frame after insertion, a reused arena slot, capacity overflow, or a skipped
 * publish) returns its current pose for every `alpha`.
 *
 * Writes 7 `f64` — `translation.xyz` followed by `rotation.wxyz` — into
 * `out_values` after checking `capacity >= 7`, and returns `7`. Returns `0`
 * and sets the thread-local error slot for a null `world`
 * (`ERR_NULL_POINTER`), a null output buffer (`ERR_NULL_POINTER`), a capacity
 * below 7 or a non-finite `alpha` (`ERR_INVALID_ARGUMENT`), a disabled mirror
 * or a body absent from the snapshot (`ERR_UNSUPPORTED`). The error slot is
 * cleared on success.
 *
 * # Concurrency
 *
 * This is the same lock-free seqlock read as [`world_body_pose_mirror`]: it
 * never blocks on `world_step`, retries while a publish is in flight, and
 * returns `0` instead of a torn pose when a step keeps cutting in for the
 * whole retry budget. A host that blends a whole frame should read
 * `world_mirror_tick`, read one pose per body, then read the tick again and
 * repeat the frame when it moved, so all bodies come from the same pair of
 * ticks.
 *
 * # Safety
 * `world` must be a pointer returned by `world_create` or null. `out_values`
 * must point to at least `capacity` writable `f64` values.
 */
uint32_t world_mirror_pose_blend(const struct WorldHandle *world,
                                 uint64_t body_handle,
                                 double alpha,
                                 double *out_values,
                                 uint32_t capacity);

/**
 * Tick of the last completed mirror publish, or `0` when the mirror is off.
 * Also lock-free.
 *
 * # Safety
 * `world` must be a pointer returned by `world_create` or null.
 */
uint64_t world_mirror_tick(const struct WorldHandle *world);

/**
 * Bodies carried by the last publish, and how many were dropped because the
 * scene outgrew the reserved capacity. Lock-free.
 *
 * # Safety
 * `world` must be a pointer returned by `world_create` or null.
 */
uint32_t world_mirror_stats(const struct WorldHandle *world, uint64_t *overflow);

/**
 * Computes the Lennard-Jones potential at `distance` for well depth `epsilon`
 * and size parameter `sigma`; returns `NaN` with `ERR_INVALID_ARGUMENT` on
 * invalid parameters.
 *
 * # Safety
 *
 * This function takes no pointers and transfers no ownership; it is always
 * safe to call.
 */
double molecular_lennard_jones_potential(double distance, double epsilon, double sigma);

/**
 * # Safety
 *
 * `out_force` must be null or point to a valid, writable `Vec3`.
 */
struct Bool molecular_lennard_jones_force(struct Vec3 displacement,
                                          double epsilon,
                                          double sigma,
                                          double softening,
                                          struct Vec3 *out_force);

/**
 * Computes the Coulomb potential between `charge_a` and `charge_b` at
 * `distance`; returns `NaN` with `ERR_INVALID_ARGUMENT` on invalid parameters.
 *
 * # Safety
 *
 * This function takes no pointers and transfers no ownership; it is always
 * safe to call.
 */
double molecular_coulomb_potential(double distance,
                                   double charge_a,
                                   double charge_b,
                                   double coulomb_constant,
                                   double relative_permittivity);

/**
 * # Safety
 *
 * `out_force` must be null or point to a valid, writable `Vec3`.
 */
struct Bool molecular_coulomb_force(struct Vec3 displacement,
                                    double charge_a,
                                    double charge_b,
                                    double coulomb_constant,
                                    double relative_permittivity,
                                    double softening,
                                    struct Vec3 *out_force);

/**
 * # Safety
 *
 * `out_report` must be null or point to a valid, writable `MolecularPairReport`.
 */
struct Bool molecular_pair_interaction(struct MolecularParticle particle_a,
                                       struct MolecularParticle particle_b,
                                       struct MolecularForceLaw law,
                                       struct MolecularPairReport *out_report);

/**
 * # Safety
 *
 * `world` must be null or a valid world handle. `out_report` must be null or
 * point to a valid, writable `MolecularPairReport`.
 */
struct Bool molecular_apply_pair_forces(struct WorldHandle *world,
                                        RigidBodyHandleRaw body_a,
                                        RigidBodyHandleRaw body_b,
                                        struct MolecularParticle particle_a,
                                        struct MolecularParticle particle_b,
                                        struct MolecularForceLaw law,
                                        struct Bool wake_up,
                                        struct MolecularPairReport *out_report);

/**
 * # Safety
 *
 * Same pointer contract as `molecular_apply_pair_forces`.
 */
uint8_t molecular_apply_pair_forces_flag(struct WorldHandle *world,
                                         RigidBodyHandleRaw body_a,
                                         RigidBodyHandleRaw body_b,
                                         struct MolecularParticle particle_a,
                                         struct MolecularParticle particle_b,
                                         struct MolecularForceLaw law,
                                         struct Bool wake_up,
                                         struct MolecularPairReport *out_report);

/**
 * Returns the vacuum Coulomb constant (Coulomb's constant in vacuum).
 *
 * # Safety
 *
 * This function takes no pointers and transfers no ownership; it is always
 * safe to call.
 */
double molecular_vacuum_coulomb_constant(void);

/**
 * Return the number of weights the network layout requires.
 *
 * # Safety
 *
 * This function takes no pointers; any `u32` inputs are safe to pass.
 */
uint32_t neural_bounds_required_weight_count(uint32_t hidden_width, uint32_t hidden_layers);

/**
 * Create a collider builder whose shape is a neural-network-expanded bounds hull.
 *
 * # Safety
 *
 * `weights` must point to a readable buffer of `weight_count` `f64` values.
 * The returned pointer is owned by the caller and must be consumed or freed
 * through the collider-builder ABI.
 */
struct ColliderBuilderHandle *collider_builder_create_neural_bounds(struct NeuralBoundsDesc desc,
                                                                    const double *weights,
                                                                    uint32_t weight_count);

/**
 * Count the colliders intersecting a neural-bounds shape.
 *
 * # Safety
 *
 * `world` must be a valid world pointer, and `weights` must point to a
 * readable buffer of `weight_count` `f64` values.
 */
uint32_t query_intersect_neural_bounds_count(const struct WorldHandle *world,
                                             struct NeuralBoundsDesc desc,
                                             const double *weights,
                                             uint32_t weight_count,
                                             struct QueryFilterDesc filter);

/**
 * Count the colliders intersecting a neural-bounds shape with a default filter.
 *
 * # Safety
 *
 * `world` must be a valid world pointer, and `weights` must point to a
 * readable buffer of `weight_count` `f64` values.
 */
uint32_t query_intersect_neural_bounds_count_all(const struct WorldHandle *world,
                                                 struct NeuralBoundsDesc desc,
                                                 const double *weights,
                                                 uint32_t weight_count);

/**
 * Write the handles of colliders intersecting a neural-bounds shape.
 *
 * # Safety
 *
 * `world` must be a valid world pointer, `weights` must point to a readable
 * buffer of `weight_count` `f64` values, and `out_handles` must point to a
 * writable buffer of at least `capacity` handle elements.
 */
uint32_t query_intersect_neural_bounds(const struct WorldHandle *world,
                                       struct NeuralBoundsDesc desc,
                                       const double *weights,
                                       uint32_t weight_count,
                                       struct QueryFilterDesc filter,
                                       ColliderHandleRaw *out_handles,
                                       uint32_t capacity);

/**
 * Write the handles of colliders intersecting a neural-bounds shape with a
 * default filter.
 *
 * # Safety
 *
 * `world` must be a valid world pointer, `weights` must point to a readable
 * buffer of `weight_count` `f64` values, and `out_handles` must point to a
 * writable buffer of at least `capacity` handle elements.
 */
uint32_t query_intersect_neural_bounds_all(const struct WorldHandle *world,
                                           struct NeuralBoundsDesc desc,
                                           const double *weights,
                                           uint32_t weight_count,
                                           ColliderHandleRaw *out_handles,
                                           uint32_t capacity);

/**
 * Number of worker threads in the shared rayon pool used by mps-core's
 * parallel force fills, pairwise gravity, snapshot export, and rapier's own
 * parallel solver stages.
 *
 * Defaults to the machine's logical core count; see the `parallel` module
 * docs for the configuration knobs.
 */
uint32_t parallel_thread_count(void);

/**
 * Resize the shared rayon pool. Returns `true` on success; `false` when
 * `threads == 0` (`ERR_INVALID_ARGUMENT`) or the pool is already running
 * (`ERR_UNSUPPORTED` — set the count before the first parallel operation, or
 * via `RAYON_NUM_THREADS` at process start).
 *
 * # Safety
 *
 * No pointer parameters; safe to call from any thread.
 */
struct Bool parallel_set_thread_count(uint32_t threads);

/**
 * Select the pair-stage traversal mode of one fluid.
 *
 * `mode` is [`MPS_FLUID_STACK_MODE_PER_PARTICLE`] (one stack per particle; the
 * gather pass pushes the 27 neighbourhood cell slots and the force pass pops
 * them) or [`MPS_FLUID_STACK_MODE_PER_CELL`] (one parallel stack per cell, each
 * particle pushed once). Both modes produce the same physics — each pair
 * contributes to both of its particles exactly once, in a fixed order — and
 * differ only in which thread does the work and how often a cell list is
 * re-read.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool fluid_set_stack_mode(struct WorldHandle *world, uint32_t id, uint32_t mode);

/**
 * Read back the pair-stage traversal mode of one fluid
 * (`u32::MAX` for an unknown id).
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint32_t fluid_get_stack_mode(const struct WorldHandle *world, uint32_t id);

/**
 * Set every per-step kernel option of one fluid at once.
 *
 * * `stack_mode` — as [`fluid_set_stack_mode`].
 * * `cpu_simd` — use the explicit 4/8-wide kernels on the CPU path (default on).
 * * `cpu_parallel` — distribute the CPU pair stage over the worker threads
 *   (default on); the result is bit-identical either way.
 * * `skip_containment` — skip the per-step non-finite sweep. Only for trusted
 *   input: with it set, a `NaN` that enters the cloud is not quarantined.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool fluid_set_step_options(struct WorldHandle *world,
                                   uint32_t id,
                                   uint32_t stack_mode,
                                   struct Bool cpu_simd,
                                   struct Bool cpu_parallel,
                                   struct Bool skip_containment);

/**
 * Set the structural limits of one fluid's pipeline.
 *
 * * `max_particles` — hard cap on the cloud size (any backend); `0` means "no
 *   cap". A step whose cloud exceeds the cap is skipped instead of allocating.
 * * `max_cells_per_axis` — grid clamp per axis, so a single escaping particle
 *   cannot allocate a huge grid. Must be `> 0`.
 * * `max_cells` — total grid cell cap. Must be `> 0`.
 * * `max_pairs` — pair-list cap of one step (one of the two GPU budget inputs).
 *   Must be `> 0`.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool fluid_set_pipeline_limits(struct WorldHandle *world,
                                      uint32_t id,
                                      uint32_t max_particles,
                                      uint32_t max_cells_per_axis,
                                      uint32_t max_cells,
                                      uint32_t max_pairs);

/**
 * Set the GPU policy of one fluid: `MPS_FLUID_GPU_MODE_AUTO` probes a device on
 * the next step, `MPS_FLUID_GPU_MODE_OFF` never touches one.
 *
 * Switching back to `AUTO` is refused with `ERR_UNSUPPORTED` once a latch has
 * closed the GPU path (a per-fluid `fluid_disable_gpu`, a
 * `world_disable_fluid_gpu`, `particle_pipeline_disable_gpu_globally`, or
 * `RAPIER_GPU`).
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool fluid_set_gpu_mode(struct WorldHandle *world, uint32_t id, uint32_t mode);

/**
 * Read back the GPU policy of one fluid (`u32::MAX` for an unknown id).
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint32_t fluid_get_gpu_mode(const struct WorldHandle *world, uint32_t id);

/**
 * Set the particle count below which a fluid stays on the CPU even when a GPU is
 * available.
 *
 * The test is `particles < min_particles_for_gpu`, so `0` disables the threshold
 * (a GPU is used at any size) and a value above the cloud keeps it on the CPU.
 * The default is 512: a dispatch plus read-back costs roughly 0.1 ms, which
 * dominates a tiny cloud. Below the threshold the backend report names
 * `MPS_FLUID_GPU_UNAVAILABLE_TOO_FEW_PARTICLES`.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool fluid_set_gpu_threshold(struct WorldHandle *world,
                                    uint32_t id,
                                    uint32_t min_particles_for_gpu);

/**
 * Set which adapters a fluid may select.
 *
 * * `allow_software` — accept a software rasteriser (WARP, lavapipe,
 *   SwiftShader). Off by default: they usually lose to the CPU SIMD path.
 * * `reject_virtual` — never select a virtualised adapter (VDI, remote
 *   desktop). On by default: some of those drivers hang on compute dispatch.
 * * `allow_f32_on_f64` — accepted for source compatibility and ignored: the
 *   contract has no `f32` path, so a device that cannot compute in `f64` is
 *   refused instead of downgraded.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool fluid_set_gpu_adapter_policy(struct WorldHandle *world,
                                         uint32_t id,
                                         struct Bool allow_software,
                                         struct Bool reject_virtual,
                                         struct Bool allow_f32_on_f64);

/**
 * Permanently move one fluid to the CPU and release its device now.
 *
 * One-way: the latch is recorded on the world, so a later
 * [`fluid_set_gpu_mode`] with `MPS_FLUID_GPU_MODE_AUTO` is refused with
 * `ERR_UNSUPPORTED`.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool fluid_disable_gpu(struct WorldHandle *world, uint32_t id);

/**
 * Permanently move every fluid of a world to the CPU, including fluids created
 * afterwards.
 *
 * One-way, like [`fluid_disable_gpu`], and it also releases any device a fluid
 * already holds.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool world_disable_fluid_gpu(struct WorldHandle *world);

/**
 * Permanently disable GPU compute for the rest of the process.
 *
 * Idempotent, and there is deliberately no counterpart: a shipped simulation
 * must be able to trust that a stray configuration call cannot resurrect the GPU
 * path. Fluids already holding a device release it on their next step.
 *
 * # Safety
 *
 * No pointer parameters; safe to call from any thread.
 */
void particle_pipeline_disable_gpu_globally(void);

/**
 * `Bool::TRUE` when GPU compute has been disabled for this process.
 *
 * # Safety
 *
 * No pointer parameters; safe to call from any thread.
 */
struct Bool particle_pipeline_gpu_globally_disabled(void);

/**
 * Lane width of the SIMD kernels in this build (4 or 8; 1 when the target
 * vectorises nothing).
 *
 * # Safety
 *
 * No pointer parameters; safe to call from any thread.
 */
uint32_t particle_pipeline_lane_width(void);

/**
 * `Bool::TRUE` when this build has the explicit SIMD kernels compiled in.
 *
 * # Safety
 *
 * No pointer parameters; safe to call from any thread.
 */
struct Bool particle_pipeline_simd_available(void);

/**
 * Fill `out` with the statistics of the fluid's last step.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `out` must point to writable
 * space for one [`FluidPipelineStats`].
 */
struct Bool fluid_get_pipeline_stats(const struct WorldHandle *world,
                                     uint32_t id,
                                     struct FluidPipelineStats *out);

/**
 * Fill `out` with the backend of the fluid's last step and, when it was the CPU,
 * why it was not a GPU.
 *
 * The statistics of a fluid that never stepped name the CPU with reason
 * [`MPS_FLUID_GPU_OK`]: nothing has been decided yet.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `out` must point to writable
 * space for one [`FluidBackendReport`].
 */
struct Bool fluid_get_backend(const struct WorldHandle *world,
                              uint32_t id,
                              struct FluidBackendReport *out);

/**
 * Fill `out` with the identity of the GPU the fluid runs on.
 *
 * Returns `Bool::FALSE` with `ERR_UNSUPPORTED` when the last step did not run on
 * a GPU; the reasons are in [`fluid_get_backend`].
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `out` must point to writable
 * space for one [`FluidGpuDetails`].
 */
struct Bool fluid_get_gpu_details(const struct WorldHandle *world,
                                  uint32_t id,
                                  struct FluidGpuDetails *out);

/**
 * Copy the adapter name of the GPU the fluid runs on into `buf`.
 *
 * Returns the number of bytes the caller needs including the terminating NUL
 * (a short buffer is truncated and still terminated), or `0` with
 * `ERR_UNSUPPORTED` when the fluid has no device.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `buf` must be null or writable
 * for `capacity` bytes.
 */
uint32_t fluid_copy_gpu_name(const struct WorldHandle *world,
                             uint32_t id,
                             char *buf,
                             uint32_t capacity);

/**
 * Copy the driver description of the GPU the fluid runs on into `buf`, with the
 * same contract as [`fluid_copy_gpu_name`].
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `buf` must be null or writable
 * for `capacity` bytes.
 */
uint32_t fluid_copy_gpu_driver(const struct WorldHandle *world,
                               uint32_t id,
                               char *buf,
                               uint32_t capacity);

/**
 * Copy the human-readable reason of the fluid's CPU fallback into `buf`, with
 * the same contract as [`fluid_copy_gpu_name`].
 *
 * The text is empty (byte count 1) when the last step ran on a GPU or has not
 * happened yet.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `buf` must be null or writable
 * for `capacity` bytes.
 */
uint32_t fluid_copy_cpu_reason(const struct WorldHandle *world,
                               uint32_t id,
                               char *buf,
                               uint32_t capacity);

/**
 * Read the density and pressure of one particle alongside its pose.
 *
 * This is the same particle `fluid_get_particle` reads (the authoritative
 * array-of-structures cloud), plus the pressure that the SoA stage computes.
 * Any output pointer may be null to skip that value.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; every `out_*` pointer must be
 * null or point to writable space for its documented type.
 */
struct Bool fluid_read_particle_state(const struct WorldHandle *world,
                                      uint32_t id,
                                      uint32_t index,
                                      struct Vec3 *out_pos,
                                      struct Vec3 *out_vel,
                                      double *out_density,
                                      double *out_pressure);

/**
 * Copy one vector attribute of the SoA cloud into `out_xyz`.
 *
 * `attribute` selects the column: [`MPS_FLUID_SOA_POSITION`],
 * [`MPS_FLUID_SOA_VELOCITY`] or [`MPS_FLUID_SOA_ACCELERATION`]. `out_xyz`
 * receives `3 * n` interleaved `f64` values (`x0, y0, z0, x1, ...`) where `n` is
 * the return value, i.e. `min(particle count, capacity)`.
 *
 * The SoA buffers are the pipeline's canonical storage: a host that wants the
 * whole cloud in one linear read (the one-dimensional streaming layout) reads
 * positions with this entry and the scalar columns with
 * [`fluid_read_soa_scalar`].
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `out_xyz` must be null or
 * writable for `3 * capacity` `f64` values.
 */
uint32_t fluid_read_soa_vector(const struct WorldHandle *world,
                               uint32_t id,
                               uint32_t attribute,
                               double *out_xyz,
                               uint32_t capacity);

/**
 * Copy one scalar attribute of the SoA cloud into `out`.
 *
 * `attribute` selects the column: [`MPS_FLUID_SOA_MASS`],
 * [`MPS_FLUID_SOA_DENSITY`] or [`MPS_FLUID_SOA_PRESSURE`]. Returns
 * `min(particle count, capacity)`.
 *
 * The SoA cloud has a fourth scalar column (`neighbors`, the per-particle
 * neighbour count) that the current fork never fills — the count lives in the
 * pass output instead — so it has no selector here: a column that always reads
 * zero would be a plausible placeholder, not an answer.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `out` must be null or writable
 * for `capacity` `f64` values.
 */
uint32_t fluid_read_soa_scalar(const struct WorldHandle *world,
                               uint32_t id,
                               uint32_t attribute,
                               double *out,
                               uint32_t capacity);

/**
 * Register a uniform acceleration on one fluid (world gravity, a conveyor, a
 * bobbing wind) and return its field id.
 *
 * `persistent` = `Bool::TRUE` re-applies the field every step until it is
 * removed; `Bool::FALSE` applies it once and drops it at the end of that step
 * (an explosion impulse, an event-driven gust).
 *
 * Returns `u64::MAX` on error.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint64_t fluid_force_field_add_uniform(struct WorldHandle *world,
                                       uint32_t id,
                                       struct Vec3 acceleration,
                                       struct Bool persistent);

/**
 * Register a velocity-target (wind / drag) field on one fluid and return its
 * field id.
 *
 * `rate` is the first-order approach rate in `1/s` (`>= 0`, `0` disables the
 * field). `persistent` behaves as in [`fluid_force_field_add_uniform`].
 *
 * Returns `u64::MAX` on error.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint64_t fluid_force_field_add_wind(struct WorldHandle *world,
                                    uint32_t id,
                                    struct Vec3 velocity,
                                    double rate,
                                    struct Bool persistent);

/**
 * Register a point attractor on one fluid and return its field id.
 *
 * `strength > 0` attracts; `softening` is the radius that removes the
 * singularity at the centre (`>= 0`, clamped to `1e-6` by the field). A negative
 * `strength` repels. `persistent` behaves as in
 * [`fluid_force_field_add_uniform`].
 *
 * Returns `u64::MAX` on error.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint64_t fluid_force_field_add_point_gravity(struct WorldHandle *world,
                                             uint32_t id,
                                             struct Vec3 center,
                                             double strength,
                                             double softening,
                                             struct Bool persistent);

/**
 * Register a vortex (swirl / tornado) on one fluid and return its field id.
 *
 * `axis` need not be normalised (a zero axis makes the field inert);
 * `strength` is the angular rate in `1/s`. `persistent` behaves as in
 * [`fluid_force_field_add_uniform`].
 *
 * Returns `u64::MAX` on error.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint64_t fluid_force_field_add_vortex(struct WorldHandle *world,
                                      uint32_t id,
                                      struct Vec3 center,
                                      struct Vec3 axis,
                                      double strength,
                                      struct Bool persistent);

/**
 * Remove one field from a fluid by id.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool fluid_force_field_remove(struct WorldHandle *world, uint32_t id, uint64_t field);

/**
 * Remove every field of a fluid, persistent ones included.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool fluid_force_field_clear(struct WorldHandle *world, uint32_t id);

/**
 * Number of fields currently registered on a fluid (`u32::MAX` for an unknown
 * id).
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint32_t fluid_force_field_count(const struct WorldHandle *world, uint32_t id);

/**
 * Number of transient fields that will act on the next step
 * (`u32::MAX` for an unknown id).
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint32_t fluid_force_field_transient_count(const struct WorldHandle *world, uint32_t id);

/**
 * Restrict a field to the particles whose bit is set in `mask`.
 *
 * Bit `i % 32` of word `i / 32` is particle `i`, so one call addresses 32
 * particles; there is no multi-word mask in this ABI.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool fluid_force_field_set_mask(struct WorldHandle *world,
                                       uint32_t id,
                                       uint64_t field,
                                       uint32_t mask);

/**
 * Drop the mask of a field, so it acts on every particle again.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool fluid_force_field_clear_mask(struct WorldHandle *world, uint32_t id, uint64_t field);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
struct RayHit query_cast_ray(const struct WorldHandle *world,
                             struct Vec3 origin,
                             struct Vec3 direction,
                             double max_toi,
                             struct Bool solid,
                             struct QueryFilterDesc filter);

/**
 * # Safety
 *
 * `world` must be a valid world handle; `out_hit` may be null or must point
 * to writable space for one `RayHit`.
 */
ColliderHandleRaw query_cast_ray_out(const struct WorldHandle *world,
                                     struct Vec3 origin,
                                     struct Vec3 direction,
                                     double max_toi,
                                     struct Bool solid,
                                     struct QueryFilterDesc filter,
                                     struct RayHit *out_hit);

/**
 * # Safety
 *
 * `world` must be a valid world handle; `rays` must point to `ray_count * 6`
 * `f64` values and `out_hits` to writable space for `capacity` `RayHit`s.
 */
uint32_t query_cast_rays(const struct WorldHandle *world,
                         const double *rays,
                         uint32_t ray_count,
                         double max_toi,
                         struct Bool solid,
                         struct QueryFilterDesc filter,
                         struct RayHit *out_hits,
                         uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle; `out_collider` may be null or must
 * point to writable space for one collider handle.
 */
struct PointProjection query_project_point(const struct WorldHandle *world,
                                           struct Vec3 point,
                                           double max_dist,
                                           struct Bool solid,
                                           struct QueryFilterDesc filter,
                                           ColliderHandleRaw *out_collider);

/**
 * # Safety
 *
 * `world` must be a valid world handle; `out_collider` and `out_projection`
 * may be null or must point to writable space for one value each.
 */
ColliderHandleRaw query_project_point_out(const struct WorldHandle *world,
                                          struct Vec3 point,
                                          double max_dist,
                                          struct Bool solid,
                                          struct QueryFilterDesc filter,
                                          ColliderHandleRaw *out_collider,
                                          struct PointProjection *out_projection);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_point_count(const struct WorldHandle *world,
                                     struct Vec3 point,
                                     struct QueryFilterDesc filter);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_aabb_count(const struct WorldHandle *world,
                                    struct AabbDesc aabb,
                                    struct QueryFilterDesc filter);

/**
 * # Safety
 *
 * `world` must be a valid world handle and `out_handles` must point to
 * writable space for at least `capacity` collider handles.
 */
uint32_t query_intersect_aabb(const struct WorldHandle *world,
                              struct AabbDesc aabb,
                              struct QueryFilterDesc filter,
                              ColliderHandleRaw *out_handles,
                              uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_aabb_count_all(const struct WorldHandle *world, struct AabbDesc aabb);

/**
 * # Safety
 *
 * `world` must be a valid world handle; `aabbs` must point to `query_count`
 * `AabbDesc` values and `out_counts` to writable space for `capacity` `u32`s.
 */
uint32_t query_intersect_aabb_counts(const struct WorldHandle *world,
                                     const struct AabbDesc *aabbs,
                                     uint32_t query_count,
                                     struct QueryFilterDesc filter,
                                     uint32_t *out_counts,
                                     uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_obb_count(const struct WorldHandle *world,
                                   struct Obb obb,
                                   struct QueryFilterDesc filter);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_obb_count_all(const struct WorldHandle *world, struct Obb obb);

/**
 * # Safety
 *
 * `world` must be a valid world handle; `obbs` must point to `query_count`
 * `Obb` values and `out_counts` to writable space for `capacity` `u32`s.
 */
uint32_t query_intersect_obb_counts(const struct WorldHandle *world,
                                    const struct Obb *obbs,
                                    uint32_t query_count,
                                    struct QueryFilterDesc filter,
                                    uint32_t *out_counts,
                                    uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle and `out_handles` must point to
 * writable space for at least `capacity` collider handles.
 */
uint32_t query_intersect_obb(const struct WorldHandle *world,
                             struct Obb obb,
                             struct QueryFilterDesc filter,
                             ColliderHandleRaw *out_handles,
                             uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle and `out_handles` must point to
 * writable space for at least `capacity` collider handles.
 */
uint32_t query_intersect_obb_all(const struct WorldHandle *world,
                                 struct Obb obb,
                                 ColliderHandleRaw *out_handles,
                                 uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_sphere_count(const struct WorldHandle *world,
                                      struct Sphere sphere,
                                      struct QueryFilterDesc filter);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_sphere_count_all(const struct WorldHandle *world, struct Sphere sphere);

/**
 * # Safety
 *
 * `world` must be a valid world handle; `spheres` must point to `query_count`
 * `Sphere` values and `out_counts` to writable space for `capacity` `u32`s.
 */
uint32_t query_intersect_sphere_counts(const struct WorldHandle *world,
                                       const struct Sphere *spheres,
                                       uint32_t query_count,
                                       struct QueryFilterDesc filter,
                                       uint32_t *out_counts,
                                       uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle and `out_handles` must point to
 * writable space for at least `capacity` collider handles.
 */
uint32_t query_intersect_sphere(const struct WorldHandle *world,
                                struct Sphere sphere,
                                struct QueryFilterDesc filter,
                                ColliderHandleRaw *out_handles,
                                uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle and `out_handles` must point to
 * writable space for at least `capacity` collider handles.
 */
uint32_t query_intersect_sphere_all(const struct WorldHandle *world,
                                    struct Sphere sphere,
                                    ColliderHandleRaw *out_handles,
                                    uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
uint32_t query_intersect_aabb_rigid_body_count_all(const struct WorldHandle *world,
                                                   struct AabbDesc aabb);

/**
 * # Safety
 *
 * `world` must be a valid world handle and `out_handles` must point to
 * writable space for at least `capacity` rigid body handles.
 */
uint32_t query_intersect_aabb_rigid_bodies_all(const struct WorldHandle *world,
                                               struct AabbDesc aabb,
                                               RigidBodyHandleRaw *out_handles,
                                               uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be a valid world handle.
 */
struct ShapeCastHit query_cast_shape(const struct WorldHandle *world,
                                     struct ShapeDesc shape_desc,
                                     struct Vec3 translation,
                                     struct Quat rotation,
                                     struct Vec3 velocity,
                                     struct ShapeCastOptionsDesc options,
                                     struct QueryFilterDesc filter);

/**
 * # Safety
 *
 * `world` must be a valid world handle; `out_hit` may be null or must point
 * to writable space for one `ShapeCastHit`.
 */
ColliderHandleRaw query_cast_shape_out(const struct WorldHandle *world,
                                       struct ShapeDesc shape_desc,
                                       struct Vec3 translation,
                                       struct Quat rotation,
                                       struct Vec3 velocity,
                                       struct ShapeCastOptionsDesc options,
                                       struct QueryFilterDesc filter,
                                       struct ShapeCastHit *out_hit);

/**
 * Creates a rigid body builder for the given body status.
 *
 * An unknown `status` tag is rejected with `ERR_INVALID_ARGUMENT` and null is
 * returned (it used to be read as `Fixed`).
 *
 * # Safety
 *
 * Takes no pointers. The returned pointer is owned by the caller and must be released with
 * `rigid_body_builder_build` or `rigid_body_builder_destroy`.
 */
struct RigidBodyBuilderHandle *rigid_body_builder_create(uint32_t status);

/**
 * Build the body described by `builder` and hand it back as an opaque handle.
 *
 * # Safety
 *
 * `builder` must be a live pointer returned by `rigid_body_builder_create` (or null); ownership
 * is taken and the pointer must not be used afterwards. A builder that was already built or
 * destroyed is rejected with `ERR_INVALID_ARGUMENT` and null is returned.
 *
 * The returned handle is owned by the caller and must be released exactly once with
 * `rigid_body_destroy_raw` or consumed exactly once by `world_insert_rigid_body`; a second use of
 * the same pointer is rejected with `ERR_INVALID_ARGUMENT`.
 */
struct RigidBodyMemHandle *rigid_body_builder_build(struct RigidBodyBuilderHandle *builder);

/**
 * # Safety
 *
 * `builder` must be a pointer returned by `rigid_body_builder_create` (or null, which is a
 * no-op); ownership is taken and the pointer must not be used afterwards. A builder that was
 * already built or destroyed is rejected with `ERR_INVALID_ARGUMENT` and left untouched.
 */
void rigid_body_builder_destroy(struct RigidBodyBuilderHandle *builder);

/**
 * # Safety
 *
 * `rigid_body` must be a pointer returned by `rigid_body_builder_build` or
 * `world_copy_rigid_body` (or null, which is a no-op); ownership is taken and the pointer must
 * not be used afterwards. A handle that was already inserted or destroyed is rejected with
 * `ERR_INVALID_ARGUMENT` and left untouched.
 */
void rigid_body_destroy_raw(struct RigidBodyMemHandle *rigid_body);

/**
 * # Safety
 *
 * `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
 */
void rigid_body_builder_set_translation(struct RigidBodyBuilderHandle *builder,
                                        struct Vec3 translation);

/**
 * # Safety
 *
 * `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
 */
void rigid_body_builder_set_rotation(struct RigidBodyBuilderHandle *builder,
                                     struct Vec3 rotation_axis_angle);

/**
 * # Safety
 *
 * `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
 */
void rigid_body_builder_set_pose(struct RigidBodyBuilderHandle *builder,
                                 struct Vec3 translation,
                                 struct Quat rotation);

/**
 * # Safety
 *
 * `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
 */
void rigid_body_builder_set_additional_mass_properties(struct RigidBodyBuilderHandle *builder,
                                                       struct Vec3 center,
                                                       double mass,
                                                       struct Vec3 inertia);

/**
 * # Safety
 *
 * `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
 */
void rigid_body_builder_set_linvel(struct RigidBodyBuilderHandle *builder, struct Vec3 linvel);

/**
 * # Safety
 *
 * `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
 */
void rigid_body_builder_set_angvel(struct RigidBodyBuilderHandle *builder, struct Vec3 angvel);

/**
 * # Safety
 *
 * `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
 */
void rigid_body_builder_set_gravity_scale(struct RigidBodyBuilderHandle *builder,
                                          double gravity_scale);

/**
 * # Safety
 *
 * `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
 */
void rigid_body_builder_set_linear_damping(struct RigidBodyBuilderHandle *builder,
                                           double linear_damping);

/**
 * # Safety
 *
 * `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
 */
void rigid_body_builder_set_angular_damping(struct RigidBodyBuilderHandle *builder,
                                            double angular_damping);

/**
 * # Safety
 *
 * `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
 */
void rigid_body_builder_set_can_sleep(struct RigidBodyBuilderHandle *builder,
                                      struct Bool can_sleep);

/**
 * # Safety
 *
 * `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
 */
void rigid_body_builder_set_enabled_rotations(struct RigidBodyBuilderHandle *builder,
                                              struct Bool allow_x,
                                              struct Bool allow_y,
                                              struct Bool allow_z);

/**
 * # Safety
 *
 * `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
 */
void rigid_body_builder_set_user_data(struct RigidBodyBuilderHandle *builder,
                                      uint64_t user_data_low,
                                      uint64_t user_data_high);

/**
 * # Safety
 *
 * `builder` must be a live pointer returned by `rigid_body_builder_create`, or null.
 */
void rigid_body_builder_set_additional_mass(struct RigidBodyBuilderHandle *builder, double mass);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null. `memory_handle` must be a
 * pointer returned by `rigid_body_builder_build` or `world_copy_rigid_body`; ownership is taken
 * and the pointer must not be used afterwards. A handle that was already inserted or destroyed is
 * rejected with `ERR_INVALID_ARGUMENT` and 0 is returned.
 */
RigidBodyHandleRaw world_insert_rigid_body(struct WorldHandle *world,
                                           struct RigidBodyMemHandle *memory_handle);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool world_remove_rigid_body(struct WorldHandle *world,
                                    RigidBodyHandleRaw handle,
                                    struct Bool remove_attached_colliders);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null. The returned pointer is
 * owned by the caller and must be released exactly once with `rigid_body_destroy_raw` or consumed
 * exactly once by `world_insert_rigid_body`.
 */
struct RigidBodyMemHandle *world_copy_rigid_body(struct WorldHandle *world,
                                                 RigidBodyHandleRaw handle);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint8_t world_remove_rigid_body_flag(struct WorldHandle *world,
                                     RigidBodyHandleRaw handle,
                                     struct Bool remove_attached_colliders);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint32_t rigid_body_get_status(const struct WorldHandle *world, RigidBodyHandleRaw handle);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_set_status(struct WorldHandle *world,
                                  RigidBodyHandleRaw handle,
                                  uint32_t status,
                                  struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Vec3 rigid_body_get_translation(const struct WorldHandle *world, RigidBodyHandleRaw handle);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null. `out_translation` must be
 * a valid writable pointer to a `Vec3`, or null.
 */
void rigid_body_get_translation_out(const struct WorldHandle *world,
                                    RigidBodyHandleRaw handle,
                                    struct Vec3 *out_translation);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Quat rigid_body_get_rotation(const struct WorldHandle *world, RigidBodyHandleRaw handle);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null. `out_rotation` must be a
 * valid writable pointer to a `Quat`, or null.
 */
void rigid_body_get_rotation_out(const struct WorldHandle *world,
                                 RigidBodyHandleRaw handle,
                                 struct Quat *out_rotation);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_set_pose(struct WorldHandle *world,
                                RigidBodyHandleRaw handle,
                                struct Vec3 translation,
                                struct Quat rotation,
                                struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_set_translation(struct WorldHandle *world,
                                       RigidBodyHandleRaw handle,
                                       struct Vec3 translation,
                                       struct Bool wake_up);

struct Bool rigid_body_set_next_kinematic_position(struct WorldHandle *world,
                                                   RigidBodyHandleRaw handle,
                                                   struct Vec3 translation);

/**
 * Publish the **next** rotation of a position-driven kinematic body.
 *
 * A `KinematicPositionBased` body is driven by its target pose: during the step
 * the engine derives both the linear and the angular velocity from the
 * difference between the current pose and the next one.
 * [`rigid_body_set_next_kinematic_position`] preserves the target rotation,
 * so callers can set the translation and rotation in either order.
 *
 * Writing the *current* rotation instead
 * ([`rigid_body_set_rotation`]) is worse, because that setter pins both frames
 * at once: current and next become equal, the derived angular velocity stays
 * zero, and the body appears to teleport from one orientation to the next on
 * every step. A body resting on that surface keeps being shoved by a rotating
 * contact face that never carries a real angular velocity, which is what shakes
 * stacks apart.
 *
 * This is why the entry exists next to the `position` variant: it is the
 * rotation counterpart that keeps the derived angular velocity - and therefore
 * the contact response - physically consistent.
 *
 * A non-finite quaternion is rejected with `ERR_INVALID_ARGUMENT`, an unknown
 * handle with `ERR_NOT_FOUND`. The body keeps its current rotation: only the
 * target rotation changes.
 *
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_set_next_kinematic_rotation(struct WorldHandle *world,
                                                   RigidBodyHandleRaw handle,
                                                   struct Quat rotation);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint8_t rigid_body_set_translation_flag(struct WorldHandle *world,
                                        RigidBodyHandleRaw handle,
                                        struct Vec3 translation,
                                        struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_set_rotation(struct WorldHandle *world,
                                    RigidBodyHandleRaw handle,
                                    struct Quat rotation,
                                    struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint8_t rigid_body_set_rotation_flag(struct WorldHandle *world,
                                     RigidBodyHandleRaw handle,
                                     struct Quat rotation,
                                     struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint8_t rigid_body_set_pose_flag(struct WorldHandle *world,
                                 RigidBodyHandleRaw handle,
                                 struct Vec3 translation,
                                 struct Quat rotation,
                                 struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
double rigid_body_get_mass(struct WorldHandle *world, RigidBodyHandleRaw handle);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Vec3 rigid_body_get_force(const struct WorldHandle *world, RigidBodyHandleRaw handle);

/**
 * Read the accumulated user torque of a body.
 *
 * The torque is the one at the moment of the call: everything queued by
 * `rigid_body_add_torque` / `rigid_body_add_torque_at_local_point` since the
 * last `rigid_body_reset_torque`. In this fork a user torque is **not** cleared by
 * a step — it keeps being applied until it is reset — so the read-back stays
 * valid across steps. `rigid_body_get_force` is the legacy by-value counterpart;
 * a new vector-valued getter is `_out` because that shape keeps the return value
 * out of the ABI.
 *
 * Returns 1 when the torque was written, 0 when `world` or `out_torque` is null
 * or `handle` does not name a live body (the error slot says which).
 *
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 * `out_torque` must be a writable pointer to a `Vec3`, or null.
 */
uint32_t rigid_body_torque_out(const struct WorldHandle *world,
                               RigidBodyHandleRaw handle,
                               struct Vec3 *out_torque);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Vec3 rigid_body_get_linvel(const struct WorldHandle *world, RigidBodyHandleRaw handle);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null. `out_linvel` must be a
 * valid writable pointer to a `Vec3`, or null.
 */
void rigid_body_get_linvel_out(const struct WorldHandle *world,
                               RigidBodyHandleRaw handle,
                               struct Vec3 *out_linvel);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_set_linvel(struct WorldHandle *world,
                                  RigidBodyHandleRaw handle,
                                  struct Vec3 linvel,
                                  struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint8_t rigid_body_set_linvel_flag(struct WorldHandle *world,
                                   RigidBodyHandleRaw handle,
                                   struct Vec3 linvel,
                                   struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Vec3 rigid_body_get_angvel(const struct WorldHandle *world, RigidBodyHandleRaw handle);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null. `out_angvel` must be a
 * valid writable pointer to a `Vec3`, or null.
 */
void rigid_body_get_angvel_out(const struct WorldHandle *world,
                               RigidBodyHandleRaw handle,
                               struct Vec3 *out_angvel);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_set_angvel(struct WorldHandle *world,
                                  RigidBodyHandleRaw handle,
                                  struct Vec3 angvel,
                                  struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint8_t rigid_body_set_angvel_flag(struct WorldHandle *world,
                                   RigidBodyHandleRaw handle,
                                   struct Vec3 angvel,
                                   struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_add_force(struct WorldHandle *world,
                                 RigidBodyHandleRaw handle,
                                 struct Vec3 force,
                                 struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_add_force_at_point(struct WorldHandle *world,
                                          RigidBodyHandleRaw handle,
                                          struct Vec3 force,
                                          struct Vec3 point,
                                          struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_add_force_at_local_point(struct WorldHandle *world,
                                                RigidBodyHandleRaw handle,
                                                struct Vec3 force,
                                                struct Vec3 local_point,
                                                struct Bool wake_up);

/**
 * Add a pure torque to a dynamic body.
 *
 * `local_point` is validated for finiteness to preserve symmetry with the
 * force-at-local-point entry point, but it has no effect: torque is a free
 * vector and does not depend on the point where it is specified.
 *
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_add_torque_at_local_point(struct WorldHandle *world,
                                                 RigidBodyHandleRaw handle,
                                                 struct Vec3 torque,
                                                 struct Vec3 _local_point,
                                                 struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint8_t rigid_body_add_force_at_local_point_flag(struct WorldHandle *world,
                                                 RigidBodyHandleRaw handle,
                                                 struct Vec3 force,
                                                 struct Vec3 local_point,
                                                 struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint8_t rigid_body_add_torque_at_local_point_flag(struct WorldHandle *world,
                                                  RigidBodyHandleRaw handle,
                                                  struct Vec3 torque,
                                                  struct Vec3 local_point,
                                                  struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_reset_force(struct WorldHandle *world,
                                   RigidBodyHandleRaw handle,
                                   struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint8_t rigid_body_add_force_flag(struct WorldHandle *world,
                                  RigidBodyHandleRaw handle,
                                  struct Vec3 force,
                                  struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_add_torque(struct WorldHandle *world,
                                  RigidBodyHandleRaw handle,
                                  struct Vec3 torque,
                                  struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_reset_torque(struct WorldHandle *world,
                                    RigidBodyHandleRaw handle,
                                    struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint8_t rigid_body_add_torque_flag(struct WorldHandle *world,
                                   RigidBodyHandleRaw handle,
                                   struct Vec3 torque,
                                   struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_apply_impulse(struct WorldHandle *world,
                                     RigidBodyHandleRaw handle,
                                     struct Vec3 impulse,
                                     struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint8_t rigid_body_apply_impulse_flag(struct WorldHandle *world,
                                      RigidBodyHandleRaw handle,
                                      struct Vec3 impulse,
                                      struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_apply_torque_impulse(struct WorldHandle *world,
                                            RigidBodyHandleRaw handle,
                                            struct Vec3 torque_impulse,
                                            struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint8_t rigid_body_apply_torque_impulse_flag(struct WorldHandle *world,
                                             RigidBodyHandleRaw handle,
                                             struct Vec3 torque_impulse,
                                             struct Bool wake_up);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_enable_ccd(struct WorldHandle *world,
                                  RigidBodyHandleRaw handle,
                                  struct Bool enabled);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint8_t rigid_body_enable_ccd_flag(struct WorldHandle *world,
                                   RigidBodyHandleRaw handle,
                                   struct Bool enabled);

/**
 * Read whether continuous collision detection is enabled for a body.
 *
 * The value is the one Rapier actually stores, so it reflects both
 * `rigid_body_enable_ccd` and the generic property channel
 * (`rigid_body_set_param` with `RIGID_BODY_PARAM_ENABLE_CCD`).
 *
 * Returns 1 when CCD is enabled and 0 when it is disabled **or** the query
 * failed; the error slot distinguishes a real "disabled" from a failure
 * (`ERR_NULL_POINTER` for a null world, `ERR_NOT_FOUND` for a dead handle).
 *
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint8_t rigid_body_ccd_enabled(const struct WorldHandle *world, RigidBodyHandleRaw handle);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_sleep(struct WorldHandle *world, RigidBodyHandleRaw handle);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint8_t rigid_body_sleep_flag(struct WorldHandle *world, RigidBodyHandleRaw handle);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_wake_up(struct WorldHandle *world,
                               RigidBodyHandleRaw handle,
                               struct Bool strong);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint8_t rigid_body_wake_up_flag(struct WorldHandle *world,
                                RigidBodyHandleRaw handle,
                                struct Bool strong);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool rigid_body_is_sleeping(const struct WorldHandle *world, RigidBodyHandleRaw handle);

/**
 * # Safety
 *
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint8_t rigid_body_is_sleeping_flag(const struct WorldHandle *world, RigidBodyHandleRaw handle);

/**
 * Number of rigid_body properties allocated so far.
 */
uint32_t rigid_body_param_abi_version(void);

/**
 * Generic rigid-body property write channel.
 *
 * Semantics as in `soft_body_set_param` / `collider_set_param` (the same three rules).
 *
 * # Returns
 * `Bool::TRUE` on success; world null → `ERR_NULL_POINTER`; invalid handle →
 * `ERR_NOT_FOUND`; `param` unallocated or its payload non-finite →
 * `ERR_INVALID_ARGUMENT`.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool rigid_body_set_param(struct WorldHandle *world,
                                 RigidBodyHandleRaw handle,
                                 uint32_t param,
                                 double value);

/**
 * The `u8`-returning variant; semantics as in [`rigid_body_set_param`].
 *
 * # Safety
 * Same as [`rigid_body_set_param`].
 */
uint8_t rigid_body_set_param_flag(struct WorldHandle *world,
                                  RigidBodyHandleRaw handle,
                                  uint32_t param,
                                  double value);

/**
 * Number of "vector + flag" properties allocated so far.
 */
uint32_t rigid_body_vec3_flag_param_abi_version(void);

/**
 * Vector + optional wake-up channel.
 *
 * # Returns
 * `Bool::TRUE` on success; world null → `ERR_NULL_POINTER`; invalid handle →
 * `ERR_NOT_FOUND`; `param` unallocated or a component non-finite →
 * `ERR_INVALID_ARGUMENT`.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool rigid_body_set_vec3_flag_param(struct WorldHandle *world,
                                           RigidBodyHandleRaw handle,
                                           uint32_t param,
                                           double x,
                                           double y,
                                           double z,
                                           uint8_t flag);

/**
 * Create an empty R-tree index.
 *
 * # Safety
 *
 * The returned pointer is owned by the caller and must be freed exactly once
 * with `rtree_destroy`.
 */
struct RTreeHandle *rtree_create(void);

/**
 * Destroy an R-tree index created by `rtree_create`.
 *
 * # Safety
 *
 * `tree` must be null or a pointer returned by `rtree_create`; it must not be
 * used again after this call. A handle that was already destroyed reports
 * `ERR_INVALID_ARGUMENT` and frees nothing.
 */
void rtree_destroy(struct RTreeHandle *tree);

/**
 * Remove every entry from the tree.
 *
 * # Safety
 *
 * `tree` must be a valid pointer returned by `rtree_create`.
 */
void rtree_clear(struct RTreeHandle *tree);

/**
 * Return the number of entries stored in the tree.
 *
 * # Safety
 *
 * `tree` must be a valid pointer returned by `rtree_create`.
 */
uint32_t rtree_len(const struct RTreeHandle *tree);

/**
 * Insert or overwrite the bounds of `id` in the tree.
 *
 * # Safety
 *
 * `tree` must be a valid pointer returned by `rtree_create`.
 */
struct Bool rtree_insert(struct RTreeHandle *tree, uint64_t id, struct AabbDesc aabb);

/**
 * Update the bounds of an existing `id` in the tree.
 *
 * # Safety
 *
 * `tree` must be a valid pointer returned by `rtree_create`.
 */
struct Bool rtree_update(struct RTreeHandle *tree, uint64_t id, struct AabbDesc aabb);

/**
 * Remove `id` from the tree.
 *
 * # Safety
 *
 * `tree` must be a valid pointer returned by `rtree_create`.
 */
struct Bool rtree_remove(struct RTreeHandle *tree, uint64_t id);

/**
 * Force an immediate rebuild of the tree structure.
 *
 * # Safety
 *
 * `tree` must be a valid pointer returned by `rtree_create`.
 */
void rtree_rebuild(struct RTreeHandle *tree);

/**
 * Count the entries whose bounds intersect `aabb`.
 *
 * # Safety
 *
 * `tree` must be a valid pointer returned by `rtree_create`.
 */
uint32_t rtree_query_aabb_count(struct RTreeHandle *tree, struct AabbDesc aabb);

/**
 * Write the ids of entries whose bounds intersect `aabb` into `out_ids`.
 *
 * # Safety
 *
 * `tree` must be a valid pointer returned by `rtree_create`, and `out_ids`
 * must point to a writable buffer of at least `capacity` `u64` elements.
 */
uint32_t rtree_query_aabb(struct RTreeHandle *tree,
                          struct AabbDesc aabb,
                          uint64_t *out_ids,
                          uint32_t capacity);

/**
 * Create a servo body in `world` from a collider shape and an initial
 * translation. The body is dynamic with a collider parented to it. Returns a
 * stable id, or `u32::MAX` on bad arguments.
 *
 * - `kp`: proportional gain (applied uniformly to all axes).
 * - `kd`: derivative gain (applied uniformly to all axes).
 * - `ki`: integral gain. When `> 0`, a full `PidController` is used; when
 *   `== 0`, a pure `PdController` (no integral term) is used instead.
 * - `axes`: bitfield selecting which axes the controller affects (see
 *   `axes_from_u8`). `0` means all axes.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`; `shape` must be
 * a valid [`ShapeDesc`] (finite params).
 */
uint32_t servo_body_create(struct WorldHandle *world,
                           struct ShapeDesc shape,
                           struct Vec3 translation,
                           double kp,
                           double kd,
                           double ki,
                           uint8_t axes);

/**
 * Set the target world-space position the servo drives toward.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool servo_body_set_target_position(struct WorldHandle *world,
                                           uint32_t id,
                                           struct Vec3 position);

/**
 * Set the target world-space rotation (as a quaternion `i, j, k, w`) the servo
 * drives toward.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool servo_body_set_target_rotation(struct WorldHandle *world,
                                           uint32_t id,
                                           struct Quat rotation);

/**
 * Set the target linear velocity (world space) the servo drives toward.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool servo_body_set_target_velocity(struct WorldHandle *world,
                                           uint32_t id,
                                           struct Vec3 velocity);

/**
 * Set the target angular velocity (world space) the servo drives toward.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool servo_body_set_target_angular_velocity(struct WorldHandle *world,
                                                   uint32_t id,
                                                   struct Vec3 velocity);

/**
 * Advance the servo controller by `dt`: compute the PD/PID velocity-level
 * correction from the body's current pose/velocity vs. the target and write
 * it back via `set_linvel`/`set_angvel`. Call **after** `world_step`.
 *
 * # Semantics
 *
 * The body state this reads is whatever the last `world_step` left (this
 * function does not step anything and does not move the body). Only a velocity
 * change is written, so the next `world_step` integrates it: called after
 * `world_step`, the correction reaches the pose one step later; called before
 * it, the correction is integrated by the step being predicted, from the
 * previous step's state. See the module docs for the tradeoff.
 *
 * The correction is added to the body's current velocity (the controller
 * returns a Δv), and the body is *not* woken: the caller just stepped it.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool servo_body_update(struct WorldHandle *world, uint32_t id, double dt);

/**
 * Read the body's world-space translation.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`; `out` may be null.
 */
struct Bool servo_body_get_translation(const struct WorldHandle *world,
                                       uint32_t id,
                                       struct Vec3 *out);

/**
 * Read the body's world-space linear velocity.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`; `out` may be null.
 */
struct Bool servo_body_get_velocity(const struct WorldHandle *world, uint32_t id, struct Vec3 *out);

/**
 * Read the packed rigid-body handle so the caller can use the general
 * `rigid_body_*` FFI (forces, impulses, mass properties, etc.) on the
 * servo's underlying body.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
RigidBodyHandleRaw servo_body_get_rigid_body_handle(const struct WorldHandle *world, uint32_t id);

/**
 * Destroy a servo body by id. Removes the controller, the rigid body, and its
 * parented collider from the world. Returns `FALSE` if the id is unknown.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool servo_body_destroy(struct WorldHandle *world, uint32_t id);

/**
 * Create a skeletal soft body as a chain (line) of spring-linked rigid nodes.
 *
 * Nodes are placed `spacing` apart along `axis` starting at the world origin (or
 * at `anchor` if `anchor != 0`). Adjacent nodes are joined by a spring joint with
 * the given `stiffness`/`damping`; the spring's rest length is `spacing`, so the
 * chain behaves like a soft rope / articulated strand.
 *
 * # Parameters
 * * `node_count` — number of nodes (must be ≥ 1).
 * * `spacing` — distance between adjacent nodes / spring rest length (> 0).
 * * `node_mass` — mass of each node (> 0).
 * * `node_radius` — collision sphere radius of each node (> 0).
 * * `anchor` — `RigidBodyHandleRaw` to pin the first node to (0 = first node is a
 *   free/fixed root at the origin; pass a valid handle to hang from it).
 * * `axis` — unit direction of the chain (need not be normalized; it is normalized
 *   internally; must be finite and non-zero).
 * * `stiffness` / `damping` — spring coefficients (≥ 0).
 *
 * # Returns
 * The number of nodes successfully created (0 on error). On partial failure the
 * already-created nodes/joints remain in the world (caller may clear the world).
 *
 * # Safety
 * `world` must be a valid world pointer returned by `world_create`.
 */
uint32_t soft_chain_create(struct WorldHandle *world,
                           uint32_t node_count,
                           double spacing,
                           double node_mass,
                           double node_radius,
                           RigidBodyHandleRaw anchor,
                           struct Vec3 axis,
                           double stiffness,
                           double damping);

/**
 * Read back the node handles of a soft chain that was just created.
 *
 * Call [`soft_chain_create`] first; the chain's node handles are the last
 * `count` *dynamic* bodies, but to avoid ambiguity this helper snapshots the
 * *currently dynamic* bodies whose colliders are spheres of `node_radius`. For
 * simplicity it returns the handles of all dynamic bodies currently in the world
 * (callers typically create a fresh world per chain).
 *
 * # Safety
 * `world` must be a valid world pointer; `out_handles` must point to writable
 * memory for `capacity` handles.
 */
uint32_t soft_chain_node_handles(const struct WorldHandle *world,
                                 RigidBodyHandleRaw *out_handles,
                                 uint32_t capacity);

/**
 * Build a mass-spring soft body from a `VoxelGrid` (Minecraft chunk).
 *
 * One point-mass particle is placed at the center of every *solid* voxel
 * (`voxels[i] != 0`). Face-adjacent solid voxels are connected by a Hookean
 * spring with the given `stiffness`/`damping` and rest length equal to the
 * cell spacing along that axis. The resulting [`SoftBody`] is inserted into the
 * world's `soft_bodies` set and advanced by `world_step`.
 *
 * # Parameters
 * * `voxels` — flat `size_x * size_y * size_z` array, indexing `x + size_x*(z +
 *   size_z*y)`; non-zero = solid.
 * * `size_x/y/z` — grid dimensions (each > 0, product ≥ `voxels.len()`).
 * * `voxel_size` — world-space size of one cell edge (uniform; > 0).
 * * `origin` — world-space position of the (0,0,0) cell corner.
 * * `particle_mass` — mass of each solid-cell particle (> 0).
 * * `stiffness` / `damping` — spring coefficients (≥ 0).
 * * `pin_boundary` — when non-zero, particles whose cell touches the grid edge
 *   are created pinned (`inv_mass = 0`), so the soft body is anchored to the
 *   chunk boundary (useful for hanging terrain/structures from the world).
 *
 * # Returns
 * The `SoftBodyId` (as `u32`) on success, or `0` on error (`ERR_*`).
 *
 * # Safety
 * `world` must be a valid world pointer; `voxels` must point to `voxels_len`
 * readable bytes.
 */
uint32_t soft_body_voxel_build(struct WorldHandle *world,
                               const uint8_t *voxels,
                               uint32_t voxels_len,
                               uint32_t size_x,
                               uint32_t size_y,
                               uint32_t size_z,
                               double voxel_size,
                               struct Vec3 origin,
                               double particle_mass,
                               double stiffness,
                               double damping,
                               struct Bool pin_boundary);

/**
 * Set the per-body constant acceleration (gravity) of a soft body.
 *
 * This is the terrain-gravity coupling hook: the caller samples
 * `terrain_gravity_acceleration` per step and writes the resulting vector here,
 * so a soft body falls under planetary/spherical gravity instead of the world's
 * uniform `gravity`. Returns `Bool::TRUE` on success.
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool soft_body_set_gravity(struct WorldHandle *world, uint32_t id, struct Vec3 gravity);

/**
 * Phase 7: enable a uniform wind / air-resistance field on a soft body.
 *
 * `accel` is a constant wind acceleration (`m/s²`) applied to every free
 * particle (like a sideways gravity); `drag` is a linear air-resistance
 * coefficient (`1/s`, `F_drag = -m·drag·v`). Both components must be finite.
 *
 * # Returns
 * `Bool::TRUE` on success, `Bool::FALSE` on `ERR_*` (null world, bad id,
 * non-finite arguments).
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool soft_body_apply_wind(struct WorldHandle *world,
                                 uint32_t id,
                                 struct Vec3 accel,
                                 double drag);

/**
 * Phase 7: disable the wind field on a soft body (`None`).
 *
 * # Returns
 * `Bool::TRUE` on success, `Bool::FALSE` on `ERR_*` (null world, bad id).
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool soft_body_clear_wind(struct WorldHandle *world, uint32_t id);

/**
 * Phase 28 — disable the internal pressure (equivalent to `pressure = None`;
 * the balloon deflates).
 *
 * # Returns
 * `Bool::TRUE` on success; `Bool::FALSE` when `id` is unknown / world is null.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool soft_body_clear_pressure(struct WorldHandle *world, uint32_t id);

/**
 * Phase 28 — disable self-collision (equivalent to `self_collision = None`, no
 * friction).
 *
 * # Returns
 * `Bool::TRUE` on success; `Bool::FALSE` when `id` is unknown / world is null.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool soft_body_clear_self_collision(struct WorldHandle *world, uint32_t id);

/**
 * Phase 28 — disable cross-body (soft-soft) collision (equivalent to
 * `cross_collision = None`, no friction).
 *
 * # Returns
 * `Bool::TRUE` on success; `Bool::FALSE` when `id` is unknown / world is null.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool soft_body_clear_cross_collision(struct WorldHandle *world, uint32_t id);

/**
 * Phase 28 — disable the volume-conservation constraint (equivalent to
 * `volume_conservation = None`; the blob may be compressed freely).
 *
 * # Returns
 * `Bool::TRUE` on success; `Bool::FALSE` when `id` is unknown / world is null.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool soft_body_clear_volume_conservation(struct WorldHandle *world, uint32_t id);

/**
 * # Phase 29 — enable tetrahedral corotated linear elasticity (rotation-invariant shape matching)
 *
 * In every XPBD iteration, after the volume constraint, each tetrahedron is
 * projected towards the best rotation of its rest shape (polar-decomposition
 * shape matching), which provides rotation-invariant linear-elastic deviatoric
 * strain recovery. The rest shape is snapshotted from the current particle
 * positions at call time (enable it on an undeformed mesh).
 * `stiffness` is the per-iteration relaxation factor, taking values in `(0, 1]`.
 *
 * # Returns
 * `Bool::TRUE` when enabled; `id` unknown / world is null / `stiffness` invalid
 * (non-finite, <=0, >1) → `Bool::FALSE`.
 *
 * # Safety
 * `world` must be valid; `stiffness` must be finite and `0 < stiffness <= 1`.
 */
struct Bool soft_body_set_corotated(struct WorldHandle *world, uint32_t id, double stiffness);

/**
 * # Phase 29 — disable corotated linear elasticity
 *
 * Equivalent to `corotated = None`; the volume constraint and the other features
 * are unaffected.
 *
 * # Returns
 * `Bool::TRUE` when disabled; `id` unknown / world is null → `Bool::FALSE`.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool soft_body_clear_corotated(struct WorldHandle *world, uint32_t id);

/**
 * # Phase 30 — enable the Neo-Hookean logarithmic volume energy
 *
 * In every XPBD iteration the tetrahedral volume constraint switches to the
 * non-linear residual `C = ln(V/V₀)` (with the lower bound 1e-6 on J to keep it
 * finite), compliance = `stiffness/dt²`. The logarithmic form makes the volume
 * resistance grow without bound under compression (physically correct
 * incompressibility) instead of the bounded push-back of the linear `V − V₀`.
 * Enabling it overrides the compliance of `volume_conservation`; disabling it
 * falls back to the linear volume constraint.
 *
 * # Returns
 * `Bool::TRUE` when enabled; `id` unknown / world is null / `stiffness` invalid
 * (non-finite, negative) → `Bool::FALSE`.
 *
 * # Safety
 * `world` must be valid; `stiffness` must be finite and non-negative.
 */
struct Bool soft_body_set_neo_hookean(struct WorldHandle *world, uint32_t id, double stiffness);

/**
 * # Phase 30 — disable the Neo-Hookean volume energy
 *
 * Equivalent to `neo_hookean = None`; the volume constraint falls back to the
 * linear residual + the `volume_conservation` compliance.
 *
 * # Returns
 * `Bool::TRUE` when disabled; `id` unknown / world is null → `Bool::FALSE`.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool soft_body_clear_neo_hookean(struct WorldHandle *world, uint32_t id);

/**
 * Phase 31 — set the global active-strain activation factor of a soft body,
 * γ∈[0,1] (the "muscle contraction" level).
 *
 * The effective rest length of every spring / distance constraint becomes
 * `rest * (1 - γ)`; a positive value actively pulls both ends together.
 * Non-finite values are ignored (no-op). `0` is the passive baseline.
 *
 * # Returns
 * `Bool::TRUE` always succeeds (except that an unknown `id` or a null world
 * returns `Bool::FALSE`).
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool soft_body_set_activation(struct WorldHandle *world, uint32_t id, double gamma);

/**
 * Phase 31 — set the active-strain activation factor of a single spring
 * (by the index returned by `add_spring`).
 *
 * An out-of-range / non-finite `activation`, or one outside [0,1], is rejected
 * and returns `Bool::FALSE`.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool soft_body_set_spring_activation(struct WorldHandle *world,
                                            uint32_t id,
                                            uint32_t index,
                                            double activation);

/**
 * Phase 31 — set the active-strain activation factor of a single distance
 * constraint (by the index returned by `add_distance_constraint`).
 *
 * An out-of-range / non-finite `activation`, or one outside [0,1], is rejected
 * and returns `Bool::FALSE`.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool soft_body_set_distance_constraint_activation(struct WorldHandle *world,
                                                         uint32_t id,
                                                         uint32_t index,
                                                         double activation);

/**
 * Phase 32 — set the muscle fibre direction `dir = (dx, dy, dz)` of a single
 * distance constraint (by the index returned by `add_distance_constraint`). A
 * non-zero vector is normalised and used as the active contraction direction
 * (anisotropic actuation); an all-zero vector clears the fibre (falling back to
 * contraction along the edge). `Bool::FALSE` means `id` unknown / index out of
 * range / vector non-finite.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool soft_body_set_fibre_direction(struct WorldHandle *world,
                                          uint32_t id,
                                          uint32_t index,
                                          double dx,
                                          double dy,
                                          double dz);

/**
 * Phase 32 — set the muscle fibre direction of a single spring (by the index
 * returned by `add_spring`); semantics as in
 * `soft_body_set_fibre_direction`. `Bool::FALSE` means `id` unknown / index out
 * of range / vector non-finite.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool soft_body_set_spring_fibre_direction(struct WorldHandle *world,
                                                 uint32_t id,
                                                 uint32_t index,
                                                 double dx,
                                                 double dy,
                                                 double dz);

/**
 * Phase 28 — disable cohesion / tearable glue (equivalent to `cohesion = None`;
 * bodies no longer stick to each other).
 *
 * # Returns
 * `Bool::TRUE` on success; `Bool::FALSE` when `id` is unknown / world is null.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool soft_body_clear_cohesion(struct WorldHandle *world, uint32_t id);

/**
 * Selects the soft-body solver backend for this world.
 *
 * `mode` is `0` for the fork's historical integrator and `1` for rapier v0.36's
 * official `SoftBody`. Only the official backend is currently integrated into
 * `world_step`; mode 0 returns `ERR_UNSUPPORTED` rather than claiming to switch
 * to a solver that is not run by the world pipeline.
 *
 * # Returns
 * `Bool::TRUE` on success, `Bool::FALSE` on `ERR_*` (null world, unknown mode).
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool soft_body_set_backend(struct WorldHandle *world, uint32_t mode);

/**
 * Phase 7: mark a soft body as sleeping (no further integration until woken).
 *
 * # Returns
 * `Bool::TRUE` if the body existed and was put to sleep, `Bool::FALSE` on
 * `ERR_*` (null world, bad id).
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool soft_body_sleep(struct WorldHandle *world, uint32_t id);

/**
 * Phase 7: wake a sleeping soft body (resume integration).
 *
 * # Returns
 * `Bool::TRUE` if the body existed and was woken, `Bool::FALSE` on `ERR_*`
 * (null world, bad id).
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool soft_body_wake(struct WorldHandle *world, uint32_t id);

/**
 * Phase 7: whether a soft body is currently sleeping.
 *
 * # Returns
 * `Bool::TRUE` if sleeping, `Bool::FALSE` if awake or the id is unknown /
 * world is null (and `ERR_*` is set).
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool soft_body_is_sleeping(const struct WorldHandle *world, uint32_t id);

/**
 * Phase 7: total kinetic energy of a soft body's free particles (`½·m·|v|²`).
 *
 * # Returns
 * The kinetic energy (finite), or `0.0` with `ERR_*` set on null world / bad id.
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
double soft_body_kinetic_energy(const struct WorldHandle *world, uint32_t id);

/**
 * Phase 7: normalized total volume of a soft body's tetrahedra
 * (sum of `|V|/|V_rest|`, so a unit-scaled, deformation-sensitive scalar).
 * For bodies with no tetrahedra this is `0.0`.
 *
 * # Returns
 * The normalized volume (finite), or `0.0` with `ERR_*` set on null world /
 * bad id.
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
double soft_body_total_volume(const struct WorldHandle *world, uint32_t id);

/**
 * # Phase 8 — anchor any soft-body particle to a rigid body
 *
 * Binds particle number `particle` of soft body `id` to rigid body `body` so it
 * follows that body's translation/rotation rigidly. `attach_point` is the world
 * position of the bind point (usually the particle's current position); the
 * function converts it to body-local coordinates internally, so it does not
 * drift while following the body. After binding, the particle stops integrating
 * locally and its spring/damping forces are routed into the body's
 * `force_containers` by `SoftBodySet::write_spring_forces` (the soft body drags
 * the rigid body).
 *
 * # Returns
 * `Bool::TRUE` on success; `Bool::FALSE` when `particle` is out of range /
 * `body` does not exist / world is null.
 *
 * # Safety
 * `world` must be valid; every component of `attach_point` must be finite.
 */
struct Bool soft_body_attach_particle(struct WorldHandle *world,
                                      uint32_t id,
                                      uint32_t particle,
                                      RigidBodyHandleRaw body,
                                      struct Vec3 attach_point);

/**
 * # Phase 8 — release a particle from its rigid-body anchor
 *
 * Unbinds particle number `particle` of soft body `id` from any bound rigid body
 * and restores it as a free (locally integrated) particle. An already free
 * particle counts as success (idempotent).
 *
 * # Returns
 * `Bool::TRUE` on success (including already free); `Bool::FALSE` when
 * `particle` is out of range / world is null.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool soft_body_detach_particle(struct WorldHandle *world, uint32_t id, uint32_t particle);

/**
 * # Phase 9 — set the tear threshold (strain threshold)
 *
 * Sets the tear threshold of soft body `id` to `strain_to_break` (strain =
 * `(|len| − rest)/rest`, i.e. the stretch relative to the rest length). At the
 * beginning of every `step`, any **structural edge** (XPBD distance constraint
 * or MassSpring spring) whose strain exceeds the threshold is removed; triangle
 * faces that lose any structural edge are deleted as well, so a torn cloth stops
 * rendering the broken faces.
 *
 * - `enabled != 0` and `strain_to_break > 0`: tearing on (threshold =
 *   `strain_to_break`).
 * - `enabled == 0`: tearing off (equivalent to `tear_strain = None`, the
 *   default).
 * - `strain_to_break <= 0`: treated as invalid, tearing off (so that nothing is
 *   torn apart on the very first step).
 *
 * # Returns
 * `Bool::TRUE` on success (including disabling); `Bool::FALSE` when `id` is
 * unknown / world is null.
 *
 * # Safety
 * `world` must be valid; `strain_to_break` must be finite.
 */
struct Bool soft_body_set_tear_strain(struct WorldHandle *world,
                                      uint32_t id,
                                      double strain_to_break,
                                      uint8_t enabled);

/**
 * # Phase 27 — set the fracture-mechanics tear criterion (axial stress threshold)
 *
 * Sets the tear criterion of soft body `id` to `Stress(threshold)`: any
 * structural edge (XPBD distance constraint or MassSpring spring) breaks when its
 * axial force `|k·(len − rest)|` exceeds `threshold`. `k` = the spring stiffness,
 * or `1/(compliance + ε)` for an XPBD distance constraint.
 * `enabled == 0` or `threshold <= 0` disables tearing (equivalent to
 * `tear = None`).
 *
 * # Returns
 * `Bool::TRUE` on success (including disabling); `Bool::FALSE` when `id` is
 * unknown / world is null.
 */
struct Bool soft_body_set_tear_stress(struct WorldHandle *world,
                                      uint32_t id,
                                      double stress_to_break,
                                      uint8_t enabled);

/**
 * # Phase 27 — set the fracture-mechanics tear criterion (strain energy / fracture toughness threshold)
 *
 * Sets the tear criterion of soft body `id` to `Energy(threshold)`: any
 * structural edge breaks when its elastic strain energy `½·k·(len − rest)²`
 * exceeds `threshold` (a proxy for the critical fracture energy release rate).
 * `enabled == 0` or `threshold <= 0` disables tearing (equivalent to
 * `tear = None`).
 *
 * # Returns
 * `Bool::TRUE` on success (including disabling); `Bool::FALSE` when `id` is
 * unknown / world is null.
 */
struct Bool soft_body_set_tear_energy(struct WorldHandle *world,
                                      uint32_t id,
                                      double energy_to_break,
                                      uint8_t enabled);

/**
 * # Phase 27 — set the body-level orthotropic stiffness axes
 *
 * With `anisotropy != 0` and finite `x,y,z >= 0`, direction-dependent stiffness
 * is enabled: the effective XPBD compliance of each edge becomes
 * `base / (nᵀ·diag(x,y,z)·n)` (n is the unit edge direction), so edges aligned
 * with the x axis get stiffer when `x > 1`. Passing `enabled == 0` or
 * `x=y=z=0` disables it (every edge stays isotropic).
 *
 * # Returns
 * `Bool::TRUE` on success (including disabling); `Bool::FALSE` when `world` is
 * null / the vector contains a non-finite value / it contains a negative
 * component.
 */
struct Bool soft_body_set_anisotropy(struct WorldHandle *world,
                                     uint32_t id,
                                     double x,
                                     double y,
                                     double z,
                                     uint8_t enabled);

/**
 * # Phase 27 — set the viscoelastic (rate-dependent) constitutive law
 *
 * With `enabled != 0` and `rate_coefficient >= 0`: Kelvin-Voigt-style strain-rate
 * hardening is enabled — the effective stiffness is
 * `k_eff = k·(1 + rate_coefficient·|d(strain)/dt|)`, so fast-stretched edges are
 * stiffer than slowly stretched ones (polymer / viscoelastic behaviour).
 * `enabled == 0` or invalid parameters disable it (pure elasticity).
 *
 * # Returns
 * `Bool::TRUE` on success (including disabling); invalid parameters return
 * `Bool::FALSE`.
 */
struct Bool soft_body_set_viscoelastic(struct WorldHandle *world,
                                       uint32_t id,
                                       double rate_coefficient,
                                       uint8_t enabled);

/**
 * # Phase 27 — set a uniform temperature field (thermal expansion + temperature-dependent modulus)
 *
 * With `enabled != 0` and finite parameters satisfying
 * `stiffness_temp_coeff·|temp−ambient| < 1`, the temperature field is enabled —
 * the rest length of every edge grows as `rest·(1 + expansion·ΔT)` and the
 * stiffness softens as `k·(1 − stiffness_temp_coeff·ΔT)`. Disabling
 * (`enabled == 0` or invalid) returns to isothermal behaviour.
 *
 * # Returns
 * `Bool::TRUE` on success (including disabling); invalid parameters return
 * `Bool::FALSE`.
 */
struct Bool soft_body_set_thermal(struct WorldHandle *world,
                                  uint32_t id,
                                  double temp,
                                  double ambient,
                                  double expansion,
                                  double stiffness_temp_coeff,
                                  uint8_t enabled);

/**
 * # Phase 10 — set the plasticity parameters (permanent deformation / plasticine / memory foam)
 *
 * Sets the plasticity of soft body `id` to
 * `PlasticityParams { yield_strain, creep }`:
 * - When the elastic strain magnitude `|(|len| − rest)/rest|` of any structural
 *   edge (XPBD distance constraint or MassSpring spring) exceeds `yield_strain`,
 *   each step moves rest_length towards the current length by `creep` (clamped to
 *   `[0,1]`), so the deformation is permanently "frozen" instead of springing
 *   back.
 * - `enabled != 0` and `yield_strain > 0`: plasticity on (threshold=yield_strain,
 *   rate=creep).
 * - `enabled == 0`: plasticity off (equivalent to `plasticity = None`, i.e.
 *   fully elastic, the default).
 * - `yield_strain <= 0` or `creep <= 0`: treated as invalid, plasticity off.
 *
 * # Returns
 * `Bool::TRUE` on success (including disabling); `Bool::FALSE` when `id` is
 * unknown / world is null.
 *
 * # Safety
 * `world` must be valid; `yield_strain` / `creep` must be finite.
 */
struct Bool soft_body_set_plasticity(struct WorldHandle *world,
                                     uint32_t id,
                                     double yield_strain,
                                     double creep,
                                     uint8_t enabled);

/**
 * Phase 28 — trigger one plasticity projection manually (freeze the rest_length of
 * structural edges beyond `yield_strain` towards their current length by `creep`).
 * Plasticity normally applies automatically inside `step`; this FFI lets the caller
 * "set the shape" immediately without advancing a time step (for example, bake a
 * permanent deformation right after a single Minecraft block edit). It requires a
 * `PlasticityParams` configured through `soft_body_set_plasticity`, otherwise it
 * is a no-op.
 *
 * # Returns
 * `Bool::TRUE` when triggered; `Bool::FALSE` when `id` is unknown / world is null.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool soft_body_apply_plasticity(struct WorldHandle *world, uint32_t id);

/**
 * Phase 28 — trigger one tear pass manually: immediately discard every structural
 * edge that exceeds the `tear` threshold (strain / axial stress / strain energy,
 * as configured through `soft_body_set_tear_*`), deleting along with it the
 * triangle faces that lose their edge support. Tearing normally happens at the top
 * of `step`; this FFI lets the caller tear right away while "not advancing a time
 * step" (for example, loading a pre-torn state in one shot, or showing the fracture
 * at any moment inside an interlock loop). With no `tear` threshold configured it
 * is a no-op (returning `Bool::TRUE`).
 *
 * # Returns
 * `Bool::TRUE` when triggered (including the no-op); `Bool::FALSE` when `id` is
 * unknown / world is null.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool soft_body_tear_now(struct WorldHandle *world, uint32_t id);

/**
 * Phase 28 — read back the accumulated spring/damping force of every particle (for
 * debugging / visualisation). `out_forces` points to a writable buffer of
 * `capacity` `Vec3`s; entry `i` is the net force on particle `i` (computed from
 * `spring_damping_forces`). A buffer that is too small is truncated (never
 * out-of-bounds); the real particle count is returned (independent of capacity).
 * A null `out_forces` or `capacity == 0` only returns the count, writing nothing.
 *
 * # Safety
 * `world` must be valid; `out_forces` (if non-null) must point to at least
 * `capacity` `Vec3`s.
 */
uint32_t soft_body_read_spring_forces(const struct WorldHandle *world,
                                      uint32_t id,
                                      struct Vec3 *out_forces,
                                      uint32_t capacity);

/**
 * # Phase 11 — set the internal pressure (inflation / balloon model)
 *
 * Sets the internal pressure of soft body `id` to `pressure` (force/area). Every
 * step, in `compute_forces` (MassSpring) and `step_xpbd` (the predict step), an
 * outward push `F = pressure · area` is applied along the face normal of every
 * free particle of each **closed triangle mesh**, inflating the closed shell.
 * `pressure > 0` enables it; `pressure <= 0` counts as disabled (equivalent to
 * `pressure = None`, the default).
 *
 * It is a pure external force, structurally the same as the wind field; it
 * introduces no new solver mechanics. `self.triangles` must form a closed manifold
 * to behave like a real balloon; an open sheet bulges along the single-face normal.
 *
 * # Returns
 * `Bool::TRUE` on success; `Bool::FALSE` when `id` is unknown / world is null.
 *
 * # Safety
 * `world` must be valid; `pressure` must be finite.
 */
struct Bool soft_body_set_pressure(struct WorldHandle *world, uint32_t id, double pressure);

/**
 * # Phase 12 — enable/disable soft-body self-collision
 *
 * Sets the self-collision of soft body `id` to `radius` (the particle sphere
 * radius) + `stiffness` (the XPBD repulsion-constraint compliance, `0` = hard).
 * During every step's solve, any two free particles whose centre distance is
 * `< 2*radius` are pushed apart along the connecting line (each treated as a
 * sphere of that radius), but **direct structural neighbours** (particle pairs
 * already joined by a distance_constraint edge) are excluded so they are not
 * misreported as colliding. A uniform spatial hash does the broad phase and the
 * projection runs per iteration inside both the MassSpring and the XPBD paths —
 * pure position constraints, no new solver mechanics. Invalid parameters
 * (`radius <= 0` / `stiffness < 0` / non-finite) return `Bool::FALSE` and do not
 * enable it.
 *
 * # Returns
 * `Bool::TRUE` when enabled; `id` unknown / world is null / invalid parameters →
 * `Bool::FALSE`.
 *
 * # Safety
 * `world` must be valid; `radius` / `stiffness` must be finite.
 */
struct Bool soft_body_set_self_collision(struct WorldHandle *world,
                                         uint32_t id,
                                         double radius,
                                         double stiffness);

/**
 * # Phase 13 — change a single spring's stiffness at runtime
 *
 * Changes the stiffness (Hookean `k`) of the spring at index `index` (returned by
 * `soft_body_add_spring`) in soft body `id` to `stiffness`. It is meant for
 * tuning material heterogeneity in place after construction (for example making
 * the "bone" springs stiff and the "tendon" ones soft) without rebuilding the
 * topology. `stiffness < 0` or non-finite → returns `Bool::FALSE` and changes
 * nothing.
 *
 * # Returns
 * `Bool::TRUE` when modified; `id` unknown / `index` out of range / world is null
 * / invalid parameters → `Bool::FALSE`.
 *
 * # Safety
 * `world` must be valid; `stiffness` must be finite and non-negative.
 */
struct Bool soft_body_set_spring_stiffness(struct WorldHandle *world,
                                           uint32_t id,
                                           uint32_t index,
                                           double stiffness);

/**
 * # Phase 13 — change a single XPBD distance constraint's compliance at runtime
 *
 * Changes the XPBD distance-constraint compliance (compliance α) of the constraint
 * at index `index` (returned by `soft_body_add_distance_constraint`) in soft body
 * `id` to `compliance`. The XPBD solver reads each constraint's own compliance
 * (see `step_xpbd`), so different edges can have different stiffnesses.
 * `compliance < 0` or non-finite → returns `Bool::FALSE` and changes nothing.
 *
 * # Returns
 * `Bool::TRUE` when modified; `id` unknown / `index` out of range / world is null
 * / invalid parameters → `Bool::FALSE`.
 *
 * # Safety
 * `world` must be valid; `compliance` must be finite and non-negative.
 */
struct Bool soft_body_set_distance_constraint_compliance(struct WorldHandle *world,
                                                         uint32_t id,
                                                         uint32_t index,
                                                         double compliance);

/**
 * # Phase 19 — set the "compression" compliance of one distance constraint (anisotropic compliance)
 *
 * Sets the **compression** XPBD compliance `α_c` of distance constraint `index` in
 * soft body `id` to `compression`. That constraint originally had a single
 * `compliance` (shared by stretching and compression, i.e. isotropic). This
 * function lets it use the `compression` compliance independently when
 * **compressed** (`len < rest`, squeezed shorter) — a cloth/foam can then "resist
 * stretching but fold easily", which is standard anisotropic XPBD behaviour. The
 * `stretch` compliance is still controlled by
 * `soft_body_set_distance_constraint_compliance`; making the two equal returns to
 * isotropic behaviour. The solver picks the matching compliance per iteration from
 * the sign of the current strain. Invalid parameters (`index` out of range /
 * `compression` negative or non-finite) return `Bool::FALSE`.
 *
 * # Returns
 * `Bool::TRUE` on success; `id` unknown / constraint `index` out of range /
 * invalid parameters → `Bool::FALSE`.
 *
 * # Safety
 * `world` must be valid; `index` must be in `[0, constraint count)`;
 * `compression >= 0` and finite.
 */
struct Bool soft_body_set_distance_constraint_compression(struct WorldHandle *world,
                                                          uint32_t id,
                                                          uint32_t index,
                                                          double compression);

/**
 * # Phase 14 — enable/disable soft-soft collision between soft bodies (soft-soft / cross-body)
 *
 * Sets the soft-soft collision of soft body `id` to `radius` (the particle sphere
 * radius) + `stiffness` (the XPBD repulsion-constraint compliance, `0` = hard).
 * After the world-level step finishes, for any two soft bodies that **both** have
 * soft-soft collision enabled, free particles whose centre distance is
 * `< 2·min(ra,rb)` are pushed apart along the connecting line (each treated as a
 * sphere of that radius). It reuses the Phase 12 spatial hash + XPBD projection
 * primitives but walks soft-body pairs at the world level. Only inter-body pairs
 * are resolved (self-collision inside one body is Phase 12's job). Invalid
 * parameters (`radius <= 0` / `stiffness < 0` / non-finite) return `Bool::FALSE`
 * and do not enable it.
 *
 * # Returns
 * `Bool::TRUE` when enabled; `id` unknown / world is null / invalid parameters →
 * `Bool::FALSE`.
 *
 * # Safety
 * `world` must be valid; `radius` / `stiffness` must be finite.
 */
struct Bool soft_body_set_cross_collision(struct WorldHandle *world,
                                          uint32_t id,
                                          double radius,
                                          double stiffness);

/**
 * # Phase 20 — set the self-collision contact friction coefficient μ (0 ≤ μ ≤ 1)
 *
 * Self-collision must first be enabled with `soft_body_set_self_collision`. μ
 * controls what fraction of the tangential relative velocity at a contact is
 * damped (μ=0 no friction, μ=1 completely removes tangential sliding,
 * Coulomb-style). Invalid parameters (non-finite / out of range / self-collision
 * not enabled) return `Bool::FALSE` and change no state.
 */
struct Bool soft_body_set_self_collision_friction(struct WorldHandle *world,
                                                  uint32_t id,
                                                  double mu);

/**
 * # Phase 20 — set the soft-soft (cross-body) contact friction coefficient μ (0 ≤ μ ≤ 1)
 *
 * Cross-body collision must first be enabled with
 * `soft_body_set_cross_collision`. Semantics match self-collision friction: it
 * damps the tangential relative velocity at a contact. The effective μ is
 * `min(μ_a, μ_b)` of the two bodies (if either body is frictionless, the contact
 * is frictionless). Invalid parameters return `Bool::FALSE`.
 */
struct Bool soft_body_set_cross_collision_friction(struct WorldHandle *world,
                                                   uint32_t id,
                                                   double mu);

/**
 * # Phase 16 — enable/disable the volume-conservation constraint (separate compliance, decoupled from the distance solver)
 *
 * Sets the tetrahedral volume-constraint compliance of soft body `id` to
 * `compliance` (`0` = hard / incompressible). Once enabled, each tetrahedral
 * volume constraint inside `step_xpbd` is solved with `α̃ = compliance / dt²` —
 * independent of the distance solver's compliance, so edges can be very soft
 * while the volume stays hard (an incompressible blob). It is orthogonal to the
 * Phase 11 pressure: pressure is an outward inflating force, whereas this
 * constraint pulls the total volume back to its rest value. After disabling
 * (`clear`) the volume constraint falls back to the global solver compliance.
 *
 * # Returns
 * `Bool::TRUE` when enabled; `id` unknown / world is null / invalid parameters →
 * `Bool::FALSE`.
 *
 * # Safety
 * `world` must be valid; `compliance` must be finite and non-negative.
 */
struct Bool soft_body_set_volume_conservation(struct WorldHandle *world,
                                              uint32_t id,
                                              double compliance);

/**
 * # Phase 18 — set the global internal (structural) damping coefficient
 *
 * Sets the `damping` of soft body `id` to `d`. Every step multiplies the velocity
 * of each free particle by `1 - d` (jelly / slime style energy dissipation),
 * orthogonal to the Phase 0 spring axial damping and the Phase 13 per-constraint
 * compliance. `d=0` means no damping; `d in [0,1)` converges oscillations faster;
 * `d>=1` or invalid (non-finite / negative) returns `Bool::FALSE`.
 *
 * # Returns
 * `Bool::TRUE` when set; `id` unknown / world is null / invalid parameters →
 * `Bool::FALSE`.
 *
 * # Safety
 * `world` must be valid; `d` must be finite and `0 <= d < 1`.
 */
struct Bool soft_body_set_damping(struct WorldHandle *world, uint32_t id, double d);

/**
 * # Phase 17 — enable/disable cohesion between soft bodies (tearable adhesion glue)
 *
 * Sets the `cohesion` of soft body `id` to
 * `CohesionParams{radius, stiffness, break_distance}`. Once enabled, between this
 * soft body and *other* soft bodies that also enabled cohesion: free particles
 * that come within `radius` of each other are attracted to the contact distance
 * (`radius`), sticking the two bodies together (the dual of Phase 9 tearing). The
 * bond can break: if a pair has been pulled beyond `break_distance`, this step no
 * longer attracts (the glue tears). `break_distance=inf` means permanent glue.
 * After disabling (`clear`) they no longer stick. Invalid parameters (radius<=0 /
 * stiffness<0 / break_distance<=radius / any NaN) return `Bool::FALSE` and do not
 * enable it; note that `break_distance=inf` is legal (permanent glue).
 *
 * # Returns
 * `Bool::TRUE` when enabled; `id` unknown / world is null / invalid parameters →
 * `Bool::FALSE`.
 *
 * # Safety
 * `world` must be valid; the parameters must be finite and satisfy the
 * constraints.
 */
struct Bool soft_body_set_cohesion(struct WorldHandle *world,
                                   uint32_t id,
                                   double radius,
                                   double stiffness,
                                   double break_distance);

/**
 * Create an empty soft body in the world and return its `SoftBodyId`.
 *
 * The body starts in the `MassSpring` solver; switch it to XPBD with
 * [`soft_body_configure_solver`] if you intend to use distance/tetra constraints.
 *
 * # Returns
 * The `SoftBodyId` (as `u32`) on success, or `u32::MAX` on error (`ERR_*`).
 *
 * # Safety
 * `world` must be a valid world pointer returned by `world_create`.
 */
uint32_t soft_body_create(struct WorldHandle *world, struct Vec3 gravity);

/**
 * Clone a soft body into a new standalone body, returning the new body id.
 *
 * Deep-copies the source body verbatim —particles (position/velocity/inv_mass),
 * springs, distance constraints, tetrahedra (+ rest volumes), triangles, solver
 * selection, gravity, sleeping, damping, substeps, and every optional field
 * (wind, pressure, tearing, plasticity, self/cross collision, volume
 * conservation, cohesion). The original is untouched.
 *
 * The clone is intentionally **collision-decoupled** (`collide = false`): proxy
 * colliders live in the world's proxy table keyed by `SoftBodyId`, not inside the
 * body, so a copied `collide == true` would have no proxies to drive it and would
 * freeze. Call `soft_body_enable_collision` on the new id to rebuild proxies if the
 * clone needs collision response.
 *
 * Returns the new body id, or `u32::MAX` if `world` is null or `id` is unknown.
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
uint32_t soft_body_clone(struct WorldHandle *world, uint32_t id);

/**
 * Add a particle to a soft body.
 *
 * * `mass` —particle mass (> 0, finite). Ignored when `pinned` is non-zero
 *   (a pinned particle has infinite mass / `inv_mass = 0` and acts as an anchor).
 * * `x/y/z` —initial world position (finite).
 *
 * # Returns
 * The particle index (as `u32`) on success, or `u32::MAX` on error (`ERR_*`).
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
uint32_t soft_body_add_particle(struct WorldHandle *world,
                                uint32_t id,
                                double x,
                                double y,
                                double z,
                                double mass,
                                struct Bool pinned);

/**
 * Add a Hookean spring (edge) between two particles of a soft body.
 *
 * Used by the `MassSpring` solver. Returns `Bool::TRUE` on success.
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool soft_body_add_spring(struct WorldHandle *world,
                                 uint32_t id,
                                 uint32_t a,
                                 uint32_t b,
                                 double stiffness,
                                 double damping);

/**
 * Add an XPBD distance constraint (edge) between two particles.
 *
 * Used by the `Xpbd` solver; switch the body to XPBD first with
 * [`soft_body_configure_solver`]. Returns `Bool::TRUE` on success.
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool soft_body_add_distance_constraint(struct WorldHandle *world,
                                              uint32_t id,
                                              uint32_t a,
                                              uint32_t b,
                                              double compliance);

/**
 * Add a tetrahedral volume element `[a, b, c, d]` to a soft body.
 *
 * Used by the `Xpbd` solver's volume-preservation constraint; the rest
 * (reference) signed volume is cached at add time. Returns `Bool::TRUE` on
 * success.
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool soft_body_add_tetrahedron(struct WorldHandle *world,
                                      uint32_t id,
                                      uint32_t a,
                                      uint32_t b,
                                      uint32_t c,
                                      uint32_t d);

/**
 * # Phase 21 - adaptive tetrahedral subdivision (1 -> 4 barycentric split).
 *
 * Inserts one new particle at the centroid of each source tetrahedron and replaces
 * it with four sub-tetrahedra sharing that centroid. The four sub-volumes sum to the
 * parent volume, so the XPBD volume-conservation constraint (Phase 16) stays
 * consistent; the centroid is a vertex of every sub-tet, so no extra distance edges
 * are added (that would over-constrain the solve). A source tet is split only when
 * its longest edge exceeds `max_edge_len`; pass a non-finite value to subdivide all.
 * The shell topology (`triangles`) is left untouched (volumetric refinement only).
 * Returns the number of source tetrahedra actually split (0 if none qualified).
 * Unknown id or a body with no tetrahedra returns 0 with no side effect.
 */
uint32_t soft_body_subdivide_tetrahedra(struct WorldHandle *world,
                                        uint32_t id,
                                        double max_edge_len);

/**
 * Phase 6 —cloth: add a triangular face `[a, b, c]` to a soft body's shell
 * topology. The three structural edges are registered automatically as
 * distance constraints (rest length from current spacing); duplicate edges
 * shared with neighbouring triangles are de-duplicated inside rapier. Bending
 * is composed separately by the caller via `soft_body_add_bending` (a single
 * cross-diagonal distance constraint) —no new mechanics, fully reusing the
 * existing XPBD distance solver.
 *
 * Returns `Bool::TRUE` on success. `Bool::FALSE` if the body/id is unknown, an
 * index is out of bounds or duplicated, or the face is degenerate (a zero-length
 * edge).
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool soft_body_add_triangle(struct WorldHandle *world,
                                   uint32_t id,
                                   uint32_t a,
                                   uint32_t b,
                                   uint32_t c);

/**
 * Phase 6 —cloth: add a single bending edge between particles `p` and `q` as
 * a distance constraint (rest length from current spacing). Compose bending
 * across a quad by calling this for its two diagonals, or across a fold line by
 * linking the un-shared vertices of two adjacent triangles. Reuses the existing
 * XPBD distance solver (no new mechanics).
 *
 * Returns `Bool::TRUE` on success. `Bool::FALSE` if the body/id is unknown, an
 * index is out of bounds, or the endpoints coincide.
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool soft_body_add_bending(struct WorldHandle *world, uint32_t id, uint32_t p, uint32_t q);

/**
 * Switch a soft body's solver.
 *
 * * `solver_mode` — `0` = `MassSpring` (Hookean springs, semi-implicit Euler);
 *   `1` = `Xpbd { iterations, compliance }` (position-based distance + volume
 *   constraints).
 * * `iterations` — XPBD Gauss-Seidel iterations (> 0 when `solver_mode == 1`).
 * * `compliance` — XPBD default compliance (≥ 0, finite).
 *
 * Returns `Bool::TRUE` on success.
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool soft_body_configure_solver(struct WorldHandle *world,
                                       uint32_t id,
                                       uint32_t solver_mode,
                                       uint32_t iterations,
                                       double compliance);

/**
 * Build a tetrahedral-mesh soft body from raw particle positions and tetrahedra,
 * then switch it to the XPBD solver so the volume constraints are active.
 *
 * `particles` is a `particles_len`-long array of `Vec3`; `tets` is a flat array
 * of `tets_len * 4` `u32` vertex indices (`[a,b,c,d, a,b,c,d, ...]`). For every
 * tetrahedron, its 6 edges are added as XPBD distance constraints (deduplicated
 * across shared edges). Finally the body is configured with `iterations`/`compliance`.
 *
 * Returns the new `SoftBodyId` (as `u32`) or `u32::MAX` on error.
 *
 * # Safety
 * `world` must be a valid world pointer. `particles`/`tets` must point to arrays
 * of at least `particles_len` / `tets_len*4` elements respectively.
 */
uint32_t soft_body_build_tetra_mesh(struct WorldHandle *world,
                                    struct Vec3 gravity,
                                    const struct Vec3 *particles,
                                    uint32_t particles_len,
                                    const uint32_t *tets,
                                    uint32_t tets_len,
                                    double particle_mass,
                                    double compliance,
                                    uint32_t iterations);

/**
 * Build a rope / hair strand soft body from a start point to an end point.
 *
 * * `start_x/y/z` / `end_x/y/z` — the two endpoints of the strand (finite).
 *   The `n` particles are placed at uniform `t = i/(n-1)` interpolation
 *   (`i ∈ [0, n)`), so the strand is straight at rest.
 * * `n` — particle count; must be `>= 2`.
 * * `particle_mass` — mass of each (dynamic) particle (`> 0`, finite).
 * * `compliance` / `iterations` — XPBD stretch parameters for the segment
 *   edges (and the bending edges when `bending != 0`).
 * * `pin_start` / `pin_end` — when non-zero, clamp that endpoint's particle to
 *   infinite mass (anchor). A hanging rope uses `pin_start = 1, pin_end = 0`;
 *   a free strand uses both `0`.
 * * `closed` — when non-zero, the strand is a closed loop: an extra edge links
 *   the last particle back to the first (and, with `bending`, the wrap-around
 *   bending edge too). Useful for necklaces / rings.
 * * `bending` — when non-zero, every adjacent triple gets a bending distance
 *   constraint across its outer particles (rest length from the straight rest
 *   spacing), giving the strand resistance to sharp folding (hair-like).
 *
 * The body is switched to the XPBD solver automatically. Returns the new
 * `SoftBodyId` (as `u32`) or `u32::MAX` on error (`ERR_*`).
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
uint32_t soft_body_build_rope(struct WorldHandle *world,
                              double start_x,
                              double start_y,
                              double start_z,
                              double end_x,
                              double end_y,
                              double end_z,
                              uint32_t n,
                              double particle_mass,
                              double compliance,
                              uint32_t iterations,
                              uint8_t pin_start,
                              uint8_t pin_end,
                              uint8_t closed,
                              uint8_t bending);

/**
 * Build a regular grid / block soft body filling the axis-aligned box
 * `[min_*, max_*]` with `nx × ny × nz` particles spaced uniformly.
 *
 * * `min_*` / `max_*` —box extents (all finite, `max_* > min_*` per axis).
 * * `nx` / `ny` / `nz` —particle counts per axis; each must be `>= 1`.
 *   Total particle count = `nx * ny * nz` (capped to avoid runaway allocation:
 *   rejects if `> 1_000_000`).
 * * `particle_mass` —mass of each (dynamic) particle (`> 0`, finite).
 * * `compliance` / `iterations` —XPBD stretch parameters for the grid edges.
 * * `pin_boundary` —when non-zero, every particle on the outer surface of the
 *   grid (any index at `0` or `n-1` on any axis) is pinned to infinite mass,
 *   so the block hangs/sits from its boundary like a fixed jelly mould.
 *
 * Face-adjacent neighbours (6-connectivity) are linked by XPBD distance
 * constraints (de-duplicated). The body is switched to the XPBD solver
 * automatically. Returns the new `SoftBodyId` (as `u32`) or `u32::MAX` on error.
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
uint32_t soft_body_build_grid(struct WorldHandle *world,
                              double min_x,
                              double min_y,
                              double min_z,
                              double max_x,
                              double max_y,
                              double max_z,
                              uint32_t nx,
                              uint32_t ny,
                              uint32_t nz,
                              double particle_mass,
                              double compliance,
                              uint32_t iterations,
                              uint8_t pin_boundary);

/**
 * Number of live soft bodies in the world.
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
uint32_t soft_body_count(const struct WorldHandle *world);

/**
 * Number of particles in a soft body. Returns `u32::MAX` for an unknown id.
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
uint32_t soft_body_particle_count(const struct WorldHandle *world, uint32_t id);

/**
 * Read back a particle's position and velocity.
 *
 * `out_pos` / `out_vel` must point to writable `Vec3`; either may be null to
 * skip that output. Returns `Bool::TRUE` on success.
 *
 * # Safety
 * `world` must be a valid world pointer; `out_pos`/`out_vel` (if non-null) must
 * point to writable `Vec3`.
 */
struct Bool soft_body_get_particle(const struct WorldHandle *world,
                                   uint32_t id,
                                   uint32_t index,
                                   struct Vec3 *out_pos,
                                   struct Vec3 *out_vel);

/**
 * Set a single particle's linear velocity to `(vx, vy, vz)`, overwriting it.
 *
 * Pinned particles (`inv_mass == 0`) are skipped —their velocity is meaningless
 * because the integrator reseeds it from the bound rigid body every step, so this
 * returns `Bool::FALSE` for them. `Err::FALSE` is also returned for a null world,
 * an unknown body id, or an out-of-range `index`. On success the particle's `vel`
 * field is updated in place and `Bool::TRUE` is returned.
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool soft_body_set_particle_velocity(struct WorldHandle *world,
                                            uint32_t id,
                                            uint32_t index,
                                            double vx,
                                            double vy,
                                            double vz);

/**
 * Remove a particle (and every spring / distance constraint / tetrahedron that
 * references it) from a soft body, keeping the remaining topology valid.
 * Returns `Bool::TRUE` on success.
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool soft_body_remove_particle(struct WorldHandle *world, uint32_t id, uint32_t index);

/**
 * Apply a linear impulse to a single soft-body particle.
 *
 * The impulse `J = (fx, fy, fz)` changes the particle velocity by `J * inv_mass`,
 * i.e. `p.vel += J * p.inv_mass`. For collision-coupled bodies the updated velocity
 * is pushed into the particle's proxy rigid body at the next step (see the
 * soft-body/rigid-body coupling loop), so a contact reaction naturally follows; for
 * non-coupled bodies the fork integrator consumes `p.vel` directly. Pinned particles
 * (`inv_mass == 0`, e.g. anchors) are unaffected. This is the primitive for
 * grab/poke/kick interactions on a single vertex. Pure state mutation: no solver
 * structural change.
 *
 * Returns `Bool::TRUE` on success, `Bool::FALSE` if `world` is null, `id` is unknown,
 * `index` is out of bounds, or any component of the impulse is non-finite.
 *
 * # Safety
 * `world` must be a valid world pointer.
 */
struct Bool soft_body_apply_particle_impulse(struct WorldHandle *world,
                                             uint32_t id,
                                             uint32_t index,
                                             double fx,
                                             double fy,
                                             double fz);

/**
 * Read the axis-aligned bounding box (min/max corners) and centroid of a soft body.
 *
 * Computes the AABB and the per-particle average position (`centroid`) from the
 * body's current particle positions. Useful for frustum culling, broad-phase
 * spatial queries, LOD, and nearest-neighbour tests against other bodies. Pure
 * read-out: does not affect the solver. Bodies with zero particles return
 * `Bool::FALSE` (the box is undefined).
 *
 * Any of `out_min`/`out_max`/`out_centroid` may be null to skip that output.
 *
 * Returns `Bool::TRUE` on success, `Bool::FALSE` if `world` is null, `id` is
 * unknown, or the body has no particles.
 *
 * # Safety
 * `world` must be a valid world pointer; non-null output pointers must each target
 * a writable `Vec3`.
 */
struct Bool soft_body_read_aabb(const struct WorldHandle *world,
                                uint32_t id,
                                struct Vec3 *out_min,
                                struct Vec3 *out_max,
                                struct Vec3 *out_centroid);

/**
 * Return the exact serialized size (in bytes) of a soft body's state, or
 * `u32::MAX` if `world` is null or `id` is unknown. Allocate a buffer of this
 * size before calling [`soft_body_save_state`].
 */
uint32_t soft_body_state_size(const struct WorldHandle *world, uint32_t id);

/**
 * Serialize a soft body's full state into `out` (capacity `out_capacity` bytes).
 *
 * Returns `Bool::TRUE` on success, or `Bool::FALSE` if `world`/`id` is invalid or
 * the buffer is too small (`ERR_CAPACITY`). Call [`soft_body_state_size`] first to
 * size the buffer. The blob is portable across bodies (feed it to
 * [`soft_body_restore_state`] on the same or a new id).
 */
struct Bool soft_body_save_state(const struct WorldHandle *world,
                                 uint32_t id,
                                 uint8_t *out,
                                 uint32_t out_capacity);

/**
 * Restore a soft body's full state from `data` (length `data_len` bytes) into the
 * body `id`. The body must already exist (created with [`soft_body_create`]); this
 * replaces its entire state. Returns `Bool::FALSE` on a null world / unknown id /
 * buffer underflow / magic-or-version mismatch / a topology index outside the
 * particle array (`ERR_INVALID_ARGUMENT`). A corrupt blob never leaves a
 * half-built body —the whole state is built in a temporary first, then swapped
 * in via `get_mut`.
 */
struct Bool soft_body_restore_state(struct WorldHandle *world,
                                    uint32_t id,
                                    const uint8_t *data,
                                    uint32_t data_len);

struct Bool soft_body_destroy(struct WorldHandle *world, uint32_t id);

/**
 * Bulk read-back of particles: position (world-space) + inverse mass (0 = pinned).
 * `out_pos` must have room for at least `capacity` `Vec3`s; `out_inv_mass` for at
 * least `capacity` `f64`s. A null out-parameter skips that channel (only non-null
 * channels are written), but the total particle count is still returned.
 */
uint32_t soft_body_read_particles(const struct WorldHandle *world,
                                  uint32_t id,
                                  struct Vec3 *out_pos,
                                  double *out_inv_mass,
                                  uint32_t capacity);

/**
 * Bulk read-back of edges (springs + distance constraints merged). Every edge is 2
 * `u32` particle indices. `out_edges` must have room for at least `capacity`
 * `u32`s (i.e. `capacity/2` edges). Edge order: all springs first, then all
 * distance_constraints (together with `soft_body_read_tetrahedra` this lets the
 * render layer tell soft edges from hard ones, if it needs to).
 */
uint32_t soft_body_read_edges(const struct WorldHandle *world,
                              uint32_t id,
                              uint32_t *out_edges,
                              uint32_t capacity);

/**
 * Bulk read-back of tetrahedra (XPBD volume-constraint cells). Every tetrahedron is
 * 4 `u32` particle indices. `out_tets` must have room for at least `capacity`
 * `u32`s (i.e. `capacity/4` tetrahedra).
 */
uint32_t soft_body_read_tetrahedra(const struct WorldHandle *world,
                                   uint32_t id,
                                   uint32_t *out_tets,
                                   uint32_t capacity);

/**
 * Phase 6 — cloth: bulk read-back of triangle faces (shell topology). Every
 * triangle is 3 `u32` particle indices. `out_tris` must have room for at least
 * `capacity` `u32`s (i.e. `capacity/3` triangles). Together with
 * `soft_body_read_edges` this lets the render layer tell structural edges from
 * bending edges.
 */
uint32_t soft_body_read_triangles(const struct WorldHandle *world,
                                  uint32_t id,
                                  uint32_t *out_tris,
                                  uint32_t capacity);

/**
 * Phase 27 (B7): exports the soft body's true triangle surface mesh (not the
 * per-particle Ball proxy approximation). Writes up to `vert_cap` vertices (3 f64
 * each) into `out_verts` and up to `tri_cap` triangle indices (3 u32 each) into
 * `out_tris`. Returns the vertex count (so the caller can size its buffers); either
 * buffer may be null to query sizes only. Triangle count comes from
 * `soft_body_read_surface_triangle_count`. This enables mesh-level collision queries
 * (ray-cast, closest-point projection vs static terrain) against the actual surface.
 */
uint32_t soft_body_read_surface_mesh(const struct WorldHandle *world,
                                     uint32_t id,
                                     double *out_verts,
                                     uint32_t vert_cap,
                                     uint32_t *out_tris,
                                     uint32_t tri_cap);

/**
 * Phase 27 (B7): returns the triangle count of a soft body's surface mesh.
 */
uint32_t soft_body_read_surface_triangle_count(const struct WorldHandle *world, uint32_t id);

/**
 * Compatibility entry kept for ABI stability — **not a per-body solver**.
 *
 * Soft-body solving has exactly one implementation: the upstream XPBD solve
 * that `world_step` runs (`soft_upstream::prepare` → `pipeline.step` →
 * `soft_upstream::collect`). `soft_data::SoftBody` carries no integrator of its
 * own, and the only solve entry in the crate takes the whole world, so this
 * entry cannot advance one body without either duplicating the solver or
 * stepping every other body behind the host's back.
 *
 * It is therefore **reserved for a host-side integrator / a future per-body
 * solver and is not provided today**: the entry validates its arguments and
 * then always reports `ERR_UNSUPPORTED` naming `world_step`, instead of
 * returning success without moving the body. The name and signature are part of
 * the published C ABI and do not change.
 *
 * A host that integrates a soft body itself owns the state: the ABI offers
 * [`soft_body_read_particles`] for the read side and
 * [`soft_body_save_state`] / [`soft_body_restore_state`] to install a full
 * state back (there is no per-particle position setter).
 *
 * # Returns
 * `ERR_NULL_POINTER` for a null world, `ERR_NOT_FOUND` for an unknown `id`,
 * otherwise `ERR_UNSUPPORTED`. `dt` is accepted for ABI compatibility and
 * ignored; it is not validated because no integration happens.
 */
uint32_t soft_body_step_mass_spring(struct WorldHandle *world, uint32_t id, double dt);

/**
 * Compatibility entry for the historical backward-Euler comparison path
 * (`soft_body_step_mass_spring` = explicit, this = implicit).
 *
 * Both paths were part of the fork's per-body `SoftBody::step`, which no longer
 * exists: solving is unified into `world_step` (one upstream XPBD solve for the
 * whole world). Like [`soft_body_step_mass_spring`], this entry is **reserved
 * for a host-side integrator and is not provided today**, and it reports
 * `ERR_UNSUPPORTED` after validating `world` and `id` rather than pretending to
 * have advanced the body. The name and signature are part of the published
 * C ABI and do not change.
 *
 * # Returns
 * `ERR_NULL_POINTER` for a null world, `ERR_NOT_FOUND` for an unknown `id`,
 * otherwise `ERR_UNSUPPORTED`. `dt` is accepted for ABI compatibility and
 * ignored; it is not validated because no integration happens.
 */
uint32_t soft_body_step_implicit(struct WorldHandle *world, uint32_t id, double dt);

/**
 * Read per-edge normalized strain (stress proxy) for a soft body.
 *
 * Edges are enumerated in the same order as [`soft_body_read_edges`]: every
 * `Spring` first, then every `DistanceConstraint`. For each edge the function
 * writes `strain = (current_len - rest) / rest` (0.0 when `rest == 0`) into
 * `out_strain[..]`. Returns the total edge count (so the caller can size its
 * buffer); when `out_strain` is null or `capacity` is 0 the count is returned
 * without writing.
 *
 * This is a pure read-out for debug visualisation / "tear risk" UI; it does
 * not affect the solver. Symmetry / determinism are irrelevant because no state
 * is mutated.
 *
 * # Safety
 * `world` must be a valid world pointer. `out_strain` must point to an array of
 * at least `capacity` `f64` elements when non-null.
 */
uint32_t soft_body_read_stress(const struct WorldHandle *world,
                               uint32_t id,
                               double *out_strain,
                               uint32_t capacity);

/**
 * Uniformly scale the rest length of every structural edge (springs + XPBD
 * distance constraints) in a soft body by `factor`.
 *
 * This is a one-shot state mutation (not a per-step force): it multiplies each
 * `Spring::rest_length` and `DistanceConstraint::rest` by `factor`. It is the
 * cheap primitive behind "breathing" / "muscle contraction" / "squeeze-stretch"
 * effects —previously users had to retune every edge by hand. `factor` must be
 * strictly positive; a non-positive value returns `ERR_INVALID_ARGUMENT` and
 * touches nothing.
 *
 * Returns the number of edges scaled (springs + distance constraints), or 0 on
 * null world / unknown id / invalid factor.
 */
uint32_t soft_body_scale_rest_length(struct WorldHandle *world, uint32_t id, double factor);

/**
 * Read per-triangle unit normals for a soft body.
 *
 * Triangles are enumerated in the order returned by [`soft_body_read_triangles`].
 * For each triangle `T = (i0, i1, i2)` the function writes the unit normal
 * `(p1 - p0) × (p2 - p0)` normalized into `out_normals[3*k .. 3*k+3]`. Returns
 * the triangle count (so the caller can size its buffer); when `out_normals` is
 * null or `capacity` is 0 the count is returned without writing. Degenerate
 * triangles yield a zero normal, and so does a triangle whose vertex indices
 * fall outside the body's particle array: that case also reports `ERR_INTERNAL`
 * (inconsistent topology) and still returns the triangle count, so every slot
 * the caller may read has been written instead of panicking.
 *
 * Pure read-out for rendering / debug visualisation; does not affect the solver.
 *
 * # Safety
 * `world` must be a valid world pointer. `out_normals` must point to an array of
 * at least `capacity` `f64` elements when non-null.
 */
uint32_t soft_body_read_normals(const struct WorldHandle *world,
                                uint32_t id,
                                double *out_normals,
                                uint32_t capacity);

/**
 * Read the per-particle net contact force for a collision-coupled soft body.
 *
 * For each free particle that has a proxy collider, the function sums the
 * `ContactPair::total_impulse` over every active contact pair touching that
 * collider, writing the net force vector into `out_fx/out_fy/out_fz[k]`. This is
 * the contact reaction the soft body exerts/feels through its proxy colliders —
 * the primitive behind "step on a soft cushion and get pushed back up" logic.
 *
 * Returns the particle count (so the caller can size its buffer); when `out_fx`
 * is null or `capacity` is 0 the count is returned without writing. Bodies with
 * `collide == false` (no proxies) yield zero force for every particle. Pure
 * read-out: does not affect the solver.
 *
 * # Safety
 * `world` must be a valid world pointer. `out_fx/out_fy/out_fz` must each point
 * to an array of at least `capacity` `f64` elements when non-null.
 */
uint32_t soft_body_read_contact_force(const struct WorldHandle *world,
                                      uint32_t id,
                                      double *out_fx,
                                      double *out_fy,
                                      double *out_fz,
                                      uint32_t capacity);

/**
 * Set the extra solver iterations applied at end-of-step sync for a soft body.
 *
 * Official semantics: `n` (clamped to the engine's `max_extra_substeps` cap of 4)
 * extra constraint-projection passes are run on top of the base solver iterations
 * at the end of each step. This is *not* a time subdivision of the frame `dt`:
 * the frame is still integrated once. Higher `n` improves convergence of stiff /
 * high-compliance edges at extra CPU cost. `n == 0` is rejected and leaves the
 * previous value unchanged.
 *
 * Returns the new substep count, or 0 on null world / unknown id / invalid `n`.
 */
uint32_t soft_body_set_substeps(struct WorldHandle *world, uint32_t id, uint32_t n);

/**
 * Dig out a single voxel cell of a soft body built via `soft_body_voxel_build`,
 * removing the particle that occupies it (plus its incident springs/constraints)
 * and rebuilding the voxel→particle map so further digs stay consistent.
 *
 * Returns `Bool::TRUE` on success. `Bool::FALSE` if the body/id is unknown, the
 * cell is out of bounds, or the cell is already empty/dug.
 *
 * # Safety
 * `world` must be a valid world pointer returned by `world_create`.
 */
struct Bool soft_body_voxel_dig(struct WorldHandle *world,
                                uint32_t id,
                                uint32_t cell_x,
                                uint32_t cell_y,
                                uint32_t cell_z);

/**
 * Enable or disable rigid-body collision coupling for a soft body.
 *
 * When `enabled` is `Bool::TRUE`, one dynamic `Ball` collider (radius `particle_radius`)
 * is created per free particle and registered in the world's collision-proxy table; the
 * body's `collide` flag is set so the integration layer drives its particles from the
 * proxies. When `Bool::FALSE`, any existing proxies are removed and `collide` is cleared.
 *
 * Returns `Bool::TRUE` on success.
 *
 * # Safety
 * `world` must be a valid world pointer returned by `world_create`.
 */
struct Bool soft_body_enable_collision(struct WorldHandle *world,
                                       uint32_t id,
                                       double particle_radius,
                                       struct Bool enabled);

/**
 * Bind a skeleton (a list of rigid bodies acting as bones) to a soft body for
 * linear-blend skinning (LBS). Records each bone's current world transform as its
 * bind pose and precomputes the inverse; per-particle weights are then set with
 * [`soft_body_set_vertex_weights`]. `world_step` applies the skinning every step.
 *
 * * `bone_count` — number of bones (≤ `bones.len()`).
 * * `bones` — pointer to `bone_count` `RigidBodyHandleRaw` (packed `u64`) values.
 *
 * Returns the number of bones bound, or `0` on error.
 *
 * # Safety
 * `world` must be valid; `bones` must point to `bone_count` valid handle words.
 */
uint32_t soft_body_bind_skeleton(struct WorldHandle *world,
                                 uint32_t id,
                                 uint32_t bone_count,
                                 const uint64_t *bones);

/**
 * Bind one soft-body particle to up to 4 bones with linear-blend-skinning
 * weights. Weights need not be normalized; they are normalized here. The
 * particle's current world position is recorded as its rest pose and converted
 * into each bone's bind-pose frame for the per-step skinning.
 *
 * * `bone_indices` —pointer to `4` `u32` bone slots (unused slots ignored).
 * * `weights` —pointer to `4` `f64` weight slots.
 *
 * Returns `Bool::TRUE` on success.
 *
 * # Safety
 * `world` must be valid; `bone_indices`/`weights` must point to 4 elements.
 */
struct Bool soft_body_set_vertex_weights(struct WorldHandle *world,
                                         uint32_t id,
                                         uint32_t particle_index,
                                         const uint32_t *bone_indices,
                                         const double *weights);

/**
 * Number of scalar properties allocated so far. The C side uses it for forward
 * compatibility probing: an old library returns a smaller number, from which the
 * host derives which `SOFT_PARAM_*` are unavailable.
 *
 * This number **only ever grows**, and a reclaimed value is **never reused**.
 */
uint32_t soft_body_param_abi_version(void);

/**
 * Generic scalar-property write channel.
 *
 * Semantics (three rules, as documented for this parameter channel):
 *
 * 1. **Failure means "unchanged", not "set to 0"** — if any validation step fails,
 *    the entity state stays completely unchanged.
 * 2. **An unknown `param` returns `ERR_INVALID_ARGUMENT`** — no panic, no silent
 *    treatment as 0.
 * 3. The property name and value range of each `param` are the ones documented on
 *    the matching `SOFT_PARAM_*` constant above.
 *
 * # Returns
 * `Bool::TRUE` on success; world null → `ERR_NULL_POINTER`; `id` unknown →
 * `ERR_NOT_FOUND`; `param` unallocated or its value out of range →
 * `ERR_INVALID_ARGUMENT`.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool soft_body_set_param(struct WorldHandle *world,
                                uint32_t id,
                                uint32_t param,
                                double value);

/**
 * The `u8`-returning variant; semantics as in [`soft_body_set_param`].
 *
 * # Safety
 * Same as [`soft_body_set_param`].
 */
uint8_t soft_body_set_param_flag(struct WorldHandle *world,
                                 uint32_t id,
                                 uint32_t param,
                                 double value);

/**
 * Generic scalar-property read channel.
 *
 * # Returns
 * `Bool::TRUE` on success, with the value written into `out`; any failure leaves
 * **`out` untouched** (semantics rule 1). `out` null → `ERR_NULL_POINTER`; `param`
 * unallocated or the property not readable → `ERR_INVALID_ARGUMENT`.
 *
 * In this slice `substeps` / `damping` / `pressure` are readable, whereas
 * `corotated` / `neo_hookean` / `activation` and the three properties that
 * "require a prerequisite feature first" are not — the former have no body-level
 * scalar, and the latter depend on the state of an `Option` payload, where clearly
 * reporting "not readable" beats inventing a number.
 *
 * # Safety
 * `world` must be valid; `out` must point to at least one writable `f64`.
 */
struct Bool soft_body_get_param(struct WorldHandle *world,
                                uint32_t id,
                                uint32_t param,
                                double *out);

/**
 * Number of clear properties allocated so far. It is counted independently of
 * `soft_body_param_abi_version`, because the property sets of the two channels do
 * not coincide (for example `damping` can be set but has no clear).
 */
uint32_t soft_body_clear_param_abi_version(void);

/**
 * Generic property-clear channel: sets a property back to "absent".
 *
 * # Returns
 * `Bool::TRUE` on success; world null → `ERR_NULL_POINTER`; `id` unknown →
 * `ERR_NOT_FOUND`; `param` unallocated → `ERR_INVALID_ARGUMENT`.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool soft_body_clear_param(struct WorldHandle *world, uint32_t id, uint32_t param);

/**
 * Number of indexed properties allocated so far.
 */
uint32_t soft_body_indexed_param_abi_version(void);

/**
 * Per-element property write channel.
 *
 * # Returns
 * `Bool::TRUE` on success; world null → `ERR_NULL_POINTER`; `id` unknown or `index`
 * out of range → `ERR_NOT_FOUND`; `param` unallocated or its value out of range →
 * `ERR_INVALID_ARGUMENT`.
 *
 * # Safety
 * `world` must be valid.
 */
struct Bool soft_body_set_indexed_param(struct WorldHandle *world,
                                        uint32_t id,
                                        uint32_t param,
                                        uint32_t index,
                                        double value);

/**
 * Distribute the pipeline passes through the push/pop engine.
 *
 * The engine claims a batch, pushes its first index and pops it back, so the result
 * cannot depend on the worker count: the switch trades a little bookkeeping for
 * parallel throughput and never changes the numbers.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool soft_pipeline_set_push_pop(struct WorldHandle *world, struct Bool enabled);

/**
 * Set the Jacobi strain limiter.
 *
 * `limit` is a ratio (`0.05` folds edges stretched past 5% back), and it must be finite
 * and `>= 0`; a value of `0` limits every edge to its rest length. `omega` is the
 * under-relaxation in `[0, 1]` and `iterations` the number of projection passes per step
 * (at least `1`). The projection only ever pulls over-stretched ends *together*, so it
 * cannot inject stretch and cannot compress the material below what the solver decided.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool soft_pipeline_set_strain_limit(struct WorldHandle *world,
                                           double limit,
                                           double omega,
                                           uint32_t iterations);

/**
 * Turn the strain limiter off, keeping the rest of the configuration.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool soft_pipeline_clear_strain_limit(struct WorldHandle *world);

/**
 * Set the force-cancellation policy.
 *
 * * `mode` — [`MPS_SOFT_PIPELINE_CANCEL_MODE_OFF`],
 *   [`MPS_SOFT_PIPELINE_CANCEL_MODE_GRADUAL`] or
 *   [`MPS_SOFT_PIPELINE_CANCEL_MODE_INSTANT`];
 * * `rate_per_s` — fraction of the opposed force absorbed per second (gradual only,
 *   `>= 0`; ignored by the other modes);
 * * `kinds` — mask of the cancellable kinds (`MPS_SOFT_PIPELINE_CANCEL_*`); gravity,
 *   friction, contact reaction and event forces are never cancellable whatever the
 *   mask says;
 * * `min_resistance` — resistances weaker than this are ignored (`>= 0`);
 * * `blocked_speed` — speed along the force below which a body counts as blocked
 *   (`>= 0`);
 * * `residual` — fraction of each entry never cancelled, in `[0, 1)`;
 * * `max_cancel_per_step` — hard cap on the force one body may lose per step (`>= 0`).
 *
 * The resistance is the material's elastic load over the body's edges (or the body's
 * contact load when it has contacts), the soft-body counterpart of the rigid pipeline's
 * contact resistance.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool soft_pipeline_set_cancel(struct WorldHandle *world,
                                     uint32_t mode,
                                     double rate_per_s,
                                     uint32_t kinds,
                                     double min_resistance,
                                     double blocked_speed,
                                     double residual,
                                     double max_cancel_per_step);

/**
 * Turn force cancellation off, keeping the rest of the configuration.
 *
 * The stored registry forces are untouched: they are applied as stored again from the
 * next step.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool soft_pipeline_clear_cancel(struct WorldHandle *world);

/**
 * Read the switches back.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `out` must point to writable space for
 * one [`SoftPipelineConfigReport`].
 */
struct Bool soft_pipeline_get_config(const struct WorldHandle *world,
                                     struct SoftPipelineConfigReport *out);

/**
 * Set the GPU policy: [`MPS_SOFT_PIPELINE_GPU_MODE_AUTO`] probes a device on the next
 * step, [`MPS_SOFT_PIPELINE_GPU_MODE_OFF`] never touches one.
 *
 * Switching back to `AUTO` is refused with `ERR_UNSUPPORTED` once a latch has closed the
 * GPU path (a [`soft_pipeline_disable_gpu`], a
 * [`soft_pipeline_disable_gpu_globally`], `RAPIER_SOFT_GPU` or `RAPIER_GPU`). The
 * limiter still needs a strain limit to have anything to project.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool soft_pipeline_set_gpu_mode(struct WorldHandle *world, uint32_t mode);

/**
 * Read back the GPU policy (`u32::MAX` on a null world).
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint32_t soft_pipeline_get_gpu_mode(const struct WorldHandle *world);

/**
 * Set the edge count below which the limiter stays on the CPU even when a device is
 * available.
 *
 * The test is `edges < min_edges`, so `0` disables the threshold and a value above the
 * edge stream keeps the projection on the CPU. The default is 8192: one dispatch plus a
 * read-back per stage costs more than a tiny projection. Below the threshold the backend
 * report names `MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_TOO_FEW_EDGES`.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool soft_pipeline_set_gpu_threshold(struct WorldHandle *world, uint32_t min_edges);

/**
 * Set which adapters the strain limiter may select.
 *
 * * `allow_software` — accept a software rasteriser (WARP, lavapipe, SwiftShader) as a
 *   last resort when the machine has no real device. Off by default: those adapters
 *   usually lose to the CPU SIMD path.
 * * `reject_virtual` — never select a virtualised adapter (VDI, remote desktop). On by
 *   default: some of those drivers hang on compute dispatch.
 * * `allow_f32_on_f64` — accepted for source compatibility and ignored: the
 *   loadable contract is `f64` end to end, so there is no precision to trade.
 *
 * The policy shapes the next probe, not a device already held: a pipeline that holds one
 * keeps it until the policy goes `OFF`, the device is lost, or the process latches GPU
 * compute off. Setting a wider policy than the one a `PRECISION_MISMATCH` latch was
 * recorded under releases that latch, so "turn the device on, learn the build cannot
 * use it, then permit `f32`" still reaches the device; every other latch (no library, a
 * lost device, a deliberate disable) keeps its meaning.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool soft_pipeline_set_gpu_adapter_policy(struct WorldHandle *world,
                                                 struct Bool allow_software,
                                                 struct Bool reject_virtual,
                                                 struct Bool allow_f32_on_f64);

/**
 * Permanently move this world's pipeline to the CPU and release its device now.
 *
 * One-way: the latch is recorded on the world, so a later
 * [`soft_pipeline_set_gpu_mode`] with `MPS_SOFT_PIPELINE_GPU_MODE_AUTO` is refused with
 * `ERR_UNSUPPORTED`. The projection keeps running on the CPU reference.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool soft_pipeline_disable_gpu(struct WorldHandle *world);

/**
 * Permanently disable GPU compute for the rest of the process.
 *
 * Idempotent, and there is deliberately no counterpart: a shipped simulation must be
 * able to trust that a stray configuration call cannot resurrect the GPU path. Every
 * pipeline of the process — the particle one included — sees the latch, and a device
 * already held is released on the next step.
 *
 * # Safety
 *
 * No pointer parameters; safe to call from any thread.
 */
void soft_pipeline_disable_gpu_globally(void);

/**
 * `Bool::TRUE` when GPU compute has been disabled for this process.
 *
 * # Safety
 *
 * No pointer parameters; safe to call from any thread.
 */
struct Bool soft_pipeline_gpu_globally_disabled(void);

/**
 * Read the GPU policy of the environment into this world's configuration.
 *
 * `RAPIER_SOFT_GPU=off` (or `0`, `false`, `no`, `cpu`) and `RAPIER_GPU=off` latch the
 * process-wide switch off and leave the world on the CPU; an `on`-like value permits
 * [`MPS_SOFT_PIPELINE_GPU_MODE_AUTO`] unless a latch is already set. When neither
 * variable is set nothing changes, so a deployment that says nothing about the device
 * keeps the policy the programmatic switches configured. Only the GPU policy is taken
 * from the environment: the strain limit, the cancellation policy and the budget stay as
 * configured here, because those are simulation decisions, not deployment ones.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool soft_pipeline_apply_env(struct WorldHandle *world);

/**
 * Cap the work one step's pipeline passes may do.
 *
 * `max_particles` and `max_edges` are hard caps on the authority data (`0` = no cap). A
 * step whose live soft bodies exceed either runs with the passes off and counts the skip
 * in [`soft_pipeline_get_budget`]; the next step below the cap runs them again. This is
 * the bound the fork does not have: its own thresholds (`min_edges`, `strain_iterations`)
 * shape one pass, not the size of the scene.
 *
 * Persistent registry forces are not gated: they are forces the host asked for, and a
 * gated step still applies them — which also means it still gathers the bodies that hold a
 * registry. A world that never used the registries pays nothing when the cap fires.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool soft_pipeline_set_budget(struct WorldHandle *world,
                                     uint32_t max_particles,
                                     uint32_t max_edges);

/**
 * Read the per-step budget and what the gate last decided.
 *
 * `particles` and `edges` describe the authority data as it was when the cap was last
 * measured, i.e. since the last capped `world_step` or `soft_pipeline_set_budget`. A world
 * with both caps at `0` never measures, so those two fields stay at `0` until a cap is
 * set.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `out` must point to writable space for
 * one [`SoftPipelineBudgetReport`].
 */
struct Bool soft_pipeline_get_budget(const struct WorldHandle *world,
                                     struct SoftPipelineBudgetReport *out);

/**
 * Lane width of the soft-body SIMD kernels in this build (4 or 8).
 *
 * # Safety
 *
 * No pointer parameters; safe to call from any thread.
 */
uint32_t soft_pipeline_lane_width(void);

/**
 * `Bool::TRUE` when this build has the explicit SIMD kernels compiled in, i.e. when
 * [`soft_pipeline_lane_width`] is greater than one.
 *
 * # Safety
 *
 * No pointer parameters; safe to call from any thread.
 */
struct Bool soft_pipeline_simd_available(void);

/**
 * Fill `out` with the statistics of the last step's pipeline passes.
 *
 * The report describes the *input* of the last step (the SoA view and the edges the
 * passes gathered before the solver ran), plus what the projection and the cancellation
 * pass did to it. A step that gathered nothing — the default configuration with no
 * registry forces, or a step the budget gate withheld — reports zero everywhere.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `out` must point to writable space for
 * one [`SoftPipelineStats`].
 */
struct Bool soft_pipeline_get_stats(const struct WorldHandle *world, struct SoftPipelineStats *out);

/**
 * Fill `out` with where the limiter ran in the last step and, when it was the CPU, why
 * it was not a device.
 *
 * A world that never stepped names the CPU with reason [`MPS_SOFT_PIPELINE_GPU_OK`]:
 * nothing has been decided yet.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `out` must point to writable space for
 * one [`SoftPipelineBackendReport`].
 */
struct Bool soft_pipeline_get_backend(const struct WorldHandle *world,
                                      struct SoftPipelineBackendReport *out);

/**
 * Fill `out` with the identity of the device the limiter runs on.
 *
 * Returns `Bool::FALSE` with `ERR_UNSUPPORTED` when the last step did not project on a
 * device; the reasons are in [`soft_pipeline_get_backend`].
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `out` must point to writable space for
 * one [`SoftPipelineGpuDetails`].
 */
struct Bool soft_pipeline_get_gpu_details(const struct WorldHandle *world,
                                          struct SoftPipelineGpuDetails *out);

/**
 * Copy the adapter name of the device the limiter runs on into `buf`.
 *
 * Returns the number of bytes the caller needs including the terminating NUL (a short
 * buffer is truncated and still terminated), or `0` with `ERR_UNSUPPORTED` when the
 * limiter has no device.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `buf` must be null or writable for
 * `capacity` bytes.
 */
uint32_t soft_pipeline_copy_gpu_name(const struct WorldHandle *world, char *buf, uint32_t capacity);

/**
 * Copy the driver description of the device the limiter runs on into `buf`, with the
 * same contract as [`soft_pipeline_copy_gpu_name`].
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `buf` must be null or writable for
 * `capacity` bytes.
 */
uint32_t soft_pipeline_copy_gpu_driver(const struct WorldHandle *world,
                                       char *buf,
                                       uint32_t capacity);

/**
 * Copy the human-readable reason the limiter stayed on the CPU into `buf`, with the same
 * contract as [`soft_pipeline_copy_gpu_name`].
 *
 * The text is empty (byte count 1) when the last step projected on a device or has not
 * happened yet.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `buf` must be null or writable for
 * `capacity` bytes.
 */
uint32_t soft_pipeline_copy_cpu_reason(const struct WorldHandle *world,
                                       char *buf,
                                       uint32_t capacity);

/**
 * Report where a soft body's particles sit in the SoA view.
 *
 * The view is the whole world's in ascending handle order, so one body is a contiguous
 * range. `out_first` receives the first index and `out_count` the number of particles
 * (both `0` before the first step, or when the body has no mirror). Either output
 * pointer may be null to skip it.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; every `out_*` pointer must be null or
 * point to writable `u32` space.
 */
struct Bool soft_pipeline_body_range(const struct WorldHandle *world,
                                     uint32_t id,
                                     uint32_t *out_first,
                                     uint32_t *out_count);

/**
 * Copy one vector column of the SoA view into `out_xyz`.
 *
 * `attribute` selects the column: [`MPS_SOFT_PIPELINE_SOA_POSITION`],
 * [`MPS_SOFT_PIPELINE_SOA_VELOCITY`], [`MPS_SOFT_PIPELINE_SOA_FORCE`] or
 * [`MPS_SOFT_PIPELINE_SOA_REST`]. `out_xyz` receives `3 * n` interleaved `f64` values
 * (`x0, y0, z0, x1, ...`) where `n` is the return value, i.e. `min(len, capacity)`.
 *
 * The view holds every soft body of the world, in ascending handle order: use
 * [`soft_pipeline_body_range`] to find one body's slice.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `out_xyz` must be null or writable for
 * `3 * capacity` `f64` values.
 */
uint32_t soft_pipeline_read_soa_vector(const struct WorldHandle *world,
                                       uint32_t attribute,
                                       double *out_xyz,
                                       uint32_t capacity);

/**
 * Copy one scalar column of the SoA view into `out`.
 *
 * `attribute` selects the column: [`MPS_SOFT_PIPELINE_SOA_MASS`] or
 * [`MPS_SOFT_PIPELINE_SOA_INV_MASS`]. Returns `min(len, capacity)`.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `out` must be null or writable for
 * `capacity` `f64` values.
 */
uint32_t soft_pipeline_read_soa_scalar(const struct WorldHandle *world,
                                       uint32_t attribute,
                                       double *out,
                                       uint32_t capacity);

/**
 * Copy the endpoint pair and rest length of every packed edge into the three outputs.
 *
 * `out_a`, `out_b` and `out_rest` each receive `n` values where `n` is the return value,
 * i.e. `min(edge count, capacity)`; any of them may be null to skip that column. The
 * edge stream is the whole world's, one contiguous range per body (the fork keeps the
 * same order as [`soft_pipeline_read_soa_vector`]).
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; every output must be null or writable
 * for `capacity` values of its type.
 */
uint32_t soft_pipeline_read_edges(const struct WorldHandle *world,
                                  uint32_t *out_a,
                                  uint32_t *out_b,
                                  double *out_rest,
                                  uint32_t capacity);

/**
 * Add a persistent force to `first..first + count` particles of one soft body and
 * return the entry's id.
 *
 * `persistent` = `Bool::TRUE` re-applies the force every step until it is removed;
 * `Bool::FALSE` applies it once and drops it at the end of that step. The pipeline adds
 * the entry on top of the particle's own `force` for the step and takes it back out
 * afterwards, so nothing double-applies.
 *
 * Returns `u64::MAX` on error.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint64_t soft_pipeline_force_add(struct WorldHandle *world,
                                 uint32_t id,
                                 uint32_t kind,
                                 struct Bool persistent,
                                 uint32_t first,
                                 uint32_t count,
                                 struct Vec3 force);

/**
 * Add a persistent force to every particle of one soft body and return the entry's id.
 *
 * Returns `u64::MAX` on error.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint64_t soft_pipeline_force_add_body(struct WorldHandle *world,
                                      uint32_t id,
                                      uint32_t kind,
                                      struct Bool persistent,
                                      struct Vec3 force);

/**
 * Remove one registry entry of a body, returning whether it was there.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool soft_pipeline_force_remove(struct WorldHandle *world,
                                       uint32_t id,
                                       uint32_t kind,
                                       uint64_t entry);

/**
 * Remove every registry entry of one kind from a body.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool soft_pipeline_force_clear_kind(struct WorldHandle *world, uint32_t id, uint32_t kind);

/**
 * Remove every registry entry of a body, all kinds included.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
struct Bool soft_pipeline_force_clear(struct WorldHandle *world, uint32_t id);

/**
 * Number of registry entries a body holds (`u32::MAX` for an unknown id).
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint32_t soft_pipeline_force_count(const struct WorldHandle *world, uint32_t id);

/**
 * Sum of the forces a body's registry holds into `out`.
 *
 * This is the per-particle sum (`Σ F` over the entries' ranges), i.e. what the pipeline
 * adds to the body's particles for the step before cancellation.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `out` must point to writable space for
 * one [`Vec3`].
 */
struct Bool soft_pipeline_force_total(const struct WorldHandle *world,
                                      uint32_t id,
                                      struct Vec3 *out);

/**
 * Read one registry entry of a body.
 *
 * `index` is the entry's position within its kind, in insertion order (the order
 * [`soft_pipeline_force_add`] calls happened). Returns `Bool::FALSE` with
 * `ERR_NOT_FOUND` for an unknown kind/index or a body without a registry.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null; `out` must point to writable space for
 * one [`SoftPipelineForceEntry`].
 */
struct Bool soft_pipeline_force_entry(const struct WorldHandle *world,
                                      uint32_t id,
                                      uint32_t kind,
                                      uint32_t index,
                                      struct SoftPipelineForceEntry *out);

/**
 * Drop every transient registry entry of the world and return how many were dropped.
 *
 * The pipeline already drains them at the end of the step they were added in; the entry
 * exists for a host that wants the one-shot entries gone before that step runs.
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint32_t soft_pipeline_drain_transient(struct WorldHandle *world);

/**
 * Number of soft bodies that hold a registry (`u32::MAX` on a null world).
 *
 * # Safety
 *
 * `world` must be a valid world pointer or null.
 */
uint32_t soft_pipeline_registry_count(const struct WorldHandle *world);

/**
 * # Safety
 * `out_probability` must be null or point to a valid, writable `CollisionProbability`.
 */
struct Bool space_debris_collision_probability(double miss_distance,
                                               double combined_radius,
                                               double sigma_radial,
                                               double sigma_intrack,
                                               struct CollisionProbability *out_probability);

/**
 * # Safety
 * `out_rates` must be null or point to a valid, writable `Sgp4SecularRates`.
 */
struct Bool space_sgp4_j2_secular_rates(double semi_major_axis,
                                        double eccentricity,
                                        double inclination,
                                        double mean_motion,
                                        double equatorial_radius,
                                        double j2,
                                        struct Sgp4SecularRates *out_rates);

/**
 * Computes the first (base) joint angle of a planar arm from the wrist position.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_arm_first_joint_inverse(double wrist_x, double wrist_y);

/**
 * Computes the third joint angle of a planar arm via the law of cosines.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_arm_third_joint_angle(double planar_radius,
                                   double vertical_offset,
                                   double link2,
                                   double link3,
                                   struct Bool elbow_up);

/**
 * # Safety
 * `out_command` must be null or point to a valid, writable `Vec3`.
 */
struct Bool space_artificial_potential_guidance(struct Vec3 position,
                                                struct Vec3 target,
                                                struct Vec3 obstacle,
                                                double attractive_gain,
                                                double repulsive_gain,
                                                double influence_radius,
                                                struct Vec3 *out_command);

/**
 * # Safety
 * `out_profile` must be null or point to a valid, writable `BangOffBangProfile`.
 */
struct Bool space_bang_off_bang_profile(double angle,
                                        double max_acceleration,
                                        double max_rate,
                                        struct BangOffBangProfile *out_profile);

/**
 * # Safety
 * `out_derivative` must be null or point to a valid, writable `CwDerivative`.
 */
struct Bool space_cw_derivative(struct CwState state,
                                double mean_motion,
                                struct CwDerivative *out_derivative);

/**
 * # Safety
 * `out_transform` must be null or point to a valid, writable `DhTransform`.
 */
struct Bool space_dh_transform(double theta,
                               double d,
                               double a,
                               double alpha,
                               struct DhTransform *out_transform);

/**
 * Computes the kinetic energy a docking buffer must absorb, scaled by its efficiency.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_docking_buffer_energy(double relative_speed,
                                   double reduced_mass,
                                   double stroke,
                                   double efficiency);

/**
 * Computes a clamped closing-speed command for a docking glideslope.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_docking_glideslope_command(double range,
                                        double desired_slope,
                                        double closing_speed_limit);

/**
 * # Safety
 * `out_derivative` must be null or point to a valid, writable `FlexibleModeDerivative`.
 */
struct Bool space_flexible_mode_derivative(double displacement,
                                           double velocity,
                                           double natural_frequency,
                                           double damping_ratio,
                                           double modal_force,
                                           double modal_mass,
                                           struct FlexibleModeDerivative *out_derivative);

/**
 * # Safety
 * `out_dynamics` must be null or point to a valid, writable `ManipulatorDynamics`.
 */
struct Bool space_manipulator_dynamics_diag(struct Vec3 mass_matrix_diag,
                                            struct Vec3 joint_acceleration,
                                            struct Vec3 coriolis,
                                            struct Vec3 gravity,
                                            struct ManipulatorDynamics *out_dynamics);

/**
 * # Safety
 * `out_properties` must be null or point to a valid, writable `MassProperties`.
 */
struct Bool space_mass_properties_two_body(double mass1,
                                           struct Vec3 position1,
                                           struct Vec3 inertia1_diag,
                                           double mass2,
                                           struct Vec3 position2,
                                           struct Vec3 inertia2_diag,
                                           struct MassProperties *out_properties);

/**
 * Computes the absorbed radiation dose including a quality factor.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_radiation_absorbed_dose(double energy_joules, double mass_kg, double quality_factor);

/**
 * # Safety
 * `out_derivative` must be null or point to a valid, writable `SloshPendulumDerivative`.
 */
struct Bool space_slosh_pendulum_derivative(double angle,
                                            double angular_rate,
                                            double length,
                                            double damping,
                                            double lateral_acceleration,
                                            double gravity,
                                            struct SloshPendulumDerivative *out_derivative);

/**
 * # Safety
 * `out_derivative` must be null or point to a valid, writable `VariationalState`.
 */
struct Bool space_variational_two_body(struct Vec3 position,
                                       struct Vec3 velocity,
                                       double mu,
                                       struct VariationalState *out_derivative);

/**
 * # Safety
 * `out_link` must be null or point to a valid, writable `FriisLink`.
 */
struct Bool space_friis_link(double transmit_power,
                             double transmit_gain,
                             double receive_gain,
                             double wavelength,
                             double range,
                             double system_loss,
                             struct FriisLink *out_link);

/**
 * Converts a frequency to the corresponding free-space wavelength.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_friis_wavelength_from_frequency(double frequency);

/**
 * Computes the GNSS double-difference carrier phase observable in cycles.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_gnss_double_difference_carrier_phase(double range_rover_sat_a,
                                                  double range_rover_sat_b,
                                                  double range_base_sat_a,
                                                  double range_base_sat_b,
                                                  double wavelength,
                                                  double ambiguity);

/**
 * # Safety
 * `out_observation` must be null or point to a valid, writable `GnssObservation`.
 */
struct Bool space_gnss_pseudorange(struct Vec3 receiver,
                                   struct Vec3 satellite,
                                   double receiver_clock_bias,
                                   double satellite_clock_bias,
                                   double ionosphere_delay,
                                   double troposphere_delay,
                                   struct GnssObservation *out_observation);

/**
 * # Safety
 * `out_measurement` must be null or point to a valid, writable `RadarMeasurement`.
 */
struct Bool space_radar_range_rate(struct Vec3 radar_position,
                                   struct Vec3 target_position,
                                   struct Vec3 radar_velocity,
                                   struct Vec3 target_velocity,
                                   struct RadarMeasurement *out_measurement);

/**
 * # Safety
 * `out_state` must be null or point to a valid, writable `StateVector`.
 */
struct Bool space_elements_to_state(struct OrbitalElements elements,
                                    double mu,
                                    struct StateVector *out_state);

/**
 * # Safety
 * `out_transfer` must be null or point to a valid, writable `HohmannTransfer`.
 */
struct Bool space_hohmann_transfer(double mu,
                                   double radius1,
                                   double radius2,
                                   struct HohmannTransfer *out_transfer);

/**
 * Computes the orbital period from the gravitational parameter and semi-major axis
 * (Kepler's third law).
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_kepler_period(double mu, double semi_major_axis);

/**
 * Computes the semi-major axis from the gravitational parameter and orbital period.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_kepler_semi_major_axis(double mu, double period);

/**
 * Computes the time of flight for an elliptic Lambert arc.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_lambert_time_elliptic(double mu,
                                   double semi_major_axis,
                                   double alpha,
                                   double beta,
                                   uint32_t revolutions);

/**
 * Computes the semi-major axis decay rate due to atmospheric drag.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_semi_major_axis_decay_rate(double semi_major_axis,
                                        double density,
                                        double drag_coefficient,
                                        double area,
                                        double mass,
                                        double mu);

/**
 * # Safety
 * `out_elements` must be null or point to a valid, writable `OrbitalElements`.
 */
struct Bool space_state_to_elements(struct StateVector state,
                                    double mu,
                                    struct OrbitalElements *out_elements);

/**
 * Computes the Tsiolkovsky rocket equation delta-v.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_tsiolkovsky_delta_v(double specific_impulse,
                                 double standard_gravity,
                                 double initial_mass,
                                 double final_mass);

/**
 * # Safety
 * `world` must be a valid pointer to a `WorldHandle` created by this library.
 * `out_acceleration` must be null or point to a valid, writable `Vec3`.
 */
struct Bool space_apply_atmospheric_drag_to_body(struct WorldHandle *world,
                                                 RigidBodyHandleRaw body_handle,
                                                 struct Vec3 atmosphere_velocity,
                                                 double density,
                                                 double drag_coefficient,
                                                 double area,
                                                 double mass,
                                                 struct Bool wake_up,
                                                 struct Vec3 *out_acceleration);

/**
 * # Safety
 * `world` must be a valid pointer to a `WorldHandle` created by this library.
 * `out_acceleration` must be null or point to a valid, writable `Vec3`.
 */
uint8_t space_apply_atmospheric_drag_to_body_flag(struct WorldHandle *world,
                                                  RigidBodyHandleRaw body_handle,
                                                  struct Vec3 atmosphere_velocity,
                                                  double density,
                                                  double drag_coefficient,
                                                  double area,
                                                  double mass,
                                                  struct Bool wake_up,
                                                  struct Vec3 *out_acceleration);

/**
 * # Safety
 * `world` must be a valid pointer to a `WorldHandle` created by this library.
 * `out_torque` must be null or point to a valid, writable `Vec3`.
 */
struct Bool space_apply_gravity_gradient_torque_to_body(struct WorldHandle *world,
                                                        RigidBodyHandleRaw body_handle,
                                                        struct Vec3 inertia_diag,
                                                        double mu,
                                                        struct Bool wake_up,
                                                        struct Vec3 *out_torque);

/**
 * # Safety
 * `world` must be a valid pointer to a `WorldHandle` created by this library.
 * `out_torque` must be null or point to a valid, writable `Vec3`.
 */
uint8_t space_apply_gravity_gradient_torque_to_body_flag(struct WorldHandle *world,
                                                         RigidBodyHandleRaw body_handle,
                                                         struct Vec3 inertia_diag,
                                                         double mu,
                                                         struct Bool wake_up,
                                                         struct Vec3 *out_torque);

/**
 * # Safety
 * `world` must be a valid pointer to a `WorldHandle` created by this library.
 * `out_acceleration` must be null or point to a valid, writable `Vec3`.
 */
struct Bool space_apply_j2_force_to_body(struct WorldHandle *world,
                                         RigidBodyHandleRaw body_handle,
                                         double mu,
                                         double equatorial_radius,
                                         double j2,
                                         double mass,
                                         struct Bool wake_up,
                                         struct Vec3 *out_acceleration);

/**
 * # Safety
 * `world` must be a valid pointer to a `WorldHandle` created by this library.
 * `out_acceleration` must be null or point to a valid, writable `Vec3`.
 */
uint8_t space_apply_j2_force_to_body_flag(struct WorldHandle *world,
                                          RigidBodyHandleRaw body_handle,
                                          double mu,
                                          double equatorial_radius,
                                          double j2,
                                          double mass,
                                          struct Bool wake_up,
                                          struct Vec3 *out_acceleration);

/**
 * # Safety
 * `world` must be a valid pointer to a `WorldHandle` created by this library.
 * `out_acceleration` must be null or point to a valid, writable `Vec3`.
 */
struct Bool space_apply_solar_radiation_pressure_to_body(struct WorldHandle *world,
                                                         RigidBodyHandleRaw body_handle,
                                                         struct Vec3 sun_direction,
                                                         double solar_flux,
                                                         double reflectivity,
                                                         double area,
                                                         double mass,
                                                         struct Bool wake_up,
                                                         struct Vec3 *out_acceleration);

/**
 * # Safety
 * `world` must be a valid pointer to a `WorldHandle` created by this library.
 * `out_acceleration` must be null or point to a valid, writable `Vec3`.
 */
uint8_t space_apply_solar_radiation_pressure_to_body_flag(struct WorldHandle *world,
                                                          RigidBodyHandleRaw body_handle,
                                                          struct Vec3 sun_direction,
                                                          double solar_flux,
                                                          double reflectivity,
                                                          double area,
                                                          double mass,
                                                          struct Bool wake_up,
                                                          struct Vec3 *out_acceleration);

/**
 * Computes atmospheric density using the exponential scale-height model.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_atmospheric_density_scale_height(double reference_density,
                                              double altitude,
                                              double reference_altitude,
                                              double scale_height);

/**
 * # Safety
 * `out_acceleration` must be null or point to a valid, writable `Vec3`.
 */
struct Bool space_atmospheric_drag_acceleration(struct Vec3 velocity,
                                                struct Vec3 atmosphere_velocity,
                                                double density,
                                                double drag_coefficient,
                                                double area,
                                                double mass,
                                                struct Vec3 *out_acceleration);

/**
 * # Safety
 * `out_erosion` must be null or point to a valid, writable `AtomicOxygenErosion`.
 */
struct Bool space_atomic_oxygen_erosion(double fluence,
                                        double erosion_yield,
                                        double area,
                                        double density,
                                        struct AtomicOxygenErosion *out_erosion);

/**
 * # Safety
 * `out_torque` must be null or point to a valid, writable `Vec3`.
 */
struct Bool space_gravity_gradient_torque(struct Vec3 position,
                                          struct Vec3 inertia_diag,
                                          double mu,
                                          struct Vec3 *out_torque);

/**
 * # Safety
 * `out_acceleration` must be null or point to a valid, writable `Vec3`.
 */
struct Bool space_j2_acceleration(struct Vec3 position,
                                  double mu,
                                  double equatorial_radius,
                                  double j2,
                                  struct Vec3 *out_acceleration);

/**
 * Computes the Sagnac phase rate of a ring interferometer.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_sagnac_phase_rate(double area, double angular_rate, double wavelength);

/**
 * # Safety
 * `out_acceleration` must be null or point to a valid, writable `Vec3`.
 */
struct Bool space_solar_radiation_pressure_acceleration(struct Vec3 sun_direction,
                                                        double solar_flux,
                                                        double reflectivity,
                                                        double area,
                                                        double mass,
                                                        struct Vec3 *out_acceleration);

/**
 * Computes the solar-activity (F10.7) correction of an atmospheric density.
 *
 * Model: `density = base_density * exp(alpha * (f107 - f107_ref))`, i.e.
 * [`mps_formula::spaceflight::perturbation::solar_activity_density_correction`].
 * `alpha` is the density sensitivity in `1/sfu`; the documented default is
 * `mps_formula::spaceflight::perturbation::SOLAR_ACTIVITY_ALPHA_PER_SFU`
 * (`0.018`, a crude single-alpha proxy calibrated at 400 km). `alpha == 0.0` is
 * legal and returns `base_density` exactly, so a caller can switch the
 * modulation off without changing the value.
 *
 * Non-finite arguments, or a negative `base_density`, return `Bool::FALSE`,
 * leave `out` untouched and set the error slot to `ERR_INVALID_ARGUMENT`.
 *
 * # Safety
 * `out` must be null or point to a valid, writable `f64`. A null `out` is
 * rejected with `Bool::FALSE` and `ERR_NULL_POINTER`.
 */
struct Bool space_solar_activity_density_correction(double base_density,
                                                    double f107,
                                                    double f107_ref,
                                                    double alpha,
                                                    double *out);

/**
 * Computes the density of the US Standard Atmosphere 1976.
 *
 * `altitude_m` is a **geometric** altitude above mean sea level, in metres; the
 * result is the density in kg/m^3. The model is the analytic layer chain up to
 * 84 852 m geopotential (86 km geometric), the standard's tabulated densities
 * log-linearly interpolated from 86 km to 1000 km, and a documented
 * extrapolation above that. Altitudes below `-5 000 m` and non-finite altitudes
 * are rejected: they return `Bool::FALSE`, leave `out` untouched and set the
 * error slot to `ERR_INVALID_ARGUMENT`.
 *
 * This is the terrestrial model. Non-terrestrial bodies keep the exponential
 * `space_atmospheric_density_scale_height`, which is unchanged.
 *
 * # Safety
 * `out` must be null or point to a valid, writable `f64`. A null `out` is
 * rejected with `Bool::FALSE` and `ERR_NULL_POINTER`.
 */
struct Bool space_standard_atmosphere_density(double altitude_m, double *out);

/**
 * # Safety
 * `out_battery` must be null or point to a valid, writable `BatteryEquivalentCircuit`.
 */
struct Bool space_battery_equivalent_circuit(double open_circuit_voltage,
                                             double current,
                                             double ohmic_resistance,
                                             double rc_voltage,
                                             double rc_resistance,
                                             double rc_capacitance,
                                             double capacity_coulombs,
                                             struct BatteryEquivalentCircuit *out_battery);

/**
 * # Safety
 * `out_balance` must be null or point to a valid, writable `Co2MassBalance`.
 */
struct Bool space_co2_mass_balance(double current_mass,
                                   double generation_rate,
                                   double removal_rate,
                                   double leakage_rate,
                                   double volume,
                                   double dt,
                                   struct Co2MassBalance *out_balance);

/**
 * # Safety
 * `out_force` must be null or point to a valid, writable `ContactForceModel`.
 */
struct Bool space_contact_force_hunt_crossley(double penetration,
                                              double penetration_rate,
                                              double stiffness,
                                              double damping,
                                              double exponent,
                                              struct ContactForceModel *out_force);

/**
 * # Safety
 * `out_performance` must be null or point to a valid, writable `HallThrusterPerformance`.
 */
struct Bool space_hall_thruster_performance(double mass_flow_rate,
                                            double exhaust_velocity,
                                            double input_power,
                                            double standard_gravity,
                                            struct HallThrusterPerformance *out_performance);

/**
 * # Safety
 * `out_rate` must be null or point to a valid, writable `ChemicalReactionRate`.
 */
struct Bool space_sabatier_methane_rate(double co2_molar_rate,
                                        double h2_molar_rate,
                                        double conversion,
                                        struct ChemicalReactionRate *out_rate);

/**
 * # Safety
 * `out_power` must be null or point to a valid, writable `SolarPanelPower`.
 */
struct Bool space_solar_panel_power(double solar_flux,
                                    double area,
                                    double efficiency,
                                    double incidence_angle,
                                    double degradation,
                                    struct SolarPanelPower *out_power);

/**
 * Computes a structural natural frequency from stiffness, mass, and a mode factor.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_structural_natural_frequency(double stiffness, double mass, double mode_factor);

/**
 * # Safety
 * `world` must be a valid pointer to a `WorldHandle` created by this library.
 * `out_exchange` must be null or point to a valid, writable `CmgExchange`.
 */
struct Bool space_apply_cmg_torque_to_body(struct WorldHandle *world,
                                           RigidBodyHandleRaw body_handle,
                                           struct Vec3 gimbal_axis,
                                           struct Vec3 wheel_momentum,
                                           double gimbal_rate,
                                           struct Bool wake_up,
                                           struct CmgExchange *out_exchange);

/**
 * # Safety
 * `world` must be a valid pointer to a `WorldHandle` created by this library.
 * `out_exchange` must be null or point to a valid, writable `CmgExchange`.
 */
uint8_t space_apply_cmg_torque_to_body_flag(struct WorldHandle *world,
                                            RigidBodyHandleRaw body_handle,
                                            struct Vec3 gimbal_axis,
                                            struct Vec3 wheel_momentum,
                                            double gimbal_rate,
                                            struct Bool wake_up,
                                            struct CmgExchange *out_exchange);

/**
 * # Safety
 * `world` must be a valid pointer to a `WorldHandle` created by this library.
 * `out_dipole` must be null or point to a valid, writable `Vec3`.
 */
struct Bool space_apply_magnetic_torquer_to_body(struct WorldHandle *world,
                                                 RigidBodyHandleRaw body_handle,
                                                 struct Vec3 commanded_torque,
                                                 struct Vec3 magnetic_field,
                                                 double max_dipole,
                                                 struct Bool wake_up,
                                                 struct Vec3 *out_dipole);

/**
 * # Safety
 * `world` must be a valid pointer to a `WorldHandle` created by this library.
 * `out_dipole` must be null or point to a valid, writable `Vec3`.
 */
uint8_t space_apply_magnetic_torquer_to_body_flag(struct WorldHandle *world,
                                                  RigidBodyHandleRaw body_handle,
                                                  struct Vec3 commanded_torque,
                                                  struct Vec3 magnetic_field,
                                                  double max_dipole,
                                                  struct Bool wake_up,
                                                  struct Vec3 *out_dipole);

/**
 * # Safety
 * `out_exchange` must be null or point to a valid, writable `CmgExchange`.
 */
struct Bool space_cmg_exchange(struct Vec3 gimbal_axis,
                               struct Vec3 wheel_momentum,
                               double gimbal_rate,
                               struct CmgExchange *out_exchange);

/**
 * # Safety
 * `out_inverse` must be null or point to a valid, writable `CmgRobustInverse`.
 */
struct Bool space_cmg_robust_pseudoinverse_diag(struct Vec3 jacobian_diag,
                                                struct Vec3 desired_torque,
                                                double damping,
                                                struct CmgRobustInverse *out_inverse);

/**
 * Computes the scalar Kalman gain.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_ekf_gain_scalar(double covariance,
                             double measurement_jacobian,
                             double measurement_noise);

/**
 * # Safety
 * `out_prediction` must be null or point to a valid, writable `ScalarKalman`.
 */
struct Bool space_ekf_predict_scalar(double state,
                                     double covariance,
                                     double nonlinear_delta,
                                     double jacobian,
                                     double process_noise,
                                     struct ScalarKalman *out_prediction);

/**
 * # Safety
 * `out_update` must be null or point to a valid, writable `ScalarKalman`.
 */
struct Bool space_ekf_update_scalar(double predicted_state,
                                    double predicted_covariance,
                                    double measurement,
                                    double predicted_measurement,
                                    double kalman_gain,
                                    double measurement_jacobian,
                                    struct ScalarKalman *out_update);

/**
 * # Safety
 * `out_attitude` must be null or point to a valid, writable `LeastSquaresAttitude`.
 */
struct Bool space_least_squares_attitude_two_vector(struct Vec3 body_primary,
                                                    struct Vec3 body_secondary,
                                                    struct Vec3 reference_primary,
                                                    struct Vec3 reference_secondary,
                                                    struct LeastSquaresAttitude *out_attitude);

/**
 * # Safety
 * `out_dipole` must be null or point to a valid, writable `Vec3`.
 */
struct Bool space_magnetic_torquer_dipole(struct Vec3 commanded_torque,
                                          struct Vec3 magnetic_field,
                                          double max_dipole,
                                          struct Vec3 *out_dipole);

/**
 * # Safety
 * `out_derivative` must be null or point to a valid, writable `QuaternionDerivative`.
 */
struct Bool space_quaternion_derivative(struct Quat attitude,
                                        struct Vec3 angular_velocity,
                                        struct QuaternionDerivative *out_derivative);

/**
 * # Safety
 * `out_derivative` must be null or point to a valid, writable `RigidBodyEulerDerivative`.
 */
struct Bool space_rigid_body_euler_derivative(struct Vec3 inertia_diag,
                                              struct Vec3 angular_velocity,
                                              struct Vec3 torque,
                                              struct RigidBodyEulerDerivative *out_derivative);

/**
 * Computes the PD control torque for a solar array drive.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_solar_array_pd_torque(double angle_error, double rate_error, double kp, double kd);

/**
 * Computes the net spacecraft surface charging current balance.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_surface_charging_current_balance(double photo_current,
                                              double secondary_current,
                                              double backscatter_current,
                                              double electron_current,
                                              double ion_current);

/**
 * # Safety
 * `out_attitude` must be null or point to a valid, writable `Quat`.
 */
struct Bool space_triad_attitude(struct Vec3 body_primary,
                                 struct Vec3 body_secondary,
                                 struct Vec3 reference_primary,
                                 struct Vec3 reference_secondary,
                                 struct Quat *out_attitude);

/**
 * # Safety
 * `out_state` must be null or point to a valid, writable `AirlockDepressurization`.
 */
struct Bool space_airlock_depressurization(double pressure,
                                           double ambient_pressure,
                                           double volume,
                                           double conductance,
                                           double dt,
                                           struct AirlockDepressurization *out_state);

/**
 * Sums the evaporator, vapor, condenser, and wick thermal resistances of a heat pipe.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_heat_pipe_thermal_resistance(double evaporator_resistance,
                                          double vapor_resistance,
                                          double condenser_resistance,
                                          double wick_resistance);

/**
 * # Safety
 * `out_power` must be null or point to a valid, writable `RadiatorPower`.
 */
struct Bool space_radiator_power(double area,
                                 double emissivity,
                                 double temperature,
                                 double sink_temperature,
                                 double absorbed_power,
                                 struct RadiatorPower *out_power);

/**
 * # Safety
 * `out_heat` must be null or point to a valid, writable `FluidLoopHeatTransfer`.
 */
struct Bool space_single_phase_loop_heat_transfer(double mass_flow_rate,
                                                  double specific_heat,
                                                  double inlet_temperature,
                                                  double heat_input,
                                                  struct FluidLoopHeatTransfer *out_heat);

/**
 * # Safety
 * `out_rate` must be null or point to a valid, writable `ChemicalReactionRate`.
 */
struct Bool space_spe_oxygen_rate(double current,
                                  double cells,
                                  double faraday_efficiency,
                                  struct ChemicalReactionRate *out_rate);

/**
 * # Safety
 * `out_balance` must be null or point to a valid, writable `ThermalBalance`.
 */
struct Bool space_thermal_balance(double absorbed_power,
                                  double internal_power,
                                  double emitted_area,
                                  double emissivity,
                                  struct ThermalBalance *out_balance);

/**
 * Computes the critical projectile diameter a Whipple shield can defeat.
 *
 * # Safety
 * This function takes no pointers and transfers no ownership; it is safe to call with
 * any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
 */
double space_whipple_critical_projectile_diameter(double bumper_thickness,
                                                  double bumper_density,
                                                  double projectile_density,
                                                  double impact_velocity,
                                                  double standoff);

/**
 * Compute polyhedron gravity.
 *
 * `vertices_xyz` — flat array of vertex positions (3×n_verts f64s)
 * `face_indices` — flat array of triangle indices (3×n_faces u32s)
 * `density` — constant density (kg/m³)
 *
 * # Safety
 *
 * `vertices_xyz` must point to at least 3×n_vertices readable f64s and
 * `face_indices` to at least 3×n_faces readable u32s; `out_acceleration`
 * must be valid for a single `Vec3` write.
 */
struct Bool terrain_polyhedron_gravity(struct Vec3 position,
                                       const double *vertices_xyz,
                                       uint32_t n_vertices,
                                       const uint32_t *face_indices,
                                       uint32_t n_faces,
                                       double density,
                                       struct Vec3 *out_acceleration);

/**
 * Compute terrain gravity from DEM (direct summation method).
 *
 * # Safety
 *
 * `dem` must point to at least nx×ny readable f64s; `out_acceleration` must
 * be valid for a single `Vec3` write.
 */
struct Bool terrain_gravity_dem(struct Vec3 position,
                                const double *dem,
                                uint32_t nx,
                                uint32_t ny,
                                double resolution,
                                double reference_radius,
                                double surface_density,
                                struct Vec3 *out_acceleration);

/**
 * Compute terrain gravity from DEM (FFT/quadrupole approximation).
 *
 * # Safety
 *
 * `dem` must point to at least nx×ny readable f64s; `out_acceleration` must
 * be valid for a single `Vec3` write.
 */
struct Bool terrain_gravity_dem_fft(struct Vec3 position,
                                    const double *dem,
                                    uint32_t nx,
                                    uint32_t ny,
                                    double resolution,
                                    double reference_radius,
                                    double surface_density,
                                    struct Vec3 *out_acceleration);

/**
 * Compute lunar mascon gravitational acceleration.
 *
 * # Safety
 *
 * `out_acceleration` must be valid for a single `Vec3` write.
 */
struct Bool terrain_lunar_mascon_gravity(struct Vec3 position, struct Vec3 *out_acceleration);

/**
 * Get the number of built-in lunar mascons.
 *
 * # Safety
 *
 * This function takes no pointers and performs no memory access; it is safe
 * to call from any context.
 */
uint32_t terrain_lunar_mascon_count(void);

/**
 * Get a specific lunar mascon by index.
 *
 * # Safety
 *
 * `out_mascon` must be valid for a single `LunarMascon` write.
 */
struct Bool terrain_lunar_mascon_get(uint32_t index, struct LunarMascon *out_mascon);

/**
 * Create a tire model for a vehicle controller.
 *
 * Returns a stable id, or `u32::MAX` on error.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
uint32_t tire_model_create(struct WorldHandle *world, uint32_t vehicle_id, uint32_t wheel_count);

/**
 * Set tire parameters for a specific wheel.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool tire_model_set_params(struct WorldHandle *world,
                                  uint32_t id,
                                  uint32_t wheel_index,
                                  double peak_mu_long,
                                  double peak_mu_lat,
                                  double peak_slip_ratio,
                                  double peak_slip_angle,
                                  double load_sensitivity,
                                  double ellipse_factor);

/**
 * Compute tire forces based on current wheel state.
 *
 * This should be called each frame **after** `vehicle_controller_update` so
 * the wheel transforms (steering, world-space axle, suspension force) are
 * fresh. The computed forces are stored per wheel; read them with
 * `tire_model_get_forces` and apply them to the chassis via the rigid-body
 * impulse FFI.
 *
 * Returns `true` on success.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool tire_model_update(struct WorldHandle *world, uint32_t id, double dt);

/**
 * Get the computed tire forces for a specific wheel.
 *
 * # Safety
 *
 * `world` must be a valid world pointer. `out_fx` and `out_fy` must be valid pointers.
 */
struct Bool tire_model_get_forces(struct WorldHandle *world,
                                  uint32_t id,
                                  uint32_t wheel_index,
                                  double *out_fx,
                                  double *out_fy);

/**
 * Remove a tire model from the world.
 *
 * # Safety
 *
 * `world` must be a valid world pointer.
 */
struct Bool tire_model_remove(struct WorldHandle *world, uint32_t id);

/**
 * Register a volcanic-eruption source: a vertical eruptive plume rising
 * from `vent`, plus optional lava-bomb ejecta (`ejecta_rate` bombs per
 * second; 0 disables ejecta). `lava_temperature` may be 0 to use the
 * basaltic default (1473.15 K). Returns `ERR_OK` and writes the stable
 * source id to `out_id` (when non-null).
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer; `out_id`, when non-null,
 * must be valid for a single `u32` write.
 */
uint8_t volcano_add(struct WorldHandle *world,
                    struct Vec3 vent,
                    double plume_radius,
                    double plume_height,
                    double max_updraft,
                    double lava_temperature,
                    double ejecta_rate,
                    uint32_t *out_id);

/**
 * Remove a volcano source by id (returns `ERR_NOT_FOUND` for a stale id).
 * Per-body thermal state is kept so a re-registered volcano resumes where
 * the field left off; use [`volcano_clear`] to reset it.
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer.
 */
uint8_t volcano_remove(struct WorldHandle *world, uint32_t id);

/**
 * Remove every volcano source and reset all per-body thermal / melt state
 * (bodies melted earlier stay disabled).
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer.
 */
uint8_t volcano_clear(struct WorldHandle *world);

/**
 * Advance every volcano by `dt` seconds (clocks / ejecta RNG). Call once
 * per frame before [`volcano_apply`].
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer.
 */
uint8_t volcano_advance(struct WorldHandle *world, double dt);

/**
 * Sample the combined plume flow velocity (m/s) of every registered volcano
 * at `point`.
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer; `out_flow` must be valid for
 * a single `Vec3` write.
 */
uint8_t volcano_sample_flow(struct WorldHandle *world, struct Vec3 point, struct Vec3 *out_flow);

/**
 * Sample the exposure temperature (K) of every registered volcano at
 * `point` — the highest in-plume air temperature (never below ambient).
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer; `out_temp` must be valid for
 * a single `f64` write.
 */
uint8_t volcano_sample_temperature(struct WorldHandle *world, struct Vec3 point, double *out_temp);

/**
 * Query a body's tracked temperature (K). Bodies the module has never seen
 * report `ERR_NOT_FOUND`.
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer; `out_temp` must be valid for
 * a single `f64` write.
 */
uint8_t volcano_body_temperature(struct WorldHandle *world,
                                 RigidBodyHandleRaw body_handle,
                                 double *out_temp);

/**
 * Override a body's tracked temperature (K), creating the thermal state if
 * needed. Useful for scripted pre-heating.
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer.
 */
uint8_t volcano_set_body_temperature(struct WorldHandle *world,
                                     RigidBodyHandleRaw body_handle,
                                     double temperature);

/**
 * Apply the combined volcanic field to every dynamic rigid body:
 *
 * * **plume drag** — `F = ½ ρ |v_rel| v_rel` (C_d·A folded to 1 m²) from
 *   the plume flow sampled at the body origin;
 * * **lava-bomb ejecta** — for bodies in the near-vent zone of a volcano
 *   with `ejecta_rate > 0`, a deterministic (splitmix64) number of
 *   upward-outward capture impulses delivered as an equivalent frame force;
 * * **heating & melting** — the body temperature moves towards the local
 *   exposure temperature at `heat_exchange_rate` (1/s); above `melt_point`
 *   (K) the body loses mass at `melt_rate · (T − T_melt) / T_melt` of its
 *   remaining mass per second; at ≤ 5 % remaining mass the body is fully
 *   melted: it is disabled in place and its raw handle is reported.
 *
 * `melt_rate` is a fraction per second at 2× superheat (i.e. the rate
 * formula divides the superheat by the melt point). Melting rescales the
 * body's additional-mass slot so the total mass lands on
 * `scale · original_total_mass`.
 *
 * Both counters report **this call only** (a body that melted in an earlier
 * frame is not counted again). Writes up to `melted_capacity` melted body
 * handles into `out_melted` and the delivered bomb count to `out_bomb_count`
 * (both optional).
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer; `out_melted`, when non-null,
 * must be valid for `melted_capacity` `u64` writes; the counter pointers,
 * when non-null, must be valid for a single `u32` write each.
 */
uint8_t volcano_apply(struct WorldHandle *world,
                      double dt,
                      double melt_point,
                      double melt_rate,
                      double heat_exchange_rate,
                      struct Bool wake_up,
                      uint32_t *out_bomb_count,
                      uint64_t *out_melted,
                      uint32_t melted_capacity,
                      uint32_t *out_melted_count);

struct Bool acoustics_spherical_spreading_loss(double range, double *out);

struct Bool acoustics_cylindrical_spreading_loss(double range, double *out);

struct Bool acoustics_thorp_absorption(double frequency_khz, double *out);

struct Bool acoustics_sabine_rt60(double volume,
                                  double surface_area,
                                  double mean_absorption,
                                  double *out);

struct Bool acoustics_eyring_rt60(double volume,
                                  double surface_area,
                                  double mean_absorption,
                                  double *out);

struct Bool acoustics_acoustic_impedance(double density, double sound_speed, double *out);

struct Bool acoustics_transmission_coefficient(double z1, double z2, double *out);

struct Bool acoustics_mass_law_tl(double frequency, double surface_density, double *out);

struct Bool acoustics_helmholtz_resonance_frequency(double sound_speed,
                                                    double neck_area,
                                                    double cavity_volume,
                                                    double neck_length,
                                                    double *out);

struct Bool acoustics_doppler_shift(double source_frequency,
                                    double sound_speed,
                                    double receiver_velocity,
                                    double source_velocity,
                                    struct Bool approach,
                                    double *out);

struct Bool acoustics_maekawa_barrier_attenuation(double fresnel_number, double *out);

struct Bool acoustics_active_sonar_echo_level(double source_level,
                                              double transmission_loss,
                                              double target_strength,
                                              double noise_level,
                                              double directivity_index,
                                              double detection_threshold,
                                              double *out);

struct Bool astrophysics_hill_sphere_radius(double primary_mass,
                                            double secondary_mass,
                                            double semi_major_axis,
                                            double eccentricity,
                                            double *out);

struct Bool astrophysics_lane_emden_first_zero(double polytropic_index, double *out);

struct Bool astrophysics_mass_luminosity_relation(double mass_solar, double exponent, double *out);

struct Bool astrophysics_eddington_luminosity(double mass, double opacity, double *out);

struct Bool astrophysics_eddington_luminosity_solar(double mass_solar, double opacity, double *out);

struct Bool astrophysics_hubble_velocity(double hubble_constant, double distance, double *out);

struct Bool astrophysics_hubble_distance(double velocity, double hubble_constant, double *out);

struct Bool astrophysics_nfw_density(double radius,
                                     double scale_radius,
                                     double characteristic_density,
                                     double *out);

struct Bool astrophysics_nfw_enclosed_mass(double radius,
                                           double scale_radius,
                                           double characteristic_density,
                                           double *out);

struct Bool astrophysics_blackbody_spectral_radiance(double wavelength,
                                                     double temperature,
                                                     double *out);

struct Bool astrophysics_wien_displacement(double temperature, double *out);

struct Bool astrophysics_jeans_mass(double temperature,
                                    double density,
                                    double mean_molecular_weight,
                                    double *out);

struct Bool astrophysics_jeans_length(double temperature,
                                      double density,
                                      double mean_molecular_weight,
                                      double *out);

struct Bool astrophysics_main_sequence_lifetime(double mass_solar, double *out);

struct Bool astrophysics_mass_radius_relation(double mass_solar, double *out);

struct Bool astrophysics_chandrasekhar_mass_limit(double *out);

struct Bool astrophysics_chandrasekhar_mass_kg(double *out);

struct Bool astrophysics_mass_function(double period_seconds, double semi_amplitude, double *out);

struct Bool astrophysics_binary_semi_major_axis(double total_mass, double period, double *out);

struct Bool astrophysics_ss73_disk_temperature(double mass_kg,
                                               double accretion_rate,
                                               double radius,
                                               double inner_radius,
                                               double *out);

struct Bool astrophysics_nickel56_decay_luminosity(double nickel_mass_kg,
                                                   double time_days,
                                                   double *out);

struct Bool astrophysics_transit_depth(double planet_radius, double star_radius, double *out);

struct Bool astrophysics_radial_velocity_semi_amplitude(double planet_mass_kg,
                                                        double star_mass_kg,
                                                        double period,
                                                        double inclination,
                                                        double *out);

struct Bool astrophysics_nfw_circular_velocity(double r, double v_max, double r_scale, double *out);

/**
 * Roche fluid/rigid limits. Writes (fluid, rigid) into `out_fluid` /
 * `out_rigid`. Returns `Bool::FALSE` on invalid input or a null output.
 */
struct Bool astrophysics_roche_limit(double primary_radius,
                                     double primary_density,
                                     double secondary_density,
                                     double *out_fluid,
                                     double *out_rigid);

/**
 * Habitable-zone inner/outer radii. Writes (inner, outer) into `out_inner` /
 * `out_outer`. Returns `Bool::FALSE` on invalid input or a null output.
 */
struct Bool astrophysics_habitable_zone_boundaries(double star_luminosity_solar,
                                                   double *out_inner,
                                                   double *out_outer);

struct Bool electromagnetism_poynting_magnitude_plane_wave(double e_field_magnitude, double *out);

struct Bool electromagnetism_phase_velocity(double refractive_index, double *out);

struct Bool electromagnetism_wavelength_in_medium(double frequency,
                                                  double refractive_index,
                                                  double *out);

struct Bool electromagnetism_intrinsic_impedance(double permeability,
                                                 double permittivity,
                                                 double *out);

struct Bool electromagnetism_skin_depth(double frequency,
                                        double permeability,
                                        double conductivity,
                                        double *out);

struct Bool electromagnetism_vacuum_wavelength(double frequency, double *out);

struct Bool electromagnetism_wave_frequency(double wavelength, double *out);

struct Bool electromagnetism_dipole_radiation_resistance(double dipole_length,
                                                         double wavelength,
                                                         double *out);

struct Bool electromagnetism_half_wave_dipole_directivity(double *out);

struct Bool electromagnetism_effective_aperture(double gain_linear, double wavelength, double *out);

struct Bool electromagnetism_far_field_distance(double antenna_size,
                                                double wavelength,
                                                double *out);

struct Bool electromagnetism_friis_power_received(double transmit_power,
                                                  double tx_gain,
                                                  double rx_gain,
                                                  double wavelength,
                                                  double range,
                                                  double *out);

struct Bool electromagnetism_reflection_coefficient(double load_impedance,
                                                    double characteristic_impedance,
                                                    double *out);

struct Bool electromagnetism_vswr(double reflection_coeff, double *out);

struct Bool electromagnetism_return_loss(double reflection_coeff, double *out);

struct Bool electromagnetism_quarter_wave_transformer(double z0, double z_load, double *out);

struct Bool electromagnetism_coaxial_impedance(double inner_diameter,
                                               double outer_diameter,
                                               double relative_permittivity,
                                               double *out);

struct Bool electromagnetism_coaxial_cutoff_frequency(double inner_diameter,
                                                      double outer_diameter,
                                                      double relative_permittivity,
                                                      double *out);

struct Bool electromagnetism_rayleigh_scattering_cross_section(double refractive_index,
                                                               double diameter,
                                                               double wavelength,
                                                               double *out);

struct Bool electromagnetism_faraday_rotation(double verdet_constant,
                                              double magnetic_field,
                                              double path_length,
                                              double *out);

/**
 * Transmission-line input impedance (lossless). Writes (real, imag) into
 * `out_real` / `out_imag`. Returns `Bool::FALSE` on invalid input or a null output.
 */
struct Bool electromagnetism_transmission_line_input_impedance(double z0,
                                                               double z_load_real,
                                                               double z_load_imag,
                                                               double phase_constant,
                                                               double length,
                                                               double *out_real,
                                                               double *out_imag);

struct Bool tyndall_size_parameter(double diameter, double wavelength, double *out);

struct Bool tyndall_rayleigh_phase(double cos_theta, double *out);

struct Bool tyndall_henyey_greenstein_phase(double cos_theta, double g, double *out);

struct Bool tyndall_mie_scattering_efficiency(double size_param,
                                              double refractive_index,
                                              double *out);

struct Bool tyndall_beer_lambert_transmittance(double sigma_ext,
                                               double number_density,
                                               double path_length,
                                               double *out);

struct Bool tyndall_optical_thickness(double sigma_ext,
                                      double number_density,
                                      double path_length,
                                      double *out);

struct Bool tyndall_single_scattering_albedo(double sigma_sca, double sigma_ext, double *out);

/**
 * Accumulated single-scattering radiance along a line of sight; see `mps_formula::tyndall::inscatter_along_ray`.
 */
struct Bool tyndall_inscatter_along_ray(double sigma_sca,
                                        double sigma_ext,
                                        double number_density,
                                        double phase,
                                        double light_intensity,
                                        double ray_length,
                                        uint32_t steps,
                                        double *out);

/**
 * Tyndall visibility score (`0..=1`); the render layer can use it directly to modulate light-shaft brightness.
 */
struct Bool tyndall_visibility_score(double sigma_sca,
                                     double sigma_ext,
                                     double number_density,
                                     double path_length,
                                     double g,
                                     double *out);

struct Bool tyndall_wavelength_to_rgb(double wavelength,
                                      double *out_r,
                                      double *out_g,
                                      double *out_b);

/**
 * Build three-channel optical parameters from single-wavelength parameters (Mie scaling `σ ∝ λ^(-n)`).
 *
 * `exponent` in `1.0~1.5` gives a Tyndall light shaft; `4.0` is the Rayleigh limit (strongly blue-shifted).
 */
struct Bool tyndall_spectral_optics_from_monochrome(double sigma_sca,
                                                    double sigma_ext,
                                                    double mass,
                                                    double wavelength_ref,
                                                    double exponent,
                                                    double *out_sigma_sca,
                                                    double *out_sigma_ext);

/**
 * Per-channel scattered radiance of a uniform medium.
 *
 * The six `sigma_*` are the R/G/B scattering and extinction cross-sections; `light_*` is the three-channel incident intensity.
 */
struct Bool tyndall_inscatter_spectral(double sigma_sca_r,
                                       double sigma_sca_g,
                                       double sigma_sca_b,
                                       double sigma_ext_r,
                                       double sigma_ext_g,
                                       double sigma_ext_b,
                                       double mass,
                                       double number_density,
                                       double phase,
                                       double light_r,
                                       double light_g,
                                       double light_b,
                                       double ray_length,
                                       uint32_t steps,
                                       double *out_r,
                                       double *out_g,
                                       double *out_b);

/**
 * Per-channel transmittance.
 */
struct Bool tyndall_spectral_transmittance(double sigma_ext_r,
                                           double sigma_ext_g,
                                           double sigma_ext_b,
                                           double sigma_sca_r,
                                           double sigma_sca_g,
                                           double sigma_sca_b,
                                           double mass,
                                           double number_density,
                                           double path_length,
                                           double *out_r,
                                           double *out_g,
                                           double *out_b);

/**
 * Accumulated radiance along a line of sight with multiple scattering.
 *
 * With `orders = 1` it is bit-identical to `tyndall_inscatter_along_ray`; with `orders > 1` the higher-order scattering is summed as a geometric series, correcting the underestimate of thick media.
 */
struct Bool tyndall_inscatter_multiple(double sigma_sca,
                                       double sigma_ext,
                                       double number_density,
                                       double phase,
                                       double light_intensity,
                                       double ray_length,
                                       uint32_t steps,
                                       uint32_t orders,
                                       double geometric_factor,
                                       double *out);

/**
 * Upper bound on the multiple-scattering order (for C-side probing).
 */
uint32_t tyndall_max_scatter_orders(void);

/**
 * **Exact solution** for the Mie scattering efficiency (Riccati–Bessel series).
 *
 * More accurate than `tyndall_mie_scattering_efficiency` (a three-branch asymptotic form), at the cost of `O(n_max)` complex operations. Verified for `x > 1`; in the Rayleigh limit `x < 0.3` it deviates by roughly a factor 1.52, so use `tyndall_mie_scattering_efficiency_best` when quantitative accuracy matters.
 */
struct Bool tyndall_mie_scattering_efficiency_exact(double size_param,
                                                    double refractive_index,
                                                    double *out);

/**
 * Exact solution for the Mie extinction efficiency (satisfies the optical theorem `Q_ext == Q_sca` when there is no absorption).
 */
struct Bool tyndall_mie_extinction_efficiency_exact(double size_param,
                                                    double refractive_index,
                                                    double *out);

/**
 * Pick the Mie algorithm from the size parameter automatically (`x < 0.3` uses the asymptotic form, otherwise the exact solution).
 *
 * **This is the recommended entry point**: it sidesteps the exact solution's deviation in the Rayleigh limit and spares the host from deciding which one to use.
 */
struct Bool tyndall_mie_scattering_efficiency_best(double size_param,
                                                   double refractive_index,
                                                   double *out);

/**
 * The Mie efficiency triple `(Q_ext, Q_sca, Q_abs)` for a complex refractive index.
 *
 * `refractive_index_imag` is the absorption coefficient `κ`: 0 = transparent particle, >0 = absorbing particle.
 * All three outputs are written only when **every one succeeds**.
 */
struct Bool tyndall_mie_efficiencies_complex(double size_param,
                                             double refractive_index_real,
                                             double refractive_index_imag,
                                             double *out_ext,
                                             double *out_sca,
                                             double *out_abs);

/**
 * Single-scattering albedo for a complex refractive index, `ω = Q_sca / Q_ext`.
 *
 * The exact counterpart of `ω` in the Mie formulas:
 * `1` = pure scattering, `→ 0` = strong absorption.
 */
struct Bool tyndall_single_scattering_albedo_complex(double size_param,
                                                     double refractive_index_real,
                                                     double refractive_index_imag,
                                                     double *out);

/**
 * Compute three-channel spectral optical parameters from exact Mie scattering.
 *
 * The inputs are **material parameters** (diameter, complex refractive index, density) and the outputs are six cross-sections.
 * The difference from `tyndall_spectral_optics_from_monochrome`: there the wavelength exponent has to be tuned by hand, whereas here the Mie equation is solved per channel, which automatically includes the oscillatory structure of the Mie regime.
 *
 * The six `out_*` pointers are written only when **every one succeeds**.
 *
 * # Safety
 * All six output pointers must be writable.
 */
struct Bool tyndall_spectral_optics_from_mie(double diameter,
                                             double refractive_index_real,
                                             double refractive_index_imag,
                                             double density,
                                             double *out_sca_r,
                                             double *out_sca_g,
                                             double *out_sca_b,
                                             double *out_ext_r,
                                             double *out_ext_g,
                                             double *out_ext_b);

/**
 * CIE 1931 colour-matching functions `(x̄, ȳ, z̄)`.
 *
 * Uses the Wyman–Sloan–Shirley analytic fit, with an error of about 1% of the peak. `ȳ` is also the photometric function `V(λ)`.
 * All three outputs are written only when **every one succeeds**.
 *
 * # Safety
 * All three output pointers must be writable.
 */
struct Bool tyndall_cie_color_matching(double wavelength_nm,
                                       double *out_x,
                                       double *out_y,
                                       double *out_z);

/**
 * **Continuous-spectrum scattering in a uniform medium → linear sRGB**.
 *
 * This is the physical upgrade of the three-discrete-wavelength version: it solves the Mie equation per wavelength and then integrates trapezoidally with the CIE 1931 matching functions, so the oscillatory structure of the Mie regime is integrated properly.
 *
 * The output is **linear** sRGB; the display side still has to apply gamma encoding (approximately `v^(1/2.2)`).
 *
 * # Parameters
 * * `diameter` particle diameter (m)
 * * `refractive_index_real` / `refractive_index_imag` complex refractive index (`κ = 0` is transparent)
 * * `number_density` number density (per m³)
 * * `phase` phase-function value (a forward-scattering Henyey–Greenstein value of 0.7~0.9 for Tyndall)
 * * `light_intensity` incident light intensity
 * * `ray_length` line-of-sight length (m)
 * * `steps` number of sample segments in the single-scattering integral
 * * `samples` number of spectral sample points (15~31 recommended)
 *
 * # Safety
 * `out_r` / `out_g` / `out_b` must be writable.
 */
struct Bool tyndall_inscatter_rgb_uniform(double diameter,
                                          double refractive_index_real,
                                          double refractive_index_imag,
                                          double number_density,
                                          double phase,
                                          double light_intensity,
                                          double ray_length,
                                          uint32_t steps,
                                          uint32_t samples,
                                          double *out_r,
                                          double *out_g,
                                          double *out_b);

struct Bool material_mechanics_hookes_law_uniaxial(double stress,
                                                   double youngs_modulus,
                                                   double *out);

struct Bool material_mechanics_stress_from_strain(double youngs_modulus,
                                                  double strain,
                                                  double *out);

struct Bool material_mechanics_shear_modulus(double youngs_modulus,
                                             double poisson_ratio,
                                             double *out);

struct Bool material_mechanics_bulk_modulus(double youngs_modulus,
                                            double poisson_ratio,
                                            double *out);

struct Bool material_mechanics_lame_lambda(double youngs_modulus,
                                           double poisson_ratio,
                                           double *out);

struct Bool material_mechanics_von_mises_stress(double sx,
                                                double sy,
                                                double sz,
                                                double txy,
                                                double tyz,
                                                double tzx,
                                                double *out);

struct Bool material_mechanics_von_mises_yield_check(double von_mises_stress,
                                                     double yield_stress,
                                                     double *out);

struct Bool material_mechanics_tresca_shear_stress(double sigma_1, double sigma_3, double *out);

struct Bool material_mechanics_tresca_yield_check(double sigma_1,
                                                  double sigma_3,
                                                  double yield_stress,
                                                  double *out);

struct Bool material_mechanics_ki_center_crack(double stress,
                                               double crack_half_length,
                                               double *out);

struct Bool material_mechanics_ki_edge_crack(double stress, double crack_length, double *out);

struct Bool material_mechanics_fracture_check(double stress_intensity,
                                              double fracture_toughness,
                                              double *out);

struct Bool material_mechanics_critical_crack_length(double stress,
                                                     double fracture_toughness,
                                                     double *out);

struct Bool material_mechanics_basquin_stress_amplitude(double cycles_to_failure,
                                                        double fatigue_strength_coefficient,
                                                        double fatigue_exponent,
                                                        double *out);

struct Bool material_mechanics_basquin_cycles_to_failure(double stress_amplitude,
                                                         double fatigue_strength_coefficient,
                                                         double fatigue_exponent,
                                                         double *out);

struct Bool material_mechanics_coffin_manson_strain_amplitude(double cycles_to_failure,
                                                              double ductility_coefficient,
                                                              double ductility_exponent,
                                                              double *out);

struct Bool material_mechanics_goodman_correction(double stress_amplitude,
                                                  double mean_stress,
                                                  double ultimate_tensile,
                                                  double *out);

struct Bool material_mechanics_norton_creep_rate(double stress,
                                                 double temperature,
                                                 double a,
                                                 double n,
                                                 double activation_energy,
                                                 double gas_constant,
                                                 double *out);

struct Bool material_mechanics_beam_bending_stress(double bending_moment,
                                                   double distance_from_neutral_axis,
                                                   double area_moment_of_inertia,
                                                   double *out);

struct Bool material_mechanics_beam_deflection_center_point_load(double load,
                                                                 double span,
                                                                 double youngs_modulus,
                                                                 double moment_of_inertia,
                                                                 double *out);

struct Bool material_mechanics_euler_buckling_load(double youngs_modulus,
                                                   double moment_of_inertia,
                                                   double effective_length_factor,
                                                   double column_length,
                                                   double *out);

struct Bool material_mechanics_slenderness_ratio(double effective_length_factor,
                                                 double column_length,
                                                 double radius_of_gyration,
                                                 double *out);

/**
 * Principal stresses from a 3D stress tensor. Writes (σ₁, σ₂, σ₃) sorted
 * descending into `out` (capacity must be ≥ 3). Returns `Bool::FALSE` on
 * invalid input or null/short `out`.
 */
struct Bool material_mechanics_principal_stresses(double sx,
                                                  double sy,
                                                  double sz,
                                                  double txy,
                                                  double tyz,
                                                  double tzx,
                                                  double *out);

/**
 * Miner's linear damage rule: D = Σ (nᵢ / N_fᵢ). `ratios` points to
 * `count` `f64` elements (each nᵢ/N_fᵢ). Writes the summed damage into `out`.
 * Returns `Bool::FALSE` on null pointers, empty/short input, or invalid data.
 * `count` above 1 000 000 is rejected with `ERR_CAPACITY` instead of being
 * walked.
 */
struct Bool material_mechanics_miners_damage(const double *ratios, uint32_t count, double *out);

struct Bool nuclear_decay_constant(double half_life, double *out);

struct Bool nuclear_remaining_nuclei(double initial,
                                     double decay_constant,
                                     double time,
                                     double *out);

struct Bool nuclear_activity(double decay_constant, double nuclei, double *out);

struct Bool nuclear_half_life(double decay_constant, double *out);

struct Bool nuclear_mean_lifetime(double decay_constant, double *out);

struct Bool nuclear_bethe_weizsaecker_binding_energy(double mass_number,
                                                     double atomic_number,
                                                     double *out);

struct Bool nuclear_binding_energy_per_nucleon(double mass_number,
                                               double atomic_number,
                                               double *out);

struct Bool nuclear_reaction_q_value(double initial_mass_u, double final_mass_u, double *out);

struct Bool nuclear_dt_fusion_energy(double *out);

struct Bool nuclear_dd_fusion_branch1_energy(double *out);

struct Bool nuclear_dd_fusion_branch2_energy(double *out);

struct Bool nuclear_u235_fission_energy(double *out);

struct Bool nuclear_four_factor_formula(double eta,
                                        double epsilon,
                                        double p,
                                        double f,
                                        double *out);

struct Bool nuclear_reaction_rate(double macroscopic_cross_section,
                                  double neutron_flux,
                                  double *out);

struct Bool nuclear_atomic_mass_approx(double mass_number, double binding_energy_mev, double *out);

struct Bool nuclear_specific_activity(double decay_constant, double mass_number, double *out);

struct Bool nuclear_half_value_layer(double linear_attenuation, double *out);

struct Bool nuclear_dt_fusion_q_value(double *out);

struct Bool plasma_beta(double density, double temperature, double magnetic_field, double *out);

struct Bool plasma_gyrofrequency(double charge, double magnetic_field, double mass, double *out);

struct Bool plasma_larmor_radius(double mass,
                                 double perpendicular_velocity,
                                 double charge,
                                 double magnetic_field,
                                 double *out);

struct Bool plasma_mirror_ratio(double max_field, double min_field, double *out);

struct Bool plasma_mirror_loss_cone_angle(double max_field, double min_field, double *out);

struct Bool quantum_free_particle_energy(double wave_number, double mass, double *out);

struct Bool quantum_de_broglie_wavelength(double mass, double velocity, double *out);

struct Bool quantum_infinite_well_energy(uint32_t quantum_number,
                                         double mass,
                                         double well_width,
                                         double *out);

struct Bool quantum_infinite_well_wave_function(uint32_t quantum_number,
                                                double well_width,
                                                double x,
                                                double *out);

struct Bool quantum_bohr_radius(double *out);

struct Bool quantum_hydrogen_energy_level(uint32_t quantum_number, double *out);

struct Bool quantum_hydrogen_orbital_radius(uint32_t quantum_number, double *out);

struct Bool quantum_hydrogen_transition_wavelength(uint32_t n1, uint32_t n2, double *out);

struct Bool quantum_minimum_uncertainty_product(double *out);

struct Bool quantum_fermi_golden_rule_linear(double matrix_element2,
                                             double density_of_states,
                                             double *out);

struct Bool quantum_spin_orbit_energy(double n,
                                      double l,
                                      double j,
                                      double atomic_number,
                                      double *out);

struct Bool quantum_fine_structure_constant(double *out);

struct Bool quantum_variational_hydrogen_energy(double alpha, double *out);

struct Bool quantum_variational_hydrogen_optimal_alpha(double *out);

struct Bool quantum_coherent_state_photon_probability(double alpha_squared,
                                                      uint32_t n,
                                                      double *out);

struct Bool quantum_spherical_harmonic_real(int32_t l,
                                            int32_t m,
                                            double theta,
                                            double phi,
                                            double *out);

struct Bool quantum_angular_momentum_squared(double j, double *out);

struct Bool quantum_photoelectric_threshold(double work_function, double *out);

struct Bool quantum_photoelectric_max_kinetic(double frequency, double work_function, double *out);

struct Bool quantum_compton_wavelength_shift(double scattering_angle, double *out);

struct Bool quantum_compton_scattered_wavelength(double lambda,
                                                 double scattering_angle,
                                                 double *out);

struct Bool quantum_rabi_oscillation_probability(double rabi_frequency,
                                                 double detuning,
                                                 double time,
                                                 double *out);

struct Bool quantum_landau_level(int32_t quantum_number,
                                 double magnetic_field,
                                 double charge,
                                 double mass,
                                 double *out);

struct Bool quantum_einstein_a_coefficient(double transition_frequency,
                                           double dipole_moment,
                                           double *out);

struct Bool quantum_clebsch_gordan_allowed(double j1,
                                           double j2,
                                           double j3,
                                           double m1,
                                           double m2,
                                           double m3,
                                           double *out);

/**
 * Degenerate 2×2 perturbation eigenvalues. Writes (λ₁, λ₂) into `out_e1` /
 * `out_e2`. Returns `Bool::FALSE` on invalid input or a null output.
 */
struct Bool quantum_degenerate_perturbation_2x2(double h11,
                                                double h12,
                                                double h22,
                                                double *out_e1,
                                                double *out_e2);

/**
 * Time-evolution phase factor e^{-iEt/ℏ}. Writes (real, imag) into
 * `out_real` / `out_imag`. Returns `Bool::FALSE` on a null output.
 */
struct Bool quantum_time_evolution_phase(double energy,
                                         double time,
                                         double *out_real,
                                         double *out_imag);

struct Bool relativity_kerr_horizon_radii(double mass,
                                          double spin_parameter,
                                          double g,
                                          double *out_event,
                                          double *out_cauchy);

struct Bool relativity_kerr_ergosphere_radius(double mass,
                                              double spin_parameter,
                                              double polar_angle,
                                              double g,
                                              double *out);

struct Bool relativity_kerr_frame_dragging_frequency(double mass,
                                                     double spin_parameter,
                                                     double r,
                                                     double theta,
                                                     double g,
                                                     double *out);

struct Bool relativity_schwarzschild_isco(double mass, double g, double *out);

struct Bool relativity_kerr_isco(double mass,
                                 double spin_parameter,
                                 double g,
                                 struct Bool prograde,
                                 double *out);

struct Bool relativity_gravitational_redshift(double mass, double radius, double g, double *out);

struct Bool relativity_reissner_nordstrom_horizons(double mass,
                                                   double charge,
                                                   double g,
                                                   double *out_outer,
                                                   double *out_inner);

struct Bool relativity_gw_strain_amplitude(double distance,
                                           double chirp_mass_kg,
                                           double orbital_frequency,
                                           double *out);

struct Bool relativity_chirp_mass(double mass1, double mass2, double *out);

struct Bool relativity_gw_frequency_derivative(double frequency, double chirp_mass_kg, double *out);

struct Bool relativity_relativistic_doppler_longitudinal(double source_frequency,
                                                         double relative_velocity,
                                                         struct Bool approaching,
                                                         double *out);

struct Bool relativity_relativistic_doppler_transverse(double source_frequency,
                                                       double relative_velocity,
                                                       double *out);

struct Bool relativity_einstein_radius(double mass_kg,
                                       double dist_lens,
                                       double dist_source,
                                       double dist_ls,
                                       double *out);

struct Bool relativity_cosmological_redshift(double scale_factor, double *out);

struct Bool relativity_redshift_from_wavelengths(double observed, double emitted, double *out);

struct Bool relativity_lense_thirring_angular_frequency(double mass_kg,
                                                        double spin_parameter,
                                                        double orbital_radius,
                                                        double *out);

struct Bool relativity_schwarzschild_effective_potential(double r,
                                                         double rs,
                                                         double angular_momentum,
                                                         double *out);

struct Bool relativity_gw_inspiral_snr(double strain_rss,
                                       double f_min,
                                       double f_max,
                                       double noise_psd,
                                       double *out);

struct Bool relativity_gw_inspiral_time_to_coalescence(double chirp_mass_kg,
                                                       double f_gw_hz,
                                                       double *out);

struct Bool relativity_relativistic_total_energy(double rest_mass,
                                                 double lorentz_factor,
                                                 double *out);

struct Bool relativity_relativistic_momentum(double rest_mass, double speed, double *out);

struct Bool relativity_relativistic_energy_from_momentum(double rest_mass,
                                                         double momentum,
                                                         double *out);

struct Bool relativity_relativistic_aberration(double cos_theta, double beta, double *out);

struct Bool relativity_relativistic_doppler_beaming_factor(double beta,
                                                           double cos_theta,
                                                           double *out);

struct Bool relativity_photon_sphere_radius(double mass, double g, double *out);

struct Bool relativity_hawking_temperature(double mass, double g, double *out);

struct Bool relativity_hubble_recession_velocity(double distance,
                                                 double hubble_constant,
                                                 double *out);

struct Bool relativity_hubble_distance(double redshift, double hubble_constant, double *out);

struct Bool relativity_flat_universe_lookback_time(double redshift,
                                                   double hubble_time,
                                                   double *out);

struct Bool thermodynamics_ideal_gas_pressure(double volume,
                                              double moles,
                                              double temperature,
                                              double *out);

struct Bool thermodynamics_ideal_gas_volume(double pressure,
                                            double moles,
                                            double temperature,
                                            double *out);

struct Bool thermodynamics_ideal_gas_temperature(double pressure,
                                                 double volume,
                                                 double moles,
                                                 double *out);

struct Bool thermodynamics_polytropic_pressure(double p1,
                                               double v1,
                                               double v2,
                                               double gamma,
                                               double *out);

struct Bool thermodynamics_polytropic_work(double p1,
                                           double v1,
                                           double p2,
                                           double v2,
                                           double gamma,
                                           double *out);

/**
 * Estimate the aerodynamic/gravity forces acting on a trajectory state.
 *
 * # Safety
 *
 * `out_report`, when non-null, must be valid for a single
 * `TrajectoryForceReport` write.
 */
struct Bool trajectory_estimate_forces(struct TrajectoryState state,
                                       struct TrajectoryEnvironment env,
                                       struct TrajectoryForceReport *out_report);

/**
 * Advance a trajectory state by one integration step.
 *
 * # Safety
 *
 * `out_state` and `out_report`, when non-null, must each be valid for a
 * single write of `TrajectoryState` / `TrajectoryForceReport`.
 */
struct Bool trajectory_integrate_step(struct TrajectoryState state,
                                      struct TrajectoryEnvironment env,
                                      double dt,
                                      struct TrajectoryState *out_state,
                                      struct TrajectoryForceReport *out_report);

/**
 * Apply trajectory forces to a rigid body in the world.
 *
 * # Safety
 *
 * `world` must be a valid, live world pointer; `out_report`, when non-null,
 * must be valid for a single `TrajectoryForceReport` write.
 */
struct Bool trajectory_apply_forces_to_body(struct WorldHandle *world,
                                            RigidBodyHandleRaw body_handle,
                                            struct TrajectoryEnvironment env,
                                            struct Bool wake_up,
                                            struct TrajectoryForceReport *out_report);

/**
 * Flag-returning variant of `trajectory_apply_forces_to_body`.
 *
 * # Safety
 *
 * Same pointer contract as `trajectory_apply_forces_to_body`.
 */
uint8_t trajectory_apply_forces_to_body_flag(struct WorldHandle *world,
                                             RigidBodyHandleRaw body_handle,
                                             struct TrajectoryEnvironment env,
                                             struct Bool wake_up,
                                             struct TrajectoryForceReport *out_report);

/**
 * Estimate the glide forces acting on a gliding trajectory state.
 *
 * # Safety
 *
 * `out_report`, when non-null, must be valid for a single
 * `TrajectoryGlideReport` write.
 */
struct Bool trajectory_glide_estimate(struct TrajectoryGlideState state,
                                      struct TrajectoryGlideEnvironment env,
                                      struct TrajectoryGlideReport *out_report);

/**
 * Advance a gliding trajectory state by one integration step.
 *
 * # Safety
 *
 * `out_state` and `out_report`, when non-null, must each be valid for a
 * single write of `TrajectoryGlideState` / `TrajectoryGlideReport`.
 */
struct Bool trajectory_glide_integrate_step(struct TrajectoryGlideState state,
                                            struct TrajectoryGlideEnvironment env,
                                            double dt,
                                            struct TrajectoryGlideState *out_state,
                                            struct TrajectoryGlideReport *out_report);

/**
 * ABI version of the particle-cloud source encoding and its entry-point
 * layout.
 *
 * This is a version number, **not** a count of the particle-cloud sources:
 * `0` is [`TYNDALL_SOURCE_FLUID`] and `1` is [`TYNDALL_SOURCE_GRANULAR`], and
 * the constant below is bumped only when that mapping, or the parameter layout
 * of the `*_from_world` entry points, changes.
 */
uint32_t tyndall_source_abi_version(void);

/**
 * Collect the particle positions of the given source into an internal buffer and return the particle count.
 *
 * The return value is the **total particle count** (not the number copied) — matching the convention of `granular_read_particles` / `soft_body_read_*`: the caller first probes the total with `out == null`, then allocates as needed.
 *
 * # Returns
 * The total particle count; a null world / unknown id → 0 with an error code set.
 *
 * # Safety
 * `world` must be valid; `out` may be null (count only) or point to at least `capacity` `Vec3`s.
 */
uint32_t tyndall_collect_particles(const struct WorldHandle *world,
                                   uint32_t source,
                                   uint32_t id,
                                   struct Vec3 *out,
                                   uint32_t capacity);

/**
 * Accumulated single-shot in-scattered radiance along a line of sight through a particle cloud (reading the world's particles directly).
 *
 * Same physical model as [`mps_formula::tyndall_particles::inscatter_through_particles`]; the difference is that the particles are fetched from the world by `(source, id)` instead of being passed in by the caller.
 *
 * # Returns
 * `Bool::TRUE` on success, with the radiance written into `out`; on failure `out` is untouched.
 *
 * # Safety
 * `world` must be valid; `out` must be writable.
 */
struct Bool tyndall_inscatter_from_world(const struct WorldHandle *world,
                                         uint32_t source,
                                         uint32_t id,
                                         struct Vec3 origin,
                                         struct Vec3 direction,
                                         double length,
                                         double smoothing_radius,
                                         double sigma_sca,
                                         double sigma_ext,
                                         double phase,
                                         double light_intensity,
                                         uint32_t steps,
                                         double *out);

/**
 * Estimate the **number density** of a particle cloud (per m³) at the query point, reading the world directly.
 *
 * The render layer can use it for adaptive sample density: take more samples where the number density is high.
 *
 * # Safety
 * `world` must be valid; `out` must be writable.
 */
struct Bool tyndall_density_from_world(const struct WorldHandle *world,
                                       uint32_t source,
                                       uint32_t id,
                                       struct Vec3 query,
                                       double smoothing_radius,
                                       double *out);

/**
 * Bounding box of a particle cloud (for render-layer frustum culling).
 *
 * # Safety
 * `world` must be valid; `out_min` / `out_max` must be writable.
 */
struct Bool tyndall_bounds_from_world(const struct WorldHandle *world,
                                      uint32_t source,
                                      uint32_t id,
                                      struct Vec3 *out_min,
                                      struct Vec3 *out_max);

/**
 * Per-channel scattered radiance of a particle cloud: reads the world's particles directly and outputs RGB.
 *
 * This is the complete entry point for "coloured light shafts in drifting smoke" — particle-driven + per-channel.
 *
 * The six cross-section parameters are always ordered `sca_r/g/b` then `ext_r/g/b`, matching `tyndall_inscatter_spectral`, so hosts can reuse one parameter table.
 *
 * # Safety
 * `world` must be valid; `out_r` / `out_g` / `out_b` must be writable.
 */
struct Bool tyndall_spectral_from_world(const struct WorldHandle *world,
                                        uint32_t source,
                                        uint32_t id,
                                        struct Vec3 origin,
                                        struct Vec3 direction,
                                        double length,
                                        double smoothing_radius,
                                        double sigma_sca_r,
                                        double sigma_sca_g,
                                        double sigma_sca_b,
                                        double sigma_ext_r,
                                        double sigma_ext_g,
                                        double sigma_ext_b,
                                        double phase,
                                        double light_r,
                                        double light_g,
                                        double light_b,
                                        uint32_t steps,
                                        double *out_r,
                                        double *out_g,
                                        double *out_b);

/**
 * Accelerated scalar scattering: a uniform grid brings the density query from `O(N)` down to `O(k)`.
 *
 * With fewer particles than the threshold it degrades automatically to the naive path, and the result is **bit-identical**.
 *
 * # Safety
 * `world` must be valid; `out` must be writable.
 */
struct Bool tyndall_inscatter_from_world_accelerated(const struct WorldHandle *world,
                                                     uint32_t source,
                                                     uint32_t id,
                                                     struct Vec3 origin,
                                                     struct Vec3 direction,
                                                     double length,
                                                     double smoothing_radius,
                                                     double sigma_sca,
                                                     double sigma_ext,
                                                     double phase,
                                                     double light_intensity,
                                                     uint32_t steps,
                                                     double *out);

/**
 * **Complete version**: particle-driven + per-channel + multiple scattering + spatial acceleration.
 *
 * Combines four previously decided capabilities into one entry point. With `orders = 1` it is equivalent to `tyndall_spectral_from_world` (only one short-circuit in the series sum more).
 *
 * # Safety
 * `world` must be valid; all three `out_*` must be writable.
 */
struct Bool tyndall_spectral_full_from_world(const struct WorldHandle *world,
                                             uint32_t source,
                                             uint32_t id,
                                             struct Vec3 origin,
                                             struct Vec3 direction,
                                             double length,
                                             double smoothing_radius,
                                             double sigma_sca_r,
                                             double sigma_sca_g,
                                             double sigma_sca_b,
                                             double sigma_ext_r,
                                             double sigma_ext_g,
                                             double sigma_ext_b,
                                             double phase,
                                             double light_r,
                                             double light_g,
                                             double light_b,
                                             uint32_t steps,
                                             uint32_t orders,
                                             double geometric_factor,
                                             double *out_r,
                                             double *out_g,
                                             double *out_b);

/**
 * **Particle cloud + continuous spectrum + CIE integration → linear sRGB**.
 *
 * This is the last composite entry point in the Tyndall chain. Before it, a host had to choose:
 *
 * * `tyndall_spectral_full_from_world` —— particle-driven, but only three discrete wavelengths
 * * `tyndall_inscatter_rgb_uniform` —— CIE integration, but only a uniform medium
 *
 * This function has both. The particle mass is read from the world instead of being supplied by the host.
 *
 * The output is **linear** sRGB; the display side still has to apply gamma encoding.
 *
 * # Safety
 * `world` must be valid; all three `out_*` must be writable.
 */
struct Bool tyndall_rgb_from_world(const struct WorldHandle *world,
                                   uint32_t source,
                                   uint32_t id,
                                   double diameter,
                                   double refractive_index_real,
                                   double refractive_index_imag,
                                   struct Vec3 origin,
                                   struct Vec3 direction,
                                   double length,
                                   double smoothing_radius,
                                   double phase,
                                   double light_intensity,
                                   uint32_t steps,
                                   uint32_t samples,
                                   double *out_r,
                                   double *out_g,
                                   double *out_b);

/**
 * # Safety
 *
 * `voxels` must point to at least `size_x * size_y * size_z` readable bytes
 * for the duration of the call. The returned builder handle is owned by the
 * caller and must be released through the collider-builder ABI.
 */
struct ColliderBuilderHandle *collider_builder_create_voxels(const uint8_t *voxels,
                                                             uint32_t size_x,
                                                             uint32_t size_y,
                                                             uint32_t size_z,
                                                             double voxel_size_x,
                                                             double voxel_size_y,
                                                             double voxel_size_z,
                                                             struct Vec3 origin,
                                                             struct VoxelColliderOptions options);

/**
 * # Safety
 *
 * Same pointer contract as `collider_builder_create_voxels`.
 */
struct ColliderBuilderHandle *collider_builder_create_voxels_auto(const uint8_t *voxels,
                                                                  uint32_t size_x,
                                                                  uint32_t size_y,
                                                                  uint32_t size_z,
                                                                  double voxel_size_x,
                                                                  double voxel_size_y,
                                                                  double voxel_size_z,
                                                                  struct Vec3 origin,
                                                                  struct Bool dynamic_body);

/**
 * # Safety
 *
 * `voxels` must point to at least `size_x * size_y * size_z` readable bytes
 * for the duration of the call.
 */
struct VoxelBuildStats voxel_build_stats(const uint8_t *voxels,
                                         uint32_t size_x,
                                         uint32_t size_y,
                                         uint32_t size_z,
                                         double voxel_size_x,
                                         double voxel_size_y,
                                         double voxel_size_z,
                                         struct Vec3 origin,
                                         struct VoxelColliderOptions options);

/**
 * Bakes a voxel grid into a deterministic axis-aligned box list (the
 * "compound baker" FFI entry).
 *
 * Merges every solid cell into the fewest axis-aligned boxes via a full-3D
 * greedy sweep, then writes `count * 6` f64 values to `out_boxes` (min_x,
 * min_y, min_z, max_x, max_y, max_z per box, world coordinates) and returns
 * the box count. Java caches this list per chunk and rebuilds colliders from
 * the cached boxes with `collider_builder_create_compound_boxes` — no voxel
 * re-upload, no re-merge.
 *
 * Pass `out_boxes = null` (with any `out_count`) to only query the count and
 * size the buffer; a buffer holding fewer than `count * 6` f64s fails with
 * `ERR_CAPACITY` and nothing is written.
 *
 * # Safety
 *
 * `voxels` must point to at least `size_x*size_y*size_z` readable bytes;
 * `out_boxes` must be null or point to at least `out_count` writable f64s.
 */
uint32_t voxel_bake_boxes(const uint8_t *voxels,
                          uint32_t size_x,
                          uint32_t size_y,
                          uint32_t size_z,
                          double voxel_size_x,
                          double voxel_size_y,
                          double voxel_size_z,
                          struct Vec3 origin,
                          double *out_boxes,
                          uint32_t out_count);

/**
 * Computes build statistics for a voxelized AABB without building a collider.
 *
 * # Safety
 *
 * All arguments are passed by value; no pointers are dereferenced. `aabb`
 * must have finite mins/maxs with `mins < maxs` on every axis, and each
 * voxel size must be finite and positive; violations fail with
 * `ERR_INVALID_ARGUMENT` (or `ERR_CAPACITY` when the grid exceeds the cell
 * limit) and return a zeroed `VoxelBuildStats`.
 */
struct VoxelBuildStats voxel_aabb_build_stats(struct AabbDesc aabb,
                                              double voxel_size_x,
                                              double voxel_size_y,
                                              double voxel_size_z,
                                              struct VoxelColliderOptions options);

/**
 * Computes build statistics for a voxelized OBB without building a collider.
 *
 * # Safety
 *
 * All arguments are passed by value; no pointers are dereferenced. `obb`
 * must have a finite center and rotation and finite, positive half extents,
 * and each voxel size must be finite and positive; violations fail with
 * `ERR_INVALID_ARGUMENT` (or `ERR_CAPACITY` when the grid exceeds the cell
 * limit) and return a zeroed `VoxelBuildStats`.
 */
struct VoxelBuildStats voxel_obb_build_stats(struct Obb obb,
                                             double voxel_size_x,
                                             double voxel_size_y,
                                             double voxel_size_z,
                                             struct VoxelColliderOptions options);

/**
 * # Safety
 *
 * `out_stats` must be null or point to a valid, writable `VoxelBuildStats`.
 */
void voxel_aabb_build_stats_out(struct AabbDesc aabb,
                                double voxel_size_x,
                                double voxel_size_y,
                                double voxel_size_z,
                                struct VoxelColliderOptions options,
                                struct VoxelBuildStats *out_stats);

/**
 * # Safety
 *
 * `out_stats` must be null or point to a valid, writable `VoxelBuildStats`.
 */
void voxel_obb_build_stats_out(struct Obb obb,
                               double voxel_size_x,
                               double voxel_size_y,
                               double voxel_size_z,
                               struct VoxelColliderOptions options,
                               struct VoxelBuildStats *out_stats);

/**
 * Builds a collider builder from an AABB voxelized at the given voxel size.
 *
 * # Safety
 *
 * All arguments are passed by value; no pointers are dereferenced. `aabb`
 * must have finite mins/maxs with `mins < maxs` on every axis, and each
 * voxel size must be finite and positive; violations fail with
 * `ERR_INVALID_ARGUMENT` (or `ERR_CAPACITY` when the grid exceeds the cell
 * limit) and return null. The returned builder handle is owned by the
 * caller and must be released through the collider-builder ABI.
 */
struct ColliderBuilderHandle *collider_builder_create_voxel_aabb(struct AabbDesc aabb,
                                                                 double voxel_size_x,
                                                                 double voxel_size_y,
                                                                 double voxel_size_z,
                                                                 struct VoxelColliderOptions options);

/**
 * Builds a collider builder from a voxelized AABB with default options.
 *
 * # Safety
 *
 * Same argument contract as `collider_builder_create_voxel_aabb`.
 */
struct ColliderBuilderHandle *collider_builder_create_voxel_aabb_auto(struct AabbDesc aabb,
                                                                      double voxel_size_x,
                                                                      double voxel_size_y,
                                                                      double voxel_size_z,
                                                                      struct Bool dynamic_body);

/**
 * Builds a collider builder from an OBB voxelized at the given voxel size.
 *
 * # Safety
 *
 * All arguments are passed by value; no pointers are dereferenced. `obb`
 * must have a finite center and rotation and finite, positive half extents,
 * and each voxel size must be finite and positive; violations fail with
 * `ERR_INVALID_ARGUMENT` (or `ERR_CAPACITY` when the grid exceeds the cell
 * limit) and return null. The returned builder handle is owned by the
 * caller and must be released through the collider-builder ABI.
 */
struct ColliderBuilderHandle *collider_builder_create_voxel_obb(struct Obb obb,
                                                                double voxel_size_x,
                                                                double voxel_size_y,
                                                                double voxel_size_z,
                                                                struct VoxelColliderOptions options);

/**
 * Builds a collider builder from a voxelized OBB with default options.
 *
 * # Safety
 *
 * Same argument contract as `collider_builder_create_voxel_obb`.
 */
struct ColliderBuilderHandle *collider_builder_create_voxel_obb_auto(struct Obb obb,
                                                                     double voxel_size_x,
                                                                     double voxel_size_y,
                                                                     double voxel_size_z,
                                                                     struct Bool dynamic_body);

/**
 * # Safety
 *
 * `world` must be null or a valid world handle. `out_handles` must be null
 * or point to `capacity` writable `ColliderHandleRaw` entries.
 */
uint32_t query_intersect_voxel_aabb(const struct WorldHandle *world,
                                    struct AabbDesc aabb,
                                    struct QueryFilterDesc filter,
                                    ColliderHandleRaw *out_handles,
                                    uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be null or a valid world handle.
 */
uint32_t query_intersect_voxel_aabb_count(const struct WorldHandle *world,
                                          struct AabbDesc aabb,
                                          struct QueryFilterDesc filter);

/**
 * # Safety
 *
 * `world` must be null or a valid world handle. `out_handles` must be null
 * or point to `capacity` writable `ColliderHandleRaw` entries.
 */
uint32_t query_intersect_voxel_obb(const struct WorldHandle *world,
                                   struct Obb obb,
                                   struct QueryFilterDesc filter,
                                   ColliderHandleRaw *out_handles,
                                   uint32_t capacity);

/**
 * # Safety
 *
 * `world` must be null or a valid world handle.
 */
uint32_t query_intersect_voxel_obb_count(const struct WorldHandle *world,
                                         struct Obb obb,
                                         struct QueryFilterDesc filter);

/**
 * # Safety
 *
 * `world` must be null or a valid world handle. On failure any partially
 * inserted body is removed again before returning 0.
 */
RigidBodyHandleRaw world_insert_static_voxel_aabb(struct WorldHandle *world,
                                                  struct AabbDesc aabb,
                                                  double voxel_size_x,
                                                  double voxel_size_y,
                                                  double voxel_size_z,
                                                  struct VoxelColliderOptions options,
                                                  double friction,
                                                  double restitution);

/**
 * # Safety
 *
 * `world` must be null or a valid world handle. On failure any partially
 * inserted body is removed again before returning 0.
 */
RigidBodyHandleRaw world_insert_dynamic_voxel_obb(struct WorldHandle *world,
                                                  struct Obb obb,
                                                  double voxel_size_x,
                                                  double voxel_size_y,
                                                  double voxel_size_z,
                                                  struct VoxelColliderOptions options,
                                                  double density,
                                                  double friction,
                                                  double restitution);

/**
 * Flip a single voxel cell of an already-inserted voxel collider **in place**,
 * rebuilding its shape and keeping the same `ColliderHandleRaw`.
 *
 * `solid` is treated as boolean (non-zero = solid). The world must hold the
 * voxel source grid for `handle` (i.e. the collider was built from
 * `collider_builder_create_voxel*`). Out-of-range coordinates are a no-op that
 * still returns `Bool::TRUE` (nothing to update). If the cell did not change,
 * the collider is left untouched (no rebuild). When the last solid cell is
 * removed and the grid becomes empty, the collider is removed from the world
 * and its handle becomes invalid — callers should drop their reference.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool collider_voxel_cell_at_point(const struct WorldHandle *world,
                                         ColliderHandleRaw collider,
                                         struct Vec3 point,
                                         struct VoxelCoord *out_block);

/**
 * Read whether a single voxel cell of a voxel collider is solid (non-zero)
 * or empty (zero) without modifying the grid.
 *
 * The read counterpart of `collider_voxel_edit`: `edit` writes a cell, this
 * one reads it back. It completes the in-place voxel editing toolkit so the
 * mod no longer has to keep its own mirror copy of the grid just to answer
 * "is this block solid?" — needed for block-break drops / place checks /
 * standing-on-block queries (pair it with `collider_voxel_cell_at_point` to
 * turn a world point into a (ix,iy,iz) and then ask this fn for its state).
 *
 * # Output
 * On success `out_solid` is written with the cell's solidity (non-zero if the
 * byte at `(x,y,z)` is non-zero) and the function returns `TRUE`. On a null
 * `world`, a non-voxel collider, or out-of-range coordinates it returns
 * `FALSE` and writes `0` to `out_solid`.
 *
 * # Errors
 * Returns `Bool::FALSE` and sets an error code for a null `world`, or a
 * `collider` that is not backed by a voxel grid (out-of-range coordinates use
 * `ERR_INVALID_ARGUMENT`).
 */
struct Bool collider_voxel_read_cell(const struct WorldHandle *world,
                                     ColliderHandleRaw collider,
                                     int64_t x,
                                     int64_t y,
                                     int64_t z,
                                     uint8_t *out_solid);

struct Bool collider_voxel_edit(struct WorldHandle *world,
                                ColliderHandleRaw handle,
                                int64_t x,
                                int64_t y,
                                int64_t z,
                                int32_t solid);

/**
 * Overwrite the entire voxel grid of an already-inserted voxel collider **in
 * place**, rebuilding its shape and keeping the same `ColliderHandleRaw`.
 *
 * This is the bulk counterpart of `collider_voxel_edit` for chunk reloads /
 * regeneration: pass the full grid plus the same voxel sizing, origin, and
 * build options used at creation time. When the new grid is empty the
 * collider is removed (its handle becomes invalid).
 *
 * # Safety
 * `voxels` must point to at least `size_x * size_y * size_z` readable bytes
 * for the duration of the call. `world` must be a valid `world_create` handle.
 */
struct Bool collider_set_voxels(struct WorldHandle *world,
                                ColliderHandleRaw handle,
                                const uint8_t *voxels,
                                uint32_t size_x,
                                uint32_t size_y,
                                uint32_t size_z,
                                double voxel_size_x,
                                double voxel_size_y,
                                double voxel_size_z,
                                struct Vec3 origin,
                                uint32_t mode,
                                int32_t dynamic_body,
                                uint32_t small_voxel_limit,
                                uint32_t mesh_voxel_limit);

/**
 * Cast a ray restricted to a single voxel collider and resolve the hit back
 * to the voxel cell coordinate in that collider's local grid.
 *
 * Pairs with `collider_voxel_edit`: pick the cell a player's ray points at,
 * then flip it. `origin` / `direction` / `max_toi` / `solid` mirror
 * `query_cast_ray`. Returns `TRUE` and fills `out_block` only when the ray
 * actually hit `collider` (a voxel collider with a retained source grid).
 *
 * # Safety
 * `world` must be a valid `world_create` handle; `out_block` may be null or
 * must point to writable space for one `VoxelCoord`.
 */
struct Bool collider_voxel_ray_pick(const struct WorldHandle *world,
                                    ColliderHandleRaw collider,
                                    struct Vec3 origin,
                                    struct Vec3 direction,
                                    double max_toi,
                                    struct Bool solid,
                                    struct VoxelCoord *out_block);

/**
 * Applies settings to the current world's bodies and colliders, preserving
 * unrelated event flags and custom sleeping thresholds. New objects retain
 * their builder settings; call again after inserting a batch to apply globally.
 * This explicit operation never runs an O(n) configuration pass inside step.
 * Binary arguments accept only 0/1. Disabling events does not erase queued events.
 * Disabling CCD sets effective CCD substeps to zero, including this fork's
 * automatic sweeps against fixed colliders. Re-enable with the desired substeps.
 * # Safety
 * The world must be live and exclusively accessible, including relative to step.
 */
struct Bool world_apply_runtime_settings(struct WorldHandle *world,
                                         uint32_t solver_iterations,
                                         uint32_t ccd_substeps,
                                         uint32_t collision_events,
                                         uint32_t contact_force_events,
                                         uint32_t enable_ccd,
                                         uint32_t enable_sleeping);

/**
 * Create a new physics world.
 *
 * Gravity must be finite: a non-finite component is rejected with
 * `ERR_INVALID_ARGUMENT` and null is returned, exactly like
 * `world_set_gravity` rejects it. Substituting zero gravity instead hid a
 * caller bug for the whole lifetime of the world — the result looked like a
 * valid world that simply never falls.
 *
 * The returned pointer is owned by Rust; release it with `world_destroy`.
 *
 * # Safety
 * No pointer arguments are dereferenced.  The returned pointer is owned by
 * Rust and must be released exactly once with `world_destroy`.
 */
struct WorldHandle *world_create(struct Vec3 gravity);

/**
 * Destroy a physics world created by `world_create`.
 *
 * A null pointer reports `ERR_NULL_POINTER` and does nothing. The handle is
 * checked against the live-world registry before anything is freed, so a second
 * `world_destroy` on the same pointer reports `ERR_INVALID_ARGUMENT` instead of
 * freeing an allocation twice.
 *
 * # Safety
 * `world` must be a pointer returned by `world_create` (or null) and must not
 * be used again after this call.
 */
void world_destroy(struct WorldHandle *world);

/**
 * Advance the simulation by `delta_seconds`. Valid range is `(0, 1]`
 * (`MAX_STEP_SECONDS`); anything else is rejected with `ERR_INVALID_ARGUMENT`
 * and the world is left untouched.
 *
 * `world_step` returns `()` so a rejected call cannot be reported through a
 * sentinel. The error slot is the only channel — it is written here so a host
 * that steps with a NaN / non-positive / too-large `dt` can tell that nothing
 * happened instead of silently losing a frame.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
void world_step(struct WorldHandle *world, double delta_seconds);

/**
 * Writes the latest Rapier stage timings in milliseconds:
 * update, broad phase, narrow phase, island construction, solver, CCD, total.
 * Returns the number of values written (7), or 0 on invalid arguments.
 * Timings are zero without the `profiler` feature. Event and hook callback
 * costs are included in their calling stages, not reported independently.
 * # Safety
 * `world` must be live and not concurrently stepped; `out_values` must point
 * to at least `capacity` writable `f64` values.
 */
uint32_t world_get_pipeline_timings(const struct WorldHandle *world,
                                    double *out_values,
                                    uint32_t capacity);

/**
 * Invalidates the cached body spatial bounds after an in-place collider shape
 * or local-pose change. The next region query rebuilds bounds lazily.
 */
struct Bool world_invalidate_region_index(struct WorldHandle *world);

/**
 * Automatic floating-origin recentering.
 *
 * Re-anchors the world around `pivot`'s current position once it has drifted
 * more than `threshold` metres from the world origin. This is the fix for the
 * precision loss described in  §2: at large coordinates a 1 cm detail
 * falls below the `f64` ulp, and no amount of compensated arithmetic can
 * recover it — the pose has to be stored relative to a nearby origin.
 *
 * Returns 1 when a recenter happened, writing the applied offset to
 * `out_offset` (3 adjacent `f64`); 0 when it did not. A 0 return with the
 * error slot populated (see `last_error_code`) means the request was rejected:
 * invalid threshold, dead pivot handle, or a world containing soft bodies /
 * fluids / granular bodies / an active recording.
 *
 * # Safety
 * `world` must be null or a pointer from `world_create`; `out_offset` must be
 * null or point to 3 writable `f64`.
 */
uint8_t world_auto_recenter(struct WorldHandle *world,
                            uint64_t pivot,
                            double threshold,
                            struct Vec3 *out_offset);

/**
 * Enables or suspends dynamic bodies inside a spherical spatial region.
 * Suspended bodies are put to sleep and excluded from active islands until
 * they are re-enabled. Returns the number of affected bodies.
 */
uint32_t world_set_region_active(struct WorldHandle *world,
                                 struct Vec3 center,
                                 double radius,
                                 struct Bool active);

struct Bool world_set_region_step_interval(struct WorldHandle *world,
                                           struct Vec3 center,
                                           double radius,
                                           uint32_t interval);

uint32_t world_wake_region(struct WorldHandle *world, struct Vec3 center, double radius);

struct Bool world_set_region_priority(struct WorldHandle *world,
                                      struct Vec3 center,
                                      double radius,
                                      int32_t priority);

uint32_t world_get_region_body_count(const struct WorldHandle *world,
                                     struct Vec3 center,
                                     double radius);

/**
 * Assigns a rigid body to a simulation domain (domain 0 = none/default; the call removes it from the current domain and re-activates it).
 * Membership takes effect on the switch: if the target domain is inactive, the body freezes at once.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool rigid_body_set_simulation_domain(struct WorldHandle *world,
                                             RigidBodyHandleRaw handle,
                                             uint32_t domain);

/**
 * Sets a domain's active state. Returns how many bodies actually flipped state.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
uint32_t world_set_domain_active(struct WorldHandle *world, uint32_t domain, struct Bool active);

/**
 * Member count of a domain (frozen members included). Returns -1 for an unknown domain.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`.
 */
int32_t world_domain_body_count(const struct WorldHandle *world, uint32_t domain);

/**
 * Set integration parameters (dt, solver iterations, CCD substeps).
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
struct Bool world_set_integration_parameters(struct WorldHandle *world,
                                             double dt,
                                             uint32_t solver_iterations,
                                             uint32_t ccd_substeps);

/**
 * Read integration parameters into `out_values` (dt, iterations, CCD substeps).
 *
 * See also `world_apply_runtime_settings` for body/collider feature switches.
 *
 * # Safety
 * `world` must be a valid world pointer (or null); `out_values` must point to
 * writable memory for at least `capacity` f64 values.
 */
uint32_t world_get_integration_parameters(const struct WorldHandle *world,
                                          double *out_values,
                                          uint32_t capacity);

/**
 * Enable or disable fixed-timestep stepping, and set the substep length.
 *
 * With `fixed_dt == 0.0` (the default) the world runs the published
 * variable-step behaviour: `world_step(dt)` advances exactly `dt`, one frame
 * per call, and the accumulator is reset to zero. With `fixed_dt` in
 * `(0, MAX_STEP_SECONDS]` every `world_step(dt)` banks the host frame time and
 * advances the world in exact `fixed_dt` substeps, so a frame hitch changes
 * the substep count instead of the step length — two `world_step(0.016)`
 * calls then run the very same frames as one `world_step(0.032)` call. The
 * leftover that fills no whole substep stays banked for the next call.
 *
 * The substep count is clamped by [`world_set_max_substeps`]. The time the
 * clamp refuses is dropped: it is removed from the accumulator and counted by
 * [`world_get_dropped_fixed_steps`] instead of stalling the caller, so a frame
 * hitch does not leave a catch-up backlog behind. Dropping is not an error, so
 * the error slot is untouched. Only the fraction of a substep that was not
 * simulated is carried into the next call.
 *
 * Switching the value resets the accumulator, so no time banked under the
 * previous rate leaks into the new one.
 *
 * # Safety
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool world_set_fixed_step(struct WorldHandle *world, double fixed_dt);

/**
 * The active fixed substep length, or `0.0` while fixed stepping is off.
 * See [`world_set_fixed_step`].
 *
 * # Safety
 * `world` must be a live pointer returned by `world_create`, or null.
 */
double world_get_fixed_step(const struct WorldHandle *world);

/**
 * Set the catch-up clamp: the most fixed substeps one `world_step` call may
 * run. Valid range is `1..=MAX_SUBSTEPS_LIMIT`; anything else is rejected with
 * `ERR_INVALID_ARGUMENT`.
 *
 * The clamp only matters while fixed stepping is on: a host that hands the
 * world more time than the clamp covers (a long stall, a backgrounded tab)
 * loses the excess as dropped substeps rather than freezing the caller in a
 * catch-up loop. The excess time is removed from the accumulator, so the drop
 * is permanent: the simulation falls behind real time by exactly the dropped
 * steps and the next call starts from a clean state. Only the clamp is
 * bounded — the accumulator always holds less than one substep.
 *
 * # Safety
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool world_set_max_substeps(struct WorldHandle *world, uint32_t max_substeps);

/**
 * The current catch-up clamp. See [`world_set_max_substeps`].
 *
 * # Safety
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint32_t world_get_max_substeps(const struct WorldHandle *world);

/**
 * Total fixed substeps the catch-up clamp has discarded, in the arena
 * rejected-command style: a saturated counter, never an error.
 *
 * Every dropped substep is counted exactly once: the time is removed from the
 * accumulator, so it cannot be dropped (and counted) again on a later call. A
 * growing count is the signal to shrink the fixed `dt`, raise the clamp, or
 * stop handing the world more time per call than it can simulate — the
 * simulation is falling behind real time, and this is the only place that
 * says so (`world_step` returns `()`).
 *
 * # Safety
 * `world` must be a live pointer returned by `world_create`, or null.
 */
uint64_t world_get_dropped_fixed_steps(const struct WorldHandle *world);

/**
 * Set the world gravity vector.  Non-finite input is ignored.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create` and not yet destroyed.
 */
void world_set_gravity(struct WorldHandle *world, struct Vec3 gravity);

/**
 * Get the world gravity vector.
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
struct Vec3 world_get_gravity(const struct WorldHandle *world);

/**
 * Number of rigid bodies in the world (-1 on null world).
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
int32_t world_get_rigid_body_set_size(const struct WorldHandle *world);

/**
 * Number of colliders in the world (-1 on null world).
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
int32_t world_get_collider_set_size(const struct WorldHandle *world);

/**
 * Set contact solver parameters used by Rapier's contact pipeline.
 */
struct Bool world_set_contact_parameters(struct WorldHandle *world, uint32_t internal_pgs);

/**
 * Apply the original rapier 0.22 contact style onto the fork: both dynamic and
 * static contacts share one natural frequency/damping ratio, warm-starts joints,
 * and uses the legacy normalized error/prediction distances.
 */
struct Bool world_set_legacy_contact_style(struct WorldHandle *world,
                                           double natural_frequency,
                                           double damping_ratio,
                                           struct Bool warmstart_joints,
                                           double allowed_linear_error,
                                           double prediction_distance);

/**
 * Write the world gravity into `out_gravity`.
 *
 * # Safety
 * `out_gravity` must point to a writable `Vec3` (or be null); `world` must be
 * a valid world pointer (or null).
 */
void world_get_gravity_out(const struct WorldHandle *world, struct Vec3 *out_gravity);

/**
 * Count of dynamic bodies (for sizing a `world_dynamic_body_snapshot` call).
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
uint32_t world_dynamic_body_snapshot_count(const struct WorldHandle *world);

/**
 * Snapshot dynamic body handles + poses (7 f64 per body: pos3 + quat4).
 *
 * # Safety
 * `world` must be a valid world pointer (or null); `out_handles` must point to
 * writable memory for `capacity` handles and `out_values` for `capacity * 7`
 * f64 values.
 */
uint32_t world_dynamic_body_snapshot(const struct WorldHandle *world,
                                     RigidBodyHandleRaw *out_handles,
                                     double *out_values,
                                     uint32_t capacity);

/**
 * Count of all bodies (for sizing a `world_body_snapshot` call).
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
uint32_t world_body_snapshot_count(const struct WorldHandle *world);

/**
 * Snapshot all body handles + poses + velocities (13 f64 per body:
 * pos3 + quat4 + linvel3 + angvel3).
 *
 * # Safety
 * `world` must be a valid world pointer (or null); `out_handles` must point to
 * writable memory for `capacity` handles and `out_values` for `capacity * 13`
 * f64 values.
 */
uint32_t world_body_snapshot(const struct WorldHandle *world,
                             RigidBodyHandleRaw *out_handles,
                             double *out_values,
                             uint32_t capacity);

/**
 * Batch-update body poses (7 f64 per body: pos3 + quat4).  Returns the number
 * of bodies actually updated.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`; `handles` and
 * `values` must point to readable arrays of `count` handles and `count * 7`
 * f64 values respectively.
 */
uint32_t world_update_body_poses(struct WorldHandle *world,
                                 const RigidBodyHandleRaw *handles,
                                 const double *values,
                                 uint32_t count,
                                 struct Bool wake_up);

/**
 * Parallel variant of [`world_update_body_poses`] that fans the writes out over
 * the shared rayon pool instead of applying them one by one.
 *
 * Input, validation, skip rules and return value are identical to
 * [`world_update_body_poses`]: 7 f64 per body (`pos3 + quat4`), entries whose
 * handle does not resolve or whose record holds a non-finite lane are skipped,
 * duplicate handles are counted once per entry with the last valid entry
 * winning, and the return value is the number of entries actually applied.
 *
 * This entry deliberately takes **no lock of its own** (no per-body mutex, no
 * lock around the body set): after the world gate it performs a serial
 * validation/journal pass and then writes through disjoint body-arena shards on
 * rayon worker threads. The caller must therefore **own the world** for the
 * whole call and must not run it concurrently with `world_step` or any other
 * mutation — nothing inside the call serialises those writers against the
 * fan-out. It exists for host-side pose streaming of many bodies per frame; the
 * locked, strictly serial [`world_update_body_poses`] remains the default and
 * the safe one.
 *
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create`; `handles` and
 * `values` must point to readable arrays of `count` handles and `count * 7`
 * f64 values respectively. The caller must not step or otherwise mutate the
 * world concurrently with this call.
 */
uint32_t world_update_body_poses_behind(struct WorldHandle *world,
                                        const RigidBodyHandleRaw *handles,
                                        const double *values,
                                        uint32_t count,
                                        struct Bool wake_up);

/**
 * Batch-update body velocities (6 f64 per body: linvel3 + angvel3).  Returns
 * the number of bodies actually updated.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`; `handles` and
 * `values` must point to readable arrays of `count` handles and `count * 6`
 * f64 values respectively.
 */
uint32_t world_update_body_velocities(struct WorldHandle *world,
                                      const RigidBodyHandleRaw *handles,
                                      const double *values,
                                      uint32_t count,
                                      struct Bool wake_up);

/**
 * Number of force laws registered in the world's ForceRegistry.
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
uint32_t world_get_force_registry_count(const struct WorldHandle *world);

/**
 * Get count of registered force laws of a specific type.
 * `law_type` is the numeric discriminant of `ForceLawType`.
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
uint32_t world_get_force_registry_typed_count(const struct WorldHandle *world, uint32_t law_type);

/**
 * Apply one force-at-point per request to many bodies in a single call.
 *
 * The semantics of each entry mirror
 * [`rigid_body_add_force_at_point`](crate::rapier::rigid_body::rigid_body_add_force_at_point):
 * the linear contribution is `force`, the torque contribution is
 * `(point - body.world_com) x force`.
 *
 * Entries are skipped individually, never failing the whole call: a non-finite
 * `point` or `force`, or a `handle` that does not resolve to a body this world
 * minted, is dropped and the remaining entries are still applied. The return
 * value is the number of entries that reached a body.
 *
 * A null `requests`, `count == 0`, or a `count` above `MAX_BATCH_REQUESTS` is
 * rejected with `ERR_CAPACITY` and returns 0, the same cap the other batch
 * entries use. When no entry was applicable the error slot reports
 * `ERR_NOT_FOUND`; otherwise it is cleared.
 *
 * Like the other `rigid_body_add_*` entries this takes the world gate and must
 * be called from the thread that owns the world, outside `world_step`.
 *
 * # Safety
 * `world` must be a live pointer returned by `world_create`; `requests` must
 * point to at least `count` readable [`ForceAtPointRequest`] values.
 */
uint32_t world_batch_add_forces_at_points(struct WorldHandle *world,
                                          const struct ForceAtPointRequest *requests,
                                          uint32_t count,
                                          struct Bool wake_up);

/**
 * Enable or disable clearing every dynamic body's accumulated user force
 * (`add_force` / `add_force_at_point`) at the **end** of each `world_step`,
 * after the step has integrated it into velocity.
 *
 * Default is `true`, which reproduces the historical behaviour: a force applied
 * between two steps acts for exactly one step and is cleared on the way out.
 * Setting it to `false` turns what the host used to get as a one-shot force
 * into a **persistent** one: it keeps acting on every later step until the
 * host resets it with `rigid_body_reset_force`, or a force law overwrites it.
 *
 * Force defaults to cleared while torque defaults to *not* cleared because the
 * two reset entries have always differed: `world_step` has always dropped the
 * accumulated user force after integrating it, whereas nothing clears a user
 * torque implicitly, so a torque survives until `rigid_body_reset_torque` is
 * called. The asymmetry is preserved so that existing hosts see no behaviour
 * change; flip either flag to get the other semantics.
 *
 * # Safety
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool world_set_clear_user_force_after_step(struct WorldHandle *world, struct Bool enabled);

/**
 * Whether `world_step` clears the accumulated user force after stepping.
 * See [`world_set_clear_user_force_after_step`].
 *
 * # Safety
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool world_get_clear_user_force_after_step(const struct WorldHandle *world);

/**
 * Enable or disable clearing every dynamic body's accumulated user torque
 * (`add_torque`) at the **end** of each `world_step`, after the step has
 * integrated it into angular velocity.
 *
 * Default is `false`, which reproduces the historical behaviour: a user torque
 * is only cleared by the explicit `rigid_body_reset_torque` entry, so it keeps
 * acting across steps. Set it to `true` to make a torque one-shot, matching how
 * [`world_set_clear_user_force_after_step`] already treats forces (see that
 * entry for why the two defaults differ).
 *
 * # Safety
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool world_set_clear_user_torque_after_step(struct WorldHandle *world, struct Bool enabled);

/**
 * Whether `world_step` clears the accumulated user torque after stepping.
 * See [`world_set_clear_user_torque_after_step`].
 *
 * # Safety
 * `world` must be a live pointer returned by `world_create`, or null.
 */
struct Bool world_get_clear_user_torque_after_step(const struct WorldHandle *world);

/**
 * Allocate the world's two native bridge regions (`read` and `write`).
 *
 * The regions are zeroed, 64-byte aligned and owned by the world. Native data
 * is written into `read`; `write` is reserved for the Java command queue.
 *
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create`.
 */
struct Bool world_double_buffer_create(struct WorldHandle *world, uint64_t ring_bytes);

/**
 * Refresh the read region with one frame of world data and return its base
 * address, or 0 on failure. The returned pointer starts with the 128-byte
 * read header; all section offsets in the header are relative to it.
 *
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create`.
 */
uint64_t world_double_buffer_refresh_read(struct WorldHandle *world);

/**
 * Address of the writable command region.
 *
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` (or null).
 */
uint64_t world_double_buffer_write_address(const struct WorldHandle *world);

/**
 * Address of the command write-out region: one `u64` result per slot.
 *
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` (or null).
 */
uint64_t world_double_buffer_write_out_address(const struct WorldHandle *world);

/**
 * Bytes per command write-out slot.
 */
uint32_t world_command_write_out_slot_size(void);

/**
 * Bytes of the command write-out region.
 */
uint32_t world_command_write_out_bytes(void);

/**
 * Bytes per command slot.
 */
uint32_t world_command_slot_size(void);

/**
 * Maximum number of command slots in the write ring.
 */
uint32_t world_command_capacity(void);

/**
 * Bytes required by the command ring in the write region.
 */
uint32_t world_command_ring_bytes(void);

/**
 * Read `[tail, head)` command slots serially.
 *
 * The Java producer owns `head`/`tail`. This function only reads and parses
 * slots; it returns the number read. The write region must be at least
 * [`MPS_COMMAND_RING_BYTES`] bytes, which means `world_double_buffer_create`
 * must receive a large enough `ring_bytes`.
 *
 * The world gate is held only while the region addresses are fetched:
 * `apply_command` dispatches to the public entries, which take the gate
 * themselves.
 *
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create`.
 */
uint32_t world_read_commands(struct WorldHandle *world, uint32_t count);

/**
 * Create a shared-memory physics arena.
 *
 * Returns the arena pointer as a u64 (suitable for `MemorySegment.ofAddress` in Java).
 * The arena persists for the lifetime of the world.
 *
 * At most one arena may exist per world. Calling this again while an arena
 * is still live fails with `ERR_INVALID_ARGUMENT` and leaves the existing
 * arena untouched — call `world_destroy_shared_arena` first to recreate one.
 *
 * WARNING (Java side): before calling `world_destroy_shared_arena`, the
 * `MemorySegment` mapping the arena must be released/unmapped; destroying
 * the arena frees the underlying memory, and any still-mapped Java segment
 * would become a use-after-free. The same holds for a
 * `worldGetArenaDirectByteBuffer` result. A later
 * `world_create_shared_arena` is a **new allocation**: fetch
 * [`world_shared_arena_descriptor`] again and rebuild every mapping instead of
 * reusing the old buffer, even if the address looks unchanged.
 *
 * `max_bodies` — max concurrent bodies to mirror
 * `max_events` — max pending collision/contact events
 * `max_commands` — max pending commands (force/set pose etc.)
 * `out_address` — receives the arena base address
 * `out_size` — receives the total arena size in bytes (for Java MemorySegment mapping)
 *
 * Without the `arena` feature this returns `Bool::FALSE`, sets
 * `ERR_UNSUPPORTED` and leaves both out-parameters untouched: the library has
 * no arena implementation, so there is no address and no size to report.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create`; `out_address`
 * and `out_size` may be null, otherwise each must point to a writable u64.
 */
struct Bool world_create_shared_arena(struct WorldHandle *world,
                                      uint32_t max_bodies,
                                      uint32_t max_colliders,
                                      uint32_t max_events,
                                      uint32_t max_commands,
                                      uint64_t *out_address,
                                      uint64_t *out_size);

/**
 * Destroy the shared arena (if any).
 *
 * Every mapping of the arena dies with this call: release the
 * `MemorySegment` / `ByteBuffer` **before** calling it, and fetch a fresh
 * [`world_shared_arena_descriptor`] after the next
 * [`world_create_shared_arena`]. The descriptor's epoch is what lets a host
 * recognize that a cached mapping belongs to the destroyed allocation.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create` (or null).  Any
 * Java `MemorySegment` mapping the arena must be released before this call.
 *
 * Without the `arena` feature there is nothing to destroy and the entry is a
 * no-op that reports `ERR_UNSUPPORTED` — a `void` entry cannot answer
 * otherwise, and the error slot is what keeps the refusal visible.
 */
void world_destroy_shared_arena(struct WorldHandle *world);

/**
 * Get the arena address (returns 0 if no arena).
 *
 * Returns `0` without the `arena` feature too: "no arena here" is already a
 * documented answer of this entry, and the reason is available from
 * [`arena_compiled`] and from `world_create_shared_arena`'s refusal.
 *
 * **Do not pair this with [`world_get_shared_arena_size`] to map the arena.**
 * The two calls are two separate gate acquisitions, so a host on one thread can
 * observe the address of a newly created arena with the size of the one that
 * was just destroyed. Use [`world_shared_arena_descriptor`] for the mapping
 * step; these single-word getters stay for diagnostics and for hosts that
 * already hold a mapping they know is current.
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
uint64_t world_get_shared_arena_address(const struct WorldHandle *world);

/**
 * Number of collision / contact-force events the shared arena dropped because
 * the event ring was full.
 *
 * A full ring is reported here instead of through the error slot: world_step
 * still succeeds, and the host decides whether to grow the ring. The counter
 * is monotonic for the lifetime of the arena and resets when the arena is
 * recreated.
 *
 * `0` without the `arena` feature: no ring exists to drop anything.
 *
 * # Safety
 * world must be a valid world pointer (or null); null yields 0.
 */
uint32_t world_get_shared_arena_dropped(const struct WorldHandle *world);

/**
 * Number of shared-arena commands the drain rejected since the arena was
 * created.
 *
 * A command is rejected when the host declared the wrong command-protocol
 * version, named a `cmd_type` this build does not know, targeted a body index
 * that is not live, passed a non-finite argument, sent a quaternion that is not
 * unit-length, or asked for a negative damping.  The first rejection of a step
 * is also what `last_error_*` reports; this counter covers the rest and is not
 * cleared by a later successful step.
 *
 * `0` without the `arena` feature: no command ring exists, so nothing can be
 * rejected.
 *
 * # Safety
 * world must be a valid world pointer (or null); null yields 0.
 */
uint32_t world_get_shared_arena_rejected_commands(const struct WorldHandle *world);

/**
 * Get the arena size (returns 0 if no arena).
 *
 * Returns `0` without the `arena` feature as well (see
 * [`world_get_shared_arena_address`]).
 *
 * Like [`world_get_shared_arena_address`], this is a single-word read: it is
 * **not** safe to combine the two for a mapping. Ask
 * [`world_shared_arena_descriptor`] for address, size and epoch in one
 * snapshot.
 *
 * # Safety
 * `world` must be a valid world pointer (or null).
 */
uint64_t world_get_shared_arena_size(const struct WorldHandle *world);

/**
 * One atomic snapshot of the shared arena: `[address, size, epoch]`.
 *
 * This is the entry a host must use whenever it is about to **map** the arena
 * (a `java.nio.ByteBuffer`, an FFM `MemorySegment`, a raw pointer). The two
 * getters [`world_get_shared_arena_address`] and [`world_get_shared_arena_size`]
 * each take the world gate, but they take it *twice*: another thread can run
 * `world_destroy_shared_arena` + `world_create_shared_arena` between them, and
 * the host then maps the new address with the old size. This entry reads all
 * three words while holding one shared gate, so address and size always
 * describe the same allocation, and the host never has to reason about the
 * interleaving.
 *
 * `out` receives, in this order:
 *
 * ```text
 * out[0] = base address of segment 0 (0 never happens on success)
 * out[1] = total logical size in bytes
 * out[2] = publication epoch of this allocation
 * ```
 *
 * The epoch is `0` on a freshly created arena and increments by one per
 * `world_step` publication, so it strictly increases while the arena lives and
 * **starts over** when the arena is destroyed and recreated (see the
 * `shared_arena` module docs). A host that keeps a cached mapping compares the
 * epoch it last accepted with this one: a smaller value — or a different
 * address/size — means the mapping belongs to a previous allocation and must be
 * released and rebuilt. The epoch is not a frame counter; `frame_generation` in
 * the arena header is what a host re-reads around the slots of one frame.
 *
 * Returns `3` when the three values were written. On failure it returns `0` and
 * writes nothing:
 *
 * - `ERR_NULL_POINTER` — `world` is null (or not a live world) or `out` is null;
 * - `ERR_CAPACITY` — `capacity < 3`;
 * - `ERR_NOT_FOUND` — the world has no live arena (destroy it first, or create
 *   one with [`world_create_shared_arena`]);
 * - `ERR_UNSUPPORTED` — the library was built without the `arena` feature.
 *
 * A call that succeeds clears the error slot, like every other successful
 * out-parameter entry.
 *
 * # Safety
 * `world` must be a valid world pointer (or null); `out` must point to at least
 * `capacity` writable `u64` values (or be null, which is refused).
 */
uint32_t world_shared_arena_descriptor(const struct WorldHandle *world,
                                       uint64_t *out,
                                       uint32_t capacity);

/**
 * Number of physical segments the shared arena is split into (0 without an
 * arena).
 *
 * `1` for every arena that fits in one host mapping, which is every
 * configuration that was legal before segmentation existed: such a host keeps
 * mapping `world_get_shared_arena_address` + `world_get_shared_arena_size` as
 * one buffer. A larger arena raises header `flags` bit
 * `MPS_CORE_ARENA_FLAG_SEGMENTED` and the host maps segment `0..count` through
 * the `world_get_shared_arena_segment_*` accessors.
 *
 * `0` without the `arena` feature: no arena, so no segments. A host that
 * loops `0..count` therefore does nothing instead of mapping garbage.
 *
 * # Safety
 * `world` must be a valid world pointer (or null); null yields 0.
 */
uint32_t world_get_shared_arena_segment_count(const struct WorldHandle *world);

/**
 * Address of arena segment `index` (0 when there is no arena, or the index is
 * out of range).
 *
 * `0` without the `arena` feature, for the same reason: there is no segment
 * to address.
 *
 * # Safety
 * `world` must be a valid world pointer (or null); null yields 0.
 */
uint64_t world_get_shared_arena_segment_address(const struct WorldHandle *world, uint32_t index);

/**
 * Size in bytes of arena segment `index` (0 when there is no arena, or the
 * index is out of range). Never exceeds
 * `MPS_CORE_ARENA_SEGMENT_BYTES`, so it always fits a `ByteBuffer.capacity()`.
 *
 * `0` without the `arena` feature.
 *
 * # Safety
 * `world` must be a valid world pointer (or null); null yields 0.
 */
uint64_t world_get_shared_arena_segment_size(const struct WorldHandle *world, uint32_t index);

/**
 * Logical arena offset segment `index` starts at (0 when out of range).
 *
 * With the per-segment `size`, this lets a host resolve any logical offset
 * (a body slot, a command slot, a ring position) to its segment without
 * hard-coding the layout: the offsets and strides in the header stay
 * authoritative.
 *
 * `0` without the `arena` feature.
 *
 * # Safety
 * `world` must be a valid world pointer (or null); null yields 0.
 */
uint64_t world_get_shared_arena_segment_logical_start(const struct WorldHandle *world,
                                                      uint32_t index);

/**
 * First body slot (arena index) held by segment `index`, or `u32::MAX` when
 * the segment holds no body slot.
 *
 * `0` without the `arena` feature — not `u32::MAX`, which this entry reserves
 * for "segment holds no body slot": a stripped build reports `0` here and
 * `0` from `world_get_shared_arena_segment_count`, so a host that only asks
 * after seeing a non-zero count never reads this answer.
 *
 * # Safety
 * `world` must be a valid world pointer (or null); null yields `u32::MAX`.
 */
uint32_t world_get_shared_arena_segment_body_base(const struct WorldHandle *world, uint32_t index);

/**
 * Number of body slots segment `index` holds (0 when it holds none).
 *
 * This is the per-segment body capacity: a host that maps segments instead of
 * the whole arena reads body `i` from the segment whose
 * `[body_base, body_base + body_capacity)` range contains `i`.
 *
 * `0` without the `arena` feature: the library publishes no body slots.
 *
 * # Safety
 * `world` must be a valid world pointer (or null); null yields 0.
 */
uint32_t world_get_shared_arena_segment_body_capacity(const struct WorldHandle *world,
                                                      uint32_t index);

/**
 * First body whose handle-map entry segment `index` holds (`u32::MAX` when it
 * holds none, or when the handle map is disabled).
 *
 * `0` without the `arena` feature, like
 * [`world_get_shared_arena_segment_body_base`].
 *
 * # Safety
 * `world` must be a valid world pointer (or null); null yields `u32::MAX`.
 */
uint32_t world_get_shared_arena_segment_handle_base(const struct WorldHandle *world,
                                                    uint32_t index);

/**
 * Number of handle-map entries segment `index` holds (0 when none).
 *
 * `0` without the `arena` feature.
 *
 * # Safety
 * `world` must be a valid world pointer (or null); null yields 0.
 */
uint32_t world_get_shared_arena_segment_handle_capacity(const struct WorldHandle *world,
                                                        uint32_t index);

/**
 * Reset the event ring (Java calls this after draining events).
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create` (or null) and not
 * yet destroyed.
 *
 * Without the `arena` feature this is a no-op that reports `ERR_UNSUPPORTED`:
 * there is no event ring to reset.
 */
void world_reset_shared_arena_events(struct WorldHandle *world);

/**
 * Enable or disable relative force for a rigid body.
 * When enabled, forces applied via `rigid_body_add_force_at_local_point`
 * will be applied at the local attachment point instead of world coordinates.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create` (or null).
 */
struct Bool world_set_relative_force_enabled(struct WorldHandle *world,
                                             RigidBodyHandleRaw handle,
                                             struct Bool enabled,
                                             struct Vec3 local_point);

/**
 * Check if relative force is enabled for a rigid body.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create` (or null).
 */
struct Bool world_get_relative_force_enabled(const struct WorldHandle *world,
                                             RigidBodyHandleRaw handle);

/**
 * Get the local attachment point for relative force.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create` (or null).
 */
struct Vec3 world_get_relative_force_local_point(const struct WorldHandle *world,
                                                 RigidBodyHandleRaw handle);

/**
 * Set the local attachment point for relative force.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create` (or null).
 */
struct Bool world_set_relative_force_local_point(struct WorldHandle *world,
                                                 RigidBodyHandleRaw handle,
                                                 struct Vec3 local_point);

/**
 * Remove relative force configuration for a rigid body.
 *
 * # Safety
 * `world` must be a valid pointer returned by `world_create` (or null).
 */
struct Bool world_remove_relative_force(struct WorldHandle *world, RigidBodyHandleRaw handle);

/**
 * Enable or disable collision detection between two specific colliders, regardless
 * of their collision groups, solver hooks, or whether they are connected by a joint.
 *
 * This surfaces the per-pair collision filtering exposed by Rapier's `World`
 * (`set_collision_enabled`). Unlike collision groups, the two colliders need not
 * belong to the same body or be jointed; any pair can be disabled. Disabling a
 * pair that was previously disabled (or enabling a pair that was never disabled)
 * is a no-op. The setting persists across `world_step` calls: a disabled pair's
 * existing contact manifolds are cleared on the next step.
 *
 * # Safety
 *
 * `world` must be a valid pointer returned by `world_create` (or null). `collider1`
 * and `collider2` must be valid `ColliderHandleRaw` values returned at insert time.
 */
void world_set_collision_enabled(struct WorldHandle *world,
                                 ColliderHandleRaw collider1,
                                 ColliderHandleRaw collider2,
                                 struct Bool enabled);

#ifdef __cplusplus
}  // extern "C"
#endif  // __cplusplus

#endif  /* RIGID_BODY_H */
