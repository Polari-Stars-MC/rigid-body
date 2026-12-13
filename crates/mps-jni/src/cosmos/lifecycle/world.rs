//! `cosmos` / `lifecycle` / `world`: 27 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::cosmos::support::*;
use crate::prelude::*;

jni_space!(void cosmosWorldDestroy(long world) {
    // The C entry unregisters before freeing, so a second destroy is not a double-free.
    mps_cosmos::ffi::cosmos_world_destroy(cw(world));
});

// Register a celestial gravity source. See `cosmosWorldSetCentralBody` for `celestial_id`;
// `max_sh_degree` caps the highest order of the spherical-harmonic expansion (bounded by `body.max_degree`).
// Returns the index of the source registered in the world (>=0 success; -1 bad argument).
jni_space!(int cosmosWorldAddCelestial(long world, int celestial_id, int max_sh_degree) {
    let Some(w) = world_mut(world) else { return -1; };
    let Some(body) = celestial_by_id(celestial_id) else { return -1; };
    let src = CelestialSource::new(body, u32_from_jint(max_sh_degree));
    w.add_celestial(src) as jint
});

// Register a natural-satellite (moon) gravity source, looked up by index in
// `mps-formula`'s MOON table (0 = the Moon). Returns the source index (>=0) or -1.
jni_space!(int cosmosWorldAddMoon(long world, int moon_index) {
    mps_cosmos::ffi::cosmos_world_add_moon(cw(world), moon_index) as jint
});

// Register an already inserted rigid body as an n-body mutual-gravity point-mass source (given mass in kg).
jni_space!(boolean cosmosWorldAddNBody(long world, long body, double mass) {
    let Some(w) = world_mut(world) else { return Bool::FALSE.0 as jbyte; };
    w.add_n_body(unpack_handle(body), mass);
    Bool::TRUE.0 as jbyte
});

// Register a reflecting body (planet/star): `body` is the packed rigid-body handle, `radius` in metres.
jni_space!(boolean cosmosWorldRadioAddReflector(long world, long body, double radius) {
    mps_cosmos::ffi::cosmos_world_radio_add_reflector(
        cw(world),
        body as u64,
        radius,
    ) as jbyte
});

// Remove a reflecting body.
jni_space!(void cosmosWorldRadioRemoveReflector(long world, long body) {
    mps_cosmos::ffi::cosmos_world_radio_remove_reflector(
        cw(world),
        body as u64,
    );
});

// Unregister a single transceiver node. `nodeId` follows the same encoding as the `id` slot of
// `cosmosWorldRadioSubmitNodes`: **the u64 id bit pattern** (`Double.longBitsToDouble` on the Java side), which
// is what the C entry decodes with `to_bits()` (`cosmos_world_radio_unregister_node`). Passing a numeric
// `nodeId as f64` instead would hand the C side the bits of the *number*, so it would unregister an id nobody
// ever registered.
// The C ABI returns `void` while the Java side declares `boolean`, so this always returns 1 meaning "handled".
jni_space!(boolean cosmosWorldRadioRemoveNode(long world, long nodeId) {
    mps_cosmos::ffi::cosmos_world_radio_unregister_node(
        cw(world),
        f64::from_bits(nodeId as u64),
    );
    1
});

// =========================================================================
// Cosmos reference-frame graph / frame scopes
//
// Multi-scale coexistence: every body lives in a reference frame and the authoritative coordinates are the **small in-frame coordinates**;
// `translation` is only a cached view in the root frame. Frame ids are `u32` (starting at 1, 0 = failure).
// Status codes are the `COSMOS_FRAME_*` of `mps_cosmos::ffi` (0 = success).
// =========================================================================
// Create a root frame and return its frame id (>= 1; 0 = failure).
jni_space!(int cosmosFrameAddRoot(long world) {
    mps_cosmos::ffi::cosmos_frame_add_root(cw(world)) as jint
});

// Create a child frame under parent, with the origin offset (dx,dy,dz) metres from the parent frame; returns the child frame id.
jni_space!(int cosmosFrameAddChild(long world, int parent, double dx, double dy, double dz) {
    mps_cosmos::ffi::cosmos_frame_add_child(
        cw(world), parent as u32, dx, dy, dz,
    ) as jint
});

// Create a **satellite** frame under a **planet** frame (the finest level of the standard
// chain). `parent` is a frame id in the same 1-based encoding `cosmosFrameAddChild` returns,
// widened to `long` here to match `cosmos_frame_add_satellite`'s `u64` handle.
//
// Returns the new frame id (`>= 1`), or `0` on failure with the reason in `abiLastErrorCode`:
// 1009 (`COSMOS_FRAME_LEVEL_OUT_OF_ORDER`) when the parent is not a planet frame, 1001 when
// it does not exist, 1007 when the depth budget is spent, 2 for a non-finite offset or a name
// that is not valid UTF-8, 4 for an over-long name, 1 for a null world.
//
// The C entry reports success as `1` plus a `uint64_t *out`; this wrapper composes the two so
// the Java side gets the id directly, the shape every other `cosmosFrameAdd*` already has.
// A Java `null` name means "unnamed", the same as `name_len == 0` on the C side, so it takes
// the C null pointer; that path deliberately does not touch the JVM, which is what lets the
// JNI mirror test drive it with a dangling `JNIEnv`.
jni_e_c!(int cosmosFrameAddSatellite(env _env, class _class, long world, long parent, String name,
        double ox, double oy, double oz) {
    let mut out: u64 = 0;
    let status = if name.is_null() {
        mps_cosmos::ffi::cosmos_frame_add_satellite(
            cw(world),
            parent as u64,
            std::ptr::null(),
            0,
            ox,
            oy,
            oz,
            &mut out,
        )
    } else {
        let Some(text) = crate::helper::jstring_to_string(_env, name) else {
            er::set_error(er::ERR_INVALID_ARGUMENT, "satellite name is not a valid Java string");
            return er::ERR_INVALID_ARGUMENT as jint;
        };
        mps_cosmos::ffi::cosmos_frame_add_satellite(
            cw(world),
            parent as u64,
            text.as_ptr(),
            text.len() as u32,
            ox,
            oy,
            oz,
            &mut out,
        )
    };
    if status == 0 {
        return 0;
    }
    out as jint
});

// Create a **spinning** frame under parent (planet-fixed frame): angular velocity (wx,wy,wz) rad/s.
// Bodies living in such a frame pick up Coriolis + centrifugal terms.
jni_space!(int cosmosFrameAddChildSpinning(long world, int parent, double dx, double dy, double dz,
        double wx, double wy, double wz) {
    mps_cosmos::ffi::cosmos_frame_add_child_spinning(
        cw(world), parent as u32, dx, dy, dz, wx, wy, wz,
    ) as jint
});

// ── Standard hierarchy ──────────────────────────────────────────────
// Eight levels, ranks 0..=7 (`mps_cosmos::frames::hierarchy::LEVELS`):
// universe 0 -> domain 1 -> galaxy 2 -> sector 3 -> multi-star barycenter 4 -> star 5 -> planet 6 -> satellite 7.
// Create child frames by hierarchy level; returns COSMOS_FRAME_LEVEL_OUT_OF_ORDER when the child level is not strictly deeper.
jni_space!(int cosmosFrameAddChildLeveled(long world, int parent,
        double dx, double dy, double dz, int level) {
    mps_cosmos::ffi::cosmos_frame_add_child_leveled(
        cw(world), parent as u32, dx, dy, dz, level as u32,
    ) as jint
});

// ── Star-domain i64/i128 uniform lattice ────────────────────────────
// The index is `i128` and the ABI/JNI always uses **48 bytes** (3 components × 16 bytes big-endian two's complement):
// the Java side can read it directly with `new BigInteger(byte[16])`, no custom decoding needed.
// The C entry copies `SECTOR_INDEX_BYTES` from the pointer and has no length argument, so a short
// (or long) Java array is rejected here, before the pointer is handed over. Null still returns -1
// with no error slot write, matching the other `jbytearray_to_array` failures in this file.
jni_e_c!(int cosmosFrameAddSector(env _env, class _class, long world, int galaxy, int edge_exp,
        byte_array index_bytes) {
    let Some(bytes) = jbytearray_to_array(&_env, index_bytes) else {
        return -1;
    };
    let expected = mps_cosmos::sector::SECTOR_INDEX_BYTES;
    if !index_len_ok(bytes.len(), expected) {
        er::set_error(
            er::ERR_INVALID_ARGUMENT,
            &format!(
                "sector index must be exactly {expected} bytes, got {}",
                bytes.len()
            ),
        );
        return -1;
    }
    mps_cosmos::ffi::cosmos_frame_add_sector(
        cw(world), galaxy as u32, edge_exp as u32, bytes.as_ptr(),
    ) as jint
});

// ── Universe domain: BigInt lattice + lifecycle ─────────────────────
// The index is `num_bigint::BigInt` (unbounded) and crosses the language boundary as **96 bytes** (3 × 32 bytes big-endian
// two's complement). The Java side reads it directly with `new BigInteger(byte[32])`.
// Same length gate as `cosmosFrameAddSector`: `cosmos_frame_add_domain` copies `DOMAIN_INDEX_BYTES`
// from a bare pointer, so anything other than that exact length is `ERR_INVALID_ARGUMENT` / -1.
jni_e_c!(int cosmosFrameAddDomain(env _env, class _class, long world, int universe,
        int edge_exp, byte_array index_bytes) {
    let Some(bytes) = jbytearray_to_array(&_env, index_bytes) else {
        return -1;
    };
    let expected = mps_cosmos::domain::DOMAIN_INDEX_BYTES;
    if !index_len_ok(bytes.len(), expected) {
        er::set_error(
            er::ERR_INVALID_ARGUMENT,
            &format!(
                "domain index must be exactly {expected} bytes, got {}",
                bytes.len()
            ),
        );
        return -1;
    }
    mps_cosmos::ffi::cosmos_frame_add_domain(
        cw(world), universe as u32, edge_exp as u32, bytes.as_ptr(),
    ) as jint
});

jni_space!(int cosmosDomainLoad(long world, int frame) {
    mps_cosmos::ffi::cosmos_domain_load(cw(world), frame as u32) as jint
});

jni_e_c!(int cosmosWorldLoad(env _env, class _class, long world, byte_array path) {
    let Some(bytes) = jbytearray_to_array(&_env, path) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_world_load(
        cw(world), bytes.as_ptr(), bytes.len() as u32,
    ) as jint
});

jni_e_c!(int cosmosDomainRestore(env _env, class _class, long world, int frame, byte_array path) {
    let Some(bytes) = jbytearray_to_array(&_env, path) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_domain_restore(
        cw(world), frame as u32, bytes.as_ptr(), bytes.len() as u32,
    ) as jint
});

// Preset celestial catalogue: nearby stars and exoplanets.
//
// The four entries return **how many were built/registered**; failure returns an `ERR_*` (codes >= 100 cannot be confused with counts,
// since the maximum count is the catalogue length 30 / the planet count 11). The `galaxy` argument of `cosmosWorldBuildNearbyStars`
// being 0 means "there is none, build a Milky Way skeleton yourself".
jni_space!(int cosmosWorldBuildNearbyStars(long world, long galaxy) {
    mps_cosmos::ffi::cosmos_world_build_nearby_stars(
        cw(world),
        galaxy as u64,
    ) as jint
});

jni_space!(int cosmosWorldBuildExoplanets(long world) {
    mps_cosmos::ffi::cosmos_world_build_exoplanets(cw(world)) as jint
});

// Restore from an archive + catch up to the world's present. out_steps / out_gap are optional output buffers (pass 0 to skip writing).
jni_e_c!(int cosmosDomainRestoreCatchUp(env _env, class _class, long world, int frame,
        byte_array path, long out_steps, long out_gap) {
    let Some(bytes) = jbytearray_to_array(&_env, path) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_domain_restore_catch_up(
        cw(world), frame as u32, bytes.as_ptr(), bytes.len() as u32,
        pm::<u32>(out_steps), pm::<i64>(out_gap),
    ) as jint
});

// Detach a rigid body's frame scope. Returns 1 = detached, 0 = it had none.
jni_space!(int cosmosBodyDetachFrame(long world, long body) {
    mps_cosmos::ffi::cosmos_body_detach_frame(cw(world), body as u64) as jint
});

jni_space!(int cosmosFrameAttachSlots() {
    mps_cosmos::ffi::cosmos_frame_attach_slots() as jint
});

// Restore frame scopes from the two slot segments (resume after loading). Returns 0 = success.
// The semantics are "set to the recorded values": existing frames are overwritten (including orientation/angular velocity), missing ones are rebuilt from the topology.
// Restore a frame's universe-domain membership from a bare domain segment (the patch for the v5 shortcut path, see §7).
// Not calling it raises no error -- the replayed world merely loses domain membership; dynamics stay bit-identical.
// **Full path**: decode and apply a whole recording blob (including the domain segment and cross-frame reparenting).
// This is the only entry that gets all the information at once -- the bare-slot path needs three composed calls to be equivalent.
jni_space!(int cosmosWorldRestoreRecording(long world, long blob, int items) {
    // `items` is the slot count of the blob; `0` already reaches the C entry's
    // "too short / corrupt" answer, but the negative case is refused here so the
    // error slot names the argument instead of the blob.
    let Some(items) = count_from_jint(items) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_world_restore_recording(
        cw(world),
        pm::<f64>(blob), items,
    ) as jint
});

jni_space!(int cosmosWorldRestoreFrameDomains(long world, long domains, int items) {
    // `0` domains is a documented no-op ("this world has none"), so it must not be
    // the answer a negative count gets: that would report success for a broken call.
    let Some(items) = count_from_jint(items) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_world_restore_frame_domains(
        cw(world),
        pm::<f64>(domains), items,
    ) as jint
});

jni_space!(int cosmosWorldRestoreFrameSlots(long world, long scopes, int scope_items,
        long attaches, int attach_items) {
    // Either segment alone can be restored (pass `0` for the other), so a negative
    // count is a different thing from the documented "skip this one".
    let (Some(scope_items), Some(attach_items)) =
        (count_from_jint(scope_items), count_from_jint(attach_items))
    else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_world_restore_frame_slots(
        cw(world),
        pm::<f64>(scopes), scope_items,
        pm::<f64>(attaches), attach_items,
    ) as jint
});

// =========================================================================
// Cosmos Shared Arena — zero-JNI physics state read/write
//
// Parallel to mps-core's `world*SharedArena`: it exposes the cosmos world's shared-memory arena
// to Java so it can use a native-order `ByteBuffer` for command-ring writes + zero-copy body-slot
// read-back. It calls `mps_cosmos::ffi::cosmos_world_*` underneath (matching the C ABI of
// `crates/mps-cosmos/include/cosmos.h`). The layout contract lives in the `mps_cosmos::arena` constants
// (HEADER_SIZE / BODY_SLOT_STRIDE / CMD_SLOT_STRIDE / OFF_*).
//
// Handle conventions match the cosmos world: `long world` = `*mut CosmosWorld` (returned by
// `cosmosWorldCreate`). `out_address` / `out_size` are 8-byte native pointers allocated on the Java side with
// `Unsafe.allocateMemory` or `ByteBuffer.allocateDirect`
// and receive the arena base address / total byte size.
// =========================================================================
// Create the shared arena. Passing 0 (null) for `out_address` / `out_size` skips that output.
// Returns 1 = created; 0 = already exists / invalid capacity / world is null (the reason is in
// `abiLastErrorCode`).
jni_space!(boolean cosmosWorldCreateSharedArena(long world, int max_bodies, int max_commands, long out_address, long out_size) {
    mps_cosmos::ffi::cosmos_world_create_shared_arena(
        cw(world),
        checked_u32_from_jint(max_bodies),
        checked_u32_from_jint(max_commands),
        pm::<u64>(out_address),
        pm::<u64>(out_size),
    ) as jbyte
});

// Destroy the shared arena (if any). A null world is a no-op. Before destroying it, Java must have released the
// `ByteBuffer` mapped onto the arena, otherwise this is a use-after-free.
jni_space!(void cosmosWorldDestroySharedArena(long world) {
    mps_cosmos::ffi::cosmos_world_destroy_shared_arena(cw(world));
});
