//! Element counts on the JNI / C ABI boundary.
//!
//! Every entry below receives a bare pointer plus an element count, so an inconsistent
//! pair has nothing to check it against — the callee just walks `count` elements. The
//! only defence is an explicit upper bound evaluated *before* the first read, which is
//! what these tests pin. They also cover the JNI side, where a negative `jint` used to
//! be reinterpreted as ~4.29e9 elements by an `as u32` cast.
//!
//! The second half pins the count/capacity *classification* itself: a bound
//! (`capacity`, `count`, `*_len`, a loop resolution) is refused by
//! `checked_u32_from_jint` / `count_from_jint`, while a tag, mode or dense id keeps
//! the plain cast. The tests below drive the negative case through the real entries:
//! soft-body node counts and grid resolutions, the cosmos recording/export/radio
//! counts (where `0` is a documented no-op and `-1` must not be), the shared-arena
//! sizes, the bulk-snapshot count, the belt sample's `budget`/`capacity` pair and the
//! two event rings.
//!
//! Handle semantics are pinned too: the ABI packs a handle as
//! `((generation << 32) | index) + 1`, so raw `0` is never a minted handle while
//! index 0 is a perfectly good collider (its packed handle is 1). Both the "0 is
//! reported" and the "the first collider is not the failure sentinel" halves are
//! asserted, including the mirror's pose entries, which cannot otherwise tell `0`
//! from "this body exists but was never published".
//!
//! Not covered here: the `byte[]` voxel entries. Their validation needs a real
//! `JNIEnv` (the copy length comes from `GetArrayLength`), which requires a Java
//! fixture; the arithmetic itself is `voxel_len` + `jbytearray_to_array_exact`.
//!
//! Also not covered end to end: `cosmosFrameAddSector` / `cosmosFrameAddDomain`.
//! Those C entries copy a fixed 48 / 96 bytes from a bare pointer and take no
//! length, so only the JNI layer (which sees the Java array length via
//! `jbytearray_to_array`) can reject a short buffer. Driving that path needs a
//! real JVM to build a 1-byte `jbyteArray`; this crate's other JNI tests pass a
//! dangling `JNIEnv` that is never dereferenced, which cannot host one. The
//! predicate those two entries consult before the pointer is handed over is
//! `mps::cosmos::support::index_len_ok`, pinned below. A 1-byte array must
//! return -1 with `ERR_INVALID_ARGUMENT` and must not reach the C read.

use mps_core::rapier::error::{
    ERR_CAPACITY, ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_OK, ERR_UNSUPPORTED, last_error_clear,
    last_error_code, set_error,
};
use mps_core::rapier::ffi::{
    BodyStatus, Bool, FractureMaterial, ShapeDesc, ShapeType, SphParticle, Vec3, WorldHandle,
};
use mps_core::rapier::fluid::{fluid_sph_estimate_density, fluid_sph_estimate_forces};
use mps_core::rapier::fracture_mesh::fracture_mesh_body_create_with_voronoi;
use mps_core::rapier::matmech::material_mechanics_miners_damage;
use mps_core::rapier::world::{world_create, world_destroy};

/// See `jni_null_args::test_env`: the entries ignore `JNIEnv` / `jclass`, and
/// `JNIEnv::from_raw` rejects null, so a dangling pointer stands in for both.
fn test_env() -> ljni::JNIEnv<'static> {
    // SAFETY: the value is only ever passed through to bodies that ignore `_env`.
    unsafe { ljni::JNIEnv::from_raw(std::ptr::NonNull::dangling().as_ptr()).unwrap() }
}

fn v3(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

fn valid_material() -> FractureMaterial {
    FractureMaterial {
        youngs_modulus: 200.0e9,
        poisson_ratio: 0.3,
        fracture_toughness: 50.0e6,
        surface_energy: 10.0,
        density: 7850.0,
    }
}

fn cuboid_shape() -> ShapeDesc {
    ShapeDesc {
        shape_type: ShapeType::Cuboid as u32,
        a: 1.0,
        b: 1.0,
        c: 1.0,
        ..Default::default()
    }
}

#[test]
fn sph_density_rejects_a_count_above_the_particle_limit() {
    let particle = SphParticle::default();
    let mut density = f64::NAN;

    let ok = fluid_sph_estimate_density(v3(0.0, 0.0, 0.0), &particle, u32::MAX, 0.1, &mut density);

    assert_eq!(ok.0, Bool::FALSE.0, "an absurd count must fail");
    assert_eq!(last_error_code(), ERR_CAPACITY);
    assert!(
        density.is_nan(),
        "the output must stay untouched, got {density}"
    );
}

#[test]
fn sph_forces_rejects_a_count_above_the_particle_limit() {
    let particle = SphParticle::default();
    let mut report = mps_core::rapier::ffi::SphForceReport::default();

    let ok = fluid_sph_estimate_forces(
        particle,
        &particle,
        u32::MAX,
        0.1,
        1.0,
        1.0,
        1.0,
        0.0,
        &mut report,
    );

    assert_eq!(ok.0, Bool::FALSE.0, "an absurd count must fail");
    assert_eq!(last_error_code(), ERR_CAPACITY);
    assert_eq!(report.total_force.x, 0.0, "the report must stay untouched");
}

#[test]
fn miners_damage_rejects_a_count_above_the_ratio_limit() {
    let ratios = [0.1, 0.2, 0.3];
    let mut out = f64::NAN;

    let ok = material_mechanics_miners_damage(ratios.as_ptr(), 2_000_000, &mut out);

    assert_eq!(ok.0, Bool::FALSE.0, "an absurd count must fail");
    assert_eq!(last_error_code(), ERR_CAPACITY);
    assert!(out.is_nan(), "the output must stay untouched, got {out}");
}

#[test]
fn voronoi_creation_rejects_a_seed_count_above_the_fragment_limit() {
    let world: *mut WorldHandle = world_create(v3(0.0, -9.81, 0.0));
    assert!(!world.is_null());
    // Two real seeds, but a count that claims thousands: the limit is checked before
    // the seed buffer is walked, so nothing past `seeds[1]` is ever read.
    let seeds = [v3(-0.5, 0.0, 0.0), v3(0.5, 0.0, 0.0)];

    let id = fracture_mesh_body_create_with_voronoi(
        world,
        cuboid_shape(),
        v3(0.0, 0.0, 0.0),
        v3(-1.0, -1.0, -1.0),
        v3(1.0, 1.0, 1.0),
        seeds.as_ptr(),
        5000,
        valid_material(),
        Bool::FALSE,
        0.0,
    );

    assert_eq!(id, u32::MAX, "an oversized seed count must be rejected");
    assert_eq!(last_error_code(), ERR_CAPACITY);
    world_destroy(world);
}

#[test]
fn jni_rejects_a_negative_fatigue_count() {
    let class = std::ptr::null_mut();
    let cycle_counts = [1.0e3, 2.0e3];
    let cycles_to_failure = [1.0e4, 1.0e4];
    let mut damage_report = [0.0f64; 3];
    let mut miners_out = f64::NAN;

    // `-1` used to be cast straight to `u32` (4.29e9 elements); now it is rejected.
    let miner = mps::fractureMinerDamage(
        test_env(),
        class,
        cycle_counts.as_ptr() as i64,
        -1,
        cycles_to_failure.as_ptr() as i64,
        damage_report.as_mut_ptr() as i64,
    );
    assert_eq!(miner, 0, "a negative count must fail");
    assert_eq!(last_error_code(), ERR_CAPACITY);

    let matmech = mps::materialMechanicsMinersDamage(
        test_env(),
        class,
        cycle_counts.as_ptr() as i64,
        -1,
        &mut miners_out as *mut f64 as i64,
    );
    assert_eq!(matmech, 0, "a negative count must fail");
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
}

#[test]
fn jni_voronoi_entry_rejects_an_oversized_seed_count() {
    let class = std::ptr::null_mut();
    let world = world_create(v3(0.0, -9.81, 0.0));
    assert!(!world.is_null());
    let seeds = [v3(-0.5, 0.0, 0.0), v3(0.5, 0.0, 0.0)];
    let material = valid_material();

    let id = mps::fractureMeshBodyCreateWithVoronoi(
        test_env(),
        class,
        world as i64,
        ShapeType::Cuboid as i32,
        1.0,
        1.0,
        1.0,
        0.0, // d
        0.0, // tx
        0.0, // ty
        0.0, // tz
        -1.0,
        -1.0,
        -1.0, // aabb_min
        1.0,
        1.0,
        1.0, // aabb_max
        seeds.as_ptr() as i64,
        5000, // seed_count, far past the fragment limit
        &material as *const FractureMaterial as i64,
        1,   // connect_fragments
        0.0, // edge_shrink
    );

    // The entry forwards the core's `u32::MAX` failure id verbatim instead of mapping
    // it to the documented Java `-1` (reported separately, not changed here).
    assert_eq!(id as u32, u32::MAX, "an oversized seed count must fail");
    assert_eq!(last_error_code(), ERR_CAPACITY);
    world_destroy(world);
}

/// `index_len_ok` is the gate in front of `cosmos_frame_add_sector` (48) and
/// `cosmos_frame_add_domain` (96). End-to-end coverage of a 1-byte Java array
/// depends on JNI (`GetArrayLength`); see the module comment.
#[test]
fn index_len_ok_accepts_only_the_exact_fixed_index_size() {
    use mps::cosmos::support::index_len_ok;
    use mps_cosmos::domain::DOMAIN_INDEX_BYTES;
    use mps_cosmos::sector::SECTOR_INDEX_BYTES;

    assert_eq!(SECTOR_INDEX_BYTES, 48);
    assert_eq!(DOMAIN_INDEX_BYTES, 96);

    assert!(index_len_ok(SECTOR_INDEX_BYTES, SECTOR_INDEX_BYTES));
    assert!(index_len_ok(DOMAIN_INDEX_BYTES, DOMAIN_INDEX_BYTES));

    // The reported defect: a 1-byte array must not be treated as a full index.
    assert!(!index_len_ok(1, SECTOR_INDEX_BYTES));
    assert!(!index_len_ok(1, DOMAIN_INDEX_BYTES));
    // Short, empty, and over-long are all wrong: the C side reads exactly `expected`.
    assert!(!index_len_ok(0, SECTOR_INDEX_BYTES));
    assert!(!index_len_ok(SECTOR_INDEX_BYTES - 1, SECTOR_INDEX_BYTES));
    assert!(!index_len_ok(SECTOR_INDEX_BYTES + 1, SECTOR_INDEX_BYTES));
    assert!(!index_len_ok(DOMAIN_INDEX_BYTES - 1, DOMAIN_INDEX_BYTES));
    assert!(!index_len_ok(DOMAIN_INDEX_BYTES + 1, DOMAIN_INDEX_BYTES));
    // The two widths are not interchangeable.
    assert!(!index_len_ok(SECTOR_INDEX_BYTES, DOMAIN_INDEX_BYTES));
    assert!(!index_len_ok(DOMAIN_INDEX_BYTES, SECTOR_INDEX_BYTES));
}

// ── The 253:49 split: bounds go through `checked_u32_from_jint` ─────────────
//
// Every entry below used to hand a negative `jint` straight to the C ABI, where a
// count is a *suffix*: `softBodyBuildRope(.., -1)` became a 4.29e9-particle rope
// (the builder loops `0..n`), `softBodyBuildGrid(.., -1, 4, 4)` a 4.29e9-cell grid,
// and every `capacity`/`*_len` a length the callee then walked. The conversion is
// now `checked_u32_from_jint` (bound: `0` means "nothing") or `count_from_jint`
// (`0` is a documented no-op, so a negative must not be folded onto it).

/// Node counts, grid resolutions and tetra-mesh lengths are loop bounds and
/// suffixes of caller memory, so a negative one is refused before the first
/// iteration instead of becoming ~4.29e9 elements.
#[test]
fn jni_soft_body_counts_reject_a_negative_value() {
    let world = world_create(v3(0.0, 0.0, 0.0));
    assert!(!world.is_null());
    let class = std::ptr::null_mut();

    // The rope builder allocates and fills `0..n` particles: `-1` used to be
    // `u32::MAX` of them.
    let rope = mps::softBodyBuildRope(
        test_env(),
        class,
        world as i64,
        0.0,
        0.0,
        0.0,
        1.0,
        0.0,
        0.0,
        -1, // n
        1.0,
        0.0,
        1, // iterations
        0,
        0,
        0,
        0,
    );
    assert_eq!(rope, -1, "a negative node count must fail");
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    // All three grid axes are counts of cells, not tags.
    let grid = mps::softBodyBuildGrid(
        test_env(),
        class,
        world as i64,
        -1.0,
        -1.0,
        -1.0,
        1.0,
        1.0,
        1.0,
        -1, // nx
        4,  // ny
        4,  // nz
        1.0,
        0.0,
        1, // iterations
        0,
    );
    assert_eq!(grid, -1, "a negative grid resolution must fail");
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    // `particles_len` / `tets_len` are the lengths of the two arrays the C entry
    // walks; `-1` used to make them 4.29e9 elements long.
    let mesh = mps::softBodyBuildTetraMesh(
        test_env(),
        class,
        world as i64,
        0.0,
        0.0,
        0.0,
        0,  // particles
        -1, // particles_len
        0,  // tets
        4,  // tets_len
        1.0,
        0.0,
        1, // iterations
    );
    assert_eq!(mesh, -1, "a negative particle count must fail");
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    world_destroy(world);
}

/// `0` is a documented no-op for the radio tables ("submit nothing"), for the
/// recording export ("count only") and for the recording restore ("skip this
/// segment"). A negative count must not reach that path: it would report success
/// for a call that never meant to be empty.
#[test]
fn jni_cosmos_count_arguments_keep_zero_and_negative_apart() {
    let class = std::ptr::null_mut();
    let world = mps::cosmosWorldCreate(test_env(), class, 1.0 / 60.0, 4, 0, 1, 1, 0.0);
    assert_ne!(world, 0, "cosmos world creation failed");

    // Radio: submitting nothing clears the node table, so a negative count used to
    // wipe it. The error slot now says why nothing happened.
    let nodes = mps::cosmosWorldRadioSubmitNodes(test_env(), class, world, 0, -1);
    assert_eq!(nodes, 0);
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    let signals = mps::cosmosWorldRadioSubmitSignals(test_env(), class, world, 0, -1);
    assert_eq!(signals, 0);
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    // Export: `items == 0` is the count query, so a negative one is refused
    // instead of answering a plausible `(scope << 16 | attach)` count.
    let domains = mps::cosmosWorldExportFrameDomains(test_env(), class, world, 0, -1);
    assert_eq!(domains, -1);
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    let slots = mps::cosmosWorldExportFrameSlots(test_env(), class, world, 0, 0, 0, -1);
    assert_eq!(slots, -1);
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    // Restore: either segment may be skipped with `0`, so `-1` is a different thing.
    let restore_domains = mps::cosmosWorldRestoreFrameDomains(test_env(), class, world, 0, -1);
    assert_eq!(restore_domains, -1);
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    let restore_slots = mps::cosmosWorldRestoreFrameSlots(test_env(), class, world, 0, -1, 0, 0);
    assert_eq!(restore_slots, -1);
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    let restore_recording = mps::cosmosWorldRestoreRecording(test_env(), class, world, 0, -1);
    assert_eq!(restore_recording, -1);
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    // The arena capacity is a bound (0 is invalid, never a no-op).
    let mut address = 0u64;
    let mut size = 0u64;
    let arena = mps::cosmosWorldCreateSharedArena(
        test_env(),
        class,
        world,
        -1,
        64,
        &mut address as *mut u64 as i64,
        &mut size as *mut u64 as i64,
    );
    assert_eq!(arena, 0, "a negative body capacity must fail");
    assert_ne!(last_error_code(), ERR_OK);

    mps::cosmosWorldDestroy(test_env(), class, world);
}

#[test]
fn jni_cosmos_step_n_rejects_negative_counts_and_clears_errors_on_success() {
    let class = std::ptr::null_mut();
    let world = mps::cosmosWorldCreate(test_env(), class, 0.01, 4, 0, 1, 1, 0.0);
    assert!(world > 0, "cosmos world creation failed");
    let start = mps::cosmosWorldTime(test_env(), class, world);

    for n in [-1, i32::MIN] {
        last_error_clear();
        assert_eq!(mps::cosmosWorldStepN(test_env(), class, world, 0.01, n), -1);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(
            mps::cosmosWorldTime(test_env(), class, world),
            start,
            "a negative batch must not advance the world"
        );
    }

    // Zero is a legal no-op, and every successful batch clears the error left
    // by an earlier call rather than allowing it to masquerade as this failure.
    assert_eq!(mps::cosmosWorldStepN(test_env(), class, world, 0.01, 0), 0);
    assert_eq!(last_error_code(), ERR_OK);
    assert_eq!(mps::cosmosWorldTime(test_env(), class, world), start);

    set_error(ERR_CAPACITY, "seeded error before one step");
    assert_eq!(mps::cosmosWorldStepN(test_env(), class, world, 0.01, 1), 0);
    assert_eq!(last_error_code(), ERR_OK);
    assert_eq!(
        mps::cosmosWorldTime(test_env(), class, world),
        start + 10_000
    );

    set_error(ERR_CAPACITY, "seeded error before two steps");
    assert_eq!(mps::cosmosWorldStepN(test_env(), class, world, 0.01, 2), 0);
    assert_eq!(last_error_code(), ERR_OK);
    assert_eq!(
        mps::cosmosWorldTime(test_env(), class, world),
        start + 30_000
    );

    mps::cosmosWorldDestroy(test_env(), class, world);
}

#[test]
fn jni_cosmos_step_n_clears_stale_error_but_preserves_arena_rejection() {
    use mps_cosmos::arena::{
        MPS_COSMOS_CMD_HOST_PROTOCOL_SHIFT, MPS_COSMOS_CMD_PROTOCOL_VERSION, OFF_CMD_WRITE,
        OFF_FLAGS,
    };

    let class = std::ptr::null_mut();
    let world = mps::cosmosWorldCreate(test_env(), class, 0.01, 4, 0, 1, 1, 0.0);
    assert!(world > 0, "cosmos world creation failed");
    let mut address = 0u64;
    let mut size = 0u64;
    assert_eq!(
        mps::cosmosWorldCreateSharedArena(
            test_env(),
            class,
            world,
            1,
            1,
            &mut address as *mut u64 as i64,
            &mut size as *mut u64 as i64,
        ),
        1
    );
    assert_ne!(address, 0);
    let start = mps::cosmosWorldTime(test_env(), class, world);

    // Publish one command while declaring an unsupported protocol. The batch is
    // rejected, but the simulation step itself still advances and returns Ok.
    let base = address as *mut u8;
    unsafe {
        (base.add(OFF_FLAGS) as *mut u32).write_unaligned(
            (MPS_COSMOS_CMD_PROTOCOL_VERSION + 1) << MPS_COSMOS_CMD_HOST_PROTOCOL_SHIFT,
        );
        (base.add(OFF_CMD_WRITE) as *mut u32).write_unaligned(1);
    }
    set_error(ERR_CAPACITY, "stale error before the arena rejection");

    assert_eq!(mps::cosmosWorldStepN(test_env(), class, world, 0.01, 1), 0);
    assert_eq!(
        last_error_code(),
        ERR_UNSUPPORTED,
        "neither the stale error nor a clear after Ok may hide this rejection"
    );
    let message =
        unsafe { std::ffi::CStr::from_ptr(mps_core::rapier::error::last_error_message()) }
            .to_string_lossy();
    assert!(message.contains("protocol mismatch"), "got {message}");
    assert_eq!(
        mps::cosmosWorldTime(test_env(), class, world),
        start + 10_000,
        "the rejected command does not cancel the simulation step"
    );

    mps::cosmosWorldDestroySharedArena(test_env(), class, world);
    mps::cosmosWorldDestroy(test_env(), class, world);
}

/// JNI world creation must reject the same integration tags that the C factory rejects.
/// In particular, negative `jint` values must not pass through the legacy enum conversion
/// and become the RapierForce default.
#[test]
fn jni_cosmos_world_create_rejects_unknown_integration_modes() {
    let class = std::ptr::null_mut();
    for mode in [-1, 6, i32::MAX] {
        let world = mps::cosmosWorldCreate(test_env(), class, 1.0 / 60.0, 4, 0, mode, 1, 0.0);
        assert_eq!(world, -1, "invalid integration mode {mode} must fail");
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    }

    let world = mps::cosmosWorldCreate(test_env(), class, 1.0 / 60.0, 4, 0, 0, 1, 0.0);
    assert_ne!(world, 0, "the RapierForce tag remains valid");
    mps::cosmosWorldDestroy(test_env(), class, world);
}

/// The packed handle encoding is `((generation << 32) | index) + 1`, so **raw `0`
/// is never a minted handle** while **index 0 is a perfectly good collider** (its
/// packed handle is 1). Both halves are pinned: `0` must be reported, and the
/// first collider of a world must not be mistaken for the failure sentinel.
#[test]
fn jni_zero_collider_handle_is_not_found_while_the_first_collider_is_handle_one() {
    let class = std::ptr::null_mut();
    let world = world_create(v3(0.0, 0.0, 0.0));
    assert!(!world.is_null());

    // Nothing has been inserted, and `0` cannot name a collider either way.
    let zero_pose = mps::colliderSetPose(
        test_env(),
        class,
        world as i64,
        0,
        1.0,
        2.0,
        3.0,
        0.0,
        0.0,
        0.0,
        1.0,
    );
    assert_eq!(zero_pose, 0, "a zero handle must fail");
    assert_eq!(last_error_code(), ERR_NOT_FOUND);

    // The first collider: index 0, generation 0, packed handle 1.
    let builder = mps::colliderBuilderCreateSphere(test_env(), class, 0.0, 0.0, 0.0, 0.5);
    assert_ne!(builder, -1, "sphere builder failed");
    let built = mps::colliderBuilderBuild(test_env(), class, builder);
    assert_ne!(built, -1, "collider build failed");
    let handle = mps::worldInsertCollider(test_env(), class, world as i64, built);
    assert_eq!(
        handle, 1,
        "the first collider must pack to handle 1, not the failure sentinel"
    );
    assert_eq!(
        mps::colliderGetShapeSize(test_env(), class, world as i64, handle),
        1,
        "the minted handle must resolve"
    );

    let ok = mps::colliderSetPose(
        test_env(),
        class,
        world as i64,
        handle,
        1.0,
        2.0,
        3.0,
        0.0,
        0.0,
        0.0,
        1.0,
    );
    assert_eq!(ok, 1, "colliderSetPose on a minted handle must succeed");
    let mut translation = v3(f64::NAN, f64::NAN, f64::NAN);
    mps::colliderGetTranslationOut(
        test_env(),
        class,
        world as i64,
        handle,
        &mut translation as *mut Vec3 as i64,
    );
    assert_eq!(
        (translation.x, translation.y, translation.z),
        (1.0, 2.0, 3.0),
        "the pose must be readable back"
    );

    // `0` still names nothing now that the world holds a collider.
    let mut zero_out = v3(f64::NAN, f64::NAN, f64::NAN);
    mps::colliderGetTranslationOut(
        test_env(),
        class,
        world as i64,
        0,
        &mut zero_out as *mut Vec3 as i64,
    );
    assert_eq!(
        last_error_code(),
        ERR_NOT_FOUND,
        "a zero handle must set ERR_NOT_FOUND"
    );
    assert_eq!(
        mps::worldCopyCollider(test_env(), class, world as i64, 0),
        -1,
        "copying a zero handle must fail"
    );
    assert_eq!(last_error_code(), ERR_NOT_FOUND);

    world_destroy(world);
}

/// The mirror's C entries cannot tell `0` from "a body that exists but was never
/// published": both used to answer `ERR_UNSUPPORTED`. `0` is not a handle at all,
/// so it is reported as `ERR_INVALID_ARGUMENT` before the call, while a published
/// body still answers its seven values.
#[test]
fn jni_mirror_pose_entries_reject_handle_zero_as_an_argument() {
    let class = std::ptr::null_mut();
    let world = world_create(v3(0.0, 0.0, 0.0));
    assert!(!world.is_null());
    assert_eq!(
        mps::worldMirrorEnable(test_env(), class, world as i64, 8),
        1,
        "the mirror must reserve eight slots"
    );

    let builder = mps::rigidBodyBuilderCreate(test_env(), class, BodyStatus::Dynamic as i32);
    assert_ne!(builder, -1, "rigid body builder failed");
    let built = mps::rigidBodyBuilderBuild(test_env(), class, builder);
    assert_ne!(built, -1, "rigid body build failed");
    let body = mps::worldInsertRigidBody(test_env(), class, world as i64, built);
    assert!(body > 0, "the first body must pack to a positive handle");
    mps::worldStep(test_env(), class, world as i64, 1.0 / 60.0);

    let mut values = [f64::NAN; 7];
    let written = mps::worldBodyPoseMirror(
        test_env(),
        class,
        world as i64,
        body,
        values.as_mut_ptr() as i64,
        7,
    );
    assert_eq!(written, 7, "the published body must answer seven values");
    assert!(
        values.iter().all(|value| value.is_finite()),
        "a published pose must be finite, got {values:?}"
    );

    let zero = mps::worldBodyPoseMirror(
        test_env(),
        class,
        world as i64,
        0,
        values.as_mut_ptr() as i64,
        7,
    );
    assert_eq!(zero, 0);
    assert_eq!(
        last_error_code(),
        ERR_INVALID_ARGUMENT,
        "0 is a bad argument, not an absent pose"
    );

    let blend = mps::worldMirrorPoseBlend(
        test_env(),
        class,
        world as i64,
        0,
        0.5,
        values.as_mut_ptr() as i64,
        7,
    );
    assert_eq!(blend, 0);
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    world_destroy(world);
}

/// The remaining bound family on the JNI surface: shared-arena sizes, mirror and
/// ingress capacities, and the bulk-snapshot body count. Every one of them used
/// to answer a *successful* "nothing to do" for a negative argument.
#[test]
fn jni_capacity_arguments_reject_a_negative_value() {
    let class = std::ptr::null_mut();
    let world = world_create(v3(0.0, 0.0, 0.0));
    assert!(!world.is_null());
    let mut address = 0u64;
    let mut size = 0u64;

    let arena = mps::worldCreateSharedArena(
        test_env(),
        class,
        world as i64,
        -1, // max_bodies
        16,
        4,
        4,
        &mut address as *mut u64 as i64,
        &mut size as *mut u64 as i64,
    );
    assert_eq!(arena, 0, "a negative body capacity must fail");
    assert_ne!(last_error_code(), ERR_OK);

    // The bridge answers `0` for "nothing to publish", so a negative count used to
    // look like an empty world rather than a bad argument.
    let snapshot = mps::bridgeBulkBodySnapshot(test_env(), class, world as i64, 0, -1);
    assert_eq!(snapshot, -1);
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    let mirror = mps::worldMirrorEnable(test_env(), class, world as i64, -1);
    assert_eq!(mirror, 0, "a negative mirror capacity must fail");
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    let ingress = mps::worldIngressEnable(test_env(), class, world as i64, -1);
    assert_eq!(ingress, 0, "a negative ingress capacity must fail");
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    world_destroy(world);
}

/// The belt sample carries *two* bounds next to bare pointers (`budget`
/// candidates, `capacity` slots) and each event ring one more. `0` is meaningful
/// for every one of them ("sample nothing", "write nothing"), so a negative value
/// is refused rather than folded onto the no-op; a genuinely short buffer is
/// filled up to its length, reported as truncated, and never written past.
#[test]
fn jni_belt_sample_and_event_ring_buffers_never_write_past_their_capacity() {
    use mps_cosmos::ffi::{CosmosBeltParticle, CosmosBeltSpec};

    /// Gravitational constant (m^3 kg^-1 s^-2).
    const G: f64 = 6.674_3e-11;
    /// Solar mass (kg).
    const M_SUN: f64 = 1.988_92e30;
    /// Astronomical unit (m).
    const AU: f64 = 1.495_978_707e11;

    let class = std::ptr::null_mut();
    let world = mps::cosmosWorldCreate(test_env(), class, 1.0 / 60.0, 4, 0, 1, 1, 0.0);
    assert_ne!(world, 0, "cosmos world creation failed");
    let root: u32 = mps::cosmosFrameAddRoot(test_env(), class, world)
        .try_into()
        .unwrap();
    let spec = CosmosBeltSpec {
        parent: root,
        mu: G * M_SUN,
        semi_major_axis_min: 2.2 * AU,
        semi_major_axis_max: 3.3 * AU,
        eccentricity_min: 0.0,
        eccentricity_max: 0.2,
        inclination_min: 0.0,
        inclination_max: 0.2,
        phase_min: 0.0,
        phase_max: std::f64::consts::TAU,
        radius_min: 1.0e3,
        radius_max: 5.0e5,
        count: 100_000,
        seed: 42,
    };
    let spec_ptr = &spec as *const CosmosBeltSpec as i64;
    // Six slots, four of which a "short buffer" call is allowed to fill: the two
    // past its capacity are the canary the sample must not touch.
    let blank = CosmosBeltParticle {
        frame: 0,
        x: f64::NAN,
        y: f64::NAN,
        z: f64::NAN,
        radius_m: f64::NAN,
    };
    let mut out = [blank; 6];
    let mut written = u32::MAX;

    let refused = mps::cosmosBeltParticlesNear(
        test_env(),
        class,
        spec_ptr,
        root as i32,
        2.7 * AU,
        0.0,
        0.0,
        10.0 * AU,
        -1, // budget
        out.as_mut_ptr() as i64,
        4,
        &mut written as *mut u32 as i64,
    );
    assert_eq!(refused, -1, "a negative budget must be refused");
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    assert_eq!(written, u32::MAX, "a refused call must not touch `written`");
    assert!(
        out.iter().all(|particle| particle.x.is_nan()),
        "a refused call must not write a slot"
    );

    let mut written = u32::MAX;
    let refused = mps::cosmosBeltParticlesNear(
        test_env(),
        class,
        spec_ptr,
        root as i32,
        2.7 * AU,
        0.0,
        0.0,
        10.0 * AU,
        2000,
        out.as_mut_ptr() as i64,
        -1, // capacity
        &mut written as *mut u32 as i64,
    );
    assert_eq!(refused, -1, "a negative capacity must be refused");
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    assert_eq!(written, u32::MAX, "a refused call must not touch `written`");
    assert!(
        out.iter().all(|particle| particle.x.is_nan()),
        "a refused call must not write a slot"
    );

    // The real short-buffer case: four writable slots, more hits than that.
    let mut written = 0u32;
    let status = mps::cosmosBeltParticlesNear(
        test_env(),
        class,
        spec_ptr,
        root as i32,
        2.7 * AU,
        0.0,
        0.0,
        10.0 * AU,
        20_000,
        out.as_mut_ptr() as i64,
        4,
        &mut written as *mut u32 as i64,
    );
    assert_ne!(status, 0, "an overflowing sample must report truncation");
    assert_eq!(written, 4, "exactly the writable slots are filled");
    assert!(
        out[..4].iter().all(|particle| particle.x.is_finite()),
        "the four writable slots must be written"
    );
    assert!(
        out[4..].iter().all(|particle| particle.x.is_nan()),
        "the two slots past the capacity must stay untouched"
    );

    mps::cosmosWorldDestroy(test_env(), class, world);

    // The event rings take the same kind of capacity, and `0` there is already an
    // error (a zero-length ring cannot hold an event), so a negative one must not
    // be the way to silence it.
    let world = world_create(v3(0.0, 0.0, 0.0));
    assert!(!world.is_null());
    assert_eq!(
        mps::worldInitCollisionEventRing(test_env(), class, world as i64, -1),
        0,
        "a negative ring capacity must fail"
    );
    assert_ne!(last_error_code(), ERR_OK);
    let mut events = [0u8; 64];
    assert_eq!(
        mps::worldDrainCollisionEventRing(
            test_env(),
            class,
            world as i64,
            events.as_mut_ptr() as i64,
            -1,
        ),
        0,
        "a negative drain capacity must fail"
    );
    assert_ne!(last_error_code(), ERR_OK);
    world_destroy(world);
}
