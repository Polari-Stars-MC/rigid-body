//! Element counts on the JNI / C ABI boundary.
//!
//! Every entry below receives a bare pointer plus an element count, so an inconsistent
//! pair has nothing to check it against — the callee just walks `count` elements. The
//! only defence is an explicit upper bound evaluated *before* the first read, which is
//! what these tests pin. They also cover the JNI side, where a negative `jint` used to
//! be reinterpreted as ~4.29e9 elements by an `as u32` cast.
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

use mps_core::rapier::error::{ERR_CAPACITY, ERR_INVALID_ARGUMENT, last_error_code};
use mps_core::rapier::ffi::{
    Bool, FractureMaterial, ShapeDesc, ShapeType, SphParticle, Vec3, WorldHandle,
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
