//! JNI surface: null-argument guards and builder ownership.
//!
//! These entries read a `T` **by value** out of a caller-supplied `long` buffer
//! (`particle_a`, `material`, ...). A null address used to be dereferenced straight
//! away (`*p::<T>(ptr)`), which faults the whole JVM: the `catch_unwind` in the `jni!`
//! macro cannot catch an access violation, so the process died instead of returning an
//! error code. Every by-value read now goes through `mps-jni`'s `read_arg`, and these
//! tests feed it null on purpose.
//!
//! The builder case is the mirror image: `cosmosBuilderLockTranslations` used to move
//! the builder into a fresh allocation and discard the new address, leaving the
//! Java-side `long` dangling - the next `cosmosBuilderSet*` was a use-after-free and
//! `cosmosBuilderDestroy` a double free.
//!
//! The handle guards close the same hole one level earlier: a **non-null but forged**
//! address (an aligned value this process never allocated) used to travel from Java
//! through the JNI cast straight into a C entry, which had to classify it inside
//! `mps-cosmos`' registry before it was safe. The prelude's `checked` guard now
//! blanks null / misaligned / unregistered values at the JNI boundary, so these
//! tests feed it `0x0001_0000` - aligned on purpose, so only the liveness
//! pre-check can refuse it - and require an error code instead of a crash, while
//! the valid-handle tests below keep proving the success path is untouched.

use ljni::objects::JObject;
use mps_core::rapier::error::{
    ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, ERR_OK, last_error_clear, last_error_code,
};
use mps_core::rapier::ffi::{FractureMaterial, GriffithReport, Vec3};

/// The generated entries take `JNIEnv` / `jclass`, but none of the bodies exercised
/// here touches either. `JNIEnv::from_raw` rejects a null pointer, so hand it a
/// dangling (never dereferenced) one. `JNIEnv` is not `Copy`, hence a fresh value per
/// call site.
fn test_env() -> ljni::JNIEnv<'static> {
    // SAFETY: the value is only ever passed through to bodies that ignore `_env`.
    unsafe { ljni::JNIEnv::from_raw(std::ptr::NonNull::dangling().as_ptr()).unwrap() }
}

/// An aligned address whose non-empty `T` range wraps the address space.
/// Checked layout code must reject it before forming a slice or dereferencing it.
fn wrapping_address<T>() -> i64 {
    0usize.wrapping_sub(std::mem::align_of::<T>()) as i64
}

/// Copy initialized f64 values to `base + 1` without ever reading them through
/// a misaligned typed pointer. The returned word buffer keeps the copy alive.
fn misaligned_f64_copy(values: &[f64]) -> (Vec<u64>, i64) {
    let byte_count = std::mem::size_of_val(values);
    let word_count = (byte_count + 1).div_ceil(std::mem::size_of::<u64>()) + 1;
    let mut storage = vec![0xA5A5_5A5A_C3C3_3C3Cu64; word_count];
    let misaligned = unsafe { storage.as_mut_ptr().cast::<u8>().add(1) };
    assert!(!(misaligned as *const f64).is_aligned());
    unsafe {
        std::ptr::copy_nonoverlapping(values.as_ptr().cast::<u8>(), misaligned, byte_count);
    }
    (storage, misaligned as i64)
}

#[test]
fn fracture_mesh_body_create_rejects_a_null_material_buffer() {
    // `world = 0` too: the material guard runs first, so this stays a material test.
    let handle = mps::fractureMeshBodyCreate(
        test_env(),
        std::ptr::null_mut(),
        0,   // world
        0,   // shape_type
        1.0, // a
        1.0, // b
        1.0, // c
        0.0, // d
        0.0, // tx
        0.0, // ty
        0.0, // tz
        0,   // fragments
        0,   // fragment_count
        0,   // material (null!)
        1,   // connect_fragments
    );

    assert_eq!(handle, -1, "a null material buffer must fail, not fault");
    assert_eq!(
        last_error_code(),
        ERR_NULL_POINTER,
        "the failure must be reported as ERR_NULL_POINTER"
    );
}

#[test]
fn fracture_mesh_body_create_with_voronoi_rejects_a_null_material_buffer() {
    let handle = mps::fractureMeshBodyCreateWithVoronoi(
        test_env(),
        std::ptr::null_mut(),
        0,    // world
        0,    // shape_type
        1.0,  // a
        1.0,  // b
        1.0,  // c
        0.0,  // d
        0.0,  // tx
        0.0,  // ty
        0.0,  // tz
        -1.0, // min_x
        -1.0, // min_y
        -1.0, // min_z
        1.0,  // max_x
        1.0,  // max_y
        1.0,  // max_z
        0,    // seeds
        0,    // seed_count
        0,    // material (null!)
        1,    // connect_fragments
        0.0,  // edge_shrink
    );

    assert_eq!(handle, -1, "a null material buffer must fail, not fault");
    assert_eq!(last_error_code(), ERR_NULL_POINTER);
}

#[test]
fn fracture_griffith_criterion_rejects_a_null_material_buffer() {
    // Returns a boolean (`jbyte`); `0` is the documented failure value.
    let ok = mps::fractureGriffithCriterion(
        test_env(),
        std::ptr::null_mut(),
        1.0e6,  // stress
        1.0e-3, // crack_length
        0,      // material (null!)
        0,      // out_report
    );

    assert_eq!(ok, 0, "a null material buffer must fail, not fault");
    assert_eq!(last_error_code(), ERR_NULL_POINTER);
}

#[test]
fn fracture_griffith_criterion_rejects_misaligned_material_before_typed_read() {
    let material = FractureMaterial {
        youngs_modulus: 200.0e9,
        poisson_ratio: 0.3,
        fracture_toughness: 50.0e6,
        surface_energy: 10.0,
        density: 7850.0,
    };
    let mut aligned_report = GriffithReport::default();
    last_error_clear();
    let aligned = mps::fractureGriffithCriterion(
        test_env(),
        std::ptr::null_mut(),
        1.0e6,
        1.0e-3,
        &material as *const FractureMaterial as i64,
        &mut aligned_report as *mut GriffithReport as i64,
    );
    assert_eq!(aligned, 1, "the aligned success control must still work");
    assert_eq!(last_error_code(), ERR_OK);
    assert_eq!(aligned_report.critical_energy_release_rate, 20.0);

    // Six u64 words provide an aligned base and enough initialized storage for
    // the 40-byte value at base + 1. Only byte copies occur before the call.
    let mut storage = [0u64; 6];
    assert!(storage.as_ptr().cast::<FractureMaterial>().is_aligned());
    let misaligned = unsafe { storage.as_mut_ptr().cast::<u8>().add(1) };
    assert!(!(misaligned as *const FractureMaterial).is_aligned());
    unsafe {
        std::ptr::copy_nonoverlapping(
            &material as *const FractureMaterial as *const u8,
            misaligned,
            std::mem::size_of::<FractureMaterial>(),
        );
    }

    let mut report = GriffithReport {
        critical_stress: f64::NAN,
        energy_release_rate: f64::NAN,
        ..GriffithReport::default()
    };
    let rejected = mps::fractureGriffithCriterion(
        test_env(),
        std::ptr::null_mut(),
        1.0e6,
        1.0e-3,
        misaligned as i64,
        &mut report as *mut GriffithReport as i64,
    );
    assert_eq!(rejected, 0, "a misaligned material pointer must fail");
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    assert!(report.critical_stress.is_nan());
    assert!(report.energy_release_rate.is_nan());
}

#[test]
fn molecular_pair_entries_reject_null_particle_buffers() {
    let plain = mps::molecularApplyPairForces(
        test_env(),
        std::ptr::null_mut(),
        0,   // world
        0,   // body_a
        0,   // body_b
        0,   // particle_a (null!)
        0,   // particle_b (null!)
        0.1, // coulomb_constant
        1.0, // relative_permittivity
        1.0, // cutoff_radius
        0.0, // softening
        1,   // lennard_jones_enabled
        1,   // coulomb_enabled
        1,   // wake_up
        0,   // out_report
    );
    assert_eq!(plain, 0, "null particle buffers must fail, not fault");
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    let flagged = mps::molecularApplyPairForcesFlag(
        test_env(),
        std::ptr::null_mut(),
        0,
        0,
        0,
        0,
        0,
        0.1,
        1.0,
        1.0,
        0.0,
        1,
        1,
        1,
        0,
    );
    assert_eq!(flagged, 0, "null particle buffers must fail, not fault");
    assert_eq!(last_error_code(), ERR_NULL_POINTER);
}

#[test]
fn builder_handle_survives_lock_translations_and_stays_usable() {
    let class = std::ptr::null_mut();
    let dt = 1.0 / 60.0;

    let world = mps::cosmosWorldCreate(test_env(), class, dt, 4, 0, 0, 1, 0.0);
    assert!(world > 0, "world creation must succeed");

    // Two identical builders, both starting at the origin with 10 m/s along +x.
    let locked =
        mps::cosmosSatelliteBuilder(test_env(), class, 1.0, 0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.5);
    let free =
        mps::cosmosSatelliteBuilder(test_env(), class, 1.0, 0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.5);
    assert!(locked > 0 && free > 0, "builder allocation must succeed");

    // Before the fix the lock call freed this allocation and threw the new address
    // away, so every call below operated on a dangling pointer.
    mps::cosmosBuilderLockTranslations(test_env(), class, locked);
    mps::cosmosBuilderSetLinearDamping(test_env(), class, locked, 0.0);

    let h_locked = mps::cosmosWorldInsertBody(test_env(), class, world, locked);
    let h_free = mps::cosmosWorldInsertBody(test_env(), class, world, free);
    assert!(
        h_locked > 0 && h_free > 0,
        "insertion must succeed for both builders"
    );

    for _ in 0..60 {
        assert!(
            mps::cosmosWorldStep(test_env(), class, world, dt) > 0,
            "every step must be accepted"
        );
    }

    let mut p_locked = Vec3 {
        x: f64::NAN,
        y: f64::NAN,
        z: f64::NAN,
    };
    let mut p_free = Vec3 {
        x: f64::NAN,
        y: f64::NAN,
        z: f64::NAN,
    };
    let wrote_locked = mps::cosmosBodyTranslationOut(
        test_env(),
        class,
        world,
        h_locked,
        &mut p_locked as *mut Vec3 as i64,
    );
    let wrote_free = mps::cosmosBodyTranslationOut(
        test_env(),
        class,
        world,
        h_free,
        &mut p_free as *mut Vec3 as i64,
    );
    assert_eq!(wrote_locked, 1, "locked body translation must be readable");
    assert_eq!(wrote_free, 1, "free body translation must be readable");

    // These bodies are the *same* builder configuration, so they must agree bit for
    // bit: the point of the test is that the handle survived the lock call at all.
    //
    // Deliberately NOT asserted: that the locked body stays put. `CosmosWorld::step`
    // advances dynamic bodies itself and never reads rapier's `locks`, so
    // `lock_translations` is a stored-but-unenforced flag on both ABI surfaces. That
    // behaviour is a separate defect; pinning it here would enshrine it.
    assert!(
        p_locked.x.is_finite() && p_free.x.is_finite(),
        "both trajectories must stay finite: locked = {}, free = {}",
        p_locked.x,
        p_free.x
    );
    assert_eq!(
        p_locked.x.to_bits(),
        p_free.x.to_bits(),
        "an unenforced lock must not change the integration result"
    );

    mps::cosmosWorldDestroy(test_env(), class, world);
}

#[test]
fn cosmos_world_entries_reject_a_forged_non_null_handle() {
    // A non-null address this process never allocated: aligned, so only the
    // liveness pre-check can refuse it (a misaligned one is blanked by the
    // alignment gate before the registry is even probed).
    let forged: i64 = 0x0001_0000;
    let class = std::ptr::null_mut();
    let dt = 1.0 / 60.0;

    // Void entry with a silent C null path: the guard's own report survives, so
    // a forged handle can never free or write through a wild address.
    mps::cosmosWorldDestroy(test_env(), class, forged);
    assert_eq!(
        last_error_code(),
        ERR_INVALID_ARGUMENT,
        "a forged world handle must be refused, not freed or dereferenced"
    );

    // Entry whose C null path is silent too: the documented -1 sentinel and the
    // guard's ERR_INVALID_ARGUMENT.
    let moon = mps::cosmosWorldAddMoon(test_env(), class, forged, 0);
    assert_eq!(moon, -1, "a forged world handle must not register anything");
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    // Entries whose C null path reports ERR_NULL_POINTER itself: the guard
    // blanks the forged value, the C entry then names the null it received.
    // Either way the answer is an error code and the entry's own failure
    // sentinel, never a crash.
    let stepped = mps::cosmosWorldStep(test_env(), class, forged, dt);
    assert_eq!(stepped, -2, "a forged world handle must not advance a step");
    // This one entry still casts its world natively (its module is outside the
    // guarded set), so the refusal is `mps-cosmos`' own registry classify -
    // an error code either way, which is the point of the assertion.
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    let arena = mps::cosmosWorldCreateSharedArena(test_env(), class, forged, 8, 8, 0, 0);
    assert_eq!(arena, 0, "a forged world handle must not create an arena");
    assert_eq!(last_error_code(), ERR_NULL_POINTER);
}

#[test]
fn cosmos_builder_entries_reject_a_forged_non_null_handle() {
    let forged: i64 = 0x0001_0000;
    let class = std::ptr::null_mut();

    // The JNI-side borrow never reaches the C boundary: the guard reports and
    // the entry returns without writing through the address.
    mps::cosmosBuilderSetLinearDamping(test_env(), class, forged, 0.5);
    assert_eq!(
        last_error_code(),
        ERR_INVALID_ARGUMENT,
        "a forged builder handle must be refused, not written through"
    );

    // The in-place rewrite entry: with the pointer blanked it takes the C
    // entry's documented null path instead of reading the wild address.
    mps::cosmosBuilderLockTranslations(test_env(), class, forged);
    assert_eq!(
        last_error_code(),
        ERR_NULL_POINTER,
        "the C null path must report the blanked builder handle"
    );
}

#[test]
fn checked_handles_keep_valid_world_and_builder_handles_working() {
    // The other half of the contract: the guard must not change a single
    // success path. A live world and a live builder go through the very same
    // entries the forged-handle tests above refuse.
    let class = std::ptr::null_mut();
    let dt = 1.0 / 60.0;

    let world = mps::cosmosWorldCreate(test_env(), class, dt, 4, 0, 0, 1, 0.0);
    assert!(world > 0, "world creation must succeed");

    let moon = mps::cosmosWorldAddMoon(test_env(), class, world, 0);
    assert!(moon >= 0, "a live world must still accept a moon source");

    let builder =
        mps::cosmosSatelliteBuilder(test_env(), class, 1.0, 0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.5);
    assert!(builder > 0, "builder allocation must succeed");
    mps::cosmosBuilderSetLinearDamping(test_env(), class, builder, 0.0);
    mps::cosmosBuilderLockTranslations(test_env(), class, builder);

    let body = mps::cosmosWorldInsertBody(test_env(), class, world, builder);
    assert!(
        body > 0,
        "a live builder must still insert into a live world"
    );

    for _ in 0..60 {
        assert!(
            mps::cosmosWorldStep(test_env(), class, world, dt) > 0,
            "every step must be accepted"
        );
    }

    let mut translation = Vec3 {
        x: f64::NAN,
        y: f64::NAN,
        z: f64::NAN,
    };
    let wrote = mps::cosmosBodyTranslationOut(
        test_env(),
        class,
        world,
        body,
        &mut translation as *mut Vec3 as i64,
    );
    assert_eq!(wrote, 1, "the inserted body must be readable back");
    assert!(
        translation.x.is_finite(),
        "the stepped position must stay finite"
    );

    // A null output never touches the JVM. Preserve lookup errors before checking the copy.
    let source = mps::cosmosWorldAddCelestial(test_env(), class, world, 0, 0);
    assert!(source >= 0);
    let read_null = |index| {
        last_error_clear();
        let rc = mps::cosmosWorldCelestialRootPosition(
            test_env(),
            class,
            world,
            index,
            std::ptr::null_mut(),
        );
        (rc, last_error_code())
    };
    let missing = read_null(i32::MAX);
    let invalid_output = read_null(source);
    mps::cosmosWorldDestroy(test_env(), class, world);

    let lookup_error = mps_cosmos::ffi::COSMOS_FRAME_WORLD_INCOMPATIBLE;
    assert_eq!(missing, (lookup_error as i32, lookup_error));
    assert_eq!(
        invalid_output,
        (ERR_INVALID_ARGUMENT as i32, ERR_INVALID_ARGUMENT)
    );
}

/// The four core diagnostics entries that were C-only: each must answer the C
/// null-world path (`0`) instead of dereferencing the handle, leave the caller's
/// out-buffer untouched on that path, and then report a live world's real state.
///
/// The mirror half of the test switches the mirror on through its JNI entry, so
/// a read-back that answered from a copy of the counters would keep reporting
/// zero here and the assertion after the step would fail. Taking the state from
/// the same publish is the point of the binding.
#[test]
fn diagnostics_entries_answer_a_null_world_and_read_a_live_one() {
    let class = std::ptr::null_mut();

    // The shape `worldIngressStats` expects: four consecutive `u64` counters.
    let mut counters = [u64::MAX; 4];
    let mut overflow = u64::MAX;

    assert_eq!(
        mps::worldMirrorStats(test_env(), class, 0, &mut overflow as *mut u64 as i64),
        0,
        "a null world has no mirror to report"
    );
    assert_eq!(
        mps::worldIngressStats(test_env(), class, 0, counters.as_mut_ptr() as i64),
        0,
        "a null world has no ingress ring to report"
    );
    assert_eq!(mps::worldIngressPending(test_env(), class, 0), 0);
    assert_eq!(mps::worldArenaRejectedCommands(test_env(), class, 0), 0);
    assert_eq!(
        overflow,
        u64::MAX,
        "the null-world path must not write the overflow word"
    );
    assert_eq!(
        counters,
        [u64::MAX; 4],
        "the null-world path must not write the counters"
    );

    // A null out-buffer is a caller bug this entry names, not a successful fill.
    last_error_clear();
    assert_eq!(mps::worldIngressStats(test_env(), class, 0, 0), 0);
    assert_eq!(
        last_error_code(),
        ERR_NULL_POINTER,
        "a null counter block must be reported, not silently accepted"
    );

    let world = mps::worldCreate(test_env(), class, 0.0, -9.81, 0.0);
    assert_ne!(world, 0, "world creation must succeed");

    // No ring enabled yet: still zero, but this time the four words are written
    // and the return value says so.
    let mut live = [u64::MAX; 4];
    assert_eq!(
        mps::worldIngressStats(test_env(), class, world, live.as_mut_ptr() as i64),
        4,
        "a live world fills all four counters"
    );
    assert_eq!(
        live, [0; 4],
        "an idle ingress ring must report four zero counters"
    );
    assert_eq!(mps::worldIngressPending(test_env(), class, world), 0);
    assert_eq!(mps::worldMirrorStats(test_env(), class, world, 0), 0);
    // No arena exists, so nothing can have been rejected: the entry must answer
    // zero rather than reach for the missing arena.
    assert_eq!(mps::worldArenaRejectedCommands(test_env(), class, world), 0);

    // Enable the mirror through its JNI entry and prove the read-back entry
    // observes that same state: both halves of the binding are exercised.
    let enabled = mps::worldMirrorEnable(test_env(), class, world, 8);
    assert_ne!(enabled, 0, "the mirror must accept an 8-body capacity");
    let body = mps::worldInsertRigidBody(
        test_env(),
        class,
        world,
        mps::rigidBodyBuilderBuild(
            test_env(),
            class,
            mps::rigidBodyBuilderCreate(test_env(), class, 0),
        ),
    );
    assert_ne!(body, 0, "body insertion must succeed");
    mps::worldStep(test_env(), class, world, 1.0 / 60.0);

    let mut published_overflow = u64::MAX;
    assert_eq!(
        mps::worldMirrorStats(
            test_env(),
            class,
            world,
            &mut published_overflow as *mut u64 as i64
        ),
        1,
        "the one inserted body must be carried by the publish"
    );
    assert_eq!(
        published_overflow, 0,
        "an 8-body mirror cannot drop one body"
    );

    mps::worldDestroy(test_env(), class, world);
}

// ---------------------------------------------------------------------------
// Push listeners (s109): the three `MPSNative` entries that hand a Java object
// to the native event slots. They take an `Object` parameter, which the `jni!`
// kind table spells as `JObject<'_>` (see `@ty Object` in
// `crates/mps-jni/src/macros.rs`), so the entries are ordinary
// `jni_e_c!` invocations and the generator-derived guard in
// `jni_signature_consistency` checks their Java signature. This module still
// pins the two things a text scan cannot prove: the exported symbol names
// (linking fails if one is renamed) and the ABI shape of the parameter list.
// Delivery itself needs a live JVM and is covered by the external JDK harness,
// which loads the built `mps.dll`.
// ---------------------------------------------------------------------------

// The exact symbols the Java side resolves. Referencing the unmangled names
// here fails to **link** if one is renamed or removed - the half a text scan
// could not prove.
unsafe extern "system" {
    #[link_name = "Java_org_polaris2023_mps_MPSNative_worldSetCollisionListener"]
    fn exported_world_set_collision_listener() -> usize;
    #[link_name = "Java_org_polaris2023_mps_MPSNative_worldSetContactForceListener"]
    fn exported_world_set_contact_force_listener() -> usize;
    #[link_name = "Java_org_polaris2023_mps_MPSNative_worldClearEventListeners"]
    fn exported_world_clear_event_listeners() -> usize;
}

/// The JNI shape of a listener setter: `(JNIEnv, jclass, long world, Object
/// listener) -> boolean`. The coercions below stop compiling if a parameter
/// type, its order or the return type changes.
#[test]
fn listener_entries_keep_their_jni_parameter_shape() {
    type SetterEntry = for<'env, 'obj> extern "system" fn(
        ljni::JNIEnv<'env>,
        ljni::sys::jclass,
        ljni::sys::jlong,
        JObject<'obj>,
    ) -> ljni::sys::jbyte;
    type ClearEntry = for<'env> extern "system" fn(
        ljni::JNIEnv<'env>,
        ljni::sys::jclass,
        ljni::sys::jlong,
    ) -> ljni::sys::jbyte;

    let collision: SetterEntry = mps::worldSetCollisionListener;
    let contact_force: SetterEntry = mps::worldSetContactForceListener;
    let clear: ClearEntry = mps::worldClearEventListeners;

    assert_eq!(
        exported_world_set_collision_listener as *const () as usize,
        collision as *const () as usize,
        "the collision setter must be exported under its MPSNative JNI name"
    );
    assert_eq!(
        exported_world_set_contact_force_listener as *const () as usize,
        contact_force as *const () as usize,
        "the contact-force setter must be exported under its MPSNative JNI name"
    );
    assert_eq!(
        exported_world_clear_event_listeners as *const () as usize, clear as *const () as usize,
        "the clearing entry must be exported under its MPSNative JNI name"
    );
}

/// The Java types a `(J... )V` descriptor declares, in order.
fn descriptor_parameter_types(signature: &str) -> Vec<&'static str> {
    let body = signature
        .strip_prefix('(')
        .expect("a JNI method descriptor opens with `(`");
    let body = &body[..body
        .find(')')
        .expect("a JNI method descriptor closes its parameter list with `)`")];
    body.chars()
        .map(|code| match code {
            'J' => "long",
            'I' => "int",
            'D' => "double",
            'Z' => "boolean",
            other => panic!("unexpected JNI descriptor code `{other}`"),
        })
        .collect()
}

/// The parameter types of `default void <method>(...)` in a Java fixture.
fn java_parameter_types(source: &str, method: &str) -> Vec<String> {
    let marker = format!("default void {method}(");
    let open = source
        .find(&marker)
        .unwrap_or_else(|| panic!("the fixture declares no `{method}`"))
        + marker.len();
    let close = open
        + source[open..]
            .find(')')
            .expect("the fixture method closes its parameter list");
    source[open..close]
        .split(',')
        .map(|parameter| {
            parameter
                .split_whitespace()
                .next()
                .unwrap_or_default()
                .to_string()
        })
        .filter(|ty| !ty.is_empty())
        .collect()
}

/// The descriptor a listener method is resolved with and the Java declaration
/// the fixture publishes must agree: they are the two halves of one contract,
/// and a mismatch makes registration answer `false` with a `NoSuchMethodError`
/// the host never associates with the interface.
#[test]
fn listener_interface_signatures_match_their_jni_descriptors() {
    assert_eq!(
        descriptor_parameter_types(mps::COLLISION_SIGNATURE),
        ["long", "long", "int"],
        "the collision descriptor must name the two handles and the started flag"
    );
    assert_eq!(
        descriptor_parameter_types(mps::CONTACT_FORCE_SIGNATURE).len(),
        10,
        "the contact-force descriptor must carry two handles plus eight doubles"
    );

    let path = crate::fixture_paths::project_root()
        .join("crates/mps-test/java/recording-events/org/polaris2023/mps/MpsEventListener.java");
    let source = std::fs::read_to_string(&path).unwrap_or_else(|error| {
        panic!(
            "cannot read the listener interface fixture {}: {error}",
            path.display()
        )
    });

    for (method, signature) in [
        ("onCollision", mps::COLLISION_SIGNATURE),
        ("onContactForce", mps::CONTACT_FORCE_SIGNATURE),
    ] {
        assert_eq!(
            java_parameter_types(&source, method),
            descriptor_parameter_types(signature),
            "`{method}` is declared with a parameter list the native descriptor \
             `{signature}` does not match, so registering a listener would fail"
        );
    }
}

/// Null and forged world handles are refused with the established codes, before
/// any JNI reference is created: a null listener on a dead world must not be
/// pinned, registered or leaked.
#[test]
fn listener_entries_reject_null_and_forged_worlds() {
    let class = std::ptr::null_mut();

    last_error_clear();
    assert_eq!(
        mps::worldSetCollisionListener(test_env(), class, 0, JObject::null()),
        0,
        "a null world must be refused"
    );
    assert_eq!(
        last_error_code(),
        ERR_NULL_POINTER,
        "a null world must be reported as ERR_NULL_POINTER"
    );

    last_error_clear();
    assert_eq!(
        mps::worldSetContactForceListener(test_env(), class, 0x0001_0000, JObject::null()),
        0,
        "a forged world must be refused"
    );
    assert_eq!(
        last_error_code(),
        ERR_INVALID_ARGUMENT,
        "a forged handle must be reported as ERR_INVALID_ARGUMENT"
    );

    last_error_clear();
    assert_eq!(
        mps::worldClearEventListeners(test_env(), class, 0),
        0,
        "a null world has no listeners to clear"
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);
}

/// A null listener is the Java spelling of "unregister this kind": on a live
/// world it answers `true` without creating a JNI reference, and leaves the
/// world fully usable.
#[test]
fn listener_entries_clear_on_a_live_world() {
    let class = std::ptr::null_mut();
    let world = mps::worldCreate(test_env(), class, 0.0, -9.81, 0.0);
    assert_ne!(world, 0, "world creation must succeed");

    assert_eq!(
        mps::worldSetCollisionListener(test_env(), class, world, JObject::null()),
        1,
        "a null listener must clear the collision slot"
    );
    assert_eq!(
        mps::worldSetContactForceListener(test_env(), class, world, JObject::null()),
        1,
        "a null listener must clear the contact-force slot"
    );
    assert_eq!(
        mps::worldClearEventListeners(test_env(), class, world),
        1,
        "clearing an empty listener set must still succeed"
    );

    // The world must be untouched by the listener bookkeeping: a body insert and
    // a step still work, and the destroy path (which detaches listeners) returns
    // normally.
    let body = mps::worldInsertRigidBody(
        test_env(),
        class,
        world,
        mps::rigidBodyBuilderBuild(
            test_env(),
            class,
            mps::rigidBodyBuilderCreate(test_env(), class, 0),
        ),
    );
    assert_ne!(body, 0, "body insertion must succeed");
    mps::worldStep(test_env(), class, world, 1.0 / 60.0);

    mps::worldDestroy(test_env(), class, world);
}

#[test]
fn bridge_write_f64_slice_checks_input_layout_and_preserves_failure_sentinels() {
    let class = std::ptr::null_mut();
    let values = [1.25, -2.5, 3.75];
    let canary = [91.25; 5];
    let mut out = canary;

    last_error_clear();
    let written = mps::bridgeWriteF64Slice(
        test_env(),
        class,
        values.as_ptr() as i64,
        values.len() as i32,
        out.as_mut_ptr() as i64,
        3,
    );
    assert_eq!(written, 3, "the aligned input control must succeed");
    assert_eq!(last_error_code(), ERR_OK);
    assert_eq!(&out[..3], &values);
    assert_eq!(&out[3..], &canary[3..], "the tail canary must survive");

    out = canary;
    last_error_clear();
    assert_eq!(
        mps::bridgeWriteF64Slice(test_env(), class, 0, 1, out.as_mut_ptr() as i64, 3),
        0
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);
    assert_eq!(out, canary, "a null input must not write the output");

    last_error_clear();
    assert_eq!(
        mps::bridgeWriteF64Slice(
            test_env(),
            class,
            values.as_ptr() as i64,
            -1,
            out.as_mut_ptr() as i64,
            3,
        ),
        0
    );
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    assert_eq!(out, canary, "a negative count must not write the output");

    let (storage, misaligned) = misaligned_f64_copy(&values);
    let storage_before = storage.clone();
    last_error_clear();
    assert_eq!(
        mps::bridgeWriteF64Slice(
            test_env(),
            class,
            misaligned,
            values.len() as i32,
            out.as_mut_ptr() as i64,
            3,
        ),
        0,
        "valid bytes at base + 1 must still be rejected as misaligned"
    );
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    assert_eq!(storage, storage_before);
    assert_eq!(out, canary, "a misaligned input must not write the output");

    let wrapping = wrapping_address::<f64>();
    assert!((wrapping as *const f64).is_aligned());
    last_error_clear();
    assert_eq!(
        mps::bridgeWriteF64Slice(test_env(), class, wrapping, 2, out.as_mut_ptr() as i64, 3),
        0,
        "an input range that wraps the address space must be refused"
    );
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    assert_eq!(out, canary);

    // On a 32-bit target this count overflows the byte multiplication itself.
    // On a 64-bit target the multiplication succeeds and the same call proves
    // that a large byte count is included in the address-overflow check.
    last_error_clear();
    assert_eq!(
        mps::bridgeWriteF64Slice(
            test_env(),
            class,
            wrapping,
            i32::MAX,
            out.as_mut_ptr() as i64,
            3,
        ),
        0
    );
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    assert_eq!(out, canary);

    // Zero values is the established empty write. The input address is not
    // inspected, including when it is null or deliberately misaligned.
    for empty_values in [0, 1] {
        last_error_clear();
        assert_eq!(
            mps::bridgeWriteF64Slice(
                test_env(),
                class,
                empty_values,
                0,
                out.as_mut_ptr() as i64,
                3,
            ),
            0
        );
        assert_eq!(last_error_code(), ERR_OK);
        assert_eq!(out, canary);
    }
}

type CosmosVec3Out = for<'env> extern "system" fn(
    ljni::JNIEnv<'env>,
    ljni::sys::jclass,
    ljni::sys::jlong,
    ljni::sys::jlong,
    ljni::sys::jlong,
) -> ljni::sys::jint;

fn assert_cosmos_vec3_output_contract(entry: CosmosVec3Out, expected: [f64; 3]) {
    let class = std::ptr::null_mut();
    let world = mps::cosmosWorldCreate(test_env(), class, 1.0 / 60.0, 4, 0, 0, 1, 0.0);
    assert!(world > 0, "world creation must succeed");
    let builder =
        mps::cosmosSatelliteBuilder(test_env(), class, 1.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 0.5);
    assert!(builder > 0, "builder creation must succeed");
    let body = mps::cosmosWorldInsertBody(test_env(), class, world, builder);
    assert!(body > 0, "body insertion must succeed");

    // This is the old, published behaviour: null output is a successful no-op
    // after a valid lookup. Hardening non-null pointers must not change it.
    last_error_clear();
    assert_eq!(entry(test_env(), class, world, body, 0), 1);
    assert_eq!(last_error_code(), ERR_OK);

    let mut storage = [0xA5A5_5A5A_C3C3_3C3Cu64; 5];
    let storage_before = storage;
    let misaligned = unsafe { storage.as_mut_ptr().cast::<u8>().add(1) };
    assert!(!(misaligned as *mut Vec3).is_aligned());
    last_error_clear();
    assert_eq!(
        entry(test_env(), class, world, body, misaligned as i64),
        -1,
        "a misaligned Vec3 output must use the existing failure sentinel"
    );
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    assert_eq!(
        storage, storage_before,
        "the output canary must be untouched"
    );

    let wrapping = wrapping_address::<Vec3>();
    assert!((wrapping as *const Vec3).is_aligned());
    last_error_clear();
    assert_eq!(entry(test_env(), class, world, body, wrapping), -1);
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    let mut out = Vec3 {
        x: f64::NAN,
        y: f64::NAN,
        z: f64::NAN,
    };
    last_error_clear();
    assert_eq!(
        entry(test_env(), class, world, body, &mut out as *mut Vec3 as i64,),
        1,
        "the aligned success control must still write"
    );
    assert_eq!(last_error_code(), ERR_OK);
    assert_eq!([out.x, out.y, out.z], expected);

    mps::cosmosWorldDestroy(test_env(), class, world);
}

#[test]
fn cosmos_body_translation_out_checks_only_non_null_output_layout() {
    assert_cosmos_vec3_output_contract(mps::cosmosBodyTranslationOut, [1.0, 2.0, 3.0]);
}

#[test]
fn cosmos_body_linvel_out_checks_only_non_null_output_layout() {
    assert_cosmos_vec3_output_contract(mps::cosmosBodyLinvelOut, [4.0, 5.0, 6.0]);
}
