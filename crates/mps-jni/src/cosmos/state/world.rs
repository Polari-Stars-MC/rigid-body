//! `cosmos` / `state` / `world`: 43 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::cosmos::support::*;
use crate::prelude::*;

// Set the sun position (reference for the light-pressure direction). A non-finite position is refused with
// ERR_INVALID_ARGUMENT, exactly like the C entry - delegate to it instead of re-implementing the guard.
jni_space!(void cosmosWorldSetSunPosition(long world, double x, double y, double z) {
    mps_cosmos::ffi::cosmos_world_set_sun_position(world as isize as *mut CosmosWorld, v3(x, y, z));
});

// Set the n-body central body (by integer id: 0=Sun,1=Mercury,2=Venus,3=Earth,4=Moon,
// 5=Mars,6=Jupiter,7=Saturn,8=Uranus,9=Neptune). **A negative id clears the central body** - that is the
// only "clear" sentinel; any other id that names no body (e.g. 42) is refused with ERR_INVALID_ARGUMENT
// and the entry returns false, instead of being folded into "clear" while reporting success.
jni_space!(boolean cosmosWorldSetCentralBody(long world, int id) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else {
        er::set_error(er::ERR_NULL_POINTER, "cosmos world is null");
        return Bool::FALSE.0 as jbyte;
    };
    let body = if id < 0 {
        None
    } else {
        match celestial_by_id(id) {
            Some(body) => Some(body),
            None => {
                er::set_error(
                    er::ERR_INVALID_ARGUMENT,
                    "central body id names no celestial body (a negative id clears it)",
                );
                return Bool::FALSE.0 as jbyte;
            }
        }
    };
    w.set_central_body(body);
    Bool::TRUE.0 as jbyte
});

// Set the environmental perturbation configuration of a rigid body (atmospheric drag + solar light pressure + solar-wind dynamic pressure +
// Chandrasekhar dynamical friction -- the 11-parameter extension is the new moonshoot4 interface: the solar-wind and
// dynamical-friction signature is backward compatible, and `..Default::default()` guarantees that zero means off).
// The old Kotlin side used the 9-arg `cosmosWorldSetPerturbation(legacy)`; the added extension parameters go through
// `cosmosWorldSetPerturbationExt` to switch on solar wind / dynamical friction and other extensions explicitly.
jni_space!(boolean cosmosWorldSetPerturbation(
    long world, long body,
    double drag_coefficient, double area, int enable_drag,
    double reflectivity, double optical_area, int enable_solar
) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return Bool::FALSE.0 as jbyte; };
    w.set_perturbation(unpack_handle(body), mps_cosmos::world::PerturbationConfig {
        drag_coefficient, area, enable_drag: enable_drag != 0,
        reflectivity, optical_area, enable_solar: enable_solar != 0,
        ..Default::default()
    });
    Bool::TRUE.0 as jbyte
});

// Extended form: switches on all 4 kinds of environmental perturbation force (see also cosmos_world_set_perturbation).
// The legacy version had only atmospheric drag and light pressure; this adds solar-wind dynamic pressure and Chandrasekhar dynamical friction).
jni_space!(boolean cosmosWorldSetPerturbationExt(
    long world, long body,
    double drag_coefficient, double area, int enable_drag,
    double reflectivity, double optical_area, int enable_solar,
    double solar_wind_proton_density, double solar_wind_speed,
    double solar_wind_area, int enable_solar_wind,
    double friction_background_density, double friction_coulomb_log,
    int enable_dynamical_friction
) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return Bool::FALSE.0 as jbyte; };
    w.set_perturbation(unpack_handle(body), mps_cosmos::world::PerturbationConfig {
        drag_coefficient, area, enable_drag: enable_drag != 0,
        reflectivity, optical_area, enable_solar: enable_solar != 0,
        solar_wind_proton_density, solar_wind_speed, solar_wind_area,
        enable_solar_wind: enable_solar_wind != 0,
        friction_background_density, friction_coulomb_log,
        enable_dynamical_friction: enable_dynamical_friction != 0,
        enable_eclipse: false,
        enable_tidal: false,
        love_number_k2: 0.299,
        tidal_q: 12.0,
        tidal_radius: 0.0,
    });
    Bool::TRUE.0 as jbyte
});

// Enable the optional solar-activity (F10.7) modulation of the atmospheric density the drag path
// uses: rho * exp(alpha * (f107 - f107Ref)). Applies to both integration paths (they read the same
// world slot) and is off by default - a world that never calls this keeps the mean density, bit for
// bit. `alpha == 0` is legal and means "no modulation"; a non-finite argument, or a factor that
// would not stay finite and positive, is refused with ERR_INVALID_ARGUMENT and returns false,
// exactly like the C entry - delegate to it instead of re-implementing the guard.
jni_space!(boolean cosmosWorldSetSpaceWeather(long world, double f107, double f107Ref, double alpha) {
    mps_cosmos::ffi::cosmos_world_set_space_weather(
        world as isize as *mut CosmosWorld, f107, f107Ref, alpha,
    ) as jbyte
});

// Read the body mass (kg). `NaN` means an invalid handle.
jni_space!(double cosmosBodyMass(long world, long body) {
    let w = unsafe { (world as *const CosmosWorld).as_ref() };
    let Some(w) = w else { return f64::NAN; };
    w.body_mass(unpack_handle(body)).unwrap_or(f64::NAN)
});

// Current number of dynamic rigid bodies.
jni_space!(int cosmosWorldDynamicBodyCount(long world) {
    let w = unsafe { (world as *const CosmosWorld).as_ref() };
    let Some(w) = w else { return 0; };
    w.dynamic_body_count() as jint
});

// =========================================================================
// Cosmos Radio -- interstellar radio propagation (attached to the CosmosWorld)
//
// Reflector body positions are provided by the cosmos world's own rigid bodies (f64, no Java copies); transceiver
// state and signals are submitted in bulk by Java through native memory buffers; propagation results are read back in bulk.
// Every `cosmosWorldStep` advances one radio round at its tail.
// =========================================================================
// Enable the radio sub-world (idempotent).
jni_space!(boolean cosmosWorldEnableRadio(long world) {
    mps_cosmos::ffi::cosmos_world_enable_radio(world as isize as *mut CosmosWorld) as jbyte
});

// Query whether it is enabled.
jni_space!(boolean cosmosWorldRadioEnabled(long world) {
    mps_cosmos::ffi::cosmos_world_radio_enabled(world as isize as *const CosmosWorld) as jbyte
});

// Set the radio wave speed (m/s). Java calls it once after building the cosmos world.
jni_space!(boolean cosmosWorldRadioSetWaveSpeed(long world, double speed) {
    mps_cosmos::ffi::cosmos_world_radio_set_wave_speed(world as isize as *mut CosmosWorld, speed) as jbyte
});

// Read back the current radio wave speed (m/s).
jni_space!(double cosmosWorldRadioWaveSpeed(long world) {
    mps_cosmos::ffi::cosmos_world_radio_wave_speed(world as isize as *const CosmosWorld)
});

// Take this round's propagation results: `out` points to `capacity * 4` f64s; returns the actual count.
jni_space!(int cosmosWorldRadioTakeResults(long world, long out, int capacity) {
    mps_cosmos::ffi::cosmos_world_radio_take_results(
        world as isize as *mut CosmosWorld,
        out as isize as *mut f64,
        u32_from_jint(capacity),
    ) as jint
});

// Set the frame angular velocity (0 = stop spinning). Returns 0 = success, otherwise a COSMOS_FRAME_* code.
jni_space!(int cosmosFrameSetAngularVelocity(long world, int frame, double wx, double wy, double wz) {
    mps_cosmos::ffi::cosmos_frame_set_angular_velocity(
        world as isize as *mut CosmosWorld, frame as u32, wx, wy, wz,
    ) as jint
});

// Set the frame orientation relative to its parent frame (quaternion qi,qj,qk,qw).
jni_space!(int cosmosFrameSetRotation(long world, int frame, double qi, double qj, double qk, double qw) {
    mps_cosmos::ffi::cosmos_frame_set_rotation(
        world as isize as *mut CosmosWorld, frame as u32, qi, qj, qk, qw,
    ) as jint
});

// Multi-star barycenter: set the frame origin to the mass-weighted centroid of several mass points.
// members is a flat [x,y,z,mass, ...] (groups of 4 f64); the coordinates are expressed in the parent frame.
jni_space!(int cosmosFrameSetBarycenter(long world, int frame, long members, int member_count) {
    mps_cosmos::ffi::cosmos_frame_set_barycenter(
        world as isize as *mut CosmosWorld, frame as u32,
        pm::<f64>(members), checked_u32_from_jint(member_count),
    ) as jint
});

// Read the hierarchy level declared by the frame; -1 if undeclared, -2 if the frame does not exist.
jni_space!(int cosmosFrameLevel(long world, int frame) {
    mps_cosmos::ffi::cosmos_frame_level(world as isize as *const CosmosWorld, frame as u32) as jint
});

// The frame's **human-readable name** (galaxy name / star-domain name / ...). It enters no computation and only serves diagnostics and archives
// (see §7); the Java side uses `String` directly instead of hand-rolling UTF-8 byte arrays.
jni_e_c!(int cosmosFrameSetName(env _env, class _class, long world, int frame, String name) {
    // Java `null` = clear the name, synonymous with `NULL` / length 0 on the C side. `null` and
    // "conversion failed" must **not** be merged into one check: the former is a legal intent, the latter must report an error, otherwise malformed input would silently clear the name.
    if name.is_null() {
        return mps_cosmos::ffi::cosmos_frame_set_name(
            world as isize as *mut CosmosWorld, frame as u32, std::ptr::null(), 0,
        ) as jint;
    }
    let Some(text) = crate::helper::jstring_to_string(_env, name) else {
        er::set_error(er::ERR_INVALID_ARGUMENT, "frame name is not a valid Java string");
        return er::ERR_INVALID_ARGUMENT as jint;
    };
    mps_cosmos::ffi::cosmos_frame_set_name(
        world as isize as *mut CosmosWorld, frame as u32, text.as_ptr(), text.len() as u32,
    ) as jint
});

// Read the frame name: the two-phase form (ask the length, then fetch) is hidden on the Java side, which gets a `String` directly.
// No name or frame not found -> `null` (Java's null expresses "absent" naturally).
jni_e_c!(String cosmosFrameName(env _env, class _class, long world, int frame) {
    let world = world as isize as *const CosmosWorld;
    let len = mps_cosmos::ffi::cosmos_frame_name_len(world, frame as u32);
    if len <= 0 {
        return std::ptr::null_mut();
    }
    let mut buf = vec![0u8; len as usize];
    let written = mps_cosmos::ffi::cosmos_frame_name_out(
        world, frame as u32, buf.as_mut_ptr(), len as u32,
    );
    if written != len {
        return std::ptr::null_mut();
    }
    match std::str::from_utf8(&buf) {
        Ok(text) => _env.new_string(text)
            .map(|value| value.as_raw())
            .unwrap_or(std::ptr::null_mut()),
        Err(_) => std::ptr::null_mut(),
    }
});

// Comet capture / escape: reparent a framed body across frames (position via NCA, velocity rebased).
// Returns 0 = success, otherwise a COSMOS_FRAME_* code (failure changes no state).
jni_space!(int cosmosBodyReparentFrame(long world, long body, int new_frame) {
    mps_cosmos::ffi::cosmos_body_reparent_frame(
        world as isize as *mut CosmosWorld, body as u64, new_frame as u32,
    ) as jint
});

jni_space!(int cosmosDomainDefaultEdgeExp() {
    mps_cosmos::ffi::cosmos_domain_default_edge_exp() as jint
});

// Lifecycle: register / unload / load / query.
jni_space!(int cosmosDomainRegister(long world, int frame) {
    mps_cosmos::ffi::cosmos_domain_register(world as isize as *mut CosmosWorld, frame as u32) as jint
});

jni_space!(int cosmosDomainUnload(long world, int frame) {
    mps_cosmos::ffi::cosmos_domain_unload(world as isize as *mut CosmosWorld, frame as u32) as jint
});

jni_space!(int cosmosDomainIsLoaded(long world, int frame) {
    mps_cosmos::ffi::cosmos_domain_is_loaded(world as isize as *const CosmosWorld, frame as u32) as jint
});

jni_space!(int cosmosDomainLoadedCount(long world) {
    mps_cosmos::ffi::cosmos_domain_loaded_count(world as isize as *const CosmosWorld) as jint
});

jni_space!(int cosmosDomainUnloadedCount(long world) {
    mps_cosmos::ffi::cosmos_domain_unloaded_count(world as isize as *const CosmosWorld) as jint
});

// File archive (see §7): path is an **absolute file path** (UTF-8 byte string).
// Relative paths are rejected (1013): a relative path drifts with the host working directory, so unloading the same domain twice could
// land in different files. Missing directories are created automatically and writes are atomic.
jni_e_c!(int cosmosDomainArchive(env _env, class _class, long world, int frame, byte_array path) {
    let Some(bytes) = jbytearray_to_array(&_env, path) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_domain_archive(
        world as isize as *mut CosmosWorld, frame as u32, bytes.as_ptr(), bytes.len() as u32,
    ) as jint
});

// Universe timestamp: the simulation time axis shared by the whole world.
jni_space!(long cosmosWorldTime(long world) {
    mps_cosmos::ffi::cosmos_world_time(world as isize as *const CosmosWorld)
});

jni_space!(int cosmosWorldSetTime(long world, long micros) {
    mps_cosmos::ffi::cosmos_world_set_time(world as isize as *mut CosmosWorld, micros) as jint
});

jni_space!(int cosmosWorldRegisterStellarGravity(long world, int n) {
    mps_cosmos::ffi::cosmos_world_register_stellar_gravity(
        world as isize as *mut CosmosWorld,
        n as u32,
    ) as jint
});

// Look up a frame by name (returns the frame number, 0 = not found). The name is passed as byte[], consistent with the existing string entries.
jni_e_c!(int cosmosFrameByName(env _env, class _class, long world, byte_array name) {
    let Some(bytes) = jbytearray_to_array(&_env, name) else {
        return 0;
    };
    mps_cosmos::ffi::cosmos_frame_by_name(
        world as isize as *const CosmosWorld,
        bytes.as_ptr(),
        bytes.len() as u32,
    ) as jint
});

jni_space!(int cosmosWorldCelestialCount(long world) {
    mps_cosmos::ffi::cosmos_world_celestial_count(world as isize as *const CosmosWorld) as jint
});

jni_space!(int cosmosWorldRegisterExoplanetGravity(long world) {
    mps_cosmos::ffi::cosmos_world_register_exoplanet_gravity(
        world as isize as *mut CosmosWorld,
    ) as jint
});

// Write the position of a celestial gravity source in the **root frame** into `out` (3 doubles, xyz). Returns 0 = success.
jni_e_c!(int cosmosWorldCelestialRootPosition(env _env, class _class, long world, int index,
        double_array out) {
    // 3 f64s on the stack, avoiding reliance on the direct address of a Java array.
    let mut buf = [0.0f64; 3];
    let rc = mps_cosmos::ffi::cosmos_world_celestial_root_position(
        world as isize as *const CosmosWorld,
        index as u32,
        buf.as_mut_ptr(),
    );
    if rc == 0 {
        crate::helper::jdoublearray_set(&_env, out, &buf);
    }
    rc as jint
});

// Register a rigid body under frame, with the in-frame coordinates supplied directly by the caller (the correct entry point for multi-scale scenes).
jni_space!(int cosmosBodyAssignFrameLocal(long world, long body, int frame, double lx, double ly, double lz) {
    mps_cosmos::ffi::cosmos_body_assign_frame_local(
        world as isize as *mut CosmosWorld, body as u64, frame as u32, lx, ly, lz,
    ) as jint
});

// Frame id the body belongs to (starting at 1); returns 0 when it carries no frame.
jni_space!(int cosmosBodyFrameId(long world, long body) {
    mps_cosmos::ffi::cosmos_body_frame_id(world as isize as *const CosmosWorld, body as u64) as jint
});

// Number of framed rigid bodies.
jni_space!(int cosmosWorldFramedBodyCount(long world) {
    mps_cosmos::ffi::cosmos_world_framed_body_count(world as isize as *const CosmosWorld) as jint
});

// Number of frames (including the root frame).
jni_space!(int cosmosWorldFrameCount(long world) {
    mps_cosmos::ffi::cosmos_world_frame_count(world as isize as *const CosmosWorld) as jint
});

// Displacement between two bodies (computed in the nearest common ancestor). Returns 0 = success, otherwise a COSMOS_FRAME_* code.
jni_space!(int cosmosSeparationBetweenBodies(long world, long a, long b, long out_xyz) {
    mps_cosmos::ffi::cosmos_separation_between_bodies(
        world as isize as *const CosmosWorld, a as u64, b as u64, pm::<f64>(out_xyz),
    ) as jint
});

// ── Frame-state export / replay ─────────────────────────────────────
// How many slots one scope entry occupies (16, `SCOPE_SLOTS` in `mps_cosmos::frame_replay`: from v4 the
// last 4 slots carry the sector block metadata) and how many one attach entry occupies (8).
jni_space!(int cosmosFrameScopeSlots() {
    mps_cosmos::ffi::cosmos_frame_scope_slots() as jint
});

// How many f64 slots one universe-domain entry occupies (the v5 segment of §7).
jni_space!(int cosmosFrameDomainSlots() {
    mps_cosmos::ffi::cosmos_frame_domain_slots() as jint
});

// Number of frames in a recording blob (0 = too short/corrupt). Pairs with cosmosWorldRestoreRecording.
jni_space!(int cosmosRecordingFrameCount(long blob, int items) {
    mps_cosmos::ffi::cosmos_recording_frame_count(
        pm::<f64>(blob), items as u32,
    ) as jint
});

// Get the arena base address (returns 0 without an arena). The address source for Java to map a `ByteBuffer`.
jni_space!(long cosmosWorldGetSharedArenaAddress(long world) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_address(world as isize as *const CosmosWorld) as jlong
});

// Get the total arena byte size (returns 0 without an arena). The capacity source for Java to map a `ByteBuffer`.
jni_space!(long cosmosWorldGetSharedArenaSize(long world) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_size(world as isize as *const CosmosWorld) as jlong
});

// Number of physical segments the arena is split into (0 without an arena).
jni_space!(long cosmosWorldGetSharedArenaSegmentCount(long world) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_segment_count(world as isize as *const CosmosWorld) as jlong
});

// Address of arena segment `index` (0 when out of range). Map one buffer per segment.
jni_space!(long cosmosWorldGetSharedArenaSegmentAddress(long world, int index) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_segment_address(
        world as isize as *const CosmosWorld, index as u32,
    ) as jlong
});

// Size in bytes of arena segment `index` (never above MPS_COSMOS_ARENA_SEGMENT_BYTES).
jni_space!(long cosmosWorldGetSharedArenaSegmentSize(long world, int index) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_segment_size(
        world as isize as *const CosmosWorld, index as u32,
    ) as jlong
});

// Logical arena offset segment `index` starts at: resolves any logical offset to its segment.
jni_space!(long cosmosWorldGetSharedArenaSegmentLogicalStart(long world, int index) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_segment_logical_start(
        world as isize as *const CosmosWorld, index as u32,
    ) as jlong
});

// First body slot held by segment `index` (4294967295 = the segment holds no body slot).
jni_space!(long cosmosWorldGetSharedArenaSegmentBodyBase(long world, int index) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_segment_body_base(
        world as isize as *const CosmosWorld, index as u32,
    ) as jlong
});

// Number of body slots segment `index` holds.
jni_space!(long cosmosWorldGetSharedArenaSegmentBodyCapacity(long world, int index) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_segment_body_capacity(
        world as isize as *const CosmosWorld, index as u32,
    ) as jlong
});

// First body whose handle-map entry segment `index` holds (4294967295 = none).
jni_space!(long cosmosWorldGetSharedArenaSegmentHandleBase(long world, int index) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_segment_handle_base(
        world as isize as *const CosmosWorld, index as u32,
    ) as jlong
});

// Number of handle-map entries segment `index` holds.
jni_space!(long cosmosWorldGetSharedArenaSegmentHandleCapacity(long world, int index) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_segment_handle_capacity(
        world as isize as *const CosmosWorld, index as u32,
    ) as jlong
});
