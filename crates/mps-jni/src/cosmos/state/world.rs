//! `cosmos` / `state` / `world`: 57 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::cosmos::support::*;
use crate::prelude::*;

// Set the sun position (reference for the light-pressure direction). A non-finite position is refused with
// ERR_INVALID_ARGUMENT, exactly like the C entry - delegate to it instead of re-implementing the guard.
jni_space!(void cosmosWorldSetSunPosition(long world, double x, double y, double z) {
    mps_cosmos::ffi::cosmos_world_set_sun_position(cw(world), v3(x, y, z));
});

// Set the n-body central body (by integer id: 0=Sun,1=Mercury,2=Venus,3=Earth,4=Moon,
// 5=Mars,6=Jupiter,7=Saturn,8=Uranus,9=Neptune). **A negative id clears the central body** - that is the
// only "clear" sentinel; any other id that names no body (e.g. 42) is refused with ERR_INVALID_ARGUMENT
// and the entry returns false, instead of being folded into "clear" while reporting success.
jni_space!(boolean cosmosWorldSetCentralBody(long world, int id) {
    let Some(w) = world_mut(world) else {
        if world == 0 {
            er::set_error(er::ERR_NULL_POINTER, "cosmos world is null");
        }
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
    let Some(w) = world_mut(world) else { return Bool::FALSE.0 as jbyte; };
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
    let Some(w) = world_mut(world) else { return Bool::FALSE.0 as jbyte; };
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
        cw(world), f107, f107Ref, alpha,
    ) as jbyte
});

// Read the body mass (kg). `NaN` means an invalid handle.
jni_space!(double cosmosBodyMass(long world, long body) {
    let Some(w) = world_ref(world) else { return f64::NAN; };
    w.body_mass(unpack_handle(body)).unwrap_or(f64::NAN)
});

// Current number of dynamic rigid bodies.
jni_space!(int cosmosWorldDynamicBodyCount(long world) {
    let Some(w) = world_ref(world) else { return 0; };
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
    mps_cosmos::ffi::cosmos_world_enable_radio(cw(world)) as jbyte
});

// Query whether it is enabled.
jni_space!(boolean cosmosWorldRadioEnabled(long world) {
    mps_cosmos::ffi::cosmos_world_radio_enabled(cwc(world)) as jbyte
});

// Set the radio wave speed (m/s). Java calls it once after building the cosmos world.
jni_space!(boolean cosmosWorldRadioSetWaveSpeed(long world, double speed) {
    mps_cosmos::ffi::cosmos_world_radio_set_wave_speed(cw(world), speed) as jbyte
});

// Read back the current radio wave speed (m/s).
jni_space!(double cosmosWorldRadioWaveSpeed(long world) {
    mps_cosmos::ffi::cosmos_world_radio_wave_speed(cwc(world))
});

// Take this round's propagation results: `out` points to `capacity * 4` f64s; returns the actual count.
jni_space!(int cosmosWorldRadioTakeResults(long world, long out, int capacity) {
    mps_cosmos::ffi::cosmos_world_radio_take_results(
        cw(world),
        out as isize as *mut f64,
        u32_from_jint(capacity),
    ) as jint
});

// Set the frame angular velocity (0 = stop spinning). Returns 0 = success, otherwise a COSMOS_FRAME_* code.
jni_space!(int cosmosFrameSetAngularVelocity(long world, int frame, double wx, double wy, double wz) {
    mps_cosmos::ffi::cosmos_frame_set_angular_velocity(
        cw(world), frame as u32, wx, wy, wz,
    ) as jint
});

// Set the frame orientation relative to its parent frame (quaternion qi,qj,qk,qw).
jni_space!(int cosmosFrameSetRotation(long world, int frame, double qi, double qj, double qk, double qw) {
    mps_cosmos::ffi::cosmos_frame_set_rotation(
        cw(world), frame as u32, qi, qj, qk, qw,
    ) as jint
});

// Multi-star barycenter: set the frame origin to the mass-weighted centroid of several mass points.
// members is a flat [x,y,z,mass, ...] (groups of 4 f64); the coordinates are expressed in the parent frame.
jni_space!(int cosmosFrameSetBarycenter(long world, int frame, long members, int member_count) {
    mps_cosmos::ffi::cosmos_frame_set_barycenter(
        cw(world), frame as u32,
        pm::<f64>(members), checked_u32_from_jint(member_count),
    ) as jint
});

// Read the hierarchy level declared by the frame; -1 if undeclared, -2 if the frame does not exist.
jni_space!(int cosmosFrameLevel(long world, int frame) {
    mps_cosmos::ffi::cosmos_frame_level(cwc(world), frame as u32) as jint
});

// The frame's **human-readable name** (galaxy name / star-domain name / ...). It enters no computation and only serves diagnostics and archives
// (see §7); the Java side uses `String` directly instead of hand-rolling UTF-8 byte arrays.
jni_e_c!(int cosmosFrameSetName(env _env, class _class, long world, int frame, String name) {
    // Java `null` = clear the name, synonymous with `NULL` / length 0 on the C side. `null` and
    // "conversion failed" must **not** be merged into one check: the former is a legal intent, the latter must report an error, otherwise malformed input would silently clear the name.
    if name.is_null() {
        return mps_cosmos::ffi::cosmos_frame_set_name(
            cw(world), frame as u32, std::ptr::null(), 0,
        ) as jint;
    }
    let Some(text) = crate::helper::jstring_to_string(_env, name) else {
        er::set_error(er::ERR_INVALID_ARGUMENT, "frame name is not a valid Java string");
        return er::ERR_INVALID_ARGUMENT as jint;
    };
    mps_cosmos::ffi::cosmos_frame_set_name(
        cw(world), frame as u32, text.as_ptr(), text.len() as u32,
    ) as jint
});

// Read the frame name: the two-phase form (ask the length, then fetch) is hidden on the Java side, which gets a `String` directly.
// No name or frame not found -> `null` (Java's null expresses "absent" naturally).
jni_e_c!(String cosmosFrameName(env _env, class _class, long world, int frame) {
    let world = cwc(world);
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
        cw(world), body as u64, new_frame as u32,
    ) as jint
});

jni_space!(int cosmosDomainDefaultEdgeExp() {
    mps_cosmos::ffi::cosmos_domain_default_edge_exp() as jint
});

// Lifecycle: register / unload / load / query.
jni_space!(int cosmosDomainRegister(long world, int frame) {
    mps_cosmos::ffi::cosmos_domain_register(cw(world), frame as u32) as jint
});

jni_space!(int cosmosDomainUnload(long world, int frame) {
    mps_cosmos::ffi::cosmos_domain_unload(cw(world), frame as u32) as jint
});

jni_space!(int cosmosDomainIsLoaded(long world, int frame) {
    mps_cosmos::ffi::cosmos_domain_is_loaded(cwc(world), frame as u32) as jint
});

jni_space!(int cosmosDomainLoadedCount(long world) {
    mps_cosmos::ffi::cosmos_domain_loaded_count(cwc(world)) as jint
});

jni_space!(int cosmosDomainUnloadedCount(long world) {
    mps_cosmos::ffi::cosmos_domain_unloaded_count(cwc(world)) as jint
});

// File archive (see §7): path is an **absolute file path** (UTF-8 byte string).
// Relative paths are rejected (1013): a relative path drifts with the host working directory, so unloading the same domain twice could
// land in different files. Missing directories are created automatically and writes are atomic.
jni_e_c!(int cosmosDomainArchive(env _env, class _class, long world, int frame, byte_array path) {
    let Some(bytes) = jbytearray_to_array(&_env, path) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_domain_archive(
        cw(world), frame as u32, bytes.as_ptr(), bytes.len() as u32,
    ) as jint
});

// Universe timestamp: the simulation time axis shared by the whole world.
jni_space!(long cosmosWorldTime(long world) {
    mps_cosmos::ffi::cosmos_world_time(cwc(world))
});

jni_space!(int cosmosWorldSetTime(long world, long micros) {
    mps_cosmos::ffi::cosmos_world_set_time(cw(world), micros) as jint
});

// Register the catalogue's stars as gravity sources: `n` is the count of the nearest ones to
// register, and `0` means all of them. That makes `0` a meaningful value, so a negative Java `int`
// cannot be folded into it the way `checked_u32_from_jint` would (it substitutes 0): it is refused
// here with ERR_INVALID_ARGUMENT and no source is registered, before the C entry's `u32` sees it.
jni_space!(int cosmosWorldRegisterStellarGravity(long world, int n) {
    if n < 0 {
        er::set_error(
            er::ERR_INVALID_ARGUMENT,
            "the star count must not be negative (0 means all stars)",
        );
        return er::ERR_INVALID_ARGUMENT as jint;
    }
    mps_cosmos::ffi::cosmos_world_register_stellar_gravity(
        cw(world),
        n as u32,
    ) as jint
});

// Look up a frame by name (returns the frame number, 0 = not found). The name is passed as byte[], consistent with the existing string entries.
jni_e_c!(int cosmosFrameByName(env _env, class _class, long world, byte_array name) {
    let Some(bytes) = jbytearray_to_array(&_env, name) else {
        return 0;
    };
    mps_cosmos::ffi::cosmos_frame_by_name(
        cwc(world),
        bytes.as_ptr(),
        bytes.len() as u32,
    ) as jint
});

jni_space!(int cosmosWorldCelestialCount(long world) {
    mps_cosmos::ffi::cosmos_world_celestial_count(cwc(world)) as jint
});

jni_space!(int cosmosWorldRegisterExoplanetGravity(long world) {
    mps_cosmos::ffi::cosmos_world_register_exoplanet_gravity(
        cw(world),
    ) as jint
});

// Write the position of a celestial gravity source in the **root frame** into `out` (3 doubles, xyz). Returns 0 = success.
jni_e_c!(int cosmosWorldCelestialRootPosition(env _env, class _class, long world, int index,
        double_array out) {
    // 3 f64s on the stack, avoiding reliance on the direct address of a Java array.
    let mut buf = [0.0f64; 3];
    let rc = mps_cosmos::ffi::cosmos_world_celestial_root_position(
        cwc(world),
        index as u32,
        buf.as_mut_ptr(),
    );
    if rc == 0 && !crate::helper::jdoublearray_set(&_env, out, &buf) {
        er::set_error(
            er::ERR_INVALID_ARGUMENT,
            "out must be a non-null Java double[] with at least 3 elements",
        );
        return er::ERR_INVALID_ARGUMENT as jint;
    }
    rc as jint
});

// Register a rigid body under frame, with the in-frame coordinates supplied directly by the caller (the correct entry point for multi-scale scenes).
jni_space!(int cosmosBodyAssignFrameLocal(long world, long body, int frame, double lx, double ly, double lz) {
    mps_cosmos::ffi::cosmos_body_assign_frame_local(
        cw(world), body as u64, frame as u32, lx, ly, lz,
    ) as jint
});

// Frame id the body belongs to (starting at 1); returns 0 when it carries no frame.
jni_space!(int cosmosBodyFrameId(long world, long body) {
    mps_cosmos::ffi::cosmos_body_frame_id(cwc(world), body as u64) as jint
});

// Number of framed rigid bodies.
jni_space!(int cosmosWorldFramedBodyCount(long world) {
    mps_cosmos::ffi::cosmos_world_framed_body_count(cwc(world)) as jint
});

// Number of frames (including the root frame).
jni_space!(int cosmosWorldFrameCount(long world) {
    mps_cosmos::ffi::cosmos_world_frame_count(cwc(world)) as jint
});

// Displacement between two bodies (computed in the nearest common ancestor). Returns 0 = success, otherwise a COSMOS_FRAME_* code.
jni_space!(int cosmosSeparationBetweenBodies(long world, long a, long b, long out_xyz) {
    mps_cosmos::ffi::cosmos_separation_between_bodies(
        cwc(world), a as u64, b as u64, pm::<f64>(out_xyz),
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
// `items` is the length of the caller's blob, and the C entry turns it into a `&[f64]` of exactly
// that many slots (`slice::from_raw_parts`), so a negative Java `int` must never reach it: an
// `as u32` cast would build a 4-billion-element slice over whatever follows the blob. A negative
// count is refused with ERR_INVALID_ARGUMENT and the "no frames" answer.
jni_space!(int cosmosRecordingFrameCount(long blob, int items) {
    mps_cosmos::ffi::cosmos_recording_frame_count(
        pm::<f64>(blob), checked_u32_from_jint(items),
    ) as jint
});

// Get the arena base address (returns 0 without an arena). The address source for Java to map a `ByteBuffer`.
jni_space!(long cosmosWorldGetSharedArenaAddress(long world) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_address(cwc(world)) as jlong
});

// Get the total arena byte size (returns 0 without an arena). The capacity source for Java to map a `ByteBuffer`.
jni_space!(long cosmosWorldGetSharedArenaSize(long world) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_size(cwc(world)) as jlong
});

// Number of physical segments the arena is split into (0 without an arena).
jni_space!(long cosmosWorldGetSharedArenaSegmentCount(long world) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_segment_count(cwc(world)) as jlong
});

// Address of arena segment `index` (0 when out of range). Map one buffer per segment.
jni_space!(long cosmosWorldGetSharedArenaSegmentAddress(long world, int index) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_segment_address(
        cwc(world), index as u32,
    ) as jlong
});

// Size in bytes of arena segment `index` (never above MPS_COSMOS_ARENA_SEGMENT_BYTES).
jni_space!(long cosmosWorldGetSharedArenaSegmentSize(long world, int index) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_segment_size(
        cwc(world), index as u32,
    ) as jlong
});

// Logical arena offset segment `index` starts at: resolves any logical offset to its segment.
jni_space!(long cosmosWorldGetSharedArenaSegmentLogicalStart(long world, int index) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_segment_logical_start(
        cwc(world), index as u32,
    ) as jlong
});

// First body slot held by segment `index` (4294967295 = the segment holds no body slot).
jni_space!(long cosmosWorldGetSharedArenaSegmentBodyBase(long world, int index) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_segment_body_base(
        cwc(world), index as u32,
    ) as jlong
});

// Number of body slots segment `index` holds.
jni_space!(long cosmosWorldGetSharedArenaSegmentBodyCapacity(long world, int index) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_segment_body_capacity(
        cwc(world), index as u32,
    ) as jlong
});

// First body whose handle-map entry segment `index` holds (4294967295 = none).
jni_space!(long cosmosWorldGetSharedArenaSegmentHandleBase(long world, int index) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_segment_handle_base(
        cwc(world), index as u32,
    ) as jlong
});

// Number of handle-map entries segment `index` holds.
jni_space!(long cosmosWorldGetSharedArenaSegmentHandleCapacity(long world, int index) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_segment_handle_capacity(
        cwc(world), index as u32,
    ) as jlong
});

// =========================================================================
// Flight controller lifecycle
//
// `cosmos_flight_controller_create` takes a `CosmosFlightConfig` by pointer, and
// that published struct is wider than any short scalar list: two rotors of eight
// fields each plus the seven controller scalars. `cosmosFlightControllerCreate`
// therefore takes the struct **field for field, in declaration order** and builds
// it on the stack, so a Java host can attach a controller without a native buffer
// and without a second layout that could drift from `include/cosmos.h`. Nothing
// is re-implemented here: the C entry validates the whole configuration
// (`FlightConfig::valid`) and reports its own status code, and `cw` / `cwc`
// validate the world handle first, exactly like the entries around them.
//
// `destroy` / `exists` are the other two halves of the same lifecycle: attaching a
// controller without a way to dispose it or to ask whether one is attached would
// leave a Java host unable to reach the success path of the trim/inertia entries
// below.
// =========================================================================

// Attach a flight controller to `body`, **replacing** any controller already
// there (the C entry's documented behaviour: the body keeps at most one, and a
// second create starts a fresh controller with zeroed pilot inputs and no
// principal-inertia override).
//
// 0 (`ERR_OK`) = attached; `ERR_NULL_POINTER` for a null world; `ERR_NOT_FOUND`
// when `body` is not a live body; `ERR_INVALID_ARGUMENT` when the configuration is
// outside the flight model's domain (`rotor_omega > 0`, `dt > 0`, `stations >= 2`,
// `flat_plate_area >= 0`, `tail_boom > 0`, `air_density > 0`, valid rotor
// parameters, everything finite). A refused configuration stores nothing.
//
// The arguments mirror `CosmosFlightConfig` in `include/cosmos.h` in order:
// main rotor (radius, blades, chord, hinge offset, lift slope, zero-lift angle,
// profile drag `Cd0`, induced-drag coefficient `k`), the tail rotor's same eight
// fields, then `rotor_omega`, `flat_plate_area`, `tail_boom`, `dt`, `stations`,
// `air_density` and `gravity`.
jni_space!(int cosmosFlightControllerCreate(
    long world, long body,
    double main_radius, int main_blades, double main_chord, double main_hinge_offset,
    double main_lift_slope, double main_zero_lift_alpha, double main_profile_cd0,
    double main_cd_k,
    double tail_radius, int tail_blades, double tail_chord, double tail_hinge_offset,
    double tail_lift_slope, double tail_zero_lift_alpha, double tail_profile_cd0,
    double tail_cd_k,
    double rotor_omega, double flat_plate_area, double tail_boom, double dt, int stations,
    double air_density, double gravity
) {
    let config = mps_cosmos::ffi::CosmosFlightConfig {
        main_rotor: mps_cosmos::ffi::CosmosRotorParams {
            radius: main_radius,
            n_blades: checked_u32_from_jint(main_blades),
            chord: main_chord,
            hinge_offset: main_hinge_offset,
            lift_slope: main_lift_slope,
            zero_lift_alpha: main_zero_lift_alpha,
            profile_cd0: main_profile_cd0,
            cd_k: main_cd_k,
        },
        tail_rotor: mps_cosmos::ffi::CosmosRotorParams {
            radius: tail_radius,
            n_blades: checked_u32_from_jint(tail_blades),
            chord: tail_chord,
            hinge_offset: tail_hinge_offset,
            lift_slope: tail_lift_slope,
            zero_lift_alpha: tail_zero_lift_alpha,
            profile_cd0: tail_profile_cd0,
            cd_k: tail_cd_k,
        },
        rotor_omega,
        flat_plate_area,
        tail_boom,
        dt,
        stations: checked_u32_from_jint(stations),
        air_density,
        gravity,
    };
    mps_cosmos::ffi::cosmos_flight_controller_create(cw(world), body as u64, &config) as jint
});

// Dispose the flight controller attached to `body`. 0 (`ERR_OK`) = a controller
// was dropped; `ERR_NULL_POINTER` for a null world; `ERR_NOT_FOUND` when the body
// had none (a body that never had one, or a handle that names no live body). The
// body itself is untouched.
jni_space!(int cosmosFlightControllerDestroy(long world, long body) {
    mps_cosmos::ffi::cosmos_flight_controller_destroy(cw(world), body as u64) as jint
});

// Whether `body` has a flight controller: Java `true` / `false`, i.e. the C
// entry's `u32` 1 / 0. Absence is the answer, not an error: a null world, a
// forged handle and a body that never had a controller all answer `false` and
// leave the error slot alone, exactly like the C entry.
jni_space!(boolean cosmosFlightControllerExists(long world, long body) {
    mps_cosmos::ffi::cosmos_flight_controller_exists(cwc(world), body as u64) as jbyte
});

// =========================================================================
// Flight principal inertia
//
// The one piece of airframe data the published `CosmosFlightConfig` cannot carry: the
// principal inertia the trim solver divides the body-frame moment by. Without these
// bindings a Java host could only use the thin-disc estimate, so a body with a different
// mass distribution got a `residualAngular` off by the same factor. Every entry delegates
// to the C symbol of the same effect (`cw` / `cwc` validate the world handle first, exactly
// like the entries above), so the status codes and the error-slot text stay the C
// surface's own rather than a second copy that could drift.
// =========================================================================

// Store the principal inertia (kg*m^2 on the body x/y/z axes) on the flight controller of
// `body`. 0 = success; ERR_NOT_FOUND when the body has no controller, ERR_INVALID_ARGUMENT
// for a component that is not finite or not strictly positive.
jni_space!(int cosmosFlightSetPrincipalInertia(
    long world, long body, double ix, double iy, double iz
) {
    mps_cosmos::ffi::cosmos_flight_set_principal_inertia(
        cw(world), body as u64, ix, iy, iz,
    ) as jint
});

// Drop the override and return the trim solver to the thin-disc estimate. 0 = success
// (idempotent when the controller already held none); ERR_NOT_FOUND when the body has no
// controller.
jni_space!(int cosmosFlightClearPrincipalInertia(long world, long body) {
    mps_cosmos::ffi::cosmos_flight_clear_principal_inertia(
        cw(world), body as u64,
    ) as jint
});

// Read the principal inertia in effect: 3 = the three f64s at `out` were written (x roll,
// y pitch, z yaw; the override when set, the estimate otherwise), 0 = nothing was written
// and the error slot explains why.
jni_space!(int cosmosFlightPrincipalInertiaOut(long world, long body, long out) {
    mps_cosmos::ffi::cosmos_flight_principal_inertia_out(
        cwc(world), body as u64, pm::<f64>(out),
    ) as jint
});
