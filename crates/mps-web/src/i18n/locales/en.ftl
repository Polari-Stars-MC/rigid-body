# MPS Motion Physics System — English translations
# Fluent .ftl format (https://projectfluent.org/)

# ---- Navigation ----
nav-home = Home
nav-quickstart = Quickstart
nav-architecture = Architecture
nav-gravity = Gravity
nav-integrators = Integrators
nav-formula = Formula
nav-voxel = Voxel
nav-soft-body = Soft Body
nav-events = Events
nav-arena = Arena
nav-batch = Batch Colliders
nav-cosmos = Cosmos
nav-jni = JNI
nav-ffm = FFM
nav-api = API

# ---- Home page ----
home-hero-tag = MPS · RIGID BODY PHYSICS
home-hero-title = Motion Physics System (Meters Per Second)
home-hero-desc = A double-precision Rust physics engine built on { $rapier }: { $ffi } C ABI functions and { $jni } JNI methods hand worlds, bodies, colliders, queries and events to the JVM. It ships { $gravity } gravity models, { $integrators } orbit integrators, { $modules } pure formula modules and { $bodies } solar-system bodies, guarded by { $tests } integration tests, with a separate loadable f64 GPU stack (Vulkan, Ascend NPU).
home-cta-quickstart = Quickstart
home-cta-api = API Reference

home-stat-tests = Tests
home-stat-formula-fns = Formula Fns
home-stat-formula-modules = Formula Modules
home-stat-celestial = Celestial Bodies


home-mod-core-title = Core Engine
home-mod-core-desc = World, rigid bodies, colliders, joints, queries, controllers
home-mod-cosmos-title = Cosmos Rigid Body
home-mod-cosmos-desc = CosmosWorld, selectable orbit integrators (Yoshida-4 default), n-body gravity, perturbations
home-mod-physics-title = Physics Systems
home-mod-physics-desc = Gravity, terrain, force registry, events, aerodynamics, fluid
home-mod-formula-title = Domain Formulas
home-mod-formula-desc = { $modules } pure formula modules — spaceflight, astrophysics, nuclear, relativity, quantum, and more.
home-mod-integration-title = Integration
home-mod-integration-desc = Arena shared memory, JNI/FFM bindings, loadable f64 GPU stack
home-mod-reference-title = Reference
home-mod-reference-desc = API tables by prefix group, handle & record types, ABI stability contract



# ---- Formula mini-stat labels (home module grid) ----
formula-cat-spaceflight = Spaceflight
formula-cat-nuclear = Nuclear
formula-cat-mechanics = Mechanics
formula-cat-astrophysics = Astrophysics
formula-cat-relativity = Relativity
formula-cat-quantum = Quantum
formula-cat-electromagnetism = Electromagnetism
formula-cat-fluid = Fluid Dynamics

# ---- Quickstart page ----
quickstart-tag = / QUICKSTART
quickstart-title = Quickstart
quickstart-desc = Set up the MPS physics engine development environment from scratch.
quickstart-step1-title = Install Rust Toolchain
quickstart-step1-desc = Install a current stable Rust toolchain (edition 2024) and cargo. Recommend using rustup.
quickstart-step2-title = Clone the Repository
quickstart-step2-desc = git clone and enter the rigid-body directory.
quickstart-step3-title = Build the Core Library
quickstart-step3-desc = cargo build --workspace compiles all crates.
quickstart-step4-title = Run Tests
quickstart-step4-desc = cargo test --workspace executes { $tests } integration tests.
quickstart-step5-title = Generate C Headers
quickstart-step5-desc = cargo build -p mps-core -p mps-cosmos -p mps-unsafe triggers cbindgen to generate rigid_body.h, cosmos.h and mps_unsafe.h.

# ---- Architecture page ----
arch-tag = // MPS
arch-title = Architecture Overview
arch-desc = Crate layering and per-frame data flow from Java top to Rapier bottom.
arch-stack-title = Crate stack
arch-stack-lead = Top-to-bottom: Java bindings → C ABI → mps-core → Rapier3D-f64.
arch-stack-diagram = Java 21 JNI / Java 25 FFM
  └─ Rust C ABI ({ $ffi } core functions, plus cosmos.h and mps_unsafe.h)
       ├─ mps-formula  — { $modules } pure formula modules
       ├─ mps-core     — physics engine + Rapier wrapper (World, bodies, colliders, queries, events)
       ├─ mps-cosmos   — cosmos rigid body (separate world, eight frame levels, orbit integrators)
       ├─ mps-arena    — shared-memory protocol (arena v7, command v3, 1 GiB segments)
       ├─ mps-jni      — JNI bindings ({ $methods } methods, incl. cosmos batch)
       ├─ mps-ffm      — ABI version probe + formula error channel
       └─ mps-test     — integration tests (incl. cosmos)
       GPU backends are loaded at run time: mps-gpu dispatches mps-cann / mps-vulkan through the mps-gpu-abi v2 f64 contract.
arch-layers-title = Layer responsibilities
arch-layer-formula-title = mps-formula
arch-layer-formula-desc = { $modules } pure formula modules (spaceflight / astrophysics / nuclear etc.). No WorldHandle dependency; callable from anywhere.
arch-layer-core-title = mps-core
arch-layer-core-desc = Rapier3D-f64 wrapper + shared Arena + C-ABI. World, bodies, colliders, joints, queries, force registry, event system.
arch-layer-cosmos-title = mps-cosmos
arch-layer-cosmos-desc = CosmosWorld: separate physics domain with an eight-level frame hierarchy. Selectable orbit integrators (Yoshida-4 default) + n-body mutual gravity. Does not share World with mps-core.
arch-layer-jni-title = mps-jni
arch-layer-jni-desc = Java 21 JNI full bindings on org.polaris2023.mps.MPSNative, { $methods } methods (including cosmos batch API).
arch-layer-test-title = mps-test
arch-layer-test-desc = { $tests } integration tests, also serves as the module-mirror crate verifying source structure.
arch-layer-ffm-title = mps-ffm
arch-layer-ffm-desc = The ABI version probe a JVM loads first (abi_version / abi_supports_ffm / abi_supports_jni), plus the formula error channel for hosts that call mps-formula directly.
arch-flow-title = Per-frame data flow
arch-flow-lead = Java frame-renderer side, 5-step MPS loop:
arch-flow-step-1 = Java writes body commands (pose, velocity, forces) into the arena's 64-byte command slots after declaring command protocol v3 in the header flags, and reads the published body slots — all through mapped memory.
arch-flow-step-2 = Exactly one world_step(world, dt) FFI call — the only sync point across the boundary.
arch-flow-step-3 = mps-core dispatches internally: ForceRegistry aggregates forces → Rapier collision solver → joint solver → event dispatch.
arch-flow-step-4 = Arena layout v7: the engine writes each body's 144-byte hot slot (pose, velocity, quaternion, flags) and each collider's 96-byte slot straight into the mapped segments; the header is 176 bytes.
arch-flow-step-5 = Java side reads Arena zero-copy, renders / extracts physics. Events drained from ring buffer.
arch-tenets-title = Design tenets
arch-tenet-zero-copy = Zero-copy: Java and Rust swap body state via shared memory Arena; no per-object JNI read/write.
arch-tenet-formula-pure = Pure formula layer: mps-formula doesn't depend on WorldHandle or Rapier; pure-function callable in any context.
arch-tenet-ffi-stable = Stable C ABI: cbindgen generates the headers; every breaking change must bump the top-level ABI version in mps-ffm (abi_version).
arch-build-title = Build pipeline
arch-build-cbindgen = mps-core, mps-cosmos and mps-unsafe each run cbindgen at build time through mps-build-common, emitting rigid_body.h, cosmos.h and mps_unsafe.h.
arch-build-xtask = xtask auto-counts TEST_COUNT / JNI_METHOD_COUNT / CORE_FFI_COUNT and refreshes mps-web/src/metrics.rs.

# ---- Gravity page ----
grav-tag = // mps-core
grav-title = Gravity Models
grav-desc = Gravity in mps-core is a pluggable ForceLaw: Newton and cross-validated gravity share the ForceLawType::NewtonianGravity slot, MOND registers in its own slot, and world_register_terrain_gravity_* installs one terrain source at a time.
grav-models-title = Model catalogue
grav-models-lead = Field models span the fidelity range — from a point mass to GRAIL-derived lunar mascons. mps-core exposes four selectable laws through world_set_*_gravity; mps-cosmos picks an ellipsoid, spherical-harmonic or zonal line from the distance to the primary.
grav-col-name = Model
grav-col-use = Best for
grav-col-cost = Cost
grav-row-newton = Deep-space cruise and two-body propagation where analytical gravity is enough.
grav-row-sh = 2R–10R regime; the EGM2008 expansion is shipped to degree 8 for Earth.
grav-row-ellipsoid = Closed-form oblate-ellipsoid potential (Carlson elliptic integrals) for flattened bodies, with no harmonic truncation.
grav-row-zonal = Zonal terms J2 through J6 about the spin axis; mid-altitude satellite dynamics in the 10R–100R regime.
grav-row-quad = Arbitrary quadrupole tensor for elongated or irregular primaries.
grav-row-poly = Asteroid and irregular-body surfaces via the Werner–Scheeres polyhedron method.
grav-row-mascon = Low lunar orbit using the 12 built-in GRAIL-derived mascons, modelled as Plummer-softened point masses.
grav-bodies-title = Built-in bodies
grav-body-earth-title = Earth (EGM2008)
grav-body-earth-desc = EGM2008 coefficients shipped to degree 8 (max_degree = 8).
grav-body-moon-title = Moon (LP165 + Mascon)
grav-body-moon-desc = LP165P harmonics (shipped to degree 4) plus the 12 built-in GRAIL-derived mascons for low lunar orbit.
grav-body-mars-title = Mars (Mars50c)
grav-body-mars-desc = Mars50c coefficients shipped to degree 3, with polar flattening 1/169.77.
grav-body-sun-title = Sun (point source)
grav-body-sun-desc = JPL DE441 solar GM = 1.3271244004193938e20 m³/s² — the origin of every planetary perturbation.
grav-auto-title = Auto model selection
grav-auto-lead = mps-cosmos re-selects the field model on every evaluation from the probe's distance to the primary, measured in equatorial radii.
grav-auto-note = Below 2R it uses the ellipsoid model when the body has flattening; 2R–10R uses spherical harmonics when coefficients and degree 2 or higher are available; 10R–100R uses zonal J2–J6; beyond 100R it is point mass plus J2. Inside 1 m the point mass is Plummer-softened.
grav-api-title = C ABI
grav-api-desc = Newton and cross-validated gravity share one ForceLawType::NewtonianGravity slot, so registering either replaces the other; MOND has its own ForceLawType::MonDGravity slot, and the uniform world gravity always applies:

# ---- Integrators page ----
int-tag = // mps-formula
int-title = Symplectic Integrators
int-desc = mps-formula::integrators provides leapfrog, Yoshida-4 and 15-stage Forest–Ruth 8 symplectic steppers with Kahan-compensated variants and post-Newtonian corrections; mps-cosmos selects among six OrbitIntegration modes — RapierForce, Verlet, Yoshida4, Yoshida4Kahan, ForestRuth8, ForestRuth8Kahan — with Yoshida4 as the default.
int-why-title = Why symplectic
int-why-lead = Classical RK4 bleeds energy on long-duration orbital arcs and the orbit slowly spirals.
int-why-body = Symplectic steppers preserve the Hamiltonian structure: the energy error stays bounded and oscillates instead of growing, so 10⁴-year propagations stay closed. Every stepper ships a _kahan variant that lifts f64 precision from ~15 to ~30 significant digits.
int-catalog-title = Integrator catalogue
int-col-name = Stepper
int-col-order = Order
int-col-notes = Notes
int-row-leapfrog = Kick-Drift-Kick; 2nd-order, time-reversible; the everyday orbit workhorse.
int-row-yoshida4 = 4th-order symmetric split (3 substeps); energy error ~O(dt⁴).
int-row-forest-ruth = 8th-order palindromic composition of 15 leapfrog sub-steps (Yoshida 1990 coefficients); deep-space high-precision work.
int-kahan-title = Kahan error compensation
int-kahan-lead = Every symplectic stepper has a _kahan variant; the Kahan summation compensates f64 truncation.
int-kahan-li-1 = Standard form stays stable to ~15 significant digits.
int-kahan-li-2 = The Kahan variant raises that to ~30 significant digits.
int-kahan-li-3 = Use only when long-arc closure needs more than plain f64; the compensated update costs extra additions per step.
int-kahan-note = Kahan keeps a running compensation term c = (t - sum) - y, where y = value - c and t = sum + y.
int-pn-title = Post-Newtonian corrections
int-pn-lead = Near a large-GM body the relativistic term is no longer negligible.
int-pn-li-1pn = post_newtonian_1pn — first-order post-Newtonian (Mercury perihelion advance).
int-pn-li-2pn = post_newtonian_2pn — O(1/c⁴) radial correction; precision better than ~1 m in Earth orbit over years.
int-pn-li-full = post_newtonian_full — complete test-particle 1PN acceleration including the 4(r̂·v)v term; the 2PN term is a separate entry point.
int-adaptive-title = Adaptive step control
int-adaptive-desc = adaptive_step_size + step_accepted let the stepper grow or shrink dt from a local error estimate:
int-diag-title = Numerical diagnostics
int-diag-energy = Specific energy ε = v²/2 − GM/r — must stay conserved.
int-diag-am = Specific angular momentum h = r × v — strictly preserved by symplectic methods.
int-diag-kepler = keplerian_elements() converts to six elements to monitor semi-major-axis drift.

# ---- Formula page ----
form-tag = // mps-formula
form-title = Formula Modules
form-desc = A standalone pure-Rust crate: { $functions } pub fns across { $modules } formula modules spanning spaceflight to quantum physics, with zero Rapier or WorldHandle dependency.
form-intro-pure = All formulas live in the standalone crate mps-formula — pure Rust, no Rapier or WorldHandle dependency.
form-mod-kepler = kepler.rs — orbital period / transfer delta-v / element conversion
form-mod-dynamics = dynamics.rs — relative motion / Clohessy-Wiltshire / docking guidance
form-mod-perturbation = perturbation.rs — J2/J3/J4 / atmospheric drag / solar radiation pressure
form-mod-propulsion = propulsion.rs — thruster performance / solar power / life-support chemistry
form-mod-rotation = rotation.rs — rigid-body attitude dynamics / quaternions
form-mod-thermal = thermal.rs — heat balance / heat pipe / radiator / reentry heating
form-mod-debris = debris.rs — collision probability / Whipple shield / atomic oxygen
form-mod-gnss = gnss.rs — GNSS pseudorange / multi-frequency
form-mod-trajectory = trajectory.rs — ballistic / drag and lift / gliding trajectory
form-mod-astrophysics = astrophysics.rs — stellar structure / initial mass function / blackbody
form-mod-stellar = stellar.rs — polytropic models / Cepheid period-luminosity / supernova light curves
form-mod-galactic = galactic_dynamics.rs — rotation curves / interstellar medium
form-mod-cosmology = cosmology.rs — FLRW metric / Hubble flow
form-mod-helio = heliophysics.rs — solar wind / corona parameters
form-mod-high-energy = high_energy_astro.rs — pulsars / Eddington luminosity / GRB afterglow
form-mod-celestial = celestial_data.rs — JPL DE441 10-body precision parameters
form-mod-planetary = planetary_science.rs — planetary interiors / tides
form-mod-mechanics = material_mechanics.rs — stress / strain / yield
form-mod-material = material_mechanics.rs (subset) — elasticity / plasticity / fracture / fatigue
form-mod-biomech = biomechanics.rs — joint torque / muscle models
form-mod-control = control_theory.rs — PID / LQR / state-space
form-mod-chaos = chaos.rs — Lorenz attractor / Lyapunov exponents / logistic map
form-mod-topology = topology.rs — SIMP topology optimization / compliance sensitivity / density filter
form-mod-softbody = softbody.rs — soft body / spring-mass
form-mod-relativity = relativity.rs — Lorentz transform / time dilation
form-mod-transmission = transmission.rs — gear / screw / cycloidal cam mechanical transmission
form-mod-quantum = quantum.rs — Schrödinger equation / Hamiltonian / spin
form-mod-em = electromagnetism.rs — Maxwell equations / Poynting vector
form-mod-nuclear = nuclear.rs — decay / half-life / cross section
form-mod-fluid = fluid.rs — Navier–Stokes / Euler / Bernoulli
form-mod-plasma = plasma.rs — plasma frequency / MHD
form-mod-superfluidity = superfluidity.rs — superfluid helium / quantum vortices / Gross-Pitaevskii
form-mod-continuum = continuum.rs — continuum mechanics
form-mod-physchem-title = Physics + Chemistry
form-mod-physchem = physchem.rs — reaction kinetics / Gray-Scott / reaction-diffusion
form-mod-thermo = thermodynamics.rs — entropy / enthalpy / engine efficiency
form-mod-molecular = molecular.rs — Lennard-Jones / Coulomb / pairwise interactions
form-mod-wave-optics = wave_optics.rs — interference / diffraction / polarization
form-mod-acoustics = acoustics.rs — acoustics / Doppler
form-mod-aero = rotor/ — rotor aerodynamics: momentum theory / blade element / airfoil polars
form-support-title = Supporting modules
form-support-intro = A few shared primitives inside mps-formula that all { $modules } modules reuse:
form-call-title = Calling from Java
form-call-desc = Only the formula entries that carry an extern C wrapper are published through the mps-ffm cdylib, out of { $functions } pub fns; the families include chaos_ / em_ / wo_ / rel_ / sf_ / pl_.

# ---- Voxel page ----
vox-tag = // mps-core
vox-title = Voxel System
vox-desc = Dense voxel grid → collider build → polyhedron-gravity bridge, all inside mps-core.
vox-overview-title = Overview
vox-overview-lead = collider_builder_create_voxels + collider_builder_build + world_insert_collider is the end-to-end pipeline from a byte occupancy grid to an inserted collider.
vox-overview-body = Good for lunar-lander surface representation, irregular-terrain elevation maps, and proximity fly-by sims that need fast near-field collision.
vox-grid-title = VoxelGrid data model
vox-grid-desc = VoxelGrid<'a> borrows a flat u8 voxel array plus size_x/y/z, per-axis voxel_size_x/y/z and an origin:
vox-grid-li-1 = voxels: a flat u8 array where 0 = empty and any non-zero value = solid; the C ABI reads exactly size_x*size_y*size_z bytes
vox-grid-li-2 = size_x/y/z, voxel_size_x/y/z and origin place the grid in world coordinates (metres per cell on each axis)
vox-grid-li-3 = Borrowed: the grid never owns the bytes; the C ABI takes a caller pointer and the JNI entry copies a byte[] whose length must equal size_x*size_y*size_z
vox-build-title = collider_builder_create_voxels
vox-build-lead = collider_builder_create_voxels returns a ColliderBuilderHandle; collider_builder_build turns it into a ColliderMemHandle for world_insert_collider.
vox-build-note = Four modes — Cuboids, GreedyCuboids, SurfaceMesh and Auto. Auto picks Cuboids up to small_voxel_limit solid cells; dynamic bodies and static grids below mesh_voxel_limit use GreedyCuboids; static grids at or above mesh_voxel_limit use SurfaceMesh; compound parts are capped at 1,000,000.
vox-terrain-title = Terrain-gravity bridge
vox-terrain-desc = Irregular and planetary terrain gravity lives in rapier::terrain_gravity and is exposed as separate C ABI probes:
vox-terrain-li-direct = terrain_gravity_dem — direct sum over every DEM cell, the baseline the registered DEM law uses.
vox-terrain-li-fft = terrain_gravity_dem_fft — for grids above 100×100 it uses a far-field point mass from the DEM's total mass and centre of mass; smaller grids fall back to direct summation.
vox-terrain-li-poly = terrain_polyhedron_gravity — Werner–Scheeres constant-density polyhedron gravity.
vox-cases-title = Typical use cases
vox-case-lunar-title = Lunar surface landing
vox-case-lunar-desc = 100 m lunar grid + 12 Mascon blocks; simulate lander gravity-gradient disturbance on descent.
vox-case-terrain-title = Terrain region mapping
vox-case-terrain-desc = DEM elevation → VoxelGrid → simulation; pairs well with land-flight trajectory.
vox-case-proximity-title = Near-field collision performance
vox-case-proximity-desc = Because convex decomposition yields a bounded collider count, n-body mutual collision is O(N·log M).

# ---- Events page ----
evt-tag = // mps-core
evt-title = Event System
evt-desc = Collision and contact-force events with three dispatch modes and a C callback ABI — a legacy Vec queue by default, plus optional lockless SPSC event rings.
evt-types-title = Event types
evt-types-lead = Two physics event records are emitted by world_step and read from the legacy Vec queue or the optional event rings.
evt-col-type = Type
evt-col-fields = Fields
evt-row-collision = started, collider1, collider2, sensor, removed
evt-row-contact = collider1, collider2, total_force, total_force_magnitude, max_force_direction, max_force_magnitude
evt-modes-title = Dispatch modes
evt-mode-poll-title = Poll
evt-mode-poll-desc = Events are appended to the legacy Vec queue (the default mode); the application reads them between frames and clears the queue with world_clear_events.
evt-mode-callback-title = Callback
evt-mode-callback-desc = A direct unsafe extern "C" callback fires in real time; keep the callback free of heavy Rust work.
evt-mode-both-title = Both
evt-mode-both-desc = Events are pushed to the event ring and dispatched to the registered callback in the same step.
evt-ring-title = Ring buffer
evt-ring-desc = The high-frequency path uses an SPSC EventRing<T>, lockless single-producer / single-consumer.
evt-ring-li-1 = MAX_EVENT_RECORDS = 16 384 caps the legacy Vec queue; ring capacity is chosen at init (clamped to 1 000 000 records).
evt-ring-li-2 = Producer: the physics thread, inside the Rapier event handler during world_step.
evt-ring-li-3 = Consumer: the Java drain thread; world_drain_collision_event_ring returns at most the caller's buffer capacity.
evt-forces-title = ForceLaw dispatch
evt-forces-lead = rapier::forces::ForceRegistry takes typed registrations; every step aggregates a ForceReport.
evt-force-coulomb = CoulombFrictionLaw — static / dynamic friction with a velocity threshold.
evt-force-airdrag = AirDragLaw — Reynolds-adaptive Stokes / Newton regime switching.
evt-force-external = ExternalForceLaw — buoyancy + electromagnetic + spring + gravity composite.
evt-force-newton = NewtonGravityLaw — body-to-body N-body pairwise attraction with scalable G.
evt-force-custom = Custom ForceLaw trait — any force struct is scheduled automatically after register().
evt-forces-note = ForceReport carries per-body total force / torque / type labels; handy for a debug overlay.
evt-abi-title = C callback ABI

# ---- Arena page ----
arena-tag = // mps-core
arena-title = Shared Memory Arena
arena-desc = A DirectByteBuffer zero-copy bridge between Java and the Rust rigid-body state — one world_step call per frame, no per-object JNI.
arena-why-title = Why an Arena
arena-why-lead = Classic JNI costs one native call per read and one per write: 200+ calls and about 20 microseconds of overhead per frame at 100 bodies.
arena-why-body = The shared arena lays rigid-body state out in one native buffer that Java maps directly — a single 1 GiB mapping, or up to 1024 segments once the arena outgrows it — so reads and writes never cross the Rust boundary. Only one worldStep JNI call happens per frame.
arena-layout-title = Memory layout
arena-layout-desc = The mps-arena wire format (MPS_ARENA_VERSION 7): a 176-byte frame header that publishes every region offset, 144-byte body slots, 96-byte collider slots, 64-byte body cold records, 128-byte joint records, the command ring (64-byte slots) and the event ring (64-byte slots), mapped as 1 GiB segments, up to 1024. A slot's flags bit0 means differs from the frame before the one you are reading.
arena-mods-title = Sub-modules
arena-mod-header = mps-arena header.rs — magic, version, flags (including the command-protocol handshake) and every region offset.
arena-mod-layout = mps-arena layout.rs — the 64-byte command wire format and the per-arena parameter block.
arena-mod-ring = mps-arena ring.rs — the lock-free SPSC command ring and event ring.
arena-mod-holes = mps-arena holes.rs — the body, collider, joint and body-cold record writers, the handle map and the force report.
arena-flow-title = Per-frame protocol
arena-flow-step-1 = Java side: write one 64-byte command slot per change into the command ring (cmd_type at 0, body_index at 4, a0..a6 at 8..64) and bump cmd_write.
arena-flow-step-2 = A single worldStep(world, dt) JNI call drains the ring, rejects malformed commands (counted in cmd_rejected), steps physics and publishes every slot.
arena-flow-step-3 = Java side: read body and collider slots straight from the mapped buffer, bracketed by frame_generation; a command names its target by arena body index, and the handle map is the only bridge to a crate handle.
arena-flow-note = No GetFieldID / CallObjectMethod anywhere, so the JNI reference table stays empty. The host declares command protocol 3 in header flags bits 16..32 once after mapping; a missing or different declaration makes the drain reject every command in the batch.
arena-java-title = Java side example
arena-java-desc = worldGetArenaDirectByteBuffer wraps the native arena in a java.nio.ByteBuffer; a segmented arena must be mapped segment by segment:

# ---- Cosmos page ----
cosmos-tag = // mps-cosmos
cosmos-title = Cosmos Rigid Body
cosmos-desc = CosmosWorld — a separate orbital-scale physics domain, independent of mps-core's Rapier World.
cosmos-what-title = What Cosmos is
cosmos-what-lead = mps-cosmos provides an orbital physics domain that does not share a World with mps-core.
cosmos-what-body = Unlike mps-core's Rapier stepping, CosmosWorld advances bodies with an explicitly selected orbital integrator (RapierForce, Verlet, Yoshida4, ForestRuth8, or a Kahan-compensated variant), adaptive celestial gravity, pairwise n-body mutual attraction (n_body_acceleration_reduce), and a SIMD far-field monopole path (far_field_monopole_simd) for the high-count case. It is built for long-duration orbital evolution without rigid-body contact solving.
cosmos-mods-title = Sub-modules
cosmos-mod-kepler-title = kepler.rs
cosmos-mod-kepler-desc = Kepler equation iteration / six-element ↔ Cartesian conversion.
cosmos-mod-dynamics-title = dynamics.rs
cosmos-mod-dynamics-desc = Two-centre approximation / third-body perturbation / drag.
cosmos-mod-perturbation-title = perturbation.rs
cosmos-mod-perturbation-desc = Tidal / Yarkovsky / Poynting–Robertson.
cosmos-mod-propulsion-title = propulsion.rs
cosmos-mod-propulsion-desc = Tsiolkovsky equation / specific impulse / propellant budget.
cosmos-mod-rotation-title = rotation.rs
cosmos-mod-rotation-desc = Quaternion attitude dynamics / spin stabilization.
cosmos-mod-thermal-title = thermal.rs
cosmos-mod-thermal-desc = Thermal balance / solar irradiance / eclipse cycle.
cosmos-mod-debris-title = debris.rs
cosmos-mod-debris-desc = Debris cloud evolution / Kessler syndrome model.
cosmos-mod-gnss-title = gnss.rs
cosmos-mod-gnss-desc = L1 / L5 pseudorange / multi-frequency ionosphere-free solution.
cosmos-nbody-title = n-body mutual gravity
cosmos-nbody-lead = Every CosmosWorld frame computes GM · m / r² pairwise across all registered n-body sources, O(N²).
cosmos-nbody-note = For N ≤ 20 the direct pairwise is faster than a BH tree; this is exactly the scale of a solar-system-level simulation.
cosmos-bodies-title = Body catalogue ({ $count })
cosmos-bodies-desc = JPL DE441 supplies the GM, shape and harmonic data of the 10 primary bodies (Sun to Neptune) and 30 moons; they are registered as gravity sources on demand through cosmos_world_add_celestial / cosmos_world_add_moon, so a new CosmosWorld starts with none.
cosmos-class-world-title = World & Bodies
cosmos-class-world-desc = world.rs / bodies.rs — CosmosWorld, central body + sun, the 10-body DE441 catalogue (registered on demand through cosmos_world_add_celestial / cosmos_world_add_moon), and n-body source registration (cosmos_world_add_n_body).
cosmos-class-gravity-title = Gravity
cosmos-class-gravity-desc = gravity.rs + integrator.rs — adaptive celestial gravity (ellipsoid, spherical harmonics, J2-J6 zonals, point mass) and pairwise n-body mutual gravity (n_body_acceleration_reduce) with a SIMD far-field monopole path (far_field_monopole_simd), plus the central body's 1PN/2PN relativistic terms.
cosmos-class-integrator-title = Integrators
cosmos-class-integrator-desc = integrator.rs — six selectable modes: RapierForce, Verlet, Yoshida4 (the Rust default), ForestRuth8, and Yoshida4Kahan / ForestRuth8Kahan, built on verlet_step, explicit_highorder_step and advance_highorder_kahan.
cosmos-class-orbit-title = Orbit & Diagnostics
cosmos-class-orbit-desc = orbit.rs / orbit_diagnostics.rs — six-element conversion, Hill radius (cosmos_hill_radius_for), and state snapshots for monitoring drift.
cosmos-class-flight-title = Flight & Perturbation
cosmos-class-flight-desc = flight/* (dynamics, trim, stability) and perturbation/* — two-centre dynamics, third-body / solar-pressure / drag perturbations, and attitude trim.
cosmos-class-arena-title = Shared-memory Arena
cosmos-class-arena-desc = arena.rs + ffi.rs — SharedArena (COSMAREN) with a seqlock-guarded body slot; exposed to Java as a DirectByteBuffer via cosmos_world_get_shared_arena_address / _size, mirroring core's arena bridge.

# ---- Batch collider page ----
batch-tag = // Box3D
batch-title = Batch Collider Pipeline
batch-desc = Box3D-style batch insertion + same-material merge + physics-feel presets; one ColliderSet::insert amortises N shapes.
batch-pipeline-title = Pipeline
batch-pipeline-lead = The upper layer pushes ColliderRequest records into a ColliderBatch manager, which merges compatible static shapes into a compound and inserts in one shot.
batch-step-1-title = Build requests
batch-step-1-desc = Populate a ColliderRequest array — shape, pose, material, collision groups, parent body.
batch-step-2-title = Choose preset
batch-step-2-desc = Pass a Box3DPreset to set default friction/restitution/density/erosion/damping/CCD substeps/solver iterations.
batch-step-3-title = Merge and insert
batch-step-3-desc = Same-material static shapes merge into a single compound collider; different materials or dynamic shapes are grouped and inserted separately.
batch-step-4-title = Return handles
batch-step-4-desc = Returns ColliderHandleRaw for each generated collider; the caller can use them for queries and further operations.
batch-request-title = ColliderRequest fields
batch-request-lead = Each request is a #[repr(C)] flat struct; build a contiguous array and pass (ptr, count) to the FFI.
batch-col-field = Field
batch-col-type = Type
batch-col-desc = Description
batch-col-scenario = Scenario
batch-col-result = Result
batch-field-shape = Shape descriptor (shape_type + a/b/c/d floats)
batch-field-translation = Local translation relative to the merged collider origin
batch-field-rotation = Unit quaternion local rotation
batch-field-friction = Coulomb friction coefficient (>= 0)
batch-field-restitution = Coefficient of restitution (>= 0, typically < 1)
batch-field-density = Mass density (>= 0; ignored for static shapes)
batch-field-collision-groups = Collision group memberships bitmask
batch-field-solver-groups = Solver group memberships bitmask
batch-field-body-parent = When non-zero, attaches collider to the given rigid body
batch-field-is-sensor = When non-zero, the collider is a sensor (no collision response)
batch-field-erosion-margin = Erosion margin; only meaningful for round shapes; 0 = no erosion
batch-preset-title = Box3D physics-feel presets
batch-preset-lead = Three built-in presets cover common sandbox physics scenarios; also available via FFI constructors.
batch-preset-default-title = Default
batch-preset-default-desc = Balanced — moderate friction, slight bounce, gentle damping. Good for general sandbox use.
batch-preset-sticky-title = Sticky
batch-preset-sticky-desc = No bounce, high friction. Good for ground/walls and static geometry.
batch-preset-bouncy-title = Bouncy
batch-preset-bouncy-desc = Low friction, high restitution, more CCD substeps. Good for bouncing/stacking demos.
batch-merge-title = Merge strategy
batch-merge-lead = The manager groups by material, collision and solver groups, sensor flag, event/hook masks, erosion margin, and parent body; same-group static shapes merge into a compound.
batch-merge-same-material = Same material + same collision groups + static
batch-merge-compound = Merged into a single compound collider (one insert)
batch-merge-diff-material = Different material or different collision groups
batch-merge-separate = Each gets its own collider (multiple inserts)
batch-merge-dynamic-parent = Attached to a dynamic rigid body
batch-merge-attach = Attached via insert_with_parent to the parent body
batch-merge-sensor = Sensor flag is true
batch-merge-sensor-result = Sensor collider does not participate in collision response, only triggers events
batch-erosion-title = Erosion
batch-erosion-lead = Rapier/parry has no built-in clone_eroded API; we rebuild the shape as its round variant with border_radius = erosion_margin.
batch-erosion-cuboid = Converts a hard-edge cuboid to a round cuboid, reducing jitter when stacked.
batch-erosion-cylinder = Cylinder to round cylinder; edge contact is smoother.
batch-erosion-cone = Cone to round cone; the tip is blunted to prevent penetration.
batch-erosion-note = Ball / Capsule shapes are already round; erosion does not change their geometry. Ball and unsupported shapes fall back to shape_from_desc.
batch-ffi-title = FFI entry points
batch-ffi-lead = All pub extern "C" fn; payloads are #[repr(C)] flat structs; cbindgen generates the rigid_body.h header.
batch-limits-title = Capacity limits
batch-limit-max-requests = MAX_BATCH_REQUESTS = 100 000 — maximum requests per batch.
batch-limit-max-compound = MAX_COMPOUND_PARTS = 50 000 — maximum parts in a single compound.
batch-limit-erosion-zero = When erosion_margin = 0, round-variant rebuild is skipped and the original shape is used directly.
batch-example-title = Rust usage example
batch-example-lead = Build a ColliderRequest array, pass to batch_add_colliders; same-material shapes auto-merge into a compound.

# ---- JNI page ----
jni-tag = // mps-jni
jni-title = Java JNI Bindings
jni-desc = mps-jni exports { $methods } methods to org.polaris2023.mps.MPSNative via the jni! / jni_e_c! / jni_space! macros.
jni-codegen-title = Macro code generation
jni-codegen-lead = Three declarative macros wrap a Rust closure into an export_named JNI symbol; type tables live in @ty / @default arms.
jni-codegen-body = jni! handles plain methods that don't need JNIEnv; jni_e_c! declares env / class explicitly for entries that need the JNIEnv or jclass (cosmos load/save, strings, byte arrays); jni_space! is the cosmos entry with jni!'s exact shape. The extra type tables stay in lockstep with jni!'s.
jni-codegen-note = The macro body wraps the closure in catch_unwind(AssertUnwindSafe); on failure it falls back to @default instead of aborting the JVM process.
jni-panic-title = Panic isolation
jni-panic-lead = Any Rust panic is mapped by catch_unwind to ERR_INTERNAL and the failure value of the declared return type (-1 for handles and indices, false for booleans, null for references).
jni-panic-body = A JVM abort is almost unrecoverable, so each export fn has a panic net; the side effect is dirty state — callers should bracket suspect calls between world_step and check last_error_code().
jni-mangle-title = Symbol mangling
jni-mangle-desc = The export_name must match the Java class FQN exactly: '.' becomes underscore, and '_' inside an identifier becomes '_1'.
jni-col-class = Java class
jni-col-symbol = Exported symbol prefix
jni-mangle-note = Forgetting _1 makes System.load succeed but dlsym fail → UnsatisfiedLinkError; the library name is mps (mps-jni's [lib] name), so it needs no _1 itself — underscore mangling applies only to '_' inside the class-FQN identifiers.
jni-groups-title = API surface groups ({ $ffi } extern C entries)
jni-group-abi-title = ABI / version
jni-group-abi-desc = abiVersion / abiSupportsFfm / abiSupportsJni / abiLastErrorCode / abiLastErrorMessage / abiClearLastError / tyndallSourceAbiVersion. The error slot is thread-local per cdylib, so read it from the library that reported the error.
jni-group-world-title = world_*
jni-group-world-desc = create / step / destroy / gravity / force-law install / event registration. { $count } FFI entries.
jni-group-rb-title = rigid_body_*
jni-group-rb-desc = builder chain / state read-write / axis locks / mass_properties. { $count } FFI entries.
jni-group-collider-title = collider_*
jni-group-collider-desc = shape build / friction restitution / collision groups / sensors. { $count } FFI entries.
jni-group-query-title = query_*
jni-group-query-desc = ray_cast / shape_cast / point / intersection / R-tree culling. { $count } FFI entries.
jni-group-events-title = events / ForceLaw
jni-group-events-desc = collision + contact-force ring buffer; Coulomb / AirDrag / Newton / custom force-law install.
jni-group-forces-title = Physics force laws (C1–C4 expansion)
jni-group-forces-desc = solar-wind dynamic pressure / Eddington radiation pressure / X-ray irradiation / pulsar magnetic-dipole torque / Jeans escape / MOND gravity.
jni-group-aero-title = Aerodynamics / fluid
jni-group-aero-desc = aero_apply_surfaces / aero_apply_voxel_grid / fluid AABB drag and buoyancy.
jni-group-arena-title = Arena zero-copy bridge
jni-group-arena-desc = worldGetArenaDirectByteBuffer / cosmosWorldGetArenaDirectByteBuffer wrap the shared arena as a java.nio.ByteBuffer; a segmented arena has no single buffer and is mapped through its per-segment address / size accessors.
jni-group-cosmos-title = cosmos_*
jni-group-cosmos-desc = CosmosWorld create / celestial registration / n-body mutual gravity / Verlet advance / step_n batch.
jni-group-spaceflight-title = spaceflight_*
jni-group-spaceflight-desc = orbital perturbation / specific impulse / propellant budget / write acceleration output to a native buffer (out_accel).
jni-group-disaster-title = disaster_*
jni-group-disaster-desc = disaster_add_typhoon / disaster_add_tornado / disaster_add_hail / disaster_apply_forces: typhoon, tornado and hailstorm fields driving rigid bodies.
jni-group-volcano-title = volcano_*
jni-group-volcano-desc = volcano_add / volcano_apply: eruptive plume flow, lava-bomb ejecta and progressive rigid-body melting.
jni-handle-title = Handle packing
jni-handle-lead = RigidBodyHandle folds into one nonzero jlong: mps-core packs the generation in the high 32 bits and the index in the low 32, plus one; the cosmos world packs the index high and the generation low, plus one. The +1 keeps the first handle distinct from the Java-side failure sentinel 0.
jni-handle-note = Not splitting into two jints keeps ABI alignment with RigidBodyHandleRaw (a single u64) and avoids a generation race between two JNI reads.
jni-arena-title = Zero-copy Arena bridge
jni-arena-lead = worldGetArenaDirectByteBuffer uses NewDirectByteBuffer (a standard JNI API since Java 1.4) to expose the native arena memory directly as a java.nio.ByteBuffer; a segmented arena is rejected and must be mapped segment by segment.
jni-arena-body = The Java side reads/writes purely through DoubleBuffer with no JNI upcalls; the per-frame native→jdoubleArray copy disappears, and the hot path barely sees JNI scheduling. A segmented arena has no single buffer: map every segment through worldGetArenaSegmentAddress / Size.
jni-deploy-title = Deployment
jni-deploy-lib = The cargo build --release -p mps-jni product mps.dll goes into src/main/resources/natives/.
jni-deploy-load = On the Java side, System.loadLibrary("mps") per architecture; on failure UnsatisfiedLinkError carries the offending symbol name.
jni-deploy-version = ABI is negotiated via abiVersion(); mps-web self-reports v{ $version }, any runtime mismatch should cause the caller to abort.
# ---- Debug replay page ----
nav-debug-replay = Debug Replay
replay-tag = // MPS
replay-title = Debug Recording & Replay
replay-desc = Jolt-Viewer-style capture/replay: the debugRecording* JNI surface records a ring buffer of 13-lane body snapshots and exports a replay blob for a canvas renderer.
replay-lifecycle-title = Recording lifecycle
replay-lifecycle-lead = A ring buffer with Jolt-Viewer overflow semantics: once full, the oldest frame is evicted, so a recording never grows unbounded.
replay-lifecycle-note = capture is a silent no-op while not recording, so the hot path can call it unconditionally after every step. max_frames is capped at MAX_OUTPUT_CAPACITY; start() returns 0 and sets ERR_INVALID_ARGUMENT on a bad capacity.
replay-blob-title = Export blob layout
replay-blob-desc = debugRecordingExport is two-phase: call with out = 0 to query the total f64 slot count, allocate, then call again. All values are f64 (handles and the magic are carried as raw bits).
replay-col-slot = Slot
replay-col-value = Value
replay-col-meaning = Meaning
replay-row-frame-count = Number of retained frames.
replay-row-dropped = Oldest frames evicted by the ring (0 unless the ring overflowed).
replay-row-magic = Frame header. The magic slot carries the ASCII tag MPSDR01..MPSDR05 as f64 bits; the version decides which tail sections follow: 01 none, 02 events, 03 scopes and attaches, 04 adds sector metadata, 05 adds domains.
replay-row-body-count = Number of enabled bodies captured for this frame.
replay-row-dt = Frame delta time in seconds — the step dt at capture time.
replay-row-handle = Packed RigidBodyHandleRaw u64, the same packing as worldBodySnapshot: high 32 = generation, low 32 = arena index, plus one so that 0 means invalid.
replay-row-lanes = 13 f64 per body: offset 0 = x, 1 = y, 2 = z, 3..7 = quaternion (i,j,k,w), 7..10 = linear velocity, 10..13 = angular velocity — the same 13-lane layout as worldBodySnapshot; see rigid_body.h `BodySnapshot` for the authoritative lane table.
replay-blob-note = The blob is written in native byte order; read it through a DoubleBuffer with ByteOrder.nativeOrder(). Frame reads during recording are also available via debugRecordingFrame (layout without the leading frame_count/dropped slots).
replay-java-title = Minimal Java replay loop
replay-java-lead = No new dependency: java.lang.foreign (Arena + MemorySegment) for the blob, plus any Canvas/BufferedImage renderer doing a fixed-axis orthographic projection.
replay-java-note = The example keeps only poses for rendering; keep the velocity lanes when you need motion vectors or trail rendering. Every tail section is skipped by its count, so the pose loop is the same for v1 to v5. Handles are stable across frames, so entity colors/labels survive the whole recording.
replay-recenter-title = Floating origin interaction
replay-recenter-lead = A long-haul flight recentering shifts every body by the same offset; recorded frame coordinates jump by that offset exactly once.
replay-recenter-note = Render relative-to-pivot instead of absolute coordinates and the jump disappears from the picture. cosmosWorldRecenter must be called between steps, never mid-step, and writes the applied translation (-pivot); a world whose frame graph is not empty refuses and reports a zero offset.
replay-viz-title = Trajectory viewer
replay-viz-lead = The frame below is a built-in two-frame sample decoded at render time into per-body XZ trajectories (top-down orthographic, one polyline per handle, dot = start, ring = end).
replay-viz-hint = The Rust decoder accepts both MPSDR01 (v1) and MPSDR02 (v2, with event sections) frames; the built-in sample ends with one collision-started event, which the plot reports as a badge.
replay-viz-note = This static plot comes from the built-in sample. Paste a real export into the browser decoder below to inspect its frames without a server.
replay-events-title = Frame tail sections (v2 to v5)
replay-events-lead = Enable with debugRecordingEnableEvents after start: frames then carry the MPSDR02 magic and an event section. Pushing a frame scope or an attachment raises a frame to MPSDR03, star-sector metadata to MPSDR04, and a universe-domain entry to MPSDR05.
replay-events-note = Each version only appends sections, and every section starts with a count slot, so an older viewer can skip what it does not know. Event kinds: 1 = collision-start, 2 = collision-stop, 3 = contact-force, 4 = cross-frame reparent (handleB carries the new frame id + 1); five f64 slots per event.
replay-auto-title = Auto recenter
replay-auto-lead = Instead of deciding when to recenter on the Java side, call cosmosWorldAutoRecenter after each step: it recenters onto the pivot body only when the distance from the origin exceeds the threshold.
replay-auto-note = Returns 1 when the world actually moved (offset written), 0 when it did not: a threshold of 0 or less, a non-finite threshold, an unknown pivot or a non-finite pivot position all return 0 without moving anything. A world whose frame graph is not empty also refuses, with a zero offset.
replay-decoder-title = Decode a blob in the browser
replay-decoder-lead = Paste the Base64 encoding of an exported blob and this page decodes it locally with atob + DataView. Nothing is uploaded: the site is a static export with no backend.
replay-input-label = Base64 blob (whitespace and line breaks are ignored)
replay-input-placeholder = Paste Base64 here, then press Decode (Ctrl+Enter).
replay-decode-action = Decode
replay-decode-idle = Waiting for a blob.
replay-decode-ok = Decoded.
replay-decoder-note = The magic, frame_count, body_count, dt and every 13-lane body row are validated before rendering; an invalid blob reports the first failure instead of partial data. The decoder accepts the v1 and v2 frame layouts only and reports MPSDR03 to MPSDR05 as an unsupported version; the Java sample above skips their tail sections by count.
replay-field-frames = frames
replay-field-dropped = dropped
replay-field-events = events
replay-field-frame = frame
replay-field-bodies = bodies
replay-field-dt = dt
replay-field-handle = handle
replay-field-lanes = lanes
replay-err-empty = Paste a Base64 blob first.
replay-err-base64 = This is not valid Base64.
replay-err-length = The decoded byte length is not a multiple of 8, so it cannot be an f64 slot array.
replay-err-short = The blob is too short: it has no frame_count/dropped header.
replay-err-frame-count = frame_count is not a non-negative integer.
replay-err-magic = Bad frame magic: expected MPSDR01 or MPSDR02.
replay-err-version = Unsupported MPSDR version.
replay-err-header = Truncated frame header.
replay-err-body = body_count is invalid or the body table is truncated.
replay-err-dt = The frame dt is not a finite number.
replay-err-events = The v2 event section is invalid or truncated.
# ---- FFM page ----
ffm-tag = // MPS
ffm-title = Java FFM Bindings
ffm-desc = ABI probing and version negotiation entrypoint for the Foreign Function & Memory API (JEP 454), targeting Java 25+ callers.
ffm-what-title = FFM's role here
ffm-what-lead = mps-ffm is a small probe cdylib: the ABI version, capability bits, the per-cdylib error-slot note and three smoke probes.
ffm-what-body = The actual rigid_body.h entries are still down-called by the Java side directly through Linker.downcallHandle; crates/mps-ffm replicates no method signature. Its job is to let Java get abi_version() the moment the .dll/.so is loaded, decide whether to take the FFM or JNI path, and read the formula-layer error slot through last_error_*.
ffm-surface-title = ABI surface
ffm-surface-lead = One u32 version entry, four #[repr(C)] Bool capability bits, a static per-cdylib error-slot note and three u32 smoke probes.
ffm-surface-note = No world handle crosses this boundary: the recording probe creates and destroys its own world. Java calls these first, then switches into world_create / world_step.
ffm-vs-title = JNI vs FFM comparison
ffm-col-feature = Feature
ffm-row-min-java = Minimum Java
ffm-row-binding = Binding style
ffm-row-jni-bind = Java native methods + explicit export_name symbols
ffm-row-ffm-bind = Linker.downcallHandle + FunctionDescriptor
ffm-row-overhead = Call overhead
ffm-row-jni-over = High (Env per call)
ffm-row-ffm-over = Near-native (compile-time ABI direct link)
ffm-row-memory = Memory management
ffm-row-jni-mem = GetXxxArrayElements + release
ffm-row-ffm-mem = MemorySegment slicing the Arena directly
ffm-row-panic = Panic handling
ffm-row-jni-panic = catch_unwind maps to ERR_INTERNAL
ffm-row-ffm-panic = Caller must respect Rust conventions on its own (UB otherwise)
ffm-layout-title = Linker downcall layout
ffm-layout-desc = The Java side writes a FunctionDescriptor from the C ABI describing args and return types; the Linker produces a method handle invoked via invokeExact.
ffm-header-title = C ABI input
ffm-header-lead = Java treats rigid_body.h as the contract and mirrors #[repr(C)] structs via memory layouts.
ffm-header-cbindgen = The cbindgen-generated rigid_body.h (about 17,000 lines) is the single source of truth.
ffm-header-structs = Vec3 / Quat / ShapeDesc / event records are all #[repr(C)] flat; Java MemoryLayout computes offsets.
ffm-header-load = Linker + SymbolLookup.loaderLookup() loads the mps-ffm probe, with no JNIEnv dependency.
ffm-header-note = Any cbindgen field change forces a Java layout update; abi_version() is the version gatekeeper.
ffm-alloc-title = Allocation strategy
ffm-alloc-segment-title = MemorySegment
ffm-alloc-segment-desc = Each call allocates a temporary segment; the arena allocator closes them together with a clear lifetime.
ffm-alloc-arena-title = Shared Arena
ffm-alloc-arena-desc = Bulk state read/write goes through the mps-core Arena; Java wraps the native address directly (ByteBuffer or MemorySegment), zero-copy, one segment at a time.
ffm-alloc-shared-title = Foundation
ffm-alloc-shared-desc = JNI and FFM both share the mps-core Arena state — different routes, same destination.
ffm-status-title = Current status
ffm-status-body = mps-ffm remains a capability-probing crate; the full JEP 454 downcall bindings are constructed at runtime by the Java side — no generator path yet.
# ---- API Reference page ----
api-tag = // MPS
api-title = API Reference
api-desc = crates/mps-core/include/rigid_body.h exposes { $total } pub extern C entries.
api-header-title = Header surface
api-header-lead = cbindgen 0.29.4 generates it from mps-core's build.rs; { $total } FFI functions are listed, plus a table of the most-used #[repr(C)] handle and record types.
api-header-body = Do NOT hand-edit — any change comes from a pub extern C in mps-core's rapier module; build regenerates it.
api-prefix-title = Function prefix groups
api-prefix-lead = Each export function name has a physics-subsystem prefix; grepping the prefix lists all entries of that module.
api-col-prefix = Prefix
api-col-count = Count
api-col-domain = Responsibility
api-row-world = World / gravity / force laws / events / step
api-row-rigid = RigidBody state / mass / axis locks
api-row-collider = shapes / friction / collision groups / sensors
api-row-query = ray cast / shape cast / point projection / sweeps
api-row-disaster = Typhoon / tornado / hailstorm field sources (world side).
api-row-volcano = Volcanic eruption: plume / lava bombs / melting (world side).
api-prefix-note = The six groups above are a subset of CORE_FFI_COUNT; the remaining prefixes (soft_body_ / space_ / fluid_ / character_ / tyndall_ / anvilkit_ / events / force law) live in their domain sections.
api-handles-title = Common handle types
api-col-type = Type
api-col-scope = Scope
api-handle-world = Physics world; lifecycle from world_create to world_destroy.
api-handle-rigid = Rigid body index+generation, packed as u64, reused across calls.
api-handle-collider = Collider index+generation; may be detached from its parent rigid body.
api-handle-rb-build = Builder chain; rigid_body_builder_build consumes it and returns a RigidBodyMemHandle that world_insert_rigid_body consumes.
api-handle-col-build = Collider builder; collider_builder_build returns a ColliderMemHandle that world_insert_collider or world_insert_collider_with_parent consumes.
api-handle-joint = Joint builder; world_insert_impulse_joint consumes it even when the insert fails, so never destroy it afterwards (only a null pointer is left alone).
api-handle-rtree = Broad-phase R-tree for collider/query culling.
api-handle-crbtree = C-side red-black tree for joints / collision pairs, O(log n) queries.
api-handle-cc = Character controller handle wrapping capsule scan + contact solve.
api-records-title = Flat record types
api-records-lead = All #[repr(C)] flat, written cleanly by Java / JNI / FFM ends alike.
api-record-vec3 = Vec3 — three f64 axes in x/y/z order.
api-record-quat = Quat — (i, j, k, w) quaternion; builders convert to axis-angle.
api-record-aabb = AabbDesc — min/max bounds for query ranges.
api-record-shape = ShapeDesc — shape_type + a/b/c/d params, covering sphere / cuboid / capsule / cone etc.
api-record-event = CollisionEventRecord / ContactForceEventRecord — event ring buffer payloads.
api-record-filter = QueryFilterDesc / InteractionGroupsDesc — query filter bitmasks.
api-error-title = Error reporting
api-error-lead = A thread-local error code + message; always check the function return value first.
api-error-note = Subsequent calls in the same frame overwrite the previous error; you must last_error_clear() immediately after a read to judge the next failure cleanly.
api-lifecycle-title = World lifecycle call sample
api-stability-title = ABI stability contract
api-stability-cbindgen = rigid_body.h is cbindgen-generated; skipping hand-edits is a hard error.
api-stability-repr = All public structs are #[repr(C)] with fixed field order, alignment, and padding.
api-stability-version = Version negotiation goes through the mps-ffm probe's abi_version(); callers must abort when the runtime value differs from the one they were built against.
api-stability-redline = Formula modules publish their own extern C entries through the mps-ffm cdylib; only mps-core pub extern C fn enter rigid_body.h. The C ABI red line is guarded by cargo build -p mps-core + a header git diff.
# ---- Footer ----
footer-text = MPS Motion Physics System v{ $version }
nav-group-overview = Overview
nav-group-core = mps-core
nav-group-cosmos = mps-cosmos
nav-group-formula = mps-formula
nav-group-jni = mps-jni
nav-group-ffm = mps-ffm

# ---- Shell UI (top bar, search, on-this-page rail, code frames) ----
ui-nav = Documentation
ui-menu = Open navigation
ui-breadcrumb = Breadcrumb
ui-search = Search docs
ui-search-placeholder = Search chapters, API, formulas…
ui-search-hint = Type a keyword, ↑↓ to move, Enter to jump
ui-search-results = %n% results
ui-search-empty = No matching results
ui-toc = On this page
ui-copy = Copy
ui-copied = Copied
ui-code-text = Text
ui-top = Back to top
ui-lang = Switch language
# ---- Soft Body (Phases 0–21) ----
soft-tag = Soft Body
soft-title = Soft Body Physics
soft-desc = XPBD / MassSpring deformable bodies — cloth, tetrahedral volume meshes, voxel terrain, 22 capability upgrades (Phases 0–21), plus a zero-fork FFI safety line (Phases 22–25): contact-force readback, per-particle impulse, AABB readback, deep clone, binary state save/restore, and per-particle velocity write.

soft-overview-title = Overview
soft-overview-lead = A soft body is a collection of particles connected by distance constraints (XPBD) and/or springs (MassSpring), optionally wrapped in a triangle shell or a tetrahedral volume mesh.
soft-overview-body = Every soft body owns an independent gravity vector, a sleep flag, and a set of XPBD distance constraints plus MassSpring springs. The solver is selected per body via soft_body_configure_solver — XPBD for stiff structural cloth/flesh, MassSpring for bouncy rope/jelly. State is read back through the soft_body_read_* bulk calls; the shared Arena carries only rigid bodies and colliders.

soft-solver-title = Solver
soft-solver-desc = Two solvers share the same particle buffer; a new body starts in MassSpring, and soft_body_configure_solver(world, id, solver_mode, iterations, compliance) switches it (XPBD is required for distance and tetra constraints).
soft-solver-li-1 = XPBD — rigid-compliance distance constraints with per-constraint compliance and compression; pairs with tetrahedral volume conservation for incompressible flesh.
soft-solver-li-2 = MassSpring — Hookean springs (soft_body_add_spring) with per-spring stiffness; cheap and stable for ropes, cloth, and gelatin.
soft-solver-li-3 = Per-constraint stretch and compression compliance (soft_body_set_distance_constraint_compliance / soft_body_set_distance_constraint_compression) plus body-level orthotropic axes (soft_body_set_anisotropy) give directional stiffness.

soft-data-title = Data Model
soft-data-desc = A soft body is four parallel arrays plus two constraint sets, all read back through the soft_body_read_* FFI calls.
soft-data-li-1 = Particles — soft_body_add_particle(x, y, z, mass, pinned); mass is ignored when pinned, which sets inv_mass = 0; read via soft_body_read_particles.
soft-data-li-2 = Tetrahedra — soft_body_add_tetrahedron(a,b,c,d) for volume meshes; rest volume cached for conservation; read via soft_body_read_tetrahedra.
soft-data-li-3 = Triangles — soft_body_add_triangle(a,b,c) build the shell; read via soft_body_read_triangles.
soft-data-li-4 = Edges — springs and distance constraints; read via soft_body_read_edges.

soft-cap-title = Capability Matrix (Phases 0–21)
soft-cap-lead = Each card maps to a real soft_body_* FFI delivered in the workspace. Phases 22–25 add a zero-fork FFI safety line; the wider 96-entry surface also ships stress and rest-length read/write, rope and grid builders, Phase 27–34 material models, and soft_body_voxel_build / soft_body_voxel_dig with granular_link_voxel_dig.

soft-cap-01-title = Base Body & Particles
soft-cap-01-desc = soft_body_create + soft_body_add_particle; free or pinned particles with independent inv_mass. The foundation every later feature builds on.
soft-cap-02-title = Triangle Shell
soft-cap-02-desc = soft_body_add_triangle registers the 3 structural edges as distance constraints; the shell drives cloth and surface contact.
soft-cap-03-title = Tetrahedral Volume Mesh
soft-cap-03-desc = soft_body_add_tetrahedron + soft_body_build_tetra_mesh build a volumetric body; resting signed volumes are cached, and soft_body_set_volume_conservation makes the mesh incompressible.
soft-cap-04-title = Springs (MassSpring)
soft-cap-04-desc = soft_body_add_spring + soft_body_set_spring_stiffness — Hookean links for ropes, cloth, and jelly with tunable stiffness.
soft-cap-05-title = Distance Constraints
soft-cap-05-desc = soft_body_add_distance_constraint with per-constraint compliance and compression; the XPBD structural backbone.
soft-cap-06-title = Cloth & Bending
soft-cap-06-desc = soft_body_add_bending adds a cross-diagonal distance constraint for bending resistance, reusing the XPBD distance solver with no new mechanics.
soft-cap-07-title = Wind Field
soft-cap-07-desc = soft_body_apply_wind + soft_body_clear_wind — every free particle feels a constant wind acceleration plus linear drag (F = m·accel − m·drag·v); there is no flag variant.
soft-cap-08-title = Sleep Diagnostics
soft-cap-08-desc = soft_body_is_sleeping / soft_body_sleep / soft_body_wake — persistent-island sleep states keep a settled body off the solver.
soft-cap-09-title = Rigid Anchoring
soft-cap-09-desc = soft_body_attach_particle / soft_body_detach_particle bind a particle to a rigid body (fixed point, rope end, pinned cloth corner).
soft-cap-10-title = Tearing
soft-cap-10-desc = soft_body_set_tear_strain — a distance constraint breaks when its strain exceeds the threshold, so cloth rips under load.
soft-cap-11-title = Plasticity
soft-cap-11-desc = soft_body_set_plasticity — constraints retain a fraction of deformation as permanent offset, so soft bodies dent and stay dented.
soft-cap-12-title = Pressurization
soft-cap-12-desc = soft_body_set_pressure — an outward pressure · area force along the face normal of every free particle of a closed triangle shell (balloons, airbags, bladders).
soft-cap-13-title = Self-Collision
soft-cap-13-desc = soft_body_set_self_collision — free particles closer than 2·radius are pushed apart; direct structural neighbours are excluded.
soft-cap-14-title = Soft–Soft Collision
soft-cap-14-desc = soft_body_set_cross_collision — when both bodies enable it, free particles closer than 2·min(radius_a, radius_b) are pushed apart (piling, stacking, squishing).
soft-cap-15-title = Independent Gravity
soft-cap-15-desc = soft_body_set_gravity — each body carries its own gravity vector, decoupled from the world gravity used by rigid bodies.
soft-cap-16-title = Volume Conservation
soft-cap-16-desc = soft_body_set_volume_conservation + soft_body_total_volume — an XPBD constraint holds total tetrahedral volume (incompressible flesh, water balloons).
soft-cap-17-title = Cohesion
soft-cap-17-desc = soft_body_set_cohesion — free particles of two separate soft bodies within radius stick at that radius, and the bond tears beyond break_distance.
soft-cap-18-title = Structural Damping
soft-cap-18-desc = soft_body_set_damping — velocity-proportional damping suppresses jitter and rings the body to rest.
soft-cap-19-title = Anisotropic Compliance
soft-cap-19-desc = soft_body_set_anisotropy — orthotropic stiffness axes divide each edge's compliance by nᵀ·diag(x,y,z)·n, so edges along a stiffer axis resist stretch more.
soft-cap-20-title = Soft–Soft Friction
soft-cap-20-desc = soft_body_set_self_collision_friction + soft_body_set_cross_collision_friction — Coulomb tangential damping on self and cross contacts (μ ∈ [0,1]).
soft-cap-21-title = Adaptive Tetrahedral Subdivision
soft-cap-21-desc = soft_body_subdivide_tetrahedra — barycentric 1→4 split of tets whose longest edge exceeds a threshold; sub-volumes sum to the parent so volume stays conserved.
soft-cap-22-title = Read/Write API
soft-cap-22-desc = soft_body_read_particles / _read_tetrahedra / _read_triangles / _read_edges + soft_body_get_particle — the full body state is read back through bulk FFI calls, not the shared Arena.

soft-p25-title = FFI Safety Line (Phases 22–25)
soft-p25-lead = Six pure mps-core additions — each walks the SoftBody public fields directly, none touches the rapier3d fork. They expose state read-back, clone, binary (de)serialization, and direct velocity write for save/restore, replay, and networked soft-body snapshots.
soft-p25-1-title = Contact-Force Readback
soft-p25-1-desc = soft_body_read_contact_force — net contact force per free particle, summed over every active contact pair touching its proxy collider. Read-only diagnostics for grasp/squish force.
soft-p25-2-title = Per-Particle Impulse
soft-p25-2-desc = soft_body_apply_particle_impulse — p.vel += J·inv_mass; pinned (inv_mass==0) is a no-op. Kick a single node without rebuilding the body.
soft-p25-3-title = AABB / Centroid Readback
soft-p25-3-desc = soft_body_read_aabb — min/max corner and centroid from particle positions; any out pointer may be null to skip it.
soft-p25-4-title = Deep Clone
soft-p25-4-desc = soft_body_clone — SoftBody::clone into a fresh id with collide=false, so the copy integrates independently and never shares the source proxy.
soft-p25-5-title = Binary State Save / Restore
soft-p25-5-desc = soft_body_state_size + soft_body_save_state + soft_body_restore_state — hand-rolled little-endian blob over every public field (Option/enum/RigidBodyHandle packed via into_raw_parts). Corrupt magic/version/truncation returns FALSE with no half-built body left behind.
soft-p25-6-title = Per-Particle Velocity Write
soft-p25-6-desc = soft_body_set_particle_velocity — overwrite particle.vel; pinned / out-of-range / unknown id return FALSE. The write counterpart to soft_body_get_particle.

soft-p25-map-title = Phase 25 FFI <-> JNI  (zero-fork, mps-core only)
soft-p25-map-note = Each C FFI maps 1:1 to a Java JNI method. All eight are pure mps-core additions that never touch the rapier3d fork. Return + guard column shows the success type and the failure path.
soft-p25-map-body = FFI                                      JNI                               ret / guard
  soft_body_read_contact_force        softBodyReadContactForce        u32 count / bad id -> 0
  soft_body_apply_particle_impulse     softBodyApplyParticleImpulse     bool / pinned skip, bad id -> false
  soft_body_read_aabb                  softBodyReadAabb                 bool / null out ptr ok
  soft_body_clone                      softBodyClone                    u32 new id / fail -> u32::MAX
  soft_body_state_size                 softBodyStateSize                u32 bytes / fail -> u32::MAX
  soft_body_save_state                 softBodySaveState                bool / small buf -> false
  soft_body_restore_state              softBodyRestoreState             bool / bad magic -> false
  soft_body_set_particle_velocity      softBodySetParticleVelocity      bool / pinned|oob|bad id -> false

soft-api-title = FFI Surface
soft-api-desc = The soft-body subsystem is exposed symmetrically across C FFI, Java JNI, and the integration tests.
soft-api-stat-ffi = C FFI functions
soft-api-stat-jni = JNI methods
soft-api-stat-tests = integration tests

# ---- Cosmos sub-pages (Plan D split) ----
cosmos-land-title = Feature pages
cosmos-land-lead = Cosmos is split into six capability pages — click through for the real functions and FFI behind each.
nav-cosmos-world = World & Bodies
nav-cosmos-gravity = Gravity & n-body
nav-cosmos-integrator = Integrators
nav-cosmos-orbit = Orbit & Diagnostics
nav-cosmos-flight = Flight & Perturbation
nav-cosmos-arena = Arena & JNI
nav-moons = Moons
cw-tag = // mps-cosmos
cw-title = World & Bodies
cw-desc = CosmosWorld — an independent orbital-scale world, separate from mps-core's Rapier World.
cw-overview-title = Overview
cw-overview-lead = A CosmosWorld owns its own integration domain: an optional central body, the Sun position, and whatever celestial bodies you register.
cw-overview-body = Unlike mps-core, there is no rigid-body contact solver — CosmosWorld advances bodies purely through gravity + integrator. Bodies are inserted individually (cosmos_world_insert_body) or as gravity sources (cosmos_world_insert_body_as_gravity_source), and the Sun / central body are configured via cosmos_world_set_sun_position / cosmos_world_set_central_body.
cw-bodies-title = Celestial catalogue
cw-bodies-desc = cosmos_world_add_celestial registers a DE441 body as a gravity source by id (0=Sun..9=Neptune), and cosmos_world_add_moon does the same for the 30 natural satellites; a new CosmosWorld has no celestial sources, so nothing is preloaded at init.
cw-batch-title = n-body source registration
cw-batch-desc = cosmos_world_add_n_body registers one already-inserted body (handle plus mass in kg) as an n-body mutual-attraction point source; it is not a bulk insert. Bulk read-back is cosmosWorldDynamicBodySnapshot over the Arena.
cw-ffi-title = C FFI surface
cw-ffi-desc = The world layer exposes the create / build / insert / step lifecycle.
cw-ffi-1 = cosmos_world_create / cosmos_world_destroy — own the orbital world.
cw-ffi-2 = cosmos_satellite_builder / cosmos_fixed_body_builder — satellite or fixed (celestial) body.
cw-ffi-3 = cosmos_builder_set_gravity_scale / cosmos_builder_set_linear_damping / cosmos_builder_set_angular_damping / cosmos_builder_lock_translations — body parameters.
cw-ffi-4 = cosmos_world_insert_body / cosmos_world_insert_body_as_gravity_source — add to the world.
cw-ffi-5 = cosmos_world_set_central_body / cosmos_world_set_sun_position / cosmos_world_set_perturbation — domain config.
cw-ffi-6 = cosmos_world_step / cosmos_world_step_n — advance one or N frames.
cg-tag = // mps-cosmos
cg-title = Gravity & n-body
cg-desc = Adaptive celestial gravity (ellipsoid, spherical harmonics, J2-J6 zonals, point mass), pairwise n-body mutual gravity, and an SIMD far-field monopole path.
cg-overview-title = Overview
cg-overview-lead = Every frame computes GM·m/r² across all registered n-body sources — the signature trait of CosmosWorld.
cg-overview-body = celestial_acceleration picks the model by r/R: ellipsoid below 2R when flattening is non-zero, spherical harmonics from 2R to 10R when degree 2 or higher, J2-J6 zonal harmonics from 10R to 100R, and point mass plus J2 beyond 100R. gravity.rs also provides point_mass_acceleration, the pairwise n_body_acceleration sum with the monopole / irregular near-field rule (NEAR_FIELD_FACTOR times bounding radius), and gm_from_mass; n_body_acceleration_reduce and far_field_monopole_simd live in integrator.rs, together with the central body's 1PN/2PN terms in total_acceleration.
cg-fn-title = Functions
cg-fn-desc = Pure helpers; celestial and n-body gravity live in gravity.rs, while the parallel reduce and SIMD far field live in integrator.rs.
cg-fn-1 = point_mass_acceleration / celestial_acceleration — acceleration from one source.
cg-fn-2 = n_body_acceleration (gravity.rs) / n_body_acceleration_reduce (integrator.rs) — pairwise mutual gravity over all sources.
cg-fn-3 = far_field_monopole_simd (integrator.rs) — SIMD monopole sum for the far field.
cg-fn-4 = gm_from_mass — GM from mass via the gravitational constant.
cg-fn-5 = NBodySource::monopole / irregular / near_field_threshold — build a pure point source or an extended mass distribution, and report the near-field radius.
cg-ffi-title = Gravity source FFI
cg-ffi-desc = cosmos_world_insert_body_as_gravity_source inserts a builder and registers its mass as an n-body source so it attracts other bodies; the plain cosmos_world_insert_body inserts without registering gravity. cosmos_hill_radius_for (orbit page) sizes the sphere of influence.
ci-tag = // mps-cosmos
ci-title = Integrators
ci-desc = Six selectable integration modes: RapierForce, velocity-Verlet, Yoshida4 (fourth order, the Rust default), ForestRuth8 (eighth order), and Yoshida4Kahan / ForestRuth8Kahan.
ci-overview-title = Overview
ci-overview-lead = CosmosWorld exposes six OrbitIntegration modes; the Rust CosmosWorldConfig defaults to Yoshida4 (fourth-order symplectic), while the C entry cosmos_world_create selects one explicitly with orbit_integration (0 = RapierForce, 1 = Verlet, 2 = Yoshida4, 3 = Yoshida4Kahan, 4 = ForestRuth8, 5 = ForestRuth8Kahan).
ci-overview-body = integrator.rs provides verlet_step as the Verlet baseline; explicit_highorder_step / advance_highorder run Yoshida4 (three stages, fourth order) and ForestRuth8 (15 McLachlan stages, eighth order); explicit_highorder_kahan_step / advance_highorder_kahan add Kahan-compensated position/velocity accumulation for long arcs. total_acceleration folds celestial gravity, n-body and perturbation into one vector and applies the central body's 1PN/2PN correction; snapshot_source_positions caches source positions.
ci-fn-title = Functions
ci-fn-desc = The stepper family in integrator.rs.
ci-fn-1 = verlet_step — baseline velocity-Verlet advance.
ci-fn-2 = explicit_highorder_step / advance_highorder — Yoshida4 (4th order) and ForestRuth8 (8th order) symplectic steps.
ci-fn-3 = explicit_highorder_kahan_step / advance_highorder_kahan — either higher order plus Kahan-compensated accumulation, low drift over long arcs.
ci-fn-4 = total_acceleration — celestial gravity, n-body and perturbation summed, with the central body's 1PN/2PN correction.
ci-fn-5 = snapshot_source_positions — cache source positions for the far field.
ci-toggle-title = Parallel & SIMD toggles
ci-toggle-desc = nb_parallel_for_workload turns on the inner parallel pairwise reduction only when there are at least 8 sources and at most 64 bodies, with COSMOS_NB_PARALLEL=1/0 forcing it on/off; ff_simd_enabled selects the SIMD far-field monopole and is on unless COSMOS_FARFIELD_SIMD=0. Both routes are bit-identical to the serial path.
co-tag = // mps-cosmos
co-title = Orbit & Diagnostics
co-desc = Six-element conversion, Hill radius, mean motion, eccentricity vector, Kozai period, and state snapshots.
co-overview-title = Overview
co-overview-lead = orbit.rs turns a state vector into classical elements; the reverse conversion is elements_to_state in mps_formula::spaceflight::kepler. orbit_diagnostics.rs exposes the diagnostics used to monitor drift.
co-overview-body = orbit.rs's elements_of turns a state vector into Keplerian elements. orbit_diagnostics.rs adds mean_motion, mean_motion_ratio, eccentricity_vector, and kozai_period (the Kozai–Lidov cycle period), each with its own C ABI (cosmos_mean_motion and friends). cosmos_hill_radius_for sizes the Hill sphere of influence for a body. State snapshots (cosmos_world_dynamic_body_snapshot / _count) write every dynamic body's handle and pose in one call, without per-body JNI.
co-fn-title = Functions
co-fn-desc = Element and diagnostic helpers.
co-fn-1 = State vector → six elements (elements_of in orbit.rs); the reverse is elements_to_state in mps_formula::spaceflight::kepler.
co-fn-2 = cosmos_hill_radius_for — Hill sphere radius for a body.
co-fn-3 = mean_motion / mean_motion_ratio — orbital rate and resonance ratio.
co-fn-4 = eccentricity_vector — orbit shape / orientation.
co-fn-5 = kozai_period — Kozai–Lidov oscillation period.
co-snap-title = State snapshots
co-snap-desc = cosmos_world_dynamic_body_snapshot_count + cosmos_world_dynamic_body_snapshot write every dynamic body's handle and pose (pos3 + quat4, 7 f64 per body) into caller buffers in one call, without the Arena, for drift monitoring and plotting.
cf-tag = // mps-cosmos
cf-title = Flight & Perturbation
cf-desc = Rotorcraft 6-DOF dynamics, a stateful flight controller, trim, longitudinal stability, finite burns and propellant, and environmental perturbations.
cf-dyn-title = Flight dynamics
cf-dyn-lead = flight/dynamics.rs — 6-DOF force/moment synthesis from rotor, atmosphere and gravity, advanced by one semi-implicit Euler step.
cf-dyn-desc = total_forces_and_moments and simulate_one_step advance a rotorcraft rigid body; RigidBodyState::from_body reads the body and linvel_body gives the body-frame velocity; flat_plate_area gives the equivalent flat-plate area and default_airfoil the rotor's linear airfoil; FlightControls::valid validates input; rocket_burn_step and apply_burn_to_state compute propellant use and the velocity increment.
cf-trim-title = Trim
cf-trim-desc = flight/trim.rs — hover_target / level_flight_target define the target equilibrium; Trimmer solves it with Newton–Raphson and a central-difference Jacobian, for collective + lateral cyclic (hover) or collective + longitudinal cyclic + throttle (level flight).
cf-stab-title = Stability
cf-stab-desc = flight/stability.rs — linearize builds the state matrix; longitudinal_modes / longitudinal_submatrix expose the short/phugoid modes; power_iteration finds the dominant eigenvalue.
cf-pert-title = Perturbation
cf-pert-desc = perturbation/* — atmospheric drag, solar radiation pressure, solar-wind dynamic pressure, tidal torque and dynamical friction (reusing mps_formula::spaceflight and heliophysics), injected during the step; the density entry point selects US76 or a planet model from the central body and can add space weather.
ca-tag = // mps-cosmos
ca-title = Arena & JNI
ca-desc = Cosmos ships its own SharedArena (COSMAREN) — the orbital-scale twin of mps-core's shared_arena.
ca-overview-title = Overview
ca-overview-lead = Java reads/writes body state through a DirectByteBuffer with no per-body JNI call.
ca-overview-body = arena.rs holds a seqlock-guarded body slot; ffi.rs exposes the address and size so Java maps it as a DirectByteBuffer. This mirrors mps-core's arena bridge but is sized for orbital bodies. COSMAREN layout version 5 (COSMOS_ARENA_VERSION): 128-byte header and 256-byte body slot; frame_generation at header offset 112, the slot flags word at offset 152 (bit 0 = changed); 64-byte command slots with cmd_write at header offset 44. Above 1 GiB the arena is mapped in segments. cosmos_world_get_shared_arena_address / _size parallel worldGetArenaDirectByteBuffer.
ca-ffi-title = Arena FFI
ca-ffi-desc = Create / destroy / query the shared arena.
ca-ffi-1 = cosmos_world_create_shared_arena / cosmos_world_destroy_shared_arena — own the Arena.
ca-ffi-2 = cosmos_world_get_shared_arena_address / cosmos_world_get_shared_arena_size — map into Java.
ca-ffi-3 = cosmos_world_dynamic_body_snapshot(_count) — one call copies the dynamic bodies' handles and poses (7 f64 per body), not through the Arena.
ca-jni-title = JNI batch API
ca-jni-desc = mps-jni exposes cosmosWorld* methods; bulk state read-back goes through cosmosWorldDynamicBodySnapshot / cosmosWorldDynamicBodySnapshotCount in one call into native direct-memory pointers allocated on the Java side (7 f64 per body), with no per-body JNI and no Arena.

# ---- Cosmos sub-page FFI<->JNI maps ----
cw-map-title = FFI <-> JNI  (src: implementation module)
cw-map-note = C FFI (snake_case) maps 1:1 to Java JNI (camelCase). After a builder is inserted, ownership transfers to the world. The src column names the real implementation module in mps-cosmos.
cw-map-body = FFI                                   JNI                          src
  cosmos_world_create                  cosmosWorldCreate            world.rs
  cosmos_world_destroy                 cosmosWorldDestroy           world.rs
  cosmos_satellite_builder            cosmosSatelliteBuilder       bodies.rs
  cosmos_fixed_body_builder           cosmosFixedBodyBuilder       bodies.rs
  cosmos_builder_set_gravity_scale     cosmosBuilderSetGravityScale bodies.rs
  cosmos_builder_set_linear_damping    cosmosBuilderSetLinearDamping bodies.rs
  cosmos_builder_set_angular_damping   cosmosBuilderSetAngularDamping bodies.rs
  cosmos_builder_lock_translations     cosmosBuilderLockTranslations bodies.rs
  cosmos_world_insert_body             cosmosWorldInsertBody        world.rs
  cosmos_world_insert_body_as_gravity_source cosmosWorldInsertBodyAsGravitySource world.rs + gravity.rs
  cosmos_world_set_central_body        cosmosWorldSetCentralBody    world.rs
  cosmos_world_set_sun_position        cosmosWorldSetSunPosition    world.rs
  cosmos_world_set_perturbation        cosmosWorldSetPerturbation   world.rs + perturbation/
  cosmos_world_step                    cosmosWorldStep              world.rs -> integrator.rs
  cosmos_world_step_n                  cosmosWorldStepN             world.rs -> integrator.rs
  cosmos_world_add_celestial          cosmosWorldAddCelestial       world.rs + gravity.rs
  cosmos_world_add_n_body              cosmosWorldAddNBody          world.rs + gravity.rs
cg-map-title = FFI <-> JNI  (src: implementation module)
cg-map-note = Gravity source registration is the only FFI in this layer; the acceleration functions run inside cosmosWorldStep. The src column names where they live.
cg-map-body = FFI                                                       JNI  src
  cosmos_world_insert_body_as_gravity_source  cosmosWorldInsertBodyAsGravitySource  world.rs -> gravity.rs
  # point_mass_acceleration / n_body_acceleration_reduce / far_field_monopole_simd
  #   are called inside cosmosWorldStep - implemented in gravity.rs + integrator.rs
  # no standalone FFI/JNI.
ci-map-title = FFI <-> JNI  (src: implementation module)
ci-map-note = Stepping is the only FFI in this layer; the stepper family is selected internally by orbit_integration / verlet_substeps. The src column names where they live.
ci-map-body = FFI                          JNI                 src
  cosmos_world_step    cosmosWorldStep    world.rs -> integrator.rs
  cosmos_world_step_n  cosmosWorldStepN  world.rs -> integrator.rs
  # verlet_step / explicit_highorder_step / advance_highorder_kahan
  #   live in integrator.rs, chosen by orbit_integration + verlet_substeps
  # no standalone JNI.
co-map-title = FFI <-> JNI  (src: implementation module)
co-map-note = Hill radius is implemented by world.rs's hill_radius_for and has both cosmos_hill_radius_for and cosmosHillRadiusFor; the four diagnostics also have FFI and JNI exits (with an out address). Snapshots are a bulk copy in ffi.rs and do not go through the Arena.
co-map-body = FFI                                                   JNI  src
  cosmos_hill_radius_for                    cosmosHillRadiusFor                    ffi.rs -> world.rs
  cosmos_mean_motion                        cosmosMeanMotion                       ffi.rs -> orbit_diagnostics.rs
  cosmos_mean_motion_ratio                  cosmosMeanMotionRatio                  ffi.rs -> orbit_diagnostics.rs
  cosmos_eccentricity_vector                cosmosEccentricityVector               ffi.rs -> orbit_diagnostics.rs
  cosmos_kozai_period                       cosmosKozaiPeriod                      ffi.rs -> orbit_diagnostics.rs
  cosmos_hohmann_departure_velocity         (FFI only)                             ffi.rs -> orbit.rs
  cosmos_world_dynamic_body_snapshot        cosmosWorldDynamicBodySnapshot         ffi.rs
  cosmos_world_dynamic_body_snapshot_count  cosmosWorldDynamicBodySnapshotCount    ffi.rs
  # elements_of is Rust-only; the snapshot writes caller buffers and never the Arena.
cf-map-title = FFI <-> JNI  (src: implementation module)
cf-map-note = The flight controller has its own C ABI (cosmos_flight_*), with JNI for its lifecycle and principal inertia while evaluate / step / trim are FFI only; perturbation/* has no standalone FFI/JNI and its forces are injected inside cosmosWorldStep. The src column names where they live.
cf-map-body = FFI                                        JNI  src
  cosmos_flight_controller_create          cosmosFlightControllerCreate        world.rs -> flight/controller.rs
  cosmos_flight_controller_destroy         cosmosFlightControllerDestroy       world.rs -> flight/controller.rs
  cosmos_flight_controller_exists          cosmosFlightControllerExists        world.rs -> flight/controller.rs
  cosmos_flight_set_principal_inertia      cosmosFlightSetPrincipalInertia     world.rs -> flight/controller.rs
  cosmos_flight_clear_principal_inertia    cosmosFlightClearPrincipalInertia   world.rs -> flight/controller.rs
  cosmos_flight_principal_inertia_out      cosmosFlightPrincipalInertiaOut     world.rs -> flight/controller.rs
  cosmos_flight_set_controls               (FFI only)                          world.rs -> flight/controller.rs
  cosmos_flight_controls_out               (FFI only)                          world.rs -> flight/controller.rs
  cosmos_flight_evaluate                   (FFI only)                          world.rs -> flight/controller.rs
  cosmos_flight_step                       (FFI only)                          world.rs -> flight/controller.rs
  cosmos_flight_trim_hover                 (FFI only)                          world.rs -> flight/trim.rs
  cosmos_flight_trim_level                 (FFI only)                          world.rs -> flight/trim.rs
  cosmos_rocket_burn_step                  (FFI only)                          ffi.rs -> flight/dynamics.rs
  cosmos_apply_body_burn                   (FFI only)                          world.rs -> flight/dynamics.rs
  # perturbation/* has no standalone FFI/JNI; its forces are injected inside cosmosWorldStep.
ca-map-title = FFI <-> JNI  (src: implementation module)
ca-map-note = The arena exposes its address/size (plus the segment accessors) to Java as a DirectByteBuffer; snapshots are a separate bulk-copy path that does not use the Arena.
ca-map-body = FFI                                              JNI                              src
  cosmos_world_create_shared_arena     cosmosWorldCreateSharedArena     world.rs -> arena.rs
  cosmos_world_destroy_shared_arena    cosmosWorldDestroySharedArena    world.rs -> arena.rs
  cosmos_world_get_shared_arena_address cosmosWorldGetSharedArenaAddress arena.rs
  cosmos_world_get_shared_arena_size     cosmosWorldGetSharedArenaSize     arena.rs
  cosmos_world_get_shared_arena_rejected_commands  (FFI only)               arena.rs
  cosmos_world_get_shared_arena_segment_count        cosmosWorldGetSharedArenaSegmentCount        arena.rs -> mps_arena::segments
  cosmos_world_get_shared_arena_segment_address      cosmosWorldGetSharedArenaSegmentAddress      arena.rs -> mps_arena::segments
  cosmos_world_get_shared_arena_segment_size         cosmosWorldGetSharedArenaSegmentSize         arena.rs -> mps_arena::segments
  cosmos_world_get_shared_arena_segment_logical_start cosmosWorldGetSharedArenaSegmentLogicalStart arena.rs -> mps_arena::segments
  cosmos_world_get_shared_arena_segment_body_base    cosmosWorldGetSharedArenaSegmentBodyBase    arena.rs -> mps_arena::segments
  cosmos_world_get_shared_arena_segment_body_capacity cosmosWorldGetSharedArenaSegmentBodyCapacity arena.rs -> mps_arena::segments
  cosmos_world_get_shared_arena_segment_handle_base  cosmosWorldGetSharedArenaSegmentHandleBase  arena.rs -> mps_arena::segments
  cosmos_world_get_shared_arena_segment_handle_capacity cosmosWorldGetSharedArenaSegmentHandleCapacity arena.rs -> mps_arena::segments
  cosmos_world_dynamic_body_snapshot        cosmosWorldDynamicBodySnapshot       ffi.rs
  cosmos_world_dynamic_body_snapshot_count  cosmosWorldDynamicBodySnapshotCount  ffi.rs

moons-title = Natural Satellites (Moons)
moons-desc = Precision data for { $count } regular moons of the major planets, preloaded in `mps_formula::celestial_data::MOONS` (NASA Planetary Fact Sheet / JPL).
moons-catalog-title = Satellite catalogue
moons-catalog-lead = Each moon is a point-mass gravity source. GM is in 10^9 m3/s2, radius and semi-major axis in km, orbital period in days (retrograde orbits use the absolute magnitude).
moons-source-note = Sources: NASA Planetary Fact Sheet, JPL. Irregular inner satellites carry small eccentricities; values are mean elements.
moons-col-planet = Parent planet
moons-col-name = Moon
moons-col-gm = GM (10^9 m3/s2)
moons-col-radius = Radius (km)
moons-col-sma = Semi-major axis (km)
moons-col-period = Period (days)
moons-ffi-title = Inject a moon into a CosmosWorld
moons-ffi-lead = Moons reuse the celestial gravity infrastructure via `add_moon`, which converts a `Moon` to a `CelestialBody` (max_degree=0, no spherical harmonics) and registers it as a gravity source.
moons-ffi-body = cosmos_world_add_moon(world: *mut CosmosWorld, moon_index: i32) -> i32
    // moon_index = index into MOONS; returns source index or -1 (out of range / null world)
    let idx = cosmos_world_add_moon(world, 0); // Earth's Moon
# character_body / sensor_zone / vehicle_controller (Phase 3c/3d/3e)
nav-character-body = Character Body
char-tag = New body type
char-title = Character Body
char-desc = A kinematic character controller that drives a kinematic-position-based rigid body - walk, slide, and step over terrain without tunnelling.
char-overview-title = Overview
char-overview-lead = The character body wraps rapier's KinematicCharacterController and a kinematic rigid body.
char-overview-body = You create a character with a shape plus translation, then each step call character_body_move with the desired translation. The controller shape-casts against the world to resolve collisions, slopes and steps, and the result is written back to the kinematic body.
char-api-title = C ABI
char-api-desc = Twenty entry points cover creation, stepping, tuning, position read-back and teardown.
char-cap-title = Capabilities
char-cap-lead = What the character body gives you out of the box.
char-cap-01-title = Collision-safe movement
char-cap-01-desc = shape_cast based resolve means the character never tunnels through walls or floors.
char-cap-02-title = Grounded detection
char-cap-02-desc = character_body_move returns an EffectiveCharacterMovement with the resolved translation and a grounded flag.
char-cap-03-title = No self-collision
char-cap-03-desc = The character's own collider is excluded from its shape-cast by a query filter, so it never catches itself.
char-cap-04-title = Toggleable push
char-cap-04-desc = set_apply_impulses_to_dynamic_bodies lets you disable the momentum transfer, so the character ghosts through dynamic bodies without shoving them.
char-col-title = Collision readback & terrain gravity
char-col-lead = Inspect what the character hit and add slope/terrain-aware free-fall.
char-col-body = character_body_move stores the contacts of the latest move in a per-move list. Read it back with collision_count + get_collision (each entry names the collider handle, the hit normals and the remaining translation). move_with_terrain adds the world's registered terrain-gravity acceleration to the desired motion, so avatars slide down hills the way they do on a Minecraft terrain collider.
char-col-01-title = Collision enumeration
char-col-01-desc = collision_count returns the number of contacts captured by the last move; get_collision(index) reads one without copying the whole buffer.
char-col-02-title = Terrain-aware move
char-col-02-desc = move_with_terrain folds the terrain-gravity source into the desired displacement; with no source registered it is bit-identical to move.
char-col-03-title = Push dynamic bodies
char-col-03-desc = solve_impulses drives each touched dynamic body toward the character.s intended velocity (from the blocked translation), so the character physically shoves crates and other rigid bodies.
nav-sensor-zone = Sensor Zone
sensor-tag = New body type
sensor-title = Sensor Trigger Zone
sensor-desc = A sensor collider polled for overlaps - no physical response, just trigger events. The fourth body type.
sensor-overview-title = Overview
sensor-overview-lead = The sensor zone is a sensor collider plus an overlap cache.
sensor-overview-body = After each step, call sensor_zone_poll to intersect the zone shape against all world colliders via the broad-phase query pipeline. The overlapping colliders become the zone's live current set (recomputed by every poll) and the zone is marked ever-triggered.
sensor-api-title = C ABI
sensor-api-desc = Thirteen entry points cover creation, polling, contact enumeration, transform control and teardown.
sensor-cap-title = Capabilities
sensor-cap-lead = What the sensor zone gives you.
sensor-cap-01-title = Overlap detection
sensor-cap-01-desc = poll computes the live set of overlapping colliders via intersect_shape on the broad-phase query pipeline.
sensor-cap-02-title = Sticky trigger flag
sensor-cap-02-desc = is_triggered stays true once any overlap has ever occurred, so event edges are easy to detect.
sensor-cap-03-title = Movable and toggleable
sensor-cap-03-desc = set_translation moves the zone, set_enabled toggles it without recreation.
sensor-cap-04-title = Rising-edge trigger
sensor-cap-04-desc = set_edge switches is_triggered to edge mode: it fires only on the poll where an overlap first appears, then stays false until the zone is emptied and re-entered.
sensor-cap-05-title = Consume and clear
sensor-cap-05-desc = sensor_zone_consume read-and-clears the one-shot edge latch (TRUE exactly once per entry); sensor_zone_clear re-arms the zone. No fork changes.
nav-vehicle-controller = Vehicle Controller
nav-force-queue = Force Queue
veh-tag = New body type
veh-title = Ray-Cast Vehicle Controller
veh-desc = A dynamic chassis body driven by rapier's ray-cast vehicle controller - suspension, wheels, engine force and steering. The fifth body type.
veh-overview-title = Overview
veh-overview-lead = The vehicle controller owns a dynamic chassis rigid body plus rapier's DynamicRayCastVehicleController.
veh-overview-body = You create a chassis with a shape plus translation, add wheels, then call vehicle_controller_update with dt after each world_step. The controller ray-casts the wheels against the world and applies suspension and traction forces to the chassis; call it after the step, because it queries the broad-phase pipeline that step just rebuilt.
veh-api-title = C ABI
veh-api-desc = Twelve entry points cover creation, wheel setup, force or steer or brake, stepping, read-back and teardown.
veh-cap-title = Capabilities
veh-cap-lead = What the vehicle controller gives you.
veh-cap-01-title = Ray-cast suspension
veh-cap-01-desc = each wheel is a ray against the ground; suspension stiffness, compression, damping and travel are tunable per wheel.
veh-cap-02-title = Drive and steer
veh-cap-02-desc = set_engine_force drives the wheel along the forward axis; set_steering and set_brake control direction and grip.
veh-cap-03-title = Ground telemetry
veh-cap-03-desc = wheel_on_ground and wheel_contact_normal report per-wheel contact so you can build traction logic.

# ── Character Body: Minecraft-style tuning (added in Phase 3c batch)
char-mc-title = Minecraft-style tuning
char-mc-lead = Every knob a Minecraft-style mod packs into its character controller is exposed as a one-line setter, mirror-compatible with Mojang's KinematicCharacterController.
char-mc-01-title = Up axis and offset
char-mc-01-desc = set_up rotates the controller for non-Y-up worlds; set_offset_absolute sets the controller skin in metres and set_offset_relative as a fraction of the shape's dimensions.
char-mc-02-title = Auto-step
char-mc-02-desc = set_autostep toggles stair/step climbing with max height, min width and an include-dynamic flag that lets the character mount moving platforms.
char-mc-03-title = Snap to ground
char-mc-03-desc = set_snap_to_ground keeps the controller glued to slopes and stairs within a configurable distance, so it never floats on vertical seams.
char-mc-04-title = Slope limits and slide
char-mc-04-desc = set_slope_angles clamps the max climb and min slide angles; set_slide lets the controller slide down otherwise-unclimbable slopes. is_grounded / is_on_ground / is_sliding_down_slope read the last move.
char-mc-note = is_on_ground is the hybrid Minecraft jump-gate: grounded OR sliding down a slope, and not already rising (translation.y > 0.05). is_grounded tracks rapier's raw grounded flag; read both when you build a jump system.

nav-changelog = Changelog
changelog-tag = ROADMAP
changelog-title = Changelog
changelog-desc = Every capability below is backed by committed code: { $jni } JNI bindings over { $ffi } C-ABI functions, exercised by { $tests } integration tests — none of it is aspirational.
changelog-grid-title = Capability milestones
changelog-grid-lead = The workspace has grown from a thin Rapier wrapper into a full body-type + controller toolkit. Each card is a real, shipped phase.
changelog-c1-title = Soft bodies (Phase 3)
changelog-c1-desc = rope / grid / SPH-fluid FFI, skinning + skeleton binding, soft-soft collision via proxy collider isolation, and fluid-rigid coupling so SPH particles stack behind terrain.
changelog-c2-title = Body types (Phase 3c-e)
changelog-c2-desc = character_body, sensor_zone, and a raycast vehicle controller — each with a dedicated C ABI surface and a matching JNI binding.
changelog-c3-title = Character feel (Minecraft)
changelog-c3-desc = autostep / snap-to-ground / slope clamps / slide, plus the hybrid is_on_ground jump-gate, tuned for blocky-world movement.
changelog-c4-title = Sensor edge-trigger
changelog-c4-desc = rising-edge latch with consume / clear so a trigger fires once and re-arms cleanly — no more double events.
changelog-c5-title = World-handle JNI parity
changelog-c5-desc = a full FFI<->JNI audit closed the gap: the world-handle FFI family gained matching JNI, including the geometric-intersection family (capsule / ssv / ellipsoid / prism / cylinder / spherical-shell / neural-bounds).
changelog-c6-title = Query surface
changelog-c6-desc = sphere / obb / aabb / voxel / ray / point casts plus the new geometric shape sweeps, all filterable and array-friendly.
changelog-c7-title = Natural disasters & volcano
changelog-c7-desc = Typhoon / tornado / hailstorm disaster_* FFI and volcanic-eruption volcano_* FFI: plume flow, lava-bomb ejecta, rigid-body heating and progressive melting, with 18 JNI methods and doc pages.
changelog-total-title = Current scale
changelog-total-lead = Live numbers from the workspace: { $jni } JNI methods, { $ffi } C-ABI functions, { $tests } integration tests.
changelog-stat-jni = JNI methods
changelog-stat-ffi = C-ABI functions
changelog-stat-tests = integration tests

# ---- Force Queue page ----
force-queue-tag = // MPS
force-queue-title = Zero-Copy Force Queue
force-queue-desc = Shared-memory lock-free queue for Java-to-Rust force application — single producer (Java), single consumer (the native rigid_body_consume_force_queue call, which the host runs before world_step). No JNI overhead on the hot path; forces flow through a DirectByteBuffer-backed ring buffer.

force-queue-overview-title = Overview
force-queue-overview-lead = The force queue eliminates per-force JNI calls by batching all forces into a single shared-memory ring buffer that Java writes and Rust consumes once per frame.
force-queue-overview-body = Java allocates the queue on the JNI side or the FFM side, writes body_id + force[3] (+ torque[3] optional) into slots, sets the bitmap bit, and advances head. The host calls rigid_body_consume_force_queue once per frame before world_step; it drains [tail, head), applies forces to Rapier bodies, clears the bits, and advances tail. Zero JNI on the hot path.

force-queue-layout-title = Memory Layout
force-queue-layout-desc = The queue is a single contiguous allocation with three regions:
force-queue-layout-diagram = ForceQueueHeader (64 bytes, #[repr(C, align(64))])
    +----------+----------+----------+----------+--------+-----------+
    | capacity | head     | tail     |generation| stride |  flags    |
    |  u64     |  u64     |  u64     |   u64    |  u32   |   u32     |
    +----------+----------+----------+----------+--------+-----------+
    Bitmap: (capacity + 63) / 64  x  u64  (1 bit per slot)
    Payload: capacity x stride x 8 bytes (f64 per component)
    stride: 6 (body_id + force[3])  or  7 (body_id + force[3] + torque[3])
force-queue-layout-note = Header is cache-line aligned (64 bytes). Bitmap follows immediately. Payload follows bitmap. All offsets computable from header fields — no separate pointers needed.

force-queue-sync-title = Synchronization Model
force-queue-sync-lead = Single-producer / single-consumer lock-free protocol — no CAS loops, no mutexes:
force-queue-sync-li-1 = Java writes payload + sets bitmap bit with release ordering
force-queue-sync-li-2 = Java advances head with release store
force-queue-sync-li-3 = Rust loads head with acquire load (pairs with Java release)
force-queue-sync-li-4 = Rust processes [tail, head), clears bitmap bits with release
force-queue-sync-li-5 = Rust advances tail with release store
force-queue-sync-li-6 = Generation counter on head wrap resolves ABA without heavyweight primitives

force-queue-stride-title = Stride Modes
force-queue-stride-desc = Two payload formats controlled by the stride field:
force-queue-stride-col-mode = Stride
force-queue-stride-col-desc = Layout
force-queue-stride-col-use = Use case
force-queue-stride-6-desc = body_id (f64) + force.x + force.y + force.z (6 f64 = 48 bytes)
force-queue-stride-6-use = Pure force application (most common)
force-queue-stride-7-desc = body_id + force.x + force.y + force.z + torque.x + torque.y + torque.z (7 f64 = 56 bytes)
force-queue-stride-7-use = Force + torque in one slot (e.g., thruster with moment arm)

force-queue-ffi-title = C FFI Surface
force-queue-ffi-desc = One entry point exposed in rigid_body.h:

force-queue-jni-title = Java Producer (JNI)
force-queue-jni-desc = The Java producer wraps a direct ByteBuffer over the queue allocation and uses VarHandle for the atomic head / bitmap accesses:

force-queue-ffm-title = Java Producer (FFM / Java 25+)
force-queue-ffm-desc = The FFM producer maps the same allocation as a MemorySegment and uses VarHandle for the same protocol, without JNIEnv:

force-queue-test-title = Integration Tests
force-queue-test-desc = mps-test/src/rapier/force_queue_integration.rs covers the full cycle:

force-queue-perf-title = Performance Notes
force-queue-perf-li-1 = One rigid_body_consume_force_queue call per frame — zero JNI on the force hot path
force-queue-perf-li-2 = Batch N forces → 1 FFI call; amortizes FFI overhead over thousands of bodies
force-queue-perf-li-3 = Cache-line aligned header + bitmap; false-sharing minimized
force-queue-perf-li-4 = Capacity power-of-2 → fast modulo via bitmask (no division)

# ---- Natural Disasters ----
nav-disasters = Disasters
dis-tag = Physics extension
dis-title = Natural Disaster Simulation
dis-desc = Typhoon / tornado / hailstorm sources attached to a WorldHandle: Rankine-vortex wind fields, hail impacts and cyclostrophic pressure drops, driving every dynamic rigid body per frame.
dis-model-title = Three disaster models
dis-model-lead = Pure field math lives in mps_formula::disasters (no Rapier state); the world-side disaster_* C ABI turns fields into forces.
dis-model-typhoon-title = Typhoon / hurricane (tropical cyclone)
dis-model-typhoon-desc = Rankine-like vortex: linear growth inside the radius of maximum wind, (Rm/r)^0.6 decay outside; radial inflow + storm translation + power-law boundary-layer height profile. spin = ±1 selects the hemisphere.
dis-model-tornado-title = Tornado
dis-model-tornado-desc = Rankine combined vortex on a vertical axis with a sinusoidal core-concentrated updraft, linear fade above the funnel top; cyclostrophic pressure drop Δp = ½ρv² is sampleable.
dis-model-hail-title = Hailstorm
dis-model-hail-desc = A horizontal disc fallout zone: hailstones falling at quadratic-drag terminal velocity apply deterministic capture impulses to dynamic bodies inside; intensity controls expected impacts per m² per second.
dis-model-note = Typhoon and hurricane are the same model under regional names — the NW Pacific calls it a typhoon, the Atlantic a hurricane; the spin sign selects the hemisphere.
dis-frame-title = Per-frame call order
dis-frame-lead = Disasters are a "field → force" pipeline: advance the storms, apply the field as forces, then run the physics step.
dis-frame-note = Pass airDensity = 0 to disasterApplyForces for the ISA sea-level default 1.225 kg/m³; both counters are per-call.
dis-api-title = C ABI overview
dis-api-note = Every entry point returns a u8 status code (ERR_OK = 0), wrapped in ffi_guard so panics never cross the FFI boundary. Vec3 splits into three doubles at the JNI layer.
dis-java-title = Java example
dis-java-lead = mps-jni exports disasterAddTyphoon / disasterApplyForces and friends on RapierNative; out parameters are native buffer pointers allocated by Java.
dis-java-note = Allocate out buffers with ByteBuffer.allocateDirect or Unsafe.allocateMemory, written in native f64 byte order.
dis-det-title = Deterministic replay
dis-det-lead = Hail impact counts and lateral scatter are generated deterministically by splitmix64 seeded from (source id + body handle).
dis-det-body = Same world state + same call sequence = bit-identical results — ideal for replay and testing. The wind field itself is a pure-function sample, deterministic by construction.

# ---- Volcano ----
nav-volcano = Volcano
vol-tag = Physics extension
vol-title = Volcanic Eruption Simulation
vol-desc = Eruptive plume flow + lava-bomb ejecta + thermal exposure: updraft drag and impacts on bodies inside the plume or near the vent, plus progressive melting by temperature (mass loss until the body is disabled in place).
vol-model-title = Three sub-models
vol-model-lead = Pure field math lives in mps_formula::volcano; the world-side volcano_* C ABI holds the volcano sources and per-body thermal / melt state.
vol-model-plume-title = Eruptive plume
vol-model-plume-desc = A linearly widening Gaussian column: core updraft decays to zero at 1.2 column heights, mushroom-cap radial outflow at the top; temperature falls from lava temperature to ambient along the same profile.
vol-model-bomb-title = Lava bombs
vol-model-bomb-desc = Deterministic near-vent ejecta (splitmix64): up-dominant capture impulses tilted radially outward with jitter, delivered as an equivalent force through the add_force pipeline.
vol-model-melt-title = Progressive melting
vol-model-melt-desc = Newton exchange towards the exposure temperature; above the melt point mass is lost linearly in superheat (set_additional_mass shrinks step by step); at 5% remaining the body is disabled in place and reported.
vol-melt-title = Melt pipeline
vol-melt-lead = Temperature and mass scale integrate explicitly per frame; all parameters (melt point / melt rate / exchange rate) are passed per apply call — give different materials different melt points under the same volcano.
vol-melt-note = massScale ≤ 5% counts as fully melted; the final frame can overshoot slightly below the threshold. Melted bodies stay disabled; volcanoClear resets thermal state but does not revive them.
vol-api-title = C ABI overview
vol-api-note = Pass lava_temperature = 0 for the basaltic default 1473.15 K; max_updraft may be 0 (lava lake: no wind, full thermal exposure); ejecta_rate = 0 disables lava bombs.
vol-java-title = Java example
vol-java-lead = mps-jni exports volcanoAdd / volcanoApply and friends on RapierNative; per-body thermal state is keyed by the packed body handle inside the world.
vol-java-note = volcanoBodyTemperature suits UI health bars / smoke effects; volcanoSetBodyTemperature enables scripted pre-heating (or igniting flammables).
vol-det-title = Lazy-refresh pitfalls
vol-det-lead = Same implementation notes as the disaster module: rigid-body mass properties are lazily computed until the first step.
vol-det-body = body.mass() reports 0 on the first frame → the mass reference is captured lazily; world_com is a stale origin on the first frame → sampling uses translation(); apply_impulse would lose the first frame → impulses flow through the add_force pipeline. volcano_apply handles all of this internally — Java code needs to know nothing about it.

# ---- Recipes (migrated from the README) ----
nav-recipes = Recipes

recipes-tag = // recipes
recipes-title = Recipes
recipes-desc = Working code written against the current headers and JNI surface: the smallest closed loop, the arena hot loop, per-body change detection, and the field notes that bite.
recipes-min-title = 1. Smallest closed loop: drop a ball (Java / JNI)
recipes-min-lead = JNI symbols are Java_org_polaris2023_mps_MPSNative_<method>, so the class declaring the natives must be exactly org.polaris2023.mps.MPSNative; a wrong package only shows up at run time as UnsatisfiedLinkError.
recipes-min-files = Declarations and program live in two files: MPSNative.java holds declarations only (package line, class, public static native block), and MPSTest.java holds the program and static-imports them. The JNI smoke fixtures under crates/mps-test/java/<scenario>/ have the same shape.
recipes-min-error = world_step returns void: a rejected step only shows in the error slot (abiLastErrorCode()). That slot is thread-local and per cdylib — with both mps-jni and mps-ffm loaded, read it from the library that produced the error.
recipes-min-fixture = crates/mps-test/java/quickstart/ is the same loop with no build scaffolding: create a world, lay the ground, drop a cube, step 60 times, read y back, destroy the world and check a second destroy is refused. No Maven or Gradle; run from the repository root (replace <mps.dll> with the absolute path on your machine):
recipes-min-output = Output (the last digits vary with the build profile and the platform; this is what JDK 21 and JDK 17 both print):
recipes-min-pose = The pose read goes through rigidBodyGetTranslation and answers a fresh double[3]; a host that reads poses every frame should use the out-parameter entry rigidBodyGetTranslationOut or the shared-memory arena and skip the per-call allocation. The second worldDestroy reports ERR_INVALID_ARGUMENT (2): the JNI layer refuses the destroyed handle before the C entry runs.
recipes-hot-title = 2. Hot loop: the shared-memory arena (one JNI call per frame)
recipes-hot-lead = Force writes and state reads touch one block of memory directly; world_step is the only JNI call. The command protocol is v3: a 64-byte slot (cmd_type@0, body_index@4, a0..a6@8..64) and bits 16..32 of flags must declare the protocol version (MPS_CMD_PROTOCOL_VERSION = 3), or the whole batch is rejected and counted.
recipes-hot-header = Read every offset from the header, never derive it from a capacity or an old version: flags@12, cmd_write@44, body_slot_stride@48, cmd_slot_stride@56, cmd_ring_offset@96, cmd_rejected@124, body_slots@152, body_cold_slots@160, body_cold_slot_stride@168. The mps-core header is 176 bytes.
recipes-hot-slot = A body slot is 144 bytes (layout version 6): the orientation quaternion was appended at +96..+128, then a flags word at +128 (bit0 = the change bit) and 12 reserved bytes. The rarely read per-body fields (mass, dampings, gravity scale, locked axes, CCD/enabled) live in a separate cold region, 64 bytes per record, with its base and stride published at header 160/168.
recipes-hot-cmd = Command numbers: 0 AddForce, 2 SetVelocity, 3 SetPose (position + unit quaternion), 4 ApplyImpulse, 6 WakeUp, 12 AddForceAtPoint, 15 ApplyImpulseAtPoint. Both arena flavours share the same numbering and layout.
recipes-changed-title = 3. Per-body change detection: did this body's payload change since the last frame?
recipes-changed-lead = flags bit0 (BODY_SLOT_FLAG_CHANGED = 1) says whether the payload published this frame differs from the one the previous published frame carried: any byte differing sets it, a byte-identical payload clears it.
recipes-changed-why = It costs no extra memory: the arena is one region, and the bytes already in the slot are the payload the previous frame published. The writer reads the old payload into a small stack buffer, compares it with the payload it is about to write, then enters the seqlock. The bit and the payload it describes always publish inside the same generation window.
recipes-changed-use = The semantics must be stated because the natural reading is wrong: it means "differs from the frame before the one I am reading" — not "moved", and not "changed at some point". A renderer, a physics debug view or a GPU uploader can skip every body whose bit is 0, because the bytes it already holds are the bytes in the slot.
recipes-notes-title = 4. Field notes (the things that bite)
recipes-note-1 = world_step has no return value: a rejected step only shows in the error slot. mps-core requires 0 < dt <= 1 s and mps-cosmos 0 < dt <= 10 s; cosmosWorldStep returns milliseconds on success (not 0) and a negative number when the step was skipped or split into substeps.
recipes-note-2 = The cosmos central body is assumed at the world origin: drag, solar radiation pressure and the post-Newtonian terms build on that; the sun direction is supplied separately through cosmos_world_set_sun_position.
recipes-note-3 = Handles do not cross worlds: a handle carries a liveness check, so one minted by another world is refused instead of read as freed memory; the arena addresses bodies by index, not by handle.
recipes-note-4 = Two id families: rigid bodies and colliders use handles (u64); characters, vehicles, sensor zones, fracture pieces, soft bodies and fluids use dense ids (int). Passing a handle where an id is expected returns ERR_NOT_FOUND.
recipes-note-5 = shape_type is an integer encoding: 0 Ball(a = radius), 1 Cuboid(a,b,c = half extents), 2 CapsuleY(a = half height, b = radius), 3/4 CapsuleX/Z, 5 Cylinder, 6 RoundCylinder, 7 Cone, 8 RoundCone, 9 RoundCuboid (the fourth parameter is the rounding radius).
recipes-note-6 = Quaternions: an all-zero quaternion in SetPose is the "keep the current rotation" sentinel; a non-unit quaternion or a non-finite parameter is refused, never silently normalized.
recipes-note-7 = Event rings must be initialized: draining without calling worldInit*EventRing answers 0 events, and that is not an error.
recipes-note-8 = The default feature set is not empty: the host enables arena by default, while the optional bridges and profiler stay off. anvilkit-bridge / relative-force symbols are absent from the default library, so the build compiles and the load fails; the headers / headers-cc steps of verify exist for exactly this. --no-default-features does not remove the published arena entries, it makes them answer ERR_UNSUPPORTED.
recipes-note-9 = Never hand-edit generated artefacts: include/*.h and crates/mps-web/src/metrics.rs are regenerated and compared during verify.
recipes-note-10 = Saves need absolute paths, and an unreadable archive is refused explicitly instead of being restored as a plausible-looking empty world.

# ---- Working examples ----
ex-s1-title = 2b. Arenas larger than one mapping (segmented arenas)
ex-s1-p1 = A java.nio.ByteBuffer indexes with an int, so one mapping can never exceed 2 GiB — that is a JDK property, not an engine limit. An arena that needs more is one logical arena split into 1 GiB segments, each mapped separately. The layout does not move: header offsets, slot strides and the command protocol are unchanged, and while the arena fits in one segment worldGetArenaDirectByteBuffer is still the whole thing.
ex-s1-p3 = Every access unit stays wholly inside one segment: cut points land on region boundaries or on a whole multiple of the region's stride, so a body slot, a command slot, a collider slot, an event slot or a handle-map entry is never split across two mappings. worldGetArenaSegmentBodyBase / ..._BodyCapacity hand a host each segment's body range directly, so it never has to replay that arithmetic. Header flags bit 0 (MPS_CORE_ARENA_FLAG_SEGMENTED) marks a multi-mapping arena, MPS_CORE_ARENA_SEGMENT_BYTES (1 GiB) and MPS_CORE_ARENA_MAX_SEGMENTS (1024) bound it, the capacity caps are 1e8 slots per array, and MPS_CORE_MAX_ARENA_TOTAL_BYTES is now a 1 TiB total instead of a 256 MiB ceiling. The cosmos arena mirrors all of it (cosmos_world_get_shared_arena_segment_* / cosmosWorldGetSharedArenaSegment*).
ex-s2-title = 2c. Which access mode is installed? (the optional bundle libraries)
ex-s2-p1 = The bundle is two layers, not one sentence about "no build-time trade-off":
ex-s2-ol2-1 = Run-time negotiation and refusal (the layer that was always there): a deployment ships mps plus, optionally, one or two mode libraries next to it, and the host asks them at run time — the same shape the GPU stack uses;
ex-s2-ol2-2 = Build-time removal: mps-core's arena feature (on by default, so every existing build is unchanged) decides whether the host library contains the arena implementation at all. A host built with --no-default-features carries no publisher, no command ring, no segment machinery and no slot writers; the fifteen world_*arena* symbols stay and refuse exactly as documented.
ex-s2-p3 = This is measured, not asserted (this repository, Windows, release + strip + thin LTO): cargo build -p mps-jni --release = 9,242,624 bytes, cargo build -p mps-jni --release --no-default-features = 9,191,936 bytes, a difference of 50,688 bytes (about 0.55 %); the dev profile goes from 17,486,848 to 17,419,776, a difference of 67,072 bytes. What goes away is not the whole mps-arena crate: that one is the *protocol* two arenas share, and mps-cosmos has an arena of its own, so it stays in the library. What goes away is mps-core's own copy of the implementation (SharedPhysicsArena: the command drain, the body/collider/joint slot writers, the force report, the integration parameters, the segment planner).
ex-s2-t4-h1 = Shipped next to the host
ex-s2-t4-h2 = What the host may do
ex-s2-t4-r1c1 = mps alone
ex-s2-t4-r1c2 = Classic FFI read-back: one JNI call per value. Complete, works everywhere
ex-s2-t4-r2c1 = mps + mps-arena
ex-s2-t4-r2c2 = Arena mode: map one buffer per world and read whole frames out of it
ex-s2-t4-r3c1 = mps (--no-default-features) + mps-arena
ex-s2-t4-r3c2 = Still classic FFI read-back only: the library is there but the host was not built with the arena, so it refuses with ERR_UNSUPPORTED instead of pretending
ex-s2-t4-r4c1 = mps + mps-unsafe
ex-s2-t4-r4c2 = Unsafe mode: the same arena through sun.misc.Unsafe (no java.lang.foreign)
ex-s2-p5 = Who actually writes the slots. The library is not only a descriptor and a refusal any more: mps-arena exports mps_arena_publish_frame_v1, which publishes a whole frame - the seqlock window per slot, the changed bit, the body count and the frame generation - from a stream of plain records the host hands it through a callback table. The library never sees a PhysicsWorld; the host keeps ownership of the world and only converts its rigid bodies into those records. That is what makes "strip the publisher out of the host and put it in the library" a packaging choice rather than a rewrite. Two things bound the claim: the contract covers the hot body slots and the body count, not the collider, joint, cold-record, event-ring, force-report or handle-map regions, which the host still publishes itself; and a delegated step opens two publication windows instead of one (PUBLICATION_WINDOWS_PER_STEP), so a reader that wants both regions has to read across both. The two paths are pinned to produce byte-identical body slots by a test, which is what makes the delegation a fact rather than a claim.
ex-s2-t6-h1 = mps + both
ex-s2-t6-h2 = Both modes; they are additive, not alternatives
ex-s2-p7 = A stripped build must give a clear refusal, not a fake success. Inside a host library without the arena:
ex-s2-t8-h1 = Call
ex-s2-t8-h2 = Answer
ex-s2-t8-r1c1 = worldCreateSharedArena
ex-s2-t8-r1c2 = false, lastErrorCode() = ERR_UNSUPPORTED (5), both out-parameters untouched
ex-s2-t8-r2c1 = worldDestroySharedArena / worldResetSharedArenaEvents
ex-s2-t8-r2c2 = void, does nothing, lastErrorCode() = ERR_UNSUPPORTED
ex-s2-t8-r3c1 = worldGetSharedArenaAddress / ...Size / ...SegmentAddress / ...SegmentSize / ...SegmentLogicalStart
ex-s2-t8-r3c2 = 0
ex-s2-t8-r4c1 = worldGetSharedArenaDropped / ...RejectedCommands / ...SegmentCount / ...SegmentBodyCapacity / ...SegmentHandleCapacity
ex-s2-t8-r4c2 = 0
ex-s2-t8-r5c1 = worldGetSharedArenaSegmentBodyBase / ...HandleBase
ex-s2-t8-r5c2 = 0 (not u32::MAX, which stays reserved for "this segment holds no body slot")
ex-s2-p9 = "Address 0 and segment count 0" is still the ordinary case a host has to handle (that is every host that has not created an arena yet), so what tells "no arena" apart from "no arena compiled in" is lastErrorCode() and the return value of worldCreateSharedArena. A host that wants to know earlier can ask the FFM probe library: abi_supports_arena() is this build fact (1 for a default build, 0 for a stripped one).
ex-s2-p10 = The same change fixes the mode probe: available = compiled in AND library present. "The library is present" used to be the whole answer, so a stripped host with mps_arena.dll next to it advertised a mode it cannot serve. That combination now leaves the bit clear in modesEnabled(), modeAvailable() answers false, and the report carries a per-mode compiled flag plus a RESOLUTION_NOT_COMPILED (7) that is distinct from "no library found" — "the file is there, this host was not built with it". The probe does not even dlopen the file in that case: it already knows the answer, and running a foreign library's initialisers to change nothing is not free.
ex-s2-p12 = What the probe does, in order: look for mps-arena.dll / mps_arena.dll (and the mps-unsafe pair) in the directory of the host library itself (GetModuleHandleExW on Windows, dladdr on unix — not current_exe(), which is the JVM), then in every directory listed in MPS_MODE_PATH, and nowhere else. It never passes a bare file name to the loader, because a bare name follows the OS search path and can pair the host with a different build of the engine. A library is accepted only if it exports its own mode's descriptor symbol (mps_arena_mode_descriptor_v1 for the arena library, mps_unsafe_mode_descriptor_v1 for the Unsafe one — two names, so both libraries can be linked into one binary) and that descriptor passes the version/mode/name check (mps-mode-abi); anything else is refused and reported, not guessed. A missing file is not an error: it means the deployment took the classic path, and lastErrorCode() stays untouched.
ex-s2-p13 = Loading a mode library is additive to a running process: the descriptor's contract version is what a host compares before it trusts a symbol beyond it, and the host keeps the library loaded for the life of the process, so a pointer it handed out can never outlive its code. mps-mode-abi documents the wire layout, the status codes and the bundle model itself.
ex-s3-title = 3. Space side: one orbit around Earth (Java / JNI)
ex-s3-p2 = The step return codes carry meaning, and success is not 0: a positive value is the milliseconds actually advanced (dt = 1 s gives 1000, dt = 10 s gives 10000), -1 means the step was split into substeps, -2 dt not finite, -3 dt <= 0, -4 dt above the hard 10 s cap, and i32::MIN is the panic fallback sentinel (the error slot already holds ERR_INTERNAL). So test r < 0, never r != 0.
ex-s4-title = 4. Formulas only: offline maths in Rust (mps-formula)
ex-s4-p1 = The formula layer has no world, no Rapier and no handles, so it works as a plain numeric library; invalid input returns None / Err instead of a quiet NaN.
ex-s4-p3 = The same formulas also export 163 extern "C" entry points, so a JVM can load mps-ffm alone and call them through FFM without the world API; their errors are read from the mps-ffm error slot.
ex-s5-title = 5. Pipelines: switches before bodies (Java)
ex-s5-p2 = When one step's authoritative data exceeds the budget, that step runs with the passes off and counts the skip — step cost is capped by configuration rather than by the scene. Both pipelines now have a complete JNI surface (softPipeline*, fluid* / particlePipeline*); the worked project below is built on it.
ex-s6-title = 6. Queries: cast down to find the ground (and exclude yourself)
ex-s6-p1 = RayHit is a 48-byte repr(C) record: collider@0 (u64), time_of_impact@8 (f64), normal@16 (3 x f64), feature@40 (u32). The filter you need most often is "exclude the body this ray starts inside", or the first hit is yourself.
ex-s6-p3 = flags is rapier's QueryFilterFlags bit set (exclude fixed / kinematic / dynamic bodies, sensors, ...); memberships/filter are the collision groups and are ignored while use_groups is 0. The same filter arguments work on queryCastRay, queryCastShape, queryProjectPoint and the queryIntersect* family.
ex-s7-title = 7. Characters: a third-person controllable body (auto-step, ground snap, slope limits)
ex-s7-p1 = A character body is the third body type and it is addressed by dense id, not a handle: the long returned by characterBodyCreate *is* that id, and every later call takes an int id.
ex-s7-p3 = The return value of characterBodyMove *is* "grounded right now"; the out record carries the movement actually applied and whether the body is sliding down a slope. Character motion does not go through the solver: when it has to push other bodies, call characterBodySolveImpulses(world, cid, dt, characterMass) afterwards.
ex-s8-title = 8. Vehicles: ray-cast car (4 wheels, suspension, engine)
ex-s8-p2 = vehicleControllerUpdate only injects forces; integration is still worldStep. It is a ray-cast vehicle: the wheels cast rays down to find ground, so it needs real gravity (not gravity_scale = 0) and real terrain colliders — in mid-air it falls back to the static-load tyre model.
ex-s9-title = 9. Trigger zones: a one-shot "player entered the room"
ex-s9-p2 = Edge mode plus consume is the only reliable one-shot pattern: without the consume, the same entry stays visible to later polls.
ex-s10-title = 10. Fracture: Voronoi pre-cut pieces + contact-force auto-break
ex-s10-p2 = Trigger modes: 0 manual (fractureMeshBodyTrigger), 1 stress intensity, 2 Griffith energy criterion, 3 fatigue (accumulated damage reaches 1.0). Auto-break reads the contact-force queue, which is single-consumer: reading it clears it.
ex-s11-title = 11. Voxel terrain: a byte[] chunk becomes a static collider
ex-s11-p2 = The byte[] is length-checked against size_x * size_y * size_z: a short array is rejected (ERR_INVALID_ARGUMENT) instead of being walked past its end. To dig a soft body into voxels use softBodyVoxelDig; the granular/voxel link is softGranularLinkVoxelDig.
ex-s12-title = 12. Event streams: collisions and contact forces (batched ring drain)
ex-s12-p2 = CollisionEventRecord is 32 bytes: started@0 (u8), collider1@8, collider2@16, sensor@24, removed@25. A contact-force record is 80 bytes and, besides the two colliders, carries the total force, its magnitude, the direction and magnitude of the peak force — that is the one to use for "did this hit hard enough to break something". Set the threshold with colliderBuilderSetContactForceEventThreshold first so you do not shovel every contact into the JVM.
ex-s13-title = 13. Recording and replay: capture, export, cold start
ex-s13-p2 = cosmos_world_save / cosmos_world_load are the other route, and their semantics are "become that world", not merge: loading clears the existing frame graph, bodies and gravity sources, so handles never mix with the old world. On the mps-core side there are only in-memory snapshots (world_body_snapshot / world_dynamic_body_snapshot) plus the recording; file archives live in mps-cosmos. Recording is for deterministic reproduction, archiving for levels and mission saves.
ex-tag = // examples
ex-title = Working examples
ex-desc = From arena segmentation and access modes to cosmos, formulas, queries, characters, vehicles, fracture, voxels, events and replay: one runnable snippet per feature. The smallest loop and the arena hot loop live in the Recipes chapter.

# ---- Eight solar-system simulations ----
sol-s1-p1 = Eight teaching demos built on mps-cosmos: demo one puts the eight planets into a heliocentric world and runs one day, demo two builds the Earth-Moon system and uses the Hill radius to explain why the Moon is stable while a satellite is not, and demos three and four are a binary and a hierarchical triple star system, each with a slingshot (gravity assist), demo five derives a whole asteroid belt from one 112-byte description, demo six chains two assists in one pass, demo seven previews a ring of N stars, and demo eight is Hou Yi shooting nine of ten suns and letting the planet re-evolve. The first seven use the same handful of calls: set the central body, register gravity sources or n-body masses, insert bodies, advance 10 s at a time, read positions and velocities back.
sol-s1-p2 = The natives both demos share (the declaring class must be exactly org.polaris2023.mps.MPSNative):
sol-s2-title = Demo one: eight planets, one day per run
sol-s2-p1 = Four things this lesson teaches:
sol-s2-ol2-1 = The central body sits at the origin: cosmosWorldSetCentralBody(world, 0) puts the Sun there and cosmosWorldAddCelestial(world, 0, 0) registers its gravity field (harmonic degree 0 = GM only). The planets orbit the origin, so heliocentric distances cost no f64 precision.
sol-s2-ol2-2 = Insert from perihelion conditions: given a semi-major axis a and eccentricity e, the perihelion distance is r_p = a(1-e) and vis-viva gives the perihelion speed v_p = sqrt(GM(1+e)/r_p) — the cheapest way to turn real orbital data into an initial state.
sol-s2-ol2-3 = One step is at most 10 s: the hard cap is 10 s, so "a day" is 8640 calls. To move the loop to the native side use cosmosWorldStepN(world, 10.0, 8640), but note its different convention: 0 = success, 1/2/3 = not finite / <= 0 / over the cap.
sol-s2-ol2-4 = Success returns milliseconds: cosmosWorldStep returns 10000 for a 10 s step, not 0; only < 0 means the step was skipped.
sol-s2-p4 = Compare against theory: a day sweeps v*t/r, so Mercury ~4.1 deg, Venus ~1.6 deg, Earth ~1.0 deg, Neptune ~0.006 deg. The printed longitudes are the simulated values, and the gap is that day's numerical error — which is the entry point for the next experiment.
sol-s2-p5 = Turn it into an experiment: switch argument 4 of cosmosWorldCreate from 2 (Yoshida4) to 0 (RapierForce, first-order semi-implicit) or 4 (ForestRuth8) and compare the day's longitude error, or raise argument 5 (verlet_substeps) from 1 to 8 and watch the error fall.
sol-s3-title = Demo two: the Earth-Moon system and the Hill radius
sol-s3-p1 = Four things this lesson teaches:
sol-s3-ol2-1 = Change the central body: cosmosWorldSetCentralBody(world, 3) puts Earth at the origin and cosmosWorldAddCelestial(world, 3, 4) enables its degree-4 spherical-harmonic field (the J2 term lives there).
sol-s3-ol2-2 = Several gravity sources: cosmosWorldAddMoon(world, 0) registers the Moon as a source too; the index is the position in the built-in moon table (0 = the Moon) and an out-of-range index returns -1 instead of being clamped.
sol-s3-ol2-3 = The Hill radius: cosmosHillRadiusFor(world, body, a, e) evaluates r_H = a(1-e)*(m/3M)^(1/3) — how far a satellite can hold its own gravity. It returns NaN with no central body or an unknown body handle, and clamps the eccentricity to 0..=1.
sol-s3-ol2-4 = Same day, orbits many orders of magnitude apart: the Moon (3.844e8 m) sweeps 13.2 deg a day, a GEO satellite (4.2164e7 m) goes round more than once.
sol-s3-p4 = Compare against theory: the Moon's phase advances about 13.2 deg a day (360/27.3 d); its Hill radius is ~5.8e7 m — roughly a sixth of its orbital radius, which is why it stays bound — while a 1 t GEO satellite has a Hill radius of only ~1.6 m: satellites are held by station keeping, not by their own gravity. Earth's own Hill sphere around the Sun is the familiar ~1.5e9 m.
sol-s3-p5 = Turn it into an experiment: swap the Moon for Mars' Phobos (a = 9.376e6 m, v = 2138 m/s, m = 1.06e16 kg) and recompute the Hill radius to see why it is falling onto Mars, or change cosmosWorldAddMoon(world, 0) to (world, 1) (a different moon) and compare the source index.
sol-s4-title = Demo three: a binary system (circumbinary planet + slingshot)
sol-s4-p1 = Five things this lesson teaches:
sol-s4-ol2-1 = Multi-star needs no new API: insert each star as an ordinary dynamic body and call cosmosWorldAddNBody(world, body, mass) once per star; the world then applies Newtonian pairwise attraction between every dynamic body. The last argument of cosmosWorldCreate is the squared softening length ((5e9)^2 here), which keeps a close pass from going singular.
sol-s4-ol2-2 = The binary orbit: two equal 1 M_sun stars, d = 0.2 AU apart, circular. Each sits d/2 from the barycentre at v = sqrt(G*M/(2d)) = 47.1 km/s, period ~23 days.
sol-s4-ol2-3 = A P-type (circumbinary) planet: at 1 AU, five binary separations out (the stable zone is usually >= 2.5-3), moving as if the pair were one 2 M_sun star: v = sqrt(2GM/r) = 42.1 km/s.
sol-s4-ol2-4 = A slingshot is aimed at where the star will be: the star moves, so aiming at its current position misses. On a circular orbit theta = v*t/r, so aim at the point it reaches after t and add an impact parameter — that offset is the flyby distance.
sol-s4-ol2-5 = Where the energy comes from: the probe is 1000 kg and the star 2e30 kg, 27 orders of magnitude apart, so the star barely changes speed while the probe takes part of the star's orbital energy (+27% measured here).
sol-s4-p4 = Measured (and asserted by the test in this repository): the probe goes from 214 km/s to 271 km/s (+27%), the binary separation holds to 0.2 AU +/- 0.8%, the circumbinary planet's radius drifts less than 5%, and the total four-body momentum is conserved to within 1e-6.
sol-s4-p5 = Turn it into an experiment: move the impact parameter from 4e9 to 1e9 and 1e10 to see that a smaller offset buys more speed but is harder to aim; lower the softening from (5e9)^2 to (1e9)^2 and watch the close-pass accuracy change; or launch a twin probe in the opposite direction to verify that meeting a star head-on slows you down while trailing it speeds you up.
sol-s5-title = Demo four: a three-star system (hierarchical triple + slingshot)
sol-s5-p1 = Four things this lesson teaches:
sol-s5-ol2-1 = How to place a hierarchical triple: an inner 0.2 AU binary plus a third star at 5 AU. The outer star does not orbit "the inner pair": the whole system orbits the total barycentre, with v_rel = sqrt(G*3M/d_out), the AB pair taking d_out/3 (it is the 2M side) and C taking 2*d_out/3. That way the initial momentum is zero and the system does not drift.
sol-s5-ol2-2 = All three need registering: three calls to cosmosWorldAddNBody. Skip one and that star stops pulling on anything.
sol-s5-ol2-3 = Second slingshot: the outer star moves at only ~15 km/s, so over the encounter it has barely moved and aiming at its position plus an offset is enough — no prediction needed.
sol-s5-ol2-4 = Why the hierarchy is stable: the outer-to-inner period ratio is far above one (~90:1 here), so the inner pair behaves like a single 2 M_sun point under the third star's tide — which is exactly why P-type planets exist.
sol-s5-p4 = Measured: both the inner separation and the AB-C distance hold to within 5%, and the probe's speed changes by more than 3% after one pass.
sol-s5-p5 = Turn it into an experiment: shrink the outer orbit from 5 AU to 1.5 AU and watch the hierarchy fail (the period ratio drops to ~10:1 and the inner pair starts being torn); send the probe past the outer star first and then through the inner pair for a chained slingshot (the classic gravity-assist relay); or reweight the stars 2:1:0.5 and watch the barycentre shift.
sol-s6-title = Demo five: an asteroid belt (one description, a hundred thousand rocks on demand)
sol-s6-p1 = Four things this lesson teaches:
sol-s6-ol2-1 = A belt is not a body list, it is an orbit family plus a seed: CosmosBeltSpec is 112 bytes (semi-major-axis range, eccentricity range, inclination range, true-anomaly range, radius range, nominal population, seed), and cosmosBeltParticle(spec, index, out) derives one body from it. A hundred thousand rocks cost one description, not a hundred thousand rigid bodies.
sol-s6-ol2-2 = The same index is always the same body, so a save file only has to keep the description and the indices line up on replay; changing seed gives a different belt.
sol-s6-ol2-3 = The near-field query is a sample, not an enumeration: cosmosBeltParticlesNear(spec, frame, x, y, z, radius, budget, out, capacity, outWritten) costs budget, not the population, and reports COSMOS_SPEC_TRUNCATED with written filled to capacity instead of silently dropping hits.
sol-s6-ol2-4 = Validate before deriving: cosmosBeltValidate rejects e_max >= 1 or an inverted semi-major-axis range before anything is produced.
sol-s6-p4 = Measured by the three tests in this repository: the same index derives bit-identical twice, a different seed derives a different belt; 200 sampled bodies all fall inside [a_min(1-e_max), a_max(1+e_max)] with radii in the declared range; a capacity = 16 query with a huge radius reports truncation and fills all 16 slots; and e_max = 1.5 or an inverted range is rejected by cosmosBeltValidate.
sol-s6-p5 = Turn it into an experiment: change seed from 42 to 43 and watch the same indices land on a different belt; raise radius_max to 1e6 to see how the "big rocks" spread (that is what size-filtered rendering keys on); set count from 100 000 to a million and confirm the cost per derived body does not move, because count only weights the sampling and is never iterated.
sol-s7-title = Demo six: a chained slingshot (two assists in one pass)
sol-s7-p1 = Five things this lesson teaches:
sol-s7-ol2-1 = Keep the system compact: a 0.05 AU inner binary and a 0.3 AU outer star. The hierarchy still roughly holds, but one crossing takes days, which is what the 10 s step cap can afford.
sol-s7-ol2-2 = A chain is not two aims, it is one aim plus the first deflection steering the probe into the second target: come in along -x from outside the outer star with an 8e9 m offset in y; gravity bends the probe inward, so it points at the inner pair by itself.
sol-s7-ol2-3 = Measured: closest approach to the outer star 0.82e9 m, speed 200 -> 385 km/s on the way out of that pass; then within 10e9 m of the inner pair, final speed 290 km/s (+45%).
sol-s7-ol2-4 = The second pass can add or subtract: the kick depends on the inner pair's phase and the flyby geometry. A chain buys two encounters, not two gifts — move the offset to 12e9 / 14e9 and the second approach falls to 20e9+ with the net dropping to +2% / -13%.
sol-s7-ol2-5 = Test failures with r < 0: cosmosWorldStep returns milliseconds on success.
sol-s7-p4 = The test asserts exactly those three numbers: the outer pass inside 2e9 m, the inner approach inside 1.5e10 m, the first kick above 1.5x the entry speed, and the final speed more than 20% away from it.
sol-s7-p5 = Turn it into an experiment: move the offset from 8e9 to 12e9 / 14e9 and watch the second approach retreat past 20e9 m while the net flips negative; tighten the inner binary from 0.05 to 0.02 AU to see whether the second kick gets stronger; or lighten the outer star to 0.5 M_sun and check that the first kick shrinks while the inner pair gets easier to hit.
sol-s8-title = Demo seven: previewing a ring of N stars
sol-s8-p1 = Five things this lesson teaches:
sol-s8-ol2-1 = The ring speed has to come from the real ring force: v = sqrt(G*m/(4R) * sum_(k=1..N-1) csc(pi*k/N)). The enclosed-mass shortcut (sqrt(G*N*M/2R)) gives the wrong initial speed — measured that way a three-star ring wobbles *more* than a five-star one, which is your speed being wrong, not the physics.
sol-s8-ol2-2 = A preview is "run a few crossing times and record the worst radius deviation", with t_cross = sqrt(R^3/(G*N*M)).
sol-s8-ol2-3 = Measured (R = 0.02 AU, six crossing times): N=2 -> 1.6%, N=3 -> 2.6%, N=4 -> 3.7%, N=5 -> 4.9%: monotone, and the binary is the steadiest.
sol-s8-ol2-4 = Rings with N >= 4 are unstable on longer timescales (Maxwell's criterion): at eight crossings the deviation roughly doubles, and after a few dozen the ring tears apart. That is the value of a preview: measure the deviation curve instead of guessing.
sol-s8-ol2-5 = The same inputs must reproduce: there is no randomness here, so two runs of the same parameters agree bit for bit — which is why the preview can live in a regression test.
sol-s8-p4 = Turn it into an experiment: push N to 7 and 10 and watch the deviation climb; double R (a longer crossing time, a relatively smaller softening) and see whether the same N gets steadier; or perturb each mass by 10% and verify that breaking the symmetry collapses the ring — the deviation curve turns exponential instead of creeping.
sol-s9-title = Demo eight: Hou Yi shoots nine suns (ten suns, nine arrows, one planet re-evolving)
sol-s9-p1 = This is the lesson that puts every earlier piece together, and the only one where the physics and the myth disagree.
sol-s9-p2 = The myth: ten suns rose at once, scorching the crops and the forests; Hou Yi shot down nine, one remained, and the world calmed. The physics: the planet's speed was matched to the total mass of ten suns. Shoot nine and the field drops to a tenth while the planet's velocity is unchanged — it is no longer bound and simply leaves. So "the world calmed down" needs a second effect to take that energy away (a dust disc's drag, or one more arrow).
sol-s9-p3 = Six things this lesson teaches:
sol-s9-ol4-1 = How to place ten suns: one at the barycentre, nine on a 0.05 AU ring. The ring speed is not a guess — it is the centre's pull plus the neighbours': v = sqrt(G*M/R + G*m/(4R) * sum csc(pi k/9)), about 277 km/s here.
sol-s9-ol4-2 = The planet, relative to the suns: at 0.3 AU with the circular speed for ten solar masses, v = sqrt(G*10M/r) = 172 km/s, a period of 2*pi*r/v around 19 days.
sol-s9-ol4-3 = Shooting is a world rebuild in the demo: cosmos_world_remove_body exists since ABI v5, but the nine arrows are written as: read the planet's state, destroy the world, rebuild it with one sun, carry the state across unchanged. The state is continuous, the world is not — which is exactly the break the myth describes.
sol-s9-ol4-4 = Right after the arrows the planet stops obeying: same position, same speed, but the escape speed is only sqrt(2GM/r) = 77 km/s while it carries 172 km/s — 2.24 times escape. After 5e4 s its radius grows from 4.488e10 m to 4.557e10 m.
sol-s9-ol4-5 = The planet re-evolves: scale the speed down to the new circular value sqrt(GM/r) = 54 km/s (the speed drops to 31%, so about 90% of the kinetic energy goes — that is the disc or the second arrow), and at the same radius the orbit now holds to 1% with a period of 61 days — exactly sqrt(10) times the old one (19 x sqrt(10) ~ 60).
sol-s9-ol4-6 = Temperature goes with it: irradiance scales as (number of suns)/r^2, so ten suns put ten units on the planet and one sun puts one — a tenfold drop at the same radius. That is the quantitative version of "the world calmed down".
sol-s9-p6 = readState(world, body) is just cosmosBodyTranslationOut plus cosmosBodyLinvelOut, read into six doubles — the same helper the earlier lessons use.
sol-s9-p7 = The test in this repository pins all three phases: phase one drifts 0.14%, phase two leaves at 2.24 times escape speed with a growing radius, and phase three holds its radius to 1% with a period on the Kepler value for 0.3 AU.
sol-s9-h4-8 = Extension one: the sqrt(N) law (same radius, only the sun count changes)
sol-s9-p9 = Make the sun count a parameter, keep the planet at the same 0.5 AU, and the circular speed has to follow v = sqrt(G*N*M/r) with a period following 1/sqrt(N). The tests in this repository run N = 1, 3 and 10 and check the speed to 2%, the radius to 5%, and the period ratios against the analytic values:
sol-s9-t10-h1 = Suns N
sol-s9-t10-h2 = circular speed at 0.5 AU
sol-s9-t10-h3 = period
sol-s9-t10-r1c1 = 1
sol-s9-t10-r1c2 = 42.1 km/s
sol-s9-t10-r1c3 = 129 days
sol-s9-t10-r2c1 = 3
sol-s9-t10-r2c2 = 73.0 km/s
sol-s9-t10-r2c3 = 74.5 days
sol-s9-t10-r3c1 = 10
sol-s9-t10-r3c2 = 133.2 km/s
sol-s9-t10-r3c3 = 40.8 days
sol-s9-p11 = In other words, one more sun does not mean "a bit faster": it means sqrt(N) times faster and 1/sqrt(N) as long. That is also why the planet laps in 19 days under ten suns versus 61 under one — exactly sqrt(10).
sol-s9-h4-12 = Extension two: shoot only some of the suns and the planet stays on an ellipse
sol-s9-p13 = Whether the planet is still bound after the arrows depends on one ratio: its speed divided by the escape speed of the surviving k suns at that radius, which is sqrt(5/k) (the velocity corresponds to a circular orbit around ten suns; escape corresponds to 2k).
sol-s9-t14-h1 = Suns left, k
sol-s9-t14-h2 = v / v_esc = sqrt(5/k)
sol-s9-t14-h3 = Outcome
sol-s9-t14-r1c1 = 10 (no arrows)
sol-s9-t14-r1c2 = 0.71
sol-s9-t14-r1c3 = circular: 0.3 AU, 19 days
sol-s9-t14-r2c1 = 6 (shoot 4)
sol-s9-t14-r2c2 = 0.91
sol-s9-t14-r2c3 = bound ellipse: a ~ 0.90 AU, e ~ 0.67, perihelion 0.3 AU, aphelion 1.5 AU, period ~127 days
sol-s9-t14-r3c1 = 5 (shoot 5)
sol-s9-t14-r3c2 = 1.00
sol-s9-t14-r3c3 = exactly parabolic — the threshold; one more arrow and the planet is lost
sol-s9-t14-r4c1 = 1 (shoot 9)
sol-s9-t14-r4c2 = 2.24
sol-s9-t14-r4c3 = hyperbolic flyout (the main lesson above)
sol-s9-p15 = For the k = 6 ellipse the test asserts three things: the specific energy is negative (bound), the semi-major axis from vis-viva is larger than the current radius, and the eccentricity lands in 0.5..0.85 — then it runs a little further to confirm the radius is climbing toward aphelion. So "how many suns should Hou Yi shoot" has a physical answer: five is the threshold, and the planet only has a home if six or more survive.
sol-s9-p16 = Turn it into an experiment: set N_SUNS to 100 and check that the required speed really is sqrt(100) = 10 times larger; or shoot only four and let the planet run the full 127 days, then verify it returns to perihelion at exactly 0.3 AU (a full ellipse is about 1.1e7 s, a million steps at the 10 s cap, so build with --release for that one).
sol-tag = // tutorial
sol-title = Eight solar-system simulations
sol-desc = Eight mps-cosmos teaching demos: heliocentric, Earth-Moon, binary, triple star, asteroid belt, chained slingshot, N-star ring, and Hou Yi shooting the suns.

# ---- A three-stage rocket reaches orbit ----
rkt-s1-p1 = This is the one demo that is a practical test rather than a lesson. A Saturn-V-class three-stage launcher lifts off from the equator, follows a fixed pitch program, separates twice, and has to insert a bounded low Earth orbit after about 868 s. The ascent is integrated by the real engine — mps-cosmos supplies Earth's zonal field, the US Standard Atmosphere 1976 and the shared-memory command ring — and every number below is asserted on every run by crates/mps-test/src/cosmos/rocket.rs, mirrored through the JNI surface by crates/mps-test/src/jni/jni_rocket.rs.
rkt-s2-title = The vehicle (real-order, Saturn-V class)
rkt-s2-t1-h1 = stage
rkt-s2-t1-h2 = dry mass
rkt-s2-t1-h3 = propellant
rkt-s2-t1-h4 = thrust
rkt-s2-t1-h5 = Isp
rkt-s2-t1-h6 = mass flow
rkt-s2-t1-h7 = full burn
rkt-s2-t1-h8 = ideal Δv
rkt-s2-t1-r1c1 = 1 (S-IC-like)
rkt-s2-t1-r1c2 = 130 000 kg
rkt-s2-t1-r1c3 = 2 150 000 kg
rkt-s2-t1-r1c4 = 34.5 MN
rkt-s2-t1-r1c5 = 263 s
rkt-s2-t1-r1c6 = 13 376.505 kg/s
rkt-s2-t1-r1c7 = 160.730 s
rkt-s2-t1-r1c8 = 3 281.195 m/s
rkt-s2-t1-r2c1 = 2 (S-II-like)
rkt-s2-t1-r2c2 = 40 000 kg
rkt-s2-t1-r2c3 = 450 000 kg
rkt-s2-t1-r2c4 = 5.0 MN
rkt-s2-t1-r2c5 = 421 s
rkt-s2-t1-r2c6 = 1 211.064 kg/s
rkt-s2-t1-r2c7 = 371.574 s
rkt-s2-t1-r2c8 = 4 177.955 m/s
rkt-s2-t1-r3c1 = 3 (S-IVB-like)
rkt-s2-t1-r3c2 = 12 000 kg
rkt-s2-t1-r3c3 = 105 000 kg
rkt-s2-t1-r3c4 = 1.0 MN
rkt-s2-t1-r3c5 = 421 s
rkt-s2-t1-r3c6 = 242.213 kg/s
rkt-s2-t1-r3c7 = 433.503 s
rkt-s2-t1-r3c8 = 2 730.650 m/s
rkt-s2-t1-r4c1 = payload
rkt-s2-t1-r4c2 = 100 000 kg
rkt-s2-t1-r4c3 = —
rkt-s2-t1-r4c4 = —
rkt-s2-t1-r4c5 = —
rkt-s2-t1-r4c6 = —
rkt-s2-t1-r4c7 = —
rkt-s2-t1-r4c8 = —
rkt-s2-p2 = Liftoff mass 2 987 000 kg, stage-1 thrust-to-weight 1.1778, total ideal Δv 10 189.800 m/s. Stacked mass at each ignition is the mass of everything above that stage plus the stage itself, which is what makes the three Tsiolkovsky terms add up.
rkt-s3-title = Three ABI facts that shape the design
rkt-s3-ol1-1 = Mass is build-time only. rigid_body_builder_set_additional_mass is the only writer, so a body cannot lose propellant while it burns. The workaround is not to pretend: the stage keeps its ignition mass m0 and the thrust force is scaled by m0/m(t), so the acceleration the body actually feels is T/m(t) — exactly the variable-mass answer. The one term that stays wrong is drag, which the engine divides by the constant m0; that under-estimates the drag loss by at most 3.6x (at S-IC cutoff 837/2987 = 0.28), about 55 m/s of ledger uncertainty — small enough to be inside the tolerance, and stated rather than hidden.
rkt-s3-ol1-2 = cosmos_world_remove_body exists since ABI v5, but a staging event in this demo is still a world rebuild: read the state, destroy the world, build the next stage's world, carry the state across — the same trick the Hou Yi demo uses for its arrows. Three stages means three worlds, and the third one survives to fly the coast.
rkt-s3-ol1-3 = There is no add-force C entry on the cosmos side either. Thrust goes through the shared-memory arena (CommandType 0 = AddForce), one command per step, so the loop looks like the arena example: write a force, commit, step, read the state back.
rkt-s4-title = The program
rkt-s4-p2 = The full program (world creation, the arena header at offsets 44/56/96/124, the pose seqlock, the two separations and the closed-loop stage-3 cutoff) is crates/mps-test/src/cosmos/rocket.rs; the Java side is the same sequence of calls, and crates/mps-test/src/jni/jni_rocket.rs proves the wiring from the JNI surface.
rkt-s5-title = What one run produces
rkt-s5-t1-h1 = phase
rkt-s5-t1-h2 = burn
rkt-s5-t1-h3 = delivered Δv
rkt-s5-t1-h4 = gravity loss
rkt-s5-t1-h5 = drag loss
rkt-s5-t1-h6 = altitude at cutoff
rkt-s5-t1-r1c1 = stage 1
rkt-s5-t1-r1c2 = 160.730 s (322 steps)
rkt-s5-t1-r1c3 = 3 281.189 m/s
rkt-s5-t1-r1c4 = 494.454 m/s
rkt-s5-t1-r1c5 = 15.285 m/s
rkt-s5-t1-r1c6 = 59.518 km
rkt-s5-t1-r2c1 = stage 2
rkt-s5-t1-r2c2 = 371.574 s (744 steps)
rkt-s5-t1-r2c3 = 4 177.955 m/s
rkt-s5-t1-r2c4 = 400.022 m/s
rkt-s5-t1-r2c5 = 0.176 m/s
rkt-s5-t1-r2c6 = 184.143 km
rkt-s5-t1-r3c1 = stage 3
rkt-s5-t1-r3c2 = 336.000 s of 433.503 s (672 steps)
rkt-s5-t1-r3c3 = 1 940.716 m/s
rkt-s5-t1-r3c4 = -11.809 m/s
rkt-s5-t1-r3c5 = 0.0004 m/s
rkt-s5-t1-r3c6 = 173.961 km
rkt-s5-p2 = Cutoff at t = 868.304 s: altitude 173.961 km, speed 7 836.479 m/s against a local circular speed of 7 799.715 m/s (+0.471 %). The osculating orbit is 171.678 x 301.249 km, e = 0.009794, a = 6 614.600 km, and it holds for one full revolution: 5 353.852 s, 10 708 steps, specific angular momentum drifting by 5.025e-7 relative, specific energy -3.0130379e7 J/kg (negative — bound).
rkt-s5-p3 = The Δv ledger, which is the point of the test:
rkt-s5-p5 = ideal >= delivered >= required is asserted, and so is the residual: 1 130.353 m/s of steering gap is what this guidance table costs, which is the honest way to say a real vehicle spends its margin on steering, not on reaching the number.
rkt-s6-title = Space weather is a switch, and it is off by default
rkt-s6-p1 = The atmosphere is static unless you say otherwise: a quiet day and a solar maximum give the same density. cosmosWorldSetSpaceWeather(world, f107, f107Ref, alpha) turns on the F10.7 proxy (density *= exp(alpha * (f10.7 - f10.7Ref)); a host that wants the primitive alone can call space_solar_activity_density_correction). With alpha = 0.018 per sfu a 70 → 200 sfu swing multiplies the density by 10.38, so a 400 km satellite's decay changes by an order of magnitude — and the same switch moves the 50 km drag acceleration by the same factor. Two limits worth knowing: one alpha is height-independent (the real thermosphere responds far more at 400 km than at 120 km), and the setting is a scenario parameter rather than archived state — the C entry cosmos_world_space_weather_out reads it back, restore clears it, and a saved world comes back with it off. The default path is bit-identical to the previous release: the launch test's numbers above are unchanged with the switch unturned.
rkt-s7-title = Six things this lesson teaches
rkt-s7-ol1-1 = Staging is a world rebuild: the state is transferred across a new world, so the state is continuous across the seam while the world is not.
rkt-s7-ol1-2 = A constant-mass body plus scaled thrust reproduces variable-mass Δv exactly — 3 281.189 delivered against 3 281.195 ideal, a relative error of 2e-6 — and it is worth knowing exactly which term the trick does *not* fix (drag) instead of pretending the whole model is exact.
rkt-s7-ol1-3 = Sample the force at the step midpoint. The engine treats one AddForce as constant over the step, so sampling at the step start loses about 0.45 % of the delivered Δv (a left-endpoint quadrature bias, not a physics error). Midpoint sampling brings the first two stages within 2e-6.
rkt-s7-ol1-4 = A single pitch angle cannot fly this vehicle. Holding 85–90° from vertical for stages 2–3 puts stage 2 at a thrust-to-weight of 0.72 with almost no vertical thrust, which loses to an 8.4 m/s² gravity field; the trajectory re-enters within one burn. The four-point table above closes the nominal orbit. The mirror pins measured apsis limits instead of claiming a parameter sweep for untested pitch variants.
rkt-s7-ol1-5 = A closed-loop cutoff is not a fuel-limited cutoff. Stage 3 shuts down when the osculating apogee reaches 300 km, which leaves 23 616 kg of its 105 000 kg (22.49 %) unburned. The corrected inertial gravity path shifts the pinned insertion to 171.678 × 301.249 km; the test requires a bound orbit with perigee above 170 km and apogee below 400 km. Asserting "every stage burns dry" would have been a false statement about a real launch profile; the test asserts what is true (stages 1 and 2 burn dry to 1e-9, stage 3 is guided).
rkt-s7-ol1-6 = One exponential was not an atmosphere. The model is now the US Standard Atmosphere 1976 — seven analytic layers to 86 km, then the standard's own tabulated densities log-interpolated to 1000 km — and the interesting part is that the old curve was wrong in *both* directions: below about 15 km a single H = 8.5 km exponential is thinner than reality (8 % low at 11 km), above that it is far thicker (1.31x at 20 km, 2.09x at 32 km, 3.33x at 50 km, 4.01x at 71 km, 17.0x at 100 km), and in orbit it collapsed to nothing (3.4x too thin at 200 km, nine orders of magnitude at 400 km). So the launch drag line only moved 16 % (18.3 → 15.3 m/s) — the low-altitude deficit and the high-altitude excess partly cancel — while the *orbit* is where the upgrade lands: 200 km went from 7.40e-11 to 2.54e-10 kg/m³ and 400 km from 4.47e-21 to 4.63e-12, which is the difference between enable_drag being dead code in LEO and being a real force. The engine had two perturbation paths (the force injection behind OrbitIntegration::RapierForce and the explicit/Verlet/Yoshida integrator); this upgrade had to move both, and a guard test now fails if they stop sharing one density entry point. One subtlety worth knowing: the eight analytic layer bases are *geopotential* altitudes, so comparing them against published densities quoted at the same *geometric* height shows a 0.2–12 % disagreement that is a unit convention, not a model error.
rkt-s8-title = Turning it into an experiment
rkt-s8-p1 = Add a fourth stage and see how much the payload grows for the same 10.19 km/s of ideal Δv; or raise the target apogee to 400 km and watch the stage-3 residual propellant shrink toward zero; or set enable_drag = 0 and confirm the ledger loses exactly the 15.3 m/s drag line while the orbit barely moves — then raise the target orbit to 300 km and watch that stop being true.
rkt-tag = // tutorial
rkt-title = A three-stage rocket reaches orbit
rkt-desc = A Saturn-V-class three-stage vehicle, built from real mass, thrust and specific impulse, flies to a 200 km orbit on the engine's own integrator and drag.

# ---- A dust-cloud spectrum bench ----
spc-s1-p1 = Everything above glued into something that runs: one JVM program (DustLab.java) drives an SPH dust cloud for 600 steps under ~100k forces per step, turns the GPU pipeline on, and integrates a scattering spectrum along one line of sight every 20 frames. All three pieces go through JNI — the particle pipeline and the Tyndall spectral entries are exactly the JNI mirror (fluid* / particlePipeline* / tyndall*, 71 entries, guarded by crates/mps-test/src/jni/jni_pipeline_surface.rs).
spc-s2-title = 1. Scene: one world + one SPH pool + four force fields
spc-s2-p2 = Each fluidForceFieldAdd* returns a long field id (-1 on failure), managed later with fluidForceFieldSetMask / fluidForceFieldRemove / fluidForceFieldCount; a persistent = 0 field lives one step.
spc-s3-title = 2. Huge force volume: the force queue (host-side shared memory)
spc-s3-p1 = The force queue is the real answer for "a huge number": Java is the sole producer writing N forces into one block of memory, and Rust consumes the whole batch in one call.
spc-s3-p3 = Each frame, fill and publish:
spc-s3-p5 = Hard rules of the queue: capacity must be a power of two and <= 1 << 20; stride is only 6 or 7; any NaN/Inf in a payload (the body id included) fails the whole call with ERR_INVALID_ARGUMENT; flags bit 0 pauses consumption; the producer must never let head - tail > capacity while Rust is consuming.
spc-s4-title = 3. Turning the GPU on
spc-s4-p2 = reason is *why* the GPU was not used — never swallow it:
spc-s4-t3-h1 = Code
spc-s4-t3-h2 = Meaning
spc-s4-t3-r1c1 = 0
spc-s4-t3-r1c2 = No fallback reason was recorded. The CPU also reports 0 before the first step. Check gpu after stepping to confirm device execution.
spc-s4-t3-r2c1 = 1
spc-s4-t3-r2c2 = Explicitly disabled (fluidDisableGpu / worldDisableFluidGpu / particlePipelineDisableGpuGlobally)
spc-s4-t3-r3c1 = 2
spc-s4-t3-r3c2 = Reserved: built without GPU support (no longer produced)
spc-s4-t3-r4c1 = 3
spc-s4-t3-r4c2 = No usable adapter
spc-s4-t3-r5c1 = 4
spc-s4-t3-r5c2 = Reserved: unsupported platform (no longer produced)
spc-s4-t3-r6c1 = 5
spc-s4-t3-r6c2 = The device cannot execute f64 (no shaderFloat64; contract v2 has no f32 path)
spc-s4-t3-r7c1 = 6
spc-s4-t3-r7c2 = Initialisation failed
spc-s4-t3-r8c1 = 7
spc-s4-t3-r8c2 = Device lost
spc-s4-t3-r9c1 = 8
spc-s4-t3-r9c2 = Particle count below the threshold
spc-s4-t3-r10c1 = 9
spc-s4-t3-r10c2 = Per-step budget exceeded (max_pairs / max_particles)
spc-s4-t3-r11c1 = 10
spc-s4-t3-r11c2 = No GPU library loaded (missing, unloadable, or an ABI version mismatch)
spc-s4-t3-r12c1 = 11
spc-s4-t3-r12c2 = A GPU library is loaded but this backend cannot run here (no driver, no runtime, an unsupported device)
spc-s4-p4 = The GPU itself is a loadable library, not a build-time feature: mps links no graphics stack at all. The host finds the mps-gpu dispatcher in the directory of the running executable or through MPS_GPU_LIB; the dispatcher searches the path or directory named by MPS_GPU_BACKEND_LIB first, then the executable directory and the working directory, and tries mps-cann (Ascend NPU, f64 emulated by three f32 limbs) before mps-vulkan (Vulkan through ash, native f64). MPS_GPU_BACKEND only orders the candidates, so vulkan,cann prefers Vulkan; put the library there and a step can use the device, leave it out and every step stays on the CPU with reason = 10 — the same binary, no rebuild. An adapter without shaderFloat64 reports reason = 5, because contract v2 no longer accepts an f32 device. A JVM that keeps the libraries somewhere else registers them with gpuRegisterLibrary(path) (or gpuRegisterLibraryBytes(bytes, name)), and gpuCopyBackendName says which backend won. The reasons above are the whole point of the design: the old answer that it was not compiled in no longer exists, so a missing library has to name itself.
spc-s4-p5 = The latches are one-way: once fluidDisableGpu (one pool), worldDisableFluidGpu (one world), particlePipelineDisableGpuGlobally (process) or the RAPIER_GPU=off environment variable fires, asking for fluidSetGpuMode(world, fluid, 0) again is refused with ERR_UNSUPPORTED. The soft-body pipeline has the same semantics: softPipelineSetGpuMode / softPipelineSetGpuThreshold, environment variable RAPIER_SOFT_GPU.
spc-s4-p6 = The Linux CI runner has no adapter, so --all-features only covers the "no device" branch there: reason = 3 (or 10 when no library is shipped with the test binary) is the expected conclusion, not a regression.
spc-s5-title = 4. Main loop: forces + stepping + spectrum
spc-s5-p2 = Order matters: fluidStep first, then scatter, or you integrate last frame's cloud. tyndallSourceAbiVersion() is currently 2 — read it before trusting the parameter list. For single scattering, tyndallSpectralFromWorld takes the three-channel sigma pair and no orders argument, and tyndallInscatterFromWorld is the scalar form; tyndallSpectralFullFromWorld is the one that adds orders and the geometric factor. The accelerated variant tyndallInscatterFromWorldAccelerated is bit-identical to the scalar call.
spc-s6-title = 5. A real spectrum curve (Rust side)
spc-s6-p1 = The JNI Tyndall entries give three channels plus multiple scattering; for a "wavelength -> cross-section" curve, use the formula layer:
spc-s6-p3 = That curve is also why step 4 weights sigma_sca towards blue: sigma ~ lambda^-n, so short wavelengths scatter harder — thick media go blue, backlit ones go red. For a stronger "thick media redden" effect raise orders from 3 to 5-8; the cost grows linearly.
spc-s7-title = 6. The four traps in this project
spc-s7-ul1-1 = A force lives one step: rigidBodyConsumeForceQueue must run before worldStep; a force written for the next frame is simply gone.
spc-s7-ul1-2 = The queue is shared memory, not a message queue: power-of-two capacity, stride 6 or 7, f64 slots so the handle is written as a number, one bad value fails the whole batch, and head - tail must not exceed the capacity.
spc-s7-ul1-3 = The GPU switch is a permission, not a guarantee: AUTO only allows a probe; the answer is reason. A closed latch lasts until the process restarts.
spc-s7-ul1-4 = The spectrum reads the world's particles: TYNDALL_SOURCE_FLUID plus the fluid id, after the step; an empty cloud reports an error instead of returning zero radiance.
spc-tag = // project
spc-title = A dust-cloud spectrum bench
spc-desc = One world, one SPH pool and four force fields: from the force queue and the GPU switch to the main loop and a real spectrum curve computed on the Rust side.

# ---- Navigation additions for the migrated chapters ----
nav-examples = Examples
nav-group-tutorials = Tutorials
nav-tutorial-solar = Eight solar systems
nav-tutorial-rocket = Three-stage rocket
nav-tutorial-spectrum = Spectrum bench

# ---- Added by the 2026-12-18 site refresh ----
co-fn-6 = cosmos_hohmann_departure_velocity — in-frame velocity after the Hohmann departure burn (not written to any body, no periapsis trigger).
cf-ctl-title = Flight controller
cf-ctl-desc = flight/controller.rs — FlightConfig fixes the rotor and tail-rotor parameters, rotor_omega, flat_plate_area, tail_boom, dt, stations, air_density and gravity; FlightController stores the pilot controls, an optional principal-inertia override and the step count. cosmos_flight_controller_create attaches and validates the configuration with throttle 0 (a stopped rotor, so evaluate / step refuse until set_controls is called); cosmos_flight_evaluate only evaluates, and cosmos_flight_step advances n steps and reports the last one.
ca-ffi-4 = cosmos_world_get_shared_arena_segment_* — segmented mapping above 1 GiB (count / address / size / logical start / body base / body capacity / handle base / handle capacity); cosmos_world_get_shared_arena_rejected_commands reads the cumulative rejected-command count.
batch-field-active-events = Bitmask of ActiveEvents to enable on the collider
batch-field-active-hooks = Bitmask of ActiveHooks to enable on the collider
replay-row-events = v2+ frame tail: event_count, then five slots per event (kind, colliderA, colliderB, force, maxForce).
replay-row-scopes = Frame-scope section: scope_count, then 16 slots per scope (id, parent, parent-relative origin, quaternion, angular velocity, sector metadata).
replay-row-attaches = Framed-body section: attach_count, then eight slots per body (handle, frame id, the authoritative in-frame position and velocity).
replay-row-domains = Universe-domain section (v5 only): domain_count, then 27 slots per domain (frame id, edge exponent, has-index flag, the 96-byte index as 24 half-limbs).
changelog-c8-title = Loadable GPU stack (f64)
changelog-c8-desc = One f64 contract (mps-gpu-abi v2) over run-time-loaded backends: Vulkan compiles WGSL to SPIR-V in-process, the Ascend NPU runs through CANN with f64 emulated by three f32 limbs, and mps-gpu dispatches to whichever answers. An adapter without shaderFloat64 is refused, never run in f32.
