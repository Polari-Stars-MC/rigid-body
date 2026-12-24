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
ex-s1-title = Segments
ex-s1-p1 = A java.nio.ByteBuffer indexes with an int, so one mapping can never exceed 2 GiB — that is a JDK property, not an engine limit. An arena that needs more is one logical arena split into 1 GiB segments, each mapped separately. The layout does not move: header offsets, slot strides and the command protocol are unchanged, and while the arena fits in one segment worldGetArenaDirectByteBuffer is still the whole thing.
ex-s1-p3 = Every access unit stays wholly inside one segment: cut points land on region boundaries or on a whole multiple of the region's stride, so a body slot, a command slot, a collider slot, an event slot or a handle-map entry is never split across two mappings. worldGetArenaSegmentBodyBase / ..._BodyCapacity hand a host each segment's body range directly, so it never has to replay that arithmetic. Header flags bit 0 (MPS_CORE_ARENA_FLAG_SEGMENTED) marks a multi-mapping arena, MPS_CORE_ARENA_SEGMENT_BYTES (1 GiB) and MPS_CORE_ARENA_MAX_SEGMENTS (1024) bound it, the capacity caps are 1e8 slots per array, and MPS_CORE_MAX_ARENA_TOTAL_BYTES is now a 1 TiB total instead of a 256 MiB ceiling. The cosmos arena mirrors all of it (cosmos_world_get_shared_arena_segment_* / cosmosWorldGetSharedArenaSegment*).
ex-s2-title = Access modes and bundles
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
ex-s3-title = One orbit around Earth
ex-s3-p2 = The step return codes carry meaning, and success is not 0: a positive value is the milliseconds actually advanced (dt = 1 s gives 1000, dt = 10 s gives 10000), -1 means the step was split into substeps, -2 dt not finite, -3 dt <= 0, -4 dt above the hard 10 s cap, and i32::MIN is the panic fallback sentinel (the error slot already holds ERR_INTERNAL). So test r < 0, never r != 0.
ex-s4-title = Offline computation in Rust
ex-s4-p1 = The formula layer has no world, no Rapier and no handles, so it works as a plain numeric library; invalid input returns None / Err instead of a quiet NaN.
ex-s4-p3 = The same formulas also export 163 extern "C" entry points, so a JVM can load mps-ffm alone and call them through FFM without the world API; their errors are read from the mps-ffm error slot.
ex-s5-title = Switches before bodies
ex-s5-p2 = When one step's authoritative data exceeds the budget, that step runs with the passes off and counts the skip — step cost is capped by configuration rather than by the scene. Both pipelines now have a complete JNI surface (softPipeline*, fluid* / particlePipeline*); the worked project below is built on it.
ex-s6-title = Ray queries and self-exclusion
ex-s6-p1 = RayHit is a 48-byte repr(C) record: collider@0 (u64), time_of_impact@8 (f64), normal@16 (3 x f64), feature@40 (u32). The filter you need most often is "exclude the body this ray starts inside", or the first hit is yourself.
ex-s6-p3 = flags is rapier's QueryFilterFlags bit set (exclude fixed / kinematic / dynamic bodies, sensors, ...); memberships/filter are the collision groups and are ignored while use_groups is 0. The same filter arguments work on queryCastRay, queryCastShape, queryProjectPoint and the queryIntersect* family.
ex-s7-title = Third-person character control
ex-s7-p1 = A character body is the third body type and it is addressed by dense id, not a handle: the long returned by characterBodyCreate *is* that id, and every later call takes an int id.
ex-s7-p3 = The return value of characterBodyMove *is* "grounded right now"; the out record carries the movement actually applied and whether the body is sliding down a slope. Character motion does not go through the solver: when it has to push other bodies, call characterBodySolveImpulses(world, cid, dt, characterMass) afterwards.
ex-s8-title = Ray-cast vehicle
ex-s8-p2 = vehicleControllerUpdate only injects forces; integration is still worldStep. It is a ray-cast vehicle: the wheels cast rays down to find ground, so it needs real gravity (not gravity_scale = 0) and real terrain colliders — in mid-air it falls back to the static-load tyre model.
ex-s9-title = One-shot trigger events
ex-s9-p2 = Edge mode plus consume is the only reliable one-shot pattern: without the consume, the same entry stays visible to later polls.
ex-s10-title = Voronoi fracture
ex-s10-p2 = Trigger modes: 0 manual (fractureMeshBodyTrigger), 1 stress intensity, 2 Griffith energy criterion, 3 fatigue (accumulated damage reaches 1.0). Auto-break reads the contact-force queue, which is single-consumer: reading it clears it.
ex-s11-title = Voxel terrain
ex-s11-p2 = The byte[] is length-checked against size_x * size_y * size_z: a short array is rejected (ERR_INVALID_ARGUMENT) instead of being walked past its end. To dig a soft body into voxels use softBodyVoxelDig; the granular/voxel link is softGranularLinkVoxelDig.
ex-s12-title = Collision and contact events
ex-s12-p2 = CollisionEventRecord is 32 bytes: started@0 (u8), collider1@8, collider2@16, sensor@24, removed@25. A contact-force record is 80 bytes and, besides the two colliders, carries the total force, its magnitude, the direction and magnitude of the peak force — that is the one to use for "did this hit hard enough to break something". Set the threshold with colliderBuilderSetContactForceEventThreshold first so you do not shovel every contact into the JVM.
ex-s13-title = Recording, export and replay
ex-s13-p2 = cosmos_world_save / cosmos_world_load are the other route, and their semantics are "become that world", not merge: loading clears the existing frame graph, bodies and gravity sources, so handles never mix with the old world. On the mps-core side there are only in-memory snapshots (world_body_snapshot / world_dynamic_body_snapshot) plus the recording; file archives live in mps-cosmos. Recording is for deterministic reproduction, archiving for levels and mission saves.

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

# ---- Tutorial chapters split out of the examples page ----
tut-arena-tag = // tutorial · arena
tut-arena-title = Arena advanced
tut-arena-desc = Slice the arena into 1 GiB segments and pick between the three access modes.
tut-form-tag = // tutorial · formula
tut-form-title = Formulas offline
tut-form-desc = No world needed: mps-formula computes orbital periods, plane-change delta-v and celestial data on the Rust side.
tut-pipe-tag = // tutorial · pipeline
tut-pipe-title = Pipelines and budgets
tut-pipe-desc = Switches before bodies: soft-body pipeline budgets, stepping, and the per-step cost cap.
tut-qc-tag = // tutorial · body
tut-qc-title = Queries and characters
tut-qc-desc = Cast a ray down to find the ground, then drive a third-person character with auto-step, ground snap and slope limits.
tut-vt-tag = // tutorial · body
tut-vt-title = Vehicles and trigger zones
tut-vt-desc = A ray-cast car with four wheels and suspension, plus a one-shot trigger zone at a doorway.
tut-fv-tag = // tutorial · body
tut-fv-title = Fracture and voxels
tut-fv-desc = Voronoi pre-cut pieces that break on contact force, and a byte chunk turned into a static terrain collider.
tut-er-tag = // tutorial · body
tut-er-title = Events and replay
tut-er-desc = Batch-drain the collision event rings, then record, export and cold-start a replay.
tut-sat-tag = // tutorial · space
tut-sat-title = Satellite orbit
tut-sat-desc = From a cosmos world to one low-orbit lap: build the world, attach Earth's field, insert the satellite, step one revolution and read it back.

# ---- Tutorial navigation ----
nav-group-tutorials-rigid = Rigid bodies
nav-group-tutorials-space = Space
nav-tutorial-arena = Arena advanced
nav-tutorial-formula = Formulas offline
nav-tutorial-pipeline = Pipelines and budgets
nav-tutorial-query-character = Queries and characters
nav-tutorial-vehicle-trigger = Vehicles and trigger zones
nav-tutorial-fracture-voxel = Fracture and voxels
nav-tutorial-event-replay = Events and replay
nav-tutorial-satellite = Satellite orbit

fl-tag = // tutorial · fluid
fl-title = SPH fluid and the particle pipeline
fl-desc = One pool, one pipeline: build an SPH cloud, register force fields, cap the step, switch the GPU on or off and read why, then stream the SoA state back.
fl-intro = This chapter follows the fluid entries of the C ABI and their Java names: fluidCreate and fluidAddParticle for the pool, the particle pipeline switches that configure and observe its step, and the read-back that streams the cloud and the last step's report. The switches are permissions; every answer comes from the error slot or a report.
fl-s1-title = 1. One pool and its cloud
fl-s1-p1 = fluidCreate returns the pool id, a dense index starting at 0; -1 means the call was refused. h is the smoothing radius in metres, k the equation-of-state stiffness, rho0 the rest density and mu the dynamic viscosity; sigma is the cohesion coefficient. The pool carries its own gravity, so the cloud falls even in a world whose gravity is zero.
fl-s1-p2 = fluidAddParticle returns the particle index or -1. The pipeline re-reads its settings on every step, so the limits can change while the pool runs. max_particles is a hard cloud cap; a step whose cloud exceeds it is skipped instead of allocating, and 0 means no cap. max_cells_per_axis, max_cells and max_pairs must be greater than 0 or the call is refused; max_pairs is the pair-list cap of one step and one of the two GPU budget inputs.
fl-s1-p3 = The stack mode picks the pair-stage layout: 0 is one stack per particle, 1 is one parallel stack per cell. The two CPU flags select the SIMD kernels and the worker threads and should both stay on for speed; skip_containment = 0 keeps the per-step non-finite sweep, and only trusted input should turn it off.
fl-s2-title = 2. Stepping the pool
fl-s2-p1 = fluidStep advances one pool by dt seconds; dt must be finite and greater than 0, otherwise it returns false with ERR_INVALID_ARGUMENT. worldStep also advances every fluid of the world, after the rigid pipeline, so a frame must not call both: the cloud would advance twice.
fl-s2-p2 = Collision coupling is the reason to use worldStep for a pool: fluidEnableCollision builds one dynamic ball collider per particle, and only worldStep syncs particle poses into those proxies before the rigid step and reads the contacted poses back after it. Enabling the coupling and then stepping with fluidStep alone leaves the proxies at the poses they were built with.
fl-s2-p3 = The proxies are built by the enabling call for the particles that exist at that moment. Add the whole cloud first, or call fluidEnableCollision again after adding more; a later fluidAddParticle does not extend the proxy set.
fl-s3-title = 3. Force fields, one registration each
fl-s3-p1 = The four registrations return a field id, -1 on failure, and act on the whole pool, so a host never loops over particles to apply gravity or wind. A persistent field is applied every step until it is removed; a transient field acts once and is dropped at the end of that step.
fl-s3-p2 = A mask restricts one field to 32 particles per call: bit i of the u32 is particle i, and this ABI has no multi-word mask. fluidForceFieldCount counts the registered fields, fluidForceFieldTransientCount the ones that will act on the next step, and fluidForceFieldClear removes every field including the persistent ones.
fl-s4-title = 4. The GPU switch and its reason codes
fl-s4-p1 = fluidSetGpuMode is permission, not a promise: AUTO only allows the next step to probe a device, OFF never touches one. The threshold keeps small clouds on the CPU because the test is particles < min_particles_for_gpu, and its default is 512. The adapter policy refuses software adapters and virtual GPUs by default; its third flag is accepted and ignored, because contract v2 has no f32 path.
fl-s4-p2 = The GPU is a loadable library, not a build feature: mps links no graphics stack. The dispatcher mps-gpu opens mps-cann, the Ascend NPU that emulates f64 with three f32 limbs, before mps-vulkan, which is native f64. MPS_GPU_BACKEND only orders the candidates and never restricts them, so a backend left out of the list can still run; MPS_GPU_BACKEND_LIB pins one file or directory, and a pinned selection does not fall back to another backend.
fl-s4-p3 = A missing library is reason 10: same binary, CPU step, and the report says the library was absent or refused. An adapter without shaderFloat64 is reason 5 because the one contract, mps-gpu-abi v2, is f64 only and never downgrades to f32. Read the reason after a step, never from the switch.
fl-s4-t-h1 = Code
fl-s4-t-h2 = Meaning
fl-s4-t-r1c1 = 0
fl-s4-t-r1c2 = No fallback reason was recorded: the last step ran on a GPU, or the pool has not stepped yet and nothing was decided.
fl-s4-t-r2c1 = 1
fl-s4-t-r2c2 = GPU compute was disabled by the switch or by one of the latches.
fl-s4-t-r3c1 = 2
fl-s4-t-r3c2 = Reserved: this build has no GPU support; the loadable-library design makes the case unrepresentable, so nothing produces it.
fl-s4-t-r4c1 = 3
fl-s4-t-r4c2 = No adapter matched the adapter policy.
fl-s4-t-r5c1 = 4
fl-s4-t-r5c2 = Reserved: the platform cannot host a compute device.
fl-s4-t-r6c1 = 5
fl-s4-t-r6c2 = The adapter cannot execute the f64 kernels because it lacks shaderFloat64; contract v2 never falls back to f32.
fl-s4-t-r7c1 = 6
fl-s4-t-r7c2 = Adapter or device initialisation failed.
fl-s4-t-r8c1 = 7
fl-s4-t-r8c2 = The device was lost, or a submission failed, after initialisation.
fl-s4-t-r9c1 = 8
fl-s4-t-r9c2 = The cloud is below min_particles_for_gpu.
fl-s4-t-r10c1 = 9
fl-s4-t-r10c2 = The step needs more working memory than the configured pair budget allows.
fl-s4-t-r11c1 = 10
fl-s4-t-r11c2 = No GPU library is loaded: absent, unloadable, or rejected by the loader.
fl-s4-t-r12c1 = 11
fl-s4-t-r12c2 = A library is loaded but this backend cannot run here: no driver, no runtime, an unsupported device.
fl-s4-p4 = The latches are one-way: fluidDisableGpu for one pool, worldDisableFluidGpu for one world including later pools, particlePipelineDisableGpuGlobally for the process, and the RAPIER_GPU=off environment variable. After any of them, fluidSetGpuMode with AUTO is refused with ERR_UNSUPPORTED, which is error code 5 and not reason code 5.
fl-s5-title = 5. Reading the state back
fl-s5-p1 = fluidGetParticle reads one particle's position, velocity and density; fluidReadParticleState adds the pressure the SoA stage computed. Any output pointer may be null to skip that value, and an index past the cloud is an invalid argument instead of a clamped read.
fl-s5-p2 = The SoA readers copy whole columns: vector selectors 0, 1 and 2 are position, velocity and the acceleration of the last step, scalar selectors 3, 4 and 5 are mass, density and pressure. Both return min(particle count, capacity); a vector column writes 3 * capacity f64 values, and an empty cloud returns 0 without an error.
fl-s5-p3 = fluidGetPipelineStats describes the last step: particles, neighbour pairs, stack pushes and pops, cells, work items, lanes, kernel invocations and the backend id. One kernel invocation per pair is the documented invariant. A pool that never stepped has nothing to describe, so its backend report names the CPU with reason 0 until the first step.
fl-s5-p4 = The device identity follows the same rule: fluidGetGpuDetails, fluidCopyGpuName and fluidCopyGpuDriver succeed only when the last step ran on a device, and the name and driver sizes come from name_bytes and driver_bytes, both including the terminating NUL. fluidCopyCpuReason returns the human-readable fallback text, empty when nothing fell back.
fl-s6-title = 6. The pitfalls
fl-s6-ul1-1 = One owner per frame: fluidStep and worldStep both advance every pool, so calling both moves the cloud twice in one frame. Use worldStep when the pool is coupled to rigid bodies and fluidStep when it is the only simulation.
fl-s6-ul1-2 = Coupling needs worldStep: the proxies are synced only inside it, so fluidStep alone ignores the terrain.
fl-s6-ul1-3 = The proxy set is a snapshot: it covers the particles that existed when fluidEnableCollision was called.
fl-s6-ul1-4 = The GPU switch is permission: fluidGetBackend is the only answer, and AUTO after a latch is ERR_UNSUPPORTED, error code 5, which shares its number with reason 5 but means something else.
fl-s6-ul1-5 = A transient field is consumed by one step; a persistent field stays until it is removed; a mask covers 32 particles per call.
fl-s6-ul1-6 = A step whose cloud exceeds max_particles is skipped instead of allocating, and zero cell or pair limits are refused, so set real numbers.
fl-s6-ul1-7 = A SoA read is min(particle count, capacity): a short buffer truncates the column, it does not fail.
jt-tag = // tutorial · joints
jt-title = Joints and articulations
jt-desc = Connect two bodies with an impulse or a multibody joint: the seven builder types, anchors, limits and motors, how state is read back, and a door that swings on a hinge.
jt-intro = A joint is a builder plus two body handles. The builder carries everything that depends on the joint type, such as an axis, a rest length or a stiffness pair, and the insert consumes it. This page walks one joint from builder to read-back, then solves a door that swings on a hinge. Every entry named here is declared either by the generated C header or by the published Java class MPSNative.
jt-s1-title = Two paths, one builder
jt-s1-p1 = Two solvers can connect bodies. An impulse joint enters the constraint solver as joint-space rows and is created with world_insert_impulse_joint. A multibody joint is part of the equations of motion, keeps its own generalized coordinates, and is created with world_insert_multibody_joint. Both take the same joint builder, so a joint type is written once.
jt-s1-p2 = The type tag is a number shared by the C builder, the Java builder and the records the shared arena publishes, so a host reads and writes one numbering.
jt-s1-tab1-h1 = Type tag
jt-s1-tab1-h2 = What the builder takes
jt-s1-tab1-h3 = What the joint leaves free
jt-s1-tab1-r1c1 = 0 Fixed
jt-s1-tab1-r1c2 = axis, b and c are ignored
jt-s1-tab1-r1c3 = nothing: the two bodies are welded together
jt-s1-tab1-r2c1 = 1 Revolute
jt-s1-tab1-r2c2 = axis: the hinge direction, must be non-zero
jt-s1-tab1-r2c3 = one rotation about that axis
jt-s1-tab1-r3c1 = 2 Prismatic
jt-s1-tab1-r3c2 = axis: the slide direction, must be non-zero
jt-s1-tab1-r3c3 = one translation along that axis
jt-s1-tab1-r4c1 = 3 Rope
jt-s1-tab1-r4c2 = b: the maximum distance; no axis
jt-s1-tab1-r4c3 = a distance of at most b
jt-s1-tab1-r5c1 = 4 Spring
jt-s1-tab1-r5c2 = b stiffness, c damping, axis.x rest length
jt-s1-tab1-r5c3 = a distance held by a spring
jt-s1-tab1-r6c1 = 5 Spherical
jt-s1-tab1-r6c2 = axis, b and c are ignored
jt-s1-tab1-r6c3 = three rotations: a ball and socket
jt-s1-tab1-r7c1 = 6 Wheel
jt-s1-tab1-r7c2 = b suspension stiffness, c damping, axis.x suspension axis
jt-s1-tab1-r7c3 = suspension travel plus wheel spin
jt-s1-p4 = Anything else is a generic joint: generic_joint_builder_create takes a JointAxesMask bitmask of the axes to lock, and it has no Java entry, so a JNI host picks one of the seven tags above.
jt-s1-p5 = The C name and the Java name differ only in spelling, and the two calls do the same work. The Java surface has no entry for the generic builder, for the batch calls or for the axis-state reader.
jt-s1-tab2-h1 = C entry
jt-s1-tab2-h2 = MPSNative entry
jt-s1-tab2-r1c1 = joint_builder_create
jt-s1-tab2-r1c2 = jointBuilderCreate
jt-s1-tab2-r2c1 = world_insert_impulse_joint
jt-s1-tab2-r2c2 = worldInsertImpulseJoint
jt-s1-tab2-r3c1 = world_insert_multibody_joint
jt-s1-tab2-r3c2 = worldInsertMultibodyJoint
jt-s1-tab2-r4c1 = world_joint_limits_out
jt-s1-tab2-r4c2 = worldJointLimitsOut
jt-s1-tab2-r5c1 = world_remove_impulse_joint
jt-s1-tab2-r5c2 = worldRemoveImpulseJoint
jt-s1-p7 = The failure sentinels differ by surface. A C entry that returns a packed impulse-joint handle reports 0 and the Java one reports -1, and no live handle is ever 0 because the raw encoding is one more than the packed generation and index. The multibody insert reports u64::MAX on the C side, which arrives in Java as -1 as well. The multibody getters report NaN and leave the reason in abiLastErrorCode.
jt-s2-title = Build, insert, remove
jt-s2-p1 = The builder has a short life: create it, set what the type needs, insert it, and never touch it again. These are the C entries as the header declares them.
jt-s2-p2 = Anchors are the only geometric input. Each anchor is a point in one body local frame, body 1 takes local anchor 1 and body 2 takes local anchor 2, and both must name the same world point when the joint is inserted. A mismatch is not an error; it is a pull on the first step.
jt-s2-p3 = The insert consumes the builder whether it succeeds or fails, so the pointer must not be destroyed afterwards. Only a null builder is left alone, and that reports ERR_NULL_POINTER. Destroying a builder twice, or after an insert, is rejected with ERR_INVALID_ARGUMENT instead of freeing the same allocation again.
jt-s2-p4 = The order of the two bodies is not cosmetic: the joint coordinate is measured on body 2 relative to body 1, so swapping the handles flips the sign of every angle and every motor target on that joint.
jt-s2-p5 = Removal is one call and returns a Bool. Pass wake_up true unless the pair is already still, and drop the handle afterwards, because a removed joint is no longer found by the getters. Destroying the world takes every joint in it down with it.
jt-s3-title = Limits and motors
jt-s3-p1 = A limit is one pair, min and max, and a motor is one target. The builder takes an axis argument for both, but each joint type stores its pair on a fixed slot, so the argument decides only for the spherical type.
jt-s3-tab1-h1 = Joint type
jt-s3-tab1-h2 = Slot the pair lands on
jt-s3-tab1-r1c1 = Revolute
jt-s3-tab1-r1c2 = AngX, whatever axis was passed
jt-s3-tab1-r2c1 = Prismatic
jt-s3-tab1-r2c2 = LinX
jt-s3-tab1-r3c1 = Spherical
jt-s3-tab1-r3c2 = the axis passed to the setter
jt-s3-tab1-r4c1 = Rope
jt-s3-tab1-r4c2 = LinX, from 0 to the maximum distance; the setter is ignored
jt-s3-tab1-r5c1 = Wheel
jt-s3-tab1-r5c2 = LinY, from 0 to the rest length; the setter is ignored
jt-s3-tab1-r6c1 = Fixed and spring
jt-s3-tab1-r6c2 = no slot at all; limits are ignored
jt-s3-p3 = The getter therefore reports a mask plus six pairs, and a slot whose mask bit is clear holds a default the solver ignores. Test the mask instead of reading a pair as real just because it has a plausible range.
jt-s3-p4 = Motors collapse onto the same per-type slot. A velocity motor is stored as stiffness 0 with the factor as its damping, a position motor stores the stiffness and damping it was given, and the stored model field says which of the two interpretations applies.
jt-s3-p6 = At run time world_joint_set_motor rewrites one axis in place, always on the axis asked for and always force-based, which is why it takes a max force the builder does not. The batch variants that write or read many joints in one call are C only.
jt-s3-p7 = The multibody path adds the pieces an actuator needs. world_multibody_joint_set_motor sets a target and a stiffness, world_multibody_joint_set_spring_damping sets the damping coefficient on its own, and world_multibody_joint_brake clears the stiffness and keeps the damping. That last one is the difference between a servo that springs back to its target and a joint that actually stops.
jt-s4-title = Reading joint state
jt-s4-p1 = On the impulse path the authoritative coordinate belongs to the joint, not to the body: world_joint_axis_state writes one radian or metre value for one axis. It returns a Bool and has no Java entry, so a JNI host reads the body pose or moves that joint to the multibody path.
jt-s4-p3 = Both tables are written only on success and report how many doubles they filled: 13 for limits, a mask plus six pairs, and 37 for motors, a mask plus six rows of six. A return of zero means a null world, a null buffer or an unknown joint, and the error slot says which.
jt-s4-p4 = The same two tables exist on the Java surface, where the call needs an arena of 13 or 37 doubles. The hinge angle is not exposed there, so it comes from the body rotation: a rotation about +y gives the angle as twice the arc tangent of the quaternion j over w.
jt-s4-p6 = A body angular velocity is not the answer for a jointed pair. The multibody path overwrites the body velocity with the solver result every step, so world_multibody_joint_get_velocity and world_multibody_joint_get_coordinate are the only authoritative reads there, and both report NaN with the reason in the error slot.
jt-s4-p7 = A shared-memory host skips these getters. The arena publishes one 128-byte record per joint, carrying the kind tag and the number of free axes, and it publishes at most MPS_CORE_MAX_JOINTS records, 16384, whatever the body capacity is, because a scene can hold more joints than bodies.
jt-s5-title = A door that swings on a hinge
jt-s5-p1 = The scene: a fixed jamb on the hinge line, a panel one metre wide and two metres tall hanging from it, gravity down, and one revolute joint about +y with a 90 degree limit and a velocity motor. Nothing else is in the world.
jt-s5-p2 = The anchors are the whole trick. The jamb sits on the hinge, so its anchor is its own origin, and the panel sits half a metre to the right, so its anchor is half a metre to the left in its own frame. Put both in place before the first step and the joint stays silent.
jt-s5-p4 = The motor turns the panel at 0.6 rad/s, about 34 degrees per second, until the limit pair stops it. The digits shift with the build and the platform; the shape is the point.
jt-s5-p5 = To grow the scene into a chain, keep the pattern and change the type: a ragdoll is a run of revolute or spherical joints, one per link, each anchored where two links meet, with a limit pair wide enough to stay anatomical. When the chain is the whole object, softArticulationCreate builds the links and their revolute joints in one call, and softArticulationLinkHandle hands back a body handle per link.
jt-s5-p6 = When the door is no longer needed, remove the joint and then destroy the world. Removing the joint leaves both bodies in place, free to fall.
mm-tag = // tutorial
mm-title = Material mechanics and fatigue
mm-desc = A stateless material-mechanics calculator — stress, yield, S-N fatigue, Miner damage and fracture toughness — driven from a Java host through 24 JNI entries, with a bracket under a cyclic load as the worked example.
mm-intro = The engine has no constitutive time integrator for solids: material mechanics is a stateless calculator. Two dozen C entries, their 24 JNI names and the pure functions behind them take numbers in SI units and return one number. This page follows a steel bracket from a cyclic load to a yield check, a Goodman-corrected fatigue life, a Miner damage total and a crack-tip stress intensity, and shows the host loop that calls all of it.
mm-s1-title = 1. The model: pure functions and one out slot
mm-s1-p1 = Every entry in the family has the same shape: scalars in, one double pointer out, a Bool answer. No WorldHandle, no body, no step. The formulas live in mps-formula material_mechanics, and mps-core only wraps each function with ffi_guard and ffi_scalar, so the Rust call and the JNI call return the same bits.
mm-s1-p2 = Inputs are SI: Pa for every stress, modulus and toughness, so 50 MPa m^0.5 is 50e6; m for every length; N and N·m for loads and moments; cycles for a life; K for temperature. A false answer means a null out pointer, an input outside the domain, or a computed result that is not finite, and abiLastErrorCode separates them while the out slot stays untouched.
mm-s1-p3 = Two formula functions have no C entry: lame_mu is the identity on the shear modulus, and plane_stress_stiffness returns the three-tuple Q11, Q12, Q66. A host that needs either links the Rust crate instead of the cdylib.
mm-s2-title = 2. Stress and strain: from a load to a tensor
mm-s2-p1 = Hooke's law appears in both directions: hookes_law_uniaxial takes a stress and E and returns the strain; stress_from_strain takes E and a strain and returns the stress. The isotropic constants follow from E and Poisson's ratio ν: G = E/(2(1+ν)), K = E/(3(1-2ν)), λ = Eν/((1+ν)(1-2ν)).
mm-s2-p2 = Beam bending stress is σ = M c / I, with M from your own statics because the entry does not build a load case, c the distance from the neutral axis and I the second moment of area. For a general 3D state, feed the six tensor components to von_mises_stress or to principal_stresses, which returns σ1, σ2, σ3 sorted descending; the Tresca shear entry then needs only σ1 and σ3.
mm-s2-p3 = The six-argument von Mises entry rejects a negative radicand instead of returning NaN, and the principal-stress solver handles the hydrostatic case explicitly, where all three roots are equal; both answer false rather than a non-number. In the uniaxial bending of the bracket the tensor is the peak normal stress with the other five components zero, so the equivalent stress equals that peak. The beam group also carries the simply supported centre-load deflection, Euler buckling and the slenderness ratio; the bracket is a cantilever, so only the bending stress applies to it.
mm-s3-title = 3. Yield and the safety factor
mm-s3-p1 = von_mises_yield_check returns the utilisation ratio σ_vm / σ_y: below 1 the section is elastic, at or above 1 it yields. The safety factor you report is 1 divided by that ratio, not the ratio itself. tresca_yield_check returns |σ1 - σ3| / σ_y, the same convention under the maximum-shear criterion, and tresca_shear_stress returns |σ1 - σ3| / 2.
mm-s3-p2 = In uniaxial bending the two criteria agree exactly, because both reduce to the peak normal stress. Their largest disagreement is 2/sqrt(3) = 1.1547 and it needs a non-zero third principal stress: in pure shear von Mises reports 1.732 τ while Tresca reports 2 τ, so Tresca is the conservative one.
mm-s3-p3 = Pass the peak, mean plus alternating, to the yield check. The entry cannot know a sign convention: it compares magnitudes, so a compressive peak goes in as a positive number. A non-positive yield stress is rejected, and so is a negative equivalent stress.
mm-s4-title = 4. Fatigue: S-N curve, mean stress, damage
mm-s4-p1 = Basquin's relation is the S-N curve: σ_a = σ_f' (2 N_f)^b. basquin_cycles_to_failure inverts it, N_f = 0.5 (σ_a / σ_f')^(1/b), and requires b < 0 and a positive amplitude; basquin_stress_amplitude goes the other way for a given life. The 2 is the reversals-per-cycle convention, so a coefficient quoted against reversals is used unchanged.
mm-s4-p2 = A tensile mean stress costs life. goodman_correction returns the fully reversed amplitude that does the same damage, σ_a,eq = σ_a / (1 - σ_m / σ_uts), which is larger than σ_a for a tensile mean and smaller for a compressive one. The guard checks only that σ_uts is positive: a mean equal to σ_uts divides by zero and the scalar wrapper rejects the non-finite result, while a mean above σ_uts returns a negative finite amplitude, which the Basquin entry then rejects. Treat a non-positive corrected amplitude as no life, not as a spectrum error.
mm-s4-p3 = Miner's rule adds the fractions: D = sum(n_i / N_fi). miners_damage takes the whole array in one call, so the entry is stateless and the host keeps the per-block counters. Ratios must be finite and non-negative; the C entry additionally rejects a zero count, and a count above 1 000 000 with ERR_CAPACITY, even though the formula function returns 0 for an empty slice.
mm-s4-p4 = Below the yield point Basquin is the whole story. Above it the plastic part matters and coffin_manson_strain_amplitude gives the Coffin-Manson curve, ε_pa = ε_f' (2 N_f)^c with c negative. The two curves are separate entries; nothing in the ABI combines them into a strain-life model.
mm-s5-title = 5. Fracture: stress intensity and toughness
mm-s5-p1 = Linear elastic fracture mechanics turns a crack into a stress intensity: ki_center_crack computes K_I = σ sqrt(π a) for a centre crack of half-length a in an infinite plate, and ki_edge_crack computes K_I = 1.12 σ sqrt(π a) for an edge crack of length a. Units are Pa m^0.5, so a handbook value of 50 MPa m^0.5 is 50e6.
mm-s5-p2 = fracture_check returns K_I / K_IC: below 1 the crack is stable, at or above 1 it propagates. critical_crack_length inverts the centre-crack equation, a_c = K_IC^2 / (π σ^2), and rejects a zero stress; it has no geometry factor, so for an edge crack the same toughness arrives at a_c / 1.12^2, about 80 percent of the returned value.
mm-s5-p3 = Both entries assume small-scale yielding and a straight crack in a plate; they are not a substitute for a finite-element J integral. What they give a host is a cheap screening number per load block, which is exactly what a damage loop needs.
mm-s6-title = 6. Worked example: a bracket under a cyclic load
mm-s6-p1 = The bracket is a 0.40 m cantilever arm with a 20 mm by 60 mm rectangular section, so I = 0.02 times 0.06 cubed over 12 = 3.6e-7 m^4 and c = 0.03 m. The steel is E = 200 GPa, Poisson 0.3, yield 600 MPa, ultimate 800 MPa, K_IC = 50 MPa m^0.5, Basquin σ_f' = 1200 MPa and b = -0.09.
mm-s6-p2 = The load is a machine-driven force at the free end, in two blocks: 0 to 12 kN for 2 000 000 cycles, then 0 to 10 kN for 8 000 000 cycles. Each block is split into mean and alternating parts, turned into a root bending moment M = P L and then into stress by the bending entry, so the loop is statics plus the entries above.
mm-s6-p3 = One run prints:
mm-s6-p4 = Block one reaches a 400 MPa peak, a utilisation of 0.667 (safety 1.5) and a Goodman-corrected amplitude of 266.7 MPa, which Basquin turns into 9.055e6 cycles. The same 200 MPa amplitude with no mean stress would last 2.214e8 cycles, so the 200 MPa mean costs a factor of 24 in life.
mm-s6-p5 = Block two reaches a 333.3 MPa peak and 1.252e8 cycles. Miner sums the two fractions, 0.2209 + 0.0639 = 0.2848, so the bracket has used 28.5 percent of its conventional life. The edge crack at the root is 2 mm long: K_I is 35.51 MPa m^0.5, 0.71 of K_IC, and the critical length is 4.97 mm by the centre-crack entry, 3.96 mm once the 1.12 edge factor is applied.
mm-s6-ul1 = The entries never warn about yielding: the elastic formulas return a number far above σ_y just as happily. Check the yield ratio before trusting a fatigue life, because Basquin extrapolated from a plastic peak is not a life prediction.
mm-s6-ul2 = Damage is path-independent by construction. Miner's rule cannot see that a tensile overload after a compressive one is worse than the reverse; it is a linear bookkeeping rule, and 0.285 is an estimate of consumed life, not a measured probability of failure.
mm-s6-ul3 = The crack numbers use the same peak stress as the yield check, which is the conservative choice: a fatigue crack grows with the stress range, but the final fracture check is sized by the highest load in the spectrum.
mm-s6-ul4 = Nothing in the family is stateful, so the call order is free; a host can compute the whole spectrum in one pass and hand Miner a single array, or recompute one block after a load change without touching engine state.
mm-s6-ul5 = A false answer is not a small number: it means the input left the domain, so branch on the boolean and read abiLastErrorCode instead of using the previous value in the out slot.
nav-tutorial-joints = Joints and articulations
nav-tutorial-fluid = Fluids and particles
nav-tutorial-material = Materials and fatigue
nav-tutorial-maneuver = Orbital maneuvers

mn-tag = // tutorial · maneuver
mn-title = Orbital maneuvers: LEO to GEO
mn-desc = A complete Hohmann walkthrough on mps-cosmos: build the two-body world, size the transfer with the formula entries, fire both impulses through the arena, and read the new orbit back from the state entries.
mn-s1-title = 1. The orbit setup
mn-intro = This chapter flies one satellite from a 7 000 km circular orbit to GEO and keeps every number traceable: Earth's point-mass field drives the motion, the satellite starts at the circular speed, and the analytic budget is checked against the engine's own transfer entries before any impulse is fired.
mn-s1-p2 = The world is a two-body problem by construction: cosmos_world_set_central_body names Earth (id 3) for the diagnostics, and cosmos_world_add_celestial with spherical-harmonic degree 0 registers the field the integrator reads. Degree 0 is a point mass; degree 2 and above add J2, and the osculating elements then oscillate around the analytic budget.
mn-s1-p3 = The initial state is the circular state: at 7.0e6 m the circular speed is sqrt(3.986004415e14 / 7.0e6) = 7 546.05 m/s, so the satellite starts with zero radial velocity. The step is 1 s on Yoshida4, the hard step cap is 10 s, and the four snippets on this page concatenate into one C program that ends by destroying the world.
mn-s2-title = 2. The analytic transfer budget
mn-s2-p1 = A Hohmann transfer is two tangential impulses on an ellipse whose periapsis is the parking radius r1 and whose apoapsis is the target radius r2. The transfer semi-major axis is a_t = (r1 + r2) / 2, and vis-viva gives the two end speeds v_p = sqrt(mu (2/r1 - 1/a_t)) and v_a = sqrt(mu (2/r2 - 1/a_t)). The departure impulse is v_p - sqrt(mu/r1) and the arrival impulse is sqrt(mu/r2) - v_a.
mn-s2-p2 = With r1 = 7.0e6 m, r2 = 4.2164e7 m and mu = 3.986004415e14 m^3/s^2 the numbers are: circular speeds 7 546.05 and 3 074.67 m/s, transfer speeds 9 882.85 and 1 640.73 m/s, departure 2 336.80 m/s, circularisation 1 433.93 m/s, total 3 770.73 m/s, and transfer time pi sqrt(a_t^3 / mu) = 19 178.15 s, which is 5.327 h. The transfer eccentricity is (r2 - r1) / (r2 + r1) = 0.71524. Every one of these is analytic, not measured.
mn-s2-p3 = The published C exits are space_hohmann_transfer, which fills delta_v1, delta_v2, total_delta_v and transfer_time in a HohmannTransfer, and cosmos_hohmann_departure_velocity, which applies delta_v1 along the current velocity and returns the post-burn velocity without touching a body. Both must reproduce the numbers above; a disagreement means the wrong mu or the wrong radii, not a tuning problem. The transfer formula lives in rigid_body.h; the cosmos wrapper adds only the velocity direction.
mn-s2-p4 = The budget is velocity, not propellant. At 320 s specific impulse the mass ratio for 3 770.73 m/s is exp(3 770.73 / (320 * 9.80665)) = 3.3254, so a 5 000 kg satellite arrives at 1 503.6 kg. The dry mass must stay below that, and 1 000 kg leaves a 503.6 kg reserve. The rocket equation is the formula-layer exit space_tsiolkovsky_delta_v, and the finite-burn step that consumes mass is cosmos_rocket_burn_step.
mn-s3-title = 3. The burn loop
mn-s3-p1 = Both burns are impulses of mass times delta-v, written into the shared arena as CommandType 4, ApplyImpulse. The arena body column is an arena index, not the packed body handle; this world has exactly one dynamic body, so its index is 0. The handshake is mandatory: flags bits 16..32 must declare command-protocol version 3, and a missing declaration rejects every command in the ring.
mn-s3-p2 = The departure impulse is 5 000 times 2 336.7958 = 11 683 979 N s, applied along the velocity. The coast then waits for the radial velocity to change sign: at periapsis r dot v is zero, it turns positive on the way out and negative after apoapsis, so the loop records that it climbed and stops at the first non-positive r dot. That is about 9 589 steps of 1 s, and the rejected-commands counter must still read zero after the first step.
mn-s3-p3 = The circularisation impulse is computed from the radius actually reached, not from the textbook 4.2164e7 m: read r, compute sqrt(mu/r), subtract the current speed, and apply mass times that difference along the velocity. That one choice removes the largest error source, because the discrete apoapsis detection can land up to one full step late.
mn-s3-note = The arena impulse is instantaneous and massless: it spends no propellant. For a real finite burn use cosmos_apply_body_burn, which runs the rocket-burn step, writes the new mass and the new velocity, and spreads the impulse over dt; the budget above is then a lower bound rather than a plan you can hit exactly.
mn-s4-title = 4. Reading the orbit back
mn-s4-p1 = One body is one call: cosmos_body_translation_out and cosmos_body_linvel_out fill a Vec3 each. Many bodies are one call too: cosmos_world_dynamic_body_snapshot writes 7 f64 per body, position and quaternion i j k w, and returns the number it wrote. The snapshot carries no velocity, so a state vector still needs the linear-velocity entry.
mn-s4-p2 = In a rigid_body.h translation unit the formula entry space_state_to_elements turns that state plus mu into semi-major axis, eccentricity and inclination; the flight program here also includes cosmos.h, and the two headers both typedef struct Bool so they cannot share a unit, which is why it computes the same elements inline from vis-viva and the eccentricity vector.
mn-s4-p3 = Read the elements, not the radius alone: one radius cannot tell a circular orbit from a transfer orbit crossing that radius. Eccentricity is the check that the second burn actually circularised. If the arena rejected-commands counter is non-zero, fix the protocol declaration before believing any element.
mn-s5-title = 5. Plane change and Lambert variants
mn-s5-p1 = A plane change of di at speed v costs 2 v sin(di/2). The same 28.5 degrees costs 3 714.97 m/s at the 7 546.05 m/s parking speed but only 1 513.68 m/s at the 3 074.67 m/s synchronous speed; that ratio is why a plane change belongs as high as possible.
mn-s5-p2 = Folding the plane change into the apogee circularisation is cheaper still: the law of cosines gives sqrt(v_a^2 + v_c^2 - 2 v_a v_c cos di) = 1 810.75 m/s, so the whole mission is 2 336.80 + 1 810.75 = 4 147.55 m/s instead of 2 336.80 + 1 433.93 + 1 513.68 = 5 284.41 m/s, a saving of 1 136.86 m/s.
mn-s5-p3 = Both closed forms are formula-layer entries: plane_change_delta_v evaluates the first, and combined_maneuver_delta_v evaluates the second, returning the departure delta-v, the combined apogee delta-v and their sum. Neither has a C or JVM exit, so a C host either calls the formula layer from Rust or evaluates the two expressions itself.
mn-s5-p4 = The Lambert solver is the other way to transfer: give it two positions, a fixed time of flight, mu and a prograde flag, and lambert_universal_variable returns the departure and arrival velocities. It has no C or JVM exit either; the only C entry in that family is space_lambert_time_elliptic, which answers the elliptic time of flight. The quarter-circle in the snippet is the solver's own test case: unit radius, unit mu, dt = pi/2, and it returns the unit circular velocity at each end.
mn-s6-title = 6. Pitfalls
mn-s6-li-1 = An impulse is N s, not m/s: the same 1 000 N s buys 0.2 m/s on a 5 000 kg satellite and 1 m/s on a 1 000 kg one, so recompute the impulse after every mass change.
mn-s6-li-2 = The arena targets an arena index, not a handle. With one dynamic body the index is 0; with more, map the packed handle through the handle map before writing the command.
mn-s6-li-3 = Command protocol version 3 is a declaration, not a default. Without the flags handshake every impulse is rejected, the rejected counter rises, and the orbit silently stays where it was.
mn-s6-li-4 = The transfer time is half an ellipse period, not a full one. 19 178.15 s is periapsis to apoapsis; adding a full period waits another 19 178.15 s and catches the satellite on the way back down.
mn-s6-li-5 = Degree 0 is the model the budget assumes. Degree 2 and above add J2, a conservative term that leaves the energy roughly constant but makes the osculating elements oscillate, so compare the transfer with the same field you configured.
mn-s6-li-6 = An instantaneous impulse spends no propellant, so the arena path needs the rocket equation beside it. cosmos_apply_body_burn is the finite-burn path: it writes mass and velocity and is the honest choice when the burn time is not negligible against the orbit period.
mn-s6-li-7 = A plane change is cheapest at the slowest point. Doing 28.5 degrees at LEO costs 3 714.97 m/s, at GEO 1 513.68 m/s, and folded into the apogee burn 1 810.75 m/s together with the circularisation.

cl-tag = // tutorial · cloth
cl-title = Cloth: a particle grid and a flag in the wind
cl-desc = Build a sheet from particles and distance constraints, pin two corners, add bending, self-collision and wind, read the state back, and finish with a flag scene you can run as-is.
cl-intro = A cloth is a soft body with a special shape: a two-dimensional particle grid whose neighbours are joined by distance constraints, with pinned particles anchoring it to the world while wind and gravity act on the rest. This page builds that grid from scratch, chooses the solver, adds bending and self-collision, and ends with a complete scene.
cl-s1-title = 1 · Particles and edges
cl-s1-p1 = The cloth is a regular grid: cols times rows particles, indexed row-major as row times cols plus col, with each particle joined to its right and lower neighbour by one distance constraint. An edge takes its rest length from the distance between its particles at the moment it is added, so lay the grid out flat before adding edges.
cl-s1-p2 = Pinning is a property of the particle, not an extra joint: pass pinned as 1 for the two top corners and they become infinitely heavy. A pinned particle ignores its mass argument, which is neither validated nor used; a free particle must receive a finite mass greater than zero.
cl-s1-p3 = These edges are XPBD distance constraints, so switch the body to mode 1 before adding them. Every add stores compliance on that single edge; 0 means rigid.
cl-s1-p4 = Failure is reported by the return value: a particle or soft body returns -1 and a boolean entry returns false, with the reason in abiLastErrorCode.
cl-s2-title = 2 · The solver and the single step
cl-s2-p1 = A new soft body starts on MassSpring and distance constraints belong to the XPBD path: set mode 1 with softBodyConfigureSolver before adding edges. The mode is part of the body state; the work itself is done by the one upstream XPBD solve that runs inside every world step.
cl-s2-th1 = Choice
cl-s2-th2 = What it means
cl-s2-r1c1 = MassSpring, mode 0
cl-s2-r1c2 = The mode a new body starts on. Add Hookean springs with softBodyAddSpring, parameterised by stiffness and damping; like distance constraints, they enter the same solve as edges.
cl-s2-r2c1 = XPBD, mode 1
cl-s2-r2c2 = Add distance constraints with a per-edge compliance through softBodyAddDistanceConstraint. iterations must be greater than zero and compliance must be finite and zero or more.
cl-s2-r3c1 = Stiff cloth
cl-s2-r3c2 = Choose XPBD and set compliance to 0. A position projection stays stable at a stiffness where a very large spring constant would need a much smaller time step.
cl-s2-r4c1 = Stepping
cl-s2-r4c2 = There is one solve per step, run by worldStep for every soft body in the world. softBodyStepMassSpring and softBodyStepImplicit are reserved entries and report error code 5.
cl-s2-p2 = That is why a soft body has no per-body step function: the solve needs the whole world, so the reserved entries refuse instead of advancing one body behind the host's back.
cl-s3-title = 3 · Compliance, bending and damping
cl-s3-p1 = Compliance is the softness of one edge: 0 makes the projection hard and larger values allow more stretch. It is stored per constraint and the current backend turns it into edge softness, so stiffness does not require a huge spring constant or a tiny time step.
cl-s3-p2 = Bending is not a separate element. Add a distance constraint across a fold, for example both diagonals of every grid cell, and the same solve resists folding. softBodyAddBending is the convenience form and adds the edge with compliance 0; for a softer crease, retune it later or add the diagonal as a distance constraint with a non-zero compliance.
cl-s3-p3 = The setters address a constraint by insertion index; the add calls return a boolean, not an index. Structural edges are added first, so their number — rows times (cols minus 1) plus cols times (rows minus 1) — is the index of the first bending edge.
cl-s3-p4 = Damping multiplies every free particle velocity by 1 minus d each step, with d in the range from 0 up to but not including 1. Substeps are extra projection passes on top of the base solve, not a subdivision of dt; the engine accepts at most 4 and rejects 0.
cl-s4-title = 4 · Wind and self-collision
cl-s4-p1 = Wind is a constant acceleration on every free particle, in metres per second squared, plus a linear drag: minus mass times drag times velocity, with drag in reciprocal seconds. Pinned particles are not affected at all.
cl-s4-p2 = Self-collision treats each free particle as a sphere: any two particles closer than twice the radius are pushed apart, except a pair already joined by a distance constraint. The broad phase uses a spatial hash, so it does not compare every pair.
cl-s4-p3 = Size the radius from the spacing. In this grid the adjacent and diagonal particles already carry edges, so 0.1 metres with 0.25 metre spacing reacts only when the sheet folds within 0.2 metres; a diameter larger than the closest unlinked pair pushes a flat sheet apart on its own.
cl-s5-title = 5 · Reading the state back
cl-s5-p1 = Read the particles with one bulk call: positions are world-space and the other channel is inverse mass, where zero marks a pinned particle. The return value is the total particle count, not the number written, so size the buffers from the total.
cl-s5-p2 = Call once with null outputs and capacity 0 to learn the total, then allocate. A position is 24 bytes, three doubles, and an inverse mass is 8 bytes.
cl-s5-p3 = The remaining reads are optional: softBodyReadTriangles and softBodyReadNormals give a shell's faces and normals, softBodyReadStress gives per-edge strain, and softBodyGetParticle reads one particle alone. They are pure reads and change no state.
cl-s6-title = 6 · The complete scene: a flag in the wind
cl-s6-p1 = The program below is the whole scene: a twelve by ten flag pinned at its two top corners, XPBD structural edges and diagonal bending edges, self-collision, wind, four seconds of stepping, and a final read-back of the anchor and the free corner.
cl-s6-p2 = It uses the MPSNative declarations from the recipes page and loads the shared library from the first argument.
cl-s6-p3 = To turn it into a flag on a pole, pin every particle of the first column instead: pass pinned as 1 whenever col is 0, and leave the rest of the build unchanged.
jl-tag = // tutorial · soft bodies
jl-title = Jelly, balloon and the XPBD switch
jl-desc = A tetrahedral jelly cube and a pressure-inflated balloon: rest volume and the constraint that keeps it, anisotropy, glue between two bodies, and the one solver switch that makes them deform.
jl-intro = This chapter follows the soft-body entries of the C ABI and their Java names in the order a jelly and a balloon are built: the tetrahedral mesh, the volume it holds, the pressure that inflates a closed shell, the direction-dependent stiffness, the glue between two bodies, and finally the solver switch that decides whether distance and tetra constraints are solved at all. Every C name is the generated header's and every Java name is a published method of MPSNative.
jl-s1-title = 1. A tetrahedral mesh in one call
jl-s1-p1 = softBodyBuildTetraMesh takes the particle positions, the tetrahedra as flat groups of four indices, one mass per particle, one compliance and an iteration count, and returns the body id, a dense index that starts at 0; -1 means the call was refused. It creates every particle as dynamic, caches the signed rest volume of every tetrahedron, adds the six edges of every tetrahedron as XPBD distance constraints with shared edges de-duplicated, and switches the body to XPBD. The snippets below use the world and the confined arena of the recipe chapter.
jl-s1-p2 = Four indices are not yet a tetrahedron: they must name four distinct, non-coplanar points, because the rest volume is the signed volume of those four positions at call time and a flat one caches zero, leaving the volume constraint nothing to preserve. The usual way to fill a box is the Kuhn split, six tetrahedra per cell, all of them sharing the cell's 0-7 diagonal; a lattice of n particles per axis has n cubed particles, n minus one cubed cells and six times that many tetrahedra.
jl-s1-p3 = Two caps are checked before the first read: at most 1000000 particles and at most 4000000 tetrahedron indices. A count above either cap answers ERR_CAPACITY, which is code 4; an empty count, a non-positive or non-finite mass, a negative or non-finite compliance, a zero iteration count or a repeated index inside one tetrahedron answers ERR_INVALID_ARGUMENT, which is code 2. The call adds no triangles, so the result has volume and no skin, which is what makes it a jelly rather than a balloon.
jl-s2-title = 2. Rest volume and the constraint that keeps it
jl-s2-p1 = softBodyAddTetrahedron is the incremental twin of the bulk build: it appends one tetrahedron to a body that already exists and caches the signed volume of its four current positions. It is the call to use when the mesh is assembled from pieces, or when the body is built particle by particle, and it adds no edges, so the caller owns the distance constraints.
jl-s2-p2 = softBodySetVolumeConservation gives the volume constraint its own compliance, solved as the compliance divided by the square of dt and therefore independent of the distance solver. Compliance 0 is hard and incompressible: the edges stay soft and the blob still keeps the volume it was built with. Clearing it hands the tetrahedra back to the solver's global compliance, and pressure is orthogonal to both, because pressure is an outward force and this is a constraint.
jl-s2-p3 = softBodyTotalVolume is the read side: over every tetrahedron it sums the absolute current volume divided by the absolute rest volume, so a body at rest reports its tetrahedron count and a squashed one reports less. softBodyReadTetrahedra returns that count and can copy the index groups out for a renderer. The body returns to the shape it was built in, so build it in the shape it should keep.
jl-s3-title = 3. Pressure on a closed shell
jl-s3-p1 = The balloon is built the other way round. softBodyCreate makes an empty body, softBodyAddParticle adds the seven points of an octahedron, and softBodyAddTriangle adds its eight faces as the skin; each triangle call also registers its three edges as distance constraints, so the skin is structural on its own.
jl-s3-p2 = Distance constraints and tetrahedra are XPBD work, so softBodyConfigureSolver comes before them: mode 1, an iteration count greater than 0 and a finite compliance of at least 0. A body straight out of softBodyCreate is in the MassSpring model, and mode 0 is that model, not a variation of XPBD.
jl-s3-p3 = softBodySetPressure is the air inside. Every step it pushes every free particle outward along the face normals with a force of pressure times area, so the value is force per area; anything above 0 enables it, 0 or less disables it, and softBodyClearPressure removes it. The skin must be closed for this to read as a balloon: a closed manifold encloses a volume and inflates evenly, an open sheet bulges along its one face normal, and a tetrahedral mesh with no triangles has no surface collider at all.
jl-s4-title = 4. Directional stiffness and glue between two bodies
jl-s4-p1 = softBodySetAnisotropy makes stiffness depend on direction: with enabled non-zero and three finite, non-negative axes, the effective compliance of every edge becomes the base compliance divided by x times nx squared plus y times ny squared plus z times nz squared, where n is the unit edge direction. An axis above 1 makes edges along it stiffer, so axes of 4, 1 and 1 give a jelly that folds sideways and resists along x. Enabled 0 or three zeros returns to the isotropic body, and a negative or non-finite component is refused.
jl-s4-p2 = softBodySetCohesion is glue between bodies and not inside one: free particles of two different bodies that both enabled it are pulled to the contact distance radius once they come within that radius. A pair pulled past break_distance tears and stops attracting, an infinite break_distance is allowed and means permanent glue, and a break_distance not greater than radius is refused, as are a non-positive radius and a negative stiffness.
jl-s4-p3 = Glue is cleared from either side: softBodyClearCohesion on one body is enough, because a bond needs both sides enabled. Damping is a different knob and moves no stiffness and no rest length: softBodySetDamping multiplies every free particle's velocity by 1 minus d each step, so a value in the open interval from 0 to 1 settles the jiggle and 0 leaves it ringing.
jl-s5-title = 5. The XPBD switch, against a cloth sheet
jl-s5-p1 = One body carries one solver. softBodyConfigureSolver with mode 0 selects the Hookean spring model integrated by semi-implicit Euler and mode 1 selects XPBD with an iteration count and a compliance, and only mode 1 solves distance and tetra constraints. The bulk builders switch to XPBD for you; softBodyCreate does not, and the switch can be called again at any time.
jl-s5-p2 = The solve belongs to the world. worldStep advances every soft body in it, and the per-body entries softBodyStepMassSpring and softBodyStepImplicit are published for ABI stability but reserved: they validate their arguments and then report ERR_UNSUPPORTED, which is code 5, instead of moving the body. A frame is one worldStep, whatever the body count.
jl-s5-p3 = Cloth is the same family with a flat topology. softClothCreate builds a rectangular grid in the plane spanned by two axes and fills it with three spring families, structural, shear and bend, from one stiffness and one damping; it has no tetrahedra and encloses no volume, so pressure and volume conservation have nothing to act on. The table is the same ABI seen from both sides.
jl-s5-t-h1 = Volumetric body, this chapter
jl-s5-t-h2 = Cloth sheet, softClothCreate
jl-s5-t-r1c1 = Particles, edges and tetrahedra; every cell caches a rest volume.
jl-s5-t-r1c2 = A rectangular grid of particles and springs; there are no cells.
jl-s5-t-r2c1 = Encloses a volume, so volume conservation and pressure both apply.
jl-s5-t-r2c2 = An open surface with no enclosed volume, so neither one applies.
jl-s5-t-r3c1 = A closed triangle shell gives it a surface collider; a tetrahedral mesh alone has none.
jl-s5-t-r3c2 = The sheet is the surface, with a border that a pin mode can fix in place.
jl-s5-t-r4c1 = softBodyBuildTetraMesh, or softBodyCreate with particles, triangles and tetrahedra.
jl-s5-t-r4c2 = softClothCreate in one call, then the softBody entries for wind, tearing and read-back.
jl-s6-title = 6. The complete scene
jl-s6-p1 = The program below assembles the whole thing: a fixed half-space floor, the jelly cube dropped just above it with proxy collision enabled, the balloon above the cube, glue on both bodies, and a 240-step loop at 60 Hz. Every id is checked at the call that produced it, so a refused entry stops the program next to its own name instead of showing up later as a silent zero.
jl-s6-p2 = The two totals after the loop are the same measurement the sections above described: the jelly reports its tetrahedron count while it holds its volume and less while it is squashed, and the balloon reports more than its count while the pressure stretches the skin. What the loop does not do is call a per-body step, because there is none to call.
jl-s6-p3 = This is also where the entries stop being separate. The mesh fixes the rest volume, the volume constraint defends it, the pressure inflates the closed shell, the axes make the stiffness directional, the glue holds two bodies together, and the solver switch decides that all of it is solved at all.
mo-tag = // tutorial · Earth-Moon transfer
mo-title = Earth to Moon: a patched-conic transfer
mo-desc = A complete Earth-Moon transfer on mps-cosmos: Earth's field as a point source, the Moon inserted as a moving gravity source, a trans-lunar injection sized from the Hohmann budget, a four-day coast, and the closest approach read back from the state and snapshot entries and compared with the formula layer.
mo-intro = This chapter flies one probe from a 622 km low Earth orbit to the Moon and keeps every number attributable: three formula entries size the transfer before the world exists, one arena command performs the injection, the coast ends where the range rate to the Moon changes sign, and the readback decides between a flyby and a capture. The last section is the complete program.
mo-s1-title = 1. The analytic budget
mo-s1-p1 = The budget is three formula entries, called here from Rust because that is the crate they live in: hohmann_transfer twice, once to the Moon's semi-major axis and once to the aim radius 10 000 km short of it, kepler_period for the lunar period, and hill_sphere_radius for the region the Moon dominates. The two Hohmann solutions differ only in their target radius: the first is the published budget, the second is what the program flies, and the aim radius gives the probe an impact parameter instead of a lunar impact.
mo-s1-p2 = With r1 = 7.0e6 m, r2 = 3.844e8 m, mu = 3.986004415e14 m^3/s^2 and e = 0.0549 the numbers are: circular speed 7 546.05 m/s, nominal injection 3 029.82 m/s, flown injection 3 027.29 m/s, arrival speed at the aim radius 197.69 m/s, transfer time 414 387.9 s = 4.796 d, lunar period 2 371 843.6 s = 27.452 d, departure phase 117.104 deg, arrival speed relative to the Moon 820.62 m/s and Hill radius 5.8146e7 m. Every one of these is analytic.
mo-s1-p3 = The encounter is a two-body prediction built on those numbers: with impact parameter b = 1.0e7 m and v_inf = 820.62 m/s the lunar hyperbola has eccentricity sqrt(1 + (b v_inf^2 / mu_moon)^2) = 1.69899, semi-major axis minus mu_moon / v_inf^2 = -7.28052e6 m, periapsis 5 089 km from the Moon's centre (3 352 km altitude), periapsis speed 1 612.52 m/s and circular speed there 981.53 m/s, so a capture burn of 630.99 m/s. These are analytic predictions, not measurements.
mo-s1-p4 = The field the integrator reads is not exactly mu / r^2: below two Earth radii the Earth entry uses its ellipsoid form, and in the 10R to 100R shell the table's zonal terms are added whatever degree was asked for, so the flown arc differs from the two-body ellipse. The difference at the Moon's distance is far below the 10 000 km aim point, and the readback measures what is left.
mo-s2-title = 2. The world: Earth's field, the Moon as a moving source
mo-s2-p1 = The C host cannot include both published headers: rigid_body.h and cosmos.h each define struct Bool and only struct Vec3 carries an include guard, so the program below includes cosmos.h alone. The formula layer is still reachable through three cosmos wrappers: cosmos_hohmann_departure_velocity runs hohmann_transfer and applies delta_v1 along the velocity it is given, cosmos_mean_motion returns n = sqrt(gm / a^3) (the Kepler law that kepler_period inverts into a period), and cosmos_hill_radius_for calls hill_sphere_radius. The first block is those three calls, and every number in it must equal the Rust block above.
mo-s2-p2 = Those lines print the same budget the Rust block printed: circular speed 7 546.05 m/s, flown injection 3 027.29 m/s, the returned transfer velocity 10 573.35 m/s along +y, half a transfer period 414 387.9 s, and the departure phase 117.104 deg. The velocity vector is stored as returned and written into the command ring unchanged, so the arithmetic and the physics cannot disagree.
mo-s2-p3 = The stage is four calls: set_central_body names Earth for the diagnostics and for the Hill radius, add_celestial with degree 0 registers its field, and two inserts place the probe and the Moon. The probe goes in first because the command ring addresses bodies by arena index, which is insertion order. The Moon goes in through insert_body_as_gravity_source, not add_moon: add_moon registers MOONS[0] as a celestial source anchored at the world origin, and no cosmos entry moves a celestial source, so the probe would feel the Moon's GM at the centre of the Earth.
mo-s2-p4 = The Moon starts at 117.104 deg, 3.844e8 m from Earth, moving at the circular speed sqrt(3.986004415e14 / 3.844e8) = 1 018.30 m/s; Earth is a fixed pivot here, so this is the Earth-only speed and not the familiar barycentric 1.022 km/s. cosmos_hill_radius_for returns 5.8146e7 m for that body, the number the Rust block got from hill_sphere_radius, because both divide the central GM by G and take the body's own mass.
mo-s2-note = Degree 0 asks for no spherical-harmonic expansion, but the entry's 10R to 100R shell still adds the table's J2 to J6 zonals: at 60 Earth radii the J2 term is 1.5 J2 (R / r)^2 = 4.5e-7 of the monopole, far below anything the readback can see.
mo-s3-title = 3. Trans-lunar injection
mo-s3-p1 = The injection is one command in the shared arena: create the arena, declare command protocol 3 in flags bits 16..32, then write CommandType 2 SetVelocity with the absolute velocity. When the drain runs the probe is still at 7.0e6 m with its insertion velocity, so the vector the formula layer returned is the whole burn and no direction has to be guessed. Without the handshake every command is rejected, the counter rises, and the probe coasts away at the low Earth orbit speed.
mo-s3-p2 = The vector written into the ring is 10 573.35 m/s along +y, which is the 7 546.05 m/s circular speed plus the 3 027.29 m/s delta_v1, and the rejected-command counter must still read 0 after that step. Tsiolkovsky at 320 s: the mass ratio is exp(3 027.29 / (320 * 9.80665)) = 2.6240, so 1 000 kg enters the transfer with 381.1 kg, and the same equation is published as space_tsiolkovsky_delta_v. Both numbers are analytic.
mo-s3-p3 = SetVelocity is exact here only because the departure point is known. A burn at an arbitrary point of the orbit is CommandType 4 ApplyImpulse, with the impulse in N s equal to mass times delta-v along the velocity, which is why the maneuver chapter uses that form.
mo-s4-title = 4. The coast to the lunar periapsis
mo-s4-p1 = The coast needs one geometric test rather than a timer: step, read both states, form the relative position and velocity, and stop at the first step inside the Moon's Hill sphere where the range rate r_rel dot v_rel turns from negative to positive. That is the periapsis of the lunar encounter, and it does not depend on the phase angle being perfect.
mo-s4-p2 = The analytic flight time is 41 439 steps of 10 s, and each step costs four ABI reads: the position and velocity of both bodies. A 10 s step carries the probe 16 km at the periapsis speed of 1 612.52 m/s, so the reported closest approach is good to a few tens of kilometres. A step larger than 10 s would be skipped with -4, which is why the step is exactly the cap.
mo-s4-p3 = If the loop exhausts its 60 000 steps the program says so instead of printing a capture budget for an encounter that never happened. The Hill sphere gate matters: a range-rate sign change outside that sphere says nothing about the Moon, because there the Moon is still one distant source among the probe's geocentric arc.
mo-s5-title = 5. State and snapshot: flyby or capture
mo-s5-p1 = Two readback paths are shown together so they can be checked against each other: cosmos_body_translation_out and cosmos_body_linvel_out for one body, and cosmos_world_dynamic_body_snapshot for all of them in one call. The probe's row is found by matching the packed handle, never by assuming insertion order, because removing a body makes the next insert reuse its slot.
mo-s5-p2 = The snapshot writes 7 f64 per dynamic body, position x y z followed by the quaternion i j k w, and handles[i] is the same packed handle that insert_body returned, so the match is exact. The matched row and the state entries must agree; if they do not, the row lookup is wrong, not the physics.
mo-s5-p3 = Capture is the same vis-viva the plan used, applied at the measured periapsis: the circular speed there is sqrt(mu_moon / r_min), and a = 1 / (2 / r_min - v_rel^2 / mu_moon) says whether the arrival is bound or hyperbolic. The burn to circularise is v_rel - sqrt(mu_moon / r_min); the two-body prediction was 1 612.52 - 981.53 = 630.99 m/s at 5 089 km, and the printed numbers replace the prediction with the measured ones.
mo-s5-p4 = Do not read the budget's delta_v2 as the capture burn: 825.71 m/s circularises at the Moon's distance around Earth, which no spacecraft does. It is still useful, because for the nominal Hohmann it also equals the arrival speed relative to the Moon, and that is the v_inf the lunar hyperbola starts from.
mo-s6-title = 6. The complete transfer
mo-s6-p1 = The complete program is the five fragments in order, with the includes and the constants at the top: budget, world, injection, coast, readback. It includes cosmos.h only, so the formula layer needs no second header; it destroys the world on the success path and returns 1 at the first check that fails.
mo-s6-p2 = Two experiments are worth running: move AIM to 2.0e7 m and watch the periapsis rise while the capture burn falls, or keep AIM and shift the departure phase by 90 deg, which puts the Moon a quarter orbit away from the arrival point and makes the loop report no periapsis. The budget is analytic and stays put; only the measured numbers move.
sc-tag = // tutorial · scene
sc-title = Baking a static scene
sc-desc = Turn hundreds of static boxes and ramps into one merged compound with the batch API, then query it with a ray and step one dynamic body over it.
sc-intro = A baked scene is one array of ColliderRequest records plus one call: the batch groups them by a material key, merges the parentless ones into a compound, and inserts the whole scene with a single ColliderSet insert, so the broad phase later sees one entry instead of hundreds.
sc-s1-title = A scene is one request array
sc-s1-lead = Each static box or ramp is one request: a shape descriptor, a pose, and the material fields that decide which requests may share a compound.
sc-s1-note = world_merge_static_shapes takes the same arguments as world_batch_add_colliders, but rejects the whole array with ERR_INVALID_ARGUMENT if any request has a non-zero body_parent.
sc-s2-title = The merge key decides the collider count
sc-s2-lead = Requests are grouped by a key built from twelve fields; each static group becomes one compound with one handle, so the handle count is the number of distinct keys, not the number of boxes.
sc-col-field = Key field
sc-col-effect = Why it splits a scene
sc-row-mat = friction, restitution, density, erosion margin
sc-row-mat-why = A compound carries one material, so a 0.9 friction part and a 0.6 one end up in two colliders.
sc-row-groups = collision groups, solver groups
sc-row-groups-why = Both mask pairs are in the key, so two parts with different masks never share a compound even when they look identical.
sc-row-events = active events, active hooks
sc-row-events-why = Events belong to the compound, so one part cannot report contacts while its neighbours stay silent.
sc-row-sensor = sensor flag
sc-row-sensor-why = A sensor part splits away from the solid parts of the same material.
sc-row-parent = body parent
sc-row-parent-why = Any non-zero parent leaves merging and yields one handle per request, and merge_static_shapes rejects such an array outright.
sc-s2-pose = Shape and pose are not in the key: a floor tile and a tilted ramp with the same material land in one compound, each keeping its own pose inside it.
sc-s2-groups = Collision groups are a memberships mask and a filter mask, and the ABI builds the pair with the AND test, so two colliders interact only when each one's memberships meet the other's filter.
sc-s2-solver = The solver uses the same pair test on the solver masks, so an empty solver mask stops contacts from being created at all, not just their impulses.
sc-s2-events = active_events is a key field, so a whole compound either reports events or stays silent; the batch has no threshold field, so set the threshold on each returned handle after insertion.
sc-s3-title = Presets fill the gaps, erosion changes the shape
sc-s3-lead = A preset supplies what a request leaves at zero: friction, restitution, density and erosion margin are each replaced when the request value is zero or less.
sc-col-preset = Preset
sc-col-friction = Friction
sc-col-rest = Restitution
sc-col-erosion = Erosion margin
sc-s3-erosion = A non-zero erosion margin rebuilds a cuboid, cylinder or cone as its round variant, so a baked floor tile is a round cuboid whose top sits one margin above the authored half height.
sc-s3-zero = A zeroed preset switches every replacement off, which is the only way a request can express a real 0.0 friction or 0.0 restitution.
sc-s3-fields = The preset also carries linear damping, angular damping, ccd substeps and solver iterations, but the merge path reads only the four fill values above, so those four never reach the colliders.
sc-s4-title = What it costs, what it keeps
sc-s4-lead = Merging is neither free nor lossless: the bill arrives at insertion time, in memory, and in what you can no longer address.
sc-limit-requests = MAX_BATCH_REQUESTS is 100000; a larger count is rejected with ERR_CAPACITY before the first request is read.
sc-limit-compound = MAX_COMPOUND_PARTS is 50000; a merge group above it sets ERR_CAPACITY and the parts past the cap are dropped, so the scene comes out shorter than the array you sent.
sc-limit-buffer = The output buffer must hold at least count handles because one request can yield one handle; the mirror test records two requests with room for one handle returning 0 with ERR_CAPACITY and leaving the collider set at size 0.
sc-limit-partial = The buffer check and the shape checks are all or nothing, but the compound cap is partial, so compare the returned count with the request count after every bake.
sc-s4-keep-title = Preserved by the merge
sc-keep-1 = Each part keeps its exact shape, round variant included, and its own pose as a local part of the compound.
sc-keep-2 = The compound carries the friction, restitution, group masks and event bits of its key, so filtering and events behave exactly as authored.
sc-keep-3 = One broad-phase entry and one bounding volume for the whole group, which is the entire point of baking.
sc-keep-4 = One handle names every part, so a ray or point query that returns it has hit the whole scene.
sc-s4-lose-title = Lost by the merge
sc-lose-1 = Per-part handles: a single tile can no longer be moved, replaced or removed on its own.
sc-lose-2 = Per-part reporting: a contact event names the compound, not the tile that was touched.
sc-lose-3 = The compound is inserted without a parent and cannot be attached to a body afterwards, and density is ignored for such shapes.
sc-lose-4 = Grouping is exact bit equality, so one stray mask bit in one request costs a whole extra collider.
sc-s5-title = The pitfall: a zeroed request collides with nothing
sc-s5-lead = A zero-initialised ColliderRequest leaves both group masks at zero, the ABI copies them verbatim, and the AND test of two empty masks never matches, so every baked part is inserted, counted and inert.
sc-s5-solver = The solver pair test fails on the same masks, so the narrow phase never even builds the contact; no error is raised and the step reports success.
sc-s5-measured = The mirror test helpers leave both masks at zero and the step test only asserts that stepping does not fail, so a bake can look right by handle count and part count while nothing ever touches.
sc-s5-fix = Set both masks on every request before the bake; the two assignments at the end of the snippet are the whole fix.
sc-s6-title = The complete bake and run
sc-s6-lead = One program: bake 400 tiles and two ramps into one compound, find it with a ray, attach the mover through the same batch, then step four seconds.
sc-s6-out = The first print is deterministic: the erosion margin adds 0.01 to the 0.5 half height, so the ray stops at y = 0.510 and the compound reports 402 parts.
vc-tag = // tutorial · volcano
vc-title = Volcanic eruption: terrain, bombs and melt
vc-desc = A complete small scene on the rigid-body surface: a heightmap terrain, a volcano source with a vent, a plume and an ejecta rate, three dynamic bodies acted on by plume drag, lava bombs and thermal exposure, and a cleanup that does not revive the bodies it melted.
vc-intro = This chapter builds one scene and runs it from the first frame to the cleanup. It uses only published entries: the C names from rigid_body.h and the JNI methods generated for them, with the same parameter order. Every constant quoted below comes from the volcano module; the scenario values are the ones this page chooses.
vc-s1-title = 1. The terrain scene
vc-s1-p1 = The scene starts with gravity at 9.81 m/s^2 downward and a heightmap collider as the ground. The builder reads data_x times data_y heights plus a scale vector; the heightfield is centred at the origin, scale x and z set its extent, and scale y multiplies every height. A collider inserted without a parent is static, so the terrain never moves.
vc-s1-p2 = This grid is five by five with a shallow crater: a 4 m rim, a 2 m ring, a 1 m inner ring and 0 m at the vent. A 200 m extent gives four cells of 50 m. Three dynamic spheres are dropped above the crater floor, each with a 0.8 m sphere collider at 2700 kg/m^3; that collider mass is the reference the melt pipeline scales later.
vc-s2-title = 2. The volcano source
vc-s2-p1 = volcano_add registers one source and writes a stable id to out_id. The vent is the base of a vertical column; the same parameters set both the plume flow and the thermal exposure sampled at any point.
vc-s2-p2 = The call validates every argument before it stores anything: the vent must be finite, plume_radius and plume_height must be finite and positive, max_updraft must be finite and non-negative, lava_temperature must be finite, and ejecta_rate must be finite and non-negative. A bad value returns ERR_INVALID_ARGUMENT, a null world returns ERR_NULL_POINTER, and a world already at its source limit returns ERR_CAPACITY.
vc-s2-t-h1 = parameter
vc-s2-t-h2 = meaning and constraint
vc-s2-t-r1c1 = vent
vc-s2-t-r1c2 = Vent position in metres; the plume axis is the vertical line through vent.x and vent.z, and a point below the vent is clamped to zero height.
vc-s2-t-r2c1 = plume_radius
vc-s2-t-r2c2 = Base column radius in metres; required positive. The column widens linearly with normalized height, so the radius at q is plume_radius times 1 plus 2 q.
vc-s2-t-r3c1 = plume_height
vc-s2-t-r3c2 = Column height H in metres; required positive. The normalized height q is h divided by H.
vc-s2-t-r4c1 = max_updraft
vc-s2-t-r4c2 = Core vertical speed at the vent in m/s; required non-negative. Zero is a real lava lake: no wind, but full thermal exposure.
vc-s2-t-r5c1 = lava_temperature
vc-s2-t-r5c2 = Ejecta source temperature in K; 0 selects the basaltic default 1473.15 K. Ambient air is 293.15 K.
vc-s2-t-r6c1 = ejecta_rate
vc-s2-t-r6c2 = Lava bombs per second inside the near-vent zone; 0 disables ejecta. Bombs reach only points within plume_radius horizontally and half the plume height above the vent.
vc-s2-p3 = The page registers 200 m, 2000 m, 60 m/s, the basaltic default and three bombs per second, which are the plume defaults except for the ejecta rate. The id is the only handle the source needs; keep it for volcano_remove.
vc-s3-title = 3. Reading the field
vc-s3-p1 = volcano_advance ticks every source by dt; call it once per frame before volcano_apply so the ejecta stream moves exactly once. Sampling is read-only: volcano_sample_flow sums the flow of every source into one Vec3, and volcano_sample_temperature reports the highest exposure across sources and never below ambient.
vc-s3-p2 = The flow is a Gaussian column. The radius is plume_radius times 1 plus 2 q, the core factor is the exponential of minus r squared over radius squared, and the updraft decays linearly to zero at q equal to 1.2. A mushroom-cap radial outflow shaped by a Gaussian around q equal to 1 has a scale of 0.4 times max_updraft. Temperature reuses the same core and the same linear decay, interpolating from lava_temperature at the vent to ambient at the top.
vc-s3-p3 = volcano_body_temperature reads the tracked temperature of one body and returns ERR_NOT_FOUND (3) until a thermal state exists. volcano_set_body_temperature writes that state directly and creates it when absent, which is the scripted pre-heating path.
vc-s4-title = 4. The melt pipeline
vc-s4-p1 = volcano_apply is the only call that changes bodies. It walks every dynamic, enabled body, samples the plume at the body origin, applies plume drag, adds lava-bomb momentum inside the near-vent zone, and then moves the body temperature towards the exposure temperature.
vc-s4-p2 = The temperature step is explicit: the new temperature is the old one plus heat_exchange_rate times the difference between exposure and body temperature times dt. Above melt_point the body loses the fraction melt_rate times the superheat divided by the melt point per second, so melt_rate is the fraction lost per second at twice the melt point. The remaining-mass scale integrates that loss and is floored at zero. The call rejects a non-finite or negative dt, a melt_point that is not finite or not positive, and a negative melt_rate or heat_exchange_rate with ERR_INVALID_ARGUMENT; dt equal to zero is accepted and does nothing.
vc-s4-p3 = Melting rescales the body's additional-mass slot: the total-mass target becomes mass_scale times the original total mass captured at first contact, and the collider part is subtracted from that target, so the attached collider mass is preserved. At mass_scale of at most 0.05 the body is fully melted: it is disabled in place and its packed handle is written to out_melted, up to the supplied capacity. Both counters report this call only; a body melted on an earlier frame is not reported again.
vc-s4-note = The original mass is captured lazily. A freshly inserted body can report zero mass until the first step refreshes its mass properties, so the reference lands on the first apply that sees a non-zero mass, and a body that never reports mass is never melted. Pass wake_up as 1 to include sleeping bodies; 0 skips them entirely.
vc-s5-title = 5. Clearing without reviving
vc-s5-p1 = volcano_remove drops one source and keeps every per-body temperature and mass scale, so a source registered again resumes where the field stopped. volcano_clear drops every source and the whole per-body thermal map.
vc-s5-p2 = Neither call re-enables a melted body. Such a body was disabled in place at no more than five percent of its original total mass; after volcano_clear its thermal entry is gone, so volcano_body_temperature returns ERR_NOT_FOUND and a new source cannot heat it, because volcano_apply still skips disabled bodies. Do not re-enable those handles: they would return with the melted mass and an ambient temperature, a body that no longer matches the scene.
vc-s5-p3 = The JNI surface mirrors the C entries one for one, with the volcano prefix intact and the rest of the name in camel case. The generated class is RapierNative in the package org.polaris2023.mps.rapier.
vc-s5-t-h1 = C entry
vc-s5-t-h2 = JNI method
vc-s5-t-r1c1 = volcano_add
vc-s5-t-r1c2 = volcanoAdd
vc-s5-t-r2c1 = volcano_remove
vc-s5-t-r2c2 = volcanoRemove
vc-s5-t-r3c1 = volcano_clear
vc-s5-t-r3c2 = volcanoClear
vc-s5-t-r4c1 = volcano_advance
vc-s5-t-r4c2 = volcanoAdvance
vc-s5-t-r5c1 = volcano_sample_flow
vc-s5-t-r5c2 = volcanoSampleFlow
vc-s5-t-r6c1 = volcano_sample_temperature
vc-s5-t-r6c2 = volcanoSampleTemperature
vc-s5-t-r7c1 = volcano_body_temperature
vc-s5-t-r7c2 = volcanoBodyTemperature
vc-s5-t-r8c1 = volcano_set_body_temperature
vc-s5-t-r8c2 = volcanoSetBodyTemperature
vc-s5-t-r9c1 = volcano_apply
vc-s5-t-r9c2 = volcanoApply
vc-s6-title = 6. The complete eruption scene
vc-s6-p1 = The program below is the whole scene in one place: terrain, three bodies, one source, ten seconds of eruption, the melt read-back and the cleanup. It links against the generated RapierNative class and takes the native library path as its first argument.
wx-tag = // tutorial · weather
wx-title = A weather sandbox: typhoon, tornado and hail at once
wx-desc = One town scene with three disaster sources live at the same time: register a typhoon, a tornado and a hail cell, step the world, and read the per-step counters and the body states they leave behind.
wx-intro = This chapter follows the disaster entries of the C header and their Java names on RapierNative. A typhoon offshore, a tornado on the plaza and a hail cell above it go into one world, and disasterAdvance, disasterApplyForces and worldStep run the frame. The two counters written per call say which bodies took wind and how many hail impulses landed, while translation and linear velocity read the bodies back. The wind profile, the hail terminal speed and the seeding come from the formulas in mps-formula, not from numbers you pick.
wx-s1-title = 1. The town scene and its three sources
wx-s1-p1 = The scene is a 400 m ground slab, 24 dynamic crates on a plaza, and three sources registered before the first step: a typhoon 30 km east, a tornado whose vertical axis runs through the plaza, and a hail disc 150 m in radius above it. disasterAddTyphoon, disasterAddTornado and disasterAddHail each return a status code and write the stable source id to the out slot; that id is what disasterRemove takes later, and disasterClear drops every source at once.
wx-s1-p2 = A zero asks for the default rather than meaning an error, but only for the three typhoon parameters that document it: inflow_fraction, height_exponent and reference_height fall back to 0.15, 0.11 and 10 m. Everything else is validated: a non-positive max_wind, radius_max_wind, core_radius, top_height, radius or hail_radius is rejected with ERR_INVALID_ARGUMENT and no id is written.
wx-s2-title = 2. The parameters and what they mean
wx-s2-p1 = The left column is the name the C header uses; the Java names differ only in case, so disasterAddTyphoon takes center, max_wind, radius_max_wind, translation, spin, inflow_fraction, height_exponent, reference_height, out_id in that order. The table is the whole set of tunables, while the shape of the field is fixed by the formulas.
wx-s2-t-h1 = Parameter
wx-s2-t-h2 = Meaning
wx-s2-t-r1c1 = max_wind
wx-s2-t-r1c2 = Typhoon and tornado: sustained wind at the reference height, in m/s. It sets the peak of the profile, not the value at the ground.
wx-s2-t-r2c1 = radius_max_wind
wx-s2-t-r2c2 = Typhoon: the radius of maximum wind Rm, in m. Inside it the tangential wind grows linearly with distance; outside it decays as Rm over r to the power 0.6.
wx-s2-t-r3c1 = spin
wx-s2-t-r3c2 = Typhoon and tornado: rotation sense. Only the sign is kept, so any nonzero finite value becomes +1 counter-clockwise or -1 clockwise; zero is rejected.
wx-s2-t-r4c1 = inflow_fraction
wx-s2-t-r4c2 = Typhoon: the share of the tangential wind pointing inward, the boundary-layer convergence. Allowed from 0 to 0.5, and 0 means the default 0.15.
wx-s2-t-r5c1 = height_exponent
wx-s2-t-r5c2 = Typhoon: the exponent of the power-law height profile. Allowed from 0 to 0.5, and 0 means the default 0.11.
wx-s2-t-r6c1 = reference_height
wx-s2-t-r6c2 = Typhoon: the height max_wind refers to, in m. A value of 0 means the default 10 m, the standard anemometer height.
wx-s2-t-r7c1 = core_radius
wx-s2-t-r7c2 = Tornado: the core radius Rc in m. The tangential wind peaks exactly on it and decays as Rc over r outside.
wx-s2-t-r8c1 = top_height
wx-s2-t-r8c2 = Tornado: funnel height above the base, in m. Below it the vortex keeps full strength; the wind fades linearly to zero at twice this height.
wx-s2-t-r9c1 = updraft_fraction
wx-s2-t-r9c2 = Tornado: peak updraft as a share of max_wind, clamped to 0 through 1. The updraft is strongest mid-funnel and inside the core.
wx-s2-t-r10c1 = radius
wx-s2-t-r10c2 = Hail: the cell's horizontal radius in m. A body is inside when its horizontal distance is at most this, whatever its height.
wx-s2-t-r11c1 = intensity
wx-s2-t-r11c2 = Hail: expected impacts per square metre of reference area per second. It must be non-negative; 0 keeps the cell registered while producing no impact.
wx-s2-t-r12c1 = hail_radius
wx-s2-t-r12c2 = Hail: the stone radius in m. With ice at 917 kg/m3 it sets the mass, and through it the impulse of every impact.
wx-s2-p2 = A 1 cm stone weighs about 3.8 g and reaches a terminal velocity of about 20 m/s against a fixed drag coefficient of 0.47, so one impact carries about 0.078 N s. These numbers follow from the formulas, not from the parameters above.
wx-s3-title = 3. Stepping, the two counters and the body state
wx-s3-p1 = The frame order is fixed: advance, then apply, then step. disasterAdvance moves both storm centres by their translation times dt and ticks the hail RNG clock; it accepts a dt of 0 and rejects a negative one. The hail cell itself never moves.
wx-s3-p2 = out_body_count counts bodies that received a nonzero wind force, once per body even when both vortices push it, and a body whose relative wind is exactly zero is not counted. out_impact_count is the number of hail impulses this one call added, summed over every body and every cell.
wx-s3-p3 = The expected count is intensity times reference area times dt, checked before any body is touched: above the 1,000,000 of MPS_MAX_HAIL_IMPACTS the whole call returns ERR_CAPACITY instead of iterating a host-sized loop. The counter itself saturates at the u32 limit rather than wrapping to a small number.
wx-s3-p4 = The hail momentum is delivered as a force: the summed impulse divided by dt goes through the same force pipeline as wind drag, so the step integrates it and the body reports it in its force vector. Sleeping bodies are skipped unless wakeUp is nonzero, and that same flag wakes the body a force lands on.
wx-s3-p5 = The counters are per call: accumulate them yourself if you want a total, and read them after worldStep so the state and the counts describe the same frame. A crate resting on the plaza still takes wind drag, because the force depends on the relative wind, not on contact.
wx-s4-title = 4. Sample the field before you trust the step
wx-s4-p1 = Sampling is read-only and uses the same functions the force path calls per body, so it is the honest way to check a placement. disasterSampleWind sums every vortex — tangential wind, inflow and translation — and hail adds nothing to it.
wx-s4-p2 = disasterSamplePressureDrop sums the cyclostrophic deficit, one half of density times the square of the tangential speed. The typhoon contributes at every distance because the profile decays instead of truncating, while the tornado returns zero above twice its top height. Unlike disasterApplyForces, this entry does not substitute a default for a zero density: pass 1.225 explicitly, or the deficit you get is zero.
wx-s4-p3 = The hail stream is deterministic but not keyed to the storm. At registration the seed is the registry counter times 0x9E3779B9; each body then adds its own handle index shifted 32 bits, and splitmix64 drives both the stochastic rounding of the expected count and the lateral jitter. The same world state and the same call order replay bit for bit, and registering the sources in another order changes the stream.
wx-s5-title = 5. The complete sandbox
wx-s5-p1 = One program from the ground slab to the last step: build the town, register the three sources, sample the field, run 600 steps printing the two counters and the height and vertical speed of crate 0, then remove the sources by the ids they were given.
wx-s5-p2 = Pass -1 instead of +1 as the typhoon's spin for the southern hemisphere, raise intensity to make the hail denser, or remove the tornado and watch the counters drop: the bodies and the frame order stay the same, only the sources change.
nav-group-tutorials-hazards = Weather and hazards
nav-group-tutorials-soft = Soft bodies
nav-tutorial-cloth = Cloth and ropes
nav-tutorial-jelly = Volumetric soft bodies
nav-tutorial-scene = Static scene baking
nav-tutorial-weather = Weather disasters
nav-tutorial-volcano = Volcanic eruption
nav-tutorial-moon = Earth-Moon transfer

ct-tag = // tutorial · city
ct-title = City disaster: a typhoon, a tornado and hail over one block
ct-desc = One scene of six fracturable buildings, a DEM debris pile and three disaster sources: register the sources, advance, apply and step each frame, then count the collapsed meshes and the body states, and handle the bodies that disappear inside a frame.
ct-intro = This page puts three things into one world: six fracture meshes pre-cut by Voronoi seeds, a granular body that receives the debris, and a typhoon, a tornado and a hail cell live at the same time. Every entry is a C name from rigid_body.h and its Java name on the generated RapierNative, in the same argument order; the sizes, thresholds and material are this page's choice, and any value taken from the header or the formulas is called out in the text.
ct-s1-title = 1. The block, the pile and the six fracture meshes
ct-s1-p1 = The scene is a 400 m fixed ground slab whose top face is at y equal to 0, and six buildings in three columns and two rows: x is -12, 0 or 12, z is -6 or 6, every one 4 by 8 by 4 m with its base on the ground. Each is pre-cut by 24 Voronoi seeds, and the create entry returns a stable fracture-mesh id, not a rigid-body handle, so it is stored as an int instead of a long handle.
ct-s1-p2 = The material is five f64 slots: Young's modulus 30 GPa, Poisson ratio 0.2, fracture toughness 1e6, surface energy 100 and density 400 kg per cubic metre. The seed count is capped at 1024 and this page uses 24 on a 2 by 4 by 3 lattice, with edge_shrink 0.05 so neighbouring pieces start with a gap. Each building gets trigger mode 1 with a stress threshold of 2000 Pa right after creation, and every piece with a largest half-extent below 2 m is routed into the granular body.
ct-s1-p3 = The pile is one DEM body: gravity matches the world, normal stiffness 2e5, normal damping 40, friction 0.6 and tangential damping 0.2, the last one required to be between 0 and 1. The particle radius passed at creation is only validated, never stored; a grain's radius comes from the debris link's grain_radius and the collision coupling's particle_radius, so all three use 0.6 m. At 2000 kg per grain, 24 grains weigh about 48 t, roughly the 51 t of a building at 400 kg per cubic metre; the link never derives mass from the piece, so that value is the host's choice.
ct-s2-title = 2. The three sources and their parameters
ct-s2-p1 = The left column is the name the C header uses; the Java names differ only in case, so disasterAddTyphoon takes center, max_wind, radius_max_wind, translation, spin, inflow_fraction, height_exponent, reference_height, out_id in that order. The table is the whole set of tunables for the three sources; the shape of the wind profile and the hail physics are fixed by the formulas in mps-formula.
ct-s2-h1 = Parameter
ct-s2-h2 = Meaning and constraint
ct-s2-r1c1 = max_wind
ct-s2-r1c2 = Typhoon and tornado: the peak wind of the profile in m/s. It must be finite and positive; for the typhoon it is the value at the reference height, for the tornado the value at the core edge.
ct-s2-r2c1 = radius_max_wind
ct-s2-r2c2 = Typhoon: the radius of maximum wind in m, required positive. Inside it the tangential wind grows linearly with distance; outside it decays with distance.
ct-s2-r3c1 = spin
ct-s2-r3c2 = Typhoon and tornado: rotation sense. Only the sign is kept, so any nonzero finite value becomes +1 counter-clockwise or -1 clockwise; zero is rejected.
ct-s2-r4c1 = core_radius
ct-s2-r4c2 = Tornado: the core radius in m, required positive. The tangential wind peaks on the core edge and decays with the radius ratio outside it.
ct-s2-r5c1 = top_height
ct-s2-r5c2 = Tornado: the funnel height above the base in m, required positive. Below it the wind keeps full strength; above it the wind fades linearly and reaches zero at twice this height.
ct-s2-r6c1 = updraft_fraction
ct-s2-r6c2 = Tornado: peak updraft as a share of max_wind, clamped to 0 through 1. The updraft is strongest inside the core and halfway up the funnel.
ct-s2-r7c1 = radius
ct-s2-r7c2 = Hail: the cell's horizontal radius in m, required positive. Only the horizontal distance is tested against it, whatever the body's height.
ct-s2-r8c1 = intensity
ct-s2-r8c2 = Hail: expected impacts per square metre of reference area per second; finite and non-negative. A zero keeps the cell registered but produces no impact.
ct-s2-r9c1 = hail_radius
ct-s2-r9c2 = Hail: the stone radius in m, required positive. With ice at 917 kg per cubic metre it sets the stone's mass and through it the impulse of every impact.
ct-s2-p2 = Three typhoon parameters treat 0 as the default: inflow_fraction falls back to 0.15, height_exponent to 0.11 and reference_height to 10 m; every other argument is validated on its own terms, where 0 carries no such meaning. Validation runs before the id is written, so a rejected registration leaves the out slot untouched. On success each registration writes the stable id, which is what disasterRemove takes later.
ct-s3-title = 3. The frame order: advance, apply, step
ct-s3-p1 = The order is fixed. disasterAdvance first moves every storm centre by its translation times dt and ticks the hail clock; it accepts a dt of 0 and rejects a negative one. disasterApplyForces then computes wind drag and hail impulses from the updated centres; it touches dynamic bodies only, and skips sleeping ones unless wakeUp is nonzero. worldStep integrates last, with a legal dt above 0 and at most 1 s; user forces are cleared at the end of a step by default, so they must be applied again every frame.
ct-s3-p2 = The break test sits between advance and apply: sample the summed wind at each roof and report the dynamic pressure, one half of 1.225 times the wind speed squared, to mode 1. The 2000 Pa threshold is about 57 m/s; the typhoon's 45 m/s at the block is only about 1.2 kPa, while the tornado's 80 m/s core edge is about 3.9 kPa, so the funnel crossing the block is what breaks it. setStress replaces the body inside the call once the value crosses the line, so the pieces and grains are already in the world before apply and take that frame's wind and hail.
ct-s3-p3 = The engine never converts wind speed into fracture stress: mode 1 takes whatever stress the host reports, and this page uses dynamic pressure as the proxy. The other automatic path is impact damage, which accumulates every contact pair's total impulse inside world_step, resting support included, so a threshold set too low breaks a building while it merely stands; that is why this page leaves it off.
ct-s3-p4 = world_step advances every granular body on its own, so do not call softGranularStep in the same frame or the pile moves twice. Grains born during a frame have no proxy ball yet and wait for the next softGranularEnableCollision re-sync, which rebuilds every proxy, so do not call it per frame. Both apply counters are per call.
ct-s4-title = 4. Counting what fell
ct-s4-p1 = The reliable collapse signal is the mesh's own isFractured: it flips when the break completes and stays true. Read it after the step, because the automatic path can take a building apart inside world_step. When it answers false, also read the error slot: an unknown id answers false as well and sets ERR_NOT_FOUND in the same call.
ct-s4-p2 = The two apply counters are not a collapse count. out_body_count is the number of dynamic bodies that took a nonzero wind force in this call, and out_impact_count is the number of hail impulses this call delivered; both jump once debris and the pile's proxy bodies enter the body loop, so they describe load, not outcome. Body status is a second signal, but only for bodies whose handles you hold, and Fixed and destroyed both answer 1, so it needs the error slot.
ct-s4-p3 = Impact damage is a third counter, in N s; this page never enables the automatic path, so it stays at its creation value. The debris total is the granular body's particle count: it returns an unsigned value and an unknown id answers 0xFFFFFFFF rather than -1, so take it as a long and test it unsigned. The reference area is one global value that debris and proxy balls share, which is why this page keeps it at 4 square metres.
ct-s5-title = 5. When a body dies mid-frame
ct-s5-p1 = A body dies in one of three ways, all inside a frame: the host calls worldRemoveRigidBody, the host calls fractureMeshBodyTrigger or setStress, or the automatic path breaks it inside world_step. The fracture path leaves no shell behind: the source body is removed and replaced by grains or fragments, the mesh id stays valid, isFractured flips to true, and the source body's handle was never handed to Java in the first place.
ct-s5-p2 = For a body whose handle you do hold, rigidBodyGetStatus still returns 1 (Fixed) after destruction and sets ERR_NOT_FOUND in the error slot; a live fixed body also answers 1 but clears the slot. Pose reads are subtler: on a destroyed handle they write (0, 0, 0) into the buffer and set the error code instead of keeping the old value, so reading from the old array teleports the body to the origin.
ct-s5-p3 = So check abiLastErrorCode after every status or pose read, and drop the handle from your array when it says 3. Track a building by its mesh id and never cache a body handle for it; fragments are new bodies with new handles, and the old handle cannot be reused; the pile id stays valid, and softGranularParticleCount shows how much debris it gained. Counters are not backfilled: a building that breaks inside a frame is not part of the apply call that ran before the break, only of the next frame.
ct-s5-p4 = Tear down in dependency order: call fractureMeshBodyRemove on every mesh id first, which is a no-op after a break, then disasterRemove with the ids the registration returned, then worldDestroy. Never re-enable a destroyed body, and treat the pieces as new bodies rather than the old one: they exist only as new rigid bodies and as grains in the pile.
ct-s6-title = 6. The complete city simulation
ct-s6-p1 = The program below is the whole thing: ground, pile, six fracture meshes, three sources, 600 frames of 1/60 s, a print every 120 frames with the collapse count, the debris total and the two counters, and a teardown in dependency order.
ct-s6-p2 = To change the behaviour, change three things: lower the 2000 threshold so the typhoon starts breaking buildings too, raise the tornado's core_radius above 12 so the funnel covers more buildings at once, or move grain_radius and grain_mass to the scale of concrete rubble to make the pile heavier; leave the frame order alone.
flt-tag = // tutorial · collision filtering
flt-title = Collision filtering and layers
flt-desc = Build one small scene where bullets pass through teammates, the player stops on the world, a trigger volume answers queries without pushing anything, and one collider pair is switched off by hand.
flt-intro = Filtering is data, not code branches: every collider carries two mask pairs and a sensor flag, the world keeps one per-pair switch, and every query carries its own filter that can subtract a collider or a rigid body from the answer of that call alone.
flt-s1-title = One collider, two masks, tested both ways
flt-s1-lead = Collision groups are a memberships mask and a filter mask. Memberships says what the collider is, filter says what it accepts, and the ABI builds the pair with the AND test, so the pair interacts only when each side's memberships meet the other side's filter.
flt-s1-test = One side is enough to break a pair: a bullet whose filter omits the teammate group never reaches a teammate, however wide the teammate's filter is.
flt-s1-default = A collider built through the builder API starts with memberships all and filter all, so it touches everything until a setter replaces both. A zeroed ColliderRequest is the opposite: both masks are zero and the collider never interacts.
flt-s1-noread = These masks are write-only here: the ABI has builder setters and post-insertion setters, but no getter returns either mask, so the host has to keep its own copy.
flt-s1-java = Java reaches the same writes as colliderBuilderSetCollisionGroups and colliderBuilderSetSolverGroups before insertion, and as colliderSetCollisionGroups and colliderSetSolverGroups with a live handle afterwards; both int arguments are memberships then filter.
flt-s2-title = Three layers with three different consequences
flt-s2-lead = Collision groups, solver groups and the per-pair switch look alike and are not: each one removes something different from the pair it affects.
flt-s2-col-layer = Layer
flt-s2-col-gates = What it removes
flt-s2-col-still = What still happens
flt-s2-r1-layer = collision groups
flt-s2-r1-gates = pair creation, so a failing pair is never a contact and never an intersection
flt-s2-r1-still = the two colliders still answer queries, because a query reads groups only when use_groups is set
flt-s2-r2-layer = solver groups
flt-s2-r2-gates = the rigid impulses of a pair that already exists, and nothing else
flt-s2-r2-still = the pair is still created and still reports contact events; the broad phase deliberately never tests this mask
flt-s2-r3-layer = per-pair switch
flt-s2-r3-gates = one exact pair, whatever both mask pairs say
flt-s2-r3-still = the setting survives every step and the pair's manifolds are cleared on the next one; queries never consult it
flt-s2-note = Solver groups are the cheap way to let two colliders overlap without pushing: keep the pair inside the collision masks and leave it out of the solver masks.
flt-s3-title = Sensors answer queries and push nothing
flt-s3-lead = The sensor flag turns a collider into a trigger volume. A pair that involves a sensor goes into the intersection graph instead of the contact graph, so it reports overlaps and never produces an impulse.
flt-s3-graph = Set the flag on the builder, set it after insertion, or fill the is_sensor field of a ColliderRequest. The flag is not readable.
flt-s3-col-bit = flags value
flt-s3-col-sees = What the query drops
flt-s3-flag-1 = fixed bodies and parentless colliders
flt-s3-flag-2 = kinematic bodies
flt-s3-flag-4 = dynamic bodies
flt-s3-flag-8 = sensors, so only solids remain
flt-s3-flag-16 = solids, so only sensors remain
flt-s3-query = The flags word is forwarded unchanged to the engine's query filter mask, and a zero word filters nothing: with flags 0 a sensor comes back like any other collider, which is how a trigger volume is found.
flt-s3-noread = The sensor flag is write-only too: it is set at build time or after insertion, and no getter reads it back.
flt-s3-java = Java names the same two writes colliderBuilderSetSensor and colliderSetSensor; the int argument is 1 for a sensor and 0 for a solid.
flt-s4-title = One pair switched off, and what a query sees
flt-s4-lead = world_set_collision_enabled disables collision detection between two named colliders regardless of their masks, their solver groups or a joint between them. It returns nothing and there is no getter for the current setting.
flt-s4-nobinding = mps-jni exports no binding for this call, so a Java host cannot switch a pair off; on the JVM the reachable tools are the two mask pairs and the per-query exclusion below.
flt-s4-queries = A query filter subtracts at most one collider and one rigid body, each behind its own use switch, and it applies to that call only. It can also carry a group pair, and that pair is tested only when use_groups is non-zero.
flt-s4-one = The pair switch is invisible to a query: a switched-off pair still answers as one hit per collider, because the query filter holds no pair map and only subtracts what it names.
flt-s4-java = In Java the query filter is eight positional arguments after the shape: flags, memberships, filter, useGroups, excludeCollider, useExcludeCollider, excludeRigidBody, useExcludeRigidBody.
flt-s5-title = The complete filter scene
flt-s5-lead = One program builds the world, the player, the sensor, the teammate, the bullet and two props, switches one pair off, steps two seconds and prints what each layer did.
flt-s5-groups = The four group bits are the scene's own labels. The engine stores whatever 32-bit masks it is given, so what a bit means is decided entirely by the caller.
flt-s5-what = The four numbers on the first line are the player height, the teammate x, the bullet z and the prop height; the next lines count the probe hits, so each removal can be read as one hit fewer.
gr-tag = // tutorial · granular
gr-title = Granular debris and the sand pile
gr-desc = A DEM particle cloud that holds a slope, and a fracture mesh whose small pieces join the pile instead of becoming rigid fragments.
gr-intro = This chapter follows the granular entries of the C ABI and their Java names: softGranularCreate and softGranularAddParticle build the pile, worldStep advances it, the debris link reroutes the small pieces of a fracture mesh into it, and the counts a host reads after each step close the loop. The contact model is a radial spring with Coulomb friction, so the cloud can hold a slope instead of flowing like water.
gr-s1-title = 1. One body, one grain at a time
gr-s1-p1 = The pile is one DEM body: a flat list of spherical grains that push each other apart through a radial spring and damp the slide with Coulomb friction. granular_create builds that body from one gravity vector and the contact parameters, softGranularCreate is its Java name, and the id it returns is a dense index that starts at zero.
gr-s1-p2 = The gravity belongs to the body, not to the world, so a granular cloud falls even in a world whose gravity is zero; the usual choice is the world's vector. Ids are indices into the world's own granular list, so they stay valid and are never reused while the world lives, and no entry of this ABI destroys one granular body.
gr-s1-p3 = Each grain is appended with a position, a velocity, a mass and a radius and answers its index, or -1 on the Java side. Build the heap before the first step: the cloud is walked in particle order, so the append order is the order the pair loop sees, and runs stay reproducible.
gr-s2-title = 2. What the arguments control
gr-s2-p1 = The arguments of softGranularCreate are the material of the whole cloud: they are stored once and used by every step, so two bodies can behave as dry sand and as damp gravel in the same world by differing only here.
gr-s2-t-h1 = Argument
gr-s2-t-h2 = What it controls
gr-s2-t-r1c1 = particle_radius
gr-s2-t-r1c2 = Radius in metres, checked when the body is created: it must be finite and greater than zero. The cloud does not keep it, because each grain is appended with its own radius.
gr-s2-t-r2c1 = normal_stiffness
gr-s2-t-r2c2 = Normal spring stiffness in newtons per metre, greater than zero. Keep k divided by the grain mass times dt squared below 1, or the explicit integrator overshoots and the pile explodes.
gr-s2-t-r3c1 = normal_damping
gr-s2-t-r3c2 = Normal damping in newton seconds per metre, zero or more, proportional to the closing speed along the contact normal. Too little of it leaves the heap jittering instead of settling.
gr-s2-t-r4c1 = friction
gr-s2-t-r4c2 = Coulomb coefficient mu, zero or more. The tangential force is clamped to mu times the normal force magnitude, which is what lets a heap keep its slope instead of flowing away.
gr-s2-t-r5c1 = tangential_damping
gr-s2-t-r5c2 = A fraction from 0 to 1 that scales the relative tangential speed before the Coulomb clamp; 0 leaves a pure Coulomb cap on an undamped slide.
gr-s2-t-r6c1 = gravity
gr-s2-t-r6c2 = Body acceleration in metres per second squared, applied to every grain in addition to the contact forces.
gr-s2-p2 = Mass and radius are per grain, not per body, so one cloud can mix coarse and fine sand. A pair touches when the centre distance is below the sum of the pair's radii; the neighbour search only uses the largest radius in the body to size its cells.
gr-s2-p3 = The stability limit is the one every explicit integrator has: a stiff spring with a large dt or a light grain needs a substep. A cloud that jitters without settling usually needs more normal damping, and one that flows like water usually needs more friction.
gr-s3-title = 3. What one step does
gr-s3-p1 = world_step advances every granular body of the world with the frame dt, after the rigid pipeline. The order matters: the particle poses are written into the proxy bodies first, the rigid solver runs, the contacted poses are read back into the particles, and only then does the DEM integrator run on the corrected cloud, so collision response is not overwritten.
gr-s3-p2 = granular_step is the manual hook for a custom substep loop: one body, one dt, false with ERR_INVALID_ARGUMENT for a non-positive or non-finite dt and ERR_NOT_FOUND for an unknown id. It accepts any positive finite dt; world_step refuses a dt above one second. A frame that calls both advances that cloud twice.
gr-s3-p3 = Collision coupling is what turns a cloud into a pile on the ground: softGranularEnableCollision builds one dynamic proxy body with gravity scale zero and one ball collider per grain, and the proxy collider inherits the DEM friction. Enable it after the grains exist; a later append does not extend the proxy set until the call is made again, and that call tears the old set down and rebuilds it for the current count.
gr-s3-p4 = A grain without neighbours is analytic free fall under the body gravity. The cloud is also contained: at the end of a step a particle whose velocity or position is no longer finite is reset to zero velocity at the world origin, and a pair whose squared distance is not finite is skipped instead of contaminating the grains that share its cell.
gr-s4-title = 4. Routing the small pieces into the pile
gr-s4-p1 = fracture_mesh_body_link_granular_debris decides where the pieces of one fracture mesh body go. The rule is one size test per fragment: when its largest half-extent is below size_threshold the piece becomes one grain in the linked body instead of a rigid fragment body. A piece at or above the threshold stays rigid, so one pane can shatter into chunks that bounce and dust that joins the pile.
gr-s4-p2 = Grain mass and radius are caller arguments, not derived from the fragment volume: the link does not know the material, so a thick shard and a thin sliver would otherwise get the same mass. Passing -1 in the granular id slot unlinks, and the remaining arguments are then ignored.
gr-s4-p3 = The link is checked where it is set: a non-finite or non-positive threshold, mass or radius is refused with ERR_INVALID_ARGUMENT, an id that names no fracture mesh body with ERR_NOT_FOUND, a body that already fractured with ERR_UNSUPPORTED, and a granular id that names no body of this world with ERR_NOT_FOUND. Once set, the link applies to every trigger path: the manual call, the stress and Griffith thresholds, the fatigue trigger, the impact-damage accumulator and the contact-force sweep.
gr-s4-p4 = The spawn itself is best-effort: at trigger time the grain is added only when that granular body still resolves, and a missing target never fails the trigger. No entry of this ABI destroys a granular body, so an id stays valid while its world lives and the guard is defensive; a link that names a granular id the world does not have is refused when the link is made, not later.
gr-s5-title = 5. The counters after each step
gr-s5-p1 = Two counters describe the pile after a step. softGranularParticleCount answers the count of one body as an unsigned value; an id that names no body answers u32::MAX, and the Java wrapper returns that value unchanged instead of mapping it to -1, so a host must not test it with a signed comparison.
gr-s5-p2 = softGranularReadParticles is the batch reader: it returns the real total, not the number copied, and a capacity of zero only reports that total, which is the probe a host uses to size its buffers. Either out pointer may be null to skip a channel, and a short buffer is truncated while the total is still returned, so the caller can grow and read again.
gr-s5-p3 = The other counter comes from the break side: worldAutoFractureFromContactForces returns how many fracture bodies this call broke and writes their ids, up to the cap. It consumes the step's contact-force queue, so it belongs once after each world_step, and a call with nothing to report answers zero. A trigger that returns true is the whole answer for one body: no fragment count comes back, and the difference between two particle counts is what the debris link added.
gr-s6-title = 6. The complete scene
gr-s6-p1 = The scene below puts it together: a voxel floor, a bed of three layers of 32 by 32 grains, a glass pane pre-cut into 64 cells above it, the debris link with a 12 cm threshold, and one loop that steps the world, consumes the break counter and reads the pile back. Pieces under the threshold enter the pile with the same mass and radius as the bed, and the pane's material is the one the fracture chapter describes.
pt-tag = tutorial · orbital perturbations
pt-title = Orbital perturbations: ten days of drift
pt-desc = A long run that shows what changes an orbit: the field's degree, the Moon and the Sun as point sources, and the bounded energy error of the integrator. The semi-major axis drift, the nodal precession and the secular change of the argument of periapsis are read back from the state and compared with the analytic J2 rates.
pt-intro = This chapter flies one probe for ten days and measures three things against theory: how far the semi-major axis moves, how fast the node regresses, and how fast the argument of periapsis turns. Every number the program prints comes from the state read-back; every theory number in the prose is derived from a formula in this chapter and labelled analytic. The last section is the complete program.
pt-s1-title = 1. What changes the orbit
pt-s1-p1 = The gravity model is chosen by distance, not by a flag: mps-cosmos picks one of four models from the normalised radius r / R_eq on every evaluation. The four branches are tested in order and the first match wins, so an orbit can sit in one branch for its whole life and cross into another when it is raised.
pt-s1-th1 = r / R_eq
pt-s1-th2 = model used
pt-s1-th3 = what it reads
pt-s1-r1a = below 2 and flattening above 0 (tested first)
pt-s1-r1b = the ellipsoid closed form
pt-s1-r1c = the body's equatorial and polar radii, with J2 derived from the flattening
pt-s1-r2a = below 10, degree at least 2 and the C table present
pt-s1-r2b = the spherical-harmonic expansion
pt-s1-r2c = C-bar and S-bar, degree 2 to min(requested degree, 8)
pt-s1-r3a = below 100
pt-s1-r3b = the zonal terms J2 to J6
pt-s1-r3c = the body's j2 to j6, whatever degree was requested
pt-s1-r4a = everything else (100 and above)
pt-s1-r4b = point mass plus J2
pt-s1-r4c = j2 only
pt-s1-p2 = Earth's tables stop at degree 8, and the largest term after the monopole is C-bar 2,0 = -0.484165371736e-3. Under the 4-pi normalisation the degree-2 zonal coefficient is the oblateness the zonal branch calls J2: minus root 5 times C-bar 2,0 is 1.082626683553e-3, which is EARTH_J2 to 3e-12 relative, so degree by degree and J2 through J6 are the same statement for the zonal terms.
pt-s1-p3 = At the test orbit's periapsis r = 1.98e7 m the radius is 3.104355 Earth equatorial radii (3.167069 at apoapsis), so the spherical-harmonic branch is the one that runs. There the J2 term is 1.5 J2 (R / r)^2 = 1.6516e-4 of the monopole, which is why one day moves the node by about a tenth of a degree.
pt-s1-p4 = Below 1 m the switch is Plummer softening rather than a fifth branch: the point-mass acceleration decays continuously to zero instead of jumping from full gravity to zero at 1 m. The formula entries behind the ellipsoid and harmonic branches return body-fixed acceleration that includes the centrifugal term; the force law subtracts it, so what reaches the integrator is inertial gravity.
pt-s2-title = 2. The world and the degree
pt-s2-p1 = One world per degree, otherwise identical: dt 10 s (the ABI cap), 8 solver iterations, no CCD, integration mode 2 (Yoshida4), one substep, no n-body softening. Earth is registered twice on purpose: once as the central body (the drag and diagnostic reference) and once as the gravity field at a chosen degree. The probe starts at periapsis at the vis-viva speed, so the initial a, e and i are the intended ones and not a guess.
pt-s2-p2 = The degree is a request, not a promise: the field caps it at the body's own max_degree, which is 8 for Earth, so a request for degree 12 flies degree 8. Degree 2 is the run the two analytic J2 rates describe; degrees 3 to 6 add exactly the terms the zonal branch would use at 10 to 100 radii.
pt-s2-note = cosmos_world_add_celestial returns the source's index in the world, or -1 for a bad argument; it has a Java twin, cosmosWorldAddCelestial, with the same three arguments.
pt-s2-p3 = cosmos_world_create is also where the step options are fixed for the whole run: the integration ordinal, the substep count and the softening square. No entry changes them later, so comparing integrators means rebuilding the world.
pt-s3-title = 3. The Moon and the Sun as point sources
pt-s3-p1 = The adaptive field is not the only force acting. A third body is registered as an n-body point source, and the rule is the same for every source: gm is G times the mass, the far field is a monopole, and a source never attracts itself. The Moon is inserted as a dynamic body so it moves on its own orbit; add_n_body then registers the already inserted body with its mass in kg. The Sun is fixed at 1 AU on +x and registered in the same call that inserts it.
pt-s3-p2 = The magnitudes are analytic. With MOONS[0], gm = 4.9028e12 m^3/s^2 at 3.844e8 m: the direct pull at Earth is 3.3180e-5 m/s^2 and the tidal difference across a 2.0e7 m orbit is 2 GM r / d^3 = 3.4527e-6 m/s^2. The Sun, gm = 1.3271244004193938e20 m^3/s^2 at 1 AU = 1.495978707e11 m, pulls with 5.9301e-3 m/s^2 and tides with 1.5856e-6 m/s^2. The masses those entries want are gm / G: 7.345789072e22 kg and 1.988409871e30 kg.
pt-s3-p3 = Why not add_moon: it registers MOONS[index] (index 0 is the Moon) as a moon point mass but anchors the source at the world origin, and no cosmos entry moves a celestial source, so the probe would feel the Moon's GM at the centre of the Earth. Why the Sun is a fixed body and not a field: a celestial source is anchored at the origin too, so a Sun registered that way would coincide with the Earth.
pt-s3-p4 = The frame is geocentric with the Earth pinned at the origin, so the Sun's 5.9301e-3 m/s^2 is felt in full and is not cancelled by the Earth's own fall towards the Sun. What shapes the orbit on a long arc is the tidal gradient; the chapter compares a run with sources against one without, so the book-keeping stays honest.
pt-s4-title = 4. Reading the orbit back, and the analytic rates
pt-s4-p1 = Three entries per step: cosmos_body_translation_out and cosmos_body_linvel_out for the state, cosmos_eccentricity_vector for the periapsis direction. From the state: a from vis-viva, the specific energy, e and the argument of periapsis from the eccentricity vector, the inclination and the node from h = r x v. That is the built-in element reconstruction; on the Rust side the same quantities are mps_cosmos::orbit::elements_of, energy_of and angular_momentum_of.
pt-s4-p2 = The two rates the chapter compares against are the analytic J2 secular rates of mps-formula, published as space_sgp4_j2_secular_rates with p = a (1 - e^2): the node rate is -1.5 J2 n (Re/p)^2 cos i and the argument-of-periapsis rate is 0.75 J2 n (Re/p)^2 (5 cos^2 i - 1). The third field of that report, mean_motion_dot, is always 0.0 by design.
pt-s4-p3 = With a = 2.0e7 m, e = 0.01 and i = 45 deg: n = sqrt(gm/a^3) = 2.232152665e-4 rad/s (period 28148.546 s), p = 1.9998e7 m, (Re/p)^2 = 0.1017219, the common factor 1.5 J2 n (Re/p)^2 = 3.6872989e-8 rad/s, hence a node rate of -2.607314056e-8 rad/s, which is -0.129071 deg/day, and an argument-of-periapsis rate of +2.765474175e-8 rad/s, which is +0.136901 deg/day. Over ten days that is -1.29071 deg and +1.36901 deg. Every one of these is analytic.
pt-s4-p4 = The measured rate will not match exactly: the osculating node oscillates with the orbital period, and a finite arc averages that oscillation only partly; the third bodies add their own slow terms. The degree-2 run is the one the formula describes most closely, which is why the printout puts the measured and the analytic column side by side.
pt-s5-title = 5. The step options and a bounded energy error
pt-s5-p1 = The energy check needs a conservative run: with no third body and no drag configured the field is static (a celestial source carries no rotation), so a symplectic integrator has to keep the specific energy in a band instead of walking away. The program prints the maximum and the last relative energy error of the run; bounded means the last value is not the number of steps times the per-step error.
pt-s5-p2 = The specific energy is 0.5 v^2 - gm / r, the same quantity mps_cosmos::orbit::energy_of returns from the state. It stops being conserved once the Moon and the Sun do work on the probe, so the third-body run prints it as information and not as a check.
pt-s5-th1 = orbit_integration
pt-s5-th2 = mode
pt-s5-th3 = per-step energy error (the crate's documented magnitude for one low Earth orbit lap)
pt-s5-r1 = semi-implicit Euler, about 1e-5; a compatibility and reference path only
pt-s5-r2 = second order symplectic, about 1e-10
pt-s5-r3 = fourth order symplectic, about 1e-14, the default
pt-s5-r4 = Yoshida4 plus Kahan-compensated accumulation of the increments, lowering long-arc rounding from about sqrt(N) to about 1
pt-s5-r5 = eighth order symplectic, 15 McLachlan stages, about 1e-16, close to the f64 limit
pt-s5-r6 = ForestRuth8 plus Kahan-compensated accumulation of the increments
pt-s5-p3 = The same call carries two more step knobs: verlet_substeps splits one dt into that many internal steps (more substeps, smaller phase error; the header scopes its effect to the Verlet path), and n_body_softening_sq is the Plummer epsilon squared added to every n-body denominator, 0 for none. A step above 10 s returns -4 and advances nothing, so a long arc is many short steps, never a few long ones.
pt-s6-title = 6. The complete long run
pt-s6-p1 = The complete program joins the fragments in order: the constants, the element reconstruction, one run, and a main that calls it nine times. It includes cosmos.h only, so the formula layer needs no second header; it destroys the world and returns 1 on every failure path, and returns 0 on the success path.
pt-s6-p2 = The order worth reading: first how much the five measured node rates from degree 2 to 6 differ from each other, then whether adding the Moon and the Sun makes that gap larger or smaller, and last the ratio of the final to the maximum energy error of the three conservative runs. The field answers the first two, the integrator the third.
rd-tag = Tutorial · Ragdoll
rd-title = An articulation ragdoll: pose it, then drop it
rd-desc = Five articulated chains make a doll: joint targets hold a balance pose, four multibody joints stitch the limbs to the torso, and then the servos are cut and the base is unpinned so the doll falls down a flight of stairs.
rd-intro = An articulation body is one entry that builds a whole serial chain: a fixed base link, ball links strung along a direction, and revolute joints carrying implicit servo springs between neighbours. This page builds a ragdoll from five such chains, holds a balance pose with joint targets, and then lets it go limp and fall down stairs. Every entry and parameter below is checked against the generated header rigid_body.h and the published Java class MPSNative.
rd-s1-title = What one call creates
rd-s1-p1 = articulation_body_create takes a base point, a chain direction, one joint axis, a link count between 2 and 256, a link radius, a link mass, up to link_count minus one target angles, a stiffness and a damping; it returns a dense id where 0 is a real articulation.
rd-s1-p2 = Each link is a ball collider of the given radius with zero density, its mass arrives as additional mass, and the centres sit two radii apart along the direction. The joints sit at the boundary the two balls share, and the call disables contacts on each of them. Link 0 is fixed by construction, so a chain is a puppet on a stand rather than a free object.
rd-s1-tab1-h1 = Entry
rd-s1-tab1-h2 = What it returns
rd-s1-tab1-h3 = Failure
rd-s1-tab1-r1c1 = articulation_body_create
rd-s1-tab1-r1c2 = The new id, a dense u32 where 0 is valid
rd-s1-tab1-r1c3 = The u32 maximum, with the thread error slot set
rd-s1-tab1-r2c1 = articulation_body_link_handle
rd-s1-tab1-r2c2 = The packed rigid-body handle of one link, index 0 being the base
rd-s1-tab1-r2c3 = 0, with an error code
rd-s1-tab1-r3c1 = articulation_body_link_count
rd-s1-tab1-r3c2 = How many links the chain has
rd-s1-tab1-r3c3 = The u32 maximum for an unknown id
rd-s1-tab1-r4c1 = articulation_body_set_joint_target
rd-s1-tab1-r4c2 = Bool TRUE once the spring rest position has moved
rd-s1-tab1-r4c3 = Bool FALSE, with an error code
rd-s1-p3 = Those four entries are the whole articulation surface: the header declares no destroy entry and no joint handle getter, so a chain lives until the world it belongs to is destroyed. What the chain does expose is its links, and a link handle is an ordinary rigid-body handle, so every rigid_body entry, every force entry and collider insertion apply to it unchanged.
rd-s1-p4 = Two parameters deserve a warning. The servo spring is stored on the joint as a stiffness and a rest position, and the damping argument is range checked and then not forwarded, so a chain created through the C ABI has zero servo damping; the Java entry does not even offer the argument and passes zero. And the stiffness is fixed at creation: no entry in the surface rewrites it later, while articulation_body_set_joint_target moves only the rest position.
rd-s2-title = Five chains, one tree
rd-s2-p1 = A chain cannot branch, so the doll is five of them: a torso of pelvis, chest and head, two arms rooted at the chest surface, and two legs rooted below the pelvis. All five are created with the same servo stiffness, because that number cannot be changed later.
rd-s2-p2 = Every chain arrives pinned at its own base. Stitching a limb root to a torso link with a multibody joint makes the limb a child of the torso instead of a separate chain, and that joint is where the shoulder or the hip bends.
rd-s2-p3 = The direction also fixes the reach: link i sits i spacings from the base, so a three link arm of 0.12 m radius puts its hand 0.48 m from its root. A mirrored chain takes mirrored targets, which is the only difference between the two arms.
rd-s2-p4 = Contacts are switched off on the stitch joint, as the articulation does for its own neighbours, because the two roots start out touching. A stitched root is still fixed, so it is set dynamic before the first step: the merged tree can only move a dynamic link.
rd-s2-p5 = The order is create, stitch, release the roots, and only then step.
rd-s3-title = The balance pose
rd-s3-p1 = A target is the angle its servo spring pulls toward, and the array handed to the create call sets the initial pose without a single step. Targets are indexed by joint, and joint i sits between link i and link i plus one, so a three link chain takes two targets.
rd-s3-p2 = A chain pointed along minus x needs mirrored targets. The hinge axis does not change when the chain reverses, so the same positive angle raises one arm and lowers the other, and the second side negates every value.
rd-s3-p3 = Retargeting at run time takes the same joint index and reuses the stored stiffness; the whole chain is woken so the new rest position takes effect at once, and a rejected call leaves the spring where it was and sets an error code.
rd-s3-p4 = No entry reads a joint angle back. The honest readout for a doll is the link poses: the link handle goes to rigid_body_get_translation_out or rigid_body_get_rotation_out, and a joint angle is a difference between two of those.
rd-s3-p5 = A servo is a spring, not a controller with a torque budget: the stiffness decides how hard it fights gravity, and a target far from the current angle means a proportionally large torque. Raise the stiffness when the pose sags, but the same number then drives every joint of that chain for the chain's whole life.
rd-s4-title = Reading back and dressing the links
rd-s4-p1 = Two read entries describe the structure: the link count and one handle per link index. Everything else is asked through the rigid-body surface, because a link handle is an ordinary packed rigid-body handle.
rd-s4-p2 = The two failure paths differ, and Java does not hide it. A failed link handle becomes minus one, because the C side returns zero and no body handle is zero. A failed link count is not translated at all, so the unknown id sentinel reaches Java as 4294967295 rather than minus one.
rd-s4-p3 = Shapes take the ordinary collider path. A link already carries a ball collider of zero density, so a second collider of zero density adds no mass and only improves the silhouette; leave the density alone and every joint gets heavier.
rd-s4-p4 = A capsule is two points and a radius, and the engine reads the axis from the points, so a bone along y is written with its second point on plus y and needs no rotation.
rd-s4-p5 = The chain disables contacts on every joint it makes, so a bone that reaches into the next link still does not collide with it. Bones start to interact with the other chains, the stairs and the world.
rd-s5-title = Letting go: unpin the root, cut the servos
rd-s5-p1 = Two switches turn the puppet into a falling doll. The pin is link 0 and rigid_body_set_status moves it to dynamic; on the next step the multibody root becomes a free joint, which is what lets the whole tree translate and rotate.
rd-s5-p2 = Limpness is the second switch. The articulation surface has no entry for the spring gains, so the multibody surface is the only way to stop the servo: a cap of zero on the spring force makes the axis produce no force at all while keeping its parameters. The handle is the one the articulation never hands out, but a multibody joint is keyed by its child body and both handle families pack index and generation the same way, so the packed handle of link i addresses the joint that drives it.
rd-s5-p3 = Cut the servos before releasing the pin, so the first falling step already has free joints. The impulse only sends the doll toward the flight instead of letting it collapse on the landing.
rd-s5-tab2-h1 = Question
rd-s5-tab2-h2 = Articulation chain
rd-s5-tab2-h3 = Impulse joints
rd-s5-tab2-r1c1 = What one call builds
rd-s5-tab2-r1c2 = A whole chain: base, links, joints and servos
rd-s5-tab2-r1c3 = One joint between two bodies you already hold
rd-s5-tab2-r2c1 = Where the motor lives
rd-s5-tab2-r2c2 = A spring baked into the joint at creation
rd-s5-tab2-r2c3 = A motor on the joint, rewritable every step
rd-s5-tab2-r3c1 = Retarget at run time
rd-s5-tab2-r3c2 = articulation_body_set_joint_target moves the rest position only
rd-s5-tab2-r3c3 = world_joint_set_motor rewrites target, stiffness, damping and force cap
rd-s5-tab2-r4c1 = Going limp
rd-s5-tab2-r4c2 = Cap the spring force at zero on the joint behind link i
rd-s5-tab2-r4c3 = Write zero stiffness, which is the call that set the motor
rd-s5-p4 = The contrast is not a ranking. The articulation path buys a stable serial chain in one call and pays with a fixed root, a stiffness fixed for life and joints whose handles cannot be read; the impulse path costs one insert per joint and hands back every handle and every gain.
rd-s5-p5 = The impulse path has its price too: an explicit position motor on a low inertia link injects energy, which is exactly why the articulation chooses implicit springs, so a hand built doll usually needs limits and carefully chosen gains.
rd-s6-title = The complete scene
rd-s6-p1 = The program below is the whole doll: a landing and five steps, five chains, four stitch joints, bones on the links, three seconds of standing pose and ten seconds of falling, with the pelvis printed every two seconds.
rd-s6-p2 = The numbers in the scene are art and tuning choices, not engine limits; the limits are the ones in the first section. The doll is about 1.7 m tall, the flight drops 30 cm per step, and one stiffness drives every joint.
rd-s6-p3 = What to watch: before the release the pelvis stays at y 1.00 because link 0 is fixed; after it, y falls and z grows as the doll tumbles from the landing down the flight. An error code at any step means an entry rejected an argument, and the program stops rather than printing a plausible number.
rd-s6-p4 = If a limb folds the wrong way, the sign of its targets is wrong, not the physics. If the doll sags before the fall, raise the servo stiffness; if it jitters, the servos are fighting the contacts, which is the same tuning loop the impulse path needs.
re-tag = // tutorial
re-title = A capsule re-enters and lands
re-desc = A 4 m capsule leaves a 400 km circular orbit with a 105.3 m/s retro burn, falls through the US Standard Atmosphere 1976 under quadratic drag, and lands on a burn that recomputes its throttle every step and reaches the datum at rest.
re-s1-p1 = This page takes one capsule from a 400 km circular orbit to rest on the ground, and every number it quotes is the engine's own: the deorbit burn is cosmos_apply_body_burn, the descent density is the US Standard Atmosphere 1976 that the cosmos drag path evaluates, and the last burn is the same entry used downwards.
re-s2-title = The orbit and the retro burn
re-s2-p1 = A 40 km perigee is enough: the capsule only has to reach the atmosphere, not fly the whole ellipse.
re-s2-t1-h1 = quantity
re-s2-t1-h2 = value
re-s2-t1-h3 = calculation
re-s2-t1-r1c1 = circular speed at 400 km
re-s2-t1-r1c2 = 7 668.6 m/s
re-s2-t1-r1c3 = sqrt(3.986004415e14 / 6 778 136.3)
re-s2-t1-r2c1 = transfer semi-major axis
re-s2-t1-r2c2 = 6 598 136.3 m
re-s2-t1-r2c3 = (6 778 136.3 + 6 418 136.3) / 2
re-s2-t1-r3c1 = speed at 400 km after the burn
re-s2-t1-r3c2 = 7 563.2 m/s
re-s2-t1-r3c3 = sqrt(3.986004415e14 * (2 / 6 778 136.3 - 1 / 6 598 136.3))
re-s2-t1-r4c1 = retro delta-v
re-s2-t1-r4c2 = 105.3 m/s
re-s2-t1-r4c3 = 7 668.6 - 7 563.2
re-s2-p2 = The two constants behind the table are the engine's own: EARTH_GM 3.986004415e14 m^3/s^2 and the equatorial radius 6 378 136.3 m, which is also the datum the drag path subtracts from the length of the position vector.
re-s2-p3 = cosmos_rocket_burn_step is the planning twin: it returns the new mass and the delta-v and writes no body, which is how the table's last row is checked before the burn. cosmos_apply_body_burn is the applied twin: it reads the body's mass, takes the same inputs, and writes both the new mass and the new velocity.
re-s3-title = Density: a table up high, a layer chain down low
re-s3-p1 = space_standard_atmosphere_density is the terrestrial model: eight analytic layers up to 84 852 m of geopotential altitude, the standard's own tabulated densities from 86 km to 1000 km, and a documented extrapolation above that.
re-s3-p2 = Geopotential is not geometric: H equals 6 356 766 times h over 6 356 766 plus h, so 60 000 m of geometric altitude is 59 439 m of geopotential altitude, and the layers are evaluated there.
re-s3-t1-h1 = geometric altitude
re-s3-t1-h2 = density (kg/m^3)
re-s3-t1-r1c1 = 400 km
re-s3-t1-r1c2 = 4.628e-12
re-s3-t1-r2c1 = 120 km
re-s3-t1-r2c2 = 2.222e-8
re-s3-t1-r3c1 = 86 km
re-s3-t1-r3c2 = 6.958e-6
re-s3-t1-r4c1 = 60 km
re-s3-t1-r4c2 = 3.10e-4
re-s3-t1-r5c1 = 0 m
re-s3-t1-r5c2 = 1.225
re-s3-p3 = The 60 km row is the layer chain: the temperature is 270.65 - 0.0028 * 8 439 = 247.0 K, the pressure is 66.93887 * (270.65 / 247.0)^-12.201 = 21.96 Pa, and the density is 21.96 / (287.053 * 247.0) = 3.10e-4 kg/m^3.
re-s3-p4 = The world has to name a central body before the drag path can measure an altitude at all, and cosmos_world_set_atmosphere_model then forces the Earth profile instead of inferring it from that body's name. Below -5 000 m, or for a non-finite altitude, the density entry answers Bool_FALSE and leaves the output untouched, which is why the caller seeds it and checks the flag.
re-s4-title = Drag, dynamic pressure and the heating proxy
re-s4-p1 = Two exits carry the same quadratic law. world_set_air_drag_law is the fluid law and adds a Stokes branch, 3 * pi * mu * L * v, whenever the Reynolds number is at or below its limit; space_atmospheric_drag_acceleration is the space law and stays purely quadratic. The cosmos drag path calls the second one.
re-s4-p2 = The atmosphere co-rotates: at 400 km the air turns at 7.292115e-5 * 6 778 136.3 = 494.3 m/s, so a 7 668.6 m/s prograde orbit sees 7 174.3 m/s of relative speed and the drag points along minus that relative velocity.
re-s4-p3 = The ballistic coefficient is mass over drag area: 5 982.0 / (1.3 * 12.5664) = 366.2 kg/m^2, so the quadratic law is a deceleration of exactly q over beta, the same pair trajectory_glide_estimate reports as dynamic_pressure and drag_acceleration, from a TrajectoryGlideEnvironment that carries ballistic_coefficient as a field.
re-s4-p4 = At 60 km the arrival speed 7 963.3 falls to 7 963.3 - 469.5 = 7 493.8 m/s relative to the air, so q is 0.5 * 3.10e-4 * 7 493.8^2 = 8 704 Pa and the deceleration is 8 704 / 366.2 = 23.8 m/s^2.
re-s4-p5 = The heating proxy is the Sutton-Graves stagnation flux with the Earth coefficient: 1.83e-4 * sqrt(3.10e-4 / 2.0) * 7 493.8^3 = 9.59e5 W/m^2, which is 0.96 MW/m^2.
re-s4-p6 = mps-formula owns that flux as sutton_graves_heat_rate and its per-step twins reentry_heat_step and reentry_state_step, but none of the three has a C exit, so the host evaluates the one line itself and keeps the printout: the flux never touches the integration state.
re-s5-title = The landing burn
re-s5-p1 = Terminal speed at sea level is sqrt(2 * 9.80665 * 366.2 / 1.225) = 76.6 m/s, and that is what the last burn has to remove.
re-s5-p2 = A hover-slam sizes the thrust from the current state instead of a clock: at a 200 m trigger the required acceleration is 76.6^2 / (2 * 200) + 9.80665 = 24.5 m/s^2, and the mass flow that produces it is 5 982.0 * 24.5 / (300 * 9.80665) = 49.8 kg/s.
re-s5-p3 = Because the command is recomputed every step, extra drag makes the vehicle stop a little earlier, the law then asks for less, and the burn still ends at the datum with only the residual of one 0.5 s step; a fixed timer would instead overshoot or cut off high.
re-s6-title = The complete descent program
re-s6-p1 = Everything above is one C file that links the cdylib carrying both headers; the host computes only the watch line and the throttle, because the density, the drag force, the gravity and the burn are all engine calls.
re-s6-p2 = Expect the printed peak to sit near the 8.70 kPa and 0.96 MW/m^2 estimated at 60 km rather than on them, because drag has already taken speed by the time the capsule gets there, and the last line is the datum with the speed down to one step's residual.
rp-tag = // tutorial · rope
rp-title = Rope: pinned ends, a hanging load and a plank bridge
rp-desc = Build a rope from particles and distance constraints, pin both ends, hang a load in the middle, measure the sag and the strain that tells you the tension, and finish with a walkable plank bridge.
rp-intro = A rope is the smallest soft body that is still a structure: particles in a line, distance constraints between neighbours, and pinned ends. This page builds one by hand, chooses the solver, adds bending and self-collision, measures the sag and the tension through the edge read-back, and ends with a plank bridge carried by two sagging cables.
rp-s1-title = 1 · Particles, mass and the pinned flag
rp-s1-p1 = A particle is a point mass: position, velocity and inverse mass. softBodyAddParticle returns the new particle index or -1, and the mass argument has one condition: a free particle needs a finite mass greater than zero. A pinned particle is the exception described below.
rp-s1-p2 = Pinning is a property of the particle, not an extra joint: pass pinned as 1 and the particle becomes an anchor with infinite mass, and its mass argument is ignored rather than validated. This rope pins the first and last particle and leaves every particle between them free.
rp-s1-p3 = A soft body carries its own gravity: softBodyCreate takes the acceleration vector, the world's uniform gravity is not applied to soft bodies, and the vector given at creation is the one the rope falls under. A body built by softBodyBuildRope starts at zero, so call softBodySetGravity on it.
rp-s1-p4 = The one-call form is softBodyBuildRope: n particles on a uniform straight span, adjacent distance constraints, optional pin_start and pin_end, an optional closed loop and optional bending edges, and the body switched to XPBD. It is the same construction done here by hand, with a straight rest shape and one mass for every free particle.
rp-s2-title = 2 · The solver and the single step
rp-s2-p1 = A new soft body starts in MassSpring mode, and distance constraints belong to the XPBD path: set mode 1 with softBodyConfigureSolver before adding them. iterations is the projection count per step and must be greater than zero; compliance is the body default and must be finite and zero or more.
rp-s2-th1 = Choice
rp-s2-th2 = What it means
rp-s2-r1c1 = MassSpring, mode 0
rp-s2-r1c2 = The default. Edges are Hookean springs added with softBodyAddSpring, parameterised by stiffness and damping.
rp-s2-r2c1 = XPBD, mode 1
rp-s2-r2c2 = Edges are distance constraints added with softBodyAddDistanceConstraint, each with its own compliance; the position projection stays stable at a stiffness where a spring would need a much smaller time step.
rp-s2-r3c1 = Stepping
rp-s2-r3c2 = One solve per world step, run by worldStep for every soft body in the world. softBodyStepMassSpring and softBodyStepImplicit are reserved entries and report error code 5.
rp-s2-p2 = The mode is part of the body state and cheap to set: do it before the edges are added, because distance constraints are defined for the XPBD path and the body keeps the iterations and compliance those edges use. The solve after that is not per body: world_step runs the one soft-body solve for every body in the world.
rp-s2-p3 = The step itself is one call for the whole world, and dt must be in the range from above zero to one second; an out-of-range step is rejected and abiLastErrorCode names the reason. The body's own gravity is applied inside that same solve.
rp-s3-title = 3 · Edges and bending
rp-s3-p1 = A distance constraint joins two particles and caches the rest length from their distance at the moment it is added, so the layout is the rest shape: sixteen segments laid straight give a straight rope, which under rigid edges behaves like a bar rather than a hanging curve.
rp-s3-p2 = Bending is not a separate element. softBodyAddBending adds a distance constraint across the outer particles of a triple, rest length from the current spacing and compliance zero, so the same solve resists folding. To soften a crease, address that constraint by its insertion index with softBodySetDistanceConstraintCompliance.
rp-s3-p3 = Constraint indices are insertion order. Segment edges are added first, one per pair, so the first bending edge sits at NODES minus 1, and the loop retunes each bending edge at NODES minus 1 plus i. The setter changes the edge, not the body, so different edges can carry different softness.
rp-s3-p4 = Compliance zero is inextensible. A small positive value lets the edge stretch, which is what makes a sag and a strain reading possible at all, so the segments here use a small value and the bending edges a larger one.
rp-s4-title = 4 · A load, and the sag and tension read-back
rp-s4-p1 = In this scene the load is mass at one node: a particle's mass is fixed at creation and a pinned particle ignores it, so the heavy node is chosen when the particle is added. The middle node carries the load, and the two halves of the rope share it.
rp-s4-p2 = Sag is measured, not stored: read the particle positions and compare the deepest point with the height of the two pins. softBodyReadParticles returns the total particle count rather than the number written, so probe with a null output and capacity zero first, then size the buffers from the total.
rp-s4-p3 = Tension is published as strain. softBodyReadStress writes one value per edge, in the order of softBodyReadEdges: every spring first, then the distance constraints in insertion order, bending edges included. The value is current length minus rest length, divided by rest length: positive is a stretched, taut edge, zero is exactly at rest, and negative is compressed.
rp-s4-p4 = For a linear edge strain is proportional to tension, whose sign tells you taut from slack. The ABI does not report a force in newtons for an XPBD edge; the net spring force per particle is the MassSpring read-back (softBodyReadSpringForces), so on this rope the strain is the tension signal.
rp-s5-title = 5 · Self-collision and its radius
rp-s5-p1 = Self-collision treats every free particle as a sphere of the given radius: two particles closer than twice the radius are pushed apart along the line between them, except a pair already joined by a distance constraint, so a structural neighbour is never reported as a contact. Pinned particles are left out.
rp-s5-p2 = A uniform spatial hash does the broad phase, and the projection runs per iteration in both solver paths. radius must be greater than zero and the stiffness is a repulsion compliance where zero is hard; invalid values return false and leave self-collision off.
rp-s5-p3 = Size the radius from the spacing. On a rope with bending edges, the closest pair that no edge joins is three particles apart, so keep twice the radius below that distance; a larger radius pushes an unloaded rope apart on its own. Friction is a second call that must follow self-collision, with mu from zero to one, and softBodyClearSelfCollision removes the whole setting again.
rp-s6-title = 6 · The complete scene: a plank bridge
rp-s6-p1 = The bridge is the same pieces twice: two cables span the gap, each pinned at both ends and both laid out with a sag before the edges are added, so the rest shape is already a curve. The deck's weight is spread over the free nodes as particle mass, and every node takes part in the same solve.
rp-s6-p2 = Each plank is a kinematic body with a box collider. Copying its pose from the cable read-back every step is what makes the deck follow the sag: the planks are real colliders, so a character controller or a dynamic body stands on them, but a kinematic plank does not push its weight back into the cable. Deck weight belongs in the node mass, which is the channel into the solve.
rp-s6-p3 = The report at the end prints the sag and the peak edge strain. Run it twice with the deck mass halved to see both numbers move: the sag follows the mass and the load path, and the strain is the only tension signal this ABI publishes for an XPBD edge.
nav-tutorial-filters = Collision filtering
nav-tutorial-ragdoll = Ragdolls
nav-tutorial-rope = Ropes and anchors
nav-tutorial-granular = Granular debris
nav-tutorial-city = City disaster sandbox
nav-tutorial-reentry = Reentry and landing
nav-tutorial-perturbations = Orbital perturbations

ccd-tag = // tutorial · ccd
ccd-title = CCD and the fast projectile
ccd-desc = A 900 m/s bullet, a 20 mm wall, and the two switches that keep the bullet from crossing the wall between two steps.
ccd-intro = This chapter follows the continuous collision detection entries of the C ABI and their Java names: the per-body flag that turns a rigid body into a bullet, the world parameter that pays for the sweep, and the step call that spends it. The first section does the arithmetic of a missed wall, the middle sections switch CCD on and measure what it costs, and the last section closes with a complete bullet-versus-thin-wall scene.
ccd-s1-title = 1. One step, one wall, no sample
ccd-s1-p1 = The premise is a bullet at 900 m/s and a wall 0.02 m thick, with the world stepped at 1/60 s. Nothing in that setup is extreme by the standards of a game: the speed is a rifle round, the wall is sheet metal, and the step is the usual frame.
ccd-s1-p2 = If the solver kept that speed, the bullet would cross 900 divided by 60, or 15 m, in one step. The wall is 0.02 m thick, so the step covers 750 wall thicknesses. Crossing one wall at 900 m/s takes 0.02 divided by 900, or 22.2 microseconds.
ccd-s1-p3 = The solver does not keep it: a speed cap clamps a body to 400 m/s, so one 1/60 s step integrates at most 400 divided by 60, or 6.667 m. That is still 333 wall thicknesses, so without CCD the wall is crossed inside one step either way, and the step ends with the bullet on the far side.
ccd-s1-p4 = A discrete narrow phase only looks at the pose at the start and the pose at the end. Both are outside the wall, so no pair is generated, no contact is solved, and the wall is never sampled. Tunnelling is not a small numerical error; it is a whole interaction that the frame never sees.
ccd-s2-title = 2. The two switches
ccd-s2-p1 = CCD has two independent controls, and they are not aliases. The world parameter ccd_substeps is the budget: while it is non-zero, every fast dynamic body already sweeps fixed colliders. The per-body flag turns that body into a bullet, which also sweeps kinematic and dynamic targets. A fixed wall is covered by the budget alone; a moving target needs the flag as well.
ccd-s2-th1 = Entry
ccd-s2-th2 = What it does
ccd-s2-r1c2 = Marks one body as a bullet: the sweep covers kinematic and dynamic targets as well as fixed geometry. Returns false for a null world or a dead handle and leaves the reason in the error slot.
ccd-s2-r2c2 = The byte-returning C twin of the same call. It answers 1 on success and 0 on failure; the JNI wrapper already publishes the Java boolean form, so Java uses rigidBodyEnableCcd.
ccd-s2-r3c2 = Reads the flag stored on the body, so the dedicated call and the generic property channel both show up. Returns 1 when on; 0 means off or failed, and the error slot tells the two apart.
ccd-s2-r4c2 = Writes the timestep, the solver iteration count and the CCD budget in one call. The timestep must be above zero and at most 1 s, iterations 1 to 255, budget 0 to 255; a budget of 0 turns every CCD sweep off.
ccd-s2-r5c2 = The world-wide switch. The binary arguments accept only 0 and 1; enable_ccd at 0 also zeroes the effective budget and clears the flag on every existing body. At 1 it makes every existing body a bullet, and bodies inserted later keep their builder state until the next call.
ccd-s2-p2 = The generic property channel also reaches the same flag: RIGID_BODY_PARAM_ENABLE_CCD is property number 0 of rigid_body_set_param. The JNI surface publishes no wrapper for it, so from Java use rigidBodyEnableCcd and rigidBodyGetCcdEnabled.
ccd-s2-p3 = worldSetIntegrationParameters stores dt as well as the budget, but each worldStep call overwrites dt with its own argument, so the value that survives is the substep budget. Pass the step length anyway so both calls agree on the timestep.
ccd-s3-title = 3. Spending the budget in the step
ccd-s3-p1 = ccd_substeps is the number of impact intervals a step may split itself into, bounded by 0 and 255, and it is 4 on a new world. Zero does not mean no substeps; it disables every CCD sweep, including the automatic sweep of fast dynamic bodies against fixed colliders. With more than one interval, the step first finds the earliest impact and shortens its interval to that impact before re-solving.
ccd-s3-p2 = The clamp is a pose change only. The CCD pass writes the pose at the time of impact and leaves the velocity untouched, so the next step still starts with the incoming speed and the residual motion is resolved by the solver's speculative contacts.
ccd-s3-p3 = worldApplyRuntimeSettings is the blunt instrument: at 1 it makes every existing body a bullet, and bodies inserted later keep their builder state until the next call; at 0 it clears every flag and zeroes the effective budget. Lowering ccd_substeps to 0, by contrast, keeps the per-body flags, so raising the budget later restores the sweep for the same bullets. Use the world call for a global on or off, and the per-body call plus the budget for a single projectile.
ccd-s4-title = 4. What the sweep costs
ccd-s4-p1 = Measure it on the scene, not from a constant. Build the same bullet and wall twice, once with four substeps and the bullet flag, once with the budget at zero, and time only worldStep in both. Resetting the shot each frame keeps every step identical and stays outside the timed region, so the difference is the CCD work and the contact it creates, not the flight distance.
ccd-s4-p2 = The number that matters is the difference between the two averages, and it grows with the number of fast bodies and the number of targets near their path, not with ccd_substeps alone. Four substeps on one bullet against one wall is cheap; the same count on a hundred projectiles crossing a dense scene is not. Repeat the run several times and compare medians before drawing a conclusion.
ccd-s4-p3 = The internal split is available too: worldGetPipelineTimings writes seven values, and the sixth is the CCD stage. The JNI manifest forwards no profiler feature, so in a default build of the library those seven values stay zero; use the wall clock above unless the core was built with the profiler on.
ccd-s5-title = 5. What CCD does not fix
ccd-s5-p1 = CCD is a motion clamp for dynamic bodies, not a general repair. Four cases sit outside it, and each one has the same symptom: something passes through something else.
ccd-s5-li1 = Extremely thin geometry at extreme speed. The sweep is a contact test with the world's allowed linear error, 0.005 m at unit scale, and a budget of at most 255 intervals. A mesh-like collider is never swept as the moving shape, only as a target, and geometry drawn far below the error is below the resolution the solver works at. Keep the projectile convex and the wall at 0.02 m or more.
ccd-s5-li2 = Sensors. A sensor never blocks the shot. When collision events are active on either collider and neither the start nor the clamped end pose overlaps, the sweep records the crossing as one Started and one Stopped intersection event, and the projectile keeps its motion. A sensor never produces a contact-force event.
ccd-s5-li3 = Queries. A query answered between steps reads the pose the step left behind; it does not replay the swept path. A region query cannot recover a bullet that is already past its box, and a ray cast is its own test with its own range, not a CCD pass.
ccd-s5-li4 = Teleports. Setting a translation moves the body without a sweep; only the motion the solver integrates is continuous. A respawn or a kinematic snap can still put a body on the far side of a wall.
ccd-s5-p2 = For this scene the safe configuration is narrow: a convex bullet, a wall at 0.02 m, four substeps, collision events on if a sensor must notice the shot. With those, the readback is the proof: x stops short of the wall with the budget, and lands beyond it without.
ccd-s6-title = 6. The complete scene
ccd-s6-p1 = The complete scene builds the bullet and the wall, sets the budget to four and enables the bullet flag, fires once, then resets the same shot with the budget at zero. Both positions are read back with rigidBodyGetTranslationOut; the wall face is at x = 3.99, so the first line belongs on the near side of that number and the second on the far side.
ccd-s6-p2 = The two printed x values are the whole result: short of 3.99 with CCD, past it without. If the first is not short, the budget is not in effect; if the second is not past, the shot never had the speed, or the wall is not where the scene put it.
hd-tag = // tutorial · hail damage
hd-title = Hail damage statistics: a row of panels under a hail cell
hd-desc = A hail cell over four fracture-mesh panels; per-panel damage, a threshold break, a damage ratio averaged over time, and the small fragments handed to a DEM body.
hd-intro = This chapter turns the hail source into a measured damage experiment. One disasterAddHail cell covers a row of four fracture-mesh panels; fractureMeshBodyEnableImpactDamage makes worldStep accumulate the solver contact impulse each panel exchanges with the ground; fractureMeshBodyGetImpactDamage reads the ledger back; the ratio against the threshold is the panel's damage state. The stone's mass, terminal speed and impulse come from hail_mass, hail_terminal_velocity and hail_impulse in mps-formula, and the accumulation has the linear shape of Miner's rule in the material chapter. When a panel breaks, fractureMeshBodyLinkGranularDebris sends its small Voronoi pieces into a DEM body.
hd-s1-title = 1. The panels and the hail cell
hd-s1-p1 = The row is four 2 m by 3 m glass panels, 8 cm thick, laid flat on a static ground slab. Each panel is one fracture mesh body cut by 12 by 18 Voronoi seeds, so it starts as a single rigid body with one cuboid collider and carries 216 fragments for later. The world is created with zero gravity: the only contact impulse in the ledger is then the hail load the ground has to cancel, not the panels' own weight.
hd-s1-p2 = fractureMeshBodyEnableImpactDamage takes the per-body scale and threshold. The scale converts each newton-second of solver contact impulse into damage, and the threshold is the value at which the body fractures. This scene uses a scale of 0.0001 damage per newton-second and a threshold of 1.0, so 10,000 newton-seconds of contact impulse exhaust a panel. The header's name is enable, not set: the pair is installed once and enabling again overwrites it; there is no disable call, and a huge threshold is the documented way to neutralize an enabled body.
hd-s1-p3 = disasterAddHail registers the cell last. Its radius of 7.5 m covers the whole row, its intensity of 100 is the expected impacts per square metre of reference area per second, and its stone radius of 0.03 m is a 6 cm stone. The reference area passed to disasterApplyForces is 6.0 square metres, the top face of one panel, so the expected count is the same for every panel: 10 impacts per frame at 1/60 s.
hd-s2-title = 2. What one stone carries
hd-s2-p1 = The hail path does not take a stone speed from the caller. For every stone it computes the mass from the ice density of 917 kg/m3, the terminal velocity from quadratic drag with a fixed drag coefficient of 0.47, and the impulse as mass times that speed. The air density is the value passed to disasterApplyForces, so 1.225 kg/m3 at sea level gives the numbers in the table.
hd-s2-t-h1 = Quantity
hd-s2-t-h2 = Value from the formulas
hd-s2-t-r1c1 = Stone radius
hd-s2-t-r1c2 = 0.03 m, a 6 cm stone
hd-s2-t-r2c1 = Stone mass
hd-s2-t-r2c2 = 0.1037 kg, from 4/3 pi r cubed times 917 kg/m3
hd-s2-t-r3c1 = Terminal speed
hd-s2-t-r3c2 = 35.35 m/s, from the square root of 8 times ice density times g times r, over 3 times air density times 0.47
hd-s2-t-r4c1 = Impulse per stone
hd-s2-t-r4c2 = 3.666 N s, mass times terminal speed
hd-s2-t-r5c1 = Energy per stone
hd-s2-t-r5c2 = 64.8 J, one half mass times speed squared
hd-s2-t-r6c1 = Expected impacts per panel per frame
hd-s2-t-r6c2 = 10, intensity times 6 square metres times 1/60 s
hd-s2-t-r7c1 = Damage per frame
hd-s2-t-r7c2 = 0.00367, the expected impulse 36.66 N s times the scale 0.0001
hd-s2-t-r8c1 = Frames to the threshold
hd-s2-t-r8c2 = 273 at the expected count, about 4.6 s of hail
hd-s2-p2 = One impact transfers 3.67 newton-seconds. The lateral scatter is at most 15 percent of that impulse in each horizontal direction and the vertical part is downward, so a level panel takes almost the full momentum. Kinetic energy is 64.8 joules per stone, and because every stone has the same radius every impact has the same energy and the same impulse; the energy is the impulse times half the terminal speed.
hd-s2-p3 = The terminal speed uses the formula's standard gravity, not the world's gravity: setting the world gravity to zero only removes the weight term and does not slow the stones. The hail path fixes the drag coefficient at 0.47 internally; the drag_coefficient passed to disasterApplyForces acts on wind drag only. An air density of 0 also falls back to the sea-level 1.225 kg/m3.
hd-s3-title = 3. The ledger and the read-back
hd-s3-p1 = The accumulator runs inside worldStep, after the solver has written this step's contact impulses. For every contact pair whose collider belongs to an enabled, not yet fractured mesh body, the pair's total impulse magnitude is added once, times the body's scale. Two mesh bodies in one pair both accumulate; a self-contact counts once. Only the magnitude enters, so the direction of the load is lost and the ledger is a scalar.
hd-s3-p2 = fractureMeshBodyGetImpactDamage writes one f64 and returns true; the read is always allowed, including after the body has fractured, when the value stays at the level it had at the trigger. fractureMeshBodyIsFractured answers the state separately, and the pair is how a host distinguishes a body that has just crossed the threshold from one that has not.
hd-s3-p3 = A panel that is not touching anything accumulates nothing, however much hail lands on it. The hail force is delivered through the force pipeline and only becomes damage when the panel passes it on as a contact impulse. This is why the scene lays the panels on the ground and why the zero-gravity world keeps the ledger clean: the panel must be in contact, and with gravity off the ground reaction is the hail load alone.
hd-s3-p4 = The damage value is not clamped at the threshold. A frame can add more than the remaining margin, and the stored value is whatever the sum reached; the ratio read afterwards can therefore be slightly above 1.0. The fractured flag is the authoritative state. The two counters of disasterApplyForces split by cause: out_body_count counts bodies that took wind force, zero in a hail-only world; out_impact_count counts hail impulses across every body and cell, forty per frame at the expected count before the first break.
hd-s4-title = 4. Aggregating the row over time
hd-s4-p1 = The per-panel ratio is the damage divided by the threshold. With the scale and the expected count of this scene the ratio rises by about 0.0037 per frame and 0.22 per second before a break, then freezes at the trigger-time value. Averaging the four ratios gives one number for the row; counting fractureMeshBodyIsFractured gives the number of panels lost.
hd-s4-p2 = The accumulator has the same additive shape as Miner's rule in the material chapter: one term per event, summed into a normalized total where 1.0 is failure. In Miner's rule the term is the cycle ratio n over N; here it is the contact impulse times a caller scale. The stone's kinetic energy is not read by the accumulator, but it is the same stone mass and terminal speed that set both the energy and the impulse, so the energy per newton-second is fixed at half the terminal speed, 17.67 m/s.
hd-s4-p3 = Read the statistics after worldStep, never before: the impulse of the frame is written by the step, and the counters and the damage then describe the same frame. After the first panel breaks its id keeps answering the read-back, but its damage no longer moves; the row average saturates as the remaining panels break.
hd-s5-title = 5. From fragments to grains
hd-s5-p1 = A fracture replaces the panel with its fragment bodies. Without a debris link every fragment is a rigid body. fractureMeshBodyLinkGranularDebris names a granular body and a size threshold in metres; at trigger time each fragment whose largest half-extent is below that threshold becomes one DEM grain at the fragment's world centre with the source body's linear velocity, and the larger pieces stay rigid.
hd-s5-p2 = The 216 cells of this cut are about 17 cm on a side, so their largest half-extent is about 0.083 m. A threshold of 0.12 m therefore sends all of them to the granular body, and softGranularParticleCount shows the jump. Grain mass and radius are caller choices, 0.0005 kg and 0.02 m here, and are not derived from the fragment volume.
hd-s5-p3 = The link is checked at trigger time, not at link time: a granular body destroyed before the panel breaks makes the spawn fall back to rigid fragments without an error. Pass -1 as the Java granular id to unlink; the remaining arguments are then ignored. Link every panel before the hail starts, because a panel that has already fractured cannot be re-routed.
hd-s6-title = 6. The complete damage scene
hd-s6-p1 = One program: a zero-gravity world, the ground, the DEM body, four Voronoi panels with impact damage enabled and debris links in place, one hail cell, 600 steps of 1/60 s, and a statistics line every second. A panel is broken by the accumulator, not by a manual trigger.
hd-s6-p2 = The expected break is near 4.6 s; the exact frame moves with the deterministic splitmix64 counts, and the print shows the measured frame. Raise intensity or the scale to break earlier, lower the threshold, or increase the stone radius to make every impact heavier; the ledger arithmetic is the same.
ju-tag = // tutorial · Jupiter gravity assist
ju-title = Jupiter's gravity assist: a heliocentric flyby
ju-desc = A complete heliocentric flyby on mps-cosmos: the Sun's field as a point mass, Jupiter as a moving gravity source on a circular orbit at 5.2 AU, and a probe that arrives with the Hohmann transfer's v_inf, swings past the planet, and has its relative speed, deflection and heliocentric speed read back at two crossings of a fence and checked against the formula layer.
ju-intro = This chapter swings one probe past Jupiter in heliocentric coordinates and keeps every number attributable: the formula layer first computes the transfer, the impact parameter, the deflection and the energy gains as analytic values; a world then puts the Sun at the centre and Jupiter on a moving 5.2 AU orbit; and a fence at 2.0e9 m reads the relative speed, the deflection and the heliocentric speed back, each subtracted from its analytic value. The last section is the complete program.
ju-s1-title = 1. The heliocentric geometry and the analytic budget
ju-s1-p1 = The budget is a Rust block because the formula layer lives in mps-formula: hohmann_transfer gives the two burns and the transfer time from 1 AU to 5.2 AU, kepler_period gives Jupiter's period and the departure phase, and hill_sphere_radius gives the range in which Jupiter's pull beats the Sun's tide. 5.2 AU is not invented: the table's only statement of Jupiter's orbit is the 5.2 divisor inside solar_pressure_constant, and AU turns it into 7.779089e11 m.
ju-s1-p2 = With r1 = 1.495978707e11 m, r2 = 7.779089e11 m and mu = 1.3271244004193938e20 m^3/s^2 the numbers are: Jupiter's circular speed 13 061.45 m/s, the departure burn 8 791.02 m/s, the arrival speed 7 418.41 m/s and the relative speed v_inf = 5 643.05 m/s, which is Jupiter's circular speed minus the arrival speed and also the Hohmann budget's delta_v2; the transfer takes 86 124 103.5 s = 996.807 d = 2.7291 yr, Jupiter's period is 374 211 547.4 s = 11.8580 yr, the departure phase is 97.147 deg, the Hill radius is 5.3108e10 m and Jupiter's mass is 1.89812e27 kg. Every one of these is analytic.
ju-s1-p3 = The encounter is set by one aim radius: a closest approach of 1.0e8 m, which is 1.3988 Jupiter equatorial radii and 1.4958 polar radii, gives the hyperbolic eccentricity e = 1 + r_p v_inf^2 / mu_J = 1.025136, the deflection delta = 2 asin(1 / e) = 154.5717 deg, the impact parameter b = r_p sqrt(1 + 2 mu_J / (r_p v_inf^2)) = 8.9759e8 m, the periapsis speed sqrt(v_inf^2 + 2 mu_J / r_p) = 50 651.50 m/s and the largest possible speed change 2 v_inf sin(delta / 2) = 11 009.36 m/s.
ju-s1-p4 = The heliocentric change adds Jupiter's 13 061.45 m/s to the deflected relative velocity: 7 418.41 m/s before the flyby and 18 318.77 m/s after it, a gain of 10 900.37 m/s; the specific energy rises from -1.4309e8 J/kg to -2.8128e6 J/kg, so one flyby hands a 1 000 kg probe 1.4027e11 J and leaves it on a 2.3591e13 m = 157.694 AU semi-major axis. At the fence the numbers are a second set: at 2.0e9 m the relative speed is 12 590.89 m/s, which is 2.231222 times v_inf, the deflection is 145.7028 deg, the heliocentric speed runs from 1 098.20 to 24 786.49 m/s and the fence gain is 23 688.29 m/s. Both sets are analytic; the whole difference is the well.
ju-s2-title = 2. The world: the Sun at the centre, Jupiter as a moving source
ju-s2-p1 = The C host cannot include both published headers: rigid_body.h and cosmos.h each define struct Bool and only struct Vec3 carries an include guard, so the program below includes cosmos.h alone and the formula layer is shown from Rust above. The formula layer is still reachable from here: cosmos_hohmann_departure_velocity runs hohmann_transfer and applies delta_v1 along the velocity it is given, cosmos_mean_motion returns n = sqrt(gm / a^3), and cosmos_hill_radius_for calls hill_sphere_radius.
ju-s2-p2 = The budget this fragment prints must equal the Rust block: departure burn 8 791.02 m/s, Jupiter 13 061.45 m/s, arrival 7 418.41 m/s, v_inf 5 643.05 m/s, transfer time 86 124 103.5 s and departure phase 97.147 deg, then e = 1.025136, deflection 154.5717 deg, impact parameter 8.9759e8 m, periapsis speed 50 651.50 m/s, largest gain 11 009.36 m/s and departure speed 18 318.77 m/s. They differ in one place only: the Rust block takes v_inf from delta_v2 while the C fragment computes the arrival speed with the vis-viva equation, and the two agree at the printed precision.
ju-s2-p3 = The world holds three things: set_central_body names the Sun for the diagnostics and the Hill radius, add_celestial with degree 0 registers the Sun's field (the Sun is at the origin, so that anchor is right), and two bodies go in through insert_body_as_gravity_source. Jupiter has to move: it is placed at 5.2 AU with the circular speed 13 061.45 m/s and the mass JUPITER_GM / G = 1.89812e27 kg, so gm_from_mass returns exactly the table's GM. cosmos_hill_radius_for answers 5.3108e10 m, the number hill_sphere_radius gave above.
ju-s2-note = Id 6 of add_celestial is not the way in: a celestial source is registered at the origin and no cosmos entry moves one, so Jupiter's GM would sit on the Sun and the probe would feel a Jupiter at the Sun's position. A moving pull has exactly one spelling here: the planet itself inserted as an n-body source.
ju-s3-title = 3. Targeting: the impact parameter and the closest approach
ju-s3-p1 = Targeting is handing the impact parameter to the transfer: the probe must arrive 8.9759e8 m off Jupiter with a relative speed of v_inf = 5 643.05 m/s so that the closest approach lands on 1.0e8 m. The asymptote cannot be placed at the fence directly: at 2.0e9 m the relative speed is already 12 590.89 m/s because the well contributes the 2 mu_J / r term, and 4.4345 deg of the deflection has already happened, so the angle between the two fence velocities is 145.7028 deg rather than the asymptote's 154.5717 deg.
ju-s3-p2 = The fence state is a point on the hyperbola, not a point on the asymptote: the probe enters at true anomaly -151.2476 deg, so its position sits at 106.0383 deg and its velocity at -85.5655 deg, neither of them on an axis. The arithmetic is one rotation: put the asymptote on -y and every other angle follows from e, the true anomaly and the flight-path angle.
ju-s3-p3 = The inserted state is therefore position (7.773564e11, 1.922154e9) m and velocity (973.51, 508.25) m/s, a heliocentric speed of only 1 098.20 m/s: at the fence the probe is still near the top of Jupiter's well. The Sun's tide along that leg is 1.1277e-6 m/s^2, which over 236 178.5 s displaces the arc by 3.1451e4 m, 3.5e-5 of the impact parameter, so the closest approach still lands near 1.0e8 m.
ju-s4-title = 4. The encounter and its read-back
ju-s4-p1 = The loop does three things: step, read the probe's and Jupiter's position and velocity, and form the relative vector. It records the relative speed, the heliocentric speed and both directions on the way in, keeps the minimum distance, and records them again on the way out before stopping. The fence-to-fence flight time comes from the hyperbolic Kepler equation: 236 178.5 s, which is 23 618 steps of 10 s; the periapsis timescale r_p / v_p = 1 974.3 s is 197 steps, so the 10 s cap is enough here.
ju-s4-p2 = The read-back has to land on three analytic values: the relative speed at both fences must be 12 590.89 m/s, fixed by the 2 mu_J / r term, which is why v_inf comes back as 5 643.05 m/s both times; the angle between the two relative velocities must be 145.7028 deg; and the heliocentric speed must run from 1 098.20 to 24 786.49 m/s, a gain of 23 688.29 m/s. cosmos_eccentricity_vector also turns the measured relative state back into an eccentricity vector: magnitude 1.025136, pointing at a periapsis at -102.7141 deg, exactly the aim.
ju-s4-p3 = The asymptotic numbers are not a state but a limit: push the same formulas to infinity and the deflection becomes 154.5717 deg while the gain becomes 10 900.37 m/s. The program prints both sets because they answer two different questions: the fence numbers say whether the integrator and the model agree, and the infinity numbers say what the flyby actually bought.
ju-s5-title = 5. What the integration does and does not conserve
ju-s5-p1 = Jupiter is a monopole here. The n-body source that insert_body_as_gravity_source registers is a pure point mass with a = G M r / r^3, so the table's J2 = 1.4736e-2 and J4 take no part: at 1.4 equatorial radii the J2 term would be 1.1298e-2 of the monopole, and that is the size of what is missing. The read-back compares against the same model, so the difference cannot masquerade as an error.
ju-s5-p2 = Energy is not conserved, and must not be. The integrator is mode 2 = Yoshida4, a three-stage composite leapfrog of fourth order, whose per-step energy error on a conservative force is about 1e-14 and stays a bounded oscillation rather than a drift; but the probe's heliocentric specific energy has to change, by 1.4027e8 J/kg in one flyby, which is the whole point. The fence reading is larger, half of 24 786.49 squared minus 1 098.20 squared, because both ends are still inside the well.
ju-s5-p3 = Momentum is exchanged only in pairs. Both bodies are registered as gravity sources, so the force between them is exactly equal and opposite; the probe's GM is only 6.6743e-8 m^3/s^2, so its effect on Jupiter is negligible, but the bookkeeping is right. The Sun's pull is external and differs between the two bodies, and the fixed Sun absorbs the difference. The program therefore does not print momentum conservation; it prints the quantity that really holds.
ju-s5-p4 = Angular momentum about the Sun is conserved: the Sun's pull is central, the pair's force is internal, the total torque is zero, and a symplectic integrator keeps the quantity to roundoff in a rotation-symmetric field. The program prints L_pair at both fences and it is one number; L_probe in the same line is a different number, with every bit of its change happening between the fences.
ju-s5-p5 = What the model does not do is worth listing too: the Sun is fixed, so it never takes the reaction; Jupiter is a point mass, so its flattening is absent; 10 s is the ABI cap and the strong-field part near Jupiter is only 197 steps; and no perturbation was ever enabled, so there is no drag and no light pressure. None of the four breaks the read-back, but each one is a layer between it and the truth.
ju-s6-title = 6. The complete program
ju-s6-p1 = The complete program is the four fragments in order, and the declarations take effect in that order: budget and Jupiter, aim and insert, the encounter loop and the read-back, and the angular-momentum check. It includes cosmos.h only, destroys the world on the success path and returns 1 at the first check that fails.
ju-s6-p2 = Two experiments are worth running: move R_PERI to 2.0e8 m and the deflection shrinks while the impact parameter and the periapsis speed grow and the gain falls; raise R_FENCE and the fence numbers walk toward the asymptotic ones, but the Sun's tide starts moving the periapsis first. The budget is analytic and stays put; only the measured numbers move.
sp-tag = // tutorial · attitude
sp-title = Spin stabilisation and attitude control
sp-desc = A cosmos satellite is given a spin, left alone to show what a torque-free rigid body does with it, damped with angular damping, kicked with an angular impulse, and finally flown as a spin-stabilised observation satellite that keeps a target on its boresight while the spin is commanded away.
sp-intro = This page uses the three additive spin entries of cosmos.h, cosmos_body_set_angvel, cosmos_body_add_torque_impulse and cosmos_body_angvel_out, together with the builder's angular damping and the shared-memory command ring. Every name is the header's and every number is derived from a formula the header states.
sp-s1-title = Give it a spin, then leave it alone
sp-s1-p1 = cosmos_satellite_builder takes a mass and a radius and derives one scalar inertia, two fifths of the mass times the radius squared, which it applies to all three body axes.
sp-s1-p2 = cosmos_body_set_angvel then replaces the whole angular-velocity vector, in world axes and in radians per second.
sp-s1-t1-h1 = body
sp-s1-t1-h2 = inertia (kg*m^2)
sp-s1-t1-h3 = derivation
sp-s1-t1-r1c1 = 500 kg, radius 2 m
sp-s1-t1-r1c2 = 800
sp-s1-t1-r1c3 = 0.4 * 500 * 2^2
sp-s1-t1-r2c1 = 1000 kg, radius 1 m
sp-s1-t1-r2c2 = 400
sp-s1-t1-r2c3 = 0.4 * 1000 * 1^2
sp-s1-t1-r3c1 = 500 kg, radius 0 m
sp-s1-t1-r3c2 = 0.001
sp-s1-t1-r3c3 = the radius <= 0 fallback
sp-s1-p3 = A spin of 1 rad/s on the 800 kg*m^2 body is 800 kg*m^2/s of angular momentum, and it turns once every 6.2832 s.
sp-s1-p4 = Nothing in a default world applies a torque: gravity enters as a field acceleration at the centre of mass, and the perturbation torques, the tidal despinning torque among them, stay off until a body enables them.
sp-s1-p5 = So the spin stays exactly as the setter wrote it, and a step advances the attitude by exp(w dt) about the world axis.
sp-s1-p6 = An isotropic tensor also removes the precession and nutation a real asymmetric satellite would show, because the torque-free Euler equation w-dot = I^-1 (L x w) collapses when I is one scalar: L stays parallel to w and w-dot is zero.
sp-s1-p7 = A build from these headers cannot show that motion: cosmos_satellite_builder takes only a mass and a radius, and no cosmos_builder_* setter writes inertia.
sp-s1-p8 = The one principal inertia the ABI does publish is cosmos_flight_set_principal_inertia, additive in ABI revision 7, and it lives on a flight controller, where it divides the body-frame moment of a trim residual and never touches the rigid body's own tensor.
sp-s2-title = Damping the spin down
sp-s2-p1 = cosmos_builder_set_angular_damping sets the rate on the builder, and the ring's command 11 sets the same value at run time; both refuse a negative rate.
sp-s2-p2 = The step applies damping implicitly, dividing the spin by one plus dt times the rate, which is the form rapier itself uses and which can never overshoot into a negative spin.
sp-s2-p3 = The half-life is therefore ln 2 over the rate for a small rate, and this table uses the 0.25 s step of the scene below.
sp-s2-t1-h1 = damping rate (1/s)
sp-s2-t1-h2 = factor per 0.25 s step
sp-s2-t1-h3 = half-life
sp-s2-t1-r1c1 = 0
sp-s2-t1-r1c2 = 1
sp-s2-t1-r1c3 = never
sp-s2-t1-r2c1 = 0.02
sp-s2-t1-r2c2 = 0.995025
sp-s2-t1-r2c3 = 34.7 s
sp-s2-t1-r3c1 = 0.1
sp-s2-t1-r3c2 = 0.975610
sp-s2-t1-r3c3 = 7.0 s
sp-s2-p4 = The builder setter is the body definition, while command 11 carries the rate in its first argument and is rejected with ERR_INVALID_ARGUMENT when that argument is negative.
sp-s2-p5 = A rate is a decay clock, not a control loop: it cannot see that a pointing direction is being lost, and it keeps acting long after the spin should have stopped.
sp-s3-title = Kicking it with an angular impulse
sp-s3-p1 = cosmos_body_add_torque_impulse takes newton metre seconds and adds the inverse-inertia-scaled impulse to the spin the body already has, which is exactly the relation rapier uses for its own torque impulse.
sp-s3-p2 = That is the whole difference from the setter: the setter replaces the spin, and the impulse composes with it.
sp-s3-t1-h1 = impulse (N*m*s)
sp-s3-t1-h2 = change in spin (rad/s)
sp-s3-t1-h3 = spin after a 1 rad/s start
sp-s3-t1-r1c1 = 80
sp-s3-t1-r1c2 = 0.1
sp-s3-t1-r1c3 = 1.1
sp-s3-t1-r2c1 = 400
sp-s3-t1-r2c2 = 0.5
sp-s3-t1-r2c3 = 1.5
sp-s3-t1-r3c1 = 800
sp-s3-t1-r3c2 = 1.0
sp-s3-t1-r3c3 = 2.0
sp-s3-p3 = The ring's command 1 is the continuous form: it carries a torque in newton metres, the step caches it per body, and the attitude takes it in as inverse inertia times torque times dt.
sp-s3-p4 = The setter, the impulse and the read-back are additive in ABI revision 4: cosmos_body_set_angvel, cosmos_body_add_torque_impulse and cosmos_body_angvel_out were added without changing one existing signature, so a host built against a revision 3 header still loads and simply cannot call them.
sp-s4-title = From Java: builder damping and the command ring
sp-s4-p1 = MPSNative publishes the builder setter as cosmosBuilderSetAngularDamping and the arena as cosmosWorldCreateSharedArena.
sp-s4-p2 = It publishes no spin setter and no angular-impulse entry for a cosmos body, so a Java host writes the ring itself: command 14 carries the angular velocity, command 5 the angular impulse, and command 11 the damping rate.
sp-s4-p3 = The ring base is a u64 at header offset 96, the protocol version sits in flags bits 16 to 31, one slot is 64 bytes with the type at 0 and the body index at 4, and the write count at offset 44 publishes.
sp-s4-p4 = The body field is an arena body index, not a handle, and the counter at offset 124 is what to check: a batch written without the protocol declaration is rejected whole with ERR_UNSUPPORTED.
sp-s5-title = The complete scene: spin-stabilised pointing, then a commanded despin
sp-s5-p1 = The observation satellite points its boresight along body +z and takes its spin about that same axis, so the boresight is parallel to the angular momentum and spinning the body does not move the target.
sp-s5-p2 = The despin loop reads the world-axis spin every step and applies its impulse along minus that vector, so the torque has no component off the spin axis and the pointing direction stays where it was.
sp-s5-p3 = A gain of 0.5 per second at a 0.25 s step removes an eighth of the spin per step, so 1 rad/s becomes 0.263076 rad/s after ten steps and 0.000194 rad/s at step 64.
sp-s5-p4 = The pose comes from one cosmos_world_dynamic_body_snapshot call, seven doubles per body with the quaternion in i, j, k, w order, and the boresight is the third column of the rotation matrix.
sp-s5-p5 = The number to watch is the pointing error: it holds at zero degrees while the spin falls from 1 rad/s to 0.000194 rad/s, which is what spin stabilisation buys and what a torque aimed off the spin axis would throw away.
tr-tag = Tutorial · Tearing
tr-title = Soft-body tearing: the strain threshold and the topology a break leaves behind
tr-desc = Set a breaking strain on a cloth sheet, pull until the strands snap, then look at what the particles, the constraints and the faces each become.
tr-intro = This chapter follows soft_body_set_tear_strain and its Java name softBodySetTearStrain through the full semantics of soft-body tearing: the test uses strain rather than length, only structural edges break, the break happens at the top of every step, and not a single particle is removed. The code pulls a 12 x 10 sheet past the threshold, reads the post-tear topology back through soft_body_read_edges, soft_body_read_triangles and soft_body_read_stress, and closes by contrasting the same mesh under a ductile material and a brittle one.
tr-s1-title = 1. The threshold is strain, not length
tr-s1-p1 = The value passed to soft_body_set_tear_strain is a strain: current edge length minus rest length, divided by rest length. The rest length is recorded from the particle spacing at the moment the edge is added, so 0.25 means 25 % longer than rest, independent of how long the sheet itself is. Compression is a negative strain and never triggers a break; only the stretched side snaps.
tr-s1-p2 = The test runs at the top of every step: any structural edge (an XPBD distance constraint or a MassSpring spring, both are checked) whose strain is strictly greater than the threshold is dropped; an edge exactly at the threshold survives, so the threshold is the largest stretch allowed rather than a guaranteed break point. A triangle face decides nothing itself: it is deleted once it has lost any one of its edges, which is why the surface stops drawing the hole.
tr-s1-t-h1 = Topology element
tr-s1-t-h2 = What the tear does to it
tr-s1-r1c1 = Particle
tr-s1-r1c2 = Not tested and never removed; its index and the particle count are exactly the same before and after a tear.
tr-s1-r2c1 = XPBD distance constraint (including bending diagonals)
tr-s1-r2c2 = Removed whole once its strain exceeds the threshold; a bending edge is a distance constraint too, so bending can snap as well.
tr-s1-r3c1 = MassSpring spring
tr-s1-r3c2 = Judged by the same strain and removed the same way; both edge kinds are checked in the same pass.
tr-s1-r4c1 = Triangle face
tr-s1-r4c2 = Not judged on its own; losing any one of its three edges deletes the whole face.
tr-s1-p3 = The edit is topology only, not solver state: no impulse is added at the moment of the break and the released elastic energy does not become velocity, so how the sheet moves afterwards is decided entirely by the surviving edges and gravity. Particles, particle indices and the soft-body id are untouched, so the particle count reads the same before and after a tear.
tr-s2-title = 2. The switch, the invalid values and the criterion
tr-s2-p1 = The signature is soft_body_set_tear_strain(world, id, strain_to_break, enabled), and softBodySetTearStrain(long world, int id, double strainToBreak, int enabled) on the Java side. Tearing is on only when enabled is non-zero and the threshold is positive; enabled equal to 0 turns tearing off, the threshold is then ignored and the call still succeeds; a threshold of zero or below is treated as invalid and likewise only turns tearing off instead of tearing everything apart on the first step.
tr-s2-p2 = The return value is a boolean: true on success, including both disabling and an ignored non-positive threshold; false for an unknown id or a null world; a non-finite threshold returns false with an invalid-argument error and leaves the previous setting in place.
tr-s2-p3 = A soft body holds one tear criterion at a time: soft_body_set_tear_stress switches to an axial-force threshold, soft_body_set_tear_energy to a strain-energy threshold, and soft_body_set_tear_strain back to a strain threshold; the last call replaces the previous one instead of stacking. All three are complemented by soft_body_tear_now, or softBodyTearNow on the Java side, which runs one pass immediately without advancing time.
tr-s3-title = 3. Pulling the sheet until it breaks
tr-s3-p1 = To make it break, first make the edges soft: the larger the XPBD compliance, the further an edge stretches under the same load, which is what lets the strain reach the threshold. This uses a compliance of 2.0e-3 so that a strain of 0.25 is reached within a few frames; an edge with compliance 0 barely stretches and never triggers a tear however long it is pulled.
tr-s3-p2 = The edges must be added while the sheet is still flat: a distance constraint takes its rest length from the particle spacing at the moment it is added, so adding edges after the sheet is already stretched would make the stretched length the rest length and the strain would start again from zero. Here the whole top row is pinned and the rest is free, body gravity is set to -39.24, four times world gravity, and every particle of the bottom row receives one downward impulse, the equivalent of grabbing the bottom edge and yanking it.
tr-s3-p3 = After that, ordinary stepping does the rest: at the top of each frame the strains are tested and the edges break, then the surviving constraints are solved. The code watches the edge count to know when the tearing has finished, because a break produces no event: this ABI has only collision events and contact-force events, so a broken edge can only be noticed by comparing counts.
tr-s4-title = 4. What is left after the tear
tr-s4-p1 = A tear touches only three tables: distance constraints, springs and triangle faces. The particle table loses nothing, so the particle count is unchanged and the indices stay valid; the particles on both sides of the tear still belong to the same soft body under the same id, the body is not split into two, and no handle needs to be rebound.
tr-s4-t-h1 = Read-back entry
tr-s4-t-h2 = How it changes after a tear
tr-s4-r1c1 = soft_body_particle_count and soft_body_read_particles
tr-s4-r1c2 = The count and the order are unchanged, and the positions keep updating as usual.
tr-s4-r2c1 = soft_body_read_edges
tr-s4-r2c2 = Returns the number of surviving edges; a buffer that is too small is truncated but the return value is still the true total.
tr-s4-r3c1 = soft_body_read_triangles
tr-s4-r3c2 = Every triangle that lost an edge is gone, so the remaining face count falls with it.
tr-s4-r4c1 = soft_body_read_stress
tr-s4-r4c2 = Returns the per-edge strain in the order of the surviving edges, which is exactly what a which-edge-breaks-next visualisation needs.
tr-s4-r5c1 = The soft-body id and the particle indices
tr-s4-r5c2 = Both are unchanged; the two torn halves still belong to the same soft body.
tr-s4-p2 = Self-collision changes meaning along with the topology: during the solve it pushes apart free particle pairs whose centre distance is below twice the radius, but it skips pairs still joined directly by a distance constraint so that an existing edge is not mistaken for a contact. Once the edge is gone that pair is no longer skipped, so the two sides are pushed apart whenever they come closer than twice the radius, which is why the torn halves separate instead of passing through each other.
tr-s4-p3 = On the solver side this is a rebuild rather than a patch: a topology change marks the body for rebuilding, the mirror inside the solver is rebuilt from the surviving edges before the next step, and the current velocities are carried over, so a tear does not freeze the sheet for a frame. The rebuild keeps only the surviving topology, and pieces produced by the tear are not turned into new soft bodies.
tr-s4-p4 = Tearing is irreversible: a broken edge does not grow back, and turning the threshold off only stops further breaks without restoring the edges and faces already lost. There are only two ways back to an intact sheet: save the state beforehand with soft_body_save_state and swap it back with soft_body_restore_state, or build the sheet again and re-add its edges.
tr-s5-title = 5. A ductile sheet against a brittle one
tr-s5-p1 = The same mesh under the same load reaches two completely different outcomes when only the tear threshold changes: the threshold decides how far an edge must be pulled before it breaks, while the actual strain is set by the compliance and the load together. Both variants here use a compliance of 2.0e-3 and four times gravity; the strain near the top row stays below 0.60 but is far above 0.03, so the ductile sheet is merely stretched while the brittle one shatters across the sheet on the first frame.
tr-s5-t-h1 = Behaviour
tr-s5-t-h2 = Ductile sheet
tr-s5-t-h3 = Brittle sheet
tr-s5-r1c1 = Tear threshold
tr-s5-r1c2 = 0.60: an edge must reach 60 % strain to break
tr-s5-r1c3 = 0.03: an edge breaks at 3 % strain
tr-s5-r2c1 = Strain under the same four times gravity
tr-s5-r2c2 = stays below the threshold near the top row, so the sheet stays intact
tr-s5-r2c3 = far above the threshold, so the vertical edges snap in bulk
tr-s5-r3c1 = Shape of the failure
tr-s5-r3c2 = raise the load further and only a few edges near the pinned edge break first
tr-s5-r3c3 = the crack runs through the whole sheet within a frame or two
tr-s5-r4c1 = What happens next
tr-s5-r4c2 = it keeps stretching while staying intact and still carries load
tr-s5-r4c3 = Most constraints are gone and the sheet falls apart into small pieces
tr-s5-p2 = Neither extreme belongs in a finished scene: a threshold above any strain the material can reach means tearing never happens and is equivalent to off; a threshold below the strain of the very first step breaks everything breakable on frame one. The right value always sits between the two and has to be tuned together with the compliance.
tr-s6-title = 6. The complete tearing scene
tr-s6-p1 = The class below closes the chapter: it builds a 12 x 10 XPBD sheet pinned along the top row, sets a tear threshold of 0.25 and self-collision with radius 0.1, pulls it apart with four times gravity plus one impulse along the bottom row, and finally prints the particle count, the edge count, the face count and the largest strain.
tr-s6-p2 = The output shows the particle count staying at 120, which is 12 times 10, while the edge and face counts only ever fall; if the edge count drops sharply within one frame, the threshold is too low and the whole sheet has shattered on the first frame.
tr-s6-p3 = Changing the threshold to 0.60 gives the ductile variant from section 5: under the same load the sheet stretches without breaking; changing it to 0.03 gives the brittle variant, which shatters on the first frame.
td-tag = // tutorial · tornado debris
td-title = A tornado over a debris field: lift, spin, throw
td-desc = Loose boxes and a granular bed under one funnel: register the source, measure the tangential wind against the Rankine profile, count the contacts the debris makes, and find the heights and radii where the field stops being trustworthy.
td-intro = This chapter drives one tornado over a debris field. disasterAddTornado registers the source, disasterAdvance moves its base, disasterSampleWind reads the field without touching the world, and disasterApplyForces turns that field into wind drag on every dynamic body before worldStep integrates it. The tangential speed is measured on rings and compared with the Rankine profile the model implements, the contacts of the debris are counted from the collision-event ring, and the last section follows the granular bed, which never receives wind drag directly and only follows the vortex through the proxy balls its coupling creates.
td-s1-title = 1. The debris field and its source
td-s1-p1 = The scene is a 300 m ground slab, forty dynamic boxes of 0.6 m placed on five rings of radius 15, 30, 60, 90 and 150 m, and one granular bed of 800 grains at x = 40 m. Eight boxes sit on each ring, so one ring is inside the core, one is exactly on its edge and three sample the 1/r tail. The funnel axis is vertical through the origin and its base is 750 m below the plaza: the updraft is a sine of the height above the base, so a base on the ground would put a vertical wind of exactly zero at the debris.
td-s1-p2 = Every collider of the debris carries 0x1, which is ActiveEvents::COLLISION_EVENTS, so its contacts reach the event ring and can be counted. The ground slab is a fixed body with no event bits, and that is enough: an event is emitted when at least one collider of the pair has the bit, so a box hitting the ground is reported through the box.
td-s1-p3 = The registration validates what the header says it validates: max_wind, core_radius and top_height must be positive, spin must be a nonzero finite value and is reduced to its sign, updraft_fraction is clamped into 0 through 1, and base and translation must be finite. A rejected call returns ERR_INVALID_ARGUMENT and writes no id, while a good call returns ERR_OK and writes the stable source id that disasterRemove takes later.
td-s2-title = 2. The parameters and what they mean
td-s2-p1 = The left column is the name the C header uses; the Java argument order of disasterAddTornado is base, max_wind, core_radius, top_height, translation, spin, updraft_fraction, out_id. The field has no other knobs: the shape is the Rankine profile plus one sine.
td-s2-t-h1 = Parameter
td-s2-t-h2 = Meaning
td-s2-t-r1c1 = base
td-s2-t-r1c2 = The point the vertical axis passes through, and the height the whole profile is measured from. A base below the ground is legal and is what puts the debris on the updraft peak.
td-s2-t-r2c1 = max_wind
td-s2-t-r2c2 = The tangential wind at the core edge, in m/s. It is the peak of the profile, not the wind at the ground, and outside the core the wind decays as core_radius over r.
td-s2-t-r3c1 = core_radius
td-s2-t-r3c2 = The core radius Rc, in m. Inside it the tangential wind grows linearly from zero at the axis; outside it decays as Rc over r, with no outer cutoff.
td-s2-t-r4c1 = top_height
td-s2-t-r4c2 = The funnel height above the base, in m. Up to it the wind keeps full strength; above it the wind fades linearly and is zero at twice this height, so in this scene full strength ends 750 m above the plaza and the wind is gone at 2250 m.
td-s2-t-r5c1 = translation
td-s2-t-r5c2 = A velocity in m/s added to every sample, and the velocity disasterAdvance moves the base with. It is never faded, so the far field is pure drift.
td-s2-t-r6c1 = spin
td-s2-t-r6c2 = The rotation sense. Only the sign is kept, so +1 is counter-clockwise and -1 is clockwise, and a zero or non-finite value is rejected.
td-s2-t-r7c1 = updraft_fraction
td-s2-t-r7c2 = The peak updraft as a share of max_wind, clamped into 0 through 1. The vertical wind is a sine of the height above the base and is concentrated inside the core, so it is zero at the base itself and at the top.
td-s2-p2 = The numbers below follow from those seven values. At the core edge the tangential wind is 80 m/s; at 30 m it is 40, at 120 m it is still 40 because the decay is reciprocal, at 240 m it is 20 and at 1200 m it is 4, exactly the translation speed, so beyond that radius the drift dominates the spin. There is no horizontal cutoff: the vortex part decays as Rc over r and is never switched off by radius, unlike the vertical fade. Vertically the full strength reaches 750 m above the plaza, half strength at 1500 m and zero at 2250 m, and the updraft peaks at 28 m/s at the ground because the base is 750 m down.
td-s3-title = 3. Measured against the Rankine profile
td-s3-p1 = A ring of samples at the ground, the translation subtracted, and the remainder compared with the expression the engine itself evaluates. The second loop walks the height at the core edge and reads the pressure deficit at the same points.
td-s3-p2 = The two columns agree to the last printed digit, not roughly: the horizontal wind minus the translation is the tangential speed the same expression produces, because the tornado adds no radial component, only spin and updraft. At the axis the tangential part is zero, so a body on the axis only feels the updraft and the drift.
td-s3-p3 = The vertical probe is where the model shows its edges. At 750 m the updraft has already fallen to zero while the tangential wind is still at full strength; at 1500 m the tangential wind is half; at 2250 m the vortex part is exactly zero and only the 4 m/s translation remains. The pressure deficit does not follow that fade: it stays at 3920 Pa up to 2250 m and only returns zero above it, because the sampler compares the height against twice the top height instead of applying the linear factor. Read the deficit as a core quantity, not as a local pressure.
td-s4-title = 4. The frame order and the impact counter
td-s4-p1 = The order is fixed: advance, sample, apply, step. disasterAdvance first moves the base by translation times dt, so the sample and the force pass see the same funnel; sampling is read-only and can be skipped safely; disasterApplyForces adds the wind force once per body for the coming step; worldStep integrates it and clears the force at the end of the step, and clearing is the default.
td-s4-p2 = Both counters are per call. out_body_count counts the bodies that received a nonzero wind force, and because the translation is added to every sample it is in practice the number of dynamic bodies: every box, and every proxy ball of the granular bed once the coupling exists. out_impact_count is the number of hail impulses, so with only a tornado registered it is 0 in every frame, and the debris count has to come from somewhere else.
td-s4-p3 = That source is the collision-event ring. Install it once before the first step, drain it once per step, and read the 32-byte records: started at byte 0, the two collider handles at bytes 8 and 16, sensor at byte 24. Only new touching pairs matter, and only pairs in which at least one collider carries the event bit appear at all. A full ring drops the newest events, so size it above the number of pairs one step can start.
td-s4-p4 = The force pass itself has two properties worth knowing. It samples the field at the body translation rather than at the centre of mass, because the centre of mass cache is only refreshed by a step. And it uses one reference area for every body in the call, so 0.36 square metres is a property of the frame, not of a box, which matters as soon as the granular proxies are in the same world.
td-s5-title = 5. The granular bed in the vortex
td-s5-p1 = The granular body is created with softGranularCreate: gravity per grain, a particle radius that is validated and not stored, and the four DEM parameters of normal stiffness, normal damping, friction and tangential damping. The radius that actually builds contacts is the one passed to softGranularEnableCollision, which creates a ball collider per grain.
td-s5-p2 = Without that coupling call the bed never feels the tornado. disasterApplyForces walks the rigid bodies of the world and a granular cloud is not one of them, so an uncoupled cloud only obeys its own gravity and its internal repulsion. With the coupling on, every grain gets a dynamic proxy body with gravity scale 0, a mass equal to the grain mass and a ball collider that inherits the DEM friction, and those proxies are ordinary dynamic bodies that the wind pass does reach.
td-s5-p3 = The order inside worldStep explains what the grain keeps. The particle pose is written into its proxy, the rigid step solves that proxy against the ground and against the debris, the contacted pose is read back into the particle, and only then does the DEM integrator run on top with its own gravity and repulsion. So the wind acts on the grain before the DEM step and is not overwritten by it.
td-s5-p4 = Inside the vortex the bed is peeled along the tangent rather than pulled inward, because the tornado model has no radial inflow: the horizontal wind is purely tangential, and the only inward motion a grain gets is what contacts give it. The updraft lifts it wherever the sine is not zero, which is why the base was put below the ground. The reference area is the trap: the same 0.36 square metres that suits a box is about 46 times the cross section of a 5 cm grain, so one call over-drives the bed, and adding grains later means calling softGranularEnableCollision again because it rebuilds the proxy set for the current count.
td-s6-title = 6. The complete vortex scene
td-s6-p1 = One program from the ground slab to the last step: forty boxes on five rings, 800 grains with their proxies, one tornado with its base 750 m down, 900 steps of advance, apply and step, the collision ring drained every frame, and a report every second that prints the wind, the counters and the height and vertical speed of one box.
td-s6-p2 = The scene is also the shortest way to see the model edges: raise the base to the ground and the vertical wind at the debris is exactly zero, so any lift has to come from contacts; halve max_wind and the whole profile halves; remove the granular coupling and the bed stops feeling the wind at all; and removing a source twice returns ERR_NOT_FOUND, because the id is gone after the first remove.
nav-tutorial-ccd = Continuous collision
nav-tutorial-tear = Soft-body tearing
nav-tutorial-tornado = Tornado debris
nav-tutorial-hail = Hail damage
nav-tutorial-spin = Attitude and spin
nav-tutorial-jupiter = Jupiter assist

sb-tag = // tutorial · stars
sb-title = From star to black hole
sb-desc = The life of a 25 solar-mass star: cloud, main sequence, iron-core collapse, supernova, Schwarzschild black hole, then an orbit check inside cosmos.
sb-intro = This chapter follows one stellar evolution chain by mass, quoting a checkable number and the matching formula entry at every stage. It ends by putting the black hole into cosmos as a gravity source and marking the engine's range with a circular orbit at 1000 Schwarzschild radii.
sb-s1-title = 1. From cloud to protostar
sb-s1-p1 = A cold cloud collapses only when it exceeds the Jeans length and the Jeans mass; both depend on temperature, density and mean molecular weight, and each has a formula entry.
sb-s1-p2 = At 10 K, 1e-16 kg/m^3 and a mean molecular weight of 2.33 the Jeans mass is about 2.36e30 kg (1.19 solar masses) and the Jeans length about 4.08e15 m (0.43 light years) - the scale of a typical dense core.
sb-s1-p3 = The heavier the star, the faster it collapses, the hotter its centre and the shorter its main sequence; a 25 solar-mass star is never going to end as a white dwarf.
sb-s2-title = 2. Main sequence: luminosity, radius, lifetime
sb-s2-p1 = The main sequence is hydrogen fusion in the core. The empirical relations are L proportional to M^3.5, R to M^0.8 and t to M^-2.5, and all three have entries in astrophysics.
sb-s2-p2 = 25 solar masses give 78 125 solar luminosities, 13.13 solar radii and a 3.2 million year life - about one three-thousandth of the Sun's 10 billion years.
sb-s2-p3 = The short life plus a strong wind takes such a star off the main sequence quickly, into the red supergiant phase.
sb-s3-title = 3. Red supergiant and iron-core collapse
sb-s3-p1 = After core hydrogen is exhausted the shell burns and the core contracts until electron degeneracy pressure supports it; the Chandrasekhar limit of 1.44 solar masses (about 2.86e30 kg) is the most a white dwarf can hold.
sb-s3-p2 = The iron core of a 25 solar-mass star is far past that limit, degeneracy pressure fails, and the core collapses in under a second; the rebound is the supernova, and the remnant mass decides between a neutron star and a black hole (the boundary is about 2 to 3 solar masses and is still debated).
sb-s4-title = 4. Supernova: nickel-56 decay
sb-s4-p1 = Most of the supernova light comes from the 56Ni to 56Co to 56Fe decay chain; the formula layer fits it with an exponential of 8.76 days and a specific energy of 3.90e13 J/kg.
sb-s4-p2 = 0.4 solar masses of nickel gives 3.102e43, 1.030e41 and 3.419e38 on days 0, 50 and 100 in the model; the decay ratio is the reliable part.
sb-s4-note = Note: the repository names this exit luminosity, but epsilon has units of J/kg, so the product is the model's energy budget rather than a calibrated absolute light curve. Use it for the decay ratio, not as a peak brightness claim.
sb-s5-title = 5. Black-hole geometry: horizon, photon sphere, ISCO
sb-s5-p1 = Collapsing all 25 solar masses into a Schwarzschild black hole gives a horizon rs = 2GM/c^2 = 73.83 km, a photon sphere of 1.5 rs = 110.75 km and an ISCO of 3 rs = 221.50 km.
sb-s5-p2 = The gravitational redshift at the ISCO is z = 1/sqrt(1 - rs/r) - 1 = 0.2247, so a distant observer sees frequencies about 18.3 percent lower.
sb-s5-p3 = The Hawking temperature is only 2.468e-9 K, far below the 2.7 K cosmic microwave background, so a real black hole accretes rather than evaporates.
sb-s5-p4 = Fed at 1e-8 solar masses per year, the Shakura-Sunyaev disk reaches an effective temperature of about 1.49e6 K at 10 rs, in the soft X-ray band.
sb-s6-title = 6. Putting the black hole into cosmos
sb-s6-p1 = Here the black hole is a fixed body used as a gravity source: cosmos_fixed_body_builder puts it at the origin and insert_body_as_gravity_source registers its 25 solar masses as an n-body source; the probe is a satellite_builder at 1000 rs.
sb-s6-p2 = At 1000 rs the circular speed is 6 703.6 km/s (2.24 percent of c) and the period is 69.2 s, still inside the Newtonian regime; reading position and velocity each step lets the specific energy E = v^2/2 - GM/r check conservation.
sb-s6-p3 = Shrinking the radius to 10 rs raises the circular speed to 0.224 c with a 0.069 s period, where strong-field effects cannot be ignored; the engine's source is still a Newtonian point mass, so those numbers illustrate the abstraction rather than physics.
sb-s6-note = Key limit: the Newtonian integrator has no notion of an ISCO. A probe at 2.5 rs still gets a stable-looking circular orbit from the engine, while relativity says no stable circular orbit exists there. The ISCO line marks where the two-body abstraction stops being meaningful; it is not an engine switch.
sb-s7-title = 7. A reproducible checklist
sb-s7-p1 = Mass sets the lifetime and the remnant type; rs, the photon sphere, the ISCO, the redshift and the Hawking temperature set the observable scales; inside the engine use only a point-mass gravity source, and trust Newtonian results only beyond roughly 100 rs.

nav-tutorial-star-blackhole = From star to black hole

ma-tag = // tutorial · Earth to Mars
ma-title = Earth to Mars: a Hohmann transfer
ma-desc = One complete transfer on mps-cosmos: the Mars row from the formula layer, the Hohmann budget, the synodic departure window, and one C program that builds the heliocentric world, burns, coasts 258.87 days and reads the arrival radius back.
ma-intro = This chapter flies from Earth's mean orbit to Mars's mean orbit on one half-ellipse. Every number is analytic: the formula layer owns the Mars parameters and the Hohmann entries, the synodic window decides when a departure can actually happen, and the program at the end of the page flies the transfer on the cosmos C ABI and reads the arrival radius back.
ma-s1-title = 1. The Mars row and the two orbital radii
ma-s1-p1 = The transfer needs six numbers. The Sun's gravitational parameter, the Mars gravitational parameter and the Mars equatorial radius are constants of the formula layer; the two orbital radii are the mean elements of the ephemeris table, written in astronomical units and multiplied by the exact AU constant.
ma-s1-p2 = The Mars row also carries the flattening and the zonal harmonics. They do not enter a Hohmann transfer, but the flattening explains why this page quotes the equatorial radius: the polar radius is 3 376 185 m, 20 005 m shorter.
ma-s1-th1 = constant
ma-s1-th2 = value
ma-s1-th3 = source
ma-s1-r1c1 = MARS_GM
ma-s1-r1c2 = 4.282837362e13 m^3/s^2
ma-s1-r1c3 = mps-formula celestial_data
ma-s1-r2c1 = MARS_EQ_RADIUS
ma-s1-r2c2 = 3 396 190 m
ma-s1-r2c3 = mps-formula celestial_data
ma-s1-r3c1 = MARS_FLATTENING
ma-s1-r3c2 = 1 / 169.77
ma-s1-r3c3 = mps-formula celestial_data
ma-s1-r4c1 = MARS_J2
ma-s1-r4c2 = 1.960454e-3
ma-s1-r4c3 = mps-formula celestial_data
ma-s1-r5c1 = SUN_GM
ma-s1-r5c2 = 1.3271244004193938e20 m^3/s^2
ma-s1-r5c3 = mps-formula celestial_data
ma-s1-r6c1 = AU
ma-s1-r6c2 = 149 597 870 700 m
ma-s1-r6c3 = mps-formula constants
ma-s1-r7c1 = Earth semi-major axis
ma-s1-r7c2 = 1.00000261 AU = 1.49598261e11 m
ma-s1-r7c3 = mps-formula ephemeris, JPL Table 1
ma-s1-r8c1 = Mars semi-major axis
ma-s1-r8c2 = 1.52371034 AU = 2.27943822e11 m
ma-s1-r8c3 = mps-formula ephemeris, JPL Table 1
ma-s1-p3 = Both radii are mean values whose elements are nominally valid from 1800 to 2050. Mars's eccentricity is 0.0934, so a flown transfer re-solves the departure delta-v for the actual position of Mars instead of its mean radius; the budget on this page is the mean-radius one.
ma-s2-title = 2. The Hohmann budget
ma-s2-p1 = A Hohmann transfer is two tangential impulses on an ellipse whose periapsis is the departure radius r1 and whose apoapsis is the arrival radius r2. The transfer semi-major axis is a_t = (r1 + r2) / 2, vis-viva gives the speeds at both ends, and each impulse is a difference against the circular speed at its own radius.
ma-s2-p2 = With r1 = 1.49598261e11 m and r2 = 2.27943822e11 m the circular speeds are 29 784.65 and 24 129.14 m/s, the transfer end speeds are 32 729.45 and 21 480.16 m/s, the departure impulse is 2 944.80 m/s, the arrival impulse is 2 648.98 m/s, the total is 5 593.79 m/s, and the time of flight is pi sqrt(a_t^3 / mu) = 22 366 452.89 s, which is 258.87 days.
ma-s2-p3 = The Mars row's own gravitational parameter and radius answer a different question. sqrt(4.282837362e13 / 3396190) = 3 551.16 m/s is the circular speed just above the Mars equator, which is what a Mars-centred insertion has to fight; the heliocentric arrival speed of 24 129.14 m/s is not comparable to it.
ma-s2-p4 = The published formula exit is hohmann_transfer, which returns delta_v1, delta_v2, total_delta_v and transfer_time. The cosmos ABI wraps only the departure half, as cosmos_hohmann_departure_velocity: it adds delta_v1 along the current velocity and writes no body, and both must reproduce the numbers above. A disagreement means the wrong mu or the wrong radii, not a tuning problem.
ma-s3-title = 3. The synodic window
ma-s3-p1 = A Hohmann transfer reaches the target radius, not the target. Mars has to be at the far end of the transfer ellipse when the spacecraft arrives, and the angle that makes that true is the departure phase angle.
ma-s3-p2 = The analytic rule: Mars must lead Earth by half a turn minus the angle Mars sweeps while the spacecraft coasts. Mars sweeps 135.65 degrees in 258.87 days, so the departure phase angle is 44.35 degrees. Earth sweeps 255.14 degrees over the same interval, so at arrival Mars is 75.14 degrees behind Earth, and the Earth-Mars angle has closed by 119.49 degrees.
ma-s3-p3 = The formula layer has no launch-window scan, so every window number on this page is analytic and the page labels it that way. The closest published exit is rendezvous_phase_angle, which takes the Sun's gravitational parameter and the two radii and reproduces the same 44.35 degrees; a dated heliocentric position comes from the ephemeris table instead.
ma-s3-p4 = The window repeats once per synodic period. Earth's mean motion is 1.990976e-7 rad/s, which is 365.26 days, and Mars's is 1.058557e-7 rad/s, which is 686.99 days, so the synodic period is 2 pi / (n_earth - n_mars) = 67 385 835 s, which is 779.93 days, 2.135 years or 25.62 months.
ma-s3-p5 = The next window opens one synodic period later at the same phase angle, so the mean-radius numbers here describe every window rather than one particular launch opportunity.
ma-s4-title = 4. The complete transfer program
ma-s4-p1 = The program is cosmos-only. rigid_body.h and cosmos.h both typedef struct Bool, so one translation unit cannot include both; the formula-layer budget is the Rust block above, and the C program reaches the same Hohmann departure through cosmos_hohmann_departure_velocity in the cosmos header.
ma-s4-p2 = The world is heliocentric. Central body 0 is the Sun for the diagnostics, cosmos_world_add_celestial with spherical-harmonic degree 0 registers the point-mass field the integrator reads, and no Earth or Mars source is added, because a celestial source sits at the world origin and the planet positions belong to the ephemeris, not to this two-body world.
ma-s4-p3 = The spacecraft starts on Earth's mean orbit at the circular speed of 29 784.65 m/s, prograde in the xy plane. The impulse goes into the shared arena as command type 4 with the magnitude mass times delta-v, 1.4724e7 N s, and the next step drains it. The mandatory handshake declares command protocol 3 in flags bits 16 to 32, and a rejected-command count above zero is a bug, not a tolerance.
ma-s4-p4 = The coast is half a transfer ellipse. At the 10 s step cap, 22 366 452.89 s is 2 236 645 steps, and the loop exits on that count rather than on a radius test, because the arrival radius is the result being checked.
ma-s4-p5 = The read-back is the verdict. The position magnitude at arrival must be the Mars mean orbital radius of 2.27943822e11 m, the speed must be the transfer apoapsis speed of 21 480.16 m/s, and the remaining delta-v to a circular orbit in the same plane is 2 648.98 m/s.
ma-s4-note = The impulse is in N s, not m/s. The arena consumes mass times delta-v, so any mass change between the budget and the burn rescales the number written into the slot.
ma-s4-p6 = The program prints the ratio r / r2 instead of a verdict. Integration error, the drain order and the step quantisation all move the last digits, so the ratio is the honest report: a ratio of 1.000000 is a correct transfer, and a ratio off in the third digit points at the wrong radius, the wrong mu or a burn in the wrong direction.
rz-tag = // tutorial · rendezvous
rz-title = Rendezvous and docking: phasing, transfer, approach
rz-desc = A chaser 100 km lower catches the target through a phasing wait, closes the altitude gap with a Hohmann-style transfer, and finishes with a Clohessy-Wiltshire approach judged against a range and a closing-rate threshold.
rz-intro = This chapter flies a chaser to a target in low Earth orbit and keeps every number traceable: the lower orbit is the phasing orbit, the transfer is the engine's own Hohmann entry, the last metres are the Clohessy-Wiltshire state matrix, and the docking decision is taken on the measured range and closing rate, not on the plan. The target runs a 7 000 km circle; the chaser starts 100 km lower and 10 degrees behind, with a 1 s step, Earth as a degree 0 point mass, and 5 m build radii that size the inertia only, because no collider is created.
rz-s1-title = 1. The phasing wait
rz-s1-p1 = The chaser starts on a 6 900 000 m circle and the target on a 7 000 000 m circle, both prograde in one plane. The circular speeds are sqrt(mu / r), 7 600.54 and 7 546.05 m/s; the mean motions are sqrt(mu / r^3), 1.1015273e-3 and 1.0780076e-3 rad/s; the periods are 5 704.07 and 5 828.52 s.
rz-s1-p2 = The difference does the work: n_c - n_t = 2.35197e-5 rad/s, so the chaser gains 7.6867 degrees per revolution of its own. The angle to erase is set by the transfer, not by the 10 degree insertion error alone.
rz-s1-p3 = The transfer needs the target ahead by the lead angle pi - n_t t_tr, where t_tr is half the transfer ellipse's period. With a_t = (r_c + r_t) / 2 = 6 950 000 m, t_tr is 2 883.09 s and the lead is 0.0335997 rad, 1.9251 degrees; phasing therefore erases 8.0749 degrees, which at 2.35197e-5 rad/s takes 5 992.15 s.
rz-s1-p4 = The formula entry answers the other design: a phasing orbit that erases that angle in exactly one revolution has period P_t (1 - 0.1409332 / 2 pi) = 5 697.78 s and semi-major axis 6 894 930 m, 105.07 km below the target. The chaser's own circle is 5 070 m higher, so its period is 6.29 s longer and it needs 1.05 revolutions; that is why the program waits on the measured angle instead of counting revolutions.
rz-s1-p5 = The loop below reads both positions, takes the target's angle minus the chaser's, and steps until that angle is at or under the lead. One step is 2.35197e-5 rad of drift, so the burn fires within 164.6 m of the designed phase.
rz-s1-th1 = quantity
rz-s1-th2 = value
rz-s1-th3 = from
rz-s1-r1 = target mean motion
rz-s1-r2 = phase gained per chaser revolution
rz-s1-r3 = wait to reach the lead angle
rz-s1-r4 = one-revolution phasing orbit
rz-s2-title = 2. The transfer
rz-s2-p1 = The transfer is a Hohmann ellipse whose periapsis is the chaser's circle and whose apoapsis is the target's: a_t = 6 950 000 m, period 5 766.18 s, so the coast is half of it, 2 883.09 s. The two burns are 27.2911 m/s at the chaser's radius and 27.1931 m/s at the target's, 54.4841 m/s together.
rz-s2-p2 = The departure burn is not typed in: cosmos_hohmann_departure_velocity takes mu, the two radii and the current velocity and returns the velocity after the burn along the same direction, so its difference from the current velocity is the impulse. The arrival burn matches the target's velocity vector, not its speed, because the chaser still carries a small radial component on arrival and a speed match would leave a drift.
rz-s2-p3 = Every burn is one cosmos_apply_body_burn call, which runs the finite-burn step and writes the new mass and the new velocity. The entry spends min(flow dt, m - m_dry) of propellant and adds delta_v = (thrust / average mass) dt along the unit direction; inverting that gives consumed = m dv / (Isp g0 + dv / 2) and a mass flow of consumed / dt, so a burn sized in delta-v buys exactly that delta-v.
rz-s2-p4 = At 1 000 kg and 300 s the departure spends 9.23 kg and the arrival 9.12 kg: the second is smaller because the first already took 9.23 kg off the vehicle, and the inversion reads the mass it finds.
rz-s3-title = 3. The Hill frame and the Clohessy-Wiltshire equations
rz-s3-p1 = The final approach is relative motion, so it lives in the target's Hill frame: x out along the radius, y along the motion, z across the orbit plane. Linearising the two-body problem about a circular orbit gives the Clohessy-Wiltshire system, x'' - 2 n y' - 3 n^2 x = 0, y'' + 2 n x' = 0, z'' + n^2 z = 0, with n the target's mean motion.
rz-s3-p2 = Two terms in the x equation matter: 3 n^2 x is the tidal gradient and 2 n y' is the Coriolis coupling that turns an along-track speed into a radial drift. That coupling is why the chaser cannot simply point at the target and burn: an along-track impulse of 1 m/s lifts it outward by 2 v / n = 1 855 m at half a period and brings the drift back to zero after a full one.
rz-s3-p3 = The solution is a 6x6 state matrix. The planar blocks couple x and y; z is an oscillator of its own. For a flight time T, with c = cos nT and s = sin nT, the position response to a velocity is Phi_rv = [[s/n, 2(1-c)/n], [-2(1-c)/n, 4s/n - 3T]] and the initial-position block is Phi_rr = [[4 - 3c, 0], [6(s - nT), 1]].
rz-s3-p4 = The approach is the two-impulse rendezvous: solve Phi_rv v0 = x_target - Phi_rr x0 for the velocity that puts the chaser on the stand-off after T, burn v0 minus the measured velocity, coast T, then burn away what is left. At T = 900 s, c = 0.5651289 and s = 0.8250026; from 2 000 m behind with no relative velocity the plan is v0 = (-1.7139, 1.6257) m/s.
rz-s3-p5 = The far end behaves the same: after 900 s the CW flow delivers the chaser to the stand-off at y = -30.0000 m with velocity (1.7139, 1.6257) m/s, so the second burn is the reverse of that. Both burns are 2.3623 m/s, and the step-by-step flow reproduces the state matrix to 0.4 mm, which the Rust block below checks by integrating cw_derivative.
rz-s3-p6 = The plan scales with the gap: 1 970 m of closing takes 2.3623 m/s, 1.20 mm/s per metre. The 165 m a one-step phase error leaves asks for only 0.16 m/s, so a small approach impulse is the correct answer after the transfer; a much larger printed gap means the burn timing, not the approach formula, is wrong.
rz-s4-title = 4. The approach and the docking check
rz-s4-p1 = The input is the measured state. Both bodies are read with cosmos_body_translation_out and cosmos_body_linvel_out, the frame is built from the target's radius and velocity, and the relative velocity loses omega x rho first, because the Hill frame itself turns at n. Without that term an along-track offset becomes a false radial velocity: 32 mm/s at 30 m and 64.68 m/s at 60 km.
rz-s4-p2 = The plan flies to a stand-off 30 m behind the target, not to the target, so the range in the check means something and the last metres belong to a glideslope. The two burns and the coast are below; the second burn reverses the rotating-frame velocity, which leaves the chaser co-rotating with the target and a closing rate of zero.
rz-s4-p3 = The check reads the bodies after the braking burn: the range is the length of the position difference, and the closing rate is minus the rate at which that length changes. The frame rotation drops out of the second, because omega x rho has no component along rho, so both frames answer the same number.
rz-s4-p4 = The thresholds are 50 m and 0.10 m/s: the stand-off is 30 m, so the range test fails only if the approach missed by more than 20 m, and the closing-rate test fails only if the brake did not fire. Before the brake the same read is 1.63 m/s in the 2 000 m example, which is exactly what the second burn removes.
rz-s4-p5 = The glideslope entry is the next step, not this one: at 30 m with a slope of 0.003 it asks for 0.09 m/s, and from 33.3 m outward the 0.10 m/s cap takes over, so the command never exceeds the docking limit. The buffer entry prices the contact that follows: 0.09 m/s against an 800 kg reduced mass needs 4.05 J, and its stroke argument is validated but does not enter the value.
rz-s5-title = 5. Pitfalls
rz-s5-li-1 = One step of phase is 164.6 m at 7 000 km, and the phase is measured and stepped, not solved: the transfer arrives tens to hundreds of metres off the target and the approach starts from there. Read the printed range before trusting a plan sized for a different one.
rz-s5-li-2 = The Hill frame turns, so the world velocity difference is not the relative velocity in the frame. Skip the omega x rho subtraction and the radial channel starts with a false speed that the CW plan then spends propellant correcting.
rz-s5-li-3 = An impulse is not propellant: the arena ApplyImpulse spends no mass, cosmos_apply_body_burn does. A plan written in m/s and flown through the burn entry must invert the average-mass rule, or the next burn starts from a wrong mass and every impulse is sized against it.
rz-s5-li-4 = cosmos_separation_between_bodies is for two bodies inside the frame graph; two plain inserted bodies have no frame, so it answers UNKNOWN_FRAME, and the range here is the difference of the two position reads.
rz-s5-li-5 = Each published header has its own typedef struct Bool: cosmos.h and rigid_body.h cannot share a translation unit, so a C host includes one of them and calls the formula layer from Rust. The CW and docking exits in rigid_body.h are exactly that case.
rz-s5-li-6 = The transfer is half an ellipse: 2 883.09 s is periapsis to apoapsis, not a full period. Waiting another 5 766.18 s flies the other half and meets the target on its way back down, out of phase by the whole lead angle.
rz-s6-title = 6. The complete program
rz-s6-p1 = The whole flight in one translation unit against cosmos.h: the phasing wait, the transfer, the approach plan, the braking burn and the check. It prints the phase wait in steps, the two transfer impulses, the range the transfer left, the two approach impulses, and the final range, closing rate and mass.
tn-tag = // tutorial · terrain
tn-title = A soft body on destructible terrain
tn-desc = Build voxel terrain from a byte chunk, drop a soft body onto it, dig a crater cell by cell until it slumps in, then turn the dug cells into grains.
tn-intro = This chapter joins three real entries. A byte chunk becomes voxel terrain through colliderBuilderCreateVoxelBytes; a soft body grows from the same byte layout through softBodyVoxelBuild and touches the terrain through ball proxies; after colliderVoxelEdit removes cells the soft body slumps into the crater because its proxies lose their support, and each dug cell can become one grain in a granular body through softGranularLinkVoxelDig. Nothing the engine does not have is written here: a soft body digging its own cells never writes back into the terrain collider, and the two directions are not interchangeable.
tn-s1-title = The voxel chunk and its terrain collider
tn-s1-p1 = A terrain chunk starts as a byte array: 0 is empty, non-zero is solid, and the index is x + size_x * (z + size_z * y). The Java entry colliderBuilderCreateVoxelBytes copies the whole grid and builds a collider builder from the per-axis cell size and the origin; the array must hold at least size_x * size_y * size_z bytes, and a shorter one returns no builder and sets ERR_INVALID_ARGUMENT, which is 2.
tn-s1-p2 = The builder is a handle the host owns: colliderBuilderBuild turns it into a memory handle and consumes the builder, and worldInsertCollider consumes that memory handle. A collider inserted without a parent body is static terrain that stays exactly where it was built, which is the use this chapter needs; to make it follow a rigid body use worldInsertColliderWithParent instead. Friction and restitution are set on the builder and do not change the grid.
tn-s1-p3 = A mode of 0 selects for you: at most small_voxel_limit solid cells build one cuboid per cell; above that, a dynamic body, or a grid still below mesh_voxel_limit, builds greedy cuboids; at or above mesh_voxel_limit only the surface mesh is built. That is why a static chunk with any solid cell and both limits at 0 lands on the surface mesh, and why this chapter passes 2 outright. The table below maps the four values to what they produce.
tn-s1-th1 = mode value
tn-s1-th2 = what it builds
tn-s1-r1c1 = 0, chosen for you
tn-s1-r1c2 = picks one of the three below from the solid count and the two limits
tn-s1-r2c1 = 1, Cuboids
tn-s1-r2c2 = one cuboid per solid cell
tn-s1-r3c1 = 2, GreedyCuboids
tn-s1-r3c2 = merged into as few axis-aligned boxes as possible, keeping the solid volume
tn-s1-r4c1 = 3, SurfaceMesh
tn-s1-r4c2 = only the exposed surface mesh
tn-s1-p4 = voxelBuildStats computes without building: it reports the cell count, the solid count, the mode actually selected and estimates for the geometry, which is what to ask before generating a chunk, but it takes a native address, so a byte array has to be copied into native memory first. Per-cell editing only works on colliders built by the colliderBuilderCreateVoxels family, because the world keeps their source grid, and colliderVoxelEdit rebuilds the shape from that grid.
tn-s2-title = A soft body grown from a byte chunk
tn-s2-p1 = softBodyVoxelBuild turns the same byte layout into a soft body: one point mass at the centre of every solid cell, and a Hookean spring between every pair of face-adjacent solid cells, with a rest length equal to the cell spacing on that axis. Digging a cell out therefore deletes the particle that occupies it, together with its springs and constraints.
tn-s2-p2 = This entry takes a native address plus an explicit length, not a Java array: the length must cover at least size_x * size_y * size_z bytes or the call fails. On the Java side the array is first copied into a segment from an Arena, then its address() is passed, and the segment has to stay alive for the call.
tn-s2-p3 = A pin_boundary of 0 leaves every particle free, so the whole blob can fall; 1 pins the ring of particles that touches the grid boundary, which is how a soft structure is hung from the edge. Particle mass, spring stiffness and damping must all be positive: the stiffer the spring and the lighter the particle, the more easily the same step size diverges.
tn-s2-p4 = The soft body does not solve against the terrain collider directly: softBodyEnableCollision gives every free particle a dynamic ball proxy of the radius you pass, carrying that particle's mass with zero density so no mass is counted twice. Those balls are ordinary rigid bodies, so contact with the voxel terrain goes through the usual narrow phase and the contacted pose is written back into the particle; the balls of one body sit in a collision group of their own, so a spacing below twice the radius does not push the body apart. Pinned particles get no proxy.
tn-s3-title = Landing: the proxies and the contact read
tn-s3-p1 = The proxy balls keep the world default gravity scale, so every world step lets the blob fall a little until the balls press on the solid cells of the voxel terrain. The legal step size is the rigid one, above 0 and at most 1 second; anything else is rejected and sets the error code.
tn-s3-p2 = What holds it up can be read: softBodyReadContactForce reports the net contact vector of the step per particle, implemented as the sum of the impulses of every active contact pair on that proxy ball, so it is the reading of the step that just ran and not an average. A capacity of 0 only returns the particle count, so probe the count first and allocate the buffers after.
tn-s3-p3 = The bounding box and the centroid come back from one softBodyReadAabb call, and any of its three out-pointers may be null to skip it; a soft body with no particles returns failure because the box is undefined. Comparing the lowest y with the height of the terrain's top face is how a host tells whether the blob already rests on it.
tn-s4-title = Digging the crater, and the slump
tn-s4-p1 = One cell is dug with colliderVoxelEdit: writing a non-zero value places a cell and writing 0 removes it, the collider rebuilds its shape in place and keeps its handle, so a host's reference stays valid. An out-of-range coordinate is a no-op that still reports success, and a cell already in that state is left alone. Once the last solid cell is gone the collider is removed from the world and its handle becomes invalid.
tn-s4-p2 = A real solid-to-empty flip triggers two more things. The first is one grain spawned at the cell's world centre into the linked granular body; the second is that the dig is carried to every soft body whose build grid covers that world cell. Both are best effort, and neither happens when the cell did not actually change.
tn-s4-p3 = The propagation is one-way, from the terrain collider into the soft bodies; softBodyVoxelDig only edits a soft body's own grid and never the terrain collider. The match uses the origin and cell size the body was built with, not its deformed pose, so the blob in this chapter was built above the crater and digging leaves its particles alone: it slumps because the proxy balls lose their support. After a particle is deleted the surviving indices shift down, so the proxy set has to be rebuilt.
tn-s4-th1 = editing entry
tn-s4-th2 = what it does
tn-s4-r1c1 = colliderVoxelEdit
tn-s4-r1c2 = writes one cell and rebuilds the terrain in place, handle unchanged
tn-s4-r2c1 = colliderVoxelGet
tn-s4-r2c2 = reads whether one cell is solid, so the host keeps no copy of the grid
tn-s4-r3c1 = colliderVoxelCellAtPoint
tn-s4-r3c2 = converts a world point into a cell coordinate
tn-s4-r4c1 = colliderVoxelRayPick
tn-s4-r4c2 = casts a ray at one collider and returns the cell it hit plus the surface normal, which gives the neighbouring cell for placement
tn-s4-r5c1 = colliderSetVoxels
tn-s4-r5c2 = overwrites the whole grid, which is what a chunk reload needs
tn-s4-p4 = Digging a soft body's own cells is softBodyVoxelDig, with coordinates in the grid the body was built from; it deletes one particle and the springs and constraints that touch it, the surviving indices shift down, and the coupling call is then repeated. softBodyEnableCollision tears the old proxy set down before it rebuilds one for the current particle count, so repeated calls do not leak proxies.
tn-s5-title = Routing the dug cells into grains
tn-s5-p1 = softGranularCreate creates a DEM granular body: the gravity is the acceleration of the whole cloud, and the four contact arguments are normal stiffness, normal damping, the Coulomb friction cap and tangential damping. World steps advance every granular body automatically; the position and radius of a grain are fixed when it is added, so the radius at creation is only validated and not stored.
tn-s5-p2 = Grains do not pass through terrain on their own either: softGranularEnableCollision gives every grain a ball proxy and lets the proxy inherit the friction passed at creation, so friction between grains and terrain is set by that one argument. Without this coupling, dug grains fall straight through the voxel terrain.
tn-s5-p3 = softGranularLinkVoxelDig ties digging to the grains: from then on every real solid-to-empty flip spawns one grain at the cell's world centre, with the mass and radius the link names and zero velocity. The body the link names must already exist, or the call fails and the link stays as it was; spawning a grain is best effort too.
tn-s5-p4 = A freshly spawned grain has no proxy yet, so the coupling call is repeated after the batch of digs: it tears the old set down first and rebuilds it for the current particle count. Passing -1 unlinks, and the remaining arguments are then ignored; the terrain digging and the soft body's slump are unaffected after that. softGranularParticleCount and softGranularReadParticles then report how much has piled up around the crater.
tn-s6-title = The complete scene
tn-s6-p1 = The program below puts the pieces together: a 16 by 8 by 16 chunk that is solid only in its bottom two layers, a 4 by 4 by 4 soft body dropped from one metre above it, the top solid layer under the blob dug out cell by cell after it lands, one grain per dug cell, and finally the blob's bounding box plus the two particle counts. Those numbers are example parameters, not engine defaults.
tn-s6-p2 = The order matters: the link and both couplings have to be called after the bodies they name exist, the digging comes after the world has stepped and the blob rests on the terrain, and the second granular coupling call sits after the batch of digs and before the next step.
tn-s6-p3 = One grain per dug cell, so the size of the crater is the grain count; if the grains are not wanted, unlink with -1, and neither the terrain digging nor the soft body's slump is affected.
tl-tag = // tutorial · timeline
tl-title = A disaster timeline sandbox: sources by phase
tl-desc = One state machine strings clear weather, a typhoon, a tornado with hail, an eruption and cleanup into one reproducible timeline: sources are registered at a phase start and removed by id at its end, the counters are summed every frame, and a read-only damage report closes the run.
tl-intro = A disaster scene is not a performance, it is an interval. This page uses one state machine to cut weather, storm, eruption and cleanup into five phases: each phase registers the sources it needs at its start and removes them by id at its end, every frame adds the counters of both modules into a phase total, and the run ends with a read-only damage report. Every boundary is a whole second times 60 frames, so the same timeline replays frame for frame on any machine.
tl-s1-title = 1. The timeline is a table
tl-s1-p1 = Each row is one phase: its start and end in seconds, the sources alive during it, and the counter behaviour the host should see at the phase boundary. Phases never overlap and there is no transition frame, so every frame belongs to exactly one row. The report is not a simulation phase, but it takes a row because it is the one read-only step of the whole timeline.
tl-s1-h1 = seconds
tl-s1-h2 = phase
tl-s1-h3 = sources
tl-s1-h4 = counter behaviour
tl-s1-r1c1 = 0.0 – 9.0
tl-s1-r1c2 = clear
tl-s1-r1c3 = none
tl-s1-r1c4 = all four counters are 0; the bodies feel gravity only
tl-s1-r2c1 = 9.0 – 33.0
tl-s1-r2c2 = typhoon
tl-s1-r2c3 = typhoon id
tl-s1-r2c4 = the wind count is above zero over the phase, hail is 0, and bombs and melted are 0
tl-s1-r3c1 = 33.0 – 57.0
tl-s1-r3c2 = tornado crossing and hail
tl-s1-r3c3 = tornado id, hail id
tl-s1-r3c4 = the wind and hail counts are both above zero over the phase; bombs and melted are 0
tl-s1-r4c1 = 57.0 – 75.0
tl-s1-r4c2 = eruption
tl-s1-r4c3 = volcano id
tl-s1-r4c4 = wind and hail return to 0; bombs are above zero over the phase and melted stays 0
tl-s1-r5c1 = 75.0 – 81.0
tl-s1-r5c2 = cleanup
tl-s1-r5c3 = none
tl-s1-r5c4 = all four counters return to 0 while world_step keeps advancing the wreckage
tl-s1-r6c1 = 81.0
tl-s1-r6c2 = report
tl-s1-r6c3 = none
tl-s1-r6c4 = no stepping, one read: fracture flags, the grain count, and the witness body's pose, mass, status and temperature
tl-s1-p2 = The boundaries are whole seconds because 60 frames per second makes every second an integer frame: nine seconds is frame 540 and eighty-one seconds is the end. A step of 1/60 s is also inside the range worldStep accepts, so the timeline depends on the frame number, not on a host clock.
tl-s2-title = 2. Add at the phase start, remove at the phase end
tl-s2-p1 = The state machine itself has no state: phaseAt looks only at the frame number and cuts frames 0 through 4860 into five simulation phases plus a report branch. What does have state is the source ids registered at each phase start and the counters summed every frame.
tl-s2-p2 = enter and leave are the only two actions, and each switch is one row of the table: registration happens only at a phase start and removal only at a phase end. Disaster ids and volcano ids live in two registries and never interfere; -1 means nothing was registered in that phase. Success is a return of 0, while a stale id answers ERR_NOT_FOUND. The calls that trigger a hut's break sit here too, because which hut fails in which phase is stage direction, not physics.
tl-s2-note = Do not end a phase with disasterClear or volcanoClear: they empty the whole registry, and the volcano one also resets every body's thermal state. Removing by id touches one source and leaves ERR_NOT_FOUND as verifiable evidence of the boundary.
tl-s2-p3 = Removing a source does not undo its consequences: the wind stops but the wreckage stays, and the volcano source is gone while the body temperature records remain. The cleanup phase exists for exactly those consequences: no source, the world keeps stepping, the pile settles, and the report in the next section has something to read.
tl-s3-title = 3. The wreckage: three fracture meshes and one granular pile
tl-s3-p1 = The set is a 200 m ground slab, one DEM pile, one witness boulder and three 1 x 1.2 x 1 m stone huts. Each hut is a fracture mesh: Voronoi pre-splits it into eight pieces from eight seeds, and every piece's largest half-extent is below 1 m, so a break turns all of them into DEM grains through the granular link instead of eight independent rigid bodies.
tl-s3-p2 = The granular link is part of the fracture path, not a separate system: after fractureMeshBodyTrigger the source body is removed, and each piece becomes one grain at its world centre with the source body's linear velocity. The pile is not a rigid body, so neither the disaster nor the volcano rigid-body loop sees it; the counters in the next section therefore cover rigid bodies only, and the grain total has to be read separately with softGranularParticleCount.
tl-s3-p3 = Which frame breaks is decided by the timeline, not by stress: the default trigger mode of a fracture mesh is manual, so the script triggers one hut at the start of the typhoon, storm and eruption phases. Switch to a stress or fatigue mode and the breaking frame depends on the details of wind and contact, which makes the table no longer reproducible frame by frame.
tl-s4-title = 4. Per-frame counters and per-phase totals
tl-s4-p1 = The two modules each have their own advance and apply pair, and all four out counters describe one call. The timeline calls both modules every frame, even in a phase with no source: with no source the call still returns ERR_OK and writes zero into the counter slots, so a value from the previous phase cannot linger.
tl-s4-p2 = The disaster out_body_count counts the dynamic bodies that received a nonzero wind force this frame, and out_impact_count totals the hail impulses; the volcano out_bomb_count is the lava bombs delivered in the near-vent zone, and out_melted_count is the bodies this call pushed to 5 % or less of their remaining mass. All four are u32, and the Java side sums them with Integer.toUnsignedLong so the running total cannot overflow an int.
tl-s4-p3 = The phase total is printed once in leave and also added to a whole-run total. The table's phase total above zero means exactly that sum: a single frame can be zero because the expected hail impacts and the bomb count are rounded stochastically, but with a source and an eligible body present in the phase, the phase sum is nonzero. The counters are read after worldStep so the counts and the body state describe the same frame.
tl-s5-title = 5. The read-only damage report
tl-s5-p1 = The report only reads: the fracture flags of the three huts, the pile's particle count, and the witness boulder's pose, velocity, mass, status and thermal state. The fracture flag is queried by mesh id and the grain total comes from softGranularParticleCount; neither goes through a rigid-body handle.
tl-s5-p2 = The rigid-body reads share one contract: when the handle is no longer live, translation and linear velocity are written as zero, mass returns 0, status returns Fixed, which is 1, and the error slot holds ERR_NOT_FOUND, which is 3; a successful status call clears the slot. Read the values first and the status and error code last, so a real zero is never confused with a failed read.
tl-s5-p3 = The report ends by printing the four whole-run counters. The witness boulder's mass is below its opening value because the eruption removed mass in proportion to the superheat; a temperature read that returns 0 means the thermal state still exists — the source was removed at 75 s, but volcanoRemove keeps every body's thermal state and only volcanoClear drops it.
tl-s6-title = 6. The complete timeline program
tl-s6-p1 = One program from world creation to the final report: the set, the state machine, both modules per frame, cleanup and the read-only report. Each phase prints one summary line when it ends, and the report comes last.
tl-s6-p2 = One changed constant is another timeline: push ERUPTION_END out for a longer eruption, or delete the typhoon phase entirely; the boundaries are still whole seconds, the report is still read-only, and the counters still settle per phase.
nav-tutorial-terrain = Soft bodies and terrain
nav-tutorial-rendezvous = Rendezvous and docking
nav-tutorial-mars = Mars transfer
nav-tutorial-timeline = Disaster timeline

ui-code-lang = Code language

bl-tag = // tutorial · soft bodies
bl-title = A balloon that floats
bl-desc = soft_balloon_create builds a closed, pressurized sphere shell: inflate it, let buoyancy carry it, add wind and a tether, then vent and land — with the pressure against the skin trade-off and the pressure entries from the jelly chapter.
bl-intro = A balloon is not a new solver and not a second soft-body type. One call lays out a closed UV-sphere particle shell, gives every edge one XPBD compliance and switches the body to XPBD; from then on it is an ordinary soft body driven by worldStep. This chapter follows the whole flight: the descriptor and its caps, the pressure that inflates the skin, the net gravity that reads as buoyancy, wind and a tether, the vent that makes it fall, and a complete Java program that runs the sequence.
bl-s1-title = 1. One call, one closed shell
bl-s1-p1 = soft_balloon_create takes a BalloonDesc by value: rings and segments lay out the UV sphere, center and radius place it, particle_mass is one mass per shell particle, edge_compliance is the XPBD compliance shared by every shell edge on the tension side, pressure is the initial internal pressure, and iterations is the number of Gauss-Seidel passes per substep. The shell has rings times segments plus two particles, the two extra being the poles. The call refuses fewer than two rings, fewer than three segments, a zero iteration count, a non-finite centre, a non-positive or non-finite radius or mass, a negative or non-finite compliance or pressure, and a shell above BALLOON_MAX_PARTICLES, which is 4096 particles.
bl-s1-p2 = The mesh comes with its constraints: every quad between two rings becomes two triangles, and every triangle call registers its three edges as distance constraints with shared edges de-duplicated, so the ring edges, the meridians, one diagonal per quad and the pole spokes all exist after creation. The body is switched to XPBD with the descriptor's iteration count and compliance before it is inserted; unlike softBodyCreate, there is no MassSpring phase to leave. The pressure field is applied in the XPBD predict step along the outward face normals of the closed shell.
bl-s1-ffm = The FFM block builds the by-value BalloonDesc by hand. There is no generated FFM wrapper for it, so the 72-byte layout is spelled out and passed through a FunctionDescriptor.of with JAVA_INT, ADDRESS and DESC; the block probes abi_supports_ffm() first, as every FFM host should, and then reaches soft_balloon_create through Linker, SymbolLookup and MemorySegment. The return is the same u32 id held in an int, so -1 is the refusal. One caveat is worth stating: FFM has no generated descriptors, so the offsets are the host's responsibility and must match the C struct.
bl-s1-p3 = The return is a dense SoftBodyId as a u32, or u32::MAX with the error slot set: ERR_NULL_POINTER for a null world, ERR_INVALID_ARGUMENT for the parameter checks above, and ERR_CAPACITY for a shell above 4096 particles. The Java method returns a long and maps the sentinel to -1, so check for a negative value once; the softBody entries take an int id, so keep the same 32 bits in an int for them.
bl-s2-title = 2. Pressure against the skin, not a gas law
bl-s2-p1 = Pressure is force per area. Every step the solver sums P times the area of each incident triangle along its outward normal, so the total outward push summed over the shell grows with the surface area. There is no volume term in that force and no gas mass behind it, which is the first half of the trade-off.
bl-s2-p2 = The second half is the skin. Every shell edge carries the descriptor's edge_compliance on the tension side; a larger compliance is a stretchier edge, so the same pressure reaches a larger radius before edge tension balances it. Compliance 0 is the documented inextensible skin, but on a pressurized body the solver cannot keep it inextensible and still inflate, so edges at or below 1e-9 are given a 0.2 Hz soft frequency. Iterations decide how well the projection converges, not how large the balloon becomes.
bl-s2-p3 = There is no P times V equals a constant here. P is a constant force density chosen by the host, not an amount of gas, so apart from the area term and the skin's own edge tension the value stays what the host set. If you need an enclosed volume that resists the pressure, that is the jelly chapter's model: a body with tetrahedra plus softBodySetVolumeConservation. A shell from soft_balloon_create carries no tetrahedra, volume conservation is not wired for it, and softBodyTotalVolume returns 0 for it.
bl-s2-p4 = softBodySetPressure is the runtime pump. A value above 0 enables the field, 0 or less disables it, and softBodyClearPressure removes it; both return true or false. Creating with pressure 0 leaves the shell uninflated and costs nothing per step, so the same body can start limp and be pumped up on the first frame. Venting is the same call with 0, after which the edges pull the skin back toward the rest lengths recorded at creation.
bl-s3-title = 3. Buoyancy is net gravity
bl-s3-p1 = There is no balloon buoyancy entry in the soft-body surface. The world buoyancy law belongs to the rigid-body force path, and pressure is an internal outward force: it inflates the shell but produces no net lift, because the pushes on opposite sides cancel. Lift is the sum of weight and the displaced air, and the hook for it is softBodySetGravity: the body's own gravity vector replaces world gravity for its free particles, so an upward vector is exactly the net acceleration.
bl-s3-p2 = Archimedes gives the vector: the net acceleration is g times the displaced air mass divided by the shell mass, minus one, and for a light shell that difference is positive. A sphere of radius 1 m displaces 4.18879 cubic metres; at 1.225 kilograms per cubic metre that is 5.131 kilograms of air against 194 particles times 0.02 kilograms, or 3.88 kilograms of shell, so 9.81 times 5.131 divided by 3.88 minus one is about 3.16 metres per second squared upward. Those are this chapter's example values, and the calculation is the point: choose particle_mass and radius so the ratio is above one, then write the resulting vector once.
bl-s3-p3 = The vector is stored per body and persists. World gravity is switched off for soft bodies on the solver side and replaced by this vector every step, so a body left at its creation default follows world gravity while a body given an upward vector keeps rising until something else acts. The vector carries no drag and has no terminal speed; wind drag and damping are the separate knobs that bound the speed, and the tether is what bounds the altitude.
bl-s4-title = 4. Wind, drag and the tether
bl-s4-p1 = softBodyApplyWind installs a constant wind acceleration on every free particle, like a sideways gravity, plus a linear air-resistance coefficient: the drag force is minus mass times drag times velocity, so drag is in inverse seconds and acts against the particle's own velocity rather than the wind's. Both components must be finite, and softBodyClearWind removes the field. The wind is per body and a new call replaces the previous field instead of adding to it.
bl-s4-p2 = The tether is the soft-body anchoring entry: softBodyAttachParticle binds one particle to a rigid body at a world point, converts that point to body-local coordinates once, and from then on the particle follows the rigid body rigidly, including rotation. The bottom pole is the last shell particle, at index rings times segments plus one, so a fixed body with the attach point at the pole's current position turns the free ascent into a moored balloon. softBodyDetachParticle releases it; an already free particle counts as success, so a second call is safe.
bl-s4-p3 = The two mechanisms compose: wind accelerates the shell sideways while the tether holds one pole, so the shell leans and swings around the anchor instead of drifting away. This binding has no rope length and no spring, it is a rigid follow, so the tether does not stretch; for an elastic line, anchor the particle to a dynamic body instead of a fixed one.
bl-s5-title = 5. Vent and land
bl-s5-p1 = Landing uses the same entries in reverse. softBodySetPressure with 0 disables the pressure, softBodyClearWind removes the drift, softBodyDetachParticle releases the tether, and softBodySetGravity with the downward vector restores weight. softBodySetDamping with a value from 0 up to but not including 1 multiplies every free particle's velocity by one minus d each step, so the shell stops oscillating instead of bouncing forever. The edge rest lengths still come from creation, so a vented shell settles toward the shape it was created in, not toward a wrinkled rag.
bl-s5-p2 = The floor needs two pieces: a fixed body with a half-space collider, and collision proxies on the shell. softBodyEnableCollision creates one dynamic ball collider per free particle with the given radius and registers it in the world's proxy table; the proxies are what the rigid floor pushes against. The landing test is a read: softBodyReadAabb writes the min and max corners plus the centroid, and the centroid is the average of the particle positions, so its y is the altitude of the shell. The lowest particle touching the floor is min.y, not the centroid.
bl-s5-p3 = As everywhere in the soft-body family, there is no per-body step: softBodyStepMassSpring and softBodyStepImplicit validate their arguments and refuse with ERR_UNSUPPORTED, and worldStep advances every soft body in the world. The loop above is one worldStep per frame at 60 Hz; softBodyDestroy removes the balloon and its proxies when the scene is done.
bl-s6-title = 6. The complete program
bl-s6-p1 = The program is one file: a fixed half-space floor, one soft balloon created by one call, the upward net gravity that reads as buoyancy, a sideways wind with drag, the bottom pole tethered after one second of free ascent, two seconds of moored drift, then the vent, the release, the weight restored and a loop that steps until the lowest particle reaches the floor. Every entry is checked where it is called, so a refusal names itself instead of turning into a silent zero later.
bl-s6-p2 = The two reads at the end are the useful ones: the centroid altitude says how high the shell is, and min.y says whether it has actually landed. The values themselves depend on the constants you choose, which is the point of the pressure and mass arithmetic above: pressure and compliance set the inflated size, particle mass and radius set whether it rises, and the tether sets the ceiling.
bl-s6-p3 = The chapter is one line of composition: soft_balloon_create is the shell, pressure is the inflate, per-body gravity is the buoyancy, wind and the anchor are the drift and the tether, and the vent plus the floor are the landing. None of those is balloon-specific beyond the one call; every other entry is the soft-body surface the jelly chapter already introduced.
ff-tag = // tutorial · force fields
ff-title = World-level forces: buoyancy, fields and gravity
ff-desc = One ExternalForceLaw per world carries buoyancy, the electromagnetic force, a spring and point gravity, each behind its own flag and applied to every dynamic body; one more law adds pairwise Newtonian gravity, and three small worlds read the report counters back.
ff-intro = An external force is data, not a call per frame: hand the struct to world_set_external_force_law and every world_step evaluates the same four blocks once, while world_clear_external_force_law removes it before the next step. The spring block lives in the same struct and is listed in the field table only.
ff-s1-title = One law per world, four blocks, one master flag
ff-s1-lead = The struct is passed by value and its fields fall into four groups: buoyancy, electromagnetic, spring and point gravity. Each group has its own Bool, and the master flag enabled decides whether the world keeps the law at all: with 0 the setter still returns true, but the world stores no law and a read hands back a zeroed struct.
ff-s1-col-block = Block
ff-s1-col-fields = Fields
ff-s1-col-force = Force on each dynamic body
ff-s1-r1-block = buoyancy
ff-s1-r1-fields = buoyancy_gravity, fluid_density, displaced_volume
ff-s1-r1-force = minus buoyancy_gravity times the fluid density times the displaced volume
ff-s1-r2-block = electromagnetic
ff-s1-r2-fields = charge, electric_field, magnetic_field
ff-s1-r2-force = charge times the electric field plus charge times the velocity cross the magnetic field
ff-s1-r3-block = spring
ff-s1-r3-fields = spring_anchor, spring_stiffness, spring_damping
ff-s1-r3-force = minus stiffness times displacement, minus damping times velocity
ff-s1-r4-block = point gravity
ff-s1-r4-fields = gravity_source, gravitational_parameter
ff-s1-r4-force = GM times the body mass over r squared, toward the fixed source point
ff-s1-valid = The law is validated once, at install time: every vector and scalar must be finite and fluid_density, displaced_volume, spring_stiffness, spring_damping and gravitational_parameter may not be negative, while charge may be. A rejected input returns false or 0 and leaves ERR_INVALID_ARGUMENT in the error slot.
ff-s1-read = Read it with world_get_external_force_law, which copies the installed law out; a world that was cleared or never configured reads back zeroed. This differs from the collision masks: every field of the external force law is readable.
ff-s1-limit = This is a world-level API. The header has no per-body setter or switch for the law, and no per-body charge, displaced volume or spring parameters: one law per world, and every dynamic body shares the same numbers.
ff-s2-title = Buoyancy: the crate that floats
ff-s2-lead = The buoyancy block needs two scalars, the fluid density and the displaced volume, plus a gravity vector for direction. The force is minus buoyancy_gravity times their product, so passing the world gravity yields an upward push.
ff-s2-mass = The crate's mass comes from its collider: one cubic metre at 500 kg per cubic metre is 500 kg and weighs 4905 N; displacing one cubic metre of water gives 9810 N of buoyancy, a net 4905 N upward. Mass and displaced volume are independent, and both numbers are scene data.
ff-s2-scope = There is exactly one way for a body to take part: it must be dynamic. The law walks the world's dynamic bodies and adds the same force to each, while fixed and kinematic bodies never take part. Keeping a body out means making it non-dynamic.
ff-s2-limit = The law knows nothing about a surface: the displaced volume is a constant, with no submerged fraction and no depth. The crate keeps accelerating upward unless the host shrinks displaced_volume with its own waterline or clears the law; with the collider density equal to the fluid's, buoyancy and weight cancel exactly.
ff-s3-title = The electromagnetic force: a charge that curves
ff-s3-lead = The electromagnetic block is likewise one world-level set: a charge, an electric field and a magnetic field. Each step, for each dynamic body, it evaluates charge times the electric field plus charge times the velocity cross the magnetic field, with the velocity read at the start of the step.
ff-s3-bend = An electric field along plus x accelerates the particle along x, and a magnetic field along plus z bends the velocity toward minus y: the magnetic force is perpendicular to the velocity, so it turns the direction without changing the speed, and the track curves in the xy plane while the electric field pushes it along.
ff-s3-mass = The mass again comes from the collider: a ball of radius 0.05 m at density 500 is 0.26 kg. An electric field of 2 V per metre gives about 7.6 metres per second squared, and a magnetic field of 5 tesla at 1 metre per second gives about 19 metres per second squared of turning.
ff-s3-limit = The charge belongs to the world, not to a body: every dynamic body in a world carries the same charge, and its sign is that one number. Two charge signs in one scene need two worlds, or the per-body force calls.
ff-s4-title = Pairwise Newtonian gravity: a cloud that pulls itself together
ff-s4-lead = Pairwise gravity is not part of ExternalForceLaw: its struct is NewtonGravityLaw and its entry is world_set_newton_gravity_law, also world-level and also carrying enabled. Its four fields are the gravitational constant, a minimum distance, a maximum distance and the flag.
ff-s4-pair = Each pair of dynamic bodies attracts the other with the gravitational constant times both masses over r squared, evaluated once on the upper triangle and written symmetrically by Newton's third law. The minimum distance floors the denominator, and a maximum distance of 0 means no cut-off. The header suggests 6.67430e-11 for real gravity and a larger value at game scale.
ff-s4-mass = Both masses are the collider-derived mass. A body whose mass comes only from additional_mass and has no collider reports 0, so it neither attracts nor is attracted; mps-core's interaction module documents that limit.
ff-s4-limit = This is a direct upper-triangle O(n squared) loop, and only beyond a thousand bodies is an approximation such as Barnes-Hut worth it. The two laws can be installed in one world at the same time, each owning its own force, neither replacing the other.
ff-s5-title = Reading the report counters back
ff-s5-lead = world_get_custom_physics_report copies the previous step's CustomPhysicsReport. There is one entry, no per-force-type breakdown call, and its six fields are the whole readable surface.
ff-s5-col-field = Field
ff-s5-col-meaning = Meaning
ff-s5-r1-meaning = the sum of the per-type body counts, at least 1 once anything was applied
ff-s5-r2-meaning = bodies the air drag law touched
ff-s5-r3-meaning = the largest per-type body count among the external laws, not a de-duplicated total
ff-s5-r4-meaning = the sum of every force logged this step; world gravity is not in it because the solver applies it independently
ff-s5-r5-meaning = the aerodynamic drag total
ff-s5-r6-meaning = the step's largest Reynolds number
ff-s5-count = external_force_body_count takes the maximum per-type body count, so one body that feels buoyancy and the electromagnetic force at once still counts 1, not 2. Read it as a body count, never as a sum.
ff-s5-stale = The report is replaced only when the step produced at least one contribution; otherwise it keeps the previous numbers, so the first read after clearing a law can still be the old value.
ff-s5-arena = Shared-arena mode mirrors the same numbers into the ForceSummary block: offset 0 is the largest Reynolds number, 8 to 32 the three external force components, 32 to 56 the three drag components, 56 the drag body count and 60 the external force body count.
ff-s5-jni = A JVM host cannot read these counters: mps-jni exports bindings for worldSetExternalForceLaw, worldClearExternalForceLaw and worldSetNewtonGravityLaw, but no report read and no external force law getter. A Java host that needs the counters goes through the C ABI or the FFM path below.
ff-s6-title = The same scene in C, Java 21, Java 25 and Rust
ff-s6-lead = Three worlds, one block each: a crate in water, a charged particle in vacuum and a three-body gravity cloud. The C and FFM versions read all three reports back; the JNI version stops at positions.
ff-s6-c = All three worlds advance in one loop, where one hundred and twenty steps are two seconds; one report read per world after the loop.
ff-s6-jni = The Java version wraps the twenty-seven-argument setter in one helper that keeps the JNI declaration's order, and it does not read the report because MPSNative has no entry for it. Positions come back from a twenty-four-byte Arena segment through rigidBodyGetTranslationOut.
ff-s6-ffm = The FFM version calls abi_supports_ffm first to confirm the probe library, then resolves symbols through Linker.nativeLinker and SymbolLookup.loaderLookup. The structs travel by value, so ExternalForceLaw, NewtonGravityLaw and the report are described as MemoryLayouts; the probe library statically links mps-core, so the world entries appear in the same export table as rlib re-exports.
hr-tag = // tutorial · hair
hr-title = Hair: 200 strands in a wind field, gravity off and back on
hr-desc = Build hair as a strand soft-body system: describe 200 roots and directions, build 200 soft bodies where each strand is one chain, run a styling phase with gravity off and a falling phase with it back on, and read the particles back through the per-strand soft-body id.
hr-intro = Hair brings no solver of its own. A hair system is a bookkeeping layer on top of soft bodies: one strand is one soft body, a chain of point masses joined by springs between neighbours; the system builds 200 of them at once, binds them to a head rigid body, and pushes one wind field and one gravity scale into every strand. This page builds that system step by step on the C surface, then shows the complete scene three times: C, JNI and FFM.
hr-s1-title = 1 · One strand is a 96-byte descriptor
hr-s1-p1 = HairStrandDesc has eight fields, all describing one strand in local space: root_local is the root position in the attached body's local space, direction is the growth direction (normalized again internally), segment_count is the number of segments, length is the whole strand, segment_radius is the radius of one segment, stiffness and damping parameterize the chain springs, and density is the material density.
hr-s1-p2 = hair_system_create validates every descriptor in one pass: root_local and direction must be finite, segment_count must be between 1 and 64, length, segment_radius and density must be greater than zero, and stiffness and damping must not be negative. strand_count must be between 1 and 512, strands must not be null, and attached_body must exist in the world. If any check fails the call returns u32::MAX and last_error_code names the reason.
hr-s1-p3 = The returned id is stable: it starts at 0, increases monotonically, and is never reused after a removal, so a stale id can never resolve to a different hair system. Note that 0 is a legal id and only u32::MAX reports failure. A stiffness of 0 does not mean no spring: build replaces it with k = 1e3. The header describes damping as 0 to 1, but the call only rejects negative values and enforces no upper bound.
hr-s1-p4 = The descriptor array is one compact block of 96-byte entries: root_local at 0, direction at 24, segment_count at 48, length at 56, segment_radius at 64, stiffness at 72, damping at 80, density at 88. Two hundred strands are exactly 19,200 bytes, handed to the engine in one call.
hr-s2-title = 2 · Build: geometry, mass and the head coupling
hr-s2-p1 = create only records the descriptors; it creates no geometry. hair_system_build does the instantiation: each strand becomes segment_count + 1 particles, the segment length is length divided by the segment count, and consecutive particles are joined by a spring; a node's mass comes from the density and the cylinder volume, density times PI times the radius squared times the segment length. The build happens once: a second call returns false and reports 5 (unsupported), so rebuilding means remove followed by create. One last thing worth knowing: there is a single solve path (the upstream XPBD solve inside world_step), and it builds an edge from the endpoint pair and the rest length without reading the spring constant back, so stiffness and damping describe how the chain is constructed rather than a knob that directly changes how the hair feels.
hr-s2-p2 = There is exactly one coupling channel: build takes the head's current pose, transforms root_local into world space, and binds particle 0 to the head body. Before every solve, that root particle is written back to the head pose, so the hair travels with the head. Direction is not affected by the head pose: direction is normalized but not rotated by the head's orientation, so if the head is not at identity rotation at build time the strand's initial direction is effectively a world direction. To avoid the ambiguity, build while the head is at its final translation and has no rotation.
hr-s2-th1 = Item
hr-s2-th2 = What build writes
hr-s2-r1c1 = Particles
hr-s2-r1c2 = segment_count + 1 per strand, spaced by the segment length along direction, with the root placed in world space.
hr-s2-r2c1 = Mass
hr-s2-r2c2 = a node's mass computed from density and the cylinder volume; every node of one strand gets the same mass, so it is a material parameter rather than a per-node control.
hr-s2-r3c1 = Edges
hr-s2-r3c2 = one spring between consecutive particles, one per segment, with the descriptor's stiffness, replaced by 1e3 when it is 0.
hr-s2-r4c1 = Environment
hr-s2-r4c2 = the wind field stored at that moment (an acceleration plus a fixed 0.1 per second linear drag), and the world gravity multiplied by the gravity scale.
hr-s2-r5c1 = Root
hr-s2-r5c2 = particle 0 is bound to the head body and written back to its pose every step; force does not flow back into the head, so the hair never drags it.
hr-s2-r6c1 = Collision
hr-s2-r6c2 = no collision proxies and neither self nor cross collision, so strands collide neither with the head collider nor with each other.
hr-s2-p3 = The last row is the one most easily misread: attached_body and its collider are two different things. Hair follows the body's pose; the head's ball collider is for the rest of the world, and deleting it changes nothing for the hair. Soft bodies do have a separate collision-proxy mechanism (soft_body_enable_collision), but hair_system_build never enables it and the hair API exposes no way to.
hr-s3-title = 3 · What 200 strands cost
hr-s3-p1 = Cost has a structural part and a per-frame part. Two hundred strands of sixteen segments are 200 soft bodies, 3,400 particles and 3,200 springs: strand count times segment count is the whole workload. Both caps live in create: at most 512 strands per system and 64 segments per strand, so 200 by 16 uses about 39 percent of the strand cap and 25 percent of the segment cap.
hr-s3-p2 = The per-frame cost sits in world_step; there is no per-strand solver entry. Every soft body in the world is advanced by the same solve, and each strand is a separate soft body with its own state and its own upstream mirror. So the fixed cost scales with the number of strands and the variable cost with strands times segments: the same 3,400 particles are far more expensive split into 200 strands than packed into one soft body, and many short strands are always dearer than few long ones.
hr-s3-p3 = Read-back is charged per strand too: rendering all 200 strands costs 200 hair_system_strand_soft_body calls plus 200 soft_body_read_particles calls per frame. There is no batched form, so culling to what is visible, or reading only when needed, pays off. The genuinely cheap one-off is the descriptor array: 19,200 bytes, passed once.
hr-s4-title = 4 · Wind field and gravity scale: style, then fall
hr-s4-p1 = Wind is an acceleration vector in metres per second squared applied to every free particle, like a sideways gravity, and the engine adds a fixed linear drag of 0.1 per second (F equals m times the wind acceleration minus m times 0.1 times the velocity). That coefficient is not on the interface and cannot be changed. The root particle is held by the head pose, so the wind only moves the other particles.
hr-s4-p2 = Gravity is not a per-strand vector but a scale: a strand's gravity is the world gravity times this scale, 1 by default after create. Every set call re-derives it from the current world gravity, so 0 really turns gravity off and 1 really restores it; negative and non-finite values are rejected with 2. Both settings may be called before build: the value is stored on the system and written into every strand at build time.
hr-s4-p3 = The two phases of this page ride on that scale. Set it to 0 and the hair is blown into shape by the wind without falling, which is the styling pass; set it back to 1 and the strands drop from the styled pose, and the measured tip height falls clearly. The wind stays on throughout: it keeps pushing while gravity pulls, so the final pose is a balance of the two, not a plain hang.
hr-s5-title = 5 · Read-back: the strand-to-soft-body link
hr-s5-p1 = Rendering needs particles, not descriptors. hair_system_strand_soft_body returns the soft-body id behind one strand by index, and is only valid after build; an unknown id or an out-of-range index returns u32::MAX (-1 on the Java side). That id is an id in the world's soft-body set, so every soft_body_* read accepts it: particles, edges and strain all read back.
hr-s5-p2 = The particle count is known: segments plus one, with particle 0 the root and the last particle the tip. So there is no probe-then-allocate step as on a cloth; allocate once from the segment count, and pass a null inverse-mass pointer since only positions are needed. A position is a 24-byte Vec3, and the last particle's y is the tip height this page compares between the two phases.
hr-s6-title = 6 · The complete scene: C, Java 21, Java 25 and Rust
hr-s6-p1 = The three versions below are the same scene: a fixed head with a ball collider, 200 strands, a styling pass followed by a falling pass, and the mean tip height of both phases printed at the end. The values, the call order and the comments match across the three; only the binding differs. Hair is reachable all three ways, so no tab is omitted here: C calls the header, and JNI and FFM each bind the same set of C symbols.
hr-s6-p2 = The C version calls the header's names directly; Bool is a one-byte struct, so success is tested through ._0, and errors are read with last_error_code. The JNI version uses a static import from MPSNative: hairSystemCreate returns a long, but it routes the C id through the handle helper, so an id of 0 arrives as -1; the example therefore treats -1 as the legal id 0, and only 0xFFFFFFFF is the C failure value. The FFM version uses Linker, SymbolLookup and MemorySegment: it calls abi_supports_ffm first to confirm the library carries the plain extern C surface, then binds the same hair_system_create by name, and both id 0 and u32::MAX arrive as the C values.
hr-s6-p3 = All three versions finish with hair_system_remove, which deletes the system and all 200 strand soft bodies while the head body and its collider stay. To change the hairstyle, remove and create again: calling build on an already-built system is refused with 5.
rk-tag = // tutorial · knots
rk-title = Knots: topology input, strand indexing and a slip measurement
rk-desc = Create a knot system with rope_knot_create, let rope_knot_build generate the per-strand soft bodies and collision proxies, tie an overhand knot and a bowline, pull tight, load with wind, and read positions and strain back per strand to measure whether the knot slips.
rk-intro = A knot is the topology layer of a rope: behind one knot id sit one or more soft bodies, each a chain of particles joined by XPBD distance constraints. This page goes in four steps — the pattern tag and its descriptor values, what build actually generates and what each particle weighs, strand indexing so each strand can be read back, and finally a held end plus a wind load with three readings that separate a knot that tightened from one that pulled open.
rk-s1-title = 1 · Topology input: five pattern tags and seven descriptor values
rk-s1-p1 = rope_knot_create only creates the system, not the geometry: it takes a pattern, a strand_count, control points and four physical values, and returns a stable knot id. On failure it returns u32::MAX and writes the reason into last_error_code (abiLastErrorCode on the Java side). The pattern is a tag: 0 overhand, 1 figure-eight, 2 square braid, 3 round braid, 4 custom; anything else is ERR_INVALID_ARGUMENT. strand_count must be in 1..=16 and is ERR_CAPACITY outside it; it is not geometry, and only the braids use it.
rk-s1-p2 = There is no bowline tag: the enum has exactly those five values. A bowline is a custom knot, pattern 4, handed in as a polyline: custom requires a non-null control_points, at most 256 points (more is ERR_CAPACITY) and every component finite, otherwise ERR_INVALID_ARGUMENT. The code below is the overhand create and a 17-point bowline create — the standing part, the small loop and the tail that runs back through it are all in the points.
rk-s1-p3 = All four physical values are validated at create time: radius must be finite and greater than zero and is the collision-proxy ball radius; stiffness must be finite and zero or more, and build turns it into the compliance 1/stiffness, using 1e-4 when it is zero; self_friction must be finite and zero or more and ends up on every proxy collider; density must be finite and greater than zero and decides the particle mass at build. Any invalid value returns u32::MAX and no system is created.
rk-s1-p4 = start and end are not part of create: it stores the descriptor only and leaves the geometry to build, so the same id can be created first and placed later.
rk-s2-title = 2 · Build: the geometry is a generated point sequence
rk-s2-p1 = rope_knot_build(world, id, start, end) treats start → end as the span: the overhand lays 24 particles along it with one full sine turn on one perpendicular axis whose amplitude is radius; the figure-eight lays 32 particles and two turns; the braids wind a 4-turn helix along the span, 20 particles per strand, with the phase split by strand_count; a custom pattern uses its control points and the span plays no part in the shape.
rk-s2-p2 = The span is still validated: a length below 1e-9 is ERR_INVALID_ARGUMENT, and that check runs before the pattern is consulted, so a custom knot must still be given a non-degenerate span. A strand needs at least two points, otherwise build refuses it with ERR_INVALID_ARGUMENT (too few points). Building an already built id is ERR_UNSUPPORTED, an unknown id is ERR_NOT_FOUND, and a non-finite endpoint is ERR_INVALID_ARGUMENT.
rk-s2-p3 = Every particle is free and its mass follows from the density: density × π × radius² × spacing, where spacing is the span length divided by (points − 1); a braid is measured as 20 points, so the span is divided by 19. A custom pattern uses the span length, not the length of its own polyline, so the way to change the per-particle weight is the span or the density. Each strand body carries one XPBD parameter set: 8 iterations, with the compliance described above.
rk-s2-p4 = Build also enables collision coupling: every free particle gets a dynamic ball proxy of radius radius, and the proxy friction is patched to self_friction. Particles of the same soft body never collide with each other (each body gets one collision-group bit and filters its own bit out), so a strand's own segments never touch; only different strands do. That single fact decides whether a knot can hold below.
rk-s3-title = 3 · Strand indexing: how many soft bodies sit behind one id
rk-s3-p1 = rope_knot_strand_soft_body(world, id, strand_index) turns a strand index into a soft-body id: the overhand, the figure-eight and a custom pattern own a single strand, so the only valid index is 0; the braids own one body per strand, indexed 0 to strand_count − 1 in creation order. An index out of range — or any index before build, when the strand list is still empty — returns u32::MAX with ERR_INVALID_ARGUMENT; a system that does not exist is ERR_NOT_FOUND.
rk-s3-p2 = The number returned is the dense soft-body id the soft_body_* entries take, so each strand can be read, given gravity or attached to a rigid body on its own. Both readers are two-stage: with a null out_pos, soft_body_read_particles still returns the total particle count, so size the buffer from it and read again; soft_body_read_stress first returns the total and then writes one strain per edge, (current length − rest length) / rest length.
rk-s3-p3 = The strand order is worth remembering: build generates the polyline list from the pattern and then inserts one body per entry in that order, so strand i of a braid is index i. Teardown removes the proxies before the soft bodies, and after rope_knot_remove every strand index is dead.
rk-s4-title = 4 · Pull tight, load, and measure the slip
rk-s4-p1 = A knot has no pin argument: every particle is free, so holding one end is your job. Create a fixed body at the first particle's position and attach particle 0 to it with soft_body_attach_particle; an attached particle is driven from the body pose every step, so that end is genuinely held while the rest stays free.
rk-s4-p2 = The load is the wind field, not a point force: rope_knot_set_wind stores the vector on the system and calls apply_wind(accel, 0) on every strand, which is a constant acceleration on each free particle (F = m·a − m·drag·v with drag 0 here). Build re-applies a stored wind to the strands it creates, so setting the wind before build is not lost. A field plus a held end is what makes the test a pull.
rk-s4-p3 = Three numbers, all from the read-backs, decide the slip: reach is the straight distance from the tail to the held end; bulge is the largest distance of any particle from that end-to-end line, i.e. whether the turns are still there; peak strain is the largest edge strain, i.e. how much the rope itself stretched. Read it this way: reach and peak strain settling means the load path is elastic; bulge falling towards zero while the strain stays put means the knot pulled open.
rk-s4-p4 = A single-strand overhand and a single-strand bowline are one soft body each, and a strand's own particles never collide, so there is no contact at all between the standing part and the tail; if the readings show bulge collapsing to zero, the knot has physically opened. Making a knot grip takes at least two soft bodies: use a braid, or split the standing part and the tail into two custom knot systems so they collide — only different bodies touch, and the friction they use is self_friction.
rk-s5-title = 5 · Cost and teardown
rk-s5-p1 = The cost can simply be counted: the overhand is 1 soft body, 24 particles, 23 distance constraints and 24 proxies; the figure-eight is 32 / 31 / 32; each braid strand is 20 particles, 19 edges and 20 proxies, multiplied by the strand count; a custom knot has as many particles as control points (up to 256) and one edge fewer. A proxy is a real dynamic rigid body plus a ball collider and enters the broad phase, so the expense of a knot sits in the proxies, not in the distance constraints.
rk-s5-p2 = The solve cost per strand is fixed: 8 Gauss-Seidel projections, run by world_step for every soft body in the world. That 8 cannot be changed through the knot API — build writes it into the body's solver. Particle mass is computed at build, and neither a later wind nor a friction change touches it.
rk-s5-p3 = There is one teardown path: rope_knot_remove takes the proxy bodies and colliders down first and then removes the soft bodies; removing the same id twice is ERR_NOT_FOUND, as is an unknown id. world_destroy handles whatever is left.
rk-s6-title = 6 · The complete program: C, Java 21, Java 25 and Rust
rk-s6-p1 = All three versions do the same thing: create a world, create an overhand knot, build it, fetch strand 0, attach particle 0 to a fixed body, set the wind, step 240 frames, then read back and print reach / bulge / peak strain. C uses the generated header's names, JNI uses the camelCase names of org.polaris2023.mps.MPSNative, and FFM has no wrapper layer: it looks the C names up with a Linker.
rk-s6-p2 = One return value on the JNI path needs care: ropeKnotCreate returns the id through the handle failure mapper, so u32::MAX (failure) arrives in Java as 4294967295 while the id-0 system — the first knot in a world — arrives as -1. Test failure with abiLastErrorCode(), which a successful create clears, not with the sign; the int-id side maps a negative argument to 0, so passing -1 back for the first knot still lands on id 0. It runs, but the sign is not the contract.
rk-s6-p3 = There are no ropeKnot* names on the FFM side: what you can look up are the C symbols such as rope_knot_create, plus the abi_supports_ffm() probe (it returns struct Bool, one byte). The code checks the probe first and then finds each symbol, so a missing export names itself in the exception; Vec3 is passed by value, so the descriptor carries a 24-byte struct layout rather than three separate doubles. FFM sees the raw u32 id: 0 is a valid knot and -1 is u32::MAX on failure.
sv-tag = // tutorial · servo bodies
sv-title = Servo bodies: a position gimbal and a velocity wheel
sv-desc = Hand a rigid body to a PD or PID controller: servo_body_create builds it, four target setters point it, one servo_body_update per step drives it, and this is what really happens once the target moves.
sv-intro = A servo body is the sixth body type: it drives a dynamic rigid body toward a target by writing velocities rather than by pushing forces. This page walks from the create call to a complete scene, a gimbal held by a position target and a wheel spun by an angular velocity target, and asks what happens once the target moves every second. Every C entry named here is declared by the generated rigid_body.h and every Java name is exported by mps-jni.
sv-s1-title = Build it, then give it four targets
sv-s1-p1 = servo_body_create does three things in one call: insert a dynamic rigid body, parent a collider to it, and register a PD or PID controller for it. Every later entry addresses that controller by id, and the body stays an ordinary rigid body, so gravity, contacts and sleeping apply to it as usual.
sv-s1-cap = The ten servo-body entries as the header declares them.
sv-s1-p2 = A failed create returns u32::MAX and leaves the reason in last_error_code; gains must be finite and non-negative, and the shape parameters must be finite too. A successful id is a dense id, the first servo body of a world gets 0, and 0 is a valid id.
sv-s1-tab1-h1 = Argument
sv-s1-tab1-h2 = Meaning
sv-s1-tab1-h3 = Accepted values
sv-s1-tab1-r1c1 = shape
sv-s1-tab1-r1c2 = The shape descriptor the collider builders take: Cuboid reads a, b and c as half extents, Cylinder reads a as half height and b as radius
sv-s1-tab1-r1c3 = finite parameters, positive wherever the shape needs them
sv-s1-tab1-r2c1 = translation
sv-s1-tab1-r2c2 = the initial world position, which is also the first position target
sv-s1-tab1-r2c3 = finite
sv-s1-tab1-r3c1 = kp
sv-s1-tab1-r3c2 = proportional gain, applied on every axis
sv-s1-tab1-r3c3 = finite and at least 0
sv-s1-tab1-r4c1 = kd
sv-s1-tab1-r4c2 = derivative gain, applied on every axis
sv-s1-tab1-r4c3 = finite and at least 0
sv-s1-tab1-r5c1 = ki
sv-s1-tab1-r5c2 = integral gain: 0 selects the pure PD controller, anything above 0 the full PID one
sv-s1-tab1-r5c3 = finite and at least 0
sv-s1-tab1-r6c1 = axes
sv-s1-tab1-r6c2 = bitfield of the axes the controller touches: 1 LinX, 2 LinY, 4 LinZ, 8 AngX, 16 AngY, 32 AngZ; 0 means all of them
sv-s1-tab1-r6c3 = a u8, extra bits truncated
sv-s1-p3 = All four setters return a Bool and all four only write the target, never the body: no force, no motion, no wake. Their arguments are world space, and the quaternion is passed as i, j, k, w.
sv-s1-tab2-h1 = C entry
sv-s1-tab2-h2 = MPSNative entry
sv-s1-tab2-h3 = What it drives
sv-s1-tab2-r1c1 = servo_body_set_target_position
sv-s1-tab2-r1c2 = servoBodySetTargetPosition
sv-s1-tab2-r1c3 = the position term: the body is pulled toward this world point
sv-s1-tab2-r2c1 = servo_body_set_target_rotation
sv-s1-tab2-r2c2 = servoBodySetTargetRotation
sv-s1-tab2-r2c3 = the orientation term: the world rotation to reach, and a zero quaternion is refused
sv-s1-tab2-r3c1 = servo_body_set_target_velocity
sv-s1-tab2-r3c2 = servoBodySetTargetVelocity
sv-s1-tab2-r3c3 = the velocity term: the world-space linear reference
sv-s1-tab2-r4c1 = servo_body_set_target_angular_velocity
sv-s1-tab2-r4c2 = servoBodySetTargetAngularVelocity
sv-s1-tab2-r4c3 = the velocity term: the world-space angular reference, and this is what a wheel lives on
sv-s1-p4 = Validation is the same on all four: an unknown id reports ERR_NOT_FOUND and NaN or any non-finite value reports ERR_INVALID_ARGUMENT. Nothing else is range checked, so any finite target is accepted, including one the body should only reach a second from now.
sv-s1-p5 = The defaults carry meaning. The position target is the initial position, the rotation target is identity, and both velocity targets are zero. A wheel that should only be velocity driven therefore has to pass kp 0: the same kp feeds both position terms, linear and angular, so any non-zero kp pulls the wheel back to its birth pose and it never spins up.
sv-s2-title = The one call per step
sv-s2-p1 = servo_body_update does not advance the world. It reads the pose and velocity the last world_step left, computes a velocity correction, adds it to the body's current velocity and returns. The body does not move at that moment; the next world_step integrates the new velocity into a displacement.
sv-s2-cap = Order and waking.
sv-s2-p2 = The order decides one dt of phase. After world_step the correction lands in the following step, one step behind the state it was computed from; before it, the step being predicted integrates the correction itself and the phase is one dt shorter. Both orders are supported, but never switch between them without retuning, because the switch changes exactly that phase.
sv-s2-p3 = A moving target is not smoothed in any way. The correction is as large as the jump: with kp 60 and dt 1/60, kp times dt is 1, so the whole position error is consumed in a single step, and a 0.25 m jump asks for 15 m/s. There is no force budget and no speed limit here, so a target can jump harder than any actuator could, and the price is acceleration and tunnelling.
sv-s2-p4 = Sleeping is the host's problem. Neither a setter nor the update wakes the body, a servo that has been still long enough is put to sleep, and a sleeping body is excluded from the integration: the update keeps returning TRUE while the velocity it wrote is ignored by the next step. Take the packed handle from servo_body_get_rigid_body_handle, call rigid_body_wake_up, and the new target starts to act.
sv-s2-p5 = Reading back takes three entries: translation, linear velocity, and the packed handle of the underlying body. There is no angular-velocity reader and no reader for the current targets; pose and angular velocity have to go through the handle and the general rigid_body_* entries.
sv-s3-title = Gains and stability
sv-s3-p1 = kp has units of 1/s, because it turns metres into metres per second. kd is dimensionless, because it turns a velocity error into a velocity. ki accumulates the pose error per dt and so carries 1/s squared. All three act on every axis: the axes bitfield masks axes, it does not offer per-axis gains.
sv-s3-cap = The shape of one update.
sv-s3-p2 = The correction is added to the current velocity instead of being assigned, so kd means how much of the velocity error is removed: kd equal to 1 removes all of it in one update, below 1 leaves a residue, above 1 flips the residue's sign. The position term works the same way: kp times dt is the fraction closed per step, and 60 at 60 Hz is exactly 1, so the error is gone in one step and the motion looks like a teleport.
sv-s3-p3 = A ki above 0 accumulates the pose error, and no entry in the surface clears that accumulator: a target the body cannot reach only makes the integral grow, which is windup, and destroying the servo is the only reset. The gains themselves are fixed at creation as well, because no entry rewrites kp, kd or ki.
sv-s3-p4 = Collisions still happen. A servo body is an ordinary dynamic body, so world_step resolves its contacts as usual, and overwriting a velocity does not make it invincible: a very large kp makes it chatter against a wall, because the contact constraint rewrites the velocity on every step and the next update writes it back.
sv-s4-title = Servo body or joint motor
sv-s4-p1 = Both push a mechanism toward a target, but they live on different layers: one inside the constraint solver, one outside it.
sv-s4-tab1-h1 = Aspect
sv-s4-tab1-h2 = Joint motor
sv-s4-tab1-h3 = Servo body
sv-s4-tab1-r1c1 = What it acts on
sv-s4-tab1-r1c2 = one joint coordinate between two bodies
sv-s4-tab1-r1c3 = one whole dynamic body, with no second body needed
sv-s4-tab1-r2c1 = How it is configured
sv-s4-tab1-r2c2 = a target, a stiffness, a damping and a maximum force
sv-s4-tab1-r2c3 = kp, kd and ki at creation, and no maximum force at all
sv-s4-tab1-r3c1 = Where the force comes from
sv-s4-tab1-r3c2 = the solver's spring rows, capped by the maximum force
sv-s4-tab1-r3c3 = one velocity write per update, bounded by no force budget
sv-s4-tab1-r4c1 = When it acts
sv-s4-tab1-r4c2 = on every world_step, on its own
sv-s4-tab1-r4c3 = only when servo_body_update is called
sv-s4-tab1-r5c1 = How it is removed
sv-s4-tab1-r5c2 = world_remove_impulse_joint
sv-s4-tab1-r5c3 = servo_body_destroy, taking the body and its collider along
sv-s4-p3 = So: for an actuator a load can push back on, use a joint motor, whose maximum force is its physical ceiling; for an object that must arrive somewhere or hold a velocity, use a servo body, which spends velocity rather than force and pays for it by having no force budget at all. A gimbal can hang a plate in the air not because it holds gravity back, but because it removes the velocity gravity adds on every step.
sv-s5-title = The working scene: gimbal and wheel
sv-s5-p1 = The same scene in four write-ups. The world has gravity, the gimbal is a plate held by a position target that moves once a second, and the wheel is a cylinder driven by an angular-velocity target around its own axis; both come from the same create entry and differ only in gains and target.
sv-s5-p2 = The ten C entries and the ten Java names map one to one and differ only in spelling. The FFM side needs no binding at all: mps-ffm carries the abi_* probes and the formula layer's error channel and no servo entries, so the probe library is loaded first to confirm abi_supports_ffm, and the servo_body_* symbols are then taken from the world library by name and down-called through Linker.
sv-s5-p3 = The JNI side has an id trap: servoBodyCreate reports the dense id through the handle failure contract, which treats 0 as a failure, so the first servo body of a world arrives in Java as -1 and every later call is treated as an unknown id. The C entry returns 0, and 0 is valid there. The JNI snippet above claims id 0 with a throwaway parked outside the scene for exactly that reason.
sv-s5-p4 = Once it runs, servo_body_get_translation shows whether the gimbal followed its new target; linear velocity has a reader of its own, while angular velocity has to go through the body handle. Soften a gimbal by lowering kp and stiffen it by raising kp; how fast the wheel reaches its speed is kd's business. Every number is fixed at creation, so changing a gain means rebuilding the servo.
sr-tag = // tutorial · soft against rigid
sr-title = Soft against rigid: a ball on a stack and a sheet on a sphere
sr-desc = A soft ball dropped on a rigid box stack and a soft sheet draped over a fixed sphere: how proxy colliders connect a soft body to rigid contacts, what the mass ratio decides, which parameter actually owns contact stiffness, and what the iteration counts change.
sr-intro = There is no dedicated soft-rigid equation. With collision enabled, every free particle gets a dynamic ball proxy, and the world's narrow phase and contact solver treat each ball-box or ball-sphere pair as an ordinary rigid contact; the soft side then reads the proxy result back into the particle. This chapter takes that bridge apart, then uses two scenes to answer three common questions: can the soft body push the stack, does a rigid body sink into the cloth, and what do the iteration counts change.
sr-s1-title = 1 · One proxy ball per free particle
sr-s1-p1 = soft_body_enable_collision gives every free particle one dynamic rigid body and one Ball collider whose radius is particle_radius; pinned particles get no proxy. With the body's collide flag set, the integration layer drives the particles from those proxies instead of intersecting the soft body as one object with rigid geometry. Contacts therefore happen between balls and boxes or balls and spheres, and the contact impulse is split like any ordinary rigid contact.
sr-s1-p2 = The radius must be finite and greater than zero. Enabling again tears the old proxy set down and rebuilds it from the current particles, so call it once more after adding particles or editing topology; disabling removes the proxies and clears collide. Proxies of the same soft body exclude each other through collision groups, because neighbours closer than twice the radius would otherwise blow the body apart; other soft bodies and group-0 rigid colliders still hit them.
sr-s1-p3 = A proxy's mass is its particle's mass, one over inv_mass. The proxy ball's collider density is zero so the ball's volume adds no mass; that detail keeps the two-way momentum exchange symmetric and is the whole basis of the mass-ratio discussion later. The proxy count equals the free-particle count: a seven-particle ball is seven proxies, and a 64-particle sheet with four pinned corners is 60 dynamic rigid bodies.
sr-s2-title = 2 · A soft ball on a rigid stack
sr-s2-p1 = The scene is three 0.5 kg dynamic boxes stacked on a fixed floor, with a seven-particle octahedral soft ball falling from above at 0.02 kg per particle, 0.14 kg for the whole ball. Each proxy meets a box at a 0.02 to 0.5 mass ratio, one to twenty-five; the box's acceleration is the contact impulse divided by 0.5 kg, not by the soft body's total mass.
sr-s2-p2 = So can the soft body push the stack? Yes, but only with the momentum its proxies carry. Light particles nudge or tip a light box and are usually just stopped or deflected by a much heavier stack; raising the particle mass, adding particles, or arriving with more speed is what makes the push visible. There is no extra soft-body force parameter that adds force outside the contact.
sr-s2-p3 = Read the contact with soft_body_read_contact_force: it sums total_impulse over every active contact pair touching each proxy, writes three components per particle in particle order, and returns the particle count. With collide false or no proxies everything is zero. The value is the impulse exchanged during the step, not a calibrated newton reading, so it is fine for comparing which particle carries the load and wrong as a force meter.
sr-s3-title = 3 · A soft sheet over a fixed sphere
sr-s3-p1 = The fixed sphere is inserted as a parentless collider, so it stays where it was built and follows no rigid body. The sheet is an 8 by 8 particle grid whose neighbours are joined by XPBD distance constraints, with the four corners pinned above the sphere so it drapes instead of sliding away. Enable soft_body_enable_collision only after every particle exists, at a 0.05 metre radius; enabling first leaves later particles without proxies, and they pass straight through the sphere.
sr-s3-p2 = Does a rigid body sink into the cloth? Separate two things first. Contact keeps each proxy centre one radius outside the rigid surface. With the sphere under the sheet, that puts each particle centre one radius above the sphere top, so a sheet drawn at those centres floats one radius above the sphere: the sphere looks sunk into the cloth, but that is the proxy-radius offset, not the solver letting it through. A box set on top of the sheet is the mirror image: its bottom sits one radius above the centreline, so the box looks like it floats. A smaller radius shrinks the offset but lets a box corner slip between two proxies, and a particle spacing larger than the box's contact feature leaks the same way.
sr-s3-p3 = This sheet registers no triangles, so its rigid contact goes only through the proxy balls, and the distance constraints only govern the sheet's own shape. A renderer can join the regular grid into quads without registering faces; to register them, call soft_body_add_triangle, which also adds the three edges as distance constraints. Either way, the proxy radius and particle mass remain the soft-rigid knobs.
sr-s4-title = 4 · Mass ratio, contact stiffness and iterations
sr-s4-p1 = The mass ratio is the most effective lever in a soft-rigid interaction. A proxy's mass equals its particle's mass, so the soft body's total mass is the sum of particle masses, while a single contact splits its impulse by proxy mass. A 0.02 kg proxy against a 0.5 kg box is one to twenty-five, so the box barely moves; when a box presses on the cloth, each proxy is pushed by its own mass in the same way. The soft body's total mass does not enter a single contact.
sr-s4-p2 = What about contact stiffness? soft_body_enable_collision has no stiffness argument. The parameters named stiffness in the soft API belong to soft-soft contacts: the XPBD repulsion compliance of self collision and cross collision, where 0 is hard, and the cohesion stiffness, which is also a compliance. A soft-rigid contact is an ordinary contact between a proxy ball and a rigid collider, and it has no contact-stiffness knob. What you can tune is the proxy radius, the particle mass, the rigid collider's friction and restitution, and the world solver's iteration count.
sr-s4-p3 = There are two independent iteration counts. soft_body_configure_solver's iterations is the number of Gauss-Seidel passes in the soft body's own XPBD solve and only converges distance and volume constraints; world_set_integration_parameters' solver_iterations is the rigid contact solver's pass count, from 1 to 255, and decides how tightly the stack and the cloth contacts are resolved. soft_body_set_substeps adds projection passes after the soft solve, at most four, and is not a subdivision of dt.
sr-s4-th1 = Knob
sr-s4-th2 = What it changes
sr-s4-th3 = What it does not change
sr-s4-r1c1 = Particle mass, which is proxy mass
sr-s4-r1c2 = The soft side's inertia in one contact, and how much it can push or resist
sr-s4-r1c3 = Contact stiffness; it is not material stiffness
sr-s4-r2c1 = particle_radius
sr-s4-r2c2 = The gap between proxy ball and rigid surface, and the visual offset when drawing at particle centres
sr-s4-r2c3 = The mass ratio or the soft body's own edge softness
sr-s4-r3c1 = World solver iterations
sr-s4-r3c2 = Contact convergence between proxies and boxes or spheres, so the stack resolves tighter or looser
sr-s4-r3c3 = The stiffness of the soft body's distance constraints, and it does not change dt
sr-s4-r4c1 = Soft XPBD iterations
sr-s4-r4c2 = Convergence of the sheet's and ball's own edges and volume constraints
sr-s4-r4c3 = Rigid contact penetration or the mass ratio
sr-s4-r5c1 = substeps
sr-s4-r5c2 = Extra projection passes after the soft solve, at most four
sr-s4-r5c3 = The time step; the frame is still integrated once
sr-s5-title = 5 · The complete scene, four hosts
sr-s5-p1 = The program below puts both scenes in one world: a fixed floor, three boxes, the octahedral soft ball, the fixed sphere, and the corner-pinned sheet. It runs 300 steps, then prints the top box height, the ball's contact impulse and the sheet's lowest particle. All three versions call the same C symbols; only the host language's declarations and loading differ.
sr-s5-p2 = The C version includes the generated header; the JNI version calls the published methods through org.polaris2023.mps.MPSNative; the FFM version resolves the same symbol names with Linker and SymbolLookup, first checks abi_supports_ffm to confirm this library really speaks FFM, then passes structs and arrays with MemorySegment. All three surfaces exist, so none is omitted.
sr-s5-p3 = To change the scene, start with the mass ratio: particle mass and count set the soft side's inertia, and the box mass sets the other side. Then choose the radius, which is both the contact gap and the visual thickness. Only then touch the iteration counts: the world solver owns contact convergence, and the soft XPBD solve owns the sheet's and ball's own edges.
ti-tag = // tutorial · tire
ti-title = The tire model: friction circle, slip ratio and slip angle
ti-desc = A Pacejka-style tire layer over the ray-cast vehicle: configure four wheels, run a corner and a full-brake stop, and read each wheel's longitudinal and lateral force back.
ti-s1-title = 1. What it is
ti-s1-p1 = The tire model is the five-entry family tire_model_create, tire_model_set_params, tire_model_update, tire_model_get_forces and tire_model_remove, with one JNI name each: tireModelCreate, tireModelSetParams, tireModelUpdate, tireModelGetForces and tireModelRemove. It is not a sixth body type: it attaches to a vehicle controller id and reads that controller's wheel state, while the chassis still comes from vehicle_controller_create.
ti-s1-p2 = tire_model_create(world, vehicle_id, wheel_count) accepts 1 to 32 wheels and returns a stable id, or u32::MAX on failure; the JNI wrapper does not map that sentinel back to -1, as section 6 explains. Each wheel starts at zero angular speed, zero slip, zero load and zero force. tire_model_update fills the force slots and tire_model_get_forces copies one wheel's fx and fy into two caller-owned doubles. The values are newtons, not impulses.
ti-s1-p3 = Per-wheel defaults are peak_mu_long 1.2, peak_mu_lat 1.2, peak_slip_ratio 0.15, peak_slip_angle 0.15 rad, load_sensitivity 0.8 and ellipse_factor 1.3. tire_model_set_params replaces all six values for one wheel at a time; it does not merge. tire_model_remove deletes the model explicitly and is idempotent.
ti-s2-title = 2. Six parameters, three curves
ti-s2-p1 = All six parameters must be finite and strictly positive; a zero, a negative, a NaN or an infinity is rejected with ERR_INVALID_ARGUMENT and the wheel keeps its previous six values. wheel_index must be below the wheel count passed to create. Slip ratio and the ellipse factor are dimensionless; the two peak slip values are a ratio and radians; the two mu values are friction coefficients, not forces.
ti-s2-p2 = Load sensitivity makes grip grow more slowly than load: the force scale is mu * Fz * (Fz / 4000)^(n - 1), with Fz the normal load in newtons and 4000 N the reference wheel load. At n = 1 the factor is 1 at every load; at the default 0.8 a 6000 N wheel gets (6000/4000)^-0.2, about 0.922 of the reference-load coefficient, so the product still has units of newtons.
ti-s2-p3 = Both force axes use the same curve shape, with the lateral one negated. Below the peak slip it is linear, slip / peak; above the peak it saturates towards 80 percent of the peak: sign(slip) * (0.8 + 0.2 * peak / |slip|). The branches meet at 1.0 at the peak, so there is no step. A locked wheel has slip_ratio = -1; with a 0.15 peak that is 0.83 of the peak force, not zero, which is why a locked wheel still brakes.
ti-s2-p4 = The combined-slip clamp is the friction circle: combined = hypot(fx, fy) and cap = peak_mu_long * Fz * load factor * ellipse_factor. When the vector exceeds the cap, both components are scaled by cap / combined, so the direction is kept. Note the cap is built from the longitudinal peak only: even when peak_mu_lat is larger, a pure lateral force is clipped by the longitudinal limit at ellipse_factor = 1.
ti-s3-title = 3. A corner and a braking test
ti-s3-p1 = The program below builds a fixed ground plane at y = 0, a chassis and four wheels at y = 1 m with forward along -X (up x axle), and a four-wheel tire model with 1.4/1.3/0.12/0.15/0.85/1.2. It settles for 90 frames, then runs the two tests. Every frame follows the header's order: world_step, then vehicle_controller_update, then tire_model_update.
ti-s3-p2 = The corner phase steers the two front wheels by 0.12 rad, drives the two rear wheels with 1200 N each and runs 180 frames. Wheel 0 is a steered front wheel, so fy carries the cornering force and fx stays near zero because it is not driven; wheel 2 is driven, so its fx is positive. Signs follow the axes: fx along forward, fy along the axle.
ti-s3-p3 = The braking phase clears engine and steering, applies a 1e9 brake to all four wheels, and reads wheel 2 once while the car is still rolling and once after it stops. While rolling the wheel is locked but the chassis is not, so slip_ratio is about -1 and fx is negative; after the stop the denominator is floored at 1 m/s, both speeds are zero, the slip is zero and the force returns to zero.
ti-s3-p4 = The C snippet is the whole program; the JNI snippet repeats the same setup through MPSNative. The FFM snippet starts from the world and vehicle already built in T·6, loads the same cdylib, calls abi_supports_ffm first, mirrors struct Bool as a one-byte group layout, and leaves the frame stepping to the host's existing world_step and vehicle_controller_update handles.
ti-s4-title = 4. Reading the forces back
ti-s4-p1 = fx is reported along the rolling direction fwd = up x axle, where up is the contact normal when grounded and -suspension in the air. fy is along the axle, and the model negates the lateral curve so the force opposes the lateral contact-patch velocity. Steering has already rotated the axle before the tire update, which is why the tire update must follow the vehicle update.
ti-s4-p2 = Slip ratio is (omega * r - v_fwd) / max(|v_fwd|, 1), and slip angle is atan(v_lat / max(|v_fwd|, 1)). The 1 m/s floor keeps both finite at standstill and means a slow car can report a large slip ratio; it is a normalisation guard, not a physical speed. Slip is a state: wheel speed is integrated frame by frame, so one update after setting the engine force shows almost none of the eventual force.
ti-s4-p3 = The wheel is a 6 percent share of the chassis mass with inertia 0.5 * m * r^2. Drive torque engine_force * r spins it up, the previous longitudinal force times r spins it back, and the brake subtracts brake * r / inertia * dt each frame, clamped at zero instead of reversing. That dt is why brake strength no longer depends on the host's call rate.
ti-s4-p4 = Normal load is the suspension force while in contact and that force is positive; otherwise it falls back to chassis_mass * |gravity| / wheel_count. The fallback lets a car suspended in free space report forces, but those numbers describe a static share, not real ground grip. Forces are newtons: if you hold the target body's handle, add the force at the contact point with rigid_body_add_force_at_point for one step; section 5 explains why the vehicle chassis does not expose that handle.
ti-s5-title = 5. Compared with the ray-cast controller
ti-s5-p1 = The ray-cast controller and the tire model share the wheel state but not the job. vehicle_controller_update casts the rays, computes suspension load, and applies suspension, engine, brake and friction impulses to the chassis, which the next world_step integrates; friction_slip and side_friction_stiffness tune that built-in friction. The tire model only reads the same wheel transforms and load and writes two numbers per wheel.
ti-s5-p2 = The two are deliberately independent. The tire module's documentation states that the reported forces do not depend on friction_slip: lowering it changes how the controller moves the car but not what tire_model_get_forces returns. In the other direction, changing a tire parameter changes the reported force and leaves the controller's applied motion untouched. On one car you can therefore compare the controller's behaviour with a Pacejka estimate without building a second chassis.
ti-s5-p3 = The header says to apply the computed forces to the chassis with the rigid-body impulse FFI. There is no direct vehicle_controller_get_body accessor: the chassis is created internally by vehicle_controller_create, and tire_model_create only accepts a vehicle id. To apply the forces, the host has to resolve the handle itself, for example by enumerating bodies with world_body_snapshot and matching the chassis by pose or creation order, which is fragile and outside the tire model's contract. Treating the five entries as a force observer and leaving motion to the ray-cast controller is the safer reading. Do not cast a vehicle id to a body handle.
ti-s5-p4 = Use the controller when the car must actually move; use the tire model to read grip, calibrate the two mu values, or compare the ray-cast friction with a slip-based curve. When the two disagree, the motion the solver integrated belongs to the controller, and the tire numbers are hypothetical forces at the measured slip. The header also fixes the order: world_step, then vehicle_controller_update, then tire_model_update; the contact normal, suspension force and axle are only fresh in that order.
ti-s6-title = 6. Failure modes and field notes
ti-s6-ul1 = create failures: a null world gives ERR_NULL_POINTER (1); a wheel_count of 0 or above 32 gives ERR_CAPACITY (4); an unknown vehicle_id gives ERR_NOT_FOUND (3). C returns u32::MAX. JNI is messier: tire ids are dense ids, but tireModelCreate uses the pointer-oriented handle_or_fail, so the first model's id 0 comes back as -1 while an actual failure comes back as 4294967295 (u32::MAX is not remapped), not -1. After a create, read abiLastErrorCode or compare against 4294967295; vehicleControllerCreate has the same mapping.
ti-s6-ul2 = set_params failures: any of the six values being non-finite or not above zero, or wheel_index out of range, gives ERR_INVALID_ARGUMENT (2); an unknown id gives ERR_NOT_FOUND (3). A zero mu is rejected explicitly, so you cannot disable an axis with mu = 0.
ti-s6-ul3 = update failures: a non-finite or non-positive dt gives ERR_INVALID_ARGUMENT; a missing model, vehicle controller or chassis gives ERR_NOT_FOUND. A tire index beyond the controller's actual wheel count is skipped and keeps its previous force, so make wheel_count match the real wheel count.
ti-s6-ul4 = get_forces failures: a null output pointer gives ERR_NULL_POINTER (1); wheel_index out of range gives ERR_INVALID_ARGUMENT (2). A false answer leaves the out slots untouched; branch on the boolean and read abiLastErrorCode instead of reusing stale values.
ti-s6-ul5 = remove returns true even for an unknown id. Destroying the vehicle controller does not remove the tire model: a later update then fails with vehicle controller not found. Remove the tire model, then destroy the vehicle, then world_destroy.
ti-s6-ul6 = The airborne fallback uses a static share, so a fixture without ground still reports non-zero grip; that is a test-rig convenience, not a physical result. Load sensitivity reflects real load transfer only when the wheel is in contact and the suspension force is positive.
ti-s6-ul7 = The brake once lacked its dt factor, so the same brake value decelerated the wheel four times harder at 120 Hz than at 30 Hz; the brake now scales with dt, so its effect is independent of the host's call rate. Re-calibrate if your values were tuned against the old behaviour.
tj-tag = // tutorial
tj-title = Trajectory estimation: one ballistic arc, one glide arc, one body
tj-desc = Estimate the forces at a launch state, integrate one step, and hand the same environment to a real body; the four Cartesian entries and the two glide entries all run the same pure formulas, and the engine receives exactly the force the estimator reported.
tj-s1-title = The six entries
tj-s1-p1 = The four Cartesian entries run the same pure formulas: trajectory_estimate_forces reads a state and an environment, trajectory_integrate_step advances one step from the same report, and trajectory_apply_forces_to_body puts the same force on a body in the world; the glide pair replaces the Cartesian state with four scalars. The sixth entry, trajectory_apply_forces_to_body_flag, takes the same arguments as apply and only changes the return type to uint8_t.
tj-s1-t1-h1 = entry
tj-s1-t1-h2 = input → output
tj-s1-t1-h3 = Java side
tj-s1-t1-r1c1 = trajectory_estimate_forces
tj-s1-t1-r1c2 = TrajectoryState + TrajectoryEnvironment → TrajectoryForceReport
tj-s1-t1-r1c3 = none
tj-s1-t1-r2c1 = trajectory_integrate_step
tj-s1-t1-r2c2 = the same structs + dt → next state + report
tj-s1-t1-r2c3 = none
tj-s1-t1-r3c1 = trajectory_apply_forces_to_body
tj-s1-t1-r3c2 = WorldHandle + body handle + environment + wake_up → report
tj-s1-t1-r3c3 = trajectoryApplyForcesToBody
tj-s1-t1-r4c1 = trajectory_apply_forces_to_body_flag
tj-s1-t1-r4c2 = same → uint8_t
tj-s1-t1-r4c3 = none
tj-s1-t1-r5c1 = trajectory_glide_estimate
tj-s1-t1-r5c2 = TrajectoryGlideState + TrajectoryGlideEnvironment → TrajectoryGlideReport
tj-s1-t1-r5c3 = none
tj-s1-t1-r6c1 = trajectory_glide_integrate_step
tj-s1-t1-r6c2 = same + dt → next state + report (RK4)
tj-s1-t1-r6c3 = none
tj-s1-p2 = Only apply has a JNI twin: Java reads the estimator's five vectors from trajectoryApplyForcesToBody's out_report, while the four pure-formula entries have no Java wrapper. Both apply entries leave the report untouched on rejection and set the error slot to ERR_INVALID_ARGUMENT or ERR_NOT_FOUND.
tj-s2-title = The forces at the launch point
tj-s2-p1 = The launch state is (0,0,0) with (30,40,0) m/s: the speed is exactly 50.00 m/s, so the drag direction is (-0.6,-0.8,0). The environment supplies 2.0 kg, 0.05 m^2, Cd 0.47, Cl 0.30, a +z lift direction and gravity (0,-9.81,0).
tj-s2-t1-h1 = quantity
tj-s2-t1-h2 = value
tj-s2-t1-h3 = arithmetic
tj-s2-t1-r1c1 = relative speed
tj-s2-t1-r1c2 = 50.00 m/s
tj-s2-t1-r1c3 = sqrt(30^2 + 40^2)
tj-s2-t1-r2c1 = dynamic pressure
tj-s2-t1-r2c2 = 1 531.25 Pa
tj-s2-t1-r2c3 = 0.5 * 1.225 * 50^2
tj-s2-t1-r3c1 = gravity_force
tj-s2-t1-r3c2 = (0.00, -19.62, 0.00) N
tj-s2-t1-r3c3 = 2.0 * (0, -9.81, 0)
tj-s2-t1-r4c1 = drag_force
tj-s2-t1-r4c2 = (-21.59, -28.79, 0.00) N
tj-s2-t1-r4c3 = 1 531.25 * 0.05 * 0.47 * (-0.6, -0.8, 0)
tj-s2-t1-r5c1 = lift_force
tj-s2-t1-r5c2 = (0.00, 0.00, 22.97) N
tj-s2-t1-r5c3 = 1 531.25 * 0.05 * 0.30 * (0, 0, 1)
tj-s2-t1-r6c1 = total_force
tj-s2-t1-r6c2 = (-21.59, -48.41, 22.97) N
tj-s2-t1-r6c3 = the three components above, added
tj-s2-t1-r7c1 = acceleration
tj-s2-t1-r7c2 = (-10.80, -24.20, 11.48) m/s^2
tj-s2-t1-r7c3 = total_force / 2.0
tj-s2-p2 = Drag points along the relative flow and lift along lift_direction; both scale with q * A. When reference_area is 0, density is 0, or the squared relative speed is at or below 1e-18, both are written as the zero vector, and a zero lift coefficient does the same for lift.
tj-s2-p3 = Before writing the report the estimator validates that all five vectors are finite, that mass is positive and that reference_area, density, Cd and Cl are non-negative. Any failure returns Bool_FALSE, writes ERR_INVALID_ARGUMENT and leaves out_report untouched.
tj-s3-title = One step, and the analytic parabola
tj-s3-p1 = trajectory_integrate_step is semi-implicit Euler: the report's acceleration updates the velocity first, and the new velocity updates the position, so dt must lie in (0,10] s. The vacuum twin sets reference_area to 0 and keeps only gravity, which gives every step a closed form.
tj-s3-t1-h1 = quantity
tj-s3-t1-h2 = value
tj-s3-t1-h3 = arithmetic
tj-s3-t1-r1c1 = velocity after one vacuum step
tj-s3-t1-r1c2 = (30.00, 35.10, 0.00) m/s
tj-s3-t1-r1c3 = (30, 40, 0) + (0, -9.81, 0) * 0.5
tj-s3-t1-r2c1 = position after one vacuum step
tj-s3-t1-r2c2 = (15.00, 17.55, 0.00) m
tj-s3-t1-r2c3 = (0, 0, 0) + (30.00, 35.10, 0.00) * 0.5
tj-s3-t1-r3c1 = apex height
tj-s3-t1-r3c2 = 81.55 m
tj-s3-t1-r3c3 = 40^2 / (2 * 9.81)
tj-s3-t1-r4c1 = range
tj-s3-t1-r4c2 = 244.65 m
tj-s3-t1-r4c3 = 2 * 30 * 40 / 9.81
tj-s3-t1-r5c1 = state after one step with air
tj-s3-t1-r5c2 = v (24.60, 27.90, 5.74) m/s; p (12.30, 13.95, 2.87) m
tj-s3-t1-r5c3 = v + a * 0.5, then the new velocity times 0.5
tj-s3-p2 = The two vacuum rows are the analytic solution: apex at t = 40 / 9.81 = 4.077 s, and the range corresponds to 8.155 s of flight. With air the same 0.5 s takes the speed from 50.00 down to 37.64 m/s and the position only to (12.30, 13.95, 2.87) m; drag and lift use the launch point's q because the state is not refreshed inside one step.
tj-s3-p3 = The report returned by the step is the force at the input state, not an average over the step; apply reports the same struct from the same state, so the two agree by construction. reference_area = 0 disables the aerodynamic terms only, gravity stays, so it is not a gravity switch.
tj-s4-title = Glide: lift and drag in an exponential atmosphere
tj-s4-p1 = The glide model reduces the state to four scalars: speed, flight-path angle, altitude and downrange. The environment supplies the planet's gravity and radius, the ballistic coefficient beta (mass over Cd * A, taken as 366.2 kg/m^2 here), the lift-to-drag ratio, the bank angle, and the two numbers of an exponential atmosphere: rho = reference_density * exp(-max(h,0) / scale_height), q = 0.5 * rho * v^2.
tj-s4-t1-h1 = quantity
tj-s4-t1-h2 = value
tj-s4-t1-h3 = arithmetic
tj-s4-t1-r1c1 = density
tj-s4-t1-r1c2 = 0.37775 kg/m^3
tj-s4-t1-r1c3 = 1.225 * exp(-10 000 / 8 500)
tj-s4-t1-r2c1 = dynamic pressure
tj-s4-t1-r2c2 = 7 555 Pa
tj-s4-t1-r2c3 = 0.5 * 0.37775 * 200^2
tj-s4-t1-r3c1 = drag acceleration
tj-s4-t1-r3c2 = 20.63 m/s^2
tj-s4-t1-r3c3 = 7 555 / 366.2
tj-s4-t1-r4c1 = lift acceleration
tj-s4-t1-r4c2 = 10.32 m/s^2
tj-s4-t1-r4c3 = 20.63 * 0.5
tj-s4-t1-r5c1 = local gravity
tj-s4-t1-r5c2 = 9.776 m/s^2
tj-s4-t1-r5c3 = 9.80665 * (6 378 136.3 / 6 388 136.3)^2
tj-s4-t1-r6c1 = speed_dot
tj-s4-t1-r6c2 = -19.78 m/s^2
tj-s4-t1-r6c3 = -20.63 - 9.776 * sin(-5 deg)
tj-s4-t1-r7c1 = flight_path_angle_dot
tj-s4-t1-r7c2 = +0.00291 rad/s
tj-s4-t1-r7c3 = 10.32 / 200 + (200 / 6 388 136.3 - 9.776 / 200) * cos(-5 deg)
tj-s4-t1-r8c1 = altitude_dot
tj-s4-t1-r8c2 = -17.43 m/s
tj-s4-t1-r8c3 = 200 * sin(-5 deg)
tj-s4-t1-r9c1 = downrange_dot
tj-s4-t1-r9c2 = 198.93 m/s
tj-s4-t1-r9c3 = 6 378 136.3 * 200 * cos(-5 deg) / 6 388 136.3
tj-s4-p2 = The two terms of gamma_dot nearly cancel here: the lift term is 0.0516 rad/s, the curvature-plus-gravity term is -0.0487 rad/s, and the net is +0.0029 rad/s, so the path climbs only 0.17 degrees in one second. Setting L/D to 0 leaves only the negative term and the vehicle noses down.
tj-s4-p3 = trajectory_glide_integrate_step runs fourth-order Runge-Kutta: k1 through k4 each evaluate a report, and the state advances by the dt/6 of the weighted sum; the report it returns is k1, the derivative at the input state. Speed is clamped to non-negative afterwards, and dt is again limited to (0,10] s. Glide has no apply twin: it neither reads nor writes a rigid body.
tj-s5-title = The same state, on a real body
tj-s5-p1 = trajectory_apply_forces_to_body reads the body's translation and linvel into a TrajectoryState, calls the very same force function the estimator uses, and then adds total_force with body.add_force(..., wake_up). So whenever the body's state equals the estimated state the report is bit-identical: not close, the same function on the same inputs.
tj-s5-p2 = The masses must match: the report's acceleration divides by env.mass, while the engine divides the same force by the body's own mass. Both are 2.0 kg in the program, where rigid_body_builder_set_additional_mass supplies the body's mass and rigid_body_get_mass reads 2.000 back. If the two differ, the force still matches and the acceleration does not.
tj-s5-p3 = Gravity may have one source only. The world is created with world_create((0,0,0)) so the environment's gravity is the only one; if the world already has gravity and the environment repeats it, the body is accelerated twice on the same axis.
tj-s5-p4 = A force lives for one step by default: world_step clears the user force at the end, so a host applies it again before every step instead of applying once and letting it accelerate forever. Both entries carry the same wake_up flag for hosts that manage the force lifetime themselves; the flag variant only changes the return type to uint8_t.
tj-s5-p5 = A body inserted from a builder folds its additional mass into the mass properties on the first world_step, so the program takes a 1 ms step and then re-poses the body at the launch state. A single 0.5 s world_step then produces v = (24.602, 27.898, 5.742) m/s and p = (12.301, 13.949, 2.871) m, which differs from trajectory_integrate_step's same step only by floating-point rounding.
tj-s6-title = The complete program, four hosts
tj-s6-p1 = The C program is one translation unit that includes only rigid_body.h; the four Cartesian entries and the two glide entries all live in the same cdylib, built with cc trajectory.c -lm plus the library name. It starts at the launch point and ends with three comparison lines: the reports match, the body step and the integration step agree, and the error slot is 0.
tj-s6-p2 = The JNI side has exactly one twin, trajectoryApplyForcesToBody: the environment is flattened into scalars plus an out_report pointer, with no TrajectoryState or TrajectoryEnvironment struct. Java therefore gets no separate estimate, integrate or glide entry, but the apply report carries the same five vectors: gravity, drag, lift, total and acceleration.
tj-s6-p3 = FFM adds no separate surface: any C symbol the same cdylib exports is reachable through Linker, SymbolLookup and MemorySegment. The program probes with abi_supports_ffm, which comes from the mps-ffm compatibility layer, is not in the generated header and is therefore looked up by name; it then lays TrajectoryEnvironment out as 14 f64 values and the report as 15. struct Bool is one byte, so the downcalls pass it as JAVA_BYTE.
tj-s6-p4 = The C program ends on report equal: yes, agreement: yes and errors 0; the JNI and FFM programs print the same total fy, because all three receive the same report. Change env.mass and the reports still match while the acceleration does not; add gravity to the world as well and the reports still match while the arc drifts. Those are the two traps this surface sets.
nav-tutorial-force-field = External force fields
nav-tutorial-servo = Servo bodies
nav-tutorial-trajectory = Trajectory estimation
nav-tutorial-tire = Tire model
nav-tutorial-hair = Hair
nav-tutorial-rope-knot = Rope knots
nav-tutorial-balloon = Balloons
nav-tutorial-soft-rigid = Soft-rigid coupling

bm-tag = // tutorial · binary black hole merger
bm-title = A binary black hole merger: chirp mass, the inspiral clock, and the orbit the engine holds
bm-desc = Two black holes in one cosmos world: the chirp mass the radiation depends on, the separation a 20 Hz wave implies, the frequency derivative and the time to coalescence, the strain at 410 Mpc with the inspiral SNR, and the Newtonian point-mass orbit mps-cosmos actually integrates. Every number is a closed form recomputed here.
bm-intro = This chapter splits one event in two. The formula layer answers the radiation questions: mps_formula::relativity exports chirp_mass, gw_frequency_derivative, gw_inspiral_time_to_coalescence, gw_strain_amplitude and gw_inspiral_snr, and the Rust blocks below call all five. The cosmos world answers the mechanical one: two bodies registered as n-body sources attract each other by the same monopole inverse-square law every other body uses, integrated by the Yoshida4 symplectic scheme. The halves meet at one frequency, 20 Hz: the separation and the two velocities handed to the engine come from the Kepler orbit at 20 Hz, and the formula layer says how long that orbit has left.
bm-intro-note = cosmos.h has no gravitational-wave entry at all: a grep for chirp and gw_ over that header finds nothing, so the engine cannot damp an orbit by radiation. Every radiation number on this page therefore comes from mps-formula, published as the relativity_* C entries in rigid_body.h with no JNI method, and every mechanical number comes from cosmos.h. That split is the point of the page, not a gap to paper over.
bm-s1-title = 1. Two masses, one chirp mass
bm-s1-p1 = A black hole has no equation of state, no radius in the ordinary sense and no tidal response: to leading order a binary needs only two masses. The combination quadrupole radiation depends on is the chirp mass, and it is the only mass combination the frequency evolution uses. 36 and 29 solar masses give 28.0956 solar masses; the symmetric mass ratio 0.24710 records that the pair is not equal, and the two horizon radii are 106.320 km and 85.647 km.
bm-s1-p2 = The identity M_c = M eta^(3/5) is why the chirp mass is smaller than either component's share: with eta = 0.24710 the factor is 0.4321, so 65 solar masses of total mass radiate like 28.1. The third line is the time scale the whole inspiral is built on: G M_c / c^3 = 1.383886e-4 s, the chirp time.
bm-s1-t1-h1 = quantity
bm-s1-t1-h2 = value
bm-s1-t1-h3 = arithmetic
bm-s1-t1-r1c1 = m1
bm-s1-t1-r1c2 = 7.158492e31 kg = 36 Msun
bm-s1-t1-r1c3 = 36 * M_SUN
bm-s1-t1-r2c1 = m2
bm-s1-t1-r2c2 = 5.766563e31 kg = 29 Msun
bm-s1-t1-r2c3 = 29 * M_SUN
bm-s1-t1-r3c1 = M
bm-s1-t1-r3c2 = 1.292505e32 kg = 65 Msun
bm-s1-t1-r3c3 = m1 + m2
bm-s1-t1-r4c1 = M_c
bm-s1-t1-r4c2 = 5.586717e31 kg = 28.0956 Msun
bm-s1-t1-r4c3 = (m1 m2)^(3/5) / (m1 + m2)^(1/5)
bm-s1-t1-r5c1 = eta
bm-s1-t1-r5c2 = 0.24710
bm-s1-t1-r5c3 = m1 m2 / M^2
bm-s1-t1-r6c1 = G M_c / c^3
bm-s1-t1-r6c2 = 1.383886e-4 s
bm-s1-t1-r6c3 = 6.67430e-11 * 5.586717e31 / 299792458^3
bm-s1-note = chirp_mass accepts any two positive finite masses and has no other precondition. The orbit is circular by assumption, so no eccentricity enters; a real inspiral at 20 Hz is circularised long before the band, which is why t_c and df/dt are written for e = 0 only.
bm-s2-title = 2. The orbit a 20 Hz wave implies
bm-s2-p1 = A gravitational-wave frequency is twice an orbital frequency, and the Newtonian Kepler orbit fixes the separation at that frequency: f_gw = 2 f_orb = (1 / pi) sqrt(G M / a^3). Nothing in the formula layer performs this conversion — a grep of the relativity module for chirp and gw_ returns those five functions and no sixth one that could do it — so the page computes it in one line of Rust and feeds the result to the world.
bm-s2-p2 = At 20 Hz the separation is 1297.656 km, which is 6.7598 times the sum of the two horizon radii. The orbital speed is 0.27197 c, so the Newtonian description is a snapshot rather than a truth: a 27 percent orbital speed means post-Newtonian corrections of a few percent, and the assumption that breaks first is the point-mass one, at the horizon.
bm-s2-t1-h1 = quantity
bm-s2-t1-h2 = value
bm-s2-t1-h3 = arithmetic
bm-s2-t1-r1c1 = separation a
bm-s2-t1-r1c2 = 1297.656 km
bm-s2-t1-r1c3 = (G M / (pi f)^2)^(1/3) with f = 20 Hz
bm-s2-t1-r2c1 = sum of the horizon radii
bm-s2-t1-r2c2 = 191.967 km
bm-s2-t1-r2c3 = 2 G m1 / c^2 + 2 G m2 / c^2 = 106.320 + 85.647 km
bm-s2-t1-r3c1 = a over the horizon sum
bm-s2-t1-r3c2 = 6.7598
bm-s2-t1-r3c3 = 1297.656 / 191.967
bm-s2-t1-r4c1 = relative speed
bm-s2-t1-r4c2 = 81534.109 km/s = 0.27197 c
bm-s2-t1-r4c3 = sqrt(G M / a)
bm-s2-t1-r5c1 = barycentre split and the two speeds
bm-s2-t1-r5c2 = r1 578.954 km, r2 718.702 km; v1 36376.756 km/s, v2 45157.353 km/s
bm-s2-t1-r5c3 = a m2 / M, a m1 / M, and the same split on the speed
bm-s2-note = The last quantity that matters is where the Newtonian orbit ends: the Schwarzschild ISCO of the total mass sits at 6 G M / c^2 = 575.901 km, which is 0.4438 of the 20 Hz separation, and the GW frequency there is 67.646797 Hz. Between 20 Hz and that frequency the binary has 13.5 orbits left; the four the engine runs are the first 30 percent of them.
bm-s3-title = 3. The frequency derivative and the time to coalescence
bm-s3-p1 = Quadrupole radiation drains energy at a rate fixed by the chirp mass, and the orbit answers by chirping: df/dt = (96/5) pi^(8/3) (G M_c / c^3)^(5/3) f^(11/3). gw_frequency_derivative returns exactly that, and gw_inspiral_time_to_coalescence returns its integral, t_c = (5/256) c^5 / (G^(5/3) pi^(8/3) f^(8/3) M_c^(5/3)).
bm-s3-p2 = The same pair of entries gives two numbers. The frequency derivative at 20 Hz is 8.8711 Hz per second, the rate a detector's band would see at its lower edge, and the time to coalescence is 0.845441 s. The same entry at the ISCO frequency returns 0.032797 s, so 0.812644 s of the remaining 0.845441 s is spent between 20 Hz and 67.6 Hz and the last 33 ms are spent where the Newtonian point-mass orbit is no longer the physics.
bm-s3-t1-h1 = quantity
bm-s3-t1-h2 = value
bm-s3-t1-h3 = arithmetic
bm-s3-t1-r1c1 = the df/dt coefficient
bm-s3-t1-r1c2 = 1.504994e-4
bm-s3-t1-r1c3 = (96/5) pi^(8/3) (G M_c / c^3)^(5/3)
bm-s3-t1-r2c1 = df/dt at 20 Hz
bm-s3-t1-r2c2 = 8.8711 Hz/s
bm-s3-t1-r2c3 = 1.504994e-4 * 20^(11/3)
bm-s3-t1-r3c1 = t_c at 20 Hz
bm-s3-t1-r3c2 = 0.845441 s
bm-s3-t1-r3c3 = (5/256) c^5 / (G^(5/3) pi^(8/3) f^(8/3) M_c^(5/3))
bm-s3-t1-r4c1 = t_c at the ISCO frequency
bm-s3-t1-r4c2 = 0.032797 s
bm-s3-t1-r4c3 = the same expression at f = 67.6468 Hz
bm-s3-t1-r5c1 = GW cycles from 20 Hz
bm-s3-t1-r5c2 = 27.0541 cycles = 13.5271 orbits
bm-s3-t1-r5c3 = (8/5) f t_c
bm-s3-note = The GW-cycle count is the integral of the frequency, not a second formula: (8/5) f t_c = 27.0541 cycles, or 13.5271 orbits at twice the GW period. The integral converges because the frequency rises as a power of the time left, t_c - t to the -3/8, so the cycles pile up at the end; there is no closed form for the orbits after the ISCO, and the entries do not attempt one.
bm-s4-title = 4. Strain at 410 Mpc, and the inspiral SNR
bm-s4-p1 = The strain amplitude is what a detector measures, and it is one division away from the chirp mass: h = (4/d) (G M_c / c^2)^(5/3) (pi f)^(2/3). gw_strain_amplitude implements exactly that expression with the frequency it is handed. The last factor is where the conventions part: the detector literature writes (pi f / c)^(2/3), so the entry's 2.484547e-16 at 20 Hz and 410 Mpc is c^(2/3) = 447933.766 times the literature strain, 5.546683e-22. Both are shown; the second one is the one that compares to a detector.
bm-s4-p2 = The SNR entry is a band estimate, not a matched filter: rho = h_rss sqrt(bandwidth / S_n), with the flat single-sided noise PSD as a scalar. With the entry's own reference band, 20 to 400 Hz, and 1e-46 per Hz, the band factor is 1.949359e24, and the literature strain gives rho = 1081.25 at 410 Mpc. Doubling the distance halves it, 540.62 at 820 Mpc, because h is the only distance-dependent factor.
bm-s4-t1-h1 = quantity
bm-s4-t1-h2 = value
bm-s4-t1-h3 = arithmetic
bm-s4-t1-r1c1 = h at 410 Mpc, as the entry returns it
bm-s4-t1-r1c2 = 2.484547e-16
bm-s4-t1-r1c3 = (4/d) (G M_c / c^2)^(5/3) (pi f)^(2/3)
bm-s4-t1-r2c1 = c^(2/3)
bm-s4-t1-r2c2 = 447933.766
bm-s4-t1-r2c3 = 299792458^(2/3)
bm-s4-t1-r3c1 = the detector-convention strain
bm-s4-t1-r3c2 = 5.546683e-22
bm-s4-t1-r3c3 = 2.484547e-16 / 447933.766
bm-s4-t1-r4c1 = the band factor
bm-s4-t1-r4c2 = 1.949359e24
bm-s4-t1-r4c3 = sqrt((400 - 20) / 1e-46)
bm-s4-t1-r5c1 = rho
bm-s4-t1-r5c2 = 1081.25 at 410 Mpc, 540.62 at 820 Mpc
bm-s4-t1-r5c3 = h sqrt(band / S_n), and h falls as 1/d
bm-s4-note = Two checks keep this honest. The mirror test asserts 1949 for h_rss 1e-21 over the same band, and 1e-21 times the band factor is 1949.359, so the entry is linear in the strain and the factor above is the entry's own. The absolute value is an order-of-magnitude estimate by the entry's own documentation — a real search integrates against a shaped PSD and reports about 24 for this event — so the page uses rho for scaling in distance and band, never as a detection forecast.
bm-s5-title = 5. The world: two sources that pull on each other
bm-s5-p1 = The mechanical half needs no new law. cosmos_satellite_builder makes a dynamic body with the inertia of a uniform sphere, cosmos_world_insert_body_as_gravity_source inserts it and registers its mass as an n-body source, and the mutual attraction between the two sources is the same monopole force every other body feels: a = G m d / |d|^3 with the world's softening term, zero here. World mode 2 is Yoshida4, a fourth-order symplectic scheme, so a state that is set up as an orbit stays an orbit.
bm-s5-p2 = The initial state is the barycentre frame: body one at plus 578.954 km moving at plus 36376.756 km/s, body two at minus 718.702 km moving at minus 45157.353 km/s, both along the same axis, so the total momentum is exactly zero and the barycentre does not move. One step is 1 ms and one orbit is 100 steps; the loop runs 400 steps, four orbits.
bm-s5-p3 = The read-back is the check. At every 100th step the program reads both translations and both velocities and prints the separation, the relative speed and the barycentre's x. The separation must come back as 1297.656 km and the relative speed as 81534.109 km/s, because the force is central and the scheme is symplectic; a fourth-order scheme's phase error over one orbit scales as (dt / P)^4, which is 1e-8 here and lands exactly on the last printed digit, so after 400 steps the separation is still 1297.656 km and the relative speed still 81534.109 km/s, with the last digit allowed to differ by one. The barycentre must stay within roundoff of 0 m because the two forces are equal and opposite.
bm-s5-note = What the engine does not do is as important: it does not radiate. There is no 2.5-post-Newtonian term and no entry in cosmos.h that shrinks an orbit by gravitational-wave emission, so the separation stays 1297.656 km for all four orbits while the formula layer says the real binary has 0.845441 s left. The world is the snapshot, the formula layer is the clock.
bm-s6-title = 6. The complete program, four hosts
bm-s6-p1 = The complete programs below are the setup of section 5 with its own arithmetic in front: each one computes the separation, the barycentre split and the two speeds from the constants, builds the world, and prints the read-back four times. Switch the group to JNI or FFM to see the same run through the other surface.
bm-s6-p2 = The C string includes cosmos.h only. rigid_body.h and cosmos.h each typedef struct Bool and only struct Vec3 carries an include guard, so one translation unit cannot include both; the five GW entries published in rigid_body.h as relativity_chirp_mass, relativity_gw_frequency_derivative, relativity_gw_inspiral_time_to_coalescence, relativity_gw_strain_amplitude and relativity_gw_inspiral_snr therefore have no C caller on this page — the Rust blocks above are their caller.
bm-s6-p3 = The two Java hosts have a different gap. mps-jni publishes cosmos_* methods and the error slot, but no method for any of the five GW entries, so both Java programs repeat the Kepler conversion and never call a relativity symbol. The JNI variant goes through org.polaris2023.mps.MPSNative and reads the failure sentinel as -1; the FFM variant resolves the same symbols with SymbolLookup and gates on abi_supports_ffm, and every struct Vec3 crosses the boundary as a pointer into a MemorySegment, never by value.
bm-s6-p4 = Both Java hosts load the same library, and that is the one place the two programs differ in behaviour: the JNI host has the Java_* symbols and the C ABI in one file, the FFM host only needs the C ABI. Neither Java program can call the five formula entries, and no variant of this page pretends otherwise.
cq-tag = // tutorial · command ring
cq-title = The fixed-step loop and the command ring
cq-desc = A 240 Hz stepping loop, a 60 Hz command clock, and the CommandType values that join them: commands go into the shared arena's command ring and are drained at the start of every step.
cq-s1-title = 1. Two clocks, one ring
cq-s1-p1 = A host loop usually runs two rates: physics advances at a fixed step, game logic writes commands at the frame rate. Take 240 Hz steps (dt = 1/240 s) and a 60 Hz command frame, and every command frame covers exactly four physics steps. There is no call between the two, only one piece of shared memory — the arena's command ring.
cq-s1-p2 = The ring is created with the arena by world_create_shared_arena, whose parameters are max_bodies, max_colliders, max_events and max_commands; all four must be above zero or the call is refused. After creation, world_shared_arena_descriptor returns [address, total bytes, epoch] in one snapshot — map that memory. When the arena spans several mappings, bit 0 of flags (MPS_CORE_ARENA_FLAG_SEGMENTED) is set and the world_get_shared_arena_segment_* accessors must be used instead of one buffer.
cq-s1-p3 = The ring's geometry is all in the header: offset 96 is the ring base (u64), offset 56 is the byte stride of one command slot (64 in protocol v3), and offset 44 is cmd_write, which is both the write index and the pending count. The host is the only producer and world_step the only consumer: fill one 64-byte slot, then bump cmd_write; at the start of a step the engine reads [0, min(cmd_write, max_commands)) and resets cmd_write to zero, so the ring never wraps within a step.
cq-s1-p4 = That is where the two clocks meet. A command written by the 60 Hz frame is drained at the start of the next 240 Hz step, so the latency is at most 1/240 s, and it is applied in the step that drains it, not spread over the whole 1/60 s frame. To make a force cover a frame, write it on all four steps; otherwise it delivers a quarter of the impulse.
cq-s2-title = 2. The ten CommandType values
cq-s2-p1 = This build speaks command protocol v3, and CommandType is numbered 0 to 15 (CommandType_MAX is 15, ApplyImpulseAtPoint). The table below lists the ten numbers that cover force, torque, velocity, pose, impulse, angular impulse, sleep state, rotation and gravity scale — the set a host writes most often. Numbers 10 to 15 are the other six entries of the same table (damping, at-point force and impulse, axis-angle, angular velocity) and are not covered here.
cq-s2-th1 = Number
cq-s2-th2 = Command
cq-s2-th3 = Arguments and effect
cq-s2-r1c1 = 0
cq-s2-r1c2 = AddForce
cq-s2-r1c3 = a0..a2 = force in N, applied at the centre of mass.
cq-s2-r2c1 = 1
cq-s2-r2c2 = AddTorque
cq-s2-r2c3 = a0..a2 = torque in N·m.
cq-s2-r3c1 = 2
cq-s2-r3c2 = SetVelocity
cq-s2-r3c3 = a0..a2 = linear velocity in m/s; overwrites the current one.
cq-s2-r4c1 = 3
cq-s2-r4c2 = SetPose
cq-s2-r4c3 = a0..a2 = position, a3..a6 = unit quaternion (x, y, z, w); an all-zero quaternion keeps the current rotation.
cq-s2-r5c1 = 4
cq-s2-r5c2 = ApplyImpulse
cq-s2-r5c3 = a0..a2 = impulse in N·s at the centre of mass.
cq-s2-r6c1 = 5
cq-s2-r6c2 = ApplyTorqueImpulse
cq-s2-r6c3 = a0..a2 = angular impulse in N·m·s.
cq-s2-r7c1 = 6
cq-s2-r7c2 = WakeUp
cq-s2-r7c3 = No arguments: wakes the target body.
cq-s2-r8c1 = 7
cq-s2-r8c2 = Sleep
cq-s2-r8c3 = No arguments: puts the target body to sleep, and is the only command that does not wake it.
cq-s2-r9c1 = 8
cq-s2-r9c2 = SetRotation
cq-s2-r9c3 = a0..a3 = unit quaternion (x, y, z, w). The v2 axis-angle meaning moved to number 13, so the old format written here is rejected.
cq-s2-r10c1 = 9
cq-s2-r10c2 = SetGravityScale
cq-s2-r10c3 = a0 = gravity scale; negative values (inverted gravity) are allowed.
cq-s2-p2 = Every slot carries seven f64 values (a0..a6), but each command consumes only some of them: WakeUp and Sleep consume none, gravity scale and the dampings consume one, the vector commands consume three, SetRotation consumes four and SetPose consumes seven. The unused entries are neither read nor validated.
cq-s2-p3 = A quaternion must be unit-length within |‖q‖ − 1| ≤ 1e-3; anything else is rejected, never normalised. SetPose's all-zero quaternion is the one exception — the v2-compatible sentinel for "keep the current rotation". Except for Sleep, every command wakes the body when it is applied.
cq-s3-title = 3. Writing at 60 Hz, stepping at 240 Hz
cq-s3-p1 = The shape of the host loop is plain: every fourth step is a command frame, the other three only step. The real contract is in the command frame — write only between steps, finish a slot before bumping the index, and never write across a step.
cq-s3-p2 = ring_push is spelled out in the last section; it does three things: take cmd_write as the slot index, write the type, body_index and the first three arguments into the slot, then bump the index with Release. The bump is the publish, so the slot bytes must be complete before it. body_index is not a handle but the body's position in iteration order, and the next section says where that comes from.
cq-s3-p3 = Size the ring for the worst frame. max_commands is chosen at creation and capped by MPS_CORE_MAX_ARENA_COMMANDS (1e8); when cmd_write goes past it, the drain reads only the first max_commands entries, resets the index and drops the surplus, leaving ERR_CAPACITY in the error slot. Two similarly named caps are something else: MAX_FORCE_QUEUE_CAPACITY (1 << 20) bounds the force queue, and MAX_INGRESS_SLOTS (1 << 16) bounds the ingress channel.
cq-s3-p4 = Remember it is a single-producer ring: one thread writes, never during a step, and the writes happen between two world_step calls. That constraint is what buys the lock-free path — writing a command takes no world gate and never blocks because the engine is stepping.
cq-s4-title = 4. What the start of a step drains
cq-s4-p1 = world_step first validates dt: it must be finite and inside (0, 1], otherwise the whole call returns and the commands stay in the ring for the next valid step. Only then does a frame run, in a fixed order: the ingress (the optional lock-free channel behind add_force / add_torque) is drained first, the arena command ring second, and only then do the force laws and integration run.
cq-s4-li1 = The drain runs only when cmd_write is non-zero, so an empty ring costs this step nothing.
cq-s4-li2 = The read is clamped first: only [0, min(cmd_write, max_commands)) is read, so even an absurd write index never reaches into the event ring.
cq-s4-li3 = The handshake is checked first: flags bits 16..32 must be MPS_CMD_PROTOCOL_VERSION (3), otherwise the whole batch is rejected and counted in one step by its size.
cq-s4-li4 = Each cmd_type is decoded; a number this build does not know is rejected outright, with no approximation.
cq-s4-li5 = Only the arguments this command consumes are checked for finiteness; unused slot entries are not read.
cq-s4-li6 = body_index is resolved through the index map, which is rebuilt every draining frame: removing and re-inserting a body changes positions, and a stale map would point a command at another body or a dead handle.
cq-s4-li7 = Apply or reject: applying wakes the body; the first rejection goes into the error slot and every rejection is counted.
cq-s4-li8 = cmd_write is reset to zero before the drain returns, so the ring is empty after the step and the next step starts at slot 0 again.
cq-s4-p2 = Commands land before the force laws, so a velocity or force a command writes is seen by this step's force laws and integration; and a command is applied completely or rejected completely — there is no half-applied state.
cq-s5-title = 5. How rejections are counted
cq-s5-p1 = The counter is header offset 124 (cmd_rejected): a u32 tally from arena creation, incremented with fetch_add, and a successful step does not clear it. Read it two ways: the mapped word directly (no world gate) or world_get_shared_arena_rejected_commands (takes the gate, JNI name worldArenaRejectedCommands). One word, same answer.
cq-s5-p2 = More than one command can be rejected in a step, but the error slot only holds the first: last_error_code / last_error_message (JNI abiLastErrorCode) report the first, and the counter covers the rest. So check the counter first, then the message.
cq-s5-th1 = Trigger
cq-s5-th2 = Result
cq-s5-r1c1 = flags bits 16..32 are not command protocol 3
cq-s5-r1c2 = ERR_UNSUPPORTED (5): the whole batch is rejected and counted by its size
cq-s5-r2c1 = cmd_type is above CommandType_MAX (15)
cq-s5-r2c2 = ERR_UNSUPPORTED (5): this command is counted
cq-s5-r3c1 = a consumed argument is NaN or infinite
cq-s5-r3c2 = ERR_INVALID_ARGUMENT (2): this command is counted
cq-s5-r4c1 = body_index names a body that is not live
cq-s5-r4c2 = ERR_NOT_FOUND (3): this command is counted
cq-s5-r5c1 = a quaternion is not unit-length (tolerance 1e-3)
cq-s5-r5c2 = ERR_INVALID_ARGUMENT (2): normalising is not an option
cq-s5-r6c1 = a damping value is negative
cq-s5-r6c2 = ERR_INVALID_ARGUMENT (2): this command is counted
cq-s5-r7c1 = cmd_write goes past max_commands
cq-s5-r7c2 = ERR_CAPACITY (4): the surplus is dropped, but not counted as rejected
cq-s5-p3 = A rejected command never reaches the body, so there is no "looks applied but was clamped" case. The converse is not true either: a zero counter does not mean the commands did what you meant. SetPose's all-zero quaternion is a legal "keep the rotation", and a command that is syntactically valid but semantically wrong is not caught by anyone.
cq-s6-title = 6. The complete scene: three commands, three velocities
cq-s6-p1 = The scene uses zero gravity, three 1 kg bodies and no colliders, so every velocity can be done by hand. Only three command types are used: SetVelocity sets body 0 to (0, 5, 0) m/s; ApplyImpulse gives body 1 a 2 N·s impulse, so Δv = 2 / 1 = 2 m/s; AddForce gives body 2 480 N, and one step of dt = 1/240 s gives Δv = 480 × (1/240) / 1 = 2 m/s.
cq-s6-p2 = The three variants do the same thing: create the arena, declare the protocol, write three commands, run four 240 Hz steps (exactly one 60 Hz frame), then read the velocities. The C variant is the complete one; the JNI variant goes through MPSNative; the FFM variant downcalls the C exports through the Linker, because mps-ffm itself only answers the probes (abi_version, abi_supports_arena) and the ring entries are mps-core's C exports anyway. Each variant reads the same velocity twice — linvel_y in the arena's hot slot and rigid_body_get_linvel_out — and the two must agree bit for bit.
cq-s6-p3 = The output should be 5, 2, 2. The third number is the informative one: 480 N was written once and acts for one step, so it is 2, not 8. If it says 8, the force was integrated over four steps — the command was treated as written on every step.
cq-s6-p4 = The rejected count must be zero and the two reads must agree; if they do not, read last_error_message first. The index-drift check fails earlier: as soon as body_index is not the position in insert order, a command is rejected or hits another body, which is harder to diagnose than a slightly wrong velocity.
ep-tag = // tutorial · exoplanets
ep-title = Detecting an exoplanet
ep-desc = Four numbers decide whether a planet can be seen at all: the transit depth from the radius ratio, the radial-velocity semi-amplitude from the planet mass and period, the habitable-zone edges from the star's luminosity, and the impact parameter that shapes the light curve. This chapter derives each one from the repository's own exoplanet tables, then separates what the engine simulates from what stays arithmetic.
ep-intro = A transit and a radial-velocity curve are two views of the same two-body problem, and the repository has one entry for each view: transit_depth and radial_velocity_semi_amplitude in mps_formula::astrophysics, plus habitable_zone_boundaries for the starlight. The planet's own radius, mass, period and inclination come from mps_formula::exoplanets, and its host star's radius and luminosity from mps_formula::galaxy_data. Every number below is either read from those two tables or produced by the formula named beside it; none is quoted from the literature independently of them.
ep-s1-title = 1. Depth is the radius ratio, squared
ep-s1-p1 = A transit is the star dimming because a planet crosses its disc. At mid-transit the blocked fraction is delta equal to Rp over Rs, squared, and that is exactly what transit_depth(planet_radius, star_radius) returns: both arguments in metres, planet_radius allowed to be zero, star_radius required to be above zero, and any non-finite input or a star radius of zero giving None rather than a number. The entry knows nothing about the orbit: no impact parameter, no limb darkening, no duration.
ep-s1-p2 = TRAPPIST-1 e has a radius of 0.920 Earth radii (exoplanets::EXOPLANETS) and its star 0.1192 solar radii (galaxy_data::NEARBY_STARS). With EARTH_RADIUS_M equal to 6378100 m and SUN_EQ_RADIUS equal to 695700000 m that is 5867852 m over 82927440 m, a ratio of 0.070759, so delta is 0.0050068, or 5007 parts per million. That is the whole measurement: about half a percent of the star's light, easy to detect photometrically, which is why this method found most of the known planets.
ep-s1-p3 = The depth is a ratio, not a radius. Without an independently known stellar radius, 5007 ppm cannot become a planet size, and the repository deliberately keeps the two halves apart: transit_depth divides whatever radii it is given. Nor does a deeper dip mean a heavier planet: depth measures area, and mass only enters in section 2.
ep-s2-title = 2. The radial-velocity semi-amplitude
ep-s2-p1 = A star with a planet orbits the common centre of mass, so its spectral lines shift back and forth once per orbit. The semi-amplitude of that shift is K equal to (2 pi G over P) to the one third, times m_p sin i over (m_s plus m_p) to the two thirds, which is radial_velocity_semi_amplitude(planet_mass_kg, star_mass_kg, period, inclination). The period is in seconds and the inclination in radians, not degrees; the masses and the period must be finite and positive, and any violation gives None.
ep-s2-p2 = For TRAPPIST-1 e the inputs are 4.1328e24 kg for the planet, 1.7856e29 kg for the star, 527127.5 s for the period and 1.567183 rad for the 89.793 degree inclination, and the answer is K equal to 1.2076 m/s, about 120.8 cm/s. That is the scale a spectrograph has to resolve: an order of magnitude harder than the photometry of section 1, which is why the two methods are combined rather than compared.
ep-s2-p3 = K measures m_p sin i, never m_p alone. A system seen face-on has sin i near zero and no measurable wobble however heavy its planet, and one seen edge-on has sin i equal to 1 and yields the smallest mass consistent with the data. A transiting system is the exception: the light curve fixes the inclination, so no residual sine is left in the mass. The binary mass function, mass_function(period_seconds, semi_amplitude), writes the same degeneracy in another form, as P times K cubed over 2 pi G.
ep-s3-title = 3. The habitable zone from the luminosity
ep-s3-p1 = habitable_zone_boundaries(star_luminosity_solar) takes one number, the star's luminosity in solar units, and returns a pair of distances in astronomical units. The model is a flux scaling only: the inner edge is the square root of L over 1.1 and the outer edge the square root of L over 0.53, the usual flux multiples of the present solar constant. A non-positive or non-finite luminosity gives None.
ep-s3-p2 = TRAPPIST-1 radiates 5.53e-4 of the Sun's luminosity, so its zone runs from 0.02242 au to 0.03230 au. The planet of sections 1 and 2 sits at 0.02928285 au, between the two edges. The same call on the Sun returns 0.9535 au to 1.3736 au, with the Earth of course at 1 au. Both edges scale with the square root of the luminosity and so does the zone's width, which is why an M dwarf can pack a whole system into a region smaller than Mercury's orbit.
ep-s3-p3 = Three things this entry is not. It is not a climate model: there is no albedo, no atmosphere and no greenhouse term, so the edges mark where the incident flux is right, not where liquid water is proven. It does not read the data table: the equilibrium temperature in exoplanets::EXOPLANETS is a separate observation-derived value and habitable_zone_boundaries never touches it. And it ignores the orbit: eccentricity, obliquity and tidal locking are all outside it.
ep-s4-title = 4. A light curve from the impact parameter
ep-s4-p1 = No entry in this repository models the shape of the transit: transit_depth is only its bottom. The shape follows from geometry. Write the planet's projected separation in stellar radii as z, and its radius in the same unit as k equal to Rp over Rs; the impact parameter is b equal to (a over Rs) times cos i, the smallest z the orbit reaches. While z is below 1 minus k the planet covers exactly k squared of the disc; once z passes 1 plus k it covers nothing; in between it covers the overlap area of two circles.
ep-s4-p2 = For TRAPPIST-1 e the numbers are a over Rs equal to 52.825, k equal to 0.070759 and b equal to 0.190848, so the bottom of the curve is 1 minus k squared, or 0.994993, and it is genuinely flat because b is well inside 1 minus k. The total duration T14 follows from the chord the orbit cuts, the square root of (1 plus k) squared minus b squared over a over Rs, passed through an arcsine: 0.9297 h, about 56 minutes, for a 6.1 day orbit. The samples the snippet prints show the ingress, where the overlap area is what decides the flux.
ep-s4-p3 = The model is a uniform disc, which is the honest description of what it is: no limb darkening, so real ingress is smoother than this V. Nothing in the repository supplies a limb-darkening coefficient, which is why the snippet is host code rather than a call. Two consequences are worth keeping: a grazing transit with b above 1 minus k loses its flat bottom and looks shallower than the radius ratio implies, and a curve sampled too coarsely in phase can miss the ingress altogether and report a depth that is too small.
ep-s5-title = 5. Where the engine helps: planet and star in cosmos
ep-s5-p1 = Everything above is arithmetic on numbers the observation already gave you. The engine answers the other question, where the two bodies are: a star registered as an n-body gravity source, the planet as a satellite body placed at its measured semi-major axis with the circular speed at that radius, and then one orbital period of steps. The same scene is written three times below: in C against cosmos.h, in Java against the published JNI surface, and in Java against the FFM surface; all three build the same two bodies.
ep-s5-p2 = The three programs differ only in how they name things. C calls cosmos_world_create, cosmos_fixed_body_builder, cosmos_world_insert_body_as_gravity_source, cosmos_satellite_builder, cosmos_world_insert_body, cosmos_world_step and cosmos_body_translation_out. JNI calls the same entries through MPSNative as cosmosWorldCreate, cosmosFixedBodyBuilder, cosmosWorldInsertBodyAsGravitySource, cosmosSatelliteBuilder, cosmosWorldInsertBody, cosmosWorldStep and cosmosBodyTranslationOut, with Java long handles whose failure value is -1 because 0 is a legal handle. FFM resolves the C names by hand with Linker and SymbolLookup, passes a MemorySegment for every out pointer, and probes abi_supports_ffm first, which returns struct Bool and therefore arrives as one byte.
ep-s5-note = Two header facts to keep in mind. rigid_body.h and cosmos.h each define struct Bool, so neither program may include both in one translation unit: the C example picks cosmos.h because every call it makes is a cosmos entry, and section 6 picks rigid_body.h for the formula entries. On handles: cosmos_world_insert_body returns a packed body handle, not an arena index, so pass the value back exactly as it came. The step return is not a boolean: -1 means the world substepped and is a success, while -2, -3 and -4 mean the step was skipped, and the panic sentinel sits below all of them.
ep-s6-title = 6. Where it is pure formula
ep-s6-p1 = The three entries of sections 1 to 3 are also published in the C ABI, in the generated rigid_body.h, as astrophysics_transit_depth, astrophysics_radial_velocity_semi_amplitude and astrophysics_habitable_zone_boundaries. Each takes scalars plus out pointers and returns struct Bool: a one-byte struct whose field _0 is 1 on success and 0 on refusal, with the reason left in the error slot, which last_error_code reports and error_code_name spells out. The two-output entry writes both values or neither.
ep-s6-p2 = These entries come from the mps-core rlib, so they appear in the export table of the cdylib that links it, next to the world and cosmos entries. Any host that can call C can reach them, and a Java host takes the same route as section 5: symbol lookup through FFM. They are not the engine moving bodies; they are the same arithmetic as sections 1 to 3, offered so a host does not have to write it again.
ep-s6-note = These three have no static Java wrapper. MPSNative carries no astrophysics method, so the JNI variant of this block is omitted rather than invented: a Java host calls the C symbol through FFM symbol lookup, exactly as the FFM block of section 5 does, or writes the arithmetic itself. And no crate produces a light curve at all: the impact parameter, the overlap area and the duration of section 4 are host code by design, because a point formula cannot know which orbit it is being asked to draw.
fh-tag = // tutorial · host integration
fh-title = One simulation, two hosts: C as the reference, JNI and FFM
fh-desc = Call the same world once from C, once from Java 21 (JNI), once from Java 25 (java.lang.foreign) and once from Rust: which symbols each cdylib carries, the three questions of the version probe, how handles and structs cross the four boundaries, who owns the error slot, and a side-by-side same-scene, many-hosts program.
fh-intro = This page is the multi-language reference for mps: one world and one set of C symbols, spelled as headers and pointers in C, as MPSNative methods in JNI, and as downcall handles looked up by name through FFM. None of the three translates physics; each translates a boundary, so reading them side by side leaves the boundary itself as the only thing to remember. Every C name here is declared by the generated rigid_body.h, every abi_* name is defined in crates/mps-ffm/src/lib.rs, and every Java name is a MPSNative entry exported by mps-jni through its jni! macros.
fh-s1-title = Two cdylibs, one world
fh-s1-p1 = What a JVM loads is not one library. mps_ffm is the probe: the version, the capability bits, the formula layer's error channel and a few self-check probes, and it defines no Java_* symbol. libmps is the world library: the whole Java_org_polaris2023_mps_MPSNative_* JNI table plus every C symbol of the mps-core and mps-cosmos crates it links. The division is written in the two crates' lib.rs, not in a deployment script.
fh-s1-tab-h1 = Library
fh-s1-tab-h2 = What it defines
fh-s1-tab-h3 = Who loads it
fh-s1-tab-r1c1 = mps_ffm (crate mps-ffm, cdylib + rlib)
fh-s1-tab-r1c2 = abi_version, abi_supports_ffm, abi_supports_jni, abi_supports_formula_ffi, abi_supports_arena, abi_error_slot_note, abi_formula_ffi_healthcheck, abi_recording_roundtrip_probe and abi_voxel_bake_determinism_probe; last_error_code, last_error_message, last_error_clear and error_code_name appear in its export table through the mps-core it links. No Java_* symbol.
fh-s1-tab-r1c3 = A host that only wants the version answers, or only calls mps-formula entries directly. Its answer for JNI is FALSE.
fh-s1-tab-r2c1 = libmps (crate mps-jni, [lib] name = "mps")
fh-s1-tab-r2c2 = The whole Java_org_polaris2023_mps_MPSNative_<entry> JNI table, plus the linked world_*, rigid_body_*, collider_* and cosmos_* entries and last_error_*.
fh-s1-tab-r2c3 = Any host that runs the simulation. A JNI host loads this one file and nothing else.
fh-s1-tab-r3c1 = The generated C headers (rigid_body.h, cosmos.h)
fh-s1-tab-r3c2 = They declare the world API. The probe's abi_* entries are in no header at all: mps-ffm is a Rust-only cdylib with no generated header, so a C host writes the three prototypes itself.
fh-s1-tab-r3c3 = The C host (which links both libraries) and the FFM host (which needs no declaration and looks symbols up by name).
fh-s1-cap = Four ways to load: C through the linker, Java 21 only the world library, Java 25 by looking names up in whichever file it chooses, and Rust through extern declarations resolved by the linker.
fh-s1-p2 = The point: the probe is not a second world library and carries no world_* entry, while the world library holds no definition of the version or the capability bits — those live in mps-ffm. An FFM host normally opens the probe for abi_supports_ffm and then takes the world symbols from the world library; if it only needs the three probe answers, it opens the probe alone.
fh-s2-title = The version probe: what the three questions answer
fh-s2-p1 = abi_version returns a u32, 5 in this release, and it covers the whole symbol surface rather than one crate: v3 moved the cosmic domain levels and the arena slot stride, v4 moved the command protocol, and v5 introduced segmented arenas. A host compares it before it builds its first world and stops on a mismatch — that check is not a warning. The other two are capability bits: abi_supports_ffm is always TRUE (the probe is a plain extern "C" surface), and abi_supports_jni is always FALSE (the probe carries no Java_* symbol, so a host does not have to discover that through a failed load).
fh-s2-cap = The same constants, asked four ways.
fh-s2-p2 = The probe adds three additive symbols that only report a fact and therefore take no part in ABI_VERSION: abi_supports_formula_ffi (the formula layer's error slot is readable from here, TRUE since v2), abi_supports_arena (answered by mps-core's arena_compiled instead of a second cfg test here, so the probe cannot disagree with the implementation it reports on), and abi_error_slot_note (exports the per-cdylib rule as text). Two end-to-end self-checks round it out: abi_formula_ffi_healthcheck returns ERR_OK when the formula chain really works, and abi_recording_roundtrip_probe plus abi_voxel_bake_determinism_probe drive real mps-core entries to tell "the library did not link" apart from "the JNI layer is broken".
fh-s2-p3 = On the JNI side, abiSupportsFfm and abiSupportsJni are not a second detection: they call the two constants mps-ffm defines, in-process (crates/mps-jni/src/abi/diagnostics.rs calls them directly). Read them as the probe's statement about the FFM surface and the Java_* surface, never as "what the library I just loaded can do". To tell whether a library is a JNI library, look for Java_* in its export table; to tell whether it has a C surface, just call a world_* entry. The version itself has no such ambiguity: abiVersion returns ABI_VERSION.
fh-s3-title = Handles, structs and output parameters: three boundaries, three conventions
fh-s3-p1 = One rigid_body.h is translated into four shapes by the four boundaries. C keeps the header as it is; Java 21 flattens structs into scalars and moves pointers into longs; Java 25 translates nothing, so a wrong MemoryLayout is a wrong ABI; Rust mirrors the same structs with #[repr(C)]. The table is the mapping.
fh-s3-tab-h1 = What crosses
fh-s3-tab-h2 = C
fh-s3-tab-h3 = JNI
fh-s3-tab-h4 = FFM
fh-s3-tab-r1c1 = World handle
fh-s3-tab-r1c2 = struct WorldHandle *, NULL when creation fails.
fh-s3-tab-r1c3 = long: worldCreate returns 0 on failure; a stale handle arriving at another entry is checked by address only and then handed to the C entry as null, so its own failure path answers.
fh-s3-tab-r1c4 = ADDRESS: a segment whose address() is 0 is NULL.
fh-s3-tab-r2c1 = Body and collider handle
fh-s3-tab-r2c2 = uint64_t, where 0 is never a minted handle.
fh-s3-tab-r2c3 = long, with -1 for every failure so 0 can stay a valid handle.
fh-s3-tab-r2c4 = JAVA_LONG, identical to C, 0 being the failure value.
fh-s3-tab-r3c1 = Struct by value (Vec3, Sphere)
fh-s3-tab-r3c2 = Passed by value, as in world_create(struct Vec3).
fh-s3-tab-r3c3 = Flattened into 3 or 4 doubles; a struct parameter does not exist on the JNI surface.
fh-s3-tab-r3c4 = A group layout as the parameter type, passing the segment that holds it.
fh-s3-tab-r4c1 = A one-byte struct returned by value (Bool)
fh-s3-tab-r4c2 = struct Bool, read through ._0; Bool_TRUE and Bool_FALSE are two macros.
fh-s3-tab-r4c3 = boolean, carried by a jbyte.
fh-s3-tab-r4c4 = StructLayout(JAVA_BYTE) as the return type, so the downcall handle takes a SegmentAllocator first.
fh-s3-tab-r5c1 = Output parameter
fh-s3-tab-r5c2 = T *out, with the storage supplied by the caller.
fh-s3-tab-r5c3 = A long address: allocate the buffer and pass its address().
fh-s3-tab-r5c4 = ADDRESS: hand over a writable segment and the function writes into it.
fh-s3-cap = One insert, four return conventions.
fh-s3-p2 = The failure sentinels on the two boundaries are deliberately opposite: C uses 0 (NULL, or a handle never minted) and JNI uses -1 everywhere, because on the Java side 0 is a valid handle. FFM sees the C convention, so code that tests for -1 does not carry over. Separately, every JNI entry validates a handle by address only (null, alignment, still in the live set) before handing it to C, and a stale one enters C's failure path as null instead of a wild pointer — a wild pointer in JNI is an access violation, and catch_unwind cannot catch that.
fh-s4-title = FFM: by value in, by reference (or by allocator) out
fh-s4-p1 = FFM has no binding layer, so the FunctionDescriptor decides how every argument travels, and there are only three rules: a group layout in an argument position is passed by value; in the return position it is returned by value, and the downcall handle then takes a SegmentAllocator first and answers with the segment holding the struct; a pointer is ADDRESS, and the segment you pass is where it writes. struct Bool is the fourth case: it is a group layout too, so even "return one byte" goes through the allocator.
fh-s4-cap = One Vec3, four ways: by value in, by value out, by reference out, and by value in Rust.
fh-s4-p2 = There are only two rules on the memory side. First, a struct's alignment comes from Rust's repr(C): struct Vec3 is three f64, so the pointer handed to it must be 8-byte aligned — Arena.allocate(VEC3) gives that by default, and a hand-written 24 needs the second argument passed explicitly. Second, a by-reference output allocates nothing for you: the segment is yours, its size and lifetime are yours, and the function writes sizeof(T) bytes into it.
fh-s4-p3 = If all you have is a long address (just received from the JNI side, say), wrap it with MemorySegment.ofAddress(addr) before handing it to an ADDRESS parameter; to read through it, give it a size with reinterpret, because an FFM segment does not know how large it is — reinterpret(Long.MAX_VALUE) is the usual spelling for a NUL-terminated string, and a fixed buffer gets its real length.
fh-s5-title = The error slot: read it from the library that reported
fh-s5-p1 = Some entries have no return value to speak through: world_step returns void, world_destroy returns void, and a rejected dt or a second destroy can only reach the host through the error slot. The slot is thread-local, so it never crosses threads, and it is per cdylib, so a JVM holding both mps_ffm and libmps has two of them. The rule is one sentence: read it from the library that reported the error. abi_error_slot_note exports exactly that sentence as a string, for probes and logs. There are seven codes; error_code_name gives the static name, and the pointer last_error_message returns is borrowed and dies on the next error-reporting call.
fh-s5-tab-h1 = Code
fh-s5-tab-h2 = Meaning
fh-s5-tab-r1c1 = 0
fh-s5-tab-r1c2 = ERR_OK: the slot is clean. A successful call may clear it back to here too, so never treat an untouched slot as proof of success.
fh-s5-tab-r2c1 = 1
fh-s5-tab-r2c2 = ERR_NULL_POINTER: a null pointer, including a handle the JNI layer turned into null after judging it stale.
fh-s5-tab-r3c1 = 2
fh-s5-tab-r3c2 = ERR_INVALID_ARGUMENT: an illegal argument value, such as a dt outside (0, 1], non-finite gravity, or a misaligned handle.
fh-s5-tab-r4c1 = 3
fh-s5-tab-r4c2 = ERR_NOT_FOUND: the handle is well formed but the world no longer holds that object.
fh-s5-tab-r5c1 = 4
fh-s5-tab-r5c2 = ERR_CAPACITY: a capacity limit, such as a size below the allowed minimum or past the arena ceiling.
fh-s5-tab-r6c1 = 5
fh-s5-tab-r6c2 = ERR_UNSUPPORTED: this build did not compile the implementation in, as with the world_*arena* entries when the arena feature is off.
fh-s5-tab-r7c1 = 6
fh-s5-tab-r7c2 = ERR_INTERNAL: it ran but the result violates the contract; ffi_guard also classifies a panic here ("internal panic").
fh-s5-cap = One rejected dt, read four ways.
fh-s5-p2 = Note every line of the FFM block: worldStep and last_error_code come from the same SymbolLookup. Taking last_error_code from the probe's lookup would read the probe's slot instead, whose last word may have been abi_voxel_bake_determinism_probe — so you would see a 0 unrelated to this call. The JNI side is the same shape: abiLastErrorCode and -1 are two different channels, the first saying why, the second only saying that no handle came back.
fh-s6-title = The same scene, two hosts
fh-s6-p1 = The scene is fixed: one world (gravity -9.81), one dynamic ball (radius 0.5 m, 10 m above the origin), 240 steps of 1/60 s, one y read at the end, then destroy. C is the baseline; Java 21, Java 25 and Rust call the same symbols, so all four programs must read the same y — a difference means the boundary was translated wrongly, not the physics.
fh-s6-cap = One scene: the C reference, the JNI host, the FFM host.
fh-s6-p2 = The four programs differ only at the boundary. C uses structs and pointers; Java 21 uses MPSNative methods, failure is -1, and reading the pose either allocates a new double[] or passes an address; Java 25 has no declarations, the layout is the interface, failure is 0; Rust declares the same symbols with extern C and mirrors the structs with repr(C). Note that none of the hosts recompiles the world: they enter the same libmps and the same symbol table.
fh-s6-cap2 = Build and run: what each Java host needs.
fh-s6-p3 = Three last things. First, the two cdylibs can be loaded together, but their error slots are invisible to each other; a host that uses both paths keeps one slot reader per path. Second, if an FFM host only needs the version answers, opening mps_ffm is enough — do not load the world library for one int. Third, use the destroy contract as the acceptance check: a second world_destroy on the same pointer leaves ERR_INVALID_ARGUMENT in the slot instead of crashing (that is what the live-world registry is for), and the JNI and FFM paths show the same answer.
lb-tag = // tutorial · Lambert intercept
lb-title = Lambert intercept: one impulse onto the transfer arc
lb-desc = Given where the target will be after a fixed time of flight, solve the two-body Lambert problem, put the interceptor on that arc with one impulse, and measure the arrival miss in a cosmos world.
lb-intro = The Lambert problem asks for the two-body arc between two position vectors in a given time of flight, and for the velocities at its ends. This chapter uses that arc for an intercept: the target runs the 7 000 km circle and the interceptor trails it by 20 deg on the same circle at the same speed, so coasting never closes the gap, and the interceptor must arrive where the target will be 1800 s later. The solve happens in the formula layer and the flight happens in the world: the C program includes cosmos.h only, because the burn entry it needs lives there, the Lambert solver has no C exit at all, and the two published headers each typedef struct Bool so they cannot share a translation unit.
lb-s1-title = 1. The time-of-flight equation
lb-s1-p1 = The input is four quantities: the departure point r1, the arrival point r2, the time of flight dt and the gravitational parameter mu. The output is the departure velocity v1 and the arrival velocity v2. The first step is the transfer angle: the angle between r1 and r2 gives delta_nu, and the chord between them gives the Lambert constant A = sin(delta_nu) sqrt(r1 r2 / (1 - cos delta_nu)). The sign of A follows sin(delta_nu), so it is negative on the long arc, where the transfer angle exceeds pi, and that is geometry rather than an error.
lb-s1-p2 = The solver does not iterate on a velocity; it iterates on a dimensionless variable z, whose meaning is the reciprocal semi-major axis times the square of the universal anomaly: z above zero is an elliptic arc, zero a parabolic one, below zero a hyperbolic one. Given z, the Stumpff functions give c2 and c3, then y = r1 + r2 + A (z c3 - 1) / sqrt(c2), x = sqrt(y / c2), and the time-of-flight equation reads t = (x^3 c3 + A sqrt(y)) / sqrt(mu). Solving means making t(z) equal the requested flight time: Newton starts at z = delta_nu squared, which is exact for a circular transfer, and uses Curtis' analytic derivative, falling back to a forward difference where c3 is close to zero.
lb-s1-p3 = Once it converges, the arc is fixed by two coefficients: f = 1 - y / r1 and g = A sqrt(y / mu), so v1 = (r2 - f r1) / g, and gdot = 1 - y / r2 gives v2 = (gdot r2 - r1) / g. The solver returns None when c2 is not positive, y is negative, the derivative is unusable, or the residual stays above max(1e-6, 1e-6 dt) after fifty steps; it never hands back an unconverged arc, so an expect on the result cannot hide a bad solve.
lb-s1-p4 = The fifth input is a branch, not a number: with prograde true the transfer angle is acos(r1 . r2 / (r1 r2)), which lies between zero and pi, so the arc is the short way; with false it is 2 pi minus that angle, the other half of the same conic. Same two points and same flight time, completely different speeds: on this page's geometry the short way costs 1289.9395 m/s and the long way 14837.6362 m/s, because the long way asks the interceptor to fly almost backwards.
lb-s1-note = The convergence test is on time, not position: the residual must drop below max(1e-6, 1e-6 dt) seconds, which is 1.8e-3 s at dt = 1800 s. Multiplied by the arrival speed of 7936.7775 m/s that leaves a 14.286 m band around the aim point, and a miss read more finely than that band is reading the tolerance.
lb-s2-title = 2. One worked intercept
lb-s2-p1 = The geometry is symmetric, which makes it easy to check: the target runs the 7 000 km circle and sits on the positive x axis at t = 0; the interceptor trails it by 20 deg on the same circle, at (6577848, -2394141) m with velocity (2580.9022, 7090.9706) m/s, a speed of 7546.0533 m/s. The flight time is 1800 s, in which the target's circle advances n_t dt = 1.940413702 rad, 111.1775 degrees, so the aim point is (-2528811, 6527259) m and the transfer angle is 131.1775 degrees.
lb-s2-p2 = The solve returns a departure velocity of (1499.2994, 7793.8783) m/s, a speed of 7936.7775 m/s, and an arrival velocity of (-7761.4217, -1659.1476) m/s at the same 7936.7775 m/s. The equal speeds are not a coincidence: when both ends sit at the same radius, the arc has the same energy at each end and the solve must return the same speed, which is a free self-check on the arithmetic.
lb-s2-p3 = The arc is an ellipse with a = 7832065 m and e = 0.1899422, period 6898.04 s, periapsis 6344425 m and apoapsis 9319705 m. The periapsis is 655575 m below the target's circle: the fast arc trades altitude for speed, so the interceptor dives and then climbs back instead of hugging the 7 000 km circle.
lb-s2-p4 = The flight time is a design choice, not a measurement. The rendezvous chapter is willing to wait 5992.15 s of phasing and then spend 54.4841 m/s on two transfer burns; nothing waits here, and 1800 s erases the 20 degrees at 1289.9395 m/s. Stretch the flight time and the impulse falls, at the price of the target moving further and the transfer angle growing. Only 390.7242 m/s of the impulse is speed; the rest is direction: the velocity leaves 9.1111 degrees above the local horizontal and arrives 9.1111 degrees below it, an 18.22 degree turn.
lb-s2-th1 = quantity
lb-s2-th2 = value
lb-s2-th3 = from
lb-s2-r1 = transfer angle delta_nu
lb-s2-r2 = angle the target covers in the flight time
lb-s2-r3 = departure velocity v1
lb-s2-r4 = impulse, v1 minus the velocity the body has
lb-s2-r5 = arrival velocity v2
lb-s2-r6 = the transfer ellipse
lb-s2-r7 = the landing band the solver tolerance leaves
lb-s3-title = 3. The formula-layer solve
lb-s3-p1 = The C program cannot solve this itself, for two reasons. The first is the headers: cosmos.h and rigid_body.h each typedef struct Bool, so a translation unit that includes both does not compile, and a program picks one. The second is the surface: rigid_body.h does publish a Lambert entry, space_lambert_time_elliptic, but it takes mu, a semi-major axis, alpha, beta and a revolution count and returns the flight time of an elliptic arc - a formula over elements, not a state-vector solver. The solver itself lives only in the formula layer.
lb-s3-p2 = The block below is that solve: it builds the aim point from the geometry, asks for both branches of the same arc, and forms the impulse as v1 minus the circular velocity the interceptor already has. The five lines it prints are where the C program's constants come from, V1X and V1Y included.
lb-s3-p3 = Read three things in the output. The speeds of v1 and v2 are equal, which says the two ends share a radius and the solve is consistent. The impulse of 1289.9395 m/s exceeds the 390.7242 m/s speed difference, and the gap is that 18.22 degree turn of the velocity direction. The long way's 14837.6362 m/s shows the branch is not a detail: the same two points and flight time can cost an order of magnitude more.
lb-s3-p4 = Copying these numbers into the C program is the page's only hand-off, and it is also its boundary: a different geometry or flight time means re-running this solve, or the world flies an arc the constants no longer describe. The aim point and the target's travel that the C program prints are the guard against a typo, because both come from n_t and the radii, not from the solver.
lb-s4-title = 4. The burn and the miss in the world
lb-s4-p1 = The C program does one thing: it flies the solver's arc. The world is built with a 1 s step and Yoshida4 integration, with Earth as a degree 0 point mass, so the dynamics is exactly that two-body arc. The aim point comes from the mean motion and reads no future state; the impulse tops up whatever velocity the body actually has; the burn goes through cosmos_apply_body_burn, the coast is 1800 steps, and one final position read gives the miss. The check uses a 100 m limit, far above the 14.286 m tolerance band, so it catches a wrong branch, a wrong aim point or a wrong burn direction - not the last few centimetres.
lb-s4-p2 = The JNI version omits the burn, and the reason is the surface rather than the language: the cosmos JNI surface has neither a burn entry nor a setter for a body's velocity - building, inserting, stepping and reading are all there, but no method writes a velocity into a body that already exists. The plan therefore goes where a velocity is accepted: cosmosSatelliteBuilder. A body built at the start point with v1 is the same state as a body built on the circular velocity and then burned, so the mass is the post-burn 960.572 kg; the two-body arc never reads mass, and the real value is used only so the printout matches. The actual burn is in the C and FFM versions.
lb-s4-p3 = The FFM version needs no separate entry layer: the C symbols the same cdylib exports are looked up by name, so it calls exactly the same cosmos_apply_body_burn as the C version. It first confirms the plain extern C surface with abi_supports_ffm (struct Bool is one byte and arrives as JAVA_BYTE), then spells struct Vec3 as a 24-byte group layout and passes it by value, with the burn's mass flow inverted by the same average-mass rule. The failure sentinel changes layer as well: a C insert answers 0, and the JNI layer translates that to -1 because 0 is a legitimate handle. A missing export names itself in the exception.
lb-s4-p4 = The miss has two sources and they should be read apart. One is the solver's time residual: a 1.8e-3 s tolerance times 7936.7775 m/s is 14.286 m. The other is the integrator, and a fourth-order symplectic step of 1 s is far below the first on this arc. The printed miss therefore lands within metres and barely moves if the integrator changes; a jump to tens of metres points at a copied constant or a flipped branch, not at the world.
lb-s4-note = An impulse is not propellant. cosmos_apply_body_burn really spends mass: 539.4280 kg out of 1500 kg, leaving 960.5720 kg, so a plan written in m/s must invert the mass flow. The arena's ApplyImpulse spends none, and a vehicle flown that way keeps its pre-burn mass forever.
lb-s5-title = 5. Pitfalls
lb-s5-li-1 = The branch is a choice, not a default: pass prograde wrong and this geometry's impulse goes from 1289.9395 m/s to 14837.6362 m/s, while the arc still ends on the aim point and the miss stays just as small; the check cannot see it, only the impulse can.
lb-s5-li-2 = The aim point is where the target will be. Aim at where it is now and 1800 s later the gap is the chord the target covered, 2 r sin(theta / 2) = 11550037 m, not tens of metres.
lb-s5-li-3 = Convergence is judged on time, not on position: a 1.8e-3 s residual times the arrival speed is a 14.286 m landing band. Reading the miss to the centimetre means nothing, because that is not the solver's resolution.
lb-s5-li-4 = The transfer arc is not the target's circle: its periapsis is 6344425 m, 655575 m below, so the interceptor dives on the way; do not model this as a same-altitude coast.
lb-s5-li-5 = A speed match is not a velocity match. On arrival the speeds differ by 390.7242 m/s but the vectors by 1289.9395 m/s, because the velocity is 9.1111 degrees off the local horizontal at both ends.
lb-s5-li-6 = Each published header has its own typedef struct Bool, so the C program includes cosmos.h only and the formula layer is called from Rust. The space_lambert_time_elliptic entry in rigid_body.h computes a flight time from elements; it is not the state-vector solver this page needs, so it is no substitute.
lb-s5-li-7 = An impulse is not propellant: the burn entry spends mass, so a plan written in m/s must invert the mass flow or the next burn starts from a wrong mass; the arena's ApplyImpulse spends none, and the two cannot be mixed in one budget.
ro-tag = // tutorial · Roche limit
ro-title = Tidal disruption at the Roche limit
ro-desc = A comet on a close approach to Mars: the fluid and rigid limits from the formula layer, the approach orbit in cosmos, and the break-up handed to a granular comet in core — with the crate boundary stated where it is crossed.
ro-intro = This chapter crosses the dependency edge between the two worlds. mps-cosmos decides where a satellite is torn apart by tides; mps-core owns the granular body that receives the pieces. mps-cosmos must not depend on mps-core, so no call goes from one crate to the other: the page computes the limits, flies the approach, reads the crossing frame, and then hands explicit numbers to a second world. Every entry below is a published symbol of the two generated headers or of MPSNative, and every number is either returned by one of those entries or derived from the constants this page prints.
ro-s1-title = 1. Two limits from one call
ro-s1-p1 = astrophysics_roche_limit takes the primary's radius and mean density, the secondary's density, and two out-pointers; it writes the fluid limit into the first and the rigid limit into the second. Both are R times the cube root of the density ratio, with the coefficients 2.44 and 1.26 that the formula layer publishes. The call refuses a non-finite or non-positive argument with ERR_INVALID_ARGUMENT and a null out-pointer with ERR_NULL_POINTER, and it writes neither output when it refuses.
ro-s1-p2 = The two coefficients encode two different bodies. 1.26 is the cube root of 2: at that distance the tidal acceleration across a body equals its own surface gravity, because 2 divided by 1.26 cubed is 1.0003. 2.44 is the conventional fluid value, and at that distance the same ratio is only 2 divided by 2.44 cubed, or 0.1377: a fluid deforms and sheds mass long before its surface gravity is beaten outright. That is why, for one comet, the fluid limit sits at 16449 km and the rigid limit at 8494 km.
ro-s1-p3 = For Mars, radius 3396190 m and GM 4.282837362e13 from the built-in table, the mean density is 3910.8 kg/m3. A comet at 500 kg/m3 therefore has its fluid limit at 1.6449e7 m and its rigid limit at 8.4943e6 m. The Moon table's Phobos row orbits at 9.376e6 m, between the two: a rigid body survives there and a fluid one does not. The same two numbers come back through the report in section 2, because the world wrapper calls this function.
ro-s2-title = 2. The approach orbit in cosmos
ro-s2-p1 = cosmos does not take densities; it takes a world. cosmos_world_set_central_body names a body of the built-in table, 5 is Mars, and cosmos_world_add_celestial installs its gravity field. The report's primary radius and GM then come from that entry, and the mean density is recomputed as GM divided by G divided by the sphere volume. The secondary density is still the caller's, because a rigid body carries none.
ro-s2-p2 = The comet is one satellite builder: mass, position, velocity, radius. Starting at 2.0e7 m with 1270 m/s tangential gives a semi-major axis of 1.6041e7 m, an eccentricity of 0.2468, a periapsis of 1.2082e7 m and a period of 61682 s. That periapsis is inside the fluid limit and outside the rigid limit, so the scene has both a crossing and a body that would survive as a monolith; the crossing itself is at 1.6449e7 m, and the comet is moving at 1592.9 m/s there.
ro-s2-p3 = cosmos_roche_limit_for writes the four fields of RocheLimitReport and answers ERR_OK, and each of its two flags is the crossing test at the pose the last step left behind. Its documentation is explicit that the call does not change the advance: it is a query, so nothing in the world reacts when the flag flips, and the loop above is what turns the flag into an event. The report leaves the output untouched on every failure, so read it only after an ERR_OK.
ro-s3-title = 3. The hand-off: numbers, not pointers
ro-s3-p1 = This is where the dependency direction shows. mps-cosmos depends on mps-arena and mps-formula and never on mps-core, so there is no call from the space world into the granular solver. There is also nothing to call: mps-core has no tidal entry, and a granular body's gravity is a single constant vector, so a uniform field can translate a cloud but cannot stretch it. The tide is a caller-side model, built from the report and from the orbit.
ro-s3-th1 = Quantity
ro-s3-th2 = Where it comes from
ro-s3-th3 = Value at the hand-off
ro-s3-r1c1 = Fluid Roche limit
ro-s3-r1c2 = RocheLimitReport.fluid_roche_limit
ro-s3-r1c3 = 1.6449e7 m
ro-s3-r2c1 = Rigid Roche limit
ro-s3-r2c2 = RocheLimitReport.rigid_roche_limit
ro-s3-r2c3 = 8.4943e6 m
ro-s3-r3c1 = Comet density, caller's
ro-s3-r3c2 = cosmos_roche_limit_for secondary_density
ro-s3-r3c3 = 500 kg/m3
ro-s3-r4c1 = Comet state at the crossing
ro-s3-r4c2 = cosmos_body_translation_out, cosmos_body_linvel_out
ro-s3-r4c3 = r = 1.6449e7 m, v = 1592.9 m/s
ro-s3-r5c1 = Local gravity
ro-s3-r5c2 = GM / r squared
ro-s3-r5c3 = 0.1583 m/s2
ro-s3-r6c1 = Tidal acceleration across 2 km
ro-s3-r6c2 = 2 GM R / r cubed
ro-s3-r6c3 = 3.849e-5 m/s2
ro-s3-r7c1 = Relative velocity after one hour
ro-s3-r7c2 = tidal acceleration times 3600 s
ro-s3-r7c3 = 0.1386 m/s
ro-s3-r8c1 = Grains in the cloud
ro-s3-r8c2 = granular_particle_count
ro-s3-r8c3 = 2109
ro-s3-p2 = These eight rows are the whole interface between the crates for this scene; the last four are arithmetic the caller does, because no crate publishes them. Read them as a copy, not a view: nothing in the cloud points back at the comet body, and destroying either world leaves the other untouched.
ro-s3-p3 = Two further facts fence the hand-off. The granular cloud has no self-gravity either: the grains hold together through the DEM contact stiffness and friction, not through their own attraction, so the cloud disperses when the velocity field opens it instead of re-collapsing. And the C surface cannot even be one translation unit, because both published headers typedef struct Bool, so a C host splits the scene into a cosmos program and a core program and passes these numbers between them. The JVM surfaces do not have that constraint, because Java has no struct Bool.
ro-s3-note = The crossing is a decision input, not an event. Neither world fires anything when inside_fluid_limit flips, and the header says outright that the Roche query does not change the advance. The loop in section 2 is what turns the flag into an event, and this page's loop stops there because the granular hand-off is the caller's model, not the engine's.
ro-s4-title = 4. A comet made of grains in core
ro-s4-p1 = The core world receives the comet as a granular body: granular_create takes one gravity vector and the four contact parameters, and granular_add_particle appends every grain with its own position, velocity, mass and radius. The gravity vector is the field at the crossing radius, 0.1583 m/s2 toward Mars, and it is uniform: every grain gets the same acceleration, so it translates the cloud and does nothing else. What breaks the comet is the velocity the hand-off writes.
ro-s4-p2 = The comet is a 2 km sphere at 500 kg/m3, 1.6755e13 kg. 2109 grains on a 17 by 17 by 17 lattice at 250 m spacing take 7.945e9 kg each; the contact radius is 120 m, a little under half the spacing, and the density-equivalent radius of one grain would be 156 m, so the lattice is a coarse stand-in and the count is the point, not the packing. The velocity field is linear in the offset: the tidal acceleration times a one-hour window, 0.1386 m/s at the outer edge, negative on the side facing Mars.
ro-s4-p3 = granular_step advances that one body and returns struct Bool; world_step ticks every granular body too, so doing both in one frame advances the cloud twice. The step is 0.5 s: an 8e9 kg grain on a 1e9 N/m spring has a contact period of about 18 s, so half a second resolves the contact easily, and 7200 of them are one hour of simulated time.
ro-s4-p4 = The count is the last block. granular_particle_count answers the cloud size and uses u32::MAX for an unknown id, and granular_read_particles answers the real total even with capacity 0, which is the two-stage probe the granular chapter uses. There is no fragmentation and no clustering entry: this page defines a fragment as a grain that has left the comet's original outline measured from the current centroid, so the uniform translation drops out and only the hand-off velocity counts. Grouping grains into larger pieces is the caller's own pass over the same buffer.
ro-s5-title = 5. The same hand-off in four languages
ro-s5-p1 = The C program is the core half on its own: one translation unit, rigid_body.h only, with the crossing numbers written in as constants from the cosmos half and one grain in place of the 2109-grain loop, because the two headers cannot share a file. The Java programs are one process each: the mps-jni cdylib carries both worlds' symbols, so JNI and FFM can do the whole hand-off without splitting it.
ro-s5-note = What is missing where. The JNI surface publishes no Java name for astrophysics_roche_limit, the pure two-out-pointer formula: from Java the two limits come from cosmosRocheLimitFor, the world-bound wrapper, which calls the same formula in Rust and answers a 24-byte report instead of two pointers. The FFM surface reaches both halves but has no generated wrapper for RocheLimitReport, so the block spells out the 24-byte layout, two doubles and two one-byte Bools plus six bytes of padding, and probes abi_supports_ffm before the first call.
ro-s5-p2 = Two reads close the page: granular_particle_count for the fragment count and granular_read_particles for the positions. The fragments printed by section 4 are the grains outside the outline after one hour, and the number is the caller's definition, not an engine result. The Java variants stop at the count, because the spawn loop is the one section 4 already showed.
sl-tag = // tutorial · sleep
sl-title = Sleeping bodies and a large world
sl-desc = Switch can_sleep on at the builder, drive Sleep and WakeUp through the shared command ring, then measure the awake count of a 10 000-body scene over ten seconds with one region wake, one impulse and a budget you can do the arithmetic for.
sl-intro = Sleeping is not a global switch: it is a per-body flag, a pair of velocity thresholds and a timer, plus two numbers on the shared command ring. The point of this page is the budget: a 10 000-body scene where almost everything is asleep, measured, woken on purpose and priced.
sl-s1-title = One switch, one timer
sl-s1-lead = can_sleep is one builder flag: set it before build, and the body either may sleep afterwards or never will. Three calls cover the rest — rigid_body_sleep, rigid_body_wake_up and rigid_body_is_sleeping — and each _flag variant returns the same answer as a byte.
sl-s1-thresholds = The rule behind the flag has three published defaults: a body may sleep once its farthest-point speed stays under 0.05 m/s and its angular speed under 0.5 rad/s for 0.5 s. The per-step gate compares half the measured pose drift against threshold times dt, so solver position corrections count as motion: at 1/60 s a body must drift less than 1.667 mm per step. For a body with colliders the angular speed is folded into that same point-speed check, and the raw 0.5 rad/s applies to collider-less bodies.
sl-s1-strong = The strong flag on rigid_body_wake_up is the only argument in the pair: strong resets the timer to 0, normal leaves it where it was. A WakeUp command on the ring is always strong. rigid_body_sleep does the opposite and pins the timer at its limit, so a body put to sleep by hand stays eligible until something wakes it — a teleport right before sleeping cannot trip the drift gate and keep it simulated.
sl-s1-never = Two ways to say never: can_sleep false on one builder, or world_apply_runtime_settings with enable_sleeping 0 on the whole world, which sets both thresholds to -1 for every body and wakes all of them. That call is also the check to run after inserting a batch: new bodies keep their builder settings, so the global call only reaches what already exists.
sl-s1-error = All three return Bool, and a dead handle answers false while writing ERR_NOT_FOUND into the error slot. The same slot distinguishes a null world (ERR_NULL_POINTER) from a body that simply is not there.
sl-s2-title = Sleep and WakeUp on the command ring
sl-s2-lead = Sleep is command 7 and WakeUp is command 6, in the same 64-byte command protocol the force and pose commands use. Neither takes an argument: the target body is the body_index word and the seven f64 slots are ignored.
sl-s2-layout = One slot is 64 bytes: cmd_type at 0, body_index at 4 and a0 through a6 at 8. body_index is an arena index, not a handle, and the handle map the arena publishes is how a host converts one into the other. The applied command wakes the body it names with one exception — Sleep itself, the only command that leaves the body asleep.
sl-s2-drain = The drain runs inside world_step, so the slot is invisible to the simulation until the next step. Two numbers make failure visible instead of silent: the host must declare command protocol version 3 in header flags bits 16 to 32 or every command is rejected, and the cumulative rejection counter at header offset 124 has to be read after the step instead of assumed 0.
sl-s2-java = Java hosts write the identical eight bytes through MemorySegment, so JNI and FFM hosts run the same Java and neither surface wraps the ring in a method. Check header flags bit 0 first: a segmented arena has to be mapped through the segment accessors instead of one reinterpret.
sl-s3-title = A 10 000-body scene, by arithmetic
sl-s3-lead = Ten thousand bodies in one array, sized so that every number in this section is arithmetic on published constants rather than a benchmark result.
sl-s3-geometry = The scene is 50 by 50 stacks of four 0.8 m cubes, two metres apart, so x and z are the odd coordinates from -49 to 49 — a 98 m square. Every stack starts 0.6 m above the ground and falls onto one parentless halfspace, which has no body and therefore joins no island.
sl-s3-islands = A stack is one island: its four cubes touch each other, and the ground is not a member because fixed bodies and parentless colliders are not island members. That is 2500 islands and four touching pairs per stack — three inside it plus one against the ground — so about 10 000 contact pairs in the scene. The count matters later, because a region wake walks them.
sl-s3-latency = Sleep is not instant. The 0.6 m fall takes the square root of 1.2 over 9.81, which is 0.35 s, about 21 steps at 1/60 s. Then the body must stay under both thresholds for 0.5 s, which is 30 steps. So the first sleep lands near step 51, and the sample printed at 1.0 s should already read zero awake.
sl-s3-memory = Sleeping changes no allocation. Each body keeps a 144-byte slot, a 64-byte cold record and a 96-byte collider record, 304 bytes together, so 10 000 bodies are 3 040 000 bytes, about 2.90 MiB, awake or asleep. This program creates no command ring: it never calls world_create_shared_arena.
sl-s4-title = The awake count is the budget
sl-s4-lead = The awake count is a host-side measurement: the ABI has no awake-body counter and rigid_body_is_sleeping_flag is the query. Sample it every 30 steps and pair it with the pipeline timings, which are the engine's own answer to where the frame went.
sl-s4-cost = The loop is honest about its own price: 10 000 calls per sample, each taking the world gate once, so one sample every 30 steps is 10 000 gated calls per half second. That is the measurement's cost, not the simulation's; sample less often if it shows up in the timings.
sl-s4-arithmetic = The cost model is a sum of terms proportional to the awake set: broad-phase maintenance for the bodies that move, island construction, narrow-phase pairs among awake bodies, and solver iterations times awake bodies. With the default four solver iterations, the ten seconds of this scene are 600 steps, and the useful ratio is awake over total: zero at rest, 4 after the impulse, 64 after a 5 m region wake, which is 0.64 percent of the 10 000 bodies. Contact pairs scale the same way: 64 bodies in 16 islands are about 64 pairs, against 10 000 for the scene.
sl-s4-ram-title = Sleeping saves CPU, not memory
sl-s4-ram = A sleeping body keeps its body slot, its collider slot and its broad-phase proxy. What it stops paying for is the solver, the narrow phase and CCD, because the solver's qualification table is rebuilt from the awake island alone. Budget accordingly: 10 000 bodies fit in 2.90 MiB and cost almost nothing per step while asleep, but the insert cost and the memory were paid at build time.
sl-s4-timings = world_get_pipeline_timings writes seven doubles: update, broad phase, narrow phase, island construction, solver, CCD and total. They are all zero unless the library is built with the profiler feature, so read the returned count — 7 — before trusting any of them.
sl-s5-title = Wake a region, then hit it
sl-s5-lead = There are three ways to wake a body and they are not equivalent: one wakes an island, one wakes a sphere and keeps it awake, and one only moves a body you already woke. Nothing wakes a body by being hit.
sl-s5-region = world_wake_region is exactly world_set_region_active with active true, and it returns how many sleeping bodies it flipped. It selects by a sphere query, then makes one pass over the current contact pairs and pulls in every body touching an already selected one — one hop, in the same pass. With the 2 m gaps here the hop adds nothing, so a 5 m sphere around (0, 1.6, 0) covers 16 stacks: the lattice points whose squared distance is at most 25, which excludes the 5 and 1 ring at 26. That is 64 bodies.
sl-s5-island = The impulse is the small cascade: rigid_body_apply_impulse wakes the target body, and waking any body of a sleeping island wakes the whole island with a strong timer reset for every member. So one call on the bottom cube makes four bodies awake and resets all four clocks; the impulse is 1.2 N·s on a 0.512 kg cube, which is 2.34 m/s.
sl-s5-contact = Contacts do not wake anything. The solver's qualification table is rebuilt from the awake island only, so a sleeping body has no entry and a pair with one awake side is solved against it as a wall. No wake call is issued when a pair starts touching; only removed colliders, modified colliders and joint links wake their partners. A pile you expect to spread on its own will not: wake the region, or wake the bodies yourself.
sl-s5-impulse = Give the woken cube a push and watch it slide: with the default friction 0.5 it stops after 2.34 squared divided by twice 0.5 times 9.81, which is 0.56 m, well short of the 1.2 m gap to the next stack. The awake count therefore returns to zero instead of spreading through the grid.
sl-s5-persistent = A region is persistent state, not a one-shot call: every step, world_step re-applies each region whose step interval is due, waking the bodies it covers while active and sleeping them while inactive. The 64 bodies therefore stay awake for as long as the region exists, and setting the same centre and radius inactive puts them to sleep at once and keeps them there. That is also the cheapest pre-sleep: create an inactive region over a prop field and it never enters an island.
sl-s5-budget = The budget rule for this page: waking is cheap once, and then it is a per-step bill. An active region costs one spatial query per step plus a wake pass over its coverage, and it forbids sleep inside it, so cover only what you are actually looking at.
sl-s6-title = The complete program, four surfaces
sl-s6-lead = The same program in four surfaces: the C ABI, the Java 21 declarations on MPSNative, a Java 25 host that looks the symbols up with Linker, and a Rust host with extern declarations. They print the same twenty samples.
sl-s6-arc = Read the prints as an arc, not as a benchmark: 10 000 awake at 0.5 s while the stacks are still falling, zero from 1.0 s, four after the impulse at 3 s, zero again by about 4 s, 64 from 7.5 s while the region is active, and zero at 9.5 s after it is set inactive. If a sample disagrees, the usual cause is a body that never met both thresholds.
sl-s6-jni = The JNI version is the same program under the published names: camelCase for the C snake_case, a Java boolean for Bool, and a long for every handle. The declarations it needs are listed at the top of the block: the ones the recipes page already shows plus the sleep and region entries, none of them invented for this page.
sl-s6-ffm = The FFM version resolves the same symbols by name. It probes abi_supports_ffm first, the probe cdylib answering whether the surface is plain extern C, then opens the world cdylib by path because the probe library carries no rigid-body entries. struct Bool is one byte and travels as a one-byte group layout, Vec3 is 24 bytes passed by value, and the region entries return a plain int.
sl-s6-omitted = One surface is missing on purpose: the command ring has no method in either Java host, so the four programs in the group drive sleeping through the direct entries and section 2 shows the ring as bytes. The ring is still available to all four hosts — it is memory, not a symbol — and Sleep exists because it costs one 64-byte write instead of a world call that takes the gate.
nav-group-tutorials-host = Host integration
nav-tutorial-black-hole-merger = Black-hole merger
nav-tutorial-exoplanet = Exoplanet detection
nav-tutorial-roche = Roche limit
nav-tutorial-lambert = Lambert intercept
nav-tutorial-ffm-host = JNI and FFM hosts
nav-tutorial-sleep = Sleep and large worlds
nav-tutorial-command-ring = Command ring and fixed step
# --- neutron star tutorial, section 7 of the black-hole/balloon/tear chapters, experiment binaries ---
nav-tutorial-neutron-star = Binary neutron star and pulsars
bm-s7-title = 7. From the circular orbit to the ISCO
bm-s7-p1 = The section 6 program stops after four circular orbits. The example `crates/mps-test/examples/black_hole_merger_dump.rs` adds a leading-order radiation reaction: each step reads a and the relative speed, writes t, a, f_gw, the 410 Mpc strain and both positions, then scales the relative speed by 1 - |da/dt| dt / (2a) with da/dt = -(64/5) G^3 m1 m2 M / (c^5 a^3). The barycentric split is re-applied afterwards, so total momentum stays zero. The run stops at the Schwarzschild ISCO a_ISCO = 6 G M / c^2 = 575.901 km, where f_gw = 67.647 Hz.
bm-s7-p2 = The CSV header is `t_s,a_km,f_gw_hz,strain,x1_km,y1_km,x2_km,y2_km,v_rel_kms`. The first row is the section 2 orbit: 1297.656 km, 20.000 Hz, 5.546683e-22 at 410 Mpc. The last row is 575.410 km, 67.734 Hz, 1.250880e-21, after 823 steps and 0.823000 s. That is 0.010356 s above the formula window t_c(20 Hz) - t_c(ISCO) = 0.845441 - 0.032797 = 0.812644 s; the difference is the slight eccentricity injected when a circular orbit is damped in discrete steps, not a numerical-relativity waveform.
bm-s7-p3 = Run it with `cargo run --release -p mps-test --example black_hole_merger_dump`; it writes `target/merge/black_hole_merger_frames.csv` with the per-step `t_s`, separation, `f_gw_hz`, strain and both positions.
bm-s7-note = The example uses the explicit velocity-Verlet path. With two moving n-body sources Yoshida4 holds the other source at its start-of-step pose: on this tree the same 20 Hz orbit grows to 1549.061 km after 100 steps, while Verlet keeps the tutorial's values (600 steps: 1297.659 km, 81533.881 km/s). That is an engine limitation to fix, not a property of the physics.
ns-tag = // tutorial · binary neutron star
ns-title = A binary neutron star inspiral: quadrupole damping, pulsar clocks, and what the engine can follow
ns-desc = Two 1.4 solar-mass neutron stars spiral from 100 Hz to the ISCO inside a cosmos world; the formula layer supplies the chirp mass, coalescence time, pulsar spin-down diagnostics, Doppler shifts and the surface redshift.
ns-intro = This chapter pairs the engine experiment `neutron_star_binary_dump` with the formula layer so that the same binary is also a pulsar. The engine answers where the two stars are and how fast they move; the formula layer answers what a radio telescope would see. Neither side builds an equation of state or a magnetosphere.
ns-intro-note = Everything here is a point-mass quadrupole approximation plus closed-form pulsar scalars. The inspiral stops at the ISCO (24.808 km for 2.8 solar masses), just outside the 24 km contact separation of two 12 km radii; no merger remnant, neutrino emission or magnetic braking is simulated.
ns-s1-title = 1. From 100 Hz to the ISCO
ns-s1-p1 = The initial circular separation follows Kepler's third law: at f_gw = 100 Hz, a = (G M / (pi f_gw)^2)^(1/3) = 155.571 km and the relative speed is 48,873.963 km/s. The example `neutron_star_binary_dump` then applies the circular Peters-Mathews decay each step by scaling the relative speed with 1 - |da/dt| dt / (2a), keeps the barycentric split, and stops at the Schwarzschild ISCO a_ISCO = 6 G M / c^2 = 24.808 km (f_gw = 1,570.372 Hz).
ns-s1-p2 = With dt = 2e-5 s and the explicit Verlet path the run takes 107,926 steps and 2.158520 s against the formula window t_c(100 Hz) - t_c(ISCO) = 2.159513 - 0.001396 = 2.158117 s. The last dumped row has a = 24.773 km, f_gw = 1,573.737 Hz and a 10 Mpc strain of 2.236451e-21; the first row has 155.571 km, 100.000 Hz and 3.561267e-22. The example writes target/merge/neutron_star_binary_frames.csv and prints the pulsar diagnostics.
ns-s2-title = 2. Pulsar spin-down diagnostics
ns-s2-p1 = `mps_formula::high_energy_astro` turns a period and its derivative into three observables: characteristic age P / (2 Pdot), spin-down luminosity 4 pi^2 I Pdot / P^3, and the dipolar surface field sqrt(3 mu_0 c^3 I P Pdot / (32 pi^3 R^6)), using a canonical moment of inertia 1e38 kg m^2 and a 12 km radius.
ns-s2-p2 = For a Crab-like pulsar (P = 33 ms, Pdot = 4.2e-13 s/s) the functions return an age of 1.245e3 yr, a luminosity of 4.614e31 W and a surface field of 2.180e8 T. A recycled millisecond pulsar (P = 2 ms, Pdot = 1e-19 s/s) gives 3.169e8 yr, 4.935e28 W and 2.619e4 T. These are spin-down scalars, not a radio light curve; the binary's two stars are modelled as 1.4 solar-mass point masses, not as the specific pulsars quoted here.
ns-s3-title = 3. Doppler timing and the surface redshift
ns-s3-p1 = A 33 ms pulsar spins at about 30.3 Hz; the observed pulse frequency shifts with line-of-sight speed as f_obs = f_src / sqrt((1 - beta)/(1 + beta)) when approaching (and the inverse when receding). The example records `doppler1` for an observer on the +x axis using v_los = u1.x; over the inspiral the ratio ranges from 0.873359 to 1.13915. The same function is `mps_formula::relativity::relativistic_doppler_longitudinal`.
ns-s3-p2 = The surface gravitational redshift, `gravitational_redshift(1.4 Msun, 12 km, G)`, is 0.23519: light from the surface is stretched by 23.5 percent. The engine's N-body world does not apply that redshift to a clock, so the column is a formula-side observable; the CSV's time axis is the coordinate time of the flat-space orbit.
ns-s4-title = 4. The complete program, four hosts
ns-s4-p1 = The program below starts the 100 Hz orbit, advances 400 steps of 1e-5 s (4 ms, a fifth of the 0.02 s orbit), prints the separation and relative speed after each 100 steps, and recomputes the pulsar diagnostics and the surface redshift inline — none of the formula entries has a C or JNI wrapper in this tree.
ns-s4-p2 = Expected orbit lines: sep 155.571 km and v_rel about 48,873.9 km/s at each print (the velocity's last digits drift as Verlet's small radial oscillation grows). Expected diagnostics: P 33 ms -> age 1.245e3 yr, L 4.614e31 W, B 2.180e8 T; P 2 ms -> 3.169e8 yr, 4.935e28 W, 2.619e4 T; surface redshift 0.23519.
ns-s4-p3 = The world is created with orbit integration 1 = Verlet, not 2 = Yoshida4. On a pair of moving n-body sources Yoshida4 holds the other source at its start-of-step pose and drifts (the black-hole chapter section 7 gives the measurement); Verlet keeps the circular separation.
ns-s4-note = Build links: C and the JNI host link the mps-jni cdylib (`-l:libmps.so`, or mps.dll on Windows); the FFM host opens the same cdylib and checks `abi_supports_ffm`. The JNI methods used are `cosmosWorldCreate`, `cosmosSatelliteBuilder`, `cosmosWorldInsertBodyAsGravitySource`, `cosmosWorldStep`, `cosmosBodyTranslationOut`, `cosmosBodyLinvelOut` and `cosmosWorldDestroy`.
bl-s7-title = 7. The experiment binaries
bl-s7-p1 = The chapter above places calls by hand; two binaries under `crates/mps-test/examples` run the balloon experiment end to end and need no host language. `balloon_collision_dump` drops a brittle balloon onto a floor and dumps its particles and edges to `target/merge/balloon_frames.csv` (lines `P,frame,body,index,x,y,z` and `E,frame,body,a,b`), and `balloon_sweep` runs a parameter sweep and prints tear/speed/edges columns. Both use `mps_core` directly under the `core` feature.
bl-s7-p2 = Run them from the workspace root: `cargo run --release -p mps-test --example balloon_collision_dump` (override the output path with `BALLOON_CSV`) and `cargo run --release -p mps-test --example balloon_sweep`. The first writes its CSV and the second prints its sweep table; neither needs another tool.
bl-s7-p3 = These four experiments (balloon, balloon sweep, solid ball, solid split) are the same ones the old fast-interaction branch shipped; the port changed `chunks_exact` to `as_chunks` and trimmed dead locals.
tr-s7-title = 7. The solid experiments
tr-s7-p1 = Two more binaries under `crates/mps-test/examples` follow the volumetric solid path: `solid_ball_dump` drops two solid tetrahedral spheres and writes `target/merge/solid_ball_frames.csv` (`P,frame,body,index,x,y,z` and `T,frame,body,a,b,c`), while `solid_split_dump` discovers the fragments the official tear path spawns and groups them by parent side, additionally writing `B,frame,body,parent` rows to `target/merge/solid_split_frames.csv`. Both use only `mps_core` and the `core` feature.
tr-s7-p2 = Run the examples with `cargo run --release -p mps-test --example solid_split_dump` and so on; each writes the CSV described in the previous paragraph, with one row per particle or tetrahedron per frame.
tr-s7-p3 = The official split example reads back the fragment rigid bodies the tear callback creates, so the picture shows the engine's actual output rather than a re-simulated copy; this is the practical counterpart of the fragment mirror described above.
# --- three-body tutorial ---
nav-tutorial-three-body = Three-body figure-eight
tb-tag = // tutorial · three-body figure-eight
tb-title = A three-body figure-eight: equal masses, one periodic orbit, and an integrator that keeps its shape
tb-desc = Three equal solar-mass bodies follow the Chenciner-Montgomery figure-eight in a cosmos world; the example `three_body_dump` runs it for three periods alongside a twin shifted by 1e-6 length units and writes both trajectories to CSV.
tb-intro = This chapter is the third space experiment: after the circular binary and its inspiral, the same N-body mutual attraction is used for a genuinely three-body configuration. The figure-eight is a known periodic solution of equal masses; the example measures how well the engine holds it over three periods and how a tiny initial shift propagates. The scale is chosen so the engine's 10 s maximum step still resolves the orbit.
tb-intro-note = Everything is Newtonian point-mass gravity with a velocity-Verlet step. The orbit is a periodic test case, not a claim about real stellar systems; the 0.01 AU length unit and 5 s step are a numerical setup. The example runs the twin worlds side by side and writes both trajectories to a CSV.
tb-s1-title = 1. The initial conditions and the units
tb-s1-p1 = In units G = m = 1 the eight-shaped solution is x = (±0.97000436, ∓0.24308753), (0, 0) and v = (∓0.466203685, ∓0.43236573), (0.93240737, 0.86473146). With one mass unit of 1 M_sun and a length unit of 0.01 AU, the time unit is sqrt(L^3 / (G M_sun)) = 5022.57 s (1.395 h), the velocity unit is 297.851 km/s and the period is 6.32591398 time units = 8.8256 h.
tb-s1-p2 = The example builds three n-body gravity sources with those initial positions and velocities and steps them with `OrbitIntegration::Verlet` at dt = 5 s. At that step 6,354 steps cover one period and 19,064 steps cover the three periods written to the CSV. The length unit is 0.01 AU rather than 1 AU so that dt = 5 s is a small fraction of a period while staying below the engine's 10 s step ceiling.
tb-s2-title = 2. Energy, momentum, and the integrator
tb-s2-p1 = The normalized energy is E = sum(1/2 |v_i|^2) - sum(1/|r_i - r_j|) and the momentum is P = sum(v_i), with both measured in the units above. The initial energy is -1.287141991766. After three periods the nominal run has |ΔE| about 1.54e-12 and |P| about 3.76e-14; the shifted twin does as well. The example prints those numbers after the run.
tb-s2-p2 = The step path matters for this engine: with three moving n-body sources Yoshida4 holds the other sources at their start-of-step poses, and a three-body run drifts faster than Verlet at the same dt. The binary chapters (the black-hole chapter section 7 and the neutron-star chapter) explain the same limitation; the example and the four-host program use orbit integration 1 = Verlet.
tb-s3-title = 3. A 1e-6 shift after three periods
tb-s3-p1 = The twin world starts with the first body's x shifted by 1e-6 length units (1.496 km), everything else identical. Its initial energy differs by 1.212e-6 in the normalized units. After three periods the maximum position difference between the two runs is 3.681e-5 length units, or 55.07 km, while both energies stay within about 1.5e-12 of their starting values. The figure-eight therefore stays a clean periodic orbit at this scale; the experiment measures the growth of a small perturbation, not a chaotic destruction of the orbit.
tb-s3-p2 = `cargo run --release -p mps-test --example three_body_dump` writes target/merge/three_body_frames.csv with the nominal and shifted coordinates in km (header `t_s,x1_km,y1_km,x2_km,y2_km,x3_km,y3_km,p1x_km,...,p3y_km`; `TB_CSV` overrides the path).
tb-s4-title = 4. The complete program, four hosts
tb-s4-p1 = The four host programs below start the same figure-eight, step 900 times at 5 s (4500 s, 14 percent of a period) with Verlet, and print the normalized energy and the first body's position every 300 steps. Only the cosmos C ABI is used; the energy helper recomputes the same sum from the positions and velocities it reads back.
tb-s4-p2 = Expected lines at steps 300, 600 and 900: E = -1.287142354428, -1.287142693000, -1.287142092653; body 1 = (1,588,737.1 km, -159,712.7 km), (1,614,553.3 km, 49,028.8 km), (1,540,401.5 km, 257,199.0 km). The initial energy is -1.287141991766. Values agree to the printed digits between hosts; Verlet energy error oscillates, it does not vanish at every step.
tb-s4-p3 = The world uses dt = 5 s, 8 solver iterations, 0 ccd substeps, orbit integration 1 = Verlet, 1 verlet substep and softening 0.0. The example run's three-period numbers live in section 3; this four-host program is the short, copyable version. Build links and JNI names are the same as in the neutron-star chapter: `cosmosWorldCreate`, `cosmosSatelliteBuilder`, `cosmosWorldInsertBodyAsGravitySource`, `cosmosWorldStep`, `cosmosBodyTranslationOut`, `cosmosBodyLinvelOut`, `cosmosWorldDestroy`, plus `abi_supports_ffm` for the FFM host.
tb-s4-note = Like the binary examples, this is Newtonian gravity plus a symplectic step. A smaller dt reduces the energy oscillation (the example already uses 5 s; a 1 s step is four times smaller and roughly 16 times smaller in the energy error). The figure-eight is a good test for integrator symmetry and conservation; it is not a collision or merger case.
# --- performance and high-rise tutorials ---
nav-group-tutorials-performance = Performance practice
nav-tutorial-performance = Performance and scale
nav-tutorial-highrise = High-rise fall
pf-tag = // tutorial · performance practice
pf-title = Performance in practice: from 10,000 falling bodies to the Vulkan fluid path
pf-desc = Benchmark the rigid-body free-fall example at 10,000 bodies, scan the thread count, cross the million-body line and measure the f64 Vulkan fluid stage through the loadable GPU stack.
pf-intro = This chapter turns the benchmark runs into a reproducible practice. The examples are cargo run --release with explicit warm-up steps; the numbers below come from an Intel Core i7-8750H (6 cores, 12 threads), 16 GB of memory, Windows 10 and rustc 1.100.1. Expect different absolute numbers on another machine, but the same causes: memory traffic, contacts, the serial part of the frame and the f64 device path.
pf-intro-note = All times are wall-clock single-run measurements unless a range is given. The GPU contract v2 has no rigid stage, so the GPU environment rows for rigid bodies are CPU runs with the GPU library loaded; only the fluid rows use the device.
pf-s1-title = 1. The 10,000-body free-fall harness
pf-s1-p1 = free_fall_bench builds 10,000 dynamic 1 kg bodies on a 25 x 20 x 20 lattice at 3 m spacing, with gravity (0, -9.81, 0), no ground, no contacts and every body kept awake. The optional ball collider is a 0.5 m radius sphere on each body; the 3 m spacing makes sure they never touch. Run it with free_fall_bench [bodies] [measured_steps] [warmup_steps] [variant]; variant is none, colliders or both and the defaults are 10000 600 60 both. FF_NO_SCALING=1 skips the 1,000-body control.
pf-s1-p2 = Two runs of 600 measured steps at dt = 1/60 s (60 warm-up steps, 11 s simulated): without colliders 15.93 and 16.64 ms per step (1.59-1.66 us per body-step); with the ball collider 23.31 and 29.48 ms (2.33-2.95 us). Creating the 10,000 bodies takes 17-27 ms. The 1,000-body control runs at 1.04-1.25 ms without colliders and 1.61-1.71 ms with colliders. After 11 s body 0 reads vy = -107.91 m/s and dy = -593.73 m in both cases, which is the same gravity integration the other runs use.
pf-s1-note = At 10,000 bodies the no-collider run is close to real time: 600 steps of 10 s finish in 9.6-10.0 s, while the ball collider case takes 14-18 s. The 10,000-body no-collider cost is about 1.6 us per body-step; the collider pipeline adds roughly half as much again even with no contacts.
pf-s2-title = 2. Threads: where the parallel work is
pf-s2-p1 = world_step runs on rapier's parallel feature and the shared rayon pool. The pool size is set at process start by RAYON_NUM_THREADS or MPS_CORE_THREADS; before the first parallel operation you can also call set_thread_count(n) from mps_core::rapier::parallel (the C names are parallel_set_thread_count and parallel_thread_count). Per-body force work only switches to the pool above PAR_MIN_ITEMS = 128 bodies, so small scenes stay serial.
pf-s2-p2 = The table compares one and twelve threads for workloads from 10,000 to 10 million bodies. Ranges are two runs, or one run where only a single value is shown. The no-contact free-fall cases have little parallel work; the collider and contact-heavy cases benefit more.
pf-s2-t1-h1 = workload
pf-s2-t1-h2 = 1 thread
pf-s2-t1-h3 = 12 threads
pf-s2-t1-h4 = observed
pf-s2-t1-r1c1 = 10,000 bodies, no colliders
pf-s2-t1-r1c2 = 9.9-14.1 ms
pf-s2-t1-r1c3 = 8.9-9.4 ms
pf-s2-t1-r1c4 = 1.1-1.5x, noisy
pf-s2-t1-r2c1 = 10,000 bodies, ball colliders
pf-s2-t1-r2c2 = 23.8-24.2 ms
pf-s2-t1-r2c3 = 15.8-16.2 ms
pf-s2-t1-r2c4 = about 1.5x
pf-s2-t1-r3c1 = 1,000,000 bodies, no colliders
pf-s2-t1-r3c2 = 1,139.66 ms
pf-s2-t1-r3c3 = 1,170.22 ms
pf-s2-t1-r3c4 = no gain in this run
pf-s2-t1-r4c1 = 1,000,000 bodies, ball colliders
pf-s2-t1-r4c2 = 1,384.51 ms
pf-s2-t1-r4c3 = 1,223.64 ms
pf-s2-t1-r4c4 = about 13%
pf-s2-t1-r5c1 = 10 x 1,000,000, no colliders
pf-s2-t1-r5c2 = 1,119.9 ms/world
pf-s2-t1-r5c3 = 1,015.4 ms/world
pf-s2-t1-r5c4 = about 10%
pf-s2-p3 = The first scan also measured 2, 4 and 6 threads: 14.24, 16.71 and 11.21 ms without colliders, and 36.35, 18.65 and 16.67 ms with the ball collider. Two cautions: the 10,000-body no-collider numbers move by 40% between identical runs on this Windows machine (for example 14.05 vs 9.94 ms at one thread), and the 2-thread collider figure is a clear outlier; a 1M no-collider run also got slower with 12 threads. Measure more than one run and report the median, not just the best mean.
pf-s3-title = 3. Million and ten million bodies: the memory wall
pf-s3-p1 = Above 10,000 bodies the example switches to a cubic lattice (side = ceil(cbrt(bodies))): 1,000,000 uses 100 x 100 x 100. With 5 measured steps and 2 warm-up steps, creation takes 1.20-1.80 s. No-collider step means are 1,139.66 ms (1 thread), 1,170.22 ms (12 threads) and 1,021.57 ms (GPU environment); 1.02-1.17 us per body-step. Peak working set is 1.61-1.62 GB. With a ball on every body the step mean is 1,223.64-1,384.51 ms (1.22-1.38 us per body-step).
pf-s3-p2 = A single-world 10,000,000 run was attempted with free_fall_bench 10000000 2 1 none. It reached 8.49 GB peak working set and was still in body creation after more than 15 minutes; free physical memory fell to 0.68 GB and the process had to be stopped. At roughly 1.6 KB per body, 10M needs about 16 GB, which is the whole machine. Linear scaling from 1M would put one 10M step at 10.2-11.7 s, but that is an estimate, not a measurement.
pf-s3-p3 = The workable ten-million test on this machine is ten sequential 1,000,000-body worlds in one configuration, two measured steps and one warm-up per world. Ten worlds create 11.61 / 11.48 / 11.35 s of body setup in total (1 thread / 12 threads / GPU environment); per-world step means are 1,119.9 / 1,015.4 / 1,010.5 ms, total measured step time 22.40 / 20.31 / 20.21 s for 20,000,000 body-steps (0.893 / 0.985 / 0.990 M body-steps/s). Use this for throughput only: it is not one 10M world.
pf-s4-title = 4. The GPU path: fluid in f64 Vulkan
pf-s4-p1 = The loadable GPU contract is version 2 and implements only the fluid pair stage and the soft strain limiter; there is no rigid stage, so rigid-body rows above never touch the device. Build the dispatcher and backend with cargo build --release -p mps-gpu -p mps-vulkan, then set MPS_GPU_LIB, MPS_GPU_BACKEND_LIB and MPS_GPU_BACKEND=vulkan. cargo test -p mps-test --lib gpu:: passes 50 tests (including device parity) on this machine; the device is an NVIDIA GeForce GTX 1060, Vulkan, f64, workgroup 64, driver 70.112.0. Without those variables the fluid falls back to the CPU with CPU-reason code 10.
pf-s4-t1-h1 = particles
pf-s4-t1-h2 = CPU ms/step
pf-s4-t1-h3 = GPU ms/step
pf-s4-t1-h4 = CPU/GPU
pf-s4-t1-r1c1 = 512
pf-s4-t1-r1c2 = 0.489
pf-s4-t1-r1c3 = 1.038
pf-s4-t1-r1c4 = 0.47x
pf-s4-t1-r2c1 = 1,728
pf-s4-t1-r2c2 = 1.239
pf-s4-t1-r2c3 = 1.923
pf-s4-t1-r2c4 = 0.64x
pf-s4-t1-r3c1 = 4,096
pf-s4-t1-r3c2 = 3.692
pf-s4-t1-r3c3 = 8.342
pf-s4-t1-r3c4 = 0.44x
pf-s4-t1-r4c1 = 32,768
pf-s4-t1-r4c2 = 32.669
pf-s4-t1-r4c3 = 62.313
pf-s4-t1-r4c4 = 0.52x
pf-s4-t1-r5c1 = 1,000,000
pf-s4-t1-r5c2 = 1,020.456
pf-s4-t1-r5c3 = 1,929.997
pf-s4-t1-r5c4 = 0.53x
pf-s4-p2 = The fluid example sets GPU mode OFF for the CPU run and AUTO with threshold 0 for the device run; both use the same cubic lattice, smoothing radius 0.5 m, gas constant 2000, rest density 1000, viscosity 0.05 and dt = 1/60 s. Every size printed max relative difference 0.000e0 against the CPU reference (tolerance 1e-12). On this f64 path the GTX 1060 is slower than the CPU at every tested size, including one million particles (1.02 vs 1.93 s per step); the device path is numerically useful, not a speedup here.
pf-s5-title = 5. A checklist before quoting a number
pf-s5-p1 = Use a release build, warm up before timing, measure only world_step with Instant (not creation, CSV writing or readback), disable any CSV dump for the timing pass, set the thread count before the first parallel call or via the environment, run each thread count in its own process, and repeat enough times to report median and P95 as well as the mean. Record the body count, collider variant, thread count, memory peak and machine.
pf-s5-p2 = What these numbers do not include: no single-world 10M step time, no rigid GPU path, and no multi-joint or soft-body work in the free-fall scenarios. The contact-heavy high-rise scene is a separate chapter; a pair of 1M worlds is not a substitute for one 10M world. Always read the backend report and error code instead of assuming which path ran.
hri-tag = // tutorial · high-rise fall
hri-title = 10,000 capsules around a 300 m tower: a contact-heavy rigid-body scene
hri-desc = highrise_fall_bench drops 10,000 human-shaped capsules from the four outside faces of a 300 m tower to a ground half-space, measures the thread scan and writes a trajectory CSV.
hri-intro = Free fall has no contacts; this scene does. The tower is a fixed 20 x 20 x 300 m cuboid, the ground is a half-space at y = 0, and each of the 10,000 bodies is a 1.75 m capsule of 70 kg on one of 100 floors around the four walls. With collisions and the contact solver active, the step cost and the thread scaling look very different from the no-contact benchmark.
hri-intro-note = This is a synthetic rigid-body scene: one capsule per body, not a multi-joint ragdoll. It uses no GPU path (contract v2 has no rigid stage) and no destruction. Numbers are from a single 540-step run on the Intel i7-8750H with 6 cores / 12 threads.
hri-s1-title = 1. The scene, built by hand
hri-s1-p1 = The tower has 100 floors at 3 m, four sides with 25 bodies each, so 100 x 4 x 25 = 10,000 bodies. A capsule is 0.65 m half-segment plus 0.225 m radius (1.75 m tall and 0.45 m wide); its nearest surface sits 0.125 m outside the wall and its centre is at 2.0 m + 3.0 m x floor above the ground. Each body starts with a 3 m/s outward horizontal velocity and no angular velocity. The ground has friction 0.6, the tower 0.7, the capsules 0.45 with restitution 0.05. All bodies have can_sleep = false.
hri-s1-p2 = The simulation runs 540 steps of 1/60 s = 9.0 s. The top floor starts at 299 m and would reach the ground in about 7.8 s, so the last second contains ground contacts and pile interactions. The world has no damping and no external forces beyond gravity.
hri-s1-p3 = Two details matter if you change the geometry: keep the along-wall spacing above one capsule diameter (0.45 m) and keep the wall offset positive, or the first contact will be with the tower instead of the ground. The building collider is a plain cuboid, so it can be replaced by a hollow or detailed shape without touching the body loop.
hri-s2-title = 2. The thread scan
hri-s2-p1 = Run the example with a release build and vary RAYON_NUM_THREADS. HF_NO_CSV=1 removes the CSV writer from the timing loop; the step timer wraps only world_step. Each thread count ran in its own process with 540 steps.
hri-s2-p2 = Mean step time falls from 102.0 ms at one thread to 39.9 ms at twelve; total time for 9 s of simulation falls from 55.1 s to 21.5 s. Median and P95 improve more than the mean (median 82.7 -> 30.4 ms, P95 211.4 -> 76.5 ms), because the single-step maximum stays around 500 ms in every configuration.
hri-s2-t1-h1 = threads
hri-s2-t1-h2 = mean step
hri-s2-t1-h3 = total, 540 steps
hri-s2-t1-h4 = speedup (mean)
hri-s2-t1-r1c1 = 1
hri-s2-t1-r1c2 = 102.046 ms
hri-s2-t1-r1c3 = 55.105 s
hri-s2-t1-r1c4 = 1.00x
hri-s2-t1-r2c1 = 2
hri-s2-t1-r2c2 = 65.210 ms
hri-s2-t1-r2c3 = 35.214 s
hri-s2-t1-r2c4 = 1.56x
hri-s2-t1-r3c1 = 4
hri-s2-t1-r3c2 = 48.343 ms
hri-s2-t1-r3c3 = 26.105 s
hri-s2-t1-r3c4 = 2.11x
hri-s2-t1-r4c1 = 6
hri-s2-t1-r4c2 = 43.611 ms
hri-s2-t1-r4c3 = 23.550 s
hri-s2-t1-r4c4 = 2.34x
hri-s2-t1-r5c1 = 12
hri-s2-t1-r5c2 = 39.890 ms
hri-s2-t1-r5c3 = 21.541 s
hri-s2-t1-r5c4 = 2.56x
hri-s2-p3 = The speedup saturates: six threads already reach 2.34x and twelve add only about 9%. The step overlap is still limited by serial contact setup and bookkeeping. All thread counts end in the same state: y in [0.203, 3.344] m, 8,346 bodies below 1.5 m and no negative y; the minimum 0.203 m is a capsule lying on the ground.
hri-s3-title = 3. CSV and what to look at
hri-s3-p1 = Every 6 steps the example writes one row per body with t_s, body, side, x_m, y_m, z_m. For 540 steps that is 91 frames and 910,000 data rows (about 31.6 MB) in target/merge/highrise_frames.csv. Set HF_NO_CSV=1 to skip it and HF_CSV to move it.
hri-s3-p2 = The side column is 0 west, 1 east, 2 north and 3 south. The rows are plain CSV, so any external tool can plot the motion; the example itself prints only timing and the final y range and ships no renderer.
hri-s4-title = 4. Variations and limits
hri-s4-p1 = Useful next experiments: change tower height or floor count (keep the body count product at 10,000 if you want the same comparison), make capsules lighter or change friction/restitution, enable CCD for the top-floor bodies, or use compound colliders for more human-like shapes. The ground half-space and fixed tower make the scene deterministic enough to compare thread counts, but the rigid capsule is still a single convex shape.
hri-s4-note = Remember the memory rule from the free-fall chapter: 10,000 capsules need only tens of MB, but 1,000,000 bodies need about 1.6 GB and 10,000,000 need about 16 GB. If you scale hours or floors up, watch the working set before you measure.

# --- classic experiment tutorials ---
nav-group-tutorials-classic = Classic experiments
nav-group-tutorials-modern = Modern physics and frontiers
nav-group-tutorials-frontier = Frontier platforms and extreme physics
nav-group-tutorials-applied = Applied and foundation experiments
nav-group-tutorials-supplement = Advanced-lab supplements
nav-tutorial-kinematics = Kinematics and dynamics
nav-tutorial-gravitation = Gravitation and celestial mechanics
nav-tutorial-oscillation = Oscillation and waves
nav-tutorial-rotation = Rigid-body rotation
nav-tutorial-collision = Collisions and momentum
nav-tutorial-hydrodynamics = Fluid mechanics
nav-tutorial-materials = Friction and materials
nav-tutorial-advanced-rotation = Advanced rotation
nav-tutorial-fluid-laboratory = Fluid laboratory
nav-tutorial-advanced-materials = Advanced materials
nav-tutorial-vibration-wave = Vibration and waves
nav-tutorial-engineering-mechanics = Engineering mechanics
nav-tutorial-everyday-mechanics = Everyday mechanics
nav-tutorial-modern-physics = Modern physics
nav-tutorial-magnetic-resonance = Magnetic resonance
nav-tutorial-condensed-matter = Condensed matter
nav-tutorial-nuclear-particle = Nuclear and particle
nav-tutorial-optics-frontier = Optics frontier
nav-tutorial-extreme-conditions = Extreme conditions
nav-tutorial-quantum-information = Quantum information
nav-tutorial-modern-optics = Modern optics
nav-tutorial-frontier-facilities = Frontier facilities
nav-tutorial-general-applied-physics = General and applied
nav-tutorial-quantum-foundations = Quantum foundations
nav-tutorial-large-facilities-experiments = Large-facility physics
nav-tutorial-single-photon-magneto-optics = Single photons and magneto-optics
nav-tutorial-noise-lockin-quantum-control = Noise and quantum control
nav-tutorial-condensed-ultrasound-laser = Condensed matter and lasers
nav-tutorial-forum-tabletop = Forum tabletop experiments
nav-tutorial-forum-measurement = Forum measurement practice
nav-tutorial-cross-forum-practicals = Cross-forum electronics/chemistry/astronomy
nav-tutorial-cross-forum-physics = Cross-forum physics measurements

kin-tag = / Classic experiments · Mechanics
kin-title = Kinematics and dynamics: Galileo's incline, the Atwood machine and the air track
kin-desc = Three textbook experiments on the MPS rigid-body world: uniformly accelerated motion on an incline, the mass difference over a pulley, and momentum conservation on a low-friction track. Each section gives the closed-form expectation, the engine reading and the code.
kin-s1-title = 1 · Galileo's incline
kin-s1-p1 = Release a frictionless 0.25 m ball on a ramp tilted by theta and read the distance along the slope at one, two and three seconds. The engine uses a fixed, rotated cuboid ramp and a dynamic ball; zero friction makes it slide rather than roll, so the acceleration is g sin(theta), not the 5/7 g sin(theta) of a rolling sphere.
kin-s1-p2 = At theta = 10 degrees and g = 9.81 m/s^2 the acceleration is 1.7034 m/s^2 and the distances are 0.852, 3.407 and 7.666 m: the 1:4:9 ratio. The example measures 0.852, 3.407 and 7.666 m with dt = 1/1000 s; the residual is millimetre-sized and comes from the numerical step, not from the geometry. With zero damping the ball keeps its speed after the ramp ends, which is the inertia half of the experiment.
kin-s2-title = 2 · The Atwood machine
kin-s2-p1 = Two masses m1 and m2 joined by a light rope over an ideal pulley accelerate at a = g (m1 - m2) / (m1 + m2). MPS has no massless-pulley constraint, so this experiment reduces the system to the total mass M = m1 + m2 driven by the net force (m1 - m2) g; that reduced equation is what the rigid-body world integrates. With m1 = 0.6 kg and m2 = 0.4 kg, M is 1 kg, the drive is 1.962 N and a = 1.962 m/s^2.
kin-s2-p2 = Measured: the body has mass 1.000 kg, reaches a = 1.9620 m/s^2 after one second and has moved 0.9812 m. The loop re-adds the force on every step because mps-core clears linear forces at the end of each step; torques persist until they are explicitly reset. This is an engine contract, not an optimisation.
kin-s3-title = 3 · The air track
kin-s3-p1 = The air track makes friction negligible, so it isolates inertia and momentum. Two 1 kg gliders, the left one moving at 1 m/s and the right one at rest, collide with restitution 1.
kin-s3-p2 = With 16 solver iterations and dt = 1/2000 s the engine returns v1 = 0.012 and v2 = 0.988 m/s; total momentum is 1.000 kg m/s. The 1.2% residual is the contact solver's velocity exchange; momentum is still conserved. Smaller steps or more iterations reduce the residual.
kin-s4-title = 4 · The complete program
kin-s4-p1 = The complete C program is below; the JNI version uses the generated MPSNative class and the Rust version calls mps_core directly. One run prints all three readings in order. The same scene is the runnable crates/mps-test/examples/classic_lab_dump.rs.
kin-s4-p2 = Run it with cargo run --release -p mps-test --example classic_lab_dump --features core. The binary also contains the pendulum, rotation, collision, friction, Young, Cavendish and formula checks used by the following chapters.
kin-s5-title = 5 · Limits of the model
kin-s5-p1 = What the engine does not model here: the Atwood pulley and rope are a reduced net force, not a chain over a wheel; the air track has no air film; the ramp is an ideal fixed solid. A rolling ball is a different experiment: a sphere that sticks to the ramp has a = (5/7) g sin(theta) because rotational inertia absorbs part of the drop. Use a cuboid or zero friction when you want the pure sliding law.

grav-tag = / Classic experiments · Gravitation
grav-title = Gravitation and celestial mechanics: Cavendish's torsion balance and Kepler's laws
grav-desc = A torsion balance that recovers G from a measured twist, and the observational reduction of planetary orbits: equal T^2/a^3, six osculating elements, and the cosmos world that evolves them.
grav-s1-title = 1 · Cavendish: weighing the Earth
grav-s1-p1 = The torsion balance measures the tiny torque 2 G M m L / d^2 on a bar with two small masses at arm length L. At equilibrium the twist is theta = tau / kappa, so G = kappa theta d^2 / (2 M m L). The engine models the bar as a rigid body on a revolute joint; the joint's force-based position motor with stiffness kappa is the torsion fibre. The attraction is applied as the torque the geometry predicts, and the run reads the settled twist back: the inverse step Cavendish took when he measured theta and kappa rather than G.
grav-s1-p2 = With M = 158 kg, m = 0.73 kg, d = 0.23 m, L = 0.1 m, kappa = 1e-5 N m/rad and damping 2e-5, the balance settles to theta = 2.91045e-3 rad and returns G = 6.67430e-11 against the input 6.67430e-11. A 0.2 x 0.005 x 0.005 m bar at 1000 kg/m^3 has Iy = 1.6677e-5 kg m^2 and takes about 30 s to settle. world_set_newton_gravity_law is available for pairwise self-gravity, but the lab-scale torque is applied directly because the attraction geometry is the controlled quantity.
grav-s2-title = 2 · Kepler's laws from orbit data
grav-s2-p1 = Kepler's third law is T^2 = 4 pi^2 a^3 / (GM), or T^2/a^3 = 4 pi^2 / GM. For Earth's GM, a = 7.0e6, 1.0e7 and 3.0e7 m give T = 5828.5, 16485.5 and 46628.1 s; all three quotients are 9.904258e-14 s^2/m^3. The formula layer exposes this as space_kepler_period in C, spaceKeplerPeriod in JNI and kepler_period in Rust.
grav-s2-p2 = The first and second laws are the reduction of a state vector: keplerian_elements returns the semi-major axis, eccentricity, inclination, RAAN, argument of periapsis and true anomaly, and the specific angular momentum r x v is constant along a two-body orbit. The snippet below reduces a 7000 km circular state vector; the engine side of the same orbit is the cosmos central-body world covered by the satellite and three-body chapters.
grav-s3-title = 3 · The complete program
grav-s3-p1 = The C, JNI and Rust programs below run the torsion balance and then three Kepler periods. The run prints theta and the recovered G, followed by one line per semi-major axis.
grav-s3-p2 = The Cavendish scene runs for 30 s because the fibre is deliberately soft. The motor is installed through the runtime entry, which is force-based; a motor set only through the builder defaults to an acceleration-based model.
grav-s4-title = 4 · What is and is not modelled
grav-s4-p1 = The engine does not integrate the torsion balance's electrostatic or thermal drifts, nor the finite size of the source masses; the bar is one rigid body and the attraction is one torque. For a simulated two-body attraction at lab scale, use the Newton gravity law with a larger G or larger masses. For the planets, use the cosmos central-body world; this page is the reduction that turns its state vectors into the three observed laws.

osc-tag = / Classic experiments · Oscillation
osc-title = Oscillation and waves: the pendulum, coupled pendula and Melde's string
osc-desc = Measure the pendulum period against 2 pi sqrt(L/g), watch energy move between two coupled bobs, and reduce a driven string to its standing-wave frequencies.
osc-s1-title = 1 · The simple pendulum
osc-s1-p1 = A 1 m, 1 kg bob on a rope joint is released at 5 degrees. The rope joint constrains the distance between the pivot and the bob without adding a bending constraint, which is the simple pendulum model. Two consecutive zero crossings of x are half a period apart; the engine measures T = 2.0080 s against the small-angle 2.0061 s (0.09% high).
osc-s1-p2 = The rope joint is a max-distance constraint: it can go slack but cannot stretch. The period does not depend on the bob's mass, so the density only sets the readout scale; the 5 degree release keeps the amplitude correction (about 0.05%) below the solver difference.
osc-s2-title = 2 · Coupled pendula and resonance
osc-s2-p1 = Two identical 1 m, 1 kg pendula hang from pivots 0.5 m apart and are joined by a 1 N/m spring at its rest length. The normal modes are omega0 = sqrt(g/L) and omegad = sqrt(g/L + 2k/m); the beat period 2 pi / (omegad - omega0) is 20.64 s. The engine transfers the 5 degree release from the left bob to the right: at t = 10 s the right amplitude is 0.0858 m against 0.0872 m initially, while the left is at 0.0009 m.
osc-s2-p2 = Both bobs lock rotation so the coupling spring's local X axis stays world-aligned; the spring joint itself is force-based, so the 1 N/m stiffness is in newtons per metre. Without the rotation lock the spring axis rotates with the bob and the measured beat period drifts. The sample prints at 2.5, 5, 7.5, 10 and 12 s show the exchange.
osc-s3-title = 3 · Melde's string
osc-s3-p1 = For a string of tension T and linear density mu, the wave speed is v = sqrt(T/mu) and the standing modes are f_n = n v / (2L). With T = 10 N, mu = 0.02 kg/m and L = 1.2 m: v = 22.36 m/s, f1 = 9.317 Hz and lambda1 = 2.40 m.
osc-s3-p2 = MPS's string is the XPBD particle chain created by soft_rope_create; the ABI publishes strain ((current - rest) / rest), not a tension in newtons. A tensioned run therefore pins one end, loads or drives the other and reads the strain back; the rope chapter covers the read-back in detail. The snippet shows the rope descriptor and the stress read.
osc-s4-title = 4 · The complete program
osc-s4-p1 = The program below runs the simple and the coupled pendulum and prints the Melde resonance numbers. The pendulum crossings are unwrapped against the step time; the coupled samples print at the beat times.
osc-s4-p2 = The run is deterministic for a fixed dt. The pendulum's 0.09% difference and the coupled amplitudes come from the semi-implicit Euler integration, not from a fit.
osc-s5-title = 5 · Limits
osc-s5-p1 = The rope joint is a distance constraint, not a fibre with mass; the spring joint has no torsional term; Melde's string is a different model (an XPBD particle chain) and the strain read-back is the only tension proxy. The small-angle period is the leading term; a large-angle pendulum should be compared with an elliptic-integral period, not this formula.

rot-tag = / Classic experiments · Rotation
rot-title = Rigid-body rotation: moment of inertia and gyroscope precession
rot-desc = Turn a known torque into a measured angular acceleration to recover I, then spin an offset disc and compare its precession with mgd/(Ix w).
rot-s1-title = 1 · Measuring the moment of inertia
rot-s1-p1 = A 1 kg block of dimensions 0.1 x 0.2 x 0.04 m receives a 0.01 N m torque about its vertical axis. For a cuboid Iy = m (a^2 + c^2)/12 = 9.666667e-4 kg m^2, so alpha = tau / I = 10.3448 rad/s^2. After one second the measured angular velocity is 10.3448 rad/s and I = tau / omega = 9.666667e-4 kg m^2 exactly.
rot-s1-p2 = The block has no gravity and no damping. In mps-core a torque added with rigid_body_add_torque persists across steps, while a linear force is cleared at the end of every step; adding the torque once is correct. A damping term would turn the linear ramp into an exponential approach and break the I = tau / omega read.
rot-s2-title = 2 · Gyroscope precession
rot-s2-p1 = A symmetric disc has Ix = 0.0025 kg m^2 about its symmetry axis, mass 0.5 kg and its COM 0.2 m from a spherical support. Gravity supplies tau = m g d = 0.981 N m; the steady precession rate is Omega = m g d / (Ix omega_s) = 1.962 rad/s at omega_s = 200 rad/s.
rot-s2-p2 = Measured over 1.0-1.5 s, the azimuth of the spin axis advances at 1.9496 rad/s (0.6% low) while the tilt runs from -0.046 to -0.089 rad; the nutation is a small transient. Read the azimuth of the local X axis from the rotation quaternion, not the y component of the angular velocity: the latter oscillates with the spin even in steady precession.
rot-s2-p3 = A collider-less dynamic body takes its additional mass properties on the first step; the code runs one zero-spin world_step and only then calls rigid_body_set_angvel. Setting the spin in the builder would let the first, massless step dissipate it.
rot-s3-title = 3 · The complete program
rot-s3-p1 = The programs below run the inertia block and the gyroscope. The gyroscope takes 1.5 s at dt = 1e-5 s; the spin is set after the first step.
rot-s3-p2 = The run is headless and deterministic. The 0.6% precession offset at this step size is the integration transient and residual nutation; the closed form is the target.
rot-s4-title = 4 · Limits
rot-s4-p1 = The disc's inertia is passed as additional mass properties, not derived from a mesh; the spherical joint allows free rotation but only at its anchor. The inertia block uses a cuboid with a known analytic I; for compounds or soft bodies, assemble the inertia from the parts and read it back in a gravity-free, damping-free run.

coll-tag = / Classic experiments · Momentum
coll-title = Collisions and momentum: Newton's cradle and elastic/inelastic pairs
coll-desc = Five spheres show the one-out kick of an elastic chain, and two spheres give the momentum and energy bookkeeping for restitution 1 and 0.
coll-s1-title = 1 · Newton's cradle
coll-s1-p1 = Five 0.1 m spheres with a 2 mm gap between neighbours and a sixth sphere incoming at 1 m/s. Equal masses and restitution 1 make each pair exchange its velocity; after the wave the last sphere leaves at 1.000 m/s and the striker stops.
coll-s1-p2 = Exactly touching spheres are a simultaneous multi-contact that the sequential solver resolves as a distributed push: a run of the same code with the gap set to zero gives 0.017, 0.204, 0.308, 0.371 and 0.433 m/s. The 2 mm gap makes the contacts sequential and restores the textbook one-out result. This is a collision-setup detail, not a restitution setting. The run uses 16 solver iterations, dt = 1/2000 s and no gravity.
coll-s2-title = 2 · Elastic and inelastic pairs
coll-s2-p1 = Two 4.19 kg spheres meet at 1 m/s. With restitution 1 the velocities swap (0 and 1 m/s) and kinetic energy stays 2.094 J. With restitution 0 both leave at 0.5 m/s; momentum stays 4.189 kg m/s and kinetic energy halves to 1.047 J.
coll-s2-p2 = The engine reports both velocities through rigid_body_get_linvel_out and the mass through rigid_body_get_mass. The measured numbers are 0.000 / 1.000 and 0.500 / 0.500 m/s, with momentum 4.189 kg m/s in both runs.
coll-s3-title = 3 · The complete program
coll-s3-p1 = The C, JNI and Rust runs below share one sphere helper: a dynamic ball of radius 0.1 m and density 1000 is 4.18879 kg, with zero friction and gravity_scale zero. The cradle is created first, then the two restitution cases.
coll-s3-p2 = The momentum and energy prints use the per-body mass and velocity read-backs; no analytic velocity is substituted into the printout.
coll-s4-title = 4 · Limits
coll-s4-p1 = The contact solver is a sequential impulse solver, not an event-driven hard-sphere chain; exact simultaneous impacts are not its model. Friction is zero in every run here; real cradle spheres spin and lose a little energy through friction and sound. The inelastic pair keeps both bodies in contact after the impact, so the shared 0.5 m/s is a post-impact equilibrium, not a sticking constraint.

hydro-tag = / Classic experiments · Fluids
hydro-title = Fluid mechanics: the Torricelli barometer, the Venturi tube and the Reynolds transition
hydro-desc = Three closed-form experiments that anchor a fluid course: atmospheric pressure from a mercury column, the pressure drop through a constriction, and the laminar-to-turbulent transition.
hydro-s1-title = 1 · Torricelli's mercury barometer
hydro-s1-p1 = A mercury column balances the atmosphere: p = rho g h, so h = p / (rho g). With p = 101325 Pa, rho = 13546 kg/m^3 (mercury at 0 C) and g = 9.80665 m/s^2, h = 0.7628 m, or 762.8 mmHg.
hydro-s1-p2 = The 760 mmHg textbook value uses rho = 13595.1 kg/m^3 and the standard atmosphere; the 2.8 mm difference is the density choice, not a numerical error. The rigid-body world does not model a sealed mercury column; this is the hydrostatic formula, and the SPH path in the fluid chapter is the simulation route for a free surface.
hydro-s2-title = 2 · Bernoulli and the Venturi tube
hydro-s2-p1 = Continuity gives A1 v1 = A2 v2, and Bernoulli gives p1 + 1/2 rho v1^2 = p2 + 1/2 rho v2^2 at the same height. A 4:1 contraction from v1 = 2 m/s gives v2 = 8 m/s and p1 - p2 = 30000 Pa for water at 1000 kg/m^3.
hydro-s2-p2 = In Rust the pressure relation is mps_formula::fluid::bernoulli_pressure_checked; the C and JNI frames repeat the same algebra inline because those formula entries are not part of the C/JNI surface. The kinetic term is 1/2 rho v^2, not rho v^2; the Venturi drop scales as the square of the velocity.
hydro-s3-title = 3 · Reynolds' experiment
hydro-s3-p1 = Re = rho v D / mu. Water at 1000 kg/m^3, 1 m/s, in a 50 mm pipe, mu = 1e-3 Pa s gives Re = 50000, well above the 4000 turbulent threshold. The critical velocity for Re = 2300 is vc = Re_c mu / (rho D) = 0.0460 m/s.
hydro-s3-p2 = The formula layer's flow_regime returns 0 for laminar, 1 for transition and 2 for turbulent; the Rust run prints 2. The engine's air-drag law uses Re in its own force model, but the pipe experiment is a formula-layer measurement; the fluid chapter's SPH pipeline is the particle-level counterpart.
hydro-s4-title = 4 · The complete program
hydro-s4-p1 = The programs print the three numbers in order. Rust uses the formula functions; C and JNI repeat the closed forms because these three identities are not all exposed as C symbols.
hydro-s4-p2 = The units matter: mercury density is kg/m^3, pressure is Pa and g is m/s^2. Using 13.6 g/cm^3 or 760 mmHg as an input changes the last digits.
hydro-s5-title = 5 · Limits
hydro-s5-p1 = These are steady, incompressible, single-phase measurements at one point. They do not model viscosity profiles, entrance losses, the meniscus or the turbulence spectrum; the SPH fluid path can show the flow, but its calibration is a separate task.

mat-tag = / Classic experiments · Materials
mat-title = Friction and material mechanics: the friction incline and Young's modulus
mat-desc = A ramp distinguishes static from kinetic friction, and a wire under load recovers its elastic modulus from the extension.
mat-s1-title = 1 · Static and kinetic friction on an incline
mat-s1-p1 = A 1 kg block on a ramp with static coefficient 0.5 and kinetic coefficient 0.4. At 20 degrees tan(theta) = 0.364 < 0.5, so it holds; at 30 degrees tan(theta) = 0.577 > 0.5, so it slides with a = g (sin(theta) - 0.4 cos(theta)) = 1.507 m/s^2 and s(1 s) = 0.7534 m.
mat-s1-p2 = The engine's Coulomb law is a contact hook: it reads the tangential relative speed and sets the friction to the static coefficient below the 0.01 m/s threshold, and to the dynamic coefficient above it. Measured after 1 s: 20 degrees moves 0.0002 m (holds), 30 degrees moves 0.7385 m against 0.7534 m; the 2% shortfall is the static-to-kinetic transition and the solver. The law overrides the collider friction while enabled.
mat-s2-title = 2 · Young's modulus by extension
mat-s2-p1 = A wire of length L0 = 2 m, area A = 1e-6 m^2 and modulus E = 200 GPa has axial stiffness k = E A / L0 = 1e5 N/m. A 10 kg load gives mg = 98.1 N and an extension mg/k = 9.810e-4 m; E recovered from stress and strain is 2.000e11 Pa.
mat-s2-p2 = The engine model is a force-based spring joint at a rest length of 2 m and stiffness 1e5 N/m with 200 N s/m damping. Both bodies rotate -90 degrees about z so the spring's local X axis is the wire direction; the weight body locks rotation and carries 10 kg of additional mass. Measured extension after 1 s: 9.8099e-4 m. The spring joint's stiffness is in N/m only because its model is force-based (SpringJointBuilder::new sets that).
mat-s3-title = 3 · The complete program
mat-s3-p1 = The C, JNI and Rust runs below apply the Coulomb law to two slopes and then hang the wire. The two friction runs are separate worlds; each uses 8 solver iterations and dt = 1/1000 s. The Young run uses dt = 1/2000 s.
mat-s3-p2 = The material formula layer also offers hookes_law_uniaxial, stress_from_strain and shear_modulus; those are point calculations. The engine spring path is the spatial version, and its stiffness is the product E A / L0, not E itself.
mat-s4-title = 4 · Limits
mat-s4-p1 = The incline is an ideal rigid ramp; the Coulomb hook models a single friction coefficient at the contact, not asperities or stick-slip. The wire is a spring joint, so its mass is lumped at the weight and its strain is uniform; a distributed bar would need a soft body or a chain. The formula layer's constitutive laws are the right tools for stress, yield and fatigue beyond this elastic range.

arot-tag = / Classic experiments · Advanced rotation
arot-title = Advanced rotation: trifilar pendulum, gyroscope precession and nutation, the intermediate-axis theorem
arot-desc = A three-wire suspension measures I and checks the parallel-axis theorem; a spinning top relates precession to spin frequency and shows free nutation; a thrown box reveals the unstable intermediate axis.
arot-s1-title = 1 · The trifilar pendulum
arot-s1-p1 = The trifilar pendulum suspends a platform on three wires of length L at radius R. For small twists the restoring torque is kappa = m g R^2 / L, so the period T = 2 pi sqrt(I / kappa) gives I = m g R^2 T^2 / (4 pi^2 L). The engine models the suspension as a revolute joint whose force-based position motor has stiffness kappa; the platform is a 0.4 x 0.02 x 0.4 m, 1.6 kg plate with a 0.5 kg point mass at an offset d.
arot-s1-p2 = At d = 0.05 m the measured period is 1.9340 s and I = 4.391613e-2 kg m^2; at d = 0.15 m they are 2.1430 s and 5.392069e-2 kg m^2. The difference is 1.000456e-2 kg m^2 against the parallel-axis prediction m d^2 = 0.010000 kg m^2 (0.046% high). The total suspended mass is 2.1 kg; the added mass combines with the plate through the engine's additional mass properties, so the offset contribution is computed by the engine, not written into the plate's collider.
arot-s2-title = 2 · Gyroscope precession and nutation
arot-s2-p1 = For a symmetric top with its centre of mass at d from the support, gravity gives tau = m g d and the steady precession rate is Omega = m g d / (I_x omega_s), where I_x is the spin inertia. A 0.5 kg disc with d = 0.2 m and I_x = 2.5e-3 kg m^2 is spun at 200, 800 and 1600 rad/s; the measured precession rates are 1.9720, 0.4900 and 0.2454 rad/s against 1.9620, 0.4905 and 0.2453 rad/s.
arot-s2-p2 = Nutation is observed on a torque-free symmetric top: spin 200 rad/s about x with a 20 rad/s transverse component. The symmetry axis precesses about the constant angular momentum at L / I_transverse = 400.5 rad/s; the measured frequency is 400.7 rad/s and the maximum tilt is 0.1004 rad, against 2 atan(0.025/0.5) = 0.0999 rad. Read the spin-axis azimuth from the rotation quaternion, not the y component of the angular velocity.
arot-s3-title = 3 · The intermediate-axis theorem
arot-s3-p1 = A rectangular box has three principal inertias; the intermediate one is unstable. A 0.3 x 0.2 x 0.1 m box spun at 5 rad/s about x, y or z with a 1e-3 rad/s perturbation on the other two axes is integrated for 10 s torque-free. For x and z the spin axis returns to its initial direction (final dot 1.0000); for y the axis flips (final dot -1.0000).
arot-s3-p2 = The code keeps the spin axis's direction from the rotation quaternion and compares it with the initial axis. The box's angular momentum is constant in every run; only the body's attitude changes. This is the same instability a thrown book shows when it is spun about its intermediate axis.
arot-s4-title = 4 · The complete program
arot-s4-p1 = The complete program below runs all three experiments in C, JNI and Rust. The trifilar, gyroscope and box each use their own world; the gyroscope loops over the three spin rates and a torque-free nutation run. The same scenes are in crates/mps-test/examples/classic_lab_advanced_dump.rs.
arot-s4-p2 = All runs are deterministic for a fixed dt. The trifilar's 0.046% parallel-axis offset and the gyroscopic precession residuals are integration residuals, not fitted parameters.
arot-s5-title = 5 · Limits
arot-s5-p1 = The trifilar suspension is a single torsional spring; the wires' finite mass, the platform's tilt and the small-angle approximation are not modelled. The gyroscope is a symmetric top with a spherical support; the free-nutation run omits gravity and the joint by construction. The box is a single rigid cuboid; no air drag, contact or deformation. The intermediate-axis theorem is about principal axes, so a non-principal spin would show a different motion.

flab-tag = / Classic experiments · Fluid laboratory
flab-title = Fluid laboratory: Pitot, Reynolds, head losses and jet momentum
flab-desc = Four measurements that turn the Bernoulli and Reynolds relations into numbers: stagnation pressure, transition velocity, pipe head loss and the reaction of a jet.
flab-s1-title = 1 · Bernoulli and the Pitot tube
flab-s1-p1 = A Pitot tube measures the stagnation pressure p0 = p + 1/2 rho v^2, so the dynamic pressure is q = 1/2 rho v^2. Air at 1.225 kg/m^3 and 30 m/s gives q = 551.25 Pa; water at 2 m/s gives q = 2000 Pa. A Venturi with a 4:1 contraction from 2 m/s gives v2 = 8 m/s and a 30000 Pa pressure drop in water.
flab-s1-p2 = Pitot and Venturi are the same Bernoulli relation: the Pitot directs the flow into a stagnation point, while the Venturi measures the static pressure difference at two areas. The C frame's fluid_bernoulli_pressure returns the static pressure from a total pressure; the Rust frame calls bernoulli_pressure_checked. The rigid-body world does not solve the flow; the formula layer and the SPH pipeline in the fluid chapter are the two routes.
flab-s2-title = 2 · Reynolds and the transition
flab-s2-p1 = Re = rho v D / mu. Water at 1000 kg/m^3, 1 m/s, 50 mm pipe, mu = 1e-3 Pa s gives Re = 50000, well above the 4000 turbulent threshold. The critical speed for Re = 2300 is vc = Re_c mu / (rho D) = 0.0460 m/s.
flab-s2-p2 = The formula layer's flow_regime returns 0, 1 and 2 for laminar, transition and turbulent; the program prints 2. The engine's air-drag law uses Re in its own force model, but the pipe experiment is a formula-layer result; the fluid chapter's SPH pipeline is the particle-level counterpart.
flab-s3-title = 3 · Major and minor head losses
flab-s3-p1 = Darcy-Weisbach gives h_f = f (L/D) v^2/(2g) and a fitting gives h_m = K v^2/(2g). For Re = 50000, relative roughness 1e-4, the Colebrook factor is f = 0.02125. At L = 10 m, D = 0.05 m, v = 1 m/s: h_f = 0.2166 m; with K_total = 5.4 (entrance 0.5, elbow 0.9, valve 4.0), h_m = 0.2752 m and the total pressure drop is 4825 Pa.
flab-s3-p2 = The C and JNI frames run the same 30-iteration Colebrook loop; the Rust frame calls darcy_friction_factor. The minor-loss coefficient K is a property of the fitting, not a universal constant; the 5.4 here is the sum of the three named fittings.
flab-s4-title = 4 · Jet momentum
flab-s4-p1 = For a free jet of area A and speed v, m_dot = rho A v. A flat plate that turns the jet 90 degrees feels F = rho A v^2; a 180-degree return vane feels twice that because the momentum change doubles. A 10 mm jet at 10 m/s in water gives m_dot = 0.7854 kg/s, F_flat = 7.854 N and F_180 = 15.708 N.
flab-s4-p2 = This is the control-volume momentum theorem: F = m_dot (v_in - v_out) plus the pressure term. For a free jet the pressure term is negligible; the engine's particle/fluid path can supply the jet, but the reaction force in this experiment is the formula-layer result.
flab-s5-title = 5 · The complete program
flab-s5-p1 = The program prints the Pitot, Venturi, pipe and jet readings in order. The C frame uses fluid_bernoulli_pressure; the JNI frame repeats the closed forms because those entries are not on the JNI surface. The same calculations are in crates/mps-test/examples/classic_lab_advanced_dump.rs.
flab-s5-p2 = The units are kg/m^3, m/s, Pa and metres. Relative roughness is dimensionless (eps/D); using the absolute roughness in metres changes the friction factor.
flab-s6-title = 6 · Limits
flab-s6-p1 = These are steady, incompressible, single-phase, one-point measurements. They do not model velocity profiles, entrance lengths, the meniscus or the turbulence spectrum; the SPH path can visualize a flow, but its calibration is a separate exercise.

amat-tag = / Classic experiments · Advanced materials
amat-title = Advanced materials: tension/compression, torsion and combined bending-torsion
amat-desc = Elastic stress-strain points for steel and cast iron, a torsional shaft measured through a joint spring, and the principal-stress state under combined bending and torsion.
amat-s1-title = 1 · Tension and compression
amat-s1-p1 = In the elastic range sigma = E epsilon. Mild steel with E = 200 GPa reaches its 250 MPa yield at epsilon = 1.25e-3 and its 400 MPa ultimate at a much larger plastic strain; cast iron is brittle: 150 MPa tension fractures at 8.82e-4, while 600 MPa compression reaches 3.53e-3. The 400 MPa and 600 MPa points are strength values, not elastic points; the formula layer's hookes_law_uniaxial returns only the elastic strain, so the plastic tail is not modelled here.
amat-s1-p2 = The engine side of the elastic range is the spring joint from the previous chapter: it recovers E from an extension. For the full curve, the material layer has yield checks (von_mises_yield_check, tresca_yield_check) and the fracture/fatigue formulas, but no elastoplastic stress-strain law; this page states that boundary instead of drawing a plastic curve the engine cannot compute.
amat-s2-title = 2 · The torsion test
amat-s2-p1 = For a solid circular shaft of diameter D and length L, the polar second moment is J = pi D^4/32, the shear modulus is G = E/(2(1+nu)), the twist is phi = T L/(G J) and the maximum shear stress is tau = T (D/2)/J. Steel at E = 200 GPa, nu = 0.3 gives G = 76.923 GPa; D = 0.02 m, L = 1 m, T = 100 N m gives J = 1.5708e-8 m^4, K = G J/L = 1208.3 N m/rad, phi = 0.08276 rad and tau = 63.7 MPa.
amat-s2-p2 = The engine model is a revolute joint whose force-based position motor has stiffness K; the shaft is an 8 kg block. A 100 N m torque gives the measured twist 0.08276 rad and (T/phi) L/J returns G = 7.6923e10 Pa. The motor's max_force must be above T: the code uses 1e6 N m; a 1 N m cap would let the shaft keep turning and never balance. The joint is a lumped spring; the real shaft's twist is distributed linearly along L, but the end twist for a uniform shaft is the same T L/(G J).
amat-s3-title = 3 · Combined bending and torsion
amat-s3-p1 = A shaft of diameter D under a bending moment M and torque T has sigma = M (D/2)/I with I = pi D^4/64, and tau = T (D/2)/J with J = 2 I. For D = 0.04 m, M = 200 N m and T = 100 N m: sigma = 31.83 MPa and tau = 7.958 MPa. The principal stresses are (sigma/2) +/- sqrt((sigma/2)^2 + tau^2) = 33.71 MPa and -1.879 MPa; the von Mises stress is sqrt(sigma^2 + 3 tau^2) = 34.69 MPa.
amat-s3-p2 = The C and JNI frames call material_mechanics_principal_stresses and material_mechanics_von_mises_stress; the Rust frame uses the matching mps_formula functions. The engine's rigid-body solver integrates the motion, not the cross-section stress; the shaft's stress state is the formula-layer calculation.
amat-s4-title = 4 · The complete program
amat-s4-p1 = The program prints the steel/cast-iron elastic points, the torsion constants and engine twist, and the combined principal/von Mises stresses. The torsion world uses dt = 1/2000 s and 6000 steps; the other quantities are point calculations. The same scenes are in crates/mps-test/examples/classic_lab_advanced_dump.rs.
amat-s4-p2 = The C and JNI frames call the material mechanics entries with out pointers; the Rust frame calls the functions directly. All values are in SI units before the MPa conversion at the print.
amat-s5-title = 5 · Limits
amat-s5-p1 = The elastic range is linear; yield, ultimate and fracture are compared as numbers, not simulated as material evolution. The torsion joint has one lumped stiffness and one inertia; it does not model shear stress distribution, warping or a hollow shaft (J would change). Combined bending-torsion uses the maximum outer-fibre stress; stress concentrations, residual stress and cyclic loading are outside this page.

vib-tag = / Classic experiments · Vibration, waves and acoustics
vib-title = Vibration, waves and acoustics: resonance, standing waves, Lissajous and Kater
vib-desc = A damped oscillator driven at varying frequency, string and ring standing waves, perpendicular oscillations combined into Lissajous figures, and a reversible pendulum that measures g.
vib-s1-title = 1 · Forced vibration and resonance
vib-s1-p1 = A 1 kg mass on a frictionless slide is driven by F0 sin(omega t), F0 = 0.1 N, with natural frequency 1 Hz and damping ratio zeta = 0.1. The steady amplitude is A = F0 / sqrt((k - m omega^2)^2 + (c omega)^2). The engine applies the force through a prismatic joint whose force-based motor is the spring and damper; the measured and theoretical amplitudes agree within 0.5% across the scan.
vib-s1-p2 = At f/f0 = 0.5, 1.0 and 2.0 the measured amplitudes are 0.003348, 0.012615 and 0.000838 m, against 0.003348, 0.012665 and 0.000837 m. The slightly lower value at 1.0 is the finite damping; the peak is near 0.99 f0. The damping ratio is measured separately in the engineering chapter (zeta = 0.1004).
vib-s2-title = 2 · String and ring standing waves
vib-s2-p1 = For a fixed-ended string, v = sqrt(T/mu), f_n = n v/(2L), lambda_n = 2L/n. The runnable example models 30 spring segments under 4 N tension and 0.1 kg/m density; it measures f1 = 2.6357, f2 = 5.2731 and f3 = 7.9164 Hz, giving v = 6.3258, 6.3278 and 6.3331 m/s against 6.3246 m/s.
vib-s2-p2 = A ring has periodic boundary conditions, so the wavelength must divide the circumference: lambda_n = L/n and f_n = n v/L. Since n = 1 is a rigid tilt, the first elastic mode is n = 2. A 32-mass ring under the same tension and density gives f2 = 12.5913 Hz and f3 = 18.7758 Hz, against 12.6498 and 18.9747 Hz; a radial guide force in the x-y plane holds the ring's radius without adding a linear z stiffness.
vib-s3-title = 3 · Lissajous figures
vib-s3-p1 = Two perpendicular oscillators at 2 and 3 Hz with a 90 degree phase difference trace a Lissajous figure. The formula x = A cos(omega_x t), y = A cos(omega_y t + phi) closes at the common period T = 1 s; at 2:3 with phi = pi/2 the pair returns to (A, 0) with closure 9.8e-5 in the engine run. At 2:4 the curve is a figure eight; at 2:2 with phi = pi/2 it is a circle of radius A.
vib-s3-p2 = The program below evaluates the analytical Lissajous check (closure, radius) and the string/ring formulas. The engine versions that integrate two prismatic oscillators and the 30-segment chain are in the runnable example, where the measured frequencies and closure are printed.
vib-s4-title = 4 · Kater's reversible pendulum
vib-s4-p1 = A uniform 1 m, 1 kg bar with a knife edge at h1 = 0.2 m and h2 = 0.416833 m has h1 h2 = I_cm/m = (l^2 + t^2)/12; the two periods are equal. Released from 2 degrees, the engine gives T1 = T2 = 1.5760 s. Kater's relation g = 4 pi^2 L/T^2 with L = h1 + h2 = 0.6168 m returns 9.8043 m/s^2, 0.06% below 9.81.
vib-s4-p2 = The equal-period condition is h1 h2 = I_cm/m, not merely two symmetric pivots: a symmetric pair has equal periods but its spacing is not the equivalent simple-pendulum length unless h^2 = I_cm/m. The 2 degree release keeps the small-angle correction below 0.02%.
vib-s5-title = 5 · The complete program
vib-s5-p1 = The program below runs the forced oscillator, the Kater pendulum and the formula checks in C, JNI and Rust. The engine chain/ring and two-oscillator Lissajous variants are in crates/mps-test/examples/classic_lab_third_dump.rs.
vib-s5-p2 = The string chain uses 30 spring segments with rest length 0.039 m; the ring uses 32 masses and a radial guide force with no z component. The forced oscillator's steady-state amplitude is the maximum |x| over the last 4 s of a 15 s run.
vib-s6-title = 6 · Limits
vib-s6-p1 = The forced oscillator is linear and single-mode; the spring joint is a lumped element, so the wire's mass and distributed modes are not present. The string chain's stiffness is high (4000 N/m) and resolves the longitudinal modes; the ring's guide force is a model support, not a real frame. Kater's bar is a uniform cuboid; the knife edges are ideal hinges with no friction. Lissajous plots amplitudes equal in both axes; unequal amplitudes or non-integer ratios need the general two-frequency form.

eng-tag = / Classic experiments · Engineering mechanics
eng-title = Engineering mechanics: bearing friction, ball mill and damping
eng-desc = A flywheel spins down under a speed-dependent bearing torque, a rotating ball mill's critical speed and detachment angle follow the point-mass balance, and a free decay gives the damping ratio.
eng-s1-title = 1 · Bearing friction torque
eng-s1-p1 = A 5 kg, 0.2 m radius flywheel on a vertical revolute joint starts at 20 rad/s. Bearing friction is modeled as tau = tau0 + b omega with tau0 = 0.5 N m and b = 0.02 N m s/rad. The engine applies the opposing torque each step, samples omega every 0.25 s, and fits I (omega_i - omega_{i+1}) / dt against the mean speed.
eng-s1-p2 = The fit returns tau0 = 0.4999 N m and b = 0.0200 N m s/rad. The flywheel inertia is I = 0.1 kg m^2; the stop time for this model is (I/b) ln(1 + b omega0/tau0) = 2.94 s.
eng-s2-title = 2 · Ball mill working process
eng-s2-p1 = In the standard point-mass ball-mill model a ball is held at radius r; at angle theta from the bottom the radial balance is N = m (r omega^2 + g cos theta). It leaves the wall when N = 0, giving cos(alpha) = r omega^2/g from the top, and for omega >= sqrt(g/r) it stays at the top. With r = 0.23 m the critical speed is 6.5309 rad/s (1.039 rev/s).
eng-s2-p2 = At omega = 3.0, 4.5, 6.0 and 6.5 rad/s the detachment angles from the top are 77.82, 61.66, 32.43 and 7.87 degrees. The chapter uses this ideal model; a 3D rolling ball with liner contact is a separate contact-calibration exercise, and the rolling ball does not follow the point-mass critical speed exactly.
eng-s3-title = 3 · Damping ratio from free decay
eng-s3-p1 = Release the 1 kg oscillator from 1 cm and fit its positive peaks. With k = 4 pi^2 N/m and c = 2 zeta omega_n = 1.257 N s/m, the measured peaks are 0.010000, 0.005305, 0.002814, 0.001493, 0.000792 and 0.000420 m. The logarithmic decrement over five periods gives zeta = 0.1004, against 0.1000.
eng-s3-p2 = The damping ratio is zeta = delta / sqrt(4 pi^2 + delta^2), delta = (1/n) ln(x0/xn). The same prismatic-joint motor that supplies stiffness supplies the damping; the engine's damping is viscous, not Coulomb.
eng-s4-title = 4 · The complete program
eng-s4-p1 = The program below runs the flywheel fit, the ball-mill angles and the free-decay fit in C, JNI and Rust. The ball-mill section is a formula-layer point-mass model; the other two are engine runs.
eng-s4-p2 = The bearing fit uses central differences at 0.25 s spacing; the damping peaks use velocity sign changes, so only positive maxima are collected.
eng-s5-title = 5 · Limits
eng-s5-p1 = The bearing model is linear in speed; dry friction with stiction, temperature-dependent viscosity and radial load are not included. The ball-mill model assumes no slip and a single point mass; the 3D contact path is intentionally outside this chapter's code. The damping oscillator is a lumped mass-spring-damper.

evr-tag = / Classic experiments · Everyday mechanics
evr-title = Everyday mechanics: Maxwell's wheel, centrifugal tube, momentum exchange, monkey and hunter
evr-desc = Four classroom demonstrations with a rigid-body core: energy into translation and rotation, the rotating-tube critical speed, a throw-and-catch momentum balance, and a falling target hit by a projectile.
evr-s1-title = 1 · Maxwell's wheel and rolling energy
evr-s1-p1 = Maxwell's wheel converts gravitational potential into translation and rotation. For a wheel with moment I and axle radius r, m g h = 1/2 m v^2 + 1/2 I omega^2 with v = r omega; the acceleration is g/(1 + I/(m r^2)). The engine scene below is a uniform wheel rolling down a 20 degree ramp: the rolling constraint v = R omega gives the same energy balance and tests it directly.
evr-s1-p2 = A 1 kg, 0.2 m radius wheel (I = 0.02 kg m^2) rolls 1.2 s: v = 2.7005 m/s, R omega = 2.7008 m/s, m g h = 5.4581 J, kinetic = 5.4699 J (0.22% high), slip 0.0003 m/s. For a Maxwell wheel with axle radius r, the same m g h relation gives a = g/(1 + I/(m r^2)); a small axle makes the acceleration small.
evr-s2-title = 2 · The centrifugal tube
evr-s2-p1 = A test tube at radius r = 0.3 m on a vertical rotating wheel: at the top the required inward acceleration is r omega^2. The tube's normal on the water is N/m = r omega^2 - g; it changes sign at omega_c = sqrt(g/r) = 5.7184 rad/s (0.910 rev/s).
evr-s2-p2 = At 4.5 and 5.5 rad/s N/m = -3.735 and -0.735 m/s^2: the water leaves the tube; at 6.5 and 7.5 rad/s it is +2.865 and +7.065 m/s^2: held. The equality r omega^2 = g at the critical speed is the verification.
evr-s3-title = 3 · Momentum exchange on carts
evr-s3-p1 = A 50 kg cart throws a 5 kg load at 4 m/s while recoiling at v_A = -m v/M_A = -0.4 m/s. A 60 kg cart at rest catches it; momentum conservation gives v_B = m v/(M_B + m) = 0.3077 m/s.
evr-s3-p2 = The engine keeps the two carts on frictionless x rails; the load catches the second cart with zero restitution. After the catch the measured v_A = -0.400, v_B = v_load = 0.308 m/s, and total x momentum is -0.0000 kg m/s.
evr-s4-title = 4 · Monkey and hunter
evr-s4-p1 = A projectile at (0, 0) with velocity (4, 2) m/s is aimed at a target at (2, 1) that is released at the same instant. Both have the same downward acceleration; the projectile's deviation from the no-gravity line equals the target's drop.
evr-s4-p2 = At t = 0.25 s both drops are 0.3067 m; the first contact is at 0.4735 s, consistent with the 0.1 m sum of radii and the 4.472 m/s relative speed (ideal point-target meeting at 0.5 s).
evr-s5-title = 5 · The complete program
evr-s5-p1 = The program runs the rolling wheel, the centrifugal formula, the cart exchange and the monkey-hunter hit in C, JNI and Rust. The Maxwell's wheel here is the rolling-wheel analogue; a true unwinding string with a variable constraint is not included.
evr-s5-p2 = The rolling wheel uses a rotated cylinder collider; the carts use prismatic joints; the monkey-hunter pair uses two balls under gravity.
evr-s6-title = 6 · Limits
evr-s6-p1 = The rolling wheel is a cylinder on a rigid ramp with Coulomb friction; the Maxwell wheel's string/axle constraint and the string's winding are not modeled. The centrifugal tube is the point-water model; the engine's 3D tube contact was not used. The carts have no friction or rotation; the load is a cuboid. The monkey-hunter balls are points with finite radii, so the first contact is slightly before the ideal 0.5 s.

mod-tag = / Modern physics · quantum phenomena
mod-title = Modern physics: Zeeman, Franck-Hertz, Millikan and the photoelectric effect
mod-desc = Four measurements that establish quantized energy, charge and light: spectral splitting in a field, inelastic electron collisions, oil-drop charge steps and the stopping-voltage slope.
mod-s1-title = 1 · Zeeman effect
mod-s1-p1 = A magnetic field splits a level into m_l components; for the normal Zeeman effect the energy step is mu_B B, so the frequency splitting is dnu = mu_B B/h = 13.996 GHz/T. At B = 1 T the sodium 589.3 nm line splits by dlambda = lambda^2 dnu/c = 0.01621 nm into a triplet, with the central component unshifted.
mod-s1-p2 = The triplet spacing is proportional to B and the three lines are the space-quantization signature m_l = -1, 0, +1. Anomalous patterns (for example the sodium D lines) add spin and g factors and produce more components; the program prints the normal-effect splitting.
mod-s2-title = 2 · Franck-Hertz experiment
mod-s2-p1 = Electrons accelerated through mercury vapor lose 4.9 eV in inelastic collisions; the collector current therefore dips whenever the accelerating voltage reaches 4.9, 9.8, 14.7 V and so on. The first excitation corresponds to f = 4.9 eV/h = 1.184815e15 Hz and lambda = hc/E = 253.0 nm.
mod-s2-p2 = The voltage spacing is the proof of discrete atomic levels. The program prints the dip sequence and the excitation frequency/wavelength; it is a quantitative reading of the level spacing, not a first-principles collision Monte Carlo.
mod-s3-title = 3 · Millikan oil-drop experiment
mod-s3-p1 = A 0.5 micrometre oil drop (density 900 kg/m^3) between plates 5 mm apart has mass 4/3 pi r^3 rho. Balancing qU/d = m g gives U_n = m g d/(n e); for n = 1 to 5 the balancing voltages are 144.268, 72.134, 48.089, 36.067 and 28.854 V.
mod-s3-p2 = Recovering q = m g d/U gives q/e = 1.000000, 2.000000, ... 5.000000: the charge is quantized in steps of e. In the real experiment the radius comes from Stokes terminal velocity; here the radius is fixed to isolate the charge steps.
mod-s4-title = 4 · Photoelectric effect and Planck constant
mod-s4-p1 = For caesium (work function 2.14 eV), K_max = h f - phi and the stopping voltage is V_stop = K_max/e. At 400, 450, 500 and 550 nm the maximum kinetic energies are 0.9596, 0.6152, 0.3397 and 0.1143 eV; the slope of V_stop against f is h/e = 4.135668e-15 V s, recovering h = 6.626070e-34 J s.
mod-s4-p2 = The threshold wavelength is hc/phi = 579.5 nm; the linear stopping-voltage relation is the photon-hypothesis test. The program performs the same four-point linear fit and prints the recovered h.
mod-s5-title = 5 · The complete program
mod-s5-p1 = The program below computes the Zeeman splitting, the Franck-Hertz level spacings, the Millikan charge steps and the photoelectric fit in C, JNI and Rust. The reference run is crates/mps-test/examples/modern_physics_dump.rs.
mod-s5-p2 = The constants are CODATA 2018; the oil-drop radius and the caesium work function are fixed inputs. The rigid-body solver is not used: these are formula-layer reference calculations.
mod-s6-title = 6 · Limits
mod-s6-p1 = The Zeeman section uses the normal-effect g = 1; spin-orbit and hyperfine structure are omitted. The Franck-Hertz section reports the ideal level spacings, not the full current curve. The Millikan model assumes a spherical drop, Stokes drag and no convection. The photoelectric fit uses four synthetic stopping voltages; in the laboratory the reverse current, contact potential and dark current broaden the fit.

mr-tag = / Modern physics · magnetic resonance and spectroscopy
mr-title = Magnetic resonance and spectroscopy: NMR, ESR, optical pumping and Raman
mr-desc = Spin resonance and inelastic light scattering: proton Larmor frequencies, the ESR g factor, optical spin polarization and Raman shifts of molecular vibrations.
mr-s1-title = 1 · Nuclear magnetic resonance
mr-s1-p1 = For protons gamma/2pi = 42.577478518 MHz/T. At 1.5, 3.0, 7.0 and 11.7 T the Larmor frequencies are 63.8662, 127.7324, 298.0423 and 498.1565 MHz. A 1 mT RF field gives a 90 degree pulse of t90 = 1/(4 f1) = 5.872 us; a T2 of 100 ms corresponds to a 3.183 Hz linewidth.
mr-s1-p2 = A 40 mT/m gradient across a 5 mm slice produces 8.5155 kHz of bandwidth; this is the spatial encoding used by MRI. Pulse sequences measure T1 and T2, and the FID is the time-domain signal; the program prints the fields, pulse time and gradient bandwidth.
mr-s2-title = 2 · Electron spin resonance
mr-s2-p1 = An unpaired electron has g = 2.0023. At 9.5 GHz the resonance field is B = h f/(g mu_B) = 0.33899 T, the X-band condition. Hyperfine coupling to nuclear spins splits the single line into a multiplet, and the g shift reports the local electronic environment.
mr-s2-p2 = The code prints the resonance field for the given frequency and g; in a real spectrometer the field is swept at fixed frequency and the derivative of absorption is recorded.
mr-s3-title = 3 · Optical pumping
mr-s3-p1 = Circularly polarized D1 light pumps alkali atoms into a stretched spin state. The rate equation dP/dt = Rp(1 - P) - Rrel P has the steady solution P = Rp/(Rp + Rrel); with Rp = 1e6 s^-1 and Rrel = 1e4 s^-1, P = 0.9901.
mr-s3-p2 = The polarization is read by Faraday rotation or by absorption; optical pumping is the basis of atomic magnetometers and polarized targets. The rate model ignores hyperfine coherent oscillations and light shifts.
mr-s4-title = 4 · Raman spectroscopy
mr-s4-p1 = A 532 nm laser has a wavenumber of 18796.99 cm^-1. Shifts of 520, 1580 and 2700 cm^-1 give Stokes lines at 547.14, 580.82 and 621.23 nm and anti-Stokes lines at 517.68, 490.75 and 465.18 nm. The anti-Stokes/Stokes intensity ratio is (nu_a/nu_s)^4 exp(-h c nu_v/kT): 0.103, 1.004e-3 and 7.566e-6 at 300 K.
mr-s4-p2 = The 520 cm^-1 line is crystalline silicon, the 1580 and 2700 cm^-1 lines are the G and 2D bands of graphene. The Stokes side is stronger because the vibration is thermally populated; the frequency shift identifies the molecular or lattice mode.
mr-s5-title = 5 · The complete program
mr-s5-p1 = The program below computes the proton Larmor frequencies, pulse timing, ESR resonance, optical-pumping polarization and Raman shifts in C, JNI and Rust. The reference values are in crates/mps-test/examples/modern_physics_dump.rs.
mr-s5-p2 = The formulas are closed-form; no rigid-body solver is used. The Raman ratio uses the Boltzmann factor at 300 K and the nu^4 scattering factor.
mr-s6-title = 6 · Limits
mr-s6-p1 = The NMR section is the Larmor/field relation and a scalar relaxation linewidth; it does not integrate the Bloch equations or a full pulse sequence. ESR is the isotropic g value without anisotropy or hyperfine constants. Optical pumping is a two-level rate model. Raman intensities ignore resonance enhancement, polarization selection rules and instrumental response.

cm-tag = / Modern physics · condensed matter and materials
cm-title = Condensed matter: Hall effect, high-Tc superconductivity, XRD and scanning probes
cm-desc = Carrier type and density from the Hall voltage, a zero-resistance transition and BCS gap, Bragg peaks of a cubic crystal, and the exponential sensitivity of STM/AFM imaging.
cm-s1-title = 1 · Hall effect
cm-s1-p1 = For a slab of thickness t, V_H = I B/(n q t) and R_H = 1/(n q). With n = 1e22 m^-3, I = 1 mA, B = 0.5 T and t = 0.1 mm, V_H = 3.121 mV and R_H = 6.2415e-4 m^3/C. The sign of R_H is negative for electrons and positive for holes.
cm-s1-p2 = Measuring V_H at a known I, B and t gives both the carrier type (from the sign) and the density (from the magnitude). The program prints the electron-case values.
cm-s2-title = 2 · High-Tc superconductivity
cm-s2-p1 = YBCO has Tc around 92 K; below Tc the resistance falls to zero and the sample expels magnetic flux (Meissner effect, chi = -1). The weak-coupling BCS gap is 2 Delta = 3.528 k_B Tc, giving Delta = 13.985 meV for Tc = 92 K. A teaching R(T) trace is 1.000, 1.000, 0.667 and 0.000 of R_n at 300, 100, 92 and 80 K.
cm-s2-p2 = The zero-resistance and Meissner observations are the defining signatures of superconductivity. The R(T) shape here is a teaching interpolation between an onset at 94 K and zero at 88 K, not a d-wave calculation; real cuprates have pseudogap and phase-fluctuation effects.
cm-s3-title = 3 · X-ray diffraction
cm-s3-p1 = Bragg's law is n lambda = 2 d sin(theta); for a cubic lattice d = a/sqrt(h^2 + k^2 + l^2). Cu Kalpha (1.5406 A) on NaCl (a = 5.64 A) gives 2theta = 27.367, 31.704, 45.449 and 53.870 degrees for (111), (200), (220) and (311), with d = 3.2563, 2.8200, 1.9940 and 1.7005 A.
cm-s3-p2 = The peak positions determine the lattice parameter; the intensities are set by the structure factor and the Debye-Waller factor. The program prints d and 2theta for the four reflections.
cm-s4-title = 4 · Scanning probe microscopy
cm-s4-p1 = STM tunneling current varies as I ∝ V exp(-2 kappa d), kappa = sqrt(2 m_e phi)/hbar. For phi = 4.5 eV, kappa = 1.0868e10 m^-1, a decay length 1/(2 kappa) = 0.0460 nm and a current ratio 0.1138 for a 0.1 nm gap change (about 8.8x). An AFM cantilever with k = 0.1 N/m deflected by 0.1 nm carries F = 1e-11 N.
cm-s4-p2 = STM maps the local density of states and AFM maps force; both are surface-sensitive because the signal decays exponentially in the tunneling/force distance. The program prints the STM decay and the AFM force scale.
cm-s5-title = 5 · The complete program
cm-s5-p1 = The program below computes the Hall coefficients, the BCS gap and R(T) teaching values, the four NaCl diffraction angles and the STM/AFM scales in C, JNI and Rust. The reference run is crates/mps-test/examples/modern_physics_dump.rs.
cm-s5-p2 = The calculations are closed-form; the rigid-body solver is not used. The superconductor transition is a phenomenological interpolation and is labelled as such.
cm-s6-title = 6 · Limits
cm-s6-p1 = The Hall section assumes a single carrier type and a uniform field; it does not model mixed conduction or quantum oscillations. The superconductor section uses a BCS gap and a teaching transition, not a material-specific d-wave calculation. XRD uses the kinematic approximation with no structure-factor intensities. STM/AFM is a one-dimensional tunneling/force scale; the full images need a calibrated tip and lock-in detection.

np-tag = / Modern physics · nuclear and particle physics
np-title = Nuclear and particle physics: Mössbauer, Compton, muon lifetime and Cherenkov
np-desc = A recoil-free nuclear line, photon-electron scattering, relativistic muon survival and the velocity threshold for Cherenkov light.
np-s1-title = 1 · Mössbauer effect
np-s1-p1 = For the 14.4 keV Fe-57 line the recoil energy is E_R = E_gamma^2/(2 M c^2) = 1.9527 meV, far above the natural width Gamma = hbar/tau = 4.6682 neV for tau = 141 ns. The recoil-free fraction comes from the whole crystal taking the momentum; the Doppler velocity corresponding to Gamma is v = Gamma c/E = 0.0972 mm/s.
np-s1-p2 = Mössbauer spectroscopy resolves hyperfine shifts of order neV by moving the source at millimetre-per-second speeds; the program prints the recoil, the natural width and the velocity scale.
np-s2-title = 2 · Compton scattering
np-s2-p1 = lambda' - lambda = (h/(m_e c))(1 - cos theta), with h/(m_e c) = 2.4263 pm. For lambda = 0.1 nm and theta = 90 degrees, Delta lambda = 2.4263 pm, lambda' = 102.4263 pm, and the electron kinetic energy is K = hc/lambda - hc/lambda' = 0.2937 keV.
np-s2-p2 = The scattered photon and recoil electron share the lost energy; coincidence detection of both is the experimental signature. The program prints the shift, the scattered wavelength and K.
np-s3-title = 3 · Muon lifetime
np-s3-p1 = The muon lifetime is tau_0 = 2.1969811 us. At beta = 0.999, gamma = 22.3663, the lab lifetime is 49.138 us and the flight distance is 14.717 km. Starting at 10 km, the survival fraction is exp(-10/14.717) = 0.5069; without time dilation it would be 2.51e-7.
np-s3-p2 = This is the classic cosmic-muon test of special relativity: the lab lifetime and the decay length are longer by gamma. The program prints gamma, the lab lifetime, flight distance and both survival fractions.
np-s4-title = 4 · Cherenkov radiation
np-s4-p1 = Cherenkov light is emitted when beta n > 1; cos theta = 1/(beta n). In water n = 1.33, beta_th = 0.7519 and gamma_th = 1.5168, giving threshold kinetic energies 0.264 MeV for electrons and 54.60 MeV for muons. At beta = 0.99 the cone angle is 40.58 degrees.
np-s4-p2 = The threshold is a velocity, not an energy, condition; the angle grows with beta and saturates at acos(1/n). The program prints the threshold and the angle.
np-s5-title = 5 · The complete program
np-s5-p1 = The program below computes the Mössbauer recoil/width, the Compton shift, the muon time dilation and the Cherenkov threshold in C, JNI and Rust. The reference run is crates/mps-test/examples/modern_physics_dump.rs.
np-s5-p2 = The formulas use CODATA 2018 constants; the muon and Cherenkov sections use the electron and muon rest masses. No rigid-body solver is used.
np-s6-title = 6 · Limits
np-s6-p1 = The Mössbauer section uses the ideal recoil and natural width; lattice dynamics, isomer shifts and magnetic splitting are not simulated. Compton is the free-electron formula. The muon section is a single exponential with one gamma; no energy-loss or production spectrum. Cherenkov is the threshold/angle relation, not the Frank-Tamm photon yield.

of-tag = / Modern physics · optics and frontier
of-title = Optics and frontier: holography, optical tweezers and surface plasmons
of-desc = Recording a wavefront as an interference pattern, trapping a dielectric sphere in a focused beam, and reading surface binding through a plasmon resonance angle.
of-s1-title = 1 · Laser holography
of-s1-p1 = An object and reference wave at angle theta interfere; the fringe spacing is Lambda = lambda/(2 sin(theta/2)). With lambda = 532 nm and theta = 30 degrees, Lambda = 1.0277 um. The pattern stores both amplitude and phase, so illumination reconstructs the three-dimensional wavefront.
of-s1-p2 = Thick emulsions add Bragg selectivity and volume holograms; thin films record the full angular spectrum. The program prints the fringe spacing for the stated geometry.
of-s2-title = 2 · Optical tweezers
of-s2-p1 = For a dielectric sphere in the point-dipole limit, the gradient stiffness is k = 32 K P a^3/(n_m c w0^4) with K = (n_p^2 - n_m^2)/(n_p^2 + 2 n_m^2). At P = 0.1 W, a = 0.5 um, w0 = 1 um, n_m = 1.33 and n_p = 1.5, K = 0.0831 and k = 8.339e-5 N/m.
of-s2-p2 = A tightly focused Gaussian beam gives a stable three-dimensional trap when the gradient force exceeds the scattering force; larger particles are treated by ray optics. The program prints the contrast factor and stiffness.
of-s3-title = 3 · Surface plasmon resonance
of-s3-p1 = In the Kretschmann geometry the plasmon wavevector is k_sp = (omega/c) sqrt(eps_m eps_d/(eps_m + eps_d)), matched to the prism component n_p (omega/c) sin(theta). For gold at 633 nm, eps_m = -11.8, a prism of n_p = 1.5 and water n_d = 1.33 give theta = 74.086 degrees; air gives 44.175 degrees.
of-s3-p2 = The resonance angle shifts when a layer binds to the metal; a complex permittivity adds the finite linewidth. The program prints the angle for water and air, showing the sensitivity to the dielectric.
of-s4-title = 4 · The complete program
of-s4-p1 = The program below computes the holographic fringe spacing, the optical-tweezer stiffness and the SPR angles in C, JNI and Rust. The reference values are in crates/mps-test/examples/modern_physics_dump.rs.
of-s4-p2 = The calculations are closed-form; no rigid-body solver is used. The tweezer formula is the point-dipole limit, not a full Mie calculation.
of-s5-title = 5 · Limits
of-s5-p1 = The holography section is the two-plane-wave fringe relation; full object reconstruction needs a numerical diffraction integral. The tweezer stiffness is the point-dipole approximation and does not include scattering force or aberration. The SPR model uses the real part of the gold permittivity; the complex part sets the resonance width, which is not plotted.

ec-tag = / Extreme conditions · nuclear technology
ec-title = Extreme conditions: high pressure, low temperature, positron annihilation, CT and plasma
ec-desc = Diamond-anvil pressures read by ruby fluorescence, cryogenic/high-field transport scales, positron trapping at defects, and X-ray attenuation plus plasma parameters.
ec-s1-title = 1 · Superhigh-pressure physics
ec-s1-p1 = A diamond anvil with a 0.3 mm culet under 10 kN carries 141.47 GPa. Ruby fluorescence is the pressure gauge: P = (A/B)[(lambda/lambda0)^B - 1] with A = 1904 GPa, B = 7.665 and lambda0 = 694.24 nm; at 100 GPa lambda = 725.568 nm, a 31.328 nm shift. The same cell reaches the graphite-diamond and iron alpha-epsilon transitions.
ec-s1-p2 = The pressure comes from force over culet area, and the ruby shift turns an optical measurement into a pressure reading. The program prints the force-area pressure and the ruby wavelength at 10, 50 and 100 GPa.
ec-s2-title = 2 · Low temperature and high magnetic field
ec-s2-p1 = At 4.2 K, kT = 0.3619 meV; at 10 T a free electron has cyclotron energy hbar omega_c = 1.158 meV (279.92 GHz) and magnetic length l_B = sqrt(hbar/(eB)) = 8.113 nm. These scales set the resolution of quantum oscillations and magnetotransport.
ec-s2-p2 = A liquid-helium bath suppresses thermal smearing while the field quantizes orbits; the program prints kT, the cyclotron energy, frequency and magnetic length. Real measurements add a material-specific effective mass and Landau-level broadening.
ec-s3-title = 3 · Positron annihilation lifetime
ec-s3-p1 = In the two-state trapping model, take bulk lifetime tau_b = 150 ps, defect lifetime tau_d = 350 ps and trapping rate kappa = 1 ns^-1. The short component is tau_1 = 1/(lambda_b + kappa) = 130.4 ps, the defect intensity is I_2 = kappa/(lambda_b - lambda_d + kappa) = 0.2079 and tau_2 = 350 ps.
ec-s3-p2 = A positron annihilates with an electron; open-volume defects trap it and lengthen the lifetime, so I_2 and tau_2 measure vacancy concentration and size. The program prints the two lifetimes and the defect intensity.
ec-s4-title = 4 · CT imaging and plasma characteristics
ec-s4-p1 = CT attenuation follows I = I0 exp(-mu x); with mu = 0.04 cm^-1 and x = 5 cm, I/I0 = 0.8187, and Hounsfield units HU = 1000(mu - mu_water)/mu_water = 1000 for mu_water = 0.02 cm^-1. A plasma with n_e = 1e18 m^-3 and T_e = 10 eV has Debye length 23.51 um and plasma frequency 8.979 GHz.
ec-s4-p2 = CT reconstructs the attenuation map from many projections; the plasma scales set charge shielding and collective response. The program prints the attenuation, the Hounsfield value and the two plasma parameters.
ec-s5-title = 5 · The complete program
ec-s5-p1 = The program below computes the diamond-anvil pressure and ruby shift, the cryogenic/high-field scales, the positron trapping parameters and the CT/plasma values in C, JNI and Rust. The reference run is crates/mps-test/examples/frontier_physics_dump.rs.
ec-s5-p2 = These are formula-layer reference calculations; no rigid-body solver is used. The values are parameter choices that make the scales explicit, not a fit to a particular apparatus.
ec-s6-title = 6 · Limits
ec-s6-p1 = The diamond cell assumes a uniform force and no pressure gradient; the ruby scale is an empirical calibration. The low-temperature section uses a free-electron mass and a single Landau scale. The positron model has only bulk and one defect state. CT uses a monoenergetic attenuation coefficient, and the plasma is a cold, collisionless two-parameter model.

qi-tag = / Quantum information · precision measurement
qi-title = Quantum information: entangled photons, QKD, NV centers and Paul traps
qi-desc = Bell-inequality violation, a BB84 key rate, diamond spin sensing and the stability of a radio-frequency ion trap.
qi-s1-title = 1 · Entangled photons
qi-s1-p1 = A type-II SPDC source produces a polarization-entangled Bell state (|HH> + |VV>)/sqrt(2). The CHSH parameter is S = 2 sqrt(2) V for visibility V: with V = 1.00, 0.95 and 0.90 the values are 2.8284, 2.6870 and 2.5456, all above the classical bound 2. Violation requires V > 1/sqrt(2) = 0.707.
qi-s1-p2 = Coincidence counts in four analyzer settings give E(a,b); the combination S = E(a,b) - E(a,b') + E(a',b) + E(a',b') closes the Bell test. The program prints S for three visibilities.
qi-s2-title = 2 · Quantum computing and quantum key distribution
qi-s2-p1 = A qubit is a two-level system; the Hadamard gate H maps |0> to (|0> + |1>)/sqrt(2). In BB84, with quantum bit error rate Q = 0.03, the binary entropy is H2 = 0.1944 and an asymptotic key rate is 1 - 2 H2 = 0.6112. The protocol aborts above Q = 11%.
qi-s2-p2 = Quantum computing manipulates such superpositions with gates and measurements; BB84 uses non-orthogonal bases so that an eavesdropper's measurement disturbs the key. The program prints the entropy and the key rate.
qi-s3-title = 3 · NV-center quantum sensing
qi-s3-p1 = The NV center in diamond has a spin-triplet ground state with zero-field splitting D = 2.87 GHz. Its gyromagnetic ratio is gamma/2pi = 28.025 MHz/T, so a 10 uT field shifts each m_s = +/-1 line by 280.25 Hz and splits the pair by 560.5 Hz; a 1 mT field splits them by 56.05 kHz. ODMR and spin-echo sequences read the field, temperature and strain at the nanometre scale.
qi-s3-p2 = The ground-state Hamiltonian is H = D S_z^2 + gamma B S_z, and the 2.87 GHz optically detected resonance is the readout. The program prints the Zeeman splitting at three fields.
qi-s4-title = 4 · Paul ion trap
qi-s4-p1 = A radio-frequency quadrupole trap obeys the Mathieu equation; for a 40Ca+ ion with r0 = 0.5 mm, V0 = 100 V and Omega/2pi = 20 MHz, the stability parameter is q = 2 e V0/(m r0^2 Omega^2) = 0.1222. The secular frequency is omega_s = (q/sqrt(2)) Omega, or 1.728 MHz.
qi-s4-p2 = Stable trapping requires q below about 0.908; laser cooling then reaches the motional ground state, making the ion a qubit. The program prints q and the secular frequency.
qi-s5-title = 5 · The complete program
qi-s5-p1 = The program below computes the CHSH values, the BB84 key rate, the NV Zeeman splittings and the Paul-trap stability parameters in C, JNI and Rust. The reference run is crates/mps-test/examples/frontier_physics_dump.rs.
qi-s5-p2 = These are formula-level reference calculations. The Bell test is a visibility model; the QKD rate is asymptotic; the trap uses the q << 1 pseudopotential approximation.
qi-s6-title = 6 · Limits
qi-s6-p1 = The entanglement section does not simulate SPDC or detector loopholes. The QKD rate ignores finite-key effects, basis reconciliation and security proofs; the qubit section is not a gate-level quantum circuit simulation. The NV section uses a single spin and an isotropic g factor; hyperfine and strain are omitted. The Paul trap is a one-ion pseudopotential estimate, not a full RF-cavity simulation.

mo-tag = / Optical information · modern optics
mo-title = Optical information and modern optics: nonlinear optics, vortex light, optical forces and terahertz
mo-desc = Second-harmonic and sum-frequency conversion, orbital angular momentum, radiation pressure and the millimetre-wave terahertz band.
mo-s1-title = 1 · Nonlinear optics
mo-s1-p1 = In a medium with a second-order susceptibility, two photons at omega combine into 2 omega (SHG) or omega1 + omega2 (SFG). A 1064 nm pump gives 532 nm; 1064 nm + 532 nm gives 354.7 nm. Efficient conversion requires phase matching, Delta k = 2k_omega - k_2omega = 0; otherwise the coherence length is pi/Delta k and the signal oscillates.
mo-s1-p2 = The second-order polarization P(2) = eps0 chi(2) E^2 makes the converted intensity grow as the square of the pump; angle, temperature and periodic poling tune the phase mismatch. The program prints the SHG/SFG wavelengths.
mo-s2-title = 2 · Vortex light
mo-s2-p1 = A Laguerre-Gaussian mode carries orbital angular momentum l hbar per photon, with an azimuthal phase exp(i l phi) and a phase singularity on axis. A fork hologram or a spiral phase plate imprints l; an OAM analyzer converts it back to a Gaussian. A 0.1 W, 532 nm, l = 1 beam carries torque l P/omega = 2.824e-17 N m and about 2.678e17 photons per second.
mo-s2-p2 = OAM multiplexing uses the orthogonal l channels to increase the capacity of a link; the torque can rotate a microscopic particle. The program prints the torque and photon rate for the stated beam.
mo-s3-title = 3 · Optical forces
mo-s3-p1 = An absorbing target receives force P/c and a reflecting target 2P/c. At 0.1 W these are 3.336e-10 N and 6.671e-10 N; at 1 W they are 3.336e-9 N and 6.671e-9 N. A focused Gaussian beam adds the gradient force used in optical tweezers (T·77: 8.339e-5 N/m for the stated 0.1 W trap).
mo-s3-p2 = Radiation pressure from a collimated beam and the gradient force from a focused beam are the two mechanical actions of light. The program prints the absorbing and reflecting forces; the tweezer stiffness is on the T·77 page.
mo-s4-title = 4 · Terahertz generation and detection
mo-s4-p1 = The terahertz band lies between microwaves and infrared, about 0.1-10 THz. At 1 THz the wavelength is 0.300 mm, the photon energy is 4.136 meV and the equivalent temperature is 47.99 K. Generation uses photoconductive antennas, optical rectification or difference-frequency mixing; detection uses electro-optic sampling or bolometers.
mo-s4-p2 = The low photon energy makes THz sensitive to phonons, water and free carriers and hard to detect with thermal detectors; time-domain spectroscopy measures the pulse in the time domain and Fourier-transforms it. The program prints the wavelength, photon energy and temperature.
mo-s5-title = 5 · The complete program
mo-s5-p1 = The program below computes the SHG/SFG wavelengths, the vortex torque and photon rate, the radiation-pressure forces and the 1 THz scales in C, JNI and Rust. The reference run is crates/mps-test/examples/frontier_physics_dump.rs.
mo-s5-p2 = The calculations are closed-form. The nonlinear section does not model a particular crystal; the vortex and radiation-pressure sections use the stated ideal beam.
mo-s6-title = 6 · Limits
mo-s6-p1 = The nonlinear section prints wavelength relations, not a coupled-wave propagation; chi(2), phase-matching bandwidth and damage threshold are omitted. The vortex section is a single-mode OAM relation, not a full fork-hologram diffraction calculation. Optical forces are the plane-wave limits and do not include scattering or aberration. The THz section is the band scale, not a generation/detection efficiency model.

ff-tag = / Research frontier · large facilities
ff-title = Frontier facilities: dark-matter detection, neutrino experiments and atom interferometers
ff-desc = A WIMP-nucleus recoil, a long-baseline neutrino oscillation probability and the scale of a 100 m atom interferometer.
ff-s1-title = 1 · Dark-matter direct detection
ff-s1-p1 = LZ and DarkSide-20k search for WIMP-nucleus scattering in liquid xenon or argon. A 100 GeV/c^2 WIMP on a xenon nucleus at 220 km/s gives a maximum recoil of 26.66 keV; E_R = 2 m_chi^2 m_N/(m_chi + m_N)^2 v^2. The recoil is the signal, while radio purity and vetoing control the background.
ff-s1-p2 = The detectors are time-projection chambers with ton-scale active mass and long exposure; a positive signal would be an excess of nuclear recoils. The program prints the maximum recoil for the stated masses and speed.
ff-s2-title = 2 · Neutrino experiments
ff-s2-p1 = DUNE (1300 km baseline) and Hyper-K (295 km) measure neutrino oscillations. For an appearance channel, P(nu_mu -> nu_e) is proportional to sin^2(2 theta13) sin^2(1.267 Delta m^2 L/E). With Delta m^2 = 2.5e-3 eV^2, L = 1300 km and E = 3 GeV, the phase is 1.3726 and P = 0.0817 for sin^2(2 theta13) = 0.085.
ff-s2-p2 = The mass ordering and the CP phase are read from the appearance/antiappearance asymmetry; matter effects modify the oscillation in the Earth. The program prints the phase and the leading appearance probability.
ff-s3-title = 3 · Atom interferometry
ff-s3-p1 = MAGIS-100 uses a 100 m baseline and light-pulse atom interferometry with Rb-87 (780 nm). The recoil velocity is hbar k/m = 5.880 mm/s; a T = 1 s free-fall drop is 4.905 m and the gravitational phase is k g T^2 = 7.902e7 rad. The long baseline makes the interferometer sensitive to ultra-light dark matter and to equivalence-principle tests.
ff-s3-p2 = Laser pulses split, redirect and recombine the atom wavepacket; the phase shift measures acceleration and any dark-matter coupling. The program prints the recoil velocity, the free-fall distance and the gravity phase.
ff-s4-title = 4 · The complete program
ff-s4-p1 = The program below computes the WIMP recoil, the neutrino appearance probability and the Rb atom-interferometer scales in C, JNI and Rust. The reference run is crates/mps-test/examples/frontier_physics_dump.rs.
ff-s4-p2 = The formulas are leading-order. The facilities' actual sensitivity depends on exposure, background, systematics and the full oscillation analysis.
ff-s5-title = 5 · Limits
ff-s5-p1 = The dark-matter section is a single elastic recoil, not a full detector simulation or limit curve. The neutrino section uses the two-flavour appearance formula; three-flavour, matter, CP and detector effects are omitted. The atom-interferometer section is the recoil/phase scale, not a full light-pulse simulation or a dark-matter signal model.

ap-tag = / General and applied physics
ap-title = General and applied physics: energy, sensing, everyday and photographic experiments
ap-desc = Nine classroom and technology experiments: resonant wireless power, a fuel cell, wind power, LiDAR, an AMR sensor, a maglev, the eye, an air heat engine and high-speed imaging.
ap-s1-title = 1 · Magnetic-coupled resonant wireless power transfer
ap-s1-p1 = Two identical coils with L = 100 uH resonate at f0 = 1/(2 pi sqrt(LC)); at 100 kHz the required capacitance is 25.330 nF. With R = 0.628 ohm, Q = omega L/R = 100.05 and k = 0.1, kQ = 10.005; the symmetric-resonator efficiency is k^2 Q^2/(1 + sqrt(1 + k^2 Q^2))^2 = 0.8191.
ap-s1-p2 = The transfer is near-field magnetic coupling; efficiency rises with kQ and falls when the coils are detuned. The program prints the tuning capacitance, quality factor, kQ and efficiency.
ap-s2-title = 2 · Hydrogen-oxygen fuel cell
ap-s2-p1 = For H2 + 1/2 O2 -> H2O, Delta G = -237.13 kJ/mol and Delta H = -285.83 kJ/mol; with n = 2 electrons the reversible voltage is E = -Delta G/(nF) = 1.2288 V. The thermodynamic efficiency is Delta G/Delta H = 0.8296, and a 1 A cell delivers 1.2288 W.
ap-s2-p2 = The Gibbs energy sets the voltage; irreversibilities lower the practical efficiency to roughly 50-60%. The program prints the reversible voltage, efficiency and 1 A power.
ap-s3-title = 3 · Wind power
ap-s3-p1 = A rotor of diameter 80 m has area 5026.5 m^2. At rho = 1.225 kg/m^3 and v = 12 m/s, the wind power is 1/2 rho A v^3 = 5.320 MW; the Betz limit is 16/27 = 0.5926, and Cp = 0.45 gives 2.394 MW.
ap-s3-p2 = The cubic speed dependence and the Betz limit set the resource and the aerodynamic ceiling. The program prints the area, the wind power, the Cp = 0.45 output and the Betz value.
ap-s4-title = 4 · LiDAR
ap-s4-p1 = Pulsed time-of-flight LiDAR uses d = c Delta t/2: a 20 ns pulse gives 2.998 m. Frequency-modulated continuous-wave LiDAR has range resolution c/(2B): B = 1 GHz gives 0.1499 m. Laser wavelength and detector timing set the practical resolution.
ap-s4-p2 = The program prints the pulse range and the FMCW resolution; the 1550 nm band is common for eye-safe automotive systems.
ap-s5-title = 5 · Anisotropic magnetoresistance sensor
ap-s5-p1 = An AMR element follows R(theta) = R0[1 + Delta cos^2(theta)], where theta is the angle between current and magnetization. With R0 = 1000 ohm and Delta = 0.025, the resistance is 1025.00, 1012.50 and 1000.00 ohm at 0, 45 and 90 degrees. A Wheatstone bridge converts the resistance change to a voltage.
ap-s5-p2 = The 45 degree bias gives the largest slope and the bridge cancels the common-mode resistance. The program prints the three resistances.
ap-s6-title = 6 · Electrically excited maglev
ap-s6-p1 = An electromagnet with pole area A and flux density B produces F = B^2 A/(2 mu0); B = 0.5 T and A = 0.01 m^2 give 994.72 N. To hold B = 0.5 T across a 5 mm gap requires NI = B g/mu0 = 1989.4 ampere-turns.
ap-s6-p2 = The ampere-turns set the coil current; feedback and eddy-current rails provide stable levitation. The program prints the force and the required NI.
ap-s7-title = 7 · Human eye model
ap-s7-p1 = A reduced eye with power 60 D has f = 1/P = 16.67 mm in air; in vitreous humour (n = 1.336) the image-side focal length is n/P = 22.27 mm. With a 24 mm axial length the far point is 1/(P - n/L) = 0.231 m, so the model is myopic and needs a -4.33 D correction.
ap-s7-p2 = The cornea and lens give the power; the axial length and the refractive index set the focus. The program prints the two focal lengths, the far point and the spectacle correction.
ap-s8-title = 8 · Air heat engine
ap-s8-p1 = The Carnot limit is eta = 1 - Tc/Th. For Th = 373, 353 and 473 K with Tc = 300 K the efficiencies are 0.1957, 0.1501 and 0.3658. A real model engine has irreversibility, finite heat-exchanger conductance and friction, so its efficiency is lower.
ap-s8-p2 = The air engine demonstrates the conversion of a temperature difference into work; the program prints the three Carnot values.
ap-s9-title = 9 · High-speed photography mechanics
ap-s9-p1 = A 1000 fps camera with a 1/4000 s shutter images a 10 m/s object as a 2.500 mm motion blur; the frame-to-frame displacement is 10.000 mm. At 10,000 fps and 1/40,000 s the blur falls to 0.250 mm and the displacement to 1.000 mm.
ap-s9-p2 = Exposure sets the blur, frame rate sets the displacement; both must be chosen for the event. The program prints the blur and the frame shift for the two settings.
ap-s10-title = 10 · The complete program
ap-s10-p1 = The program below computes the wireless-power tuning and efficiency, fuel-cell voltage, wind power, LiDAR ranges, AMR resistances, maglev force, eye correction, Carnot efficiencies and high-speed blur in C, JNI and Rust. The reference run is crates/mps-test/examples/applied_frontier_dump.rs.
ap-s10-p2 = The values are closed-form reference calculations; no rigid-body solver is used. The WPT efficiency is a symmetric-resonator model and the eye is a reduced-eye model.
ap-s11-title = 11 · Limits
ap-s11-p1 = The WPT model ignores coil geometry, skin/proximity loss and misalignment. The fuel cell uses reversible thermodynamics and ignores activation, ohmic and concentration losses. Wind power is a uniform-speed Cp model. LiDAR is a resolution relation, not a link budget. AMR is a single-domain resistance curve without hysteresis. Maglev is a static force balance without eddy-current dynamics. The eye model is paraxial and monochromatic. The air engine is a Carnot limit. High-speed imaging assumes a constant linear speed and no rolling shutter.

qf-tag = / Quantum foundations · thought experiments
qf-title = Quantum foundations: recoil slit, matter-wave scale, positronium diffraction and timelike Unruh
qf-desc = Realizations of Einstein-Bohr complementarity, the push of matter waves to larger masses, positronium diffraction and a trapped-ion analogue of acceleration radiation.
qf-s1-title = 1 · Einstein-Bohr recoil slit
qf-s1-p1 = A single Rb-87 atom held in an optical tweezer is a movable slit: lambda = 780 nm gives recoil momentum hbar k, velocity 5.880 mm/s, recoil energy 2.498e-30 J (3.769 kHz, 1.809e-7 K). The which-path momentum kick and the interference visibility are complementary: sharper path information requires a larger slit recoil and lowers the fringe contrast.
qf-s1-p2 = The program prints the recoil velocity, recoil energy, recoil frequency and recoil temperature. The actual experiment combines a tweezer, a matter-wave interferometer and a state readout; the numbers here are the single-photon recoil scale.
qf-s2-title = 2 · Matter-wave interference at larger mass
qf-s2-p1 = The de Broglie wavelength lambda = h/(m v) sets the interference scale. A 100 eV electron has lambda = 0.1226 nm; a C60 molecule (720 u) at 200 m/s has 2.7711 pm; a 2000-atom sodium cluster at 100 m/s has 86.746 fm. Each step pushes quantum interference to a larger mass and a smaller wavelength.
qf-s2-p2 = The program prints the three wavelengths. The electron is a conventional matter-wave probe; C60 and sodium clusters require strong sources, long baselines and careful decoherence control.
qf-s3-title = 3 · Positronium matter-wave diffraction
qf-s3-p1 = Positronium is the bound electron-positron state with mass 2 m_e. At 10 eV kinetic energy its de Broglie wavelength is 0.2742 nm, in the range of a crystal or nano-grating. Diffracting a positronium beam tests matter-wave interference for a matter-antimatter system.
qf-s3-p2 = The program prints the 10 eV wavelength; the actual beam must be formed, cooled and detected with coincidence or annihilation techniques.
qf-s4-title = 4 · Timelike Unruh effect analogue
qf-s4-p1 = An accelerated observer sees a thermal Unruh bath with T = hbar a/(2 pi c k_B). For a = 1e18 and 1e20 m/s^2 the temperatures are 4.055 mK and 0.4055 K. A trapped ion whose internal clock is modulated can reproduce the same proper-time response without a physical acceleration.
qf-s4-p2 = The ion's clock modulation plays the role of the accelerated worldline; the program prints the two Unruh temperatures. This is an analogue simulation of a timelike Unruh effect, not an accelerated ion.
qf-s5-title = 5 · The complete program
qf-s5-p1 = The program below computes the Rb recoil, the electron/C60/Na matter wavelengths, the positronium wavelength and the Unruh temperatures in C, JNI and Rust. The reference run is crates/mps-test/examples/applied_frontier_dump.rs.
qf-s5-p2 = These are formula-layer reference calculations. The recoil slit and Unruh sections are scale models, not full interferometer or ion-trap simulations.
qf-s6-title = 6 · Limits
qf-s6-p1 = The recoil-slit section uses a single photon recoil and does not simulate the tweezer potential or the fringe visibility curve. The matter-wave section is the de Broglie relation, not a decoherence model. Positronium diffraction is a wavelength estimate, not a beamline simulation. The Unruh section is the thermal formula; the trap modulation details and detector response are not modeled.

lf-tag = / Basic physics at large facilities
lf-title = Large-facility basic physics: ALADDIN EDM, ISOLDE silver masses and nTOF
lf-desc = A direct electric-dipole-moment measurement, radioactive silver mass measurements for the r-process, and neutron time-of-flight at a 185 m beamline.
lf-s1-title = 1 · ALADDIN electric-dipole-moment search
lf-s1-p1 = A permanent electric dipole moment d would make the energy depend on the field orientation: Delta E = d E and the precession frequency shift is Delta f = 2 d E/h. For d = 1e-26 e cm and E = 1e6 V/m, Delta f = 4.836e-8 Hz and Delta E = 1e-22 eV. Such a tiny shift is why the measurement needs a long spin-coherence time and control of systematics.
lf-s1-p2 = ALADDIN-type measurements look for a CP-violating permanent EDM of a particle; the program prints the frequency and energy shifts for the benchmark d and E.
lf-s2-title = 2 · ISOLDE neutron-rich silver isotopes
lf-s2-p1 = ISOLDE measures masses of neutron-rich silver isotopes such as 129Ag and 130Ag. 129Ag is an N = 82 r-process waiting-point nucleus, so its mass sets the neutron separation and the Q values along the path. In a Penning trap at B = 7 T, an A = 130 ion has cyclotron frequency f_c = qB/(2 pi m) = 0.8269 MHz; a 1 keV mass change moves it by 0.0068 Hz.
lf-s2-p2 = The r-process in neutron-star mergers and supernovae depends on masses and half-lives near N = 82; high-precision Penning-trap masses reduce the nuclear uncertainty. The program prints the cyclotron frequency and the 1 keV frequency shift.
lf-s3-title = 3 · nTOF neutron time-of-flight
lf-s3-p1 = At CERN n_TOF, a 185 m flight path converts time of flight to energy: E = 1/2 m_n (L/t)^2. A 1 eV neutron arrives after 13.375 ms; a 1 keV neutron after 0.423 ms. The time-tagged beam covers meV to GeV energies for capture and fission measurements.
lf-s3-p2 = The program prints the flight times and velocities for 1 eV and 1 keV. The broad energy range makes n_TOF useful for astrophysical reaction rates and nuclear data.
lf-s4-title = 4 · The complete program
lf-s4-p1 = The program below computes the EDM frequency/energy shifts, the Penning-trap cyclotron frequency and the nTOF flight times in C, JNI and Rust. The reference run is crates/mps-test/examples/applied_frontier_dump.rs.
lf-s4-p2 = The formulas are leading-order reference calculations. The EDM benchmark is illustrative; the ISOLDE and nTOF sections show the measurement scale, not an analysis of the facilities' data.
lf-s5-title = 5 · Limits
lf-s5-p1 = The EDM section is a single spin-1/2 energy shift, not a full Ramsey or comagnetometer sequence. The ISOLDE section uses one ion mass and one 1 keV shift; nuclear structure, production and r-process network details are not modeled. The nTOF section is the non-relativistic time-of-flight relation for an ideal flight path.

sp-tag = / Advanced-lab supplement · single photons and magneto-optics
sp-title = Single-photon, magneto-optical and interferometric experiments
sp-desc = A one-photon double slit, Faraday rotation, a magnetic torsion balance and a Fabry-Perot cavity, following the MIT Junior Lab and TeachSpin experiment lists.
sp-s1-title = 1 · Two-slit interference, one photon at a time
sp-s1-p1 = With lambda = 632.8 nm, slit separation d = 0.1 mm and screen distance L = 1 m, the fringe spacing is lambda L/d = 6.328 mm. A 1 pW beam at this wavelength contains 3.186e6 photons per second; attenuating it to a few thousand per second and integrating a photon-counting detector reveals the interference pattern built from individual events.
sp-s1-p2 = The pattern is not produced by photon-photon interference; each detection is a localized event and the fringes emerge statistically. The program prints the fringe spacing and the 1 pW photon rate.
sp-s2-title = 2 · Faraday rotation
sp-s2-p1 = A magnetic field along the propagation direction rotates the polarization by theta = V B L. For fused silica V = 4.4 rad/(T m), B = 0.5 T and L = 0.1 m give theta = 0.220 rad (12.61 degrees). The rotation is sign-sensitive and underlies optical isolators and magneto-optical sensors.
sp-s2-p2 = The Verdet constant depends on wavelength and material; the program prints the rotation for the stated glass and field.
sp-s3-title = 3 · Magnetic torque and torsion balance
sp-s3-p1 = A dipole m = 1e-3 A m^2 in B = 0.5 T feels tau = m B = 5.000e-4 N m. A torsion fiber with kappa = 1e-3 N m/rad and moment of inertia I = 1e-5 kg m^2 oscillates with T = 2 pi sqrt(I/kappa) = 0.628 s. The equilibrium deflection calibrates the magnetic moment.
sp-s3-p2 = The torsion balance turns a magnetic torque into an optical angle; the program prints the torque and the free period.
sp-s4-title = 4 · Fabry-Perot interferometry
sp-s4-p1 = A cavity of length L = 10 mm has a free spectral range FSR = c/(2L) = 14.990 GHz (0.0200 nm at 633 nm). With mirror reflectivity R = 0.95 the finesse is F = pi sqrt(R)/(1 - R) = 61.24, giving a resolution of 244.8 MHz.
sp-s4-p2 = The cavity transmits narrow transmission peaks; scanning the length or wavelength resolves fine and hyperfine structure. The program prints the FSR, finesse and resolution.
sp-s5-title = 5 · The complete program
sp-s5-p1 = The program below computes the two-slit fringe, Faraday rotation, magnetic torsion period and Fabry-Perot parameters in C, JNI and Rust. The reference run is crates/mps-test/examples/advanced_lab_supplement_dump.rs. The selection follows MIT Junior Lab 8.13/8.14 and the TeachSpin two-slit, Faraday-rotation, magnetic-torque and Fabry-Perot instruments.
sp-s5-p2 = The formulas are closed-form reference calculations; no rigid-body solver is used.
sp-s6-title = 6 · Limits
sp-s6-p1 = The two-slit section is the ideal fringe formula, not a photon-counting simulation. Faraday rotation uses a single Verdet constant at one wavelength and ignores temperature and dispersion. The torsion balance is linear and undamped. The Fabry-Perot section uses plane mirrors and neglects absorption and mirror phase dispersion.

nc-tag = / Advanced-lab supplement · noise and quantum control
nc-title = Noise, lock-in detection and quantum control
nc-desc = Johnson and shot noise as metrology, phase-sensitive lock-in detection and the Hahn spin echo, following the TeachSpin noise-fundamentals and quantum-control instruments.
nc-s1-title = 1 · Johnson noise
nc-s1-p1 = A resistor R at temperature T has V_rms = sqrt(4 k_B T R B). With R = 1 Mohm, T = 300 K and B = 10 kHz, V_rms = 12.872 uV. Measuring this noise as a function of R, T and bandwidth gives the Boltzmann constant and tests the fluctuation-dissipation relation.
nc-s1-p2 = The program prints the RMS voltage for the stated resistor, temperature and bandwidth. A real measurement adds amplifier noise and the input capacitance.
nc-s2-title = 2 · Shot noise
nc-s2-p1 = A current I carried by discrete electrons has I_rms = sqrt(2 e I B). At I = 1 nA and B = 10 kHz, I_rms = 1.790 pA; at I = 1 uA it is 56.607 pA. The linear current dependence separates shot noise from thermal noise and gives a measurement of e.
nc-s2-p2 = The program prints the two shot-noise currents for B = 10 kHz; the current source must be quiet and the amplifier bandwidth defined.
nc-s3-title = 3 · Lock-in detection
nc-s3-p1 = A lock-in multiplies the signal by a reference and low-passes it. With a time constant tau = 1 s the equivalent noise bandwidth is 1/(4 tau) = 0.250 Hz. Compared with a 100 kHz bandwidth, the noise falls by sqrt(100000/0.25) = 632.5, the reason a weak signal can be recovered from broadband noise.
nc-s3-p2 = The lock-in also measures phase; the program prints the equivalent bandwidth and the reduction factor. It is the standard detector for modulated optical, magnetic and transport experiments.
nc-s4-title = 4 · Spin echo and quantum control
nc-s4-p1 = A Hahn echo uses pi/2 - tau - pi - tau - pi/2; dephasing is refocused and the echo amplitude is exp(-2 tau/T2). With T2 = 1 ms, tau = 0.5 ms gives 0.3679 and tau = 0.1 ms gives 0.8187. Rabi, Ramsey and echo sequences are the primitive operations of spin-based quantum control.
nc-s4-p2 = The program prints the two echo amplitudes; in the laboratory the pulse lengths and phases are calibrated and the echo train is Fourier analyzed.
nc-s5-title = 5 · The complete program
nc-s5-p1 = The program below computes the Johnson voltage, the shot-noise currents, the lock-in bandwidth/reduction and the spin-echo amplitudes in C, JNI and Rust. The reference run is crates/mps-test/examples/advanced_lab_supplement_dump.rs.
nc-s5-p2 = The selection follows the TeachSpin noise-fundamentals and quantum-control instruments and the MIT Junior Lab emphasis on noise metrology.
nc-s6-title = 6 · Limits
nc-s6-p1 = Johnson noise uses a resistor at uniform temperature with no excess 1/f noise; the shot-noise section assumes a quiet Poisson current. The lock-in is a first-order low-pass model. The spin-echo section is a single exponential T2, not a full master-equation or pulse-shape simulation.

cu-tag = / Advanced-lab supplement · condensed matter and lasers
cu-title = Quantum Hall, Josephson/SQUID, ultrasonics and diode-laser spectroscopy
cu-desc = The quantized Hall resistance, the Josephson flux quantum, pulse-echo ultrasonics and the Doppler-broadened Rb D2 line.
cu-s1-title = 1 · Quantum Hall effect
cu-s1-p1 = A two-dimensional electron gas in a strong field has R_xy = R_K/i with R_K = h/e^2 = 25812.807 ohm, while R_xx vanishes on the plateaus. The i = 1 plateau is the resistance standard; the precision test of h/e^2 is the metrological signature of the quantum Hall effect.
cu-s1-p2 = The program prints the von Klitzing constant. The plateaus require a 2DEG, low temperature and a strong field; the code is the quantized relation, not a Landau-level transport calculation.
cu-s2-title = 2 · Josephson effect and SQUID
cu-s2-p1 = A Josephson junction converts frequency to voltage with V = (h/2e) f; the flux quantum is Phi0 = h/(2e) = 2.067834e-15 Wb. A 1 GHz drive gives 2.0678 uV. A SQUID measures flux through a superconducting loop, reaching a small fraction of Phi0 per root Hz.
cu-s2-p2 = The program prints Phi0 and the 1 GHz voltage. The Josephson relation is the voltage standard; the SQUID is the ultra-sensitive magnetometer built from two junctions.
cu-s3-title = 3 · Ultrasonics
cu-s3-p1 = In water c = 1480 m/s; a 1 MHz wave has lambda = 1.48 mm. A 0.1 m sample gives a pulse-echo time 2L/c = 135.1 us. The same time-of-flight principle images flaws and measures thickness.
cu-s3-p2 = The program prints the pulse-echo time and the 1 MHz wavelength. Transducer bandwidth, attenuation and coupling set the practical resolution.
cu-s4-title = 4 · Diode-laser spectroscopy
cu-s4-p1 = The Rb D2 line is 780.241 nm, or 384.2306 THz. At 300 K the thermal Doppler width is 511.0 MHz (FWHM for Rb-87), much larger than the natural linewidth; saturated absorption recovers the sub-Doppler hyperfine structure. A scanning diode laser and a Rb cell make a compact frequency reference.
cu-s4-p2 = The program prints the D2 frequency and the Doppler width. The laser scan converts time to frequency; the cell provides the absolute reference.
cu-s5-title = 5 · The complete program
cu-s5-p1 = The program below computes the von Klitzing resistance, the flux quantum and 1 GHz voltage, the ultrasonic pulse-echo time and the Rb D2 Doppler width in C, JNI and Rust. The reference run is crates/mps-test/examples/advanced_lab_supplement_dump.rs. The selection follows the TeachSpin condensed-matter, ultrasonics and diode-laser instruments and the MIT Junior Lab list.
cu-s5-p2 = The formulas are closed-form reference calculations; no rigid-body solver is used.
cu-s6-title = 6 · Limits
cu-s6-p1 = The quantum Hall section is the quantization relation, not a disorder/edge-state transport model. The Josephson section is the ideal voltage-frequency relation; SQUID noise and junction capacitance are omitted. Ultrasonics uses a single sound speed and no attenuation. The diode-laser section uses a thermal Gaussian Doppler profile and does not simulate saturated absorption or hyperfine pumping.

ft-tag = / Forum-sourced practicals · tabletop experiments
ft-title = Tabletop experiments from Physics Stack Exchange: light, sound, coupling and cooling
ft-desc = A rotating-mirror speed of light, a grating wavelength measurement, the coin-drop sound puzzle, coupled pendulums, a ping-pong/water bounce and coffee cooling with a spoon.
ft-s1-title = 1 · Speed of light with a rotating mirror
ft-s1-p1 = A light path L = 10 m takes t = 2L/c = 66.71 ns. If the mirror turns at omega = 1000 rad/s, the return beam is deflected by 2 omega t = 1.334e-4 rad; with a 1 m lever arm the spot moves 0.133 mm. Foucault's rotating-mirror method turns this small shift into c.
ft-s1-p2 = The program prints the round-trip time, deflection and spot shift. The actual experiment must know L and omega to similar precision and average out vibration.
ft-s2-title = 2 · Laser-pointer wavelength with a grating
ft-s2-p1 = A grating with 600 lines/mm has d = 1.667 um. For lambda = 650 nm, m = 1 gives sin theta = 0.39 and theta = 22.95 degrees; m = 2 gives 51.26 degrees. Measuring the angle and the order gives the wavelength with a ruler and a CD-style grating.
ft-s2-p2 = The program prints the two diffraction angles. A real pointer may be 635-670 nm; the angle-to-wavelength map is the calibration.
ft-s3-title = 3 · A falling coin's sound is not a mass measurement
ft-s3-p1 = A coin dropped from 1 m lands at 4.429 m/s. With an assumed contact stiffness k = 1e6 N/m and m = 5.67 g the contact time is pi sqrt(m/k) = 2.366e-4 s, suggesting a roughly 2113.6 Hz impact spectrum. The frequency depends on k, geometry and modes as well as mass, so sound alone does not determine the mass.
ft-s3-p2 = The program prints the impact speed, contact time and a model frequency; it is a warning about inverse problems, not a scale. The forum question is answered by showing the missing stiffness information.
ft-s4-title = 4 · Coupled pendulums and normal modes
ft-s4-p1 = Two pendulums of length 1 m and mass 0.2 kg, coupled by a spring k = 0.5 N/m, have symmetric and antisymmetric frequencies f1 = 0.4985 Hz and f2 = 0.6125 Hz. The beat period is 1/(f2 - f1) = 8.772 s. A wire with a point mass shows the same normal-mode splitting when its tension and mass load are tuned.
ft-s4-p2 = The program prints the two mode frequencies and the beat time. The coupled-oscillator picture explains why energy moves back and forth between the two pendulums.
ft-s5-title = 5 · Ping-pong ball and a cup of water
ft-s5-p1 = A ball dropped 0.5 m reaches 3.132 m/s. If the cup impact makes the water rebound upward at the same speed, an elastic collision with an effective water mass 0.1 kg launches a 2.7 g ball at 9.067 m/s, giving a 4.190 m rise. The idealised model shows how a light ball can gain energy from a heavier rebounding mass.
ft-s5-p2 = The program prints the fall speed, rebound speed and rise; the real cup also loses energy to the table and the water jet is not a rigid body.
ft-s6-title = 6 · Cooling coffee with a spoon
ft-s6-p1 = A lumped model with 0.25 kg coffee (cp = 4180 J/kg/K), a 0.03 kg spoon (cp = 500 J/kg/K), ambient 20 C and conductance 2 W/K gives 59.422 C after 300 s without the spoon. Adding the spoon at 20 C first mixes to 89.009 C and then cools to 59.182 C. The spoon adds thermal mass and a small conduction path.
ft-s6-p2 = The program prints the three temperatures. The spoon's main effect is heat capacity; stirring and evaporation would need a larger model.
ft-s7-title = 7 · The complete program
ft-s7-p1 = The program below computes the six tabletop models in C, JNI and Rust. The reference run is crates/mps-test/examples/forum_practicals_dump.rs. The questions are Physics Stack Exchange 357 (home speed of light), 191189 (laser-pointer wavelength), 121879 (coin sound), 267208 (wire/coupled vibration), 562305 (ping-pong and water) and 5265 (coffee with a spoon).
ft-s7-p2 = These are formula-layer reference calculations; no rigid-body solver is used.
ft-s8-title = 8 · Limits
ft-s8-p1 = The speed-of-light model assumes a known angular speed and a small angle. The grating is ideal and the pointer wavelength is assumed. The coin example deliberately lacks stiffness and geometry. The coupled pendulums are linear and the bounce and coffee models are highly simplified; the forum threads are qualitative starting points, not calibrated apparatus.

fm-tag = / Forum-sourced practicals · measurement practice
fm-title = Measurement practice from Physics Stack Exchange: trials, weights, stacking and effective mass
fm-desc = The look-elsewhere effect, a weighted mean, long exposure versus image stacking, and a cyclotron-resonance effective mass.
fm-s1-title = 1 · Look-elsewhere and avoiding self-deception
fm-s1-p1 = A local p = 0.01 is not a discovery if 100 trials were scanned: the global probability is 1 - (1 - 0.01)^100 = 0.6340; 1000 trials give 0.99996. Even a 5-sigma local fluctuation (p = 2.87e-7) scanned over 100 trials becomes 2.87e-5. Blind analysis, pre-registration and independent checks are the practical response.
fm-s1-p2 = The program prints the global probabilities. The forum discussions on avoiding fooling yourself and on next-generation experiments stress the same point: the trials factor is part of the measurement.
fm-s2-title = 2 · Combining repeated measurements
fm-s2-p1 = Three measurements x = 10.00 +- 0.05, 10.10 +- 0.10 and 9.95 +- 0.03 give inverse-variance weights 400, 100 and 1111.1; the weighted mean is 9.971724 with uncertainty 0.024914. The weight is 1/sigma^2 and the combined variance is 1/sum(w).
fm-s2-p2 = The program prints the weighted mean and uncertainty. The method assumes independent Gaussian errors; correlated systematics must be treated separately.
fm-s3-title = 3 · Long exposure versus image stacking
fm-s3-p1 = For a 100 s exposure with 10 e-/s background, 1 e-/s dark and 5 e- read noise, the signal is 1000 e- and the SNR is 1000/sqrt(1000 + 100 + 25) = 29.81. Stacking 100 one-second frames gives the same signal but sqrt(100)*5 = 50 e- of read noise, so SNR = 16.67. Stacking wins only when read noise per frame is negligible or when frames are needed to reject cosmic rays.
fm-s3-p2 = The program prints both SNRs. The comparison is a noise-budget exercise, not an image-processing simulation.
fm-s4-title = 4 · Effective mass from cyclotron resonance
fm-s4-p1 = A resonance at f = 41.8 GHz in B = 0.1 T gives m* = eB/(2 pi f) = 0.06697 m_e. The cyclotron frequency measures the band effective mass; the same resonance is the basis of semiconductor mass metrology.
fm-s4-p2 = The program prints m*/m_e. Real samples add Landau-level broadening, anisotropy and many-body shifts.
fm-s5-title = 5 · The complete program
fm-s5-p1 = The program below computes the look-elsewhere probability, the weighted mean, the two image SNRs and the effective mass in C, JNI and Rust. The reference run is crates/mps-test/examples/forum_practicals_dump.rs. The questions are Physics Stack Exchange 510579 (avoid fooling yourself), 57317 (combining uncertainties), 306036 (stacking versus long exposure) and 241043 (effective mass).
fm-s5-p2 = These are formula-layer reference calculations; no rigid-body solver is used.
fm-s6-title = 6 · Limits
fm-s6-p1 = The look-elsewhere formula assumes independent trials; real searches have correlated trials and a background fit. The weighted mean assumes independent Gaussian errors. The image SNR uses a simple background/dark/read-noise budget. The effective mass is a single isotropic cyclotron resonance, not a full band-structure fit.

cf-tag = / Cross-forum practicals · electronics, chemistry and astronomy
cf-title = Cross-forum lab: four-wire resistance, transimpedance, electrolysis, Moon resolution and Earth radius
cf-desc = Practical measurements from Electronics, Chemistry, Astronomy and Physics Stack Exchange: Kelvin sensing, a photodiode amplifier, Faraday electrolysis, telescope resolution and Eratosthenes.
cf-s1-title = 1 · Four-wire Kelvin resistance
cf-s1-p1 = For R = 10 mOhm and I = 1 A, the true sense voltage is 10.000 mV. A two-wire measurement with 100 mOhm of leads reads 110.0 mV, an 11x error; separate force and sense leads eliminate the lead drop and recover 10 mOhm.
cf-s1-p2 = The program prints the true and two-wire voltages. Four-wire sensing is the standard method for milliohm shunts, contacts and cryogenic leads.
cf-s2-title = 2 · Photodiode transimpedance amplifier
cf-s2-p1 = At 1 uW optical power and 0.6 A/W responsivity the photocurrent is 0.600 uA. A 1 Mohm feedback resistor gives 0.600 V; the feedback capacitor sets the bandwidth: 159.2 kHz at 1 pF and 15.9 kHz at 10 pF.
cf-s2-p2 = The program prints the current, output and two bandwidths. The op-amp holds the diode at virtual ground and converts current to voltage; the capacitor stabilises the loop.
cf-s3-title = 3 · Faraday electrolysis
cf-s3-p1 = Cu2+ reduction has M = 63.55 g/mol and n = 2. One ampere for one hour (3600 C) deposits m = M I t/(nF) = 1.1856 g of copper. The same charge produces 0.4181 L of H2 at STP (n = 2).
cf-s3-p2 = The program prints the copper mass and hydrogen volume. Faraday's laws turn charge into amount of substance; current efficiency is the ratio of measured to predicted mass.
cf-s4-title = 4 · How many pixels is the Moon?
cf-s4-p1 = The Moon subtends 0.518 degrees = 1864.8 arcseconds. At 60 arcseconds per resolution element it is 31.1 pixels across; at 30 arcseconds it is 62.2 pixels, the origin of the "60x60 pixels" estimate. A telescope with aperture D has a diffraction limit near 1.22 lambda/D.
cf-s4-p2 = The program prints the lunar diameter in arcseconds and both pixel counts. The eye's resolution, not the Moon's size, sets the pixel number.
cf-s5-title = 5 · Earth radius from two shadows
cf-s5-p1 = Two sites 800 km apart with a 7.2 degree latitude difference give R = d/theta = 6366.2 km. Eratosthenes used the same geometry with the noon shadow at Alexandria and the Sun overhead at Syene.
cf-s5-p2 = The program prints the radius. The measurement needs a known distance and a careful angle; the result is close to the modern mean radius.
cf-s6-title = 6 · The complete program
cf-s6-p1 = The program below computes the Kelvin error, transimpedance bandwidth, electrolysis yields, lunar pixel count and Earth radius in C, JNI and Rust. The reference run is crates/mps-test/examples/cross_forum_dump.rs. Questions: Electronics Stack Exchange 36086 and 510775, Chemistry Stack Exchange 24314 and 5922, Astronomy Stack Exchange 2398 and Physics Stack Exchange 26427.
cf-s6-p2 = These are formula-layer reference calculations; no rigid-body solver is used.
cf-s7-title = 7 · Limits
cf-s7-p1 = The Kelvin example assumes an ideal current source and a 100 mOhm total lead resistance. The TIA ignores op-amp input current, diode capacitance and noise gain. Electrolysis assumes 100% current efficiency. The Moon pixel count uses a single angular resolution and ignores atmospheric seeing. Eratosthenes assumes a spherical Earth and a known north-south distance.

cp-tag = / Cross-forum practicals · physics measurements
cp-title = Cross-forum physics: LED Planck constant, microwave speed of light, resonance tube, Young's modulus and lunar laser ranging
cp-desc = Home and teaching measurements with light, microwaves, sound, elastic wire and the Moon: five clean ways to turn a forum question into a calibration.
cp-s1-title = 1 · Planck constant with LEDs
cp-s1-p1 = An LED turns on near V0 = hc/(e lambda). For 470, 530 and 630 nm the thresholds are 2.6380, 2.3393 and 1.9680 V. Fitting V0 against 1/lambda gives hc/e = 1.239842e-6 V m and recovers h = 6.626070e-34 J s.
cp-s1-p2 = The program prints the three thresholds and the fit. The real LED has a spread of turn-on voltages; the slope is more robust than any single point.
cp-s2-title = 2 · Speed of light with a microwave oven
cp-s2-p1 = A 2.45 GHz oven has lambda = c/f = 12.236 cm; the hot spots of the standing wave are lambda/2 = 6.118 cm apart. Measuring that spacing and multiplying c = 2 f Delta x gives the speed of light.
cp-s2-p2 = The program prints the wavelength and hot-spot spacing. The turntable and food shape blur the pattern; a chocolate bar or marshmallow array makes it visible.
cp-s3-title = 3 · Speed of sound with a resonance tube
cp-s3-p1 = A 440 Hz tuning fork in a closed tube resonates at L1 = lambda/4 and L2 = 3 lambda/4. For c = 343 m/s, lambda = 0.7795 m, L1 = 0.1949 m, L2 = 0.5847 m and L2 - L1 = 0.3898 m; c = 2 f (L2 - L1).
cp-s3-p2 = The program prints the wavelength and the two resonance lengths. The end correction shifts both lengths but cancels in the difference.
cp-s4-title = 4 · Young's modulus of a wire
cp-s4-p1 = A 1 m steel wire of area 1 mm^2 with a 1 kg load (9.81 N) and E = 200 GPa stretches by Delta L = F L/(A E) = 0.0490 mm. Measuring the extension with a micrometer or a lever gives E.
cp-s4-p2 = The program prints the extension. The wire must be straight and the load below the elastic limit; a thin wire makes the measurement feasible.
cp-s5-title = 5 · Lunar laser ranging
cp-s5-p1 = The Moon at 384400 km gives a round-trip time 2D/c = 2.564 s. A 1 ns timing resolution corresponds to 0.150 m of range; reaching 1 mm needs about 6.7 ps. The Apollo retroreflectors make the Moon a calibrated optical target.
cp-s5-p2 = The program prints the round-trip time and the 1 ns range. The measurement needs a pulsed laser, a telescope and a time-of-flight counter.
cp-s6-title = 6 · The complete program
cp-s6-p1 = The program below computes the LED fit, microwave wavelength, resonance-tube lengths, Young extension and lunar round-trip time in C, JNI and Rust. The reference run is crates/mps-test/examples/cross_forum_dump.rs. Questions: Physics Stack Exchange 267208 and 632189 (elasticity), 121879 (sound), 357 (home speed of light) and Astronomy Stack Exchange 2398 (Moon).
cp-s6-p2 = These are formula-layer reference calculations; no rigid-body solver is used.
cp-s7-title = 7 · Limits
cp-s7-p1 = The LED fit uses the turn-on threshold, not a full I-V model. The microwave measurement assumes a clean standing wave and the nominal 2.45 GHz. The resonance tube is a lossless closed tube; the Young's modulus is a linear elastic wire; the lunar ranging is a single-path geometric time of flight.
