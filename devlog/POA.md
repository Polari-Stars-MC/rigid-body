#Ideas

- [ ] I01 Evaluate whether cross-frame gravity should retain sector-lattice deltas and translation residuals until the final `Offset` is formed. The query path already has an integer fast path; the force path currently localizes a source to one `f64` coordinate first.
- [ ] I02 Decide whether domain unload should remain an in-memory freeze/cache operation or gain true eviction that removes runtime frames and bodies after a durable archive.
- [ ] I03 Evaluate a time-evolving ephemeris interface for solar and multi-star systems; current builders primarily create epoch states from Kepler elements.
- [ ] I04 Add source-backed atmosphere tail tables and height-dependent solar-activity response when suitable public data and provenance are available.
- [ ] I05 Consider deterministic, query-keyed belt sampling and a spatial index if belt populations need repeatable network/replay behavior or frequent local queries.
- [ ] I06 Consider frame-aware radio propagation if radio is expected to operate across the same scales as FrameScope.
- [ ] I07 Evaluate host-supplied harmonic coefficients or mass-point distributions after the source lifetime and ABI contract are defined.

# Plans

## Objective

Make `mps-cosmos` numerically trustworthy across its supported frame scales, keep physics and persistence paths consistent, and state unsupported cases explicitly. Preserve the crate boundary: `mps-cosmos` must not depend on `mps-core`; shared protocol machinery belongs in `mps-arena`, and pure equations belong in `mps-formula`.

## Standing constraints

- Coordinates in a frame are authoritative. Rapier `translation` is a projected cache; force laws consume relative `Offset` values.
- Keep the eight-level frame hierarchy and existing published C ABI stable. Add ABI surface only; any incompatible contract needs a separately versioned design.
- Keep production tests in the matching `mps-test` mirror. Do not add `#[cfg(test)]` to source crates.
- Every `extern "C"` entry remains behind `ffi_guard`; panics must unwind to that boundary.
- Generate headers and metrics from their sources; never edit generated artifacts by hand.
- Reject unsupported or unrepresentable states explicitly. Do not substitute plausible coordinates or values after a failed conversion.

## Active route

### Audit repair round — 2026-12-16

This round is limited to independently reproducible defects with bounded patches. It does not change published C/JNI names or parameters. Production changes remain paired with behavioral mirror tests; generated metrics are refreshed once after all parallel edits land.

- [x] A0 Restore the acceptance baseline: apply scoped formatting, replace negated partial-order comparisons without changing NaN rejection, and synchronize both README metric tables.
- [x] A1 Correct formula contracts: make J2 quadrupole construction/acceleration agree with zonal gravity, solve coupled state-space frequency response instead of reading only diagonal `A` entries, normalize quantum states with a scaled norm, bound Bessel recurrence work before allocation, and remove the absolute Heisenberg tolerance that dwarfs `H_BAR / 2`.
- [x] A2 Harden the core force queue: require the trailing-storage invariant at the Rust type level for bitmap helpers, and consume/reject a non-finite slot without permanently blocking later valid commands.
- [x] A3 Enforce Cosmos state contracts: reject framed-body archives under unsupported integration modes transactionally, and convert frameless celestial world positions into root-local coordinates before frame-aware force construction.
- [x] A4 Harden selected JNI boundaries: reject whole-logical-size `DirectByteBuffer` mappings for segmented arenas, validate generic typed-input alignment before dereference, reject negative `cosmosWorldStepN` counts instead of mapping them to a successful no-op, and clear stale errors before stepping without erasing errors raised by the step itself.
- [x] A5 Correct engineering contracts: document the actual default `arena` feature, include `mps-test/tests` in the generated test count, and retain the OpenCL integration target in the acceptance procedure.
- [x] A6 Complete core lifecycle behavior: thaw bodies migrating into an enabled non-zero domain, reject degenerate halfspace normals, and register default colliders so detached handles remain publicly accessible. Keep manual-disable versus domain-disable semantics explicit.

Completed 2026-12-16 after five scoped audits, eight parallel implementation assignments and three independent reviews. Review follow-ups added subnormal complex-division and large-complex-Mie regressions and preserved arena errors produced inside `cosmosWorldStepN`. Default and all-feature Clippy passed with `-D warnings`; the full workspace test and release build passed through `xtask verify`; OpenCL passed 6/6, 44 generated Java classes compiled, Web checks passed and 1,303 C declarations matched. Generated `TEST_COUNT` is 2,785. The C-header syntax step was not run because no `cc`, `gcc` or `clang` is on PATH; generated-header regeneration and ABI matching did pass.

Deferred findings have explicit design boundaries and must not be hidden by this repair round:

- [x] A7.1 Add exact domain-lattice separation: cancel sibling Domain indices with `BigInt` before forming an `Offset`, preserve residual coordinates and explicit precision errors, and cover forces across the `2^80 m` boundary.
- [x] A7.2 Route framed arena pose/velocity/impulse commands through authoritative frame-local state, with transactional rejection and read-back checks over multiple steps.
- [x] A7.3 Implement one rotation-aware velocity rebase path for root views, setters, integration writebacks and reparenting, distinguishing local velocity, parent-basis origin velocity and angular transport. Convert parent-basis angular velocity into the local basis for Coriolis/centrifugal terms and reject frozen-body cache writes atomically. Preserve the published endpoint-only `origin_velocity` contract; do not start summing it along ancestors without a separately versioned design.
- [x] A8.1 Prevent Cosmos world/builder address-reuse ABA without changing public pointer signatures; old handles must remain rejected after destroy, consume and allocator reuse.
- [x] A8.2 Extend checked pointer/slice handling to all identified bulk JNI inputs and hand-written vector outputs, including alignment, overflow and canary coverage.
- [x] A8.3 Add one canonical ledger with Java declarations, symbol links and exact-signature checks for hand-written JNI exports, including a negative guard for an unregistered fifth export.
- [x] A8.4 Replace the large retired world shell with a separate pointer-aligned handle shell (16 bytes on Windows x86_64 for both world and builder) that is registered while live and resolves to the real object; release the real world/builder on destroy or consumption while preserving opaque C/JNI pointer handles, the unchanged `CosmosWorld` layout and Rust UFCS. The shell allocation remains permanently leaked by design (now 16 bytes per created handle, still unbounded in count); a strictly bounded generational/token handle model remains separately versioned future work.
- [ ] A8.5 Design a separately versioned generational/token handle contract or slot-reuse model if handle-related memory must be strictly bounded. Do not silently change existing opaque pointer values into tokens or reuse retired handle addresses.

A7.1–A7.3 and A8.1–A8.3 completed 2026-12-16 after interrupted-agent recovery, scoped parallel implementation and independent reviews. Domain separation now scales in BigInt before conversion and falls back on inexact or overflowing intermediates; framed arena commands commit authoritative pose/velocity/impulse with Rapier-compatible body-mode and wake semantics; velocity rebase converts parent-basis angular velocity. Cosmos owning raw-pointer handles use an owning guard, quarantine only the outer shell after retiring it, and keep the published pointer-value contract. JNI bulk pointers are checked and hand-written exports share one canonical ledger. Final generated `TEST_COUNT` is 2,826. Full workspace tests, release build, Clippy, OpenCL, Java, Web, ABI and guard checks passed; header C-syntax verification remains unavailable because no C compiler is on PATH. A8.4 records the remaining unbounded world-shell tombstone cost and the required versioned design for a bounded handle model.

- [x] A9.1 Add GPU-backend module mirror checks with per-backend source-reference validation and behavior/source contracts, and remove the unused direct `fluent 0.16` dependency without changing localization behavior.
- [ ] A9.2 Extend CI structurally: run the OpenCL contract on pull requests, include global Cargo/format/submodule inputs in workflow path filters, pin the verified stable/nightly toolchains, and approve the remaining workflow policy. Workflow-format edits and new toolchain policy require their own approved change.
- [ ] A10 Validate long-horizon model limits: finish framed n-body endpoint synchronization, energy/close-encounter convergence matrices, gravity-seam bounds and coupled tidal orbital reaction without claiming that spin-only tides conserve the full system.

A8.4 and A9.1 completed 2026-12-16. Cosmos world/builder handles now point to separate 16-byte aligned shells that resolve to the real `Box`; destroy/consume releases the real object while keeping the shell allocation and old-handle rejection, so the per-world residue drops from 10,448 bytes to 16 bytes (still unbounded by created-handle count, explicitly tracked as A8.5). A counting-allocator integration test proves real object release. The GPU stack gains per-backend mirror guards plus 23 behavior/source-contract tests, and the unused direct `fluent 0.16` dependency is removed. The generated `TEST_COUNT` is 2,854.

### GPU: f64-only single Vulkan backend — 2026-12-18

Decisions taken with the user: the device computes in f64 (f32 is dropped, not kept as a fallback);
the four loadable backends converge to one raw-Vulkan `mps-vulkan`; the Ascend NPU / OpenCL / wgpu
paths and the unreachable rigid GPU stage are removed. The published host C ABI (`include/*.h`) is
not changed; the loadable GPU contract (`mps-gpu-abi`) is a separately versioned contract and moves
to v2. The design is recorded in `devlog/reports/2026-12-18_gpu-f64-vulkan.md`.

- [x] G1 Move the loadable GPU contract to f64 (ABI v2): f64 stage structs and kernel parameters, `_v2` step symbols, the rigid stage removed from the contract, f32 policy fields marked reserved.
- [x] G2 Move the `rapier` seam to f64: `gpu_host` step structs, the particle and soft packing paths, and the host device conversion (no `as f32` remains on the GPU path).
- [x] G3 Collapse the dispatcher: one candidate (`mps-vulkan`), delete `mps-wgpu`, `mps-cuda`, `mps-cann`, `mps-opencl` and their mirror tests.
- [x] G4 Implement `mps-vulkan` on `ash`: instance/adapter/device selection under the policy, f64 SPIR-V compiled from WGSL in process, the fluid three-pass pipeline, the soft strain limiter. Verified on the machine's GTX 1060: fluid parity with the CPU reference within `1e-12`.
- [x] G5.1 Fix the default probe path: the contract has no `f32` path, so the precision override and the `host_real_bytes` gate are gone; both installed adapters support `shaderFloat64`.
- [x] G5.2 Fix the shared-device drift: the backend keeps no process-wide device cache, so a lost device cannot be handed out again.
- [x] G5.3 Make `MPS_GPU_BACKEND` match its documentation (it orders; it never restricted).
- [x] G5.4 Backend pin/selection semantics: the dispatcher keeps `mps_gpu_select_backend_v1` / `mps_gpu_backend_at_v1` for an embedder that resolves them itself, and `MPS_GPU_BACKEND` is documented as ordering only. No C/JNI entry was added on purpose: the objective requires the published host C ABI to stay unchanged, and a pin entry for a single-candidate stack would grow the surface without changing what a host can reach (`MPS_GPU_LIB` already pins the one library). A future second backend should add the entry together with its own contract.
- [x] G6.1 Rewrite the GPU mirror for the single backend and v2 (34 tests green, with and without a device).
- [x] G6.2 Refresh the generated metrics (`dump-metrics`, `readme-metrics`) and the `devlog/main.md` log entry after the full test run. Full mirror: 2,808 passed / 0 failed / 22 ignored; generated `TEST_COUNT` is 2,832 and the workspace crate count is 16.

### NPU availability on the f64 contract — 2026-12-18

The user asked for NPU/accelerator availability after the f64 convergence. Decisions taken: Intel NPU
(OpenVINO) is excluded outright — its plugin runs compiled graphs, not arbitrary kernels; Intel GPUs
stay covered by `mps-vulkan` (verified: the machine's UHD 630 enumerates as a Vulkan device with
`shaderFloat64`); the Ascend path is restored and emulates f64 with three `f32` limbs (about 72
significant bits, so the parity tolerance stays `1e-12`). There is no Ascend hardware in this
environment, so acceptance is compile-time and contract-level, and the emulation arithmetic is
proven by a Rust reference that the mirror tests against `f64`.

- [x] N1 Add a tested `mps-emu64` reference: `f64` <-> three `f32` limbs (split/combine) and the error-free add/mul/div/sqrt the kernels transliterate. Against an exact rational oracle the worst relative error is `2.5e-22` (about 72 bits); split/combine is bit-exact in `2^-97..2^127`.
- [x] N2 Port the recovered `mps-cann` to ABI v2: f64 stage structs, no rigid stage, `PRECISION_F64`, driver text naming the three-limb emulation, and plane-based buffers. An input at or above `f32::MAX` is refused with `STATUS_INVALID_ARGUMENT` instead of being clamped.
- [x] N3 Rewrite the Ascend C kernels (`fluid.c`, `soft.c`) for the three-limb type and delete the rigid kernel; `tf64.h` was cross-checked bit for bit against the Rust reference on 120 vectors x 9 operations.
- [x] N4 Put `cann` back in the dispatcher candidate list ahead of `vulkan` (so an Ascend machine uses the NPU by default; `MPS_GPU_BACKEND=vulkan,cann` prefers the native-f64 GPU) and keep the reason mapping intact.
- [x] N5 Restore the CANN mirror surface through the dispatcher/contract tests and add 16 emulation parity tests; the guards cover the new crate and the second candidate.
- [x] N6 Update the READMEs, the reason tables, the design note and the generated metrics. Full mirror: 2,824 passed / 0 failed / 22 ignored; generated `TEST_COUNT` is 2,848 and the workspace crate count is 18.

### GPU: Java zero-copy data plane — 2026-12-18 (design)

The user asked how a Java program can obtain GPU results through Vulkan/GPU calls with zero copies.
The design is [reports/2026-12-18_gpu-java-zero-copy.md](reports/2026-12-18_gpu-java-zero-copy.md).
Decisions it takes: the JVM receives a host-visible **GPU region** (header + buffer table + fixed
capacity, page-aligned) and never device-local memory; the v2 stage contract
(`MpsFluidStepV2`/`MpsSoftStepV2` and the `_v2` symbols) is unchanged and the region is an optional
capability behind new optional symbols; the shared arena keeps its protocol and version; extension
use (`VK_EXT_external_memory_host`, `VK_KHR_external_memory_win32`, timeline semaphores) is gated on
a per-adapter probe. The machine's GTX 1060 and UHD 630 both report
`VK_EXT_external_memory_host` and `VK_KHR_external_memory_win32` with a 4096-byte
`minImportedHostPointerAlignment`.

- [ ] J1 `mps-gpu-abi`: `SHARE_VERSION`, region and buffer-view structs, `BUFFER_*` codes, the optional-symbol list; `DEVICE_SYMBOLS` must not grow.
- [ ] J2 `mps-vulkan`: region allocation, per-slot buffer carving, `mps_gpu_buffer_view_v1`, and the share-caps probe.
- [ ] J3 `mps-gpu` and the host loader: resolve the optional symbols, map absence to `STATUS_BACKEND_UNAVAILABLE`, and keep old backends loadable.
- [ ] J4 `mps-core`: the region lifecycle and publish path plus the additive `gpu_region_*`/`gpu_buffer_view` C entries behind `ffi_guard`.
- [ ] J5 `mps-jni`: the region entries and the native-declaration ledger.
- [ ] J6 `GpuRegion.java`, the offset guard, and the `gpu-region` Java smoke test.
- [ ] J7 Tier C: region-carved stage buffers and region-backed `FluidScratch`/`SoftScratch`, with a bit-identical parity and wall-time comparison against the copy path.
- [ ] J8 Tier D: `VK_EXT_external_memory_host` import for a host-owned region, with the alignment and coherence refusals.
- [ ] J9 Tier E: exportable handles plus a timeline semaphore and the documented Java-side import steps; accepted by a Rust import consumer, not a JVM dependency.

### P0 — Close force-coordinate correctness gaps

- [x] P0.1 **Preserve precision through force construction.** The frame-aware gravity path keeps endpoint frame tags, validates resolvability, and uses the sector-lattice separation before rounding. Mirror coverage checks both directions at `±1.25 m`, celestial and n-body terms, same-frame behavior, rotated probe basis, and the `CosmosWorld::step` wiring.
- [x] P0.2 **Make failed frame conversion fail closed.** Different-root and unresolvable frame sources are skipped instead of mixing coordinate systems; frame-local and root-path integration writebacks reject non-finite position or velocity candidates before mutating authoritative state. The cross-root mirror now pins the skip policy.
- [x] P0.3 **Test translation invariance and both integration routes.** Cosmos mirror coverage exercises frame-aware force construction in both integration modes, RapierForce central-body-relative drag, and explicit-integrator center-relative eclipse geometry for solar radiation and solar wind. The explicit path also checks disabled eclipse and unresolved/missing center cases.
- [x] P0.4 **Reconcile the test metric.** `dump-metrics` regenerated the canonical count after the new mirror tests; the prior one-test discrepancy is resolved by the source-derived count.

**P0 exit:** the force path uses frame-compatible relative quantities, invalid conversions cannot produce a plausible force or mutate world state, both integrators pass the shared boundary cases, and the test count has a documented source of truth. Completed 2026-12-14; Cosmos suite: 510 passed, 8 ignored. JNI mode validation was also aligned and covered by one targeted mirror test. Generated workspace `TEST_COUNT` is 2741.

### P1 — Prove integration and force-model limits

- [ ] P1.1 **Check synchronized n-body stepping.** Implemented a shared drifted n-body endpoint snapshot for root-frame Verlet bodies and added a three-body unequal-mass momentum-conservation check (50 × 20 s, relative drift <2e-13). Framed bodies still use the frozen substep-start source snapshot; energy and close-encounter convergence matrices remain outstanding.
- [x] P1.2 **State accuracy limits for dissipative and rotating-frame terms.** Documented and tested the stage/frozen-snapshot behavior: conservative order does not characterize drag, radiation, or frame terms; higher-order modes freeze initial velocity for drag/Coriolis, while centrifugal acceleration follows stage position. CPL spin torque remains opt-in and does not evolve the orbit.
- [ ] P1.3 **Check piecewise gravity seams.** Removed the rotating-frame centrifugal pseudo-acceleration from Cosmos's inertial ellipsoid/SH gravity dispatch, restoring inward gravity and reducing the Earth 10R SH→zonal relative span from 3.46 to 5.4e-7; degree-two SH/J2 parity remains covered. The 2R ellipsoid→SH span (~9.4e-5) and irregular near/far hard-switch behavior remain measured but unbounded; full gradient bounds and GM consistency rules remain open.
- [x] P1.4 **Keep diagnostics honest.** Added finite/extreme/degenerate mirror cases, checked eccentricity results, log-space mean-motion calculations and ABI output validation; documented the legacy Kozai proxy and resonance-ratio limits.

**P1 exit:** each supported integration/force combination has a stated error model and regression coverage; model transitions have measured bounds or an explicit documented limitation.

### P2 — Make frame and archive lifecycle deterministic

- [x] P2.1 **Unify archive restore validation.** Domain archives now explicitly restore beneath an already existing, matching anchor; decode checks unique IDs, a single root, prior parent references, depth, and body/frame references.
- [x] P2.2 **Make domain restore transactional and symmetric.** Restore validates a cloned candidate and commits only after all frame, metadata and body checks/setters succeed; the archive/cache remains available after failure.
- [x] P2.3 **Define graph-edit behavior while a domain is unloaded.** Unloaded subtrees are frozen against graph/body-state edits; class updates now return the generic `UnknownFrame` error, legacy class clear is a documented no-op, and cache locks refresh after registry changes. Nested-domain archives use the deepest cache as authoritative pre-freeze body state; mirrors cover stale-body removal and nested unload/archive/load symmetry.
- [x] P2.4 **Validate frame semantics at persistence boundaries.** Archive decode and restore validate frame structure, handles, parent references, finite fields and bounded depth before commit. Checksums remain corruption detection only.

**P2 exit:** save/load behavior is documented for empty and populated worlds; failed restores leave the world unchanged; unloaded cache state cannot diverge silently from the graph.

### P3 — Align host-facing contracts

- [x] P3.1 **Use one validator for C and JNI construction.** Unknown integration modes and malformed numeric settings produce the same outcome and error meaning through both entry paths; JNI mode validation and its mirror coverage landed with P0. Completed 2026-12-15.
- [x] P3.2 **Specify per-world concurrency and destruction.** Documented that registry membership checks do not pin allocations: hosts must serialize all access and destruction to a given world/builder. JNI liveness probes now consult only registered addresses and do not create temporary references.
- [x] P3.3 **Correct and pin contract documentation.** Corrected the packed-handle encoding comment without changing the ABI and documented error and lifecycle semantics in the generated header/source docs.
- [x] P3.4 **Review recoverable unsupported cases.** Added [the consolidated Cosmos capability table](cosmos-frame-capabilities.md), tying stable refusal codes to implementation paths and distinguishing those from filtered contacts, frozen-domain semantics, and body modes not advanced by frame-local integration.

**P3 exit:** host entry points agree on validation and error semantics; handle lifetime rules are enforceable and documented; every deliberate limitation has an observable refusal path.

### P4 — Improve physical data fidelity when evidence is available

- [ ] P4.1 **Atmosphere data.** No reproducibly transcribed Mars/Titan/Jupiter altitude-density tail tables were available. NASA NSSDCA fact sheets provide reference scalars, not profiles; suitable sources remain Mars-GRAM/Mars standard-atmosphere tables, HASI descent data, and a 1-bar-referenced NASA Glenn Jupiter profile. The current static 1-D tail format lacks environmental-condition/uncertainty metadata, so provenance, datum, and validity coverage must be resolved before adoption.
- [x] P4.2 **Ephemeris reference path.** Added an independent, offline DE441 Horizons comparison over four declared epochs for planetary barycenters and Sun center. This is a reference test, not a new ephemeris default or reader.
- [x] P4.3 **Frame orientation.** Quantified the old fixed-axis attitude error against an SOFA/ERFA c2t06a reference (~119.09 arcsec at the pinned epoch). Follow-up design: an opt-in, explicitly versioned pure-Rust evaluator with two-part TT/UT1 JD and caller-provided xp/yp radians, pinned to independent multi-epoch/polar-motion references; do not infer UTC/EOP or change the legacy +z default. Epoch-driven persistence needs its own versioned archive contract.
- [ ] P4.4 **Long-horizon tides.** Corrected the opt-in CPL spin torque units/sign and tested analytic circular-orbit reaction identities. A world-level mirror now proves enabling tides changes satellite spin while leaving orbital angular momentum/mechanical energy unchanged: this path is deliberately spin-only. Equal-and-opposite orbital force/circularization is unsafe to add narrowly without resolving a unique eligible primary, force aggregation and finite-mass/eccentric-orbit assumptions; coupled long-horizon validation remains outstanding.

**P4 exit:** a model is added only with provenance, a declared validity range, reference comparisons and a compatibility plan for saved worlds.

### Classic experiment tutorials — 2026-12-23

- [x] C1 Add the `classic experiments` chapter group to `mps-web`: kinematics
  (Galileo incline, Atwood, air track), gravitation (Cavendish, Kepler),
  oscillation (pendulum, coupled pendula, Melde), rotation (inertia, gyroscope),
  collisions (Newton's cradle, elastic/inelastic), fluids (Torricelli, Venturi,
  Reynolds) and materials (friction incline, Young's modulus), with C/JNI/Rust
  programs and both locales.
  - [x] C2 Add the runnable `classic_lab_dump` example and record its measured
    readings in the chapters; refresh the `mps-web` CJK data baseline.

### Advanced classic experiments — 2026-12-23

- [x] C3 Add the advanced rotation chapter: trifilar pendulum and parallel-axis
  theorem, gyroscope precession frequency scan and free nutation, and the
  intermediate-axis theorem, with a C/JNI/Rust program.
- [x] C4 Add the fluid laboratory chapter: Pitot/Bernoulli, Reynolds, Darcy and
  local head losses, and jet momentum, with a C/JNI/Rust program.
- [x] C5 Add the advanced materials chapter: tension/compression elastic points,
  a torsion joint test and combined bending-torsion principal stresses, with a
  C/JNI/Rust program.
- [x] C6 Add `classic_lab_advanced_dump`, refresh the navigation and locale
  keys, and raise the `mps-web` CJK data baseline.

### Vibration, engineering and everyday mechanics 鈥?2026-12-23

- [x] C7 Add the vibration/waves chapter: forced resonance, string and ring
  standing waves, Lissajous figures and Kater's reversible pendulum.
- [x] C8 Add the engineering chapter: bearing friction, point-mass ball-mill
  critical speed and damping ratio from free decay.
- [x] C9 Add the everyday-mechanics chapter: Maxwell-wheel/rolling energy,
  rotating-tube critical speed, cart momentum exchange and monkey-and-hunter.
- [x] C10 Add `classic_lab_third_dump`, wire the new pages into the classic
  navigation group and refresh the locale keys and CJK baseline.

### Modern physics and frontier experiments 鈥?2026-12-23

- [x] C11 Add the modern-physics chapter: Zeeman, Franck-Hertz, Millikan and
  the photoelectric effect.
- [x] C12 Add the magnetic-resonance chapter: NMR, ESR, optical pumping and
  Raman spectroscopy.
- [x] C13 Add the condensed-matter chapter: Hall effect, high-Tc
  superconductivity, XRD and scanning probe microscopy.
- [x] C14 Add the nuclear/particle chapter: Mössbauer, Compton, muon lifetime
  and Cherenkov radiation.
- [x] C15 Add the optics/frontier chapter: holography, optical tweezers and
  surface plasmon resonance; add the modern navigation group and
  `modern_physics_dump`.

### Extreme conditions, quantum information and frontier facilities 鈥?2026-12-23

- [x] C16 Add the extreme-conditions chapter: diamond anvil, low-temperature/
  high-field scales, positron annihilation and CT/plasma.
- [x] C17 Add the quantum-information chapter: entangled photons, QKD, NV
  centers and Paul traps.
- [x] C18 Add the modern-optics chapter: nonlinear optics, vortex light,
  optical forces and terahertz.
- [x] C19 Add the frontier-facilities chapter: dark matter, neutrino
  oscillation and atom interferometry; add the frontier navigation group and
  `frontier_physics_dump`.

### General applied, quantum foundations and large facilities 鈥?2026-12-23

- [x] C20 Add the general/applied chapter: wireless power, fuel cell, wind,
  LiDAR, AMR, maglev, eye, air heat engine and high-speed imaging.
- [x] C21 Add the quantum-foundations chapter: recoil slit, matter-wave scale,
  positronium diffraction and timelike Unruh.
- [x] C22 Add the large-facility chapter: ALADDIN EDM, ISOLDE silver masses
  and nTOF; add the applied navigation group and `applied_frontier_dump`.

### Advanced-lab supplements from MIT Junior Lab and TeachSpin 鈥?2026-12-24

- [x] C23 Add the single-photon/magneto-optics chapter: one-photon two-slit,
  Faraday rotation, magnetic torsion and Fabry-Perot.
- [x] C24 Add the noise/quantum-control chapter: Johnson noise, shot noise,
  lock-in detection and Hahn spin echo.
- [x] C25 Add the condensed/ultrasound/laser chapter: quantum Hall, Josephson,
  ultrasonics and Rb D2 diode-laser spectroscopy; add the supplement navigation
  group and `advanced_lab_supplement_dump`.

### Forum-sourced practicals 鈥?2026-12-24

- [x] C26 Add the tabletop chapter: rotating-mirror speed of light, grating
  wavelength, coin sound, coupled pendulums, ping-pong/water and coffee cooling.
- [x] C27 Add the measurement-practice chapter: look-elsewhere, weighted mean,
  image stacking and effective mass; add `forum_practicals_dump`.

### Cross-forum practicals 鈥?2026-12-24

- [x] C28 Add the cross-forum electronics/chemistry/astronomy chapter: Kelvin
  sensing, transimpedance amplifier, electrolysis, Moon resolution and Earth
  radius.
- [x] C29 Add the cross-forum physics chapter: LED Planck constant, microwave
  speed of light, resonance tube, Young's modulus and lunar laser ranging; add
  `cross_forum_dump`.

### Formula-layer gaps from journals 鈥?2026-12-24

- [x] C30 Add `quantum_information`: concurrence, CHSH/Tsirelson, fidelity,
  quantum Fisher information, Cramer-Rao, Lindblad dephasing/amplitude damping
  and entanglement entropy.
- [x] C31 Add `nonequilibrium`: Jarzynski, Crooks, Landauer, Kramers, Einstein,
  Ornstein-Uhlenbeck and entropy-production formulas; refresh metrics/README.

### Cell and molecular formula gaps 鈥?2026-12-24

- [x] C32 Add `cell_mechanics`: Laplace/micropipette tension, Hertz contact,
  power-law rheology, persistent random walk and cell-cycle growth.
- [x] C33 Add `molecular_motion`: Stokes-Einstein/rotational diffusion,
  Michaelis-Menten/Arrhenius/Eyring rates, motor force-velocity, wormlike-chain
  and Rouse formulas; refresh metrics/README.

### Molecular evolution crate 鈥?2026-12-24

- [x] C34 Add the `mps-molecular` crate: particle pair forces, symplectic Euler
  evolution, Berendsen thermostat, spring-damper `BodyLink`, optional
  `mps-core` adapter, mirror tests and a runnable coupling example.

### Mohr mechanics formulas — 2026-12-25

- [x] C35 Add `mohr`: Mohr circle, stress transformation, Mohr-Coulomb
  envelope, principal-stress relation and the two area-moment theorems.

### General chemistry formulas — 2026-12-25

- [x] C36 Add `chemistry`: mole/solution conversions, gas/solution laws,
  equilibrium/acid-base, reaction orders, electrochemistry, surface/polymer
  relations and thermochemistry; add exact `E_CHARGE`/`FARADAY` constants.

### Reaction catalogue — 2026-12-25

- [x] C37 Add `reactions`: 41 balanced common reactions with phases, heating
  temperature/pressure ranges, catalysts, methods and lookup/limiting-reagent
  helpers.

### Chemistry vessel templates — 2026-12-25

- [x] C38 Add `chem_vessel` to `mps-core`: 12 laboratory vessel templates with
  capacities/profiles and a hollow compound-collider builder; Rust API for now.

### Circuit and motor coupling — 2026-12-25

- [x] C39 Add `circuit` formulas (R/L/C networks, transients, RLC, DC armature)
  and `circuit_motor` in `mps-core` to apply a DC motor torque to a rigid body;
  Rust API for now.

### Circuit network, geared motor and host API — 2026-12-25

- [x] C40 Add DC MNA `solve_dc_network`; gearbox, DC-link capacitor,
  inductor/capacitor energy reporting and winding thermal limit; `motor_circuit_*`
  C ABI and JNI methods for Java hosts.

### Electrochemistry and battery — 2026-12-25

- [x] C41 Add `electrochemistry`: Butler-Volmer/Tafel, diffusion currents,
  Warburg/double-layer and battery SOC/Peukert/heat relations; battery source
  in `DcMotorCircuit` with C ABI/JNI setter.

## Deferred ideas

The following are exploration topics, not committed delivery dates: true disk-backed domain eviction; frame-boundary auto-migration; scene interchange and Web interaction; typed Java arena views and snapshot replication; multi-world group stepping; deterministic belt spatial queries; multi-bounce/frame-aware radio; Roche-limit fragmentation; pluggable gravity sources; host-readable profiling and GPU capability negotiation. Promote an idea into the active route only when a concrete user scenario, owner, compatibility boundary and acceptance evidence are identified.

## Completion and release discipline

- Keep each plan item small enough to review independently; update its status and link the implementation log when it lands.
- For physics changes, include analytic/reference cases and invariants, not only “the entry point returned success”.
- For frame/archive changes, test success and failure atomicity, both same-frame and cross-frame cases, and restoration of optional metadata.
- For ABI or arena changes, prove generated-header consistency and protocol/version compatibility; do not repurpose existing symbols or fields.
- Run the relevant crate mirror and CI gates after implementation. If the test count changes, run `dump-metrics` and commit the generated metric with the source change.
