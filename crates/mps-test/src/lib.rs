// mps-test: the test mirror for every workspace crate.
//
// One folder per crate, each behind the Cargo feature of the same name so a
// per-crate CI job compiles only what it tests (see Cargo.toml):
//   formula/  mps-formula      (always on)
//   arena/    mps-arena         feature `arena`
//   unsafe_/  mps-unsafe        feature `unsafe_`
//   rapier/   mps-core          feature `core`; named after `mps_core::rapier`
//   cosmos/   mps-cosmos        feature `cosmos`
//   ffm/      mps-ffm           feature `ffm`
//   jni/      mps-jni           feature `jni`
//   web/      mps-web           feature `web`
//   guards/   repository scans  feature `guards`

// This crate only has content under `cfg(test)`: everything it produces is a
// `#[test]` function, and `#[test]` functions **exist only in a test build**. So in a
// non-test build (`cargo build -p mps-test`, plus the lib target that
// `clippy --all-targets` compiles on the side) no module finds a user and the build
// reports unused_imports / dead_code.
//
// Those two lints are meaningless in this build mode — this is not "there is dead
// code to clean up", it is "the whole crate is supposed to be empty in this mode".
// So they are exempted precisely under not(test), **without** an unconditional
// allow: in a test build (the only meaningful one) both lints still apply, and a
// genuinely unused import still fails the build.
//
// The other route is to move each file's top-level `#[test]` items into
// `#[cfg(test)] mod tests { … }` (130 of the 155 files in the crate do this; it is
// the convention). But the remaining 21 deviating files hold cross-file top-level
// helpers, so a wholesale move would rename the tests at the same time, and the
// benefit stops at the lint layer — not worth it. A real structural unification
// should be its own full-migration round.
#![cfg_attr(not(test), allow(unused_imports, dead_code))]

/// Mirrors `mps-formula/src`.
pub mod formula {
    pub mod acoustics;
    pub mod astrophysics;
    pub mod bessel;
    pub mod biomechanics;
    pub mod celestial_data;
    pub mod cell_mechanics;
    pub mod chaos;
    pub mod chemistry;
    pub mod circuit;
    pub mod constants;
    pub mod contact_mechanics;
    pub mod continuum;
    pub mod control_theory;
    pub mod convex_decomposition;
    pub mod cosmology;
    pub mod disciplines;
    pub mod domain;
    pub mod electrochemistry;
    pub mod electromagnetism;
    pub mod ephemeris;
    pub mod ephemeris_bodies;
    pub mod exoplanets;
    pub mod galactic_dynamics;
    pub mod galaxy_data;
    pub mod gravitational_models;
    pub mod heliophysics;
    pub mod high_energy_astro;
    pub mod integrators;
    pub mod material_mechanics;
    pub mod math;
    pub mod mohr;
    pub mod molecular_motion;
    pub mod motors;
    pub mod nonequilibrium;
    pub mod nuclear;
    pub mod physchem;
    pub mod planetary_science;
    pub mod plasma;
    pub mod quantum;
    pub mod quantum_information;
    pub mod reactions;
    pub mod relativity;
    pub mod rotor;
    pub mod scientists;
    pub mod softbody;
    pub mod stellar;
    pub mod stellar_bodies;
    pub mod superfluidity;
    pub mod thermodynamics;
    pub mod topology;
    pub mod transmission;
    pub mod tyndall;
    pub mod tyndall_particles;
    pub mod tyndall_spectral;
    pub mod voronoi;
    pub mod wave_optics;
}

/// Mirrors `mps-arena/src`.
///
/// The shared-arena protocol both arena crates speak: header wire format, SPSC
/// command ring, segmented layout and slot bookkeeping. It depends on neither
/// `mps-core` nor `mps-cosmos`, so these tests pin the protocol itself rather
/// than one implementation of it.
#[cfg(feature = "arena")]
pub mod arena {
    pub mod header;
    pub mod holes;
    pub mod layout;
    // The record-driven publisher (`mps_arena_publish_frame_v1`): the one entry
    // that lets a shipped `mps-arena` library publish a host's frame.
    pub mod publish;
    pub mod ring;
    pub mod segments;
}

/// Mirrors `mps-mode-abi/src`: the access-mode bundle contract.
///
/// The type-only contract the host library and the optional mode libraries
/// (`mps-arena`, `mps-unsafe`) share: the descriptor a mode library publishes,
/// the magic and ABI version that make a stale one refusable, and the status
/// codes the host reports. The crate is one file, so the mirror is one module;
/// it also checks the descriptors the two optional libraries actually publish,
/// which is the half of the handshake no single crate can test about itself.
#[cfg(feature = "mode_abi")]
pub mod mode_abi {
    // The descriptor contract: the status codes `check_descriptor` answers with,
    // the name helper, and the two libraries' published descriptors.
    pub mod contract;
    // Contract v2: the record-driven publisher's structs, symbol and status
    // codes, plus the fact that `mps-arena` really exports the entry.
    pub mod publish;
}

/// Mirrors `mps-unsafe/src`.
///
/// The `sun.misc.Unsafe` accessor: the metadata surface that describes an arena
/// to a host which cannot use `java.lang.foreign`, and the C entries a native
/// host reads it from. Two of the six tests here are cross-checks the two arena
/// crates cannot make about themselves - they write one body through each crate's
/// real flush path and read the bytes back at the offsets `mps-unsafe` publishes;
/// see the file docs.
#[cfg(feature = "unsafe_")]
pub mod unsafe_ {
    pub mod abi;
    pub mod layout;
}

/// Mirrors `mps-core/src/rapier`.
#[cfg(feature = "core")]
pub mod rapier {
    pub mod acoustics_ffi;
    pub mod aerodynamics;
    pub mod analytic_reference;
    pub mod anvilkit;
    pub mod articulation;
    pub mod astrocalc;
    pub mod balloon;
    pub mod batch;
    pub mod body_spatial_index;
    pub mod bounds;
    pub mod bridge;
    pub mod character_body;
    pub mod chem_vessel;
    pub mod circuit_motor;
    pub mod cloth;
    pub mod collider;
    pub mod collision_mode;
    pub mod compat;
    pub mod conservation_laws;
    pub mod contact_impulse;
    pub mod controller;
    pub mod crbtree;
    pub mod cross_validate;
    pub mod debug_recording;
    pub mod disasters;
    pub mod dop;
    pub mod emag;
    pub mod error;
    // Cross-crate error-code consistency (optional hardening).
    pub mod error_consistency;
    pub mod events;
    pub mod ffi;
    pub mod ffi_finiteness;
    pub mod fluid;
    pub mod fluid_sph;
    pub mod force_queue;
    pub mod force_queue_integration;
    pub mod forces;
    pub mod fracture;
    pub mod fracture_mesh;
    // Real-physics validation series: friction / restitution energetics (Coulomb
    // cone + bounce speed ratio + static-friction hold)
    pub mod friction_restitution_energy;
    pub mod granular;
    // The loadable GPU stack: loader, device adapter and registration entries.
    pub mod gpu;
    // Real-physics validation series: granular angle of repose (friction
    // monotonicity + symmetry / conservation)
    pub mod granular_repose;
    pub mod hair;
    pub mod ingress;
    pub mod interaction;
    pub mod joints;
    pub mod matmech;
    pub mod minecraft;
    pub mod mirror;
    pub mod molecular;
    pub mod neural;
    pub mod nucphys;
    pub mod parallel;
    pub mod particle_pipeline;
    pub mod performance_matrix;
    pub mod plasma_ffi;
    // Precision-ladder comparison: precision, speed and memory of f64 / i128 / robust /
    // exact rationals — the landing guard for that decision. Crosses precision layers and
    // is not part of the mirror tree.
    pub mod precision_ladder;
    pub mod qphys;
    pub mod query;
    pub mod record_replay;
    pub mod registry;
    pub mod rel;
    pub mod rigid_body;
    pub mod rope;
    pub mod rope_knot;
    pub mod rtree;
    pub mod schedule;
    pub mod sensor;
    pub mod servo_body;
    pub mod shared_arena;
    pub mod sleep_wake;
    pub mod soft_body;
    pub mod soft_data;
    pub mod soft_pipeline;
    pub mod soft_upstream;
    pub mod spaceflight;
    pub mod terrain_gravity;
    pub mod thermo;
    pub mod tire_model;
    pub mod trajectory;
    pub mod tyndall_scene;
    pub mod vehicle;
    pub mod volcano;
    pub mod voxel;
    pub mod world;
}

/// Mirrors `mps-cosmos/src`.
#[cfg(feature = "cosmos")]
pub mod cosmos {
    pub mod abi_contract;
    pub mod arena;
    // Command-protocol parity guard: compares the mps-cosmos command table,
    // slot geometry and handshake against mps-core's, so it needs both crates.
    #[cfg(feature = "core")]
    pub mod arena_protocol_parity;
    pub mod belt;
    pub mod bodies;
    pub mod body_blast;
    pub mod body_center;
    pub mod body_rcs;
    pub mod body_reentry;
    pub mod body_ring;
    pub mod body_role;
    pub mod body_separation;
    pub mod body_slosh;
    pub mod celestial_rotation;
    pub mod central_body_switch;
    pub mod convergence;
    // Compares a cosmos world against an mps-core world, so it needs both
    // crates and runs only when `core` is enabled as well.
    #[cfg(feature = "core")]
    pub mod cross_world;
    pub mod domain;
    pub mod domain_registry;
    pub mod domain_store;
    pub mod drag_terminal_velocity;
    pub mod drift_matrix;
    pub mod error;
    pub mod exoplanets;
    pub mod ffi;
    pub mod flight;
    pub mod frame_replay;
    pub mod frame_scope;
    pub mod frames;
    pub mod galaxy;
    pub mod gravity;
    pub mod hohmann_transfer_validation;
    pub mod integrator;
    pub mod long_orbit;
    pub mod offset;
    pub mod orbit;
    pub mod orbit_diagnostics;
    pub mod perturbation;
    pub mod precision_at_scale;
    pub mod radio;
    // Three-stage launch-to-orbit ascent on the real engine: the Δv ledger a
    // README table quotes (mass is a build-time property, so staging is one
    // world per stage; thrust only exists through the arena command ring).
    pub mod rocket;
    pub mod sector;
    pub mod solar_system;
    pub mod star_system;
    pub mod storage;
    pub mod world;
    pub mod world_store;
}

/// mps-ffm probe library, ABI version pins and the shared-arena layout lock.
#[cfg(feature = "ffm")]
pub mod ffm {
    // ABI lock test: pin shared_arena constants.
    pub mod arena_compat;
    // mps-ffm probe-library contract guard (formula-layer JNI/FFM compatibility) — not
    // part of the rapier mirror tree.
    pub mod ffm_probe;
    // Cross-crate version lock (ARENA_VERSION ↔ ABI_VERSION).
    pub mod version_consistency;
}

/// JNI exports, their Java fixture signatures, and the header symbol link check.
#[cfg(feature = "jni")]
pub mod jni {
    // ABI symbol guard: every name declared in `rigid_body.h` / `cosmos.h` must be
    // linkable in the default build, so the header cannot promise a symbol that a
    // `#[cfg(feature = ...)]` block compiles out.
    pub mod abi_symbols;
    // Element counts on the JNI / C ABI boundary: an inconsistent pointer/count pair must
    // be rejected by an explicit upper bound before the first read.
    pub mod jni_anvilkit_bridge;
    pub mod jni_arg_bounds;
    // JNI null-argument guards: the entries that read a `T` by value out of a caller
    // `long` buffer must report ERR_NULL_POINTER instead of faulting the JVM, and the
    // builder handle must survive `cosmosBuilderLockTranslations`.
    pub mod jni_null_args;
    // The two solar-system lessons the README teaches: a moon gravity source and the
    // Hill radius, plus a miniature replay of both demos.
    // Deterministic belt sampling: one description instead of 100 000 bodies.
    pub mod jni_cosmos_belt;
    pub mod jni_cosmos_chain;
    // The flight-controller lifecycle: attach / replace / dispose a controller whose C entry
    // takes the published `CosmosFlightConfig` by pointer, then prove the principal-inertia
    // override the trim solver consumes survives the round trip (`jni_cosmos_flight`).
    pub mod jni_cosmos_flight;
    pub mod jni_cosmos_houyi;
    // The radio id encoding (`f64::from_bits` / `to_bits`) and the input hardening of the bulk
    // radio entries, driven through the real JNI surface.
    pub mod jni_cosmos_radio;
    pub mod jni_cosmos_solar;
    pub mod jni_cosmos_stars;
    // The SPH particle pipeline and the Tyndall spectral read-out: the JNI mirror of
    // `fluid_sph` / `particle_pipeline` / `tyndall_scene`, which used to be C-ABI only.
    pub mod jni_pipeline_surface;
    // The launching pad from Java: create the world, register Earth, enable drag,
    // create the arena, push one `AddForce` and step — the wiring `cosmos::rocket`
    // flies natively.
    pub mod jni_rocket;
    // Java fixture declarations must remain exact matches for JNI macro exports.
    pub mod jni_signature_consistency;
    // Exponential atmosphere density through the JNI scalar query.
    pub mod jni_spaceflight;
    // The access-mode probe (`mps::modes`): candidate file names, the "no library
    // in this directory" path, and the bit mask the Java surface answers with.
    pub mod mode_probe;
}

/// The loadable GPU stack: the C contract, the loader and the registration entries.
#[cfg(feature = "gpu")]
pub mod gpu;

/// Molecular-layer evolution and rigid-body coupling.
#[cfg(feature = "molecular")]
pub mod molecular {
    pub mod core_coupling;
    pub mod coupling;
    pub mod particle;
    pub mod system;
    pub mod vec3;
}

/// mps-web locale coverage.
#[cfg(feature = "web")]
pub mod web {
    // mps-web locale coverage guard — kept outside source crates per repository rules.
    pub mod web_i18n_coverage;
    // Regression coverage for the `xtask web-audit` guards: raw-string and comment
    // hazards in the literal scanner, sidebar reachability, duplicate ids, metric
    // card literals, ABI symbols in page examples, and unused Fluent keys.
    pub mod web_audit_guards;
}

/// Whole-repository source scans: mirror layout, comment language, ffi_guard coverage, metrics sync, docs index, no inline `#[cfg(test)]`.
#[cfg(feature = "guards")]
pub mod guards {
    // English-only comment rule (AGENTS.md §3) as a non-blocking ratchet: the
    // current amount of CJK text is frozen and may only go down.
    pub mod comment_language;
    // Documentation index consistency guard (docs/ reachability, relative links,
    // documentation number consistency, docs pointers) — not part of the rapier mirror
    // tree.
    pub mod docs_index_consistency;
    // Guard: a source crate must not inline a #[cfg(test)] module (tests live in mps-test).
    pub mod no_inline_cfg_test;
    // README scale-table sync guard: the marked block and the intro bullet of both
    // READMEs must carry the values `metrics.rs` generates (POA s204).
    pub mod readme_metrics;
    // Every extern "C" entry must be wrapped in ffi_guard/ffi_scalar (AGENTS.md hard
    // rule) — a cross-cutting audit of the whole rapier tree + the cosmos ffi, not part
    // of the mirror tree.
    pub mod verify_ffi_guard;
    // mps-web metrics.rs ↔ source counts sync.
    pub mod verify_metrics_sync;
    // CI guard test: cross-crate module mirror alignment.
    pub mod verify_module_mirror;
}

// ---------------------------------------------------------------------------
// Shared fixtures
//
// The crate root is the one place the module-mirror guard does not police: every
// folder below must mirror a production source file one-to-one, so a fixture
// that several mirror files need has no home inside the tree. Keeping it here
// leaves exactly one copy of each, and a config change reaches every test that
// depends on it.
// ---------------------------------------------------------------------------

/// The empty cosmos world used by the orbit, frame, galaxy and exoplanet suites.
#[cfg(feature = "cosmos")]
pub(crate) mod cosmos_fixtures {
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration};
    use rapier3d::prelude::Vector;

    /// A world with no gravity, a one-day step, four solver iterations, no CCD
    /// and single-substep Verlet orbits.
    ///
    /// Seven mirror files built this literal themselves; the values are what the
    /// periapsis, frame-scope and precision assertions are calibrated against, so
    /// they must not drift apart.
    pub(crate) fn world() -> CosmosWorld {
        CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 1.0,
            solver_iterations: 4,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            orbit_integration: OrbitIntegration::Verlet,
            verlet_substeps: 1,
            ..CosmosWorldConfig::default()
        })
    }
}

/// The uniform-pitch symmetric rotor shared by the blade-element, performance
/// and flight-dynamics suites.
pub(crate) mod rotor_fixtures {
    use mps_formula::rotor::RotorParams;

    /// Radius 5.4 m, two blades, 0.20 m chord, 0.05 m hinge offset, thin-airfoil
    /// lift slope, no zero-lift angle, `Cd0` 0.012 and `k` 0.05.
    pub(crate) fn rotor() -> RotorParams {
        RotorParams {
            radius: 5.4,
            n_blades: 2,
            chord: 0.20,
            hinge_offset: 0.05,
            lift_slope: 2.0 * std::f64::consts::PI,
            zero_lift_alpha: 0.0,
            profile_cd0: 0.012,
            cd_k: 0.05,
        }
    }
}

/// Filesystem helpers shared by the repository guards.
///
/// Three guards needed `project_root`, three needed `collect_rs_files` and three
/// needed the sibling-crate path; each carried its own copy of the same walk.
#[cfg(any(feature = "guards", feature = "jni"))]
pub(crate) mod fixture_paths {
    use std::fs;
    use std::path::{Path, PathBuf};

    /// The repository root, two levels above `crates/mps-test`.
    pub(crate) fn project_root() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .and_then(Path::parent)
            .expect("crates/mps-test has the crates/ and repository-root parents")
            .to_path_buf()
    }

    /// `crates/<subdir>`: the directory (or `src` subdirectory) of a sibling crate.
    pub(crate) fn sibling_crate_dir(subdir: &str) -> PathBuf {
        project_root().join("crates").join(subdir)
    }

    /// Every `.rs` file under `dir`, recursively, in directory order.
    pub(crate) fn collect_rs_files(dir: &Path) -> Vec<PathBuf> {
        let mut out = Vec::new();
        collect_rs_files_into(dir, &mut out);
        out
    }

    /// Same walk as [`collect_rs_files`], appending to an existing buffer.
    pub(crate) fn collect_rs_files_into(dir: &Path, out: &mut Vec<PathBuf>) {
        let Ok(entries) = fs::read_dir(dir) else {
            return;
        };
        for entry in entries.flatten() {
            let p = entry.path();
            if p.is_dir() {
                collect_rs_files_into(&p, out);
            } else if p.extension().and_then(|s| s.to_str()) == Some("rs") {
                out.push(p);
            }
        }
    }
}
