// mps-test: the test mirror for every workspace crate.
//
// One folder per crate, each behind the Cargo feature of the same name so a
// per-crate CI job compiles only what it tests (see Cargo.toml):
//   formula/  mps-formula      (always on)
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
    pub mod chaos;
    pub mod constants;
    pub mod contact_mechanics;
    pub mod continuum;
    pub mod control_theory;
    pub mod convex_decomposition;
    pub mod cosmology;
    pub mod disciplines;
    pub mod domain;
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
    pub mod motors;
    pub mod nuclear;
    pub mod physchem;
    pub mod planetary_science;
    pub mod plasma;
    pub mod quantum;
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
    pub mod cloth;
    pub mod collider;
    pub mod collision_mode;
    pub mod compat;
    pub mod conservation_laws;
    pub mod controller;
    pub mod crbtree;
    pub mod cross_validate;
    pub mod debug_recording;
    pub mod disasters;
    pub mod dop;
    pub mod emag;
    pub mod error;
    // Cross-crate error-code consistency (OPTIMIZATION.md §1, optional hardening).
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
    pub mod belt;
    pub mod bodies;
    pub mod body_role;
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
    // ABI lock test: pin shared_arena constants (OPTIMIZATION.md §10).
    pub mod arena_compat;
    // mps-ffm probe-library contract guard (formula-layer JNI/FFM compatibility) — not
    // part of the rapier mirror tree.
    pub mod ffm_probe;
    // Cross-crate version lock (ARENA_VERSION ↔ ABI_VERSION, OPTIMIZATION.md §N6).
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
    pub mod jni_arg_bounds;
    // JNI null-argument guards: the entries that read a `T` by value out of a caller
    // `long` buffer must report ERR_NULL_POINTER instead of faulting the JVM, and the
    // builder handle must survive `cosmosBuilderLockTranslations`.
    pub mod jni_null_args;
    // Java fixture declarations must remain exact matches for JNI macro exports.
    pub mod jni_signature_consistency;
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
    // Every extern "C" entry must be wrapped in ffi_guard/ffi_scalar (AGENTS.md hard
    // rule) — a cross-cutting audit of the whole rapier tree + the cosmos ffi, not part
    // of the mirror tree.
    pub mod verify_ffi_guard;
    // mps-web metrics.rs ↔ source counts sync (OPTIMIZATION.md §N3).
    pub mod verify_metrics_sync;
    // CI guard test: cross-crate module mirror alignment (OPTIMIZATION.md §8).
    pub mod verify_module_mirror;
}
