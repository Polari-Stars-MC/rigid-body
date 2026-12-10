//! mps-cosmos - space rigid-body simulation.
//!
//! Maintains a physics world for space scenes on top of `rapier3d-f64`, using the celestial data, gravity models and integrators provided by
//! `mps-formula` to apply celestial gravity, n-body mutual attraction and
//! environmental perturbation forces.
//!
//! Unlike `mps-core`, this crate is a standalone space simulation harness that owns its own
//! `RigidBodySet`/`PhysicsPipeline` and similar backends, and only reuses the pure
//! computation functions of `mps-formula`, without touching `mps-core`'s C ABI / shared arena / force-law registry.
//!
//! The C ABI of mps-cosmos is exported by the `ffi` module (the `cosmos_*` symbols), cbindgen generates
//! `include/cosmos.h` from it, and `mps-jni` (JNI) and `mps-ffm` (FFM)
//! both consume it.

// C ABI entry points validate raw pointers at the boundary (null checks plus
// `ffi_guard`), so the safe-fn-raw-pointer lint is noise here.
#![allow(clippy::not_unsafe_ptr_arg_deref)]

// The whole of rapier3d is no longer exposed outside the workspace (`mps_cosmos::rapier3d::...` used to be
// mps-jni's way of naming types); only the value types that appear in public API signatures are re-exported on demand,
// so downstream code (mps-jni) can `use mps_cosmos::{RigidBodyBuilder, RigidBodyHandle, Vector}` directly.
// The FFI surface (cosmos.h) goes through the opaque `bodies::CosmosRigidBodyBuilder` wrapper,
// and bare rapier type names no longer appear there.
pub(crate) extern crate rapier3d;

pub use rapier3d::prelude::{RigidBodyBuilder, RigidBodyHandle, Vector};

/// H. Time breakdown of the `explicit_substep` phases (env-gated, zero cost by default).
///
/// Only called by `world::explicit_substep` when the environment variable `COSMOS_PROFILE=1` is set.
/// A `thread_local` accumulator records the cumulative time and call count of 4 phases (collect / refresh / advance /
/// writeback); the first call prints a header, after which a share snapshot is printed every 1000 substeps
/// to stdout with the fixed prefix `[COSMOS-PROFILE]` so that it is easy to grep.
///
/// When `COSMOS_PROFILE` is not set, the `profile_phase!` macro in `world.rs` short-circuits and does
/// not enter this function, so it costs nothing and pollutes no number or semantics (honouring "the original method is unchanged").
#[doc(hidden)]
pub fn __cosmos_profile_record(phase: &'static str, elapsed: std::time::Duration) {
    use std::cell::RefCell;
    thread_local! {
        static ACC: RefCell<Option<ProfileAcc>> = const { RefCell::new(None) };
    }
    struct ProfileAcc {
        collect_ns: u64,
        refresh_ns: u64,
        advance_ns: u64,
        writeback_ns: u64,
        steps: u64,
    }
    ACC.with(|acc| {
        let mut g = acc.borrow_mut();
        let a = g.get_or_insert_with(|| {
            println!(
                "[COSMOS-PROFILE] step  phase%  collect   refresh   advance  writeback  (all µs, cumulative)"
            );
            ProfileAcc { collect_ns: 0, refresh_ns: 0, advance_ns: 0, writeback_ns: 0, steps: 0 }
        });
        match phase {
            "collect" => a.collect_ns += elapsed.as_nanos() as u64,
            "refresh" => a.refresh_ns += elapsed.as_nanos() as u64,
            "advance" => a.advance_ns += elapsed.as_nanos() as u64,
            "writeback" => a.writeback_ns += elapsed.as_nanos() as u64,
            _ => {}
        }
        a.steps += 1;
        if a.steps % 1000 == 0 {
            let total = a.collect_ns + a.refresh_ns + a.advance_ns + a.writeback_ns;
            let total = total.max(1);
            let pct = |ns: u64| format!("{:5.1}%", ns as f64 * 100.0 / total as f64);
            println!(
                "[COSMOS-PROFILE] {:>5}  {:>7}  {:>7}  {:>7}  {:>7}  (total {:.1} ms)",
                a.steps,
                pct(a.collect_ns),
                pct(a.refresh_ns),
                pct(a.advance_ns),
                pct(a.writeback_ns),
                total as f64 / 1e6,
            );
        }
    });
}

pub mod arena;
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
pub mod domain;
pub mod domain_registry;
pub mod domain_store;
pub mod error;
pub mod exoplanets;
pub mod ffi;
pub mod flight;
pub mod frame_replay;
pub mod frame_scope;
pub mod frames;
pub mod galaxy;
pub mod gravity;
pub mod integrator;
pub mod offset;
pub mod orbit;
pub mod orbit_diagnostics;
pub mod perturbation;
pub mod radio;
pub mod sector;
pub mod solar_system;
pub mod star_system;
pub mod storage;
pub mod world;
pub mod world_store;

pub use world::{CosmosWorld, CosmosWorldConfig};
