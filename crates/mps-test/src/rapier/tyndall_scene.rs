//! Mirror test for `mps-core/src/rapier/tyndall_scene.rs`.
//!
//! This module's end-to-end behaviour (reading real fluid particles and computing scattering) is covered in
//! [`crate::rapier::tyndall_particles`] - that file has the full particle-cloud/scattering
//! integration tests. Here we only cover **the module's own entry-point contract**: source enum, error codes, null handling.
//!
//! The physics tests are not duplicated because `tyndall_scene` only moves
//! `mps_formula::tyndall_particles` results into the C ABI; physical correctness belongs to the formula layer.

use mps_core::rapier::error::{
    ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, last_error_code,
};
use mps_core::rapier::ffi::{Bool, Vec3, WorldHandle};
use mps_core::rapier::fluid_sph::{fluid_add_particle, fluid_create};
use mps_core::rapier::tyndall_scene::{
    TYNDALL_SOURCE_FLUID, TYNDALL_SOURCE_GRANULAR, tyndall_bounds_from_world,
    tyndall_collect_particles, tyndall_density_from_world, tyndall_inscatter_from_world,
    tyndall_rgb_from_world, tyndall_source_abi_version, tyndall_spectral_from_world,
};
use mps_core::rapier::world::{world_create, world_destroy};

fn make_world() -> *mut WorldHandle {
    world_create(Vec3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    })
}

fn make_smoke(world: *mut WorldHandle, count: u32) -> u32 {
    let id = fluid_create(world, 0.0, 0.0, 0.0, 0.8, 2000.0, 1000.0, 0.1, 0.0);
    assert_ne!(id, u32::MAX, "fluid_create failed");
    for i in 0..count {
        let x = i as f64 * 0.4;
        fluid_add_particle(world, id, x, 0.0, 0.0, 0.0, 0.0, 0.0, 1e-3);
    }
    id
}

#[test]
fn source_ids_are_stable() {
    // These two numbers end up in the header's `#define`; do not change them casually.
    assert_eq!(TYNDALL_SOURCE_FLUID, 0);
    assert_eq!(TYNDALL_SOURCE_GRANULAR, 1);
    assert_eq!(tyndall_source_abi_version(), 2);
}

#[test]
fn collect_particles_reports_total_not_copied() {
    let world = make_world();
    let id = make_smoke(world, 4);

    let total = tyndall_collect_particles(world, TYNDALL_SOURCE_FLUID, id, std::ptr::null_mut(), 0);
    assert_eq!(total, 4);

    // Insufficient capacity: still returns the total count.
    let mut buf = vec![Vec3::default(); 2];
    let n = tyndall_collect_particles(world, TYNDALL_SOURCE_FLUID, id, buf.as_mut_ptr(), 2);
    assert_eq!(n, 4);

    world_destroy(world);
}

#[test]
fn collect_particles_error_paths() {
    let world = make_world();
    let id = make_smoke(world, 2);

    // Unknown source.
    assert_eq!(
        tyndall_collect_particles(world, 42, id, std::ptr::null_mut(), 0),
        0
    );
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    // Unknown id.
    assert_eq!(
        tyndall_collect_particles(world, TYNDALL_SOURCE_FLUID, 999, std::ptr::null_mut(), 0),
        0
    );
    assert_eq!(last_error_code(), ERR_NOT_FOUND);

    // null world。
    assert_eq!(
        tyndall_collect_particles(
            std::ptr::null(),
            TYNDALL_SOURCE_FLUID,
            id,
            std::ptr::null_mut(),
            0
        ),
        0
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    world_destroy(world);
}

#[test]
fn inscatter_rejects_null_out_and_world() {
    let world = make_world();
    let id = make_smoke(world, 2);

    // null out。
    assert_eq!(
        tyndall_inscatter_from_world(
            world,
            TYNDALL_SOURCE_FLUID,
            id,
            Vec3::default(),
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            1.0,
            0.8,
            1e-12,
            1e-12,
            1.0,
            1.0,
            8,
            std::ptr::null_mut(),
        ),
        Bool::FALSE
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    // null world。
    let mut out = 0.0f64;
    assert_eq!(
        tyndall_inscatter_from_world(
            std::ptr::null(),
            TYNDALL_SOURCE_FLUID,
            id,
            Vec3::default(),
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            1.0,
            0.8,
            1e-12,
            1e-12,
            1.0,
            1.0,
            8,
            &mut out,
        ),
        Bool::FALSE
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    world_destroy(world);
}

#[test]
fn density_and_bounds_reject_null_out() {
    let world = make_world();
    let id = make_smoke(world, 2);

    assert_eq!(
        tyndall_density_from_world(
            world,
            TYNDALL_SOURCE_FLUID,
            id,
            Vec3::default(),
            0.8,
            std::ptr::null_mut()
        ),
        Bool::FALSE
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    assert_eq!(
        tyndall_bounds_from_world(
            world,
            TYNDALL_SOURCE_FLUID,
            id,
            std::ptr::null_mut(),
            std::ptr::null_mut()
        ),
        Bool::FALSE
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    world_destroy(world);
}
/// Full particle-driven, per-channel path: compute the RGB light shaft from real fluid particles.
#[test]
fn spectral_from_world_end_to_end() {
    let world = make_world();
    let id = make_smoke(world, 40);

    let mut r = 0.0f64;
    let mut g = 0.0f64;
    let mut b = 0.0f64;
    // sigma is on the order of 1e-2 so that tau ≫ 1 (see the magnitude notes in tyndall_spectral).
    let ok = tyndall_spectral_from_world(
        world,
        TYNDALL_SOURCE_FLUID,
        id,
        Vec3 {
            x: -0.5,
            y: 0.0,
            z: 0.0,
        },
        Vec3 {
            x: 1.0,
            y: 0.0,
            z: 0.0,
        },
        200.0,
        0.8,
        // Same ratios as the formula-layer tests: sca ∝ λ^-1, abs ∝ λ^-4 (strong absorption at the blue end).
        // red(650) sca=8.46e-3 ext=2.36e-2; blue(450) sca=1.22e-2 ext=7.91e-2.
        8.46e-3, // sca_r
        1.0e-2,  // sca_g
        1.22e-2, // sca_b
        2.36e-2, // ext_r
        3.3e-2,  // ext_g
        7.91e-2, // ext_b
        1.0,     // phase
        1.0,     // light_r
        1.0,     // light_g
        1.0,     // light_b
        128,
        &mut r,
        &mut g,
        &mut b,
    );
    assert_eq!(ok, Bool::TRUE, "spectral inscatter should succeed");
    assert!(r > 0.0 && g > 0.0 && b > 0.0, "r={r} g={g} b={b}");
    // Extinction is strongest at the blue end => red wins.
    assert!(r > b, "blue is attenuated hardest: r={r} b={b}");

    world_destroy(world);
}

#[test]
fn spectral_from_world_rejects_bad_input() {
    let world = make_world();
    let id = make_smoke(world, 3);
    let (mut r, mut g, mut b) = (-1.0f64, -1.0f64, -1.0f64);

    // null out。
    assert_eq!(
        tyndall_spectral_from_world(
            world,
            TYNDALL_SOURCE_FLUID,
            id,
            Vec3::default(),
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0
            },
            1.0,
            0.8,
            1e-2,
            1e-2,
            1e-2,
            4e-2,
            4e-2,
            4e-2,
            1.0,
            1.0,
            1.0,
            1.0,
            8,
            std::ptr::null_mut(),
            &mut g,
            &mut b,
        ),
        Bool::FALSE
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    // Non-normalized direction: fails without writing out.
    assert_eq!(
        tyndall_spectral_from_world(
            world,
            TYNDALL_SOURCE_FLUID,
            id,
            Vec3::default(),
            Vec3 {
                x: 3.0,
                y: 0.0,
                z: 0.0
            },
            1.0,
            0.8,
            1e-2,
            1e-2,
            1e-2,
            4e-2,
            4e-2,
            4e-2,
            1.0,
            1.0,
            1.0,
            1.0,
            8,
            &mut r,
            &mut g,
            &mut b,
        ),
        Bool::FALSE
    );
    assert_eq!((r, g, b), (-1.0, -1.0, -1.0), "failed call must not write");

    world_destroy(world);
}
/// Three-output contract of `tyndall_rgb_from_world`: on success all are written, on failure none is touched.
///
/// Per this file's convention we only cover **the entry-point contract**; the particle-cloud + CIE physics is
/// tested in `crate::rapier::tyndall_spectral`.
#[test]
fn rgb_from_world_writes_three_outputs() {
    let world = make_world();
    let id = make_smoke(world, 40);

    let (mut r, mut g, mut b) = (-1.0f64, -1.0f64, -1.0f64);
    let ok = tyndall_rgb_from_world(
        world,
        TYNDALL_SOURCE_FLUID,
        id,
        1e-6, // diameter
        1.33, // n
        0.0,  // kappa (transparent)
        Vec3 {
            x: -0.5,
            y: 0.0,
            z: 0.0,
        },
        Vec3 {
            x: 1.0,
            y: 0.0,
            z: 0.0,
        },
        6.0, // view length
        0.8, // core radius
        1.0, // phase
        1.0, // incident light
        32,  // steps
        9,   // samples
        &mut r,
        &mut g,
        &mut b,
    );
    assert_eq!(ok, Bool::TRUE, "the rgb entry point should succeed");
    assert!(
        r >= 0.0 && g >= 0.0 && b >= 0.0,
        "all three outputs must be non-negative: ({r}, {g}, {b})"
    );
    assert!(
        r.is_finite() && g.is_finite() && b.is_finite(),
        "all three outputs must be finite"
    );

    world_destroy(world);
}

#[test]
fn rgb_from_world_rejects_invalid_without_writing() {
    let world = make_world();
    let id = make_smoke(world, 10);

    // Null output.
    let (mut g, mut b) = (0.0f64, 0.0f64);
    assert_eq!(
        tyndall_rgb_from_world(
            world,
            TYNDALL_SOURCE_FLUID,
            id,
            1e-6,
            1.33,
            0.0,
            Vec3::default(),
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0
            },
            6.0,
            0.8,
            1.0,
            1.0,
            32,
            9,
            std::ptr::null_mut(),
            &mut g,
            &mut b,
        ),
        Bool::FALSE
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    // Non-normalized direction: fails without writing.
    let (mut r, mut g2, mut b2) = (-1.0f64, -1.0f64, -1.0f64);
    assert_eq!(
        tyndall_rgb_from_world(
            world,
            TYNDALL_SOURCE_FLUID,
            id,
            1e-6,
            1.33,
            0.0,
            Vec3::default(),
            Vec3 {
                x: 3.0,
                y: 0.0,
                z: 0.0
            },
            6.0,
            0.8,
            1.0,
            1.0,
            32,
            9,
            &mut r,
            &mut g2,
            &mut b2,
        ),
        Bool::FALSE
    );
    assert_eq!((r, g2, b2), (-1.0, -1.0, -1.0), "must not write on failure");

    // Unknown source.
    let (mut r3, mut g3, mut b3) = (0.0f64, 0.0f64, 0.0f64);
    assert_eq!(
        tyndall_rgb_from_world(
            world,
            99,
            id,
            1e-6,
            1.33,
            0.0,
            Vec3::default(),
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0
            },
            6.0,
            0.8,
            1.0,
            1.0,
            32,
            9,
            &mut r3,
            &mut g3,
            &mut b3,
        ),
        Bool::FALSE
    );
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    world_destroy(world);
}
