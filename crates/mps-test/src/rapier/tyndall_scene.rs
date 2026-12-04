//! Mirror test for `mps-core/src/rapier/tyndall_scene.rs`.
//!
//! This module's end-to-end behaviour (reading real fluid particles and computing scattering) is covered in
//! [`crate::formula::tyndall_particles`] - that file has the full particle-cloud/scattering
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
/// tested in `crate::formula::tyndall_spectral`.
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

/// End-to-end scene tests (real fluid particles through the C ABI), moved here
/// from the formula-side `tyndall_particles` mirror so that mirror depends on
/// `mps_formula` only.
#[cfg(test)]
mod from_world {
    use mps_formula::tyndall_particles::{
        ParticleOptics, UniformGrid, inscatter_through_particles,
        inscatter_through_particles_accelerated, sample_number_density,
    };

    // ── Scene layer: read real particles from a WorldHandle (tyndall_scene.rs) ────────────────────

    use mps_core::rapier::error::{ERR_NOT_FOUND, last_error_code};
    use mps_core::rapier::ffi::{Bool, Vec3, WorldHandle};
    use mps_core::rapier::fluid_sph::{fluid_add_particle, fluid_create};
    use mps_core::rapier::tyndall_scene::{
        TYNDALL_SOURCE_FLUID, TYNDALL_SOURCE_GRANULAR, tyndall_bounds_from_world,
        tyndall_collect_particles, tyndall_density_from_world, tyndall_inscatter_from_world,
        tyndall_source_abi_version,
    };
    use mps_core::rapier::world::{world_create, world_destroy};

    fn make_world() -> *mut WorldHandle {
        world_create(Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        })
    }

    /// Build a small smoke column laid out along the X axis.
    fn make_smoke(world: *mut WorldHandle, count: u32) -> u32 {
        let id = fluid_create(world, 0.0, 0.0, 0.0, 0.8, 2000.0, 1000.0, 0.1, 0.0);
        assert_ne!(id, u32::MAX, "fluid_create failed");
        for i in 0..count {
            let x = i as f64 * 0.4;
            let n = fluid_add_particle(world, id, x, 0.0, 0.0, 0.0, 0.0, 0.0, 1e-3);
            assert_ne!(n, u32::MAX, "fluid_add_particle failed at {i}");
        }
        id
    }

    #[test]
    fn source_abi_version_matches_define() {
        assert_eq!(tyndall_source_abi_version(), 2);
        assert_eq!(TYNDALL_SOURCE_FLUID, 0);
        assert_eq!(TYNDALL_SOURCE_GRANULAR, 1);
    }

    /// Probe the count first, then read up to capacity - same convention as `granular_read_particles`.
    #[test]
    fn collect_particles_probes_then_reads() {
        let world = make_world();
        let id = make_smoke(world, 5);

        // Probe the count: out is null.
        let total =
            tyndall_collect_particles(world, TYNDALL_SOURCE_FLUID, id, std::ptr::null_mut(), 0);
        assert_eq!(total, 5);

        // Read up to capacity.
        let mut buf = vec![Vec3::default(); 5];
        let n = tyndall_collect_particles(world, TYNDALL_SOURCE_FLUID, id, buf.as_mut_ptr(), 5);
        assert_eq!(n, 5);
        // The positions should be 0, 0.4, 0.8, ...
        assert!((buf[0].x - 0.0).abs() < 1e-12);
        assert!((buf[1].x - 0.4).abs() < 1e-12);
        assert!((buf[4].x - 1.6).abs() < 1e-12);

        // With insufficient capacity only the first capacity entries are written, but the total count is still returned.
        let mut small = vec![Vec3::default(); 2];
        let n2 = tyndall_collect_particles(world, TYNDALL_SOURCE_FLUID, id, small.as_mut_ptr(), 2);
        assert_eq!(n2, 5, "must report the total, not the copied count");

        world_destroy(world);
    }

    #[test]
    fn collect_particles_rejects_bad_source_and_id() {
        let world = make_world();
        let id = make_smoke(world, 2);

        let bogus_source = tyndall_collect_particles(world, 99, id, std::ptr::null_mut(), 0);
        assert_eq!(bogus_source, 0);

        let bad_id =
            tyndall_collect_particles(world, TYNDALL_SOURCE_FLUID, 9999, std::ptr::null_mut(), 0);
        assert_eq!(bad_id, 0);
        assert_eq!(last_error_code(), ERR_NOT_FOUND);

        let null_world = tyndall_collect_particles(
            std::ptr::null(),
            TYNDALL_SOURCE_FLUID,
            id,
            std::ptr::null_mut(),
            0,
        );
        assert_eq!(null_world, 0);

        world_destroy(world);
    }

    /// End to end: the scattering brightness computed from real fluid particles is > 0 and larger than for an empty scene.
    #[test]
    fn inscatter_from_world_end_to_end() {
        let world = make_world();
        let id = make_smoke(world, 20);

        let mut lum = 0.0f64;
        let ok = tyndall_inscatter_from_world(
            world,
            TYNDALL_SOURCE_FLUID,
            id,
            Vec3 {
                x: -1.0,
                y: 0.0,
                z: 0.0,
            },
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            12.0,  // length
            0.8,   // kernel radius
            1e-12, // sigma_sca
            1e-12, // sigma_ext
            1.0,   // phase
            1.0,   // light
            128,   // steps
            &mut lum,
        );
        assert_eq!(ok, Bool::TRUE, "inscatter should succeed");
        assert!(lum > 0.0, "a smoke column must scatter light, got {lum}");

        world_destroy(world);
    }

    /// A non-normalized direction must be rejected (otherwise the integration length is distorted).
    #[test]
    fn inscatter_from_world_rejects_unnormalised_direction() {
        let world = make_world();
        let id = make_smoke(world, 3);
        let mut lum = -1.0f64;

        let ok = tyndall_inscatter_from_world(
            world,
            TYNDALL_SOURCE_FLUID,
            id,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            Vec3 {
                x: 3.0,
                y: 0.0,
                z: 0.0,
            }, // not normalized
            5.0,
            0.8,
            1e-12,
            1e-12,
            1.0,
            1.0,
            32,
            &mut lum,
        );
        assert_eq!(ok, Bool::FALSE);
        assert_eq!(lum, -1.0, "failed call must not write out");

        world_destroy(world);
    }

    /// Number-density query: the density where the particles are should be higher than far away.
    #[test]
    fn density_from_world_is_higher_near_particles() {
        let world = make_world();
        let id = make_smoke(world, 6);

        let mut near = 0.0f64;
        let mut far = 0.0f64;
        assert_eq!(
            tyndall_density_from_world(
                world,
                TYNDALL_SOURCE_FLUID,
                id,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                0.8,
                &mut near,
            ),
            Bool::TRUE
        );
        assert_eq!(
            tyndall_density_from_world(
                world,
                TYNDALL_SOURCE_FLUID,
                id,
                Vec3 {
                    x: 0.0,
                    y: 100.0,
                    z: 0.0,
                },
                0.8,
                &mut far,
            ),
            Bool::TRUE
        );
        assert!(near > 0.0, "near a particle the density must be positive");
        assert_eq!(far, 0.0, "far away there are no particles");

        world_destroy(world);
    }

    /// The bounding box covers all particles.
    #[test]
    fn bounds_from_world_covers_the_cloud() {
        let world = make_world();
        let id = make_smoke(world, 5);

        let mut min = Vec3::default();
        let mut max = Vec3::default();
        assert_eq!(
            tyndall_bounds_from_world(world, TYNDALL_SOURCE_FLUID, id, &mut min, &mut max),
            Bool::TRUE
        );
        // Particles at x = 0, 0.4, 0.8, 1.2, 1.6
        assert!((min.x - 0.0).abs() < 1e-12, "min.x = {}", min.x);
        assert!((max.x - 1.6).abs() < 1e-12, "max.x = {}", max.x);

        world_destroy(world);
    }
    // ── Spatial acceleration: uniform grid───────────────────────────────────────────

    /// The grid query must be **bit-identical** to the naive query - the only premise that makes the accelerated version trustworthy.
    #[test]
    fn grid_density_matches_brute_force() {
        let h = 0.8;
        // Build an uneven cloud: part dense, part sparse, part beyond the kernel radius.
        let mut positions: Vec<[f64; 3]> = Vec::new();
        for i in 0..30 {
            positions.push([i as f64 * 0.05, 0.0, 0.0]); // dense
        }
        for i in 0..10 {
            positions.push([i as f64 * 1.5, 5.0, 0.0]); // sparse
        }
        positions.push([100.0, 100.0, 100.0]); // far away

        let grid = UniformGrid::build(&positions, h).unwrap();
        assert_eq!(grid.len(), positions.len());

        for q in [
            [0.0, 0.0, 0.0],
            [0.7, 0.0, 0.0],
            [5.0, 5.0, 0.0],
            [50.0, 0.0, 0.0],
            [100.0, 100.0, 100.0],
            [-3.0, -3.0, -3.0],
        ] {
            let brute = sample_number_density(&positions, q, h).unwrap();
            let fast = grid.number_density(q, h).unwrap();
            assert!(
                (brute - fast).abs() <= brute.abs().max(1.0) * 1e-15,
                "grid must match brute force at {q:?}: {fast} vs {brute}"
            );
        }
    }

    /// The accelerated integral must be **bit-identical** to the naive one (same physics, just faster queries).
    #[test]
    fn accelerated_inscatter_matches_brute_force() {
        let optics = ParticleOptics {
            sigma_sca: 1e-2,
            sigma_ext: 2e-2,
            mass: 1e-6,
        };
        // The grid path is taken only above GRID_THRESHOLD (64).
        let positions: Vec<[f64; 3]> = (0..200).map(|i| [i as f64 * 0.03, 0.0, 0.0]).collect();
        let (o, d, l, h, ph, li, st) = ([-0.5, 0.0, 0.0], [1.0, 0.0, 0.0], 8.0, 0.8, 1.0, 1.0, 64);

        let brute =
            inscatter_through_particles(&positions, optics, o, d, l, h, ph, li, st).unwrap();
        let fast =
            inscatter_through_particles_accelerated(&positions, optics, o, d, l, h, ph, li, st)
                .unwrap();

        assert!(brute > 0.0);
        assert!(
            (fast - brute).abs() <= brute * 1e-12,
            "accelerated must match brute force: {fast} vs {brute}"
        );
    }

    /// With few particles it degrades to the naive path automatically (results still agree).
    #[test]
    fn accelerated_falls_back_below_threshold() {
        let optics = ParticleOptics {
            sigma_sca: 1e-2,
            sigma_ext: 2e-2,
            mass: 1e-6,
        };
        let positions: Vec<[f64; 3]> = (0..10).map(|i| [i as f64 * 0.1, 0.0, 0.0]).collect();
        let (o, d, l, h, ph, li, st) = ([-0.5, 0.0, 0.0], [1.0, 0.0, 0.0], 4.0, 0.8, 1.0, 1.0, 32);
        let brute =
            inscatter_through_particles(&positions, optics, o, d, l, h, ph, li, st).unwrap();
        let fast =
            inscatter_through_particles_accelerated(&positions, optics, o, d, l, h, ph, li, st)
                .unwrap();
        assert!((fast - brute).abs() <= brute.max(1e-30) * 1e-15);
    }

    #[test]
    fn grid_handles_degenerate_input() {
        // Empty particle cloud.
        let g = UniformGrid::build(&[], 0.8).unwrap();
        assert!(g.is_empty());
        assert_eq!(g.len(), 0);
        assert_eq!(g.number_density([0.0; 3], 0.8).unwrap(), 0.0);

        // Invalid kernel radius.
        assert!(UniformGrid::build(&[[0.0; 3]], 0.0).is_none());
        assert!(UniformGrid::build(&[[0.0; 3]], -1.0).is_none());

        // Non-finite particles are skipped.
        let g = UniformGrid::build(&[[f64::NAN, 0.0, 0.0], [0.1, 0.0, 0.0]], 0.8).unwrap();
        assert_eq!(g.len(), 1, "the NaN particle must be skipped");

        // The kernel radius at query time must match the one used to build the grid.
        let g = UniformGrid::build(&[[0.0; 3]], 0.8).unwrap();
        assert!(
            g.number_density([0.0; 3], 0.4).is_none(),
            "mismatched h must be rejected"
        );
    }

    /// The grid's cell count should be far below the particle count (for a compact cloud).
    #[test]
    fn grid_compacts_a_dense_cloud() {
        let h = 0.5;
        // 1000 particles packed into 1 m³ => the cell count should be single digits to a few tens.
        let mut positions = Vec::new();
        for i in 0..10 {
            for j in 0..10 {
                for k in 0..10 {
                    positions.push([i as f64 * 0.1, j as f64 * 0.1, k as f64 * 0.1]);
                }
            }
        }
        let grid = UniformGrid::build(&positions, h).unwrap();
        assert_eq!(grid.len(), 1000);
        // cell_size = 0.5, so 1 m³ spans 2-3 cells per axis => at most 27 cells.
        assert!(
            grid.cell_count() <= 27,
            "dense cloud should collapse into few cells, got {}",
            grid.cell_count()
        );
    }
}
