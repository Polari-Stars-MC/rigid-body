//! Coupling tests from particle cloud to volumetric scattering.
//!
//! Key assertions:
//!
//! * the Poly6 kernel is normalized correctly and compactly supported (0 for `r >= h`)
//! * kernel-weighted number density rises as particles cluster
//! * the SPH mass-density → number-density conversion is self-consistent
//! * the integral along a view ray through the cloud grows with particle count and saturates with extinction
//! * the direction must be normalized (otherwise the integration length is distorted)
//! * the bounding box is correct

use mps_formula::tyndall_particles::{
    ParticleOptics, UniformGrid, inscatter_through_particles,
    inscatter_through_particles_accelerated, number_density_from_mass_density,
    particle_cloud_bounds, poly6_kernel, sample_number_density,
};

const EPS: f64 = 1e-12;

#[test]
fn poly6_is_compact_supported() {
    let h = 1.0;
    // Maximum at r = 0.
    let w0 = poly6_kernel(0.0, h).unwrap();
    assert!(w0 > 0.0);
    // Monotonically decreasing as r grows.
    let w_half = poly6_kernel(0.5, h).unwrap();
    assert!(w0 > w_half, "kernel must decrease: {w0} vs {w_half}");
    // Exactly 0 for r >= h (compact support).
    assert_eq!(poly6_kernel(1.0, h).unwrap(), 0.0);
    assert_eq!(poly6_kernel(2.0, h).unwrap(), 0.0);
}

#[test]
fn poly6_matches_the_analytic_formula() {
    let h: f64 = 2.0;
    let r: f64 = 0.5;
    let expect = 315.0 / (64.0 * std::f64::consts::PI * h.powi(9)) * (h * h - r * r).powi(3);
    let got = poly6_kernel(r, h).unwrap();
    assert!(
        (got - expect).abs() / expect < EPS,
        "got {got} expected {expect}"
    );
}

#[test]
fn poly6_rejects_invalid_arguments() {
    assert!(poly6_kernel(-1.0, 1.0).is_none());
    assert!(poly6_kernel(0.5, 0.0).is_none());
    assert!(poly6_kernel(0.5, -1.0).is_none());
    assert!(poly6_kernel(f64::NAN, 1.0).is_none());
    assert!(poly6_kernel(0.5, f64::INFINITY).is_none());
}

/// Number density rises monotonically as particles cluster.
#[test]
fn density_grows_with_particle_count() {
    let h = 1.0;
    let query = [0.0, 0.0, 0.0];
    let sparse = vec![[0.0, 0.0, 0.0], [0.4, 0.0, 0.0]];
    let dense = vec![
        [0.0, 0.0, 0.0],
        [0.4, 0.0, 0.0],
        [0.0, 0.4, 0.0],
        [0.0, 0.0, 0.4],
        [0.25, 0.25, 0.25],
    ];
    let n_sparse = sample_number_density(&sparse, query, h).unwrap();
    let n_dense = sample_number_density(&dense, query, h).unwrap();
    assert!(
        n_dense > n_sparse,
        "more particles must give higher density: {n_dense} vs {n_sparse}"
    );
}

/// Particles beyond the kernel radius contribute nothing.
#[test]
fn density_ignores_distant_particles() {
    let h = 1.0;
    let query = [0.0, 0.0, 0.0];
    let near = vec![[0.1, 0.0, 0.0]];
    let far = vec![[10.0, 0.0, 0.0]];
    let n_near = sample_number_density(&near, query, h).unwrap();
    let n_far = sample_number_density(&far, query, h).unwrap();
    assert!(n_near > 0.0);
    assert_eq!(n_far, 0.0, "particles beyond h must not contribute");
}

#[test]
fn density_rejects_invalid_input() {
    let positions = vec![[0.0, 0.0, 0.0]];
    assert!(sample_number_density(&positions, [0.0, 0.0, 0.0], 0.0).is_none());
    assert!(sample_number_density(&positions, [0.0, 0.0, 0.0], -1.0).is_none());
    assert!(sample_number_density(&positions, [f64::NAN, 0.0, 0.0], 1.0).is_none());
    // Non-finite particles are skipped instead of failing the whole call.
    let dirty = vec![[f64::NAN, 0.0, 0.0], [0.1, 0.0, 0.0]];
    assert!(sample_number_density(&dirty, [0.0, 0.0, 0.0], 1.0).is_some());
}

/// SPH mass density → number density: `n = ρ/m`.
#[test]
fn mass_density_conversion() {
    let n = number_density_from_mass_density(1000.0, 0.001).unwrap();
    assert!((n - 1e6).abs() / 1e6 < EPS);
    // Doubling the mass halves the number density (fewer particles at the same mass density).
    let n2 = number_density_from_mass_density(1000.0, 0.002).unwrap();
    assert!((n2 * 2.0 - n).abs() / n < EPS);
}

#[test]
fn mass_density_conversion_rejects_invalid() {
    assert!(number_density_from_mass_density(-1.0, 0.001).is_none());
    assert!(number_density_from_mass_density(1.0, 0.0).is_none());
    assert!(number_density_from_mass_density(1.0, -0.001).is_none());
    assert!(number_density_from_mass_density(f64::NAN, 0.001).is_none());
}

/// Optical parameter validation: scattering cannot exceed extinction.
#[test]
fn particle_optics_validation() {
    let good = ParticleOptics {
        sigma_sca: 1e-12,
        sigma_ext: 1e-12,
        mass: 1e-6,
    };
    assert!(good.is_valid());

    let bad_albedo = ParticleOptics {
        sigma_sca: 2e-12,
        sigma_ext: 1e-12,
        mass: 1e-6,
    };
    assert!(!bad_albedo.is_valid(), "scattering > extinction");

    let bad_mass = ParticleOptics {
        sigma_sca: 1e-12,
        sigma_ext: 1e-12,
        mass: 0.0,
    };
    assert!(!bad_mass.is_valid());
}

/// Along a view ray through the cloud: more particles mean stronger scattering.
#[test]
fn inscatter_grows_with_particle_count() {
    let optics = ParticleOptics {
        sigma_sca: 1e-12,
        sigma_ext: 1e-12,
        mass: 1e-6,
    };
    let origin = [-2.0, 0.0, 0.0];
    let direction = [1.0, 0.0, 0.0];
    let h = 0.8;

    // Sparse: a few particles along the X axis.
    let sparse: Vec<[f64; 3]> = (0..5).map(|i| [i as f64 * 0.5 - 1.0, 0.0, 0.0]).collect();
    // Dense: the same positions plus a ring of particles around each one.
    let mut dense = sparse.clone();
    for i in 0..5 {
        let x = i as f64 * 0.5 - 1.0;
        dense.push([x, 0.2, 0.0]);
        dense.push([x, 0.0, 0.2]);
        dense.push([x, -0.2, 0.0]);
    }

    let l_sparse =
        inscatter_through_particles(&sparse, optics, origin, direction, 4.0, h, 1.0, 1.0, 64)
            .unwrap();
    let l_dense =
        inscatter_through_particles(&dense, optics, origin, direction, 4.0, h, 1.0, 1.0, 64)
            .unwrap();

    assert!(l_sparse > 0.0, "sparse cloud must scatter something");
    assert!(
        l_dense > l_sparse,
        "denser cloud must be brighter: {l_dense} vs {l_sparse}"
    );
}

/// Brightness is 0 when the view ray misses the cloud.
#[test]
fn inscatter_is_zero_when_ray_misses_the_cloud() {
    let optics = ParticleOptics {
        sigma_sca: 1e-12,
        sigma_ext: 1e-12,
        mass: 1e-6,
    };
    // The cloud sits near the origin and the view ray passes by at y = 100.
    let cloud = vec![[0.0, 0.0, 0.0], [0.2, 0.0, 0.0]];
    let l = inscatter_through_particles(
        &cloud,
        optics,
        [-2.0, 100.0, 0.0],
        [1.0, 0.0, 0.0],
        4.0,
        0.5,
        1.0,
        1.0,
        32,
    )
    .unwrap();
    assert_eq!(l, 0.0, "a ray far from the cloud must see nothing");
}

/// Brightness saturates under strong extinction (far segments are blocked).
#[test]
fn inscatter_saturates_with_high_extinction() {
    let positions: Vec<[f64; 3]> = (0..40).map(|i| [i as f64 * 0.1, 0.0, 0.0]).collect();
    let origin = [-1.0, 0.0, 0.0];
    let direction = [1.0, 0.0, 0.0];

    let low = ParticleOptics {
        sigma_sca: 1e-13,
        sigma_ext: 1e-13,
        mass: 1e-6,
    };
    let high = ParticleOptics {
        sigma_sca: 1e-11,
        sigma_ext: 1e-11,
        mass: 1e-6,
    };

    let l_low =
        inscatter_through_particles(&positions, low, origin, direction, 6.0, 0.6, 1.0, 1.0, 128)
            .unwrap();
    let l_high =
        inscatter_through_particles(&positions, high, origin, direction, 6.0, 0.6, 1.0, 1.0, 128)
            .unwrap();
    // With high extinction the near segments consume the whole budget, so total brightness does not grow linearly with the extinction coefficient.
    assert!(l_low > 0.0 && l_high > 0.0);
    assert!(
        l_high < l_low * 100.0,
        "high extinction must saturate, got {l_high} vs {l_low}"
    );
}

/// The direction must be normalized - otherwise the physical length is wrong, so it is rejected outright.
#[test]
fn inscatter_rejects_unnormalised_direction() {
    let optics = ParticleOptics {
        sigma_sca: 1e-12,
        sigma_ext: 1e-12,
        mass: 1e-6,
    };
    let cloud = vec![[0.0, 0.0, 0.0]];
    let r = inscatter_through_particles(
        &cloud,
        optics,
        [0.0, 0.0, 0.0],
        [2.0, 0.0, 0.0], // not normalized
        1.0,
        0.5,
        1.0,
        1.0,
        8,
    );
    assert!(r.is_none(), "unnormalised direction must be rejected");
}

#[test]
fn inscatter_rejects_invalid_arguments() {
    let optics = ParticleOptics {
        sigma_sca: 1e-12,
        sigma_ext: 1e-12,
        mass: 1e-6,
    };
    let cloud = vec![[0.0, 0.0, 0.0]];
    let o = [0.0, 0.0, 0.0];
    let d = [1.0, 0.0, 0.0];

    // steps = 0
    assert!(inscatter_through_particles(&cloud, optics, o, d, 1.0, 0.5, 1.0, 1.0, 0).is_none());
    // Negative length
    assert!(inscatter_through_particles(&cloud, optics, o, d, -1.0, 0.5, 1.0, 1.0, 8).is_none());
    // Invalid h
    assert!(inscatter_through_particles(&cloud, optics, o, d, 1.0, 0.0, 1.0, 1.0, 8).is_none());
    // Invalid optical parameters
    let bad = ParticleOptics {
        sigma_sca: 2e-12,
        sigma_ext: 1e-12,
        mass: 1e-6,
    };
    assert!(inscatter_through_particles(&cloud, bad, o, d, 1.0, 0.5, 1.0, 1.0, 8).is_none());
}

/// Empty particle cloud → brightness 0 (not an error).
#[test]
fn inscatter_is_zero_for_empty_cloud() {
    let optics = ParticleOptics {
        sigma_sca: 1e-12,
        sigma_ext: 1e-12,
        mass: 1e-6,
    };
    let l = inscatter_through_particles(
        &[],
        optics,
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        1.0,
        0.5,
        1.0,
        1.0,
        8,
    )
    .unwrap();
    assert_eq!(l, 0.0);
}

#[test]
fn bounds_enclose_the_cloud() {
    let cloud = vec![[-1.0, -2.0, -3.0], [1.0, 2.0, 3.0], [0.0, 0.0, 0.0]];
    let (min, max) = particle_cloud_bounds(&cloud).unwrap();
    assert_eq!(min, [-1.0, -2.0, -3.0]);
    assert_eq!(max, [1.0, 2.0, 3.0]);
}

#[test]
fn bounds_reject_empty_or_all_invalid() {
    assert!(particle_cloud_bounds(&[]).is_none());
    assert!(particle_cloud_bounds(&[[f64::NAN, 0.0, 0.0]]).is_none());
    // When only some are valid, use the valid ones.
    let mixed = vec![[f64::NAN, 0.0, 0.0], [1.0, 1.0, 1.0]];
    let (min, _) = particle_cloud_bounds(&mixed).unwrap();
    assert_eq!(min, [1.0, 1.0, 1.0]);
}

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
    let total = tyndall_collect_particles(world, TYNDALL_SOURCE_FLUID, id, std::ptr::null_mut(), 0);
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

    let brute = inscatter_through_particles(&positions, optics, o, d, l, h, ph, li, st).unwrap();
    let fast = inscatter_through_particles_accelerated(&positions, optics, o, d, l, h, ph, li, st)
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
    let brute = inscatter_through_particles(&positions, optics, o, d, l, h, ph, li, st).unwrap();
    let fast = inscatter_through_particles_accelerated(&positions, optics, o, d, l, h, ph, li, st)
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
