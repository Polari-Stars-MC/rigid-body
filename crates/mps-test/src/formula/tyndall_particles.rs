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
    ParticleOptics, inscatter_through_particles, number_density_from_mass_density,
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
