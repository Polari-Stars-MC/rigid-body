//! JNI surface: deterministic belt sampling (the asteroid-belt lesson).
//!
//! A belt is an orbit family plus a seed, not a body list: the host keeps one
//! small description and asks for the `index`-th body on demand, so a 100 000-rock
//! belt costs one struct instead of 100 000 rigid bodies. These tests pin the
//! three entries the lesson uses and the contracts they promise:
//!
//! - the same index always yields the same body, and two seeds differ;
//! - every derived body sits inside the semi-major-axis annulus it was drawn from;
//! - the near-field sample is a sample, not an enumeration: its cost is the budget,
//!   and it reports truncation instead of silently dropping hits;
//! - an unusable description is rejected by `cosmosBeltValidate` before anything is
//!   derived, and a null description is reported instead of dereferenced.

use mps_core::rapier::error::last_error_code;
use mps_cosmos::ffi::{CosmosBeltParticle, CosmosBeltSpec};

/// Gravitational constant (m^3 kg^-1 s^-2).
const G: f64 = 6.674_3e-11;
/// Solar mass (kg).
const M_SUN: f64 = 1.988_92e30;
/// Astronomical unit (m).
const AU: f64 = 1.495_978_707e11;

fn test_env() -> ljni::JNIEnv<'static> {
    // SAFETY: the value is only passed to bodies that ignore `_env`.
    unsafe { ljni::JNIEnv::from_raw(std::ptr::NonNull::dangling().as_ptr()).unwrap() }
}

fn class() -> ljni::sys::jclass {
    std::ptr::null_mut()
}

fn world() -> i64 {
    let w = mps::cosmosWorldCreate(test_env(), class(), 10.0, 8, 1, 2, 1, 0.0);
    assert_ne!(w, 0, "cosmosWorldCreate failed");
    w
}

/// The main belt: 2.2 to 3.3 AU, low eccentricity and inclination, 100 000 rocks.
fn main_belt(parent: u32) -> CosmosBeltSpec {
    CosmosBeltSpec {
        parent,
        mu: G * M_SUN,
        semi_major_axis_min: 2.2 * AU,
        semi_major_axis_max: 3.3 * AU,
        eccentricity_min: 0.0,
        eccentricity_max: 0.2,
        inclination_min: 0.0,
        inclination_max: 0.2,
        phase_min: 0.0,
        phase_max: std::f64::consts::TAU,
        radius_min: 1.0e3,
        radius_max: 5.0e5,
        count: 100_000,
        seed: 42,
    }
}

fn particle(spec: &CosmosBeltSpec, index: u64) -> Option<CosmosBeltParticle> {
    let mut out = CosmosBeltParticle {
        frame: u32::MAX,
        x: f64::NAN,
        y: f64::NAN,
        z: f64::NAN,
        radius_m: f64::NAN,
    };
    let status = mps::cosmosBeltParticle(
        test_env(),
        class(),
        spec as *const CosmosBeltSpec as i64,
        index as i64,
        &mut out as *mut CosmosBeltParticle as i64,
    );
    (status == 0).then_some(out)
}

#[test]
fn belt_sampling_is_deterministic_and_inside_its_annulus() {
    let w = world();
    let root: u32 = mps::cosmosFrameAddRoot(test_env(), class(), w)
        .try_into()
        .unwrap();
    assert_ne!(root, 0, "a root frame is needed for the belt parent");
    let spec = main_belt(root);
    let spec_ptr = &spec as *const CosmosBeltSpec as i64;

    assert_eq!(mps::cosmosBeltValidate(test_env(), class(), spec_ptr), 0);

    // The same index always yields the same body.
    let first = particle(&spec, 7).expect("index 7 must derive");
    let again = particle(&spec, 7).expect("index 7 must derive again");
    assert_eq!(first.x.to_bits(), again.x.to_bits());
    assert_eq!(first.y.to_bits(), again.y.to_bits());

    // A neighbouring index is a different body, and a different seed is a
    // different belt.
    let neighbour = particle(&spec, 8).expect("index 8 must derive");
    assert_ne!(first.x, neighbour.x);
    let mut other_seed = spec;
    other_seed.seed = 43;
    let reseeded = particle(&other_seed, 7).expect("the reseeded belt must derive");
    assert_ne!(first.x, reseeded.x);

    // Every body sits between perihelion and aphelion of the annulus it came from.
    let inner = spec.semi_major_axis_min * (1.0 - spec.eccentricity_max);
    let outer = spec.semi_major_axis_max * (1.0 + spec.eccentricity_max);
    for index in 0..200u64 {
        let p = particle(&spec, index).expect("every index must derive");
        let r = (p.x * p.x + p.y * p.y + p.z * p.z).sqrt();
        assert!(
            r >= inner * 0.999 && r <= outer * 1.001,
            "index {index} at r = {r:e} outside {inner:e}..{outer:e}"
        );
        assert_eq!(
            p.frame, root,
            "the coordinate is in the belt's parent frame"
        );
        assert!(
            p.radius_m >= spec.radius_min && p.radius_m <= spec.radius_max,
            "radius {} outside the declared range",
            p.radius_m
        );
    }

    mps::cosmosWorldDestroy(test_env(), class(), w);
}

#[test]
fn near_field_sample_is_budgeted_and_reports_truncation() {
    let w = world();
    let root: u32 = mps::cosmosFrameAddRoot(test_env(), class(), w)
        .try_into()
        .unwrap();
    let spec = main_belt(root);
    let spec_ptr = &spec as *const CosmosBeltSpec as i64;

    let mut out = vec![
        CosmosBeltParticle {
            frame: 0,
            x: 0.0,
            y: 0.0,
            z: 0.0,
            radius_m: 0.0,
        };
        16
    ];
    let mut written = 0u32;

    // A huge query radius with a small budget: the sample cannot see everything,
    // so the entry must say "truncated" rather than pretend it enumerated.
    let status = mps::cosmosBeltParticlesNear(
        test_env(),
        class(),
        spec_ptr,
        root as i32,
        2.7 * AU,
        0.0,
        0.0,
        10.0 * AU,
        20_000,
        out.as_mut_ptr() as i64,
        out.len() as i32,
        &mut written as *mut u32 as i64,
    );
    assert_ne!(
        status, 0,
        "a sample that overflowed its capacity reports truncation"
    );
    assert_eq!(written as usize, out.len(), "every slot must be filled");
    for p in &out {
        let d = ((p.x - 2.7 * AU).powi(2) + p.y * p.y + p.z * p.z).sqrt();
        assert!(
            d <= 10.0 * AU * 1.001,
            "a hit outside the query radius: {d:e}"
        );
    }

    // A tight radius with a generous budget: nothing to report and no truncation.
    let mut narrow = out.clone();
    let mut written_narrow = 0u32;
    let status = mps::cosmosBeltParticlesNear(
        test_env(),
        class(),
        spec_ptr,
        root as i32,
        2.7 * AU,
        0.0,
        0.0,
        1.0e6,
        2000,
        narrow.as_mut_ptr() as i64,
        narrow.len() as i32,
        &mut written_narrow as *mut u32 as i64,
    );
    assert_eq!(
        status, 0,
        "a budget that fits its capacity is not truncated"
    );

    mps::cosmosWorldDestroy(test_env(), class(), w);
}

#[test]
fn an_unusable_belt_is_rejected_before_anything_is_derived() {
    let w = world();
    let root: u32 = mps::cosmosFrameAddRoot(test_env(), class(), w)
        .try_into()
        .unwrap();

    // e_max must stay below 1: at 1.5 the family would reach escape.
    let mut bad = main_belt(root);
    bad.eccentricity_max = 1.5;
    let status = mps::cosmosBeltValidate(test_env(), class(), &bad as *const CosmosBeltSpec as i64);
    assert_ne!(status, 0, "an eccentricity of 1.5 must be rejected");

    // An inverted semi-major axis range is rejected too.
    let mut inverted = main_belt(root);
    inverted.semi_major_axis_max = 1.0 * AU;
    assert_ne!(
        mps::cosmosBeltValidate(
            test_env(),
            class(),
            &inverted as *const CosmosBeltSpec as i64
        ),
        0
    );

    // A null description is reported, not dereferenced.
    let status = mps::cosmosBeltValidate(test_env(), class(), 0);
    assert_ne!(status, 0);
    let _ = last_error_code();

    mps::cosmosWorldDestroy(test_env(), class(), w);
}
