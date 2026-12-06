//! JNI surface: two- and three-star systems and the slingshot (gravity assist).
//!
//! `mps-cosmos` can run a multi-star system without any new API: insert the stars
//! as dynamic bodies and register each one with `cosmosWorldAddNBody`, and the
//! world integrates Newtonian pairwise attraction between every dynamic body.
//! These tests pin the two lessons the README teaches on top of that:
//!
//! - a binary system keeps its separation while a circumbinary planet orbits the
//!   barycentre, and a probe that passes behind a star leaves measurably faster
//!   (the star lends it orbital energy; being 1e27 times heavier, the star barely
//!   notices);
//! - a hierarchical triple keeps both separations, and the same probe trick works
//!   on the outer star.
//!
//! Geometry note that both lessons teach: a slingshot has to be *aimed at where
//! the star will be*, not where it is. The tests predict the star's position at
//! the encounter time from its circular orbit and aim there, which is exactly what
//! the README sample does.

use mps_core::rapier::error::last_error_code;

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

/// A world with `dt = 10 s`, Yoshida4, one Verlet substep and the given
/// n-body softening (m).
fn world(softening: f64) -> i64 {
    let w = mps::cosmosWorldCreate(test_env(), class(), 10.0, 8, 1, 2, 1, softening * softening);
    assert_ne!(w, 0, "cosmosWorldCreate failed");
    w
}

fn insert(w: i64, mass: f64, p: [f64; 3], v: [f64; 3], radius: f64) -> i64 {
    let builder = mps::cosmosSatelliteBuilder(
        test_env(),
        class(),
        mass,
        p[0],
        p[1],
        p[2],
        v[0],
        v[1],
        v[2],
        radius,
    );
    let body = mps::cosmosWorldInsertBody(test_env(), class(), w, builder);
    assert!(body > 0, "insert failed: {}", last_error_code());
    body
}

fn pos(w: i64, b: i64) -> [f64; 3] {
    let mut out = [f64::NAN; 3];
    assert_ne!(
        mps::cosmosBodyTranslationOut(test_env(), class(), w, b, out.as_mut_ptr() as i64),
        0
    );
    out
}

fn vel(w: i64, b: i64) -> [f64; 3] {
    let mut out = [f64::NAN; 3];
    assert_ne!(
        mps::cosmosBodyLinvelOut(test_env(), class(), w, b, out.as_mut_ptr() as i64),
        0
    );
    out
}

fn norm(a: [f64; 3]) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// Steps `n` times at 10 s, failing the test the moment a step is skipped.
fn advance(w: i64, n: u32) {
    for _ in 0..n {
        let r = mps::cosmosWorldStep(test_env(), class(), w, 10.0);
        assert_eq!(r, 10_000, "a 10 s step must report 10 000 ms, got {r}");
    }
}

#[test]
fn binary_system_keeps_its_separation_and_the_probe_gains_speed() {
    // Two 1 M_sun stars, 0.2 AU apart, circular: each sits `r` from the
    // barycentre at `v = sqrt(G M / 2d)`.
    let d = 0.2 * AU;
    let r = d / 2.0;
    let v_star = (G * M_SUN / (2.0 * d)).sqrt();

    let w = world(5.0e9);
    let star_a = insert(w, M_SUN, [-r, 0.0, 0.0], [0.0, -v_star, 0.0], 7.0e8);
    let star_b = insert(w, M_SUN, [r, 0.0, 0.0], [0.0, v_star, 0.0], 7.0e8);
    assert_ne!(
        mps::cosmosWorldAddNBody(test_env(), class(), w, star_a, M_SUN),
        0
    );
    assert_ne!(
        mps::cosmosWorldAddNBody(test_env(), class(), w, star_b, M_SUN),
        0
    );

    // A circumbinary (P-type) planet at 1 AU: five binary separations out, so it
    // orbits the barycentre as if the pair were one 2 M_sun star.
    let r_planet = 1.0 * AU;
    let v_planet = (G * 2.0 * M_SUN / r_planet).sqrt();
    let planet = insert(w, 3.0e24, [r_planet, 0.0, 0.0], [0.0, v_planet, 0.0], 7.0e7);

    // The probe is aimed at where star B will be after `t_enc`, offset by an
    // impact parameter: that offset is what turns a flyby into a slingshot.
    let t_enc = 2.0e5_f64;
    let theta = v_star * t_enc / r;
    let bx = r * theta.cos();
    let by = r * theta.sin();
    let start = [bx + 3.0e10, by - 3.0e10, 0.0];
    let aim = [bx + 4.0e9, by + 4.0e9, 0.0];
    let v_probe = [
        (aim[0] - start[0]) / t_enc,
        (aim[1] - start[1]) / t_enc,
        0.0,
    ];
    let probe = insert(w, 1000.0, start, v_probe, 10.0);

    let v0 = norm(vel(w, probe));
    let momentum_before = {
        let mut sum = [0.0; 3];
        for (body, mass) in [
            (star_a, M_SUN),
            (star_b, M_SUN),
            (planet, 3.0e24),
            (probe, 1000.0),
        ] {
            let v = vel(w, body);
            sum[0] += mass * v[0];
            sum[1] += mass * v[1];
            sum[2] += mass * v[2];
        }
        sum
    };

    advance(w, 20_000);

    let v1 = norm(vel(w, probe));
    let separation = norm(sub(pos(w, star_b), pos(w, star_a)));
    let planet_radius = norm(pos(w, planet));

    // 1. The pair stays bound: the mutual n-body force holds 0.2 AU.
    assert!(
        (separation - d).abs() / d < 0.03,
        "binary separation drifted: {separation:e} vs {d:e}"
    );
    // 2. The circumbinary planet stays on its 1 AU orbit.
    assert!(
        (planet_radius - r_planet).abs() / r_planet < 0.05,
        "planet radius drifted: {planet_radius:e} vs {r_planet:e}"
    );
    // 3. The slingshot: the probe leaves measurably faster than it arrived.
    assert!(
        v1 / v0 > 1.15,
        "the probe should gain speed, v0 = {v0:e} v1 = {v1:e}"
    );
    // 4. Nothing is lost: the total momentum is the one the setup started with,
    //    to within the integrator's rounding.
    let momentum_after = {
        let mut sum = [0.0; 3];
        for (body, mass) in [
            (star_a, M_SUN),
            (star_b, M_SUN),
            (planet, 3.0e24),
            (probe, 1000.0),
        ] {
            let v = vel(w, body);
            sum[0] += mass * v[0];
            sum[1] += mass * v[1];
            sum[2] += mass * v[2];
        }
        sum
    };
    let drift = norm(sub(momentum_after, momentum_before)) / (M_SUN * v_star);
    assert!(drift < 1e-6, "total momentum drifted by {drift:e}");

    mps::cosmosWorldDestroy(test_env(), class(), w);
}

#[test]
fn triple_system_keeps_both_separations_and_the_probe_gains_speed() {
    // Hierarchical triple: a 0.2 AU binary (A, B) plus a 1 M_sun third star (C)
    // at 5 AU. The outer pair is reduced to a two-body problem about the common
    // barycentre, so the whole system starts with zero net momentum.
    let d_inner = 0.2 * AU;
    let r_inner = d_inner / 2.0;
    let v_inner = (G * M_SUN / (2.0 * d_inner)).sqrt();

    let d_outer = 5.0 * AU;
    let m_total = 3.0 * M_SUN;
    let v_rel = (G * m_total / d_outer).sqrt();
    let v_ab = v_rel * (M_SUN / m_total); // the AB pair is twice as heavy as C
    let v_c = v_rel * (2.0 * M_SUN / m_total);
    let ab_from_origin = -d_outer * (M_SUN / m_total);
    let c_from_origin = d_outer * (2.0 * M_SUN / m_total);

    let w = world(5.0e9);
    let star_a = insert(
        w,
        M_SUN,
        [ab_from_origin - r_inner, 0.0, 0.0],
        [0.0, v_ab - v_inner, 0.0],
        7.0e8,
    );
    let star_b = insert(
        w,
        M_SUN,
        [ab_from_origin + r_inner, 0.0, 0.0],
        [0.0, v_ab + v_inner, 0.0],
        7.0e8,
    );
    let star_c = insert(w, M_SUN, [c_from_origin, 0.0, 0.0], [0.0, v_c, 0.0], 7.0e8);
    for (body, mass) in [(star_a, M_SUN), (star_b, M_SUN), (star_c, M_SUN)] {
        assert_ne!(
            mps::cosmosWorldAddNBody(test_env(), class(), w, body, mass),
            0
        );
    }

    // Aim the probe at where star C will be: it moves at only ~15 km/s, so over
    // the encounter it is nearly stationary and the aim is almost its position.
    let t_enc = 1.6e5_f64;
    let c_future = [c_from_origin, v_c * t_enc, 0.0];
    let start = [c_future[0] + 3.0e10, c_future[1] - 3.0e10, 0.0];
    let aim = [c_future[0] + 3.5e9, c_future[1] + 3.5e9, 0.0];
    let v_probe = [
        (aim[0] - start[0]) / t_enc,
        (aim[1] - start[1]) / t_enc,
        0.0,
    ];
    let probe = insert(w, 1000.0, start, v_probe, 10.0);
    let v0 = norm(vel(w, probe));

    advance(w, 16_000);

    let v1 = norm(vel(w, probe));
    let inner = norm(sub(pos(w, star_b), pos(w, star_a)));
    let outer_ab = [
        (pos(w, star_a)[0] + pos(w, star_b)[0]) / 2.0,
        (pos(w, star_a)[1] + pos(w, star_b)[1]) / 2.0,
        0.0,
    ];
    let outer = norm(sub(pos(w, star_c), outer_ab));

    // Both separations hold: the hierarchy is stable over the encounter.
    assert!(
        (inner - d_inner).abs() / d_inner < 0.05,
        "inner pair drifted: {inner:e} vs {d_inner:e}"
    );
    assert!(
        (outer - d_outer).abs() / d_outer < 0.05,
        "outer pair drifted: {outer:e} vs {d_outer:e}"
    );
    // And the flyby past the outer star still changes the probe's speed.
    assert!(
        (v1 / v0 - 1.0).abs() > 0.03,
        "the flyby should change the probe's speed: v0 = {v0:e} v1 = {v1:e}"
    );

    mps::cosmosWorldDestroy(test_env(), class(), w);
}
