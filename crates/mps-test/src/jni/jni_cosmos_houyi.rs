//! JNI surface: the Hou Yi lesson (ten suns, nine arrows, one planet re-evolving).
//!
//! The myth is a discontinuity in the mass budget, and that is exactly how it is
//! modelled here: phase one integrates a planet around ten suns (one at the
//! barycentre, nine on a ring), then the world is rebuilt with a single sun and the
//! planet's state carried across unchanged. The planet's velocity was matched to ten
//! solar masses, so with only one it is no longer bound — which is the honest answer
//! to "why does the sky calm down": something has to remove that energy.
//!
//! `mps-cosmos` has no "set velocity" or "remove body" entry (the published ABI is
//! additive and frozen), so a state change is expressed as a new world plus a state
//! transfer. The tests below pin the three phases and the numbers the README quotes.

use mps_core::rapier::error::last_error_code;

const G: f64 = 6.674_3e-11;
const M_SUN: f64 = 1.988_92e30;
const AU: f64 = 1.495_978_707e11;
const N_SUNS: usize = 10;

fn test_env() -> ljni::JNIEnv<'static> {
    unsafe { ljni::JNIEnv::from_raw(std::ptr::NonNull::dangling().as_ptr()).unwrap() }
}

fn class() -> ljni::sys::jclass {
    std::ptr::null_mut()
}

fn world(softening: f64) -> i64 {
    // One solver iteration and no CCD: the orbital path is the explicit Yoshida4
    // integrator, so the rapier pipeline only carries pose and collisions here.
    let w = mps::cosmosWorldCreate(test_env(), class(), 10.0, 1, 0, 2, 1, softening * softening);
    assert_ne!(w, 0, "cosmosWorldCreate failed");
    w
}

fn insert(w: i64, mass: f64, p: [f64; 3], v: [f64; 3], radius: f64) -> i64 {
    let b = mps::cosmosSatelliteBuilder(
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
    let id = mps::cosmosWorldInsertBody(test_env(), class(), w, b);
    assert!(id > 0, "insert failed: {}", last_error_code());
    id
}

fn pos(w: i64, b: i64) -> [f64; 3] {
    let mut o = [f64::NAN; 3];
    assert_ne!(
        mps::cosmosBodyTranslationOut(test_env(), class(), w, b, o.as_mut_ptr() as i64),
        0
    );
    o
}

fn vel(w: i64, b: i64) -> [f64; 3] {
    let mut o = [f64::NAN; 3];
    assert_ne!(
        mps::cosmosBodyLinvelOut(test_env(), class(), w, b, o.as_mut_ptr() as i64),
        0
    );
    o
}

fn norm(a: [f64; 3]) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

fn advance(w: i64, n: u32) {
    for _ in 0..n {
        let r = mps::cosmosWorldStep(test_env(), class(), w, 10.0);
        assert_eq!(r, 10_000, "a 10 s step reports 10 000 ms, got {r}");
    }
}

/// Circular speed of one star on a ring of `ring` equal stars around a central star
/// of the same mass: the ring's own pull (`sum csc`) plus the centre's.
fn ring_speed(ring: usize, radius: f64) -> f64 {
    let mut sum = 0.0;
    for k in 1..ring {
        sum += 1.0 / (std::f64::consts::PI * k as f64 / ring as f64).sin();
    }
    let central = G * M_SUN / radius;
    let neighbours = G * M_SUN / (4.0 * radius) * sum;
    (central + neighbours).sqrt()
}

#[test]
fn hou_yi_ten_suns_nine_arrows_one_planet() {
    let ring_radius = 0.05 * AU;
    let planet_r = 0.3 * AU;
    let planet_mass = 5.972e24;
    let v_ring = ring_speed(N_SUNS - 1, ring_radius);

    // ── Phase 1: ten suns, one planet ──
    let w1 = world(2.0e9);
    let central = insert(w1, M_SUN, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 7.0e8);
    assert_ne!(
        mps::cosmosWorldAddNBody(test_env(), class(), w1, central, M_SUN),
        0
    );
    for i in 0..(N_SUNS - 1) {
        let th = std::f64::consts::TAU * i as f64 / (N_SUNS - 1) as f64;
        let (s, c) = th.sin_cos();
        let star = insert(
            w1,
            M_SUN,
            [ring_radius * c, ring_radius * s, 0.0],
            [-v_ring * s, v_ring * c, 0.0],
            7.0e8,
        );
        assert_ne!(
            mps::cosmosWorldAddNBody(test_env(), class(), w1, star, M_SUN),
            0
        );
    }

    // The planet: circular around the whole ten-solar-mass budget.
    let v_planet_10 = (G * N_SUNS as f64 * M_SUN / planet_r).sqrt();
    let planet = insert(
        w1,
        planet_mass,
        [planet_r, 0.0, 0.0],
        [0.0, v_planet_10, 0.0],
        7.0e7,
    );

    advance(w1, 5_000);
    let r_after_ten = norm(pos(w1, planet));
    let v_now = norm(vel(w1, planet));
    println!(
        "phase 1: r = {:.4e} (start {:.4e}), |v| = {:.4e}, v_needed = {:.4e}",
        r_after_ten, planet_r, v_now, v_planet_10
    );
    assert!(
        (r_after_ten - planet_r).abs() / planet_r < 0.10,
        "the planet should hold its orbit around ten suns: {r_after_ten:e}"
    );

    // ── The arrows: nine suns go out, the planet's state is carried across ──
    let state_p = pos(w1, planet);
    let state_v = vel(w1, planet);
    mps::cosmosWorldDestroy(test_env(), class(), w1);

    // ── Phase 2: one sun, the same planet state -> unbound ──
    let w2 = world(2.0e9);
    let sun = insert(w2, M_SUN, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 7.0e8);
    assert_ne!(
        mps::cosmosWorldAddNBody(test_env(), class(), w2, sun, M_SUN),
        0
    );
    let survivor = insert(w2, planet_mass, state_p, state_v, 7.0e7);

    let r0 = norm(state_p);
    let v0 = norm(state_v);
    let v_esc = (2.0 * G * M_SUN / r0).sqrt();
    println!(
        "phase 2: v = {:.4e}, escape = {:.4e}, excess = {:.3}",
        v0,
        v_esc,
        v0 / v_esc
    );
    assert!(
        v0 > v_esc,
        "with one sun the planet must be unbound: v {v0:e} vs escape {v_esc:e}"
    );

    advance(w2, 5_000);
    let r_drifting = norm(pos(w2, survivor));
    println!("phase 2 after 5e4 s: r = {:.4e}", r_drifting);
    assert!(
        r_drifting > r0 * 1.01,
        "an unbound planet must recede: {r_drifting:e} vs {r0:e}"
    );

    // ── Phase 3: the disc (or a second arrow) removes the excess energy ──
    let state_p3 = pos(w2, survivor);
    let state_v3 = vel(w2, survivor);
    mps::cosmosWorldDestroy(test_env(), class(), w2);

    let w3 = world(2.0e9);
    let sun3 = insert(w3, M_SUN, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 7.0e8);
    assert_ne!(
        mps::cosmosWorldAddNBody(test_env(), class(), w3, sun3, M_SUN),
        0
    );
    let r3 = norm(state_p3);
    let v_circ = (G * M_SUN / r3).sqrt();
    let scale = v_circ / norm(state_v3);
    let settled = insert(
        w3,
        planet_mass,
        state_p3,
        [
            state_v3[0] * scale,
            state_v3[1] * scale,
            state_v3[2] * scale,
        ],
        7.0e7,
    );
    println!(
        "phase 3: r = {:.4e}, v_circ = {:.4e} (was {:.4e}, scale {:.3})",
        r3,
        v_circ,
        norm(state_v3),
        scale
    );

    advance(w3, 5_000);
    let r_settled = norm(pos(w3, settled));
    let period = 2.0 * std::f64::consts::PI * r3 / v_circ;
    println!(
        "phase 3 after 5e4 s: r = {:.4e}, period = {:.3e} s ({:.2} yr)",
        r_settled,
        period,
        period / 3.155_76e7
    );
    assert!(
        (r_settled - r3).abs() / r3 < 0.05,
        "the settled planet must hold its radius: {r_settled:e} vs {r3:e}"
    );

    mps::cosmosWorldDestroy(test_env(), class(), w3);
}

/// Builds `n` suns (one at the barycentre, `n - 1` on a ring) plus a planet at
/// `planet_r` on the circular speed for the whole budget, and returns
/// `(world, planet, star_bodies)`.
fn ten_sun_world(n: usize, ring_radius: f64, planet_r: f64) -> (i64, i64, Vec<i64>) {
    let w = world(2.0e9);
    let central = insert(w, M_SUN, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 7.0e8);
    assert_ne!(
        mps::cosmosWorldAddNBody(test_env(), class(), w, central, M_SUN),
        0
    );
    let mut stars = vec![central];
    if n > 1 {
        let v_ring = ring_speed(n - 1, ring_radius);
        for i in 0..(n - 1) {
            let th = std::f64::consts::TAU * i as f64 / (n - 1) as f64;
            let (s, c) = th.sin_cos();
            let star = insert(
                w,
                M_SUN,
                [ring_radius * c, ring_radius * s, 0.0],
                [-v_ring * s, v_ring * c, 0.0],
                7.0e8,
            );
            assert_ne!(
                mps::cosmosWorldAddNBody(test_env(), class(), w, star, M_SUN),
                0
            );
            stars.push(star);
        }
    }
    let v = (G * n as f64 * M_SUN / planet_r).sqrt();
    let planet = insert(w, 5.972e24, [planet_r, 0.0, 0.0], [0.0, v, 0.0], 7.0e7);
    (w, planet, stars)
}

#[test]
fn more_suns_need_more_speed_the_square_root_law() {
    // A planet at the same radius around 1, 3 and 10 solar masses: the circular
    // speed must scale as sqrt(N), and the period as 1/sqrt(N).
    let ring_radius = 0.01 * AU;
    let planet_r = 0.5 * AU;

    let mut measured = Vec::new();
    for n in [1usize, 3, 10] {
        let (w, planet, _stars) = ten_sun_world(n, ring_radius, planet_r);
        let expected = (G * n as f64 * M_SUN / planet_r).sqrt();

        advance(w, 1_200);
        let v = norm(vel(w, planet));
        let r = norm(pos(w, planet));

        assert!(
            (v / expected - 1.0).abs() < 0.02,
            "N={n}: the circular speed should be {expected:e}, measured {v:e}"
        );
        assert!(
            (r - planet_r).abs() / planet_r < 0.05,
            "N={n}: the planet should hold its radius, got {r:e}"
        );
        measured.push((n, v, 2.0 * std::f64::consts::PI * planet_r / v));
        mps::cosmosWorldDestroy(test_env(), class(), w);
    }

    // The period ratio between any two of them is the inverse square root of the
    // mass ratio: 1 : 1/sqrt(3) : 1/sqrt(10).
    let (_, _, t1) = measured[0];
    for &(n, _, t) in &measured[1..] {
        let predicted = t1 / (n as f64).sqrt();
        assert!(
            (t / predicted - 1.0).abs() < 0.02,
            "N={n}: period {t:e} should be {predicted:e}"
        );
    }
}

#[test]
fn shooting_only_some_suns_leaves_a_bound_ellipse() {
    // After the ten-sun phase the planet carries sqrt(G*10M/r). Leave k suns and
    // the escape speed at the same radius is sqrt(G*2kM/r), so the ratio is
    // sqrt(10/k): k=5 is exactly parabolic, k=6 is a bound ellipse, k=1 is a
    // strongly hyperbolic flyout.
    let ring_radius = 0.05 * AU;
    let planet_r = 0.3 * AU;
    let v_ten = (G * 10.0 * M_SUN / planet_r).sqrt();

    for (k, bound) in [(5usize, false), (6, true), (1, false)] {
        let escape = (2.0 * G * k as f64 * M_SUN / planet_r).sqrt();
        let ratio = v_ten / escape;
        let predicted = (5.0 / k as f64).sqrt();
        assert!(
            (ratio / predicted - 1.0).abs() < 1e-9,
            "k={k}: ratio {ratio} should be sqrt(5/k) = {predicted}"
        );
        assert_eq!(bound, ratio < 1.0, "k={k}: bound={bound} but ratio={ratio}");
    }

    // Run the k = 6 case: the planet must be bound and heading for aphelion.
    let (w, planet, _stars) = ten_sun_world(10, ring_radius, planet_r);
    advance(w, 1_000);
    let state_p = pos(w, planet);
    let state_v = vel(w, planet);
    mps::cosmosWorldDestroy(test_env(), class(), w);

    let w6 = world(2.0e9);
    let mut survivors = Vec::new();
    for i in 0..6 {
        let th = std::f64::consts::TAU * (i as f64 + 0.5) / 6.0;
        let (s, c) = th.sin_cos();
        let star = insert(
            w6,
            M_SUN,
            [0.02 * AU * c, 0.02 * AU * s, 0.0],
            [
                -ring_speed(5, 0.02 * AU) * s,
                ring_speed(5, 0.02 * AU) * c,
                0.0,
            ],
            7.0e8,
        );
        assert_ne!(
            mps::cosmosWorldAddNBody(test_env(), class(), w6, star, M_SUN),
            0
        );
        survivors.push(star);
    }
    let survivor = insert(w6, 5.972e24, state_p, state_v, 7.0e7);

    let r0 = norm(state_p);
    let v0 = norm(state_v);

    // Specific orbital energy with six solar masses: negative means bound.
    let mu = 6.0 * G * M_SUN;
    let energy = 0.5 * v0 * v0 - mu / r0;
    assert!(
        energy < 0.0,
        "six suns must leave the planet bound: energy {energy:e}"
    );

    // Semi-major axis from vis-viva, then the eccentricity from the angular momentum.
    let a = 1.0 / (2.0 / r0 - v0 * v0 / mu);
    let h = r0 * v0; // the velocity is perpendicular to the radius here
    let e = (1.0 - h * h / (mu * a)).sqrt();
    assert!(
        a > r0,
        "the new semi-major axis must exceed the current radius: {a:e} vs {r0:e}"
    );
    assert!(
        (0.5..0.85).contains(&e),
        "the new orbit should be a clear ellipse, eccentricity {e}"
    );

    advance(w6, 1_000);
    let r_later = norm(pos(w6, survivor));
    assert!(
        r_later > r0,
        "a bound ellipse heading for aphelion must recede: {r_later:e} vs {r0:e}"
    );

    mps::cosmosWorldDestroy(test_env(), class(), w6);
}
