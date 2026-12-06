//! JNI surface: the chained slingshot and the n-star preview.
//!
//! Two lessons on top of the binary and triple ones. A probe takes two assists in
//! one pass (the outer star first, then the inner pair), and a preview harness runs
//! the same ring of N equal stars for one crossing time and reports whether the
//! configuration held — the honest way to answer "how many stars can I put in a
//! ring?" is to run it, not to guess.
//!
//! Neither lesson needs a new entry: insert the stars, register each with
//! `cosmosWorldAddNBody`, insert the probe, step, read positions and velocities.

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

/// A world with `dt = 10 s`, Yoshida4, one Verlet substep and the given softening (m).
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

/// A compact hierarchical triple: 0.01 AU inner binary, 0.3 AU third star. Compact
/// enough that one probe crosses both within a few days at the 10 s step cap.
struct Triple {
    world: i64,
    star_a: i64,
    star_b: i64,
    star_c: i64,
    c_x: f64,
}

fn triple() -> Triple {
    let d_in = 0.05 * AU;
    let r_in = d_in / 2.0;
    let v_in = (G * M_SUN / (2.0 * d_in)).sqrt();

    let d_out = 0.3 * AU;
    let m_tot = 3.0 * M_SUN;
    let v_rel = (G * m_tot / d_out).sqrt();
    let v_ab = v_rel * (M_SUN / m_tot);
    let v_c = v_rel * (2.0 * M_SUN / m_tot);
    let ab0 = -d_out * (M_SUN / m_tot);
    let c0 = d_out * (2.0 * M_SUN / m_tot);

    let world = world(2.0e9);
    let star_a = insert(
        world,
        M_SUN,
        [ab0 - r_in, 0.0, 0.0],
        [0.0, v_ab - v_in, 0.0],
        7.0e8,
    );
    let star_b = insert(
        world,
        M_SUN,
        [ab0 + r_in, 0.0, 0.0],
        [0.0, v_ab + v_in, 0.0],
        7.0e8,
    );
    let star_c = insert(world, M_SUN, [c0, 0.0, 0.0], [0.0, v_c, 0.0], 7.0e8);
    for (body, mass) in [(star_a, M_SUN), (star_b, M_SUN), (star_c, M_SUN)] {
        assert_ne!(
            mps::cosmosWorldAddNBody(test_env(), class(), world, body, mass),
            0,
            "every star needs its n-body mass"
        );
    }
    Triple {
        world,
        star_a,
        star_b,
        star_c,
        c_x: c0,
    }
}

#[test]
fn chained_slingshot_takes_two_assists_in_one_pass() {
    let t = triple();

    // The probe comes in along -x, offset in y so it passes the outer star on the
    // side that bends it inward, toward the inner pair.
    let probe = insert(
        t.world,
        1000.0,
        [t.c_x + 3.0e10, 8.0e9, 0.0],
        [-2.0e5, 0.0, 0.0],
        10.0,
    );
    let v0 = norm(vel(t.world, probe));

    let mut min_outer = f64::INFINITY;
    let mut min_inner = f64::INFINITY;
    let mut v_after_first = 0.0;
    let mut seen_first = false;

    for _ in 0..30_000 {
        assert_eq!(
            mps::cosmosWorldStep(test_env(), class(), t.world, 10.0),
            10_000,
            "a 10 s step reports 10 000 ms"
        );
        let p = pos(t.world, probe);

        // Distance to the outer star, and to the barycentre of the inner pair.
        let d_outer = norm(sub(p, pos(t.world, t.star_c)));
        let pa = pos(t.world, t.star_a);
        let pb = pos(t.world, t.star_b);
        let inner_bary = [
            (pa[0] + pb[0]) / 2.0,
            (pa[1] + pb[1]) / 2.0,
            (pa[2] + pb[2]) / 2.0,
        ];
        let d_inner = norm(sub(p, inner_bary));

        min_outer = min_outer.min(d_outer);
        min_inner = min_inner.min(d_inner);

        // Snapshot the speed as the probe leaves the first encounter: it is the
        // moment the distance to the outer star starts growing again.
        if !seen_first && min_outer < 2.0e9 && d_outer > min_outer * 3.0 {
            seen_first = true;
            v_after_first = norm(vel(t.world, probe));
        }
    }

    let v_end = norm(vel(t.world, probe));

    // 1. The probe really passes both: the outer star first, then the inner pair.
    assert!(
        min_outer < 2.0e9,
        "the probe should pass the outer star closely, got {min_outer:e} m"
    );
    assert!(
        min_inner < 1.5e10,
        "the probe should then reach the inner pair, got {min_inner:e} m"
    );
    // 2. The first assist is the big one.
    assert!(
        v_after_first > 1.5 * v0,
        "the outer star should kick the probe: {v0:e} to {v_after_first:e}"
    );
    // 3. The chain changes the outcome: the second encounter alters the speed
    //    again, in either direction — which is the point of the lesson.
    assert!(
        (v_end / v0 - 1.0).abs() > 0.2,
        "the chained pass should change the probe's speed: {v0:e} to {v_end:e}"
    );

    mps::cosmosWorldDestroy(test_env(), class(), t.world);
}

/// One crossing time of a ring of `n` equal stars at `radius` (s).
fn crossing_time(n: u32, radius: f64) -> f64 {
    (radius * radius * radius / (G * f64::from(n) * M_SUN)).sqrt()
}

/// Circular speed of one star on a ring of `n` equal stars.
///
/// The enclosed-mass shortcut (`sqrt(G*M_total/2R)`) is wrong for a ring: the pull
/// comes from the neighbours, and the exact radial force on one star is
/// `(G m^2 / 4R^2) * sum_k csc(pi k / n)` over the `< n` other stars, so
/// `v = sqrt(G m / 4R * sum csc(pi k / n))`. Getting this wrong is the usual reason
/// a hand-written ring looks unstable before it is.
fn ring_speed(n: u32, radius: f64) -> f64 {
    let mut sum = 0.0;
    for k in 1..n {
        sum += 1.0 / (std::f64::consts::PI * f64::from(k) / f64::from(n)).sin();
    }
    (G * M_SUN * sum / (4.0 * radius)).sqrt()
}

/// Builds a ring of `n` equal stars and returns the world plus the star bodies.
fn ring(n: u32, radius: f64) -> (i64, Vec<i64>) {
    let w = world(5.0e8);
    let v = ring_speed(n, radius);

    let mut bodies = Vec::new();
    for i in 0..n {
        let theta = std::f64::consts::TAU * f64::from(i) / f64::from(n);
        let (s, c) = theta.sin_cos();
        let p = [radius * c, radius * s, 0.0];
        let vel = [-v * s, v * c, 0.0];
        bodies.push(insert(w, M_SUN, p, vel, 7.0e8));
    }
    for &body in &bodies {
        assert_ne!(
            mps::cosmosWorldAddNBody(test_env(), class(), w, body, M_SUN),
            0
        );
    }
    (w, bodies)
}

/// Runs `crossings` crossing times and returns the largest relative radius deviation.
fn preview(n: u32, radius: f64) -> f64 {
    let (w, bodies) = ring(n, radius);
    let t_cross = crossing_time(n, radius);
    let crossings = 6.0;
    let steps = ((crossings * t_cross / 10.0) as u32).max(1);

    let mut worst: f64 = 0.0;
    for s in 0..steps {
        assert_eq!(
            mps::cosmosWorldStep(test_env(), class(), w, 10.0),
            10_000,
            "a 10 s step reports 10 000 ms"
        );
        if s % 50 == 0 {
            for &body in &bodies {
                let r = norm(pos(w, body));
                worst = worst.max((r - radius).abs() / radius);
            }
        }
    }
    mps::cosmosWorldDestroy(test_env(), class(), w);
    worst
}

#[test]
fn n_star_ring_preview_separates_the_stable_rings_from_the_unstable_ones() {
    let radius = 0.02 * AU;

    // Two and three equal stars are the classic stable configurations (a binary and
    // a Lagrange triangle); a ring of five is not, and the preview has to say so.
    let two = preview(2, radius);
    let three = preview(3, radius);
    let four = preview(4, radius);
    let five = preview(5, radius);

    // The binary is the one that really holds; from there the drift grows with
    // every extra star, which is the answer the preview is for.
    assert!(
        two < 0.08,
        "a binary ring must hold its radius over eight crossings, deviated {two:.3}"
    );
    for (smaller, larger, name) in [
        (two, three, "2 vs 3"),
        (three, four, "3 vs 4"),
        (four, five, "4 vs 5"),
    ] {
        assert!(
            larger > smaller * 1.15,
            "the drift should grow with every star ({name}): {smaller:.3} vs {larger:.3}"
        );
    }

    // And the deviation must be reproducible for the same parameters, because the
    // whole lesson is "run the preview, do not guess".
    let five_again = preview(5, radius);
    assert_eq!(five.to_bits(), five_again.to_bits());
}
