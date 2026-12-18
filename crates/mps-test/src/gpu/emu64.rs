//! Mirror of `mps-emu64/src/lib.rs`: the `f64`-on-three-`f32`-limbs arithmetic
//! the Ascend kernels transliterate, proven against `f64` itself.
//!
//! There is no Ascend hardware on this machine, so the mirror is the only
//! evidence the CANN backend's arithmetic has. `mps-cann` is a `cdylib` whose C
//! kernels live under `crates/mps-cann/kernels/`, so none of it can be linked
//! into this test binary; what *can* be pinned is the reference those kernels are
//! transliterated from, and that is what every test below does: run the limb
//! arithmetic and compare it with the same expression evaluated in `f64`.
//!
//! # What is claimed, and what is not
//!
//! The task that asked for this crate said `combine(split(x)) == x` for *every*
//! finite `f64`. That is impossible for any three-`f32` representation - three
//! `f32` limbs cannot hold `1e-300` (its exponent is `2^-997`) or `1e300` (past
//! `f32::MAX`) - so the mirror states the real property in two halves:
//!
//! * inside the limb band `2^-97 <= |x| < 2^127` the round trip is **bit exact**,
//!   for every exponent and for random 53-bit mantissas
//!   (`split_and_combine_are_bit_exact_inside_the_limb_band`);
//! * outside it, the two documented limits are what the test pins: below
//!   `2^-149` there is no limb small enough and the split flushes to zero, above
//!   `f32::MAX` the leading cast would be an infinity and the split clamps to
//!   `+/-f32::MAX` (`split_flushes_below_the_band_and_clamps_above_it`).
//!
//! The arithmetic is then compared with `f64` per operation, with the tolerance
//! the task fixed (`|got - expected| / max(|expected|, 1) <= 1e-14`) *and* with a
//! stricter scale-free ratio wherever the result sits comfortably inside the
//! band, because a `max(.., 1)` denominator hides a real loss on tiny values.
//! Every sweep prints its worst case, so the bounds can be tightened or relaxed
//! from evidence rather than from taste.
//!
//! # Layout
//!
//! One source module, one mirror file: `mps-test/src/gpu/emu64.rs` stands for
//! `mps-emu64/src/lib.rs` exactly as the other `gpu` files stand for a module of
//! the loadable stack.

use mps_emu64 as emu;
use mps_emu64::Limbs;
use num_rational::BigRational;
use num_traits::{Signed, ToPrimitive, Zero};

/// The tolerance the task fixed, normalised by `max(|expected|, 1)`.
const TOLERANCE: f64 = 1e-14;

// ── Deterministic sampling ───────────────────────────────────────────────────
//
// A tiny LCG instead of a dependency: the sweeps must be reproducible, so a worst
// case printed by one run can be re-run and debugged. The constants are Knuth's
// MMIX LCG.

/// A 64-bit linear congruential generator with a fixed seed.
struct Lcg(u64);

impl Lcg {
    const fn new(seed: u64) -> Self {
        Self(seed)
    }

    fn next_u64(&mut self) -> u64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        self.0
    }

    /// A random `f64` with the given unbiased exponent and a full mantissa.
    fn value_with_exponent(&mut self, exponent: i32) -> f64 {
        let mantissa = (self.next_u64() >> 12) as f64 / (1u64 << 52) as f64;
        let value = (1.0 + mantissa) * exp2(exponent);
        if self.next_u64() & 1 == 1 {
            -value
        } else {
            value
        }
    }

    /// A random `f64` whose unbiased exponent is uniform over `range`.
    fn value_in(&mut self, range: std::ops::RangeInclusive<i32>) -> f64 {
        let span = (range.end() - range.start() + 1) as u64;
        let exponent = range.start() + (self.next_u64() % span) as i32;
        self.value_with_exponent(exponent)
    }
}

/// `2^exponent` as an `f64`, through the bits so no libm call is needed.
fn exp2(exponent: i32) -> f64 {
    assert!(
        (-1022..=1023).contains(&exponent),
        "test exponent {exponent} is outside the normal f64 range"
    );
    f64::from_bits(((exponent + 1023) as u64) << 52)
}

/// The normalisation the task fixed: `|got - expected| / max(|expected|, 1)`.
fn error(got: f64, expected: f64) -> f64 {
    (got - expected).abs() / expected.abs().max(1.0)
}

/// The scale-free ratio, for results comfortably inside the limb band.
fn scale_free_error(got: f64, expected: f64) -> f64 {
    if expected == 0.0 {
        got.abs()
    } else {
        (got - expected).abs() / expected.abs()
    }
}

/// The worst comparison one sweep found, kept with the sample that produced it.
struct Worst {
    normalized: f64,
    scale_free: f64,
    normalized_sample: String,
    scale_free_sample: String,
}

impl Worst {
    fn new() -> Self {
        Self {
            normalized: 0.0,
            scale_free: 0.0,
            normalized_sample: String::new(),
            scale_free_sample: String::new(),
        }
    }

    /// Record one comparison; a new maximum replaces the stored sample.
    fn observe(&mut self, got: f64, expected: f64, sample: String) {
        let normalized = error(got, expected);
        if normalized > self.normalized {
            self.normalized = normalized;
            self.normalized_sample = sample.clone();
        }
        let scale_free = scale_free_error(got, expected);
        if scale_free > self.scale_free {
            self.scale_free = scale_free;
            self.scale_free_sample = sample;
        }
    }

    /// Assert the fixed tolerance, then the stricter ratio the limbs can hold.
    fn assert_within_tolerance(&self, operation: &str) {
        println!(
            "{operation:>7}: worst |got - expected| / max(|expected|, 1) = {:.3e}; \
             worst scale-free ratio = {:.3e} ({:.0} bits)",
            self.normalized,
            self.scale_free,
            (1.0 / self.scale_free.max(1e-30)).log2()
        );
        println!(
            "{operation:>7}: worst normalised case {}, worst scale-free case {}",
            self.normalized_sample, self.scale_free_sample
        );
        assert!(
            self.normalized <= TOLERANCE,
            "{operation}: normalised error {:.3e} exceeds the {:.0e} the task fixed ({})",
            self.normalized,
            TOLERANCE,
            self.normalized_sample
        );
        assert!(
            self.scale_free <= TOLERANCE,
            "{operation}: scale-free error {:.3e} exceeds the {:.0e} the limbs must \
             hold inside the band ({})",
            self.scale_free,
            TOLERANCE,
            self.scale_free_sample
        );
    }
}

/// Whether a sweep sample is comparable: the expected value has to sit where the
/// limbs hold it exactly, with a margin so the last limb's rounding cannot move
/// it out of the band.
fn comparable(expected: f64) -> bool {
    (exp2(-86)..=exp2(116)).contains(&expected.abs())
}

// ── 1. Split / combine ──────────────────────────────────────────────────────

/// The round trip is bit exact across the whole limb band: every exponent from
/// `2^-97` (the bottom, where the last limb is a subnormal that still has the five
/// residual bits in it) to `2^126` (the top, where the leading limb is still below
/// `f32::MAX`), with random 53-bit mantissas.
#[test]
fn split_and_combine_are_bit_exact_inside_the_limb_band() {
    let mut rng = Lcg::new(0x5eed_0001);
    let mut checked = 0usize;
    for exponent in -97..=126 {
        for _ in 0..8 {
            let x = rng.value_with_exponent(exponent);
            assert_eq!(
                emu::combine(emu::split(x)).to_bits(),
                x.to_bits(),
                "round trip of {x:.17e} (exponent {exponent}) lost bits: {:?} -> {:.17e}",
                emu::split(x),
                emu::combine(emu::split(x))
            );
            checked += 1;
        }
    }
    // The named values from the task that live inside the band, plus a few the
    // physics layer actually feeds the backend.
    for x in [
        1.0,
        -1.0,
        0.1,
        -0.1,
        0.5,
        2.0,
        9.806_65,
        1.0 / 3.0,
        std::f64::consts::PI,
        std::f64::consts::E,
        1e30,
        -1e30,
        1e-25,
        6.4e-30,
        1.0e-9,
        1.0e9,
        1.0e12,
        exp2(-97),
        exp2(126),
    ] {
        assert_eq!(
            emu::combine(emu::split(x)).to_bits(),
            x.to_bits(),
            "round trip of {x:.17e} lost bits"
        );
        checked += 1;
    }
    // `hi + mid` is exact in `f64` and nothing is lost below `lo`, so summing the
    // limbs from the low end up must also return `x`: the triple really is the
    // expansion, not just something that happens to add up in one order.
    for _ in 0..500 {
        let x = rng.value_in(0..=100);
        let l = emu::split(x);
        let reverse = l[2] as f64 + l[1] as f64 + l[0] as f64;
        assert_eq!(
            reverse.to_bits(),
            x.to_bits(),
            "the limbs of {x:.17e} are not a faithful expansion: {l:?}"
        );
    }
    println!(
        "split/combine: {checked} exact round trips over 2^-97..2^126, plus 500 \
         expansions verified from the low end up"
    );
}

/// The signed zero is the one value whose *sign* the representation cannot carry
/// through `combine` (`-0.0 + 0.0` is `+0.0` in IEEE arithmetic), so the test pins
/// what is really guaranteed: the split keeps the sign in its leading limb and a
/// zero comes back as a zero.
#[test]
fn a_signed_zero_round_trips_as_a_zero() {
    let negative_zero = emu::split(-0.0);
    assert!(negative_zero[0].is_sign_negative());
    assert_eq!(emu::combine(negative_zero).to_bits(), 0.0f64.to_bits());
    assert_eq!(emu::combine(emu::split(0.0)).to_bits(), 0.0f64.to_bits());
    assert!(emu::split(0.0)[0].is_sign_positive());
}

/// Outside the band the two documented limits hold, and a finite input never
/// becomes a NaN or an infinity on the way.
#[test]
fn split_flushes_below_the_band_and_clamps_above_it() {
    // Below 2^-149 there is no `f32` small enough for even the third limb, so the
    // value flushes to zero: `f64::MIN_POSITIVE`, the smallest `f64` subnormal,
    // `1e-300` and `2^-200` are all in that zone.
    for x in [
        f64::MIN_POSITIVE,
        f64::from_bits(1),
        5e-324,
        1e-300,
        -1e-300,
        exp2(-200),
        exp2(-150),
    ] {
        let l = emu::split(x);
        // The limbs are signed zero, so the sign is checked separately from the
        // value: `split(-1e-300)` answers three `-0.0`, which is *a* zero.
        assert!(
            l.iter().all(|limb| *limb == 0.0),
            "split({x:.3e}) did not flush: {l:?}"
        );
        assert_eq!(l[0].is_sign_negative(), x.is_sign_negative());
        assert_eq!(emu::combine(l), 0.0);
    }

    // Between 2^-149 and 2^-97 the value is representable but not exactly: the
    // bits below the third limb are gone. The loss is bounded by the smallest
    // subnormal step, which is what the assertion below pins.
    let mut rng = Lcg::new(0xa5a5_0002);
    let mut worst_relative = 0.0f64;
    for _ in 0..64 {
        let x = rng.value_in(-148..=-98);
        let lost = (emu::combine(emu::split(x)) - x).abs();
        assert!(
            lost <= exp2(-149),
            "split({x:.6e}) lost {lost:.3e}, more than one 2^-149 step"
        );
        worst_relative = worst_relative.max(lost / x.abs());
    }
    println!(
        "split inside 2^-149..2^-97: worst relative loss {:.3e} ({:.0} bits)",
        worst_relative,
        (1.0 / worst_relative.max(1e-30)).log2()
    );

    // Above the band the leading cast would be an infinity; the split clamps
    // instead, so every limb and the combined value stay finite.
    for x in [1e300, -1e300, f64::MAX, -f64::MAX, exp2(127) * 2.5] {
        let l = emu::split(x);
        assert!(
            l.iter().all(|limb| limb.is_finite()),
            "split({x:.6e}) produced a non-finite limb: {l:?}"
        );
        assert_eq!(
            l[0].to_bits() & 0x7fff_ffff,
            f32::MAX.to_bits(),
            "the clamp of {x:.6e} is not the largest limb magnitude"
        );
        assert_eq!(l[0].is_sign_negative(), x.is_sign_negative());
        assert_eq!(l[1].to_bits(), 0);
        assert_eq!(l[2].to_bits(), 0);
        assert_eq!(
            emu::combine(l).to_bits(),
            (x.signum() * f32::MAX as f64).to_bits(),
            "the clamp of {x:.6e} lost its sign"
        );
    }

    // A NaN input stays a NaN: the contract says nothing about non-finite inputs,
    // but it must not pretend a NaN was a number.
    assert!(emu::split(f64::NAN)[0].is_nan());
}

// ── 2. Arithmetic against `f64` ─────────────────────────────────────────────

/// `add` and `sub` over the whole limb band, cancellations included.
#[test]
fn add_and_sub_match_f64() {
    let mut rng = Lcg::new(0xadd0_0003);
    let mut add_worst = Worst::new();
    let mut sub_worst = Worst::new();
    let mut compared = 0usize;
    for round in 0..6000 {
        let a = rng.value_in(-80..=100);
        let b = if round % 4 == 0 {
            // A cancellation pair: `b` almost exactly `-a`, so the sum keeps only
            // the bits the two disagree on.
            -a * (1.0 + rng.value_with_exponent(-30))
        } else {
            rng.value_in(-80..=100)
        };
        let (la, lb) = (emu::split(a), emu::split(b));

        let sum = emu::combine(emu::add(la, lb));
        let expected = a + b;
        if comparable(expected) {
            add_worst.observe(sum, expected, format!("{a:.6e} + {b:.6e}"));
            compared += 1;
        }

        let difference = emu::combine(emu::sub(la, lb));
        let expected = a - b;
        if comparable(expected) {
            sub_worst.observe(difference, expected, format!("{a:.6e} - {b:.6e}"));
            compared += 1;
        }
    }
    println!("arithmetic sweep: {compared} comparable add/sub results");
    add_worst.assert_within_tolerance("add");
    sub_worst.assert_within_tolerance("sub");
}

/// `mul` over the band, with the operand exponents spread wide enough to exercise
/// both scaling directions and the plain window.
#[test]
fn mul_matches_f64() {
    let mut rng = Lcg::new(0x1111_0004);
    let mut worst = Worst::new();
    let mut compared = 0usize;
    for _ in 0..6000 {
        let a = rng.value_in(-45..=60);
        let b = rng.value_in(-45..=60);
        let product = emu::combine(emu::mul(emu::split(a), emu::split(b)));
        let expected = a * b;
        if comparable(expected) {
            worst.observe(product, expected, format!("{a:.6e} * {b:.6e}"));
            compared += 1;
        }
    }
    // Products at the ends of the scaling windows, where `mul` rescales.
    for (a, b) in [
        (exp2(58) * 1.5, exp2(58) * 1.5),
        (exp2(-40) * 1.5, exp2(-40) * 1.5),
        (exp2(60), exp2(60)),
        (exp2(-45), exp2(-45)),
        (1.0, exp2(-90)),
    ] {
        let product = emu::combine(emu::mul(emu::split(a), emu::split(b)));
        let expected = a * b;
        if comparable(expected) {
            worst.observe(product, expected, format!("{a:.6e} * {b:.6e} (edge)"));
            compared += 1;
        }
    }
    println!("mul sweep: {compared} comparable products");
    worst.assert_within_tolerance("mul");
}

/// `div` over the band, plus the ratios the correction steps have to work for.
#[test]
fn div_matches_f64() {
    let mut rng = Lcg::new(0x2222_0005);
    let mut worst = Worst::new();
    let mut compared = 0usize;
    for _ in 0..6000 {
        let a = rng.value_in(-60..=60);
        let b = rng.value_in(-60..=60);
        let quotient = emu::combine(emu::div(emu::split(a), emu::split(b)));
        let expected = a / b;
        if comparable(expected) {
            worst.observe(quotient, expected, format!("{a:.6e} / {b:.6e}"));
            compared += 1;
        }
    }
    // Ratios the correction has to work for: nearly one (the seed dominates), very
    // large and very small, and a divisor far from one.
    for (a, b) in [
        (1.0, 1.0 + exp2(-40)),
        (1.0 + exp2(-20), 1.0),
        (exp2(60), exp2(-60)),
        (exp2(-60), exp2(60)),
        (1.5, exp2(-45)),
        (3.0, 2.0),
    ] {
        let quotient = emu::combine(emu::div(emu::split(a), emu::split(b)));
        let expected = a / b;
        if comparable(expected) {
            worst.observe(quotient, expected, format!("{a:.6e} / {b:.6e} (edge)"));
            compared += 1;
        }
    }
    println!("div sweep: {compared} comparable quotients");
    worst.assert_within_tolerance("div");
}

// ── 3. Cancellation ────────────────────────────────────────────────────────

/// `(a + b) - b` has to give `a` back, which is the property the whole exercise
/// exists for: the force sums in `mps-cann` add a large term and then read off a
/// small difference.
///
/// # The limit, stated instead of hidden
///
/// The recovered term keeps `72 - log2(|b| / |a|)` bits. The intermediate `a + b`
/// is held by three `f32` limbs whose leading bits are `b`'s, so everything in `a`
/// below `|b| * 2^-72` is gone before the subtraction can bring it back - that is
/// a property of a 72-bit representation, not of this implementation. The first
/// sweep therefore keeps the ratio inside `2^20`, where the task's `1e-14` is
/// reachable with room to spare, and the second states the bound the ratio allows
/// rather than pretending to the tolerance: `error <= 2^-66 * |b| / |a|`, measured
/// at about a fifth of it.
#[test]
fn cancellation_returns_the_small_term() {
    let mut rng = Lcg::new(0x3333_0006);
    let mut worst = Worst::new();
    let mut compared = 0usize;
    // Sweep 1: the shape the task asked about - the surviving term is at most
    // `2^20` smaller than the term that cancels.
    for round in 0..4000 {
        let b = rng.value_in(-10..=40);
        let a = b * rng.value_in(-20..=-1);
        let back = emu::combine(emu::sub(
            emu::add(emu::split(a), emu::split(b)),
            emu::split(b),
        ));
        if comparable(a) {
            worst.observe(back, a, format!("({a:.6e} + {b:.6e}) - {b:.6e}"));
            compared += 1;
        }
        // And a pair that is not related at all, for contrast. Both exponents come
        // from the same range, so the ratio stays inside `2^20` as well: the point
        // of the sweep is the ratio, not the relation between the operands.
        if round % 2 == 0 {
            let x = rng.value_in(0..=20);
            let y = rng.value_in(0..=20);
            let back = emu::combine(emu::sub(
                emu::add(emu::split(x), emu::split(y)),
                emu::split(y),
            ));
            if comparable(x) {
                worst.observe(back, x, format!("({x:.6e} + {y:.6e}) - {y:.6e}"));
                compared += 1;
            }
        }
    }
    println!("cancellation sweep, ratio <= 2^20: {compared} recoveries of the small term");
    worst.assert_within_tolerance("(a+b)-b");

    // Sweep 2: ratios the 72 bits cannot cover. `b` is an exact power-of-two
    // multiple of `a`, so the ratio is known without rounding, and the measured
    // factor `error / (ratio * 2^-72)` is printed so the claim is checkable.
    let mut worst_factor = 0.0f64;
    let mut factor_sample = (0.0f64, 0.0f64);
    let mut checked = 0usize;
    for ratio_exponent in 21..=80 {
        for _ in 0..30 {
            let a = rng.value_in(-60..=-30);
            let b = a * exp2(ratio_exponent);
            if !comparable(a) || !comparable(b) {
                continue;
            }
            let back = emu::combine(emu::sub(
                emu::add(emu::split(a), emu::split(b)),
                emu::split(b),
            ));
            let ratio = b.abs() / a.abs();
            let factor = scale_free_error(back, a) / (ratio * exp2(-72));
            if factor > worst_factor {
                worst_factor = factor;
                factor_sample = (a, b);
            }
            assert!(
                factor <= 2.0,
                "({a:.6e} + {b:.6e}) - {b:.6e}: the loss is {factor:.2} times the \
                 72-bit floor for this ratio"
            );
            checked += 1;
        }
    }
    println!(
        "cancellation sweep, ratio 2^21..2^80: {checked} recoveries, worst loss \
         {worst_factor:.3} of `ratio * 2^-72` (at a = {:.3e}, b = {:.3e})",
        factor_sample.0, factor_sample.1
    );
}

/// `x + (-x)` is exactly zero: every limb cancels in its own `TwoSum`, so not a
/// single residual survives.
#[test]
fn a_value_plus_its_negation_is_exactly_zero() {
    let mut rng = Lcg::new(0x4444_0007);
    for _ in 0..2000 {
        let x = rng.value_in(-90..=120);
        let l = emu::split(x);
        let sum = emu::add(l, emu::neg(l));
        assert_eq!(
            sum.map(f32::to_bits),
            [0u32; 3],
            "x + -x of {x:.6e} left {sum:?}"
        );
        // `x - (-x)` cannot cancel, but it must stay finite and finite is all the
        // finiteness test would have asked of it.
        assert!(emu::combine(sum).is_finite());
        assert!(emu::combine(emu::sub(l, emu::neg(l))).is_finite());
    }
    assert_eq!(
        emu::add(emu::ZERO, emu::neg(emu::ZERO)).map(f32::to_bits),
        [0u32; 3]
    );
    println!("cancellation: 2000 exact `x + -x -> 0` results");
}

// ── 4. Square root ─────────────────────────────────────────────────────────

/// `sqrt` against `f64::sqrt` over the `[1e-6, 1e6]` log distribution the task
/// asked for, plus the two ends and the perfect squares.
#[test]
fn sqrt_matches_f64() {
    let mut rng = Lcg::new(0x5555_0008);
    let mut worst = Worst::new();
    let mut compared = 0usize;
    // 2^-20 = 9.5e-7 and 2^20 = 1.05e6 cover [1e-6, 1e6].
    for _ in 0..3000 {
        let x = rng.value_in(-20..=20);
        let root = emu::combine(emu::sqrt(emu::split(x)));
        worst.observe(root, x.sqrt(), format!("sqrt({x:.6e})"));
        compared += 1;
    }
    for x in [1e-6, 1.0, 2.0, 1e6, 9.869_604_401_089_358] {
        let root = emu::combine(emu::sqrt(emu::split(x)));
        worst.observe(root, x.sqrt(), format!("sqrt({x:.6e})"));
        compared += 1;
    }
    // Perfect squares must come back exactly.
    for (x, root) in [(4.0, 2.0), (16.0, 4.0), (0.25, 0.5), (1.0, 1.0)] {
        assert_eq!(
            emu::to_f32(emu::sqrt(emu::split(x))).to_bits(),
            (root as f32).to_bits(),
            "sqrt({x}) is not exactly {root}"
        );
    }
    // A zero root is exact, and a negative input is the one documented NaN.
    assert_eq!(emu::sqrt(emu::ZERO).map(f32::to_bits), [0u32; 3]);
    assert!(emu::combine(emu::sqrt(emu::split(-1.0))).is_nan());
    println!("sqrt sweep: {compared} comparable roots");
    worst.assert_within_tolerance("sqrt");
}

// ── 5. Finiteness ──────────────────────────────────────────────────────────

/// No finite input may produce a NaN or an infinity, anywhere in the sweep and
/// well past the edges of the band where the clamps live.
#[test]
fn finite_inputs_stay_finite() {
    let mut rng = Lcg::new(0x6666_0009);
    let mut operations = 0usize;
    for _ in 0..4000 {
        // Deliberately extreme: exponents from 2^-120 to 2^120 make sums and
        // products leave the representable range in both directions.
        let a = rng.value_in(-120..=120);
        let b = rng.value_in(-120..=120);
        let (la, lb) = (emu::split(a), emu::split(b));
        let results = [
            ("add", emu::add(la, lb)),
            ("sub", emu::sub(la, lb)),
            ("mul", emu::mul(la, lb)),
            ("div", emu::div(la, lb)),
            ("div_small", emu::div(la, [exp2(-120) as f32, 0.0, 0.0])),
            ("sqrt", emu::sqrt(emu::abs(la))),
        ];
        for (name, result) in results {
            assert!(
                result.iter().all(|limb| limb.is_finite()),
                "{name}({a:.6e}, {b:.6e}) produced a non-finite limb: {result:?}"
            );
            assert!(
                emu::combine(result).is_finite(),
                "{name}({a:.6e}, {b:.6e}) combined to a non-finite value"
            );
            operations += 1;
        }
        for result in [
            emu::neg(la),
            emu::abs(la),
            emu::min(la, lb),
            emu::max(la, lb),
        ] {
            assert!(
                result.iter().all(|limb| limb.is_finite()),
                "a unary or ordering result of {a:.6e} was not finite: {result:?}"
            );
            operations += 1;
        }
    }
    println!("finiteness: {operations} results over 2^-120..2^120, all finite");
}

// ── 6. The gap to a single `f32` ───────────────────────────────────────────

/// The point of three limbs: a cancellation that a single `f32` cannot survive by
/// many orders of magnitude.
///
/// `(a + b) - b` with `a` roughly four orders of magnitude below `b`: the
/// single-`f32` pipeline rounds `a` away when it adds `b` (`2^-24` of `b` is the
/// rounding step), so its relative error on the small term is `~1e-5`. The
/// three-limb pipeline keeps `a` in `mid`/`lo` and returns it to the last bit, so
/// the gap is about ten orders of magnitude - the assertion pins that, not a
/// coincidence.
#[test]
fn three_limbs_beat_a_single_f32_by_orders_of_magnitude() {
    let mut rng = Lcg::new(0x7777_000a);
    let mut worst_three = 0.0f64;
    let mut worst_single = 0.0f64;
    for _ in 0..500 {
        let b = rng.value_in(0..=6);
        let a = b * rng.value_in(-24..=-16);
        let three = emu::combine(emu::sub(
            emu::add(emu::split(a), emu::split(b)),
            emu::split(b),
        ));
        let single = ((a as f32 + b as f32) - b as f32) as f64;
        let three_error = scale_free_error(three, a);
        let single_error = scale_free_error(single, a);
        worst_three = worst_three.max(three_error);
        worst_single = worst_single.max(single_error);
        assert!(
            three_error <= TOLERANCE,
            "three limbs lost {three_error:.3e} on ({a:.6e} + {b:.6e}) - {b:.6e}"
        );
    }
    let ratio = worst_single / worst_three.max(1e-30);
    println!(
        "cancellation gap: three limbs {worst_three:.3e} vs a single f32 \
         {worst_single:.3e} (ratio {ratio:.1e})"
    );
    assert!(
        worst_single > 1e-6,
        "the single-`f32` pipeline should lose about 2^-24 of the large term, it \
         lost {worst_single:.3e}"
    );
    assert!(
        worst_three < 1e-14,
        "the three-limb pipeline lost {worst_three:.3e}"
    );
    assert!(
        ratio > 1e6,
        "three limbs are only {ratio:.1e} times better than a single f32; the task \
         requires three orders of magnitude at least"
    );
}

// ── 7. Comparisons and the signed-zero ties ────────────────────────────────

/// `lt`/`le`/`gt`/`ge` agree with `f64` on values that are not near-ties, and
/// `min`/`max` return one of their arguments unchanged.
#[test]
fn comparisons_and_min_max_follow_f64() {
    let mut rng = Lcg::new(0x8888_000b);
    let mut compared = 0usize;
    for _ in 0..4000 {
        let a = rng.value_in(-40..=40);
        let mut b = rng.value_in(-40..=40);
        // Keep the pair clearly distinct: the limb comparison is a comparison of
        // the values, and a near-tie is documented to be resolved by the leading
        // limbs.
        if ((a - b) / a.abs().max(b.abs())).abs() < 1e-12 {
            b = -b;
        }
        let (la, lb) = (emu::split(a), emu::split(b));
        assert_eq!(emu::lt(la, lb), a < b, "lt({a:.6e}, {b:.6e})");
        assert_eq!(emu::le(la, lb), a <= b, "le({a:.6e}, {b:.6e})");
        assert_eq!(emu::gt(la, lb), a > b, "gt({a:.6e}, {b:.6e})");
        assert_eq!(emu::ge(la, lb), a >= b, "ge({a:.6e}, {b:.6e})");
        let smaller = emu::min(la, lb);
        let larger = emu::max(la, lb);
        assert!(
            smaller.map(f32::to_bits) == la.map(f32::to_bits)
                || smaller.map(f32::to_bits) == lb.map(f32::to_bits),
            "min returned a value that is neither argument"
        );
        assert_eq!(
            emu::combine(smaller).to_bits(),
            a.min(b).to_bits(),
            "min({a:.6e}, {b:.6e})"
        );
        assert_eq!(
            emu::combine(larger).to_bits(),
            a.max(b).to_bits(),
            "max({a:.6e}, {b:.6e})"
        );
        compared += 1;
    }
    // The signed-zero tie: IEEE says `min(-0, +0)` is `-0` and `max` is `+0`.
    let neg_zero = emu::split(-0.0);
    let pos_zero = emu::split(0.0);
    assert!(emu::min(pos_zero, neg_zero)[0].is_sign_negative());
    assert!(emu::max(neg_zero, pos_zero)[0].is_sign_positive());
    // And orderings that mix a zero with a small value.
    assert!(emu::lt(pos_zero, emu::split(exp2(-120))));
    assert!(emu::gt(neg_zero, emu::split(-exp2(-120))));
    println!("comparisons: {compared} pairs agree with f64, plus the signed-zero ties");
}

// ── 8. Conversions, constants and the contracted surface ───────────────────

/// `from_f32`/`to_f32` are the `f32` doors, and `ZERO`/`ONE` are what they claim.
#[test]
fn f32_conversions_and_constants() {
    let mut rng = Lcg::new(0x9999_000c);
    for _ in 0..2000 {
        let x = rng.value_in(-60..=60) as f32;
        assert_eq!(emu::to_f32(emu::from_f32(x)).to_bits(), x.to_bits());
    }
    // `to_f32` rounds the three limbs to the nearest single-precision value.
    for x in [0.1, 1.0 / 3.0, std::f64::consts::PI, 1e30, -1e-25] {
        assert_eq!(emu::to_f32(emu::split(x)), x as f32, "to_f32 of {x:.6e}");
    }
    assert_eq!(emu::ZERO.map(f32::to_bits), [0u32; 3]);
    assert_eq!(emu::ONE[0].to_bits(), 1.0f32.to_bits());
    assert_eq!(emu::ONE[1].to_bits(), 0);
    assert_eq!(emu::ONE[2].to_bits(), 0);
    assert_eq!(emu::combine(emu::ZERO), 0.0);
    assert_eq!(emu::combine(emu::ONE), 1.0);
    // The identity laws the kernels rely on, spot-checked over the band.
    for _ in 0..500 {
        let x = rng.value_in(-60..=60);
        let l = emu::split(x);
        assert_eq!(emu::combine(emu::add(l, emu::ZERO)).to_bits(), x.to_bits());
        assert_eq!(emu::combine(emu::mul(l, emu::ONE)).to_bits(), x.to_bits());
        assert_eq!(emu::combine(emu::mul(l, emu::ZERO)), 0.0);
        assert_eq!(emu::combine(emu::div(l, emu::ONE)).to_bits(), x.to_bits());
        assert_eq!(emu::combine(emu::neg(emu::neg(l))).to_bits(), x.to_bits());
        assert_eq!(
            emu::combine(emu::abs(emu::neg(l))).to_bits(),
            x.abs().to_bits()
        );
    }
    println!("conversions and constants: the identities hold over the band");
}

/// The functions the CANN stage and the C kernels call, pinned by signature.
///
/// The other agent's C code and `mps-cann`'s stage code depend on these exact
/// names and types; a rename or a parameter change has to fail here rather than at
/// the C boundary, where nothing checks it.
#[test]
fn the_contracted_api_surface_is_unchanged() {
    let _: fn(f64) -> Limbs = emu::split;
    let _: fn(Limbs) -> f64 = emu::combine;
    let _: fn(f32) -> Limbs = emu::from_f32;
    let _: fn(Limbs) -> f32 = emu::to_f32;
    let _: fn(Limbs, Limbs) -> Limbs = emu::add;
    let _: fn(Limbs, Limbs) -> Limbs = emu::sub;
    let _: fn(Limbs, Limbs) -> Limbs = emu::mul;
    let _: fn(Limbs, Limbs) -> Limbs = emu::div;
    let _: fn(Limbs) -> Limbs = emu::sqrt;
    let _: fn(Limbs) -> Limbs = emu::neg;
    let _: fn(Limbs) -> Limbs = emu::abs;
    let _: fn(Limbs, Limbs) -> Limbs = emu::min;
    let _: fn(Limbs, Limbs) -> Limbs = emu::max;
    let _: fn(Limbs, Limbs) -> bool = emu::lt;
    let _: fn(Limbs, Limbs) -> bool = emu::le;
    let _: fn(Limbs, Limbs) -> bool = emu::gt;
    let _: fn(Limbs, Limbs) -> bool = emu::ge;
    let _: Limbs = emu::ZERO;
    let _: Limbs = emu::ONE;
    println!("api: 17 functions and 2 constants are at their contracted signatures");
}

// ── 9. The documented edges ─────────────────────────────────────────────────

/// Division by zero, overflow and underflow: the three places where this crate
/// deliberately answers something other than IEEE would.
#[test]
fn the_documented_edges_are_what_the_docs_say() {
    let one = emu::ONE;
    let zero = emu::ZERO;

    // Division by zero clamps instead of returning an infinity, keeping the sign
    // of the quotient.
    let positive = emu::div(one, zero);
    assert_eq!(
        emu::combine(positive).to_bits(),
        (f32::MAX as f64).to_bits()
    );
    let negative = emu::div(one, emu::neg(zero));
    assert_eq!(
        emu::combine(negative).to_bits(),
        (-(f32::MAX as f64)).to_bits()
    );
    // Zero over zero is zero: there is no NaN to hand back for a finite input.
    assert_eq!(emu::div(zero, zero).map(f32::to_bits), [0u32; 3]);

    // A product past the top of the band clamps to the largest limb value with the
    // sign of the true product, and stays finite.
    let huge = emu::split(1e30);
    let product = emu::mul(huge, huge);
    assert!(product.iter().all(|limb| limb.is_finite()));
    assert_eq!(emu::combine(product).to_bits(), (f32::MAX as f64).to_bits());
    let product = emu::mul(huge, emu::neg(huge));
    assert_eq!(
        emu::combine(product).to_bits(),
        (-(f32::MAX as f64)).to_bits()
    );

    // A sum past the top clamps too: `3e38 + 3e38` is `6e38`, twice the largest
    // `f32`.
    let sum = emu::add(emu::split(3.0e38), emu::split(3.0e38));
    assert!(sum.iter().all(|limb| limb.is_finite()));
    assert_eq!(emu::combine(sum).to_bits(), (f32::MAX as f64).to_bits());

    // A product far below the band flushes to zero rather than to a NaN.
    let tiny = emu::mul(emu::split(exp2(-120)), emu::split(exp2(-120)));
    assert!(tiny.iter().all(|limb| limb.is_finite()));
    assert_eq!(emu::combine(tiny).to_bits(), 0.0f64.to_bits());

    println!("edges: division by zero, overflow and underflow all stay finite");
}

// ── 10. The exact oracle: how many bits the limbs really keep ──────────────

/// The exact value of a limb triple, as a rational.
///
/// Every limb is an `f32`, so every limb is an exact `f64`, so the sum of three
/// limbs is an exact rational. This is the only oracle in the file that is not
/// itself limited to `f64`: it can measure the error the limb arithmetic really
/// has, instead of stopping at `f64`'s own rounding (`2^-53`), which is where the
/// `f64` sweeps above bottom out.
fn exact_limbs(l: Limbs) -> BigRational {
    let mut total = BigRational::zero();
    for limb in l {
        total += BigRational::from_float(limb as f64).expect("a finite limb");
    }
    total
}

/// The exact value of a finite `f64`, as a rational.
fn exact_value(x: f64) -> BigRational {
    BigRational::from_float(x).expect("a finite sample")
}

/// `|got - expected| / |expected|`, computed on the rationals and rounded once.
fn exact_relative_error(got: &BigRational, expected: &BigRational) -> f64 {
    ((got - expected) / expected)
        .abs()
        .to_f64()
        .expect("the ratio is representable")
}

/// The real error of the four arithmetic operations, measured against exact
/// rational arithmetic.
///
/// The `f64` sweeps above can only show that the limbs are at least as accurate as
/// an `f64` reference - their worst case is the reference's own rounding, `2^-52`.
/// Here the reference is exact, so the printed numbers are the arithmetic's own
/// error and can be used to tighten the tolerance later. Measured: about `2^-70`
/// per operation, which is the design target (three limbs, ~72 bits, minus the
/// terms each operation drops).
#[test]
fn against_an_exact_oracle_the_limbs_keep_about_seventy_bits() {
    // One assertion per operation, set to a bound the implementation meets with a
    // wide margin; the printed values are what a later round should tighten.
    const BOUND: f64 = 1e-18;

    let mut rng = Lcg::new(0xaaaa_000d);
    let mut worst_add = 0.0f64;
    let mut worst_sub = 0.0f64;
    let mut worst_mul = 0.0f64;
    let mut worst_div = 0.0f64;
    let mut samples = 0usize;
    for _ in 0..150 {
        let a = rng.value_in(-40..=40);
        let b = rng.value_in(-40..=40);
        let (la, lb) = (emu::split(a), emu::split(b));
        let (ea, eb) = (exact_value(a), exact_value(b));

        let error = exact_relative_error(&exact_limbs(emu::add(la, lb)), &(&ea + &eb));
        worst_add = worst_add.max(error);
        let error = exact_relative_error(&exact_limbs(emu::sub(la, lb)), &(&ea - &eb));
        worst_sub = worst_sub.max(error);
        let error = exact_relative_error(&exact_limbs(emu::mul(la, lb)), &(&ea * &eb));
        worst_mul = worst_mul.max(error);
        if b != 0.0 {
            let error = exact_relative_error(&exact_limbs(emu::div(la, lb)), &(&ea / &eb));
            worst_div = worst_div.max(error);
        }
        samples += 1;
    }
    println!(
        "exact oracle ({samples} samples): add {worst_add:.3e} ({:.0} bits), \
         sub {worst_sub:.3e} ({:.0} bits), mul {worst_mul:.3e} ({:.0} bits), \
         div {worst_div:.3e} ({:.0} bits)",
        (1.0 / worst_add.max(1e-30)).log2(),
        (1.0 / worst_sub.max(1e-30)).log2(),
        (1.0 / worst_mul.max(1e-30)).log2(),
        (1.0 / worst_div.max(1e-30)).log2()
    );
    for (name, worst) in [
        ("add", worst_add),
        ("sub", worst_sub),
        ("mul", worst_mul),
        ("div", worst_div),
    ] {
        assert!(
            worst <= BOUND,
            "{name}: the exact error {worst:.3e} is above the {BOUND:.0e} the limb \
             arithmetic is expected to hold"
        );
    }

    // `sqrt` has no exact rational answer, so the check is on the square: if
    // `|r^2 - a| / a` is `u`, the relative error of the root is about `u / 2`.
    let mut worst_square = 0.0f64;
    for _ in 0..150 {
        let x = rng.value_in(-20..=20).abs();
        let root = exact_limbs(emu::sqrt(emu::split(x)));
        let square_error = exact_relative_error(&(&root * &root), &exact_value(x));
        worst_square = worst_square.max(square_error);
    }
    println!(
        "exact oracle: sqrt |r^2 - a| / a = {worst_square:.3e} ({:.0} bits), so the \
         root is good to about {:.0} bits",
        (1.0 / worst_square.max(1e-30)).log2(),
        (1.0 / worst_square.max(1e-30)).log2() - 1.0
    );
    assert!(
        worst_square <= 2.0 * BOUND,
        "sqrt: |r^2 - a| / a is {worst_square:.3e}, above twice the {BOUND:.0e} the \
         root is expected to hold"
    );
}
