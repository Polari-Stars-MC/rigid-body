//! Precision-ladder comparison test: the current method vs the road ahead.
//!
//! This file is the landing guard for three earlier decisions.
//! The original measurements behind them live in
//! [docs/evidence/composition-strategy.md](../../../docs/evidence/composition-strategy.md);
//! this file does not reproduce those number tables — it pins **behaviour**, and
//! the numbers are printed live under `--nocapture`.
//!
//! # What is compared
//!
//! | Tier | What it is | "now" or "later" |
//! | --- | --- | --- |
//! | f64 | the only scalar the repository has today | **now** |
//! | `i128` | exact predicate on integer coordinates | later (zero dependencies) |
//! | `robust` | adaptive-expansion exact predicate | later |
//! | `hyperreal::Rational` | exact rationals | later (reference tier only) |
//! | `num_rational::BigRational` | exact rationals (control) | later |
//!
//! # Three measured dimensions
//!
//! 1. **Precision**: on which inputs the f64 predicate is wrong, and why the exact tiers are not.
//! 2. **Speed**: ns/op per tier (`#[ignore]`; only meaningful under `--release`).
//! 3. **Memory**: `size_of` per tier, plus how the exact tier's bit width grows with the
//!    step count — the latter is the real memory cost of exact arithmetic, while
//!    `size_of` is only the entry fee.
//!
//! # What is not measured
//!
//! Counting heap allocations needs a `#[global_allocator]`, and that would affect the
//! other 1600+ tests in the same binary, so it is not worth it. Count allocations with
//! an external tool (`heaptrack` / `dhat`) instead of installing a hook here.
//!
//! # How to run
//!
//! ```text
//! cargo test -p mps-test --lib precision_ladder                    # behaviour guard (fast)
//! cargo test -p mps-test --release --lib -- precision_ladder --ignored --nocapture
//! ```

#[cfg(test)]
mod tests {
    use hyperreal::Rational;
    use num_bigint::BigInt;
    use num_rational::BigRational;

    /// Deterministic xorshift64. No dependency, no seed from the clock: the
    /// same input always produces the same cases, so a failure is reproducible.
    struct Rng(u64);

    impl Rng {
        fn new(seed: u64) -> Self {
            Self(seed | 1)
        }

        fn next(&mut self) -> u64 {
            let mut x = self.0;
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            self.0 = x;
            x
        }

        /// Uniform in `[0, 1)`.
        fn unit(&mut self) -> f64 {
            (self.next() >> 11) as f64 / (1u64 << 53) as f64
        }

        /// Uniform integer in `[0, span)`.
        fn below(&mut self, span: i64) -> i64 {
            (self.next() % span.max(1) as u64) as i64
        }
    }

    /// The predicate under test: sign of the 2D orientation determinant.
    /// Positive = c is left of a->b, negative = right, zero = collinear.
    #[inline]
    fn orient_f64(ax: f64, ay: f64, bx: f64, by: f64, cx: f64, cy: f64) -> f64 {
        (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
    }

    /// Exact orientation for coordinates that are exactly representable
    /// integers. `i128` holds every product that matters at these magnitudes.
    #[inline]
    fn orient_i128(ax: i64, ay: i64, bx: i64, by: i64, cx: i64, cy: i64) -> i128 {
        let (ax, ay, bx, by, cx, cy) = (
            ax as i128, ay as i128, bx as i128, by as i128, cx as i128, cy as i128,
        );
        (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
    }

    /// `-1 / 0 / +1` sign of an `f64`.
    #[inline]
    fn sign_of_f64(v: f64) -> i32 {
        if v > 0.0 {
            1
        } else if v < 0.0 {
            -1
        } else {
            0
        }
    }

    /// `-1 / 0 / +1` sign of an `i128`.
    #[inline]
    fn sign_of_i128(v: i128) -> i32 {
        if v > 0 {
            1
        } else if v < 0 {
            -1
        } else {
            0
        }
    }

    // ------------------------------------------------------------ precision 1

    /// **The present (f64) misjudges this class of input; the future (`robust`) does not.**
    ///
    /// Construction: near-collinear floating-point triples. `c` first lands on `a->b`
    /// in real arithmetic, then gets rounded to `f64`. The rounding pushes `c` off the
    /// line by about one ulp, and the f64 determinant rounds once more at the products
    /// — the two errors are the same size, so the sign flips.
    ///
    /// These are not contrived extremes: coplanar contact, degenerate triangles and
    /// grid collinearity tests sit on this boundary every day.
    #[test]
    fn f64_predicate_is_wrong_on_near_collinear_floats() {
        let mut rng = Rng::new(0xDEAD_BEEF_CAFE_BABE);
        const N: u64 = 200_000;
        // Scaling by a power of two is exact, so every input becomes an exact
        // integer and the reference below is a true exact reference.
        const SCALE: f64 = 4_503_599_627_370_496.0; // 2^52

        let mut f64_wrong = 0u64;
        let mut robust_wrong = 0u64;
        let mut f64_false_zero = 0u64;

        for _ in 0..N {
            let ax = (rng.unit() - 0.5) * 2000.0;
            let ay = (rng.unit() - 0.5) * 2000.0;
            let bx = (rng.unit() - 0.5) * 2000.0;
            let by = (rng.unit() - 0.5) * 2000.0;

            // c lies on the segment in real arithmetic, then rounds to f64.
            let t = rng.unit();
            let cx = ax + t * (bx - ax);
            let cy = ay + t * (by - ay);

            let to_i = |v: f64| (v * SCALE) as i128;
            let exact = (to_i(bx) - to_i(ax)) * (to_i(cy) - to_i(ay))
                - (to_i(by) - to_i(ay)) * (to_i(cx) - to_i(ax));
            let expected = sign_of_i128(exact);

            let got = sign_of_f64(orient_f64(ax, ay, bx, by, cx, cy));
            if got != expected {
                f64_wrong += 1;
                if got == 0 {
                    f64_false_zero += 1;
                }
            }

            let r = robust::orient2d(
                robust::Coord { x: ax, y: ay },
                robust::Coord { x: bx, y: by },
                robust::Coord { x: cx, y: cy },
            );
            if sign_of_f64(r) != expected {
                robust_wrong += 1;
            }
        }

        let rate = f64_wrong as f64 / N as f64;
        println!(
            "f64 orient2d: {f64_wrong}/{N} wrong ({:.2}%), of which {f64_false_zero} reported 0",
            rate * 100.0
        );
        println!("robust::orient2d: {robust_wrong}/{N} wrong");

        // The failure is not a rare corner: it is a large share of the
        // near-degenerate population. If this ever drops near zero, the reason
        // to pay for exact predicates disappears and  todo 3 closes.
        assert!(
            rate > 0.10,
            "expected f64 to be wrong on >10% of near-collinear triples, got {:.3}% — \
             if this is genuinely lower now, re-derive the fallback budget in \
             docs/evidence/composition-strategy.md before relaxing this bound",
            rate * 100.0
        );
        assert!(
            f64_false_zero > 0,
            "f64 should collapse some near-collinear triples to exactly 0.0"
        );
        // robust is the exact tier and must never disagree with the reference.
        assert_eq!(
            robust_wrong, 0,
            "robust::orient2d disagreed with the exact reference {robust_wrong} times — \
             that is either a bug in this test's scaling or an upstream regression"
        );
    }

    // ------------------------------------------------------------ precision 2

    /// **Integer grid: `i128` is always exact, and f64 starts misjudging once the
    /// products exceed 53 bits.**
    ///
    /// What this pins is not "f64 is always wrong" but **where the threshold is**:
    ///
    /// - For symmetric constructions such as a collinear midpoint, the two f64
    ///   roundings cancel out and no magnitude is wrong. Measuring only that yields
    ///   the false conclusion "f64 is fine on integer coordinates".
    /// - What actually breaks it is an **asymmetric near-collinear** triple: build a
    ///   `det = ±1` triple with the Bezout identity, and the f64 product rounding
    ///   error (roughly ±4 at ~2^54) exceeds the true value, so the sign flips.
    ///
    /// `i128` stays exact at all these magnitudes, because the difference products
    /// of `i32` block coordinates are only around 2^64 while `i128` offers 2^127.
    #[test]
    fn i128_predicate_is_exact_and_f64_breaks_at_scale() {
        /// Extended gcd: returns `(g, x, y)` with `a*x + b*y == g`.
        /// Iterative to avoid recursion depth on big inputs; `i128` keeps the
        /// intermediate products far from overflow at our magnitudes.
        fn egcd(a: i128, b: i128) -> (i128, i128, i128) {
            let (mut old_r, mut r) = (a, b);
            let (mut old_s, mut s) = (1i128, 0i128);
            let (mut old_t, mut t) = (0i128, 1i128);
            while r != 0 {
                let q = old_r / r;
                let new_r = old_r - q * r;
                old_r = r;
                r = new_r;
                let new_s = old_s - q * s;
                old_s = s;
                s = new_s;
                let new_t = old_t - q * t;
                old_t = t;
                t = new_t;
            }
            (old_r, old_s, old_t)
        }

        fn gcd(a: i64, b: i64) -> i64 {
            let (mut a, mut b) = (a.abs(), b.abs());
            while b != 0 {
                let t = a % b;
                a = b;
                b = t;
            }
            a
        }

        // (difference_bits, sample count) — the difference width is what sets
        // the product width, which is what decides whether f64 can hold it.
        let sweep = [(8u32, 200u32), (16, 200), (24, 200), (28, 200), (32, 200)];

        let mut rates = Vec::new();
        for (diff_bits, samples) in sweep {
            let dx_base = (1i64 << diff_bits).max(3);
            let mut f64_wrong = 0u64;
            let mut built = 0u64;

            for k in 0..samples {
                // Coprime direction pair at the requested magnitude.
                //
                // `dy = dx - 4` matters: gcd(dx, dx-4) = gcd(dx, 4), so an odd
                // `dx` is always coprime, AND the Bezout coefficients come out
                // of size ~dx/4 instead of degenerating to ±1 (which is what
                // `dy = dx + 1` produces). Large coefficients are what push the
                // cross products past 2^53 so f64 actually has to round.
                let dx = dx_base + 2 * k as i64 + 1; // odd
                let dy = dx - 4;
                if dy <= 0 || gcd(dx, dy) != 1 {
                    continue;
                }
                // Solve dx*oy - dy*ox = 1  <=>  dx*s + dy*t = 1 with oy=s, ox=-t.
                let (g, s, t) = egcd(dx as i128, dy as i128);
                if g != 1 {
                    continue;
                }
                let (ox, oy) = (-t, s);
                // Keep every coordinate small enough that f64 stores it exactly
                // (|v| < 2^53); 2^40 base + 2^32 differences + 2^30 Bezout
                // leaves plenty of headroom.
                let ax = 1i64 << 40;
                let ay = 1i64 << 40;
                let bx = ax + dx;
                let by = ay + dy;
                let cx = match ax.checked_add(ox as i64) {
                    Some(v) => v,
                    None => continue,
                };
                let cy = match ay.checked_add(oy as i64) {
                    Some(v) => v,
                    None => continue,
                };

                let exact = orient_i128(ax, ay, bx, by, cx, cy);
                if exact == 0 {
                    continue;
                }
                built += 1;

                let got = sign_of_f64(orient_f64(
                    ax as f64, ay as f64, bx as f64, by as f64, cx as f64, cy as f64,
                ));
                if got != sign_of_i128(exact) {
                    f64_wrong += 1;
                }
            }

            let rate = if built == 0 {
                0.0
            } else {
                f64_wrong as f64 / built as f64
            };
            println!(
                "diff_bits={diff_bits:>2}: det=±1 triples built {built:>4}, \
                 f64 wrong {f64_wrong:>4} ({:.1}%)",
                rate * 100.0
            );
            rates.push((diff_bits, rate, built));
        }

        // The failure must be real at the large-difference end: that is the
        // whole justification for having an exact integer tier.
        let (_, large_rate, large_built) = *rates.last().unwrap();
        assert!(
            large_built > 0,
            "failed to construct any det=±1 triple at the largest scale — the \
             Bezout construction is broken, not the precision claim"
        );
        assert!(
            large_rate > 0.05,
            "expected f64 to misjudge >5% of det=±1 triples at 2^32 differences, \
             got {:.1}% — if f64 became exact here, re-derive ",
            large_rate * 100.0
        );

        // i128 is exact by construction above; the only thing worth pinning is
        // that the magnitudes we claim to support cannot overflow it. 2^40 base
        // with 2^32 differences gives products of 2^72 — inside i128's 2^127.
        let worst = orient_i128(
            1i64 << 40,
            1i64 << 40,
            (1i64 << 40) + (1i64 << 32),
            (1i64 << 40) + (1i64 << 32),
            (1i64 << 40) + (1i64 << 31),
            (1i64 << 40) + (1i64 << 31),
        );
        assert_eq!(worst, 0, "midpoint of a segment must be exactly collinear");
    }
    // ------------------------------------------------------------ precision 3

    /// **All exact tiers agree with each other.** The four implementations (`i128` /
    /// `BigInt` / `hyperreal::Rational` / `BigRational`) must produce the same sign
    /// for the same inputs, otherwise the word "exact" has no definition.
    #[test]
    fn exact_tiers_agree_with_each_other() {
        let mut rng = Rng::new(0xA11C_E5EE_D000_0001);

        for _ in 0..2_000 {
            let base = 1i64 << 30;
            let span = 1i64 << 20;
            let ax = base + rng.below(span);
            let ay = base + rng.below(span);
            let bx = base + rng.below(span);
            let by = base + rng.below(span);
            let cx = base + rng.below(span);
            let cy = base + rng.below(span);

            let via_i128 = sign_of_i128(orient_i128(ax, ay, bx, by, cx, cy));

            // BigInt reference.
            let b = |v: i64| BigInt::from(v);
            let bd = (&b(bx) - &b(ax)) * (&b(cy) - &b(ay)) - (&b(by) - &b(ay)) * (&b(cx) - &b(ax));
            let via_bigint = match bd.sign() {
                num_bigint::Sign::Plus => 1,
                num_bigint::Sign::Minus => -1,
                num_bigint::Sign::NoSign => 0,
            };

            // hyperreal rational reference.
            let r = |v: i64| Rational::new(v);
            let rd = (&r(bx) - &r(ax)) * (&r(cy) - &r(ay)) - (&r(by) - &r(ay)) * (&r(cx) - &r(ax));
            let zero = Rational::new(0);
            let via_hyperreal = if rd > zero {
                1
            } else if rd < zero {
                -1
            } else {
                0
            };

            // BigRational reference.
            let q = |v: i64| BigRational::from_integer(BigInt::from(v));
            let qd = (&q(bx) - &q(ax)) * (&q(cy) - &q(ay)) - (&q(by) - &q(ay)) * (&q(cx) - &q(ax));
            let via_bigrational = match qd.numer().sign() {
                num_bigint::Sign::Plus => 1,
                num_bigint::Sign::Minus => -1,
                num_bigint::Sign::NoSign => 0,
            };

            assert_eq!(
                via_i128, via_bigint,
                "i128 vs BigInt disagree at a=({ax},{ay}) b=({bx},{by}) c=({cx},{cy})"
            );
            assert_eq!(
                via_i128, via_hyperreal,
                "i128 vs hyperreal::Rational disagree at a=({ax},{ay}) b=({bx},{by}) c=({cx},{cy})"
            );
            assert_eq!(
                via_i128, via_bigrational,
                "i128 vs BigRational disagree at a=({ax},{ay}) b=({bx},{by}) c=({cx},{cy})"
            );
        }
    }

    // --------------------------------------------------------------- memory 1

    /// **Entry fee: how many bytes one value occupies.**
    ///
    /// This is not the exact tier's full memory cost (see the next test), but it
    /// answers the structural question "does it fit in an arena slot at all".
    /// `Real` at 232 bytes × 1e6 rigid-body slots ≈ 232 MB, far beyond the share of
    /// the arena's `MAX_ARENA_TOTAL_BYTES = 256 MiB` that belongs to rigid-body
    /// state.
    #[test]
    fn representation_footprints_are_recorded() {
        let f64_sz = std::mem::size_of::<f64>();
        let i128_sz = std::mem::size_of::<i128>();
        let bigint_sz = std::mem::size_of::<BigInt>();
        let bigrat_sz = std::mem::size_of::<BigRational>();
        let hyper_rat_sz = std::mem::size_of::<Rational>();
        let hyper_real_sz = std::mem::size_of::<hyperreal::Real>();

        println!("size_of f64                 = {f64_sz}");
        println!("size_of i128                = {i128_sz}");
        println!("size_of BigInt              = {bigint_sz}");
        println!("size_of BigRational         = {bigrat_sz}");
        println!("size_of hyperreal::Rational = {hyper_rat_sz}");
        println!("size_of hyperreal::Real     = {hyper_real_sz}");

        // f64 is the ABI scalar; i128 must stay a plain Copy value type, which
        // is exactly what lets it sit in an arena slot without a heap pointer.
        assert_eq!(f64_sz, 8, "f64 is the ABI scalar ()");
        assert_eq!(i128_sz, 16, "i128 must stay a plain 16-byte value");
        fn assert_copy<T: Copy>() {}
        assert_copy::<i128>();
        assert_copy::<f64>();

        // The exact tiers are heap-backed and much larger. Record the fact so a
        // future shrink ( §6 trigger 2) becomes visible here.
        assert!(
            hyper_real_sz > 8 * f64_sz,
            "hyperreal::Real should stay much larger than f64; \
             if it shrank below eight f64s, re-check  trigger 2"
        );
    }

    // --------------------------------------------------------------- memory 2

    /// **The exact tier's real memory cost: how bit width grows with the step count.**
    ///
    /// Two dynamics are involved and they lead to wildly different conclusions, so
    /// they have to be measured separately:
    ///
    /// 1. **Constant acceleration** (`a` is a constant): the denominators of
    ///    `v += a*dt` and `x += v*dt` both reduce, so the bit width barely grows.
    ///    **Measuring only this yields the false conclusion that exact arithmetic
    ///    can enter the hot path.**
    /// 2. **Position-dependent force** (`a = -GM/x²`, i.e. a real N-body / spring
    ///    loop): each step's denominator is magnified by the previous step's square,
    ///    and the measured bit width **triples per step**. Step 6 is already 4763
    ///    bits and step 20 is on the order of 3^20 — not feasible.
    ///
    /// Case 2 is what a physics engine really looks like, so that is what this guard
    /// pins. If upstream later adds deferred normalisation or interval truncation
    /// that makes the width bounded, this test goes red first.
    #[test]
    fn exact_accumulation_grows_without_bound() {
        // ---- case 1: constant acceleration, bounded denominator ----
        let dt = BigRational::new(BigInt::from(1), BigInt::from(60));
        let accel = BigRational::new(BigInt::from(-981), BigInt::from(100));
        let mut x = BigRational::from_integer(BigInt::from(0));
        let mut v = BigRational::from_integer(BigInt::from(0));
        let mut const_den_max = 0u64;
        const STEPS: u64 = 20_000;
        for _ in 0..STEPS {
            v = &v + &(&accel * &dt);
            x = &x + &(&v * &dt);
            const_den_max = const_den_max.max(x.denom().bits());
        }
        println!("constant acceleration over {STEPS} steps:");
        println!("  numerator   = {} bits", x.numer().bits());
        println!(
            "  denominator = {} bits (max {const_den_max})",
            x.denom().bits()
        );
        assert!(
            const_den_max <= 16,
            "with a constant accel the denominator should stay tiny (got {const_den_max} bits) — \
             if it grew, this test's premise changed and the contrast below is wrong"
        );

        // ---- case 2: position-dependent force, bit width explodes ----
        // a = -GM/x^2 (1D). Realistic closed loop: force depends on position,
        // position on force.
        let dt = BigRational::new(BigInt::from(1), BigInt::from(1000));
        let gm = BigRational::from_integer(BigInt::from(1));
        let mut x = BigRational::from_integer(BigInt::from(1));
        let mut v = BigRational::from_integer(BigInt::from(0));

        let mut widths = Vec::new();
        // Six steps is enough to show the law and keeps the test fast; by step
        // 20 the numbers would be gigabytes.
        for _ in 0..6 {
            let a = -(&gm / (&x * &x));
            v = &v + &(&a * &dt);
            x = &x + &(&v * &dt);
            widths.push(x.numer().bits().max(x.denom().bits()));
        }

        println!("position-dependent force a = -GM/x^2:");
        for (i, bits) in widths.iter().enumerate() {
            println!("  step {:>2}: {bits:>6} bits", i + 1);
        }

        // The law that matters: bit width roughly triples every step. Assert a
        // conservative 2x so the test does not hinge on the exact constant,
        // while still failing loudly if growth ever becomes bounded.
        for i in 1..widths.len() {
            assert!(
                widths[i] > 2 * widths[i - 1],
                "bit width grew only {}x from step {} ({}) to step {} ({}); a bounded \
                 exact accumulator would invalidate  §5 and re-open \
                 whether exact arithmetic can enter the hot path",
                widths[i] / widths[i - 1].max(1),
                i,
                widths[i - 1],
                i + 1,
                widths[i]
            );
        }
        assert!(
            *widths.last().unwrap() > 4_000,
            "expected the position-dependent loop to pass 4000 bits within 6 steps, got {}",
            widths.last().unwrap()
        );
    }

    // ---------------------------------------------------------- lazy sharing

    /// **"Compute nothing yet, compute once on demand, then let many threads read
    /// the result" is feasible — provided the result is published as an immutable
    /// value instead of sharing a live exact object.**
    ///
    /// Compile-time facts (provable only by whether this compiles; no runtime
    /// assertion can express them):
    ///
    /// | Container | Holds `Real` while staying `Sync`? | Reason |
    /// | --- | --- | --- |
    /// | `OnceLock<Real>` | ❌ does not compile | `Sync` requires `T: Sync` |
    /// | `RwLock<Real>` | ❌ does not compile | `Sync` requires `T: Send + Sync` |
    /// | `Mutex<Real>` | ✅ | `Sync` only requires `T: Send` |
    /// | `OnceLock<BigInt>` / `OnceLock<BigRational>` | ✅ | the extracted immutable value is itself `Sync` |
    /// | `OnceLock<u64>` / `AtomicU64` (`f64` bit pattern) | ✅ | plain integers, lock-free read |
    ///
    /// Run-time fact (asserted here): **eight threads race for the same lazy slot
    /// and the computation happens exactly once.** The repository's `shared_arena`
    /// already has this shape (`f64` bit pattern into `AtomicU64` + seqlock
    /// generation); this test only pins the same pattern onto the precision tier.
    #[test]
    fn lazy_exact_value_is_computed_once_and_shared_lock_free() {
        use std::sync::OnceLock;
        use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};

        // Compile-time shape checks: these must be `Sync` or nothing below works.
        fn assert_sync<T: Sync>() {}
        assert_sync::<OnceLock<u64>>();
        assert_sync::<OnceLock<BigInt>>();
        assert_sync::<OnceLock<BigRational>>();
        assert_sync::<AtomicU64>();
        // A live `Real` has to go behind a Mutex; see the table above.
        assert_sync::<std::sync::Mutex<hyperreal::Real>>();

        static COMPUTES: AtomicUsize = AtomicUsize::new(0);
        static SIGN: OnceLock<u64> = OnceLock::new();

        /// The expensive thing being deferred: an exact orientation sign.
        fn exact_sign(k: i64) -> u64 {
            let r = |v: i64| Rational::new(v);
            let d = (&r(k + 3) - &r(k)) * (&r(k + 2) - &r(k * 2))
                - (&r(k + 1) - &r(k * 2)) * (&r(k + 1) - &r(k));
            let zero = Rational::new(0);
            // Publish the *sign* as a plain integer: immutable, Sync, and the
            // only thing the caller actually needs from the predicate.
            if d > zero {
                1
            } else if d < zero {
                u64::MAX
            } else {
                0
            }
        }

        const THREADS: usize = 8;
        let mut seen = [None; THREADS];

        std::thread::scope(|s| {
            let handles: Vec<_> = seen
                .iter_mut()
                .map(|slot| {
                    s.spawn(move || {
                        // All eight threads race to initialise the same slot.
                        let v = *SIGN.get_or_init(|| {
                            COMPUTES.fetch_add(1, Ordering::Relaxed);
                            exact_sign(7)
                        });
                        *slot = Some(v);
                    })
                })
                .collect();
            for h in handles {
                h.join().unwrap();
            }
        });

        // The whole point: one computation, eight readers.
        assert_eq!(
            COMPUTES.load(Ordering::Relaxed),
            1,
            "the lazy initialiser must run exactly once even with {THREADS} racing threads"
        );
        let first = seen[0].expect("thread 0 wrote its slot");
        assert!(
            seen.iter().all(|s| *s == Some(first)),
            "every thread must observe the same published value"
        );
        // Reading after publication is a plain atomic load (lock-free).
        assert_eq!(*SIGN.get().unwrap(), first);

        // Contrast: the same value behind a Mutex is also correct, but every
        // reader serialises on the lock. Correctness is identical; throughput
        // is not (see precision_ladder_speed_matrix for the measured gap).
        let guarded = std::sync::Mutex::new(exact_sign(7));
        let guarded_ref = &guarded;
        let mut mutex_reads = [None; THREADS];
        std::thread::scope(|s| {
            let handles: Vec<_> = mutex_reads
                .iter_mut()
                .map(|slot| {
                    s.spawn(move || {
                        let g = guarded_ref.lock().unwrap();
                        *slot = Some(*g);
                    })
                })
                .collect();
            for h in handles {
                h.join().unwrap();
            }
        });
        assert!(
            mutex_reads.iter().all(|r| *r == Some(first)),
            "Mutex-guarded read must agree with the published value"
        );
    }

    // ----------------------------------------------------- lossless precision

    // This file deliberately does **not** inline a copy of Dd:
    // `mps_formula::math::Dd` is the product implementation, and using it here
    // guarantees the test exercises the real type instead of a shadow copy.
    use mps_core::rapier::math::Dd;

    /// **Which stage loses the precision decides which method can recover it.**
    ///
    /// This is where the "increase the precision" request goes wrong most often:
    /// upgrading the operation to double-double **cannot recover bits that were
    /// already lost at the storage stage**. The three sub-scenarios below pin that
    /// distinction separately:
    ///
    /// 1. Accumulation rounding in the compute stage → compensated summation
    ///    saves it (Kahan / Neumaier).
    /// 2. Large-coordinate fractions in the storage stage → compensation cannot
    ///    help; DD storage or a floating origin is required.
    /// 3. Multiply-add chains (dot product / energy) → DD saves it, and DD is a
    ///    `Copy` value type, so it can enter the hot path.
    #[test]
    fn lossless_methods_are_matched_to_the_stage_that_loses_precision() {
        fn rel_err(got: f64, exact: f64) -> f64 {
            if exact == 0.0 {
                got.abs()
            } else {
                ((got - exact) / exact).abs()
            }
        }

        // ---- scenario 1: accumulate 1e-3 onto a 1e8 sum (small force on a large one) ----
        const N: u64 = 200_000;
        let mut big = BigRational::from_integer(BigInt::from(100_000_000));
        let mut naive = 100_000_000.0_f64;
        // Kahan starts from the same first term as `naive`.
        let mut kahan_sum = 100_000_000.0_f64;
        let mut kahan_c = 0.0_f64;
        for i in 1..N {
            let v = if i % 2 == 0 { 1.0e-3 } else { -5.0e-4 };
            naive += v;
            // Kahan
            let y = v - kahan_c;
            let t = kahan_sum + y;
            kahan_c = (t - kahan_sum) - y;
            kahan_sum = t;
            // exact reference
            big += BigRational::from_float(v).expect("finite");
        }
        use num_traits::cast::ToPrimitive;
        let exact = big.to_f64().expect("fits in f64");

        let naive_err = rel_err(naive, exact);
        let kahan_err = rel_err(kahan_sum, exact);
        println!("accumulating {N} terms (1e8 base + 1e-3 increments):");
        println!("  naive f64  = {naive:.17e}  relative error {naive_err:.3e}");
        println!("  Kahan      = {kahan_sum:.17e}  relative error {kahan_err:.3e}");
        assert!(
            naive_err > 0.0,
            "naive f64 summation should lose something here; if it did not, \
             this scenario stopped being representative"
        );
        assert!(
            kahan_err < naive_err,
            "Kahan ({kahan_err:.3e}) must beat naive ({naive_err:.3e}) — \
             compensated summation is supposed to recover the accumulation error"
        );

        // ---- scenario 2: resolve one micrometre on 1e12-magnitude coordinates ----
        let mag = 1.0e12_f64;
        let depth = 1.0e-6_f64;

        // 2a. f64 storage: the difference is already gone when stored
        let a_f64 = mag;
        let b_f64 = mag - depth; // the neighbour of mag; depth is swallowed
        let err_f64 = rel_err(a_f64 - b_f64, depth);

        // 2b. f64 storage + DD subtraction: upgrading the operation cannot undo
        // the storage loss
        let err_dd_on_f64 = rel_err((Dd::from_f64(a_f64) - Dd::from_f64(b_f64)).to_f64(), depth);

        // 2c. DD storage: the precision is carried from the storage stage on
        let err_dd_stored = rel_err(
            (Dd::from_parts(mag, 0.0) - Dd::from_parts(mag, -depth)).to_f64(),
            depth,
        );

        // 2d. floating origin: coordinates stored relative to a nearby origin, at
        // zero cost
        let err_origin = rel_err(0.0_f64 - (-depth), depth);

        println!("\nresolving one micrometre at 1e12 magnitude:");
        println!("  f64 store + f64 subtract   error {err_f64:.3e}");
        println!("  f64 store + DD subtract    error {err_dd_on_f64:.3e}");
        println!("  DD store  + DD subtract    error {err_dd_stored:.3e}");
        println!("  floating origin            error {err_origin:.3e}");

        assert!(
            err_f64 > 0.5,
            "f64 must lose a 1e-6 detail at 1e12 magnitude (got error {err_f64:.3e}); \
             if f64 suddenly resolves this, the float format changed"
        );
        assert!(
            (err_dd_on_f64 - err_f64).abs() < 1e-12,
            "double-double on already-collapsed f64 inputs must be just as wrong as f64 \
             ({err_dd_on_f64:.3e} vs {err_f64:.3e}) — this is the key negative result: \
             upgrading the OPERATION cannot recover bits lost at STORAGE time"
        );
        assert_eq!(
            err_dd_stored, 0.0,
            "carrying the value in DD from storage must reproduce the difference exactly"
        );
        assert_eq!(
            err_origin, 0.0,
            "storing relative to a nearby origin must reproduce the difference exactly"
        );

        // ---- scenario 3: the multiply-add chain of a dot product / energy ----
        let vals: Vec<f64> = (0..2_000).map(|i| 1.0e6 + (i as f64) * 1e-3).collect();
        let mut exact_sq = BigRational::from_integer(BigInt::from(0));
        for &x in &vals {
            let r = BigRational::from_float(x).expect("finite");
            exact_sq += &r * &r;
        }
        let exact_sq = exact_sq.to_f64().expect("fits");
        let mut naive_dot = 0.0_f64;
        for &x in &vals {
            naive_dot = x.mul_add(x, naive_dot);
        }
        let mut dd_dot = Dd::ZERO;
        for &x in &vals {
            // Products keep their residual, and the accumulation stays in Dd.
            dd_dot += Dd::from_f64(x) * Dd::from_f64(x);
        }
        let naive_dot_err = rel_err(naive_dot, exact_sq);
        let dd_dot_err = rel_err(dd_dot.to_f64(), exact_sq);
        println!("\n|v|^2 ({n} terms):", n = vals.len());
        println!("  naive fma  relative error {naive_dot_err:.3e}");
        println!("  DD         relative error {dd_dot_err:.3e}");
        assert!(
            dd_dot_err <= naive_dot_err,
            "DD dot product ({dd_dot_err:.3e}) should not be worse than naive ({naive_dot_err:.3e})"
        );
    }

    // ---------------------------------------------------------------- speed

    /// **Speed matrix.** `#[ignore]` because it needs `--release`, and a default
    /// `cargo test` is a debug build — comparing the speed of these implementations
    /// under debug is meaningless.
    ///
    /// ```text
    /// cargo test -p mps-test --release --lib -- precision_ladder --ignored --nocapture
    /// ```
    ///
    /// The inputs must **change every iteration**: constant inputs get folded into
    /// constants by LLVM, and this project once measured `i128` at 0.26 ns (the same
    /// as f64) because of exactly that.
    #[test]
    #[ignore = "timing matrix: needs --release, see docs/evidence/composition-strategy.md"]
    fn precision_ladder_speed_matrix() {
        use std::hint::black_box;
        use std::time::Instant;

        fn bench<F: FnMut(u64) -> u64>(name: &str, iters: u64, mut f: F) -> f64 {
            for i in 0..(iters / 20).max(1) {
                black_box(f(i));
            }
            let t = Instant::now();
            let mut acc = 0u64;
            for i in 0..iters {
                acc = acc.wrapping_add(black_box(f(i)));
            }
            let ns = t.elapsed().as_nanos() as f64 / iters as f64;
            println!("  {name:52} {ns:12.3} ns/op  (chk {acc})");
            ns
        }

        println!("\n== predicate path: one predicate, implementation cost per tier ==\n");

        // Every case derives its inputs from `i` so nothing can be folded.
        let f64_cost = bench("f64 orient2d", 5_000_000, |i| {
            let k = (i & 0xff) as f64;
            (orient_f64(k, k * 2.0, k + 3.0, k + 1.0, k + 1.0, k + 2.0) > 0.0) as u64
        });

        let i128_cost = bench("i128 orient2d (exact, integer coords)", 5_000_000, |i| {
            let k = (i & 0xff) as i64;
            (orient_i128(k, k * 2, k + 3, k + 1, k + 1, k + 2) > 0) as u64
        });

        let robust_cost = bench("robust::orient2d (exact, f64 coords)", 5_000_000, |i| {
            let k = (i & 0xff) as f64;
            let s = robust::orient2d(
                robust::Coord { x: k, y: k * 2.0 },
                robust::Coord {
                    x: k + 3.0,
                    y: k + 1.0,
                },
                robust::Coord {
                    x: k + 1.0,
                    y: k + 2.0,
                },
            );
            (s > 0.0) as u64
        });

        let bigint_cost = bench("BigInt orient2d (exact)", 500_000, |i| {
            let k = (i & 0xff) as i64;
            let b = |v: i64| BigInt::from(v);
            let d = (&b(k + 3) - &b(k)) * (&b(k + 2) - &b(k * 2))
                - (&b(k + 1) - &b(k * 2)) * (&b(k + 1) - &b(k));
            (d.sign() == num_bigint::Sign::Plus) as u64
        });

        let hyper_cost = bench("hyperreal Rational orient2d (exact)", 500_000, |i| {
            let k = (i & 0xff) as i64;
            let r = |v: i64| Rational::new(v);
            let d = (&r(k + 3) - &r(k)) * (&r(k + 2) - &r(k * 2))
                - (&r(k + 1) - &r(k * 2)) * (&r(k + 1) - &r(k));
            (d > Rational::new(0)) as u64
        });

        let bigrat_cost = bench("BigRational orient2d (exact)", 200_000, |i| {
            let k = (i & 0xff) as i64;
            let q = |v: i64| BigRational::from_integer(BigInt::from(v));
            let d = (&q(k + 3) - &q(k)) * (&q(k + 2) - &q(k * 2))
                - (&q(k + 1) - &q(k * 2)) * (&q(k + 1) - &q(k));
            (d.numer().sign() == num_bigint::Sign::Plus) as u64
        });

        println!("\n== multiples relative to f64 ==\n");
        println!("  i128            {:.2}x", i128_cost / f64_cost);
        println!("  robust          {:.2}x", robust_cost / f64_cost);
        println!("  BigInt          {:.1}x", bigint_cost / f64_cost);
        println!("  hyperreal Rat   {:.1}x", hyper_cost / f64_cost);
        println!("  BigRational     {:.1}x", bigrat_cost / f64_cost);

        // ---- double-double (`mps_formula::math::Dd`, high precision usable in the
        // hot path) ----
        println!("\n== double-double (product implementation mps_formula::math::Dd) ==\n");
        let dd_add = bench("Dd add", 20_000_000, |i| {
            let mut s = Dd::ZERO;
            for k in 0..8 {
                s += Dd::from_f64(black_box(((i + k) & 0xff) as f64));
            }
            s.to_f64().to_bits()
        });
        let dd_mul = bench("Dd mul", 10_000_000, |i| {
            let a = Dd::from_f64(black_box(((i & 0xff) as f64) + 1.0));
            let b = Dd::from_f64(black_box(((i & 0x7f) as f64) + 0.5));
            (a * b).to_f64().to_bits()
        });
        let dd_div = bench("Dd div", 5_000_000, |i| {
            let a = Dd::from_f64(black_box(((i & 0xff) as f64) + 1.0));
            let b = Dd::from_f64(black_box(((i & 0x7f) as f64) + 0.5));
            (a / b).to_f64().to_bits()
        });
        let dd_sqrt = bench("Dd sqrt", 2_000_000, |i| {
            Dd::from_f64(black_box(((i & 0xff) as f64) + 1.0))
                .sqrt()
                .to_f64()
                .to_bits()
        });
        // Same-shaped f64 baselines so the multiples are honest.
        let f64_add8 = bench("f64 add x8 (baseline)", 20_000_000, |i| {
            let mut s = 0.0_f64;
            for k in 0..8 {
                s += black_box(((i + k) & 0xff) as f64);
            }
            s.to_bits()
        });
        let f64_mul = bench("f64 mul (baseline)", 10_000_000, |i| {
            (black_box(((i & 0xff) as f64) + 1.0) * black_box(((i & 0x7f) as f64) + 0.5)).to_bits()
        });
        let f64_div = bench("f64 div (baseline)", 5_000_000, |i| {
            (black_box(((i & 0xff) as f64) + 1.0) / black_box(((i & 0x7f) as f64) + 0.5)).to_bits()
        });
        let f64_sqrt = bench("f64 sqrt (baseline)", 10_000_000, |i| {
            black_box(((i & 0xff) as f64) + 1.0).sqrt().to_bits()
        });
        println!(
            "\n  relative to f64: add {:.1}x  mul {:.1}x  div {:.1}x  sqrt {:.1}x",
            dd_add / f64_add8,
            dd_mul / f64_mul,
            dd_div / f64_div,
            dd_sqrt / f64_sqrt
        );
        println!(
            "  about 106 bits of precision (f64 has 53); still hundreds of times more expensive than exact rationals."
        );
        assert!(
            dd_add < 40.0 * f64_add8,
            "Dd add should stay within ~40x of f64 (got {:.1}x); a regression here \
             would invalidate  §3",
            dd_add / f64_add8
        );
        assert!(
            dd_mul < 40.0 * f64_mul,
            "Dd mul should stay within ~40x of f64 (got {:.1}x)",
            dd_mul / f64_mul
        );
        println!("\n  Caveat: these are steady-state costs with the operands already in memory;");
        println!(
            "  a real fallback path also pays construction/normalisation, see composition-strategy.md §1."
        );

        // ---- lazy sharing: once computed, how cheap is a read, and can it run in
        // parallel ----
        use std::sync::atomic::{AtomicU64, Ordering};
        use std::sync::{Mutex, OnceLock};

        println!("\n== reads after lazy publication (vs recomputing every time) ==\n");

        static EXACT: OnceLock<BigInt> = OnceLock::new();
        let _ = EXACT.get_or_init(|| BigInt::from(1));
        let once_read = bench("OnceLock<BigInt>::get (published)", 50_000_000, |_| {
            black_box(EXACT.get().unwrap()).sign() as u64
        });

        static BITS: OnceLock<u64> = OnceLock::new();
        let _ = BITS.get_or_init(|| 3.25_f64.to_bits());
        let bits_read = bench("OnceLock<u64>::get (published)", 50_000_000, |_| {
            f64::from_bits(*BITS.get().unwrap()).to_bits()
        });

        static ATOM: AtomicU64 = AtomicU64::new(0);
        ATOM.store(3.25_f64.to_bits(), Ordering::Release);
        let atom_read = bench("AtomicU64::load(Acquire)", 50_000_000, |_| {
            f64::from_bits(ATOM.load(Ordering::Acquire)).to_bits()
        });

        let guarded = Mutex::new(Rational::new(7));
        let mutex_read = bench("Mutex<hyperreal Rational> lock+read", 5_000_000, |_| {
            guarded.lock().unwrap().is_zero() as u64
        });

        println!("\n  speedup relative to \"recompute every time\" ({hyper_cost:.0} ns):");
        println!("  OnceLock<BigInt>  {:.0}x", hyper_cost / once_read);
        println!("  OnceLock<u64>     {:.0}x", hyper_cost / bits_read);
        println!("  AtomicU64         {:.0}x", hyper_cost / atom_read);
        println!("  Mutex<Real>       {:.0}x", hyper_cost / mutex_read);

        // ---- multithreading: does reading a published value serialise? ----
        println!("\n== multithreaded reads: Atomic vs Mutex ==\n");
        for &n in &[1usize, 4, 8] {
            let t = Instant::now();
            let mut sum = 0u64;
            std::thread::scope(|s| {
                let hs: Vec<_> = (0..n)
                    .map(|_| {
                        s.spawn(|| {
                            let mut acc = 0u64;
                            for _ in 0..500_000u64 {
                                acc = acc.wrapping_add(
                                    f64::from_bits(ATOM.load(Ordering::Relaxed)).to_bits(),
                                );
                            }
                            acc
                        })
                    })
                    .collect();
                sum = hs.into_iter().map(|h| h.join().unwrap()).sum();
            });
            let wall = t.elapsed().as_secs_f64();
            println!(
                "  AtomicU64 {n:>2} threads x 5e5: {:>6.3} s  per thread {:>6.3} ns/read  (chk {sum})",
                wall,
                wall * 1e9 / 5e5
            );
        }
        for &n in &[1usize, 4, 8] {
            let t = Instant::now();
            let mut sum = 0u64;
            std::thread::scope(|s| {
                let hs: Vec<_> = (0..n)
                    .map(|_| {
                        s.spawn(|| {
                            let mut acc = 0u64;
                            for _ in 0..200_000u64 {
                                acc = acc.wrapping_add(guarded.lock().unwrap().is_zero() as u64);
                            }
                            acc
                        })
                    })
                    .collect();
                sum = hs.into_iter().map(|h| h.join().unwrap()).sum();
            });
            let wall = t.elapsed().as_secs_f64();
            println!(
                "  Mutex     {n:>2} threads x 2e5: {:>6.3} s  per thread {:>6.1} ns/read  (chk {sum})",
                wall,
                wall * 1e9 / 2e5
            );
        }
        println!(
            "\n  A published value that is only read does not serialise; a Mutex takes the lock every time, so more threads means slower."
        );
        println!(
            "  The repository's shared_arena already has this shape (f64 bit pattern into AtomicU64 + seqlock)."
        );

        // Guard the shape of the result, not the absolute numbers. If the exact
        // tiers ever became competitive on the predicate path,  would
        // need re-deriving.
        assert!(
            i128_cost < 20.0 * f64_cost,
            "i128 orientation should stay within ~20x of f64 (got {:.1}x); \
             if it ballooned, re-check ",
            i128_cost / f64_cost
        );
        assert!(
            bigrat_cost > 100.0 * i128_cost,
            "BigRational should stay far more expensive than i128 \
             (got {:.1}x); if that gap closed, re-open  §1",
            bigrat_cost / i128_cost
        );
        // Lazy publication must be orders of magnitude cheaper than recomputing,
        // otherwise the whole memoisation idea buys nothing.
        assert!(
            atom_read * 100.0 < hyper_cost,
            "a published AtomicU64 read ({atom_read:.3} ns) should be >100x cheaper than \
             recomputing the exact predicate ({hyper_cost:.0} ns)"
        );
    }
}
