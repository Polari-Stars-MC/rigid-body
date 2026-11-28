//! 精度阶梯对比测试：现在的方法 vs 后续要走的路。
//!
//! 这个文件是 [ADR-0042](../../../docs/adr/0042-hyperreal-availability-boundary.md)、
//! [ADR-0043](../../../docs/adr/0043-exact-arithmetic-alternatives.md)、
//! [ADR-0044](../../../docs/adr/0044-precision-composition-strategy.md) 的落地守门。
//! 那三条 ADR 的原始实测数据在
//! [docs/evidence/composition-strategy.md](../../../docs/evidence/composition-strategy.md)，
//! 本文件不复刻那些数字表——它钉**行为**，数字由 `--nocapture` 现场打印。
//!
//! # 比的是什么
//!
//! | 档位 | 是什么 | 代表「现在」还是「以后」 |
//! | --- | --- | --- |
//! | f64 | 仓库当前唯一标量（ADR-0001） | **现在** |
//! | `i128` | 整数坐标的精确判定 | 以后（零依赖） |
//! | `robust` | 自适应展开精确谓词 | 以后 |
//! | `hyperreal::Rational` | 精确有理数 | 以后（仅参考解层） |
//! | `num_rational::BigRational` | 精确有理数（对照） | 以后 |
//!
//! # 三个被测维度
//!
//! 1. **精度**：f64 判定在什么输入上会错，精确档为什么不会。
//! 2. **速度**：每档的 ns/op（`#[ignore]`，必须 `--release` 才有意义）。
//! 3. **内存**：每档的 `size_of`，以及精确层的位宽随步数怎么涨——
//!    后者才是精确算术真正的内存代价，`size_of` 只是入场费。
//!
//! # 不测什么
//!
//! 堆分配次数需要装 `#[global_allocator]`，那会影响同二进制里其余 1600+ 个测试，
//! 不值得。要数分配用外部工具（`heaptrack` / `dhat`），不要在这里装钩子。
//!
//! # 跑法
//!
//! ```text
//! cargo test -p mps-test --lib precision_ladder                    # 行为守门（快）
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

    // ---------------------------------------------------------------- 精度 1

    /// **现在（f64）在这一类输入上判错，以后（`robust`）判对。**
    ///
    /// 构造：近共线的浮点三元组。`c` 先在实数域上落在 `a->b` 上，再舍入成
    /// `f64`。舍入把 `c` 推离直线一个 ulp 量级，而 f64 的行列式在乘积处
    /// 又会再舍入一次——两次误差同量级，符号就翻。
    ///
    /// 这不是人为的极端例子：共面接触、退化三角形、网格共线判定
    /// 每天都在这条边界上。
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
        // to pay for exact predicates disappears and ADR-0044 todo 3 closes.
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

    // ---------------------------------------------------------------- 精度 2

    /// **整数网格：`i128` 永远精确，f64 在乘积超出 53 位后开始判错。**
    ///
    /// 这条要证明的不是「f64 一定错」，而是**阈值在哪**：
    ///
    /// - 共线中点这类对称构造下，f64 的两次舍入互相抵消，各量级都不错。
    ///   只测这个会得出「整数坐标下 f64 没问题」的错误结论。
    /// - 真正能触发错误的是**非对称的近共线**：用 Bezout 恒等式构造
    ///   `det = ±1` 的三元组，此时 f64 乘积的舍入误差（~2^54 处约 ±4）
    ///   比真值大，符号就翻。
    ///
    /// `i128` 在所有这些量级下都精确，因为 `i32` 方块坐标的差值乘积
    /// 只有 2^64 量级，而 `i128` 有 2^127。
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
             got {:.1}% — if f64 became exact here, re-derive ADR-0044",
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
    // ---------------------------------------------------------------- 精度 3

    /// **所有精确档互相一致。** 四个实现（`i128` / `BigInt` /
    /// `hyperreal::Rational` / `BigRational`）对同一批输入必须给出同一个符号，
    /// 否则「精确」这个词就没有定义。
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

    // ---------------------------------------------------------------- 内存 1

    /// **入场费：每个值占多少字节。**
    ///
    /// 这不是精确层的全部内存代价（见下一个测试），但它决定了
    /// 「能不能放进 arena 的槽位」这个结构性问题的答案。
    /// `Real` 232 字节 × 1e6 个刚体槽 ≈ 232 MB，远超 arena 的
    /// `MAX_ARENA_TOTAL_BYTES = 256 MiB` 里属于刚体状态的那部分。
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
        assert_eq!(f64_sz, 8, "f64 is the ABI scalar (ADR-0001)");
        assert_eq!(i128_sz, 16, "i128 must stay a plain 16-byte value");
        fn assert_copy<T: Copy>() {}
        assert_copy::<i128>();
        assert_copy::<f64>();

        // The exact tiers are heap-backed and much larger. Record the fact so a
        // future shrink (ADR-0042 §6 trigger 2) becomes visible here.
        assert!(
            hyper_real_sz > 8 * f64_sz,
            "hyperreal::Real should stay much larger than f64; \
             if it shrank below eight f64s, re-check ADR-0042 trigger 2"
        );
    }

    // ---------------------------------------------------------------- 内存 2

    /// **精确层真正的内存代价：位宽随步数的增长形状。**
    ///
    /// 这件事分两种动力学，结论差别巨大，必须分开测：
    ///
    /// 1. **恒定加速度**（`a` 是常数）：`v += a*dt` 与 `x += v*dt` 的分母
    ///    都能约分，位宽几乎不涨。**只测这个会得出「精确算术能进热路径」
    ///    的错误结论。**
    /// 2. **位置依赖力**（`a = -GM/x²`，即真实的 N 体/弹簧闭环）：每一步的
    ///    分母都被上一步的平方放大，实测位宽**每步 ×3**。
    ///    第 6 步已经 4763 位，第 20 步是 3^20 量级——不可行。
    ///
    /// 第 2 种才是物理引擎的真实形态，所以它是这里的守门对象。
    /// 若将来上游做了延迟归一化或区间截断让位宽变有界，这里会先红。
    #[test]
    fn exact_accumulation_grows_without_bound() {
        // ---- 情况 1：恒定加速度，分母有界 ----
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

        // ---- 情况 2：位置依赖力，位宽爆炸 ----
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
                 exact accumulator would invalidate ADR-0043 §5 and re-open \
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

    // ------------------------------------------------------------ 惰性共享

    /// **「先不算，需要时算一次，然后多线程共享读」是可行的——
    /// 但前提是把结果发布成不可变值，而不是共享活的精确对象。**
    ///
    /// 编译期事实（这部分只靠能不能编译来证明，写不出运行时断言）：
    ///
    /// | 容器 | 能装 `Real` 并保持 `Sync`？ | 原因 |
    /// | --- | --- | --- |
    /// | `OnceLock<Real>` | ❌ 编译失败 | `Sync` 要求 `T: Sync` |
    /// | `RwLock<Real>` | ❌ 编译失败 | `Sync` 要求 `T: Send + Sync` |
    /// | `Mutex<Real>` | ✅ | `Sync` 只要求 `T: Send` |
    /// | `OnceLock<BigInt>` / `OnceLock<BigRational>` | ✅ | 提取出的不可变值本身 `Sync` |
    /// | `OnceLock<u64>` / `AtomicU64`（`f64` 位模式） | ✅ | 纯整数，锁自由读 |
    ///
    /// 运行期事实（这里断言）：**八个线程抢同一个惰性槽，计算只发生一次。**
    /// 仓库里 `shared_arena` 已经是这个形状（`f64` 位模式进 `AtomicU64` +
    /// seqlock generation），本测试只是把同一模式钉在精度层上。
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

    // ------------------------------------------------------------ 无损精度

    // 这里刻意**不再**内联一份 Dd 副本：`mps_formula::math::Dd` 是产品实现，
    // 本文件改用它，保证测试验证的是真实类型而不是影子副本。
    use mps_core::rapier::math::Dd;

    /// **误差发生在哪个阶段，决定用哪种方法救。**
    ///
    /// 这是「加大精度」这个诉求最容易走错的地方：把运算升级成 double-double
    /// **救不了在存储阶段就已经丢掉的位**。下面三个子场景把这条分开钉住：
    ///
    /// 1. 计算阶段的累加舍入 → 补偿求和能救（Kahan / Neumaier）。
    /// 2. 存储阶段的大坐标小数 → 补偿救不了；必须 DD 存储或浮动原点。
    /// 3. 乘加链（点积/能量）→ DD 能救，且 DD 是 `Copy` 值类型，能进热路径。
    #[test]
    fn lossless_methods_are_matched_to_the_stage_that_loses_precision() {
        fn rel_err(got: f64, exact: f64) -> f64 {
            if exact == 0.0 {
                got.abs()
            } else {
                ((got - exact) / exact).abs()
            }
        }

        // ---- 场景 1：把 1e-3 累加到一个 1e8 的和上（大力上叠小力）----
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
        println!("累加 {N} 项（1e8 基底 + 1e-3 增量）:");
        println!("  naive f64  = {naive:.17e}  相对误差 {naive_err:.3e}");
        println!("  Kahan      = {kahan_sum:.17e}  相对误差 {kahan_err:.3e}");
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

        // ---- 场景 2：1e12 量级坐标上分辨 1 微米 ----
        let mag = 1.0e12_f64;
        let depth = 1.0e-6_f64;

        // 2a. f64 存储：差值在存储时就没了
        let a_f64 = mag;
        let b_f64 = mag - depth; // == mag 的邻位，depth 被吞掉
        let err_f64 = rel_err(a_f64 - b_f64, depth);

        // 2b. f64 存储 + DD 相减：升级运算救不了存储损失
        let err_dd_on_f64 = rel_err((Dd::from_f64(a_f64) - Dd::from_f64(b_f64)).to_f64(), depth);

        // 2c. DD 存储：精度从存储阶段就带着
        let err_dd_stored = rel_err(
            (Dd::from_parts(mag, 0.0) - Dd::from_parts(mag, -depth)).to_f64(),
            depth,
        );

        // 2d. 浮动原点：坐标相对近邻原点存，零成本
        let err_origin = rel_err(0.0_f64 - (-depth), depth);

        println!("\n1e12 量级下分辨 1 微米:");
        println!("  f64 存 + f64 相减  误差 {err_f64:.3e}");
        println!("  f64 存 + DD 相减   误差 {err_dd_on_f64:.3e}");
        println!("  DD 存  + DD 相减   误差 {err_dd_stored:.3e}");
        println!("  浮动原点           误差 {err_origin:.3e}");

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

        // ---- 场景 3：点积 / 能量的乘加链 ----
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
            dd_dot = dd_dot + Dd::from_f64(x) * Dd::from_f64(x);
        }
        let naive_dot_err = rel_err(naive_dot, exact_sq);
        let dd_dot_err = rel_err(dd_dot.to_f64(), exact_sq);
        println!("\n|v|^2（{n} 项）:", n = vals.len());
        println!("  naive fma  相对误差 {naive_dot_err:.3e}");
        println!("  DD         相对误差 {dd_dot_err:.3e}");
        assert!(
            dd_dot_err <= naive_dot_err,
            "DD dot product ({dd_dot_err:.3e}) should not be worse than naive ({naive_dot_err:.3e})"
        );
    }

    // ---------------------------------------------------------------- 速度

    /// **速度矩阵。** `#[ignore]` 因为它需要 `--release`，而默认 `cargo test`
    /// 是 debug 构建——在 debug 下比这几种实现的快慢毫无意义。
    ///
    /// ```text
    /// cargo test -p mps-test --release --lib -- precision_ladder --ignored --nocapture
    /// ```
    ///
    /// 输入必须**每轮变化**：常量输入会被 LLVM 折叠成常数，
    /// 本项目曾因此把 `i128` 测成 0.26 ns（与 f64 相同）的假象。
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

        println!("\n== 判定路径：同一谓词，每档的实现成本 ==\n");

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

        println!("\n== 相对 f64 的倍数 ==\n");
        println!("  i128            {:.2}x", i128_cost / f64_cost);
        println!("  robust          {:.2}x", robust_cost / f64_cost);
        println!("  BigInt          {:.1}x", bigint_cost / f64_cost);
        println!("  hyperreal Rat   {:.1}x", hyper_cost / f64_cost);
        println!("  BigRational     {:.1}x", bigrat_cost / f64_cost);

        // ---- double-double（mps_formula::math::Dd，热路径可用的高精度表示）----
        println!("\n== double-double（产品实现 mps_formula::math::Dd）==\n");
        let dd_add = bench("Dd add", 20_000_000, |i| {
            let mut s = Dd::ZERO;
            for k in 0..8 {
                s = s + Dd::from_f64(black_box(((i + k) & 0xff) as f64));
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
            "\n  相对 f64：add {:.1}x  mul {:.1}x  div {:.1}x  sqrt {:.1}x",
            dd_add / f64_add8,
            dd_mul / f64_mul,
            dd_div / f64_div,
            dd_sqrt / f64_sqrt
        );
        println!("  精度约 106 位（f64 是 53 位）；对照精确有理数仍是百倍以上代价。");
        assert!(
            dd_add < 40.0 * f64_add8,
            "Dd add should stay within ~40x of f64 (got {:.1}x); a regression here \
             would invalidate ADR-0046 §3",
            dd_add / f64_add8
        );
        assert!(
            dd_mul < 40.0 * f64_mul,
            "Dd mul should stay within ~40x of f64 (got {:.1}x)",
            dd_mul / f64_mul
        );
        println!("\n  注意：这些是「操作数已在内存里」的稳态成本；");
        println!("  真实回退路径还要加构造/归一化的成本，见 composition-strategy.md §1。");

        // ---- 惰性共享：算一次之后，读取有多便宜、能不能并行 ----
        use std::sync::atomic::{AtomicU64, Ordering};
        use std::sync::{Mutex, OnceLock};

        println!("\n== 惰性发布后的读取（vs 每次重算）==\n");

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

        println!("\n  相对「每次重算」（{hyper_cost:.0} ns）的加速：");
        println!("  OnceLock<BigInt>  {:.0}x", hyper_cost / once_read);
        println!("  OnceLock<u64>     {:.0}x", hyper_cost / bits_read);
        println!("  AtomicU64         {:.0}x", hyper_cost / atom_read);
        println!("  Mutex<Real>       {:.0}x", hyper_cost / mutex_read);

        // ---- 多线程：只读发布值是否串行 ----
        println!("\n== 多线程读取：Atomic vs Mutex ==\n");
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
                "  AtomicU64 {n:>2} 线程 x 5e5: {:>6.3} s  每线程 {:>6.3} ns/次  (chk {sum})",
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
                "  Mutex     {n:>2} 线程 x 2e5: {:>6.3} s  每线程 {:>6.1} ns/次  (chk {sum})",
                wall,
                wall * 1e9 / 2e5
            );
        }
        println!("\n  只读的已发布值不串行；Mutex 每次都抢锁，线程越多越慢。");
        println!("  仓库的 shared_arena 已经是这个形状（f64 位模式进 AtomicU64 + seqlock）。");

        // Guard the shape of the result, not the absolute numbers. If the exact
        // tiers ever became competitive on the predicate path, ADR-0044 would
        // need re-deriving.
        assert!(
            i128_cost < 20.0 * f64_cost,
            "i128 orientation should stay within ~20x of f64 (got {:.1}x); \
             if it ballooned, re-check ADR-0044",
            i128_cost / f64_cost
        );
        assert!(
            bigrat_cost > 100.0 * i128_cost,
            "BigRational should stay far more expensive than i128 \
             (got {:.1}x); if that gap closed, re-open ADR-0043 §1",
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
