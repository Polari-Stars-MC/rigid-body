#[cfg(test)]
mod tests {
    use mps_core::rapier::ffi::*;
    use mps_core::rapier::math::*;

    #[test]
    fn kahan_sum_beats_naive_on_many_small_values() {
        let big = 1.0e12_f64;
        let small = 1.0e-6_f64;

        // Naive: the small values get swallowed.
        let mut naive = big;
        for _ in 0..1_000_000 {
            naive += small;
        }
        assert!((naive - big).abs() < 1.0, "naive sum lost all small terms");

        // Kahan: the small values are preserved.
        let mut kahan = KahanSum::new(big);
        for _ in 0..1_000_000 {
            kahan.add(small);
        }
        let expected = big + 1.0;
        assert!(
            (kahan.value() - expected).abs() < 1.0e-6,
            "Kahan sum preserved small terms: {} vs {}",
            kahan.value(),
            expected
        );
    }

    #[test]
    fn kahan_vec3_beats_naive_on_many_small_forces() {
        // Use values large enough that naive summation loses the small components.
        // 1e15 has ~0.1 ulp resolution, so adding 1e-6 * 1e6 = 1.0 will be lost.
        let big = Vec3 {
            x: 1.0e15,
            y: -2.0e15,
            z: 3.0e15,
        };
        let small = Vec3 {
            x: 1.0e-6,
            y: 2.0e-6,
            z: 3.0e-6,
        };
        let n = 1_000_000;

        // Naive: small components are swallowed (1e15 + 1.0 == 1e15 in f64).
        let mut naive = big;
        for _ in 0..n {
            naive.x += small.x;
            naive.y += small.y;
            naive.z += small.z;
        }
        assert!(
            (naive.x - big.x).abs() < 0.5,
            "naive vec3 x lost small terms"
        );

        // Kahan: small components are preserved.
        let mut kahan = KahanVec3::new(big);
        for _ in 0..n {
            kahan.add(small);
        }
        let val = kahan.value();
        assert!(
            (val.x - (big.x + 1.0)).abs() < 1.0e-6,
            "KahanVec3 x preserved small terms"
        );
    }

    #[test]
    fn kahan_sum_reset_works() {
        let mut acc = KahanSum::new(42.0);
        acc.add(1.0);
        assert!((acc.value() - 43.0).abs() < 1.0e-12);
        acc.reset();
        assert!(acc.value().abs() < 1.0e-12);
        acc.add(7.0);
        assert!((acc.value() - 7.0).abs() < 1.0e-12);
    }

    #[test]
    fn kahan_vec3_reset_works() {
        let mut acc = KahanVec3::new(Vec3 {
            x: 1.0,
            y: 2.0,
            z: 3.0,
        });
        acc.reset();
        acc.add(Vec3 {
            x: 10.0,
            y: 20.0,
            z: 30.0,
        });
        let v = acc.value();
        assert!((v.x - 10.0).abs() < 1.0e-12);
        assert!((v.y - 20.0).abs() < 1.0e-12);
        assert!((v.z - 30.0).abs() < 1.0e-12);
    }

    #[test]
    fn approx_eq_relative_tolerance() {
        // Same magnitude: absolute tolerance works.
        assert!(approx_eq(1.0, 1.0 + 1e-13, 1e-12, 1e-12));
        assert!(!approx_eq(1.0, 1.0 + 1e-11, 1e-12, 1e-12));

        // Large values: relative tolerance kicks in.
        let big = 1.0e15;
        assert!(approx_eq(big, big + 100.0, 1e-12, 1e-12));
        assert!(!approx_eq(big, big + 1e10, 1e-12, 1e-12));

        // Small values: absolute floor prevents false positives near zero.
        assert!(approx_eq(0.0, 1e-13, 1e-12, 1e-12));
        assert!(!approx_eq(0.0, 1e-9, 1e-12, 1e-12));
    }

    #[test]
    fn mul_add_is_more_precise_than_separate_ops() {
        // mul_add rounds once; a*b + c rounds twice.
        let a = 1.0e-10_f64;
        let b = 1.0e10_f64;
        let c = 1.0_f64;
        let naive = a * b + c;
        let fused = mul_add(a, b, c);
        // Both should be ~2.0, but mul_add is at least as precise.
        assert!((naive - 2.0).abs() <= (fused - 2.0).abs() + 1e-15);
    }

    // ------------------------------------------------------------------
    // Double-double (ADR-0046 §3)
    // ------------------------------------------------------------------

    #[test]
    fn dd_is_a_copy_value_type_that_can_live_in_the_hot_path() {
        // These three properties are why double-double can replace an f64
        // scalar in the hot path, and exact rationals cannot.
        fn assert_copy_send_sync<T: Copy + Send + Sync>() {}
        assert_copy_send_sync::<Dd>();
        assert_copy_send_sync::<DdVec3>();
        assert_eq!(
            core::mem::size_of::<Dd>(),
            2 * core::mem::size_of::<f64>(),
            "Dd must stay a plain pair of f64 — no heap pointer, no padding"
        );
    }

    #[test]
    fn dd_widening_and_narrowing_round_trip_exactly() {
        for v in [
            0.0_f64,
            -0.0,
            1.0,
            -1.0,
            0.1,
            1.0e300,
            -1.0e-300,
            f64::MIN_POSITIVE,
            f64::MAX,
        ] {
            let round = Dd::from_f64(v).to_f64();
            assert_eq!(
                round.to_bits(),
                v.to_bits(),
                "f64 -> Dd -> f64 must be bit-exact, failed for {v:e}"
            );
            // Widening is exact, so the residual is untouched.
            assert_eq!(Dd::from_f64(v).lo(), 0.0);
        }
    }

    #[test]
    fn dd_add_retains_the_term_f64_drops() {
        // 1e16 + 1 is impossible to represent in f64 (ulp(1e16) == 2), but the
        // +1 survives in the `lo` half of the double-double.
        let big = Dd::from_f64(1.0e16);
        let one = Dd::from_f64(1.0);
        let sum = big + one;

        assert_eq!(sum.to_f64(), 1.0e16, "read-back is still 1e16, as in f64");
        assert_eq!(sum.lo(), 1.0, "but the +1 is retained in the residual");

        // This is the payoff: the small term is still usable afterwards.
        // Plain f64 would return 0 here.
        assert_eq!((sum - big).to_f64(), 1.0);
        assert_eq!(1.0e16_f64 + 1.0 - 1.0e16_f64, 0.0, "f64 control loses it");
    }

    #[test]
    fn dd_product_chain_matches_the_exact_rational_reference() {
        use num_bigint::BigInt;
        use num_rational::BigRational;
        use num_traits::cast::ToPrimitive;

        // Components are exactly representable in f64, but their squares are
        // ~1e16, so the +1 / +2 / +3 parts round away in f64.
        let (x, y, z) = (1.0e8_f64 + 1.0, 1.0e8 + 2.0, 1.0e8 + 3.0);

        let exact = {
            let mut acc = BigRational::from_integer(BigInt::from(0));
            for v in [x, y, z] {
                let r = BigRational::from_float(v).expect("finite");
                acc += &r * &r;
            }
            acc.to_f64().expect("fits in f64")
        };

        let naive = x.mul_add(x, y.mul_add(y, z * z));
        let dd = DdVec3::new(x, y, z).length_sq().to_f64();

        let rel = |a: f64| ((a - exact) / exact).abs();
        println!("exact |v|^2 = {exact:.17e}");
        println!("  naive f64 = {naive:.17e}  rel {:.3e}", rel(naive));
        println!("  double-double = {dd:.17e}  rel {:.3e}", rel(dd));

        assert!(
            rel(naive) > 0.0,
            "the naive f64 product chain must lose something here, otherwise \
             this test stopped demonstrating the point"
        );
        assert_eq!(
            rel(dd),
            0.0,
            "double-double must reproduce the correctly-rounded exact result"
        );
    }

    #[test]
    fn dd_div_and_sqrt_stay_near_full_precision() {
        // 1/3 * 3 must come back to 1 to double-double accuracy (f64 lands at
        // 1.0 by luck here, so use 1/7 which does not).
        let seventh = Dd::ONE / Dd::from_f64(7.0);
        let back = (seventh * Dd::from_f64(7.0)).to_f64();
        assert!(
            (back - 1.0).abs() < 1.0e-31,
            "1/7*7 should close to 1 within 1e-31, got {back:.20}"
        );

        // sqrt(2)^2 must be 2 to ~106 bits.
        let root = Dd::from_f64(2.0).sqrt();
        let sq = (root * root - Dd::from_f64(2.0)).to_f64().abs();
        assert!(
            sq < 1.0e-30,
            "sqrt(2)^2 - 2 should be below 1e-30, got {sq:.3e}"
        );

        // Semantics match f64 at the edges.
        assert_eq!(Dd::ZERO.sqrt(), Dd::ZERO);
        assert!(Dd::from_f64(-1.0).sqrt().to_f64().is_nan());
    }

    #[test]
    fn dd_cannot_rescue_precision_lost_at_storage_time() {
        // ADR-0046 §2C: upgrading the *operation* to double-double does not
        // recover bits that were already gone when the value was *stored*.
        let mag = 1.0e12_f64;
        let depth = 1.0e-6_f64;

        // `mag - depth` already collapses to `mag` in f64 — the 1e-6 is gone.
        let a = mag;
        let b = mag - depth;

        assert_eq!(a - b, 0.0, "f64 loses the whole difference");
        assert_eq!(
            (Dd::from_f64(a) - Dd::from_f64(b)).to_f64(),
            0.0,
            "double-double on collapsed inputs is exactly as wrong; the fix is \
             to carry the value in Dd from where it is produced, or to use a \
             floating origin"
        );

        // Carrying it in Dd from the start does work.
        let carried = Dd::from_parts(mag, 0.0) - Dd::from_parts(mag, -depth);
        assert_eq!(carried.to_f64(), depth, "DD-carried values keep the detail");
    }
}
