/*
 * The three-limb f64 emulation, transliterated from `crates/mps-emu64`.
 *
 * This is the C transcription of the Rust reference in
 * `crates/mps-emu64/src/lib.rs` and it is NOT the specification: the Rust file
 * is. Every function below corresponds to one function of that file, operation
 * for operation, and its comment names it. A change to the arithmetic has to be
 * made in the Rust reference first and mirrored here, and the mirror test in
 * `mps-test` is what proves the Rust side is still an f64.
 *
 * Representation: `hi + mid + lo`, most significant first, the three limbs
 * non-overlapping (`|mid| <= ulp(hi) / 2`, `|lo| <= ulp(mid) / 2`), built only
 * from the classic exact transforms:
 *
 *   two_sum       (Knuth)  : a + b == s + e exactly;
 *   fast_two_sum  (Dekker) : the same in three additions when |a| >= |b|;
 *   two_prod      (Dekker) : a * b == p + e exactly, on the 2^12 + 1 Veltkamp
 *                            split, with no fused multiply-add;
 *   renorm3                : folds three arbitrary terms into a normalised
 *                            triple, exactly.
 *
 * The arithmetic is only exact when the compiler keeps IEEE semantics: this
 * must not be built with `-ffast-math`, and `a * b + c` must not be contracted
 * into an FMA, because `two_prod` recovers the rounding error of `a * b`. The
 * build script passes `-O2` and nothing else, which is the contract.
 *
 * Nothing here allocates, calls libm, or touches device memory: a `tf64` is
 * nine bytes' worth of registers (`hi`, `mid`, `lo`), and every caller carries
 * it through the same operations the Rust reference performs.
 *
 * Include it after `kernel_operator.h`, which provides `uint32_t`, `int32_t` and
 * the `__aicore__` attribute: it declares no type of its own besides `tf64`.
 * The macro names are prefixed `T_LIMB_` so they cannot collide with a toolkit
 * header that also defines `T_MAX`.
 */

#ifndef MPS_CANN_TF64_H
#define MPS_CANN_TF64_H

/* The largest finite `f32`, which is `f32::MAX` in the reference: 3.40282346...
 * times 10^38. Written as a literal so no <float.h> is needed on the device. */
#define T_LIMB_MAX 3.4028234663852886e+38f

/* `f32::NAN`: a quiet NaN with the canonical payload. */
#define T_LIMB_NAN_BITS 0x7fc00000u

/* `SQRT_STEPS` of the reference: the Newton iteration built from `div`, `add`
 * and an exact halving. */
#define T_LIMB_SQRT_STEPS 8

/* ── Bit-level helpers (the reference's `magnitude`, `is_negative`, ...) ──── */

__aicore__ inline uint32_t t_bits(float x) {
    union {
        float f;
        uint32_t u;
    } pun;
    pun.f = x;
    return pun.u;
}

__aicore__ inline float t_from_bits(uint32_t bits) {
    union {
        uint32_t u;
        float f;
    } pun;
    pun.u = bits;
    return pun.f;
}

__aicore__ inline float t_magnitude(float x) {
    return t_from_bits(t_bits(x) & 0x7fffffffu);
}

__aicore__ inline bool t_is_negative(float x) {
    return (t_bits(x) & 0x80000000u) != 0u;
}

__aicore__ inline float t_copy_sign(float magnitude, float sign_source) {
    return t_from_bits((t_bits(magnitude) & 0x7fffffffu) | (t_bits(sign_source) & 0x80000000u));
}

__aicore__ inline bool t_is_zero(float x) {
    return x == 0.0f;
}

__aicore__ inline bool t_is_finite(float x) {
    return ((t_bits(x) >> 23) & 0xffu) != 0xffu;
}

__aicore__ inline bool t_is_nan(float x) {
    return ((t_bits(x) >> 23) & 0xffu) == 0xffu && (t_bits(x) & 0x007fffffu) != 0u;
}

/* The unbiased binary exponent, subnormals read as -127. */
__aicore__ inline int32_t t_exponent(float x) {
    return static_cast<int32_t>((t_bits(x) >> 23) & 0xffu) - 127;
}

/* `2^k`, with `k` clamped to the range a single normal limb covers. */
__aicore__ inline float t_pow2(int32_t k) {
    int32_t value = k < -126 ? -126 : (k > 127 ? 127 : k);
    return t_from_bits(static_cast<uint32_t>(value + 127) << 23);
}

/* ── The limbs ───────────────────────────────────────────────────────────── */

typedef struct tf64_limbs {
    float hi;
    float mid;
    float lo;
} tf64;

__aicore__ inline tf64 t_make(float hi, float mid, float lo) {
    tf64 value;
    value.hi = hi;
    value.mid = mid;
    value.lo = lo;
    return value;
}

/* `mps_emu64::from_f32`: a one-limb value. */
__aicore__ inline tf64 t_from_float(float x) {
    return t_make(x, 0.0f, 0.0f);
}

__aicore__ inline tf64 t_zero() {
    return t_make(0.0f, 0.0f, 0.0f);
}

/* The reference's `all_zero`. */
__aicore__ inline bool t_all_zero(tf64 l) {
    return t_is_zero(l.hi) && t_is_zero(l.mid) && t_is_zero(l.lo);
}

/* The reference's `leading_limb`: the first non-zero limb, or the leading limb
 * as it stands when every limb is zero.
 *
 * Returning `l.hi` rather than a literal `0.0` is what keeps the sign of a
 * `-0.0` divisor or dividend alive: `1 / -0` has to answer `-T_LIMB_MAX`, not
 * `+T_LIMB_MAX`. */
__aicore__ inline float t_leading_limb(tf64 l) {
    if (!t_is_zero(l.hi)) {
        return l.hi;
    }
    if (!t_is_zero(l.mid)) {
        return l.mid;
    }
    if (!t_is_zero(l.lo)) {
        return l.lo;
    }
    return l.hi;
}

/* ── Exact transforms ────────────────────────────────────────────────────── */

/* `two_sum` (Knuth): a + b == s + e exactly. */
__aicore__ inline void t_two_sum(float a, float b, float *s, float *e) {
    const float sum = a + b;
    const float b_virtual = sum - a;
    const float a_virtual = sum - b_virtual;
    const float b_roundoff = b - b_virtual;
    const float a_roundoff = a - a_virtual;
    *s = sum;
    *e = a_roundoff + b_roundoff;
}

/* `fast_two_sum` (Dekker): the same, given |a| >= |b| or b == 0. */
__aicore__ inline void t_fast_two_sum(float a, float b, float *s, float *e) {
    const float sum = a + b;
    *s = sum;
    *e = b - (sum - a);
}

/* The Veltkamp splitter 2^12 + 1: both halves hold at most 12 bits. */
__aicore__ inline void t_split_f32(float a, float *hi, float *lo) {
    const float scaled = 4097.0f * a;
    *hi = scaled - (scaled - a);
    *lo = a - *hi;
}

/* `two_prod` (Dekker): a * b == p + e exactly, no fused multiply-add. */
__aicore__ inline void t_two_prod(float a, float b, float *p, float *e) {
    const float product = a * b;
    float a_hi;
    float a_lo;
    float b_hi;
    float b_lo;
    t_split_f32(a, &a_hi, &a_lo);
    t_split_f32(b, &b_hi, &b_lo);
    *p = product;
    *e = ((a_hi * b_hi - product) + a_hi * b_lo + a_lo * b_hi) + a_lo * b_lo;
}

/* `sort_desc`: three terms ordered by descending magnitude. */
__aicore__ inline void t_sort_desc(float *x, float *y, float *z) {
    if (t_magnitude(*x) < t_magnitude(*y)) {
        const float swap = *x;
        *x = *y;
        *y = swap;
    }
    if (t_magnitude(*y) < t_magnitude(*z)) {
        const float swap = *y;
        *y = *z;
        *z = swap;
    }
    if (t_magnitude(*x) < t_magnitude(*y)) {
        const float swap = *x;
        *x = *y;
        *y = swap;
    }
}

/* `renorm3`: folds three arbitrary terms into a normalised triple, exactly. */
__aicore__ inline tf64 t_renorm3(float x, float y, float z) {
    t_sort_desc(&x, &y, &z);
    float hi = 0.0f;
    float e = 0.0f;
    float mid = 0.0f;
    float lo = 0.0f;
    float m = 0.0f;
    float l = 0.0f;
    t_fast_two_sum(x, y, &hi, &e);
    t_two_sum(e, z, &m, &l);
    t_two_sum(hi, m, &hi, &e);
    t_two_sum(e, l, &mid, &lo);
    return t_make(hi, mid, lo);
}

/* `clamp_to_band`: a finite input never produces a NaN or an infinity, and an
 * overflowing result answers `+/-T_LIMB_MAX` with the sign it overflowed with. */
__aicore__ inline tf64 t_clamp_to_band(tf64 l) {
    if (t_is_finite(l.hi) && t_is_finite(l.mid) && t_is_finite(l.lo)) {
        return l;
    }
    float sign = 1.0f;
    if (!t_is_nan(l.hi)) {
        sign = l.hi;
    } else if (!t_is_nan(l.mid)) {
        sign = l.mid;
    } else if (!t_is_nan(l.lo)) {
        sign = l.lo;
    }
    return t_make(t_copy_sign(T_LIMB_MAX, sign), 0.0f, 0.0f);
}

/* `rescale`: multiply every limb by a power of two, exactly while in range. */
__aicore__ inline tf64 t_rescale(tf64 l, int32_t k) {
    if (k == 0) {
        return l;
    }
    if (k > 127) {
        return t_rescale(t_rescale(l, 127), k - 127);
    }
    if (k < -126) {
        return t_rescale(t_rescale(l, -126), k + 126);
    }
    const float factor = t_pow2(k);
    return t_make(l.hi * factor, l.mid * factor, l.lo * factor);
}

/* ── Arithmetic ──────────────────────────────────────────────────────────── */

/* `mps_emu64::add`: six `two_sum`s over the leading limbs and the tail. */
__aicore__ inline tf64 tadd(tf64 a, tf64 b) {
    float s = 0.0f;
    float e = 0.0f;
    float m = 0.0f;
    float f = 0.0f;
    float g = 0.0f;
    float l = 0.0f;
    float carry = 0.0f;
    t_two_sum(a.hi, b.hi, &s, &e);
    t_two_sum(a.mid, b.mid, &m, &f);
    t_two_sum(m, e, &m, &g);
    t_two_sum(a.lo, b.lo, &l, &carry);
    t_two_sum(l, f, &l, &carry);
    t_two_sum(l, g, &l, &carry);
    return t_clamp_to_band(t_renorm3(s, m, l));
}

/* `mps_emu64::neg`: exact, only the sign bits change. */
__aicore__ inline tf64 tneg(tf64 a) {
    return t_make(-a.hi, -a.mid, -a.lo);
}

/* `mps_emu64::sub`: `add(a, neg(b))`. */
__aicore__ inline tf64 tsub(tf64 a, tf64 b) {
    return tadd(a, tneg(b));
}

/* `mps_emu64::abs`: exact, the whole triple is negated when the leading limb is
 * negative.
 *
 * Clearing every limb's sign bit would not be the absolute value: the limbs of a
 * normalised triple may differ in sign (a `hi` rounded one way can leave a `lo`
 * of the opposite sign), and flipping each of them separately changes the sum
 * instead of the sign of the value. */
__aicore__ inline tf64 tabs(tf64 a) {
    if (t_is_negative(t_leading_limb(a))) {
        return tneg(a);
    }
    return a;
}

/* `product`: the six exact products with i + j < 3, folded into three groups. */
__aicore__ inline tf64 t_product(tf64 a, tf64 b) {
    float p0 = 0.0f;
    float q0 = 0.0f;
    float p1 = 0.0f;
    float q1 = 0.0f;
    float p2 = 0.0f;
    float q2 = 0.0f;
    float p3 = 0.0f;
    float p4 = 0.0f;
    float p5 = 0.0f;
    float discarded = 0.0f;
    t_two_prod(a.hi, b.hi, &p0, &q0);
    t_two_prod(a.hi, b.mid, &p1, &q1);
    t_two_prod(a.mid, b.hi, &p2, &q2);
    t_two_prod(a.hi, b.lo, &p3, &discarded);
    t_two_prod(a.mid, b.mid, &p4, &discarded);
    t_two_prod(a.lo, b.hi, &p5, &discarded);
    /* Middle group: the residual of the leading product and the two products
     * one limb down. */
    float t0 = 0.0f;
    float u0 = 0.0f;
    float m = 0.0f;
    float u1 = 0.0f;
    t_two_sum(p1, p2, &t0, &u0);
    t_two_sum(t0, q0, &m, &u1);
    /* Low group: the residuals of the middle products, the products two limbs
     * down, and the carries out of the middle group. */
    float t1 = 0.0f;
    float t2 = 0.0f;
    float t3 = 0.0f;
    float t4 = 0.0f;
    float t5 = 0.0f;
    float l = 0.0f;
    t_two_sum(q1, q2, &t1, &discarded);
    t_two_sum(p3, p4, &t2, &discarded);
    t_two_sum(p5, u0, &t3, &discarded);
    t_two_sum(t1, t2, &t4, &discarded);
    t_two_sum(t3, t4, &t5, &discarded);
    t_two_sum(t5, u1, &l, &discarded);
    return t_renorm3(p0, m, l);
}

/* `mps_emu64::mul`: the operands are scaled by a power of two first so that no
 * `two_prod` intermediate overflows and no residual falls below the normal
 * range; the product is scaled back afterwards, which is where a result outside
 * the limb band clamps. */
__aicore__ inline tf64 tmul(tf64 a, tf64 b) {
    if (t_all_zero(a) || t_all_zero(b)) {
        return t_zero();
    }
    const int32_t ea = t_exponent(t_leading_limb(a));
    const int32_t eb = t_exponent(t_leading_limb(b));
    const int32_t ep = ea + eb;
    if (ep > 124) {
        const bool same_sign = t_is_negative(t_leading_limb(a)) == t_is_negative(t_leading_limb(b));
        return t_make(t_copy_sign(T_LIMB_MAX, same_sign ? 1.0f : -1.0f), 0.0f, 0.0f);
    }
    /* Keep the scaled product's exponent inside [-46, 116]. */
    const int32_t larger = ea > eb ? ea : eb;
    int32_t headroom = 100 - larger;
    if (headroom < 0) {
        headroom = 0;
    }
    int32_t shift = 0;
    if (ep > 116) {
        shift = (ep - 116 + 1) / 2;
    } else if (ep < -46) {
        const int32_t wanted = (-46 - ep + 1) / 2;
        shift = -(wanted < headroom ? wanted : headroom);
    }
    if (shift < -100) {
        shift = -100;
    }
    if (shift > 100) {
        shift = 100;
    }
    const tf64 scaled = t_product(t_rescale(a, -shift), t_rescale(b, -shift));
    return t_clamp_to_band(t_rescale(scaled, 2 * shift));
}

/* `mps_emu64::div`: one f32 seed and three correction steps, so the error goes
 * 2^-24 -> 2^-48 -> 2^-72. A division by zero clamps, as an overflow does. */
__aicore__ inline tf64 tdiv(tf64 a, tf64 b) {
    const float divisor = t_leading_limb(b);
    if (t_is_zero(divisor)) {
        if (t_all_zero(a)) {
            return t_zero();
        }
        const bool same_sign = t_is_negative(t_leading_limb(a)) == t_is_negative(divisor);
        return t_make(t_copy_sign(T_LIMB_MAX, same_sign ? 1.0f : -1.0f), 0.0f, 0.0f);
    }
    if (t_all_zero(a)) {
        return t_zero();
    }
    const float seed = t_leading_limb(a) / divisor;
    if (!t_is_finite(seed)) {
        return t_clamp_to_band(t_make(seed, 0.0f, 0.0f));
    }
    tf64 q = t_make(seed, 0.0f, 0.0f);
    for (int32_t step = 0; step < 3; step += 1) {
        const tf64 residual = tsub(a, tmul(b, q));
        if (t_all_zero(residual)) {
            break;
        }
        q = tadd(q, t_make(t_leading_limb(residual) / divisor, 0.0f, 0.0f));
    }
    return t_clamp_to_band(q);
}

/* `sqrt_seed`: the classic bit hack, good to about 3.5% for a normal value. */
__aicore__ inline float t_sqrt_seed(float x) {
    return t_from_bits((t_bits(x) >> 1) + 0x1fbd1df5u);
}

/* `halve`: l / 2, exact for every limb that does not underflow. */
__aicore__ inline tf64 t_halve(tf64 l) {
    return t_make(l.hi * 0.5f, l.mid * 0.5f, l.lo * 0.5f);
}

/* `mps_emu64::sqrt`: Newton steps on the limbs themselves, no `sqrtf`. A
 * negative value answers NaN, because there is no real root to clamp to. */
__aicore__ inline tf64 tsqrt(tf64 a) {
    if (t_all_zero(a)) {
        return t_zero();
    }
    const float lead = t_leading_limb(a);
    if (t_is_negative(lead)) {
        return t_make(t_from_bits(T_LIMB_NAN_BITS), 0.0f, 0.0f);
    }
    tf64 y = t_from_float(t_sqrt_seed(lead));
    for (int32_t step = 0; step < T_LIMB_SQRT_STEPS; step += 1) {
        y = t_halve(tadd(y, tdiv(a, y)));
    }
    return y;
}

/* `compare`: lexicographic, -1 below, 0 equal, 1 above. The limbs of a
 * normalised value do not overlap, so the first limb that differs decides. */
__aicore__ inline int32_t t_compare(tf64 a, tf64 b) {
    if (a.hi < b.hi) {
        return -1;
    }
    if (a.hi > b.hi) {
        return 1;
    }
    if (a.mid < b.mid) {
        return -1;
    }
    if (a.mid > b.mid) {
        return 1;
    }
    if (a.lo < b.lo) {
        return -1;
    }
    if (a.lo > b.lo) {
        return 1;
    }
    return 0;
}

__aicore__ inline bool tlt(tf64 a, tf64 b) {
    return t_compare(a, b) < 0;
}

__aicore__ inline bool tle(tf64 a, tf64 b) {
    return t_compare(a, b) <= 0;
}

__aicore__ inline bool tgt(tf64 a, tf64 b) {
    return t_compare(a, b) > 0;
}

__aicore__ inline bool tge(tf64 a, tf64 b) {
    return t_compare(a, b) >= 0;
}

/* `mps_emu64::min`: `-0.0` wins the signed-zero tie. */
__aicore__ inline tf64 tmin(tf64 a, tf64 b) {
    if (tlt(a, b)) {
        return a;
    }
    if (tlt(b, a)) {
        return b;
    }
    return t_is_negative(a.hi) ? a : b;
}

/* `mps_emu64::max`: `+0.0` wins the signed-zero tie. */
__aicore__ inline tf64 tmax(tf64 a, tf64 b) {
    if (tgt(a, b)) {
        return a;
    }
    if (tgt(b, a)) {
        return b;
    }
    return t_is_negative(a.hi) ? b : a;
}

#endif /* MPS_CANN_TF64_H */
