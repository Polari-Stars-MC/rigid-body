//! `f64` emulated by three `f32` limbs: split, combine and error-free arithmetic.
//!
//! # Why this crate exists
//!
//! The shipped device path (`mps-vulkan`) computes in `f64`, the width the host
//! uses, so nothing is rounded on the way in or out. The Ascend AI Core has no
//! `f64`: its vector units are `f32` only, so the `mps-cann` backend has to carry
//! a double on three `f32` limbs (about 72 significant bits). That arithmetic is
//! written twice:
//!
//! * as the C kernels under `crates/mps-cann/kernels/`, which run on the NPU, and
//! * here, as the reference implementation the mirror tests compare against `f64`
//!   itself (`mps-test/src/gpu/emu64.rs`).
//!
//! The two are the same algorithm, operation for operation, so a kernel can be
//! transliterated from this file line by line: only `+`, `-`, `*`, `/`,
//! comparisons and bit manipulations appear below, never a `f64` operation, a
//! libm call, allocation or `unsafe`.
//!
//! # Representation
//!
//! A [`Limbs`] value is `hi + mid + lo`, most significant first, with the three
//! limbs *non-overlapping*: `|mid| <= ulp(hi) / 2` and `|lo| <= ulp(mid) / 2`.
//! Each limb therefore carries 24 bits, so a value holds ~72 bits of mantissa.
//! Because `hi` and `mid` are `f32` values, `hi + mid` is exact in `f64`, and
//! [`combine`] rounds exactly once - that is why the split below is reversible
//! wherever the limbs can hold the value at all.
//!
//! The limbs are `f32`, so the emulated exponent range is `f32`'s: the smallest
//! non-zero value is `2^-149` and the largest is `f32::MAX`. Three `f32` limbs
//! cannot represent `1e-300` or `1e300`; see [`split`] for what happens there.
//! Inside the band the split is *exact*, and the arithmetic is accurate to well
//! under one part in `2^60`.
//!
//! # Error-free transforms and renormalisation
//!
//! Every operation is built from the classic exact transforms:
//!
//! * `two_sum` (Knuth): `a + b = s + e` exactly, for any operands;
//! * `fast_two_sum` (Dekker): the same in three additions when `|a| >= |b|`;
//! * `two_prod` (Dekker, on the `2^12 + 1` Veltkamp split): `a * b = p + e`
//!   exactly, with no fused multiply-add.
//!
//! [`renorm3`] then folds three arbitrary terms back into a normalised triple,
//! exactly, so a result of one operation is a legal input to the next. Without
//! that step the residual terms of the next operation would be larger than
//! assumed and the error would grow with the operation count.
//!
//! # What is not modelled
//!
//! * NaN and infinity have no special semantics here. What *is* guaranteed is
//!   that a finite input never produces a NaN or an infinity: a result outside
//!   the limb band is clamped to `+/-f32::MAX` instead, and a division by zero
//!   answers the same clamp (there is no IEEE infinity to hand back).
//! * `sqrt` of a negative value answers `NaN`; there is no real root to clamp to.
//! * `combine(split(x)) == x` holds for the limb band, not for the whole `f64`
//!   range: below `2^-149` the split flushes to zero, between `2^-149` and `2^-97`
//!   the last bits are rounded away, and above `f32::MAX` it clamps. See
//!   [`split`] for the four zones and the mirror test for the evidence.

#![no_std]
#![forbid(unsafe_code)]

/// One emulated value: the three `f32` limbs, most significant first.
pub type Limbs = [f32; 3];

/// The additive identity: every limb is zero.
pub const ZERO: Limbs = [0.0, 0.0, 0.0];

/// The multiplicative identity: `1` in the leading limb, nothing below it.
pub const ONE: Limbs = [1.0, 0.0, 0.0];

// ── Bit-level helpers ────────────────────────────────────────────────────────
//
// `no_std` has no `f32::abs`, `f32::copysign`, `f32::is_sign_negative` is fine
// but the masks below are what a kernel would use anyway, and the kernels are
// the point of the file.

/// Mask of the sign bit of an `f32`.
const SIGN_MASK: u32 = 0x8000_0000;
/// Mask of everything but the sign bit of an `f32`.
const MAGNITUDE_MASK: u32 = 0x7fff_ffff;

/// `|x|`, without `std`'s `abs`.
fn magnitude(x: f32) -> f32 {
    f32::from_bits(x.to_bits() & MAGNITUDE_MASK)
}

/// Whether the sign bit of `x` is set (true for `-0.0` and negative NaNs too).
fn is_negative(x: f32) -> bool {
    x.to_bits() & SIGN_MASK != 0
}

/// `m` with the sign bit of `sign_source`.
fn copy_sign(m: f32, sign_source: f32) -> f32 {
    f32::from_bits((m.to_bits() & MAGNITUDE_MASK) | (sign_source.to_bits() & SIGN_MASK))
}

/// Whether `x` is either zero (both signed zeros count).
fn is_zero(x: f32) -> bool {
    x == 0.0
}

/// Whether every limb is zero.
fn all_zero(l: Limbs) -> bool {
    l.iter().all(|limb| is_zero(*limb))
}

/// The first non-zero limb, most significant first, or `0.0` when there is none.
///
/// A normalised triple keeps its value in its leading limb, so this is the limb
/// a kernel reads to learn the value's scale and sign. For an all-zero triple the
/// leading limb is returned as it stands, so the sign of a `-0.0` divisor or
/// dividend survives (`1 / -0` must answer `-f32::MAX`, not `+f32::MAX`).
fn leading_limb(l: Limbs) -> f32 {
    for limb in l {
        if !is_zero(limb) {
            return limb;
        }
    }
    l[0]
}

/// The unbiased binary exponent of `x`; subnormals read as `-127`.
fn exponent(x: f32) -> i32 {
    ((x.to_bits() >> 23) & 0xff) as i32 - 127
}

/// `2^k` as an `f32`; `k` is clamped to the range a single normal limb covers.
fn pow2(k: i32) -> f32 {
    f32::from_bits(((k.clamp(-126, 127) + 127) as u32) << 23)
}

/// Multiply every limb by a power of two, exactly when the result stays in range.
fn rescale(l: Limbs, k: i32) -> Limbs {
    if k == 0 {
        return l;
    }
    // A single `pow2` factor only covers two binades' worth of scaling, so a
    // larger shift is applied in steps; each step is exact while it does not
    // overflow, which is the only case the caller can be rescued from anyway.
    if k > 127 {
        return rescale(rescale(l, 127), k - 127);
    }
    if k < -126 {
        return rescale(rescale(l, -126), k + 126);
    }
    let factor = pow2(k);
    [l[0] * factor, l[1] * factor, l[2] * factor]
}

/// Clamp a result that left the representable range back onto the limb band.
///
/// This is the crate's one concession to IEEE: a finite input never produces a
/// NaN or an infinity, so an overflowing sum, product or quotient answers
/// `+/-f32::MAX` with the sign the overflow had. A NaN that was already in the
/// input stays a NaN - the contract does not cover non-finite inputs.
fn clamp_to_band(l: Limbs) -> Limbs {
    if l.iter().all(|limb| limb.is_finite()) {
        return l;
    }
    let sign = l.iter().find(|limb| !limb.is_nan()).copied().unwrap_or(1.0);
    [copy_sign(f32::MAX, sign), 0.0, 0.0]
}

// ── Exact transforms ─────────────────────────────────────────────────────────

/// Knuth's `TwoSum`: returns `(s, e)` with `s + e == a + b` exactly.
fn two_sum(a: f32, b: f32) -> (f32, f32) {
    let s = a + b;
    let b_virtual = s - a;
    let a_virtual = s - b_virtual;
    let b_roundoff = b - b_virtual;
    let a_roundoff = a - a_virtual;
    (s, a_roundoff + b_roundoff)
}

/// Dekker's `FastTwoSum`: returns `(s, e)` with `s + e == a + b` exactly,
/// provided `|a| >= |b|` (or `b` is zero).
fn fast_two_sum(a: f32, b: f32) -> (f32, f32) {
    let s = a + b;
    let e = b - (s - a);
    (s, e)
}

/// The Veltkamp splitter, `2^12 + 1`: splits an `f32` into two halves of at most
/// 12 significant bits each.
const SPLITTER: f32 = 4097.0;

/// Veltkamp's split: `a == hi + lo` with each half at most 12 bits wide.
fn split_f32(a: f32) -> (f32, f32) {
    let c = SPLITTER * a;
    let hi = c - (c - a);
    (hi, a - hi)
}

/// Dekker's `TwoProduct`: returns `(p, e)` with `p + e == a * b` exactly.
///
/// No fused multiply-add is used, so the kernel translation is one-for-one. The
/// caller keeps the operands inside a window where no intermediate overflows and
/// no subnormal loses a bit; [`mul`] is what establishes that window.
fn two_prod(a: f32, b: f32) -> (f32, f32) {
    let p = a * b;
    let (a_hi, a_lo) = split_f32(a);
    let (b_hi, b_lo) = split_f32(b);
    let e = ((a_hi * b_hi - p) + a_hi * b_lo + a_lo * b_hi) + a_lo * b_lo;
    (p, e)
}

/// Order three terms by descending magnitude.
fn sort_desc(x: f32, y: f32, z: f32) -> (f32, f32, f32) {
    let (mut a, mut b, mut c) = (x, y, z);
    if magnitude(a) < magnitude(b) {
        core::mem::swap(&mut a, &mut b);
    }
    if magnitude(b) < magnitude(c) {
        core::mem::swap(&mut b, &mut c);
    }
    if magnitude(a) < magnitude(b) {
        core::mem::swap(&mut a, &mut b);
    }
    (a, b, c)
}

/// Fold three arbitrary `f32` terms into a normalised triple, exactly.
///
/// The four transforms below are all exact, so the triple sums to `x + y + z`
/// with no rounding at all; what the sort buys is the *shape* a later operation
/// relies on: the largest term leads, each following limb sits below half an ulp
/// of the one above it. A kernel needs the same two properties.
fn renorm3(x: f32, y: f32, z: f32) -> Limbs {
    let (x, y, z) = sort_desc(x, y, z);
    let (hi, e) = fast_two_sum(x, y);
    let (m, l) = two_sum(e, z);
    let (hi, e) = two_sum(hi, m);
    let (mid, lo) = two_sum(e, l);
    [hi, mid, lo]
}

// ── Split and combine ────────────────────────────────────────────────────────

/// Exact split: `combine(split(x)) == x` for every finite `f64` in the limb band.
///
/// The three steps take the 24 most significant bits, the next 24 and the
/// remainder, so each of the three `f32` casts is exact by construction:
/// `hi = round24(x)`, `rest = x - hi` is an exact `f64` subtraction, and the
/// residual after `mid` has at most five significant bits, which `f32` holds even
/// as a subnormal.
///
/// # The band
///
/// Three `f32` limbs span `2^-149 .. f32::MAX`, so no representation of this
/// shape can hold an `f64` past either end. The round trip is exact in the band
/// and degrades in the two documented ways outside it:
///
/// * `2^-97 <= |x| < 2^127` (roughly `6.3e-30 .. 1.7e38`): exact, bit for bit. At
///   the bottom of the band the last limb is still a subnormal `f32` with enough
///   precision left to hold the five residual bits.
/// * `2^-149 <= |x| < 2^-97`: held, but not exactly - the `f64` mantissa has bits
///   below `2^-149`, so the last limb rounds. The loss is at most one `2^-149`
///   step, which is a relative `2^-52` at the top of the zone.
/// * `|x| < 2^-149`: below even the smallest subnormal, so `combine(split(x))` is
///   zero (signed zero: the sign survives in the limbs, and `-0.0 + 0.0` is `+0.0`
///   in `combine`).
/// * `|x| >= f32::MAX`: the leading cast would answer an infinity, which would make
///   `combine` a NaN, so the result is clamped to `+/-f32::MAX` with the sign of
///   `x`. `combine` then answers a finite, same-signed value far from `x` - the
///   closest this representation can come.
///
/// A NaN input answers a NaN leading limb. Nothing else does.
pub fn split(x: f64) -> Limbs {
    if x.is_nan() {
        return [x as f32, 0.0, 0.0];
    }
    let hi = x as f32;
    if !hi.is_finite() {
        // `|x|` is past the largest `f32`: clamp instead of letting the leading
        // limb become an infinity and the residual after it a NaN.
        return [copy_sign(f32::MAX, x as f32), 0.0, 0.0];
    }
    let rest = x - hi as f64;
    let mid = rest as f32;
    let lo = (rest - mid as f64) as f32;
    [hi, mid, lo]
}

/// The value back as `f64`, summing `hi`, `mid` and `lo` in that order.
///
/// `hi + mid` is exact (`f32` plus `f32` needs at most 48 bits), so the single
/// rounding happens on the `lo` term - and when the triple is the exact expansion
/// of a `f64`, that rounding returns the `f64` itself.
pub fn combine(l: Limbs) -> f64 {
    l[0] as f64 + l[1] as f64 + l[2] as f64
}

/// A one-limb value: the `f32` lives in the leading limb, the tail is zero.
pub fn from_f32(x: f32) -> Limbs {
    [x, 0.0, 0.0]
}

/// The value rounded to the nearest `f32`.
pub fn to_f32(l: Limbs) -> f32 {
    combine(l) as f32
}

// ── Arithmetic ───────────────────────────────────────────────────────────────

/// `a + b`.
///
/// Six `TwoSum`s - two over the leading limbs, one folding the carry into the
/// middle limb, and three over the tail - give the exact sum as `s + m + l` plus
/// three residual terms around `2^-72` of the result; [`renorm3`] folds
/// `s + m + l` back into shape. A cancellation in the leading limbs (`1 + -1`)
/// needs no special case: the residuals carry the value down to the limbs that did
/// not cancel.
pub fn add(a: Limbs, b: Limbs) -> Limbs {
    let (s, e) = two_sum(a[0], b[0]);
    let (m, f) = two_sum(a[1], b[1]);
    let (m, g) = two_sum(m, e);
    let (l, _carry_hi) = two_sum(a[2], b[2]);
    let (l, _carry_mid) = two_sum(l, f);
    let (l, _carry_low) = two_sum(l, g);
    clamp_to_band(renorm3(s, m, l))
}

/// `a - b`, exact in the same sense as [`add`]: negation only flips sign bits.
pub fn sub(a: Limbs, b: Limbs) -> Limbs {
    add(a, neg(b))
}

/// `a * b`.
///
/// The six products with `i + j < 3` are computed with `TwoProduct` and summed in
/// three groups; every product with `i + j >= 3` and every second-order residual
/// sits around `2^-72` of the result and is dropped. The operands are scaled by a
/// power of two first so that no `TwoProduct` intermediate overflows and no
/// residual falls into the subnormal range, then the product is scaled back -
/// which is where a result outside the limb band clamps.
pub fn mul(a: Limbs, b: Limbs) -> Limbs {
    if all_zero(a) || all_zero(b) {
        return ZERO;
    }
    let ea = exponent(leading_limb(a));
    let eb = exponent(leading_limb(b));
    let ep = ea + eb;
    if ep > 124 {
        // The product's leading exponent is past anything three `f32` limbs can
        // hold: clamp instead of letting `TwoProduct` overflow to a NaN.
        return [
            copy_sign(
                f32::MAX,
                if is_negative(leading_limb(a)) == is_negative(leading_limb(b)) {
                    1.0
                } else {
                    -1.0
                },
            ),
            0.0,
            0.0,
        ];
    }
    // Keep the scaled product's exponent inside `[-46, 116]`: the largest
    // intermediate then stays clear of `f32::MAX` and the smallest residual
    // (`ep - 72`) stays normal. Scaling up is bounded by the headroom of the
    // larger operand.
    let headroom = (100 - ea.max(eb)).max(0);
    let shift = if ep > 116 {
        (ep - 116 + 1) / 2
    } else if ep < -46 {
        -((-46 - ep + 1) / 2).min(headroom)
    } else {
        0
    };
    let shift = shift.clamp(-100, 100);
    let scaled = product(rescale(a, -shift), rescale(b, -shift));
    clamp_to_band(rescale(scaled, 2 * shift))
}

/// The unscaled core of [`mul`]: six exact products, folded into three groups.
fn product(a: Limbs, b: Limbs) -> Limbs {
    let (p0, q0) = two_prod(a[0], b[0]);
    let (p1, q1) = two_prod(a[0], b[1]);
    let (p2, q2) = two_prod(a[1], b[0]);
    let (p3, _q3) = two_prod(a[0], b[2]);
    let (p4, _q4) = two_prod(a[1], b[1]);
    let (p5, _q5) = two_prod(a[2], b[0]);
    // Middle group: the residuals of the leading product and the two products one
    // limb down. Everything below is at `ep - 48`.
    let (t0, u0) = two_sum(p1, p2);
    let (m, u1) = two_sum(t0, q0);
    // Low group: the residuals of the middle products, the products two limbs
    // down, and the carries out of the middle group.
    let (t1, _v0) = two_sum(q1, q2);
    let (t2, _v1) = two_sum(p3, p4);
    let (t3, _v2) = two_sum(p5, u0);
    let (t4, _v3) = two_sum(t1, t2);
    let (t5, _v4) = two_sum(t3, t4);
    let (l, _v5) = two_sum(t5, u1);
    renorm3(p0, m, l)
}

/// `a / b`.
///
/// One `f32` division seeds a 24-bit quotient; each of the three correction steps
/// computes the residual `a - b * q` in full limb precision and adds the leading
/// limb of its quotient, so the error goes `2^-24 -> 2^-48 -> 2^-72`. A division
/// by zero has no infinity to answer with, so it clamps like an overflow does.
pub fn div(a: Limbs, b: Limbs) -> Limbs {
    let divisor = leading_limb(b);
    if is_zero(divisor) {
        if all_zero(a) {
            return ZERO;
        }
        let sign = if is_negative(leading_limb(a)) == is_negative(divisor) {
            1.0
        } else {
            -1.0
        };
        return [copy_sign(f32::MAX, sign), 0.0, 0.0];
    }
    if all_zero(a) {
        return ZERO;
    }
    let seed = leading_limb(a) / divisor;
    if !seed.is_finite() {
        return clamp_to_band([seed, 0.0, 0.0]);
    }
    let mut q = [seed, 0.0, 0.0];
    for _ in 0..3 {
        let residual = sub(a, mul(b, q));
        if all_zero(residual) {
            break;
        }
        q = add(q, [leading_limb(residual) / divisor, 0.0, 0.0]);
    }
    clamp_to_band(q)
}

/// Newton steps taken by [`sqrt`].
///
/// The seed is good to about five bits and the iteration squares the error, so
/// five steps reach `2^-80`; the last three ride out the arithmetic floor and the
/// slow start for values far from one.
const SQRT_STEPS: usize = 8;

/// `sqrt(a)`, by Newton iteration on the limbs themselves.
///
/// `y = (y + a / y) / 2` needs nothing but this crate's own [`div`], [`add`] and a
/// halving that is exact (a power-of-two scale), so there is no `f32::sqrt` and no
/// libm. The square root of a negative value is `NaN`.
///
/// The bit-hack seed is good to about 3.5% for a *normal* leading limb, which is
/// every value the split band holds; a subnormal input (below `2^-126`, already
/// outside the exact band) seeds about `2^10` too large and eight steps only
/// halve that error, so its root is approximate. The mirror pins the band and the
/// `[1e-6, 1e6]` sweep the task asked for.
pub fn sqrt(a: Limbs) -> Limbs {
    if all_zero(a) {
        return ZERO;
    }
    let lead = leading_limb(a);
    if is_negative(lead) {
        return [f32::NAN, 0.0, 0.0];
    }
    let mut y = from_f32(sqrt_seed(lead));
    for _ in 0..SQRT_STEPS {
        y = halve(add(y, div(a, y)));
    }
    y
}

/// A first guess for `sqrt(x)`, good to about 3.5% for a normal `x`.
///
/// Halving the exponent field is the square root of the exponent; the additive
/// constant nudges the mantissa back, which is the classic "bit hack" seed and
/// needs no table and no `sqrt`.
fn sqrt_seed(x: f32) -> f32 {
    f32::from_bits((x.to_bits() >> 1) + 0x1fbd_1df5)
}

/// `l / 2`, exact for every limb that does not underflow.
fn halve(l: Limbs) -> Limbs {
    [l[0] * 0.5, l[1] * 0.5, l[2] * 0.5]
}

/// `-a`, exact: only the three sign bits change.
pub fn neg(a: Limbs) -> Limbs {
    [-a[0], -a[1], -a[2]]
}

/// `|a|`, exact: the whole triple is negated when the leading limb is negative.
///
/// Clearing every limb's sign bit would *not* be the absolute value: the limbs of
/// a normalised triple may differ in sign (`hi` rounded one way can leave a `lo`
/// of the opposite sign), and flipping each of them separately changes the sum
/// instead of the sign of the value.
pub fn abs(a: Limbs) -> Limbs {
    if is_negative(leading_limb(a)) {
        neg(a)
    } else {
        a
    }
}

/// The smaller of two values, `-0.0` winning the signed-zero tie.
pub fn min(a: Limbs, b: Limbs) -> Limbs {
    if lt(a, b) {
        return a;
    }
    if lt(b, a) {
        return b;
    }
    if is_negative(a[0]) { a } else { b }
}

/// The larger of two values, `+0.0` winning the signed-zero tie.
pub fn max(a: Limbs, b: Limbs) -> Limbs {
    if gt(a, b) {
        return a;
    }
    if gt(b, a) {
        return b;
    }
    if is_negative(a[0]) { b } else { a }
}

/// Lexicographic comparison, `-1` below, `0` equal, `1` above.
///
/// The limbs of a normalised value do not overlap and each is at least `2^24`
/// times the next, so the first limb that differs decides the sign of the
/// difference. (For two values whose middle limbs are within one ulp of each
/// other the lower limbs can decide instead; the comparison is then accurate to
/// the band, not to the bit.)
fn compare(a: Limbs, b: Limbs) -> i8 {
    for (x, y) in a.iter().zip(b.iter()) {
        if x < y {
            return -1;
        }
        if x > y {
            return 1;
        }
    }
    0
}

/// Whether `a < b`.
pub fn lt(a: Limbs, b: Limbs) -> bool {
    compare(a, b) < 0
}

/// Whether `a <= b`.
pub fn le(a: Limbs, b: Limbs) -> bool {
    compare(a, b) <= 0
}

/// Whether `a > b`.
pub fn gt(a: Limbs, b: Limbs) -> bool {
    compare(a, b) > 0
}

/// Whether `a >= b`.
pub fn ge(a: Limbs, b: Limbs) -> bool {
    compare(a, b) >= 0
}
