//! Common math utilities shared across rapier modules.
//!
//! These functions replace the per-module copies of `finite`, `finite_positive`,
//! `finite_non_negative`, `write_out`, `vec3_*`, and `clamp` that were
//! previously duplicated in many files.
//!
//! ## Kahan compensated summation
//!
//! The [`KahanSum`] and [`KahanVec3`] accumulators use Kahan's algorithm to
//! avoid precision loss when summing many values (e.g. aerodynamic forces,
//! soft-body constraint corrections, SPH density estimates).  Use them
//! wherever a plain `x += y` loop accumulates hundreds or more terms whose
//! magnitudes may differ substantially.
//!
//! ## Double-double
//!
//! [`Dd`] and [`DdVec3`] carry ~106 significant bits as a pair of `f64`, and
//! compensate **products** as well as sums. Kahan fixes accumulation; this
//! fixes product chains (`|v|²`, dot products, inertia tensors, energy). Both
//! are `Copy + Send + Sync` plain values with no allocation, so they can sit in
//! the hot path. Neither can recover precision already lost when a value was
//! **stored** as `f64` — for that use a floating origin.
//! See `devlog/CHANGE_LOG.md`.

#![allow(dead_code)]

use crate::ffi::{Bool, Vec3};

// ---------------------------------------------------------------------------
// 3D vector type (Vector3f64)
// ---------------------------------------------------------------------------

/// 3D vector with f64 components - lightweight replacement for nalgebra::Vector3<f64>
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vector3f64 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vector3f64 {
    /// Create a new vector from components
    #[inline]
    pub fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    /// Zero vector
    #[inline]
    pub fn zeros() -> Self {
        Self::new(0.0, 0.0, 0.0)
    }

    /// Unit vector along X axis
    #[inline]
    pub fn x() -> Self {
        Self::new(1.0, 0.0, 0.0)
    }

    /// Unit vector along Y axis
    #[inline]
    pub fn y() -> Self {
        Self::new(0.0, 1.0, 0.0)
    }

    /// Unit vector along Z axis
    #[inline]
    pub fn z() -> Self {
        Self::new(0.0, 0.0, 1.0)
    }

    /// Dot product
    #[inline]
    pub fn dot(&self, other: Self) -> f64 {
        self.x * other.x + self.y * other.y + self.z * other.z
    }

    /// Cross product
    #[inline]
    pub fn cross(&self, other: Self) -> Self {
        Self::new(
            self.y * other.z - self.z * other.y,
            self.z * other.x - self.x * other.z,
            self.x * other.y - self.y * other.x,
        )
    }

    /// Squared length
    #[inline]
    pub fn length_squared(&self) -> f64 {
        self.dot(*self)
    }

    /// Length
    #[inline]
    pub fn length(&self) -> f64 {
        self.length_squared().sqrt()
    }

    /// Try to normalize, returning None if the vector is zero.
    ///
    /// The zero test is **relative**: a vector counts as zero only when no
    /// component carries signal above the f64 rounding floor of the largest
    /// component. An absolute test (`len > f64::EPSILON`) silently zeroes
    /// every legal small vector — a 1e-300 m offset is a legitimate distance
    /// in the 2^80 m universe frame, not a zero. Non-finite components are
    /// rejected here instead of returning NaN.
    #[inline]
    pub fn try_normalize(&self) -> Option<Self> {
        // Explicit finiteness check first: `f64::max` propagates the non-NaN
        // operand, so a NaN component would otherwise be swallowed by the
        // magnitude search below.
        if !self.x.is_finite() || !self.y.is_finite() || !self.z.is_finite() {
            return None;
        }
        let scale = self.x.abs().max(self.y.abs()).max(self.z.abs());
        if scale == 0.0 {
            return None;
        }
        // Divide by the largest component first: the scaled length is in
        // [1, sqrt(3)], so neither the squaring nor the division can
        // underflow or overflow at any input magnitude.
        let scaled = Self::new(self.x / scale, self.y / scale, self.z / scale);
        let len = scaled.length();
        Some(Self::new(scaled.x / len, scaled.y / len, scaled.z / len))
    }

    /// Add two vectors
    #[inline]
    pub fn add(&self, other: Self) -> Self {
        Self::new(self.x + other.x, self.y + other.y, self.z + other.z)
    }

    /// Subtract two vectors
    #[inline]
    pub fn sub(&self, other: Self) -> Self {
        Self::new(self.x - other.x, self.y - other.y, self.z - other.z)
    }

    /// Scale by scalar
    #[inline]
    pub fn scale(&self, s: f64) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }
}

/// Length that scales by the largest component first, so it stays finite for
/// every finite input: neither `|v|^2` overflowing (components ~1e300) nor
/// underflowing (components ~1e-300) can fake a degenerate vector. An exact
/// zero, an infinity, or a NaN propagate as themselves.
fn robust_length(v: Vector3f64) -> f64 {
    let m = v.x.abs().max(v.y.abs()).max(v.z.abs());
    if m == 0.0 || !m.is_finite() {
        return m;
    }
    let scaled = Vector3f64::new(v.x / m, v.y / m, v.z / m);
    m * scaled.length() // scaled.length() is in [1, sqrt(3)]
}

impl std::ops::Add for Vector3f64 {
    type Output = Self;

    #[inline]
    fn add(self, other: Self) -> Self {
        Self::new(self.x + other.x, self.y + other.y, self.z + other.z)
    }
}

impl std::ops::AddAssign for Vector3f64 {
    #[inline]
    fn add_assign(&mut self, other: Self) {
        *self = Self::new(self.x + other.x, self.y + other.y, self.z + other.z);
    }
}

impl std::ops::Sub for Vector3f64 {
    type Output = Self;

    #[inline]
    fn sub(self, other: Self) -> Self {
        Self::new(self.x - other.x, self.y - other.y, self.z - other.z)
    }
}

impl std::ops::SubAssign for Vector3f64 {
    #[inline]
    fn sub_assign(&mut self, other: Self) {
        *self = Self::new(self.x - other.x, self.y - other.y, self.z - other.z);
    }
}

impl std::ops::Neg for Vector3f64 {
    type Output = Self;

    #[inline]
    fn neg(self) -> Self {
        Self::new(-self.x, -self.y, -self.z)
    }
}

impl std::ops::Mul<f64> for Vector3f64 {
    type Output = Self;

    #[inline]
    fn mul(self, s: f64) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }
}

impl std::ops::MulAssign<f64> for Vector3f64 {
    #[inline]
    fn mul_assign(&mut self, s: f64) {
        *self = Self::new(self.x * s, self.y * s, self.z * s);
    }
}

impl std::ops::Mul<Vector3f64> for f64 {
    type Output = Vector3f64;

    #[inline]
    fn mul(self, v: Vector3f64) -> Vector3f64 {
        Vector3f64::new(self * v.x, self * v.y, self * v.z)
    }
}

impl std::ops::Div<f64> for Vector3f64 {
    type Output = Self;

    #[inline]
    fn div(self, s: f64) -> Self {
        Self::new(self.x / s, self.y / s, self.z / s)
    }
}

// ---------------------------------------------------------------------------
// 3x3 matrix type (Matrix3f64)
// ---------------------------------------------------------------------------

/// 3x3 matrix with f64 components - lightweight replacement for nalgebra::Matrix3<f64>
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Matrix3f64 {
    pub cols: [Vector3f64; 3],
}

impl Matrix3f64 {
    /// Create matrix from column vectors
    #[inline]
    pub fn from_cols(c0: Vector3f64, c1: Vector3f64, c2: Vector3f64) -> Self {
        Self { cols: [c0, c1, c2] }
    }

    /// Try to compute the inverse matrix via the closed-form adjugate method.
    /// Returns None if the matrix is singular.
    ///
    /// The singularity test is **relative**: it is decided on the determinant
    /// of the column-normalized matrix (the sine of the volume the three
    /// column directions span), which is scale-free. An absolute
    /// `det < f64::EPSILON` test rejects legal small matrices (columns
    /// ~1e-300) as singular and loses legal large ones (columns ~1e300) to a
    /// determinant that overflowed to infinity.
    pub fn try_inverse(&self) -> Option<Self> {
        let (c0, c1, c2) = (self.cols[0], self.cols[1], self.cols[2]);
        // The column magnitudes are the matrix's own scale. A zero column is
        // singular and a non-finite one cannot be inverted; both are rejected
        // here so the normalized determinant below is always finite.
        let lengths = [robust_length(c0), robust_length(c1), robust_length(c2)];
        if !lengths.iter().all(|l| l.is_finite() && *l > 0.0) {
            return None;
        }
        let (n0, n1, n2) = (lengths[0], lengths[1], lengths[2]);
        // Unit columns keep every product of the adjugate inside [-1, 1].
        let u0 = c0.scale(1.0 / n0);
        let u1 = c1.scale(1.0 / n1);
        let u2 = c2.scale(1.0 / n2);
        let det_unit = u0.dot(u1.cross(u2));
        // 1 for an orthogonal triple, 0 for a coplanar one: this is the
        // relative singularity criterion, independent of the matrix scale.
        if !det_unit.is_finite() || det_unit.abs() <= f64::EPSILON {
            return None; // Singular matrix
        }
        // A = U · diag(n0, n1, n2) with unit columns U, hence
        // A^-1 = diag(1/n) · U^-1, with U^-1 = adj(U) / det(U).
        let inv_det = 1.0 / det_unit;
        // The adjugate rows are the cross products of the other two columns:
        // row i of A^-1 is (c1×c2, c2×c0, c0×c1)[i] / det. With unit columns
        // U and A = U·diag(n), that is row i of U^-1 divided by n_i, so
        // column j of A^-1 takes component j from each of the three crosses
        // and scales it by 1/n_j.
        let k0 = u1.cross(u2);
        let k1 = u2.cross(u0);
        let k2 = u0.cross(u1);
        Some(Self::from_cols(
            Vector3f64::new(k0.x / n0, k1.x / n1, k2.x / n2) * inv_det,
            Vector3f64::new(k0.y / n0, k1.y / n1, k2.y / n2) * inv_det,
            Vector3f64::new(k0.z / n0, k1.z / n1, k2.z / n2) * inv_det,
        ))
    }

    /// Identity matrix
    #[inline]
    pub fn identity() -> Self {
        Self::from_cols(Vector3f64::x(), Vector3f64::y(), Vector3f64::z())
    }

    /// Matrix multiplication
    #[inline]
    pub fn mul(&self, other: &Self) -> Self {
        let c0 = other.cols[0];
        let c1 = other.cols[1];
        let c2 = other.cols[2];

        Self::from_cols(
            self.mul_vector(c0),
            self.mul_vector(c1),
            self.mul_vector(c2),
        )
    }

    /// Multiply matrix by vector
    #[inline]
    pub fn mul_vector(&self, v: Vector3f64) -> Vector3f64 {
        Vector3f64::new(
            self.cols[0].x * v.x + self.cols[1].x * v.y + self.cols[2].x * v.z,
            self.cols[0].y * v.x + self.cols[1].y * v.y + self.cols[2].y * v.z,
            self.cols[0].z * v.x + self.cols[1].z * v.y + self.cols[2].z * v.z,
        )
    }

    /// Convert to column-major array
    pub fn to_cols_array(&self) -> [f64; 9] {
        [
            self.cols[0].x,
            self.cols[0].y,
            self.cols[0].z,
            self.cols[1].x,
            self.cols[1].y,
            self.cols[1].z,
            self.cols[2].x,
            self.cols[2].y,
            self.cols[2].z,
        ]
    }
}

impl std::ops::Mul for Matrix3f64 {
    type Output = Self;

    #[inline]
    fn mul(self, other: Self) -> Self {
        Matrix3f64::mul(&self, &other)
    }
}

impl std::ops::Mul<Vector3f64> for Matrix3f64 {
    type Output = Vector3f64;

    #[inline]
    fn mul(self, v: Vector3f64) -> Vector3f64 {
        Matrix3f64::mul_vector(&self, v)
    }
}

// ---------------------------------------------------------------------------
// Epsilon constants (project-wide — prefer relative comparison)
// ---------------------------------------------------------------------------

/// General-purpose absolute epsilon for values in the [0.1, 1000] range.
pub const EPS_GENERAL: f64 = 1.0e-12;

/// Tight epsilon for derivative-like near-zero comparisons.
pub const EPS_TIGHT: f64 = 1.0e-14;

/// Loose epsilon for geometry / mesh tolerances.
pub const EPS_GEOMETRIC: f64 = 1.0e-9;

/// Tiny epsilon for distance-squared comparisons in velocity/momentum.
pub const EPS_DIST_SQ: f64 = 1.0e-18;

// ---------------------------------------------------------------------------
// Scalar validation
// ---------------------------------------------------------------------------

/// Returns true when `value` is finite.
#[inline]
pub fn finite(value: f64) -> bool {
    value.is_finite()
}

/// Returns true when `value` is finite and > 0.
#[inline]
pub fn finite_positive(value: f64) -> bool {
    value.is_finite() && value > 0.0
}

/// Returns true when `value` is finite and >= 0.
#[inline]
pub fn finite_non_negative(value: f64) -> bool {
    value.is_finite() && value >= 0.0
}

/// Returns true when every scalar in `values` is finite.
///
/// Dynamic-arity form of `finite_2` .. `finite_7` below: callers pass
/// `&[a, b, c, d, e]` (or a `&[f64; N]` array directly, which coerces to a
/// slice). Allocates nothing.
#[inline]
pub fn finite_many(values: &[f64]) -> bool {
    values.iter().all(|v| v.is_finite())
}

/// Generate the fixed-arity finite guards `finite_2` .. `finite_7`.
///
/// The numeric modules (`thermodynamics`, and every `scientists::*::formulas`
/// module) used to carry their own copies of `finite_3` / `finite_4` /
/// `finite_5` / `finite_6`; a copy that dropped one term silently accepted a
/// NaN argument, and no test could see the difference because every copy was
/// private. They are generated here once, keeping the call sites unchanged.
macro_rules! finite_arity {
    ($($name:ident : $($arg:ident),+ ;)+) => {
        $(
            /// Returns true when every argument is finite.
            #[inline]
            pub(crate) fn $name($($arg: f64),+) -> bool {
                true $(&& $arg.is_finite())+
            }
        )+
    };
}

finite_arity! {
    finite_2: a, b;
    finite_3: a, b, c;
    finite_4: a, b, c, d;
    finite_5: a, b, c, d, e;
    finite_6: a, b, c, d, e, f;
    finite_7: a, b, c, d, e, f, g;
}

/// Returns true when all three components of `v` are finite.
#[inline]
pub fn finite_vec3(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

/// Clamp `value` to the closed interval [0.0, 1.0].
///
/// Common saturation helper for throttle / mixture / weight coefficients that
/// previously had per-module `clamp01` copies in `fluid.rs` and
/// `ffi/convert.rs`.
#[inline]
pub fn clamp01(value: f64) -> f64 {
    value.clamp(0.0, 1.0)
}

/// Clamp an inverse-trigonometry argument to the closed interval [-1, 1].
///
/// `acos`/`asin` are only defined on [-1, 1]. Rounding in the preceding
/// arithmetic routinely produces `1.0000000000000002` for an orbit that is
/// exactly polar or exactly circular, and an unclamped call then returns NaN
/// for a perfectly valid state vector. Every `acos`/`asin` argument in this
/// crate whose value is decided by rounding saturates through this helper;
/// the call sites where an out-of-range value is a genuine domain error
/// (no real solution exists) reject the input explicitly instead, because
/// clamping there would hide the error behind a fake 0/180° answer.
#[inline]
pub fn clamp_unit(value: f64) -> f64 {
    value.clamp(-1.0, 1.0)
}

/// Clamp `value` to the closed interval [lo, hi].
#[inline]
pub fn clamp(value: f64, lo: f64, hi: f64) -> f64 {
    if value < lo {
        lo
    } else if value > hi {
        hi
    } else {
        value
    }
}

/// Relative approximate equality: `|a - b| <= max(eps_abs, eps_rel * max(|a|, |b|))`.
///
/// Prefer this over raw `|a - b| < EPSILON` when comparing values whose
/// magnitude may span many orders of magnitude (e.g. astrophysical masses,
/// quantum scales).
#[inline]
pub fn approx_eq(a: f64, b: f64, eps_abs: f64, eps_rel: f64) -> bool {
    (a - b).abs() <= eps_abs.max(eps_rel * a.abs().max(b.abs()))
}

/// Relative approximate zero test: `|value| <= max(eps_abs, eps_rel * |value|)`.
#[inline]
pub fn approx_zero(value: f64, eps_abs: f64, eps_rel: f64) -> bool {
    value.abs() <= eps_abs.max(eps_rel * value.abs())
}

/// Fused multiply-add: `a * b + c` with a single rounding.
///
/// Use this in tight loops where `a * b + c` appears and the extra precision
/// matters (e.g. `position + velocity * dt`, `sum + weight * value`).
#[inline]
pub fn mul_add(a: f64, b: f64, c: f64) -> f64 {
    a.mul_add(b, c)
}

// ---------------------------------------------------------------------------
// Kahan compensated summation
// ---------------------------------------------------------------------------

/// Kahan compensated summation accumulator for `f64`.
///
/// Use this when summing many scalar terms whose magnitudes may differ
/// substantially (e.g. energy totals, log-ratio sums, density estimates).
///
/// # Example
///
/// ```ignore
/// let mut acc = KahanSum::default();
/// for value in huge_list_of_f64s {
///     acc.add(value);
/// }
/// let precise_total: f64 = acc.value();
/// ```
#[derive(Clone, Copy, Debug, Default)]
pub struct KahanSum {
    sum: f64,
    compensation: f64,
}

impl KahanSum {
    /// Create a new accumulator with the given initial value.
    #[inline]
    pub fn new(initial: f64) -> Self {
        Self {
            sum: initial,
            compensation: 0.0,
        }
    }

    /// Add `value` using Kahan's compensated summation.
    #[inline]
    pub fn add(&mut self, value: f64) {
        let y = value - self.compensation;
        let t = self.sum + y;
        self.compensation = (t - self.sum) - y;
        self.sum = t;
    }

    /// Return the current compensated sum.
    #[inline]
    pub fn value(&self) -> f64 {
        self.sum
    }

    /// Reset the accumulator to zero.
    #[inline]
    pub fn reset(&mut self) {
        self.sum = 0.0;
        self.compensation = 0.0;
    }
}

impl From<KahanSum> for f64 {
    #[inline]
    fn from(acc: KahanSum) -> Self {
        acc.sum
    }
}

/// Kahan compensated summation for 3D vectors (`Vec3`).
///
/// Each of the `x`, `y`, `z` components is accumulated independently with
/// its own Kahan compensator.  Use this when summing many force, torque, or
/// gradient vectors — for example in aerodynamic surface integration, SPH
/// neighbour loops, or soft-body constraint solves.
#[derive(Clone, Copy, Debug, Default)]
pub struct KahanVec3 {
    sum: Vec3,
    compensation: Vec3,
}

impl KahanVec3 {
    /// Create a new accumulator with the given initial vector.
    #[inline]
    pub fn new(initial: Vec3) -> Self {
        Self {
            sum: initial,
            compensation: Vec3::default(),
        }
    }

    /// Add `value` using Kahan's compensated summation per component.
    #[inline]
    pub fn add(&mut self, value: Vec3) {
        let y = Vec3 {
            x: value.x - self.compensation.x,
            y: value.y - self.compensation.y,
            z: value.z - self.compensation.z,
        };
        let t = Vec3 {
            x: self.sum.x + y.x,
            y: self.sum.y + y.y,
            z: self.sum.z + y.z,
        };
        self.compensation = Vec3 {
            x: (t.x - self.sum.x) - y.x,
            y: (t.y - self.sum.y) - y.y,
            z: (t.z - self.sum.z) - y.z,
        };
        self.sum = t;
    }

    /// Return the current compensated sum.
    #[inline]
    pub fn value(&self) -> Vec3 {
        self.sum
    }

    /// Return the current compensated sum as a Vector3f64.
    #[inline]
    pub fn value_vec(&self) -> Vector3f64 {
        Vector3f64::new(self.sum.x, self.sum.y, self.sum.z)
    }

    /// Add a Vector3f64 using Kahan compensation.
    #[inline]
    pub fn add_vec(&mut self, value: Vector3f64) {
        self.add(Vec3 {
            x: value.x,
            y: value.y,
            z: value.z,
        });
    }

    /// Reset the accumulator to zero.
    #[inline]
    pub fn reset(&mut self) {
        self.sum = Vec3::default();
        self.compensation = Vec3::default();
    }

    /// Overwrite the compensated sum, clearing the compensation term.
    ///
    /// Floating-origin recentering uses this to translate the accumulator's
    /// baseline after the world moves: the accumulated *increments* stay valid
    /// (they are frame-independent), but their running base must be re-anchored
    /// to the new origin, and the old large-magnitude compensation becomes
    /// meaningless at the new origin — resetting it is exactly the point of
    /// recentering.
    #[inline]
    pub fn set_value(&mut self, value: Vec3) {
        self.sum = value;
        self.compensation = Vec3::default();
    }
}

// ---------------------------------------------------------------------------
// Double-double arithmetic (~106 significant bits)
// ---------------------------------------------------------------------------

/// Error-free transformation: `a + b == s + e` **exactly**, with `s` the
/// rounded sum and `e` the rounding error.
#[inline]
fn two_sum(a: f64, b: f64) -> (f64, f64) {
    let s = a + b;
    let bb = s - a;
    (s, (a - (s - bb)) + (b - bb))
}

/// Error-free transformation for `|a| >= |b|`: `a + b == s + e` exactly.
#[inline]
fn quick_two_sum(a: f64, b: f64) -> (f64, f64) {
    let s = a + b;
    (s, b - (s - a))
}

/// Error-free transformation: `a * b == p + e` **exactly**. Requires a fused
/// multiply-add, which `f64::mul_add` provides on every target this crate ships.
#[inline]
fn two_prod(a: f64, b: f64) -> (f64, f64) {
    let p = a * b;
    (p, a.mul_add(b, -p))
}

/// Double-double: a pair of `f64` representing ~106 significant bits.
///
/// The value is `hi + lo` where `hi` is the leading part and `lo` the exact
/// residual of the last rounding. Every operation rounds once into `hi` and
/// keeps the residual in `lo`, so arithmetic stays near-lossless **without
/// leaving the hardware `f64` pipeline**.
///
/// This is the type  recommends for product-heavy chains (dot
/// products, inertia tensors, energy sums) where [`KahanSum`] cannot help:
/// Kahan compensates **sums**, double-double also compensates **products**.
///
/// Properties that matter for this crate:
///
/// - `Copy + Send + Sync`, 16 bytes, no heap allocation — it can live in the
///   hot path and in a shared arena slot, unlike exact rationals.
/// - Each op costs roughly 6–15× an `f64` op (measured in
///   `crates/mps-test/src/rapier/precision_ladder.rs`), about 1/200th of exact rationals.
///
/// # What it does *not* fix
///
/// Precision already lost **at storage time** cannot be recovered by
/// upgrading an operation: `Dd::from_f64(a).sub(Dd::from_f64(b))` is exactly as
/// wrong as `a - b` when `a` and `b` already collapsed to the same `f64`. Carry
/// the value in `Dd` from where it is produced, or use a floating origin.
/// See  and `docs/evidence/lossless-precision-methods.md`.
///
///
/// # Example
///
/// ```ignore
/// let a = Dd::from_f64(1.0e16);
/// let b = Dd::from_f64(1.0);
/// let sum = a + b;
/// // `sum.to_f64()` still reads back as 1.0e16 (the +1 does not fit), but
/// // `sum.lo()` carries it so later arithmetic is not silently wrong.
/// assert_eq!(sum.lo(), 1.0);
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Dd {
    hi: f64,
    lo: f64,
}

impl Dd {
    /// Additive identity.
    pub const ZERO: Self = Self { hi: 0.0, lo: 0.0 };
    /// Multiplicative identity.
    pub const ONE: Self = Self { hi: 1.0, lo: 0.0 };

    /// Widen an `f64`. Exact — no information is lost, `lo` is simply zero.
    #[inline]
    pub fn from_f64(value: f64) -> Self {
        Self { hi: value, lo: 0.0 }
    }

    /// Build from an exact `(hi, lo)` pair, normalising so `|lo| <= ulp(hi)/2`.
    #[inline]
    pub fn from_parts(hi: f64, lo: f64) -> Self {
        let (h, l) = quick_two_sum(hi, lo);
        Self { hi: h, lo: l }
    }

    /// Leading component.
    #[inline]
    pub fn hi(self) -> f64 {
        self.hi
    }

    /// Residual component — the part a plain `f64` result would have dropped.
    #[inline]
    pub fn lo(self) -> f64 {
        self.lo
    }

    /// Round to the nearest `f64`. The only lossy step, and it is correctly
    /// rounded because `lo` is the exact residual.
    ///
    /// The `lo == 0.0` fast path is not just an optimisation: it preserves the
    /// sign of zero. `(-0.0) + 0.0` is `+0.0` in IEEE 754, so an unconditional
    /// `hi + lo` would silently turn a widened `-0.0` into `+0.0`.
    #[inline]
    pub fn to_f64(self) -> f64 {
        if self.lo == 0.0 {
            self.hi
        } else {
            self.hi + self.lo
        }
    }

    /// Exactly zero?
    #[inline]
    pub fn is_zero(self) -> bool {
        self.hi == 0.0 && self.lo == 0.0
    }

    /// Finite in both components?
    #[inline]
    pub fn is_finite(self) -> bool {
        self.hi.is_finite() && self.lo.is_finite()
    }

    /// Absolute value.
    #[inline]
    pub fn abs(self) -> Self {
        if self.hi < 0.0 || (self.hi == 0.0 && self.lo < 0.0) {
            -self
        } else {
            self
        }
    }

    /// Square root, refined to roughly full double-double precision.
    ///
    /// `f64::sqrt` is correctly rounded (~53 bits); one Newton step carried out
    /// in `Dd` squares that to ~106 bits. Negative input yields NaN and zero
    /// yields zero, matching `f64::sqrt`.
    #[inline]
    pub fn sqrt(self) -> Self {
        if self.is_zero() {
            return Self::ZERO;
        }
        if self.hi < 0.0 {
            return Self::from_f64(f64::NAN);
        }
        let x = Self::from_f64(self.hi.sqrt());
        // Newton: x + (self - x^2) / (2x)
        let two_x = x + x;
        x + (self - x * x) / two_x
    }
}

// Arithmetic kernels live as private free functions so the public surface is
// the operator traits (`+ - * / -x`), which is what `clippy::should_implement_trait`
// expects when the trait is implemented anyway.
#[inline]
fn dd_add(a: Dd, b: Dd) -> Dd {
    let (s1, s2) = two_sum(a.hi, b.hi);
    let (t1, t2) = two_sum(a.lo, b.lo);
    let (s1, s2) = quick_two_sum(s1, s2 + t1);
    Dd::from_parts(s1, s2 + t2)
}

#[inline]
fn dd_sub(a: Dd, b: Dd) -> Dd {
    let (s1, s2) = two_sum(a.hi, -b.hi);
    let (t1, t2) = two_sum(a.lo, -b.lo);
    let (s1, s2) = quick_two_sum(s1, s2 + t1);
    Dd::from_parts(s1, s2 + t2)
}

#[inline]
fn dd_mul(a: Dd, b: Dd) -> Dd {
    let (p1, p2) = two_prod(a.hi, b.hi);
    let e = p2 + (a.hi * b.lo + a.lo * b.hi);
    Dd::from_parts(p1, e)
}

/// Division by zero yields non-finite values, matching `f64` semantics; the
/// `_checked` formula APIs reject that upstream.
#[inline]
fn dd_div(a: Dd, b: Dd) -> Dd {
    let q1 = a.hi / b.hi;
    let r = dd_sub(a, dd_mul(b, Dd::from_f64(q1)));
    let q2 = r.hi / b.hi;
    let r = dd_sub(r, dd_mul(b, Dd::from_f64(q2)));
    let q3 = r.hi / b.hi;
    let (h, l) = quick_two_sum(q1, q2);
    Dd::from_parts(h, l + q3)
}

impl From<f64> for Dd {
    #[inline]
    fn from(value: f64) -> Self {
        Self::from_f64(value)
    }
}

impl From<Dd> for f64 {
    #[inline]
    fn from(value: Dd) -> Self {
        value.to_f64()
    }
}

impl core::ops::Add for Dd {
    type Output = Dd;
    #[inline]
    fn add(self, rhs: Self) -> Self {
        dd_add(self, rhs)
    }
}

impl core::ops::Sub for Dd {
    type Output = Dd;
    #[inline]
    fn sub(self, rhs: Self) -> Self {
        dd_sub(self, rhs)
    }
}

impl core::ops::Mul for Dd {
    type Output = Dd;
    #[inline]
    fn mul(self, rhs: Self) -> Self {
        dd_mul(self, rhs)
    }
}

impl core::ops::Div for Dd {
    type Output = Dd;
    #[inline]
    fn div(self, rhs: Self) -> Self {
        dd_div(self, rhs)
    }
}

impl core::ops::Neg for Dd {
    type Output = Dd;
    #[inline]
    fn neg(self) -> Self {
        Dd {
            hi: -self.hi,
            lo: -self.lo,
        }
    }
}

impl core::ops::AddAssign for Dd {
    #[inline]
    fn add_assign(&mut self, rhs: Self) {
        *self = dd_add(*self, rhs);
    }
}

impl core::ops::SubAssign for Dd {
    #[inline]
    fn sub_assign(&mut self, rhs: Self) {
        *self = dd_sub(*self, rhs);
    }
}

impl core::ops::MulAssign for Dd {
    #[inline]
    fn mul_assign(&mut self, rhs: Self) {
        *self = dd_mul(*self, rhs);
    }
}

impl core::ops::DivAssign for Dd {
    #[inline]
    fn div_assign(&mut self, rhs: Self) {
        *self = dd_div(*self, rhs);
    }
}

/// Three-component vector of [`Dd`], for product-heavy geometry.
///
/// Why this exists: [`KahanVec3`] compensates **sums** of forces, but the
/// operations that actually lose precision in geometry are **products** —
/// `|v|²`, dot products, inertia tensors. A compensated sum over uncompensated
/// products still loses the product rounding.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DdVec3 {
    /// X component.
    pub x: Dd,
    /// Y component.
    pub y: Dd,
    /// Z component.
    pub z: Dd,
}

impl DdVec3 {
    /// Build from three `f64` components (exact widening).
    #[inline]
    pub fn new(x: f64, y: f64, z: f64) -> Self {
        Self {
            x: Dd::from_f64(x),
            y: Dd::from_f64(y),
            z: Dd::from_f64(z),
        }
    }

    /// Widen a [`Vec3`].
    #[inline]
    pub fn from_vec3(v: Vec3) -> Self {
        Self::new(v.x, v.y, v.z)
    }

    /// Narrow back to [`Vec3`], rounding once per component.
    #[inline]
    pub fn to_vec3(self) -> Vec3 {
        Vec3 {
            x: self.x.to_f64(),
            y: self.y.to_f64(),
            z: self.z.to_f64(),
        }
    }

    /// Scale by a scalar.
    #[inline]
    pub fn scale(self, s: Dd) -> Self {
        Self {
            x: self.x * s,
            y: self.y * s,
            z: self.z * s,
        }
    }

    /// Dot product. Each product keeps its residual and the three terms are
    /// summed in `Dd`, so the result carries ~106 bits.
    #[inline]
    pub fn dot(self, other: Self) -> Dd {
        self.x * other.x + self.y * other.y + self.z * other.z
    }

    /// Squared length, i.e. `self · self`.
    #[inline]
    pub fn length_sq(self) -> Dd {
        self.dot(self)
    }
}

impl core::ops::Add for DdVec3 {
    type Output = DdVec3;
    /// Component-wise sum.
    #[inline]
    fn add(self, rhs: Self) -> Self {
        Self {
            x: self.x + rhs.x,
            y: self.y + rhs.y,
            z: self.z + rhs.z,
        }
    }
}

impl core::ops::Sub for DdVec3 {
    type Output = DdVec3;
    /// Component-wise difference.
    #[inline]
    fn sub(self, rhs: Self) -> Self {
        Self {
            x: self.x - rhs.x,
            y: self.y - rhs.y,
            z: self.z - rhs.z,
        }
    }
}

// ---------------------------------------------------------------------------
// Output helpers
// ---------------------------------------------------------------------------

/// Write a value through an output pointer, returning `Bool::TRUE` on success.
pub fn write_out<T: Copy>(out: *mut T, value: T) -> Bool {
    let Some(out) = (unsafe { out.as_mut() }) else {
        crate::error::set_error(crate::error::ERR_NULL_POINTER, "output pointer is null");
        return Bool::FALSE;
    };
    *out = value;
    crate::error::clear_error();
    Bool::TRUE
}

// ---------------------------------------------------------------------------
// Vec3 arithmetic
// ---------------------------------------------------------------------------

#[inline]
pub fn vec3_add(a: Vec3, b: Vec3) -> Vec3 {
    Vec3 {
        x: a.x + b.x,
        y: a.y + b.y,
        z: a.z + b.z,
    }
}

#[inline]
pub fn vec3_sub(a: Vec3, b: Vec3) -> Vec3 {
    Vec3 {
        x: a.x - b.x,
        y: a.y - b.y,
        z: a.z - b.z,
    }
}

#[inline]
pub fn vec3_scale(v: Vec3, s: f64) -> Vec3 {
    Vec3 {
        x: v.x * s,
        y: v.y * s,
        z: v.z * s,
    }
}

#[inline]
pub fn vec3_dot(a: Vec3, b: Vec3) -> f64 {
    a.x * b.x + a.y * b.y + a.z * b.z
}

#[inline]
pub fn vec3_cross(a: Vec3, b: Vec3) -> Vec3 {
    Vec3 {
        x: a.y * b.z - a.z * b.y,
        y: a.z * b.x - a.x * b.z,
        z: a.x * b.y - a.y * b.x,
    }
}

#[inline]
pub fn vec3_length_sq(v: Vec3) -> f64 {
    v.x * v.x + v.y * v.y + v.z * v.z
}

#[inline]
pub fn vec3_length(v: Vec3) -> f64 {
    vec3_length_sq(v).sqrt()
}

#[inline]
pub fn vec3_normalize(v: Vec3) -> Vec3 {
    // Same relative criterion as `Vector3f64::try_normalize`: the zero test
    // scales with the largest component, so legal tiny vectors survive and
    // only an exact zero vector (or a non-finite component) yields the zero
    // vector. Dividing by the largest component first keeps the scaled
    // length in [1, sqrt(3)] at any input magnitude.
    // Explicit finiteness check first: `f64::max` keeps the non-NaN operand, so
    // a NaN component would otherwise be swallowed by the magnitude search.
    if !v.x.is_finite() || !v.y.is_finite() || !v.z.is_finite() {
        return Vec3::default();
    }
    let scale = v.x.abs().max(v.y.abs()).max(v.z.abs());
    if scale == 0.0 {
        Vec3::default()
    } else {
        let scaled = Vec3 {
            x: v.x / scale,
            y: v.y / scale,
            z: v.z / scale,
        };
        vec3_scale(scaled, 1.0 / vec3_length(scaled))
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------
