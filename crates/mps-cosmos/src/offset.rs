//! Type layer for coordinates and displacements: **only relative quantities are physical** ( P0).
//!
//! This module does exactly one thing: separate "absolute coordinate" from "difference of two states" at the type level, so that force laws
//! cannot accept an absolute coordinate. It changes no number, no ABI and no storage layout -
//! both types are `#[repr(transparent)]` wrappers around `Vector`, and `to_vector()` /
//! `from_vector()` cost nothing at compile time.
//!
//! # Why it is needed
//!
//! Mathematically a force law only depends on the **difference of two states**: the `d` in `a = -GM·d/|d|³` is
//! `probe - source`, not `probe`. But the previous implementation hid the "relative position vector" inside the function body's
//! first line (`let position = position - source.position;`), and so:
//!
//! - a caller could pass any `Vector` and the compiler would not ask "is this a coordinate or a displacement";
//! - when computing a near-field force on an `1 AU` scale at `1e27 m`, the subtraction happened inside the function body and
//!   the caller could not see that "this step must use relative quantities", so there was nothing to review;
//! - the correctness of the floating origin (`CosmosWorld::recenter`) rested on the verbal convention "all force laws use only relative quantities"
//!   rather than on types.
//!
//! Now displacement is a type: force-law signatures mention `Offset`, an absolute coordinate is a `Position`, and
//! `Position - Position -> Offset` is the only way to get a displacement from coordinates.
//!
//! # Boundaries (deliberate, not an oversight)
//!
//! - `Position::from_vector` / `Offset::to_vector` are the **boundary with the host / third-party libraries**
//!   (rapier's `translation()`, `mps_formula::ffi::Vec3`, and the
//!   integrators in their `Vec3` form). They are explicit and greppable, never called silently.
//! - `Offset::from_vector` is only for vectors that **already are displacements** (the integration increment `v·dt`,
//!   body-local offsets, offsets after an orientation rotation). Do not stuff coordinates into it; the gate test
//!   `no_absolute_position_in_force_laws` pins down the force-law side, and this side relies on review -
//!   because the only automatically checkable information (the type) has already been spent.
//!

use rapier3d::prelude::{Rotation, Vector};

/// An **absolute coordinate** in some frame (metres).
///
/// It has exactly one meaningful operation: subtracting another `Position` to obtain an [`Offset`].
/// Adding two coordinates, or multiplying a coordinate by a scalar, is physically undefined - which is exactly why this type does not
/// implement `Add` / `Mul<f64>`.
///
/// Which frame a coordinate belongs to is a **caller** convention (cosmos today is a single world frame with floating-origin
/// recentring; multiple frames are a later stage). This type carries no frame tag:
/// P0 only requires that "force laws do not accept coordinates", not that the type system proves "two coordinates are in the same frame".
///
#[repr(transparent)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Position(Vector);

/// The **displacement** between two [`Position`]s (metres), i.e. `a - b`.
///
/// Force laws accept only this type: [`crate::gravity::celestial_acceleration`],
/// [`crate::gravity::point_mass_acceleration`] and its softened variants, and
/// the per-source displacements formed inside [`crate::gravity::n_body_acceleration`].
///
/// It supports the operations a displacement should have (addition, negation, scalar multiply and divide, dot product, magnitude) and supports being added to
/// a [`Position`] to get a new coordinate (`p + d` is "take one step along d"), but it **cannot** be
/// constructed from a single coordinate - `Offset::between(a, b)` is the only way to get a displacement from coordinates.
#[repr(transparent)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Offset(Vector);

impl Position {
    /// The world origin (`(0, 0, 0)` in the current single-world-frame setup).
    pub const ORIGIN: Self = Self(Vector::ZERO);

    /// Build a coordinate from its components. Only for places where it **really is a position** (tests, host
    /// input, celestial-table initialisation); do not use it to disguise a displacement as a coordinate.
    #[inline]
    pub fn new(x: f64, y: f64, z: f64) -> Self {
        Self(Vector::new(x, y, z))
    }

    /// Boundary conversion: rapier poses / formula-layer `Vec3` -> coordinate.
    ///
    /// Zero cost (`#[repr(transparent)]`). This is the only entrance for "the outside world says this is a position",
    /// and the call site itself is the review point.
    #[inline]
    pub fn from_vector(v: Vector) -> Self {
        Self(v)
    }

    /// Boundary conversion: coordinate -> the `Vector` rapier / the formula layer want (writing back `translation`,
    /// passing it to integrators that only accept `Vec3`).
    #[inline]
    pub fn to_vector(self) -> Vector {
        self.0
    }

    /// Read-only access to the three components (for the formula layer or serialisation needing components).
    #[inline]
    pub fn xyz(self) -> (f64, f64, f64) {
        (self.0.x, self.0.y, self.0.z)
    }

    /// Displacement to another coordinate, `other - self` (**pointing from `self` to `other`**).
    ///
    /// The only difference from [`Offset::between`] is the sign convention, and both places state the direction:
    /// a force law usually wants "from source to probe", i.e. `probe.separation_from(source)`.
    #[inline]
    pub fn separation_from(self, source: Position) -> Offset {
        Offset::between(self, source)
    }

    /// Distance to another coordinate (metres). It returns a scalar only, so it does not break the rule that "coordinates may not take part in
    /// vector arithmetic".
    #[inline]
    pub fn distance_to(self, other: Position) -> f64 {
        self.separation_from(other).length()
    }

    /// Whether all three components are finite. Coordinates come from host input, so `NaN/Inf` must be rejected before entering the physics.
    #[inline]
    pub fn is_finite(self) -> bool {
        self.0.x.is_finite() && self.0.y.is_finite() && self.0.z.is_finite()
    }
}

impl Offset {
    /// The zero displacement.
    pub const ZERO: Self = Self(Vector::ZERO);

    /// Build a displacement from its components (tests, known offsets, body-local offsets).
    #[inline]
    pub fn new(x: f64, y: f64, z: f64) -> Self {
        Self(Vector::new(x, y, z))
    }

    /// `a - b`: the displacement pointing from `b` to `a`.
    ///
    /// This is the **only** way to get a displacement from two coordinates, and it is what keeps force laws at "only relative quantities":
    /// the subtraction happens where the caller can see it instead of being hidden inside the force-law body.
    #[inline]
    pub fn between(a: Position, b: Position) -> Self {
        Self(a.to_vector() - b.to_vector())
    }

    /// Boundary conversion: a `Vector` that already is a displacement -> displacement.
    ///
    /// Only for integration increments (`v·dt`), body-local offsets and offsets after an orientation transform. Do **not**
    /// stuff coordinates in here; use [`Offset::between`] for that.
    #[inline]
    pub fn from_vector(v: Vector) -> Self {
        Self(v)
    }

    /// Boundary conversion: displacement -> `Vector` (when the formula layer only accepts `Vec3`).
    #[inline]
    pub fn to_vector(self) -> Vector {
        self.0
    }

    /// Read-only access to the three components.
    #[inline]
    pub fn xyz(self) -> (f64, f64, f64) {
        (self.0.x, self.0.y, self.0.z)
    }

    /// Rotate a **body-local** displacement into the world frame (rotation only, no translation).
    ///
    /// For the discrete point masses of an irregular mass distribution: `local_offset` is a body-local coordinate, and
    /// multiplying it by the source's orientation gives the world-frame displacement.
    #[inline]
    pub fn rotated(local: Vector, rotation: Rotation) -> Self {
        Self(rotation * local)
    }

    /// Dot product.
    #[inline]
    pub fn dot(self, other: Offset) -> f64 {
        self.0.dot(other.0)
    }

    /// Squared magnitude (m²).
    #[inline]
    pub fn length_squared(self) -> f64 {
        self.0.length_squared()
    }

    /// Magnitude (metres).
    #[inline]
    pub fn length(self) -> f64 {
        self.0.length()
    }

    /// Whether all three components are finite.
    #[inline]
    pub fn is_finite(self) -> bool {
        self.0.x.is_finite() && self.0.y.is_finite() && self.0.z.is_finite()
    }

    /// Whether this is exactly the zero displacement (all three components are `+0.0`).
    ///
    /// This is **not** a style judgement: `Position + Offset::ZERO` normalises `-0.0` in the coordinate to
    /// `+0.0` (IEEE-754's `-0.0 + 0.0 = +0.0`). Wherever nobody cares that is fine, but under
    /// the invariant "after frame scopes were added, bodies without a frame must stay bit-identical", the hot path has to
    /// use this method to short-circuit that addition. See .
    ///
    #[inline]
    pub fn is_zero(self) -> bool {
        self.0.x == 0.0 && self.0.y == 0.0 && self.0.z == 0.0
    }
}

impl core::ops::Sub for Position {
    type Output = Offset;
    #[inline]
    fn sub(self, rhs: Position) -> Offset {
        Offset(self.0 - rhs.0)
    }
}

impl core::ops::Add<Offset> for Position {
    type Output = Position;
    #[inline]
    fn add(self, rhs: Offset) -> Position {
        Position(self.0 + rhs.0)
    }
}

impl core::ops::Sub<Offset> for Position {
    type Output = Position;
    #[inline]
    fn sub(self, rhs: Offset) -> Position {
        Position(self.0 - rhs.0)
    }
}

impl core::ops::Add for Offset {
    type Output = Offset;
    #[inline]
    fn add(self, rhs: Offset) -> Offset {
        Offset(self.0 + rhs.0)
    }
}

impl core::ops::Sub for Offset {
    type Output = Offset;
    #[inline]
    fn sub(self, rhs: Offset) -> Offset {
        Offset(self.0 - rhs.0)
    }
}

impl core::ops::Neg for Offset {
    type Output = Offset;
    #[inline]
    fn neg(self) -> Offset {
        Offset(-self.0)
    }
}

impl core::ops::Mul<f64> for Offset {
    type Output = Offset;
    #[inline]
    fn mul(self, rhs: f64) -> Offset {
        Offset(self.0 * rhs)
    }
}

impl core::ops::Div<f64> for Offset {
    type Output = Offset;
    #[inline]
    fn div(self, rhs: f64) -> Offset {
        Offset(self.0 / rhs)
    }
}

impl core::ops::AddAssign for Offset {
    #[inline]
    fn add_assign(&mut self, rhs: Offset) {
        self.0 += rhs.0;
    }
}

impl core::ops::SubAssign for Offset {
    #[inline]
    fn sub_assign(&mut self, rhs: Offset) {
        self.0 -= rhs.0;
    }
}
