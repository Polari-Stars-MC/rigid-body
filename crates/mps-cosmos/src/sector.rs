//! The **i128 uniform lattice** of sectors.
//!
//! When a galaxy is divided into "sectors", coordinates must not use floating-point offsets - that would make "which sector a point belongs to"
//! depend on rounding, so bodies near a boundary jitter between two sectors. This module identifies sectors with an **`i128` integer index**
//! (the index space is practically unbounded, neighbour arithmetic never wraps) and the lattice is **uniform** (every sector has the same
//! edge length, a power of two), which makes three things **exact** rather than "negligibly wrong":
//!
//! 1. **Membership**: in `floor(x / edge)` the `x / edge` is a power-of-two scaling (it only touches the exponent, not the mantissa),
//!    so the division is exact and `floor` gives a unique integer - membership never jitters.
//! 2. **Origin**: `index as f64 * edge`. For `index` within `2^52` the integer-to-float conversion is exact, and multiplying by a
//!    power of two is an exact scaling, so **every sector origin is an exactly representable number**.
//! 3. **Neighbour conversion**: the difference between adjacent sector origins is **always exactly** `edge` (an exact number), so a
//!    conversion needs one add or subtract and is bit-exact (Sterbenz: with the same sign and a ratio ≤2 the subtraction cannot round).
//!
//! # Why the index is `i128` and not `i64`
//!
//! The `2^63` bound of `i64` is not enough for **neighbour arithmetic**: `index + 1` and `origin + edge` would wrap at the boundary,
//! and wrapping is **silent** (an out-of-range sector becomes the sector on the opposite side). `i128` makes the index space
//! far too large for any real scene to touch, so **`+1`/`-1` never wrap**.
//!
//! Keep two things apart:
//!
//! - the **type range** (`i128`, about `1.7e38`): how large an index can be expressed;
//! - the **exactness radius** (`2^52`, see [`MAX_SECTOR_INDEX`]): how far the origin is still **exactly** representable by f64.
//!
//! The latter is a property of f64, not of the index type. `i128` does not widen the exactness radius; an index beyond `2^52` is
//! still rejected by [`SectorLattice::origin_of`].
//!
//! # Cross-language representation: 16 bytes of big-endian two's complement
//!
//! In FFI / JNI / the arena an index appears as **16 bytes per component, big-endian two's complement**
//! ([`SECTOR_COMPONENT_BYTES`]). That shape is deliberate: Java's
//! `new java.math.BigInteger(byte[])` takes exactly "big-endian two's complement", so:
//!
//! ```text
//! Rust:  i128::to_be_bytes()            → 16 bytes
//! Java:  new BigInteger(bytes)          → the same integer
//! Java:  v.toByteArray() → padded/truncated to 16  → the same integer
//! ```
//!
//! The two sides need no protocol convention at all (byte order and sign bit follow the standard library). The only thing to do is, on the Java side,
//! to pad or truncate `BigInteger.toByteArray()` from its **minimal length** (which may be 17 bytes, or 1 byte) to exactly 16 -
//! see `toFixed16` in `crates/mps-test/java/.../MPSNative.java`.
//!
//! # Why it has to be uniform
//!
//! Adaptive subdivision (an octree) saves space in sparse regions, but it turns "the sector edge length" into a per-node property, so that:
//! converting between adjacent sectors needs a level-by-level table lookup, `edge` is no longer a constant, and a recording would have
//! to store the whole tree to replay. A uniform lattice erases all of that: **one constant table plus one integer index** is enough.
//! The cost is that empty sectors still occupy index space - and the index is an `i128`, so space is free.
//!
//! # Orders of magnitude
//!
//! The default edge length is `2^53 m ≈ 0.95 ly`: a galaxy of radius `1e21 m` holds about `1e5` sectors, the index is far inside
//! `2^52` and the origins are exact. If a finer subdivision is needed, use a smaller `edge_exp`;
//! but do **not** use anything other than a power of two - that instantly loses the three exactness properties above.
//!

use crate::offset::{Offset, Position};

/// Upper bound on the absolute value of a sector index (inclusive of `2^52`): `2^53` is the integer boundary f64 represents exactly, so
/// with one bit of slack both `index as f64` and `index as f64 * 2^k` stay exact.
///
/// **This is the exactness radius, not the type bound** (the type is `i128`). See the module docs.
pub const MAX_SECTOR_INDEX: i128 = 1 << 52;

/// **Upper bound on the edge-length exponent** (edge = 2^exp, exp <= 1023).
///
/// 1023 is the largest f64 exponent: one more bit of 2^k turns into inf and every lattice operation becomes NaN.
///
/// Previously this number was hard-coded in 8 places (sector.rs / domain.rs / edit.rs / ffi.rs /
/// frame_replay.rs), and changing any one of them gave two different answers to "which exponents are legal". Now
/// they are one and the same constant.
pub const MAX_EDGE_EXP: u32 = 1023;

/// Default sector edge-length exponent: `edge = 2^53 m ≈ 0.95 ly`.
///
/// One light year is chosen because a sector is a subdivision **inside a galaxy**: anything finer belongs to star frames (`1e17 m`
/// scale), anything coarser degenerates into the galaxy itself. It is `2^53` and not `1e16` because it has to be a power of two (see the module docs).
pub const DEFAULT_SECTOR_EDGE_EXP: u32 = 53;

/// Bytes each index component occupies in FFI / JNI / the arena (16 bytes of big-endian two's complement).
pub const SECTOR_COMPONENT_BYTES: usize = 16;

/// Bytes in a complete index (3 components).
pub const SECTOR_INDEX_BYTES: usize = 3 * SECTOR_COMPONENT_BYTES;

/// The **integer lattice coordinates** of a sector (in the `i128` system).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct SectorIndex {
    /// x lattice coordinate.
    pub x: i128,
    /// y lattice coordinate.
    pub y: i128,
    /// z lattice coordinate.
    pub z: i128,
}

impl SectorIndex {
    /// Build a lattice index (the range check is left to [`SectorLattice::origin_of`]).
    #[inline]
    pub const fn new(x: i128, y: i128, z: i128) -> Self {
        Self { x, y, z }
    }

    /// The sector at the origin.
    pub const ORIGIN: Self = Self::new(0, 0, 0);

    /// Whether all three components are inside the **exactly representable** range (`|v| <=` [`MAX_SECTOR_INDEX`]).
    ///
    /// Note this has nothing to do with the range of `i128`: `i128` holds up to `1.7e38`, but beyond `2^52` the
    /// origin stops being exact - so when it is exceeded [`SectorLattice::origin_of`] returns `None`.
    #[inline]
    pub fn is_representable(self) -> bool {
        let over = |v: i128| v.unsigned_abs() > MAX_SECTOR_INDEX.unsigned_abs();
        !(over(self.x) || over(self.y) || over(self.z))
    }

    /// The three components as a tuple.
    #[inline]
    pub fn xyz(self) -> (i128, i128, i128) {
        (self.x, self.y, self.z)
    }

    /// Encode into 48 bytes: 16 bytes of **big-endian two's complement** per component.
    ///
    /// Byte-for-byte compatible with Java's `new BigInteger(byte[])` - the two sides need no extra convention.
    #[inline]
    pub fn to_bytes(self) -> [u8; SECTOR_INDEX_BYTES] {
        let mut out = [0u8; SECTOR_INDEX_BYTES];
        out[0..16].copy_from_slice(&self.x.to_be_bytes());
        out[16..32].copy_from_slice(&self.y.to_be_bytes());
        out[32..48].copy_from_slice(&self.z.to_be_bytes());
        out
    }

    /// Decode an index from 48 bytes of big-endian two's complement (the inverse of [`Self::to_bytes`]).
    #[inline]
    pub fn from_bytes(bytes: &[u8; SECTOR_INDEX_BYTES]) -> Self {
        let mut x = [0u8; 16];
        let mut y = [0u8; 16];
        let mut z = [0u8; 16];
        x.copy_from_slice(&bytes[0..16]);
        y.copy_from_slice(&bytes[16..32]);
        z.copy_from_slice(&bytes[32..48]);
        Self {
            x: i128::from_be_bytes(x),
            y: i128::from_be_bytes(y),
            z: i128::from_be_bytes(z),
        }
    }
}

/// A **uniform** sector lattice: every sector has the same edge length `2^edge_exp`.
///
/// "Uniform" is a hard constraint, not an implementation detail: it makes a neighbour conversion exactly one precise add or subtract (see the module docs).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SectorLattice {
    edge_exp: u32,
}

impl SectorLattice {
    /// Build a lattice with the default edge length (`2^53 m ≈ 0.95 ly`).
    pub const fn default_ly() -> Self {
        Self {
            edge_exp: DEFAULT_SECTOR_EDGE_EXP,
        }
    }

    /// Build a lattice with the given exponent. `edge_exp > crate::sector::MAX_EDGE_EXP` makes `2^k` overflow f64 (`inf`) and returns `None`.
    pub fn new(edge_exp: u32) -> Option<Self> {
        if edge_exp > crate::sector::MAX_EDGE_EXP {
            return None;
        }
        Some(Self { edge_exp })
    }

    /// Edge-length exponent.
    #[inline]
    pub fn edge_exp(self) -> u32 {
        self.edge_exp
    }

    /// Sector edge length (metres). **Exact**: powers of two have no rounding in f64.
    #[inline]
    pub fn edge(self) -> f64 {
        // Building `2^k` through `powi` lets the compiler generate a path that may round; here the exponent is assembled
        // directly from bits (bias 1023, all mantissa bits zero), guaranteeing the result is that very power of two.
        f64::from_bits((1023 + self.edge_exp as u64) << 52)
    }

    /// Which sector a **galaxy-coordinate** point falls into. `None` = the coordinate is not finite, or the index exceeds
    /// [`MAX_SECTOR_INDEX`] (the space should be carried by the galaxy frame directly instead of being forced into a sector).
    ///
    /// Exactness: `x / edge` is a power-of-two scaling (it only touches the exponent, not the mantissa), so the division cannot round;
    /// `floor` therefore gives a unique integer - **membership never jitters at a boundary**.
    pub fn index_of(self, galaxy_local: Position) -> Option<SectorIndex> {
        let edge = self.edge();
        let (x, y, z) = galaxy_local.xyz();
        let axis = |v: f64| -> Option<i128> {
            if !v.is_finite() {
                return None;
            }
            let q = v / edge;
            if !q.is_finite() || q.abs() > MAX_SECTOR_INDEX as f64 {
                return None;
            }
            Some(q.floor() as i128)
        };
        Some(SectorIndex::new(axis(x)?, axis(y)?, axis(z)?))
    }

    /// Displacement of a sector's origin in **galaxy coordinates**. `None` = the index is beyond the exactness radius,
    /// or the product `index × edge` overflows f64 (an edge exponent so large that even a representable index would
    /// scale to infinity - a fine-grained lattice at a coarse index, or the reverse).
    ///
    /// Exactness: `index as f64` is exact within `2^52` and multiplying by `2^k` is an exact scaling, so the origin is
    /// **exactly representable**; the difference between adjacent sector origins is always exactly `edge`. The finiteness
    /// check on the product is the sector twin of [`crate::domain::DomainLattice::origin_of`]'s: `i128` inside `2^52` is
    /// exact, but `2^52 × 2^k` still overflows once `k` is large, and an `inf` coordinate would poison every later add.
    pub fn origin_of(self, index: SectorIndex) -> Option<Offset> {
        if !index.is_representable() {
            return None;
        }
        let edge = self.edge();
        let axis = |v: i128| -> Option<f64> {
            let scaled = v as f64 * edge;
            scaled.is_finite().then_some(scaled)
        };
        Some(Offset::new(axis(index.x)?, axis(index.y)?, axis(index.z)?))
    }

    /// **Local coordinates** of a galaxy-coordinate point inside a sector = `galaxy − origin(index)`.
    ///
    /// The result lands in `[0, edge)` per axis, a small quantity at **this level's scale**.
    pub fn local_of(self, galaxy_local: Position, index: SectorIndex) -> Option<Position> {
        let origin = self.origin_of(index)?;
        Some(galaxy_local - origin)
    }

    /// Lift local coordinates inside a sector to galaxy coordinates = `origin(index) + local`.
    pub fn to_galaxy(self, local: Position, index: SectorIndex) -> Option<Position> {
        let origin = self.origin_of(index)?;
        Some(local + origin)
    }
}

impl Default for SectorLattice {
    fn default() -> Self {
        Self::default_ly()
    }
}

/// Pinned at compile time: `2^52` has to lie inside the largest integer range f64 represents exactly.
const _: () = {
    assert!(MAX_SECTOR_INDEX == 4_503_599_627_370_496);
    assert!(MAX_SECTOR_INDEX < (1i128 << 53));
    assert!(SECTOR_INDEX_BYTES == 48);
};
