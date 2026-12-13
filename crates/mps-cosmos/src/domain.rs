//! The **BigInt uniform lattice** of domains.
//!
//!  splits the inside of a galaxy into "sectors" indexed by `i128` (capped at `1.7e38`). That layer is enough,
//! because a galaxy's own radius is only of order `1e21 m`. But a **domain** is the first level, and its magnitude is set by
//! "how far the universe reaches" - and the universe is **infinite** in theory, so `i128`'s `1.7e38` is only "a very large
//! number", not "no upper bound".
//!
//! So this level uses [`num_bigint::BigInt`]: the index is an **arbitrary-precision integer**, `+1` never overflows, and
//! domain `10^40` and domain `3` are objects of the same kind.
//!
//! # "Unbounded type" and "fixed-width encoding" are two different things
//!
//! `BigInt` is unbounded in Rust, but **any cross-language or shared-memory representation has to be fixed width** - arena
//! slots, JNI `byte[]` and C ABI buffers are all fixed-length byte strings. So this module separates the two:
//!
//! | | what it is | upper bound |
//! | --- | --- | --- |
//! | **type** | the three components of [`DomainIndex`] | none (`BigInt`) |
//! | **encoding** | the 96 bytes of [`DomainIndex::to_bytes`] | `-2^255 ..= 2^255 - 1` (256-bit two's complement) |
//!
//! An over-wide index is **rejected** ([`crate::frames::FrameError::DomainIndexOutOfRange`])
//! rather than silently truncated. Truncation would quietly turn "domain `2^300`" into "domain `0`" - two regions
//! `1e100 m` apart stacked on top of each other, with no numeric sign of trouble at all.
//!
//! # Is 256 bits enough for "theoretically infinite"
//!
//! The default edge length is `2^80 m ≈ 1.21e24 m` (about `1.28e8 ly`, supercluster scale). So the largest coordinate
//! the encoding can cover is
//!
//! ```text
//! 2^255 × 2^80 = 2^335 m ≈ 7.0e100 m ≈ 7.4e84 ly
//! ```
//!
//! The radius of the observable universe is about `4.4e26 m`, **74 orders of magnitude** away. To go past it, the problem to solve first is
//! "the f64 origin cannot be computed" (the ulp at `2^335 m` is `1e85 m`), not the index width - so
//! 256 bits is a sensible upper bound at the current precision, not a number picked at random. If it ever has to be wider, what changes is the encoded-width constant,
//! not the index type.
//!
//! # Exactness: this level **deliberately** does not aim for bit-exactness
//!
//! A sector can guarantee "the origin is exactly representable and neighbour conversion is bit-exact" because it keeps the index
//! within `2^52`. A domain **cannot**: `index as f64` starts losing bits beyond `2^52`.
//!
//! That is not a defect, it is the point of the layering - **a domain is only a coarse anchor**. Everything inside a domain (stars, planets,
//! satellites) is expressed as small quantities in the levels below, and the precision comes from those levels. The error of a cross-domain conversion is
//! `ulp(domain origin)`, and the gravity between two domains `1e24 m` apart is of order `1e-40`, so there is nothing
//! to compute in the first place.
//!

use crate::offset::{Offset, Position};
use num_bigint::BigInt;
use num_traits::{FromPrimitive, One, ToPrimitive};
use std::sync::OnceLock;

/// Bytes each index component occupies in FFI / JNI / the arena (32 = 256-bit two's complement).
pub const DOMAIN_COMPONENT_BYTES: usize = 32;

/// Bytes in a complete domain index (3 components).
pub const DOMAIN_INDEX_BYTES: usize = 3 * DOMAIN_COMPONENT_BYTES;

/// Signed width the encoding can represent (`±2^255`; two's complement uses 256 bits).
pub const DOMAIN_INDEX_BITS: u32 = 255;

/// Default domain edge-length exponent: `edge = 2^80 m ≈ 1.21e24 m` (about `1.28e8 ly`).
///
/// At supercluster scale: a domain is an anchor three levels coarser than a galaxy (`1e21 m`), and inside a domain the galaxy ->
/// sector -> ... subdivision continues. It has to be a power of two, for the same reason as sectors (see ).
///
pub const DEFAULT_DOMAIN_EDGE_EXP: u32 = 80;

/// The **integer lattice coordinates** of a domain (arbitrary precision).
#[derive(Clone, Debug, PartialEq, Eq, Hash, Default)]
pub struct DomainIndex {
    /// x lattice coordinate.
    pub x: BigInt,
    /// y lattice coordinate.
    pub y: BigInt,
    /// z lattice coordinate.
    pub z: BigInt,
}

/// Lower bound of the encoded range, `-2^255` (inclusive).
///
/// Built once per process: [`DomainIndex::is_representable`] sits on the encode / decode path and is
/// asked about all three components at once, so constructing a `BigInt` bound per call would turn a
/// range check into three heap allocations.
fn encoded_lower_bound() -> &'static BigInt {
    static LOWER: OnceLock<BigInt> = OnceLock::new();
    LOWER.get_or_init(|| -(BigInt::one() << DOMAIN_INDEX_BITS))
}

/// Upper bound of the encoded range, `2^255` (**exclusive**: the largest representable value is `2^255 - 1`).
fn encoded_upper_bound() -> &'static BigInt {
    static UPPER: OnceLock<BigInt> = OnceLock::new();
    UPPER.get_or_init(|| BigInt::one() << DOMAIN_INDEX_BITS)
}

impl DomainIndex {
    /// Build a lattice index (the width check is left to [`Self::to_bytes`] / graph building).
    pub fn new(x: impl Into<BigInt>, y: impl Into<BigInt>, z: impl Into<BigInt>) -> Self {
        Self {
            x: x.into(),
            y: y.into(),
            z: z.into(),
        }
    }

    /// The domain at the origin.
    pub fn origin() -> Self {
        Self::default()
    }

    /// The three components as a tuple.
    pub fn xyz(&self) -> (&BigInt, &BigInt, &BigInt) {
        (&self.x, &self.y, &self.z)
    }

    /// Whether it fits the 256-bit two's complement range (`-2^255 <= v <= 2^255 - 1`).
    ///
    /// The negative half of that range is **one power of two wider** than the positive half: two's
    /// complement has room for `-2^255` but not for `+2^255`. Comparing against the two bounds
    /// expresses that directly, and is the reason this check is not written as a bit-width test.
    ///
    /// Note this has nothing to do with the range of `BigInt`: the type is unbounded, the encoding is bounded. See the module docs.
    pub fn is_representable(&self) -> bool {
        fn fits(v: &BigInt) -> bool {
            // A width-based form (`v.bits()` of the magnitude) has to special-case the single extra
            // negative value. Writing it as "magnitude must be < 2^255, and 2^255 needs the minus
            // sign" is easy to get half wrong: `v.bits() == DOMAIN_INDEX_BITS && sign == Plus` is
            // the intended rejection, but `sign == Minus` there is the *accepted* `-2^255`, so a
            // symmetric-looking guard narrows the negative range to `-2^254` and silently rejects
            // valid indices. The bounds comparison below has no such asymmetry to get wrong.
            v >= encoded_lower_bound() && v < encoded_upper_bound()
        }
        fits(&self.x) && fits(&self.y) && fits(&self.z)
    }

    /// Encode into 96 bytes: 32 bytes of **big-endian two's complement** per component. Returns `None` when over-wide.
    ///
    /// Byte-for-byte compatible with Java's `new BigInteger(byte[])` - the two sides need no extra convention.
    pub fn to_bytes(&self) -> Option<[u8; DOMAIN_INDEX_BYTES]> {
        if !self.is_representable() {
            return None;
        }
        let mut out = [0u8; DOMAIN_INDEX_BYTES];
        for (i, v) in [&self.x, &self.y, &self.z].into_iter().enumerate() {
            let raw = v.to_signed_bytes_be();
            let dst = &mut out[i * DOMAIN_COMPONENT_BYTES..(i + 1) * DOMAIN_COMPONENT_BYTES];
            // Sign-extend the padding: 0xFF for negatives, 0x00 for non-negatives.
            let fill = if v.sign() == num_bigint::Sign::Minus {
                0xFFu8
            } else {
                0x00u8
            };
            dst.fill(fill);
            // Right-align to the tail (big-endian: low bytes at the end).
            let n = raw.len().min(DOMAIN_COMPONENT_BYTES);
            dst[DOMAIN_COMPONENT_BYTES - n..].copy_from_slice(&raw[raw.len() - n..]);
        }
        Some(out)
    }

    /// Decode an index from 96 bytes of big-endian two's complement (the inverse of [`Self::to_bytes`]).
    pub fn from_bytes(bytes: &[u8; DOMAIN_INDEX_BYTES]) -> Self {
        let part = |i: usize| {
            let s = &bytes[i * DOMAIN_COMPONENT_BYTES..(i + 1) * DOMAIN_COMPONENT_BYTES];
            BigInt::from_signed_bytes_be(s)
        };
        Self {
            x: part(0),
            y: part(1),
            z: part(2),
        }
    }
}

/// The **encoded** record of a domain: index + edge-length exponent + the pre-encoded 96 bytes.
///
/// # Why the encoding is cached in the frame
///
/// Every step the arena has to write **every rigid body**'s domain into its own slot. If that were the moment to call
/// `BigInt::to_signed_bytes_be()`, it would be "one heap allocation per body per step" - while the domain itself barely changes
/// (which is the whole reason for domain granularity), yet the hot path would pay an allocation for it.
///
/// So the encoding is done once **when the frame is built**, and afterwards the hot path is a 96-byte `memcpy`. Keeping the index and the encoding in
/// the same struct also makes "the encoding and the index disagree" inexpressible.
///
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DomainEntry {
    index: DomainIndex,
    edge_exp: u32,
    encoded: [u8; DOMAIN_INDEX_BYTES],
}

impl DomainEntry {
    /// Encode once. `None` = the index exceeds 256 bits (neither the origin nor the encoding can represent it).
    pub fn new(index: DomainIndex, edge_exp: u32) -> Option<Self> {
        if edge_exp > crate::sector::MAX_EDGE_EXP {
            return None;
        }
        let encoded = index.to_bytes()?;
        Some(Self {
            index,
            edge_exp,
            encoded,
        })
    }

    /// Lattice index.
    #[inline]
    pub fn index(&self) -> &DomainIndex {
        &self.index
    }

    /// Edge-length exponent.
    #[inline]
    pub fn edge_exp(&self) -> u32 {
        self.edge_exp
    }

    /// The pre-encoded 96 bytes (big-endian two's complement). The arena hot path copies exactly these 96 bytes.
    #[inline]
    pub fn encoded(&self) -> &[u8; DOMAIN_INDEX_BYTES] {
        &self.encoded
    }
}

/// A **uniform** domain lattice: every domain has the same edge length `2^edge_exp`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DomainLattice {
    edge_exp: u32,
}

impl DomainLattice {
    /// Build a lattice with the default edge length (`2^80 m`).
    pub const fn default_domain() -> Self {
        Self {
            edge_exp: DEFAULT_DOMAIN_EDGE_EXP,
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

    /// Domain edge length (metres). Powers of two have no rounding in f64.
    #[inline]
    pub fn edge(self) -> f64 {
        f64::from_bits((1023 + self.edge_exp as u64) << 52)
    }

    /// Which domain a **world-coordinate** point falls into.
    ///
    /// `None` = the coordinate is not finite. The **index width is not checked**: the caller decides whether to build this domain, and the width
    /// check happens in [`DomainIndex::to_bytes`] / at graph-build time - querying an "over-wide domain number" is legal
    /// (it simply has not been built yet), but encoding it into 96 bytes is not.
    ///
    /// Note: `x / edge` has no rounding for a power-of-two division, but `f64 → BigInt` keeps only the significant bits f64 already
    /// had. Beyond `2^53` the `floor` result lands on f64's grid instead of an exact integer - that
    /// is the inevitable consequence of this level being a "coarse anchor", see the module docs.
    pub fn index_of(self, world: Position) -> Option<DomainIndex> {
        let edge = self.edge();
        let axis = |v: f64| -> Option<BigInt> {
            if !v.is_finite() {
                return None;
            }
            let q = (v / edge).floor();
            if !q.is_finite() {
                return None;
            }
            BigInt::from_f64(q)
        };
        let (x, y, z) = world.xyz();
        Some(DomainIndex::new(axis(x)?, axis(y)?, axis(z)?))
    }

    /// Displacement of a domain's origin in **world coordinates**. `None` = the index is over-wide or the conversion overflows.
    ///
    /// **Approximate**: `BigInt → f64` loses bits beyond `2^53`, and `× 2^k` is an exact scaling but its input
    /// is already inexact. That is this level's role (a coarse anchor); precision comes from the inner levels - see the module docs.
    pub fn origin_of(self, index: &DomainIndex) -> Option<Offset> {
        if !index.is_representable() {
            return None;
        }
        let edge = self.edge();
        let axis = |v: &BigInt| -> Option<f64> {
            let f = v.to_f64()?;
            let scaled = f * edge;
            scaled.is_finite().then_some(scaled)
        };
        Some(Offset::new(
            axis(&index.x)?,
            axis(&index.y)?,
            axis(&index.z)?,
        ))
    }

    /// **Local coordinates** of a world-coordinate point inside a domain = `world − origin(index)`.
    pub fn local_of(self, world: Position, index: &DomainIndex) -> Option<Position> {
        let origin = self.origin_of(index)?;
        Some(world - origin)
    }

    /// Lift local coordinates inside a domain to world coordinates = `origin(index) + local`.
    pub fn to_world(self, local: Position, index: &DomainIndex) -> Option<Position> {
        let origin = self.origin_of(index)?;
        Some(local + origin)
    }
}

impl Default for DomainLattice {
    fn default() -> Self {
        Self::default_domain()
    }
}

/// The encoded width is ABI-visible: changing it requires a new CHANGE_LOG entry.
const _: () = {
    assert!(DOMAIN_COMPONENT_BYTES == 32);
    assert!(DOMAIN_INDEX_BYTES == 96);
    assert!(DOMAIN_INDEX_BITS == 255);
    assert!(DEFAULT_DOMAIN_EDGE_EXP == 80);
};
