//! Big-number coordinates for the **archive boundary**: what a save file carries when
//! f64 cannot express the level's scale.
//!
//! # Where these types are allowed to appear
//!
//! Only here. Runtime coordinates are f64 in a frame (`Anchored`), because the physics
//! path is per-step and per-pair; these types are for persistence and for keys that have
//! to survive crossing a domain. The rule the rest of the crate follows:
//!
//! | level | runtime | saved as |
//! | --- | --- | --- |
//! | universe domain | `DomainIndex` (BigInt lattice) | [`StoredCoord::Domain`] |
//! | galaxy | f64 `Offset` from the domain | [`StoredCoord::Galaxy`] (decimal metres, scale 6) |
//! | sector | `SectorIndex` (i128 lattice) | [`StoredCoord::Sector`] (unbounded integer) |
//! | barycentre and below | f64 `Offset` in the frame | `Local` |
//!
//! # Why decimal for the galaxy and integer for the sector
//!
//! At `1e21 m` one f64 ulp is `2^18 m = 262144 m`, so a galaxy origin written as f64 loses
//! hundreds of kilometres. A decimal with a **fixed** scale of 6 keeps micrometre detail
//! and, because the scale never varies, two representations of the same value compare
//! equal and encode to the same bytes. The sector lattice is already integral at runtime
//! (`index * 2^k`, exact while `|index| < 2^52`); storing it as an unbounded integer means
//! a sector that far out can still be written down, even though its f64 origin could not
//! be used.
//!
//! # Why the decimal is a fixed-point `i128` and not a `BigDecimal`
//!
//! At scale 6, a coordinate in metres is exactly an integer count of micrometres, and
//! `i128` covers +/-1.7e32 m - far past the `2^80 m` universe domain. Keeping it integral
//! means: no heap allocation per value, a fixed 16-byte encoding, and equality/hash that
//! a decimal library only gives you if you normalise the scale manually anyway. A
//! `BigDecimal` behind the same type would change nothing a caller can observe; this
//! module deliberately does not depend on one.
//!
//! # Encoding
//!
//! Little-endian, length-prefixed two's-complement integers for the unbounded lattice, a
//! fixed 16-byte signed integer for the decimal. A value round-trips exactly and always
//! produces the same bytes, so a hash of a coordinate is stable across machines and runs.

use num_bigint::BigInt;
use num_traits::{Signed, ToPrimitive, Zero};

use crate::offset::Position;

/// Number of decimal places a galaxy coordinate is stored with (metres).
///
/// Fixed on purpose: a varying scale makes `1.0` and `1.000000` unequal and their
/// encodings different, which would break both comparison and hashing.
pub const GALAXY_SCALE: i64 = 6;

/// Micrometres per metre.
const MICROS_PER_METRE: i128 = 1_000_000;

/// Why a coordinate could not be stored or restored.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CoordError {
    /// A component was `NaN` or infinite: not a coordinate.
    NonFinite,
    /// The text is not a decimal number in metres.
    Malformed,
    /// The value does not fit the fixed-point range (about +/-1.7e32 m).
    OutOfRange,
    /// A restored value does not fit the runtime `f64`, or the frame cannot hold it.
    NotRepresentable,
    /// The byte stream is truncated or has an unknown tag.
    Corrupt,
}

/// A galaxy coordinate: **decimal metres with a fixed scale of 6**, held as micrometres.
///
/// Every constructor normalises to that scale, so equality and hashing are stable:
/// `1` and `1.000000` are the same value and encode to the same bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct GalaxyDecimal(i128);

impl GalaxyDecimal {
    /// From an exact count of micrometres.
    pub const fn from_micros(micros: i128) -> Self {
        Self(micros)
    }

    /// The exact count of micrometres (scale-6 decimal times `1e6`).
    pub const fn micros(self) -> i128 {
        self.0
    }

    /// Builds from f64 metres, rounding to the micrometre.
    ///
    /// f64 metres are exact enough for a *value* (the decimal then holds what the f64
    /// meant); what f64 cannot do is *accumulate* positions at `1e21 m`, which is the
    /// reason this type exists.
    pub fn from_metres(value: f64) -> Result<Self, CoordError> {
        if !value.is_finite() {
            return Err(CoordError::NonFinite);
        }
        let scaled = value * MICROS_PER_METRE as f64;
        if !scaled.is_finite() || scaled >= i128::MAX as f64 || scaled <= i128::MIN as f64 {
            return Err(CoordError::OutOfRange);
        }
        Ok(Self(scaled.round() as i128))
    }

    /// Parses decimal metres, e.g. `"1000000000000000123456.789"`.
    ///
    /// Exactly what an archive or a test wants to write, and the only path that can
    /// express a value f64 cannot hold. Digits past the sixth decimal place are rejected
    /// rather than silently rounded: a caller that needs rounding should say so by
    /// passing the already-rounded value.
    pub fn parse_metres(text: &str) -> Result<Self, CoordError> {
        let text = text.trim();
        if text.is_empty() {
            return Err(CoordError::Malformed);
        }
        let (sign, rest) = match text.strip_prefix('-') {
            Some(rest) => (-1i128, rest),
            None => (1i128, text.strip_prefix('+').unwrap_or(text)),
        };
        let (whole, fraction) = match rest.split_once('.') {
            Some((whole, fraction)) => (whole, fraction),
            None => (rest, ""),
        };
        if whole.is_empty() && fraction.is_empty() {
            return Err(CoordError::Malformed);
        }
        if !whole.chars().all(|c| c.is_ascii_digit())
            || !fraction.chars().all(|c| c.is_ascii_digit())
        {
            return Err(CoordError::Malformed);
        }
        if fraction.len() > GALAXY_SCALE as usize {
            return Err(CoordError::Malformed);
        }
        let mut micros: i128 = 0;
        for c in whole.chars() {
            micros = micros
                .checked_mul(10)
                .and_then(|v| v.checked_add(c as i128 - '0' as i128))
                .ok_or(CoordError::OutOfRange)?;
        }
        micros = micros
            .checked_mul(MICROS_PER_METRE)
            .ok_or(CoordError::OutOfRange)?;
        let mut scale = MICROS_PER_METRE / 10;
        for c in fraction.chars() {
            micros = micros
                .checked_add((c as i128 - '0' as i128) * scale)
                .ok_or(CoordError::OutOfRange)?;
            scale /= 10;
        }
        Ok(Self(sign * micros))
    }

    /// The value as f64 metres, together with the **absolute** rounding it introduced.
    ///
    /// Returning the error instead of hiding it lets a caller decide whether the runtime
    /// frame is good enough; at `1e21 m` the rounding is around `2.6e5 m`, which is
    /// precisely why the galaxy level stores this type instead.
    pub fn to_metres(self) -> Result<(f64, f64), CoordError> {
        let exact = self.0 as f64 / MICROS_PER_METRE as f64;
        if !exact.is_finite() {
            return Err(CoordError::NotRepresentable);
        }
        // The micrometre value the f64 actually denotes, then the difference to the exact
        // one **in integers** - subtracting two f64s here would cancel to zero, because
        // both would be the same rounded value.
        let represented = (exact * MICROS_PER_METRE as f64).round();
        let represented = represented.clamp(i128::MIN as f64, i128::MAX as f64) as i128;
        let loss = (self.0 - represented).unsigned_abs() as f64 / MICROS_PER_METRE as f64;
        Ok((exact, loss))
    }
}

/// A stored coordinate: the big-number form of one of the four levels that needs it.
///
/// `PartialEq` only (not `Eq`): the `Local` variant carries f64, and two `NaN`s would
/// break the law. Storage never holds a NaN - [`StoredCoord::galaxy_from_position`] and
/// [`GalaxyDecimal::from_metres`] reject non-finite input - so the distinction only shows
/// up in the type.
#[derive(Clone, Debug, PartialEq)]
pub enum StoredCoord {
    /// Universe-domain lattice index (unbounded).
    Domain([BigInt; 3]),
    /// Galaxy origin in decimal metres at [`GALAXY_SCALE`].
    Galaxy([GalaxyDecimal; 3]),
    /// Sector lattice index (unbounded) with the edge exponent of the lattice.
    Sector {
        /// Integer lattice index.
        index: [BigInt; 3],
        /// `edge = 2^edge_exp` metres.
        edge_exp: u32,
    },
    /// A coordinate inside a frame whose scale f64 can carry (barycentre and below).
    Local([f64; 3]),
}

impl StoredCoord {
    /// Stores a galaxy origin from a runtime position.
    pub fn galaxy_from_position(position: Position) -> Result<Self, CoordError> {
        let (x, y, z) = position.xyz();
        Ok(Self::Galaxy([
            GalaxyDecimal::from_metres(x)?,
            GalaxyDecimal::from_metres(y)?,
            GalaxyDecimal::from_metres(z)?,
        ]))
    }

    /// Restores a runtime position, reporting the absolute rounding it cost.
    ///
    /// `Local` is exact (it came from f64); the other three report what their conversion
    /// added, so a caller can refuse a frame that is too coarse for the value.
    pub fn to_position(&self) -> Result<(Position, f64), CoordError> {
        match self {
            Self::Local(xyz) => Ok((Position::new(xyz[0], xyz[1], xyz[2]), 0.0)),
            Self::Galaxy(xyz) => {
                let mut out = [0.0f64; 3];
                let mut loss = 0.0f64;
                for (i, component) in xyz.iter().enumerate() {
                    let (value, l) = component.to_metres()?;
                    out[i] = value;
                    loss = loss.max(l);
                }
                Ok((Position::new(out[0], out[1], out[2]), loss))
            }
            Self::Domain(xyz) => bigint_to_position(xyz),
            Self::Sector { index, edge_exp } => {
                // origin = index * 2^edge_exp: exact while the product fits f64. Beyond
                // that the caller gets an infinite loss instead of a silently rounded
                // coordinate.
                let scale = (2.0f64).powi(*edge_exp as i32);
                if !scale.is_finite() {
                    return Err(CoordError::NotRepresentable);
                }
                let (p, int_loss) = bigint_to_position(index)?;
                let (x, y, z) = p.xyz();
                let scaled = [x * scale, y * scale, z * scale];
                let mut worst = int_loss;
                for (value, original) in scaled.iter().zip([x, y, z]) {
                    if !value.is_finite() {
                        return Err(CoordError::NotRepresentable);
                    }
                    worst = worst.max((value - original * scale).abs());
                }
                Ok((Position::new(scaled[0], scaled[1], scaled[2]), worst))
            }
        }
    }

    /// Appends the encoding to `out`. The same value always produces the same bytes.
    pub fn encode(&self, out: &mut Vec<u8>) {
        match self {
            Self::Local(xyz) => {
                out.push(0);
                for value in xyz {
                    out.extend_from_slice(&value.to_le_bytes());
                }
            }
            Self::Galaxy(xyz) => {
                out.push(1);
                for component in xyz {
                    out.extend_from_slice(&component.micros().to_le_bytes());
                }
            }
            Self::Domain(xyz) => {
                out.push(2);
                for component in xyz {
                    put_bigint(out, component);
                }
            }
            Self::Sector { index, edge_exp } => {
                out.push(3);
                put_varint(out, *edge_exp as u64);
                for component in index {
                    put_bigint(out, component);
                }
            }
        }
    }

    /// Decodes one value written by [`Self::encode`].
    pub fn decode(bytes: &[u8]) -> Result<Self, CoordError> {
        let mut cursor = 0usize;
        let tag = *bytes.get(cursor).ok_or(CoordError::Corrupt)?;
        cursor += 1;
        match tag {
            0 => {
                let mut xyz = [0.0f64; 3];
                for slot in &mut xyz {
                    let end = cursor + 8;
                    let slice = bytes.get(cursor..end).ok_or(CoordError::Corrupt)?;
                    *slot = f64::from_le_bytes(slice.try_into().map_err(|_| CoordError::Corrupt)?);
                    cursor = end;
                }
                Ok(Self::Local(xyz))
            }
            1 => {
                let mut xyz = [GalaxyDecimal::from_micros(0); 3];
                for slot in &mut xyz {
                    let end = cursor + 16;
                    let slice = bytes.get(cursor..end).ok_or(CoordError::Corrupt)?;
                    *slot = GalaxyDecimal::from_micros(i128::from_le_bytes(
                        slice.try_into().map_err(|_| CoordError::Corrupt)?,
                    ));
                    cursor = end;
                }
                Ok(Self::Galaxy(xyz))
            }
            2 => Ok(Self::Domain([
                take_bigint(bytes, &mut cursor)?,
                take_bigint(bytes, &mut cursor)?,
                take_bigint(bytes, &mut cursor)?,
            ])),
            3 => {
                let edge_exp = take_varint(bytes, &mut cursor)?;
                let index = [
                    take_bigint(bytes, &mut cursor)?,
                    take_bigint(bytes, &mut cursor)?,
                    take_bigint(bytes, &mut cursor)?,
                ];
                Ok(Self::Sector {
                    index,
                    edge_exp: u32::try_from(edge_exp).map_err(|_| CoordError::Corrupt)?,
                })
            }
            _ => Err(CoordError::Corrupt),
        }
    }
}

fn bigint_to_position(xyz: &[BigInt; 3]) -> Result<(Position, f64), CoordError> {
    let mut out = [0.0f64; 3];
    let mut loss = 0.0f64;
    for (i, component) in xyz.iter().enumerate() {
        let value = component.to_f64().ok_or(CoordError::NotRepresentable)?;
        if !value.is_finite() {
            return Err(CoordError::NotRepresentable);
        }
        // Anything beyond 2^53 cannot round-trip through f64: report it rather than
        // letting a lattice index quietly change meaning.
        if component.abs() > BigInt::from(1u64 << 53) {
            loss = f64::INFINITY;
        }
        out[i] = value;
    }
    Ok((Position::new(out[0], out[1], out[2]), loss))
}

/// Length-prefixed little-endian two's complement: exact for any size, deterministic.
fn put_bigint(out: &mut Vec<u8>, value: &BigInt) {
    let bytes = value.to_signed_bytes_le();
    put_varint(out, bytes.len() as u64);
    out.extend_from_slice(&bytes);
}

fn take_bigint(bytes: &[u8], cursor: &mut usize) -> Result<BigInt, CoordError> {
    let len = take_varint(bytes, cursor)? as usize;
    let end = cursor.checked_add(len).ok_or(CoordError::Corrupt)?;
    let slice = bytes.get(*cursor..end).ok_or(CoordError::Corrupt)?;
    *cursor = end;
    if slice.is_empty() {
        return Ok(BigInt::zero());
    }
    Ok(BigInt::from_signed_bytes_le(slice))
}

fn put_varint(out: &mut Vec<u8>, mut value: u64) {
    while value >= 0x80 {
        out.push((value as u8) | 0x80);
        value >>= 7;
    }
    out.push(value as u8);
}

fn take_varint(bytes: &[u8], cursor: &mut usize) -> Result<u64, CoordError> {
    let mut value = 0u64;
    let mut shift = 0u32;
    loop {
        let byte = *bytes.get(*cursor).ok_or(CoordError::Corrupt)?;
        *cursor += 1;
        value |= ((byte & 0x7F) as u64) << shift;
        if byte & 0x80 == 0 {
            return Ok(value);
        }
        shift += 7;
        if shift >= 64 {
            return Err(CoordError::Corrupt);
        }
    }
}
