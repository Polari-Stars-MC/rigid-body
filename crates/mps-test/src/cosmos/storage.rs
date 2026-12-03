//! Test mirror for `mps_cosmos::storage` (mirrors `crates/mps-cosmos/src/storage.rs`).
//!
//! These tests pin the two properties the module exists for: a galaxy coordinate keeps
//! detail that f64 cannot, and a sector index that no longer fits the runtime lattice still
//! round-trips exactly - both through an encoding that is byte-stable.

#[cfg(test)]
mod tests {
    use num_bigint::BigInt;

    use mps_cosmos::offset::Position;
    use mps_cosmos::storage::{CoordError, GALAXY_SCALE, GalaxyDecimal, StoredCoord};

    /// A decimal and its scale-padded spelling must be the *same value* and the same bytes.
    ///
    /// This is what makes a coordinate usable as a hash key: if `1` and `1.000000` encoded
    /// differently, the same point would land in two buckets.
    #[test]
    fn galaxy_decimal_normalises_the_scale() {
        let plain = GalaxyDecimal::parse_metres("1").expect("valid decimal");
        let padded = GalaxyDecimal::parse_metres("1.000000").expect("valid decimal");
        assert_eq!(plain, padded);
        assert_eq!(plain.micros(), 1_000_000, "scale 6 means micrometres");

        // Digits past the fixed scale are rejected rather than silently rounded: the
        // caller has to decide, because rounding is a policy.
        assert_eq!(
            GalaxyDecimal::parse_metres("1.0000004").unwrap_err(),
            CoordError::Malformed
        );

        let mut a = Vec::new();
        let mut b = Vec::new();
        StoredCoord::Galaxy([plain, plain, plain]).encode(&mut a);
        StoredCoord::Galaxy([padded, padded, padded]).encode(&mut b);
        assert_eq!(a, b, "the same value must encode to the same bytes");
    }

    /// The headline number: at 1e21 m, f64 loses hundreds of kilometres; the stored
    /// decimal keeps the offset, and restoring reports what f64 had to give up.
    #[test]
    fn galaxy_coordinate_keeps_detail_that_f64_loses() {
        // 1e21 m + 123 456.789 m: the offset is below half an f64 ulp (2^18 m).
        let text = "1000000000000000123456.789";
        let exact = GalaxyDecimal::parse_metres(text).expect("valid decimal");

        let stored = StoredCoord::Galaxy([
            exact,
            GalaxyDecimal::from_micros(0),
            GalaxyDecimal::from_micros(0),
        ]);
        let mut bytes = Vec::new();
        stored.encode(&mut bytes);
        let restored = StoredCoord::decode(&bytes).expect("round trip");
        assert_eq!(restored, stored, "the decimal must survive the encoding");

        // Restoring to f64 reports the cost rather than pretending it was free.
        let (position, loss) = restored.to_position().expect("representable");
        assert!(position.xyz().0.is_finite());
        assert!(
            loss > 1.0e4,
            "the reported loss must be the f64 grid step at 1e21 m, got {loss:e}"
        );
        assert_eq!(GALAXY_SCALE, 6);

        // f64 on the same value: the micrometre-scale tail is gone entirely.
        let as_f64 = position.xyz().0;
        let round_tripped =
            GalaxyDecimal::from_metres(as_f64).expect("finite position is representable");
        assert_ne!(
            round_tripped, exact,
            "f64 cannot carry the value back, which is why it is not the storage type"
        );
    }

    /// A sector index far outside the runtime lattice still round-trips: storage is what
    /// makes "this sector exists" expressible even when its f64 origin cannot be used.
    #[test]
    fn sector_index_beyond_i128_round_trips() {
        let big = BigInt::from(1u8) << 100u32;
        let stored = StoredCoord::Sector {
            index: [big.clone(), -big.clone(), BigInt::from(0)],
            edge_exp: 53,
        };
        let mut bytes = Vec::new();
        stored.encode(&mut bytes);
        let restored = StoredCoord::decode(&bytes).expect("round trip");
        assert_eq!(restored, stored);

        // Restoring to f64 succeeds but reports that it cannot be exact.
        let (_position, loss) = restored.to_position().expect("finite");
        assert!(
            loss.is_infinite(),
            "a 2^100 index must not look exact, got loss {loss}"
        );
    }

    /// The local variant is bit-exact: it came from f64 and goes back to f64.
    #[test]
    fn local_round_trips_bit_exactly() {
        let position = Position::new(1.5e11, -2.25e3, 7.0);
        let (x, y, z) = position.xyz();
        let stored = StoredCoord::Local([x, y, z]);
        let mut bytes = Vec::new();
        stored.encode(&mut bytes);
        let (restored, loss) = StoredCoord::decode(&bytes)
            .expect("round trip")
            .to_position()
            .expect("representable");
        assert_eq!(restored.xyz().0.to_bits(), position.xyz().0.to_bits());
        assert_eq!(restored.xyz().1.to_bits(), position.xyz().1.to_bits());
        assert_eq!(restored.xyz().2.to_bits(), position.xyz().2.to_bits());
        assert_eq!(loss, 0.0);
    }

    /// Truncated or unknown input is an error, never a half-decoded coordinate.
    #[test]
    fn corrupt_bytes_are_rejected() {
        assert_eq!(StoredCoord::decode(&[]).unwrap_err(), CoordError::Corrupt);
        assert_eq!(StoredCoord::decode(&[9]).unwrap_err(), CoordError::Corrupt);
        // Tag 1 (galaxy) with a truncated payload.
        assert_eq!(
            StoredCoord::decode(&[1, 0, 0]).unwrap_err(),
            CoordError::Corrupt
        );

        // A non-finite value is not a coordinate.
        assert_eq!(
            GalaxyDecimal::from_metres(f64::NAN).unwrap_err(),
            CoordError::NonFinite
        );
        assert_eq!(
            GalaxyDecimal::parse_metres("not a number").unwrap_err(),
            CoordError::Malformed
        );
    }
}
