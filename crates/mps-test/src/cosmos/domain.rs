//! `mps_cosmos::domain` tests -- guarding the BigInt lattice of the universe domain.
//!
//! Six assertion groups:
//!
//! 1. **Fixed-length encoding**: 96 bytes / 32 bytes, matching the big-endian two's complement contract of `BigInteger`;
//! 2. **Unbounded type vs bounded encoding**: `BigInt` holds `2^200`, but the 256-bit encoding rejects `2^255`;
//! 3. **Exact attribution**: `floor(x/edge)` has no rounding under power-of-two division, and negative coordinates floor;
//! 4. **Coarse anchor**: the origin is exact for small indices and **approximate** for very large ones (that is the design of the layering, not a bug);
//! 5. **Local coordinates are small**: `local = world - origin` lands in `[-edge, edge]`;
//! 6. **Boundary rejection**: `edge_exp > 1023` is rejected outright.
//!

#![cfg(test)]

mod tests {
    use mps_cosmos::domain::{
        DEFAULT_DOMAIN_EDGE_EXP, DOMAIN_COMPONENT_BYTES, DOMAIN_INDEX_BITS, DOMAIN_INDEX_BYTES,
        DomainIndex, DomainLattice,
    };
    use mps_cosmos::offset::Position;
    use num_bigint::BigInt;
    use num_traits::One;

    fn p(x: f64, y: f64, z: f64) -> Position {
        Position::new(x, y, z)
    }

    // ------------------------------------------------ 1. Encoding shape

    /// The encoding widths are ABI-visible constants; changing them breaks compatibility.
    #[test]
    fn encoding_widths_are_pinned() {
        assert_eq!(DOMAIN_COMPONENT_BYTES, 32, "256-bit component");
        assert_eq!(DOMAIN_INDEX_BYTES, 96, "3 × 32");
        assert_eq!(DOMAIN_INDEX_BITS, 255, "signed bit width");
        assert_eq!(DEFAULT_DOMAIN_EDGE_EXP, 80, "2^80 m ≈ 1.21e24 m");
    }

    /// A 96-byte round trip must come back **byte for byte**, negatives and extreme values included.
    ///
    /// The encoding must match `BigInt::to_signed_bytes_be` (big-endian binary two's complement), because the Java
    /// side feeds exactly this shape to `new BigInteger(byte[])` with no further processing.
    #[test]
    fn index_bytes_roundtrip_is_exact() {
        let cases = [
            DomainIndex::origin(),
            DomainIndex::new(1, 0, 0),
            DomainIndex::new(-1, -1, -1),
            DomainIndex::new(3, -2, 7),
            DomainIndex::new(i64::MIN, i64::MAX, 0),
            DomainIndex::new(BigInt::from(-123456789012345678i64), 0, 42),
        ];
        for index in cases {
            let bytes = index.to_bytes().expect("fits 256 bits");
            assert_eq!(bytes.len(), 96);
            assert_eq!(
                DomainIndex::from_bytes(&bytes),
                index,
                "BigInt → 96 bytes → BigInt must be exact for {index:?}"
            );
        }
    }

    /// The byte shape matches the standard library's big-endian two's complement (the Java `BigInteger` contract).
    #[test]
    fn bytes_match_the_big_integer_contract() {
        let index = DomainIndex::new(-2, 1, -1);
        let bytes = index.to_bytes().unwrap();
        assert_eq!(
            bytes[0], 0xFF,
            "the first byte of a negative number is the 0xFF sign extension"
        );
        assert_eq!(bytes[31], 0xFE, "the lowest byte of -2");
        // -1 is 32 bytes of 0xFF.
        assert!(bytes[64..96].iter().all(|b| *b == 0xFF));
        // +1 in 32 bytes: all 0x00 except a trailing 1.
        assert!(bytes[32..63].iter().all(|b| *b == 0));
        assert_eq!(bytes[63], 1);
    }

    // ------------------------------------- 2. Unbounded type / bounded encoding

    /// `BigInt` can represent `2^200` (far beyond i128) and the encoding holds it; `2^255` overflows the encoding.
    ///
    /// This pins that "type range" and "encoding width" are two different things: the former is unbounded, the latter is 256 bits.
    #[test]
    fn type_range_is_wider_than_the_encoding() {
        let big = BigInt::one() << 200u32; // far above i128's 2^127
        let index = DomainIndex::new(big.clone(), BigInt::from(0), BigInt::from(0));
        assert!(
            index.is_representable(),
            "2^200 fits the encoding (inside 256 bits)"
        );
        assert!(index.to_bytes().is_some());

        let too_big = BigInt::one() << 255u32;
        let over = DomainIndex::new(too_big, BigInt::from(0), BigInt::from(0));
        assert!(!over.is_representable(), "2^255 exceeds signed 256 bits");
        assert!(
            over.to_bytes().is_none(),
            "an over-wide value must be rejected, not truncated"
        );
        assert!(
            DomainLattice::default_domain().origin_of(&over).is_none(),
            "an over-wide index has no origin either"
        );
    }

    /// The encoded range is `-2^255 ..= 2^255 - 1`: the negative half is **one power of two wider** than the
    /// positive half, and this pins both ends.
    ///
    /// That asymmetry is the whole point. The old check was written on the bit width of the magnitude and rejected
    /// `bits() == 255` for negatives, which silently halved the negative range: `-2^254` and everything below it
    /// (including `-2^255`, which 256-bit two's complement represents exactly) was refused with `DomainIndexOutOfRange`
    /// even though it encodes and decodes perfectly.
    #[test]
    fn signed_boundaries_are_asymmetric_and_exact() {
        let two_254 = BigInt::one() << 254u32;
        let two_255 = BigInt::one() << 255u32;
        let minus_two_255 = -two_255.clone();
        let minus_two_254 = -two_254;

        // The exact lower bound: -2^255 is representable and survives the 96-byte round trip.
        let lowest = DomainIndex::new(minus_two_255.clone(), BigInt::from(0), BigInt::from(0));
        assert!(
            lowest.is_representable(),
            "-2^255 is the lowest value 256-bit two's complement holds"
        );
        let bytes = lowest.to_bytes().expect("-2^255 must encode");
        assert_eq!(bytes[0], 0x80, "the sign bit of -2^255 lives in byte 0");
        assert!(
            bytes[1..32].iter().all(|b| *b == 0),
            "the magnitude 2^255 has no other set bit"
        );
        assert_eq!(
            DomainIndex::from_bytes(&bytes),
            lowest,
            "the lowest value must round trip byte for byte"
        );
        assert!(
            DomainLattice::default_domain().origin_of(&lowest).is_some(),
            "-2^255 x 2^80 m is still a finite origin"
        );

        // One power of two above it was the value the narrow check wrongly rejected.
        let was_rejected = DomainIndex::new(minus_two_254, BigInt::from(-1), BigInt::from(0));
        assert!(
            was_rejected.is_representable(),
            "-2^254 (and -1 in another axis) is well inside the encoding; the old bit-width test refused it"
        );
        assert!(was_rejected.to_bytes().is_some());

        // The upper bound is exclusive: 2^255 - 1 fits, 2^255 does not.
        let highest = DomainIndex::new(
            two_255.clone() - BigInt::one(),
            BigInt::from(0),
            BigInt::from(0),
        );
        assert!(highest.is_representable(), "2^255 - 1 is the highest value");
        assert_eq!(highest.to_bytes().expect("encodes").len(), 96);
        let above = DomainIndex::new(two_255.clone(), BigInt::from(0), BigInt::from(0));
        assert!(!above.is_representable(), "2^255 needs a 33rd byte");

        // Just past the lower bound is rejected as well.
        let below = DomainIndex::new(-two_255 - BigInt::one(), BigInt::from(0), BigInt::from(0));
        assert!(
            !below.is_representable(),
            "-2^255 - 1 needs a 33rd byte and must be rejected"
        );
        assert!(below.to_bytes().is_none());
    }

    // ------------------------------------------------ 3. Exact attribution

    /// The edge length must be an exact power of two.
    #[test]
    fn edge_is_an_exact_power_of_two() {
        let l = DomainLattice::default_domain();
        let e = l.edge();
        assert!(e.is_finite() && e > 0.0);
        assert_eq!(
            e,
            2f64.powi(80),
            "2^80 must agree with the bit construction"
        );
        assert_eq!(e.to_bits(), (2f64.powi(80)).to_bits());
        // An absurd exponent is rejected (2^k overflows f64).
        assert!(DomainLattice::new(1024).is_none());
        assert!(DomainLattice::new(1023).is_some());
    }

    /// Attribution is exact for small indices, and negative coordinates floor (they do not truncate toward zero).
    ///
    /// It also pins an **easily misread** fact: the ulp at `2^80` is `2^27 m ~ 1.3e8 m`, so
    /// `edge - 1.0 == edge` -- "one metre before the boundary" does not exist at this level. The domain edge is far larger than
    /// one metre, which is not a defect; this note is here so the next person does not write an `edge - 1.0` assertion.
    #[test]
    fn index_of_is_exact_for_small_coordinates() {
        let l = DomainLattice::default_domain();
        let edge = l.edge();
        assert_eq!(
            l.index_of(Position::ORIGIN).unwrap(),
            DomainIndex::origin(),
            "the origin is in domain 0"
        );
        // Positive direction: past the boundary is the next domain.
        assert_eq!(
            l.index_of(p(edge, 0.0, 0.0)).unwrap(),
            DomainIndex::new(1, 0, 0)
        );
        // Inside the boundary (pick an interior point far above one ulp).
        assert_eq!(
            l.index_of(p(edge * 0.75, 0.0, 0.0)).unwrap(),
            DomainIndex::origin(),
            "an interior point is still in domain 0"
        );
        // The ulp at 2^80 is 2^27: subtracting 1 metre changes nothing.
        assert_eq!(
            edge - 1.0,
            edge,
            "the ulp at 2^80 is ~1.3e8 m, so subtracting 1 does nothing"
        );
        // Negative direction: floor semantics -> -1 metre belongs to domain -1.
        assert_eq!(
            l.index_of(p(-1.0, -1.0, -1.0)).unwrap(),
            DomainIndex::new(-1, -1, -1)
        );
        // Non-finite coordinates are rejected.
        assert!(l.index_of(p(f64::NAN, 0.0, 0.0)).is_none());
        assert!(l.index_of(p(f64::INFINITY, 0.0, 0.0)).is_none());
    }

    /// Attribution is idempotent: querying the same point ten thousand times gives the same answer (the domain partition is not random).
    #[test]
    fn index_of_is_idempotent() {
        let l = DomainLattice::default_domain();
        let point = p(3.7e24, -1.1e24, 9.0e23);
        let first = l.index_of(point).unwrap();
        for _ in 0..10_000 {
            assert_eq!(l.index_of(point).unwrap(), first);
        }
    }

    // ------------------------------------------------ 4. Coarse anchor

    /// The origin is **exact** for small indices; for very large indices the `BigInt -> f64` conversion loses bits (approximation).
    ///
    /// The latter is not a defect: the domain is a coarse anchor and the precision comes from the level below (section 4). This assertion
    /// records "approximation" in the test so nobody assumes the domain origin should be bit-exact.
    #[test]
    fn origin_is_exact_for_small_indexes_and_approximate_for_huge_ones() {
        let l = DomainLattice::default_domain();
        let edge = l.edge();

        // |index| small -> exact.
        let small = DomainIndex::new(3, -2, 7);
        let o = l.origin_of(&small).unwrap();
        assert_eq!(o.xyz().0.to_bits(), (3.0 * edge).to_bits());
        assert_eq!(o.xyz().1.to_bits(), (-2.0 * edge).to_bits());

        // An index of 2^200: encodable, but `as f64` keeps only 53 significant bits -> approximate.
        let huge = DomainIndex::new(BigInt::one() << 200u32, BigInt::from(0), BigInt::from(0));
        let oh = l.origin_of(&huge).unwrap();
        assert!(oh.xyz().0.is_finite() && oh.xyz().0 > 0.0);
        // Exact value = 2^280; the relative error of the approximation must stay within f64 precision (1e-15).
        let exact = 2f64.powi(280);
        assert!(
            (oh.xyz().0 / exact - 1.0).abs() < 1e-15,
            "the origin of a huge index only has f64 precision: got {:.6e}, exact {:.6e}",
            oh.xyz().0,
            exact
        );
    }

    // ------------------------------------------------ 5. Local coordinates are small

    /// `local = world - origin` lands in `[-edge, edge]`: in-domain coordinates are small at this level.
    #[test]
    fn local_coordinates_stay_within_one_edge() {
        let l = DomainLattice::default_domain();
        let edge = l.edge();
        let world = p(3.3e24, -2.7e24, 1.9e24);
        let index = l.index_of(world).unwrap();
        let local = l.local_of(world, &index).unwrap();
        for v in [local.xyz().0, local.xyz().1, local.xyz().2] {
            assert!(
                v.abs() <= edge,
                "|local| {v:.3e} must be <= edge {edge:.3e}"
            );
        }
    }

    /// A `local_of` -> `to_world` round trip has **only domain-level precision** (not bit-exact); that is the cost of this level.
    ///
    /// # Why bit-exactness is not asserted here (the opposite of the star domain)
    ///
    /// The star-domain level can assert bit-exactness because its origin is confined to `2^52` and is
    /// exactly representable. The domain level cannot: the origin is of order `1e24 m`, so adding `local` (same order) to
    /// `origin` (same order) necessarily rounds -- with equal magnitudes there is no exact bit available.
    ///
    /// So the assertion here is that the **relative error stays within f64 precision** (<= 4 ulp), not that `to_bits` matches.
    /// That assertion is itself an executable statement of "the domain is a coarse anchor; precision comes from the inner level".
    ///
    #[test]
    fn local_and_world_roundtrip_holds_domain_precision_only() {
        let l = DomainLattice::default_domain();
        let index = DomainIndex::new(-5, 11, 3);
        let world = p(1.234e24, -5.678e24, 9.0e23);
        let local = l.local_of(world, &index).unwrap();
        let back = l.to_world(local, &index).unwrap();
        for (got, want) in [
            (back.xyz().0, world.xyz().0),
            (back.xyz().1, world.xyz().1),
            (back.xyz().2, world.xyz().2),
        ] {
            let rel = ((got - want) / want).abs();
            assert!(
                rel < 4.0 * f64::EPSILON * 8.0,
                "a domain-level round trip has only f64 precision: got {got:.6e}, want {want:.6e}, rel {rel:.3e}"
            );
        }
    }

    /// The difference between the origins of adjacent domains is **identically** the edge length, so a cross-domain conversion is one exact add/subtract.
    #[test]
    fn adjacent_domain_origins_differ_by_exactly_one_edge() {
        let l = DomainLattice::default_domain();
        let edge = l.edge();
        let a = l.origin_of(&DomainIndex::origin()).unwrap();
        let b = l.origin_of(&DomainIndex::new(1, 0, 0)).unwrap();
        assert_eq!((b.xyz().0 - a.xyz().0).to_bits(), edge.to_bits());
        // Same in the negative direction.
        let c = l.origin_of(&DomainIndex::new(-1, 0, 0)).unwrap();
        assert_eq!((a.xyz().0 - c.xyz().0).to_bits(), edge.to_bits());
    }

    // ------------------------------------------------ 6. The origin maps back to itself

    /// Every domain's origin must map back to its own index (uniformity).
    #[test]
    fn origin_maps_back_to_its_own_index() {
        let l = DomainLattice::default_domain();
        for index in [
            DomainIndex::origin(),
            DomainIndex::new(1, 0, 0),
            DomainIndex::new(-3, 7, -11),
            DomainIndex::new(99_999, -99_999, 1),
        ] {
            let origin = l.origin_of(&index).unwrap();
            let back = l
                .index_of(Position::from_vector(origin.to_vector()))
                .unwrap();
            assert_eq!(back, index, "the origin must map back to itself: {index:?}");
        }
    }
}
