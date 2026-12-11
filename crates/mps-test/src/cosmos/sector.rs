//! `mps_cosmos::sector` tests -- guarding the exactness of the sector **i64 uniform lattice**.
//!
//! This group pins three **exactness** properties (not "the error is negligible"):
//!
//! 1. **Exact attribution**: the division in `floor(x / edge)` is a power-of-two scaling with no rounding; a point on the boundary
//!    belongs to exactly one sector, and repeated queries do not wobble.
//! 2. **Exact origins**: `index as f64 * edge` is bit-exact within `2^52`, and the difference between adjacent sector origins
//!    is **identically** the edge length (not "approximately").
//! 3. **Exact round trip**: galactic coordinate -> sector-local -> galactic coordinate keeps `to_bits` identical.
//!
//! It also pins the boundaries: a non-power-of-two edge, an out-of-range index and a non-finite coordinate must all be rejected --
//! those are the branches where "exactness is lost", and accepting them silently would corrupt the whole chain at a magnitude where it must not be wrong.
//!

#[cfg(test)]
mod tests {
    use mps_cosmos::offset::Position;
    use mps_cosmos::sector::{
        DEFAULT_SECTOR_EDGE_EXP, MAX_SECTOR_INDEX, SectorIndex, SectorLattice,
    };

    fn p(x: f64, y: f64, z: f64) -> Position {
        Position::new(x, y, z)
    }

    // --------------------------------------------------- 1. The edge is an exact power of two

    #[test]
    fn edge_is_an_exact_power_of_two() {
        let l = SectorLattice::default_ly();
        assert_eq!(l.edge_exp(), DEFAULT_SECTOR_EDGE_EXP);
        // `2^53` is exactly representable: the mantissa is all zeros and the exponent is 1023+53.
        assert_eq!(l.edge(), 2f64.powi(53));
        assert_eq!(l.edge().to_bits(), 0x4340_0000_0000_0000);

        // Another exponent is exact too.
        let small = SectorLattice::new(40).unwrap();
        assert_eq!(small.edge(), 2f64.powi(40));
        assert_eq!(small.edge().to_bits(), 0x4270_0000_0000_0000);
    }

    #[test]
    fn absurd_edge_exponent_is_rejected() {
        assert!(SectorLattice::new(1023).is_some(), "2^1023 is finite");
        assert!(
            SectorLattice::new(1024).is_none(),
            "2^1024 overflows f64 — reject instead of returning inf"
        );
    }

    // -------------------------------------------------------- 2. Exact attribution

    /// A point on the boundary belongs to exactly one sector, and **never switches sector because of floating-point wobble**.
    ///
    /// That is the whole point of the i64 system: the sector number is an integer and `x/edge` is a power-of-two scaling,
    /// so "which sector holds this point" is an exact decision, not an approximate one.
    #[test]
    fn sector_assignment_is_exact_at_boundaries() {
        let l = SectorLattice::default_ly();
        let edge = l.edge();

        // The origin.
        assert_eq!(l.index_of(p(0.0, 0.0, 0.0)), Some(SectorIndex::ORIGIN));
        // Exactly on the boundary -> belongs to the **next** sector (floor semantics).
        assert_eq!(
            l.index_of(p(edge, 0.0, 0.0)),
            Some(SectorIndex::new(1, 0, 0))
        );
        // One minimal representable step before the boundary -> still the previous sector.
        let just_below = edge - edge * f64::EPSILON / 2.0;
        assert_eq!(
            l.index_of(p(just_below, 0.0, 0.0)),
            Some(SectorIndex::new(0, 0, 0)),
            "a point one half-ulp below the boundary must stay in sector 0"
        );
        // Negative direction: -1 metre lands in sector -1 (floor, not trunc).
        assert_eq!(
            l.index_of(p(-1.0, -1.0, -1.0)),
            Some(SectorIndex::new(-1, -1, -1)),
            "floor semantics: negative coordinates must round down, not toward zero"
        );
        assert_eq!(
            l.index_of(p(-edge, 0.0, 0.0)),
            Some(SectorIndex::new(-1, 0, 0))
        );
    }

    /// Attribution is idempotent: querying the same point ten thousand times yields the same index (no hidden state, no wobble).
    #[test]
    fn assignment_is_idempotent() {
        let l = SectorLattice::default_ly();
        let point = p(1.2345e18, -6.7e17, 8.9e16);
        let first = l.index_of(point).unwrap();
        for _ in 0..10_000 {
            assert_eq!(l.index_of(point), Some(first));
        }
    }

    #[test]
    fn non_finite_and_out_of_range_are_rejected() {
        let l = SectorLattice::default_ly();
        assert_eq!(l.index_of(p(f64::NAN, 0.0, 0.0)), None);
        assert_eq!(l.index_of(p(f64::INFINITY, 0.0, 0.0)), None);
        // Index above 2^52: the sector cannot hold it and the galaxy frame should carry it directly.
        assert_eq!(l.index_of(p(1e300, 0.0, 0.0)), None);
        // Just past the boundary: (MAX+1) * edge.
        let over = (MAX_SECTOR_INDEX as f64 + 1.0) * l.edge();
        assert_eq!(l.index_of(p(over, 0.0, 0.0)), None);
    }

    // -------------------------------------------------------- 3. Exact origins

    /// The difference between adjacent sector origins is **identically** the edge length -- bit-exact, not approximate.
    #[test]
    fn adjacent_sector_origins_differ_by_exactly_one_edge() {
        let l = SectorLattice::default_ly();
        let edge = l.edge();
        for (a, b) in [
            (SectorIndex::new(0, 0, 0), SectorIndex::new(1, 0, 0)),
            (SectorIndex::new(1, 0, 0), SectorIndex::new(2, 0, 0)),
            (SectorIndex::new(-1, 0, 0), SectorIndex::new(0, 0, 0)),
            (
                SectorIndex::new(12345, -678, 9),
                SectorIndex::new(12346, -678, 9),
            ),
        ] {
            let oa = l.origin_of(a).unwrap();
            let ob = l.origin_of(b).unwrap();
            let dx = ob.xyz().0 - oa.xyz().0;
            assert_eq!(
                dx.to_bits(),
                edge.to_bits(),
                "adjacent sector origins must differ by exactly edge ({a:?} → {b:?})"
            );
        }
    }

    /// The origin itself is bit-exact: `index x 2^k` equals the result of scaling directly by `2^k`.
    #[test]
    fn sector_origin_is_exactly_representable() {
        let l = SectorLattice::default_ly();
        let edge = l.edge();
        for i in [0i128, 1, -1, 7, -7, 1_000_000, -1_000_000, MAX_SECTOR_INDEX] {
            let origin = l.origin_of(SectorIndex::new(i, 0, 0)).unwrap();
            // Exact scaling: the mantissa is untouched, only the exponent moves.
            assert_eq!(
                origin.xyz().0.to_bits(),
                ((i as f64) * edge).to_bits(),
                "index {i} must scale exactly"
            );
        }
    }

    #[test]
    fn out_of_range_index_is_rejected() {
        let l = SectorLattice::default_ly();
        assert!(
            l.origin_of(SectorIndex::new(MAX_SECTOR_INDEX, 0, 0))
                .is_some(),
            "the documented bound itself is representable"
        );
        assert_eq!(
            l.origin_of(SectorIndex::new(MAX_SECTOR_INDEX + 1, 0, 0)),
            None,
            "past the bound the origin is no longer exact— reject, don't approximate"
        );
        assert!(!SectorIndex::new(i128::MIN, 0, 0).is_representable());
        // The i128 type range is far wider than the exact radius: 2^100 fits but is not exact.
        assert!(!SectorIndex::new(1i128 << 100, 0, 0).is_representable());
    }

    /// The product can overflow even when the index itself is inside the exactness radius:
    /// `2^52 x 2^1023` is `inf`, so `origin_of` must refuse (the domain twin does the same).
    /// An `inf` origin would poison every later addition at this magnitude.
    #[test]
    fn origin_refuses_an_overflowing_product() {
        let steep = SectorLattice::new(1023).expect("a legal edge exponent");
        // A small index at the steep exponent is still a finite, exact origin.
        assert!(
            steep.origin_of(SectorIndex::new(1, 0, 0)).is_some(),
            "1 x 2^1023 is finite"
        );
        assert_eq!(
            steep.origin_of(SectorIndex::new(MAX_SECTOR_INDEX, 0, 0)),
            None,
            "2^52 x 2^1023 overflows f64 - refuse instead of returning inf"
        );
        assert_eq!(
            steep.origin_of(SectorIndex::new(-MAX_SECTOR_INDEX, 0, 0)),
            None,
            "the negative side overflows to -inf"
        );
        // One component overflowing is enough to refuse the whole origin.
        assert_eq!(
            steep.origin_of(SectorIndex::new(1, MAX_SECTOR_INDEX, -1)),
            None,
            "a single non-finite component poisons the origin - refuse the whole triple"
        );
    }

    // ------------------------------------------------------ 4. Bit-exact round trip

    /// Galactic coordinate -> sector-local -> galactic coordinate: `to_bits` identical.
    ///
    /// This is direct evidence that "in-sector coordinates are small at this level and the conversion loses no information".
    #[test]
    fn galaxy_to_local_roundtrip_is_bit_identical() {
        let l = SectorLattice::default_ly();
        for point in [
            p(0.0, 0.0, 0.0),
            p(1.0, -1.0, 1.0),
            p(3.7e18, -8.25e17, 4.5e16),
            p(-9.9e18, 1.1e17, -2.2e16),
        ] {
            let index = l.index_of(point).unwrap();
            let local = l.local_of(point, index).unwrap();
            let back = l.to_galaxy(local, index).unwrap();
            for (a, b) in [
                (point.xyz().0, back.xyz().0),
                (point.xyz().1, back.xyz().1),
                (point.xyz().2, back.xyz().2),
            ] {
                assert_eq!(
                    a.to_bits(),
                    b.to_bits(),
                    "galaxy→local→galaxy must be bit-exact at {point:?} (sector {index:?})"
                );
            }
            // The local coordinate must land in `[0, edge)`: exactly what "small at this level" means.
            assert!(
                local.xyz().0.abs() <= l.edge(),
                "local coordinate must stay within one edge"
            );
        }
    }

    /// Magnitude of local coordinates: |local| < edge, so the relative precision is `1e-16 x edge`,
    /// not `1e-16 x galactic scale`. This quantifies "uniform partitioning preserves precision".
    #[test]
    fn local_coordinates_stay_within_one_edge() {
        let l = SectorLattice::default_ly();
        let edge = l.edge();
        // A point at the galactic edge, 1e21 m.
        let far = p(1.0e21, -5.0e20, 2.5e20);
        let index = l.index_of(far).unwrap();
        let local = l.local_of(far, index).unwrap();
        for v in [local.xyz().0, local.xyz().1, local.xyz().2] {
            assert!(
                v.abs() < edge,
                "local magnitude {v:.3e} must be below one edge {edge:.3e}"
            );
        }
        // Index magnitude check: 1e21 / 2^53 ~ 1.1e5, comfortably inside 2^52.
        assert!(index.x.unsigned_abs() < 1_000_000);
    }

    /// Uniformity: for any two adjacent sectors, `index_of(origin)` must return the index itself.
    #[test]
    fn origin_maps_back_to_its_own_index() {
        let l = SectorLattice::default_ly();
        for index in [
            SectorIndex::ORIGIN,
            SectorIndex::new(1, 0, 0),
            SectorIndex::new(-3, 7, -11),
            SectorIndex::new(99_999, -99_999, 1),
        ] {
            let origin = l.origin_of(index).unwrap();
            let back = l
                .index_of(Position::from_vector(origin.to_vector()))
                .unwrap();
            assert_eq!(back, index, "origin of {index:?} must map back to itself");
        }
    }

    // ------------------------------------- 5. i128 <-> 16-byte big-endian two's complement (cross-language)

    /// A 48-byte encode/decode round trip: **negatives, extremes and zero** all come back byte for byte.
    ///
    /// This shape is for Java `new BigInteger(byte[])` (big-endian binary two's complement), so the encoding
    /// must match the standard library's `to_be_bytes`; it must not invent its own length or padding rules.
    #[test]
    fn index_bytes_roundtrip_is_exact() {
        for index in [
            SectorIndex::ORIGIN,
            SectorIndex::new(1, 0, 0),
            SectorIndex::new(-1, -1, -1),
            SectorIndex::new(i128::MIN, i128::MAX, 0),
            SectorIndex::new(-(1i128 << 100), 1i128 << 100, -(1i128 << 63)),
            SectorIndex::new(99_999, -99_999, 7),
        ] {
            let bytes = index.to_bytes();
            assert_eq!(bytes.len(), 48, "3 components × 16 bytes");
            assert_eq!(
                SectorIndex::from_bytes(&bytes),
                index,
                "i128 → bytes → i128 must be exact for {index:?}"
            );
        }
    }

    /// The byte shape matches `i128::to_be_bytes` byte for byte (Java's BigInteger contract).
    #[test]
    fn index_bytes_match_the_big_integer_contract() {
        let index = SectorIndex::new(-2, 1, -1);
        let bytes = index.to_bytes();
        assert_eq!(&bytes[0..16], &(-2i128).to_be_bytes(), "x = -2");
        assert_eq!(&bytes[16..32], &1i128.to_be_bytes(), "y = 1");
        assert_eq!(&bytes[32..48], &(-1i128).to_be_bytes(), "z = -1");
        // Big-endian: the first byte of a negative number must be 0xFF (sign extension), not 0x00.
        assert_eq!(bytes[0], 0xFF, "big-endian two's complement sign byte");
        assert_eq!(bytes[32], 0xFF);
        // -1 is 16 bytes of 0xFF.
        assert!(bytes[32..48].iter().all(|b| *b == 0xFF));
    }

    /// The **type range** of `i128` is far wider than the **exact radius**: these two must be kept apart.
    ///
    /// `i128` can hold `2^100`, but the origin is no longer exact -> `origin_of` refuses.
    #[test]
    fn type_range_is_wider_than_the_exact_radius() {
        assert!(!SectorIndex::new(1i128 << 100, 0, 0).is_representable());
        assert!(
            SectorIndex::new(MAX_SECTOR_INDEX, 0, 0).is_representable(),
            "the documented exact radius itself is fine"
        );
        // A value i128 can construct, and the lattice still refuses to give an origin for it.
        assert_eq!(
            SectorLattice::default_ly().origin_of(SectorIndex::new(1i128 << 100, 0, 0)),
            None
        );
    }
}
