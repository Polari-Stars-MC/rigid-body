//! `mps_cosmos::sector` 测试 —— 星域 **i64 均匀格点**的精确性守门（[ADR-0055]）。
//!
//! 这一组钉的是三条**精确性**（不是「误差可忽略」）：
//!
//! 1. **归属精确**：`floor(x / edge)` 里除法是 2 的幂缩放，无舍入；边界上的点
//!    归属唯一，反复查不会抖动。
//! 2. **原点精确**：`index as f64 * edge` 在 `2^52` 以内逐位精确；相邻星域原点
//!    之差**恒等于**边长（不是「约等于」）。
//! 3. **往返精确**：星系坐标 → 星域局部 → 星系坐标，`to_bits` 逐位相同。
//!
//! 另外钉边界：非 2 的幂边长、超范围索引、非有限坐标必须被拒——它们是「精确性
//! 失效」的分支，静默接受会让整条链在不该错的量级上错。
//!
//! [ADR-0055]: ../../../../docs/adr/0055-sector-lattice.md

#[cfg(test)]
mod tests {
    use mps_cosmos::offset::Position;
    use mps_cosmos::sector::{
        DEFAULT_SECTOR_EDGE_EXP, MAX_SECTOR_INDEX, SectorIndex, SectorLattice,
    };

    fn p(x: f64, y: f64, z: f64) -> Position {
        Position::new(x, y, z)
    }

    // --------------------------------------------------- 1. 边长是精确的 2 的幂

    #[test]
    fn edge_is_an_exact_power_of_two() {
        let l = SectorLattice::default_ly();
        assert_eq!(l.edge_exp(), DEFAULT_SECTOR_EDGE_EXP);
        // `2^53` 精确可表示：尾数全零，指数是 1023+53。
        assert_eq!(l.edge(), 2f64.powi(53));
        assert_eq!(l.edge().to_bits(), 0x4340_0000_0000_0000);

        // 换一个指数也精确。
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

    // -------------------------------------------------------- 2. 归属精确

    /// 边界上的点归属唯一，且**不会因为浮点抖动换星域**。
    ///
    /// 这是 i64 体系的全部意义：星域编号是整数，`x/edge` 又是 2 的幂缩放，
    /// 所以「点在哪一域」是精确判定，不是近似判定。
    #[test]
    fn sector_assignment_is_exact_at_boundaries() {
        let l = SectorLattice::default_ly();
        let edge = l.edge();

        // 原点。
        assert_eq!(l.index_of(p(0.0, 0.0, 0.0)), Some(SectorIndex::ORIGIN));
        // 刚好在边界上 → 属于**后**一域（floor 语义）。
        assert_eq!(
            l.index_of(p(edge, 0.0, 0.0)),
            Some(SectorIndex::new(1, 0, 0))
        );
        // 边界前一个最小可分辨步长 → 仍属于前一域。
        let just_below = edge - edge * f64::EPSILON / 2.0;
        assert_eq!(
            l.index_of(p(just_below, 0.0, 0.0)),
            Some(SectorIndex::new(0, 0, 0)),
            "a point one half-ulp below the boundary must stay in sector 0"
        );
        // 负方向：-1 米落在 -1 号星域（floor 而不是 trunc）。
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

    /// 归属是幂等的：同一个点查一万次得到同一个索引（没有隐藏状态/抖动）。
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
        // 索引超 2^52：星域装不下，该由星系帧直接承载。
        assert_eq!(l.index_of(p(1e300, 0.0, 0.0)), None);
        // 刚好越界：(MAX+1) * edge。
        let over = (MAX_SECTOR_INDEX as f64 + 1.0) * l.edge();
        assert_eq!(l.index_of(p(over, 0.0, 0.0)), None);
    }

    // -------------------------------------------------------- 3. 原点精确

    /// 相邻星域原点之差**恒等于**边长——逐位相等，不是近似。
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

    /// 原点本身逐位精确：`index × 2^k` 等于用 `2^k` 直接缩放的结果。
    #[test]
    fn sector_origin_is_exactly_representable() {
        let l = SectorLattice::default_ly();
        let edge = l.edge();
        for i in [0i128, 1, -1, 7, -7, 1_000_000, -1_000_000, MAX_SECTOR_INDEX] {
            let origin = l.origin_of(SectorIndex::new(i, 0, 0)).unwrap();
            // 精确缩放：尾数不动，只动指数。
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
            "past the bound the origin is no longer exact — reject, don't approximate"
        );
        assert!(!SectorIndex::new(i128::MIN, 0, 0).is_representable());
        // i128 的类型范围远大于精确半径：2^100 能装但不精确。
        assert!(!SectorIndex::new(1i128 << 100, 0, 0).is_representable());
    }

    // ------------------------------------------------------ 4. 往返逐位

    /// 星系坐标 → 星域局部 → 星系坐标：`to_bits` 逐位相同。
    ///
    /// 这条是「星域内坐标是本级小量、且换算不丢信息」的直接证据。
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
            // 局部坐标必须落在 `[0, edge)`：这正是「本级小量」的意思。
            assert!(
                local.xyz().0.abs() <= l.edge(),
                "local coordinate must stay within one edge"
            );
        }
    }

    /// 局部坐标的量级：|local| < edge，所以相对精度是 `1e-16 × edge`，
    /// 而不是 `1e-16 × 星系尺度`。这条量化了「均匀分域保住精度」。
    #[test]
    fn local_coordinates_stay_within_one_edge() {
        let l = SectorLattice::default_ly();
        let edge = l.edge();
        // 星系边缘 1e21 m 处的点。
        let far = p(1.0e21, -5.0e20, 2.5e20);
        let index = l.index_of(far).unwrap();
        let local = l.local_of(far, index).unwrap();
        for v in [local.xyz().0, local.xyz().1, local.xyz().2] {
            assert!(
                v.abs() < edge,
                "local magnitude {v:.3e} must be below one edge {edge:.3e}"
            );
        }
        // 索引量级检验：1e21 / 2^53 ≈ 1.1e5，远在 2^52 之内。
        assert!(index.x.unsigned_abs() < 1_000_000);
    }

    /// 均匀性：任意两个相邻星域，`index_of(origin)` 必须回到索引自身。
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

    // ------------------------------------- 5. i128 ↔ 16 字节大端补码（跨语言）

    /// 48 字节编解码往返：**负数、极值、零**都要逐字节回来。
    ///
    /// 这个形状是给 Java `new BigInteger(byte[])` 用的（大端二进制补码），所以
    /// 编码必须与标准库的 `to_be_bytes` 一致，不能自己发明长度或补位规则。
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

    /// 字节形状逐字节对齐 `i128::to_be_bytes`（Java 的 BigInteger 契约）。
    #[test]
    fn index_bytes_match_the_big_integer_contract() {
        let index = SectorIndex::new(-2, 1, -1);
        let bytes = index.to_bytes();
        assert_eq!(&bytes[0..16], &(-2i128).to_be_bytes(), "x = -2");
        assert_eq!(&bytes[16..32], &1i128.to_be_bytes(), "y = 1");
        assert_eq!(&bytes[32..48], &(-1i128).to_be_bytes(), "z = -1");
        // 大端：负数的首字节必须是 0xFF（符号扩展），不是 0x00。
        assert_eq!(bytes[0], 0xFF, "big-endian two's complement sign byte");
        assert_eq!(bytes[32], 0xFF);
        // -1 的 16 字节全 0xFF。
        assert!(bytes[32..48].iter().all(|b| *b == 0xFF));
    }

    /// `i128` 的**类型范围**远大于**精确半径**：这两件事必须分得清。
    ///
    /// `2^100` 能被 `i128` 装下，但原点不再精确 → `origin_of` 拒绝。
    #[test]
    fn type_range_is_wider_than_the_exact_radius() {
        assert!(!SectorIndex::new(1i128 << 100, 0, 0).is_representable());
        assert!(
            SectorIndex::new(MAX_SECTOR_INDEX, 0, 0).is_representable(),
            "the documented exact radius itself is fine"
        );
        // i128 能构造出来的值，格点照样拒绝给出原点。
        assert_eq!(
            SectorLattice::default_ly().origin_of(SectorIndex::new(1i128 << 100, 0, 0)),
            None
        );
    }
}
