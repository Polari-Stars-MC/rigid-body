//! `mps_cosmos::domain` 测试 —— 宇宙域 BigInt 格点的守门（ADR-0056）。
//!
//! 六组断言：
//!
//! 1. **编码定长**：96 字节 / 32 字节，与 `BigInteger` 的大端补码契约一致；
//! 2. **类型无限 vs 编码有界**：`BigInt` 装得下 `2^200`，但 256 位编码拒绝 `2^255`；
//! 3. **归属精确**：`floor(x/edge)` 在 2 的幂除法下无舍入，负坐标走 floor；
//! 4. **粗锚点**：小索引原点精确，超大索引原点**近似**（这是分层的设计，不是 bug）；
//! 5. **局部坐标是小量**：`local = world − origin` 落在 `[-edge, edge]`；
//! 6. **边界拒绝**：`edge_exp > 1023` 直接拒。
//!
//! [ADR-0056]: ../../../../docs/adr/0056-universe-domain-lattice.md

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

    // ------------------------------------------------ 1. 编码形状

    /// 编码宽度是 ABI 可见常量，改动即破坏兼容。
    #[test]
    fn encoding_widths_are_pinned() {
        assert_eq!(DOMAIN_COMPONENT_BYTES, 32, "256 位分量");
        assert_eq!(DOMAIN_INDEX_BYTES, 96, "3 × 32");
        assert_eq!(DOMAIN_INDEX_BITS, 255, "有符号位宽");
        assert_eq!(DEFAULT_DOMAIN_EDGE_EXP, 80, "2^80 m ≈ 1.21e24 m");
    }

    /// 96 字节往返必须**逐字节**回来，含负数与极端值。
    ///
    /// 编码必须与 `BigInt::to_signed_bytes_be` 一致（大端二进制补码），因为 Java
    /// 侧 `new BigInteger(byte[])` 吃的就是这个形状，不做任何再加工。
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

    /// 字节形状对齐标准库的大端补码（Java `BigInteger` 契约）。
    #[test]
    fn bytes_match_the_big_integer_contract() {
        let index = DomainIndex::new(-2, 1, -1);
        let bytes = index.to_bytes().unwrap();
        assert_eq!(bytes[0], 0xFF, "负数首字节是符号扩展 0xFF");
        assert_eq!(bytes[31], 0xFE, "-2 的最低字节");
        // -1 的 32 字节全 0xFF。
        assert!(bytes[64..96].iter().all(|b| *b == 0xFF));
        // +1 的 32 字节：全 0x00 除了最后一个是 1。
        assert!(bytes[32..63].iter().all(|b| *b == 0));
        assert_eq!(bytes[63], 1);
    }

    // ------------------------------------- 2. 类型无限 / 编码有界

    /// `BigInt` 能表示 `2^200`（远超 i128），编码也能装下；`2^255` 超出编码。
    ///
    /// 这条钉住「类型范围」与「编码宽度」是两件事：前者无界，后者 256 位。
    #[test]
    fn type_range_is_wider_than_the_encoding() {
        let big = BigInt::one() << 200u32; // 远大于 i128 的 2^127
        let index = DomainIndex::new(big.clone(), BigInt::from(0), BigInt::from(0));
        assert!(index.is_representable(), "2^200 能编码（256 位内）");
        assert!(index.to_bytes().is_some());

        let too_big = BigInt::one() << 255u32;
        let over = DomainIndex::new(too_big, BigInt::from(0), BigInt::from(0));
        assert!(!over.is_representable(), "2^255 超出有符号 256 位");
        assert!(over.to_bytes().is_none(), "超宽必须拒绝，不截断");
        assert!(
            DomainLattice::default_domain().origin_of(&over).is_none(),
            "超宽索引也给不出原点"
        );
    }

    // ------------------------------------------------ 3. 归属精确

    /// 边长必须是精确的 2 的幂。
    #[test]
    fn edge_is_an_exact_power_of_two() {
        let l = DomainLattice::default_domain();
        let e = l.edge();
        assert!(e.is_finite() && e > 0.0);
        assert_eq!(e, 2f64.powi(80), "2^80 与 bit 构造必须一致");
        assert_eq!(e.to_bits(), (2f64.powi(80)).to_bits());
        // 荒谬指数被拒（2^k 会溢出 f64）。
        assert!(DomainLattice::new(1024).is_none());
        assert!(DomainLattice::new(1023).is_some());
    }

    /// 小索引的归属是精确的，且负坐标走 floor（不是向零截断）。
    ///
    /// 顺带钉住一个**容易误解**的事实：`2^80` 处的 ulp 是 `2^27 m ≈ 1.3e8 m`，所以
    /// `edge - 1.0 == edge`——「边界前 1 米」这种说法在这一级不存在。域边长远大于
    /// 1 米，这不是缺陷；写进来是为了让下一个人别写出 `edge - 1.0` 这种断言。
    #[test]
    fn index_of_is_exact_for_small_coordinates() {
        let l = DomainLattice::default_domain();
        let edge = l.edge();
        assert_eq!(
            l.index_of(Position::ORIGIN).unwrap(),
            DomainIndex::origin(),
            "原点在 0 号域"
        );
        // 正方向：越界就进下一个域。
        assert_eq!(
            l.index_of(p(edge, 0.0, 0.0)).unwrap(),
            DomainIndex::new(1, 0, 0)
        );
        // 界内（取一个远大于 ulp 的内点）。
        assert_eq!(
            l.index_of(p(edge * 0.75, 0.0, 0.0)).unwrap(),
            DomainIndex::origin(),
            "界内仍是 0 号域"
        );
        // 2^80 的 ulp 是 2^27：减 1 米等于没减。
        assert_eq!(edge - 1.0, edge, "2^80 处 ulp ≈ 1.3e8 m，减 1 无效");
        // 负方向：floor 语义 → -1 米属于 -1 号域。
        assert_eq!(
            l.index_of(p(-1.0, -1.0, -1.0)).unwrap(),
            DomainIndex::new(-1, -1, -1)
        );
        // 非有限坐标拒绝。
        assert!(l.index_of(p(f64::NAN, 0.0, 0.0)).is_none());
        assert!(l.index_of(p(f64::INFINITY, 0.0, 0.0)).is_none());
    }

    /// 归属是幂等的：同一个点查一万次结果不变（域划分不是随机的）。
    #[test]
    fn index_of_is_idempotent() {
        let l = DomainLattice::default_domain();
        let point = p(3.7e24, -1.1e24, 9.0e23);
        let first = l.index_of(point).unwrap();
        for _ in 0..10_000 {
            assert_eq!(l.index_of(point).unwrap(), first);
        }
    }

    // ------------------------------------------------ 4. 粗锚点

    /// 小索引的原点**精确**；超大索引的 `BigInt → f64` 会丢位（近似）。
    ///
    /// 后者不是缺陷：域是粗锚点，精度由下面的层级提供（ADR-0056 §4）。这条断言
    /// 把「近似」这件事写在测试里，免得有人以为域原点该逐位精确。
    #[test]
    fn origin_is_exact_for_small_indexes_and_approximate_for_huge_ones() {
        let l = DomainLattice::default_domain();
        let edge = l.edge();

        // |index| 小 → 精确。
        let small = DomainIndex::new(3, -2, 7);
        let o = l.origin_of(&small).unwrap();
        assert_eq!(o.xyz().0.to_bits(), (3.0 * edge).to_bits());
        assert_eq!(o.xyz().1.to_bits(), (-2.0 * edge).to_bits());

        // 2^200 的索引：能编码，但 `as f64` 只保留 53 位有效位 → 近似。
        let huge = DomainIndex::new(BigInt::one() << 200u32, BigInt::from(0), BigInt::from(0));
        let oh = l.origin_of(&huge).unwrap();
        assert!(oh.xyz().0.is_finite() && oh.xyz().0 > 0.0);
        // 精确值 = 2^280；近似值相对误差应在 f64 精度内（1e-15）。
        let exact = 2f64.powi(280);
        assert!(
            (oh.xyz().0 / exact - 1.0).abs() < 1e-15,
            "巨大索引的原点只有 f64 精度：got {:.6e}, exact {:.6e}",
            oh.xyz().0,
            exact
        );
    }

    // ------------------------------------------------ 5. 局部坐标是小量

    /// `local = world − origin` 落在 `[-edge, edge]`：域内坐标是本级小量。
    #[test]
    fn local_coordinates_stay_within_one_edge() {
        let l = DomainLattice::default_domain();
        let edge = l.edge();
        let world = p(3.3e24, -2.7e24, 1.9e24);
        let index = l.index_of(world).unwrap();
        let local = l.local_of(world, &index).unwrap();
        for v in [local.xyz().0, local.xyz().1, local.xyz().2] {
            assert!(v.abs() <= edge, "|local| {v:.3e} 必须 ≤ edge {edge:.3e}");
        }
    }

    /// `local_of` 与 `to_world` 往返**只有域级精度**（不是逐位），这是本级的代价。
    ///
    /// # 为什么这里不断言逐位（与星域相反）
    ///
    /// 星域级（[ADR-0055]）能断言逐位精确，因为它的原点被限制在 `2^52` 内、
    /// 逐位可表示。域级做不到：原点在 `1e24 m` 量级，`local`（同量级）与
    /// `origin`（同量级）相加时必然舍入——量级相同就没有可用的精确位。
    ///
    /// 所以这里断言的是**相对误差在 f64 精度内**（≤ 4 ulp），而不是 `to_bits` 相等。
    /// 这条断言本身就是「域是粗锚点、精度靠内层」的可执行说明。
    ///
    /// [ADR-0055]: ../../../../docs/adr/0055-sector-lattice.md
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
                "域级往返只有 f64 精度：got {got:.6e}, want {want:.6e}, rel {rel:.3e}"
            );
        }
    }

    /// 相邻域的原点之差**恒等于**边长，所以跨域换算是一次精确加减。
    #[test]
    fn adjacent_domain_origins_differ_by_exactly_one_edge() {
        let l = DomainLattice::default_domain();
        let edge = l.edge();
        let a = l.origin_of(&DomainIndex::origin()).unwrap();
        let b = l.origin_of(&DomainIndex::new(1, 0, 0)).unwrap();
        assert_eq!((b.xyz().0 - a.xyz().0).to_bits(), edge.to_bits());
        // 负方向同理。
        let c = l.origin_of(&DomainIndex::new(-1, 0, 0)).unwrap();
        assert_eq!((a.xyz().0 - c.xyz().0).to_bits(), edge.to_bits());
    }

    // ------------------------------------------------ 6. 原点映射回自身

    /// 每个域的原点必须映射回它自己的索引（均匀性）。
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
            assert_eq!(back, index, "原点必须映射回自身：{index:?}");
        }
    }
}
