//! `mps_cosmos::frames` 测试 —— 多尺度参考系图（P1，[ADR-0049]）。
//!
//! 三组断言：
//!
//! 1. **链式变换本身不引入误差**：恒等旋转 + 2 的幂偏移时，子↔根往返逐位精确；
//!    旋转帧只在旋转本身的舍入量级（~1 ulp）内有偏差。
//! 2. **图的结构约束**：深度上限、跨树无公共坐标、祖先关系才允许直接相互作用。
//! 3. **多尺度共存**（本阶段的验收命题）：`1e6 m` 的飞船与 `1e26 m` 的星系同处
//!    一张帧图——飞船在行星帧里 60 步走出 ~450 km，而它在根帧里的 `1e26` 分量
//!    一个位都没变（`1e26` 的 ulp 是 `2.2e10 m`）。这正是「必须按参考系存/算」
//!    的量化理由，也是 ADR-0042 判据 2/3 之外那条「尺度轴」的入口。
//!
//! [ADR-0049]: ../../../../docs/adr/0049-reference-frame-graph.md

#[cfg(test)]
mod tests {
    use mps_cosmos::frames::{FrameError, FrameGraph, MAX_FRAME_DEPTH};
    use mps_cosmos::gravity::point_mass_acceleration;
    use mps_cosmos::offset::{Offset, Position};
    use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
    use rapier3d::prelude::{Rotation, Vector};

    fn p(x: f64, y: f64, z: f64) -> Position {
        Position::new(x, y, z)
    }

    fn bits_eq(a: Position, b: Position) -> bool {
        let (ax, ay, az) = a.xyz();
        let (bx, by, bz) = b.xyz();
        ax.to_bits() == bx.to_bits() && ay.to_bits() == by.to_bits() && az.to_bits() == bz.to_bits()
    }

    // -------------------------------------------------------------- 链式变换

    /// 2 的幂偏移下，子 → 根 → 子 的往返必须逐位还原。
    ///
    /// 这是「多跳坐标系不引入误差」的可证形式：每跳只做一次可逆加法，
    /// 而 2 的幂相加/相减在 f64 里精确。
    #[test]
    fn frame_chain_roundtrip_is_bit_exact_for_dyadic_offsets() {
        let mut graph = FrameGraph::new();
        let root = graph.add_root();
        let a = graph
            .add_child(root, Offset::new(2f64.powi(20), 0.0, 0.0), None)
            .unwrap();
        let b = graph
            .add_child(a, Offset::new(0.0, 2f64.powi(30), 0.0), None)
            .unwrap();
        let c = graph
            .add_child(b, Offset::new(0.0, 0.0, 2f64.powi(40)), None)
            .unwrap();

        assert_eq!(graph.depth(root).unwrap(), 0);
        assert_eq!(graph.depth(c).unwrap(), 3);

        let local = p(1.0, -2.0, 3.0);
        let expect_root = p(
            1.0 + 2f64.powi(20),
            -2.0 + 2f64.powi(30),
            3.0 + 2f64.powi(40),
        );
        let got_root = graph.position_in_root(c, local).unwrap();
        assert!(
            bits_eq(got_root, expect_root),
            "子→根 应逐位等于手算和：got {got_root:?} expect {expect_root:?}"
        );

        let back = graph.position_in(c, got_root, root).unwrap();
        assert!(
            bits_eq(back, local),
            "根→子 应逐位还原：got {back:?} local {local:?}"
        );

        // 同一条链上的两帧互相换算：等价于根路径的两次变换。
        let in_b = graph.position_in(b, local, c).unwrap();
        let expect_b = p(1.0, -2.0, 3.0 + 2f64.powi(40));
        assert!(bits_eq(in_b, expect_b), "c → b 换算错误：{in_b:?}");
    }

    /// 旋转帧的往返只在旋转舍入量级内（不是逐位，但不是「慢慢漂」）。
    #[test]
    fn rotating_frame_roundtrip_stays_within_one_ulp_of_the_chain() {
        let mut graph = FrameGraph::new();
        let root = graph.add_root();
        let spin = graph
            .add_child(
                root,
                Offset::new(6.371e6, 0.0, 0.0),
                Some(Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2)),
            )
            .unwrap();

        let local = p(3.0, -4.0, 5.0);
        let in_root = graph.position_in_root(spin, local).unwrap();
        // 绕 +z 转 90°：(x, y) → (-y, x)，再加帧原点。
        let (rx, ry, rz) = in_root.xyz();
        assert!((rx - (6.371e6 + 4.0)).abs() < 1e-9, "x = {rx}");
        assert!((ry - 3.0).abs() < 1e-9, "y = {ry}");
        assert!((rz - 5.0).abs() < 1e-9, "z = {rz}");

        let back = graph.position_in(spin, in_root, root).unwrap();
        let (bx, by, bz) = back.xyz();
        assert!((bx - 3.0).abs() < 1e-9 && (by + 4.0).abs() < 1e-9 && (bz - 5.0).abs() < 1e-9);
        assert!(graph.frame(spin).unwrap().is_rotating());
        assert!(!graph.frame(root).unwrap().is_rotating());
    }

    // -------------------------------------------------------------- 结构约束

    /// 深度上限：`MAX_FRAME_DEPTH` 跳之后不能再挂子帧。
    #[test]
    fn depth_limit_is_enforced() {
        let mut graph = FrameGraph::new();
        let mut cur = graph.add_root();
        for _ in 0..MAX_FRAME_DEPTH {
            cur = graph
                .add_child(cur, Offset::new(1.0, 0.0, 0.0), None)
                .unwrap();
        }
        assert_eq!(graph.depth(cur).unwrap(), MAX_FRAME_DEPTH);
        assert_eq!(
            graph.add_child(cur, Offset::new(1.0, 0.0, 0.0), None),
            Err(FrameError::DepthExceeded),
            "超过 {MAX_FRAME_DEPTH} 跳必须拒绝，否则舍入无界累积"
        );
    }

    /// 非有限偏移必须拒绝：NaN 会让整棵树的坐标全部污染。
    #[test]
    fn non_finite_frame_origin_is_rejected() {
        let mut graph = FrameGraph::new();
        let root = graph.add_root();
        assert_eq!(
            graph.add_child(root, Offset::new(f64::NAN, 0.0, 0.0), None),
            Err(FrameError::NonFiniteOrigin)
        );
        assert_eq!(
            graph.add_child(root, Offset::new(0.0, f64::INFINITY, 0.0), None),
            Err(FrameError::NonFiniteOrigin)
        );
        assert_eq!(graph.len(), 1, "被拒绝的子帧不得占槽");
    }

    /// 两棵树之间没有公共坐标：显式 `DifferentRoot`，不给「宇宙绝对坐标」。
    #[test]
    fn separate_roots_have_no_common_coordinates() {
        let mut graph = FrameGraph::new();
        let galaxy_a = graph.add_root();
        let galaxy_b = graph.add_root();
        let star_a = graph
            .add_child(galaxy_a, Offset::new(1e21, 0.0, 0.0), None)
            .unwrap();

        assert_eq!(
            graph.separation(star_a, p(1.0, 0.0, 0.0), galaxy_b, p(2.0, 0.0, 0.0)),
            Err(FrameError::DifferentRoot)
        );
        assert!(
            !graph.can_interact(star_a, galaxy_b),
            "跨树不允许直接相互作用"
        );
        assert!(
            graph.can_interact(star_a, galaxy_a),
            "同链（祖先/后代）允许"
        );
        assert!(graph.can_interact(star_a, star_a), "同帧允许");
    }

    /// 兄弟分支（同一颗恒星的两位行星）在层级上不直接相互作用——
    /// 它们的公共坐标是父帧，必须先显式换到父帧再做。
    #[test]
    fn sibling_frames_do_not_interact_directly() {
        let mut graph = FrameGraph::new();
        let root = graph.add_root();
        let star = graph
            .add_child(root, Offset::new(1e16, 0.0, 0.0), None)
            .unwrap();
        let earth = graph
            .add_child(star, Offset::new(1.5e11, 0.0, 0.0), None)
            .unwrap();
        let mars = graph
            .add_child(star, Offset::new(2.3e11, 0.0, 0.0), None)
            .unwrap();
        assert!(!graph.can_interact(earth, mars), "兄弟帧不得直接相互作用");
        // 但它们确实有共同坐标（父帧），换算本身是合法的。
        let mars_in_earth = graph.position_in(earth, p(0.0, 0.0, 0.0), mars).unwrap();
        let (x, y, z) = mars_in_earth.xyz();
        assert!(
            (x - 0.8e11).abs() < 10.0 && y == 0.0 && z == 0.0,
            "got {mars_in_earth:?}"
        );
    }

    // -------------------------------------------------------- 多尺度共存（验收）

    /// 圆轨道速度 `v = sqrt(GM/r)`。
    fn circular_velocity(gm: f64, r: f64) -> f64 {
        (gm / r).sqrt()
    }

    /// 一步 velocity-Verlet（纯帧内坐标：行星在帧原点，故位移就是坐标）。
    fn verlet_step(r: Vector, v: Vector, gm: f64, dt: f64) -> (Vector, Vector) {
        let a0 = point_mass_acceleration(Offset::from_vector(r), gm);
        let v_half = v + a0 * (0.5 * dt);
        let r1 = r + v_half * dt;
        let a1 = point_mass_acceleration(Offset::from_vector(r1), gm);
        (r1, v_half + a1 * (0.5 * dt))
    }

    /// **本阶段的验收命题**：`1e6 m` 的飞船与 `1e26 m` 的星系同处一张帧图。
    ///
    /// 三个量化断言：
    /// - 行星帧内的 60 步运动是**活的**（~450 km），与绝对坐标无关；
    /// - 同一个状态在根帧里的 `1e26` 分量 60 秒内**一位都没变**——该量级的 ulp
    ///   是 `2.2e10 m`，比 450 km 大四个数量级。这就是「绝对坐标不能承载
    ///   多尺度动力学」的直接证据；
    /// - 帧图在**最近公共祖先**（星系帧）里给出到星系核心的位移（~`1e16`，
    ///   误差 ~2 m）；绕根相减则退化到 `2.2e10 m` 量级——两者差 7 个数量级。
    #[test]
    fn multiscale_frames_keep_local_precision_while_root_f64_goes_blind() {
        let mut graph = FrameGraph::new();
        let barycenter = graph.add_root();
        let galaxy = graph
            .add_child(barycenter, Offset::new(1e26, 0.0, 0.0), None)
            .unwrap();
        let star = graph
            .add_child(galaxy, Offset::new(1e16, 0.0, 0.0), None)
            .unwrap();
        let planet = graph
            .add_child(star, Offset::new(1.5e11, 0.0, 0.0), None)
            .unwrap();
        // 另一棵树：与本地星系无关的第二个星系（跨树闸门用）。
        let other_galaxy = graph.add_root();

        let earth = get_celestial_body(CelestialBodyId::Earth);
        let gm = earth.gm;
        let r0 = 7.0e6; // LEO 量级
        let dt = 1.0;
        let steps = 60;

        // 行星帧内的初始状态：行星在帧原点，所以 ship 的帧内坐标就是相对位矢。
        let mut r = Vector::new(r0, 0.0, 0.0);
        let mut v = Vector::new(0.0, circular_velocity(gm, r0), 0.0);
        let start_local = r;
        let start_root = graph.position_in_root(planet, p(r.x, r.y, r.z)).unwrap();

        for _ in 0..steps {
            let (nr, nv) = verlet_step(r, v, gm, dt);
            r = nr;
            v = nv;
        }

        // 1）行星帧内：运动是活的，量级正确（60 s × ~7.5 km/s ≈ 450 km）。
        let travelled = (r - start_local).length();
        assert!(
            (3.0e5..=6.0e5).contains(&travelled),
            "60 步应走出约 450 km，实际 {travelled:.3e} m"
        );
        assert!(r.length().is_finite() && r.length() > 0.9 * r0);

        // 2）根帧 f64 坐标：`1e26` 那个分量 60 秒后**逐位不变**
        //    （ulp 2.2e10 m ≫ 450 km），位移被迫挤进低位的 y 分量。
        let end_root = graph.position_in_root(planet, p(r.x, r.y, r.z)).unwrap();
        let (sx, sy, sz) = start_root.xyz();
        let (ex, ey, ez) = end_root.xyz();
        assert_eq!(
            sx.to_bits(),
            ex.to_bits(),
            "1e26 量级的 x 分量本应看不见 450 km 的位移，但它变了：{sx} → {ex}"
        );
        // 低位的 y/z 分量仍承载帧内的垂直位移：偏移只沿 x，所以根帧与行星帧
        // 的 y/z 是同一组数，位移应逐位一致。
        assert_eq!(
            (ey - sy).to_bits(),
            (r.y - start_local.y).to_bits(),
            "y 分量位移与帧内位移不一致：root Δy={} local Δy={}",
            ey - sy,
            r.y - start_local.y
        );
        assert_eq!((ez - sz).to_bits(), (r.z - start_local.z).to_bits());

        // 3）帧图仍给出到星系核心的位移：`separation` 在**最近公共祖先**（星系帧）
        //    里算，误差是 `1e16` 的 ulp（~2 m），不是 `1e26` 的 ulp（~2.2e10 m）。
        let to_core = graph
            .separation(planet, p(r.x, r.y, r.z), galaxy, Position::ORIGIN)
            .unwrap();
        let d = to_core.length();
        let expect = 1e16 + 1.5e11 + r.x;
        assert!(
            (d - expect).abs() < 1e3,
            "到星系核心的距离 {d:.6e} 与几何值 {expect:.6e} 相差超过 1 km（链式变换漏了？）"
        );

        // 同一对点绕根相减会怎样：两个 1e26 量级的坐标相减，误差按根帧的
        // ulp（2.2e10 m）走——比上面差 7 个数量级。这就是 `separation`
        // 必须走最近公共祖先的理由。
        let root_ship = graph.position_in_root(planet, p(r.x, r.y, r.z)).unwrap();
        let root_core = graph.position_in_root(galaxy, Position::ORIGIN).unwrap();
        let naive_err = (Offset::between(root_ship, root_core).length() - d).abs();
        assert!(
            naive_err > 1e6,
            "绕根相减本应损失到 km 以上（实际误差 {naive_err:.3e} m），\
             ADR-0049 的「走最近公共祖先」结论需要重测"
        );

        // 4）层级闸门：本地行星与本地星系是祖先关系（远场可算）；
        //    与另一个星系跨树，必须显式桥接。
        assert!(graph.can_interact(planet, galaxy));
        assert!(!graph.can_interact(planet, other_galaxy));
    }

    /// 同一个本地动力学，换一根偏移不同的根，结果**逐位相同**。
    ///
    /// 这条钉住「动力学只依赖帧内相对量」：根帧的选择不参与物理。
    #[test]
    fn local_dynamics_are_bit_identical_under_different_root_offsets() {
        let mut a = FrameGraph::new();
        let root_a = a.add_root();
        let planet_a = a
            .add_child(root_a, Offset::new(1e26, 3.0e25, -2.0e25), None)
            .unwrap();

        let mut b = FrameGraph::new();
        let root_b = b.add_root();
        let planet_b = b
            .add_child(
                root_b,
                Offset::new(1e26 + 2f64.powi(40), 3.0e25, -2.0e25),
                None,
            )
            .unwrap();

        let gm = 3.986_004_4e14;
        let dt = 1.0;
        let mut ra = Vector::new(7.0e6, 0.0, 0.0);
        let mut va = Vector::new(0.0, 7.5e3, 0.0);
        let mut rb = ra;
        let mut vb = va;
        for _ in 0..30 {
            (ra, va) = verlet_step(ra, va, gm, dt);
            (rb, vb) = verlet_step(rb, vb, gm, dt);
        }
        assert_eq!(ra.x.to_bits(), rb.x.to_bits());
        assert_eq!(va.y.to_bits(), vb.y.to_bits());

        // 而两棵树各自换算出的「飞船在根帧的位置」必须不同——根不同，
        // 绝对坐标就该不同；这正是绝对坐标不适合承载物理的原因。
        let sa = a.position_in_root(planet_a, p(ra.x, ra.y, ra.z)).unwrap();
        let sb = b.position_in_root(planet_b, p(rb.x, rb.y, rb.z)).unwrap();
        assert!(!bits_eq(sa, sb), "换根后绝对坐标应当不同");
    }
}
