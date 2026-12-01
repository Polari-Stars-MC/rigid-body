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
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::frames::{FrameError, FrameGraph, FrameId, FrameLevel, MAX_FRAME_DEPTH};
    use mps_cosmos::gravity::{CelestialSource, point_mass_acceleration};
    use mps_cosmos::offset::{Offset, Position};
    use mps_cosmos::sector::{SectorIndex, SectorLattice};
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration, StepResult};
    use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
    use rapier3d::prelude::{Rotation, Vector};

    fn p(x: f64, y: f64, z: f64) -> Position {
        Position::new(x, y, z)
    }

    /// 圆轨道速度。
    fn circular_velocity(gm: f64, r: f64) -> f64 {
        (gm / r).sqrt()
    }

    /// 空世界（只留给帧作用域与天体源；重力场为零，靠 `CelestialSource` 供力）。
    fn circle_world() -> CosmosWorld {
        CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 1.0,
            solver_iterations: 4,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            orbit_integration: OrbitIntegration::Verlet,
            verlet_substeps: 1,
            ..CosmosWorldConfig::default()
        })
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

    // ======================================================================
    // 标准层级原则（ADR-0054）
    //
    // 「星系 → 星域 → 多星标定点 → 恒星 → 行星 → 卫星」是 cosmos 的坐标系骨架。
    // 这一组钉的是**原则本身**，不是某个函数：层级单调、深度预算、多恒星标定、
    // NCA 而非绕根、彗星跨帧重挂。
    // ======================================================================

    /// 建一条完整的标准链，返回 `(graph, 各级 id)`。
    fn standard_chain() -> (FrameGraph, Vec<FrameId>) {
        let mut g = FrameGraph::new();
        let universe = g.add_root_leveled(FrameLevel::Universe);
        // ADR-0056 插入的「宇宙域」一级：超星系团尺度（1e24 m）。
        let domain = g
            .add_child_leveled(
                universe,
                Offset::new(1e24, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Domain,
            )
            .unwrap();
        let galaxy = g
            .add_child_leveled(
                domain,
                Offset::new(1e26, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Galaxy,
            )
            .unwrap();
        let sector = g
            .add_child_leveled(
                galaxy,
                Offset::new(1e22, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Sector,
            )
            .unwrap();
        let bary = g
            .add_child_leveled(
                sector,
                Offset::new(1e19, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Barycenter,
            )
            .unwrap();
        let star = g
            .add_child_leveled(
                bary,
                Offset::new(1e17, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Star,
            )
            .unwrap();
        let planet = g
            .add_child_leveled(
                star,
                Offset::new(1.5e11, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Planet,
            )
            .unwrap();
        let satellite = g
            .add_child_leveled(
                planet,
                Offset::new(7.0e6, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Satellite,
            )
            .unwrap();
        (
            g,
            vec![
                universe, domain, galaxy, sector, bary, star, planet, satellite,
            ],
        )
    }

    // ---------------------------------------------------- 层级必须单调

    #[test]
    fn level_order_is_enforced() {
        let mut g = FrameGraph::new();
        let planet = g.add_root_leveled(FrameLevel::Planet);
        // 卫星是行星的子帧 → 允许。
        assert!(
            g.add_child_leveled(
                planet,
                Offset::new(7e6, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Satellite
            )
            .is_ok()
        );
        // 星系挂在行星下 → 反序，拒。
        assert_eq!(
            g.add_child_leveled(
                planet,
                Offset::new(1.0, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Galaxy
            ),
            Err(FrameError::LevelOutOfOrder {
                parent: FrameLevel::Planet,
                child: FrameLevel::Galaxy,
            })
        );
        // 同级也不行（必须**严格**更深）。
        let sat = FrameId::from_index(1);
        assert_eq!(
            g.add_child_leveled(
                sat,
                Offset::new(1.0, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Satellite
            ),
            Err(FrameError::LevelOutOfOrder {
                parent: FrameLevel::Satellite,
                child: FrameLevel::Satellite,
            })
        );
        // 跳级允许：只校验顺序，不强制逐级。
        let galaxy = g.add_root_leveled(FrameLevel::Galaxy);
        assert!(
            g.add_child_leveled(
                galaxy,
                Offset::new(1e20, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Planet
            )
            .is_ok(),
            "skipping levels is allowed: only the order is enforced"
        );
    }

    /// 未声明层级的老帧不参与校验（没有信息可校验，拒它会破坏兼容）。
    #[test]
    fn unlevelled_frames_are_not_validated() {
        let mut g = FrameGraph::new();
        let root = g.add_root();
        assert!(g.frame(root).unwrap().level().is_none());
        assert!(
            g.add_child_leveled(
                root,
                Offset::new(1.0, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Galaxy
            )
            .is_ok(),
            "an unlevelled parent has nothing to validate against"
        );
    }

    // ---------------------------------------------------- 深度预算

    #[test]
    fn full_chain_fits_the_depth_budget() {
        let (g, ids) = standard_chain();
        assert_eq!(ids.len(), 8, "universe..satellite is 8 frames");
        assert_eq!(
            g.depth(ids[7]).unwrap(),
            7,
            "satellite sits at depth 7 — the budget is exactly this chain"
        );
        assert_eq!(MAX_FRAME_DEPTH, 7, "budget must match the documented chain");
        let expect = [
            FrameLevel::Universe,
            FrameLevel::Domain,
            FrameLevel::Galaxy,
            FrameLevel::Sector,
            FrameLevel::Barycenter,
            FrameLevel::Star,
            FrameLevel::Planet,
            FrameLevel::Satellite,
        ];
        for (id, want) in ids.iter().zip(expect.iter()) {
            assert_eq!(g.frame(*id).unwrap().level(), Some(*want));
        }
    }

    #[test]
    fn exceeding_the_budget_is_rejected() {
        let (mut g, ids) = standard_chain();
        assert_eq!(
            g.add_child(ids[7], Offset::new(1.0, 0.0, 0.0), None),
            Err(FrameError::DepthExceeded),
            "one level past the satellite is already out of budget"
        );
    }

    // ------------------------------------------------ 多恒星标定点

    /// 两颗恒星绕公共质心：标定点原点 = 质量加权质心（在**父帧**坐标里算）。
    #[test]
    fn barycenter_is_the_mass_weighted_centroid() {
        let mut g = FrameGraph::new();
        let sector = g.add_root_leveled(FrameLevel::Sector);
        let bary = g
            .add_child_leveled(
                sector,
                Offset::ZERO,
                None,
                Vector::ZERO,
                FrameLevel::Barycenter,
            )
            .unwrap();

        // 等质量双星：间距 2e11，质心在中点。
        assert!(
            g.set_barycenter(
                bary,
                &[
                    (Vector::new(0.0, 0.0, 0.0), 1.0e30),
                    (Vector::new(2.0e11, 0.0, 0.0), 1.0e30)
                ]
            ),
            "equal masses → midpoint"
        );
        assert_eq!(g.frame(bary).unwrap().origin().xyz().0, 1.0e11);

        // 3:1 质量比：质心偏向重星，距它 1/4 间距。
        assert!(g.set_barycenter(
            bary,
            &[
                (Vector::new(0.0, 0.0, 0.0), 3.0e30),
                (Vector::new(2.0e11, 0.0, 0.0), 1.0e30)
            ]
        ));
        assert_eq!(
            g.frame(bary).unwrap().origin().xyz().0,
            0.5e11,
            "(3·0 + 1·2e11) / 4 = 5e10"
        );

        // 恒星帧挂在标定点下：两者同级，谁绕谁不必回答。
        let star_a = g
            .add_child_leveled(bary, Offset::ZERO, None, Vector::ZERO, FrameLevel::Star)
            .unwrap();
        let star_b = g
            .add_child_leveled(
                bary,
                Offset::new(2.0e11, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Star,
            )
            .unwrap();
        let sep = g
            .separation(star_a, Position::ORIGIN, star_b, Position::ORIGIN)
            .unwrap();
        assert_eq!(sep.xyz().0.abs(), 2.0e11);
    }

    #[test]
    fn barycenter_rejects_degenerate_input() {
        let mut g = FrameGraph::new();
        let root = g.add_root_leveled(FrameLevel::Sector);
        assert!(!g.set_barycenter(root, &[]), "empty member list");
        assert!(
            !g.set_barycenter(root, &[(Vector::new(0.0, 0.0, 0.0), 0.0)]),
            "zero total mass"
        );
        assert!(
            !g.set_barycenter(root, &[(Vector::new(f64::NAN, 0.0, 0.0), 1.0)]),
            "non-finite member position"
        );
        assert!(
            !g.set_barycenter(FrameId::from_index(99), &[(Vector::ZERO, 1.0)]),
            "unknown frame"
        );
    }

    // ------------------------------------- 五级链：NCA vs 绕根（核心）

    /// **这条是整个层级原则的数值证据。**
    ///
    /// 卫星帧里的探针要感受**恒星**的引力：相距 1 AU（`1.5e11 m`），而整条链挂在
    /// `1e26 m` 处。
    ///
    /// - 绕根定位：两个 `1e26` 量级相减，ulp `1.6e10 m` → 相对误差约 10%。
    /// - NCA 定位：在恒星这一级（`1e17` 尺度）相减，误差可忽略。
    #[test]
    fn nca_beats_root_by_orders_of_magnitude_on_a_five_level_chain() {
        let (g, ids) = standard_chain();
        let (satellite, star) = (ids[7], ids[5]);

        let probe = Position::ORIGIN;
        let star_pos = Position::ORIGIN;
        // 卫星相对恒星的位移 = 行星偏移 + 卫星偏移（逐级相加）→ `1.5e11 + 7e6`。
        // 写成减法会差 `2×7e6`；这个常数值本身就是对齐校验。
        let truth = 1.5e11 + 7.0e6;

        // (a) NCA：最近公共祖先口径。
        let d_nca = g.separation(satellite, probe, star, star_pos).unwrap();
        let err_nca = (d_nca.xyz().0.abs() - truth).abs();

        // (b) 绕根：两个根帧坐标相减（不用 NCA 时会发生的事）。
        let to_root = |f: FrameId, q: Position| g.position_in_root(f, q).unwrap();
        let a = to_root(satellite, probe).to_vector();
        let b = to_root(star, star_pos).to_vector();
        let err_root = ((a - b).length() - truth).abs();

        assert!(
            err_nca <= 1.0e3,
            "NCA must resolve a 1e11 m separation to sub-km, got {err_nca:.3e} m"
        );
        assert!(
            err_root > 1.0e8,
            "root arithmetic must visibly fail here (why NCA exists), got {err_root:.3e} m"
        );
        assert!(
            err_root / err_nca.max(1.0) > 1.0e5,
            "NCA should beat root by >=5 orders: nca={err_nca:.3e} root={err_root:.3e}"
        );
    }

    /// 端到端：五级链里住一个绕行星转的体，60 步内轨迹在**帧内**是活的。
    #[test]
    fn five_level_chain_supports_live_dynamics() {
        let gm = get_celestial_body(CelestialBodyId::Earth).gm;
        let mut w = circle_world();
        let planet = {
            let mut g = FrameGraph::new();
            let universe = g.add_root_leveled(FrameLevel::Universe);
            let galaxy = g
                .add_child_leveled(
                    universe,
                    Offset::new(1e26, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Galaxy,
                )
                .unwrap();
            let sector = g
                .add_child_leveled(
                    galaxy,
                    Offset::new(1e22, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Sector,
                )
                .unwrap();
            let star = g
                .add_child_leveled(
                    sector,
                    Offset::new(1e19, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Star,
                )
                .unwrap();
            let planet = g
                .add_child_leveled(
                    star,
                    Offset::new(1.5e11, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Planet,
                )
                .unwrap();
            *w.frames_mut().graph_mut() = g;
            planet
        };

        let mut b = satellite_builder(
            1000.0,
            Vector::ZERO,
            Vector::new(0.0, circular_velocity(gm, 7.0e6), 0.0),
            0.1,
        );
        b = b.gravity_scale(0.0);
        let ship = w.insert_body(b);

        // 行星源**声明自己住在行星帧**（ADR-0054）：力评估因此走 NCA，
        // 位移在行星这一级算，全程小量。
        let mut src = CelestialSource::new(
            get_celestial_body(CelestialBodyId::Earth),
            get_celestial_body(CelestialBodyId::Earth).max_degree,
        );
        src.position = Vector::ZERO;
        src.frame = Some(planet);
        w.add_celestial(src);

        w.assign_frame_local(ship, planet, Position::new(7.0e6, 0.0, 0.0))
            .expect("assign into planet frame");

        let start = w.frames().state(ship).unwrap().position;
        for _ in 0..60 {
            assert!(matches!(w.step(1.0), StepResult::Stepped(_)));
        }
        let end = w.frames().state(ship).unwrap().position;
        let travelled = (end - start).length();
        assert!(
            (3.0e5..=6.0e5).contains(&travelled),
            "frame-local motion must be alive on a 5-level chain, got {travelled:.3e} m"
        );
    }

    // ------------------------------------------ 彗星捕获 / 逃逸

    /// 彗星从恒星系被行星**捕获**：跨帧重挂保持惯性位置，只换坐标系描述。
    #[test]
    fn comet_capture_preserves_inertial_state() {
        let mut w = circle_world();
        let (star, planet) = {
            let mut g = FrameGraph::new();
            let root = g.add_root_leveled(FrameLevel::Star);
            let planet = g
                .add_child_leveled(
                    root,
                    Offset::new(1.5e11, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Planet,
                )
                .unwrap();
            *w.frames_mut().graph_mut() = g;
            (root, planet)
        };

        let mut b = satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 0.1);
        b = b.gravity_scale(0.0);
        let comet = w.insert_body(b);
        // 日心坐标：离行星 1e7 m（在希尔球内）。
        let helio_x = 1.5e11 + 1.0e7;
        w.assign_frame_local(comet, star, Position::new(helio_x, 0.0, 0.0))
            .expect("heliocentric");
        let v_helio = Vector::new(0.0, 30.0e3, 0.0);
        w.frames_mut().set_velocity(comet, v_helio);

        let before = w.frames().state(comet).unwrap();
        let before_in_root = w
            .frames()
            .graph()
            .position_in_root(star, before.position)
            .unwrap();

        assert!(
            w.reparent_frame(comet, planet).is_ok(),
            "capture must succeed"
        );
        let after = w.frames().state(comet).unwrap();
        assert_eq!(after.frame, planet, "comet now belongs to the planet");
        assert_eq!(
            after.position.xyz().0,
            1.0e7,
            "captured coordinate must be planet-relative, got {:.6e}",
            after.position.xyz().0
        );
        // 惯性位置不变（两级都是静止帧 → 换基精确）。
        let after_in_root = w
            .frames()
            .graph()
            .position_in_root(planet, after.position)
            .unwrap();
        assert_eq!(
            after_in_root.to_vector().x.to_bits(),
            before_in_root.to_vector().x.to_bits(),
            "capture must not move the comet in inertial space"
        );
        assert_eq!(
            after.velocity.y, v_helio.y,
            "no rotation → velocity basis change is identity"
        );

        // 捕获后能在行星帧里继续积分（这才是「被捕获」的操作意义）。
        let mut src = CelestialSource::new(
            get_celestial_body(CelestialBodyId::Earth),
            get_celestial_body(CelestialBodyId::Earth).max_degree,
        );
        src.position = Vector::ZERO;
        src.frame = Some(planet);
        w.add_celestial(src);
        let start = w.frames().state(comet).unwrap().position;
        for _ in 0..30 {
            assert!(matches!(w.step(1.0), StepResult::Stepped(_)));
        }
        let end = w.frames().state(comet).unwrap().position;
        assert!(
            (end - start).length() > 1.0,
            "captured comet must keep integrating in the new frame"
        );
    }

    /// 逃逸是同一个入口的反向调用；跨根必须拒绝且**不半写**。
    #[test]
    fn comet_escape_is_the_inverse_of_capture() {
        let mut w = circle_world();
        let (star, planet) = {
            let mut g = FrameGraph::new();
            let root = g.add_root_leveled(FrameLevel::Star);
            let planet = g
                .add_child_leveled(
                    root,
                    Offset::new(1.5e11, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Planet,
                )
                .unwrap();
            *w.frames_mut().graph_mut() = g;
            (root, planet)
        };
        let mut b = satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 0.1);
        b = b.gravity_scale(0.0);
        let comet = w.insert_body(b);
        w.assign_frame_local(comet, planet, Position::new(1.0e7, 0.0, 0.0))
            .unwrap();

        assert!(w.reparent_frame(comet, star).is_ok(), "escape must succeed");
        let st = w.frames().state(comet).unwrap();
        assert_eq!(st.frame, star);
        assert_eq!(
            st.position.xyz().0,
            1.5e11 + 1.0e7,
            "escaping restores heliocentric coordinates"
        );

        // 逃逸到不同根 → 拒绝，且不改状态。
        let other = w
            .frames_mut()
            .graph_mut()
            .add_root_leveled(FrameLevel::Star);
        let before = w.frames().state(comet).unwrap();
        assert!(
            w.reparent_frame(comet, other).is_err(),
            "different root must be rejected"
        );
        assert_eq!(
            w.frames().state(comet).unwrap(),
            before,
            "a rejected capture must not partially write"
        );
    }

    // ------------------------------------------ n-body 源也必须带帧

    /// 跨帧 **n-body 互引力**：探针在行星帧，引力源是一个住在**恒星帧**的刚体。
    ///
    /// 这条同时给反证与正证：
    ///
    /// - 根帧口径（源用 `translation` 缓存视图、探针用帧原点）在 5 级链上会把
    ///   `1.5e11 m` 的间距打成个位数有效数字 → 加速度量级完全错。
    /// - NCA 口径（源按自己的帧降到探针帧）给出正确的 `GM/r²`。
    ///
    /// 场景刻意让源落在行星位置（`r = 7e6 m` 时 `GM/r² ≈ 8.14 m/s²`），这样
    /// 「量级对不对」一眼可判。
    #[test]
    fn nbody_gravity_crosses_frames_via_nca() {
        let gm_earth = get_celestial_body(CelestialBodyId::Earth).gm;
        let mut w = circle_world();
        let planet = {
            let mut g = FrameGraph::new();
            let universe = g.add_root_leveled(FrameLevel::Universe);
            let galaxy = g
                .add_child_leveled(
                    universe,
                    Offset::new(1e26, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Galaxy,
                )
                .unwrap();
            let sector = g
                .add_child_leveled(
                    galaxy,
                    Offset::new(1e22, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Sector,
                )
                .unwrap();
            let star = g
                .add_child_leveled(
                    sector,
                    Offset::new(1e19, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Star,
                )
                .unwrap();
            let planet = g
                .add_child_leveled(
                    star,
                    Offset::new(1.5e11, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Planet,
                )
                .unwrap();
            *w.frames_mut().graph_mut() = g;
            (star, planet)
        };
        let (star, planet) = planet;

        // 源：固定体，住在**恒星帧**、坐标等于行星所在处（恒星帧里的 1.5e11）。
        let mass = gm_earth / 6.674e-11;
        let mut src_b = mps_cosmos::bodies::fixed_body_builder(Vector::ZERO);
        src_b = src_b.gravity_scale(0.0);
        let src = w.insert_body(src_b);
        w.assign_frame_local(src, star, Position::new(1.5e11, 0.0, 0.0))
            .unwrap();
        w.add_n_body(src, mass);
        w.frames_mut().set_velocity(src, Vector::ZERO);

        // 探针：行星帧里离行星 7000 km。
        let mut pb = satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 0.1);
        pb = pb.gravity_scale(0.0);
        let probe = w.insert_body(pb);
        w.assign_frame_local(probe, planet, Position::new(7.0e6, 0.0, 0.0))
            .unwrap();

        // 一步：读回帧内速度增量（源在 +x 方向，探针在 +x → 加速度朝 −x）。
        w.step(1.0);
        let st = w.frames().state(probe).unwrap();
        let expected = gm_earth / (7.0e6 * 7.0e6); // ≈ 8.14 m/s²
        let mag = st.velocity.length();
        assert!(
            (mag / expected - 1.0).abs() < 0.05,
            "n-body magnitude must match GM/r² ≈ {expected:.3} m/s², got {mag:.3e} \
             (root-based localization would be off by orders of magnitude here)"
        );
        assert!(
            st.velocity.x < 0.0,
            "gravity must pull the probe toward the source (−x), got vx = {:.3e}",
            st.velocity.x
        );

        // 反证：把两者的**根帧缓存视图**相减（旧口径）。`1e26` 处 ulp 是 `1.6e10 m`，
        // `7e6` 的间距连一个 ulp 都不到——根帧口径下它**整个塌成 0**，而不是
        // 「差一点」。这才是源必须带帧的理由：位移根本没被表示出来，不是精度不够。
        let graph = w.frames().graph();
        let probe_root = graph.position_in_root(planet, st.position).unwrap();
        let src_root = graph
            .position_in_root(star, Position::new(1.5e11, 0.0, 0.0))
            .unwrap();
        let root_gap = (src_root - probe_root).length();
        assert!(
            root_gap < 1.0e3,
            "root-based gap must collapse to ~0 (7e6 is far below one ulp at 1e26), got {root_gap:.3e} m"
        );
    }

    /// 不带帧的 n-body 源仍走根帧口径——**不回归**，但也不是精确路径。
    ///
    /// 这条钉的是「默认路径零变化」：源不带帧时行为与改动前一致，宿主不会被这次
    /// 改动悄悄改变数值。
    #[test]
    fn unframed_nbody_source_keeps_the_root_path() {
        let gm_earth = get_celestial_body(CelestialBodyId::Earth).gm;
        let mut w = circle_world();
        let planet = {
            let mut g = FrameGraph::new();
            let root = g.add_root_leveled(FrameLevel::Star);
            let planet = g
                .add_child_leveled(
                    root,
                    Offset::new(1.5e11, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Planet,
                )
                .unwrap();
            *w.frames_mut().graph_mut() = g;
            planet
        };

        // 源不带帧：根帧坐标就在行星处（1.5e11）。
        let mass = gm_earth / 6.674e-11;
        let mut src_b = mps_cosmos::bodies::fixed_body_builder(Vector::new(1.5e11, 0.0, 0.0));
        src_b = src_b.gravity_scale(0.0);
        let src = w.insert_body(src_b);
        w.add_n_body(src, mass);

        let mut pb = satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 0.1);
        pb = pb.gravity_scale(0.0);
        let probe = w.insert_body(pb);
        w.assign_frame_local(probe, planet, Position::new(7.0e6, 0.0, 0.0))
            .unwrap();

        w.step(1.0);
        let st = w.frames().state(probe).unwrap();
        let expected = gm_earth / (7.0e6 * 7.0e6);
        assert!(
            (st.velocity.length() / expected - 1.0).abs() < 0.05,
            "an unframed source still produces the right magnitude: got {:.3e}, want {expected:.3e}",
            st.velocity.length()
        );
    }

    // ------------------------------------------ 星域是 i64 均匀格点

    /// 星域帧的原点**必须**由格点算出：`add_sector` 不接受自由偏移。
    ///
    /// 这条钉的是「均匀格点不可绕过」：一旦允许随便给原点，`index × edge` 的
    /// 精确性与「相邻间距恒等于边长」就都不再成立。
    #[test]
    fn sector_frames_derive_origin_from_the_lattice() {
        let lattice = SectorLattice::new(53).unwrap();
        let mut g = FrameGraph::new();
        let galaxy = g.add_root_leveled(FrameLevel::Galaxy);

        let idx = SectorIndex::new(3, -2, 7);
        let sector = g.add_sector(galaxy, lattice, idx).unwrap();
        let f = g.frame(sector).unwrap();
        assert_eq!(f.level(), Some(FrameLevel::Sector));
        assert_eq!(f.sector(), Some((idx, 53)));
        // 原点 = index × 2^53，逐位精确。
        assert_eq!(
            f.origin().xyz().0.to_bits(),
            (3.0 * lattice.edge()).to_bits()
        );
        assert_eq!(
            f.origin().xyz().1.to_bits(),
            (-2.0 * lattice.edge()).to_bits()
        );

        // 层级：星域挂在星系下合法；挂在行星下不合法。
        let planet = {
            let star = g
                .add_child_leveled(
                    galaxy,
                    Offset::new(1e17, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::Star,
                )
                .unwrap();
            g.add_child_leveled(
                star,
                Offset::new(1.5e11, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Planet,
            )
            .unwrap()
        };
        assert_eq!(
            g.add_sector(planet, lattice, SectorIndex::ORIGIN),
            Err(FrameError::LevelOutOfOrder {
                parent: FrameLevel::Planet,
                child: FrameLevel::Sector,
            })
        );

        // 超范围索引被拒（原点不再精确）。
        assert_eq!(
            g.add_sector(
                galaxy,
                lattice,
                SectorIndex::new(mps_cosmos::sector::MAX_SECTOR_INDEX + 1, 0, 0)
            ),
            Err(FrameError::SectorIndexOutOfRange)
        );
    }

    /// `sector_of` 与格点归属一致：把星系坐标查成索引，与帧表里的索引相同。
    #[test]
    fn sector_of_matches_the_lattice_assignment() {
        let lattice = SectorLattice::new(53).unwrap();
        let mut g = FrameGraph::new();
        let galaxy = g.add_root_leveled(FrameLevel::Galaxy);
        // 先没有星域帧 → 无从谈归属。
        assert!(
            g.sector_of(Position::ORIGIN).is_none(),
            "no lattice in the graph yet → no sector assignment"
        );

        let idx = SectorIndex::new(11, -4, 2);
        g.add_sector(galaxy, lattice, idx).unwrap();
        // 该星域**内部**的一点应查回同一索引。局部坐标语义是 `[0, edge)`——
        // 用负数会落到相邻星域（那是正确行为，不是 bug）。
        let inside = lattice
            .to_galaxy(Position::new(1.0e13, 2.0e12, 3.0e12), idx)
            .unwrap();
        assert_eq!(g.sector_of(inside), Some(idx));

        // 星系原点落在 0 号星域（格点均匀铺满全空间，包括负半轴）。
        assert_eq!(g.sector_of(Position::ORIGIN), Some(SectorIndex::ORIGIN));
        assert_eq!(
            g.sector_of(Position::new(-1.0, -1.0, -1.0)),
            Some(SectorIndex::new(-1, -1, -1))
        );
    }

    /// 相邻星域之间的换算逐位精确：`position_in` 只做一次加减。
    #[test]
    fn adjacent_sector_conversion_is_bit_exact() {
        let lattice = SectorLattice::new(53).unwrap();
        let mut g = FrameGraph::new();
        let galaxy = g.add_root_leveled(FrameLevel::Galaxy);
        let a = g
            .add_sector(galaxy, lattice, SectorIndex::new(0, 0, 0))
            .unwrap();
        let b = g
            .add_sector(galaxy, lattice, SectorIndex::new(1, 0, 0))
            .unwrap();

        // 星域 A 内接近右边界的一点，换到星域 B 里应当落在左边界附近。
        let edge = lattice.edge();
        let near_edge = Position::new(edge - 1.0e9, 0.0, 0.0);
        let in_b = g.position_in(b, near_edge, a).unwrap();
        assert!(
            in_b.xyz().0 < 0.0 && (in_b.xyz().0 + 1.0e9).abs() < 1.0,
            "crossing the boundary subtracts exactly one edge, got {:.6e}",
            in_b.xyz().0
        );
        // 往返逐位。
        let back = g.position_in(a, in_b, b).unwrap();
        assert_eq!(back.xyz().0.to_bits(), near_edge.xyz().0.to_bits());
        assert_eq!(back.xyz().1.to_bits(), near_edge.xyz().1.to_bits());
        assert_eq!(back.xyz().2.to_bits(), near_edge.xyz().2.to_bits());
    }
    /// `translate_all` 对**每条链只生效一次**：深度 `d` 的帧根位置不该偏移 `d × offset`。
    ///
    /// `origin` 是**相对父帧**的位移，`origin_in_root` 把整条链加起来（**不含根帧**）。
    /// 所以「给每层都加 offset」会让深度 `d` 的帧偏移 `d × offset`——这是曾经的真 bug，
    /// 实测深度 4 的帧偏移 `-4e9` 而期望 `-1e9`。
    ///
    /// 修法：只给**根帧的直接子帧**加，整条链的和才恰好变化一次 `offset`。
    #[test]
    fn translate_all_shifts_each_chain_by_exactly_once() {
        let mut g = FrameGraph::new();
        let root = g.add_root();
        // 建一条深度 4 的链：root → a → b → c → d
        let a = g.add_child(root, Offset::new(1.0, 0.0, 0.0), None).unwrap();
        let b = g.add_child(a, Offset::new(2.0, 0.0, 0.0), None).unwrap();
        let c = g.add_child(b, Offset::new(4.0, 0.0, 0.0), None).unwrap();
        let d = g.add_child(c, Offset::new(8.0, 0.0, 0.0), None).unwrap();

        let depth = g.depth(d).expect("depth");
        assert_eq!(depth, 4, "root → a → b → c → d");

        let before: Vec<f64> = [a, b, c, d]
            .iter()
            .map(|id| g.origin_in_root(*id).unwrap().xyz().0)
            .collect();
        let offset = Offset::new(100.0, 0.0, 0.0);
        g.translate_all(offset);
        let after: Vec<f64> = [a, b, c, d]
            .iter()
            .map(|id| g.origin_in_root(*id).unwrap().xyz().0)
            .collect();

        for (i, (b0, a0)) in before.iter().zip(after.iter()).enumerate() {
            let moved = a0 - b0;
            assert!(
                (moved - 100.0).abs() < 1e-9,
                "frame {i}: root origin must shift by exactly one offset (100), got {moved}. \
                 Shifting every frame's origin makes it depth × offset."
            );
        }
        // 根帧自己的 origin 没有意义（`origin_in_root` 不含根帧），也不该被当锚点。
        assert_eq!(
            g.origin_in_root(root).unwrap().xyz().0,
            0.0,
            "the root frame IS the origin; its own offset field is never applied"
        );
    }
}
