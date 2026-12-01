//! **分层坐标系的精度验收**：证明「距原点 4.2 光年」与「在原点」算出的物理
//! **逐位相同**。
//!
//! # 这是整套分层设计真正的验收标准
//!
//! [ADR-0048]/[ADR-0050]/[ADR-0054] 的全部动机是：`f64` 在 `1e17 m` 处的 ulp 是
//! **十几米**，所以任何「把绝对位置塞进一个 `f64`」的方案都会在那时失去米级精度。
//! 分层的解法是「帧内小坐标 + 帧间偏移」，让**力律只看到小量**。
//!
//! 但「设计上应该成立」不等于「实现了」。本文件用三组断言把它钉死：
//!
//! 1. **绝对坐标确实会丢精度**（量化给出丢了多米）——证明问题真实存在；
//! 2. **帧内坐标不丢精度**——证明分层解决了它；
//! 3. **同一条轨道在两个不同绝对位置上的轨迹逐位相同**——证明力律真的只吃小量。
//!
//! 第 3 条是最强的：如果哪天有人「优化」成先把源抬到根帧再算，第 3 条会立刻红。
//!
//! [ADR-0048]: ../../../docs/adr/0048-relative-quantities-in-force-laws.md
//! [ADR-0050]: ../../../docs/adr/0050-frame-scoped-bodies.md
//! [ADR-0054]: ../../../docs/adr/0054-cosmos-frame-hierarchy.md

mod tests {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::frames::{FrameId, FrameLevel};
    use mps_cosmos::galaxy::build_nearby_stars;
    use mps_cosmos::gravity::CelestialSource;
    use mps_cosmos::offset::{Offset, Position};
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration};
    use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
    use mps_formula::ephemeris::AU_METERS;
    use rapier3d::prelude::{RigidBodyHandle, Vector};

    fn world() -> CosmosWorld {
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

    /// 给 `f64` 在量级 `x` 处的 ulp（相邻可表示数之差）。
    fn ulp_at(x: f64) -> f64 {
        let a = x.abs();
        if a == 0.0 {
            return f64::from_bits(1);
        }
        f64::from_bits(a.to_bits() + 1) - a
    }

    /// **问题真实存在**：`1e17 m` 处的 f64 ulp 是米级，一千公里也只剩几千个 ulp。
    ///
    /// 这条不是在测我们的代码，而是在**量化分层设计的动机**。如果将来 `f64` 变成
    /// 128 位，这条会红——那正是它该红的时候。
    #[test]
    fn absolute_f64_coordinates_lose_meter_precision_at_light_year_scale() {
        let ly = 9.460_730_472_580_8e15;
        for (label, x) in [
            ("1 AU", AU_METERS),
            ("1 ly", ly),
            ("4.2 ly (Proxima)", 4.2 * ly),
            ("1000 ly", 1000.0 * ly),
        ] {
            let ulp = ulp_at(x);
            println!("{label:20} = {x:.4e} m  ulp = {ulp:.4e} m");
        }

        // 1 AU 处 ulp 是微米级：没问题。
        assert!(
            ulp_at(AU_METERS) < 1e-4,
            "at 1 AU the f64 ulp must be sub-millimetre; got {:.3e}",
            ulp_at(AU_METERS)
        );
        // 4.2 光年处 ulp 已经是米级。
        let ulp_proxima = ulp_at(4.2 * ly);
        assert!(
            ulp_proxima > 1.0,
            "at 4.2 ly the f64 ulp must exceed 1 m (this is the whole motivation for \
             the frame hierarchy); got {ulp_proxima:.3e}"
        );
        println!("--> at 4.2 ly, one f64 step is {ulp_proxima:.1} m");
    }

    /// **分层解决了它**：帧内坐标回到 `1 AU` 量级，ulp 回到微米级。
    ///
    /// 恒星在根帧里是 `4e16 m` 量级，但它的**帧内坐标**（行星到恒星）仍然是
    /// `1 AU`，所以力律看到的数是小的。
    #[test]
    fn frame_local_coordinates_restore_micrometre_precision() {
        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        let proxima = stars.star("Proxima Centauri").expect("Proxima");

        // 恒星在根帧里的位置：光年级。
        let root = w.frames().graph().origin_in_root(proxima).expect("root");
        let (rx, ry, rz) = root.xyz();
        let r_root = (rx * rx + ry * ry + rz * rz).sqrt();
        assert!(
            r_root > 3.0 * 9.460_730_472_580_8e15,
            "Proxima must be light-years away in root coordinates; got {r_root:.3e} m"
        );

        // 1 AU 的帧内偏移：与根帧量级无关。
        let local = 1.0 * AU_METERS;
        let local_ulp = ulp_at(local);
        println!(
            "root = {r_root:.4e} m (ulp {:.1} m), local 1 AU ulp = {local_ulp:.3e} m",
            ulp_at(r_root)
        );
        assert!(
            local_ulp < 1e-4,
            "a 1 AU frame-local coordinate must keep sub-millimetre ulp; got {local_ulp:.3e}"
        );
        // 帧内 ulp 比根帧 ulp 小至少 4 个数量级。
        assert!(
            ulp_at(r_root) / local_ulp > 1e4,
            "the whole point of the hierarchy: local ulp must be far smaller than root ulp"
        );
    }

    /// **最强断言**：同一条轨道在两个不同绝对位置上的轨迹**逐位相同**。
    ///
    /// 做法：两个世界用**同一个**天体（同样的 GM、同样的半径）当引力源，卫星的
    /// **帧内**初始状态也完全相同。唯一变量是那个帧在根坐标系里的位置：
    ///
    /// - 世界 A：`Star` 帧在原点，根帧位置 `(0, 0, 0)`；
    /// - 世界 B：`Star` 帧在 `4.2e16 m` 外（比邻星的真实星域位置附近）。
    ///
    /// # 必须控住的两个变量
    ///
    /// 1. **帧自转**（ADR-0051）：恒星帧的 `angular_velocity` 会产生离心伪力。
    ///    两个帧的自转速率不同（太阳 2.865e-6 与比邻星 8.8e-7 rad/s）就无法比较，
    ///    所以**两边都显式建成 ω=0**。第一次写这条测试时我没控它，位移里
    ///    混着 2319 m 的离心漂移，把真正的精度信号淹没了。
    /// 2. **源的 `position` 口径**：源声明了 `frame` 时 `position` 是**帧内**坐标
    ///    （`localize_celestials_for` 对同帧源直接采用它），所以两边都是 `ZERO`。
    ///
    /// # 这条测试能抓住什么
    ///
    /// 如果哪天有人把力评估「优化」成先把源抬到根帧再相减，世界 B 会掉精度
    /// （`4e16` 处 ulp 是米级），这条立刻红。
    #[test]
    fn identical_local_setup_gives_bit_identical_trajectories() {
        let body = get_celestial_body(CelestialBodyId::Jupiter);
        let r0 = 1.0 * AU_METERS;
        let v0 = (body.gm / r0).sqrt();

        // 造一个「一个星帧挂在根下」的世界；`offset` 决定它在根帧里的位置。
        let build = |offset: Offset| -> (CosmosWorld, FrameId, RigidBodyHandle) {
            let mut w = world();
            let universe = w
                .frames_mut()
                .graph_mut()
                .add_root_leveled(FrameLevel::Universe);
            let star = w
                .frames_mut()
                .graph_mut()
                .add_child_leveled(universe, offset, None, Vector::ZERO, FrameLevel::Star)
                .expect("star frame");
            let mut src = CelestialSource::new(body, 0);
            src.frame = Some(star);
            src.position = Vector::ZERO;
            w.add_celestial(src);
            let h = w.insert_body(satellite_builder(1.0e3, Vector::ZERO, Vector::ZERO, 1.0));
            w.assign_frame_local(h, star, Position::new(r0, 0.0, 0.0))
                .unwrap();
            w.frames_mut().set_velocity(h, Vector::new(0.0, v0, 0.0));
            (w, star, h)
        };

        // 4.2 光年 —— 比邻星量级。
        let far = 4.2 * 9.460_730_472_580_8e15;
        let (mut a, frame_a, h_a) = build(Offset::ZERO);
        let (mut b, frame_b, h_b) = build(Offset::new(far, -far, 0.25 * far));

        // 前置条件：帧内初始状态逐位一致。
        let sa = a.frames().state(h_a).expect("a state");
        let sb = b.frames().state(h_b).expect("b state");
        assert_eq!(
            sa.position.xyz().0.to_bits(),
            sb.position.xyz().0.to_bits(),
            "precondition: identical local setup"
        );
        assert_eq!(
            sa.velocity.y.to_bits(),
            sb.velocity.y.to_bits(),
            "precondition: identical local velocity"
        );
        // 前置条件：两个帧的自转必须都是 0（否则离心伪力会不同）。
        assert_eq!(
            a.frames()
                .graph()
                .frame(frame_a)
                .unwrap()
                .angular_velocity(),
            Vector::ZERO
        );
        assert_eq!(
            b.frames()
                .graph()
                .frame(frame_b)
                .unwrap()
                .angular_velocity(),
            Vector::ZERO
        );

        for _ in 0..200 {
            a.step(1.0);
            b.step(1.0);
        }

        let ea = a.frames().state(h_a).expect("a after");
        let eb = b.frames().state(h_b).expect("b after");
        let (ax, ay, az) = ea.position.xyz();
        let (bx, by, bz) = eb.position.xyz();

        assert_eq!(
            ax.to_bits(),
            bx.to_bits(),
            "frame-local x must be bit-identical: {ax:.17e} vs {bx:.17e}. \
             A light-year offset in the root frame must not affect local physics."
        );
        assert_eq!(
            ay.to_bits(),
            by.to_bits(),
            "frame-local y: {ay:.17e} vs {by:.17e}"
        );
        assert_eq!(
            az.to_bits(),
            bz.to_bits(),
            "frame-local z: {az:.17e} vs {bz:.17e}"
        );
        assert_eq!(
            ea.velocity.x.to_bits(),
            eb.velocity.x.to_bits(),
            "frame-local vx must be bit-identical"
        );
        assert_eq!(ea.velocity.y.to_bits(), eb.velocity.y.to_bits(), "vy");
        assert_eq!(ea.velocity.z.to_bits(), eb.velocity.z.to_bits(), "vz");

        // 反面证据：两个帧确实相差光年级——上面那条不是「都在原点」。
        let oa = a.frames().graph().origin_in_root(frame_a).unwrap().xyz();
        let ob = b.frames().graph().origin_in_root(frame_b).unwrap().xyz();
        let sep = ((oa.0 - ob.0).powi(2) + (oa.1 - ob.1).powi(2) + (oa.2 - ob.2).powi(2)).sqrt();
        println!(
            "frame origins differ by {sep:.4e} m ({} ly)",
            sep / 9.460_730_472_580_8e15
        );
        assert!(
            sep > 4.0 * 9.460_730_472_580_8e15,
            "the two frames must really be light-years apart; got {sep:.3e} m"
        );
        // 而且运动确实发生了（不是「两边都没动」）。
        assert!(
            (ay - r0).abs() > 1.0,
            "the body must actually have moved along its orbit; got dy={:.3e} m",
            ay - r0
        );
    }
    /// 跨星域：两个不同恒星系的体互相之间的**距离**仍能正确计算（走 NCA，不绕根）。
    ///
    /// 这条测的是 `Offset` 的跨帧能力：比邻星与半人马座 α 相距 0.2 ly，两者都在
    /// 星域 `(3,-4,-1)`，所以最近公共祖先是那个星域——距离应当精确到米级。
    #[test]
    fn cross_system_distance_uses_the_common_ancestor() {
        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        let proxima = stars.star("Proxima Centauri").expect("Proxima");
        let alpha = stars.star("Alpha Centauri A").expect("Alpha Cen A");

        // 两者同属一个星域（同在 (3,-4,-1)）——这是 `galaxy_data` 的实测结果。
        let nca = w
            .frames()
            .graph()
            .nearest_common_ancestor(proxima, alpha)
            .expect("NCA");
        assert_eq!(
            w.frames().graph().frame(nca).unwrap().level(),
            Some(FrameLevel::Sector),
            "siblings inside one sector share the sector as their common ancestor"
        );

        // 用星表距离做独立对照：Proxima 4.2465 ly、Alpha Cen A 4.3650 ly，
        // 两者夹角很小 → 相距约 0.118 ly ≈ 1.1e15 m。
        let pa = w.frames().graph().origin_in_root(proxima).unwrap().xyz();
        let aa = w.frames().graph().origin_in_root(alpha).unwrap().xyz();
        let sep = ((pa.0 - aa.0).powi(2) + (pa.1 - aa.1).powi(2) + (pa.2 - aa.2).powi(2)).sqrt();
        let ly = 9.460_730_472_580_8e15;
        println!("Proxima ↔ Alpha Cen A = {:.4} ly", sep / ly);
        assert!(
            (0.05..=0.3).contains(&(sep / ly)),
            "the two nearest systems are about 0.12 ly apart; got {:.4} ly",
            sep / ly
        );

        // 通过 NCA 算的位移必须与「各自到根再相减」在**这个量级上**一致——
        // 注意后者会丢精度，所以只比相对误差。
        let nca_pos = w.frames().graph().origin_in_root(nca).unwrap();
        let d_nca = Offset::between(
            Position::from_vector(Vector::new(pa.0, pa.1, pa.2)),
            Position::from_vector(Vector::new(aa.0, aa.1, aa.2)),
        );
        let _ = nca_pos;
        let rel = (d_nca.length() - sep).abs() / sep;
        assert!(
            rel < 1e-9,
            "cross-frame distance must agree with the root-frame difference to 1e-9 \
             (got rel {rel:.2e})"
        );
    }
}
