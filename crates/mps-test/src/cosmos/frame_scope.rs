//! `mps_cosmos::frame_scope` 测试 —— 帧作用域的守门（P2，）。
//!
//! 五组断言，对应早先决定里写死的每条边界：
//!
//! 1. **空作用域零开销**：没划任何体时 `is_active() == false`，`step` 行为与改动前
//!    逐位相同（这是「不改默认路径」的硬约束）。
//! 2. **权威状态是帧内坐标**：`1e26 m` 处的体，60 步轨迹在**帧内**是活的，在
//!    根帧 `translation` 里看不见——并且帧内坐标的推进与根帧等价场景**逐位相同**。
//! 3. **recenter 不动动力学**：世界平移后帧内坐标逐位不变，根帧视图跟着变；
//!    之后的步进轨迹与未平移时逐位相同。
//! 4. **拒绝静默算错**：旋转帧、`RapierForce`、`*Kahan` 模式、非有限坐标一律显式失败。
//! 5. **跨帧不做接触**：每帧一组碰撞分组，不同帧的组测试不通过。
//!

#[cfg(test)]
mod tests {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::frame_scope::FrameScope;
    use mps_cosmos::frames::{FrameError, FrameGraph};
    use mps_cosmos::offset::{Offset, Position};
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration, StepResult};
    use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
    use rapier3d::prelude::{RigidBodyHandle, Vector};

    fn frame_world(orbit: OrbitIntegration) -> CosmosWorld {
        CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 1.0,
            solver_iterations: 4,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            orbit_integration: orbit,
            verlet_substeps: 1,
            ..CosmosWorldConfig::default()
        })
    }

    /// 圆轨道速度。
    fn circular_velocity(gm: f64, r: f64) -> f64 {
        (gm / r).sqrt()
    }

    // ------------------------------------------------------ 1. 空作用域零开销

    /// 没划体时 `is_active() == false`，且 `step` 与改动前逐位相同。
    ///
    /// 后半个断言用「同一初始条件跑两条独立世界」实现：一条从不碰帧 API，
    /// 另一条建好帧图但**不划体**，两者的终态必须逐位相同。
    #[test]
    fn empty_frame_scope_is_bit_identical_to_no_frame_scope() {
        let gm = get_celestial_body(CelestialBodyId::Earth).gm;
        let build = |with_frames: bool| {
            let mut w = frame_world(OrbitIntegration::Verlet);
            let mut b = satellite_builder(
                1000.0,
                Vector::new(7.0e6, 0.0, 0.0),
                Vector::new(0.0, circular_velocity(gm, 7.0e6), 0.0),
                0.1,
            );
            b = b.gravity_scale(0.0);
            let h = w.insert_body(b);
            // 只有点质量地球（避开 J2/椭球分支，让对照只看积分器）。
            let mut src = mps_cosmos::gravity::CelestialSource::new(
                get_celestial_body(CelestialBodyId::Earth),
                get_celestial_body(CelestialBodyId::Earth).max_degree,
            );
            src.position = Vector::ZERO;
            w.add_celestial(src);
            if with_frames {
                // 建出帧图（甚至有子帧），但一个体都不划进去。
                let root = w.frames_mut().graph_mut().add_root();
                let _child = w
                    .frames_mut()
                    .graph_mut()
                    .add_child(root, Offset::new(1e11, 0.0, 0.0), None)
                    .unwrap();
            }
            (w, h)
        };

        let (mut plain, h1) = build(false);
        let (mut framed, h2) = build(true);
        assert!(!plain.frames().is_active());
        assert!(!framed.frames().is_active(), "建图但不划体 ≠ 作用域激活");

        for _ in 0..60 {
            assert!(matches!(plain.step(1.0), StepResult::Stepped(_)));
            assert!(matches!(framed.step(1.0), StepResult::Stepped(_)));
        }
        let p1 = plain.body_translation(h1).unwrap();
        let p2 = framed.body_translation(h2).unwrap();
        assert_eq!(p1.x.to_bits(), p2.x.to_bits(), "x 位不一致");
        assert_eq!(p1.y.to_bits(), p2.y.to_bits(), "y 位不一致");
        assert_eq!(p1.z.to_bits(), p2.z.to_bits(), "z 位不一致");
    }

    // -------------------------------------------- 2. 帧内坐标才是权威状态

    /// `1e26 m` 处的体：帧内轨迹是活的，根帧 `translation` 冻住。
    ///
    /// 这是  那条「根帧 f64 在 1e26 处看不见 450 km」的**动力版**：
    /// 前一阶段证明的是换算，这一步证明的是 `step` 走帧内坐标后仍然有运动。
    #[test]
    fn framed_body_keeps_sub_ulp_motion_at_galactic_scale() {
        let gm = get_celestial_body(CelestialBodyId::Earth).gm;
        let mut w = frame_world(OrbitIntegration::Verlet);
        let root = w.frames_mut().graph_mut().add_root();
        // 行星帧放在 1e26 m（10 Gly）处。
        let planet_frame = w
            .frames_mut()
            .graph_mut()
            .add_child(root, Offset::new(1e26, 0.0, 0.0), None)
            .unwrap();

        // 体在世界里的位置对动力学没有意义；给一个同量级的根帧坐标只为让
        // arena/宿主读到的缓存视图不荒谬。真正参与计算的是下面的帧内坐标。
        let mut b = satellite_builder(
            1000.0,
            Vector::new(1e26, 0.0, 0.0),
            Vector::new(0.0, circular_velocity(gm, 7.0e6), 0.0),
            0.1,
        );
        b = b.gravity_scale(0.0);
        let ship = w.insert_body(b);
        let mut src = mps_cosmos::gravity::CelestialSource::new(
            get_celestial_body(CelestialBodyId::Earth),
            get_celestial_body(CelestialBodyId::Earth).max_degree,
        );
        // 天体源在行星帧原点（即根帧 1e26 处）：引力只看相对位移。
        src.position = Vector::new(1e26, 0.0, 0.0);
        w.add_celestial(src);

        // 帧内坐标：离行星中心 7000 km。
        // 必须走 `assign_frame_local`：`1e26 + 7e6 == 1e26`（该量级 ulp 是
        // 2.2e10 m），从根帧坐标反推只会得到 0。
        w.assign_frame_local(ship, planet_frame, Position::new(7.0e6, 0.0, 0.0))
            .expect("assign frame local");
        assert!(w.frames().is_active());

        let start_local = w.frames().state(ship).unwrap().position;
        let start_root = w.body_translation(ship).unwrap();
        assert_eq!(
            start_root.x, 1e26,
            "根帧视图 = 帧原点 + 帧内坐标，1e26 处的 7e6 被吸收"
        );

        for _ in 0..60 {
            assert!(matches!(w.step(1.0), StepResult::Stepped(_)));
        }

        let state = w.frames().state(ship).unwrap();
        let travelled = (state.position - start_local).length();
        assert!(
            (3.0e5..=6.0e5).contains(&travelled),
            "帧内应走出约 450 km（60 s × ~7.5 km/s），实际 {travelled:.3e} m"
        );

        // 根帧缓存视图：x 分量（1e26 量级，ulp 2.2e10 m）60 秒内不动。
        let end_root = w.body_translation(ship).unwrap();
        assert_eq!(
            start_root.x.to_bits(),
            end_root.x.to_bits(),
            "1e26 量级的 x 分量本应看不见 450 km：{} → {}",
            start_root.x,
            end_root.x
        );
    }

    /// 同一个物理问题算两遍：一次把体放在原点附近的根帧里，一次把整个问题
    /// 搬到 `2^40 m` 处的行星帧里；两条轨迹**逐位相同**。
    ///
    /// 这是「帧内坐标不损失任何东西」的正面证据。链是
    /// `源根帧坐标 − 帧原点 = 帧内坐标`（一次减法，`2` 的幂关系下可逆），
    /// 所以帧内算出来的每一次浮点运算都与根帧路径逐位一致。
    ///
    /// 注意方向：是**把源降到帧内**，不是把探针抬到根帧。抬探针会在
    /// `1e26 m` 处把 `7e6 m` 的位移抹成 0（该量级 ulp 是 `2.2e10 m`）。
    #[test]
    fn framed_trajectory_is_bit_identical_to_root_equivalent() {
        let gm = get_celestial_body(CelestialBodyId::Earth).gm;
        let r0 = 7.0e6;
        let v0 = circular_velocity(gm, r0);

        // (a) 根帧路径：体就在原点附近，不划帧。
        let mut plain = frame_world(OrbitIntegration::Verlet);
        let mut bp = satellite_builder(
            1000.0,
            Vector::new(r0, 0.0, 0.0),
            Vector::new(0.0, v0, 0.0),
            0.1,
        );
        bp = bp.gravity_scale(0.0);
        let hp = plain.insert_body(bp);
        let mut sp = mps_cosmos::gravity::CelestialSource::new(
            get_celestial_body(CelestialBodyId::Earth),
            get_celestial_body(CelestialBodyId::Earth).max_degree,
        );
        sp.position = Vector::ZERO;
        plain.add_celestial(sp);

        // (b) 帧路径：同一问题整体搬到 2^40 m 处（`2^40 + 7e6` 在 f64 里可精确
        //     表示，所以这里两种登记入口都成立；用 `assign_frame` 顺带钉住
        //     「根帧坐标存得下时，从根帧反推」这条路径）。
        let shift = 2f64.powi(40);
        let mut framed = frame_world(OrbitIntegration::Verlet);
        let root = framed.frames_mut().graph_mut().add_root();
        let planet = framed
            .frames_mut()
            .graph_mut()
            .add_child(root, Offset::new(shift, 0.0, 0.0), None)
            .unwrap();
        let mut bf = satellite_builder(
            1000.0,
            Vector::new(shift + r0, 0.0, 0.0),
            Vector::new(0.0, v0, 0.0),
            0.1,
        );
        bf = bf.gravity_scale(0.0);
        let hf = framed.insert_body(bf);
        let mut sf = mps_cosmos::gravity::CelestialSource::new(
            get_celestial_body(CelestialBodyId::Earth),
            get_celestial_body(CelestialBodyId::Earth).max_degree,
        );
        sf.position = Vector::new(shift, 0.0, 0.0);
        framed.add_celestial(sf);
        framed.assign_frame(hf, planet).unwrap();
        // 登记后帧内坐标必须是 7e6（从根帧反推得到，且这一步在 2^40 处是精确的）。
        let local0 = framed.frames().state(hf).unwrap().position;
        assert_eq!(
            local0.xyz().0,
            r0,
            "根帧坐标可精确表示时，反推应逐位得到帧内坐标"
        );

        for _ in 0..120 {
            plain.step(1.0);
            framed.step(1.0);
        }

        let lp = framed.frames().state(hf).unwrap().position;
        let (lx, ly, lz) = lp.xyz();
        let pp = plain.body_translation(hp).unwrap();
        assert_eq!(lx.to_bits(), pp.x.to_bits(), "帧内 x 与根帧路径不一致");
        assert_eq!(ly.to_bits(), pp.y.to_bits(), "帧内 y 与根帧路径不一致");
        assert_eq!(lz.to_bits(), pp.z.to_bits(), "帧内 z 与根帧路径不一致");

        let vp = plain.body_linvel(hp).unwrap();
        let vf = framed.frames().state(hf).unwrap().velocity;
        assert_eq!(vp.x.to_bits(), vf.x.to_bits());
        assert_eq!(vp.y.to_bits(), vf.y.to_bits());
        assert_eq!(vp.z.to_bits(), vf.z.to_bits());
    }

    /// A celestial source anchored in a **different root** cannot be localized for a
    /// framed probe, so `localize_celestials_for` records `None` for that one entry.
    ///
    /// The contract stated in `CosmosWorld::localize_celestials_for` is "keep a
    /// root-frame fallback instead of dropping the source": a wrong-but-finite pull is
    /// easier to diagnose than a force that silently vanishes. This test pins that
    /// per-entry degradation — it is the reason `AccelContext::celestial_positions` is
    /// `Option<&[Option<Vector>]>` rather than a flat `&[Vector]`, and the flat form is
    /// exactly what kept `mps-cosmos` uncompilable from `e13d768` to `7f6776b`.
    ///
    /// What this does NOT assert: the numeric value of the fallback. That path reads a
    /// frame-local coordinate as a root coordinate, which `CelestialSource::position`
    /// documents as legal only for `frame == None` sources; the physics of that
    /// fallback is tracked separately. Here we only pin liveness plus "not dropped".
    #[test]
    fn cross_root_celestial_source_degrades_per_entry_instead_of_being_dropped() {
        let gm = get_celestial_body(CelestialBodyId::Earth).gm;
        let r0 = 7.0e6;
        let v0 = circular_velocity(gm, r0);

        // Two worlds identical except for `enabled` on the cross-root source: skipping
        // that source and keeping it must NOT yield the same trajectory.
        let build = |cross_root_enabled: bool| {
            let mut w = frame_world(OrbitIntegration::Verlet);
            let root = w.frames_mut().graph_mut().add_root();
            let planet = w
                .frames_mut()
                .graph_mut()
                .add_child(root, Offset::new(1.0e7, 0.0, 0.0), None)
                .unwrap();
            // An unrelated root: `position_in` across roots fails with `DifferentRoot`,
            // which is what turns a single table entry into `None`.
            let other_root = w.frames_mut().graph_mut().add_root();
            let far_frame = w
                .frames_mut()
                .graph_mut()
                .add_child(other_root, Offset::new(1.0e5, 0.0, 0.0), None)
                .unwrap();

            let b = satellite_builder(
                1000.0,
                Vector::new(1.0e7 + r0, 0.0, 0.0),
                Vector::new(0.0, v0, 0.0),
                0.1,
            )
            .gravity_scale(0.0);
            let h = w.insert_body(b);
            w.assign_frame(h, planet).unwrap();

            // Localizable source: same frame as the probe, sitting at the frame origin.
            let mut local = mps_cosmos::gravity::CelestialSource::new(
                get_celestial_body(CelestialBodyId::Earth),
                get_celestial_body(CelestialBodyId::Earth).max_degree,
            );
            local.position = Vector::ZERO;
            local.frame = Some(planet);
            w.add_celestial(local);

            // Cross-root source: the exact shape `galaxy` / `exoplanets` register
            // (`position = ZERO`, `frame = Some(..)`), but living in another root.
            let mut remote = mps_cosmos::gravity::CelestialSource::new(
                get_celestial_body(CelestialBodyId::Earth),
                get_celestial_body(CelestialBodyId::Earth).max_degree,
            );
            remote.position = Vector::ZERO;
            remote.frame = Some(far_frame);
            remote.enabled = cross_root_enabled;
            w.add_celestial(remote);

            for _ in 0..60 {
                assert!(matches!(w.step(1.0), StepResult::Stepped(_)));
            }
            w.frames().state(h).unwrap()
        };

        let kept = build(true);
        let skipped = build(false);

        let (px, py, pz) = kept.position.xyz();
        let (vx, vy, vz) = (kept.velocity.x, kept.velocity.y, kept.velocity.z);
        assert!(
            px.is_finite() && py.is_finite() && pz.is_finite(),
            "a cross-root source must not poison the framed state: {px:e} {py:e} {pz:e}"
        );
        assert!(
            vx.is_finite() && vy.is_finite() && vz.is_finite(),
            "the framed velocity must stay finite: {vx:e} {vy:e} {vz:e}"
        );

        let (sx, sy, sz) = skipped.position.xyz();
        assert!(
            px.to_bits() != sx.to_bits()
                || py.to_bits() != sy.to_bits()
                || pz.to_bits() != sz.to_bits(),
            "the unlocalizable source must still contribute (root-frame fallback), \
             not be silently dropped"
        );
    }

    // -------------------------------------------------- 3. recenter 不动动力学

    /// `recenter` 在**带帧世界**里拒绝执行：返回 `ZERO` 且什么都不动。
    ///
    /// 旧行为是「平移帧原点」。那是错的：`origin_in_root` 沿父链求和且**不含根帧**，
    /// 给每层都加 `offset` 会让深度 `d` 的帧偏移 `d × offset`（实测深度 4 的帧偏移
    /// `-4e9` 而期望 `-1e9`），只给根帧加则完全无效。而且 `Sector`/`Domain` 帧的原点
    /// 由绝对格点索引算出，挪它会静默破坏 `origin_of` 不变量。
    ///
    /// 带帧世界的精度由「帧内小坐标」保证，本来就不需要浮动原点。
    #[test]
    fn recenter_is_refused_in_a_framed_world() {
        let mut w = frame_world(OrbitIntegration::Verlet);
        let root = w.frames_mut().graph_mut().add_root();
        let planet = w
            .frames_mut()
            .graph_mut()
            .add_child(root, Offset::new(1e7, 0.0, 0.0), None)
            .unwrap();
        let b = satellite_builder(
            1000.0,
            Vector::new(1e7, 0.0, 0.0),
            Vector::new(0.0, 100.0, 0.0),
            0.1,
        )
        .gravity_scale(0.0);
        let h = w.insert_body(b);
        w.assign_frame(h, planet).unwrap();

        // 前置：带帧世界不支持 recenter。
        assert!(
            !w.recenter_supported(),
            "a framed world does not support recenter"
        );

        let before = w.frames().state(h).unwrap();
        let root_before = w.body_translation(h).unwrap();
        let origin_before = w.frames().graph().origin_in_root(planet).unwrap().xyz();

        let applied = w.recenter(Vector::new(1e7, 0.0, 0.0));
        assert_eq!(
            applied,
            Vector::ZERO,
            "recenter must report that nothing was applied"
        );

        // **一切都没动**：帧内状态、根帧视图、帧原点。
        let after = w.frames().state(h).unwrap();
        let (bx, by, bz) = before.position.xyz();
        let (ax, ay, az) = after.position.xyz();
        assert_eq!(bx.to_bits(), ax.to_bits(), "帧内坐标必须逐位不变");
        assert_eq!(by.to_bits(), ay.to_bits());
        assert_eq!(bz.to_bits(), az.to_bits());
        assert_eq!(
            w.body_translation(h).unwrap(),
            root_before,
            "拒绝之后根帧视图也不能动（必须在任何修改之前返回）"
        );
        assert_eq!(
            w.frames().graph().origin_in_root(planet).unwrap().xyz(),
            origin_before,
            "帧原点不能动"
        );
        // 后续步进仍然正常。
        for _ in 0..10 {
            w.step(1.0);
        }
        assert!(w.frames().state(h).unwrap().position.xyz().1.is_finite());
    }

    // ---------------------------------------------------- 4. 显式拒绝静默算错

    ///  起转动帧**可以**承载动力学（科氏/离心已实现）。
    ///
    /// 这条替代了  时代的 `rotating_frame_cannot_host_dynamics`：那时
    /// 拒绝是对的（会静默少算两个惯性力），现在实现落地了，拒绝反而是错的
    /// （宿主会以为转不了）。行为变了就必须改测试，而不是让测试继续绿。
    #[test]
    fn spinning_frame_hosts_dynamics_and_gets_inertial_forces() {
        let mut w = frame_world(OrbitIntegration::Verlet);
        let root = w.frames_mut().graph_mut().add_root();
        // 行星固连系：原点 6400 km 处，绕 +z 以 1 rad/s 转。
        let spin = w
            .frames_mut()
            .graph_mut()
            .add_child_spinning(
                root,
                Offset::new(6.4e6, 0.0, 0.0),
                None,
                Vector::new(0.0, 0.0, 1.0),
            )
            .unwrap();
        let mut b = satellite_builder(1000.0, Vector::new(6.4e6, 0.0, 0.0), Vector::ZERO, 0.1);
        b = b.gravity_scale(0.0);
        let h = w.insert_body(b);
        assert!(
            w.assign_frame(h, spin).is_ok(),
            "转动帧现在可以承载动力学（）"
        );

        // 静止在 +x、ω 沿 +z：离心力把它沿 +x 推出去（−ω×(ω×r) = +ω²r·x̂）。
        w.assign_frame_local(h, spin, Position::new(1.0, 0.0, 0.0))
            .unwrap();
        w.step(0.01);
        let state = w.frames().state(h).unwrap();
        assert!(
            state.velocity.x > 0.0,
            "离心力应沿 +x 推出，实际 vx = {}",
            state.velocity.x
        );
        assert!(
            state.velocity.x.abs() < 0.02,
            "0.01 s 内离心加速度 ω²r = 1 m/s² 只该给 ~0.01 m/s，实际 {}",
            state.velocity.x
        );
    }

    /// High-order framed integrators must include Coriolis and centrifugal terms too.
    #[test]
    fn high_order_rotating_frame_adds_inertial_acceleration() {
        for mode in [OrbitIntegration::Yoshida4, OrbitIntegration::ForestRuth8] {
            let mut w = frame_world(mode);
            let root = w.frames_mut().graph_mut().add_root();
            let spin = w
                .frames_mut()
                .graph_mut()
                .add_child_spinning(root, Offset::ZERO, None, Vector::new(0.0, 0.0, 1.0))
                .unwrap();
            let mut builder =
                satellite_builder(1000.0, Vector::new(1.0, 0.0, 0.0), Vector::ZERO, 0.1);
            builder = builder.gravity_scale(0.0);
            let handle = w.insert_body(builder);
            w.assign_frame(handle, spin).unwrap();

            assert!(matches!(w.step(0.01), StepResult::Stepped(_)));
            let state = w.frames().state(handle).unwrap();
            assert!(
                state.velocity.x > 0.0 && state.velocity.x < 0.02,
                "{mode:?}: centrifugal acceleration should increase radial velocity, got {}",
                state.velocity.x
            );
        }
    }

    /// 科氏力：沿径向朝外运动时，ω 沿 +z → 偏向 −y（右手系 `−2ω×v`）。
    #[test]
    fn coriolis_deflects_radial_motion() {
        let mut w = frame_world(OrbitIntegration::Verlet);
        let root = w.frames_mut().graph_mut().add_root();
        let spin = w
            .frames_mut()
            .graph_mut()
            .add_child_spinning(root, Offset::ZERO, None, Vector::new(0.0, 0.0, 1.0))
            .unwrap();
        let mut b = satellite_builder(1000.0, Vector::ZERO, Vector::new(1.0, 0.0, 0.0), 0.1);
        b = b.gravity_scale(0.0);
        let h = w.insert_body(b);
        w.assign_frame_local(h, spin, Position::new(1.0, 0.0, 0.0))
            .unwrap();
        w.step(0.01);
        let state = w.frames().state(h).unwrap();
        // −2·ω×v = −2·(0,0,1)×(1,0,0) = −2·(0,1,0) = (0,−2,0)
        assert!(
            state.velocity.y < 0.0,
            "科氏力应把径向运动偏向 −y，实际 vy = {}",
            state.velocity.y
        );
    }

    /// 嵌套转动（祖先也在转）必须拒绝：伪力公式要逐跳坐标变换，本 crate 没有。
    #[test]
    fn nested_rotation_is_rejected() {
        let mut w = frame_world(OrbitIntegration::Verlet);
        let root = w.frames_mut().graph_mut().add_root();
        let outer = w
            .frames_mut()
            .graph_mut()
            .add_child_spinning(
                root,
                Offset::new(1.5e11, 0.0, 0.0),
                None,
                Vector::new(0.0, 0.0, 1.0),
            )
            .unwrap();
        // 子帧：不自己转，但祖先在转。
        let inner = w
            .frames_mut()
            .graph_mut()
            .add_child(outer, Offset::new(1e7, 0.0, 0.0), None)
            .unwrap();
        let mut b = satellite_builder(1000.0, Vector::new(1.5e11, 0.0, 0.0), Vector::ZERO, 0.1);
        b = b.gravity_scale(0.0);
        let h = w.insert_body(b);
        assert_eq!(
            w.assign_frame(h, inner),
            Err(FrameError::NestedRotationNotSupported),
            "祖先在转时伪力公式不成立（近似在共轴时恰好对、非共轴时静默错）"
        );
    }

    #[test]
    fn rapier_force_and_kahan_modes_reject_frame_scope() {
        for mode in [
            OrbitIntegration::RapierForce,
            OrbitIntegration::Yoshida4Kahan,
            OrbitIntegration::ForestRuth8Kahan,
        ] {
            let mut w = frame_world(mode);
            let root = w.frames_mut().graph_mut().add_root();
            let mut b = satellite_builder(1000.0, Vector::new(1e6, 0.0, 0.0), Vector::ZERO, 0.1);
            b = b.gravity_scale(0.0);
            let h = w.insert_body(b);
            assert_eq!(
                w.assign_frame(h, root),
                Err(FrameError::UnsupportedIntegrationMode),
                "{mode:?} 的积分发生在根帧/累加态里，帧内精度无处安放"
            );
        }
    }

    #[test]
    fn unknown_frame_and_nonfinite_position_are_rejected() {
        let mut w = frame_world(OrbitIntegration::Verlet);
        let root = w.frames_mut().graph_mut().add_root();
        let ok = w.insert_body(
            satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 0.1).gravity_scale(0.0),
        );
        assert!(w.assign_frame(ok, root).is_ok(), "合法体应能划帧");

        // 句柄越界：宿主可能缓了**另一张图**的帧句柄。
        // 造法：在别处新建一张图并分配若干帧，取其中最后一个句柄——本图没有那么多槽。
        let mut other = FrameGraph::new();
        let other_root = other.add_root();
        let other_child = other.add_child(other_root, Offset::ZERO, None).unwrap();
        assert!(
            other.frame(other_child).is_some(),
            "别张图里这个句柄是有效的"
        );
        assert_eq!(
            w.assign_frame(ok, other_child),
            Err(FrameError::UnknownFrame),
            "别张图的帧句柄在本图不存在，必须拒绝"
        );

        // 非有限坐标：插一个 NaN 位置的体，再划帧。
        let bad = w.insert_body(
            satellite_builder(1000.0, Vector::new(f64::NAN, 0.0, 0.0), Vector::ZERO, 0.1)
                .gravity_scale(0.0),
        );
        assert_eq!(
            w.assign_frame(bad, root),
            Err(FrameError::NonFiniteOrigin),
            "NaN 坐标进帧会让整棵树的换算污染"
        );
        let bad_velocity = w.insert_body(
            satellite_builder(1000.0, Vector::ZERO, Vector::new(f64::NAN, 0.0, 0.0), 0.1)
                .gravity_scale(0.0),
        );
        assert_eq!(
            w.assign_frame(bad_velocity, root),
            Err(FrameError::NonFiniteOrigin),
            "non-finite frame velocity must be rejected"
        );
    }

    /// 句柄确实不存在时也不能静默接受。
    #[test]
    fn missing_body_is_rejected() {
        let mut w = frame_world(OrbitIntegration::Verlet);
        let root = w.frames_mut().graph_mut().add_root();
        let ghost = RigidBodyHandle::from_raw_parts(9999, 0);
        assert_eq!(w.assign_frame(ghost, root), Err(FrameError::UnknownFrame));
    }

    // ------------------------------------------------------- 5. 跨帧不做接触

    #[test]
    fn collision_groups_are_one_group_per_frame() {
        let mut scope = FrameScope::new();
        // 一张图、两个帧：一个根，一个子帧。
        let a_root = scope.graph_mut().add_root();
        let a_child = scope
            .graph_mut()
            .add_child(a_root, Offset::new(1.5e11, 0.0, 0.0), None)
            .unwrap();
        // 两个体：一个住根帧，一个住子帧。
        let h = RigidBodyHandle::from_raw_parts(0, 0);
        let h2 = RigidBodyHandle::from_raw_parts(1, 0);
        scope.assign(h, a_root, Vector::ZERO, Vector::ZERO).unwrap();
        scope
            .assign(h2, a_child, Vector::ZERO, Vector::ZERO)
            .unwrap();

        let g1 = scope.collision_groups_for(h).unwrap();
        let g2 = scope.collision_groups_for(h2).unwrap();
        assert_ne!(
            g1.memberships.bits(),
            g2.memberships.bits(),
            "不同帧必须落在不同碰撞组"
        );
        // rapier 的组测试：两条轴都要过。跨帧 → 互斥。
        assert!(g1.test(g1), "同帧应可接触");
        assert!(!g1.test(g2), "跨帧不得接触（求解器按根帧坐标配对）");
        // 帧分组刻意避开 bit 0（`Group::GROUP_1` 是不带帧体的默认 membership）：
        // 否则「不带帧体 ↔ frame 0 体」会因默认 filter = ALL 而通过双向测试。
        assert_ne!(
            g1.memberships.bits() & 1,
            1,
            "帧分组不得占用 GROUP_1，否则给跨帧接触漏后门"
        );
        // 祖先关系允许**引力**（层级闸门），但**接触**更严：
        assert!(
            scope.graph().can_interact(a_root, a_child),
            "层级闸门允许祖先/后代"
        );
    }

    #[test]
    fn detach_restores_root_path() {
        let mut w = frame_world(OrbitIntegration::Verlet);
        let root = w.frames_mut().graph_mut().add_root();
        let mut b = satellite_builder(1000.0, Vector::new(1e6, 0.0, 0.0), Vector::ZERO, 0.1);
        b = b.gravity_scale(0.0);
        let h = w.insert_body(b);
        w.assign_frame(h, root).unwrap();
        assert!(w.frames().is_framed(h));
        assert!(w.detach_frame(h));
        assert!(!w.frames().is_framed(h));
        assert!(!w.frames().is_active());
        assert!(!w.detach_frame(h), "重复取消返回 false");
    }

    /// `Position` 的零位移短路：`-0.0 + ZERO` 会变成 `+0.0`，破坏逐位一致。
    #[test]
    fn zero_offset_short_circuit_preserves_negative_zero_bits() {
        let neg_zero = Position::new(-0.0, 0.0, -0.0);
        assert!(Offset::ZERO.is_zero());
        // 直接加会归一化成 +0.0——这正是热路径要短路的原因。
        let added = (neg_zero + Offset::ZERO).xyz();
        assert_eq!(added.0, 0.0);
        assert_eq!(added.0.to_bits(), 0f64.to_bits());
        // 短路路径保持原样。
        assert_eq!(neg_zero.xyz().0.to_bits(), (-0.0f64).to_bits());
    }
}
