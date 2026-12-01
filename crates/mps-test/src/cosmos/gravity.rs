//! `mps_cosmos::gravity` 测试 —— 迁移自 `crates/mps-cosmos/src/gravity.rs`。

#[cfg(test)]
use mps_cosmos::gravity::{
    CelestialSource, NBodySource, celestial_acceleration, n_body_acceleration,
    point_mass_acceleration,
};
#[cfg(test)]
use mps_cosmos::offset::{Offset, Position};
#[cfg(test)]
use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
#[cfg(test)]
use rapier3d::prelude::{RigidBodyHandle, Rotation};

#[test]
fn earth_surface_gravity_is_about_9_8() {
    let earth = get_celestial_body(CelestialBodyId::Earth);
    let source = CelestialSource::new(earth, earth.max_degree);
    // 在赤道表面沿 +x 方向
    let pos = Position::new(earth.equatorial_radius, 0.0, 0.0);
    let a = celestial_acceleration(source.offset_to(pos), &source);
    // 表面几何中心重力 ≈ GM/R² ≈ 9.8 m/s²；椭球/J2 模型带来的赤道
    // 减小约 ~0.2%（离心 + 扁率效应），故用 1% 容差。
    let g = a.length();
    let expected = earth.gm / (earth.equatorial_radius * earth.equatorial_radius);
    assert!(
        (g - expected).abs() / expected < 0.01,
        "赤道表面重力 {g} 期望约 {expected} (1% 容差)"
    );
}

#[test]
fn point_mass_falls_off_as_inverse_square() {
    let gm = 1.0;
    let a1 = point_mass_acceleration(Offset::new(1.0, 0.0, 0.0), gm).length();
    let a2 = point_mass_acceleration(Offset::new(2.0, 0.0, 0.0), gm).length();
    assert!((a1 / a2 - 4.0).abs() < 1e-12); // 距离×2 → 引力 1/4
}

#[test]
fn n_body_excludes_self_and_points_toward_source() {
    let handle_self = RigidBodyHandle::from_raw_parts(u32::MAX, u32::MAX);
    let handle_other = RigidBodyHandle::from_raw_parts(1, 0);
    let sources = vec![
        NBodySource::monopole(handle_self, 1.0),
        NBodySource::monopole(handle_other, 1.0),
    ];
    let pos = Position::ORIGIN;
    let acc = n_body_acceleration(
        pos,
        &sources,
        handle_self,
        |h| {
            if h == handle_other {
                Position::new(1.0, 0.0, 0.0)
            } else {
                Position::ORIGIN
            }
        },
        |_| Rotation::IDENTITY,
        0.0,
    );
    // 仅 other 贡献，方向 +x，大小 GM/1² = 1
    assert!((acc.x - 1.0).abs() < 1e-12);
    assert!(acc.y.abs() < 1e-12 && acc.z.abs() < 1e-12);
}

/// 近场 Plummer 软化取代旧 1 m 硬截止：r < 1 m 时加速度有限且随距离
/// 单调衰减到 0（不再跳变归零）；r ≥ 1 m 分支数值与旧公式一致。
#[test]
fn near_field_uses_plummer_softening_instead_of_hard_cutoff() {
    let gm = 1.0;

    // r < 1 m：有限且随 r → 0 衰减（旧实现返回 0 的区域）。
    let a_05 = point_mass_acceleration(Offset::new(0.5, 0.0, 0.0), gm).length();
    let a_02 = point_mass_acceleration(Offset::new(0.2, 0.0, 0.0), gm).length();
    assert!(a_05 > 0.0 && a_05.is_finite(), "0.5 m no longer zeroed");
    assert!(a_02 > 0.0 && a_02.is_finite(), "0.2 m no longer zeroed");
    assert!(a_02 < a_05, "monotonically decays toward origin (Plummer)");

    // Plummer 闭式核对：a(r) = gm·r/(r²+ε²)^{3/2}，ε = 1。
    let expected_05 = gm * 0.5 / (0.25_f64 + 1.0).powf(1.5);
    assert!(
        (a_05 - expected_05).abs() < 1e-12,
        "Plummer closed form at r=0.5"
    );

    // r = 1 m 恰在边界：走原始公式分支（(1²)^{3/2}=1 → a = gm）。
    let a_1 = point_mass_acceleration(Offset::new(1.0, 0.0, 0.0), gm).length();
    assert!(
        (a_1 - gm).abs() < 1e-12,
        "r=1 keeps the original inverse-square value"
    );

    // r ≥ 1：原公式逐位不变（守「原方法不变」）。
    let a_4 = point_mass_acceleration(Offset::new(4.0, 0.0, 0.0), gm).length();
    assert!((a_4 - gm / 16.0).abs() < 1e-12, "far field unchanged");

    // n_body 近场同样软化：dist < 1 m 的源贡献有限且连续。
    let handle_other = RigidBodyHandle::from_raw_parts(1, 0);
    let sources = vec![NBodySource::monopole(handle_other, gm)];
    let acc = n_body_acceleration(
        Position::new(0.5, 0.0, 0.0),
        &sources,
        RigidBodyHandle::from_raw_parts(u32::MAX, u32::MAX),
        // 源质心在原点（body 0.5 m，dist < 1 m 触发软化分支）。
        |_| Position::ORIGIN,
        |_| Rotation::IDENTITY,
        0.0,
    );
    let expected = gm * 0.5 / (0.25_f64 + 1.0).powf(1.5);
    assert!(
        (acc.length() - expected).abs() < 1e-12,
        "n_body near field softened (was skipped entirely)"
    );
}

/// `CelestialSource::position` 的**口径**：`frame` 为 `None` 时是根帧坐标，
/// 为 `Some` 时是**帧内**坐标。
///
/// 这条守两件事：
///
/// 1. `celestial_root_position` 按帧图正确换算（唯一正确的根帧坐标入口）；
/// 2. `recenter` **不**动带帧源的 `position`——它只挪根帧视图，帧内状态逐位不变。
///    修之前 `recenter` 无差别地给所有源加偏移，30 个恒星源的 `position` 全部从
///    `ZERO` 变成 `-1e9`，引力直接算错且不报错。
mod source_position_semantics {
    use mps_cosmos::galaxy::{build_nearby_stars, register_stellar_gravity};
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration};
    use rapier3d::prelude::Vector;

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

    /// 带帧源的 `position` 是帧内坐标，`celestial_root_position` 才给出根帧位置。
    #[test]
    fn framed_source_position_is_frame_local_and_root_position_converts() {
        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        register_stellar_gravity(&mut w, &stars);

        let mut off_origin = 0;
        for (i, src) in w.celestials().iter().enumerate() {
            // 带帧源：position 必须是帧内 ZERO（恒星在自己帧的原点）。
            assert!(src.frame.is_some(), "stellar sources declare their frame");
            assert_eq!(
                src.position,
                Vector::ZERO,
                "{}: a framed source's position is FRAME-LOCAL; a star sits at its own origin",
                src.body.name
            );
            // 换算出的根帧位置必须真的是光年级（不是原点）。
            let root = w
                .celestial_root_position(i)
                .expect("root position must be computable");
            assert_eq!(
                root,
                w.frames()
                    .graph()
                    .origin_in_root(src.frame.unwrap())
                    .unwrap()
                    .to_vector(),
                "{}: root position must be the frame origin plus the local offset",
                src.body.name
            );
            if root != Vector::ZERO {
                off_origin += 1;
            }
        }
        assert!(
            off_origin > 0,
            "sanity: the catalogued stars are light-years from the world origin"
        );
        // 越界返回 None。
        assert!(w.celestial_root_position(w.celestials().len()).is_none());
    }

    /// 带帧世界里 `recenter` **整体拒绝**：一切逐位不变（[ADR-0060]）。
    ///
    /// 这条替换了旧版 `recenter_leaves_framed_sources_alone_but_moves_root_sources`。
    /// 旧版断言「带帧源不动、无帧源平移」，那是「recenter 在带帧世界执行」前提下的
    /// 局部正确性；而现在整个调用被拒绝，前提没了。
    ///
    /// 为什么整体拒绝而不是「只平移无帧源」：那样刚体 `translation` 被改了、无帧源
    /// 被改了，而帧原点与带帧源没改——世界被切成两半，比拒绝糟糕得多。
    #[test]
    fn recenter_is_refused_when_frames_exist() {
        use mps_cosmos::gravity::CelestialSource;
        use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};

        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        register_stellar_gravity(&mut w, &stars);
        let mut root_src = CelestialSource::new(get_celestial_body(CelestialBodyId::Earth), 0);
        root_src.position = Vector::new(1.0e10, 0.0, 0.0);
        root_src.frame = None;
        let _ = w.add_celestial(root_src);

        assert!(
            !w.recenter_supported(),
            "a framed world does not support recenter"
        );
        let before: Vec<Vector> = w.celestials().iter().map(|c| c.position).collect();
        let applied = w.recenter(Vector::new(1.0e9, 0.0, 0.0));
        assert_eq!(
            applied,
            Vector::ZERO,
            "recenter must report that nothing was applied"
        );
        let after: Vec<Vector> = w.celestials().iter().map(|c| c.position).collect();
        assert_eq!(before.len(), after.len());
        for (i, (a, b)) in before.iter().zip(after.iter()).enumerate() {
            assert_eq!(
                (a.x.to_bits(), a.y.to_bits(), a.z.to_bits()),
                (b.x.to_bits(), b.y.to_bits(), b.z.to_bits()),
                "source {i}: a refused recenter must not touch ANY source \
                 ({a:?} became {b:?})"
            );
        }
    }

    /// **平世界**（无帧图）的 `recenter` 行为不变：所有源跟着平移。
    #[test]
    fn recenter_still_works_in_a_flat_world() {
        use mps_cosmos::gravity::CelestialSource;
        use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};

        let mut w = world(); // 不建任何帧
        assert!(w.recenter_supported(), "a flat world supports recenter");

        let mut src = CelestialSource::new(get_celestial_body(CelestialBodyId::Earth), 0);
        src.position = Vector::new(1.0e10, 0.0, 0.0);
        src.frame = None;
        let index = w.add_celestial(src);

        let before = w.celestials()[index].position;
        let pivot = Vector::new(1.0e9, 0.0, 0.0);
        let applied = w.recenter(pivot);
        assert_eq!(applied, -pivot, "the applied offset is -pivot");
        assert_eq!(
            w.celestials()[index].position,
            before + applied,
            "a flat world's root-coordinate source must move with the origin shift"
        );
    }
    /// 拒绝必须是**原子的**：深度 4 的帧原点也逐位不变。
    ///
    /// 这条同时钉住两件事：
    ///
    /// 1. `recenter` 在**任何修改之前**就返回（不是改了一半才发现该拒绝）；
    /// 2. 顺带记下 `translate_all` 曾经的真 bug：它给**每层**帧原点都加 `offset`，
    ///    而 `origin_in_root` 沿链求和且不含根帧，所以深度 `d` 的帧偏移
    ///    `d × offset`。实测深度 4 的帧 `recenter(1e9)` 之后偏移 `-4e9` 而期望
    ///    `-1e9`。现在 `recenter` 拒绝执行，这条性质改由
    ///    `frame_hierarchy::translate_all_shifts_each_chain_by_exactly_once` 直接守。
    #[test]
    fn refused_recenter_does_not_partially_mutate_frames() {
        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        register_stellar_gravity(&mut w, &stars);
        let proxima = stars.star("Proxima Centauri").expect("Proxima");
        assert_eq!(
            w.frames().graph().depth(proxima).expect("depth"),
            4,
            "Proxima sits Universe → Domain → Galaxy → Sector → Star (depth 4)"
        );

        let before = w.frames().graph().origin_in_root(proxima).unwrap().xyz();
        assert_eq!(w.recenter(Vector::new(1.0e9, 0.0, 0.0)), Vector::ZERO);
        let after = w.frames().graph().origin_in_root(proxima).unwrap().xyz();
        assert_eq!(
            (before.0.to_bits(), before.1.to_bits(), before.2.to_bits()),
            (after.0.to_bits(), after.1.to_bits(), after.2.to_bits()),
            "a depth-4 frame's root origin must be bit-identical after a refused recenter"
        );
        // 星域帧与格点索引仍然一致（原点没被挪）。
        let (idx, sid) = stars
            .sectors
            .iter()
            .next()
            .map(|(i, f)| (*i, *f))
            .expect("a sector");
        let lattice = mps_cosmos::sector::SectorLattice::new(53).expect("lattice");
        let expected = lattice
            .origin_of(mps_cosmos::sector::SectorIndex::new(idx.0, idx.1, idx.2))
            .expect("origin");
        let got = w.frames().graph().origin_in_root(sid).unwrap();
        assert_eq!(
            got.xyz().0.to_bits(),
            expected.xyz().0.to_bits(),
            "a Sector frame's origin must stay equal to the lattice origin"
        );
    }
}
