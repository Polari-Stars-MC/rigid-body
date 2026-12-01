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

    /// `recenter` 只挪根帧视图：带帧源的 `position` **逐位不变**，无帧源跟着平移。
    #[test]
    fn recenter_leaves_framed_sources_alone_but_moves_root_sources() {
        use mps_cosmos::gravity::CelestialSource;
        use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};

        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        register_stellar_gravity(&mut w, &stars);
        // 再挂一个**无帧**源（根帧坐标）。
        let mut root_src = CelestialSource::new(get_celestial_body(CelestialBodyId::Earth), 0);
        root_src.position = Vector::new(1.0e10, 0.0, 0.0);
        root_src.frame = None;
        let root_index = w.add_celestial(root_src);

        let framed_before: Vec<Vector> = w
            .celestials()
            .iter()
            .filter(|c| c.frame.is_some())
            .map(|c| c.position)
            .collect();
        let root_before = w.celestials()[root_index].position;
        let pivot = Vector::new(1.0e9, 0.0, 0.0);

        let applied = w.recenter(pivot);
        assert_eq!(applied, -pivot, "the applied offset is -pivot");

        let framed_after: Vec<Vector> = w
            .celestials()
            .iter()
            .filter(|c| c.frame.is_some())
            .map(|c| c.position)
            .collect();
        assert_eq!(
            framed_before.len(),
            framed_after.len(),
            "no framed source may appear or disappear"
        );
        for (before, after) in framed_before.iter().zip(framed_after.iter()) {
            assert_eq!(
                (before.x.to_bits(), before.y.to_bits(), before.z.to_bits()),
                (after.x.to_bits(), after.y.to_bits(), after.z.to_bits()),
                "recenter must NOT touch a framed source's frame-local position \
                 ({before:?} became {after:?}); doing so moves the star off its own \
                 frame origin and silently zeroes its gravity"
            );
        }
        // 无帧源必须跟着平移。
        assert_eq!(
            w.celestials()[root_index].position,
            root_before + applied,
            "a root-coordinate source must move with the origin shift"
        );
    }

    /// 平移不变量：`recenter` 之后，帧内物理**逐位不变**。
    #[test]
    fn recenter_does_not_change_frame_local_physics() {
        use mps_cosmos::bodies::satellite_builder;
        use mps_cosmos::offset::Position;

        let build = || {
            let mut w = world();
            let stars = build_nearby_stars(&mut w, None).expect("stars");
            register_stellar_gravity(&mut w, &stars);
            let proxima = stars.star("Proxima Centauri").expect("Proxima");
            let h = w.insert_body(satellite_builder(1.0e3, Vector::ZERO, Vector::ZERO, 1.0));
            w.assign_frame_local(h, proxima, Position::new(1.495_978_707e11, 0.0, 0.0))
                .expect("assign");
            let v0 = (mps_formula::stellar_bodies::stellar_body("Proxima Centauri")
                .unwrap()
                .gm
                / 1.495_978_707e11_f64)
                .sqrt();
            w.frames_mut().set_velocity(h, Vector::new(0.0, v0, 0.0));
            (w, h)
        };

        let (mut plain, h_plain) = build();
        let (mut moved, h_moved) = build();
        moved.recenter(Vector::new(1.0e12, -2.0e12, 3.0e11));

        for _ in 0..100 {
            plain.step(1.0);
            moved.step(1.0);
        }
        let a = plain.frames().state(h_plain).expect("a").position.xyz();
        let b = moved.frames().state(h_moved).expect("b").position.xyz();
        assert_eq!(
            a.0.to_bits(),
            b.0.to_bits(),
            "recenter must not change frame-local physics: {:.17e} vs {:.17e}",
            a.0,
            b.0
        );
        assert_eq!(a.1.to_bits(), b.1.to_bits());
        assert_eq!(a.2.to_bits(), b.2.to_bits());
    }
}
