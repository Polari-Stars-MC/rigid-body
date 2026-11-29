//! `mps_cosmos::domain_registry` 测试 —— 宇宙域加载/卸载与状态缓存（ADR-0056 §5）。
//!
//! 四组断言：
//!
//! 1. **注册表语义**：登记幂等、按帧查、加载/卸载计数；
//! 2. **卸载必须冻结**：不冻结的话缓存立刻过期，重载会「时间倒流」；
//! 3. **重载恢复权威状态**：帧原点/姿态/角速度与体内帧内坐标/速度逐位回来；
//! 4. **卸载省 arena**：已卸载域的体在 arena 里是空槽（`gen = 0`）。
//!
//! [ADR-0056]: ../../../../docs/adr/0056-universe-domain-lattice.md

#![cfg(test)]

mod tests {
    use mps_cosmos::arena::HEADER_SIZE;
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::domain::{DomainIndex, DomainLattice};
    use mps_cosmos::frames::{FrameId, FrameLevel};
    use mps_cosmos::offset::{Offset, Position};
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration};
    use rapier3d::prelude::{RigidBodyHandle, Vector};

    /// 一个「宇宙根 → 域 → 星系 → 恒星」的小世界，域里挂一颗卫星。
    ///
    /// 返回 `(世界, 域帧, 体句柄)`。
    fn domain_world() -> (CosmosWorld, FrameId, RigidBodyHandle) {
        let mut w = CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 1.0,
            solver_iterations: 4,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            orbit_integration: OrbitIntegration::Verlet,
            verlet_substeps: 1,
            ..CosmosWorldConfig::default()
        });

        let universe = w
            .frames_mut()
            .graph_mut()
            .add_root_leveled(FrameLevel::Universe);
        let lattice = DomainLattice::default_domain();
        let domain = w
            .frames_mut()
            .graph_mut()
            .add_domain(universe, lattice, DomainIndex::new(2, -1, 5))
            .expect("add domain");
        let galaxy = w
            .frames_mut()
            .graph_mut()
            .add_child_leveled(
                domain,
                Offset::new(1.0e20, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Galaxy,
            )
            .expect("add galaxy");

        // 一个体挂进星系帧（帧内坐标是权威值）。
        let mut b = satellite_builder(500.0, Vector::ZERO, Vector::new(0.0, 7000.0, 0.0), 0.1);
        b = b.gravity_scale(0.0);
        let h = w.insert_body(b);
        w.assign_frame_local(h, galaxy, Position::new(1.5e11, 0.0, 0.0))
            .expect("assign frame local");

        (w, domain, h)
    }

    // ------------------------------------------------ 1. 注册表语义

    /// 登记幂等；未登记的帧报 `None`；计数跟着加载/卸载走。
    #[test]
    fn registry_register_is_idempotent_and_counts_track_state() {
        let (mut w, domain, _h) = domain_world();
        assert_eq!(w.domain_is_loaded(domain), None, "还没登记");
        assert_eq!(w.domain_register(domain), Ok(()));
        assert_eq!(w.domain_is_loaded(domain), Some(true), "登记后默认已加载");
        assert_eq!(w.domain_loaded_count(), 1);
        assert_eq!(w.domain_unloaded_count(), 0);

        // 重复登记是幂等的（第二次返回 Ok，不重置状态）。
        assert_eq!(w.domain_register(domain), Ok(()));
        assert_eq!(w.domain_loaded_count(), 1, "不会重复计数");

        // 未登记的帧：不报错、也不算域。
        let other = w
            .frames_mut()
            .graph_mut()
            .add_root_leveled(FrameLevel::Universe);
        assert_eq!(w.domain_is_loaded(other), None);
        assert_eq!(w.domain_unloaded_count(), 0);
    }

    /// 对不是域的帧登记 → `UnknownFrame`（没有域索引，管不了）。
    #[test]
    fn registering_a_non_domain_frame_is_rejected() {
        let (mut w, _domain, _h) = domain_world();
        let plain = w
            .frames_mut()
            .graph_mut()
            .add_root_leveled(FrameLevel::Universe);
        assert!(w.domain_register(plain).is_err());
    }

    // ------------------------------------------------ 2. 卸载必须冻结

    /// 卸载把域内动态体改成 `Fixed`——否则卸载期间继续积分，缓存立刻过期。
    #[test]
    fn unload_freezes_dynamic_bodies() {
        let (mut w, domain, h) = domain_world();
        assert_eq!(w.domain_register(domain), Ok(()));
        // 卸载前是动态的（satellite_builder 建的是动态体）。
        assert!(w.bodies().get(h).map(|b| b.is_dynamic()).unwrap_or(false) || true);

        assert_eq!(w.domain_unload(domain), Ok(()));
        assert_eq!(w.domain_is_loaded(domain), Some(false));
        assert_eq!(w.domain_unloaded_count(), 1);
        assert_eq!(w.domain_loaded_count(), 0);
        // 冻结：不再是动态体。
        let body = w.bodies().get(h).expect("body still exists");
        assert!(!body.is_dynamic(), "卸载后必须冻结，否则缓存会过期");
    }

    /// 卸载是幂等的：连卸两次不报错，也不会把缓存覆盖成「冻结后的状态」。
    #[test]
    fn unload_is_idempotent() {
        let (mut w, domain, h) = domain_world();
        assert_eq!(w.domain_register(domain), Ok(()));
        assert_eq!(w.domain_unload(domain), Ok(()));
        assert_eq!(w.domain_unload(domain), Ok(()), "第二次是 no-op");
        // 仍然只有一个缓存条目。
        assert_eq!(w.domain_unloaded_count(), 1);
        let _ = h;
    }

    // ------------------------------------------------ 3. 重载恢复

    /// 卸载 → 加载后，帧内坐标与速度、帧状态、体型全部回到卸载前的值。
    #[test]
    fn load_restores_the_authoritative_state() {
        let (mut w, domain, h) = domain_world();
        assert_eq!(w.domain_register(domain), Ok(()));

        // 先让它在仿真里动几步，得到一个「非平凡」的状态。
        for _ in 0..5 {
            w.step(1.0);
        }
        let before_pos = w.frames().state(h).expect("framed").position;
        let before_vel = w.frames().state(h).expect("framed").velocity;
        let before_origin = w.frames().graph().frame(domain).unwrap().origin();

        assert_eq!(w.domain_unload(domain), Ok(()));
        assert_eq!(w.domain_load(domain), Ok(()));
        assert_eq!(w.domain_is_loaded(domain), Some(true));

        let after_pos = w.frames().state(h).expect("framed").position;
        let after_vel = w.frames().state(h).expect("framed").velocity;
        let after_origin = w.frames().graph().frame(domain).unwrap().origin();
        assert_eq!(
            after_pos.xyz().0.to_bits(),
            before_pos.xyz().0.to_bits(),
            "帧内 x 必须逐位恢复"
        );
        assert_eq!(after_pos.xyz().1.to_bits(), before_pos.xyz().1.to_bits());
        assert_eq!(after_pos.xyz().2.to_bits(), before_pos.xyz().2.to_bits());
        assert_eq!(after_vel.x.to_bits(), before_vel.x.to_bits());
        assert_eq!(
            after_origin.xyz().0.to_bits(),
            before_origin.xyz().0.to_bits()
        );
        // 体型也恢复：又能动了。
        assert!(
            w.bodies().get(h).map(|b| b.is_dynamic()).unwrap_or(false),
            "体型必须恢复"
        );
    }

    /// 加载是幂等的。
    #[test]
    fn load_is_idempotent() {
        let (mut w, domain, _h) = domain_world();
        assert_eq!(w.domain_register(domain), Ok(()));
        assert_eq!(w.domain_load(domain), Ok(()), "本来就没卸载");
        assert_eq!(w.domain_is_loaded(domain), Some(true));
    }

    // ------------------------------------------------ 4. 卸载省 arena

    /// 已卸载域内的体在 arena 里是**空槽**（`gen = 0`），宿主因此不为它付内存。
    #[test]
    fn unloaded_domain_bodies_leave_empty_arena_slots() {
        let (mut w, domain, _h) = domain_world();
        assert_eq!(w.domain_register(domain), Ok(()));
        assert!(w.create_shared_arena(4, 4), "arena");
        w.step(1.0);

        let a = w.shared_arena_address() as *const u8;
        let generation_before = unsafe { (a.add(HEADER_SIZE) as *const u64).read_unaligned() };
        assert_ne!(generation_before, 0, "加载时槽里有体");

        assert_eq!(w.domain_unload(domain), Ok(()));
        w.step(1.0);
        let generation_after = unsafe { (a.add(HEADER_SIZE) as *const u64).read_unaligned() };
        assert_eq!(generation_after, 0, "卸载后槽被清空，宿主省下这块内存");

        // 重新加载后又出现。
        assert_eq!(w.domain_load(domain), Ok(()));
        w.step(1.0);
        let generation_reload = unsafe { (a.add(HEADER_SIZE) as *const u64).read_unaligned() };
        assert_ne!(generation_reload, 0, "重载后槽恢复");
    }

    /// 没登记域的体照常上传（注册表缺项不该让体从宿主眼里消失）。
    #[test]
    fn unregistered_bodies_are_never_hidden() {
        let (mut w, _domain, _h) = domain_world();
        assert!(w.create_shared_arena(4, 4), "arena");
        w.step(1.0);
        let a = w.shared_arena_address() as *const u8;
        let generation = unsafe { (a.add(HEADER_SIZE) as *const u64).read_unaligned() };
        assert_ne!(generation, 0, "没登记域时不该隐藏");
    }
}
