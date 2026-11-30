//! `mps_cosmos::frame_replay` 测试 —— v3 录制的**回放器**守门（[ADR-0053]）。
//!
//! ADR-0052 只把帧状态**写进**了录制；写进去不等于能读回来继续跑。这一组钉的是
//! 「读回来并且继续跑」——而且是**逐位**的：
//!
//! 1. **编码→解码往返无损**：帧表与带帧体表的每个字节都对得上（含 `+1` 编码、
//!    `f64::from_bits` 打包句柄、root 相对量 vs 父相对量的换算）。
//! 2. **checkpoint/resume 逐位一致**：跑 600 步，在第 300 步取一份录制，把它恢复
//!    到一个新世界再跑 300 步，终态与「一路跑完 600 步」**逐位相同**。
//!    这是「录制重演」的真正含义，也是 ADR-0052 那句「录权威状态才能从同样的初态
//!    出发」的可执行证据。
//! 3. **转动帧也必须逐位一致**：帧姿态在 `step` 里前进，恢复时若不带上
//!    `angular_velocity` 与当前 `rotation`，续跑会偏——这条专门钉它。
//! 4. **拒绝不合法的输入**：v1/v2 帧没有帧段（不能凭空恢复）、截断的 blob、
//!    非整数计数、伪造的父帧。
//!
//! [ADR-0053]: ../../../../docs/adr/0053-frame-replay-driver.md

#[cfg(test)]
mod tests {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::frame_replay::{
        LANES_PER_BODY, RECORDING_MAGIC_V1, RECORDING_MAGIC_V2, RECORDING_MAGIC_V3, ReplayError,
        SCOPE_SLOTS, decode_recording, restore_frame,
    };
    use mps_cosmos::frames::FrameError;
    use mps_cosmos::gravity::CelestialSource;
    use mps_cosmos::offset::{Offset, Position};
    use mps_cosmos::sector::SectorIndex;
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

    fn circular_velocity(gm: f64, r: f64) -> f64 {
        (gm / r).sqrt()
    }

    /// 多尺度场景：根帧 → 星系帧（`1e26 m`）→ 行星帧（`1.5e11 m`），
    /// 两个带帧体（一个在行星帧里绕转，一个在星系帧里慢漂）。
    ///
    /// 返回 `(world, 句柄表)`。
    fn build_scene() -> (CosmosWorld, Vec<RigidBodyHandle>) {
        let gm = get_celestial_body(CelestialBodyId::Earth).gm;
        let mut w = frame_world(OrbitIntegration::Verlet);
        let root = w.frames_mut().graph_mut().add_root();
        let galaxy = w
            .frames_mut()
            .graph_mut()
            .add_child(root, Offset::new(1e26, 0.0, 0.0), None)
            .unwrap();
        let planet = w
            .frames_mut()
            .graph_mut()
            .add_child(galaxy, Offset::new(1.5e11, 0.0, 0.0), None)
            .unwrap();

        // 体 0：行星帧里 7000 km 圆轨道。
        let mut b0 = satellite_builder(
            1000.0,
            Vector::ZERO,
            Vector::new(0.0, circular_velocity(gm, 7.0e6), 0.0),
            0.1,
        );
        b0 = b0.gravity_scale(0.0);
        let h0 = w.insert_body(b0);
        // 体 1：星系帧里慢漂（不受力，纯惯性）。
        let mut b1 = satellite_builder(500.0, Vector::ZERO, Vector::new(3.0, 0.0, 0.0), 0.2);
        b1 = b1.gravity_scale(0.0);
        let h1 = w.insert_body(b1);

        // 天体源放在行星帧原点（根帧 `1e26 + 1.5e11` 处）。
        let mut src = CelestialSource::new(
            get_celestial_body(CelestialBodyId::Earth),
            get_celestial_body(CelestialBodyId::Earth).max_degree,
        );
        src.position = Vector::new(1e26 + 1.5e11, 0.0, 0.0);
        w.add_celestial(src);

        w.assign_frame_local(h0, planet, Position::new(7.0e6, 0.0, 0.0))
            .expect("body 0 into planet frame");
        w.assign_frame_local(h1, galaxy, Position::new(1.0e5, 0.0, 0.0))
            .expect("body 1 into galaxy frame");

        (w, vec![h0, h1])
    }

    /// 把 `encode_frame_recording` 的两个 Vec 拼成一段**完整的 v3 blob**
    /// （`[frame_count=1, dropped=0, magic, body_count, dt, bodies, event_count=0,
    ///    scopes.., attaches..]`），即 `debug_recording_export` 的单帧形态。
    ///
    /// 手搓而不是调 `mps-core`：`mps-cosmos` 不能依赖它（BOUNDARY.md），而回放器
    /// 要能吃**任何**符合 v3 布局的 blob。这也顺带证明两端布局真的一致。
    ///
    /// **注意：这里手写 `RECORDING_MAGIC_V3` 会掩盖一类真实缺陷。** `mps-core` 的
    /// `RecordedFrame::magic()` 是按**内容**选版本的：只要有一个 scope 带星域
    /// 元数据（槽 12 非零）就写 `MPSDR04`。所以真实录制在含区块帧时是 v4，而这里
    /// 硬塞 v3 会让「v4 解码路径」根本不被测到。`real_magic_for` 按同样规则算出
    /// 应写的 magic，用到它的测试才真正覆盖录制端。
    fn real_magic_for(scopes: &[[f64; mps_cosmos::frame_replay::SCOPE_SLOTS]]) -> u64 {
        // 与 `mps-core::rapier::debug_recording::RecordedFrame::magic()` 同源规则：
        // 任一 scope 的槽 12（`edge_exp + 1`）非零 → v4。
        if scopes.iter().any(|s| s[12] != 0.0) {
            mps_cosmos::frame_replay::RECORDING_MAGIC_V4
        } else {
            RECORDING_MAGIC_V3
        }
    }

    fn encode_as_blob(w: &CosmosWorld, dt: f64, bodies: usize) -> Vec<f64> {
        let (scopes, attaches, _domains) = w.encode_frame_recording();
        encode_slots_as_blob(&scopes, &attaches, dt, bodies, RECORDING_MAGIC_V3)
    }

    /// 按**内容**选 magic 拼 blob（真实录制端的行为）。
    fn encode_as_real_blob(w: &CosmosWorld, dt: f64, bodies: usize) -> Vec<f64> {
        let (scopes, attaches, _domains) = w.encode_frame_recording();
        let magic = real_magic_for(&scopes);
        encode_slots_as_blob(&scopes, &attaches, dt, bodies, magic)
    }

    fn encode_slots_as_blob(
        scopes: &[[f64; mps_cosmos::frame_replay::SCOPE_SLOTS]],
        attaches: &[[f64; mps_cosmos::frame_replay::ATTACH_SLOTS]],
        dt: f64,
        bodies: usize,
        magic: u64,
    ) -> Vec<f64> {
        let mut blob = vec![
            1.0, // frame_count
            0.0, // dropped
            f64::from_bits(magic),
            bodies as f64,
            dt,
        ];
        // 13 lane 的体表：回放器不解它们（权威状态在 attach 段），但长度要对，
        // 否则游标会错位。填 0 值即可。
        blob.extend(std::iter::repeat_n(0.0, bodies * (1 + LANES_PER_BODY)));
        blob.push(0.0); // event_count = 0
        blob.push(scopes.len() as f64);
        for s in scopes {
            blob.extend_from_slice(s);
        }
        blob.push(attaches.len() as f64);
        for a in attaches {
            blob.extend_from_slice(a);
        }
        blob
    }

    /// 逐位快照：帧表（原点/姿态/角速度）+ 带帧体（帧内坐标/速度）的原始位。
    fn bit_snapshot(w: &CosmosWorld) -> Vec<u64> {
        let mut bits = Vec::new();
        let graph = w.frames().graph();
        for i in 0..graph.len() as u32 {
            let id = mps_cosmos::frames::FrameId::from_index(i);
            let Some(_f) = graph.frame(id) else { continue };
            bits.push(id.index() as u64);
            let origin = graph.origin_in_root(id).unwrap();
            for v in [origin.xyz().0, origin.xyz().1, origin.xyz().2] {
                bits.push(v.to_bits());
            }
            let rot = graph.rotation_in_root(id).unwrap();
            for v in [rot.x, rot.y, rot.z, rot.w] {
                bits.push(v.to_bits());
            }
            let omega = graph.frame(id).unwrap().angular_velocity();
            for v in [omega.x, omega.y, omega.z] {
                bits.push(v.to_bits());
            }
        }
        for h in w.frames().framed_handles() {
            let state = w.frames().state(*h).unwrap();
            let (idx, generation) = h.into_raw_parts();
            bits.push(((idx as u64) << 32) | generation as u64);
            bits.push(state.frame.index() as u64);
            for v in [
                state.position.xyz().0,
                state.position.xyz().1,
                state.position.xyz().2,
            ] {
                bits.push(v.to_bits());
            }
            for v in [state.velocity.x, state.velocity.y, state.velocity.z] {
                bits.push(v.to_bits());
            }
        }
        bits
    }

    // ------------------------------------------------------ 1. 编码/解码往返

    #[test]
    fn encode_decode_roundtrip_is_lossless() {
        let (w, handles) = build_scene();
        let recording = decode_recording(&encode_as_blob(&w, 1.0, 2)).expect("decode");

        assert_eq!(recording.len(), 1, "one frame in the blob");
        let frame = &recording[0];
        assert_eq!(frame.dt, 1.0);
        assert_eq!(frame.frames.len(), 3, "root + galaxy + planet");
        assert_eq!(frame.attaches.len(), 2, "two framed bodies");

        // 帧 id 必须逐位对上（`+1` 编码：id 0 → 槽值 1）。
        assert_eq!(frame.frames[0].frame.index(), 0, "root frame id");
        assert_eq!(frame.frames[1].frame.index(), 1, "galaxy frame id");
        assert_eq!(frame.frames[2].frame.index(), 2, "planet frame id");
        // 拓扑：root 无父，其余逐级挂。
        assert!(frame.frames[0].parent.is_none(), "root has no parent");
        assert_eq!(frame.frames[1].parent.unwrap().index(), 0);
        assert_eq!(frame.frames[2].parent.unwrap().index(), 1);

        // 原点是**父相对**量（直接拷贝才逐位可逆）：galaxy 相对根 1e26、
        // planet 相对 galaxy 1.5e11。存根相对量会让恢复多一次不可逆的重算。
        assert_eq!(
            frame.frames[1].origin.xyz().0,
            1e26,
            "galaxy origin is parent-relative to root"
        );
        let planet_origin = frame.frames[2].origin.xyz().0;
        assert_eq!(
            planet_origin, 1.5e11,
            "planet origin must be parent-relative, got {planet_origin}"
        );

        // 带帧体的帧内权威坐标必须无损（这正是 13 lane 做不到的）。
        let a0 = frame
            .attaches
            .iter()
            .find(|a| a.frame.index() == 2)
            .expect("planet-frame body");
        assert_eq!(a0.position.xyz().0, 7.0e6, "frame-local x survives exactly");

        // 句柄：packed（含 +1）解回来必须等于原句柄。
        let expected: Vec<u64> = handles
            .iter()
            .map(|h| {
                let (i, g) = h.into_raw_parts();
                (((i as u64) << 32) | g as u64).wrapping_add(1)
            })
            .collect();
        let got: Vec<u64> = frame.attaches.iter().map(|a| a.packed_handle).collect();
        for e in &expected {
            assert!(got.contains(e), "packed handle {e} must round-trip");
        }
    }

    // -------------------------------------------------- 2. checkpoint/resume

    /// **核心守门**：600 步 check/resume 逐位一致。
    ///
    /// 做法不是「跑两遍同样的脚本」（那只能证明确定性），而是：
    /// 一路跑 600 步 → 在第 300 步取录制 → 从录制恢复到新世界 → 再跑 300 步 →
    /// 与「一路跑完」的终态逐位比对。任何一步恢复不准都会发散。
    #[test]
    fn checkpoint_resume_600_steps_is_bit_identical() {
        const SPLIT: usize = 300;
        const TOTAL: usize = 600;

        // (a) 基线：一路跑完。
        let (mut a, _) = build_scene();
        for _ in 0..TOTAL {
            assert!(matches!(a.step(1.0), StepResult::Stepped(_)));
        }
        let baseline = bit_snapshot(&a);

        // (b) 跑到 SPLIT 取录制。
        let (mut b, _) = build_scene();
        for _ in 0..SPLIT {
            assert!(matches!(b.step(1.0), StepResult::Stepped(_)));
        }
        let blob = encode_as_blob(&b, 1.0, 2);
        let recorded = decode_recording(&blob).expect("decode mid-run");

        // (c) 新世界：同样场景（同句柄），把录制状态盖上去。
        //
        // 注意顺序：先建场景（拿到同样的 arena 槽/句柄），再 `restore_frame`。
        // 回放器是「改状态」而不是「换世界」——语义与 record_replay 的既有做法一致。
        let (mut c, _) = build_scene();
        restore_frame(&mut c, &recorded[0]).expect("restore");

        // 恢复后立刻应逐位一致（这条先单独断言：否则后面 300 步的比对定位不到问题）。
        assert_eq!(
            bit_snapshot(&c),
            bit_snapshot(&b),
            "restore must reproduce the recorded state bit-for-bit"
        );

        for _ in 0..(TOTAL - SPLIT) {
            assert!(matches!(c.step(1.0), StepResult::Stepped(_)));
        }
        let resumed = bit_snapshot(&c);

        assert_eq!(
            resumed.len(),
            baseline.len(),
            "frame/body tables must have the same shape"
        );
        for (i, (x, y)) in resumed.iter().zip(baseline.iter()).enumerate() {
            assert_eq!(
                x, y,
                "bit divergence at snapshot lane {i} after checkpoint/resume \
                 (x = {:#018x}, y = {:#018x})",
                x, y
            );
        }
    }

    // ------------------------------------------------ 3. 转动帧也要逐位一致

    /// 转动帧的姿态在 `step` 里前进；恢复时若不带上当前 `rotation` 与
    /// `angular_velocity`，续跑会从错误角度出发、科氏/离心全偏。
    #[test]
    fn rotating_frame_checkpoint_resume_is_bit_identical() {
        let gm = get_celestial_body(CelestialBodyId::Earth).gm;
        let build = || {
            let mut w = frame_world(OrbitIntegration::Verlet);
            let root = w.frames_mut().graph_mut().add_root();
            // 行星固连系：绕 +z 以 7.3e-5 rad/s（地球自转率）。
            let spin = w
                .frames_mut()
                .graph_mut()
                .add_child_spinning(root, Offset::ZERO, None, Vector::new(0.0, 0.0, 7.292e-5))
                .unwrap();
            let mut b = satellite_builder(
                1000.0,
                Vector::ZERO,
                Vector::new(0.0, circular_velocity(gm, 7.0e6), 0.0),
                0.1,
            );
            b = b.gravity_scale(0.0);
            let h = w.insert_body(b);
            let mut src = CelestialSource::new(
                get_celestial_body(CelestialBodyId::Earth),
                get_celestial_body(CelestialBodyId::Earth).max_degree,
            );
            src.position = Vector::ZERO;
            w.add_celestial(src);
            w.assign_frame_local(h, spin, Position::new(7.0e6, 0.0, 0.0))
                .unwrap();
            w
        };

        const SPLIT: usize = 240;
        const TOTAL: usize = 480;

        let mut a = build();
        for _ in 0..TOTAL {
            a.step(1.0);
        }
        let baseline = bit_snapshot(&a);

        let mut b = build();
        for _ in 0..SPLIT {
            b.step(1.0);
        }
        // 帧姿态在 240 步后必须**已经不在恒等**（否则这条测试等于没测转动）。
        let rot = b
            .frames()
            .graph()
            .rotation_in_root(mps_cosmos::frames::FrameId::from_index(1))
            .unwrap();
        assert!(
            (rot.w - 1.0).abs() > 1e-9 || rot.z.abs() > 1e-12,
            "frame must have rotated by step {SPLIT}, got quat ({}, {}, {}, {})",
            rot.x,
            rot.y,
            rot.z,
            rot.w
        );

        let recorded = decode_recording(&encode_as_blob(&b, 1.0, 1)).expect("decode");
        let mut c = build();
        restore_frame(&mut c, &recorded[0]).expect("restore");
        assert_eq!(bit_snapshot(&c), bit_snapshot(&b), "rotating restore exact");

        for _ in 0..(TOTAL - SPLIT) {
            c.step(1.0);
        }
        assert_eq!(
            bit_snapshot(&c),
            baseline,
            "rotating-frame resume must stay bit-identical"
        );
    }

    // ------------------------------------------------------ 4. 拒绝不合法输入

    /// v1/v2 帧里**没有**帧段；从它们「恢复」帧作用域等于凭空造数据。
    #[test]
    fn non_v3_magic_is_rejected() {
        for magic in [RECORDING_MAGIC_V1, RECORDING_MAGIC_V2] {
            let mut blob = vec![1.0, 0.0, f64::from_bits(magic), 0.0, 1.0];
            blob.push(0.0); // event_count
            assert_eq!(
                decode_recording(&blob),
                Err(ReplayError::NotFrameScopeV3 { magic }),
                "v1/v2 frames carry no frame state; guessing is worse than failing"
            );
        }
    }

    /// **真实录制端在含区块帧时写 v4**，解码器必须接受它。
    ///
    /// 这条是回归守门：此前的测试辅助函数手写 `RECORDING_MAGIC_V3`，于是「录制端
    /// 按内容升到 v4」这条路完全没被测到——只要场景里有星域帧，`mps-core` 就会写
    /// `MPSDR04`，而 `decode_recording` 只认 v3，真实录制**根本回放不了**。测试
    /// 因为手搓 magic 而全绿，缺陷藏在测试的假设里。
    ///
    /// 现在按 `mps-core` 同源规则算 magic，两种情形都必须能解。
    #[test]
    fn v4_frames_from_a_sector_scene_decode() {
        let (mut w, _) = build_scene();
        let galaxy = mps_cosmos::frames::FrameId::from_index(0);
        w.frames_mut()
            .graph_mut()
            .add_sector(
                galaxy,
                mps_cosmos::sector::SectorLattice::new(53).unwrap(),
                SectorIndex::new(-17, 42, -3),
            )
            .expect("add sector");

        let (scopes, _, _) = w.encode_frame_recording();
        let magic = real_magic_for(&scopes);
        assert_eq!(
            magic,
            mps_cosmos::frame_replay::RECORDING_MAGIC_V4,
            "a sector frame forces v4 (mps-core picks the magic by content)"
        );

        let blob = encode_as_real_blob(&w, 1.0, 1);
        let decoded = decode_recording(&blob).expect("v4 frames must decode");
        assert_eq!(decoded.len(), 1);
        // 解码把 scope 段解成 `RecordedFrame`（帧身份 + 状态）；区块元数据已回到
        // `Frame::sector()` 的结构体字段里，所以断言它，而不是断言槽下标。
        let sector_frame = decoded[0]
            .frames
            .iter()
            .find(|f| f.sector.is_some())
            .expect("the sector frame must survive decoding");
        assert_eq!(
            sector_frame.sector,
            Some((SectorIndex::new(-17, 42, -3), 53)),
            "chunk identity must survive decoding, not just the coordinates"
        );

        // 编码端：槽 12..16 的形状是 ABI 契约。
        let (scopes, _, _) = w.encode_frame_recording();
        let scope = scopes
            .iter()
            .find(|s| s[12] != 0.0)
            .expect("the sector scope in the original encode");
        assert_eq!(scope[12], 54.0, "edge_exp 53 encoded as 54");
        assert_eq!(scope[13], -17.0);
        assert_eq!(scope[14], 42.0);
        assert_eq!(scope[15], -3.0);
    }

    /// 无区块帧时录制端仍写 v3（不无谓升级版本）。
    #[test]
    fn plain_scenes_still_record_as_v3() {
        let (w, _) = build_scene();
        let (scopes, _, _) = w.encode_frame_recording();
        assert_eq!(
            real_magic_for(&scopes),
            RECORDING_MAGIC_V3,
            "no sector metadata → v3, so old decoders keep working"
        );
        assert!(decode_recording(&encode_as_real_blob(&w, 1.0, 1)).is_ok());
    }

    // ------------------------------------------------ v5：宇宙域段

    /// **域归属必须存在独立段里，而且要能原样回来。**
    ///
    /// 这条是 v5 的端到端守门：256 位索引（`2^200` 与负值）经过
    /// `encode → blob → decode → restore` 之后必须逐字节相同。
    ///
    /// 为什么单独一段：索引 96 字节塞不进 16 槽 scope，且 256 位既不能用 `as f64`
    /// （丢高位）也不能用 `f64::from_bits`（负值补码以 `0xFF` 开头 → NaN）。
    #[test]
    fn domain_metadata_survives_the_v5_recording_roundtrip() {
        use mps_cosmos::domain::{DomainIndex, DomainLattice};
        use mps_cosmos::frame_replay::{DOMAIN_SLOTS, RECORDING_MAGIC_V5};

        let (mut w, _) = build_scene();
        let root = mps_cosmos::frames::FrameId::from_index(0);
        // 一个刻意「难」的索引：正值跨 256 位高位 + 全 1 的负值（补码以 0xFF 开头，
        // 正是 f64::from_bits 会变成 NaN 的那种）。
        let index = DomainIndex::new(
            num_bigint::BigInt::from(1) << 200u32,
            -num_bigint::BigInt::from(1),
            num_bigint::BigInt::from(-3),
        );
        let id = w
            .frames_mut()
            .graph_mut()
            .add_domain(root, DomainLattice::default_domain(), index.clone())
            .expect("add domain");
        let encoded = *w
            .frames()
            .graph()
            .frame(id)
            .unwrap()
            .domain_entry()
            .unwrap()
            .encoded();

        let (scopes, attaches, domains) = w.encode_frame_recording();
        assert_eq!(domains.len(), 1, "one domain frame → one domain entry");
        assert_eq!(domains[0][0], id.index() as f64 + 1.0, "domain frame id");
        assert_eq!(domains[0][2], 1.0, "has index");
        // 半肢都必须是「小整数」：不能出现 NaN/Inf 的可能。
        for half in &domains[0][3..3 + 24] {
            assert!(
                half.is_finite() && *half >= 0.0 && *half <= u32::MAX as f64,
                "each half must be an exact small integer, got {half}"
            );
        }

        // 拼成 v5 blob（域段非空 ⇒ 录制端会写 v5）。
        let mut blob = vec![1.0, 0.0, f64::from_bits(RECORDING_MAGIC_V5), 1.0, 1.0];
        blob.extend(std::iter::repeat_n(0.0, 1 + LANES_PER_BODY));
        blob.push(0.0); // event_count
        blob.push(scopes.len() as f64);
        for s in &scopes {
            blob.extend_from_slice(s);
        }
        blob.push(attaches.len() as f64);
        for a in &attaches {
            blob.extend_from_slice(a);
        }
        blob.push(domains.len() as f64);
        for d in &domains {
            blob.extend_from_slice(d);
        }

        let decoded = decode_recording(&blob).expect("v5 must decode");
        assert_eq!(decoded.len(), 1);
        assert_eq!(
            decoded[0].domains.len(),
            1,
            "domain entry survives decoding"
        );
        let (bytes, edge_exp, frame) = decoded[0].domains[0];
        assert_eq!(frame, id, "domain frame id survives");
        assert_eq!(edge_exp, 80, "edge exponent survives");
        assert_eq!(
            bytes,
            Some(encoded),
            "the 96-byte index must survive byte-for-byte (this is why it is not packed as f64)"
        );

        // 恢复到一个新世界：`Frame::domain()` 必须回来（而不只是坐标对）。
        let (mut fresh, _) = build_scene();
        mps_cosmos::frame_replay::restore_frame(&mut fresh, &decoded[0]).expect("restore");
        let restored = fresh
            .frames()
            .graph()
            .frame(id)
            .expect("domain frame must be re-created")
            .domain_entry()
            .expect("domain identity must survive the round-trip, not just the coordinates");
        assert_eq!(restored.encoded(), &encoded, "restored index bytes");
        assert_eq!(restored.edge_exp(), 80);

        assert_eq!(DOMAIN_SLOTS, 27, "1 id + 1 edge + 1 flag + 24 halves");
    }

    /// 域段里的**非整数/超范围半肢**必须被拒绝，而不是解出一个「看起来合法」的索引。
    #[test]
    fn corrupt_domain_halves_are_rejected() {
        use mps_cosmos::frame_replay::{DOMAIN_SLOTS, RECORDING_MAGIC_V5};

        let bad_cases: [fn(&mut [f64; DOMAIN_SLOTS]); 3] = [
            // 半肢有小数部分
            |d| d[3] = 1.5,
            // 半肢超出 u32
            |d| d[3] = 4294967296.0,
            // 半肢是 NaN
            |d| d[3] = f64::NAN,
        ];
        for mutate in bad_cases {
            let mut domain = [0.0f64; DOMAIN_SLOTS];
            domain[0] = 2.0; // 帧 id 1
            domain[1] = 81.0; // edge_exp 80
            domain[2] = 1.0;
            mutate(&mut domain);

            let mut blob = vec![1.0, 0.0, f64::from_bits(RECORDING_MAGIC_V5), 0.0, 1.0];
            blob.push(0.0); // event_count
            blob.push(0.0); // scope_count
            blob.push(0.0); // attach_count
            blob.push(1.0); // domain_count
            blob.extend_from_slice(&domain);

            assert!(
                matches!(
                    decode_recording(&blob),
                    Err(ReplayError::CorruptSlot { section: "domain" })
                ),
                "a corrupt half must be rejected, not silently reinterpreted"
            );
        }
    }

    #[test]
    fn truncated_and_corrupt_blobs_are_rejected() {
        // 空 blob。
        assert!(matches!(
            decode_recording(&[]),
            Err(ReplayError::Truncated { .. })
        ));
        // 只有 header，声称 1 帧但后面没有内容。
        assert!(matches!(
            decode_recording(&[1.0, 0.0]),
            Err(ReplayError::Truncated { .. })
        ));
        // scope 计数是负数：不是合法计数。
        let mut blob = vec![1.0, 0.0, f64::from_bits(RECORDING_MAGIC_V3), 0.0, 1.0, 0.0];
        blob.push(-1.0);
        assert_eq!(
            decode_recording(&blob),
            Err(ReplayError::CorruptSlot { section: "scope" })
        );
        // scope 计数是 1 但后面没有 12 个槽。
        let mut blob = vec![1.0, 0.0, f64::from_bits(RECORDING_MAGIC_V3), 0.0, 1.0, 0.0];
        blob.push(1.0);
        assert!(matches!(
            decode_recording(&blob),
            Err(ReplayError::Truncated { .. })
        ));
    }

    /// 伪造的父帧（父 id ≥ 自己的 id）不能静默接受：拓扑依赖必须先建父。
    #[test]
    fn forged_parent_is_rejected() {
        let (w, _) = build_scene();
        let mut recorded = decode_recording(&encode_as_blob(&w, 1.0, 2)).expect("decode");
        // 把 galaxy（id 1）的父改成不存在的 id 9。
        recorded[0].frames[1].parent = Some(mps_cosmos::frames::FrameId::from_index(9));
        let mut target = build_scene().0;
        assert_eq!(
            restore_frame(&mut target, &recorded[0]),
            Err(ReplayError::FrameGraph(FrameError::UnknownParent))
        );
    }

    /// 槽数常量必须两端一致（`mps-core` 的 `SCOPE_SLOTS` 是 16）。
    #[test]
    fn slot_counts_match_the_documented_layout() {
        assert_eq!(
            SCOPE_SLOTS, 16,
            "scope: id + parent + origin3 + quat4 + omega3 + edge_exp + sector3"
        );
    }

    /// **区块元数据必须经录制往返后仍在**（v4，[ADR-0055]）。
    ///
    /// 这条是「元数据丢失不会让任何数值测试变红」那类缺陷的守门：不还原区块身份，
    /// 动力学仍然逐位一致（原点被精确拷贝），但 `Frame::sector()` 消失，宿主按区块
    /// 加载/卸载就失灵了。所以必须显式断言身份，而不是只比数值。
    ///
    /// [ADR-0055]: ../../../../docs/adr/0055-sector-lattice.md
    #[test]
    fn sector_chunk_metadata_survives_the_recording_roundtrip() {
        let (mut w, _) = build_scene();
        // 在根帧下建一个区块（负索引，考验补码/符号）。
        let galaxy = mps_cosmos::frames::FrameId::from_index(0);
        let lattice = mps_cosmos::sector::SectorLattice::new(53).unwrap();
        let chunk = SectorIndex::new(-17, 42, -3);
        let id = w
            .frames_mut()
            .graph_mut()
            .add_sector(galaxy, lattice, chunk)
            .expect("add sector");
        assert_eq!(
            w.frames().graph().frame(id).unwrap().sector(),
            Some((chunk, 53))
        );

        let (scopes, attaches, _domains) = w.encode_frame_recording();
        // v4：区块帧的槽 12 必须非零（`edge_exp + 1`），13..16 是索引。
        let sector_scope = scopes
            .iter()
            .find(|s| s[0] == (id.index() as f64 + 1.0))
            .expect("sector frame in the slot table");
        assert_eq!(sector_scope[12], 54.0, "edge_exp 53 is encoded as 54");
        assert_eq!(sector_scope[13], -17.0);
        assert_eq!(sector_scope[14], 42.0);
        assert_eq!(sector_scope[15], -3.0);

        // 往返：恢复到一个新世界（同场景），区块身份必须回来。
        let flat_scopes: Vec<f64> = scopes.iter().flatten().copied().collect();
        let flat_attaches: Vec<f64> = attaches.iter().flatten().copied().collect();
        let (mut fresh, _) = build_scene();
        // 目标世界先有 0..2 号帧，区块帧 id 可能不存在 → restore 会补建（但补建的是
        // 普通帧），随后 `set_sector` 把身份写回去。
        mps_cosmos::frame_replay::restore_from_slots(&mut fresh, &flat_scopes, &flat_attaches)
            .expect("restore");
        assert_eq!(
            fresh.frames().graph().frame(id).unwrap().sector(),
            Some((chunk, 53)),
            "chunk identity must survive the round-trip, not just the coordinates"
        );
    }

    /// **导出 → 恢复 → 再导出必须逐字节相同**（回放的幂等性）。
    ///
    /// 这条是 JNI fixture 抓出来的：`set_rotation` 若把「数值上等于恒等」的四元数
    /// 归一成 `None`，再导出写的就是 `Rotation::IDENTITY` 的 `+0.0`，而原件可能是
    /// `-0.0`——数值相同、位级不同，正是最难发现的那种偏差。
    #[test]
    fn export_restore_reexport_is_byte_identical() {
        use mps_cosmos::frame_replay::ATTACH_SLOTS;

        let (mut w, _) = build_scene();
        // 加上 Java fixture 里特有的两种状态：一个**已转动过**的帧 + 第二棵树。
        // 只测简单场景会漏掉这两条路径（JNI fixture 正是这样抓到的偏差）。
        {
            let root = mps_cosmos::frames::FrameId::from_index(0);
            w.frames_mut()
                .graph_mut()
                .add_child_spinning(root, Offset::ZERO, None, Vector::new(0.0, 0.0, 1.0))
                .unwrap();
            w.frames_mut().graph_mut().add_root();
        }
        for _ in 0..10 {
            w.step(1.0);
        }
        // 帧姿态确实转过了（否则这条测试等于没测转动路径）。
        let spun = mps_cosmos::frames::FrameId::from_index(3);
        let rot = w.frames().graph().rotation_in_root(spun).unwrap();
        assert!(
            (rot.w - 1.0).abs() > 1e-9 || rot.z.abs() > 1e-12,
            "spinning frame must have turned before the round-trip"
        );
        let (scopes_a, attaches_a, _) = w.encode_frame_recording();
        let flat_scopes: Vec<f64> = scopes_a.iter().flatten().copied().collect();
        let flat_attaches: Vec<f64> = attaches_a.iter().flatten().copied().collect();

        mps_cosmos::frame_replay::restore_from_slots(&mut w, &flat_scopes, &flat_attaches)
            .expect("restore into itself");

        let (scopes_b, attaches_b, _) = w.encode_frame_recording();
        assert_eq!(scopes_a.len(), scopes_b.len(), "frame count unchanged");
        for (i, (a, b)) in scopes_a.iter().zip(scopes_b.iter()).enumerate() {
            for lane in 0..SCOPE_SLOTS {
                assert_eq!(
                    a[lane].to_bits(),
                    b[lane].to_bits(),
                    "scope {i} lane {lane} changed on round-trip: {} vs {}",
                    a[lane],
                    b[lane]
                );
            }
        }
        for (i, (a, b)) in attaches_a.iter().zip(attaches_b.iter()).enumerate() {
            for lane in 0..ATTACH_SLOTS {
                assert_eq!(
                    a[lane].to_bits(),
                    b[lane].to_bits(),
                    "attach {i} lane {lane} changed on round-trip"
                );
            }
        }
    }

    /// 录制里的 `kind = 4`（跨帧重挂）必须被回放器解出来（[ADR-0054] §5）。
    ///
    /// 它**不是**恢复所必需的（`attaches` 已经带着「当前在哪一帧」），但它是
    /// 「轨迹为什么在这里拐了」的唯一解释——捕获是离散状态变更，光看位姿看不出
    /// 原因。所以录制写、回放读，这条链路要通。
    #[test]
    fn frame_change_events_are_decoded() {
        // 手工拼一帧 v3 blob：0 个 scope/attach，事件段里放一条 kind=4。
        let body_handle: u64 = 0x00AB_CDEF_1234;
        let new_frame: u32 = 7;
        let blob = vec![
            1.0, // frame_count
            0.0, // dropped
            f64::from_bits(RECORDING_MAGIC_V3),
            0.0,                         // body_count
            1.0,                         // dt
            1.0,                         // event_count
            4.0,                         // kind = frame-change
            f64::from_bits(body_handle), // 句柄（bits 保真）
            (new_frame as f64) + 1.0,    // 新帧 id（+1 编码）
            0.0,                         // 保留
            0.0,                         // 保留
            0.0,                         // scope_count
            0.0,                         // attach_count
        ];
        debug_assert_eq!(blob.len(), 13);

        let rec = decode_recording(&blob).expect("decode");
        assert_eq!(rec.len(), 1);
        assert_eq!(
            rec[0].frame_changes,
            vec![mps_cosmos::frame_replay::FrameChange {
                packed_handle: body_handle,
                new_frame: mps_cosmos::frames::FrameId::from_index(new_frame),
            }],
            "kind=4 must surface as a typed FrameChange"
        );
        // 同一帧里没有帧段/绑定段（这条 blob 只带事件）。
        assert!(rec[0].frames.is_empty());
        assert!(rec[0].attaches.is_empty());
    }

    /// `kind = 4` 但新帧 id 槽是 0（编码里的「无」）→ 损坏，不当成合法重挂。
    #[test]
    fn frame_change_with_missing_target_frame_is_corrupt() {
        let mut blob = vec![
            1.0,
            0.0,
            f64::from_bits(RECORDING_MAGIC_V3),
            0.0,
            1.0,
            1.0,
            4.0,
            f64::from_bits(1u64),
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ];
        assert_eq!(
            decode_recording(&blob),
            Err(ReplayError::CorruptSlot { section: "event" })
        );
        // 换成合法的 id 就能解。
        blob[8] = 2.0;
        assert!(decode_recording(&blob).is_ok());
    }

    // ------------------------------------------------ v5 快捷路径

    /// **快捷路径必须显式补域段**，否则域归属静默丢失。
    ///
    /// `restore_from_slots` 只吃 scope/attach 两段——这是已发布的 ABI 形状。域段在
    /// 第三段里，宿主若只调它，回放出来的世界动力学逐位一致，但
    /// `Frame::domain()` 变 `None`（宿主按域加载/卸载就失灵），**且不报错**。
    ///
    /// 这条测试先证明「丢了」，再证明「补上 `restore_domains_from_slots` 就回来了」。
    #[test]
    fn quick_path_drops_domains_unless_restored_explicitly() {
        use mps_cosmos::domain::{DomainIndex, DomainLattice};
        use mps_cosmos::frame_replay::restore_domains_from_slots;

        let (mut w, _) = build_scene();
        let root = mps_cosmos::frames::FrameId::from_index(0);
        let index = DomainIndex::new(1, -2, 3);
        let dom = w
            .frames_mut()
            .graph_mut()
            .add_domain(root, DomainLattice::default_domain(), index.clone())
            .expect("add domain");
        let encoded = *w
            .frames()
            .graph()
            .frame(dom)
            .unwrap()
            .domain_entry()
            .unwrap()
            .encoded();

        let (scopes, attaches, domains) = w.encode_frame_recording();
        assert_eq!(domains.len(), 1, "one domain entry to carry");
        let flat_scopes: Vec<f64> = scopes.iter().flatten().copied().collect();
        let flat_attaches: Vec<f64> = attaches.iter().flatten().copied().collect();
        let flat_domains: Vec<f64> = domains.iter().flatten().copied().collect();

        // 1) 只走 scope/attach：域归属**丢失**（而且不报错）。
        let (mut quick, _) = build_scene();
        mps_cosmos::frame_replay::restore_from_slots(&mut quick, &flat_scopes, &flat_attaches)
            .expect("restore scopes");
        let dom_frame = quick
            .frames()
            .graph()
            .ids()
            .find(|id| id.index() > 2)
            .expect("the domain frame was created as a plain child");
        assert!(
            quick
                .frames()
                .graph()
                .frame(dom_frame)
                .unwrap()
                .domain_entry()
                .is_none(),
            "the quick path alone silently drops the domain identity"
        );

        // 2) 补上域段：身份回来。
        restore_domains_from_slots(&mut quick, &flat_domains).expect("restore domains");
        let restored = quick
            .frames()
            .graph()
            .frame(dom)
            .expect("domain frame")
            .domain_entry()
            .expect("domain identity must come back after the explicit call");
        assert_eq!(restored.encoded(), &encoded, "index bytes");
        assert_eq!(
            mps_cosmos::domain::DomainIndex::from_bytes(restored.encoded()),
            index
        );

        // 3) 槽数不是 27 的整数倍 → 报错，不猜。
        assert!(matches!(
            restore_domains_from_slots(&mut quick, &[0.0; 26]),
            Err(ReplayError::CorruptSlot { section: "domain" })
        ));
    }

    /// **「域帧但没有索引」不得变成原点域**（`has_index == 0` 的语义）。
    ///
    /// 写入端对「没有索引」写 `slot[2] = 0.0`，对「有索引」写 `1.0`。早期解码把
    /// `0` 解成 `[0u8; 96]`，而全零索引是一个**合法的域号**——于是「没有索引」在
    /// 回放后凭空变成「在 (0,0,0) 域」。动力学逐位一致，所以永远不会报错，只会让
    /// 按域加载/卸载莫名多出一个域。
    ///
    /// 这条同时钉住「从空世界恢复」与「从已有域的世界恢复」结果一致：`None` 必须
    /// **清除**目标原有的域归属，而不是留着。
    #[test]
    fn domain_entry_without_index_clears_instead_of_inventing_origin() {
        use mps_cosmos::domain::DomainIndex;
        use mps_cosmos::frame_replay::{DOMAIN_SLOTS, restore_domains_from_slots};

        let (mut w, _) = build_scene();
        let target_frame = mps_cosmos::frames::FrameId::from_index(2);

        // 目标世界先给该帧一个**真实**域，稍后要验证 `None` 会把它清掉。
        w.frames_mut()
            .graph_mut()
            .set_domain(target_frame, DomainIndex::new(9, 8, 7), 80);

        // 手工构造一个「域帧但无索引」的槽：帧 id、edge_exp+1、has_index=0。
        let mut slots = [0.0f64; DOMAIN_SLOTS];
        slots[0] = target_frame.index() as f64 + 1.0; // id_slot 是 +1 编码
        slots[1] = 81.0; // edge_exp 80
        slots[2] = 0.0; // 无索引

        restore_domains_from_slots(&mut w, &slots).expect("a null-index entry is legal");

        let after = w
            .frames()
            .graph()
            .frame(target_frame)
            .expect("frame exists");
        assert!(
            after.domain().is_none(),
            "a null-index entry must CLEAR the domain, not invent origin (0,0,0); \
             got {:?}",
            after.domain()
        );
    }

    /// **attach 段里的 `frame_id = 0` 是损坏，不是「根帧」**。
    ///
    /// `frame_id+1` 编码里 `0` 表示「不带帧」，而本表每一项都是一个**带帧体**的
    /// 绑定——那种体不该出现在这里。早期解码用 `saturating_sub(1)`，于是损坏的
    /// blob 会让刚体静默挂到帧 0（根帧）：一个本该在 1e26 m 处的体被当成根帧坐标
    /// 解释，帧内精度全丢，而动力学照跑、不报错。
    #[test]
    fn attach_with_zero_frame_id_is_corrupt_not_root() {
        use mps_cosmos::frame_replay::{ATTACH_SLOTS, ReplayError, restore_from_slots};

        let (mut w, _) = build_scene();
        let (scopes, attaches, _domains) = w.encode_frame_recording();
        assert!(!attaches.is_empty(), "the scene has framed bodies");
        let flat_scopes: Vec<f64> = scopes.iter().flatten().copied().collect();
        let mut flat_attaches: Vec<f64> = attaches.iter().flatten().copied().collect();

        // 正常情况：解码成功。
        restore_from_slots(&mut w, &flat_scopes, &flat_attaches).expect("baseline restores");

        // 把第一个 attach 的帧槽改成 0（=「不带帧」）。
        flat_attaches[1] = 0.0;
        assert_eq!(
            flat_attaches.len() % ATTACH_SLOTS,
            0,
            "sanity: the flat buffer is a whole number of entries"
        );
        let err = restore_from_slots(&mut w, &flat_scopes, &flat_attaches)
            .expect_err("frame_id 0 in the attach section must be rejected");
        assert!(
            matches!(err, ReplayError::CorruptSlot { section: "attach" }),
            "expected a corrupt-attach error, got {err:?} \
             (a `saturating_sub(1)` would silently attach the body to the root frame)"
        );
    }
}
