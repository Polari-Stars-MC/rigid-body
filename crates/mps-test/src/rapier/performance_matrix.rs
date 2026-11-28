//! Repeated, interleaved first-step comparisons. Timings exclude setup/validation.
#![cfg(test)]
use mps_core::rapier::{
    events::*,
    ffi::{Bool, Vec3, WorldHandle},
    world::*,
};
use rapier3d::prelude::{ActiveHooks, ColliderBuilder, RigidBodyBuilder, Vector};
use std::time::Instant;

#[derive(Clone, Copy)]
struct Config {
    name: &'static str,
    colliders: bool,
    dense: bool,
    iterations: u32,
    substeps: u32,
    collision: bool,
    contact: bool,
    ccd: bool,
    hooks: bool,
    sleeping: bool,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            name: "dense_baseline",
            colliders: true,
            dense: true,
            iterations: 4,
            substeps: 1,
            collision: false,
            contact: false,
            ccd: false,
            hooks: false,
            sleeping: true,
        }
    }
}
struct World(*mut WorldHandle);
impl Drop for World {
    fn drop(&mut self) {
        world_destroy(self.0);
    }
}
fn scene(n: usize, config: Config) -> World {
    let world = World(world_create(Vec3 {
        x: 0.0,
        y: -9.81,
        z: 0.0,
    }));
    assert!(!world.0.is_null());
    let w = unsafe { &mut (*world.0).inner };
    let spacing = if config.dense { 0.75 } else { 3.0 };
    for i in 0..n {
        let h = w.bodies.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(
                    (i % 100) as f64 * spacing,
                    (i / 100) as f64 * spacing,
                    0.0,
                ))
                .linvel(Vector::new(if i % 2 == 0 { 20.0 } else { -20.0 }, 0.0, 0.0))
                .additional_mass_properties(rapier3d::prelude::MassProperties::new(
                    Vector::ZERO,
                    1.0,
                    Vector::splat(0.1),
                ))
                .build(),
        );
        if config.colliders {
            w.colliders.insert_with_parent(
                ColliderBuilder::ball(0.5)
                    .density(0.0)
                    .contact_force_event_threshold(0.0)
                    .active_hooks(if config.hooks {
                        ActiveHooks::FILTER_CONTACT_PAIRS | ActiveHooks::MODIFY_SOLVER_CONTACTS
                    } else {
                        ActiveHooks::empty()
                    })
                    .build(),
                h,
                &mut w.bodies,
            );
        }
    }
    assert_eq!(
        world_apply_runtime_settings(
            world.0,
            config.iterations,
            config.substeps,
            config.collision as u32,
            config.contact as u32,
            config.ccd as u32,
            config.sleeping as u32
        ),
        Bool::TRUE
    );
    world
}

#[cfg(windows)]
fn cpu_seconds() -> f64 {
    #[repr(C)]
    struct FileTime {
        low: u32,
        high: u32,
    }
    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn GetCurrentProcess() -> *mut std::ffi::c_void;
        fn GetProcessTimes(
            process: *mut std::ffi::c_void,
            created: *mut FileTime,
            exited: *mut FileTime,
            kernel: *mut FileTime,
            user: *mut FileTime,
        ) -> i32;
    }
    let mut times = [const { FileTime { low: 0, high: 0 } }; 4];
    let p = times.as_mut_ptr();
    // Windows fills four separate FILETIME records for the current process.
    assert_ne!(
        unsafe { GetProcessTimes(GetCurrentProcess(), p, p.add(1), p.add(2), p.add(3)) },
        0
    );
    times[2..]
        .iter()
        .map(|t| (((t.high as u64) << 32) | t.low as u64) as f64 * 1e-7)
        .sum()
}
#[cfg(not(windows))]
fn cpu_seconds() -> f64 {
    f64::NAN
}

fn sample(config: Config, bodies: usize, steps: usize) -> (f64, f64, [f64; 7]) {
    let world = scene(bodies, config);
    let cpu_start = cpu_seconds();
    let start = Instant::now();
    for _ in 0..steps {
        world_step(world.0, 1.0 / 60.0);
    }
    let elapsed = start.elapsed().as_secs_f64();
    let cpu = cpu_seconds() - cpu_start;
    let w = unsafe { &(*world.0).inner };
    assert_eq!(w.bodies.len(), bodies);
    assert!(
        w.bodies
            .iter()
            .all(|(_, b)| b.translation().is_finite() && b.linvel().is_finite())
    );
    if !config.collision {
        assert_eq!(world_collision_event_count(world.0), 0);
    } else if config.dense {
        assert!(world_collision_event_count(world.0) > 0);
    }
    if !config.contact {
        assert_eq!(world_contact_force_event_count(world.0), 0);
    } else if config.dense {
        assert!(world_contact_force_event_count(world.0) > 0);
    }
    let mut stages = [0.0; 7];
    assert_eq!(
        world_get_pipeline_timings(world.0, stages.as_mut_ptr(), 7),
        7
    );
    (elapsed * 1000.0, cpu, stages)
}

#[test]
#[ignore = "Release performance matrix; run alone with --test-threads=1 --nocapture"]
fn world_step_performance_matrix() {
    if cfg!(debug_assertions) {
        panic!("run the matrix with --release");
    }
    let bodies = std::env::var("MPS_MATRIX_BODIES")
        .map(|v| {
            v.parse::<usize>()
                .expect("MPS_MATRIX_BODIES must be an integer")
        })
        .unwrap_or(10_000);
    let steps = std::env::var("MPS_MATRIX_STEPS")
        .map(|v| v.parse().expect("invalid steps"))
        .unwrap_or(1usize);
    assert!(steps > 0);
    assert!(bodies >= 2);
    let base = Config::default();
    let mut configs = vec![
        Config {
            name: "none",
            colliders: false,
            dense: false,
            ..base
        },
        Config {
            name: "sparse",
            dense: false,
            ..base
        },
        base,
        Config {
            name: "dense_all",
            collision: true,
            contact: true,
            ccd: true,
            hooks: true,
            ..base
        },
    ];
    for (name, iterations) in [
        ("solver_1", 1),
        ("solver_2", 2),
        ("solver_4", 4),
        ("solver_8", 8),
    ] {
        configs.push(Config {
            name,
            iterations,
            ..base
        });
    }
    for (name, substeps) in [("ccd_0", 0), ("ccd_1", 1), ("ccd_2", 2), ("ccd_4", 4)] {
        configs.push(Config {
            name,
            substeps,
            ccd: true,
            ..base
        });
    }
    configs.extend([
        Config {
            name: "collision_on",
            collision: true,
            ..base
        },
        Config {
            name: "contact_on",
            contact: true,
            ..base
        },
        Config {
            name: "hooks_on",
            hooks: true,
            ..base
        },
        Config {
            name: "sleep_off",
            sleeping: false,
            ..base
        },
    ]);
    if let Ok(filter) = std::env::var("MPS_MATRIX_CASES") {
        configs.retain(|config| filter.split(',').any(|name| name == config.name));
        assert!(!configs.is_empty(), "MPS_MATRIX_CASES matched no cases");
    }
    let cores = std::thread::available_parallelism().unwrap().get();
    eprintln!(
        "matrix: bodies={bodies}, steps={steps}, logical_cpus={cores}, rayon_threads={}, profiler={}",
        mps_core::rapier::parallel::thread_count(),
        cfg!(feature = "profiler")
    );
    let mut samples = vec![Vec::new(); configs.len()];
    // Warm up code paths, then rotate order to distribute thermal/order bias.
    for config in &configs {
        sample(*config, bodies, steps);
    }
    for round in 0..10 {
        for offset in 0..configs.len() {
            let index = (round + offset) % configs.len();
            samples[index].push(sample(configs[index], bodies, steps));
        }
        eprintln!("matrix repeat {}/10 complete", round + 1);
    }
    let mut raw = String::from(
        "case,bodies,repeat,wall_ms,cpu_seconds,update_ms,broad_ms,narrow_ms,island_ms,solver_ms,ccd_ms,pipeline_ms\n",
    );
    let mut csv = String::from("case,n,mean_ms,p50_ms,p95_ms,cpu_percent_machine\n");
    for (config, sample) in configs.iter().zip(samples) {
        for (repeat, (wall, cpu, stages)) in sample.iter().enumerate() {
            raw.push_str(&format!(
                "{},{bodies},{},{wall:.6},{cpu:.6}",
                config.name,
                repeat + 1
            ));
            for stage in stages {
                raw.push_str(&format!(",{stage:.6}"));
            }
            raw.push('\n');
        }
        let cpu: f64 = sample.iter().map(|v| v.1).sum();
        let mut times: Vec<f64> = sample.iter().map(|v| v.0).collect();
        times.sort_by(f64::total_cmp);
        let total: f64 = times.iter().sum();
        let row = format!(
            "{},10,{:.3},{:.3},{:.3},{:.2}\n",
            config.name,
            total / 10.0,
            (times[4] + times[5]) / 2.0,
            times[9],
            cpu / (total / 1000.0) / cores as f64 * 100.0
        );
        eprint!("{row}");
        csv.push_str(&row);
    }
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target");
    std::fs::create_dir_all(&root).unwrap();
    std::fs::write(root.join("world-step-matrix.csv"), csv).unwrap();
    std::fs::write(root.join("world-step-matrix-raw.csv"), raw).unwrap();
}

/// Jolt/Rapier 跨引擎对比基准（`#[ignore]`，与 `world_step_performance_matrix`
/// 同协议：release、--test-threads=1、10 轮轮换取 p50/p95）。
///
/// **对比方法**（ADR-0008 之后的定论：Jolt 是 C++，不编进本仓库）：
/// 1. 本测试用**与 Jolt 官方 Testbed 基准同构的场景**（10k 刚体球堆 +
///    solver 迭代扫描）跑 mps 的 `world_step`，输出标准化 CSV
///    `target/engine-compare-mps.csv`：每步墙钟毫秒（p50/p95/mean）、
///    CPU%、阶段分解（broad/narrow/solver）。
/// 2. 同机同场景的 Jolt 数字由 Jolt 官方 `PerformanceTest`（JoltPhysics 仓库
///    `Testbed/Tests/PerformanceTest.cpp`，默认 4×4×4 堆叠 ×N）或自建
///    `jolt::PerformanceTest` 采集，填进 `docs/evidence/engine-compare.md`
///    的对照表。两张表同负载、同迭代数（Jolt 12 vs mps 12）、同 sleeping
///    策略才可比。
/// 3. 结论记录进 evidence 文档（日期、commit、CPU 型号、频率），不进 CI。
///
/// 场景刻意与 Jolt PerformanceTest 对齐：立方体堆叠（有休眠收益）而非
/// 本文件主矩阵的无限反弹球对（无休眠、纯 solver 压力）——前者是 MC 服务器
/// 的真实负载形态。
#[test]
#[ignore = "cross-engine compare; run alone with --release --test-threads=1 --nocapture"]
fn engine_benchmark_vs_jolt_protocol() {
    if cfg!(debug_assertions) {
        panic!("run the engine compare with --release");
    }
    // Jolt PerformanceTest 默认 4 级金字塔 × 每级 4×4（共 ~100 动态体 +
    // 地面）；这里放大到 MC 服务器量级：N×N 网格立方体落在静态地面上。
    let side = std::env::var("MPS_COMPARE_SIDE")
        .map(|v| v.parse::<usize>().expect("MPS_COMPARE_SIDE must be usize"))
        .unwrap_or(40); // 40×40 = 1600 立方体，接近 Jolt 大场景
    let steps = std::env::var("MPS_COMPARE_STEPS")
        .map(|v| v.parse::<usize>().expect("MPS_COMPARE_STEPS must be usize"))
        .unwrap_or(600); // 10 秒模拟，够休眠稳定
    assert!(side > 0 && steps > 0);

    let mut wall = Vec::with_capacity(10);
    for _ in 0..10 {
        let world = World(world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        }));
        let w = unsafe { &mut (*world.0).inner };
        // 静态地面。
        w.colliders
            .insert(ColliderBuilder::cuboid(1e4, 0.5, 1e4).build());
        // side×side 立方体堆（间隔略大于边长，避免初始穿插）。
        let spacing = 1.1;
        for i in 0..side {
            for j in 0..side {
                let h = w.bodies.insert(
                    RigidBodyBuilder::dynamic()
                        .translation(Vector::new(
                            (i as f64 - side as f64 * 0.5) * spacing,
                            1.0 + (j as f64) * spacing,
                            0.0,
                        ))
                        .build(),
                );
                w.colliders.insert_with_parent(
                    ColliderBuilder::cuboid(0.5, 0.5, 0.5).build(),
                    h,
                    &mut w.bodies,
                );
            }
        }
        // solver 迭代对齐 Jolt 默认 12。
        assert_eq!(
            world_apply_runtime_settings(world.0, 12, 1, 0, 0, 0, 1),
            Bool::TRUE
        );
        // 预热 60 步（落定+休眠），不计入计时——与 Jolt 采集方式一致。
        for _ in 0..60 {
            world_step(world.0, 1.0 / 60.0);
        }
        let start = Instant::now();
        for _ in 0..steps {
            world_step(world.0, 1.0 / 60.0);
        }
        wall.push(start.elapsed().as_secs_f64() * 1000.0 / steps as f64);
        drop(world); // World RAII 统一销毁（手动 destroy 会 double-free）
    }
    wall.sort_by(f64::total_cmp);
    let p50 = wall[4];
    let p95 = wall[9];
    let mean: f64 = wall.iter().sum::<f64>() / wall.len() as f64;
    let cores = std::thread::available_parallelism().unwrap().get();
    eprintln!(
        "engine-compare: {0}x{0} cubes ({0}x{0} bodies), {steps} steps, 12 iters\n  mean {mean:.3} ms/step, p50 {p50:.3}, p95 {p95:.3}",
        side * side,
    );

    // 标准化输出：docs/evidence/engine-compare.md 的采集脚本消费这个 CSV。
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target");
    std::fs::create_dir_all(&root).unwrap();
    let csv = format!(
        "engine,scene,bodies,steps,mean_ms,p50_ms,p95_ms,logical_cpus\nmps,stacked_cubes,{},{steps},{mean:.4},{p50:.4},{p95:.4},{cores}\n",
        side * side,
    );
    std::fs::write(root.join("engine-compare-mps.csv"), csv).unwrap();
}

/// 轻量性能回归守门（CI 默认跑，非 `#[ignore]`）。
///
/// 与 `world_step_performance_matrix`（release 手动跑）互补：这个场景在
/// debug profile 下也能跑，不追求绝对数字，只抓**数量级**回归——某次改动
/// 若让步进成本随体数超线性爆炸（典型的 per-step 全量重建），这里直接红。
///
/// ## 为什么必须是 128→512，而不是 32→128
///
/// `parallel::PAR_MIN_ITEMS` 恰好是 128。原先的锚点「32 体 对 128 体」因此
/// 横跨了并行阈值——**32 体走串行、128 体走并行**，比值里混进了并行加速比，
/// 而加速比等于机器核数。实测同一提交：本机 12 线程 4.69×（best-of-3）稳过，
/// macOS runner（3–4 核）8.3× 直接越过 8× 阈值。这不是回归，是锚点选错。
///
/// 同机实测（12 线程，20 步，体数一律 4× 增长，best-of-3）：
///
/// | 场景对 | 两侧路径 | 12 线程 | 3 线程 |
/// | --- | --- | --- | --- |
/// | 32→96   | 都串行 | 3.00 | 2.83 |
/// | 32→128  | 串行 / 并行 | 4.69 | — |
/// | 128→512 | 都并行 | 2.59 | 3.23 |
///
/// 取 **128→512**：两端同在并行侧，比值不再随核数漂移（12 核 2.59、3 核
/// 3.23，相对 8× 阈值余量都很大）。理想线性比值 4×，阈值 8× 即「超过线性
/// 2× 就算回归」。
///
/// ## 这个守卫的已知局限（别指望它更多）
///
/// 它对**注入式**的 per-step O(n²) 检测力很弱：实测人为让每步为每个体重算
/// 全体派生量，32→96 的比值只从 2.40 抬到 3.11——一步物理本身的成本远大于
/// 那点注入。根因是「每步分配 / 全量重建」这类回归在计时代价上被真正的物理
/// 工作量稀释。要精确抓它们得数分配次数，但 `mps-test` 是单个测试二进制，
/// 装 `#[global_allocator]` 会污染同文件里其余 1600+ 个测试（`precision_ladder.rs`
/// 顶部已就此定过调子：用 `dhat` / `heaptrack` 这类外部工具，不要装钩子）。
///
/// 也试过「读 `FrameWorkBuffers` 各 scratch 的容量，断言稳态不增长」这条
/// 结构路线：容量是分配的间接代理，而 `world_step` 用 `mem::take` 拿走缓冲、
/// 用完放回，注入 `shrink_to_fit()` 后 `facade` 会重新 reserve 回同样容量，
/// 断言照样绿。**间接代理在这里失效，所以没有采用。**
///
/// 绝对性能与 S 曲线留给 `world_step_performance_matrix` / `engine_benchmark_*`
/// ——都是 `#[ignore]`，release 手动跑，本来就不该进 CI 默认集。
#[test]
fn performance_smoke_guard_step_cost_scales_linearly() {
    let steps = 20;
    // 两端都在 `parallel::PAR_MIN_ITEMS`(128) 之上：比值只反映算法扩展性，
    // 不混入并行加速比（=机器核数）。见函数文档的实测表。
    const SMALL: usize = 128;
    const LARGE: usize = 512;
    const ROUNDS: usize = 3;
    let mut best_small = f64::INFINITY;
    let mut best_large = f64::INFINITY;
    for _ in 0..ROUNDS {
        let world = scene(SMALL, Config::default());
        let start = Instant::now();
        for _ in 0..steps {
            world_step(world.0, 1.0 / 60.0);
        }
        best_small = best_small.min(start.elapsed().as_secs_f64());
        drop(world);

        let world = scene(LARGE, Config::default());
        let start = Instant::now();
        for _ in 0..steps {
            world_step(world.0, 1.0 / 60.0);
        }
        best_large = best_large.min(start.elapsed().as_secs_f64());
    }
    let (t_small, t_large) = (best_small, best_large);
    // 体数 4×：工作量 ≈ 4×。允许到 8× —— 超过说明出现超线性回归。
    let ratio = t_large / t_small.max(1e-9);
    assert!(
        ratio < 8.0,
        "step cost scaled super-linearly: {SMALL}→{LARGE} bodies gave {ratio:.1}x \
         (ideal 4x, allowed < 8x); best of {ROUNDS} rounds was {t_small:.4}s → {t_large:.4}s; \
         suspect a per-step O(n²) rebuild in the hot path"
    );
    // 绝对下限守门：512 体 20 步在 debug 下通常 ~1s；> 20s 说明有病态
    // 回归（debug 波动大，阈值极宽——只抓数量级劣化）。
    assert!(
        t_large < 20.0,
        "{LARGE} bodies × 20 steps took {t_large:.2}s in debug; a pathological regression \
         (accidental O(n²) or per-body allocation per step) is likely"
    );
}

#[test]
fn runtime_settings_validate_before_mutation() {
    let world = scene(2, Config::default());
    assert_eq!(
        world_apply_runtime_settings(world.0, 0, 1, 1, 1, 1, 1),
        Bool::FALSE
    );
    assert!(
        unsafe { &(*world.0).inner }
            .bodies
            .iter()
            .all(|(_, b)| !b.is_ccd_enabled())
    );
    assert_eq!(
        world_apply_runtime_settings(world.0, 2, 2, 1, 1, 1, 0),
        Bool::TRUE
    );
    assert!(
        unsafe { &(*world.0).inner }
            .bodies
            .iter()
            .all(|(_, b)| b.is_ccd_enabled() && b.activation().normalized_linear_threshold < 0.0)
    );
}

#[test]
fn runtime_settings_events_do_not_change_collision_response() {
    let base = Config::default();
    let off = scene(2, base);
    let on = scene(
        2,
        Config {
            collision: true,
            contact: true,
            hooks: true,
            ..base
        },
    );
    world_step(off.0, 1.0 / 60.0);
    world_step(on.0, 1.0 / 60.0);
    assert_eq!(world_collision_event_count(off.0), 0);
    assert_eq!(world_contact_force_event_count(off.0), 0);
    assert!(world_collision_event_count(on.0) > 0);
    assert!(world_contact_force_event_count(on.0) > 0);
    let a = unsafe { &(*off.0).inner };
    let b = unsafe { &(*on.0).inner };
    for ((_, a), (_, b)) in a.bodies.iter().zip(b.bodies.iter()) {
        assert!((a.translation() - b.translation()).length() < 1e-10);
        assert!((a.linvel() - b.linvel()).length() < 1e-10);
    }
}

#[test]
fn runtime_settings_sleeping_and_ccd_have_real_effects() {
    for sleeping in [0, 1] {
        let world = World(world_create(Vec3::default()));
        let h = unsafe {
            (*world.0)
                .inner
                .bodies
                .insert(RigidBodyBuilder::dynamic().additional_mass(1.0).build())
        };
        assert_eq!(
            world_apply_runtime_settings(world.0, 4, 1, 0, 0, 0, sleeping),
            Bool::TRUE
        );
        for _ in 0..120 {
            world_step(world.0, 1.0 / 60.0);
        }
        assert_eq!(
            unsafe { (&(*world.0).inner.bodies)[h].is_sleeping() },
            sleeping != 0
        );
    }
    for ccd in [0, 1] {
        let world = World(world_create(Vec3::default()));
        let w = unsafe { &mut (*world.0).inner };
        w.colliders
            .insert(ColliderBuilder::cuboid(0.02, 2.0, 2.0).build());
        let h = w.bodies.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(-1.0, 0.0, 0.0))
                .linvel(Vector::new(120.0, 0.0, 0.0))
                .build(),
        );
        w.colliders
            .insert_with_parent(ColliderBuilder::ball(0.1).build(), h, &mut w.bodies);
        assert_eq!(
            world_apply_runtime_settings(world.0, 4, 1, 0, 0, ccd, 0),
            Bool::TRUE
        );
        world_step(world.0, 1.0 / 60.0);
        let x = unsafe { (&(*world.0).inner.bodies)[h].translation().x };
        if ccd != 0 {
            assert!(x < 0.0, "CCD failed to stop projectile: {x}");
        } else {
            assert!(x > 0.0, "discrete baseline did not cross thin wall: {x}");
        }
    }
}
