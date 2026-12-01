# CHANGE_LOG

Decision history. **This replaces `docs/adr/` as the place new decisions go.**

## How this file works

- Append-only. A new decision gets a new entry at the end of its group; **nothing is renumbered or deleted**.
- One entry = one decision, 1-3 lines: what was decided, plus the reason that would otherwise be lost.
- Grouped by area, chronological inside each group. Read only the group you need.
- Entries before 2026.8.28 are condensed from the retired `docs/adr/NNNN-*.md`. The `NNNN` id is preserved so existing code comments still resolve to a meaning.

| Group | Ids | Covers |
| --- | --- | --- |
| A Foundations | 0001-0008 | Backend, layering, error codes, handles, test policy, generated artefacts |
| B Bodies & joints | 0009-0017 | Per-body sim domains, rolling resistance, motor families, force containers |
| C Rendering & light | 0018-0033, 0039 | Tyndall, Mie scattering, CIE integration |
| D Verification | 0034-0038, 0040-0041 | Limit scans, conservation laws, analytic cross-checks, host integration |
| E Precision | 0042-0047 | hyperreal bounds, exact arithmetic, f128 gate |
| F Frames & spacetime | 0048-0058 | Relative quantities, frame hierarchy, sectors, domains, snapshots |
| G Space catalogue | 0059-0063 | Solar system, galactic data, exoplanets, snapshot v5 |

## A. Foundations

- **0001 模拟用 f64 Rapier** - 物理后端固定为 `rapier3d-f64`，依赖名 `rapier3d`，path 指向 `rapier/crates/rapier3d-f64`，并打开 `parallel`。不设 f32 feature，不在 ABI 上提供第二套世界。
- **0002 两个世界，公式无世界** - `mps-formula` 只有纯函数和自己的 C ABI。没有 `WorldHandle`，没有 Rapier 依赖。
- **0003 错误码双侧字面声明** - `ERR_OK` … `ERR_INTERNAL`（0 到 6）在 `mps-formula::error` 与 `mps_core::rapier::error` 各写一份字面常量。core 用编译期 `assert!` 钉住两者相等。
- **0004 不透明句柄** - 世界和 builder 以不透明指针交接，由成对的 create / destroy 管理。
- **0005 测试集中在 mps-test** - 全部集成测试放在 `mps-test`。目录与 `mps-core/src/rapier`、`mps-formula/src`、`mps-cosmos/src` 镜像。源 crate 不另放一套内联测试来代替这个镜像。
- **0006 生成物不手改** - `rigid_body.h` 与 `cosmos.h` 只由 `mps-build-common::run_cbindgen` 在 `build.rs` 里生成。
- **0007 vendored Rapier 保持独立 workspace** - 根 workspace `exclude = ["rapier", "docs"]`。`rapier3d-f64` 只通过 path 依赖进入 `mps-core` 与 `mps-cosmos`，并继续解析它自己的 workspace。
- **0008 rapier fork 固定在 python-v0.36.1 基线，同步走独立变基分支** - 1. **基线固定**：`rapier/` 的合并基线永远是某个 `python-vX.Y.Z` tag。不允许从上游 `main`/`master` 取提交。

## B. Bodies & joints

- **0009 体级模拟域：炮弹停在模拟边界外时用 set_enabled 冻结** - 1. **三个 C ABI 入口**（`world.rs`，沿用 `模块_动词` 命名）：
- **0010 刚体接触的滚动阻力进 fork 求解器，接触力学与凸分解进公式层** - 1. **滚动阻力进 fork 求解器**（而不是在 `mps-core` 里 step 后补阻尼力）。
- **0011 multibody 关节的逐 DoF 阻尼与 `brake()`：让电机真的能停** - 1. **给 `MultibodyJoint` 加独立的 `spring_damping`**，力
- **0012 电机家族进公式层：从「一个伺服」到「一族机器」** - 在 `mps-formula` 新增 `motors.rs`，覆盖现实里常见的电机家族。纯函数、
- **0013 multibody 关节的力矩上限：让九种电机模型在两条关节路径上通用** - 1. **`MultibodyJoint` 加逐 DoF 的 `spring_max_force`**，默认 `Real::MAX`
- **0014 fork 的力容器模型：持久力不必每帧重加** - 引入 `force_containers` 模块，把力按 **kind** 分类，每个 kind 一个
- **0015 fork 的显式禁用碰撞对** - 在 narrow phase 加一张 `disabled_collider_pairs: HashMap<ColliderPair, ()>`，
- **0016 C ABI 通用属性通道** - 引入通用属性通道，让"设置一个标量属性"不再各占一个符号：
- **0017 向量 + 可选开关通道** - 新增 `rigid_body_set_vec3_flag_param(world, handle, param, x, y, z, flag)`。

## C. Rendering & light

- **0018 丁达尔效应的数据层** - 新增 `mps_formula::tyndall`（纯公式）+ `mps_core::rapier::emag` 里的 C ABI 包装。
- **0019 SPH / 颗粒粒子云驱动的体积散射** - 新增两块：
- **0020 丁达尔效应的光谱版本（RGB 分通道）** - 新增 `mps_formula::tyndall_spectral` + `mps_core` 里的 4 个 C ABI。
- **0021 粒子驱动的光谱散射** - 新增 `inscatter_spectral_through_particles` + C ABI `tyndall_spectral_from_world`。
- **0022 多次散射近似** - 新增 `inscatter_along_ray_multiple`，用**阶数递推 + 等比级数**近似。
- **0023 均匀网格空间加速** - 新增 `UniformGrid` 与 `inscatter_through_particles_accelerated`。
- **0024 丁达尔效应的完整合成** - 新增 `inscatter_spectral_full` + C ABI `tyndall_spectral_full_from_world`。
- **0025 Riccati–Bessel 与米氏精确解** - 新增 `mps_formula::bessel`，自己实现：
- **0026 米氏精确解接入** - 新增三个函数 + 三个 C ABI：
- **0027 复折射率与吸收** - 新增两个函数 + 两个 C ABI：
- **0028 米氏系数归一化修复** - (no decision paragraph extracted; see group notes)
- **0029 对数导数递推替代复数幂级数** - 改用 Bohren–Huffman 的**对数导数**形式，删掉复数幂级数。
- **0030 由精确米氏算光谱光学参数** - 新增 `SpectralOptics::from_mie` + C ABI `tyndall_spectral_optics_from_mie`。
- **0031 放开尺寸参数上限与批量米氏求解** - 对应 `x ≲ 1900`，即 550 nm 下直径约 330 µm 的颗粒（毛毛雨量级）。
- **0032 CIE 加权积分替代三离散波长** - 新增 CIE 1931 色匹配函数与光谱积分，替代三离散波长。
- **0033 每步解析积分替代中点法** - 改用**每步解析积分**：
- **0039 粒子云 + CIE 积分** - 新增 `inscatter_rgb_from_particles` + C ABI `tyndall_rgb_from_world`。

## D. Verification & integration

- **0034 零引用 C ABI 的有限性扫描** - 新增 `crates/mps-test/src/rapier/ffi_finiteness.rs`：对签名形状**严格为**
- **0035 守恒律断言** - 新增 `crates/mps-test/src/rapier/conservation_laws.rs`，10 项测试，纯 C ABI 面。
- **0036 解析解对照（热力学 / 相对论 / 等离子体）** - (no decision paragraph extracted; see group notes)
- **0037 历史缺陷的回归防线** - (no decision paragraph extracted; see group notes)
- **0038 轮胎力的量纲与物理不变量** - (no decision paragraph extracted; see group notes)
- **0040 `mps-cosmos` ABI 契约与三个无效 setter** - 新增 `crates/mps-test/src/cosmos/abi_contract.rs`，6 项测试。
- **0041 宿主集成指南与三处事实修正** - 新增 `docs/host-integration.md`。九节：

## E. Precision

- **0042 hyperreal 的适用边界：参考解层可用，模拟热路径不可用** - **`hyperreal` 只允许出现在参考解层（`mps-test`，dev-dependency）。**
- **0043 精确算术的替代品选型：分数存储可用，符号化开方需自建** - | 用途 | 选择 | 理由 |
- **0044 精度组合策略：判定路径可以组合，累积路径不行** - | 坐标类型 | 精确层 | 实测成本 | 新依赖 |
- **0045 惰性精确值：算一次、发布成不可变、之后只读共享** - recipe（Sync、小、可共享）        惰性计算（只发生一次）        发布值（不可变、可共享）
- **0046 无损精度：按「误差发生在哪个阶段」选方法，而不是选一个万能类型** - `KahanSum` / `KahanVec3`（`crates/mps-formula/src/math.rs`）已经覆盖主要受力路径
- **0047 rapier 兼容 f128：门槛未过，排在「条件触发的备选」而不是实施队列** - `f128` 不是「在 rapier 里加一个 feature」能解决的。它需要同时满足七层条件，

## F. Frames & spacetime


- **0048 相对量才是物理量：力律不接收绝对坐标** - `crates/mps-cosmos/src/offset.rs`（新模块）：
- **0049 参考系图：多尺度共存靠坐标系，不靠更宽的浮点** - `crates/mps-cosmos/src/frames.rs`（新模块）：
- **0050 帧作用域：帧内坐标是权威值，`translation` 只是缓存视图** - 权威：  (frame_id, 帧内坐标)              ← 小量，全尺度上 ~1e-16 相对精度
- **0051 转动帧的动力学：科氏 + 离心，只支持一级** - 角速度 `ω`（帧内度量，rad/s）的转动帧里：
- **0052 录制 v3：把「权威状态」而不是「缓存视图」写进回放** - v1 帧：magic MPSDR01 | body_count | dt | per body (handle + 13 lanes)
- **0053 回放器：录下来的帧状态必须能**读回去继续跑**** - [BOUNDARY.md](../BOUNDARY.md) 禁止 `mps-core` 依赖 `mps-cosmos`，所以：
- **0054 cosmos 的标准参考系层级：星系 → 星域 → 标定点 → 恒星 → 行星 → 卫星** - 宇宙(0) → 星系(1) → 星域(2) → 多星标定点(3) → 恒星(4) → 行星(5) → 卫星(6)
- **0055 星域是 i128 均匀区块格点，跨语言走 16 字节大端补码** - 星域索引是 i128 三元组，编码成 16 字节大端补码跨语言传递；64 在 2^53 m 以上会丢索引的低位，所以索引绝不过 64。
- **0056 宇宙域：BigInt 格点 + 加载/卸载** - 宇宙(0) → 宇宙域(1) → 星系(2) → 星域(3) → 多星标定点(4) → 恒星(5) → 行星(6) → 卫星(7)
- **0057 宇宙时间戳：让卸载的域能被「补回现在」** - CosmosWorld::timestamp() -> i64            // 微秒
- **0058 世界级快照：让「存盘 → 重启 → 继续跑」成立** - | 内容 | 为什么必须存 |

## G. Space catalogue

- **0059 太阳系预置星历：轨道根数、自转轴倾角、宇宙域坐标** - `ephemeris::SolarSystemBody` 有 17 个字段，但没有 `gm` / 半径 / J 带谐。要拿完整
- **0060 ADR-0060：带帧世界里 `recenter` 拒绝执行** - **`recenter` 在帧图非空的世界里拒绝执行**：不做任何修改，返回 `Vector::ZERO`。
- **0061 银河系扩展天体数据与恒星引力源** - (no decision paragraph extracted; see group notes)
- **0062 系外行星与分层坐标精度验收** - (no decision paragraph extracted; see group notes)
- **0063 世界快照 v5 与天体目录 ABI** - (no decision paragraph extracted; see group notes)

