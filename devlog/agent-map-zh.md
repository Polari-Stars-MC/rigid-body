# Agent Map（中文）— 先按 crate 检索

> 这是 [agent-map.md](agent-map.md) 的中文版：**结构完全一致，一个 crate 一页**。
> 两版若不一致，以英文页为准（英文页是原文，这里是译文）。
>
> 读法：在本页找到 crate → 只打开那一页 → 看它的「文件在哪」和「不能破坏」。不要通读。

---

## 1. 选 crate

19 个工作区成员，按仓库自己的分组排列。

| 分类 | 页面 |
| --- | --- |
| 公式层 | [mps-formula](agent-map-zh/formula/mps-formula.md) — 纯公式，数值进、数值出 |
| 分子层 | [mps-molecular](agent-map-zh/molecular/mps-molecular.md) — 粒子演化与刚体耦合 |
| 通用物理 | [mps-core](agent-map-zh/core/mps-core.md) — 通用物理世界 + `mps_*` C ABI |
| 太空 | [mps-cosmos](agent-map-zh/cosmos/mps-cosmos.md) — 太空世界、框架、域 + `cosmos_*` C ABI |
| 数据面 | [mps-arena](agent-map-zh/arena/mps-arena.md) · [mps-mode-abi](agent-map-zh/arena/mps-mode-abi.md) · [mps-unsafe](agent-map-zh/arena/mps-unsafe.md) — 共享内存仲裁区 |
| 宿主 | [mps-jni](agent-map-zh/host/mps-jni.md) · [mps-ffm](agent-map-zh/host/mps-ffm.md) — JVM 加载的两个 cdylib |
| GPU | [mps-gpu-abi](agent-map-zh/gpu/mps-gpu-abi.md) · [mps-gpu](agent-map-zh/gpu/mps-gpu.md) · [mps-vulkan](agent-map-zh/gpu/mps-vulkan.md) · [mps-cann](agent-map-zh/gpu/mps-cann.md) · [mps-emu64](agent-map-zh/gpu/mps-emu64.md) |
| 测试 | [mps-test](agent-map-zh/test/mps-test.md) — 测试镜像与守卫 |
| 站点 | [mps-web](agent-map-zh/web/mps-web.md) — 文档站 |
| 工具 | [xtask](agent-map-zh/tooling/xtask.md) · [mps-build-common](agent-map-zh/tooling/mps-build-common.md) · [mps-bindgen-macro](agent-map-zh/tooling/mps-bindgen-macro.md) |
| 跨 crate | [cross-crate](agent-map-zh/contracts/cross-crate.md) · [gate](agent-map-zh/contracts/gate.md) · [traps](agent-map-zh/contracts/traps.md) — 只在改动跨出一个 crate 时读 |

---

## 2. 只知道问题、不知道 crate

| 问题 | 页面 |
| --- | --- |
| 一条方程、一个常数、一张天体表 | [mps-formula](agent-map-zh/formula/mps-formula.md) |
| 碰撞响应、关节、软体、流体、破碎、体素、查询、事件 | [mps-core](agent-map-zh/core/mps-core.md) |
| 行星引力、轨道、参考框架、域、存档、通信、飞行 | [mps-cosmos](agent-map-zh/cosmos/mps-cosmos.md) |
| 一个 Java 方法、`MPSNative`、一个 JNI 符号 | [mps-jni](agent-map-zh/host/mps-jni.md) |
| 一个仲裁区偏移、一个 body slot、`sun.misc.Unsafe` | [mps-unsafe](agent-map-zh/arena/mps-unsafe.md)、[mps-arena](agent-map-zh/arena/mps-arena.md) |
| 生成头文件里的某个符号 | [mps-core](agent-map-zh/core/mps-core.md) 或 [mps-cosmos](agent-map-zh/cosmos/mps-cosmos.md)，直接 grep 头文件 |
| 新模块的测试该放哪 | [mps-test](agent-map-zh/test/mps-test.md) |
| 门禁为什么红、哪个文件是生成物 | [gate](agent-map-zh/contracts/gate.md) |
| GPU 一致性、后端、kernel | [gpu](agent-map-zh/gpu/mps-gpu.md) |
| 跨 crate 的依赖方向与 ABI 约束 | [cross-crate](agent-map-zh/contracts/cross-crate.md) |
| 看起来像 bug、实际是设计决定 | [traps](agent-map-zh/contracts/traps.md) |

---

## 3. 阅读规则

- 每页固定五段：**负责** / **文件在哪** / **不能破坏** / **怎么验证** / **怎么改**。跳到你需要的那段即可。
- 模块的 `//!` 文档头是全仓库信息密度最高的文本：读 20–40 行头，胜过读 2000 行实现。
- **不要读**：`target/`、`.cargo-home/`、`Cargo.lock`、以及 `rapier/` 深处（1492 个 `.rs`，独立 workspace）。
- **不要手数计数**：[metrics.rs](../crates/mps-web/src/metrics.rs) 只有 57 行，是生成物、也是唯一真源。
- 硬规则见 [AGENTS.md](../AGENTS.md)（中文译本 [AGENTS-zh.md](../AGENTS-zh.md)），计划与未完成项见
  [POA.md](POA.md)。

---

## 4. 往这份地图里加东西

- 一个分类一个目录，一个 crate 一个文件，文件名就是 crate 名——例如
  [agent-map-zh/gpu/mps-vulkan.md](agent-map-zh/gpu/mps-vulkan.md) 或
  [agent-map-zh/core/mps-core.md](agent-map-zh/core/mps-core.md)。
- 新页**必须从本索引加链接**：文档守卫要求 `devlog/` 下每一页都能从 [main.md](main.md) 按链接到达，本索引就是那条路径。
- **中英两版成对更新**：先改英文页（原文），再同步中文页；只改一版会让另一版静默过期。
- 只改你动到的那一页，不要顺手润色其他页。
