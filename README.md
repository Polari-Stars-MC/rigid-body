# mps — Motion Physics System

**mps** 既是米每秒，也是 Motion Physics System：一个 Rust workspace 物理引擎，用 **f64** 做刚体仿真，把世界、刚体、碰撞、查询、事件以及整个太空域收在一个稳定的 **C ABI** 后面。JVM 侧通过 JNI cdylib（`libmps`）或 FFM 直接调用它，Rapier 的类型从不跨越边界。

- 版本 **0.1.4**，edition 2024，**19 个 crate**，约 20 万行 Rust。
- 对外只有两种界面：生成的 C 头文件（`rigid_body.h`、`cosmos.h`，以及给"用 `sun.misc.Unsafe` 直接读仲裁区"的宿主准备的 `mps_unsafe.h`）和 Java 类 `org.polaris2023.mps.MPSNative`。
- `rapier/` 是 vendored 的 Rapier fork，自己是独立 workspace，经 path 依赖进来。

英文版见 [README-en.md](README-en.md)。

## 为什么是 f64

长时轨道、航天任务和多体问题里 f32 的漂移不可接受；精度是默认，不是 feature。代价是内存占用和部分算子更贵，这条路是主动选的。

## 分层

| crate | 做什么 | 不做什么 |
| --- | --- | --- |
| `mps-formula` | 纯公式层：数值进、数值出（经典力学、连续介质、化学、电化学、电路、光学、量子、天体、航天……） | 不碰 Rapier、不碰 handle/arena、不持有物理世界 |
| `mps-molecular` | 分子层粒子演化（Lennard-Jones、Coulomb、控温）与刚体弹簧-阻尼耦合 | 不拥有刚体世界、不导出 C ABI；`mps-core` 适配器可选 |
| `mps-arena` | 共享内存仲裁协议本身：头部、命令环、分段布局、空洞簿记、命令线格式 | 不含物理、不含 Rapier、不含 handle 类型 —— payload 由 `ArenaSpec` 描述，不由这个 crate 描述 |
| `mps-mode-abi` | 访问模式 bundle 契约：可选模式库发布的描述符（magic、ABI 版本、模式 id、名字、契约版本）以及宿主拒绝它时用的状态码 | 没有行为、没有依赖、自己没有符号 —— 纯类型契约 |
| `mps-core` | 通用刚体世界 + `mps_*` C ABI（软体、粒子、流体、破碎、铰接、查询、事件、共享内存仲裁、化学器皿模板、电机电路） | 不把求解器类型送过 ABI |
| `mps-cosmos` | 独立太空世界 + `cosmos_*` C ABI（八级框架、天体引力、轨道、飞行、域/星区格点） | 不依赖 `mps-core` |
| `mps-unsafe` | 给"用 `sun.misc.Unsafe` 直接读仲裁区"的宿主准备的元数据面 + 生成的 Java 访问类（JDK 8 / Android，不用 FFM、不走 downcall） | 不含物理、不含 JNI、自己没有仲裁区 —— 只发布偏移和一对 Java 类 |
| `mps-jni` | JVM 装载的 cdylib（`[lib] name = "mps"`），导出 `Java_org_polaris2023_mps_*` | 不含物理逻辑 |
| `mps-ffm` | ABI 版本探针 + 公式层错误通道 | 不导出 JNI 符号 |
| `mps-test` | 全仓库测试镜像，一个 crate 一个 feature 目录 | 生产代码里不写测试 |
| `mps-web` | Dioxus SSR 文档站（zh-CN / en） | — |
| `mps-build-common` | 三个对外头文件共用的 cbindgen 调用 | — |
| `mps-bindgen-macro` | `#[java_struct]` / `#[java_enum]` 标记，供 `gen-java` 扫描 | 不生成任何运行时代码 |
| `xtask` | 验收门禁与生成器（`verify` / `dump-metrics` / `readme-metrics` / `gen-java` / `web-audit`） | — |

可装载的 GPU 栈：一份纯类型契约、一个分发器、两个设备后端。它们都不是交付库的依赖——和交付库并列编译，运行时才打开（`mps-core` → `mps-gpu` → `mps-vulkan` 或 `mps-cann`），所以没有可用加速器的机器照样整机跑 CPU。

| crate | 做什么 | 不做什么 |
| --- | --- | --- |
| `mps-gpu-abi` | 这一栈的 C 契约：符号名、带版本的结构体、设备符号清单 | 不含设备代码，不做分发 |
| `mps-gpu` | 分发器：宿主只打开这一个库，再转发给实际存在的后端 | 自己不干设备活 |
| `mps-vulkan` | 唯一的设备后端：直连 Vulkan（ash），内核用 f64 计算，WGSL 在进程内编译成 SPIR-V | 不碰 rapier 类型，不提供 f32 路径 |
| `mps-cann` | 华为昇腾 NPU 后端（CANN / AscendCL）：用 3 个 f32 肢模拟 f64；默认排在 Vulkan 之前 | 不碰 rapier 类型；无 Ascend 工具链时不产出内核二进制 |

依赖严格单向：`mps-formula` / `mps-mode-abi` / `mps-arena` ← `mps-core` / `mps-cosmos` ← `mps-molecular` / `mps-jni` / `mps-ffm` / `mps-test` / `mps-web`。`mps-cosmos` 不得依赖 `mps-core`；仲裁协议两边都不拥有，所以它单独放在 `mps-arena`。

## 规模（当前快照）

数字由 `cargo run -p xtask -- dump-metrics` 产出（源文件 `crates/mps-web/src/metrics.rs`，禁止手改），会随代码变化；下表由 `cargo run -p xtask -- readme-metrics` 原地同步：

<!-- metrics:begin -->
| 指标 | 数值 |
| --- | --- |
| 工作区 crate | 19 |
| 测试数（`mps-test`，镜像全部 crate） | 2924 |
| `mps-formula` 子模块（学科 + 科学家）/ 公开函数 | 147 / 1132 |
| `mps-core` C 导出（`pub extern "C"`） | 1162 |
| `mps-cosmos` C 导出（`cosmos_*`） | 156 |
| `mps-formula` C 导出 | 163 |
| JNI 入口（`MPSNative` 方法） | 964 |
| 内置天体 / 卫星 | 10 / 30 |
| 可选重力模型 / 轨道积分器 | 4 / 6 |
<!-- metrics:end -->

这里的测试数按源码里的 `#[test]` 声明统计。实际执行、忽略和失败的数量以对应平台和 feature 组合的 `cargo test` 结果为准。

## 太空域：八级框架

```text
Universe → Domain → Galaxy → Sector → Barycenter → StellarSystem → Planet → Satellite
    0         1        2        3        4              5            6          7
```

- 帧内坐标是权威，`translation` 只是缓存，力定律只消费 `Offset`。
- `Anchored` 把位置和它的 `FrameId` 绑成一个类型，`(帧, 坐标)` 不再作为两个参数各自旅行。
- 星域尺度 2^53 m、宇宙域用任意精度整数格点表达（"第 10^40 号宇宙域"也能命名），存档才带大数，运行时路径不带。
- 跨帧查询走精确整数格点；解析不出来时返回 `COSMOS_FRAME_PRECISION_EXHAUSTED`，而不是一个看起来合理的数字。
- 天体带、彗星轨道是"轨道族 + 种子"，按需按索引确定性派生，不存每颗粒子坐标。

## C ABI 契约

- **生成的头文件是唯一权威**：`crates/mps-core/include/rigid_body.h`、`crates/mps-cosmos/include/cosmos.h`，由 cbindgen 从源码生成，不要手改。
- 每个 `extern "C"` 都套 `ffi_guard`：panic 在边界收成 `ERR_*` 错误码，不会打死宿主进程（因此 `panic = "unwind"` 是硬约束）。
- 已发布的符号名与参数不改；需要扩展时加新符号或 `_with` 变体，不改老签名。
- 顶级 ABI 版本在 `mps-ffm::ABI_VERSION`（当前 **5**），宿主加载后先比对再工作。
- `mps-core` / `mps-jni` / `mps-ffm` 默认只启用 `arena`；`mps-core` 的 `anvilkit-bridge` / `relative-force` / `profiler` 默认关闭，`mps-jni` 只转发前两个可选 feature。使用 `--no-default-features` 裁剪 arena 后，已发布的 arena 符号仍然保留，但调用会明确报 `ERR_UNSUPPORTED`。`anvilkit-bridge` / `relative-force` 门控的导出在头文件顶部有单独清单，并和测试侧白名单互相校验。
- 存档与快照都带版本号；读不出的存档会被明确拒绝，而不是给一个看似正常的空世界。
## 实战示例与教程

全部实战内容已迁到文档站（`crates/mps-web`），README 只保留项目概览、分层、C ABI 契约与构建验收。文档站按主题分三组：

- **实战配方**：最小闭环、arena 热循环、逐 body 变更检测、实战清单。
- **实战示例**：arena 分段与访问模式，以及太空、公式、管线、查询、角色、载具、触发区、破碎、体素、事件、存档。
- **实战教程**：八个太阳系模拟、三级火箭入轨、尘埃云光谱台。

文档站是单页 SSR（中英双语），本地用 `cargo run -p mps-web` 起服务；`crates/mps-web/src/pages/` 一页一个文件。

## 构建与验收

```powershell
git submodule update --init --recursive      # 首次 clone：rapier 是子模块
cargo run -p xtask -- verify                  # 唯一的验收入口，一个退出码
cargo run -p xtask -- verify --list           # 列出十步及每步的命令
cargo run -p xtask -- verify --keep-going --skip web-audit
```

| 步骤 | 内容 |
| --- | --- |
| `fmt` | rustfmt，只覆盖 16 个工作区成员（**绝不用 `--all`**：vendored fork 有自己的基线） |
| `clippy` | `--all-targets -D warnings` |
| `features` | `--all-features -D warnings`（门控 ABI 面只有这一步会编译） |
| `test` | 默认 feature 全量测试 |
| `build-release` | release 构建，顺带用 cbindgen 重新生成两个头文件 |
| `headers` | 生成头文件与全新构建结果逐字节一致 |
| `headers-cc` | 两个头文件能进同一个编译单元，且门控导出清单与 ABI 守卫一致 |
| `metrics` | `metrics.rs` 与生成器一致 |
| `javagen` | 重新生成 Java 值类并真的用 `javac` 编一遍 |
| `web-audit` | i18n 键对齐、页内锚点、统计数字卫生 |

生成物步骤排在构建之后：只有先让 cbindgen 写过头文件，才能看出它是新的还是忘了提交。其余子命令是 `dump-metrics`、`gen-java [out]`、`web-audit`。

## CI

- 每个 crate 一条按路径过滤的工作流（`ci-core` / `ci-cosmos` / `ci-ffm` / `ci-jni` / `ci-web`），共用 `_crate.yml`；一条作业跑该 crate 加它所有上游，改什么测什么。
- `ci-jni` 额外做 JVM 侧验证：真实 `System.load` 加载 cdylib，跑 `crates/mps-test/java/` 下的 fixture。
- 每天一次：`nightly`（feature 矩阵、`#[ignore]` 的长跑漂移测试、依赖审计）与 `sanitizers`（Miri + ASAN，盯 `shared_arena` / `bridge` / 句柄注册表这些裸指针路径）。
- `pages` 把 `mps-web` 的静态产物发布到 GitHub Pages，站点基数取自 `base_path`，fork 不需要改硬编码路径。

## 文档与流程

- 在线文档：`crates/mps-web`，单页 SSR，中英双语（`?lang=zh-CN` / `?lang=en`）。
- `devlog/POA.md`：想法与计划清单，未完成项都挂在这里。
- `devlog/main.md`：变更索引（`log: 日期 一句话`），每次改动另在 `devlog/logs/` 留一篇按时间命名的记录。
- [AGENTS.md](AGENTS.md)：给代理的硬规则与推荐做法（测试只进 `mps-test`、`extern "C"` 必须过 `ffi_guard`、不改已发布 ABI、不手改生成物、提交信息与日志格式）。

## 当前状态

- 十步门禁在本地跑通，最近一次结果与原因记在 `devlog/main.md`。
- 粒子管线与 tyndall 光谱面已有 JNI 镜像（48 个入口，守卫测试覆盖密集 id 契约、力场注册、GPU 策略与本机报告、SoA 读回和散射读数）；`world_step` 的按体分片并行、镜像是否成为默认读路径、`cosmos_hill_radius_for` 的 JNI 面仍在 `devlog/POA.md` 的未勾选项里。
