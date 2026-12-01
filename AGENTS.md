# AGENTS.md

给在本仓库里改代码的代理。**这是一个分区索引，不是手册**——按需读区间，别整份吞。

阅读顺序：先读 **§1 摘要**（约 40 行），再按任务查 **§2 地图** 拿到精确行号，只读那一段。**§3 硬规则** 在动任何代码前扫一眼（21 条，一行一条）。

---

# §1 项目摘要（必读，L20 起）

`mps`（Motion Physics System）= Rust workspace，版本 `0.1.4`，edition `2024`，**10 个 crate**。它把 path 依赖的 vendored `rapier3d-f64` 包成稳定 C ABI，再由 JNI / FFM 给仓库外的 Java 宿主用。`rapier/` 是**独立 workspace**，根 `Cargo.toml` 的 `exclude` 已把它和 `docs/` 排除在外。

## 1.1 三个世界的分工

| 层 | crate | 一句话 |
| --- | --- | --- |
| 公式 | `mps-formula` | 纯函数，**禁止** Rapier / 句柄 / arena |
| 通用物理世界 | `mps-core` | 刚体、关节、碰撞、查询 + C ABI |
| 太空世界 | `mps-cosmos` | 独立世界：天体引力、帧层级、宇宙域。**不依赖 `mps-core`** |
| 出口 | `mps-jni` | Java 实际加载的 `mps.dll` / `libmps.so` |

依赖只能沿 `mps-formula → mps-core / mps-cosmos → mps-jni` 单向走。

## 1.2 太空尺度（`mps-cosmos` 的核心设计）

八级帧层级：`Universe(0) → Domain(1) → Galaxy(2) → Sector(3) → Barycenter(4) → Star(5) → Planet(6) → Satellite(7)`。

- **Domain**（宇宙域）= `BigInt` 格点，边长 `2^80 m`；整个银河系只占一个域的 **0.078%**。
- **Sector**（星域）= `i128` 格点，边长 `2^53 m ≈ 0.95 光年`；整个太阳系在**一个** sector 里。
- 精度铁律：**帧内坐标是权威值**，`RigidBody::translation()` 只是根帧缓存视图。力律只吃 `Offset`（相对量），不收绝对坐标。
- 验收标准：同一条轨道在原点与 4.2 光年处必须**逐位相同**（`precision_at_scale`）。

## 1.3 预置数据（ADR-0059 及其扩充）

| 模块 | 内容 |
| --- | --- |
| `mps-formula::ephemeris` | 太阳系 9 天体，JPL Table 1 六根数 + 变化率 |
| `mps-formula::ephemeris_bodies` | 22 颗卫星 + 6 个矮行星/小行星 |
| `mps-formula::galaxy_data` | 30 颗邻近恒星 / 25+ 星域（索引**由坐标算出**） |
| `mps-formula::stellar_bodies` | 恒星 → `CelestialBody`（`GM = 质量 × SUN_GM`，单常数源） |
| `mps-formula::exoplanets` | 11 颗根数齐全的系外行星 |
| `mps-cosmos::galaxy` / `::exoplanets` | 数据 → 帧树（一星域一 Sector、不编行星） |

## 1.4 当前规模（**不要手抄进散文**）

权威来源是生成物，不是这份文档：

```text
cargo run -p xtask -- dump-metrics     → crates/mps-web/src/metrics.rs（18 个常量）
cargo run -p xtask -- capability-map   → docs/CAPABILITY_MAP.md（逐模块入口/JNI/测试覆盖）
```

`docs_index_consistency` 会核对本文档、`README.md`、`ARCHITECTURE.md` 里出现的**测试数与入口数**——写错就红。

---

# §2 文档地图（要 X 就读这一段）

| 要做什么 | 读哪一段 |
| --- | --- |
| 动 crate 边界 / 世界步进 / 句柄 / FFI 面 | [ARCHITECTURE.md](docs/ARCHITECTURE.md) **全文 112 行**；只关心某层时：三层职责 L29-79、ABI 边界 L80-97 |
| 加依赖 / 错误码 / 生成物 / feature / 测试 | [BOUNDARY.md](docs/BOUNDARY.md)：依赖 L8-35、错误两通道 L36-60、ABI 兼容 L61-74、句柄内存 L75-82、feature L83-94、测试 L95-103、生成物 L104-117、数值 L118-124、文档 L125-131 |
| 判断「现在做还是别做」 | [ROADMAP.md](docs/ROADMAP.md)：现状 L5-21、**还开着** L22-53（每条附可执行判据）、明确不做 L54-77、改路线 L78-80 |
| 改一条已记录的决定 | [adr/README.md](docs/adr/README.md)（63 篇索引，一行一篇的结论摘要；按主题分四组：太阳系 0059 / 银河系 0061 / 系外行星与精度 0062 / 快照与 ABI 0063） |
| 宣称某行为已被钉住 | [evidence/README.md](docs/evidence/README.md)（17 份证据，每份记录「用什么命令证明」） |
| 长任务中断后接着做 | [CHECKPOINT_RECOVERY.md](docs/CHECKPOINT_RECOVERY.md)：开工登记 L5-13、生成物对照 L14-32、中断先看工作区 L33-47、可停下状态 L48-57、性能矩阵 L58-63、文档任务 L64-70 |
| 改 C ABI | [CAPABILITY_MAP.md](docs/CAPABILITY_MAP.md)（**生成物**，六处位置的权威清单 + 页尾「改动配方」） |
| 看 `mps-core` 某源文件的导览 | [mps-core.md](docs/mps-core.md) → 再进 `docs/mps-core/<文件>.md` |
| 代码注释里的 `§N` | [DESIGN.md](DESIGN.md)（`§3.2` 错误码双通道，L5-7）、[OPTIMIZATION.md](OPTIMIZATION.md)（`§1`–`§13`、`§N1`–`§N8`）。**章节号是守门测试的锚，不能改号** |

## 2.1 太空相关的 ADR 速查

| ADR | 一句话 |
| --- | --- |
| [0048](docs/adr/0048-relative-quantities-in-force-laws.md) | 力律只收相对量，不收绝对坐标 |
| [0050](docs/adr/0050-frame-scoped-bodies.md) | 帧内坐标权威，`translation` 只是缓存 |
| [0051](docs/adr/0051-rotating-frame-dynamics.md) | 转动帧：科氏 + 离心，只支持一级 |
| [0054](docs/adr/0054-cosmos-frame-hierarchy.md) | 八级层级标准 |
| [0055](docs/adr/0055-sector-lattice.md) | 星域 = `i128` 均匀区块，跨语言 16 字节大端补码 |
| [0056](docs/adr/0056-universe-domain-lattice.md) | 宇宙域 = `BigInt` 格点 + 加载/卸载 |
| [0057](docs/adr/0057-universe-timestamp.md) | 时间戳 = `i64` **微秒** |
| [0058](docs/adr/0058-world-snapshot.md) | 世界快照：存盘 → 重启 → 继续跑 |
| [0059](docs/adr/0059-solar-system-ephemeris.md) | **太阳系本体**预置星历（已拆分，见下表） |
| [0060](docs/adr/0060-recenter-in-framed-worlds.md) | 带帧世界 `recenter` 拒绝执行 |

> ADR-0059 原本 31 KB 单文件，已拆成 4 篇（原 32 KB，现 7.8 / 11 / 9.1 / 6.8 KB）。按关键词找：

| 要找什么 | 读哪篇 |
| --- | --- |
| 太阳系 JPL 根数、有效期、精度声明 | [0059](docs/adr/0059-solar-system-ephemeris.md)（7.8 KB） |
| 卫星、矮行星、邻近恒星、恒星引力源、开普勒校验 | [0061](docs/adr/0061-galactic-and-stellar-gravity.md)（11 KB） |
| 系外行星、行星帧树、**分层精度验收** | [0062](docs/adr/0062-exoplanets-and-precision.md)（9.1 KB） |
| 世界快照 v5、按名字身份、七个 C ABI 出口、`position` 口径 | [0063](docs/adr/0063-catalogue-snapshot-and-abi.md)（6.8 KB） |

---

# §3 硬规则（21 条，动代码前扫一眼）

**分层与依赖**

1. 公式函数只做输入到输出。读刚体、施力、步进放 `mps-core` / `mps-cosmos`。
2. `mps-cosmos` **不得**依赖 `mps-core`；`mps-formula` 不得依赖二者。
3. 不要把 `rapier/` 并进本 workspace，也不要改它来迁就上层（除非任务明确是修 vendored fork）。

**C ABI**

4. 名字用 `模块_动词`，snake_case。**已发布的名字、参数、失败哨兵、`_flag` 变体保持不变**；要破坏就新开 ADR。
5. **绝不**给已发布的 C ABI 入口加参数——需要新语义就新开一个入口。
6. 每个 `extern "C"` 入口必须套 `ffi_guard`（`catch_unwind`）。release profile 的 `panic` 必须保持 `"unwind"`。
7. 句柄：世界与 builder 是不透明指针；刚体/碰撞体/关节是 packed `u64`。**不要把 Rapier 类型送过 ABI**。

**错误码**

8. `u32`：`ERR_OK=0` … `ERR_INTERNAL=6`。`mps-formula` 与 `mps-core` **各自字面声明**（cbindgen 不认 `pub use`）——改一边必须改另一边。
9. 纯公式的数值域错误走 `FormulaError`，不写线程局部错误槽；FFI 边界再映射成 `ERR_*`。

**测试**

10. **源 crate 里不写 `#[cfg(test)]`**。全部集成测试放 `mps-test`，按源模块镜像。
11. 新增 `mps-core` / `mps-cosmos` / `mps-formula` 子模块时，同步加 `mps-test` 镜像文件，并在 `crates/mps-test/src/lib.rs` 的**正确块**（cosmos 还是 rapier）里 `pub mod` 挂上。`verify_module_mirror` 查两条：文件名镜像 + 每个测试文件都被声明（未声明的文件不会被编译）。
12. 搬不动就改成 `pub` 并注明理由（`registry.rs` 是范例）。
13. **每条新守卫都要做变异验证**：把被保护的代码改回去，确认测试变红（期望 `MUT=101`）。没红过就不知道它测的是不是真东西。

**生成物**

14. 改了会进头文件的 FFI 后要重新构建并提交 `crates/mps-core/include/rigid_body.h` 与 `crates/mps-cosmos/include/cosmos.h`。**不要手改**；CI 只在 Linux 上 diff 这两份。
15. 改了测试 / JNI / core FFI 数量后跑 `dump-metrics`，提交 `crates/mps-web/src/metrics.rs`（18 个常量）。
16. **不要手改** `include/*.h`、`metrics.rs`、xtask 生成的 Java。
17. 新增文档时，在拥有它的那份索引里加一行（`docs/README.md` / `docs/adr/README.md` / `docs/evidence/README.md` / `docs/mps-core.md`），否则 `docs_index_consistency` 红。

**其它**

18. `default = []`。`anvilkit-bridge`、`relative-force`、`profiler` 不进默认集；不要为了"顺便编译过"去开 `--all-features`。
19. 格式：`rustfmt.toml`（edition 2024，宽 100，4 空格）。文档注释里的缩写跟 `clippy.toml` 的 `doc-valid-idents` 一致。
20. 提交信息**不用** Conventional Commits。用日期戳（如 `2026.8.26`）或一句短描述。
21. 不要静默这些守门：`error_consistency`、`verify_module_mirror`、`verify_metrics_sync`、`arena_compat`、`version_consistency`、`verify_ffi_guard`、`docs_index_consistency`、`no_inline_cfg_test`。

---

# §4 命令

**开工前**先跑 `cargo run -p xtask -- verify --list`，它打印的八步就是验收全貌。

```text
cargo run -p xtask -- verify               # 唯一验收入口，一个退出码
cargo run -p xtask -- verify --keep-going  # 一次看到所有失败
cargo run -p xtask -- verify --skip test   # 长跑时跳过测试重跑
```

八步：`fmt` / `clippy` / `test` / `build-release` / `headers` / `metrics` / `capability-map` / `web-audit`，对着 `.github/workflows/ci.yml` 一一实现。

⚠️ **`fmt` 步骤从根 `Cargo.toml` 的 members 现场解析包名**再逐包 `-p` 圈定。**不要改回 `cargo fmt --all --check`**：新版 rustfmt 会顺着 path 依赖把 vendored `rapier/`、`parry/` 卷进 `--all`，按本仓库的 `rustfmt.toml` 重排 fork 代码，破坏 ADR-0008 的补丁纪律（提交 `52a4b59` 就是在修这个）。

定位问题时才单跑：

```text
cargo test -p mps-test <名称>           # 不要无目的地跑完全部
cargo build --release -p mps-jni        # Java 加载的库
cargo run -p xtask -- dump-metrics      # 只重生 metrics.rs
cargo run -p xtask -- capability-map    # 只重生 docs/CAPABILITY_MAP.md
```

**本机 Windows 已知坑**（会挡住全量 `clippy` / `test` / `build-release`）：

- `ring v0.17.14` 的 build script 需要 C 编译器（`cl: 命令行 error D8050`）。被它挡住时改用**逐 crate** 命令。
- 测试里**不要写 `%TEMP%`**（`Os { code: 5, PermissionDenied }`），用 `CARGO_MANIFEST_DIR/../../target/...`。
- 本机用 GNU 工具链（`stable-x86_64-pc-windows-gnu`）。没有 `link.exe` 时不要切 MSVC。

---

# §5 CI 与本地不一致的地方

CI（`.github/workflows/ci.yml`）在 Ubuntu / Windows / macOS 跑同一套默认 features，外加：

- Linux 上两份头文件 `git diff --exit-code`
- `dump-metrics` 后的 `git diff`
- `python3 crates/mps-web/scripts/web_audit.py`
- `jni-smoke` job：真实 JVM 加载 cdylib，跑 `crates/mps-test/java/` 下的 **7 个** fixture

⚠️ **改了 JNI 签名就必须改 fixture**——Rust 侧全绿不代表 CI 会绿。`jni-smoke` 和跨 OS 矩阵**只能由 CI 跑**，`xtask verify` 覆盖不到。

---

# §6 这份索引自身的规矩

- **§1 是稳定摘要**：改它意味着项目定位变了。
- **§2 地图的行号会漂**：改文档结构时同步更新这里的行号，`docs_index_consistency` 只查链接可达、不查行号准确性——**这条要人工守**。
- **§3 每条都对应一个守门或一条明确的人工规矩**：加规则前先问「谁会在违反时报警」。没有答案的规则不要写进来（会腐烂成传说）。
- **§1.4 的数字不手抄**：一律指向生成物。
