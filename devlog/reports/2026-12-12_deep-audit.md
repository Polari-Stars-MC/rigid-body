# MPS 深度审计与批量修复报告

> 本文件在 2026-12-12 的审计报告基础上重写（原文件在一次编码错误的 PowerShell 回写中损坏，
> 内容按会话记录重建）。结构：§1–§6 是审计结论，§7 是本轮 8 个子智能体的修复记录，§8 是仍未做的事。

- 审计对象：工作区快照 `720e184`（`2026-12-11_21-49-43: implement the 22-item full-project scan plan`）。
- 修复日期：2026-12-12；全部改动留在工作树，**未提交**。
- 规模：19 个 crate、778 个 `.rs`、约 26.8 万行 Rust（`mps-test` 229 个文件 / 约 10.3 万行）。
- 方式：审计阶段 8 个只读子智能体 + 主审 14 条复核；修复阶段另派 8 个子智能体按文件范围并行编辑，
  主审做统一格式化、metrics 重生成与全量测试验证。

---

## 0. 结论摘要

1. 工程底座扎实：1127 个 core 导出全部有 `ffi_guard`，cosmos 152/152 对齐 `cosmos.h`，
   arena v5 帧窗口没有旁路，上一轮 s2xx 修复大部分真实落地。不存在"烂尾工程"。
2. 审计找到 3 个 P0（均在本轮修复）：
   - `EARTH_S` 球谐表只有 36 项而消费者按 42 项布局读取 → 地球 3–8 阶 sin 项错位、最高 6 项恒 0；
   - JNI builder 句柄可二次 destroy/build → `Box::from_raw` 二次 free；
   - CANN 把所有运行时错误映射为 `DEVICE_LOST` → 一次 OOM 永久禁用 NPU。
3. "半成品"的主流形态是"算出来没人用 / 声明了没出口 / 存档了没存全"：
   轮胎力算出不施加、`MpsGpuInfoV1` 填了没人读、`multipole_order` 求解器不读、
   世界档案静默丢弃 5 类配置、`Satellite` 第 8 级只声明不构造。
4. 两条"能力已建、电路没接"已被本轮修掉：调度器读-读互斥（`world_step` 的 sink 从未并行）、
   录制会清空世界事件队列；另修了 arena 委托发布的 seqlock 与发布前校验。
5. 测试面：约 50 个 FFI 测试"只调用不断言"；`abi-audit`/`readme-metrics` 零 CI 调用（本轮接进本地 `xtask verify`）。
6. 覆盖率可用数字描述：98 个 C 导出在测试/JNI/Java 中零出现；JNI 侧 328 个导出没有 Java 名字。
7. POA 账本反向失真：70 条未关闭项 = 52 条真待办 + 13 条决策/记录 + 5 条其实已完成。
8. **更正**：审计 §5.8 曾报告"6 个 web 页面把 `{`/`}` 写成 `{{`/`}}` 导致复制非法"——**这是误报**。
   dioxus `rsx!` 的文本节点按 format 串解析，`{{` 本来就渲染为 `{`；本轮修复时把页面改成单花括号
   反而导致 `cargo check -p mps-web` 失败，已全部回退（见 §7.8）。
9. **第二轮（8 个子智能体）** 又修掉 §8 里可独立完成的 8 组：cosmos 档案 v8、trim 惯量、arena stride 硬校验、
   mem 句柄登记、GPU 生命周期（CUDA Runtime 槽/预热、CANN 单例）、gather 越界钳位 + rigid copy-through、
   OpenCL 分类表钉住、约 50 个无断言测试 + controller 错误槽修复 + POA 清理（§7.11）。
   全量测试 **2601 passed / 0 failed / 22 ignored**，OpenCL 集成测试 6/6。
10. **第三轮（8 个子智能体，用户批准修改 `.ftl`/`.yml`）** 完成 §8 剩余可做项：web 内容与 i18n、
   CI 门禁接线、RapierForce 下 flight 所有权 + 档案 v9、句柄族登记 + controller 读回、
   body/joint 读回（含 JNI/Java）、mirror 渲染插值、JNI 诊断绑定、c907 验证与文档清理（§7.12）。
   全量测试 **2630 passed / 0 failed / 22 ignored**；`c907` 已用隔离快照的 workspace 链接验证关闭。
11. **第四轮（8 个子智能体）** 继续做剩余项：trim 真实主惯量 ABI、JNI mirror/ingress 控制、
   JNI 事件推送（s109）、core 热路径与句柄清理、core 鲁棒性、cosmos 剩余缺陷、formula 数值正确性、
   GPU parity 与可用性语义（§7.13）。全量测试 **2675 passed / 0 failed / 22 ignored**；
   JNI 事件 harness 在真实 JVM 上 53 项检查通过。
12. **第五轮（8 个子智能体，4 个收尾失败由主审接管）**：JNI flight controller 生命周期、
   `Object` 参数进入生成器（事件监听可在 fixture 声明）、arena 描述符（addr/size/epoch）、
   JNI 参数边界、core 未支持入口与错误码、cosmos Satellite 级、web 回放粘贴解码；
   soft GPU policy 因 `rapier` 是 submodule 而受阻回退（§7.14）。全量测试
   **2694 passed / 0 failed / 22 ignored**。
13. **第六轮（3 个子智能体）**：soft GPU adapter policy（含 `rapier` submodule commit
   `a01743b4` 与 gitlink）、satellite 的 C/JNI 入口（ABI 8）、Java SDK quickstart；
   并修掉 quickstart 暴露的无父体 collider 文档与 JNI destroy 错误码不一致（§7.15）。
   全量测试 **2698 passed / 0 failed / 22 ignored**。

---

## 1. 方法与证据分级

- **A 级**：主审打开源码逐行确认（§4 全部为 A 级）。
- **B 级**：子智能体给出且有 `文件:行号`、主审未逐行复核；正文标"据代码"。
- **C 级**：POA 自述，仅在代码交叉验证后引用。

**基线事实（主审重算，修复前 → 修复后）**

| 项 | 修复前 | 修复后 |
|---|---|---|
| 测试数 | 2572 | 2721（`metrics.rs` 已重生成） |
| core C 导出 | 1127 | 1142（全部为新增导出，已有名字/参数/布局未变；第五轮 +1 arena 描述符，第六轮 +1 soft GPU policy） |
| JNI 方法 | 905 | 940 |
| cosmos C 导出 / ABI 版本 | 151 / 6 | 156 / 8（第四轮 +3 主惯量 +1 mirror blend，第六轮 +1 satellite 构造；ABI 7→8 为 additive） |
| formula 函数 / 子模块 | 977 / 147 | 977 / 147 |
| README 规模表 | 与 metrics 一致 | 与 metrics 一致（`readme-metrics` 已重生成） |

---

## 2. 上一轮 s2xx 修复复核（修复前抽查）

| POA 项 | 结论 |
|---|---|
| s201 isaac_newton 球谐副本 | ✅ 已改为 `pub use` 转发 |
| s202 JNI 宏统一守卫 | ✅ 三宏走 `er::ffi_guard`，`&mut JNIEnv` 构造 0 处 |
| s203 ffi_guard 扩到 GPU/JNI | ✅ 62 个 GPU 导出 + JNI `extern "system"` 均覆盖 |
| s204 README 规模表 | ✅ 守卫在，但 CI 从不跑 `readme-metrics`（本轮接进 `verify`） |
| s205 删除 mps-web 内联测试 | ✅ |
| s207 JNI 泛型句柄守卫 | ⚠️ 仅 3 个家族；rapier 8 类句柄约 82 处裸转（本轮未修） |
| s208 GPU 共享 Runtime / OOM 分类 | ⚠️ wgpu 共享已修；CUDA 槽未接；CANN/OpenCL 分类（本轮修） |
| s209 英文注释扩围 | ✅ `rs/toml/java/kt/cpp/c/h` |
| s210 abi-audit | ❌ 工具存在但零 CI 调用（本轮接进 `verify`，.yml 未改） |
| s212 orbit diagnostics 出口 | ✅ |
| s213 根走查深度护栏 | ⚠️ 5 处有上限、4 处无（本轮补齐） |
| s217 定频子步 | ⚠️ 累计器在、计数语义错、插值未做（计数与插值本轮未修） |
| s219 接触修改回调 | ✅ 已注册，但只能整流形 |

---

## 3. POA 70 条未关闭项盘点

- **真待办 52 条**；**决策/记录 13 条**（`:42,:398,:422,:713,:792,:860,:867,:879,:1248,:1539,:1658,:1664,:1715`）；
- **已完成未勾 5 条**：`a807`（`arena_protocol_parity.rs:90` 已是 `+48`）、
  `d006`/`e007f`/`e007j`（metrics 实测已同步）、`c907`（d004 声称关闭，建议实跑一次 workspace 链接后再勾）。
- 52 条按主题：并发/架构 6、arena/协议 10、物理模型 6、集成断点 8、覆盖守卫 7、清理运维 5、GPU 硬件 5。
- 建议：把 13 条决策记录移出 `[ ]`，勾掉 5 条已完成的。

---

## 4. 主审独立复核记录（14 条，A 级）

| # | 断言 | 结果 |
|---|---|---|
| 1 | `mps-test/src/cosmos/flight/_debug.rs` 未声明、永不编译、只打印不断言 | ✅ 已删除（§7.8） |
| 2 | 98 个 C 导出在测试/JNI/Java 中零出现 | ✅ core 54 / cosmos 12 / formula 32 |
| 3 | `multipole_order` 求解器从不读 | ✅ 仅 header + FFI 结构体 + 测试构造 |
| 4 | 轮胎力不施加 | ✅ `tire_model.rs:16-17` 文档明说 host 负责施加 |
| 5 | POA 5 条过期 | ✅ |
| 6 | GPU `backend_of` 缺 5/6 → CANN/OpenCL 报成 Vulkan | ✅ 已修（§7.3） |
| 7 | GPU `precision` 恒 0、F64 分支不可达 | ✅ 已加常量并统一引用（§7.3） |
| 8 | `try_claim` 读-读互斥 | ✅ 已重写为读计数（§7.4） |
| 9 | `cross_validate` 注册即零重力 | ✅ 已修（§7.5） |
| 10 | `debug_recording_capture` 会 `clear()` 世界事件 | ✅ 已修（§7.5） |
| 11 | `EARTH_C` 42 项、`EARTH_S` 36 项、同下标读取 | ✅ 已修（§7.1） |
| 12 | CANN `check()` 全归 `DEVICE_LOST`、BUDGET 分支不可达 | ✅ 已修（§7.3） |
| 13 | JNI builder 二次 destroy = 二次 free | ✅ 已修（§7.2） |
| 14 | `abi-audit` / `readme-metrics` 零 CI 调用 | ✅ 已接进 `xtask verify`（.yml 未动） |

---

## 5. 范围发现（修复前状态；✅ 表示本轮已修）

### 5.1 mps-formula

- ✅ **[P0] `EARTH_S` 布局错位** — `celestial_data.rs:172-226` 只有 36 项，缺 n=3..8 每行 m=0 的 6 个
  `0.0`，`gravitational_models.rs:196-210` 用同一 `c_idx` 读 C/S，要求 42 项。后果：地球 3–8 阶 sin 项
  错位 n−2，(8,8) 越界静默补 0；`mps-cosmos/src/gravity.rs:307` 的 2–10 R_E 路径受影响。
  测试只查"非空"，消费者测试用手搓 4 项表。
- **[P1] `integrator_leapfrog_step` 的 `accel_next_out` 是占位零** — `integrators.rs:599-603` 明写
  `*out = Vec3::default()`，函数只做半踢+漂移。
- **[P1] 错误约定三套并存** — 90+ 文件"有 `return None`、0 个 `set_error`"；formula 的 `ffi_guard`
  入口清槽（`error.rs:68-77`）、core 的同名守卫不清（`mps-core/src/rapier/error.rs:43-51`）。
- **[P1] 绝对 EPSILON 作用在有量纲量上** — `continuum.rs:42/65/105`、`astrophysics.rs:163-166`、
  `relativity.rs:667-694`（`mass < 1e-12 kg` 判为无质量）。
- **[P2] 相变只实现升温方向** — `thermodynamics.rs:142-163`；`f64::EPSILON` 判相变点。
- **[P2] 25 组同名不同式**（`prandtl_number`、`eddington_luminosity`、`hubble_velocity` 等）。
- **[P2] 163 个 `no_mangle` 导出无头文件、不在 abi-audit 的 3 个 TARGETS 内**。
- **[P2] 其它**：`DoublePendulumParams` 默认 g=9.81 与 `G0` 二源；`celestial_data.rs:798` 陈旧注释；
  `relativity.rs:1151-1180` doc 公式量纲不成立；`heliophysics` 只有 4 个函数却自称覆盖磁层/电离层。
- 澄清：`cosmology.rs`/`nuclear.rs`/`fluid.rs` 是纯 `pub use` 兼容层，不是半成品。

### 5.2 mps-core 主体

- ✅ **[P1] `try_claim` 读-读互斥** — `schedule.rs` 用读位掩码当冲突位，两个读者永远互斥；
  `world_step` 三个 sink 全声明 `read_of(Bodies)`，"并行重叠"从未发生；测试只测 `conflicts()`。
- ✅ **[P1] `body_log` 每步丢容量** — `forces.rs:753,786` `mem::take` 后未放回。
- **[P1] s217 只完成 2/3** — `dropped_fixed_steps` 是"积压量"而非"丢弃量"（`world.rs:850-868`），
  **镜像插值未做**（`mirror.rs` 无 prev pose/alpha）。本轮未修。
- **[P1] `interaction.rs` 架构图与实现不符** — `pairwise_gravity`/`per_body_air_drag` 只有测试调用，
  `pairwise_coulomb_friction` 连定义都没有。本轮未修。
- **[P1] 每步全量拓扑哈希、s218 只省写入不省计算** — `soft_upstream.rs:369`、`world.rs:1390-1395`。未修。
- **[P2] 共享 arena 两窗口** — `world.rs:1446` 仍 body-only；integration params/force report/events
  在 `end_frame()` 之后。未修。
- **[P2] 接触修改只有整流形粒度**；零调用 API（`push_force`/`push_torque`/`run_serial`）；
  `live_*` 只增不减；`live_collider` 对有 parent 的 collider 放行；ingress 3 个死字；
  事件队列静默截断；profiler 不出 ABI；`soft_body_step_mass_spring/_implicit` 永远 `ERR_UNSUPPORTED`。

### 5.3 mps-core 专题与协议

- ✅ **[P1] `cross_validate` 抢占重力槽** — `cross_validate.rs:305-319,741-747`，`enabled=false` 时零重力。
- ✅ **[P1] 录制偷事件** — `debug_recording.rs:409-441` 固定 256 并 `clear()`。
- **[P1] 冰雹循环上界由宿主参数决定** — `disasters.rs:684-705`，可到 4.29e9 次迭代。未修。
- ✅ **[P1] 发布器在校验缓冲前读 header** — `mps-arena/src/publish.rs:391`。
- ✅ **[P1] seqlock 用 `Release` + frame 计数盲目 `fetch_add`** — `holes.rs:296-312`、`lib.rs:451-472`。
- **[P1] `anvilkit` 软体永远 1 m 立方体**（`anvilkit.rs:159-224`，`pin` 参数被丢弃）。
- **[P2] `Arena::new` 不校验最小 stride**（越界只靠 `debug_assert`）——本轮按风险评估未改。
- **[P2] `mps-mode-abi` 版本协商只覆盖一半字段**；publisher `flavour`/保留字无人读；
  header offset 112 两 flavour 两种含义；`mps-arena` 文档写 128 B 实际 144。
- **[P2] `world_set_global_tables` 不写全局表**；13 个专题导出零调用者；
  `servo_body_update` 晚一帧。

### 5.4 mps-cosmos + mps-ffm

- ✅ **[P1] flight 体被世界二次积分** — `world.rs` 的 `collect_dynamic_tasks` 只排除 framed；
  `FlightController::step` 自己也步进并施重力。
- ✅ **[P1] 4 处父链走查无 hop 上限** — `query.rs:134`、`transform.rs:136/157/324`；补 `MAX_FRAME_DEPTH`。
- ✅ **[P1] cosmos arena 帧计数 Release 无 fence** — `mps-cosmos/src/arena.rs:604-622`（本轮随 arena 一起修）。
- **[P1] trim 用写死 0.5 惯量生产"收敛判据"** — `flight/trim.rs:236-242`。未修（需设计决策）。
- **[P1] 世界档案静默丢弃 5 类配置** — `world_store.rs:1-32` 承诺 "entire universe"，
  但 perturbation/space_weather/atmosphere_model/flight/radio 全文 0 命中。未修（需格式决策）。
- **[P2] `Satellite` 第 8 级无构造路径**；`n_body_acceleration` 孤儿且软化策略与引擎相反；
  15 处空/失效文档引用；`arg_count` 未被常量断言钉住；`DomainIndex` 负数边界窄一倍；
  `add_sector` 允许 universe→sector；`frame_group_bit` 31 位冲突；`offset_to_root_point` 在根帧相减。

### 5.5 mps-jni + mps-ffm

- ✅ **[P0] builder/mem 句柄可二次 free** — `rapier/lifecycle/rigid_body.rs:19` 直接 `m::<RBH>`；
  C 端 `rigid_body.rs:59-92` 双 `Box::from_raw`。
- **[P1] 328 个 C 导出没有 Java 名字**；`mps-ffm` 声称可 FFM 直连但 fixture 无 `Linker/SymbolLookup`。
- **[P1] 事件面只有轮询**；无部署期 ABI 自检（`abiExportCount` 等不存在）。
- **[P1] s207 只覆盖 3 个家族**；rapier 8 类句柄约 82 处裸转；6 处 cosmos 裸转。
- **[P1] arena 地址/长度两次调用 TOCTOU**；DirectByteBuffer 与 world 生命周期无契约。
- **[P1] `cosmosRecordingFrameCount` 负 `items` → 超大切片**。
- **[P2] 容量转换 253:49 分裂**；数组写入结果被丢弃；panic 兜底 -1.0 与 NaN 契约冲突；
  0 号 collider 被报失败；`cosmosBelt*` 裸指针无长度；`cosmos_abi_version` 无 JNI 镜像。

### 5.6 GPU 栈

- ✅ **[P0] CANN 全归 `DEVICE_LOST`**、BUDGET 分支不可达 — `acl.rs:631-639`、`:483-489`。
- ✅ **[P1] `backend_of` 缺 5/6** — `mps-core/src/rapier/gpu/device.rs:227-238`。
- ✅ **[P1] fp64 恒 0 / 无 `PRECISION_*` 常量** — 各后端 `device.rs`；本轮加常量并统一引用。
- ✅ **[P1] CUDA 兜底 `DEVICE_LOST`**；✅ **OpenCL 全归 `DEVICE_LOST`** —— 本轮改为规范码表：
  -1/-2 → loss，-4/-5/-6 → budget，-30..-68 → invalid，其余 → budget。
- **[P1] 无能力自述（`mps_gpu_capabilities_v1` 0 命中）**；调度面死代码（本轮未删，只在审计中确认）。
- **[P1] CUDA Runtime 槽未接、NVRTC/`clBuildProgram` 在首次 step 内**；CANN `Acl` 每 handle
  `aclInit`/`aclFinalize`；gather 内核无越界钳位；rigid 退化输入不写 out；`gpu::available()` 语义
  被 parity 测试误用。本轮未修。
- **[P2] 参数块 5 份手抄、`DeviceClass` 编号不一致、`retain` 死语义、wgpu `SHARED` 不释放**。

### 5.7 mps-test / xtask / CI

- **[P0] `verify_ffi_guard` 不覆盖 mps-arena/mps-unsafe** —— 本轮未扩围（范围外），但修了
  "注释当屏障"的缺陷（`code_only`）；扩围列为后续。
- ✅ **[P0] `abi-audit` 零 CI 调用** —— 已加进 `xtask verify` 的 12 个 step（`.yml` 未改，见 §8）。
- **[P1] 约 50 个 FFI 测试只调用不断言** —— 未修（需逐个补断言）。
- **[P1] 镜像只覆盖 6/19 crate、只比一层**；`no_inline_cfg_test` 只认整行；✅ 删了其失效的
  `mps-bindgen-macro` 豁免。
- **[P1] `xtask` 行内测试不进 PR** —— 未改 CI，仍在 nightly。
- **[P1] README/AGENTS/devlog 不在 workflow paths** —— `.yml` 未改。
- ✅ **[P1] `dump-metrics` 无 `--check`** —— 已实现 `--check`（只比较、不写盘、行级 diff）。
- **[P1] 22 个 `#[ignore]` 只在 nightly**；无覆盖率/criterion/发布 workflow；
  4 行 README 数字无守卫；`docs_index` 排除 README-en；`replay-viewer` 未编译。

### 5.8 mps-web / 文档 / 构建工具

- **[P1] s113/s114 未做**：站点仍是单页 SSR，回放页只解内置样例，文案却写"可粘贴"。
- ~~[P1] 6 个页面代码样例花括号重复~~ —— **误报，已撤回**（见 §0.8）。
- **[P1] 回放 blob 表"含义"列整体错位一行（中英同错）** — `en.ftl:485-490` / `zh-CN.ftl:485-490`。
  未修（`.ftl` 不在允许编辑的格式内）。
- **[P1] JNI 页库名写成 `mps_rigid_body`、三组计数 117/62/75 与 metrics 的 190/71/91 不符**。未修（`.ftl`）。
- **[P1] API 参考只覆盖极少符号** — 1449 个 C 导出中仅约 150 个在 `mps-web/src` 出现。
- **[P2] 无 Maven 示例工程**；中文 UI 仍有英文标签；README 的 fixture 数（本轮已改为 9）；
  `pages.yml` 注释仍假设 router；`mps-bindgen-macro` 的 `java_field` 死路径；代码侧仍引用已删除的 docs/。
- 正面：部署链 s215 正常；`mps-build-common` 无缺陷；metrics/README 数字一致。

---

## 6. 系统性问题

1. **"已发布 ≠ 已验证"**：98 个 C 导出零引用、328 个无 Java 面、约 50 个无断言测试。
2. **"文档承诺 > 实现"**：`world_store` 的 entire universe、`interaction.rs` 架构图、
   `heliophysics` 覆盖范围、`anvilkit` AABB、`mps-arena` 的 128 B。
   （原报告"web 花括号"一条已证明是审计误报。）
3. **"第二份实现"仍在复制**：25 组同名公式、n-body 三份、kernel 参数块 5 份、
   `DeviceClass` 3 份、`ERR_INTERNAL` 2 份、core/formula 两套 ffi_guard 清槽语义。
4. **"门禁建了但没接电"**：abi-audit/readme-metrics 已接进 `verify`，但 CI workflow 仍未调用；
   `xtask` 测试、22 个 ignore、docs paths 仍未进 PR。
5. **并发语义**：本轮修了 `try_claim` 读-读与 flight 双积分；arena 两窗口仍在。
6. **错误分类**：本轮统一了 GPU 侧"未分类不闭锁"；formula 的 Option/Result/set_error、JNI 的
   -1.0 vs NaN、ingress 的 null→INVALID_ARGUMENT 仍未统一。

---

## 7. 本轮修复记录（8 个子智能体，未提交）

### 7.1 formula：`EARTH_S`（P0）
- `crates/mps-formula/src/celestial_data.rs`：S 表改为与 C 同构的 42 项（n=2..8 每行 n+1 项，m=0 补 0），
  数值原样保留；新增 `const EARTH_SH_COEFF_COUNT` + 编译期 `assert!`；`celestial_data.rs` 陈旧注释改为事实。
- `crates/mps-test/src/formula/celestial_data.rs`：+2 测试（C/S 同形、S(2,1)/S(3,1) 单点值、每行 m=0 为 0）。
- 验证：`cargo check -p mps-formula` ✅、测试文件可编译；运行期由主审统一跑。

### 7.2 core：builder 二次释放（P0）
- 新增存活 builder 指针登记表（`registry.rs`：`register_builder`/`take_builder`，`OnceLock<Mutex<HashSet>>`，poison 容错）。
- `rigid_body.rs`、`collider.rs`、`joints.rs` 的全部 create 登记；build/destroy/insert 先 take，未登记即
  `ERR_INVALID_ARGUMENT`（或空/0），绝不 `Box::from_raw`。
- 补登记：`bounds.rs`（6 个 create 的 helper）、`dop.rs`、`voxel.rs`、`neural.rs`、`minecraft.rs`。
- `mps-test/src/rapier/{rigid_body,collider,joints}.rs`：+13 测试（双 destroy、build 后 destroy、双 build、
  正常路径、generic joint）。
- 未覆盖（报告已列）：mem 句柄入口（`rigid_body_destroy_raw`、`world_insert_*`、`world_copy_*` 等）、
  `soft_body.rs:194` 直接 `Box::from_raw` 的残留。

### 7.3 GPU：错误分类与后端映射（P0/P1）
- `mps-cann/src/acl.rs`：`allocate` 失败/空指针直接 `BUDGET`（死分支变可达）；`check` 兜底改 `BUDGET`。
- `mps-cuda/src/driver.rs`：`status_of` 兜底 `DEVICE_LOST` → `BUDGET_EXCEEDED`（与 CANN 同一策略：
  只有已核实的 loss 才闭锁），doc 写明代价。
- `mps-opencl/src/driver.rs`：新增 Khronos 码值分类表 + `status_of`，`check`/`allocate` 接入；
  -1/-2 → loss，-4/-5/-6 → budget，-30..-68 → invalid，其余 → budget。
- `mps-core/src/rapier/gpu/device.rs`：`backend_of` 补 `API_CANN`/`API_OPENCL`（改为 `pub` 供测试），
  `precision_of` 用常量。
- `mps-gpu-abi/src/lib.rs`：additive `PRECISION_F32/F64`；四后端 `device.rs` 统一引用。
- `mps-test/src/gpu/abi_contract.rs`：CUDA `status_of(802)==BUDGET`、5/6 映射、precision 常量；
  净 +2 测试（10 个用例已实跑通过）。
- 未覆盖：OpenCL 分类表无 mirror 断言（`LNK2005`：一个测试二进制只能链接一个后端 rlib，已在 doc 记录）；
  CUDA Runtime 槽、NVRTC 时机、CANN `Acl` 生命周期未动。

### 7.4 core：调度读-读互斥 + `body_log`（P1）
- `schedule.rs`：`AccessTable` 重写为"写位掩码 + 每子系统读者计数 + 64 分片读者计数 + 写分片掩码"；
  读者互不排斥，写者与读者/写者互斥；claim/release 全 `SeqCst` + Dekker 式复查，冲突对不可能同时持有；
  `read_write_of` 从"永远 claim 不到"变为可 claim；`conflicts()` 逻辑未改（只更新文档）。
- `forces.rs`：`drain_report` 末尾放回 `body_log` 并把条目 `clear()`，跨帧复用容量。
- 测试：`mps-test/src/rapier/schedule.rs` +6、`forces.rs` +1（含容量复用断言）。
- 风险：三个 sink 首次真正并行；建议后续加 TSAN/loom 压力。

### 7.5 core：录制只读 + 交叉验证重力（P1）
- `debug_recording.rs`：删除固定 `[_;256]` 与 `events.clear()`；按队列真实条数分配并只读拷贝；
  唯一的 drain 仍是 `world_clear_events`。头文件/ABI 未变。
- `cross_validate.rs`：新增 `restore_builtin_newtonian_gravity`；`enabled=false` 与 `clear` 都恢复
  `world_set_newton_gravity_law` 存下的内建牛顿法则，不再留下零重力；tag/ABI 未变。
- 测试：`debug_recording` +1（300 条事件、capture 前后 count 不变、导出帧 count 相等）、
  `cross_validate` +3（disabled/clear 后仍有重力、enabled 仍生效）。

### 7.6 cosmos：flight 双积分 + 父链上限 + arena fence（P1）
- `world.rs`：`collect_dynamic_tasks` 追加"有 flight controller 的体"过滤；`flight_step` 文档写明所有权；
  新增 `has_flight_controller` helper（按 arena slot 查表）。
- `frames/graph/query.rs`、`transform.rs`：4 处父链走查加 `MAX_FRAME_DEPTH` 上限，超限 `DepthExceeded`；
  计数在确认 parent 存在之后，跨树/未知帧语义不变。
- `mps-cosmos/src/arena.rs`：`begin_frame` 写 odd 后加 `atomic::fence(SeqCst)`（与 mps-arena 同一漏洞）。
- 测试：`mps-test/src/cosmos/world.rs` +1（flown 体逐位不变、普通体仍受重力）、
  `frames.rs` 扩展深度上限、`arena.rs` 扩展帧测试 + 并发混帧测试。
- 实测（该 agent 跑的筛选测试）：`frame_generation` 3 passed、`walks_at_the_depth_cap_succeed` 1 passed、
  `flight_controller_body_is_not_integrated_by_world_step` 1 passed。
- 未修：`OrbitIntegration::RapierForce` 路径仍会再推进一次位置；trim/`world_store` 未动。

### 7.7 arena：seqlock 内存序 + 发布校验（P1）
- `holes.rs`：odd 标记 `SeqCst` + `fence(SeqCst)`，载荷 `Relaxed`，even 标记 `SeqCst`；
  文档论证为什么 `Release` 不够。`publish_slot` 全覆盖 5 个调用点。
- `lib.rs`：`begin_frame`/`end_frame` 改自愈（`|1` / `&!1`），嵌套 begin 与重复 end 不会锁死；
  odd 后加 fence。
- `publish.rs`：任何 header 读之前校验 `arena_bytes >= header_bytes`，否则 `PUBLISH_BAD_CONFIG`。
- 测试：`arena/holes.rs` +1（奇偶自愈）、`arena/publish.rs` +1（6 种短长度均拒绝且零副作用）。
- 未做：`Arena::new` 最小 stride 强校验（会破坏大量 fixture，单独立项）。

### 7.8 门禁与 web（P1，含一次误报回退）
- `xtask/src/verify.rs`：`ALL_STEPS` 增加 `abi-audit`、`readme-metrics`，补齐 describe/preview/run 分派与测试；
  `verify --list` 现为 12 步。
- `xtask/src/main.rs`：`dump-metrics --check` 只比较不写文件、行级 diff、exit 1；无参数保持旧行为；
  +3 个行内测试。
- `guards/no_inline_cfg_test.rs`：删除失效的 `mps-bindgen-macro` 豁免（该 crate 0 个 `#[cfg(test)]`）。
- `guards/verify_ffi_guard.rs`：`scan_extern_c` 先去注释（`code_only`）再判屏障；未暴露新违规。
- 删除 `mps-test/src/cosmos/flight/_debug.rs`（永不编译、只打印的测试）。
- `README.md`/`README-en.md`：fixture 数改为 9（10 个目录中 9 个是 `MPSNative`+`MPSTest` 形状）。
- **web 花括号误报**：改单花括号后 `cargo check -p mps-web` 报 7 个 format/未定义符号错误，
  已 `git restore` 六个页面；当前页面零 diff。

### 7.9 统一收口（主审）
- `cargo fmt --check`：formula/arena/core/cosmos/cann/cuda/opencl/wgpu/gpu-abi/xtask/web/mps-test 全部通过。
- `cargo run -p xtask -- dump-metrics` → `TEST_COUNT = 2603`（`metrics.rs` 是生成物，由命令重写）。
- `cargo run -p xtask -- readme-metrics` → 两份 README 的规模表/intro bullet 重写。
- `cargo check -p mps-test --tests`（默认全 feature）→ exit 0；仅 `rapier/events.rs` 两条**既存**警告
  （未改该文件；`ERR_UNSUPPORTED` unused、`ground_collider_handle` unused，feature 组合相关）。

### 7.10 全量测试结果（主审）

- 第一次全量 `cargo test -p mps-test --lib`：**2575 passed / 5 failed / 22 ignored**（261 s）。
  失败全部来自本轮新代码或新报告文件：
  1–3. `rapier::schedule::{two_body_readers…, a_body_writer_waits…, readers_of_different_subsystems…}`：
  `claim_writes` 在纯读者（`body_write == 0`）时仍检查 `body_read_all`，第二个读者被第一个读者挡住。
  修法：`claim_writes` 的 body 写检查改为只在 `claim.body_write != 0` 时执行。
  4. `rapier::debug_recording::recording_capture_is_read_only…`：地面板半长 500 m，而 300 个方块排到 x=598 m，
  只有 251 个落在板上（251 < 256，断言失败）。修法：地面板半长改 1000 m，事件数 300。
  5. `guards::docs_index_consistency::every_doc_page_is_reachable…`：本报告文件未被 `devlog/main.md` 索引。
  修法：在 `devlog/main.md` 增加 `# Reports` 段并链接本文件。
- 修复后重跑相关模块：`rapier::schedule` 13/13、`rapier::debug_recording` 12/12、
  `guards::docs_index_consistency` 5/5。
- 最终全量：**2580 passed / 0 failed / 22 ignored**（260.34 s，exit 0）。
  `metrics.rs` 的 `TEST_COUNT = 2603` 与 2580+22 的差 1 是一个只在非默认 feature 下编译的测试；
  `dump-metrics --check` 通过。
- 其它收口检查：`cargo fmt --check -p mps-core -p mps-test` 通过；
  `cargo run -p xtask -- abi-audit` 通过（3 headers / 1284 declarations / 0 failure；
  另有 2 个 `Java_*` 动态导出与 3 个宏生成名按既有规则未静态解析）。

### 7.11 第二轮修复（另 8 个子智能体）

范围都取自 §8 中不依赖 `.ftl`/`.yml` 或新 ABI 的项：

1. **cosmos 档案 v8**（`world_store.rs` / `world.rs` / 测试）：追加每体 `PerturbationConfig`、
   `SpaceWeather`、`AtmosphereModel` 三类环境配置；v1..v7 仍可读，缺节时默认 + `environment_config_lost`；
   `flight`/`radio` 明确不落盘并在文档写全。新增 3 个 round-trip/兼容测试（含 v7 截断重建）。
2. **trim 惯量**（`flight/trim.rs` / `controller.rs` / `mod.rs` / 测试）：删除写死的 `0.5`，
   新增 `airframe_principal_inertia`（薄圆盘：`I_xx=I_yy=mR²/4`、`I_zz=mR²/2`）与显式收惯量的
   `trim_residual`；`residual_ang` 量纲改为 rad/s²。新增 4 测试（公式域、4× 惯量→1/4 残差、
   ABI 发布值、双容差）。真实惯量仍无 ABI 入口（§8）。
3. **arena stride 硬校验**（`mps-arena` / `mps-test/arena`）：`Arena::new`/`segment_plan*` 拒绝
   "stride 装不下记录"的 spec（body 144 / cold 64 / collider 96 / joint 128 / event 64 / cmd 64），
   并新增 `EVENT_SLOT_BYTES` 常量；既有 fixture 全部使用真实宽度，无需改。新增 3 个负例。
4. **mem 句柄登记**（`registry.rs` / `rigid_body.rs` / `collider.rs` / `soft_body.rs`）：
   在 builder 组之外加 mem 组，4 个生产者登记、7 个消费者 take；`soft_body.rs` 两处裸 `Box::from_raw`
   收编。双删/双插实测 `ERR_INVALID_ARGUMENT`。
5. **GPU 生命周期**（`mps-cuda` / `mps-cann` / `mps-opencl`）：CUDA probe 发布 `Arc<Runtime>` 并预热三套 kernel
   （NVRTC 移出首次 step）；CANN `Acl` 改进程单例，`aclFinalize` 不再每 handle 执行；OpenCL probe 构建三套 program。
6. **GPU 内核边界**（4 份 gather + 4 份 rigid）：gather 按 `offsets[i+1]` 钳位，rigid 退化输入 copy-through；
   顺带修正 wgpu rigid 读回的 stride 单位错误（body>1 会读错行）。新增
   `crates/mps-test/tests/opencl_contract.rs`（6 个测试，独立链接 `mps-opencl` 的 rlib，钉住分类表）。
7. **测试断言补齐**（`mps-test/rapier`）：`rigid_body`、`controller`、`collider`、`joints` 的
   "只调用不断言"用例改为错误槽 + 读回/行为断言；新增 mem 双释放、同句柄双插入、joint 轴/锚点/马达读回等。
   期间发现并修复 **`controller.rs` 全部入口成功路径不清错误槽** 的真实缺陷（+31 行）。
8. **POA 清理**：13 条决策/记录移入 `# Decisions recorded (not todos)`，勾掉 `a807`/`d006`/`e007f`/`e007j`
   （`c907` 保持未勾，需实跑 workspace 链接）。

**第二轮验证（主审）**
- 全量 `cargo test -p mps-test --lib`：**2601 passed / 0 failed / 22 ignored**（264 s）。
  首轮出现 2 个失败并已修：trim 新测试自相矛盾（先断言 4× 惯量→1/4，又要求 >10×，改为 >2×）、
  metrics 未重生成（源计数 2624）。重跑相关模块后全量绿。
- `cargo test -p mps-test --no-default-features --features gpu-opencl --test opencl_contract`：**6 passed**。
- `cargo check -p mps-test --all-features --tests`：exit 0（仅 `events.rs` 两条既存 warning）。
- `cargo fmt --check`：arena/core/cosmos/cann/cuda/opencl/wgpu/gpu-abi/test/xtask/web/formula 全绿。
- `cargo run -p xtask -- dump-metrics --check`、`readme-metrics`、`abi-audit`：全绿；
  `metrics.rs::TEST_COUNT = 2624`（2601 + 22 + 1 个非默认 feature 测试），两份 README 规模表同步。
- 生成的头文件由 build.rs 重新写出：`cosmos.h` 的 `WORLD_ARCHIVE_VERSION` 已是 8，
  `rigid_body.h` 与源码同步（两文件修改时间晚于所有源文件）。

### 7.12 第三轮修复（另 8 个子智能体，用户批准 `.ftl`/`.yml` 例外）

1. **web 内容与 i18n**（`en.ftl`/`zh-CN.ftl`/`pages/jni.rs`）：回放 blob 表按 slot 重排（原来整体串行）、
   英文 lane 区间改成 13-lane 的 7..10/10..13、JNI 页库名 `mps_rigid_body`→`mps`（中英）、
   逐族计数改为传 `metrics::FFI_*`（190/71/91/58）、"Two declarative macros"→三宏、
   首页 Reference 卡片删掉站内不存在的性能/优化承诺、"全部 repr(C) 类型"改为"常用"、
   9 处中文漏译补全。`web::` 测试 19/19，`xtask web-audit` 全绿（i18n 977/977、锚点/占位符/未用 key 均通过）。
2. **CI 接线**（`.github/workflows/ci-core.yml`、`pages.yml`）：ci-core 的 push/pr `paths` 增加
   `README.md`/`README-en.md`/`AGENTS.md`/`devlog/**`；linux job 末尾加
   `cargo run --locked -p xtask -- verify --skip fmt,clippy,features,test,build-release,headers,headers-cc,javagen,web-audit`
   （实际跑 `metrics`/`abi-audit`/`readme-metrics`）；pages.yml 的"SSR router"陈旧注释改成单页导出的事实。
3. **cosmos：RapierForce 所有权 + 档案 v9**（`world.rs`/`world_store.rs`/两个镜像）：
   `step_via_rapier_force` 在 `pipeline.step` 前后快照/恢复 flown 体的 pose/速度/睡眠位并清掉累加力，
   controller 独占该体；档案追加 v9 尾节存 flight controller 配置（`FlightConfig` 全字段）与
   radio 子世界（enabled/wave_speed/节点/反射器），加载时重建 controller（运行时状态归零）并重新注册 radio；
   v1..v8 仍可读，缺节报 `flight_controllers_lost`/`radio_config_lost`。新增 3 个测试；
   `cosmos::world` 76/76、cosmos 全量 1221/0/8。
4. **句柄族 + controller 读回**（`registry.rs`/`controller.rs`/`anvilkit.rs`/`crbtree.rs`/`rtree.rs`/JNI/Java）：
   第三套 `HandleFamily` 登记表覆盖 4 族（未登记 → `ERR_INVALID_ARGUMENT`），并修掉 anvilkit 第二次 destroy
   读已释放 gate 的 UAF；新增 8 个 additive controller getter（含 `get_flags` 位图；rapier 没有 snap angle，
   第二槽按保留位 0.0 并在 doc 说明）+ 8 个 JNI。`rapier::controller` 33/33、anvilkit 4/4、crbtree 8/8、rtree 9/9。
5. **body/joint 读回**（`rigid_body.rs`/`joints.rs`/JNI/Java）：新增 `rigid_body_ccd_enabled`、
   `rigid_body_torque_out`、`world_joint_limits_out`（13 个 f64：掩码 + 每轴 min/max）、
   `world_joint_motor_out`（37 个 f64：掩码 + 每轴 6 项）与 4 个 JNI 方法；doc 逐条写明 fork 的真实落点
   （revolute 恒 AngX、prismatic/rope LinX、wheel LinY、fixed 无位等）。`rapier::rigid_body` 137/137、
   `rapier::joints` 62/62。
6. **mirror 渲染插值**（`mirror.rs` + 测试）：新增独立的 prev-tick 缓冲（+64 B/body，当前槽布局不变）、
   `stamp` 保证只与"上一次 publish"配对；新增 `world_mirror_pose_blend(world, body, alpha, out, capacity)`
   （7 个 f64，位置 lerp + 最短弧 slerp，alpha 0/1 按位精确，无 prev 时返回当前）。`rapier::mirror` 10/10；
   `WorldHandle` 因多一个缓冲指针从 144 长到 152，测试钉住值同步更新。
7. **JNI 诊断绑定**（`mps-jni` + Java）：新增 `worldMirrorStats`/`worldIngressStats`/`worldIngressPending`/
   `worldArenaRejectedCommands`/`cosmosAbiVersion`（5 个方法），Java fixture 用 `cosmos-arena-read` 断言
   `cosmosAbiVersion == 6`；`jni::` 65/65（含签名一致性与 null 参数）。
8. **c907 + 文档清理**：在 `35d3810` 的隔离快照上实跑
   `cargo test --workspace --exclude mps-web --lib --no-run` → exit 0（17 个测试可执行文件、无 LNK2005），
   勾掉 `c907`；`layout.rs` 三处 128→144；`EVENT_SLOT_STRIDE` 保留字面量并加"等于 mps-arena 常量"的编译期断言
   （实测改成跨 crate 引用会让 cbindgen 静默丢弃已发布宏）；8 个文件的失效 `docs/` 引用改成描述性文字。

**第三轮验证（主审）**
- 全量 `cargo test -p mps-test --lib`：首轮 2629/1，唯一失败是 `WorldHandle` 尺寸钉住 144→152（prev 缓冲指针），
  更新断言后重跑 **2630 passed / 0 failed / 22 ignored**（196 s）。
- `cargo test --features gpu-opencl --test opencl_contract`：6/6。
- `cargo check -p mps-test --all-features --tests`：exit 0；`cargo fmt --check` 13 crate 全绿。
- `dump-metrics --check`、`readme-metrics`、`abi-audit`（1297 declarations、0 failure）、
  `xtask web-audit`：全绿；`TEST_COUNT 2653`、`JNI_METHOD_COUNT 922`、`CORE_FFI_COUNT 1140`。
- 改动的三个 Java fixture（`baker-cache`/`collision-mode`/`cosmos-arena-read`）用 JDK 21
  `--enable-preview --release 21` 编译通过；本机默认 JDK 17 不支持 `java.lang.foreign`，运行留给 CI。

### 7.13 第四轮修复（另 8 个子智能体）

1. **trim 真实主惯量**（cosmos + JNI + Java）：新增 additive
   `cosmos_flight_set_principal_inertia`/`_clear_`/`_out`，覆盖值存 `FlightController`，
   `trim` 优先使用；`COSMOS_ABI_VERSION` 6→7（cosmos.h 同步重生成）。3 个 JNI 方法；
   `cosmos-floating-origin` fixture 只验证错误路径（没有 controller-create 绑定）。
   4 个新测试（覆盖/清除/4× 残差/非法输入），主审全量通过。
2. **JNI mirror/ingress 控制**：补 `worldMirrorEnable`/`Disable`/`worldIngressEnable`/`Disable`、
   `worldMirrorTick`/`worldBodyPoseMirror`/`worldMirrorPoseBlend` 共 7 个 JNI；`jni_pipeline_surface`
   +3 测试（含 alpha=0/1 与两 tick 逐位相等、ingress 满环/排空/直通）。
3. **JNI 事件推送（s109）**：手写 3 个 `Object` 参数的 JNI 导出
   （`worldSetCollisionListener`/`worldSetContactForceListener`/`worldClearEventListeners`），
   daemon attach、方法 ID 一次解析、每次 upcall 后 describe+clear 异常、注销失败不释放 box、
   destroy 两段式 teardown、注册即切 `Both` 派发。Java 接口 `MpsEventListener` 加入 `recording-events` fixture。
   仓库外 JDK 21 harness 用真实 `mps.dll` 跑通 **53 项检查**（投递、替换、抛异常隔离、
   null 注销、clear 后 GlobalRef 回收、clear 后重注册、跨 world 隔离、destroy 后拒绝）。
4. **core 热路径**：`dropped_fixed_steps` 改为真丢弃（`accumulator = (banked - available*fixed).max(0)`，
   抖动后不再重复计数、无积压）；s218 不再给静态/kinematic 体逐 collider 算 AABB，动态体在
   p/v/spin 未变时走快路径，journal 变更强制重算 radius；soft body 拓扑改为进程级
   `topology_revision`（删掉每步全量哈希）；`live_*` 在删体时收缩；`live_collider` 要求 parent body 存活。
   新增/改写 5 测试，主审全量通过。
5. **core 鲁棒性**：冰雹冲击加 `MPS_MAX_HAIL_IMPACTS = 1_000_000`（超限 `ERR_CAPACITY`，
   `saturating_add`）；anvilkit 软体改为读取实体 collider 的 AABB 半长（无 collider 回退 1 m 立方体，
   `pin` 残留清理并文档化）；`world_set_global_tables` 现在同时写进程级表，`terrain_collider_builder_create`
   能找到 C 端设的表；`tyndall_source_abi_version` doc 修正。
6. **cosmos 剩余缺陷**：`n_body_acceleration` 与引擎硬截断对齐（保留独立纯函数，doc 标明不是引擎一步）；
   `DomainIndex` 负数边界恢复 `-2^255`；`add_sector` 拒绝非 galaxy 父帧；`frame_group_bit` 超 31 帧
   fail-closed（不再别名，结构性上限文档化）；`offset_to_root_point` 走 NCA + 可分辨性闸门（新增
   `NonFiniteOrigin`）。新增 7 测试。
7. **formula 数值正确性**：`integrator_leapfrog_step` 的 `accel_next_out` 从占位零改为 `a0` 并文档化
   （无回调，做不了真 velocity-Verlet）；相变支持降温/凝固、能量守恒、尺度化容差；四面体体积/主元/
   n-body 软化/相对论质量改为相对判据或精确零；双摆默认 g 改 `G0`；`heliophysics` doc 改成实际函数清单；
   `material_mechanics` 用 `clamp_unit`。+12 测试（formula 全量 668/0）。
8. **GPU parity 与可用性**：补 soft/rigid 的 device parity（无设备时逐位一致 + 原因可解释，有设备时
   rigid 2e-3）；`loader::device_ready`/`device_backend_name`（`available` 语义不变）；
   `DEVICE_CLASS_*` 常量与后端映射修正（CANN NPU→Discrete、OpenCL CPU→Software）；
   kernel 参数块与 stride 的跨文件文本校验（wgpu/CUDA/OpenCL/CANN）。abi_contract 14/14、parity 10/10。

**第四轮验证（主审）**
- 全量 `cargo test -p mps-test --lib`：**2675 passed / 0 failed / 22 ignored**（212 s）。
- `opencl_contract` 6/6；`cargo check --all-features --tests` exit 0；13 crate `fmt --check` 绿。
- `dump-metrics --check`、`readme-metrics`、`abi-audit`（1300 declarations）、`web-audit` 全绿；
  `TEST_COUNT 2698`、`JNI_METHOD_COUNT 932`、`CORE_FFI_COUNT 1140`、`cosmos_ffi 155`。
- 四个改动 fixture（`baker-cache`/`collision-mode`/`cosmos-floating-origin`/`cosmos-arena-read`/
  `recording-events`）JDK 21 preview 编译通过；事件 harness 53 项检查通过。
- 顺手清理：`jni_null_args` 的空 doc comment、fn→int 直接 cast 警告、`rapier/events.rs` 两条既存警告。

### 7.14 第五轮修复（8 个子智能体，其中 4 个在收尾时失败，主审接管其改动）

1. **JNI flight controller 生命周期**：新增 `cosmosFlightControllerCreate`（按 `CosmosFlightConfig`
   字段顺序传 25 个参数）、`Destroy`、`Exists`；Java 现在能创建/替换/销毁 controller，并用
   `cosmosFlightSetPrincipalInertia`/`_out` 覆盖并读回主惯量。fixture 在 JDK 21 下用真实
   `mps.dll` 跑通（不只是编译）。C 侧重复 create 是**替换**而非拒绝，fixture 按实际语义断言。
   顺手修上一轮 fixture 的错断言（`principalInertiaOut(...,0)` 应为 0）。
2. **`Object` 参数进入生成器**：`jni!` 的 `@ty` 表新增 `Object => JObject<'_>`，
   `gen_java_natives` 把 `JObject<..>` 映射为 Java `Object`；三个事件监听入口从手写
   `extern "system"` 改为 `jni_e_c` 宏，生成器/签名守卫/Java fixture 都能看到它们，
   `recording-events` 的 `MPSNative.java` 因此可以声明 `Object listener`。
   重新构建 `mps.dll` 后，事件 harness 的 53 项检查仍全部通过（投递/替换/异常隔离/回收）。
3. **arena 描述符与发布 epoch**：`SharedPhysicsArena` 增加 per-allocation 的
   `publish_epoch`（每次 publish 递增，Release/Acquire 配对）；新增 additive C 入口
   `world_shared_arena_descriptor(world, out, capacity)`，一次返回 `[address, size, epoch]`，
   消除"取地址后再取大小"的 TOCTOU。JNI `worldArenaDescriptor` 与 `collision-mode` fixture
   覆盖三值、短缓冲、负 capacity、epoch 单调；文档写明 Java `ByteBuffer` 在 resize 后必须重取。
4. **JNI 参数健壮性**：长度/容量/计数语义的 `jint -> u32` 统一走 checked helper（负值与 0 的
   语义分开），0 号 collider/body 句柄不再静默成功，belt/ring 缓冲按容量截断。`jni_arg_bounds`
   新增 13 条测试（负计数、超大 seed、0 句柄、负 capacity、短缓冲不越界）。
5. **core 未支持入口与错误码**：`soft_body_step_mass_spring`/`_implicit` 文档改为"ABI 兼容保留、
   单步求解器不提供，返回 `ERR_UNSUPPORTED` 指向 `world_step`"；`interaction.rs` 文档改为实际
   执行路径（force registry + legacy facade、不重复施力、质量取自 collider）；`servo_body` 文档
   明确"步后读取、下一步生效"；`world_ingress_enable/disable` 不再覆盖 world 访问器给出的
   精确错误码（null → `ERR_NULL_POINTER`）。
6. **cosmos Satellite（第 8 级）**：`FrameGraph::add_satellite(parent, name, origin)` 要求父帧
   声明 `Planet`，拒绝时不分配帧；validator 新增 `SatelliteOutsidePlanet`；`world_store`
   round-trip 测试证明 satellite 帧可保存/恢复。没有新增 C/JNI 入口（C 侧仍不能直接建）。
7. **web s114**：`debug-replay` 页面加入浏览器内 base64 解码器（`atob` + `DataView`，无外部库），
   校验 magic/版本/长度并渲染帧、body、13 lane；27 个 i18n key 中英对称；顺带修了
   `sample_blob()` 每体多推一个 f64 导致内置样例轨迹一直为空的问题。
8. **soft GPU adapter policy：受阻**。fork 的 `SoftPipelineConfig` 没有 adapter 字段，唯一注入点
   在 `rapier` submodule 内；改动无法进入主仓库提交，已完整回退并在 §8 保留该限制。

**第五轮验证（主审）**
- 全量 `cargo test -p mps-test --lib`：**2694 passed / 0 failed / 22 ignored**（231 s）。
- `opencl_contract` 6/6；`cargo fmt --check` 全绿；`dump-metrics`/`readme-metrics` 已重生成。
- `TEST_COUNT 2717`、`JNI_METHOD_COUNT 939`、`CORE_FFI_COUNT 1141`、`cosmos_ffi 155`。
- `guards::`、`abi-audit`（1301 declarations）、`web-audit`（1004 keys）在收口时复跑；
  5 个 Java fixture JDK 21 编译通过；事件 harness 53 项检查通过。
- 失败 agent 的改动由主审逐项复核/补跑（签名、arg bounds、arena、core、cosmos 定向测试
  28 + 13 + 88 + 42 条全部通过）。

### 7.15 第六轮修复（3 个子智能体）

1. **soft GPU adapter policy（完成，含 submodule 提交）**：`rapier` fork 的
   `SoftPipelineConfig` 增加 `gpu_allow_software_adapters` / `gpu_reject_virtual_adapters` /
   `gpu_allow_f32_on_f64` 与私有 `device_config()`，`project_on_gpu` 使用它；`set_config`
   在 policy 变化且旧锁存是 `PrecisionMismatch` 时清锁存（否则先 AUTO 再开 f32 永远回不到
   GPU）。submodule commit `a01743b4`，父仓库 gitlink 从 `f16596b4` 更新为 `a01743b4`。
   mps-core 新增 additive `soft_pipeline_set_gpu_adapter_policy`；parity 用例先设
   `(FALSE, TRUE, TRUE)`，无设备分支断言 `cpu_reason != PRECISION_MISMATCH`。fork 内
   soft_pipeline 12/12、主仓 parity 4/4。本机没有 GPU 库，`on_gpu=TRUE` 分支未执行，
   这是接线/锁存语义验证，不是实机 parity。
2. **satellite 的 C/JNI 入口**：新增 `cosmos_frame_add_satellite`（父帧必须 Planet，
   拒绝时 0 + 错误槽，成功写 frame id），`COSMOS_ABI_VERSION` 7→8（additive 历史行），
   `cosmos.h` 重生成；JNI `cosmosFrameAddSatellite` 与 `cosmos-floating-origin` fixture；
   C 级 2 条、JNI 级 1 条测试。`cosmos-arena-read` fixture 的 ABI 断言同步到 8。
3. **Java SDK quickstart**：新增 `crates/mps-test/java/quickstart/`（14 条 canonical native
   声明 + `Quickstart.java`），README 中英各加可直接复制的 `javac`/`java` 命令与预期输出。
   本机 JDK 21 与 JDK 17 均编译并实跑通过（cube 从 2.0000 m 落到 0.4998 m，销毁后二次
   destroy 被拒）。未新增 `pom.xml`/`build.gradle`（不在允许格式内）。
4. **quickstart 暴露的两个文档/行为问题已修**：
   - `world_insert_collider` 的文档补充"无父体 collider 是静态几何，不会随 body 移动；
     挂到 body 用 `world_insert_collider_with_parent`"；
   - JNI `worldDestroy` 对已销毁句柄不再先解析成 null 再让 C 的 null 分支覆盖错误码，
     现在返回 `ERR_INVALID_ARGUMENT` 与 C/Rust 测试一致（此前 Java 侧看到 1，头文件写 2）；
     `world_destroy` 的 C 文档同步写明 null → `ERR_NULL_POINTER`、stale → `ERR_INVALID_ARGUMENT`。

**第六轮验证（主审）**
- 全量 `cargo test -p mps-test --lib`：**2698 passed / 0 failed / 22 ignored**（196 s）。
- `opencl_contract` 6/6；`guards::` 44/44；`dump-metrics --check`、`readme-metrics`、
  `abi-audit`、`web-audit` 全绿；`cargo fmt --check` 全绿。
- `TEST_COUNT 2721`、`JNI_METHOD_COUNT 940`、`CORE_FFI_COUNT 1142`、`cosmos_ffi 156`。
- 重建 `mps.dll` 后事件 harness 53 项检查通过；5 个 Java fixture + quickstart 编译通过，
  quickstart 实跑通过。

---

## 8. 未完成 / 需要人类决策

1. **仍然受格式白名单限制的编辑**：`.ftl`/`.yml` 已在第三轮经用户口头批准修改；
   `AGENTS.md` 本身仍不可改（六轮都没有需要改它的项）。
2. **仍需要设计/ABI 决策**：
   - frame group 只有 31 位（rapier `Group` 是 u32，bit0 留给默认 membership），>31 个承载体帧
     fail-closed、失去接触；真修需要 per-collider 旁表或 fork 的 contact-pair filter hook；
   - `add_sector` 对"无 level 父帧"仍放行（兼容旧 fixture/档案），validator 仍会报；
   - Java 已有可直接复制运行的单文件 quickstart，但没有 Maven/Gradle 工程
     （`pom.xml`/`build.gradle` 不在格式白名单内，需要人类批准新增格式）；
   - 实机 GPU parity 仍未验证（本机没有 GPU 库；soft 的 policy 接线已完成，但
     `on_gpu=TRUE` 分支只能在有设备的机器上跑）。
3. **需要硬件**：CANN/CUDA/OpenCL 真实返回码与 OOM 回退、GPU parity 的实机分支、
   `probe` 预热三套 kernel 的真实耗时、ARM64 内存序实测。
4. **POA**：13 条决策已移出、`a807`/`d006`/`e007f`/`e007j`/`c907` 已勾；
   剩余条目按主题见 §3。
5. **提交**：第六轮未 commit；提交需要 `devlog/logs/` 记录 + `devlog/main.md` 的 `log:` 行，
   并由人工确认（前五轮已经在 `35d3810`、`aa1821a`、`7dd3190` 与 `4070a2b` 合入）。

---

## 9. 限制

- 审计与修复均为静态 + 本地构建验证，未在 ARM64/GPU/NPU 硬件上运行。
- 六轮共 43 个修复子智能体的运行期测试覆盖不均：部分只做编译级验证；
  第五轮有 4 个 agent 在收尾时失败，主审接管其改动、逐项复核并补跑定向测试；
  全量数字仍来自主审实跑（§7.10–§7.15）。
- 后五轮期间多个 agent 共用一个仓库外的构建目录，cargo 锁排队使部分 agent 未能实跑测试；
  主审用全量 `cargo test -p mps-test --lib`、OpenCL 集成测试、六个 Java 目录的 JDK 21 编译
  与事件 harness 的真实 JVM 运行补上了证据。
- `devlog/POA.md` 行号按 2026-12-12 快照，第三轮清理后部分行号已移动。
