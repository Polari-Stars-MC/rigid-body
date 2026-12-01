# ADR

记录已经在代码里生效、而且反过来改会破坏兼容或分层的决定。不记录想法。

编号连着写，不复用、不重排。正文用中文，四段就够：背景、决定、后果、相关代码。

| 编号 | 标题 | 状态 |
| --- | --- | --- |
| [0001](0001-f64-rapier.md) | 模拟用 f64 Rapier，不提供 f32 世界 | 接受 |
| [0002](0002-two-worlds.md) | 通用世界与太空世界分开，公式无世界 | 接受 |
| [0003](0003-c-abi-error-codes.md) | C ABI 错误码双侧字面声明，panic 不跨边界 | 接受 |
| [0004](0004-opaque-handles.md) | 句柄是不透明指针或 packed u64 | 接受 |
| [0005](0005-tests-live-in-mps-test.md) | 集成测试集中在 mps-test 并镜像源码 | 接受 |
| [0006](0006-generated-artifacts.md) | 头文件与 metrics 只由工具生成 | 接受 |
| [0007](0007-vendored-rapier-workspace.md) | vendored rapier 保持独立 workspace | 接受 |
| [0008](0008-rapier-fork-sync-policy.md) | rapier fork 固定 python-v tag 基线，同步走独立变基分支 | 接受 |
| [0009](0009-per-body-simulation-domains.md) | 体级模拟域：边界外用 `set_enabled` 冻结，region 语义是 sleep | 接受 |
| [0010](0010-rolling-resistance-and-contact-mechanics.md) | 滚动阻力进 fork 求解器；Hertz/Mindlin 与凸分解进公式层 | 接受 |
| [0011](0011-multibody-joint-damping-and-brake.md) | multibody 关节的逐 DoF 阻尼与 brake()：让电机真的能停 | 接受 |
| [0012](0012-motor-families-in-formula-layer.md) | 电机家族进公式层：从「一个伺服」到「一族机器」 | 接受 |
| [0013](0013-multibody-joint-force-cap.md) | multibody 关节的力矩上限：让九种电机模型在两条路径上通用 | 接受 |
| [0014](0014-fork-force-containers.md) | fork 的力容器模型：持久力不必每帧重加（事后补记） | 接受 |
| [0015](0015-explicit-collision-pair-disable.md) | fork 的显式禁用碰撞对（事后补记） | 接受 |
| [0016](0016-generic-abi-property-channel.md) | C ABI 通用属性通道（soft_body 首批切片） | 接受 |
| [0017](0017-vec3-with-flag-channel.md) | 向量 + 可选开关通道（14 个 `Vec3+Bool` 入口） | 接受 |
| [0018](0018-tyndall-effect-data-layer.md) | 丁达尔效应的数据层（体积散射，渲染交给 MC） | 接受 |
| [0019](0019-particle-driven-volumetric-scattering.md) | SPH/颗粒粒子云驱动的体积散射（光柱随烟雾流动） | 接受 |
| [0020](0020-spectral-tyndall.md) | 丁达尔效应的光谱版本（RGB 分通道，厚介质偏红） | 接受 |
| [0021](0021-particle-driven-spectral.md) | 粒子驱动的光谱散射（流动烟雾里的彩色光柱） | 接受 |
| [0022](0022-multiple-scattering.md) | 多次散射近似（阶数递推 + 等比级数） | 接受 |
| [0023](0023-uniform-grid-acceleration.md) | 均匀网格空间加速（O(steps·N) → O(N + steps·k)） | 接受 |
| [0024](0024-full-tyndall-composition.md) | 丁达尔效应的完整合成（粒子+分通道+多次散射+加速） | 接受 |
| [0025](0025-riccati-bessel-mie.md) | Riccati–Bessel 与米氏精确解（含未查清的 1.52 倍差异） | 接受 |
| [0026](0026-exact-mie-integration.md) | 米氏精确解接入（分区策略：x<0.3 用渐近式，否则精确解） | 接受 |
| [0027](0027-complex-refractive-index.md) | 复折射率与吸收（Q_ext/Q_sca/Q_abs 三元组） | 接受 |
| [0028](0028-mie-normalisation-fix.md) | 米氏系数归一化修复（`m²` 应为 `m`，1.52 倍偏差结案） | 接受 |
| [0029](0029-logarithmic-derivative.md) | 对数导数递推替代复数幂级数（`x` 上界 50 → 200+） | 接受 |
| [0030](0030-spectral-from-mie.md) | 由精确米氏算光谱参数（去掉最后一个幂律拟合） | 接受 |
| [0031](0031-mie-order-and-batch.md) | 放开尺寸参数上限与批量米氏求解（`x` 上界 190 → 1900） | 接受 |
| [0032](0032-cie-weighted-integration.md) | CIE 加权积分替代三离散波长（连续光谱 → RGB） | 接受 |
| [0033](0033-per-step-exact-integration.md) | 每步解析积分替代中点法（修厚介质下溢归零） | 接受 |
| [0034](0034-ffi-finiteness-sweep.md) | 零引用 C ABI 的有限性扫描（86 个入口，找出 2 个真 bug） | 接受 |
| [0035](0035-conservation-laws.md) | 守恒律断言（动量/角动量/机械能 + SPH 密度解析对照） | 接受 |
| [0036](0036-analytic-reference.md) | 解析解对照（热力学/相对论/等离子体，27 项恒等式优先） | 接受 |
| [0037](0037-historical-defect-regressions.md) | 历史缺陷的回归防线（光子动量 5 项 + SPH 力账 3 项，轮胎诚实记为未覆盖） | 接受 |
| [0038](0038-tire-force-invariants.md) | 轮胎力的量纲与物理不变量（μ 线性 1e-9 + 库仑上限 + 饱和；历史缺陷 #2 补齐） | 接受 |
| [0039](0039-particle-cie-rgb.md) | 粒子云 + CIE 积分（补上链条最后一个能力缺口） | 接受 |
| [0040](0040-cosmos-abi-contract.md) | mps-cosmos ABI 契约（含三个对轨道体无效的 setter，纠正上一轮的统计错误） | 接受 |
| [0041](0041-host-integration-guide.md) | 宿主集成指南（1045 个 ABI 的入口地图）+ 三处事实修正 | 接受 |
| [0042](0042-hyperreal-availability-boundary.md) | hyperreal 的适用边界：参考解层可用，模拟热路径不可用（`Real` 非 `Sync` + ABI 是 `double` + 精确表示会增长） | 接受 |
| [0043](0043-exact-arithmetic-alternatives.md) | 精确算术替代品选型：分数存储可用（`Rational`/`BigRational` 均 `Send+Sync`），延迟运算与符号化开方无现成许可干净的 crate，自建不会更快 | 接受 |
| [0044](0044-precision-composition-strategy.md) | 精度组合策略：判定路径可组合（`i128` 0.95× / `robust` 1.57×），累积路径不可组合（双表示同步成本 693×） | 接受 |
| [0045](0045-lazy-shared-exact-values.md) | 惰性精确值：算一次、发布成不可变、之后只读共享（`OnceLock<Real>`/`RwLock<Real>` 编译不过，`Mutex<Real>` 8 线程慢 35 倍） | 接受 |
| [0046](0046-lossless-precision-stages.md) | 无损精度按阶段分：累加用 Kahan（已有）、存储用浮动原点（`mps-core` 缺）、乘加用 DD（暂不需要）、判定用精确谓词；DD 救不了存储期丢失 | 接受 |
| [0047](0047-rapier-f128-feasibility.md) | rapier 兼容 f128：门槛未过（`f128` unstable + 5 个上游 crate 要 fork + ABI 是 `double`），且软浮点 36–68× 慢于 DD 的 5.7–14.8×，排为条件触发备选 | 接受 |
| [0048](0048-relative-quantities-in-force-laws.md) | 相对量才是物理量（P0）：`Position`/`Offset` 分型，力律只接收位移，静态守门扫描 `gravity.rs`；零 ABI、零数值变化 | 接受 |
| [0049](0049-reference-frame-graph.md) | 参考系图（P1）：`FrameGraph` 树 + 最近公共祖先换算（误差 2 m vs 绕根 2.2e10 m），深度 ≤ 3，祖先关系才允许直接相互作用；纯数学，不进 `CosmosWorld`/ABI | 接受 |
| [0050](0050-frame-scoped-bodies.md) | 帧作用域（P2）：帧内坐标是权威值、`translation` 只是根帧缓存视图；力律**降源不抬探针**（抬探针在 1e26 处把 7e6 抹成 0）；旋转帧/`RapierForce`/`*Kahan` 显式拒绝；跨帧不做接触；9 个新 C ABI + 1 个 JNI fixture | 接受 |
| [0051](0051-rotating-frame-dynamics.md) | 转动帧动力学：科氏 `−2ω×v` + 离心 `−ω×(ω×r)` 用帧内量算、在力律之后叠加；静止帧整段短路保逐位一致；嵌套转动显式拒绝（共轴近似会静默错）；帧姿态随 `step` 前进 | 接受 |
| [0052](0052-recording-v3-frame-scope.md) | 录制 v3：`MPSDR03` 帧尾加 frame-scope 段 + 带帧体绑定段，录**权威状态**而非缓存视图；scope 段存**父相对量**（根相对量重算不逐位可逆）；`mps-core` 只提供通用容器不依赖 cosmos；不用帧作用域的世界格式一位不变 | 接受 |
| [0053](0053-frame-replay-driver.md) | 回放器：把 v3 段读回并重建帧图 + 帧内权威坐标，恢复语义是「**设状态**」不是「建帧」（漏设会让转动帧停在旧姿态静默分叉）；600 步 checkpoint/resume 逐位一致 + 转动帧同样逐位一致 | 接受 |
| [0054](0054-cosmos-frame-hierarchy.md) | cosmos 标准层级：宇宙→星系→星域→多星标定点→恒星→行星→卫星，层级严格单调（反序建图即拒）、深度预算 3→6、多恒星用质量加权质心做标定点、**力评估改走 NCA**（绕根在 5 级链上把 `7e6` 间距整个塌成 0）、天体源与 n-body 源都自带帧、彗星捕获 = 跨帧重挂（位置走 NCA、速度换基） | 接受 |
| [0055](0055-sector-lattice.md) | 星域是 **i128 均匀区块格点**而非浮点偏移：边长 `2^edge_exp`（默认 `2^53 m ≈ 0.95 ly`）、归属/原点/相邻换算三条**精确**（`to_bits` 级）、类型范围（i128）与精确半径（`2^52`）是两回事、跨语言走 **16 字节大端补码**（Java 直接 `new BigInteger`）、**按区块记录**（arena body 槽 96→160，v2） | 接受 |
| [0056](0056-universe-domain-lattice.md) | 宇宙域 = **BigInt 格点**（宇宙无限，i128 不够）+ 加载/卸载：插入 Domain 层级（层级号全 +1、MAX_FRAME_DEPTH 6→7、ABI_VERSION 2→3 破坏性）、编码 96 字节大端补码（256 位，超宽拒绝）、**故意不逐位精确**（2^80 处 ulp 1.3e8 m）、卸载冻结+缓存权威状态、卸载域在 arena 里是空槽 | 接受 |
| [0057](0057-universe-timestamp.md) | 宇宙**时间戳**用 **i64 微秒**（f64 秒在大时刻上丢位数；i64 微秒覆盖 ±292 000 年）；由 step 推进（Skipped 不消耗），随域档案一起存（v4、zigzag）；读档只**报告**缺口（整数减法），补算（domain_restore_and_catch_up）是显式的下一步——冻结域外体、按 dt 分步、**不推进世界时钟**（消耗积压）；与「一直在线」逐位一致（限域内体不感受域外力），步数上限 4096 | 接受 |
| [0058](0058-world-snapshot.md) | **世界级快照**：连**体的定义**（质量/主惯量/体型/阻尼/gravity_scale）与引力源（n-body 质点、天体 J 带谐）一起存，于是「存盘 → 进程重启 → 读回 → 继续跑」成立；积分器走**显式序号**（as u8 会让插入新积分器后所有旧档读错）；冷启动语义是「变成那个世界」不合并；ID 不符即拒绝（COSMOS_FRAME_WORLD_INCOMPATIBLE=1014）；不存碰撞体与半径（半径由惯量派生、读不回） | 接受 |
| [0059](0059-solar-system-ephemeris.md) | **太阳系预置星历**：JPL Table 1 的六个根数 + 每世纪变化率、NASA 的自转轴倾角与自转周期、以及宇宙域/星域格点坐标。**只补「在哪、朝哪、属于哪个域」**，不重复 `celestial_data` 的 GM/半径（两张表各存一份 GM 是经典事故）。倾角是**自转轴相对轨道法线**，不是轨道倾角（天王星 97.8° vs 0.8°）。精度与有效期写进文档：木星位置有 ~600 000 km 不确定度，1800–2050 AD 之外不该用。数据校验用三条独立判据（开普勒第三定律、近日/远日点、比能量守恒）。**本篇只含太阳系本体**，扩充已拆到 0061/0062/0063 | 接受 |
| [0061](0061-galactic-and-stellar-gravity.md) | **银河系扩展天体数据 + 恒星引力源**（从 0059 拆出）：22 颗卫星 + 6 个矮行星/小行星（`ephemeris_bodies`）、30 颗邻近恒星 / 25+ 星域（`galaxy_data`，索引**由坐标算出**不硬编码）、恒星 → `CelestialBody`（`stellar_bodies`，`GM = 质量 × SUN_GM` 单常数源、J2..J6 全 0 = 未测量）、恒星系帧树桥接（一星域一 `Sector`、同域恒星为兄弟帧、**不编行星**）。开普勒第三定律在开发期抓到 **6 颗卫星轨道周期抄错 15.7%**（同一常数 → 整段复制）；Charon 的 3.8% 偏差**不该修**（绕质心而非母星中心）。银心方向用生产代码验证（自证缺陷被变异测试抓出） | 接受 |
| [0062](0062-exoplanets-and-precision.md) | **系外行星 + 分层坐标精度验收**（从 0059 拆出）：11 颗根数齐全的系外行星（TRAPPIST-1 ×7 / Proxima Cen ×2 / Teegarden ×2），**只收凌星或 RV 补全的系统**——按「只有周期」编根数会让轨道变成假数据。Ω/ω/ν **未测量 → 约定 0**（文档分「测量/约定」两类量）。行星 GM 必须用 `M·G` 而**不是** `SUN_GM`（差 481 133 倍）。行星反推 `GM = 4π²a³/T²` 与恒星质量交叉校验（TRAPPIST-1 残差 2e-3）。**精度验收**：`f64` 在 4.2 ly 处 ulp = 8 m，分层把它变回微米级（小 5 个数量级）；同一条轨道在原点与 4.2 光年处轨迹**逐位相同** | 接受 |
| [0063](0063-catalogue-snapshot-and-abi.md) | **世界快照 v5 + 天体目录 ABI**（从 0059 拆出）：`body_id = 255` 后跟「类别 + 名字」让恒星/系外行星引力源**存得下读得回**——修之前带恒星源的世界 `RESTORE FAILED: UnknownCelestial(255)`，即「把银河系存档」一直不可用。存**名字**而非表下标（重排会静默指错天体）；找不到即 `UnknownCelestialName` 报错，不静默替换。`WorldStoreError` 因此失去 `Copy`。七个 C ABI / JNI 入口（`build_nearby_stars` / `register_stellar_gravity` / `build_exoplanets` / `register_exoplanet_gravity` / `celestial_root_position` / `celestial_count` / `frame_by_name`）；**FFI 帧句柄一律 1-based**（漏 `-1` 曾让 fixture 拿到错误码 1014） | 接受 |
| [0060](0060-recenter-in-framed-worlds.md) | **带帧世界里 `recenter` 拒绝执行**（返回 `ZERO` + 新增 `recenter_supported()` 查询）：浮动原点是平世界设施，带帧世界的精度由帧内小坐标保证。三条理由——不需要（分层已解决）、不安全（`Sector`/`Domain` 帧原点由绝对格点索引算出，挪它破坏 `origin_of` 不变量）、做不到（`origin_in_root` 求和**不含根帧**，给每层加是 `d × offset`、给根帧加无效，无一致解）。顺带修两个真 bug：带帧引力源被 `position += offset` 挪离帧原点（引力归零不报错）、`translate_all` 深度累加（深度 4 偏移 `-4e9` 而期望 `-1e9`） | 接受 |

仓库根的 [DESIGN.md](../../DESIGN.md) 和 [OPTIMIZATION.md](../../OPTIMIZATION.md) 是被源码注释引用的章节索引，不是 ADR 的前身。它们的 `§` 编号继续留在原地。
